/**
 * @file    dvc_ahrs_bmi088.cpp
 * @brief   BMI088 传感器 SPI 驱动与六轴 Mahony 姿态融合实现
 * @author  布洛妮娅（重构自 yssickjgd 1345578933@qq.com 的 WHEELTEC/WIT 方案）
 * @version 1.0
 *
 * @note   C 板接线：SPI1 SCK PB3，MISO PB4，MOSI PA7；
 *         加速度计 CS PA4，陀螺仪 CS PB0。
 *
 * @copyright USTC-RoboWalker (c) 2024-2026
 *
 */
#include "dvc_ahrs_bmi088.h"
#include <math.h>
#include <string.h>

#ifndef PI
#define PI 3.14159265358979f
#endif

// 加速度计与陀螺仪是 BMI088 内部的两颗独立芯片，寄存器地址各自独立
#define BMI088_ACC_CHIP_ID            0x00U
#define BMI088_ACC_X_LSB              0x12U
#define BMI088_ACC_CONF               0x40U
#define BMI088_ACC_RANGE              0x41U
#define BMI088_ACC_PWR_CONF           0x7CU
#define BMI088_ACC_PWR_CTRL           0x7DU
#define BMI088_ACC_SOFTRESET          0x7EU
#define BMI088_ACC_CHIP_ID_VALUE      0x1EU
#define BMI088_GYRO_CHIP_ID           0x00U
#define BMI088_GYRO_RATE_X_LSB        0x02U
#define BMI088_GYRO_RANGE             0x0FU
#define BMI088_GYRO_BANDWIDTH         0x10U
#define BMI088_GYRO_LPM1              0x11U
#define BMI088_GYRO_SOFTRESET         0x14U
#define BMI088_GYRO_CHIP_ID_VALUE     0x0FU
#define BMI088_SPI_READ_BIT           0x80U
#define BMI088_SOFT_RESET_CMD         0xB6U
// 量程换算系数：±2000 dps 对应 16.384 LSB/dps，±12 g 对应 2730 LSB/g
// MAHONY_TWO_KP = 2 * kp（kp = 0.5），为 Mahony 融合的比例增益，无积分项
#define BMI088_GYRO_LSB_PER_DPS       16.384f
#define BMI088_ACCEL_LSB_PER_G        2730.0f
#define GRAVITY_MS2                   9.80665f
#define MAHONY_TWO_KP                 (2.0f * 0.5f)
// 2026-12-26 修复：原先要求连续 1000 拍(约 1 s)静止且三轴 std<=2 dps，
// 上电容台回正的反作用振动、或操作手一起步的振动都会让整窗作废；
// 一旦整窗失败 AHRS 一直保持 DISABLE，反向补偿/底盘航向环/B 对准全失效
// （03:48 日志 gyroArm=2 持续 173 s）。改为短窗 + 有界重试：
// 0.3 s 的窗口通过即完成；连续失败最多试 4 窗(约 1.2 s)，之后采用其中
// std 最小的一窗完成标定（零偏限幅），保证 AHRS 必能进入 ENABLE；
// 之后停止时由 Zero_Rate 在线更新零偏持续收敛。
#define CALIBRATE_SAMPLES             300U
// 窗口标准差门限；0.5 dps 对 BMI088 单帧噪声过严，30 deg/s 量程下静止噪声
// 通常 0.3~1.5 dps，留出振动余量。
#define CALIBRATE_MAX_STD_DPS         5.0f
// 最多尝试的窗口数（含第一个窗口）
#define CALIBRATE_MAX_WINDOWS         4U
// 标定结果零偏的硬限幅，防止运动中的窗口被当成零偏
#define CALIBRATE_BIAS_LIMIT_DPS      20.0f
// 停车确认后，每累计 0.5 s 的三轴残余角速度求一次均值，用来修正零偏。
#define ZERO_RATE_WINDOW_S            0.5f
// 用于零偏平均的样本门限：保留宏作诊断参考，实际只要停车保持成立就累计。
#define ZERO_RATE_RESIDUAL_MAX_DPS    2.0f
// 用于零速姿态保持的退出阈值：停车时即使零偏还没收敛，残余角速度也可能
// 有十几 dps；只有超过它才认定为真实转动、恢复积分。停车状态由底盘四轮
// 编码器确认，真实转动同样会使轮子转动，因此这个门限可以放宽。
#define ZERO_RATE_HOLD_RELEASE_DPS    25.0f
// 单次 SPI 事务的超时时间
#define SPI_TIMEOUT_MS                2U

bool Class_AHRS_BMI088::BMI088_Write_Reg(GPIO_TypeDef *CS_Port, uint16_t CS_Pin, uint8_t reg, uint8_t data)
{
    uint8_t tx[2] = {(uint8_t)(reg & 0x7FU), data};
    HAL_GPIO_WritePin(CS_Port, CS_Pin, GPIO_PIN_RESET);
    const HAL_StatusTypeDef status = HAL_SPI_Transmit(SPI_Handler, tx, 2U, SPI_TIMEOUT_MS);
    HAL_GPIO_WritePin(CS_Port, CS_Pin, GPIO_PIN_SET);
    if (status != HAL_OK) ++Spi_Error_Count;
    return status == HAL_OK;
}

bool Class_AHRS_BMI088::BMI088_Read_Reg(GPIO_TypeDef *CS_Port, uint16_t CS_Pin, uint8_t reg, bool accel_dummy, uint8_t *value)
{
    if (value == nullptr) return false;

    // 用一次全双工事务完成：寄存器地址、BMI088 加速度计哑字节与返回数据
    // 都落在同一次 CS 拉低窗口内。
    uint8_t tx[3] = {(uint8_t)(reg | BMI088_SPI_READ_BIT), 0U, 0U};
    uint8_t rx[3] = {0U, 0U, 0U};
    const uint16_t length = accel_dummy ? 3U : 2U;

    HAL_GPIO_WritePin(CS_Port, CS_Pin, GPIO_PIN_RESET);
    const HAL_StatusTypeDef status = HAL_SPI_TransmitReceive(
        SPI_Handler, tx, rx, length, SPI_TIMEOUT_MS);
    HAL_GPIO_WritePin(CS_Port, CS_Pin, GPIO_PIN_SET);

    if (status != HAL_OK)
    {
        ++Spi_Error_Count;
        return false;
    }

    *value = accel_dummy ? rx[2] : rx[1];
    return true;
}

bool Class_AHRS_BMI088::BMI088_Read_Multi(GPIO_TypeDef *CS_Port, uint16_t CS_Pin, uint8_t reg, uint8_t *buf, uint8_t len, bool accel_dummy)
{
    if (buf == nullptr || len == 0U || len > 6U) return false;

    uint8_t tx[8] = {0U};
    uint8_t rx[8] = {0U};
    tx[0] = (uint8_t)(reg | BMI088_SPI_READ_BIT);
    const uint16_t length = (uint16_t)(len + (accel_dummy ? 2U : 1U));

    HAL_GPIO_WritePin(CS_Port, CS_Pin, GPIO_PIN_RESET);
    const HAL_StatusTypeDef status = HAL_SPI_TransmitReceive(
        SPI_Handler, tx, rx, length, SPI_TIMEOUT_MS);
    HAL_GPIO_WritePin(CS_Port, CS_Pin, GPIO_PIN_SET);

    if (status != HAL_OK)
    {
        ++Spi_Error_Count;
        return false;
    }

    memcpy(buf, &rx[accel_dummy ? 2U : 1U], len);
    return true;
}

bool Class_AHRS_BMI088::BMI088_Init_Sensor()
{
    Sensor_Ready = false;
    BMI088_AHRS_Status = AHRS_BMI088_Status_DISABLE;
    Accel_Chip_ID = 0U;
    Gyro_Chip_ID = 0U;
    Init_Fail_Step = 0U;

    uint8_t dummy = 0U;
    uint8_t verify_id = 0U;

    // 1) 上电后加速度计默认处于 I2C 模式；先做一次哑读，随 CS 拉高切回 SPI 模式
    // （哑字节的返回值被忽略）。
    if (!BMI088_Read_Reg(CS_Accel_Port, CS_Accel_Pin, BMI088_ACC_CHIP_ID, true, &dummy))
    {
        Init_Fail_Step = 1U;
        return false;
    }
    HAL_Delay(1U);

    // 2) 复位加速度计，并等待复位序列完成。
    if (!BMI088_Write_Reg(CS_Accel_Port, CS_Accel_Pin, BMI088_ACC_SOFTRESET, BMI088_SOFT_RESET_CMD))
    {
        Init_Fail_Step = 2U;
        return false;
    }
    HAL_Delay(5U);

    // BMI088 关键细节：软复位会把加速度计接口退回 I2C 模式，
    // 因此每次复位后都必须重新切回 SPI 模式。
    if (!BMI088_Read_Reg(CS_Accel_Port, CS_Accel_Pin, BMI088_ACC_CHIP_ID, true, &dummy))
    {
        Init_Fail_Step = 3U;
        return false;
    }
    HAL_Delay(1U);

    // 3) 复位陀螺仪，等待两颗芯片都就绪。
    if (!BMI088_Write_Reg(CS_Gyro_Port, CS_Gyro_Pin, BMI088_GYRO_SOFTRESET, BMI088_SOFT_RESET_CMD))
    {
        Init_Fail_Step = 4U;
        return false;
    }
    HAL_Delay(30U);

    // 4) 写配置之前，先校验两颗独立的 BMI088 芯片。
    if (!BMI088_Read_Reg(CS_Accel_Port, CS_Accel_Pin, BMI088_ACC_CHIP_ID, true, &Accel_Chip_ID))
    {
        Init_Fail_Step = 5U;
        return false;
    }
    if (!BMI088_Read_Reg(CS_Gyro_Port, CS_Gyro_Pin, BMI088_GYRO_CHIP_ID, false, &Gyro_Chip_ID))
    {
        Init_Fail_Step = 6U;
        return false;
    }
    if (Accel_Chip_ID != BMI088_ACC_CHIP_ID_VALUE)
    {
        Init_Fail_Step = 7U;
        return false;
    }
    if (Gyro_Chip_ID != BMI088_GYRO_CHIP_ID_VALUE)
    {
        Init_Fail_Step = 8U;
        return false;
    }

    // 5) 按 Bosch / PX4 的推荐顺序：先使能加速度计电源控制并等待模式切换完成，
    // 再把 PWR_CONF 置为 active 模式。
    if (!BMI088_Write_Reg(CS_Accel_Port, CS_Accel_Pin, BMI088_ACC_PWR_CTRL, 0x04U))
    {
        Init_Fail_Step = 9U;
        return false;
    }
    HAL_Delay(5U);
    if (!BMI088_Write_Reg(CS_Accel_Port, CS_Accel_Pin, BMI088_ACC_PWR_CONF, 0x00U))
    {
        Init_Fail_Step = 10U;
        return false;
    }
    HAL_Delay(5U);

    if (!BMI088_Write_Reg(CS_Accel_Port, CS_Accel_Pin, BMI088_ACC_CONF, 0xACU))
    {
        Init_Fail_Step = 11U;
        return false;
    }
    // ACC_RANGE=0x02 对应 ±12 g，灵敏度约为 2730 LSB/g。
    if (!BMI088_Write_Reg(CS_Accel_Port, CS_Accel_Pin, BMI088_ACC_RANGE, 0x02U))
    {
        Init_Fail_Step = 12U;
        return false;
    }
    if (!BMI088_Write_Reg(CS_Gyro_Port, CS_Gyro_Pin, BMI088_GYRO_RANGE, 0x00U))
    {
        Init_Fail_Step = 13U;
        return false;
    }
    if (!BMI088_Write_Reg(CS_Gyro_Port, CS_Gyro_Pin, BMI088_GYRO_BANDWIDTH, 0x01U))
    {
        Init_Fail_Step = 14U;
        return false;
    }
    if (!BMI088_Write_Reg(CS_Gyro_Port, CS_Gyro_Pin, BMI088_GYRO_LPM1, 0x00U))
    {
        Init_Fail_Step = 15U;
        return false;
    }

    // 末尾再读一次芯片 ID，证明加速度计在写入电源/配置之后仍然响应；
    // 不能只凭 SPI HAL 的返回状态判断初始化成功。
    if (!BMI088_Read_Reg(CS_Accel_Port, CS_Accel_Pin, BMI088_ACC_CHIP_ID, true, &verify_id) ||
        verify_id != BMI088_ACC_CHIP_ID_VALUE)
    {
        Accel_Chip_ID = verify_id;
        Init_Fail_Step = 16U;
        return false;
    }

    Gyro_Bias_X = Gyro_Bias_Y = Gyro_Bias_Z = 0.0f;
    Gyro_Bias_Sq_X = Gyro_Bias_Sq_Y = Gyro_Bias_Sq_Z = 0.0f;
    Calib_Accel_Sum_X = Calib_Accel_Sum_Y = Calib_Accel_Sum_Z = 0.0f;
    Calibrate_Count = 0U;
    Calibrated = false;
    Calib_Window_Count = 0U;
    Calib_Have_Best = 0U;
    Calib_Best_Std = 0.0f;
    Calib_Best_Gyro_X = Calib_Best_Gyro_Y = Calib_Best_Gyro_Z = 0.0f;
    Calib_Best_Accel_X = Calib_Best_Accel_Y = Calib_Best_Accel_Z = 0.0f;
    Zero_Rate_Update_Request = false;
    Zero_Rate_Residual_X = Zero_Rate_Residual_Y = Zero_Rate_Residual_Z = 0.0f;
    Zero_Rate_Elapsed = 0.0f;
    Q_0 = 1.0f; Q_1 = Q_2 = Q_3 = 0.0f;
    Angle_Roll = Angle_Pitch = Angle_Yaw = 0.0f;
    Omega_X = Omega_Y = Omega_Z = World_Omega_Z = 0.0f;
    Continuous_Yaw_Angle = 0.0f;
    Continuous_Yaw_Raw_Prev = 0.0f;
    Continuous_Yaw_Valid = false;
    Accelerate_X = Accelerate_Y = Accelerate_Z = 0.0f;
    Last_Time = HAL_GetTick();
    Last_Sample_Tick = Last_Time;
    Flag = Pre_Flag = 0U;
    Init_Fail_Step = 0U;
    Sensor_Ready = true;
    return true;
}

/**
 * @brief 用静止加速度均值初始化四元数，使 Roll/Pitch 一步到位、Yaw 基准为 0。
 *
 * 若从单位四元数起步，倾斜安装时 Mahony 需要把姿态从水平转到安装倾角；
 * 该收敛过程会耦合进欧拉 Yaw（实测斜放上电可多出约 0.45°），随后被零速保持冻结。
 */
void Class_AHRS_BMI088::Reset_Attitude_From_Accel(float ax, float ay, float az)
{
    const float norm_sq = ax * ax + ay * ay + az * az;
    if (norm_sq < 0.01f)
    {
        Q_0 = 1.0f; Q_1 = Q_2 = Q_3 = 0.0f;
        Angle_Roll = Angle_Pitch = Angle_Yaw = 0.0f;
        return;
    }
    // 重力在机体系的投影直接给横滚/俯仰；绕竖直轴的航向没有绝对参考，定义此刻为 0。
    const float roll = atan2f(ay, az);
    const float pitch = atan2f(-ax, sqrtf(ay * ay + az * az));
    const float half_roll = 0.5f * roll;
    const float half_pitch = 0.5f * pitch;
    const float cr = cosf(half_roll);
    const float sr = sinf(half_roll);
    const float cp = cosf(half_pitch);
    const float sp = sinf(half_pitch);
    // Z-Y-X (yaw-pitch-roll) 顺序，yaw = 0。
    Q_0 = cr * cp;
    Q_1 = sr * cp;
    Q_2 = cr * sp;
    Q_3 = -sr * sp;
    Angle_Roll = roll;
    Angle_Pitch = pitch;
    Angle_Yaw = 0.0f;
}

void Class_AHRS_BMI088::Mahony_Update(float gx, float gy, float gz,
                                       float ax, float ay, float az, float dt)
{
    float recip_norm;
    float halfvx, halfvy, halfvz;
    float halfex, halfey, halfez;
    float qa, qb, qc;

    /* 加速度有效时引入修正项 */
    if (!((ax == 0.0f) && (ay == 0.0f) && (az == 0.0f)))
    {
        recip_norm = 1.0f / sqrtf(ax * ax + ay * ay + az * az);
        ax *= recip_norm;
        ay *= recip_norm;
        az *= recip_norm;

        /* 从当前四元数估计重力方向（仅取 2*值，计算简便） */
        halfvx = Q_1 * Q_3 - Q_0 * Q_2;
        halfvy = Q_0 * Q_1 + Q_2 * Q_3;
        halfvz = Q_0 * Q_0 - 0.5f + Q_3 * Q_3;

        /* 误差 = 估计重力 × 实测重力 */
        halfex = (ay * halfvz - az * halfvy);
        halfey = (az * halfvx - ax * halfvz);
        halfez = (ax * halfvy - ay * halfvx);

        /* 比例反馈（无积分项，MAHONY_TWO_KI=0） */
        gx += MAHONY_TWO_KP * halfex;
        gy += MAHONY_TWO_KP * halfey;
        gz += MAHONY_TWO_KP * halfez;
    }

    /* 四元数微分（Hamilton 约定，角速度在世界系） */
    gx *= 0.5f * dt;
    gy *= 0.5f * dt;
    gz *= 0.5f * dt;
    qa = Q_0;
    qb = Q_1;
    qc = Q_2;
    Q_0 += (-qb * gx - qc * gy - Q_3 * gz);
    Q_1 += ( qa * gx + qc * gz - Q_3 * gy);
    Q_2 += ( qa * gy - qb * gz + Q_3 * gx);
    Q_3 += ( qa * gz + qb * gy - qc * gx);

    /* 归一化 */
    recip_norm = 1.0f / sqrtf(Q_0 * Q_0 + Q_1 * Q_1 + Q_2 * Q_2 + Q_3 * Q_3);
    Q_0 *= recip_norm;
    Q_1 *= recip_norm;
    Q_2 *= recip_norm;
    Q_3 *= recip_norm;

    /* 提取 Z-Y-X 欧拉角（航空惯例） */
    Angle_Roll  = atan2f(Q_0 * Q_1 + Q_2 * Q_3, 0.5f - Q_1 * Q_1 - Q_2 * Q_2);
    Angle_Pitch = asinf(-2.0f * (Q_1 * Q_3 - Q_0 * Q_2));
    Angle_Yaw   = atan2f(Q_1 * Q_2 + Q_0 * Q_3, 0.5f - Q_2 * Q_2 - Q_3 * Q_3);
}


/**
 * @brief   初始化传感器，须在周期调度启动前调用一次。
 */
void Class_AHRS_BMI088::Init(SPI_HandleTypeDef *hspi,
                              GPIO_TypeDef *__CS_Accel_Port, uint16_t __CS_Accel_Pin,
                              GPIO_TypeDef *__CS_Gyro_Port, uint16_t __CS_Gyro_Pin)
{
    SPI_Handler = hspi;
    CS_Accel_Port = __CS_Accel_Port;
    CS_Accel_Pin = __CS_Accel_Pin;
    CS_Gyro_Port = __CS_Gyro_Port;
    CS_Gyro_Pin = __CS_Gyro_Pin;
    HAL_GPIO_WritePin(CS_Accel_Port, CS_Accel_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(CS_Gyro_Port, CS_Gyro_Pin, GPIO_PIN_SET);
    Spi_Error_Count = 0U;
    Init_Done = false;
    Sensor_Ready = BMI088_Init_Sensor();
    Init_Done = true;
    Last_Sample_Tick = HAL_GetTick();
}

/**
 * @brief   采样任务，在主循环中调用。
 *
 * TIM2 的 1 ms 中断同时承担全部电机控制与 CAN 发送调度，
 * 因此该中断内不允许出现阻塞式 SPI 操作。
 */
void Class_AHRS_BMI088::Sample_Task()
{
    if (!Init_Done)
    {
        BMI088_AHRS_Status = AHRS_BMI088_Status_DISABLE;
        Continuous_Yaw_Valid = false;
        Zero_Rate_Hold_Active = false;
        return;
    }

    const uint32_t now = HAL_GetTick();
    if (!Sensor_Ready)
    {
        BMI088_AHRS_Status = AHRS_BMI088_Status_DISABLE;
        Continuous_Yaw_Valid = false;
        Zero_Rate_Hold_Active = false;
        Omega_X = Omega_Y = Omega_Z = 0.0f;
        Accelerate_X = Accelerate_Y = Accelerate_Z = 0.0f;
        // 在主循环上下文中重试上电/SPI 初始化失败的情况。
        // 重试允许使用 HAL_Delay，但绝不阻塞 1 ms 的 TIM2 中断。
        if ((now - Last_Sample_Tick) >= 1000U)
        {
            Last_Sample_Tick = now;
            (void)BMI088_Init_Sensor();
        }
        return;
    }

    if ((now - Last_Sample_Tick) < 1U) return;
    Last_Sample_Tick = now;

    uint8_t buf[6] = {0U};
    if (!BMI088_Read_Multi(CS_Gyro_Port, CS_Gyro_Pin, BMI088_GYRO_RATE_X_LSB, buf, 6U, false))
    {
        BMI088_AHRS_Status = AHRS_BMI088_Status_DISABLE;
        Continuous_Yaw_Valid = false;
        Zero_Rate_Hold_Active = false;
        return;
    }
    Raw_Gyro_X = (int16_t)((uint16_t)buf[0] | ((uint16_t)buf[1] << 8));
    Raw_Gyro_Y = (int16_t)((uint16_t)buf[2] | ((uint16_t)buf[3] << 8));
    Raw_Gyro_Z = (int16_t)((uint16_t)buf[4] | ((uint16_t)buf[5] << 8));

    if (!BMI088_Read_Multi(CS_Accel_Port, CS_Accel_Pin, BMI088_ACC_X_LSB, buf, 6U, true))
    {
        BMI088_AHRS_Status = AHRS_BMI088_Status_DISABLE;
        Continuous_Yaw_Valid = false;
        Zero_Rate_Hold_Active = false;
        return;
    }
    Raw_Accel_X = (int16_t)((uint16_t)buf[0] | ((uint16_t)buf[1] << 8));
    Raw_Accel_Y = (int16_t)((uint16_t)buf[2] | ((uint16_t)buf[3] << 8));
    Raw_Accel_Z = (int16_t)((uint16_t)buf[4] | ((uint16_t)buf[5] << 8));

    float gx_dps = (float)Raw_Gyro_X / BMI088_GYRO_LSB_PER_DPS;
    float gy_dps = (float)Raw_Gyro_Y / BMI088_GYRO_LSB_PER_DPS;
    float gz_dps = (float)Raw_Gyro_Z / BMI088_GYRO_LSB_PER_DPS;
    const float ax_ms2 = (float)Raw_Accel_X / BMI088_ACCEL_LSB_PER_G * GRAVITY_MS2;
    const float ay_ms2 = (float)Raw_Accel_Y / BMI088_ACCEL_LSB_PER_G * GRAVITY_MS2;
    const float az_ms2 = (float)Raw_Accel_Z / BMI088_ACCEL_LSB_PER_G * GRAVITY_MS2;

    if (!Calibrated)
    {
        Zero_Rate_Hold_Active = false;
        // 上电后要求机器人保持静止，累积均值与平方和；窗口结束时用标准差判断
        // 这一窗口是否真的平稳，抖晃时的样本整窗丢弃并重采，不能把运动当成零偏。
        Gyro_Bias_X += gx_dps;
        Gyro_Bias_Y += gy_dps;
        Gyro_Bias_Z += gz_dps;
        Gyro_Bias_Sq_X += gx_dps * gx_dps;
        Gyro_Bias_Sq_Y += gy_dps * gy_dps;
        Gyro_Bias_Sq_Z += gz_dps * gz_dps;
        Calib_Accel_Sum_X += ax_ms2;
        Calib_Accel_Sum_Y += ay_ms2;
        Calib_Accel_Sum_Z += az_ms2;
        ++Calibrate_Count;
        if (Calibrate_Count >= CALIBRATE_SAMPLES)
        {
            const float inv_count = 1.0f / (float)CALIBRATE_SAMPLES;
            const float mean_x = Gyro_Bias_X * inv_count;
            const float mean_y = Gyro_Bias_Y * inv_count;
            const float mean_z = Gyro_Bias_Z * inv_count;
            const float mean_ax = Calib_Accel_Sum_X * inv_count;
            const float mean_ay = Calib_Accel_Sum_Y * inv_count;
            const float mean_az = Calib_Accel_Sum_Z * inv_count;
            const float var_x = fmaxf(Gyro_Bias_Sq_X * inv_count - mean_x * mean_x, 0.0f);
            const float var_y = fmaxf(Gyro_Bias_Sq_Y * inv_count - mean_y * mean_y, 0.0f);
            const float var_z = fmaxf(Gyro_Bias_Sq_Z * inv_count - mean_z * mean_z, 0.0f);
            const float max_std = fmaxf(sqrtf(var_x), fmaxf(sqrtf(var_y), sqrtf(var_z)));

            bool calib_accept = false;
            float use_gx = mean_x, use_gy = mean_y, use_gz = mean_z;
            float use_ax = mean_ax, use_ay = mean_ay, use_az = mean_az;

            if (max_std <= CALIBRATE_MAX_STD_DPS)
            {
                calib_accept = true;
            }
            else
            {
                // 记录标准差最小的一窗，作为重试耗尽时的兜底结果。
                if ((Calib_Have_Best == 0U) || (max_std < Calib_Best_Std))
                {
                    Calib_Have_Best = 1U;
                    Calib_Best_Std = max_std;
                    Calib_Best_Gyro_X = mean_x;
                    Calib_Best_Gyro_Y = mean_y;
                    Calib_Best_Gyro_Z = mean_z;
                    Calib_Best_Accel_X = mean_ax;
                    Calib_Best_Accel_Y = mean_ay;
                    Calib_Best_Accel_Z = mean_az;
                }
                ++Calib_Window_Count;
                if (Calib_Window_Count >= CALIBRATE_MAX_WINDOWS)
                {
                    // 已经等满最大窗口数：用最平稳的一窗收尾，避免永远卡在 DISABLE。
                    calib_accept = true;
                    use_gx = Calib_Best_Gyro_X;
                    use_gy = Calib_Best_Gyro_Y;
                    use_gz = Calib_Best_Gyro_Z;
                    use_ax = Calib_Best_Accel_X;
                    use_ay = Calib_Best_Accel_Y;
                    use_az = Calib_Best_Accel_Z;
                }
                else
                {
                    // 设备在动：整窗清零后重采。
                    Gyro_Bias_X = Gyro_Bias_Y = Gyro_Bias_Z = 0.0f;
                    Gyro_Bias_Sq_X = Gyro_Bias_Sq_Y = Gyro_Bias_Sq_Z = 0.0f;
                    Calib_Accel_Sum_X = Calib_Accel_Sum_Y = Calib_Accel_Sum_Z = 0.0f;
                    Calibrate_Count = 0U;
                }
            }

            if (calib_accept)
            {
                // 零偏做硬限幅，防止运动中的均值把零偏带到离谱的值。
                if (use_gx >  CALIBRATE_BIAS_LIMIT_DPS) use_gx =  CALIBRATE_BIAS_LIMIT_DPS;
                if (use_gx < -CALIBRATE_BIAS_LIMIT_DPS) use_gx = -CALIBRATE_BIAS_LIMIT_DPS;
                if (use_gy >  CALIBRATE_BIAS_LIMIT_DPS) use_gy =  CALIBRATE_BIAS_LIMIT_DPS;
                if (use_gy < -CALIBRATE_BIAS_LIMIT_DPS) use_gy = -CALIBRATE_BIAS_LIMIT_DPS;
                if (use_gz >  CALIBRATE_BIAS_LIMIT_DPS) use_gz =  CALIBRATE_BIAS_LIMIT_DPS;
                if (use_gz < -CALIBRATE_BIAS_LIMIT_DPS) use_gz = -CALIBRATE_BIAS_LIMIT_DPS;
                Gyro_Bias_X = use_gx;
                Gyro_Bias_Y = use_gy;
                Gyro_Bias_Z = use_gz;
                Reset_Attitude_From_Accel(use_ax, use_ay, use_az);
                Zero_Rate_Residual_X = Zero_Rate_Residual_Y = Zero_Rate_Residual_Z = 0.0f;
                Zero_Rate_Elapsed = 0.0f;
                Calibrated = true;
                Last_Time = now;
                // 完成当拍就置 ENABLE，避免下游再等一拍。
                BMI088_AHRS_Status = AHRS_BMI088_Status_ENABLE;
            }
        }
        Omega_X = Omega_Y = Omega_Z = World_Omega_Z = 0.0f;
        Continuous_Yaw_Valid = false;
        Accelerate_X = ax_ms2; Accelerate_Y = ay_ms2; Accelerate_Z = az_ms2;
        ++Flag;
        return;
    }

    gx_dps -= Gyro_Bias_X;
    gy_dps -= Gyro_Bias_Y;
    gz_dps -= Gyro_Bias_Z;
    float dt = (float)(now - Last_Time) / 1000.0f;
    Last_Time = now;
    if (dt <= 0.0f || dt > 0.05f) dt = 0.001f;

    // 静止保持：四轮确认静止且三轴残余都落在零偏量级内时，真实角速度应为 0。
    // 这时既不让陀螺残余/量化噪声继续积分，也不让加速度计噪声推动姿态；
    // 只累计三轴均值修正零偏。移动指令由底盘在 2 ms 周期撤销许可，立即恢复积分。
    const float max_abs_residual_dps =
        fmaxf(fabsf(gx_dps), fmaxf(fabsf(gy_dps), fabsf(gz_dps)));
    const bool zero_rate_hold =
        Zero_Rate_Update_Request && max_abs_residual_dps <= ZERO_RATE_HOLD_RELEASE_DPS;
    Zero_Rate_Hold_Active = zero_rate_hold;
    if (zero_rate_hold)
    {
        // 停车由底盘四轮编码器 + 零指令确认 0.5 s；此时残余读数无论大小都应
        // 收敛到零偏（也用于修正上电标定留下的残余误差），连续累计 0.5 s 后
        // 把残差均值并入 Gyro_Bias。姿态无条件保持，不把残余噪声积分进去。
        Zero_Rate_Residual_X += gx_dps * dt;
        Zero_Rate_Residual_Y += gy_dps * dt;
        Zero_Rate_Residual_Z += gz_dps * dt;
        Zero_Rate_Elapsed += dt;
        if (Zero_Rate_Elapsed >= ZERO_RATE_WINDOW_S)
        {
            const float inv_elapsed = 1.0f / Zero_Rate_Elapsed;
            Gyro_Bias_X += Zero_Rate_Residual_X * inv_elapsed;
            Gyro_Bias_Y += Zero_Rate_Residual_Y * inv_elapsed;
            Gyro_Bias_Z += Zero_Rate_Residual_Z * inv_elapsed;
            Zero_Rate_Residual_X = Zero_Rate_Residual_Y = Zero_Rate_Residual_Z = 0.0f;
            Zero_Rate_Elapsed = 0.0f;
        }
        // 静止期间不跑 Mahony、不改四元数与欧拉角；对外角速度直接报 0。
        Omega_X = Omega_Y = Omega_Z = World_Omega_Z = 0.0f;
        Accelerate_X = ax_ms2; Accelerate_Y = ay_ms2; Accelerate_Z = az_ms2;
        BMI088_AHRS_Status = AHRS_BMI088_Status_ENABLE;
        ++Flag;
        return;
    }
    // 车一动就停止累计并清掉半窗，绝不把运动角速度当成零偏。
    Zero_Rate_Residual_X = Zero_Rate_Residual_Y = Zero_Rate_Residual_Z = 0.0f;
    Zero_Rate_Elapsed = 0.0f;

    const float gx_rad = gx_dps * (PI / 180.0f);
    const float gy_rad = gy_dps * (PI / 180.0f);
    const float gz_rad = gz_dps * (PI / 180.0f);
    Mahony_Update(gx_rad, gy_rad, gz_rad, ax_ms2, ay_ms2, az_ms2, dt);

    // 世界竖直轴上的角速度 = 四元数旋转矩阵第三行 · 机体三轴角速度。
    // 只取机体 Z（原实现）在板子倾斜 θ 时会少 cosθ，并丢掉俯仰/横滚轴投影进来的分量。
    const float r31 = 2.0f * (Q_1 * Q_3 - Q_0 * Q_2);
    const float r32 = 2.0f * (Q_2 * Q_3 + Q_0 * Q_1);
    const float r33 = 1.0f - 2.0f * (Q_1 * Q_1 + Q_2 * Q_2);
    World_Omega_Z = r31 * gx_rad + r32 * gy_rad + r33 * gz_rad;

    // 融合后的 Angle_Yaw 顺时针为负且限在 ±pi；这里统一展开成顺时针为正的连续航向。
    // 底盘和云台都从这里取，不再各自维护一份展开状态。
    const float raw_yaw_clockwise = -Angle_Yaw;
    if (!Continuous_Yaw_Valid)
    {
        Continuous_Yaw_Raw_Prev = raw_yaw_clockwise;
        Continuous_Yaw_Angle = raw_yaw_clockwise;
        Continuous_Yaw_Valid = true;
    }
    else
    {
        float delta = raw_yaw_clockwise - Continuous_Yaw_Raw_Prev;
        while (delta > PI)  delta -= 2.0f * PI;
        while (delta < -PI) delta += 2.0f * PI;
        Continuous_Yaw_Angle += delta;
        Continuous_Yaw_Raw_Prev = raw_yaw_clockwise;
    }

    Omega_X = gx_rad; Omega_Y = gy_rad; Omega_Z = gz_rad;
    Accelerate_X = ax_ms2; Accelerate_Y = ay_ms2; Accelerate_Z = az_ms2;
    BMI088_AHRS_Status = AHRS_BMI088_Status_ENABLE;
    ++Flag;
}

// 仅为保持源码兼容而保留，不要接到定时器中断里。
void Class_AHRS_BMI088::TIM_1ms_Calculate_PeriodElapsedCallback()
{
    Sample_Task();
}

void Class_AHRS_BMI088::TIM_100ms_Alive_PeriodElapsedCallback()
{
    if (Flag == Pre_Flag)
        BMI088_AHRS_Status = AHRS_BMI088_Status_DISABLE;
    Pre_Flag = Flag;
}

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
