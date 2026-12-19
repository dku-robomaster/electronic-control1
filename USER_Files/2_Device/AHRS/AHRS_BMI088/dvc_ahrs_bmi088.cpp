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
#define CALIBRATE_SAMPLES             1000U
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
    Calibrate_Count = 0U;
    Calibrated = false;
    Q_0 = 1.0f; Q_1 = Q_2 = Q_3 = 0.0f;
    Angle_Roll = Angle_Pitch = Angle_Yaw = 0.0f;
    Omega_X = Omega_Y = Omega_Z = 0.0f;
    Accelerate_X = Accelerate_Y = Accelerate_Z = 0.0f;
    Last_Time = HAL_GetTick();
    Last_Sample_Tick = Last_Time;
    Flag = Pre_Flag = 0U;
    Init_Fail_Step = 0U;
    Sensor_Ready = true;
    return true;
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
        return;
    }

    const uint32_t now = HAL_GetTick();
    if (!Sensor_Ready)
    {
        BMI088_AHRS_Status = AHRS_BMI088_Status_DISABLE;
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
        return;
    }
    Raw_Gyro_X = (int16_t)((uint16_t)buf[0] | ((uint16_t)buf[1] << 8));
    Raw_Gyro_Y = (int16_t)((uint16_t)buf[2] | ((uint16_t)buf[3] << 8));
    Raw_Gyro_Z = (int16_t)((uint16_t)buf[4] | ((uint16_t)buf[5] << 8));

    if (!BMI088_Read_Multi(CS_Accel_Port, CS_Accel_Pin, BMI088_ACC_X_LSB, buf, 6U, true))
    {
        BMI088_AHRS_Status = AHRS_BMI088_Status_DISABLE;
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
        // 上电后最初约 1 s 内要求机器人保持静止，用于累积陀螺仪零偏。
        Gyro_Bias_X += gx_dps;
        Gyro_Bias_Y += gy_dps;
        Gyro_Bias_Z += gz_dps;
        ++Calibrate_Count;
        if (Calibrate_Count >= CALIBRATE_SAMPLES)
        {
            Gyro_Bias_X /= (float)CALIBRATE_SAMPLES;
            Gyro_Bias_Y /= (float)CALIBRATE_SAMPLES;
            Gyro_Bias_Z /= (float)CALIBRATE_SAMPLES;
            Calibrated = true;
            Last_Time = now;
        }
        Omega_X = Omega_Y = Omega_Z = 0.0f;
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

    const float gx_rad = gx_dps * (PI / 180.0f);
    const float gy_rad = gy_dps * (PI / 180.0f);
    const float gz_rad = gz_dps * (PI / 180.0f);
    Mahony_Update(gx_rad, gy_rad, gz_rad, ax_ms2, ay_ms2, az_ms2, dt);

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
