/**
 * @file    dvc_ahrs_bmi088.h
 * @brief   BMI088 六轴 IMU 姿态解算：SPI 直读传感器寄存器 + Mahony 姿态融合
 * @author  布洛妮娅（重构自 yssickjgd 1345578933@qq.com 的 WHEELTEC/WIT 方案）
 * @version 1.0
 *
 * @note   原方案用 UART 解析 WHEELTEC / WIT 协议，现统一为 SPI 直接读 BMI088 寄存器；
 *         单类双实例，底盘与云台各开一个 Class_AHRS_BMI088。
 *
 * @note   无磁力计，Yaw 必然漂移，需配合云台电机编码器或后续添加 IST8310。
 *
 * @copyright USTC-RoboWalker (c) 2024-2026
 *
 */

#ifndef DVC_AHRS_BMI088_H
#define DVC_AHRS_BMI088_H

/* 头文件包含 ---- */

#include "1_Middleware/1_Driver/SPI/drv_spi.h"

/* 宏定义 -------- */

/* 类型定义 ------ */

/**
 * @brief   BMI088 AHRS 状态枚举
 *
 */
enum Enum_AHRS_BMI088_Status
{
    AHRS_BMI088_Status_DISABLE = 0,
    AHRS_BMI088_Status_ENABLE,
};

/**
 * @brief   BMI088 六轴 IMU 姿态传感器
 *
 * 硬件接口：
 *  - SPI 总线 (hspi)，由 CubeMX 配置为 Mode 0 (CPOL=0, CPHA=0)，MSB 先
 *  - CS_Accel：加速度计片选，拉低有效
 *  - CS_Gyro：陀螺仪片选，拉低有效（与 Accel 分开，因 BMI088 内部是两片独立 IC）
 *
 * 默认量程（Init 中配置）：
 *  - 加速度计：±12g
 *  - 陀螺仪：±2000 dps
 */
class Class_AHRS_BMI088
{
public:
    /**
     * @brief   初始化
     *
     * @param  hspi           SPI 句柄（CubeMX 已配置）
     * @param  CS_Accel_Port  加速度计 CS 端口
     * @param  CS_Accel_Pin   加速度计 CS 引脚
     * @param  CS_Gyro_Port   陀螺仪 CS 端口
     * @param  CS_Gyro_Pin    陀螺仪 CS 引脚
     */
    void Init(SPI_HandleTypeDef *hspi,
              GPIO_TypeDef *CS_Accel_Port, uint16_t CS_Accel_Pin,
              GPIO_TypeDef *CS_Gyro_Port, uint16_t CS_Gyro_Pin);

    inline Enum_AHRS_BMI088_Status Get_Status();

    inline float Get_Omega_X();
    inline float Get_Omega_Y();
    inline float Get_Omega_Z();
    // 用当前四元数把机体三轴角速度投影到世界竖直轴，单位 rad/s（向上为正）。
    inline float Get_World_Omega_Z();
    // 统一给底盘/云台使用：顺时针为正的世界竖直轴角速度, rad/s。
    inline float Get_Yaw_Omega_Clockwise();
    // 连续展开的顺时针为正航向角, rad；跨 ±pi 不跳变。
    inline float Get_Continuous_Yaw_Angle();
    inline bool Is_Continuous_Yaw_Valid();
    // 零速保持是否正在进行：静止期间姿态冻结、角速度清零，可供云台做重力再对齐。
    inline bool Get_Zero_Rate_Hold_Active();
    inline int16_t Get_Raw_Gyro_Z();
    inline uint16_t Get_Calibrate_Count();
    inline bool Get_Sensor_Ready();
    inline uint32_t Get_Spi_Error_Count();
    inline uint32_t Get_Last_Sample_Tick();
    inline uint8_t Get_Accel_Chip_ID();
    inline uint8_t Get_Gyro_Chip_ID();
    inline uint8_t Get_Init_Fail_Step();

    // 只能在主循环中调用，不可放进定时器/中断回调。
    // 每个系统节拍最多采样一次，保证 1 ms 控制中断不被阻塞。
    void Sample_Task();

    // 由底盘在四轮确认静止且无操作指令后置位；AHRS 在置位期间保持姿态不积分，
    // 同时累计残余角速度更新三轴零偏。撤位后立即恢复完整惯导积分。
    // 可在 1 ms 定时器上下文调用，仅写一个声明为 volatile 的标志。
    inline void Set_Zero_Rate_Update(bool __Enable);

    inline float Get_Accelerate_X();
    inline float Get_Accelerate_Y();
    inline float Get_Accelerate_Z();

    inline float Get_Angle_Roll();
    inline float Get_Angle_Pitch();
    inline float Get_Angle_Yaw();

    inline float Get_Q_0();
    inline float Get_Q_1();
    inline float Get_Q_2();
    inline float Get_Q_3();

    void TIM_100ms_Alive_PeriodElapsedCallback();

    void TIM_1ms_Calculate_PeriodElapsedCallback();

protected:
    // 初始化相关常量
    SPI_HandleTypeDef *SPI_Handler;
    GPIO_TypeDef *CS_Accel_Port;
    uint16_t CS_Accel_Pin;
    GPIO_TypeDef *CS_Gyro_Port;
    uint16_t CS_Gyro_Pin;

    // 内部变量
    Enum_AHRS_BMI088_Status BMI088_AHRS_Status = AHRS_BMI088_Status_DISABLE;

    // 心跳：每次 TIM_1ms_Calculate 自增，100ms 内无增长视为离线
    uint32_t Flag = 0;
    uint32_t Pre_Flag = 0;

    // 原始寄存器数据（16-bit，二补码）
    int16_t Raw_Accel_X = 0;
    int16_t Raw_Accel_Y = 0;
    int16_t Raw_Accel_Z = 0;
    int16_t Raw_Gyro_X = 0;
    int16_t Raw_Gyro_Y = 0;
    int16_t Raw_Gyro_Z = 0;

    // 陀螺仪零偏（上电前 1000 次采样累积求平均，单位 dps）
    float Gyro_Bias_X = 0.0f;
    float Gyro_Bias_Y = 0.0f;
    float Gyro_Bias_Z = 0.0f;
    // 开机校准的平方和，用于计算方差，拒绝边晃边校准得到的错误零偏。
    float Gyro_Bias_Sq_X = 0.0f;
    float Gyro_Bias_Sq_Y = 0.0f;
    float Gyro_Bias_Sq_Z = 0.0f;
    // 开机静止期间同步累计重力向量，校准完成时直接初始化倾斜姿态（Yaw 基准为 0）。
    float Calib_Accel_Sum_X = 0.0f;
    float Calib_Accel_Sum_Y = 0.0f;
    float Calib_Accel_Sum_Z = 0.0f;
    uint16_t Calibrate_Count = 0;
    bool Calibrated = false;
    // 开机短窗校准失败重试：记录已失败的窗口数与当前标准差最小的窗口样本。
    uint8_t Calib_Window_Count = 0U;
    uint8_t Calib_Have_Best = 0U;
    float Calib_Best_Std = 0.0f;
    float Calib_Best_Gyro_X = 0.0f;
    float Calib_Best_Gyro_Y = 0.0f;
    float Calib_Best_Gyro_Z = 0.0f;
    float Calib_Best_Accel_X = 0.0f;
    float Calib_Best_Accel_Y = 0.0f;
    float Calib_Best_Accel_Z = 0.0f;
    // 停车在线零偏更新：只累计残余角速度，不直接把停车读数当成新一轮完整校准。
    // 三轴一起更新；板子倾斜时只修 Z 会漏掉 X/Y 零偏向世界竖直轴的投影。
    volatile bool Zero_Rate_Update_Request = false;
    float Zero_Rate_Residual_X = 0.0f;      // dps * s
    float Zero_Rate_Residual_Y = 0.0f;      // dps * s
    float Zero_Rate_Residual_Z = 0.0f;      // dps * s
    float Zero_Rate_Elapsed = 0.0f;         // s
    bool Init_Done = false;
    bool Sensor_Ready = false;  // 芯片 ID 校验和寄存器配置成功后才允许采样
    // 零速保持状态（由主循环写、1ms 中断读），用于姿态重力再对齐。
    volatile bool Zero_Rate_Hold_Active = false;
    uint8_t Accel_Chip_ID = 0U;
    uint8_t Gyro_Chip_ID = 0U;
    // 0 表示正常；非零值指出初始化失败发生在哪一步。
    uint8_t Init_Fail_Step = 0U;
    uint32_t Spi_Error_Count = 0U;
    uint32_t Last_Sample_Tick = 0U;

    // 融合后输出
    // 角速度 rad/s，陀螺仪直接积分（减偏置）
    float Omega_X = 0.0f;
    float Omega_Y = 0.0f;
    float Omega_Z = 0.0f;
    float World_Omega_Z = 0.0f;
    // 航向的连续展开状态；正方向为顺时针。
    float Continuous_Yaw_Angle = 0.0f;
    float Continuous_Yaw_Raw_Prev = 0.0f;
    bool Continuous_Yaw_Valid = false;
    // 加速度 m/s^2
    float Accelerate_X = 0.0f;
    float Accelerate_Y = 0.0f;
    float Accelerate_Z = 0.0f;
    // 欧拉角 rad，Z-Y-X (yaw-pitch-roll) 顺序，航空惯例
    float Angle_Roll = 0.0f;
    float Angle_Pitch = 0.0f;
    float Angle_Yaw = 0.0f;
    // 四元数（Hamilton 约定）
    float Q_0 = 1.0f;
    float Q_1 = 0.0f;
    float Q_2 = 0.0f;
    float Q_3 = 0.0f;

    // 时间戳
    uint32_t Last_Time = 0;

    // 内部函数
    bool BMI088_Write_Reg(GPIO_TypeDef *CS_Port, uint16_t CS_Pin, uint8_t reg, uint8_t data);
    bool BMI088_Read_Reg(GPIO_TypeDef *CS_Port, uint16_t CS_Pin, uint8_t reg, bool accel_dummy, uint8_t *value);
    bool BMI088_Read_Multi(GPIO_TypeDef *CS_Port, uint16_t CS_Pin, uint8_t reg, uint8_t *buf, uint8_t len, bool accel_dummy);
    bool BMI088_Init_Sensor();
    void Reset_Attitude_From_Accel(float ax, float ay, float az);
    void Mahony_Update(float gx_rad, float gy_rad, float gz_rad,
                       float ax, float ay, float az, float dt);
};

/* 外部变量 ------ */

/* 函数声明 ------ */

inline Enum_AHRS_BMI088_Status Class_AHRS_BMI088::Get_Status() { return BMI088_AHRS_Status; }

inline float Class_AHRS_BMI088::Get_Omega_X() { return Omega_X; }
inline float Class_AHRS_BMI088::Get_Omega_Y() { return Omega_Y; }
inline float Class_AHRS_BMI088::Get_Omega_Z() { return Omega_Z; }
inline float Class_AHRS_BMI088::Get_World_Omega_Z() { return World_Omega_Z; }
inline float Class_AHRS_BMI088::Get_Yaw_Omega_Clockwise() { return -World_Omega_Z; }
inline float Class_AHRS_BMI088::Get_Continuous_Yaw_Angle() { return Continuous_Yaw_Angle; }
inline bool Class_AHRS_BMI088::Is_Continuous_Yaw_Valid() { return Continuous_Yaw_Valid; }
inline bool Class_AHRS_BMI088::Get_Zero_Rate_Hold_Active() { return Zero_Rate_Hold_Active; }
inline void Class_AHRS_BMI088::Set_Zero_Rate_Update(bool __Enable) { Zero_Rate_Update_Request = __Enable; }
inline int16_t Class_AHRS_BMI088::Get_Raw_Gyro_Z() { return Raw_Gyro_Z; }
inline uint16_t Class_AHRS_BMI088::Get_Calibrate_Count() { return Calibrate_Count; }
inline bool Class_AHRS_BMI088::Get_Sensor_Ready() { return Sensor_Ready; }
inline uint32_t Class_AHRS_BMI088::Get_Spi_Error_Count() { return Spi_Error_Count; }
inline uint32_t Class_AHRS_BMI088::Get_Last_Sample_Tick() { return Last_Sample_Tick; }
inline uint8_t Class_AHRS_BMI088::Get_Accel_Chip_ID() { return Accel_Chip_ID; }
inline uint8_t Class_AHRS_BMI088::Get_Gyro_Chip_ID() { return Gyro_Chip_ID; }
inline uint8_t Class_AHRS_BMI088::Get_Init_Fail_Step() { return Init_Fail_Step; }

inline float Class_AHRS_BMI088::Get_Accelerate_X() { return Accelerate_X; }
inline float Class_AHRS_BMI088::Get_Accelerate_Y() { return Accelerate_Y; }
inline float Class_AHRS_BMI088::Get_Accelerate_Z() { return Accelerate_Z; }

inline float Class_AHRS_BMI088::Get_Angle_Roll() { return Angle_Roll; }
inline float Class_AHRS_BMI088::Get_Angle_Pitch() { return Angle_Pitch; }
inline float Class_AHRS_BMI088::Get_Angle_Yaw() { return Angle_Yaw; }

inline float Class_AHRS_BMI088::Get_Q_0() { return Q_0; }
inline float Class_AHRS_BMI088::Get_Q_1() { return Q_1; }
inline float Class_AHRS_BMI088::Get_Q_2() { return Q_2; }
inline float Class_AHRS_BMI088::Get_Q_3() { return Q_3; }

#endif

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
