/**
 * @file crt_gimbal.h
 * @author yssickjgd (1345578933@qq.com)
 * @brief 云台电控
 * @version 0.1
 * @copyright USTC-RoboWalker (c) 2023
 */

/**
 * @brief 云台陀螺仪对应关系
 *
 * x pitch
 * z yaw
 */

#ifndef CRT_GIMBAL_H
#define CRT_GIMBAL_H

#include "3_Chariot/1_Module/Gimbal/gimbal_test_config.h"
#include "4_Interaction/config/launcher_bench_config.h"

/* 头文件包含 ---- */

#include "3_Chariot/1_Module/Gimbal/Gimbal_Motor/crt_gimbal_motor.h"
#include "2_Device/AHRS/AHRS_BMI088/dvc_ahrs_bmi088.h"
#include "3_Chariot/2_Posture/Posture/crt_posture.h"
#include "2_Device/AHRS/DM_IMU_L1/dvc_dm_imu_l1.h"

/* 外部变量 ------ */

// 俯仰轴重力前馈的实际下发值, A。
extern volatile float Gimbal_Pitch_Gravity_FF;

// pitch 堵转标志（0/1），定义在 crt_gimbal.cpp。
extern volatile uint8_t Gimbal_Pitch_Stall_Flag;

// "上电归位斜坡进行中"标志（跨文件共享）。
// 1 = 交互层正在把目标角以斜坡带回水平，此时目标角允许暂时出操作窗口。
extern volatile uint8_t Gimbal_Pitch_Home_Ramp_Active;

/* 宏定义 -------- */

/* 类型定义 ------ */

/**
 * @brief 云台控制类型
 */
enum Enum_Gimbal_Control_Type
{
    Gimbal_Control_Type_DISABLE = 0,
    Gimbal_Control_Type_ANGLE,
    Gimbal_Control_Type_OMEGA,
};

/**
 * @brief Specialized, 云台类
 */
class Class_Gimbal
{
public:

    // yaw轴电机
    Class_Gimbal_Yaw_Motor_DJI_GM6020 Motor_Yaw;

    // pitch轴电机
    Class_Gimbal_Pitch_Motor_DJI_GM6020 Motor_Pitch;

    void Init();

    // 绑定姿态感知模块（车头基准与底盘反向补偿）。
    void Set_Posture(Class_Posture *__Posture);

    // 绑定云台头 DM-IMU-L1（只读陀螺）。Set_Posture 之后调用。
    void Set_IMU(Class_DM_IMU_L1 *__IMU);

    // ── 云台头 DM-IMU-L1 遥测/状态（1 kHz 解算缓存）──
    // 滤波后传感器系角速度, rad/s（已扣偏置）
    inline float Get_IMU_Gyro_X();
    inline float Get_IMU_Gyro_Y();
    inline float Get_IMU_Gyro_Z();
    // 世界系角速度投影（符号已按参数校准）：
    //   yaw：与云台 yaw 电机同向, rad/s；pitch：抬头为正, rad/s
    inline float Get_IMU_Yaw_Rate();
    inline float Get_IMU_Pitch_Rate();
    // 扣除 Posture 底盘角速度后的相对角速度（电机域，速度环反馈用）, rad/s
    inline float Get_IMU_Yaw_Rate_Rel();
    inline float Get_IMU_Pitch_Rate_Rel();
    // 状态位：bit0 陀螺数据新鲜, bit1 yaw 正在用陀螺反馈, bit2 pitch 正在用陀螺反馈
    inline uint8_t Get_IMU_Active_Flags();
    // 陀螺帧龄 ms（0xFFFF = 从未收到）与计数
    inline uint16_t Get_IMU_Age_Ms();
    inline uint32_t Get_IMU_Gyro_Count();
    inline uint32_t Get_IMU_Bad_Count();

    inline float Get_Now_Yaw_Angle();

    // yaw 的位置误差（目标角 - 实际角）, rad。
    inline float Get_Yaw_Position_Error();

    inline float Get_Now_Pitch_Angle();

    // 云台关节相对底盘的角速度, rad/s（相机刚体运动学用）。
    // yaw 顺时针/向右为正，与 Get_Now_Yaw_Angle() 同向；
    // pitch 抬头为正，与 Get_Now_Pitch_Angle() 同向。
    inline float Get_Now_Yaw_Omega();
    inline float Get_Now_Pitch_Omega();

    // 世界系实际角度：yaw = 电机角 + 底盘偏航角；pitch = 软件俯仰角 + 底盘俯仰角。
    inline float Get_Now_Yaw_World_Angle();
    inline float Get_Now_Pitch_World_Angle();

    // 底盘世界系姿态（来自 Posture，供交互层做目标换算/遥测）。
    inline float Get_Chassis_Yaw_Angle();
    inline float Get_Chassis_Yaw_Rate();
    inline float Get_Chassis_Pitch_Angle();
    inline float Get_Chassis_Pitch_Rate();
    inline uint8_t Get_World_Ready();

    // 当前拍目标角是否按世界系解释（0 = 相对底盘/电机域，如视觉绝对角路径）。
    inline void Set_Yaw_World_Frame(uint8_t __Enable);
    inline void Set_Pitch_World_Frame(uint8_t __Enable);
    inline uint8_t Get_Yaw_World_Active();
    inline uint8_t Get_Pitch_World_Active();

    // pitch 水平零位是否已校准：没校准时俯仰角没有物理意义。
    inline uint8_t Get_Pitch_Level_Ready();

    // yaw 车头基准是否已建立：没建立时"相对车头"的角没有物理意义。
    inline uint8_t Get_Yaw_Heading_Ready();

    // 相对车头的 yaw 角, rad：0 = 枪口指向车头（底盘换算用这个）。
    inline float Get_Yaw_Heading_Angle();

    // 车头在编码器累加角域的位置, rad（复位的目标角）。
    inline float Get_Yaw_Heading_Position();

    // 车头处的单圈绝对角, rad（0 = 未标定）。
    inline float Get_Yaw_Heading_Raw();

    inline float Get_Target_Yaw_Angle();

    inline float Get_Target_Pitch_Angle();

    inline float Get_Target_Yaw_Omega();

    inline float Get_Target_Pitch_Omega();

    // pitch 软件限位（已含零点偏移，单位 rad，软件正方向 = 抬头）。
    inline float Get_Pitch_Min_Limit();

    inline float Get_Pitch_Max_Limit();

    inline void Set_Gimbal_Control_Type(Enum_Gimbal_Control_Type __Gimbal_Control_Type);

    inline void Set_Target_Yaw_Angle(float __Target_Yaw_Angle);

    inline void Set_Target_Pitch_Angle(float __Target_Pitch_Angle);

    inline void Set_Target_Yaw_Omega(float __Target_Yaw_Omega);

    // yaw 惯量前馈参考角速度（世界系指令，不含陀螺补偿）, rad/s
    inline void Set_Target_Yaw_Inertia_Ref_Omega(float __Target_Yaw_Inertia_Ref_Omega);

    inline void Set_Target_Pitch_Omega(float __Target_Pitch_Omega);

    // 告诉云台层"上电归位斜坡进行中"。
    inline void Set_Pitch_Home_Ramp_Active(uint8_t active);

    // 设定归位斜坡这一拍的目标角速率（实际俯仰角域，正 = 抬头）。
    inline void Set_Pitch_Home_Ramp_Rate(float rate);

    void TIM_100ms_Alive_PeriodElapsedCallback();

    void TIM_1ms_Resolution_PeriodElapsedCallback();

    void TIM_1ms_Control_PeriodElapsedCallback();

protected:
    // 初始化相关常量

    // 常量

    // pitch轴最小值
    float Min_Pitch_Angle = GIMBAL_TEST_PITCH_MIN_ANGLE;
    // pitch轴最大值
    float Max_Pitch_Angle = GIMBAL_TEST_PITCH_MAX_ANGLE;

    // pitch 零点偏移, rad。
    float Pitch_Angle_Offset = 0.0f;
    bool Pitch_Angle_Offset_Locked = false;

    // 姿态感知模块：车头基准与底盘反向补偿都在里面。
    Class_Posture *Posture = nullptr;

    // 云台头 DM-IMU-L1（CAN 只读陀螺），为空时所有 IMU 相关量保持 0/无效。
    Class_DM_IMU_L1 *IMU = nullptr;
    // Self_Resolution 每拍缓存的 IMU 解算量
    float IMU_Gyro_X = 0.0f;
    float IMU_Gyro_Y = 0.0f;
    float IMU_Gyro_Z = 0.0f;
    float IMU_Yaw_Rate = 0.0f;
    float IMU_Pitch_Rate = 0.0f;
    float IMU_Yaw_Rate_Rel = 0.0f;
    float IMU_Pitch_Rate_Rel = 0.0f;
    uint8_t IMU_Yaw_Assist = 0U;
    uint8_t IMU_Pitch_Assist = 0U;
    uint8_t IMU_Active_Flags = 0U;

    // 内部变量

    // 读变量

    // yaw轴当前角度
    float Now_Yaw_Angle = 0.0f;
    // pitch 当前实际俯仰角, rad; 相对底盘水平, 水平=0, 抬头为正
    float Now_Pitch_Angle = 0.0f;

    // 写变量

    // 云台状态
    Enum_Gimbal_Control_Type Gimbal_Control_Type = Gimbal_Control_Type_DISABLE;

    // 读写变量

    // yaw轴目标角度
    float Target_Yaw_Angle = 0.0f;
    // pitch轴目标角度
    float Target_Pitch_Angle = 0.0f;

    // yaw轴目标角速度
    float Target_Yaw_Omega = 0.0f;
    // yaw 惯量前馈参考角速度（世界系指令，不含陀螺补偿）, rad/s
    float Target_Yaw_Inertia_Ref_Omega = 0.0f;
    // pitch轴目标角速度
    float Target_Pitch_Omega = 0.0f;

    // pitch 归位斜坡这一拍的目标角速率, rad/s（实际俯仰角域，正 = 抬头）。
    float Pitch_Home_Ramp_Rate = 0.0f;

    // 目标角坐标系标志（1 = Target_*_Angle 是世界系目标；0 = 相对底盘/电机域）。
    uint8_t Yaw_World_Frame = 1U;
    uint8_t Pitch_World_Frame = 1U;

    // 内部函数

    void Self_Resolution();

    void Output();

#if LAUNCHER_BENCH
    // 台架模式：上电 yaw 回车头 / pitch 回水平，随后两轴位置锁定。
    void Bench_Hold_Output();
#endif
};

/* 外部变量 ------ */

/* 函数声明 ------ */

/**
 * @brief 获取yaw轴当前角度
 * @return float yaw轴当前角度
 */
inline float Class_Gimbal::Get_Now_Yaw_Angle()
{
    return (Now_Yaw_Angle);
}

/**
 * @brief yaw 的位置误差（目标角 - 实际角）, rad
 * @return float 位置误差, rad
 */
inline float Class_Gimbal::Get_Yaw_Position_Error()
{
    if (Get_Yaw_World_Active() != 0U)
    {
        return (Target_Yaw_Angle - (Now_Yaw_Angle + Posture->Get_Chassis_Yaw_Angle()));
    }
    return (Target_Yaw_Angle - Now_Yaw_Angle);
}

/**
 * @brief 获取pitch轴当前角度
 * @return float pitch轴当前角度
 */
inline float Class_Gimbal::Get_Now_Pitch_Angle()
{
    return (Now_Pitch_Angle);
}

/**
 * @brief 云台相对底盘的 yaw 角速度, rad/s（向右/顺时针为正）
 */
inline float Class_Gimbal::Get_Now_Yaw_Omega()
{
    return (Motor_Yaw.Get_Speed_Feedback());
}

/**
 * @brief 云台俯仰角速度, rad/s（抬头为正）
 *
 * Now_Pitch_Angle = -Motor_Pitch.Get_Now_Angle_Filtered() - offset，
 * 编码器速度反馈与电机角同号，所以取负才是抬头为正。
 */
inline float Class_Gimbal::Get_Now_Pitch_Omega()
{
    return (-Motor_Pitch.Get_Speed_Feedback());
}

/**
 * @brief 世界系实际 yaw 角：yaw 世界系锁定可用时含底盘偏航角，否则退化为相对角
 * @return float 世界系 yaw 角, rad（与 Target_Yaw_Angle 世界域同坐标）
 */
inline float Class_Gimbal::Get_Now_Yaw_World_Angle()
{
    const bool world_valid = (GIMBAL_TEST_YAW_WORLD_HOLD_ENABLE != 0) &&
                             (Posture != nullptr) &&
                             (Posture->Get_World_Ready() != 0U);
    return (Now_Yaw_Angle + (world_valid ? Posture->Get_Chassis_Yaw_Angle() : 0.0f));
}

/**
 * @brief 世界系实际 pitch 角：世界系锁定可用时含底盘俯仰角，否则退化为相对角
 * @return float 世界系仰角, rad（抬头为正）
 */
inline float Class_Gimbal::Get_Now_Pitch_World_Angle()
{
    const bool world_valid = (GIMBAL_TEST_PITCH_WORLD_HOLD_ENABLE != 0) &&
                             (Posture != nullptr) &&
                             (Posture->Get_World_Ready() != 0U);
    return (Now_Pitch_Angle + (world_valid ? Posture->Get_Chassis_Pitch_Angle() : 0.0f));
}

inline float Class_Gimbal::Get_Chassis_Yaw_Angle()
{
    return ((Posture != nullptr) ? Posture->Get_Chassis_Yaw_Angle() : 0.0f);
}

inline float Class_Gimbal::Get_Chassis_Yaw_Rate()
{
    return ((Posture != nullptr) ? Posture->Get_Chassis_Yaw_Rate() : 0.0f);
}

inline float Class_Gimbal::Get_Chassis_Pitch_Angle()
{
    return ((Posture != nullptr) ? Posture->Get_Chassis_Pitch_Angle() : 0.0f);
}

inline float Class_Gimbal::Get_Chassis_Pitch_Rate()
{
    return ((Posture != nullptr) ? Posture->Get_Chassis_Pitch_Rate() : 0.0f);
}

inline uint8_t Class_Gimbal::Get_World_Ready()
{
    return ((Posture != nullptr) ? Posture->Get_World_Ready() : 0U);
}

inline void Class_Gimbal::Set_Yaw_World_Frame(uint8_t __Enable)
{
    Yaw_World_Frame = (__Enable != 0U) ? 1U : 0U;
}

inline void Class_Gimbal::Set_Pitch_World_Frame(uint8_t __Enable)
{
    Pitch_World_Frame = (__Enable != 0U) ? 1U : 0U;
}

inline uint8_t Class_Gimbal::Get_Yaw_World_Active()
{
    const bool enabled = (GIMBAL_TEST_YAW_WORLD_HOLD_ENABLE != 0) && (Yaw_World_Frame != 0U);
    return ((enabled && (Posture != nullptr) && (Posture->Get_World_Ready() != 0U)) ? 1U : 0U);
}

inline uint8_t Class_Gimbal::Get_Pitch_World_Active()
{
    const bool enabled = (GIMBAL_TEST_PITCH_WORLD_HOLD_ENABLE != 0) && (Pitch_World_Frame != 0U);
    return ((enabled && (Posture != nullptr) && (Posture->Get_World_Ready() != 0U)) ? 1U : 0U);
}

/**
 * @brief pitch 零点基准是否已锁存
 * @return uint8_t 1 = 已校准（俯仰角有物理意义）, 0 = 未校准
 */
inline uint8_t Class_Gimbal::Get_Pitch_Level_Ready()
{
    return (Pitch_Angle_Offset_Locked ? 1U : 0U);
}

/**
 * @brief yaw 车头基准是否已建立
 * @return uint8_t 1 = 已建立, 0 = 未建立
 */
/**
 * @brief 绑定姿态感知模块
 * @param __Posture 姿态感知模块
 */
inline void Class_Gimbal::Set_Posture(Class_Posture *__Posture)
{
    Posture = __Posture;
}

/**
 * @brief yaw 车头基准是否已建立
 * @return uint8_t 1 = 已建立, 0 = 未建立
 */
inline uint8_t Class_Gimbal::Get_Yaw_Heading_Ready()
{
    return ((Posture != nullptr) ? Posture->Get_Heading_Ready() : 0U);
}

/**
 * @brief 相对车头的 yaw 角
 * @return float 0 = 枪口指向车头, rad
 */
inline float Class_Gimbal::Get_Yaw_Heading_Angle()
{
    return ((Posture != nullptr) ? Posture->Get_Heading_Angle() : Now_Yaw_Angle);
}

/**
 * @brief 车头在编码器累加角域的位置
 * @return float 车头处的编码器累加角, rad
 */
inline float Class_Gimbal::Get_Yaw_Heading_Position()
{
    return ((Posture != nullptr) ? Posture->Get_Heading_Position() : 0.0f);
}

/**
 * @brief 车头处的单圈绝对角
 * @return float rad（0 = 未标定）
 */
inline float Class_Gimbal::Get_Yaw_Heading_Raw()
{
    return ((Posture != nullptr) ? Posture->Get_Heading_Raw() : 0.0f);
}

/**
 * @brief 获取yaw轴目标角度
 * @return float yaw轴目标角度
 */
inline float Class_Gimbal::Get_Target_Yaw_Angle()
{
    return (Target_Yaw_Angle);
}

/**
 * @brief 获取pitch轴目标角度
 * @return float pitch轴目标角度
 */
inline float Class_Gimbal::Get_Target_Pitch_Angle()
{
    return (Target_Pitch_Angle);
}

/**
 * @brief 获取yaw轴目标角速度
 * @return float yaw轴目标角速度
 */
inline float Class_Gimbal::Get_Target_Yaw_Omega()
{
    return (Target_Yaw_Omega);
}

/**
 * @brief 获取pitch轴目标角速度
 * @return float pitch轴目标角速度
 */
inline float Class_Gimbal::Get_Target_Pitch_Omega()
{
    return (Target_Pitch_Omega);
}

/**
 * @brief 获取pitch轴软件限位下限（含零点偏移）
 * @return float pitch轴最小角, rad
 */
inline float Class_Gimbal::Get_Pitch_Min_Limit()
{
    return (Min_Pitch_Angle);
}

/**
 * @brief 获取pitch轴软件限位上限（含零点偏移）
 * @return float pitch轴最大角, rad
 */
inline float Class_Gimbal::Get_Pitch_Max_Limit()
{
    return (Max_Pitch_Angle);
}

/**
 * @brief 设定云台状态
 * @param __Gimbal_Control_Type 云台状态
 */
inline void Class_Gimbal::Set_Gimbal_Control_Type(Enum_Gimbal_Control_Type __Gimbal_Control_Type)
{
    Gimbal_Control_Type = __Gimbal_Control_Type;
}

/**
 * @brief 设定"上电归位斜坡进行中"标志
 *
 * 斜坡期间目标角允许暂时超出操作窗口 —— 否则"从窗口外走回水平"
 * 这条路径会被墙堵死。
 */
inline void Class_Gimbal::Set_Pitch_Home_Ramp_Active(uint8_t active)
{
    Gimbal_Pitch_Home_Ramp_Active = (active != 0U) ? 1U : 0U;
}

/**
 * @brief 设定归位斜坡这一拍的目标角速率
 *
 * 位置环是纯 P：跟一个匀速移动的目标之间会差一个 v/Kp 的稳态滞后。
 * 把斜坡自己的速率当前馈进速度环，位置误差就不再累积。
 */
inline void Class_Gimbal::Set_Pitch_Home_Ramp_Rate(float rate)
{
    Pitch_Home_Ramp_Rate = rate;
}

/**
 * @brief 设定yaw轴角度
 * @param __Target_Yaw_Angle yaw轴角度
 */
inline void Class_Gimbal::Set_Target_Yaw_Angle(float __Target_Yaw_Angle)
{
    Target_Yaw_Angle = __Target_Yaw_Angle;
}

/**
 * @brief 设定pitch轴角度
 * @param __Target_Pitch_Angle pitch轴角度
 */
inline void Class_Gimbal::Set_Target_Pitch_Angle(float __Target_Pitch_Angle)
{
    Target_Pitch_Angle = __Target_Pitch_Angle;
}

/**
 * @brief 设定yaw轴角速度
 * @param __Target_Yaw_Omega yaw轴角速度
 */
inline void Class_Gimbal::Set_Target_Yaw_Omega(float __Target_Yaw_Omega)
{
    Target_Yaw_Omega = __Target_Yaw_Omega;
}

/**
 * @brief 设定yaw轴惯量前馈参考角速度（世界系指令，不含陀螺补偿）
 * @param __Target_Yaw_Inertia_Ref_Omega yaw 世界系指令角速度, rad/s
 */
inline void Class_Gimbal::Set_Target_Yaw_Inertia_Ref_Omega(float __Target_Yaw_Inertia_Ref_Omega)
{
    Target_Yaw_Inertia_Ref_Omega = __Target_Yaw_Inertia_Ref_Omega;
}

/**
 * @brief 设定pitch轴角速度
 * @param __Target_Pitch_Omega pitch轴角速度
 */
inline void Class_Gimbal::Set_Target_Pitch_Omega(float __Target_Pitch_Omega)
{
    Target_Pitch_Omega = __Target_Pitch_Omega;
}

/**
 * @brief 绑定云台头 DM-IMU-L1
 * @param __IMU 陀螺驱动单例
 */
inline void Class_Gimbal::Set_IMU(Class_DM_IMU_L1 *__IMU)
{
    IMU = __IMU;
}

inline float Class_Gimbal::Get_IMU_Gyro_X() { return IMU_Gyro_X; }
inline float Class_Gimbal::Get_IMU_Gyro_Y() { return IMU_Gyro_Y; }
inline float Class_Gimbal::Get_IMU_Gyro_Z() { return IMU_Gyro_Z; }
inline float Class_Gimbal::Get_IMU_Yaw_Rate() { return IMU_Yaw_Rate; }
inline float Class_Gimbal::Get_IMU_Pitch_Rate() { return IMU_Pitch_Rate; }
inline float Class_Gimbal::Get_IMU_Yaw_Rate_Rel() { return IMU_Yaw_Rate_Rel; }
inline float Class_Gimbal::Get_IMU_Pitch_Rate_Rel() { return IMU_Pitch_Rate_Rel; }
inline uint8_t Class_Gimbal::Get_IMU_Active_Flags() { return IMU_Active_Flags; }
inline uint16_t Class_Gimbal::Get_IMU_Age_Ms()
{
    return ((IMU != nullptr) ? IMU->Get_Age_Ms() : (uint16_t)DM_IMU_L1_AGE_INVALID);
}
inline uint32_t Class_Gimbal::Get_IMU_Gyro_Count()
{
    return ((IMU != nullptr) ? IMU->Get_Gyro_Count() : 0U);
}
inline uint32_t Class_Gimbal::Get_IMU_Bad_Count()
{
    return ((IMU != nullptr) ? IMU->Get_Bad_Count() : 0U);
}

#endif

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
