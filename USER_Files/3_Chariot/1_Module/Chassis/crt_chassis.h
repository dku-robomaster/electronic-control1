/**
 * @file crt_chassis.h
 * @author yssickjgd (1345578933@qq.com)
 * @brief 底盘电控 — 麦轮版 (基于 yssickjgd 1.2 舵轮底盘改造)
 * @version 2.0
 * @date 2023-08-29 0.1 23赛季定稿
 * @date 2023-11-19 1.1 修改为四轮底盘
 * @date 2024-01-17 1.2 新增速度规划等算法, 将各个算法解耦合
 * @date 2026-08-22 2.0 改造为四轮麦克纳姆轮底盘, 删除所有舵向电机
 *
 * @copyright USTC-RoboWalker (c) 2023-2026
 *
 */

/**
 * @brief 轮组编号 (麦轮, X 型布局)
 * 俯视车头朝上, +X 车右, +Y 车头, +Z 朝上, 角度从 +X 向 +Y 逆时针为正:
 *   左前 wheel[2] (0x201)    右前 wheel[3] (0x202)
 *   左后 wheel[1] (0x204)    右后 wheel[0] (0x203)
 *
 * 轮型 (按俯视图里直接看到的辊子): A 轮为 "\" (右后、左前), B 轮为 "/" (左后、右前)。
 * 接地面看到的是辊子的另一侧: A 轮的有效推力沿右前45°/左后225°, 前进取右前45°;
 * B 轮的有效推力沿左前135°/右后315°, 前进取左前135°。
 * A、B 是手性相反的两种轮子, 所以同样是前进, 两者的横向分力相反、纵向分力同向。
 *
 * 轮组与实车接线 (以 CAN ID 为准):
 *   wheel[0] = 0x203 = 右后   wheel[1] = 0x204 = 左后
 *   wheel[2] = 0x201 = 左前   wheel[3] = 0x202 = 右前
 *
 * Wheel_Position_Angle 是轮心在实车坐标系里的真实方位角。
 * Wheel_Azimuth 是【电机原始正转/反馈为正】时该轮的有效推力方向, 不是单纯按轮型填的
 * 物理前进方向: 原 Wheel_Direction 已删除, 它给左后、左前两个电机反过一次极性,
 * 现在把这个 -1 折进这两轮的 Azimuth (+180°)。因此四轮的 sin(Azimuth - Position) 都为 +1,
 * 对应逆时针自转时四轮原始电流同为正; 前进时原始电流符号为 [+, -, -, +]。
 */

#ifndef CRT_CHASSIS_H
#define CRT_CHASSIS_H

/* Includes ------------------------------------------------------------------*/

#include "2_Device/AHRS/AHRS_BMI088/dvc_ahrs_bmi088.h"
#include "2_Device/Motor/dvc_motor_dji.h"
#include "2_Device/Referee/dvc_referee.h"
#include "1_Middleware/2_Algorithm/Slope/alg_slope.h"
#include "params_generated.h"

/* Exported macros -----------------------------------------------------------*/

/* Exported types ------------------------------------------------------------*/

/**
 * @brief 底盘控制类型
 *
 */
enum Enum_Chassis_Control_Type
{
    Chassis_Control_Type_DISABLE = 0,
    Chassis_Control_Type_NORMAL,
};

/**
 * @brief Specialized, 麦轮底盘类
 *
 */
class Class_Chassis
{
public:

    // 四轮独立轮速 PID: 目标为逆解算出的各轮目标角速度, 反馈为该轮编码器实测角速度,
    // 输出为该轮轮端力矩指令 N·m, Dynamics 再除以力矩常数得到电流。
    Class_PID PID_Wheel[4];

    // 整车上层力矩修正环：轮速 PID 始终作为最内层速度环运行。
    Class_PID PID_YawRate;
    Class_PID PID_Translation_X;
    Class_PID PID_Translation_Y;

    // 底盘陀螺仪
    Class_AHRS_BMI088 *AHRS_Chassis;

    // 轮向电机 (C620 × 4)
    Class_Motor_DJI_C620 Motor_Wheel[4];

    void Init();

    inline float Get_Wheel_Factor();

    // 本拍实际使用的功率上限, W（能量外环修正后的上限，或离线固定120W）。
    inline float Get_Power_Budget();

    inline float Get_Now_Velocity_X();

    inline float Get_Now_Velocity_Y();

    inline float Get_Now_AHRS_Omega();

    // 连续展开的陀螺偏航角, rad（执行器正方向为正, 上电后从初始读数开始累加, 过±π不跳变）。
    inline float Get_Gyro_Yaw_Angle();

    // 上面的陀螺偏航角是否有效（AHRS 已就绪并至少采到一帧）。
    inline bool Is_Gyro_Yaw_Angle_Valid();

    inline float Get_Angle_Pitch();

    inline float Get_Angle_Roll();

    inline float Get_Slope_Direction_X();

    inline float Get_Slope_Direction_Y();

    inline float Get_Slope_Direction_Z();

    inline Enum_Chassis_Control_Type Get_Chassis_Control_Type();

    inline float Get_Target_Velocity_X();

    inline float Get_Target_Velocity_Y();

    inline float Get_Target_Omega();

    // 逆解算后的各轮目标角速度, rad/s（index 同 Motor_Wheel：0右后 1左后 2左前 3右前）
    inline float Get_Target_Wheel_Omega(int index);

    // 斜坡后真正进逆解的自转角速度目标, rad/s。
    inline float Get_Effective_Target_Omega();

    // 本拍上层速度环叠加到第 index 个轮速 PID 上的力矩修正, N·m。
    inline float Get_Outer_Loop_Torque(int index);

    inline void Set_Power_Limit_Max(float __Power_Limit_Max);

    inline void Set_Chassis_Control_Type(Enum_Chassis_Control_Type __Chassis_Control_Type);

    inline void Set_Target_Velocity_X(float __Target_Velocity_X);

    inline void Set_Target_Velocity_Y(float __Target_Velocity_Y);

    inline void Set_Target_Omega(float __Target_Omega);

    // 交互层本拍把操作系转到车体系所用的实际参考角（含角速度提前量）。
    // 小陀螺平动外环必须用同一个角做逆变换，避免两边航向零位不同。
    inline void Set_Reference_Yaw(float __Reference_Yaw);
    inline float Get_Reference_Yaw();

    void TIM_100ms_Alive_PeriodElapsedCallback();

    void TIM_2ms_Resolution_PeriodElapsedCallback();

    void TIM_2ms_Control_PeriodElapsedCallback();

protected:
    // 初始化相关常量

    // 常量

    // 轮组半径
    const float Wheel_Radius = Params::chassis_wheel_radius;
    // 轮距中心长度
    const float Wheel_To_Core_Distance[4] = {Params::chassis_wheel_to_core_distance[0],
                                             Params::chassis_wheel_to_core_distance[1],
                                             Params::chassis_wheel_to_core_distance[2],
                                             Params::chassis_wheel_to_core_distance[3]};
    // 轮心位置角 (实车坐标: +X 车右, +Y 车头; 从 +X 向 +Y 逆时针为正)
    // 参数在 params.yaml: chassis.wheel_position_angle[0..3], 下标即 wheel[i]
    const float Wheel_Position_Angle[4] = {
        Params::chassis_wheel_position_angle[0],   // wheel[0] 0x203 右后 315°
        Params::chassis_wheel_position_angle[1],   // wheel[1] 0x204 左后 225°
        Params::chassis_wheel_position_angle[2],   // wheel[2] 0x201 左前 135°
        Params::chassis_wheel_position_angle[3]};  // wheel[3] 0x202 右前 45°

    // 电机原始正转时的有效推力方向角, rad（params.yaml: chassis.wheel_azimuth[0..3]）
    // 左后、左前已把原 Wheel_Direction 的 -1 折算成 +180°
    const float Wheel_Azimuth[4] = {
        Params::chassis_wheel_azimuth[0],   // wheel[0] 0x203 右后 A: 45°
        Params::chassis_wheel_azimuth[1],   // wheel[1] 0x204 左后 B: 315° (物理前进135°+180°)
        Params::chassis_wheel_azimuth[2],   // wheel[2] 0x201 左前 A: 225° (物理前进45°+180°)
        Params::chassis_wheel_azimuth[3]};  // wheel[3] 0x202 右前 B: 135°

    // 重心高度
    const float Center_Height = Params::chassis_center_height;

    // 内部变量

    // 轮向电机角速度目标值
    float Target_Wheel_Omega[4];
    // 轮向电机电流目标值
    float Target_Wheel_Current[4];
    // 上一次输出的电流指令, 用于斜率限制 (必须持久保存, 不能是局部变量)
    float Last_Target_Wheel_Current[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    // 上一拍各轮目标转速的符号; 目标过零或换向时清该轮 PID 积分。
    int32_t Wheel_PID_Sign[4] = {0, 0, 0, 0};
    // 进入零指令刹停前最后一拍是不是纯平移: 平移和旋转的刹停强度分开调。
    bool Stop_Brake_Use_Translation = false;
    // 进入零指令刹停前的运动状态：1=纯平移，2=纯旋转，3=小陀螺(旋转+平移)。
    int32_t Stop_Brake_Mode = 0;
    // 刹停保持期间轮速与 AHRS 横摆角速度同时静默的连续拍数；达到门限才释放制动。
    uint16_t Stop_Brake_Quiet_Ticks = 0U;
    // 已完成一次停稳并释放制动；轮速未重新超过 rearm 门限前不再重新施加高增益刹车。
    bool Stop_Brake_Latched = false;
    // 本次纯平移刹停已到低速断流点；一旦锁存，轮速再弹过断流点也不重新施加反向电流。
    bool Translation_Brake_Cutoff_Latched = false;
    // 纯平移直线航向保持：进入纯平移时锁存连续航向(顺时针为正), 刹停期间沿用同一参考。
    bool Straight_Heading_Valid = false;
    float Straight_Heading_Radian = 0.0f;
    // 完整停稳后保留航向参考的连续拍数(2 ms/拍)，供快速反向起步继续回正；超时才允许重锁。
    uint16_t Straight_Heading_Stop_Ticks = 0U;
    // 最近一次纯平移是否为纵向直行(前进或倒车)。直线刹停的防抱死分配和强横摆环只读它。
    bool Stop_Brake_Longitudinal = false;
    float Dynamic_Resistance_Wheel_Current[4] = {Params::chassis_dynamic_resistance[0],
                                                 Params::chassis_dynamic_resistance[1],
                                                 Params::chassis_dynamic_resistance[2],
                                                 Params::chassis_dynamic_resistance[3]};
    // 轮向电机摩擦阻力连续化的角速度阈值（params.yaml: chassis.wheel_resistance_omega_threshold）
    float Wheel_Resistance_Omega_Threshold = Params::chassis_wheel_resistance_omega_threshold;
    // 读变量

    // 轮向电机功率因数
    float Wheel_Factor = 0.0f;

    // 当前功率预算，仅用于诊断；正常控制直接以 Power_Limit_Max 为上限。
    float Power_Budget = 0.0f;

    // 当前速度X
    float Now_Velocity_X = 0.0f;
    // 当前速度Y
    float Now_Velocity_Y = 0.0f;

    // 底盘相对Odom角度
    float Angle_Pitch = 0.0f;
    float Angle_Roll = 0.0f;

    // 底盘坐标(+X 右, +Y 前, +Z 上)里竖直向上的方向向量(斜坡法向)。
    // 与重力方向相反; 水平静止时 (0,0,1)。目前用于 Dynamics 的斜坡重力前馈。
    float Slope_Direction_X = 0.0f;
    float Slope_Direction_Y = 0.0f;
    float Slope_Direction_Z = 1.0f;

    // 写变量

    // 功率限制上限（params.yaml: chassis.power_limit_max）
    // 裁判系统在线时会被 ita_chassis_control 覆盖成裁判下发的值
    float Power_Limit_Max = Params::chassis_power_limit_max;

    // 读写变量

    // 底盘控制方法
    Enum_Chassis_Control_Type Chassis_Control_Type = Chassis_Control_Type_DISABLE;

    // 目标速度X
    float Target_Velocity_X = 0.0f;
    // 目标速度Y
    float Target_Velocity_Y = 0.0f;
    
    // 目标角速度
    float Target_Omega = 0.0f;

    //平滑后速度
    float Target_Velocity_X_Smooth = 0.0f;
    float Target_Velocity_Y_Smooth = 0.0f;
    float Target_Omega_Smooth = 0.0f;
    // 操作系（前/右）平动平滑目标。斜坡在操作系里做，再按 Reference_Yaw 旋转成
    // 上面两个内部底盘系分量；小陀螺时参考角连续变化，逐轴限速仍能保持目标方向。
    float Target_Velocity_Forward_Smooth = 0.0f;
    float Target_Velocity_Right_Smooth = 0.0f;
    // 目标反向时，在平滑目标追上新的反向目标前一直用大步长（减速步长）加速，
    // 缩短换向等待（同步自 session-33ee7b57）。
    bool Reverse_Boost_Forward = false;
    bool Reverse_Boost_Right = false;
    bool Reverse_Boost_Omega = false;

    // 斜坡后送逆解的旋转目标。
    float Effective_Target_Omega = 0.0f;
    // 两个外环各自的四轮力矩修正（每轮 N·m），分别缩放后再叠加。
    float Yaw_Loop_Torque[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    float Translation_Loop_Torque[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    // 纯旋转时平动反馈死区后的低通状态。
    float Translation_Fb_Filt_X = 0.0f;
    float Translation_Fb_Filt_Y = 0.0f;
    float Reference_Yaw = 0.0f;
    int32_t Outer_Loop_Mode = 0;
    // 四轮编码器确认静止且无操作指令的连续 100 ms 计数，用于放行 IMU 三轴在线零偏更新。
    uint16_t Stationary_Gyro_Ticks = 0U;

    // 内部函数

    void Self_Resolution();

    void Kinematics_Inverse_Resolution();

    void Output_To_Dynamics();

    void Output_To_Motor();
    
    void Velocity_Ramp_Update();

    void Outer_Loop_Torque_Update();

    void _Power_Limit_Control();

    void _Stationary_Gyro_Bias_Update();

    // 用四轮请求电流乘 k 后代入各自功率模型，求使总功率等于目标的公共缩放系数 k∈[0,1]。
    float __Calculate_Power_Scale(float power_target);
};

/* Exported variables --------------------------------------------------------*/

/* Exported function declarations --------------------------------------------*/

/**
 * @brief 获取轮向电机功率因数
 *
 * @return float 轮向电机功率因数
 */
inline float Class_Chassis::Get_Wheel_Factor()
{
    return (Wheel_Factor);
}

inline float Class_Chassis::Get_Power_Budget()
{
    return (Power_Budget);
}

/**
 * @brief 获取当前速度X
 *
 * @return float 当前速度X
 */
inline float Class_Chassis::Get_Now_Velocity_X()
{
    return (Now_Velocity_X);
}

/**
 * @brief 获取当前速度Y
 *
 * @return float 当前速度Y
 */
inline float Class_Chassis::Get_Now_Velocity_Y()
{
    return (Now_Velocity_Y);
}

/**
 * @brief 获取底盘绕世界竖直轴的自转角速度, rad/s（零速保持期间为 0）
 * 由 AHRS 将完整三轴陀螺投影到世界竖直轴，再取反匹配执行器顺时针为正的约定。
 * 板子倾斜时不能直接取机体系 Omega_Z，否则会漏掉俯仰/横滚轴投影分量。
 *
 * @return float 当前角速度, rad/s, 顺时针为正(执行器正转方向)
 */
inline float Class_Chassis::Get_Now_AHRS_Omega()
{
    if (AHRS_Chassis == nullptr ||
        AHRS_Chassis->Get_Status() != AHRS_BMI088_Status_ENABLE)
    {
        return 0.0f;   // 陀螺仪未就绪: 没有可信角速度, 不给旧值/伪造值
    }
    return (AHRS_Chassis->Get_Yaw_Omega_Clockwise());
}

inline float Class_Chassis::Get_Gyro_Yaw_Angle()
{
    return ((AHRS_Chassis != nullptr) ? AHRS_Chassis->Get_Continuous_Yaw_Angle() : 0.0f);
}

inline bool Class_Chassis::Is_Gyro_Yaw_Angle_Valid()
{
    return ((AHRS_Chassis != nullptr) && AHRS_Chassis->Is_Continuous_Yaw_Valid());
}

/**
 * @brief 获取底盘相对Odom角度
 *
 * @return float 底盘相对Odom角度
 */
inline float Class_Chassis::Get_Angle_Pitch()
{
    return (Angle_Pitch);
}

/**
 * @brief 获取底盘相对Odom角度
 *
 * @return float 底盘相对Odom角度
 */
inline float Class_Chassis::Get_Angle_Roll()
{
    return (Angle_Roll);
}

/**
 * @brief 获取斜坡法向量在底盘方向向量
 *
 * @return float 斜坡法向量在底盘方向向量
 */
inline float Class_Chassis::Get_Slope_Direction_X()
{
    return (Slope_Direction_X);
}

/**
 * @brief 获取斜坡法向量在底盘方向向量
 *
 * @return float 斜坡法向量在底盘方向向量
 */
inline float Class_Chassis::Get_Slope_Direction_Y()
{
    return (Slope_Direction_Y);
}

/**
 * @brief 获取斜坡法向量在底盘方向向量
 *
 * @return float 斜坡法向量在底盘方向向量
 */
inline float Class_Chassis::Get_Slope_Direction_Z()
{
    return (Slope_Direction_Z);
}

/**
 * @brief 获取底盘控制方法
 *
 * @return Enum_Chassis_Control_Type 底盘控制方法
 */
inline Enum_Chassis_Control_Type Class_Chassis::Get_Chassis_Control_Type()
{
    return (Chassis_Control_Type);
}

/**
 * @brief 获取目标速度X
 *
 * @return float 目标速度X
 */
inline float Class_Chassis::Get_Target_Velocity_X()
{
    return (Target_Velocity_X);
}

/**
 * @brief 获取目标速度Y
 *
 * @return float 目标速度Y
 */
inline float Class_Chassis::Get_Target_Velocity_Y()
{
    return (Target_Velocity_Y);
}

/**
 * @brief 获取目标速度方向
 *
 * @return float 目标速度方向
 */
inline float Class_Chassis::Get_Target_Omega()
{
    return (Target_Omega);
}

inline float Class_Chassis::Get_Target_Wheel_Omega(int index)
{
    if (index < 0 || index > 3)
    {
        return 0.0f;
    }
    return (Target_Wheel_Omega[index]);
}

inline float Class_Chassis::Get_Effective_Target_Omega()
{
    return (Effective_Target_Omega);
}

inline float Class_Chassis::Get_Outer_Loop_Torque(int index)
{
    if (index < 0 || index > 3)
    {
        return 0.0f;
    }
    return (Yaw_Loop_Torque[index] + Translation_Loop_Torque[index]);
}

inline void Class_Chassis::Set_Reference_Yaw(float __Reference_Yaw)
{
    Reference_Yaw = __Reference_Yaw;
}

inline float Class_Chassis::Get_Reference_Yaw()
{
    return (Reference_Yaw);
}

/**
 * @brief 设定功率控制上限
 *
 * @return __Power_Limit_Max 功率控制上限
 */
inline void Class_Chassis::Set_Power_Limit_Max(float __Power_Limit_Max)
{
    Power_Limit_Max = __Power_Limit_Max;
}

/**
 * @brief 设定底盘控制方法
 *
 * @param __Chassis_Control_Type 底盘控制方法
 */
inline void Class_Chassis::Set_Chassis_Control_Type(Enum_Chassis_Control_Type __Chassis_Control_Type)
{
    Chassis_Control_Type = __Chassis_Control_Type;
}

/**
 * @brief 设定目标速度X
 *
 * @param __Target_Velocity_X 目标速度X
 */
inline void Class_Chassis::Set_Target_Velocity_X(float __Target_Velocity_X)
{
    Target_Velocity_X = __Target_Velocity_X;
}

/**
 * @brief 设定目标速度Y
 *
 * @param __Target_Velocity_Y 目标速度Y
 */
inline void Class_Chassis::Set_Target_Velocity_Y(float __Target_Velocity_Y)
{
    Target_Velocity_Y = __Target_Velocity_Y;
}

/**
 * @brief 设定目标角速度
 *
 * @param __Target_Omega 目标角速度
 */
inline void Class_Chassis::Set_Target_Omega(float __Target_Omega)
{
    Target_Omega = __Target_Omega;
}

#endif

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
