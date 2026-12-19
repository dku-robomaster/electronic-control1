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

    // 底盘速度值PID (输出沿 X 方向的力)
    Class_PID PID_Velocity_X;

    // 底盘速度方向PID (输出沿 Y 方向的力)
    Class_PID PID_Velocity_Y;

    // 底盘角速度PID (输出扭矩)
    Class_PID PID_Omega;

    // 底盘陀螺仪
    Class_AHRS_BMI088 *AHRS_Chassis;

    // 轮向电机 (C620 × 4)
    Class_Motor_DJI_C620 Motor_Wheel[4];

    void Init();

    inline float Get_Now_Motor_Power();

    inline float Get_Now_Wheel_Motor_Power();

    inline float Get_Wheel_Factor();

    inline float Get_Now_Velocity_X();

    inline float Get_Now_Velocity_Y();

    inline float Get_Now_Omega();

    inline float Get_Now_AHRS_Omega();

    inline float Get_Angle_Pitch();

    inline float Get_Angle_Roll();

    inline float Get_Slope_Direction_X();

    inline float Get_Slope_Direction_Y();

    inline float Get_Slope_Direction_Z();

    inline Enum_Chassis_Control_Type Get_Chassis_Control_Type();

    inline float Get_Target_Velocity_X();

    inline float Get_Target_Velocity_Y();

    inline float Get_Target_Omega();

    inline void Set_Power_Limit_Max(float __Power_Limit_Max);

    inline void Set_Chassis_Control_Type(Enum_Chassis_Control_Type __Chassis_Control_Type);

    inline void Set_Target_Velocity_X(float __Target_Velocity_X);

    inline void Set_Target_Velocity_Y(float __Target_Velocity_Y);

    inline void Set_Target_Omega(float __Target_Omega);

    void TIM_100ms_Alive_PeriodElapsedCallback();

    void TIM_2ms_Resolution_PeriodElapsedCallback();

    void TIM_2ms_Control_PeriodElapsedCallback();

protected:
    // 初始化相关常量

    // 常量

    // 轮组半径
    const float Wheel_Radius = Params::chassis_wheel_radius;
    // 轮距中心长度
    const float Wheel_To_Core_Distance[4] = {Params::chassis_wheel_to_core_distance_0,
                                             Params::chassis_wheel_to_core_distance_1,
                                             Params::chassis_wheel_to_core_distance_2,
                                             Params::chassis_wheel_to_core_distance_3};
    // 轮心位置角 (实车坐标: +X 车右, +Y 车头; 从 +X 向 +Y 逆时针为正)
    // 参数在 params.yaml: chassis.wheel_position_angle_0..3, 下标即 wheel[i]
    const float Wheel_Position_Angle[4] = {
        Params::chassis_wheel_position_angle_0,   // wheel[0] 0x203 右后 315°
        Params::chassis_wheel_position_angle_1,   // wheel[1] 0x204 左后 225°
        Params::chassis_wheel_position_angle_2,   // wheel[2] 0x201 左前 135°
        Params::chassis_wheel_position_angle_3};  // wheel[3] 0x202 右前 45°

    // 电机原始正转时的有效推力方向角, rad（params.yaml: chassis.wheel_azimuth_0..3）
    // 左后、左前已把原 Wheel_Direction 的 -1 折算成 +180°
    const float Wheel_Azimuth[4] = {
        Params::chassis_wheel_azimuth_0,   // wheel[0] 0x203 右后 A: 45°
        Params::chassis_wheel_azimuth_1,   // wheel[1] 0x204 左后 B: 315° (物理前进135°+180°)
        Params::chassis_wheel_azimuth_2,   // wheel[2] 0x201 左前 A: 225° (物理前进45°+180°)
        Params::chassis_wheel_azimuth_3};  // wheel[3] 0x202 右前 B: 135°

    // 重心高度
    const float Center_Height = Params::chassis_center_height;

    // 内部变量

    // 轮向电机角速度目标值
    float Target_Wheel_Omega[4];
    // 轮向电机电流目标值
    float Target_Wheel_Current[4];
    // 上一次输出的电流指令, 用于斜率限制 (必须持久保存, 不能是局部变量)
    float Last_Target_Wheel_Current[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    // 四轮轮速误差积分修正 (A, 已是电流域). 误差先换成沿该轮目标转向的“前进进度”,
    // 再减去四轮平均进度, 只积分相对快/慢部分; 输出乘目标转向符号加回该轮电流。
    // 每个轮子独立保存状态: 慢轮沿目标方向加驱动电流, 快轮产生反向制动电流。
    float Wheel_Speed_Trim_Integral[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    // 上一拍目标轮速符号, 用于零速/换向时清零积分, 防止旧方向的偏置拖到新方向。
    int32_t Wheel_Speed_Trim_Sign[4] = {0, 0, 0, 0};
    // 纯平移时抑制累积偏航的角速度误差积分 (A, 已折成偏航电流指令)。
    // 只在 Target_Omega≈0 且平移目标非零时积分; 旋转、失能、零指令停车时清零。
    float Translation_Yaw_Integral = 0.0f;
    // 进入零指令刹停前最后一拍是不是纯平移: 平移和旋转的刹停强度分开调。
    bool Stop_Brake_Use_Translation = false;
    // 轮向电机静摩擦阻力电流值（params.yaml: chassis.static_resistance_0..3）
    float Static_Resistance_Wheel_Current[4] = {Params::chassis_static_resistance_0,
                                                Params::chassis_static_resistance_1,
                                                Params::chassis_static_resistance_2,
                                                Params::chassis_static_resistance_3};
    // 轮向电机动摩擦阻力电流值
    //
    // 【2026-11-27 第六轮】标定状态说明（对照中科大 robowalker2024bottominfantry）：
    //   · 中科大给的是【实测标定表】：每轮静摩擦 1.13~1.29 A、动摩擦 0.30~0.50 A，
    //     并注明"为防止震荡，均 -0.2A"（见 reference/底盘阻力补偿.xlsx）。
    //   · 我们保留了他们那套【框架】（常量数组 + 动摩擦前馈 + 连续化插值，
    //     见 crt_chassis.cpp 的 Step 3），但【标定值全是 0】—— 还没标定，
    //     这一项目前完全不起作用。
    //   · 不能直接抄中科大的数：那是他们自己的轮子/减速箱/负载。
    //
    // 【怎么标定（和云台重力补偿同一套方法）】
    //   1) 整车架空，四个轮子分别【卡住】不动，测让电机刚刚转起来的电流
    //      => 静摩擦电流 Static_Resistance_Wheel_Current[i]
    //   2) 轮子转起来之后，测【匀速转动】时的保持电流
    //      => 动摩擦电流 Dynamic_Resistance_Wheel_Current[i]
    //   3) 填进来。填之前建议先 -0.2 A（中科大就是这么防震荡的）。
    float Dynamic_Resistance_Wheel_Current[4] = {Params::chassis_dynamic_resistance_0,
                                                 Params::chassis_dynamic_resistance_1,
                                                 Params::chassis_dynamic_resistance_2,
                                                 Params::chassis_dynamic_resistance_3};
    // 轮向电机摩擦阻力连续化的角速度阈值（params.yaml: chassis.wheel_resistance_omega_threshold）
    float Wheel_Resistance_Omega_Threshold = Params::chassis_wheel_resistance_omega_threshold;
    // 防单轮超速系数（params.yaml: chassis.wheel_speed_limit_factor）
    float Wheel_Speed_Limit_Factor = Params::chassis_wheel_speed_limit_factor;
    // 旋转环稳态前馈电流 (A)（params.yaml: chassis.omega_stead_ff_current）
    // PID_Omega 是纯 P (Kp=0.3, Ki=0)，稳态一定有误差：要转 3 rad/s 但只到 2.4，
    // 那 0.6 rad/s 的差就是被摩擦吃掉的。这里按转向补一个常值电流把它顶回来。
    // 标定方法：把车架起来空转，给固定的 Target_Omega，看实际转速差多少，
    // 按 ~0.3 A / (rad/s) 的量级先试，调到稳态差 < 0.2 rad/s 就行。
    // 0 = 关闭。
    float Omega_Steady_Feedforward_Current = Params::chassis_omega_stead_ff_current;
    // 旋转环稳态前馈的起效阈值 (rad/s)，小于它不补，避免静态抖动
    float Omega_Steady_Feedforward_Deadband = Params::chassis_omega_stead_ff_deadband;

    // 读变量

    // 功率
    float Now_Motor_Power = 0.0f;
    // 轮向电机功率
    float Now_Wheel_Motor_Power = 0.0f;

    // 轮向电机功率因数
    float Wheel_Factor = 0.0f;

    // 当前速度X
    float Now_Velocity_X = 0.0f;
    // 当前速度Y
    float Now_Velocity_Y = 0.0f;
    // 当前角速度 (来自轮速计)
    float Now_Omega = 0.0f;

    // 底盘相对Odom角度
    float Angle_Pitch = 0.0f;
    float Angle_Roll = 0.0f;

    // 斜坡法向量在底盘方向向量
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

    // 内部函数

    void Self_Resolution();

    void Kinematics_Inverse_Resolution();

    void Output_To_Dynamics();

    void Dynamics_Inverse_Resolution();

    void Output_To_Motor();
    
    void Velocity_Ramp_Update();

    void _Power_Limit_Control();

    float __Wheel_Power_Limit_Control(float wheel_available_power, float wheel_consume_power);
};

/* Exported variables --------------------------------------------------------*/

/* Exported function declarations --------------------------------------------*/

/**
 * @brief 获取功率
 *
 * @return float 功率
 */
inline float Class_Chassis::Get_Now_Motor_Power()
{
    return (Now_Motor_Power);
}

/**
 * @brief 获取轮向电机功率
 *
 * @return float 轮向电机功率
 */
inline float Class_Chassis::Get_Now_Wheel_Motor_Power()
{
    return (Now_Wheel_Motor_Power);
}

/**
 * @brief 获取轮向电机功率因数
 *
 * @return float 轮向电机功率因数
 */
inline float Class_Chassis::Get_Wheel_Factor()
{
    return (Wheel_Factor);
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
 * @brief 获取当前角速度
 *
 * @return float 当前角速度
 */
inline float Class_Chassis::Get_Now_Omega()
{
    return (Now_Omega);
}

/**
 * @brief 获取当前自转角速度, 优先使用陀螺仪数据, rad/s
 * 反馈符号必须与底盘执行器约定的正方向一致(顺时针为正): 原始陀螺 Z 取反。
 * 2026-12-19 实测: 用 +Get_Omega_Z() 会让偏航环变成正反馈, 横移时自转发散。
 *
 * @return float 当前角速度, rad/s, 顺时针为正(执行器正转方向)
 */
inline float Class_Chassis::Get_Now_AHRS_Omega()
{
    if (AHRS_Chassis == nullptr ||
        AHRS_Chassis->Get_Status() != AHRS_BMI088_Status_ENABLE)
    {
        return (Now_Omega);   // 或直接 return 0.0f
    }
    return (-AHRS_Chassis->Get_Omega_Z());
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
