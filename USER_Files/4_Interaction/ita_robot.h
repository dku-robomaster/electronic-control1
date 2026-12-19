/**
 * @file ita_robot.h
 * @author yssickjgd (1345578933@qq.com)
 * @brief 人机交互控制逻辑
 * @version 1.1


 *
 * @copyright USTC-RoboWalker (c) 2023-2024
 *
 */

#ifndef ITA_ROBOT_H
#define ITA_ROBOT_H

/* 头文件包含 ---- */

#include "3_Chariot/1_Module/Chassis/crt_chassis.h"
#include "3_Chariot/1_Module/Gimbal/crt_gimbal.h"
#include "3_Chariot/1_Module/Booster/crt_booster.h"
#include "2_Device/DR16/dvc_dr16.h"
#include "2_Device/Manifold/dvc_manifold.h"
#include "2_Device/Supercap/Supercap_24/dvc_supercap_24.h"
#include "2_Device/Referee/dvc_referee.h"
#include "1_Middleware/2_Algorithm/Timer/alg_timer.h"
#include "params_generated.h"
#include "launcher_bench_config.h"
#include "1_Middleware/2_Algorithm/Queue/alg_queue.h"
#include "1_Middleware/2_Algorithm/Slope/alg_slope.h"
#include "2_Device/AHRS/AHRS_BMI088/dvc_ahrs_bmi088.h"
#include "3_Chariot/2_Posture/Posture/crt_posture.h"

/* 宏定义 -------- */

/* 打表常量 ------ */

// 功率优先 / 血量优先的功率上限表，按 RoboMaster 等级索引。
//
// 为什么放在头文件而不是 ita_robot.cpp：
//   Chassis_Control() 已经拆到 ita_chassis_control.cpp，
//   原来的 static const 定义在 ita_robot.cpp 里，别的翻译单元看不到。
//   C++17 起 inline constexpr 变量可以有外部链接且只实例化一份，放头文件最合适。
inline constexpr float chassis_power_first_power[10] = {
    Params::interaction_power_first_0,
    Params::interaction_power_first_1,
    Params::interaction_power_first_2,
    Params::interaction_power_first_3,
    Params::interaction_power_first_4,
    Params::interaction_power_first_5,
    Params::interaction_power_first_6,
    Params::interaction_power_first_7,
    Params::interaction_power_first_8,
    Params::interaction_power_first_9,
};

inline constexpr float chassis_hp_first_power[10] = {
    Params::interaction_hp_first_0,
    Params::interaction_hp_first_1,
    Params::interaction_hp_first_2,
    Params::interaction_hp_first_3,
    Params::interaction_hp_first_4,
    Params::interaction_hp_first_5,
    Params::interaction_hp_first_6,
    Params::interaction_hp_first_7,
    Params::interaction_hp_first_8,
    Params::interaction_hp_first_9,
};

/* 类型定义 ------ */

/**
 * @brief 长按左键状态类型
 *
 */
enum Enum_FSM_Press_Hold_Status
{
    FSM_Press_Hold_Status_STOP = 0,
    FSM_Press_Hold_Status_FREE,
    FSM_Press_Hold_Status_PRESSED,
    FSM_Press_Hold_Status_CLICK,
    FSM_Press_Hold_Status_HOLD,
};

/**
 * @brief 底盘类型
 *
 */
enum Enum_Robot_Chassis_Type
{
    Robot_Chassis_Type_POWER = 0,
    Robot_Chassis_Type_HP,
};

/**
 * @brief 小陀螺类型
 *
 */
enum Enum_Robot_Gyroscope_Type
{
    Robot_Gyroscope_Type_DISABLE = 0,
    Robot_Gyroscope_Type_CLOCKWISE,
    Robot_Gyroscope_Type_COUNTERCLOCKWISE,
};

/**
 * @brief 发射机构类型
 *
 */
enum Enum_Robot_Booster_Type
{
    Robot_Booster_Type_BURST = 0,
    Robot_Booster_Type_CD,
};

class Class_Robot;

/**
 * @brief 控制对象
 *
 */
class Class_Robot
{
public:

    // 云台角度接管定时器
    Class_Timer Timer_Turn_About;

    // 视觉切换目标定时器
    Class_Timer Timer_Switch_Target;

    // 能量机关切换回装甲板定时器
    Class_Timer Timer_Rune_To_Armor;

    // 超级电容对底盘功率控制PID
    Class_PID PID_Supercap_Chassis_Power;

    // 裁判系统对底盘功率控制PID
    Class_PID PID_Referee_Chassis_Power;

    // 斜坡函数底盘速度x
    Class_Slope Slope_Speed_X;

    // 斜坡函数底盘速度y
    Class_Slope Slope_Speed_Y;

    // 斜坡函数底盘角速度
    Class_Slope Slope_Omega;

    // 遥控器
    Class_DR16 DR16;

    // 视觉Manifold
    Class_Manifold Manifold;

    // 超级电容
    Class_Supercap_24 Supercap;

    // 裁判系统
    Class_Referee Referee;

    // 底盘
    Class_Chassis Chassis;

    // 云台
    Class_Gimbal Gimbal;

    // 姿态感知：车头基准与底盘反向补偿
    Class_Posture Posture;

    // 发射机构
    Class_Booster Booster;

    //六轴惯性量测量
    Class_AHRS_BMI088 BMI088_Chassis;

    void Init();

    void Loop();

    void TIM_1000ms_Alive_PeriodElapsedCallback();

    void TIM_100ms_Alive_PeriodElapsedCallback();

    void TIM_100ms_Calculate_Callback();

    void TIM_10ms_Calculate_PeriodElapsedCallback();

    void TIM_2ms_Calculate_PeriodElapsedCallback();

    void TIM_1ms_Calculate_Callback();

protected:
    // 初始化相关常量

    // 常量

    // DR16摇杆死区（params.yaml: interaction.dr16_rocker_dead_zone）
    float DR16_Rocker_Dead_Zone = Params::interaction_dr16_rocker_dead_zone;
    // DR16摇杆对云台yaw灵敏度系数（0.002 * PI表示yaw速度最大时为1rpm）
    float DR16_Rocker_Yaw_Resolution = Params::interaction_dr16_rocker_yaw_resolution;
    // DR16摇杆对云台pitch灵敏度系数（0.002 * PI表示pitch速度最大时为1rpm）
    float DR16_Rocker_Pitch_Resolution = Params::interaction_dr16_rocker_pitch_resolution;
    // DR16鼠标云台yaw灵敏度系数
    float DR16_Mouse_Yaw_Angle_Resolution = Params::interaction_dr16_mouse_yaw_angle_resolution;
    // DR16鼠标云台pitch灵敏度系数
    float DR16_Mouse_Pitch_Angle_Resolution = Params::interaction_dr16_mouse_pitch_angle_resolution;
    // DR16滚轮调摩擦轮转速灵敏度系数
    float DR16_Mouse_Friction_Omega_Resolution = Params::interaction_dr16_mouse_friction_omega_resolution;

    // 底盘解算方向对底盘速度的前馈
    float AHRS_Chassis_Omega_Feedforward = Params::interaction_ahrs_chassis_omega_feedforward;
    float Chassis_Omega_Feedforward = Params::interaction_chassis_omega_feedforward;

    // 内部变量

    // 限制功率控制缓冲能量阈值（params.yaml: interaction.restrict_*_buffer_energy）
    uint16_t Restrict_Enable_Buffer_Energy = Params::interaction_restrict_enable_buffer_energy;
    uint16_t Restrict_Disable_Buffer_Energy = Params::interaction_restrict_disable_buffer_energy;

    // 小陀螺模式是否使能
    Enum_Robot_Gyroscope_Type Chassis_Gyroscope_Mode_Status = Robot_Gyroscope_Type_DISABLE;
    // B 键底盘对准云台（车头转去对准枪口），对准到位/摇杆一动/切小陀螺即退出
    bool Chassis_Align_Mode_Status = false;

    // 超级电容是否开启，操作手控制, ctrl+q
    bool Supercap_Enable = true;
    // 超级电容加速模式是否使能，操作手控制, shift
    bool Supercap_Accelerate_Status = false;
    // 超级电容是否爆发模式，操作手控制, ctrl+w
    bool Supercap_Burst_Mode_Status = false;
    // 超级电容自动重启状态
    bool Supercap_Auto_Restart_Flag = false;

    // 自瞄模式是否使能
    bool Manifold_Autoaiming_Status = false;
    // 自瞄己方颜色
    Enum_Manifold_Enemy_Color Manifold_Self_Color = Manifold_Enemy_Color_RED;
    // 自瞄优先级
    Enum_Manifold_Aiming_Priority Manifold_Aiming_Priority = Manifold_Aiming_Priority_ARMOR;
    float Autoaiming_Chassis_Omega_Feedforward = Params::interaction_autoaiming_chassis_omega_feedforward;

    // 底盘属性
    Enum_Robot_Chassis_Type Robot_Chassis_Type = Robot_Chassis_Type_HP;
    // 发射机构属性
    Enum_Robot_Booster_Type Robot_Booster_Type = Robot_Booster_Type_CD;
    // 机器人等级（params.yaml: interaction.robot_level）
    // 注意：等级也会被裁判系统覆盖，这里只是没接裁判时的默认值
    int32_t Robot_Level = Params::interaction_robot_level;

    // UI初始化属性
    bool UI_Init_Status = false;

    // 读变量

    // 写变量

    // 读写变量

    // 内部函数

    void Referee_Draw_Static_UI();

    void Referee_Draw_Dynamic_UI();

    void Supercap_Control();

    void Manifold_Control();

public:
    /**
     * @brief 视觉链路数据更新：把电控自己知道的状态填给视觉
     *
     * 填的东西（对应 ec_to_vision 帧）：
     *   · 摩擦轮实测角速度 → 视觉端换算弹速 v0 = ω × 半径 × 滑动系数
     *   · 底盘自转角速度   → 视觉端把目标转速从相机系换算到世界系
     *   · 相机平动速度     → 视觉端做瞄准自运动补偿（q(t_hit) + v_cam·t_flight）
     *
     * 融合时从底盘工程继承：队友版本把这段并进了 Manifold_Control，
     * 但视觉侧的 UART6 桥接还按原来那套调，所以单独保留。
     * ⚠ main.cpp 的主循环要调它，所以必须放在 public 区。
     */
    void Manifold_Data_Update();
protected:

    void Status_Control();

    void Chassis_Control();

    void Gimbal_Control();

    void Booster_Control();
};

/* 外部变量 ------ */

/* 函数声明 ------ */

#endif

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
