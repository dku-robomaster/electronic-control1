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
#include "params_generated.h"
#include "../config/launcher_bench_config.h"
#include "1_Middleware/2_Algorithm/Queue/alg_queue.h"
#include "1_Middleware/2_Algorithm/Slope/alg_slope.h"
#include "2_Device/AHRS/AHRS_BMI088/dvc_ahrs_bmi088.h"
#include "3_Chariot/2_Posture/Posture/crt_posture.h"

/* 宏定义 -------- */

/* 类型定义 ------ */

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

class Class_Robot;

/**
 * @brief 控制对象
 *
 */
class Class_Robot
{
public:

    // 底盘功率外环：目标=裁判缓冲能量上限，反馈=裁判当前缓冲能量，输出=允许功率的修正量。
    Class_PID PID_Chassis_Energy;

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

    void TIM_2ms_Calculate_PeriodElapsedCallback();

    void TIM_1ms_Calculate_Callback();

    /**
     * @brief START 安全回 Bootloader：输出已连续清零、可以停止外设并跳转。
     */
    bool Is_Bootloader_Shutdown_Active() const
    {
        return (Bootloader_Shutdown_Active != false);
    }

    bool Is_Bootloader_Jump_Ready() const
    {
        return (Bootloader_Shutdown_Active != false) &&
               (Bootloader_Shutdown_Ticks >= Bootloader_Zero_Output_Ticks);
    }

    bool Is_Application_Reset_Active() const
    {
        return (Application_Reset_Active != false);
    }

    bool Is_Application_Reset_Ready() const
    {
        return (Application_Reset_Active != false) &&
               (Application_Reset_Ticks >= Bootloader_Zero_Output_Ticks);
    }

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

    // 超级电容是否开启；当前无超容、无操作输入，保留默认值
    bool Supercap_Enable = true;
    // 超级电容加速模式是否使能；当前无操作输入，默认关闭
    bool Supercap_Accelerate_Status = false;
    // 超级电容是否爆发模式；当前无操作输入，默认关闭
    bool Supercap_Burst_Mode_Status = false;
    // 超级电容自动重启状态
    bool Supercap_Auto_Restart_Flag = false;

    // 自瞄模式是否使能
    bool Manifold_Autoaiming_Status = false;
    // 我方阵营（自瞄己方颜色）：0=红方 1=蓝方，上电默认红方；Y 键短按红↔蓝切换
    Enum_Manifold_Enemy_Color Manifold_Self_Color = Manifold_Enemy_Color_RED;
    // 自瞄优先级
    Enum_Manifold_Aiming_Priority Manifold_Aiming_Priority = Manifold_Aiming_Priority_ARMOR;
    float Autoaiming_Chassis_Omega_Feedforward = Params::interaction_autoaiming_chassis_omega_feedforward;

    // UI初始化属性
    bool UI_Init_Status = false;

    // START 回 Bootloader：先看到松开才武装，防按住启动时反复跳转。
    volatile bool Bootloader_Start_Armed = false;
    volatile bool Bootloader_Shutdown_Active = false;
    volatile uint32_t Bootloader_Shutdown_Ticks = 0U;
    // Home 字段（手柄减号 / 软件复位键）：先安全清零，再重新启动 Application，
    // 不进 Bootloader。与 START 回烧录的模式互斥。
    volatile bool Application_Reset_Active = false;
    volatile uint32_t Application_Reset_Ticks = 0U;
    static constexpr uint32_t Bootloader_Zero_Output_Ticks = 30U;

    // 读变量

    // 写变量

    // 读写变量

    // 内部函数

    // 裁判系统存活检测，实现位于 referee/ita_referee_control.cpp
    void Referee_Alive_PeriodElapsedCallback();

    // 旧版裁判 UI，实现归档在 referee/ita_referee_control.cpp，当前未启用
    void Referee_Draw_Static_UI();

    void Referee_Draw_Dynamic_UI();

    void Supercap_Control();

    void Manifold_Control();

public:
    /**
     * @brief 视觉链路数据更新：把电控自己知道的状态填给视觉（ec_to_vision VER 8）
     *
     * 填的字段（33 字节载荷 / 整帧 40 字节，CAN 0x311 分片 6 片）：
     *   · v0           ← 裁判系统 0x0207 弹丸初速（未接/未就绪填 0，视觉回默认）
     *   · dial_ready   ← 发射机构使能状态（非 DISABLE 即 1）
     *   · mode         ← 电控自瞄三模式状态（0=OFF/MANUAL，1=ASSIST，2=AUTO；上电默认 2）
     *   · shoot_count  ← 发射机构累计发射数（u16 回绕）
     *   · gun_yaw_deg / gun_pitch_deg ← 云台编码器相对底盘角（度）
     *   · cam_vx/vy/vz ← 相机光心速度旋到相机系（底盘平动 + 底盘自转 +
     *                     云台 yaw/pitch 关节角速度在刚体杆臂上的切向速度；
     *                     杆臂参数在 params.yaml 的 camera_lever 段）
     *   · self_color   ← 我方阵营（0=红方 1=蓝方；手柄 Y 键短按切换，默认红方）
     * ts_ms 由 Manifold 发帧时填。
     *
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

// 自瞄三模式电控权威状态（定义在 ita_gimbal_control.cpp）：0=OFF/MANUAL，1=ASSIST，2=AUTO。
// Gimbal_Control() 在 1 kHz 中断里写，Manifold_Data_Update() 在主循环里读，故为 volatile。
extern volatile uint8_t Gimbal_Vision_Work_Mode;

/* 函数声明 ------ */

#endif

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
