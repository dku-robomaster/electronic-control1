/**
 * @file crt_chassis.cpp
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
 * 俯视车头朝上, +X 车右, +Y 车头, +Z 朝上, 角度从 +X 向 +Y 逆时针为正。
 * 左前=wheel[2]/0x201, 右前=wheel[3]/0x202, 左后=wheel[1]/0x204, 右后=wheel[0]/0x203。
 *
 * Wheel_Position_Angle[i] 是第 i 个轮心绕底盘中心的实车方位角。
 * Wheel_Azimuth[i] 是第 i 个电机原始正转时的有效推力方向角; 原 Wheel_Direction 的
 * 左侧电机 -1 已折进角度, 所以 Wheel_Azimuth 不再等于“轮子往车头滚时的物理方向”。
 */

/* Includes ------------------------------------------------------------------*/

#include "crt_chassis.h"

#include <math.h>

/* Private macros ------------------------------------------------------------*/

/* Private types -------------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/

/* Private function declarations ---------------------------------------------*/

/* Function prototypes -------------------------------------------------------*/

/**
 * @brief 底盘初始化
 *
 * @param __Chassis_Control_Type 底盘控制方式, 改成麦轮方式
 * @param __Speed 底盘速度限制最大值
 */
void Class_Chassis::Init()
{
    // 四轮独立轮速 PID: 目标来自运动学逆解, 反馈是该轮编码器实测转速, 输出轮端力矩 N·m。
    for (int i = 0; i < 4; i++)
    {
        PID_Wheel[i].Init(Params::chassis_wheel_pid_kp[i],
                          Params::chassis_wheel_pid_ki[i],
                          Params::chassis_wheel_pid_kd[i],
                          Params::chassis_wheel_pid_feedforward[i],
                          Params::chassis_wheel_pid_i_out_max[i],
                          Params::chassis_wheel_pid_out_max[i],
                          Params::chassis_wheel_pid_d_t[i],
                          Params::chassis_wheel_pid_dead_zone[i],
                          0.0f, 0.0f, 0.0f,
                          PID_D_First_DISABLE,
                          Params::chassis_wheel_pid_anti_windup[i]);
    }

    // 整车上层力矩修正环：纯平移时用陀螺角速度，纯旋转/小陀螺时用编码器平动速度。
    PID_YawRate.Init(Params::chassis_yaw_rate_loop_kp,
                     Params::chassis_yaw_rate_loop_ki,
                     Params::chassis_yaw_rate_loop_kd,
                     0.0f,
                     Params::chassis_yaw_rate_loop_i_out_max,
                     Params::chassis_yaw_rate_loop_out_max,
                     Params::chassis_outer_loop_d_t,
                     0.0f, 0.0f, 0.0f, 0.0f,
                     PID_D_First_DISABLE,
                     Params::chassis_outer_loop_anti_windup);
    PID_Translation_X.Init(Params::chassis_translation_loop_kp,
                           Params::chassis_translation_loop_ki,
                           Params::chassis_translation_loop_kd,
                           0.0f,
                           Params::chassis_translation_loop_i_out_max,
                           Params::chassis_translation_loop_out_max,
                           Params::chassis_outer_loop_d_t,
                           0.0f, 0.0f, 0.0f, 0.0f,
                           PID_D_First_DISABLE,
                           Params::chassis_outer_loop_anti_windup);
    PID_Translation_Y.Init(Params::chassis_translation_loop_kp,
                           Params::chassis_translation_loop_ki,
                           Params::chassis_translation_loop_kd,
                           0.0f,
                           Params::chassis_translation_loop_i_out_max,
                           Params::chassis_translation_loop_out_max,
                           Params::chassis_outer_loop_d_t,
                           0.0f, 0.0f, 0.0f, 0.0f,
                           PID_D_First_DISABLE,
                           Params::chassis_outer_loop_anti_windup);

    // 轮向电机初始化 (C620 × 4, 麦轮无需舵向电机)
    // 减速比在 params.yaml 的 chassis.gearbox_rate —— 换减速箱只改那里
    // 2026-12-23 CAN1/CAN2 互换：底盘 4 轮走 CAN2（命令帧 0x200）。
    Motor_Wheel[0].Init(&hcan2, Motor_DJI_ID_0x203, Motor_DJI_Control_Method_CURRENT, Params::chassis_gearbox_rate, Motor_DJI_Power_Limit_Status_ENABLE, Params::motor_c620_current_max);
    Motor_Wheel[1].Init(&hcan2, Motor_DJI_ID_0x204, Motor_DJI_Control_Method_CURRENT, Params::chassis_gearbox_rate, Motor_DJI_Power_Limit_Status_ENABLE, Params::motor_c620_current_max);
    Motor_Wheel[2].Init(&hcan2, Motor_DJI_ID_0x201, Motor_DJI_Control_Method_CURRENT, Params::chassis_gearbox_rate, Motor_DJI_Power_Limit_Status_ENABLE, Params::motor_c620_current_max);
    Motor_Wheel[3].Init(&hcan2, Motor_DJI_ID_0x202, Motor_DJI_Control_Method_CURRENT, Params::chassis_gearbox_rate, Motor_DJI_Power_Limit_Status_ENABLE, Params::motor_c620_current_max);
    // 每台 C620 单独加载自己的功率模型系数（顺序同 Motor_Wheel[0..3]）。
    for (int i = 0; i < 4; i++)
    {
        Motor_Wheel[i].Set_Power_Parameters(Params::motor_c620_power_k0[i],
                                            Params::motor_c620_power_k1[i],
                                            Params::motor_c620_power_k2[i],
                                            Params::motor_c620_power_a[i]);
    }
}


/**
 * @brief TIM定时器中断解算回调函数
 *
 */
void Class_Chassis::TIM_2ms_Resolution_PeriodElapsedCallback()
{
    /* [2026-09-15 修复] 陀螺仪未就绪时跳过自身解算
     * 原因: 上电后 BMI088 需要 1000ms 零偏校准, 期间 Get_Angle_Pitch/Roll 是初值 0,
     *       Get_Omega_Z 也是初值 0 (Status==DISABLE 时), 此时 PID 反馈全为 0 但 PID 内部
     *       状态未定义, 容易产生残量输出, 表现就是"上电后慢慢开始转".
     * 改为: AHRS 未 ENABLE 时直接 return, 不更新 Now_Velocity/X/Y/Omega 也不更新 Angle_*,
     *       保留上一周期 (或初值 0) 的状态, 直到 AHRS 就绪再开始真实解算.
     */
    if (AHRS_Chassis == nullptr ||
        AHRS_Chassis->Get_Status() != AHRS_BMI088_Status_ENABLE)
    {
        return;
    }

    Self_Resolution();
}

/**
 * @brief TIM定时器中断控制回调函数
 *
 */
void Class_Chassis::TIM_2ms_Control_PeriodElapsedCallback()
{
    // 从静止保持切回运动要快：控制周期一看到非零原始指令，立即撤销零速许可，
    // 不等 100 ms 存活节拍，避免起步头几拍的真实转动被静止保持吞掉。
    if (Stationary_Gyro_Ticks != 0U && AHRS_Chassis != nullptr)
    {
        const bool command_active =
            fabsf(Target_Velocity_X) >= 0.001f ||
            fabsf(Target_Velocity_Y) >= 0.001f ||
            fabsf(Target_Omega)      >= 0.001f;
        if (command_active)
        {
            Stationary_Gyro_Ticks = 0U;
            AHRS_Chassis->Set_Zero_Rate_Update(false);
        }
    }
    Velocity_Ramp_Update();

    Outer_Loop_Torque_Update();

    Kinematics_Inverse_Resolution();

    Output_To_Dynamics();

    // 轮端力矩换算电流、前馈、刹停、输出与功率限制都在这里一次完成。
    Output_To_Motor();
}
/**
 * @brief TIM定时器中断定期检测电机是否存活
 *
 */
void Class_Chassis::TIM_100ms_Alive_PeriodElapsedCallback()
{
    for (int i = 0; i < 4; i++)
    {
        Motor_Wheel[i].TIM_100ms_Alive_PeriodElapsedCallback();
    }
    _Stationary_Gyro_Bias_Update();
}

/**
 * @brief 静止确认与陀螺三轴在线零偏更新门控，由 100 ms 存活回调调用。
 *
 * 只有底盘处于使能、操作手原始目标全为 0、四轮在线且四个编码器角速度都接近 0，
 * 连续保持 0.5 s 才允许 AHRS 累计残余角速度。任何一拍不满足立即撤销许可，
 * AHRS 同步清空半窗累计；因此行驶、旋转、制动过程中都不会污染零偏。
 */
void Class_Chassis::_Stationary_Gyro_Bias_Update()
{
    if (AHRS_Chassis == nullptr)
    {
        Stationary_Gyro_Ticks = 0U;
        return;
    }
    if (AHRS_Chassis->Get_Status() != AHRS_BMI088_Status_ENABLE)
    {
        Stationary_Gyro_Ticks = 0U;
        AHRS_Chassis->Set_Zero_Rate_Update(false);
        return;
    }

    constexpr float kStationaryWheelOmegaMax = 0.2f;  // rad/s，约为轮缘线速度 0.015 m/s
    constexpr uint16_t kStationaryHoldTicks = 5U;     // 5 × 100 ms = 0.5 s
    const bool command_zero =
        fabsf(Target_Velocity_X) < 0.001f &&
        fabsf(Target_Velocity_Y) < 0.001f &&
        fabsf(Target_Omega)      < 0.001f;
    bool stationary = (Chassis_Control_Type == Chassis_Control_Type_NORMAL) && command_zero;
    if (stationary)
    {
        for (int i = 0; i < 4; i++)
        {
            const float wheel_omega = Motor_Wheel[i].Get_Now_Omega();
            if (Motor_Wheel[i].Get_Status() != Motor_DJI_Status_ENABLE ||
                isnan(wheel_omega) || fabsf(wheel_omega) > kStationaryWheelOmegaMax)
            {
                stationary = false;
                break;
            }
        }
    }

    if (!stationary)
    {
        Stationary_Gyro_Ticks = 0U;
        AHRS_Chassis->Set_Zero_Rate_Update(false);
        return;
    }
    if (Stationary_Gyro_Ticks < kStationaryHoldTicks) ++Stationary_Gyro_Ticks;
    if (Stationary_Gyro_Ticks >= kStationaryHoldTicks)
    {
        AHRS_Chassis->Set_Zero_Rate_Update(true);
    }
}

/**
 * @brief 自身解算 (麦轮平动正解算 + AHRS 姿态反馈)
 *
 * 自转角速度不从轮速反推(麦轮编码器只能直接给平动的最小二乘反馈), 用陀螺仪:
 * Get_Now_AHRS_Omega() / Angle_Pitch / Angle_Roll。
 *
 */
void Class_Chassis::Self_Resolution()
{
    // 标准 X 型麦轮正解。四轮按实际接线原始方向读取：0 右后、1 左后、2 左前、3 右前。
    // 左后和左前原始反馈与物理前进方向相反，所以符号为 [+, -, -, +]。
    // 前进为 +Y、向右为 +X（与逆解、交互层使用同一底盘坐标）。
    Now_Velocity_X = 0.0f;
    Now_Velocity_Y = 0.0f;

    // 死区检测: 4 个电机转速都很小时, 强制底盘速度为 0,
    // 避免编码器零点噪声/静摩擦残量使 PID 输入不为零导致电机空转
    float max_wheel_omega_abs = 0.0f;
    for (int i = 0; i < 4; i++)
    {
        max_wheel_omega_abs = fmaxf(max_wheel_omega_abs, fabsf(Motor_Wheel[i].Get_Now_Omega()));
    }
    bool chassis_is_still = (max_wheel_omega_abs < Params::chassis_stop_omega_deadband);

    if (!chassis_is_still)
    {
        const float w_rb = Motor_Wheel[0].Get_Now_Omega();
        const float w_lb = Motor_Wheel[1].Get_Now_Omega();
        const float w_lf = Motor_Wheel[2].Get_Now_Omega();
        const float w_rf = Motor_Wheel[3].Get_Now_Omega();
        const float r_over_4 = Wheel_Radius * 0.25f;
        Now_Velocity_X = r_over_4 * ( w_rb + w_lb - w_lf - w_rf);
        Now_Velocity_Y = r_over_4 * ( w_rb - w_lb - w_lf + w_rf);
    }

    // 姿态解算 (来自陀螺仪, 带 NaN 保护)
    float pitch = -AHRS_Chassis->Get_Angle_Pitch();
    float roll = AHRS_Chassis->Get_Angle_Roll();
    if (isnan(pitch) == true || isnan(roll) == true)
    {
        Angle_Pitch = 0.0f;
        Angle_Roll = 0.0f;
    }
    else
    {
        Angle_Pitch = pitch;
        Angle_Roll = roll;
    }

    // 竖直向上的单位向量在底盘坐标(+X 右, +Y 前, +Z 上)的分量(斜坡法向, 与重力反向)。
    // AHRS 仍是旧的车体轴(前/左/上): 旧 forward=pitch 方向, 旧 left=-sin(roll)。
    // 换到新底盘轴: +X右 = -旧左 = +sin(roll); +Y前 = 旧前 = sin(pitch)cos(roll)。
    // 水平静止时为 (0,0,1)。
    Slope_Direction_X = arm_sin_f32(roll);
    Slope_Direction_Y = arm_sin_f32(pitch) * arm_cos_f32(roll);
    Slope_Direction_Z = arm_cos_f32(pitch) * arm_cos_f32(roll);

}

/**
 * @brief 偏航控制：有旋转指令时只跟踪速度；无旋转指令时把停稳处锁为新航向并保持直行。
 */
void Class_Chassis::Outer_Loop_Torque_Update()
{
    constexpr float kCommandEpsilon = 0.001f;
    const bool disabled = (Chassis_Control_Type == Chassis_Control_Type_DISABLE);
    const bool commanded_translation =
        fabsf(Target_Velocity_X) >= kCommandEpsilon ||
        fabsf(Target_Velocity_Y) >= kCommandEpsilon;
    const bool commanded_rotation = fabsf(Target_Omega) >= kCommandEpsilon;
    const bool gyro_ok = (AHRS_Chassis != nullptr) &&
                         (AHRS_Chassis->Get_Status() == AHRS_BMI088_Status_ENABLE);

    // 模式：0=无外环，1=纯平移(角速度环)，2=纯旋转(平动速度环)，
    // 3=小陀螺(平动速度环；旋转本身保持开环)。旋转时四轮正解里旋转分量天然抵消，
    // 所以平动反馈只剩整车真正想修的两个平动轴。
    int32_t mode = 0;
    if (!disabled && gyro_ok)
    {
        if (commanded_translation && !commanded_rotation) mode = 1;
        else if (commanded_rotation && !commanded_translation) mode = 2;
        else if (commanded_translation && commanded_rotation) mode = 3;
    }

    auto reset_pid = [](Class_PID &pid) {
        pid.Set_Target(0.0f);
        pid.Set_Now(0.0f);
        pid.Set_Integral_Error(0.0f);
        pid.TIM_Calculate_PeriodElapsedCallback();
    };

    if (mode != Outer_Loop_Mode)
    {
        reset_pid(PID_YawRate);
        reset_pid(PID_Translation_X);
        reset_pid(PID_Translation_Y);
        Translation_Fb_Filt_X = 0.0f;
        Translation_Fb_Filt_Y = 0.0f;
        // 纯平移时锁存进入瞬间的连续航向, 直线刹停继续沿用; 旋转/小陀螺路径清掉参考。
        // 只有没有有效参考时才锁存：快速前后换向经过零指令的短刹停时 Outer_Loop_Mode
        // 会短暂变成 0 再回 1，若每次回 1 都重锁会把这段漂移后的航向当成新基准。
        // 完整停稳(quiet 释放)、失能或进入旋转/小陀螺时才清参考，下一次起步才重新锁存。
        if (mode == 1)
        {
            if (!Straight_Heading_Valid && Is_Gyro_Yaw_Angle_Valid())
            {
                Straight_Heading_Radian = Get_Gyro_Yaw_Angle();
                Straight_Heading_Valid = true;
                Straight_Heading_Stop_Ticks = 0U;
            }
            else if (!Is_Gyro_Yaw_Angle_Valid())
            {
                Straight_Heading_Valid = false;
            }
        }
        else
        {
            if (mode != 0)
            {
                Straight_Heading_Valid = false;
            }
            PID_YawRate.Set_K_P(Params::chassis_yaw_rate_loop_kp);
            PID_YawRate.Set_K_I(Params::chassis_yaw_rate_loop_ki);
        }
        // 纯旋转时平动反馈含自解算残余，外环降增益到正常的 1/3。
        // 小陀螺外环改为速度修正环，输出 m/s，单位与参数和内部轮速目标一致；
        // 它直接修正逆解目标，不再作为额外轮端力矩叠加（轮速 PI 稳态会抵消力矩）。
        float trans_kp = Params::chassis_translation_loop_kp;
        float trans_ki = Params::chassis_translation_loop_ki;
        float trans_out_max = Params::chassis_translation_loop_out_max;
        float trans_i_out_max = Params::chassis_translation_loop_i_out_max;
        if (mode == 2)
        {
            trans_kp *= (1.0f / 3.0f);
            trans_ki *= (1.0f / 3.0f);
        }
        else if (mode == 3)
        {
            trans_kp = Params::chassis_spin_translation_trim_kp;
            trans_ki = Params::chassis_spin_translation_trim_ki;
            trans_out_max = Params::chassis_spin_translation_trim_out_max;
            trans_i_out_max = Params::chassis_spin_translation_trim_i_out_max;
        }
        PID_Translation_X.Set_K_P(trans_kp);
        PID_Translation_X.Set_K_I(trans_ki);
        PID_Translation_Y.Set_K_P(trans_kp);
        PID_Translation_Y.Set_K_I(trans_ki);
        PID_Translation_X.Set_Out_Max(trans_out_max);
        PID_Translation_X.Set_I_Out_Max(trans_i_out_max);
        PID_Translation_Y.Set_Out_Max(trans_out_max);
        PID_Translation_Y.Set_I_Out_Max(trans_i_out_max);
        Outer_Loop_Mode = mode;
    }

    for (int i = 0; i < 4; i++)
    {
        Yaw_Loop_Torque[i] = 0.0f;
        Translation_Loop_Torque[i] = 0.0f;
    }
    Effective_Target_Omega = Target_Omega_Smooth;

    if (mode == 1)
    {
        // 进入纯平移的第一拍若连续航向还没就绪, 等它有效后立即补锁存, 不整段丢掉航向保持。
        if (!Straight_Heading_Valid && Is_Gyro_Yaw_Angle_Valid())
        {
            Straight_Heading_Radian = Get_Gyro_Yaw_Angle();
            Straight_Heading_Valid = true;
            Straight_Heading_Stop_Ticks = 0U;
        }
        PID_YawRate.Set_K_P(Params::chassis_straight_yaw_kp);
        PID_YawRate.Set_K_I(Params::chassis_straight_yaw_ki);
        // 纯平移：用 AHRS 世界竖直轴实际角速度跟踪航向保持生成的目标角速度。
        // 遥测 200553 里直行加速段本身就会偏 3~6°；只把角速度目标设 0 时,
        // 反作用力矩需要先积累出角速度误差, 车头已经偏了。这里直接对航向误差做比例,
        // 给角速度内环一个有方向的回正目标, 正常直行时目标仍在 0 附近。
        float yaw_rate_target = 0.0f;
        if (Straight_Heading_Valid && Is_Gyro_Yaw_Angle_Valid())
        {
            float heading_error = Straight_Heading_Radian - Get_Gyro_Yaw_Angle();
            heading_error = atan2f(sinf(heading_error), cosf(heading_error));
            yaw_rate_target = Params::chassis_straight_heading_kp * heading_error;
            const float rate_max = Params::chassis_straight_heading_rate_max;
            if (yaw_rate_target >  rate_max) yaw_rate_target =  rate_max;
            if (yaw_rate_target < -rate_max) yaw_rate_target = -rate_max;
        }
        // 航向修正直接进逆解旋转分量：轮速环会按目标轮速执行，不会被四轮轮速 PI
        // 当成外加力矩抵消。只改纯平移模式；旋转/小陀螺仍用 Target_Omega_Smooth。
        Effective_Target_Omega = Target_Omega_Smooth + yaw_rate_target;
        // 输出为每轮同号的力矩修正 N·m，和轮速 PID 力矩一起统一缩放。
        PID_YawRate.Set_Target(yaw_rate_target);
        PID_YawRate.Set_Now(Get_Now_AHRS_Omega());
        PID_YawRate.TIM_Calculate_PeriodElapsedCallback();
        float torque_yaw = PID_YawRate.Get_Out();
        if (isnan(torque_yaw)) torque_yaw = 0.0f;
        for (int i = 0; i < 4; i++)
        {
            Yaw_Loop_Torque[i] = torque_yaw;
        }
    }
    else if (mode == 2)
    {
        // 纯旋转：目标平动速度=0；反馈先扣 0.03 m/s 死区再一阶低通，
        // 避免正解残余/噪声被 50/30 的高增益放大成随车体旋转的修正力。
        constexpr float kTransFbDeadband = 0.03f;
        constexpr float kTransFbLpfAlpha = 0.15f;
        float raw_x = Now_Velocity_X;
        float raw_y = Now_Velocity_Y;
        if (fabsf(raw_x) < kTransFbDeadband) raw_x = 0.0f;
        if (fabsf(raw_y) < kTransFbDeadband) raw_y = 0.0f;
        Translation_Fb_Filt_X += kTransFbLpfAlpha * (raw_x - Translation_Fb_Filt_X);
        Translation_Fb_Filt_Y += kTransFbLpfAlpha * (raw_y - Translation_Fb_Filt_Y);
        PID_Translation_X.Set_Target(0.0f);
        PID_Translation_X.Set_Now(Translation_Fb_Filt_X);
        PID_Translation_X.TIM_Calculate_PeriodElapsedCallback();
        PID_Translation_Y.Set_Target(0.0f);
        PID_Translation_Y.Set_Now(Translation_Fb_Filt_Y);
        PID_Translation_Y.TIM_Calculate_PeriodElapsedCallback();

        float force_x = PID_Translation_X.Get_Out();
        float force_y = PID_Translation_Y.Get_Out();
        if (isnan(force_x)) force_x = 0.0f;
        if (isnan(force_y)) force_y = 0.0f;
        for (int i = 0; i < 4; i++)
        {
            const float force_wheel =
                force_x * arm_cos_f32(Wheel_Azimuth[i]) +
                force_y * arm_sin_f32(Wheel_Azimuth[i]);
            // 四轮投影矩阵的伪逆尺度为 1/2；轮端力矩 = 轮推力 × 轮半径。
            Translation_Loop_Torque[i] = 0.5f * Wheel_Radius * force_wheel;
        }
    }
    else if (mode == 3)
    {
        // 小陀螺平动速度反馈。与交互层共用同一个 Reference_Yaw：
        // 交互层 Target=S*R(heading)*operator，故反馈 operator=S*R(heading)*NowVelocity。
        // PID 输出是操作系速度修正量，不是轮端力矩。
        const float heading = Reference_Yaw;
        const float c = arm_cos_f32(heading);
        const float s = arm_sin_f32(heading);
        const float target_tmp_x = -Target_Velocity_Y_Smooth;
        const float target_tmp_y = -Target_Velocity_X_Smooth;
        const float target_ref_x = c * target_tmp_x + s * target_tmp_y;
        const float target_ref_y = -s * target_tmp_x + c * target_tmp_y;
        const float actual_tmp_x = -Now_Velocity_Y;
        const float actual_tmp_y = -Now_Velocity_X;
        const float actual_ref_x = c * actual_tmp_x + s * actual_tmp_y;
        const float actual_ref_y = -s * actual_tmp_x + c * actual_tmp_y;

        PID_Translation_X.Set_Target(target_ref_x);
        PID_Translation_X.Set_Now(actual_ref_x);
        PID_Translation_X.TIM_Calculate_PeriodElapsedCallback();
        PID_Translation_Y.Set_Target(target_ref_y);
        PID_Translation_Y.Set_Now(actual_ref_y);
        PID_Translation_Y.TIM_Calculate_PeriodElapsedCallback();

        float trim_ref_x = PID_Translation_X.Get_Out();
        float trim_ref_y = PID_Translation_Y.Get_Out();
        if (isnan(trim_ref_x)) trim_ref_x = 0.0f;
        if (isnan(trim_ref_y)) trim_ref_y = 0.0f;
        // 速度修正量转回内部底盘系：V_trim = S*R(heading)*trim_operator。
        // 随后 Kinematics_Inverse_Resolution 会把它分配到四轮轮速目标，
        // 由轮速环在下一次 2 ms 控制拍跟踪；下一拍 Velocity_Ramp_Update 会重建 Smooth，
        // 因此这里的修改不会累积，只有外环积分在持续记忆稳态偏置。
        const float trim_tmp_x = c * trim_ref_x - s * trim_ref_y;
        const float trim_tmp_y = s * trim_ref_x + c * trim_ref_y;
        Target_Velocity_X_Smooth += -trim_tmp_y;
        Target_Velocity_Y_Smooth += -trim_tmp_x;
    }
}

/**
 * @brief 标准 X 型麦轮逆解算：底盘速度 → 四轮原始角速度。
 *
 */
void Class_Chassis::Kinematics_Inverse_Resolution()
{
    constexpr float kProjectionToMecanum = 1.41421356237f;
    const float vx = Target_Velocity_X_Smooth;
    const float vy = Target_Velocity_Y_Smooth;
    for (int i = 0; i < 4; i++)
    {
        const float translation_projection =
            vx * arm_cos_f32(Wheel_Azimuth[i]) + vy * arm_sin_f32(Wheel_Azimuth[i]);
        const float rotation_projection =
            Effective_Target_Omega * Wheel_To_Core_Distance[i] *
            arm_sin_f32(Wheel_Azimuth[i] - Wheel_Position_Angle[i]);
        // 平移投影在 45° 推力方向上要乘 √2 还原；纯旋转的轮心切向速度
        // 已与 Wheel_Azimuth 重合(sin=1)，不得再乘 √2。
        const float v_linear =
            kProjectionToMecanum * translation_projection + rotation_projection;
        Target_Wheel_Omega[i] = v_linear / Wheel_Radius;
    }
}

/**
 * @brief 输出到动力学状态
 *
 */
void Class_Chassis::Output_To_Dynamics()
{
    const bool disabled = (Chassis_Control_Type == Chassis_Control_Type_DISABLE);
    const bool dead_zone = !disabled &&
        fabsf(Target_Velocity_X_Smooth) < 0.01f &&
        fabsf(Target_Velocity_Y_Smooth) < 0.01f &&
        fabsf(Target_Omega_Smooth)    < 0.01f;

    // 失能或零指令死区: 四轮 PID 清零; 零指令随后由 Dynamics 反向电流刹停。
    if (disabled || dead_zone)
    {
        for (int i = 0; i < 4; i++)
        {
            PID_Wheel[i].Set_Target(0.0f);
            PID_Wheel[i].Set_Now(0.0f);
            PID_Wheel[i].Set_Integral_Error(0.0f);
            PID_Wheel[i].TIM_Calculate_PeriodElapsedCallback();
            Wheel_PID_Sign[i] = 0;
        }
        return;
    }

    for (int i = 0; i < 4; i++)
    {
        const float target_omega = Target_Wheel_Omega[i];
        int32_t sign = 0;
        if (target_omega > 0.0f) sign = 1;
        else if (target_omega < 0.0f) sign = -1;
        if (sign == 0 || sign != Wheel_PID_Sign[i])
        {
            PID_Wheel[i].Set_Integral_Error(0.0f);
            Wheel_PID_Sign[i] = sign;
        }
        float now_omega = Motor_Wheel[i].Get_Now_Omega();
        if (isnan(now_omega)) now_omega = 0.0f;
        PID_Wheel[i].Set_Target(target_omega);
        PID_Wheel[i].Set_Now(now_omega);
        PID_Wheel[i].TIM_Calculate_PeriodElapsedCallback();
    }
}

/**
 * @brief 计算四轮目标电流并直接输出到电机、执行功率限制
 *
 */
void Class_Chassis::Output_To_Motor()
{
    const bool disabled = (Chassis_Control_Type == Chassis_Control_Type_DISABLE);
    const bool dead_zone = !disabled &&
        fabsf(Target_Velocity_X_Smooth) < 0.01f &&
        fabsf(Target_Velocity_Y_Smooth) < 0.01f &&
        fabsf(Target_Omega_Smooth)    < 0.01f;
    // 操作手已经松杆，但平滑目标还在沿斜坡衰减。此时继续走轮速 PID 会追着
    // 下降的假目标走，真实车速跟不上就变成慢慢溜；松杆当拍就应改用反向制动。
    const bool operator_released =
        fabsf(Target_Velocity_X) < 0.001f &&
        fabsf(Target_Velocity_Y) < 0.001f &&
        fabsf(Target_Omega)      < 0.001f;

    if (disabled)
    {
        // 失能: 清掉电流和斜率状态, 下面发 0。
        Stop_Brake_Use_Translation = false;
        Stop_Brake_Mode = 0;
        Stop_Brake_Quiet_Ticks = 0U;
        Stop_Brake_Latched = false;
        Translation_Brake_Cutoff_Latched = false;
        Stop_Brake_Longitudinal = false;
        Straight_Heading_Valid = false;
        Straight_Heading_Stop_Ticks = 0U;
        for (int i = 0; i < 4; i++)
        {
            Target_Wheel_Current[i] = 0.0f;
            Last_Target_Wheel_Current[i] = 0.0f;
        }
    }
    else if (dead_zone || operator_released)
    {
        // 松杆/进零死区后留在刹停保持分支：轮速反向制动沿用改前已验证的比例分配与
        // 0.15~0.3 rad/s 渐退；低于 0.15 rad/s 后不再给轮速电流，绝不把编码器零速
        // 噪声放大成自激震颤。车体是否停稳改由 AHRS 横摆角速度和静默计数确认，
        // 轮子已锁死但车身还在滑转时由陀螺 YawRate 环继续压住。
        const float STOP_BRAKE_GAIN = Stop_Brake_Use_Translation
                                      ? Params::chassis_stop_brake_translation_gain
                                      : Params::chassis_stop_brake_gain;
        const float STOP_BRAKE_CURRENT_MAX = Stop_Brake_Use_Translation
                                             ? Params::chassis_stop_brake_translation_current_max
                                             : Params::chassis_stop_brake_current_max;
        const float STOP_BRAKE_OMEGA_DEADBAND = Params::chassis_stop_brake_omega_deadband;
        const int STOP_BRAKE_HOLD_TICKS = Params::chassis_stop_brake_hold_ticks;
        const float STOP_BRAKE_CURRENT_STEP = Params::chassis_stop_brake_current_step;
        const float STOP_BRAKE_TOTAL_CURRENT_MAX = Params::chassis_stop_brake_total_current_max;
        float max_abs_raw_omega = 0.0f;
        for (int i = 0; i < 4; i++)
        {
            const float w = Motor_Wheel[i].Get_Now_Omega();
            if (!isnan(w) && fabsf(w) > max_abs_raw_omega) max_abs_raw_omega = fabsf(w);
        }
        const bool gyro_ok = (AHRS_Chassis != nullptr) &&
                             (AHRS_Chassis->Get_Status() == AHRS_BMI088_Status_ENABLE);
        const float abs_yaw_rate = gyro_ok ? fabsf(Get_Now_AHRS_Omega()) : 0.0f;
        const bool translation_brake = (Stop_Brake_Mode == 1);
        // AHRS 在线时车体停稳要同时满足轮速和横摆角速度都低；陀螺不在线退回只看轮速。
        // 轮速用整车静止门限 0.3 rad/s（chassis_stop_omega_deadband），不用 0.15 的渐退门限：
        // 轮子在 0.15~0.3 渐退区里抖动时也要能累计静稳拍数，否则永远释放不了制动。
        const bool body_quiet =
            (max_abs_raw_omega < Params::chassis_stop_omega_deadband) &&
            (!gyro_ok || abs_yaw_rate < Params::chassis_stop_brake_yaw_rate_deadband);
        // 纯平移强刹到低速后只撤掉轮速反向制动，不让反接电流把轮子推过零来回抖；
        // 陀螺横摆环继续工作，把车身残余转动压掉后再由静默计数锁存释放。
        if (!translation_brake)
        {
            Translation_Brake_Cutoff_Latched = false;
        }
        else if (!Translation_Brake_Cutoff_Latched &&
                 max_abs_raw_omega <= Params::chassis_stop_brake_translation_cutoff_omega)
        {
            Translation_Brake_Cutoff_Latched = true;
        }
        else if (Translation_Brake_Cutoff_Latched &&
                 max_abs_raw_omega > Params::chassis_stop_brake_rearm_omega)
        {
            // 被外力推到明显重新滚动才解除断流锁存；停稳回弹不解除。
            Translation_Brake_Cutoff_Latched = false;
        }
        const bool translation_brake_cutoff =
            translation_brake && Translation_Brake_Cutoff_Latched;
        if (STOP_BRAKE_HOLD_TICKS > 0 && Stop_Brake_Latched)
        {
            // 已经停稳过一次：只有轮速明显重新滚起来才重新开刹。
            // 停稳后的轮胎/齿轮回弹幅度小于 rearm 门限时保持零电流，不再来回出力。
            if (max_abs_raw_omega > Params::chassis_stop_brake_rearm_omega)
            {
                Stop_Brake_Latched = false;
                Stop_Brake_Quiet_Ticks = 0U;
            }
        }
        else if (STOP_BRAKE_HOLD_TICKS > 0)
        {
            if (body_quiet)
            {
                if (Stop_Brake_Quiet_Ticks < STOP_BRAKE_HOLD_TICKS)
                {
                    ++Stop_Brake_Quiet_Ticks;
                }
            }
            else
            {
                Stop_Brake_Quiet_Ticks = 0U;
            }
            if (Stop_Brake_Quiet_Ticks >= STOP_BRAKE_HOLD_TICKS)
            {
                Stop_Brake_Latched = true;
            }
        }
        const bool stop_brake_released =
            (STOP_BRAKE_HOLD_TICKS > 0) && Stop_Brake_Latched;

        // 低速渐退仍由最大轮速统一决定，不按单轮硬切，避免即将停住时产生
        // 不对称横摆冲量；高速直线刹停的防抱死分配在下面单独按轮速占比处理。
        const float brake_fade_high_min = 2.0f * STOP_BRAKE_OMEGA_DEADBAND;
        float brake_fade_high = brake_fade_high_min;
        if (Stop_Brake_Use_Translation)
        {
            brake_fade_high = Params::chassis_stop_brake_translation_fade_omega;
            if (brake_fade_high < brake_fade_high_min) brake_fade_high = brake_fade_high_min;
        }
        float brake_blend = 0.0f;
        if (max_abs_raw_omega > STOP_BRAKE_OMEGA_DEADBAND)
        {
            brake_blend = (max_abs_raw_omega >= brake_fade_high)
                              ? 1.0f
                              : (max_abs_raw_omega - STOP_BRAKE_OMEGA_DEADBAND) /
                                (brake_fade_high - STOP_BRAKE_OMEGA_DEADBAND);
            if (brake_blend > 1.0f) brake_blend = 1.0f;
        }
        // 先算四轮未限幅反向电流，再按绝对值最大的轮子统一缩放到电流上限；
        // 其余轮子同比例缩放，不能各轮各自钳到自己的上限。
        float brake_target[4] = {0.0f, 0.0f, 0.0f, 0.0f};
        float max_abs_brake_current = 0.0f;
        if (!stop_brake_released && !translation_brake_cutoff)
        {
            for (int i = 0; i < 4; i++)
            {
                const float raw_omega = Motor_Wheel[i].Get_Now_Omega();
                if (!isnan(raw_omega) && brake_blend > 0.0f)
                {
                    brake_target[i] = -STOP_BRAKE_GAIN * raw_omega * brake_blend;
                    if (fabsf(brake_target[i]) > max_abs_brake_current)
                    {
                        max_abs_brake_current = fabsf(brake_target[i]);
                    }
                }
            }
        }
        float brake_scale = 1.0f;
        if (!stop_brake_released && STOP_BRAKE_CURRENT_MAX > 0.0f &&
            max_abs_brake_current > STOP_BRAKE_CURRENT_MAX)
        {
            brake_scale = STOP_BRAKE_CURRENT_MAX / max_abs_brake_current;
        }
        // 直线刹停的防抱死分配只对纯平移纵向直行(前进/倒车)生效；原地旋转、小陀螺、
        // 斜向横移的轮速本来就不等幅，不能拿最高轮速当参考去削轮速慢的轮子。
        const bool straight_brake = translation_brake && Stop_Brake_Longitudinal;
        float straight_abs_scale[4] = {1.0f, 1.0f, 1.0f, 1.0f};
        const bool straight_abs_active =
            !stop_brake_released && straight_brake && Params::chassis_stop_brake_abs_enable &&
            max_abs_raw_omega >= Params::chassis_stop_brake_abs_ref_min_omega;
        if (straight_abs_active)
        {
            // 四轮直行时正常轮速应相近；某轮掉到最高轮速的 0.8 以下，说明该轮先被地面
            // 拖慢/将抱死(200553: 前进后轴掉到 0.34~0.43 倍, 倒车右前掉到 0.02 倍)。
            // 按最低轮速占比给四轮统一降额，不做逐轮撤力：逐轮削会把制动变成横摆力矩，
            // 反过来又把轮速差放大，形成抖动和偏航互相喂养。
            const float full_ratio = Params::chassis_stop_brake_abs_full_ratio;
            const float zero_ratio = Params::chassis_stop_brake_abs_zero_ratio;
            const float span = full_ratio - zero_ratio;
            float min_ratio = 1.0f;
            for (int i = 0; i < 4; i++)
            {
                float wheel_mag = 0.0f;
                const float raw_omega = Motor_Wheel[i].Get_Now_Omega();
                if (!isnan(raw_omega)) wheel_mag = fabsf(raw_omega);
                const float ratio = wheel_mag / max_abs_raw_omega;
                if (ratio < min_ratio) min_ratio = ratio;
            }
            float global_scale = 1.0f;
            if (min_ratio < full_ratio && span > 1e-6f)
            {
                global_scale = (min_ratio - zero_ratio) / span;
                if (global_scale < 0.35f) global_scale = 0.35f;
                if (global_scale > 1.0f) global_scale = 1.0f;
            }
            for (int i = 0; i < 4; i++) straight_abs_scale[i] = global_scale;
        }
        // 在反向电流刹停之上叠加运动状态对应的平动速度环，输出轮端力矩后
        // 换算成电流，抑制平动/小陀螺刹停过程中的横向和纵向跑偏。
        float brake_translation_loop_current[4] = {0.0f, 0.0f, 0.0f, 0.0f};
        if (!stop_brake_released && !translation_brake_cutoff &&
            (Stop_Brake_Mode == 1 || Stop_Brake_Mode == 3) && gyro_ok)
        {
            float force_x = 0.0f;
            float force_y = 0.0f;
            bool spin_frame = false;
            if (Stop_Brake_Mode == 1)
            {
                // 纯平移状态：车体系平动速度环，目标 0。
                constexpr float kTransFbDeadband = 0.03f;
                constexpr float kTransFbLpfAlpha = 0.15f;
                float raw_x = Now_Velocity_X;
                float raw_y = Now_Velocity_Y;
                if (fabsf(raw_x) < kTransFbDeadband) raw_x = 0.0f;
                if (fabsf(raw_y) < kTransFbDeadband) raw_y = 0.0f;
                Translation_Fb_Filt_X += kTransFbLpfAlpha * (raw_x - Translation_Fb_Filt_X);
                Translation_Fb_Filt_Y += kTransFbLpfAlpha * (raw_y - Translation_Fb_Filt_Y);
                PID_Translation_X.Set_Target(0.0f);
                PID_Translation_X.Set_Now(Translation_Fb_Filt_X);
                PID_Translation_X.TIM_Calculate_PeriodElapsedCallback();
                PID_Translation_Y.Set_Target(0.0f);
                PID_Translation_Y.Set_Now(Translation_Fb_Filt_Y);
                PID_Translation_Y.TIM_Calculate_PeriodElapsedCallback();
                force_x = PID_Translation_X.Get_Out();
                force_y = PID_Translation_Y.Get_Out();
            }
            else
            {
                // 小陀螺状态：沿用 Reference_Yaw 转到操作系/固定世界系，目标 0。
                spin_frame = true;
                const float heading = Reference_Yaw;
                const float c = arm_cos_f32(heading);
                const float s = arm_sin_f32(heading);
                const float actual_tmp_x = -Now_Velocity_Y;
                const float actual_tmp_y = -Now_Velocity_X;
                const float actual_ref_x = c * actual_tmp_x + s * actual_tmp_y;
                const float actual_ref_y = -s * actual_tmp_x + c * actual_tmp_y;
                PID_Translation_X.Set_Target(0.0f);
                PID_Translation_X.Set_Now(actual_ref_x);
                PID_Translation_X.TIM_Calculate_PeriodElapsedCallback();
                PID_Translation_Y.Set_Target(0.0f);
                PID_Translation_Y.Set_Now(actual_ref_y);
                PID_Translation_Y.TIM_Calculate_PeriodElapsedCallback();
                force_x = PID_Translation_X.Get_Out();
                force_y = PID_Translation_Y.Get_Out();
            }
            if (isnan(force_x)) force_x = 0.0f;
            if (isnan(force_y)) force_y = 0.0f;
            float force_body_x = force_x;
            float force_body_y = force_y;
            if (spin_frame)
            {
                const float heading = Reference_Yaw;
                const float c = arm_cos_f32(heading);
                const float s = arm_sin_f32(heading);
                const float force_tmp_x = c * force_x - s * force_y;
                const float force_tmp_y = s * force_x + c * force_y;
                force_body_x = -force_tmp_y;
                force_body_y = -force_tmp_x;
            }
            for (int i = 0; i < 4; i++)
            {
                const float force_wheel =
                    force_body_x * arm_cos_f32(Wheel_Azimuth[i]) +
                    force_body_y * arm_sin_f32(Wheel_Azimuth[i]);
                const float wheel_torque = 0.5f * Wheel_Radius * force_wheel;
                brake_translation_loop_current[i] =
                    wheel_torque / Params::chassis_torque_constant;
            }
        }
        // 四轮已经刹到接近零但车身仍可能因惯性/滑动继续旋转。
        // 轮速编码器此时看不到旋转，必须用陀螺实际角速度继续给反向横摆力矩。
        // 从头几拍就给，不等到轮速归零才介入；角速度低于死区时不输出并清积分，
        // 避免停稳等待期间积分把静止的车重新驱动成震颤。
        float brake_yaw_loop_current = 0.0f;
        // 纯平移直行使用较轻的横摆力矩微调（主回正由上面的轮速目标完成）；
        // 纯平移刹停（直线/横移）没有轮速 PID 可跟踪，使用独立的高增益横摆环与限幅；
        // 旋转/小陀螺仍走原来的 yaw_rate_loop 参数，路径和数值都不变。
        if (translation_brake)
        {
            PID_YawRate.Set_K_P(Params::chassis_stop_brake_straight_yaw_kp);
            PID_YawRate.Set_K_I(Params::chassis_stop_brake_straight_yaw_ki);
        }
        else
        {
            PID_YawRate.Set_K_P(Params::chassis_yaw_rate_loop_kp);
            PID_YawRate.Set_K_I(Params::chassis_yaw_rate_loop_ki);
        }
        if (!stop_brake_released && !translation_brake_cutoff && gyro_ok)
        {
            const float yaw_rate_now = Get_Now_AHRS_Omega();
            float yaw_rate_target = 0.0f;
            if (translation_brake && Straight_Heading_Valid && Is_Gyro_Yaw_Angle_Valid() &&
                max_abs_raw_omega >= Params::chassis_stop_brake_straight_heading_min_omega)
            {
                // 车轮还在滚动时把车头拉回进入纯平移时锁下的航向；航向误差换算出
                // 允许的角速度目标并限幅，避免把制动误差放大成反向甩尾。轮速降到
                // heading_min_omega 以下后目标回 0，只做角速度阻尼，绝不靠静止时转轮回正。
                float heading_error = Straight_Heading_Radian - Get_Gyro_Yaw_Angle();
                heading_error = atan2f(sinf(heading_error), cosf(heading_error));
                yaw_rate_target = Params::chassis_straight_heading_kp * heading_error;
                const float rate_max = Params::chassis_straight_heading_rate_max;
                if (yaw_rate_target >  rate_max) yaw_rate_target =  rate_max;
                if (yaw_rate_target < -rate_max) yaw_rate_target = -rate_max;
            }
            if (fabsf(yaw_rate_now) >= Params::chassis_yaw_rate_loop_deadband ||
                fabsf(yaw_rate_target) >= Params::chassis_yaw_rate_loop_deadband)
            {
                PID_YawRate.Set_Target(yaw_rate_target);
                PID_YawRate.Set_Now(yaw_rate_now);
                PID_YawRate.TIM_Calculate_PeriodElapsedCallback();
                float yaw_torque = PID_YawRate.Get_Out();
                if (isnan(yaw_torque)) yaw_torque = 0.0f;
                brake_yaw_loop_current = yaw_torque / Params::chassis_torque_constant;
                if (translation_brake && Params::chassis_stop_brake_straight_yaw_current_max > 0.0f)
                {
                    const float yaw_current_max = Params::chassis_stop_brake_straight_yaw_current_max;
                    if (brake_yaw_loop_current >  yaw_current_max)
                        brake_yaw_loop_current =  yaw_current_max;
                    if (brake_yaw_loop_current < -yaw_current_max)
                        brake_yaw_loop_current = -yaw_current_max;
                }
            }
            else
            {
                PID_YawRate.Set_Integral_Error(0.0f);
            }
        }
        if (stop_brake_released)
        {
            // 确认停稳后清掉外环积分，下一次刹停从零开始。
            PID_YawRate.Set_Integral_Error(0.0f);
            PID_Translation_X.Set_Integral_Error(0.0f);
            PID_Translation_Y.Set_Integral_Error(0.0f);
            Translation_Fb_Filt_X = 0.0f;
            Translation_Fb_Filt_Y = 0.0f;
            // 快速反向常先松杆停一下再反推；短停(< hold_ticks)保留原航向参考，
            // 新方向起步继续把车头拉回原来的直线。静止够久(>2 s)才清参考，下次起步重锁。
            if (Straight_Heading_Valid)
            {
                const int stop_hold_ticks = Params::chassis_straight_heading_stop_hold_ticks;
                if (Straight_Heading_Stop_Ticks < stop_hold_ticks)
                {
                    ++Straight_Heading_Stop_Ticks;
                }
                if (Straight_Heading_Stop_Ticks >= stop_hold_ticks)
                {
                    Straight_Heading_Valid = false;
                }
            }
        }
        // 纯平移（含直线与横移）单轮总上限跟随纯平移制动上限，不再被通用 3.5 A 钳回；
        // 纯平移刹停再额外给横摆环 headroom，让“加大一侧制动、减小另一侧”能同时发生。
        // 旋转/小陀螺仍用原来的 stop_brake_total_current_max，行为和数值都不变。
        const float base_brake_limit =
            (Stop_Brake_Mode == 1) ? Params::chassis_stop_brake_translation_current_max
                                   : STOP_BRAKE_TOTAL_CURRENT_MAX;
        const float brake_total_limit =
            (base_brake_limit > 0.0f)
                ? base_brake_limit +
                      ((translation_brake && Params::chassis_stop_brake_straight_yaw_headroom > 0.0f)
                           ? Params::chassis_stop_brake_straight_yaw_headroom
                           : 0.0f)
                : 0.0f;
        // 防抱死只缩放轮速制动/平动修正这一路；同时先算这四路电流的带符号和，
        // 它就是纯平移制动产生的净横摆力矩电流。ABS 削掉落后轮后左右不再平衡，
        // 用公共偏置 -和/4 先把轮速制动本身的横摆力矩配平，再叠加陀螺横摆环做动态回正。
        float wheel_brake_cmd[4] = {0.0f, 0.0f, 0.0f, 0.0f};
        float base_brake_current_sum = 0.0f;
        if (!stop_brake_released)
        {
            for (int i = 0; i < 4; i++)
            {
                float wheel_brake_current =
                    brake_target[i] * brake_scale + brake_translation_loop_current[i];
                if (straight_abs_active)
                {
                    wheel_brake_current *= straight_abs_scale[i];
                }
                wheel_brake_cmd[i] = wheel_brake_current;
                base_brake_current_sum += wheel_brake_current;
            }
        }
        const float yaw_balance_current =
            straight_brake ? (-0.25f * base_brake_current_sum) : 0.0f;
        float yaw_current_request = brake_yaw_loop_current + yaw_balance_current;
        if (translation_brake && Params::chassis_stop_brake_straight_yaw_current_max > 0.0f)
        {
            const float yaw_current_max = Params::chassis_stop_brake_straight_yaw_current_max;
            if (yaw_current_request >  yaw_current_max) yaw_current_request =  yaw_current_max;
            if (yaw_current_request < -yaw_current_max) yaw_current_request = -yaw_current_max;
        }
        for (int i = 0; i < 4; i++)
        {
            float brake_current = 0.0f;
            if (!stop_brake_released)
            {
                // 横摆修正按轮分配：若某一轮已因 ABS 降额，横摆电流只允许它比自身
                // ABS 预算再多 headroom×abs_scale 的制动；反方向（减小制动/主动驱动
                // 该轮）不设这个上限。这样既保住回正力矩，也不会把已掉速的轮子重新
                // 推回抱死，扭矩分配始终优先用仍有力矩余量的轮子。
                float applied_yaw_current = yaw_current_request;
                if (straight_abs_active && applied_yaw_current != 0.0f)
                {
                    const float raw_omega = Motor_Wheel[i].Get_Now_Omega();
                    if (!isnan(raw_omega) && fabsf(raw_omega) > 0.05f)
                    {
                        const float braking_dir = (raw_omega > 0.0f) ? -1.0f : 1.0f;
                        if (applied_yaw_current * braking_dir > 0.0f)
                        {
                            float room = Params::chassis_stop_brake_straight_yaw_headroom *
                                         straight_abs_scale[i];
                            if (room < 0.0f) room = 0.0f;
                            if (fabsf(applied_yaw_current) > room)
                            {
                                applied_yaw_current = braking_dir * room;
                            }
                        }
                    }
                }
                brake_current = wheel_brake_cmd[i] + applied_yaw_current;
                // 轮速制动、平动修正、陀螺横摆修正合起来才是轮胎实际承受的制动电流。
                // 三路各自限幅后相加会远超附着：轮子被刹到滑移后摩擦反而更小，
                // 编码器读数已经很低而车身还在横摆漂移。这里按轮统一钳住总电流，
                // 给陀螺横摆环留出调整空间；轮速降下来后轮速制动自然让出预算。
                if (brake_total_limit > 0.0f)
                {
                    if (brake_current >  brake_total_limit)
                        brake_current =  brake_total_limit;
                    if (brake_current < -brake_total_limit)
                        brake_current = -brake_total_limit;
                }
            }
            // 起步基准取电机实测电流，不能拿功率限制前的请求电流。驱动时请求可能
            // 已到 ±20 A，而功率环实际只放行了几安；沿用请求值会让斜率限制先把
            // 反向制动"退"过零点，前几十毫秒仍在按原方向驱动，表现为平动溜车。
            float current_now = Motor_Wheel[i].Get_Now_Current();
            if (isnan(current_now)) current_now = 0.0f;
            const float current_max = Motor_Wheel[i].Get_Current_Max();
            if (current_now >  current_max) current_now =  current_max;
            if (current_now < -current_max) current_now = -current_max;
            float step = brake_current - current_now;
            if (STOP_BRAKE_CURRENT_STEP > 0.0f)
            {
                if (step >  STOP_BRAKE_CURRENT_STEP) step =  STOP_BRAKE_CURRENT_STEP;
                if (step < -STOP_BRAKE_CURRENT_STEP) step = -STOP_BRAKE_CURRENT_STEP;
            }
            float next_current = current_now + step;
            if (fabsf(next_current) < 0.005f) next_current = 0.0f;
            Last_Target_Wheel_Current[i] = next_current;
            Target_Wheel_Current[i] = next_current;
        }
    }
    else
    {
        // 恢复驱动即退出刹停保持，下次松杆重新累计静默拍数。
        Stop_Brake_Quiet_Ticks = 0U;
        Stop_Brake_Latched = false;
        Translation_Brake_Cutoff_Latched = false;
        Straight_Heading_Stop_Ticks = 0U;
        // 按操作手原始指令记住这次运动的类型；松手后原始目标变0时不改标志，
        // 让斜坡衰减到零进入刹停分支时仍使用这次运动对应的刹停强度。
        const bool commanded_translation =
            fabsf(Target_Velocity_X) > 0.001f || fabsf(Target_Velocity_Y) > 0.001f;
        const bool commanded_rotation = fabsf(Target_Omega) > 0.001f;
        if (commanded_rotation)
        {
            Stop_Brake_Use_Translation = false; // 旋转或混合运动用普通刹停参数
        }
        else if (commanded_translation)
        {
            Stop_Brake_Use_Translation = true;  // 只有纯平移指令才用平移刹停参数
        }
        if (commanded_translation && commanded_rotation)
        {
            Stop_Brake_Mode = 3;  // 小陀螺
        }
        else if (commanded_translation)
        {
            Stop_Brake_Mode = 1;  // 纯平移
        }
        else if (commanded_rotation)
        {
            Stop_Brake_Mode = 2;  // 纯旋转
        }
        // 只有实际运动方向沿车体纵轴(前进/倒车)的纯平移才启用直线刹停分配；
        // Now_Velocity_Y 主导时四轮直行轮速应相近，侧移/斜移时轮速本来就不同幅。
        const float longitudinal_speed = fabsf(Now_Velocity_Y);
        const float lateral_speed = fabsf(Now_Velocity_X);
        Stop_Brake_Longitudinal = (Stop_Brake_Mode == 1) &&
            longitudinal_speed > 0.25f &&
            longitudinal_speed > 2.0f * lateral_speed;

        // 底盘斜坡重力前馈（备用, 当前 gravity_comp_scale=0 不生效）。
        float gravity_force_x = 0.0f;
        float gravity_force_y = 0.0f;
        const float slope_tangent = sqrtf(Slope_Direction_X * Slope_Direction_X +
                                          Slope_Direction_Y * Slope_Direction_Y);
        if (Slope_Direction_Z > 0.3f && slope_tangent > Params::chassis_gravity_comp_deadband)
        {
            const float gravity_comp_gain = Params::chassis_mass * Params::chassis_gravity_acceleration
                                          * Params::chassis_gravity_comp_scale
                                          * Params::chassis_gravity_comp_sign;
            gravity_force_x = gravity_comp_gain * Slope_Direction_X;
            gravity_force_y = gravity_comp_gain * Slope_Direction_Y;
            const float gravity_force_abs = sqrtf(gravity_force_x * gravity_force_x +
                                                  gravity_force_y * gravity_force_y);
            const float gravity_force_max = Params::chassis_gravity_comp_force_max;
            if (gravity_force_abs > gravity_force_max)
            {
                const float scale = gravity_force_max / gravity_force_abs;
                gravity_force_x *= scale;
                gravity_force_y *= scale;
            }
        }

        // 每个控制环的四轮输出各自独立缩放，不把不同环的结果混在一起缩放。
        // 轮速环、角速度外环、平动外环使用同一套四轮比例限幅规则和相同上限。
        float wheel_pid_torque[4] = {0.0f, 0.0f, 0.0f, 0.0f};
        float yaw_loop_torque[4] = {0.0f, 0.0f, 0.0f, 0.0f};
        float translation_loop_torque[4] = {0.0f, 0.0f, 0.0f, 0.0f};
        for (int i = 0; i < 4; i++)
        {
            wheel_pid_torque[i] = PID_Wheel[i].Get_Unsaturated_Out();
            yaw_loop_torque[i] = Yaw_Loop_Torque[i];
            translation_loop_torque[i] = Translation_Loop_Torque[i];
            if (isnan(wheel_pid_torque[i])) wheel_pid_torque[i] = 0.0f;
            if (isnan(yaw_loop_torque[i])) yaw_loop_torque[i] = 0.0f;
            if (isnan(translation_loop_torque[i])) translation_loop_torque[i] = 0.0f;
        }
        auto scale_torque_group = [&](float values[4]) {
            float scale = 1.0f;
            for (int i = 0; i < 4; i++)
            {
                float torque_limit = Params::chassis_wheel_pid_out_max[i];
                const float current_torque_limit =
                    Motor_Wheel[i].Get_Current_Max() * Params::chassis_torque_constant;
                if (current_torque_limit > 0.0f &&
                    (torque_limit <= 0.0f || current_torque_limit < torque_limit))
                {
                    torque_limit = current_torque_limit;
                }
                if (torque_limit > 0.0f && fabsf(values[i]) > torque_limit)
                {
                    const float candidate_scale = torque_limit / fabsf(values[i]);
                    if (candidate_scale < scale) scale = candidate_scale;
                }
            }
            for (int i = 0; i < 4; i++) values[i] *= scale;
        };
        scale_torque_group(wheel_pid_torque);
        scale_torque_group(yaw_loop_torque);
        scale_torque_group(translation_loop_torque);

        for (int i = 0; i < 4; i++)
        {
            float omega_now = Motor_Wheel[i].Get_Now_Omega();
            if (isnan(omega_now)) omega_now = 0.0f;

            // 三个环各自缩放后再叠加。
            float torque_cmd = wheel_pid_torque[i]
                             + yaw_loop_torque[i]
                             + translation_loop_torque[i];

            // 备用斜坡重力前馈: 整车前馈力投影到该轮方向, 乘轮半径得力臂扭矩。
            const float gravity_force_wheel =
                gravity_force_x * arm_cos_f32(Wheel_Azimuth[i]) +
                gravity_force_y * arm_sin_f32(Wheel_Azimuth[i]);
            torque_cmd += gravity_force_wheel * Wheel_Radius;

            // M3508: 输出力矩 = 电流 × torque_constant, 所以电流 = 力矩 / torque_constant。
            float current = torque_cmd / Params::chassis_torque_constant;

            // 动摩擦前馈: 沿目标转动方向补一个很小的经验电流, 单位 A。
            if (Target_Wheel_Omega[i] > Wheel_Resistance_Omega_Threshold)
                current += Dynamic_Resistance_Wheel_Current[i];
            else if (Target_Wheel_Omega[i] < -Wheel_Resistance_Omega_Threshold)
                current -= Dynamic_Resistance_Wheel_Current[i];
            else
                current += omega_now / Wheel_Resistance_Omega_Threshold
                         * Dynamic_Resistance_Wheel_Current[i];

            // 电流指令变化率限制: 每 2 ms 最多变化 ±step A, 不是幅值上限。
            // 换向时从正向驱动电流切到反向制动电流，step 直接从 1.5 A 起步，
            // 不再被旧的 0.5 A 斜率拖掉几十毫秒（同步自 session-33ee7b57）。
            const float current_step = Params::chassis_current_step_normal;
            float step = current - Last_Target_Wheel_Current[i];
            if (step >  current_step) step =  current_step;
            if (step < -current_step) step = -current_step;
            current = Last_Target_Wheel_Current[i] + step;
            Last_Target_Wheel_Current[i] = current;
            Target_Wheel_Current[i] = current;
        }
    }

    // 把刚算出的四轮目标电流发给 C620; 失能时强制发 0。
    for (int i = 0; i < 4; i++)
    {
        Motor_Wheel[i].Set_Control_Method(Motor_DJI_Control_Method_CURRENT);
        Motor_Wheel[i].Set_Target_Current(disabled ? 0.0f : Target_Wheel_Current[i]);
    }

    // 每个电机先算本拍的预测功率, 再按底盘总可用功率统一下发功率因数。
    for (int i = 0; i < 4; i++)
    {
        Motor_Wheel[i].TIM_Calculate_PeriodElapsedCallback();
    }

    _Power_Limit_Control();

    // 各电机按 Wheel_Factor 限功率、钳到 Current_Max=20A, 最后才生成发往电调的电流帧。
    for (int i = 0; i < 4; i++)
    {
        Motor_Wheel[i].TIM_Power_Limit_After_Calculate_PeriodElapsedCallback();
    }
}

/**
 * @brief 功率控制
 *
 */
void Class_Chassis::_Power_Limit_Control()
{
    // 外环直接给出修正后的功率上限；该值就是本次功率限制的目标，不再有功率PID内环。
    Power_Budget = Power_Limit_Max;
    if (Chassis_Control_Type == Chassis_Control_Type_DISABLE)
    {
        Wheel_Factor = 1.0f;
        return;
    }
    // 求出0~1的公共电流缩放系数k。四轮原目标电流均乘同一个k，保持轮间电流/力矩比例。
    Wheel_Factor = __Calculate_Power_Scale(Power_Budget);
    if (Wheel_Factor < 0.0f) Wheel_Factor = 0.0f;
    if (Wheel_Factor > 1.0f) Wheel_Factor = 1.0f;

    for (int i = 0; i < 4; i++)
    {
        float requested_current = Motor_Wheel[i].Get_Target_Current();
        const float current_max = Motor_Wheel[i].Get_Current_Max();
        if (requested_current > current_max) requested_current = current_max;
        if (requested_current < -current_max) requested_current = -current_max;
        // 实际写入电调的值 = 轮速PID算出的目标电流 × k。
        Motor_Wheel[i].Set_Target_Current(requested_current * Wheel_Factor);
    }
}

/**
 * @brief 用四轮功率模型反解公共电流缩放系数k
 *
 * 单轮模型: P_i(kI_i)=K2*I_i^2*k^2 + K0*I_i*w_i*k + (K1*w_i^2+A)。
 * 四轮求和: P(k)=a*k^2+b*k+c。I_i为功率限制前轮速PID给出的目标电流，w_i为实测转子角速度。
 * k限定0~1；若k=1时总功率就不超过目标，返回1不放大电流。若超限，取使总功率等于目标的较大根。
 */
float Class_Chassis::__Calculate_Power_Scale(float power_target)
{
    float a = 0.0f;
    float b = 0.0f;
    float c = 0.0f;
    for (int i = 0; i < 4; i++)
    {
        float current = Motor_Wheel[i].Get_Target_Current();
        const float current_max = Motor_Wheel[i].Get_Current_Max();
        if (current > current_max) current = current_max;
        if (current < -current_max) current = -current_max;
        const float omega = Motor_Wheel[i].Get_Rotor_Omega();
        const float k0 = Motor_Wheel[i].Get_Power_K_0();
        const float k1 = Motor_Wheel[i].Get_Power_K_1();
        const float k2 = Motor_Wheel[i].Get_Power_K_2();
        const float constant = Motor_Wheel[i].Get_Power_A();
        if (isnan(current) || isnan(omega) || isnan(k0) || isnan(k1) || isnan(k2) || isnan(constant)) continue;
        a += k2 * current * current;
        b += k0 * current * omega;
        c += k1 * omega * omega + constant;
    }

    const float power_at_full_current = a + b + c;
    if (power_at_full_current <= power_target)
    {
        return 1.0f; // 请求本身不超限，不缩放，更不能放大电流。
    }

    if (a <= 1e-12f)
    {
        return 1.0f; // 四轮请求电流均为0，缩放电流无法改变模型的静止功耗项。
    }

    // P(k)是开口向上的抛物线。先找[0,1]内的最低可达功率点。
    float vertex = -b / (2.0f * a);
    if (vertex < 0.0f) vertex = 0.0f;
    if (vertex > 1.0f) vertex = 1.0f;
    const float min_power = a * vertex * vertex + b * vertex + c;

    // 目标低于这条曲线能降到的最小功率：选[0,1]内让功率最小的k（尽力减小）。
    if (power_target <= min_power)
    {
        return vertex;
    }

    // 目标位于最低点与k=1功率之间，求 P(k)=target 的两个根，取较大的可行根。
    const float discriminant = b * b - 4.0f * a * (c - power_target);
    if (discriminant <= 0.0f)
    {
        return vertex;
    }
    float root = sqrtf(discriminant);
    float k = (-b + root) / (2.0f * a);
    if (k < 0.0f) k = 0.0f;
    if (k > 1.0f) k = 1.0f;
    return k;
}

void Class_Chassis::Velocity_Ramp_Update()
{
    // 底盘目标速度的唯一一层斜坡: 交互层 Set_Target_* 给原始内部目标, 这里每2ms限制变化量。
    // 平动斜坡在操作系（前/右）里做，再按 Reference_Yaw 旋转回内部底盘系；这样小陀螺时
    // 目标不会在旋转的底盘系里被两轴分别限速，平动方向不会被拧偏。旋转斜坡仍在底盘系做。
    static bool prev_disabled = true;
    const bool now_disabled = (Chassis_Control_Type == Chassis_Control_Type_DISABLE);
    const float cos_yaw = arm_cos_f32(Reference_Yaw);
    const float sin_yaw = arm_sin_f32(Reference_Yaw);

    auto Internal_To_Operator = [&](float internal_x, float internal_y,
                                    float &forward, float &right) {
        // 与交互层正向映射严格互逆：
        //   tmp = R(Reference_Yaw) * (forward, right)，Target = (-tmp_y, -tmp_x)。
        forward = -cos_yaw * internal_y - sin_yaw * internal_x;
        right   =  sin_yaw * internal_y - cos_yaw * internal_x;
    };
    auto Operator_To_Internal = [&](float forward, float right,
                                    float &internal_x, float &internal_y) {
        const float tmp_x = forward * cos_yaw - right * sin_yaw;
        const float tmp_y = forward * sin_yaw + right * cos_yaw;
        internal_x = -tmp_y;
        internal_y = -tmp_x;
    };

    if (now_disabled)
    {
        Target_Velocity_X_Smooth = 0.0f;
        Target_Velocity_Y_Smooth = 0.0f;
        Target_Omega_Smooth = 0.0f;
        Target_Velocity_Forward_Smooth = 0.0f;
        Target_Velocity_Right_Smooth = 0.0f;
        Reverse_Boost_Forward = false;
        Reverse_Boost_Right = false;
        Reverse_Boost_Omega = false;
        prev_disabled = true;
        return;
    }
    if (prev_disabled)
    {
        // 刚从失能恢复: 平滑起点取当前实测, 避免拿0和实际速度之间的突变去冲击电机。
        Internal_To_Operator(Now_Velocity_X, Now_Velocity_Y,
                             Target_Velocity_Forward_Smooth,
                             Target_Velocity_Right_Smooth);
        Operator_To_Internal(Target_Velocity_Forward_Smooth,
                             Target_Velocity_Right_Smooth,
                             Target_Velocity_X_Smooth,
                             Target_Velocity_Y_Smooth);
        Target_Omega_Smooth = 0.0f;
        Reverse_Boost_Forward = false;
        Reverse_Boost_Right = false;
        Reverse_Boost_Omega = false;
        prev_disabled = false;
        return;
    }

    float target_forward = 0.0f;
    float target_right = 0.0f;
    Internal_To_Operator(Target_Velocity_X, Target_Velocity_Y,
                         target_forward, target_right);

    const float max_step_lin_accel = Params::chassis_ramp_step_lin_accel;
    const float max_step_lin_decel = Params::chassis_ramp_step_lin_decel;
    const float max_step_ang_accel = Params::chassis_ramp_step_ang_accel;
    const float max_step_ang_decel = Params::chassis_ramp_step_ang_decel;

    // 换向加速：手柄把目标从正拉到负（或反过来）时置位，直到平滑目标追上新的
    // 反向目标才退出。中途穿零后仍保持置位，整段都用减速步长（大步长）当作
    // 反向加速步长；否则过零后会退回很小的普通起步步长，反向要等 0.25 s 以上。
    auto update_reverse_boost = [](bool &boost, float target, float smooth) {
        if (fabsf(target) < 1e-6f)
        {
            boost = false;
            return;
        }
        if (boost)
        {
            if ((target > 0.0f && smooth >= target) ||
                (target < 0.0f && smooth <= target))
            {
                boost = false;
            }
        }
        else if (target * smooth < 0.0f)
        {
            boost = true;
        }
    };
    update_reverse_boost(Reverse_Boost_Forward, target_forward,
                         Target_Velocity_Forward_Smooth);
    update_reverse_boost(Reverse_Boost_Right, target_right,
                         Target_Velocity_Right_Smooth);
    update_reverse_boost(Reverse_Boost_Omega, Target_Omega,
                         Target_Omega_Smooth);

    float d_forward = target_forward - Target_Velocity_Forward_Smooth;
    float d_right = target_right - Target_Velocity_Right_Smooth;
    float dw  = Target_Omega - Target_Omega_Smooth;
    // 目标变化方向与当前平滑值相反 => 正在减速(含回零和换向过零前), 用减速大步长;
    // 同向普通加速或从零起步 => 用较小加速步长。换向置位期间全程用大步长。
    const float step_forward = (Reverse_Boost_Forward ||
                                Target_Velocity_Forward_Smooth * d_forward < 0.0f)
                                   ? max_step_lin_decel : max_step_lin_accel;
    const float step_right = (Reverse_Boost_Right ||
                              Target_Velocity_Right_Smooth * d_right < 0.0f)
                                 ? max_step_lin_decel : max_step_lin_accel;
    const float step_w = (Reverse_Boost_Omega ||
                          Target_Omega_Smooth * dw < 0.0f)
                             ? max_step_ang_decel : max_step_ang_accel;
    if      (d_forward >  step_forward) d_forward =  step_forward;
    else if (d_forward < -step_forward) d_forward = -step_forward;
    if      (d_right >  step_right) d_right =  step_right;
    else if (d_right < -step_right) d_right = -step_right;
    if      (dw >  step_w) dw =  step_w;
    else if (dw < -step_w) dw = -step_w;
    Target_Velocity_Forward_Smooth += d_forward;
    Target_Velocity_Right_Smooth += d_right;
    Target_Omega_Smooth += dw;

    const float dead_zone = 0.005f;
    if (fabsf(Target_Velocity_Forward_Smooth) < dead_zone) Target_Velocity_Forward_Smooth = 0.0f;
    if (fabsf(Target_Velocity_Right_Smooth) < dead_zone) Target_Velocity_Right_Smooth = 0.0f;
    if (fabsf(Target_Omega_Smooth) < dead_zone) Target_Omega_Smooth = 0.0f;

    // 操作系平滑目标按当前参考角转回底盘内部系，供逆解、轮速 PID 和外环使用。
    Operator_To_Internal(Target_Velocity_Forward_Smooth,
                         Target_Velocity_Right_Smooth,
                         Target_Velocity_X_Smooth,
                         Target_Velocity_Y_Smooth);
}

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
