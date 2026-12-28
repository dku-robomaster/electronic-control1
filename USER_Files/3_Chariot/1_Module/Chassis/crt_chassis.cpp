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

    // 纯平移松杆后的轮速闭环受控刹停：覆盖上面的逆解目标，交给轮速 PID 跟踪。
    Controlled_Brake_Update();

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
        // 纯平移：整车角速度目标 0，用 AHRS 的世界竖直轴实际角速度做闭环。
        // 输出为每轮同号的力矩修正 N·m，和轮速 PID 力矩一起统一缩放。
        PID_YawRate.Set_Target(0.0f);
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
 * @brief 纯平移松杆刹停：沿进入刹停时的固定操作系方向按限定减速度降到 0。
 *
 * 不再用开环反向电流锁轮。目标轮速由刚体减速轨迹逆解得到，四轮轮速 PID 跟踪；
 * 同时按目标减速度给轮端制动前馈。某一轮实际转速落后目标（被地面拖慢、将要抱死）
 * 时，先清掉该轮积分，再按落后量撤掉前馈，轮速误差反向驱动轮子继续滚动。
 * 这样制动强度由轮胎附着决定，而不是由当前限幅决定；加载轴仍按 EBD 系数多出力。
 */
void Class_Chassis::Controlled_Brake_Update()
{
    constexpr float kCommandEpsilon = 0.001f;
    const bool disabled = (Chassis_Control_Type == Chassis_Control_Type_DISABLE);
    const bool operator_released =
        fabsf(Target_Velocity_X) < kCommandEpsilon &&
        fabsf(Target_Velocity_Y) < kCommandEpsilon &&
        fabsf(Target_Omega)      < kCommandEpsilon;
    const bool dead_zone = !disabled &&
        fabsf(Target_Velocity_X_Smooth) < 0.01f &&
        fabsf(Target_Velocity_Y_Smooth) < 0.01f &&
        fabsf(Target_Omega_Smooth)    < 0.01f;
    const bool brake_request = !disabled && (operator_released || dead_zone);

    if (!brake_request || Stop_Brake_Mode != 1)
    {
        Controlled_Brake_Active = false;
        for (int i = 0; i < 4; i++)
        {
            Brake_Feedforward_Torque[i] = 0.0f;
        }
        return;
    }

    const float dt = Params::chassis_outer_loop_d_t;
    const float c = arm_cos_f32(Reference_Yaw);
    const float s = arm_sin_f32(Reference_Yaw);
    if (!Controlled_Brake_Active)
    {
        // 内部底盘系 -> 操作系（与 Velocity_Ramp_Update 互逆），以进入刹停时的
        // 实测平动速度为轨迹初值。之后只在操作系里缩短速度模长，方向保持不变。
        Controlled_Brake_Forward = -c * Now_Velocity_Y - s * Now_Velocity_X;
        Controlled_Brake_Right   =  s * Now_Velocity_Y - c * Now_Velocity_X;
        Controlled_Brake_Active = true;
        for (int i = 0; i < 4; i++)
        {
            // 丢掉驱动阶段残留的轮速积分，避免松杆后积分仍按旧方向出力。
            PID_Wheel[i].Set_Integral_Error(0.0f);
        }
    }

    const float decel = Params::chassis_brake_control_decel_linear;
    const float v_mag = sqrtf(Controlled_Brake_Forward * Controlled_Brake_Forward +
                              Controlled_Brake_Right * Controlled_Brake_Right);
    const float v_step = decel * dt;
    if (v_mag <= v_step)
    {
        Controlled_Brake_Forward = 0.0f;
        Controlled_Brake_Right = 0.0f;
    }
    else
    {
        const float k = (v_mag - v_step) / v_mag;
        Controlled_Brake_Forward *= k;
        Controlled_Brake_Right *= k;
    }

    // 操作系速度 -> 内部底盘系，得到这一刻刚体减速轨迹的平移速度。
    const float tmp_x = Controlled_Brake_Forward * c - Controlled_Brake_Right * s;
    const float tmp_y = Controlled_Brake_Forward * s + Controlled_Brake_Right * c;
    const float vx = -tmp_y;
    const float vy = -tmp_x;
    const float v_mag_now = sqrtf(vx * vx + vy * vy);

    // 防偏航：实测横摆角速度为正时给一个反向旋转轮速目标，让四轮产生反向横摆力矩。
    // 这是轮速目标而非附加力矩，轮速环会真正执行；限幅防止正常减速被干扰。
    const bool gyro_ok = (AHRS_Chassis != nullptr) &&
                         (AHRS_Chassis->Get_Status() == AHRS_BMI088_Status_ENABLE);
    float omega_target = 0.0f;
    if (gyro_ok)
    {
        omega_target = -Params::chassis_brake_control_yaw_rate_kp * Get_Now_AHRS_Omega();
        const float omega_max = Params::chassis_brake_control_yaw_rate_max;
        if (omega_target >  omega_max) omega_target =  omega_max;
        if (omega_target < -omega_max) omega_target = -omega_max;
    }

    // 只按刚体减速轨迹算制动前馈；不用实测加速度，避免滑移时正反馈。
    float brake_force_x = 0.0f;
    float brake_force_y = 0.0f;
    if (v_mag_now > 1e-4f)
    {
        float fade = v_mag_now / 0.15f;
        if (fade > 1.0f) fade = 1.0f;
        const float brake_force = Params::chassis_mass * decel * fade;
        brake_force_x = -brake_force * vx / v_mag_now;
        brake_force_y = -brake_force * vy / v_mag_now;
    }

    constexpr float kProjectionToMecanum = 1.41421356237f;
    const float kForceToTorque = Wheel_Radius / (2.0f * 1.41421356237f);
    const float ff_max = Params::chassis_brake_control_ff_max;
    const float slip_band = Params::chassis_brake_control_slip_band;
    for (int i = 0; i < 4; i++)
    {
        const float cos_az = arm_cos_f32(Wheel_Azimuth[i]);
        const float sin_az = arm_sin_f32(Wheel_Azimuth[i]);
        const float trans_proj = vx * cos_az + vy * sin_az;
        const float rot_proj = omega_target * Wheel_To_Core_Distance[i] *
                               arm_sin_f32(Wheel_Azimuth[i] - Wheel_Position_Angle[i]);
        const float target_omega =
            (kProjectionToMecanum * trans_proj + rot_proj) / Wheel_Radius;
        Target_Wheel_Omega[i] = target_omega;

        const float force_proj = brake_force_x * cos_az + brake_force_y * sin_az;
        float ff = kForceToTorque * force_proj;

        // 轴荷转移补偿：加载轴全量前馈，未加载轴降额，减少它先于加载轴滑死。
        if (Stop_Brake_Direction_Valid)
        {
            const bool is_rear_axle = (i == 0 || i == 1);
            if (Stop_Brake_Forward)
            {
                if (is_rear_axle) ff *= Params::chassis_stop_brake_rear_scale;
            }
            else
            {
                if (!is_rear_axle) ff *= Params::chassis_stop_brake_front_scale;
            }
        }

        float actual_now = Motor_Wheel[i].Get_Now_Omega();
        if (isnan(actual_now)) actual_now = 0.0f;
        const float sign_target = (target_omega > 0.0f) ? 1.0f :
                                  ((target_omega < 0.0f) ? -1.0f : 0.0f);
        if (sign_target == 0.0f || fabsf(target_omega) < 1e-4f)
        {
            ff = 0.0f;
        }
        else
        {
            // slip > 0: 轮子实际转速低于刚体目标（被地面拖慢/将要抱死）。
            // 清掉轮速 PI 积分并线性撤前馈，由轮速误差驱动轮子恢复滚动。
            const float slip = (target_omega - actual_now) * sign_target;
            if (slip > 0.0f)
            {
                PID_Wheel[i].Set_Integral_Error(0.0f);
                if (slip_band > 1e-4f)
                {
                    float ff_scale = 1.0f - slip / slip_band;
                    if (ff_scale < 0.0f) ff_scale = 0.0f;
                    ff *= ff_scale;
                }
            }
        }
        if (ff >  ff_max) ff =  ff_max;
        if (ff < -ff_max) ff = -ff_max;
        Brake_Feedforward_Torque[i] = ff;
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

    // 失能时清四轮 PID。受控刹停期间即使平滑目标进死区，轮速 PID 也继续跟踪减速轨迹；
    // 其他运动模式的零指令死区仍交给后面的开环刹停分支处理，这里清 PID 防止积分残留。
    if (disabled || (dead_zone && !Controlled_Brake_Active))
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
        Stop_Brake_Quiet_Ticks = 0U;
        Stop_Brake_Direction_Valid = false;
        for (int i = 0; i < 4; i++)
        {
            Target_Wheel_Current[i] = 0.0f;
            Last_Target_Wheel_Current[i] = 0.0f;
        }
    }
    else if ((dead_zone || operator_released) && !Controlled_Brake_Active)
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
        // AHRS 在线时车体停稳要同时满足轮速和横摆角速度都低；陀螺不在线退回只看轮速。
        // 轮速用整车静止门限 0.3 rad/s（chassis_stop_omega_deadband），不用 0.15 的渐退门限：
        // 轮子在 0.15~0.3 渐退区里抖动时也要能累计静稳拍数，否则永远释放不了制动。
        const bool body_quiet =
            (max_abs_raw_omega < Params::chassis_stop_omega_deadband) &&
            (!gyro_ok || abs_yaw_rate < Params::chassis_stop_brake_yaw_rate_deadband);
        if (body_quiet)
        {
            if (STOP_BRAKE_HOLD_TICKS > 0 && Stop_Brake_Quiet_Ticks < STOP_BRAKE_HOLD_TICKS)
            {
                ++Stop_Brake_Quiet_Ticks;
            }
        }
        else
        {
            Stop_Brake_Quiet_Ticks = 0U;
        }
        const bool stop_brake_released =
            (STOP_BRAKE_HOLD_TICKS > 0) && (Stop_Brake_Quiet_Ticks >= STOP_BRAKE_HOLD_TICKS);

        // 四轮统一渐退：用最大轮速决定整体制动力比例，绝不按单轮硬切。
        // 单轮先撤掉制动而其余轮子还在刹，会在即将停住时产生不对称横摆冲量。
        const float brake_fade_high = 2.0f * STOP_BRAKE_OMEGA_DEADBAND;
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
        if (!stop_brake_released)
        {
            for (int i = 0; i < 4; i++)
            {
                const float raw_omega = Motor_Wheel[i].Get_Now_Omega();
                if (!isnan(raw_omega) && brake_blend > 0.0f)
                {
                    // 纵向纯平移刹停的载荷转移补偿（EBD）：
                    // 制动时载荷移向前进方向的来向，另一根轴减载、先抱死。
                    // 给减载轴降制动力矩，让它保持滚动；加载轴仍可到原电流上限。
                    float axle_scale = 1.0f;
                    if (Stop_Brake_Mode == 1 && Stop_Brake_Direction_Valid)
                    {
                        const bool is_rear_axle = (i == 0 || i == 1);  // wheel[0]=RB, [1]=LB
                        if (Stop_Brake_Forward)
                        {
                            // 前进制动：后轴减载
                            if (is_rear_axle) axle_scale = Params::chassis_stop_brake_rear_scale;
                        }
                        else
                        {
                            // 倒车制动：前轴减载，实测前轴先失速更严重
                            if (!is_rear_axle) axle_scale = Params::chassis_stop_brake_front_scale;
                        }
                    }
                    brake_target[i] = -STOP_BRAKE_GAIN * raw_omega * brake_blend * axle_scale;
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
        // 在反向电流刹停之上叠加运动状态对应的平动速度环，输出轮端力矩后
        // 换算成电流，抑制平动/小陀螺刹停过程中的横向和纵向跑偏。
        float brake_translation_loop_current[4] = {0.0f, 0.0f, 0.0f, 0.0f};
        if (!stop_brake_released && (Stop_Brake_Mode == 1 || Stop_Brake_Mode == 3) && gyro_ok)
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
        if (!stop_brake_released && gyro_ok)
        {
            const float yaw_rate_now = Get_Now_AHRS_Omega();
            if (fabsf(yaw_rate_now) >= Params::chassis_yaw_rate_loop_deadband)
            {
                PID_YawRate.Set_Target(0.0f);
                PID_YawRate.Set_Now(yaw_rate_now);
                PID_YawRate.TIM_Calculate_PeriodElapsedCallback();
                float yaw_torque = PID_YawRate.Get_Out();
                if (isnan(yaw_torque)) yaw_torque = 0.0f;
                brake_yaw_loop_current = yaw_torque / Params::chassis_torque_constant;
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
        }
        for (int i = 0; i < 4; i++)
        {
            float brake_current = 0.0f;
            if (!stop_brake_released)
            {
                brake_current = brake_target[i] * brake_scale
                                + brake_translation_loop_current[i]
                                + brake_yaw_loop_current;
                // 轮速制动、平动修正、陀螺横摆修正合起来才是轮胎实际承受的制动电流。
                // 三路各自限幅后相加会远超附着：轮子被刹到滑移后摩擦反而更小，
                // 编码器读数已经很低而车身还在横摆漂移。这里按轮统一钳住总电流，
                // 给陀螺横摆环留出调整空间；轮速降下来后轮速制动自然让出预算。
                if (STOP_BRAKE_TOTAL_CURRENT_MAX > 0.0f)
                {
                    if (brake_current >  STOP_BRAKE_TOTAL_CURRENT_MAX)
                        brake_current =  STOP_BRAKE_TOTAL_CURRENT_MAX;
                    if (brake_current < -STOP_BRAKE_TOTAL_CURRENT_MAX)
                        brake_current = -STOP_BRAKE_TOTAL_CURRENT_MAX;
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
            // 记录最后一段纯纵向平移的方向，供松杆刹停的轴荷转移补偿使用。
            // 内部 Target_Y<0 对应物理前进，>0 对应倒车；横移或旋转+平移时不启用轴补偿。
            if (!commanded_rotation &&
                fabsf(Target_Velocity_Y) >= 0.001f &&
                fabsf(Target_Velocity_Y) >= fabsf(Target_Velocity_X))
            {
                Stop_Brake_Forward = (Target_Velocity_Y < 0.0f);
                Stop_Brake_Direction_Valid = true;
            }
            else if (!commanded_rotation)
            {
                Stop_Brake_Direction_Valid = false;
            }
        }
        else if (commanded_rotation)
        {
            Stop_Brake_Direction_Valid = false;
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
            if (Controlled_Brake_Active)
            {
                // 受控刹停：轮速 PID 之外叠加按刚体减速度算的轮端制动前馈（已按滑移/轴荷缩放）。
                wheel_pid_torque[i] += Brake_Feedforward_Torque[i];
            }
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
