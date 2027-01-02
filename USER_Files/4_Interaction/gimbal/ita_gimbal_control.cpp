/**
 * @file ita_gimbal_control.cpp
 * @brief 云台交互控制：Xbox 右摇杆映射目标角速度，并叠加底盘旋转反向补偿
 * @author yssickjgd (1345578933@qq.com)
 * @version 1.0
 * @copyright USTC-RoboWalker (c) 2023-2024
 *
 * 本工程只有一颗 C 板 BMI088，其 Z 轴陀螺用于测量底盘偏航角速度；
 * 独立的云台 IMU 融合通路保持关闭，云台相对角度与角速度由 GM6020 编码器提供。
 */
#include "../robot/ita_robot.h"
#include "3_Chariot/1_Module/Gimbal/Gimbal_Motor/crt_gimbal_bench_id.h"
#include <math.h>

// 反向补偿（底盘偏航前馈）的武装状态。遥测 gyroArm 列直接打这个,
volatile uint8_t Gimbal_Gyro_Compensation_Armed = 0U;

// yaw 控制模式（A 键 toggle）：1 = 速控，0 = 位控。上电默认速控。
volatile uint8_t Gimbal_Yaw_Speed_Mode = 1U;

// 自瞄三模式（电控侧权威状态，X 键短按 2 → 1 → 0 → 2，上电默认 2=AUTO）：
//   0 = OFF/MANUAL：无检测、无瞄准辅助、无视觉云台接管（云台手动）；
//   1 = ASSIST：仅检测 + 瞄准辅助，云台手动（忽略 vision_to_ec 的视觉目标角）；
//   2 = AUTO：视觉链路在线时视觉接管云台目标角 + 检测 + 瞄准辅助。
// 仅当视觉链路在线（Manifold.Get_Status() == Manifold_Status_ENABLE）时 X 键有效；
// 链路掉线期间本状态保留不变，但云台等效为 mode 0（手动），重新上线后恢复原状态。
// Manifold_Data_Update() 把本变量经 ec_to_vision.mode 上报给视觉，由视觉门控检测/辅助。
volatile uint8_t Gimbal_Vision_Work_Mode = 2U;

// 视觉当前是否在驱动目标角（遥测 vassist 列）。
volatile uint8_t Gimbal_Vision_Driving = 0U;

// 反向补偿的内部状态，暴露给遥测。
volatile float Gimbal_Gyro_Compensation_Value = 0.0f;  // 补偿量, rad/s
volatile float Gimbal_Gyro_Angle_Error = 0.0f;  // 累积的世界系角度误差, rad
volatile float Gimbal_Gyro_Chassis_GZ = 0.0f;  // 底盘 Z 轴角速度, rad/s
volatile float Gimbal_Yaw_Speed_Command = 0.0f;  // yaw 总速度目标, rad/s

// 诊断用：把 Gimbal_Control() 内部的几个判据暴露给遥测。
// 0 = 正常执行，1 = 摇杆/电机状态门挡住了（会走保护分支、清空输出）
// 2 = 走进了保护分支
volatile uint8_t Gimbal_Debug_Input_Ok = 0U;  // DR16 在线
volatile uint8_t Gimbal_Debug_Motors_Ok = 0U;  // 两轴电机都 ENABLE

volatile uint8_t Gimbal_Debug_Control_Type = 0xFFU;  // 本拍实际下发的控制类型

// yaw 回车头状态，暴露给遥测（encReady 的 bit3）。
// 0 = 正常，1 = 上电回车头。
volatile uint8_t Gimbal_Yaw_Home_State = 0U;

// 云台归位状态，暴露给遥测第 12 路（home）。
// 0 = 正常（没在归位）
// 1 = 上电归位斜坡中（HOME_RAMP_RATE = 0.80 rad/s）
volatile uint8_t Gimbal_Pitch_Home_State = 0U;

namespace
{
// 单独包起来避免 -Wunused-function 警告。
float SlewToward(float current, float target, float max_step)
{
    const float delta = target - current;
    if (delta > max_step) return current + max_step;
    if (delta < -max_step) return current - max_step;
    return target;
}

// 把绝对角展开到 reference 周围 ±π 的那一圈，返回与 reference 最接近的等价角。
float Unwrap_Near_Reference(float reference, float angle)
{
    constexpr float kPi = 3.14159265358979323846f;
    constexpr float kTwoPi = 6.28318530717958647692f;
    float delta = fmodf(angle - reference, kTwoPi);
    if (delta > kPi) delta -= kTwoPi;
    else if (delta < -kPi) delta += kTwoPi;
    return reference + delta;
}

// 位置环整定增益：位置误差进带内就退回常规积分增益。
float Pitch_Angle_Ki(bool &boost, float target, float now)
{
    if (boost && (Math_Abs(target - now) < GIMBAL_TEST_ANGLE_LEVEL_BAND))
    {
        boost = false;
    }
    return (boost ? GIMBAL_TEST_ANGLE_KI_BOOST : GIMBAL_TEST_PITCH_ANGLE_KI);
}

// 切换积分增益时保持积分项输出连续（I_out = K_I * Integral_Error）。
// 归位结束后把速度环 Ki 从归位档切回常规档，若不按此换算，I 项会瞬间
// 缩小到原来的 1/倍率，顶静摩擦的保持力矩丢失，pitch 会再次掉到静摩擦静差。
void Pitch_Set_K_I_Keep_Output(Class_PID &pid, float new_ki)
{
    const float old_ki = pid.Get_K_I();
    if (Math_Abs(new_ki - old_ki) <= 1e-6f)
    {
        return;
    }
    const float i_out = old_ki * pid.Get_Integral_Error();
    pid.Set_K_I(new_ki);
    if (new_ki > 0.0f)
    {
        pid.Set_Integral_Error(i_out / new_ki);
    }
    else
    {
        pid.Set_Integral_Error(0.0f);
    }
}

// pitch 归位斜坡：把目标角以给定速率推向水平角。
float Pitch_Home_Ramp_Step(float &target, float rate, float dt)
{
    const float d = GIMBAL_TEST_PITCH_HOME_ANGLE - target;
    const float ad = Math_Abs(d);
    // 2026-12-29：原先在 HOME_BAND(0.05 rad≈2.9°) 直接把目标跳到水平，
    // 到位瞬间目标阶跃会让位置/速度环猛推一下再冲过水平。改为只到
    // TAIL_BAND(0.005 rad≈0.29°) 才收口，目标全程连续。
    if (ad <= GIMBAL_TEST_PITCH_HOME_TAIL_BAND)
    {
        target = GIMBAL_TEST_PITCH_HOME_ANGLE;
        return true;
    }
    float r = rate;
    if (ad < GIMBAL_TEST_PITCH_HOME_SLOW_BAND)
    {
        r *= (ad / GIMBAL_TEST_PITCH_HOME_SLOW_BAND);
    }
    float step = r * dt;
    if (step > ad)
    {
        step = ad;
    }
    target += (d > 0.0f) ? step : -step;
    return false;
}

// yaw 回车头斜坡：把目标角推向车头；到位返回 true。
// 到位时清位置环积分，避免残余误差继续攒。
bool Yaw_Home_Ramp_Step(Class_Gimbal &gimbal, float &target, float goal, float rate, float dt)
{
    const float d = goal - target;
    const float ad = Math_Abs(d);
    if (ad <= GIMBAL_TEST_YAW_HOME_BAND)
    {
        target = goal;
        gimbal.Motor_Yaw.PID_Angle.Set_Integral_Error(0.0f);
        gimbal.Motor_Yaw.PID_Omega.Set_Integral_Error(0.0f);
        return true;
    }
    float r = rate;
    if (ad < GIMBAL_TEST_YAW_HOME_SLOW_BAND)
    {
        // 近目标：按比例减速，到位时速度接近 0 ⇒ 不过冲。
        r *= (ad / GIMBAL_TEST_YAW_HOME_SLOW_BAND);
    }
    float step = r * dt;
    if (step > ad)
    {
        step = ad;
    }
    target += (d > 0.0f) ? step : -step;
    return false;
}

// v13：pitch 手动目标靠近操作窗口时的平滑制动。
// 按 v = sqrt(2*a*d) 限制靠近墙的目标角速度，d = 相对底盘目标角到窗口边界的距离
// （操作窗口/机械限位在相对底盘域）。返回本拍实际施加的世界系角速度（正 = 抬头）。
// 旧版靠目标硬钳 + 墙回拉/积分清零，目标撞墙后实际角仍有滞后，表现为限位前"顿一下"。
float Pitch_Stick_Omega_Limited(float omega_world, float rel_target, float dt)
{
    const float decel = GIMBAL_TEST_PITCH_LIMIT_DECEL;
    float step = omega_world * dt;
    if (step > 0.0f)
    {
        const float d = GIMBAL_TEST_PITCH_OP_MAX_ANGLE - rel_target;
        if (d <= 0.0f)
        {
            return 0.0f;
        }
        const float v_max = sqrtf(2.0f * decel * d);
        if (step > (v_max * dt))
        {
            step = v_max * dt;
        }
    }
    else if (step < 0.0f)
    {
        const float d = rel_target - GIMBAL_TEST_PITCH_OP_MIN_ANGLE;
        if (d <= 0.0f)
        {
            return 0.0f;
        }
        const float v_max = sqrtf(2.0f * decel * d);
        if (step < (-v_max * dt))
        {
            step = -v_max * dt;
        }
    }
    return step / dt;
}
}

void Class_Robot::Gimbal_Control()
{
    // A 键：直读键盘位 bit11（采集端把 Xbox A 放在这一位）。
    const uint8_t mode_key_state = DR16.Get_Pad_Button_A();
    const bool mode_key_now = (mode_key_state == DR16_Key_Status_TRIG_FREE_PRESSED) ||
                              (mode_key_state == DR16_Key_Status_PRESSED);

    // 摇杆读取、死区、陀螺补偿、斜坡 —— 都要算。
    const bool input_ok = (DR16.Get_Status() == DR16_Status_ENABLE);
    // 两台电机的在线状态分开看：掉一台不能连坐另一台。
    const bool yaw_ok = (Gimbal.Motor_Yaw.Get_Status() == Motor_DJI_Status_ENABLE);
    const bool pitch_ok = (Gimbal.Motor_Pitch.Get_Status() == Motor_DJI_Status_ENABLE);
    const bool motors_ok = yaw_ok && pitch_ok;

    Gimbal_Debug_Input_Ok = input_ok ? 1U : 0U;
    Gimbal_Debug_Motors_Ok = motors_ok ? 1U : 0U;

    static float ramped_yaw_omega = 0.0f;
    static float ramped_pitch_omega = 0.0f;
    // v16：yaw 摇杆指令一阶低通状态（时间常数 GIMBAL_TEST_YAW_STICK_LPF_TAU）。
    // 抹平 DR16 每帧的摇杆台阶（尤其过死区那一拍 0→0.2 rad/s），避免低速一拍阶跃激起结构模态。
    static float yaw_stick_omega_filtered = 0.0f;

    // 控制周期：TIM2 = 1 kHz。
    constexpr float kControlDt = 0.001f;

    // yaw 的持久绝对目标角：摇杆与陀螺补偿每拍积分进去，松杆后停在原地。
    static float s_yaw_target_abs = 0.0f;
    static bool  s_yaw_target_abs_init = false;

    // yaw 上电回车头斜坡。
    static bool  s_yaw_home_ramp = false;
    // 回车头的目标角（编码器累加角域）：离当前最近的那个车头等价角。
    static float s_yaw_home_goal = 0.0f;
    // 回车头斜坡这一拍的目标角速率（rad/s）。
    // 反向补偿的世界系误差积分拿它当参考：斜坡期间云台本来就在转，
    // 只按摇杆速率算会把"主动回车头"当成世界系漂移攒进积分。
    static float s_yaw_home_ff_rate = 0.0f;
    // 上电回车头是否已经触发过（车头基准建立的那一刻触发一次）。
    static bool  s_yaw_home_started = false;

    // pitch 的持久绝对目标角：与 yaw 同构，按 A 前后手感一致。
    static float s_pitch_target_abs = 0.0f;
    static bool  s_pitch_target_abs_init = false;

    // 上电归位 / B 键复位的斜坡进行中；摇杆一动就让位。
    static bool  s_pitch_home_ramp = false;

    // 本次归位是上电归位(false)还是 B 键复位(true)：两者斜坡速率不同。
    static bool  s_pitch_home_by_key = false;

    // B 键（一键回水平）的边沿检测状态。
    static bool s_pitch_home_key_previous = false;
    static bool s_pitch_home_key_release_seen = false;

    // 归位/复位整定：位置误差进带内之前，位置环用更高的积分增益。
    static bool s_pitch_level_boost = false;

    // 归位整段（斜坡 + 收敛尾巴）进行中：位置环用更高的比例增益，
    // 同时关掉零目标反向制动。
    static bool s_pitch_home_seq = false;
    // 归位整段的超时计数（1 kHz）。
    static uint16_t s_pitch_home_seq_ticks = 0U;

    // 归位尾段稳定判定的计数（1 kHz）：目标角到位后，实际角需连续
    // 满足 |d_home| <= TAIL_BAND 且 |速度| <= SETTLE_OMEGA 才认为稳。
    static uint16_t s_pitch_home_ff_ticks = 0U;
    // 归位尾段总时长计数（1 kHz），超时后无论是否稳都交回常规控制。
    static uint16_t s_pitch_home_tail_timeout_ticks = 0U;

    // 整机：A 键在 yaw 速控和位控之间切换（原声明在下方，移到早退分支之前，
    // 便于台架辨识早退时把边沿锁存一起复位）。
    static bool mode_switch_previous = false;
    static bool mode_switch_release_seen = false;

    // X 键（自瞄三模式）的边沿检测状态：先见松开才武装，防上电/长按连跳。
    static bool s_vision_mode_key_previous = false;
    static bool s_vision_mode_key_release_seen = false;

    // 视觉 / 手动路径的持久状态：原声明在函数中段，移到早退分支之前便于台架复位。
    static bool  s_had_target = false;
    static float s_target_yaw_angle = 0.0f;
    static float s_target_pitch_angle = 0.0f;
    static bool  s_was_vision_mode = false;
    static bool  s_yaw_stick_moving = false;
    static bool  s_yaw_braking = false;
    static uint16_t s_yaw_brake_ticks = 0U;

    // v13：视觉目标在相对底盘软件角域单独保存，避免污染手动世界系目标；
    // 视觉退出那一拍用当前世界角重新初始化手动目标（不跳变）。
    static float s_vision_yaw_target = 0.0f;
    static float s_vision_pitch_target = 0.0f;
    static bool  s_prev_frame_vision = false;

#if GIMBAL_TRACE_ENABLE
    // 台架辨识接管：任一轴被台架驱动（HOLD 时两轴都算被驱动）。
    // 被驱动轴：目标锁到当前角、积分清零（电机层直接输出 PRBS，闭环不发力）；
    // 未被驱动的轴（单轴台架时）：进入台架的那一刻冻结保持目标，保留积分，
    // 正常位置保持（pitch 有重力前馈顶住负载），并屏蔽摇杆/视觉/回正。
    // 结束（FROZEN / IDLE）后下一拍恢复正常控制时目标不跳变。
    {
        const bool bench_driven_yaw = Bench_ID_Driven(BENCH_ID_AXIS_YAW);
        const bool bench_driven_pitch = Bench_ID_Driven(BENCH_ID_AXIS_PITCH);
        static bool s_bench_prev = false;
        static float s_bench_hold_yaw = 0.0f;
        static float s_bench_hold_pitch = 0.0f;
        if (bench_driven_yaw || bench_driven_pitch)
        {
            const float now_yaw = Gimbal.Get_Now_Yaw_Angle();
            const float now_pitch = Gimbal.Get_Now_Pitch_Angle();
            if (!s_bench_prev)
            {
                // 进入台架边沿：冻结非驱动轴的保持目标
                s_bench_hold_yaw = now_yaw;
                s_bench_hold_pitch = now_pitch;
            }
            s_bench_prev = true;

            // 台架目标角是相对底盘/电机域（当前实际角保持），必须关掉世界系换算。
            Gimbal.Set_Yaw_World_Frame(0U);
            Gimbal.Set_Pitch_World_Frame(0U);
            s_prev_frame_vision = false;

            ramped_yaw_omega = 0.0f;
            ramped_pitch_omega = 0.0f;
            yaw_stick_omega_filtered = 0.0f;

            if (bench_driven_yaw)
            {
                s_yaw_target_abs = now_yaw;
                Gimbal.Motor_Yaw.PID_Angle.Set_Integral_Error(0.0f);
                Gimbal.Motor_Yaw.PID_Omega.Set_Integral_Error(0.0f);
                Gimbal.Motor_Yaw.PID_Current.Set_Integral_Error(0.0f);
            }
            else
            {
                s_yaw_target_abs = s_bench_hold_yaw;
            }
            s_yaw_target_abs_init = true;
            s_yaw_home_ramp = false;
            s_yaw_home_goal = now_yaw;
            s_yaw_home_ff_rate = 0.0f;
            // 台架结束后不要因为"车头基准已建立但还没回位"突然触发回车头斜坡。
            s_yaw_home_started = true;

            if (bench_driven_pitch)
            {
                s_pitch_target_abs = now_pitch;
                Gimbal.Motor_Pitch.PID_Angle.Set_Integral_Error(0.0f);
                Gimbal.Motor_Pitch.PID_Omega.Set_Integral_Error(0.0f);
                Gimbal.Motor_Pitch.PID_Current.Set_Integral_Error(0.0f);
            }
            else
            {
                s_pitch_target_abs = s_bench_hold_pitch;
            }
            // 非驱动轴按常规位置环增益保持（可能刚处在归位高增益状态）。
            Gimbal.Motor_Pitch.PID_Angle.Set_K_P(GIMBAL_TEST_PITCH_ANGLE_KP);
            Gimbal.Motor_Pitch.PID_Angle.Set_K_I(GIMBAL_TEST_PITCH_ANGLE_KI);
            s_pitch_target_abs_init = (Gimbal.Get_Pitch_Level_Ready() != 0U);
            s_pitch_home_ramp = false;
            s_pitch_home_by_key = false;
            s_pitch_home_key_previous = false;
            s_pitch_home_key_release_seen = true;
            s_pitch_level_boost = false;
            s_pitch_home_seq = false;
            s_pitch_home_seq_ticks = 0U;
            s_pitch_home_ff_ticks = 0U;
            s_pitch_home_tail_timeout_ticks = 0U;
            Pitch_Set_K_I_Keep_Output(Gimbal.Motor_Pitch.PID_Omega,
                                      GIMBAL_TEST_SPEED_KI);

            mode_switch_previous = false;
            mode_switch_release_seen = false;

            s_had_target = false;
            s_target_yaw_angle = s_yaw_target_abs;
            s_target_pitch_angle = s_pitch_target_abs;
            s_was_vision_mode = false;
            s_yaw_stick_moving = false;
            s_yaw_braking = false;
            s_yaw_brake_ticks = 0U;

            Gimbal.Set_Target_Yaw_Omega(0.0f);
            Gimbal.Set_Target_Yaw_Inertia_Ref_Omega(0.0f);
            Gimbal.Set_Target_Pitch_Omega(0.0f);
            Gimbal.Set_Target_Yaw_Angle(s_yaw_target_abs);
            Gimbal.Set_Target_Pitch_Angle(s_pitch_target_abs);
            Gimbal.Set_Pitch_Home_Ramp_Active(0U);
            Gimbal.Set_Pitch_Home_Ramp_Rate(0.0f);

            Gimbal_Yaw_Home_State = 0U;
            Gimbal_Pitch_Home_State = 0U;
            Gimbal_Gyro_Compensation_Armed = 0U;
            Gimbal_Gyro_Compensation_Value = 0.0f;
            Gimbal_Yaw_Speed_Command = 0.0f;
            Gimbal_Vision_Driving = 0U;
            Gimbal_Debug_Control_Type = 4U;   // 4 = 台架辨识接管
            Gimbal.Set_Gimbal_Control_Type(Gimbal_Control_Type_ANGLE);
            return;
        }
        if (s_bench_prev)
        {
            // 台架结束：下一拍回正常手动路径，目标角切回世界系并从当前世界角起步。
            s_bench_prev = false;
            s_yaw_target_abs = Gimbal.Get_Now_Yaw_World_Angle();
            s_yaw_target_abs_init = true;
            s_pitch_target_abs = Gimbal.Get_Now_Pitch_World_Angle();
            s_pitch_target_abs_init = (Gimbal.Get_Pitch_Level_Ready() != 0U);
            s_target_yaw_angle = s_yaw_target_abs;
            s_target_pitch_angle = s_pitch_target_abs;
            s_prev_frame_vision = false;
        }
    }
#endif

    // ── v13：世界系姿态可用性跳变（IMU 掉线/恢复）时重对齐目标角 ──────
    // 世界系锁定从关闭↔开启切换时，Gimbal 层对目标角的底盘偏移会从 0
    // 变成底盘角或反之；若目标角沿用旧坐标，会瞬间多出/少掉底盘偏航角，
    // 位置环把云台猛甩。跳变当拍把目标角对齐到当前实际角，并清位置积分。
    {
        static bool s_world_ready_prev = false;
        const bool world_ready_now = (Gimbal.Get_World_Ready() != 0U);
        if (world_ready_now != s_world_ready_prev)
        {
            s_world_ready_prev = world_ready_now;
            s_yaw_target_abs = Gimbal.Get_Now_Yaw_World_Angle();
            s_yaw_target_abs_init = true;
            s_target_yaw_angle = s_yaw_target_abs;
            if (s_yaw_home_ramp)
            {
                const float off_now =
                    Gimbal.Get_Now_Yaw_World_Angle() - Gimbal.Get_Now_Yaw_Angle();
                s_yaw_home_goal = Unwrap_Near_Reference(
                    Gimbal.Get_Now_Yaw_World_Angle(),
                    Gimbal.Get_Yaw_Heading_Position() + off_now);
            }
            s_pitch_target_abs = Gimbal.Get_Now_Pitch_World_Angle();
            s_target_pitch_angle = s_pitch_target_abs;
            Gimbal.Motor_Yaw.PID_Angle.Set_Integral_Error(0.0f);
            Gimbal.Motor_Pitch.PID_Angle.Set_Integral_Error(0.0f);
        }
    }

    // 开机时序：BMI088 零偏标定要求底盘静止，而云台回正只依赖编码器基准，
    // 会在标定窗口内就开始转，反作用力矩/振动会把 IMU 静止窗口抖废，导致
    // AHRS 长期 DISABLE（反向补偿=0）。这里先等 IMU 标定完成再放行上电回正；
    // 最多等 2 s，IMU 真坏时也不能把回正永远堵住。
#if !LAUNCHER_BENCH
    static uint32_t s_gimbal_boot_tick = 0U;
    static bool s_gimbal_boot_tick_valid = false;
    if (!s_gimbal_boot_tick_valid)
    {
        s_gimbal_boot_tick_valid = true;
        s_gimbal_boot_tick = HAL_GetTick();
    }
    const bool imu_boot_ok =
        (BMI088_Chassis.Get_Status() == AHRS_BMI088_Status_ENABLE) ||
        ((HAL_GetTick() - s_gimbal_boot_tick) >= 2000U);
#else
    const bool imu_boot_ok = true;
#endif

    // pitch 水平零位没校准前，俯仰角没有物理意义：
    // 持久目标角不初始化、归位斜坡不启动、目标角锁在当前角。
    // 这样基准锁上的那一拍俯仰角怎么跳，位置误差都是 0。
    const bool pitch_level_ready = (Gimbal.Get_Pitch_Level_Ready() != 0U);
    if (!pitch_level_ready)
    {
        s_pitch_target_abs_init = false;
        s_pitch_home_ramp      = false;
        s_pitch_home_seq       = false;
        s_pitch_level_boost    = false;
        s_pitch_home_ff_ticks  = 0U;
        s_pitch_home_tail_timeout_ticks = 0U;
        s_pitch_target_abs     = Gimbal.Get_Now_Pitch_World_Angle();
    }

    // ── yaw 车头基准 ─────────────────────────────────────────────
    // 车头基准没建立前，"回车头"没有意义：不动目标角。
    const bool yaw_heading_ready = (Gimbal.Get_Yaw_Heading_Ready() != 0U);
    if (!yaw_heading_ready)
    {
        s_yaw_home_ramp = false;
    }
    else if ((!s_yaw_home_started) && imu_boot_ok)
    {
        // 基准建立且 IMU 标定完成：上电把 yaw 拉回车头。目标取离当前最近的
        // 等价角，免得绕远路（枪口可能已经转过好几圈）。
        s_yaw_home_started = true;
        // 回车头目标在世界系：车头在编码器域的位置 + 当前底盘偏航角。
        const float yaw_world_off_now =
            Gimbal.Get_Now_Yaw_World_Angle() - Gimbal.Get_Now_Yaw_Angle();
        s_yaw_home_goal = Unwrap_Near_Reference(
            Gimbal.Get_Now_Yaw_World_Angle(),
            Gimbal.Get_Yaw_Heading_Position() + yaw_world_off_now);
        s_yaw_home_ramp = true;
    }

    // ── v12b: yaw 电机掉线恢复时的重新同步 ───────────────────────
    // v12a 实测（t≈106 s 小陀螺）：yaw GM6020 的反馈帧 0x209 中断 0.46 s 后恢复。
    // 掉线期间电机层输出归零、底盘带着云台转，而云台层持久目标角/世界系误差积分
    // 仍按旧状态累积；恢复瞬间位置环把掉线期间攒出的 1.4 rad 差值当成真实误差
    // 满电流猛拉。这里只在“曾经在线 → 掉线 → 重新在线”的边沿做一次重同步：
    // 目标角对齐当前实际角、清掉掉线期间的刹停/锁定/积分状态。
    {
        static bool s_yaw_ever_online = false;
        static bool s_yaw_offline = false;
        if (yaw_ok)
        {
            s_yaw_ever_online = true;
            if (s_yaw_offline)
            {
                s_yaw_offline = false;
                s_yaw_target_abs = Gimbal.Get_Now_Yaw_World_Angle();
                s_yaw_target_abs_init = true;
                s_target_yaw_angle = s_yaw_target_abs;
                s_yaw_home_ramp = false;
                s_yaw_home_goal = s_yaw_target_abs;
                s_yaw_home_ff_rate = 0.0f;
                s_yaw_stick_moving = false;
                s_yaw_braking = false;
                s_yaw_brake_ticks = 0U;
                ramped_yaw_omega = 0.0f;
                yaw_stick_omega_filtered = 0.0f;
                Gimbal.Motor_Yaw.PID_Angle.Set_Integral_Error(0.0f);
                Gimbal.Motor_Yaw.PID_Omega.Set_Integral_Error(0.0f);
                Gimbal.Motor_Yaw.PID_Current.Set_Integral_Error(0.0f);
                Posture.Reset_Angle_Error();
            }
        }
        else if (s_yaw_ever_online)
        {
            s_yaw_offline = true;
        }
    }

    // 两台都掉线才是整机失能。掉一台时，那一台由电机层自己停住
    // （不下发电流），另一台照常工作 —— 比赛时一台掉线不能连坐另一台。
    if (!yaw_ok && !pitch_ok)
    {
        // 输出全部归零，云台不动。目标角切回世界系并跟随当前世界角，
        // 电机恢复在线时按当前朝向锁住，不会把离线前的陈旧目标当误差猛拉。
        Gimbal.Set_Yaw_World_Frame(1U);
        Gimbal.Set_Pitch_World_Frame(1U);
        s_prev_frame_vision = false;
        s_had_target = false;
        s_was_vision_mode = false;
        s_vision_mode_key_previous = false;
        s_vision_mode_key_release_seen = false;
        if (!s_yaw_home_ramp)
        {
            s_yaw_target_abs = Gimbal.Get_Now_Yaw_World_Angle();
            s_yaw_target_abs_init = true;
            s_target_yaw_angle = s_yaw_target_abs;
        }
        if (!s_pitch_home_ramp)
        {
            s_pitch_target_abs = Gimbal.Get_Now_Pitch_World_Angle();
            s_target_pitch_angle = s_pitch_target_abs;
        }
        Gimbal.Set_Target_Pitch_Angle(Gimbal.Get_Now_Pitch_World_Angle());
        Gimbal.Set_Target_Yaw_Angle(Gimbal.Get_Now_Yaw_World_Angle());
        Gimbal_Yaw_Home_State = 0U;
        Gimbal_Gyro_Compensation_Armed = 0U;
        Gimbal_Vision_Driving = 0U;
        Gimbal_Debug_Control_Type = 0U;
        Gimbal.Set_Gimbal_Control_Type(Gimbal_Control_Type_DISABLE);
        Gimbal.Set_Target_Yaw_Omega(0.0f);
        Gimbal.Set_Target_Yaw_Inertia_Ref_Omega(0.0f);
        Gimbal.Set_Target_Pitch_Omega(0.0f);
        Gimbal.Motor_Yaw.Set_Target_Current(0.0f);
        Gimbal.Motor_Pitch.Set_Target_Current(0.0f);
        Gimbal.Motor_Yaw.Set_Target_Omega(0.0f);
        Gimbal.Motor_Pitch.Set_Target_Omega(0.0f);
        Gimbal.Motor_Yaw.Set_Feedforward_Omega(0.0f);
        Gimbal.Motor_Pitch.Set_Feedforward_Omega(0.0f);
        Gimbal.Motor_Yaw.Set_Feedforward_Current(0.0f);
        Gimbal.Motor_Pitch.Set_Feedforward_Current(0.0f);
        Gimbal.Motor_Yaw.PID_Angle.Set_Integral_Error(0.0f);
        Gimbal.Motor_Pitch.PID_Angle.Set_Integral_Error(0.0f);
        Gimbal.Motor_Yaw.PID_Omega.Set_Integral_Error(0.0f);
        Gimbal.Motor_Pitch.PID_Omega.Set_Integral_Error(0.0f);
        return;
    }

    if (!input_ok)
    {
        // 遥控器掉线、还有电机在线：
        // · 操作者的一切指令作废（摇杆归零、陀螺补偿解除）；
        // · 上电归位斜坡继续走完。上电归位是安全动作，不该依赖操作者链路：
        ramped_yaw_omega = 0.0f;
        ramped_pitch_omega = 0.0f;
        yaw_stick_omega_filtered = 0.0f;

        s_pitch_home_key_previous = false;
        s_pitch_home_key_release_seen = false;
        // X 键边沿锁存一并复位：DR16 恢复后必须重新看到一次松开，防按住误触。
        s_vision_mode_key_previous = false;
        s_vision_mode_key_release_seen = false;
        // 用户链路掉线：控制回到手动世界系（视觉相对域失效）。
        Gimbal.Set_Yaw_World_Frame(1U);
        Gimbal.Set_Pitch_World_Frame(1U);
        s_prev_frame_vision = false;
        s_was_vision_mode = false;
        s_had_target = false;
        Gimbal_Gyro_Compensation_Armed = 0U;
        Gimbal_Vision_Driving = 0U;
        Gimbal_Debug_Control_Type = 1U;

        // yaw：掉线时停在当前位置（目标角跟着实际角走）。
        // 回车头的斜坡继续走完 —— 归位是安全动作，不该依赖操作者链路。
        if (!s_yaw_target_abs_init)
        {
            s_yaw_target_abs = Gimbal.Get_Now_Yaw_World_Angle();
            s_yaw_target_abs_init = true;
        }
        if (s_yaw_home_ramp)
        {
            // 世界系回车头目标跟随当前底盘朝向：归位期间底盘若转动，
            // 枪口最终仍指向当前车头。
            const float yaw_off_now =
                Gimbal.Get_Now_Yaw_World_Angle() - Gimbal.Get_Now_Yaw_Angle();
            s_yaw_home_goal = Unwrap_Near_Reference(
                s_yaw_target_abs,
                Gimbal.Get_Yaw_Heading_Position() + yaw_off_now);
            if (Yaw_Home_Ramp_Step(Gimbal, s_yaw_target_abs, s_yaw_home_goal,
                                   GIMBAL_TEST_YAW_HOME_RAMP_RATE, kControlDt))
            {
                s_yaw_home_ramp = false;
            }
        }
        else
        {
            // 目标角跟着实际角走：位置环不发力，yaw 原地停住。
            s_yaw_target_abs = Gimbal.Get_Now_Yaw_World_Angle();
            // 目标被拉回实际角时，位置环的积分必须一起清掉：
            // 残留积分会在链路恢复时把云台顶走。
            Gimbal.Motor_Yaw.PID_Angle.Set_Integral_Error(0.0f);
        }
        Gimbal_Yaw_Home_State = s_yaw_home_ramp ? 1U : 0U;

        // pitch 归位斜坡
        if (pitch_level_ready && (!s_pitch_target_abs_init))
        {
            if (imu_boot_ok)
            {
                s_pitch_target_abs = Gimbal.Get_Now_Pitch_World_Angle();
                s_pitch_target_abs_init = true;
                s_pitch_home_ramp = true;
                s_pitch_home_ff_ticks = 0U;
                s_pitch_home_tail_timeout_ticks = 0U;
                s_pitch_home_by_key = false;
            }
            else
            {
                // IMU 标定窗口期间目标跟随当前角，等 IMU 就绪再回正。
                s_pitch_target_abs = Gimbal.Get_Now_Pitch_World_Angle();
            }
        }
        float pitch_home_ff = 0.0f;
        if (s_pitch_home_ramp)
        {
            const float rate = (s_pitch_home_by_key ? GIMBAL_TEST_PITCH_RESET_RAMP_RATE
                                                   : GIMBAL_TEST_PITCH_HOME_RAMP_RATE);
            const float before = s_pitch_target_abs;
            const bool arrived =
                Pitch_Home_Ramp_Step(s_pitch_target_abs, rate, kControlDt);
            // 本拍斜坡实际走的速率（带符号），当前馈用。
            pitch_home_ff = (s_pitch_target_abs - before) / kControlDt;
            // 钳到斜坡速率：到位那一步目标是一次性跳到终点的，
            // 差值/dt 会算出一个假的大脉冲（前馈不能拿它用）。
            if (pitch_home_ff > rate) { pitch_home_ff = rate; }
            else if (pitch_home_ff < -rate) { pitch_home_ff = -rate; }
            if (arrived)
            {
                // 尾段不再用 ±HOME_RAMP_RATE 的继电式速率前馈（会在水平附近
                // 来回冲）。目标停稳后交给位置/速度环，按"误差进带且速度足够小
                // 并连续保持"判定到位，超时兜底；完成时不清积分。
                pitch_home_ff = 0.0f;
                const float d_home = GIMBAL_TEST_PITCH_HOME_ANGLE -
                                    Gimbal.Get_Now_Pitch_World_Angle();
                const float home_speed = Gimbal.Motor_Pitch.Get_Speed_Feedback();
                const bool settled_now =
                    (Math_Abs(d_home) <= GIMBAL_TEST_PITCH_HOME_TAIL_BAND) &&
                    (Math_Abs(home_speed) <= GIMBAL_TEST_PITCH_HOME_SETTLE_OMEGA);
                if (settled_now)
                {
                    ++s_pitch_home_ff_ticks;
                }
                else
                {
                    s_pitch_home_ff_ticks = 0U;
                }
                ++s_pitch_home_tail_timeout_ticks;
                if ((s_pitch_home_ff_ticks >= GIMBAL_TEST_PITCH_HOME_TAIL_TICKS) ||
                    (s_pitch_home_tail_timeout_ticks >= GIMBAL_TEST_PITCH_HOME_TAIL_TIMEOUT_TICKS))
                {
                    s_pitch_home_ramp = false;
                    s_pitch_level_boost = true;
                    s_pitch_home_ff_ticks = 0U;
                    s_pitch_home_tail_timeout_ticks = 0U;
                    if (s_pitch_home_by_key)
                    {
                        s_pitch_target_abs = GIMBAL_TEST_PITCH_HOME_ANGLE;
                    }
                }
            }
        }
        Pitch_Set_K_I_Keep_Output(Gimbal.Motor_Pitch.PID_Angle,
            Pitch_Angle_Ki(s_pitch_level_boost, s_pitch_target_abs,
                           Gimbal.Get_Now_Pitch_World_Angle()));
        // 上电归位期间同样用高增益，并关掉零目标反向制动。
        Gimbal.Motor_Pitch.PID_Angle.Set_K_P(
            s_pitch_home_ramp ? GIMBAL_TEST_PITCH_HOME_ANGLE_KP : GIMBAL_TEST_PITCH_ANGLE_KP);
        // 归位期间速度环积分加快收集静摩擦保持力矩；切换时保持 I 项输出连续。
        Pitch_Set_K_I_Keep_Output(Gimbal.Motor_Pitch.PID_Omega,
            s_pitch_home_ramp ? GIMBAL_TEST_PITCH_HOME_SPEED_KI : GIMBAL_TEST_SPEED_KI);
        Gimbal.Set_Target_Yaw_Omega(0.0f);
        Gimbal.Set_Target_Yaw_Inertia_Ref_Omega(0.0f);
        Gimbal.Set_Target_Pitch_Omega(0.0f);
        Gimbal.Set_Target_Yaw_Angle(s_yaw_target_abs);
        Gimbal.Set_Target_Pitch_Angle(s_pitch_target_abs);
        Gimbal.Set_Pitch_Home_Ramp_Active(s_pitch_home_ramp ? 1U : 0U);
        Gimbal.Set_Pitch_Home_Ramp_Rate(pitch_home_ff);
        Gimbal_Pitch_Home_State = s_pitch_home_ramp ? (s_pitch_home_by_key ? 2U : 1U) : 0U;
        Gimbal.Set_Gimbal_Control_Type(Gimbal_Control_Type_ANGLE);
        return;
    }


    float right_x = DR16.Get_Right_X();
    float right_y = DR16.Get_Right_Y();
    if (fabsf(right_x) <= DR16_Rocker_Dead_Zone) right_x = 0.0f;
    if (fabsf(right_y) <= DR16_Rocker_Dead_Zone) right_y = 0.0f;

    float yaw_stick_omega = -right_x * GIMBAL_TEST_YAW_MAX_OMEGA;
    // 2027-01-02 实机按键测试：当前固件右摇杆上推会让云台头向下，与用户要求相反，故翻转输入符号：
    // 右摇杆上推 → 目标抬头（软件 pitch 正方向，pitchAng 抬头为正）。
    float pitch_target_omega = -right_y * GIMBAL_TEST_PITCH_MAX_OMEGA;
    // 陀螺补偿量单独保存，在摇杆斜坡之后再叠加。
    float gyro_comp_omega = 0.0f;

    // ── X 键短按：自瞄三模式 2(AUTO) → 1(ASSIST) → 0(OFF/MANUAL) → 2 ──
    // 与 A/B 键同样的按下沿检测 + 先见松开保护：上电时/长按只算一次。
    // 只有视觉链路在线时按键才有效；掉线期间按键不改变模式状态（状态保留），
    // 重新上线后恢复掉线前的档位（上电默认 2=AUTO）。
    const uint8_t vision_mode_key_state = DR16.Get_Keyboard_Key_X();
    const bool vision_mode_key_now =
        (vision_mode_key_state == DR16_Key_Status_TRIG_FREE_PRESSED) ||
        (vision_mode_key_state == DR16_Key_Status_PRESSED);
    // 链路在线只表示判活：1 秒内收到过有效 cmd1 vision_to_ec。
    // mode=0 时视觉仍发 valid=0 的心跳帧，所以离线档位的在线判定照样维持。
    const bool vision_link_online = (Manifold.Get_Status() == Manifold_Status_ENABLE);
    if (!vision_mode_key_now)
    {
        s_vision_mode_key_release_seen = true;
    }
    else if (!s_vision_mode_key_previous && s_vision_mode_key_release_seen)
    {
        s_vision_mode_key_release_seen = false;
        if (vision_link_online)
        {
            if (Gimbal_Vision_Work_Mode == 2U)
            {
                Gimbal_Vision_Work_Mode = 1U;
            }
            else if (Gimbal_Vision_Work_Mode == 1U)
            {
                Gimbal_Vision_Work_Mode = 0U;
            }
            else
            {
                Gimbal_Vision_Work_Mode = 2U;
            }
        }
    }
    s_vision_mode_key_previous = vision_mode_key_now;

    // 视觉接管云台 = 链路在线 且 电控档位为 AUTO(2)。
    // ASSIST(1)/OFF(0) 下链路仍在线（检测/辅助由视觉按上报的 mode 门控），但不接管云台角；
    // 链路掉线时无论档位如何都不接管，等效 mode 0。所有云台接管/视觉目标角分支只看
    // vision_takeover，并且走与视觉离线时完全相同的手动路径。
    // 不读 Manifold.Get_Vision_Mode()：那是 vision_to_ec.mode（视觉回显/建议值），
    // 电控档位只以本文件里的 Gimbal_Vision_Work_Mode 为准。
    // valid 只表示这一帧有没有有效目标；无目标时视觉指令本身是归零/回中的角度，
    // 所以不再把 valid 当作云台接管的开关。提前算：反向补偿的世界系误差积分也要用。
    const bool vision_takeover =
        vision_link_online && (Gimbal_Vision_Work_Mode == 2U);
    // 取一份视觉帧快照：yaw/pitch 必须来自同一帧，不能逐字段读（中断写会撕裂）。
    Struct_RM_VisionToEc vision_frame;
    Manifold.Get_Vision_Snapshot(&vision_frame);
    const float vision_yaw_deg = vision_frame.yaw_deg;
    const float vision_pitch_deg = vision_frame.pitch_deg;

    // ── v13 目标角坐标系切换 ───────────────────────────────────────
    // 手动/归位：世界系目标（Gimbal 层按底盘偏航/俯仰角与角速度换算到电机域）；
    // 视觉：保持 v12b 的相对底盘软件角语义（视觉给的是相对绝对角）。
    const bool vision_frame_now = vision_takeover;
    Gimbal.Set_Yaw_World_Frame(vision_frame_now ? 0U : 1U);
    Gimbal.Set_Pitch_World_Frame(vision_frame_now ? 0U : 1U);

    // 视觉 → 手动：目标角从当前世界角重新起步，并清掉视觉期间攒的位置积分。
    if (s_prev_frame_vision && (!vision_frame_now))
    {
        s_yaw_target_abs = Gimbal.Get_Now_Yaw_World_Angle();
        s_yaw_target_abs_init = true;
        s_target_yaw_angle = s_yaw_target_abs;
        s_pitch_target_abs = Gimbal.Get_Now_Pitch_World_Angle();
        s_target_pitch_angle = s_pitch_target_abs;
        s_pitch_home_ramp = false;
        s_pitch_home_seq = false;
        s_pitch_home_ff_ticks = 0U;
        s_pitch_home_tail_timeout_ticks = 0U;
        s_yaw_braking = false;
        s_yaw_brake_ticks = 0U;
        Gimbal.Motor_Yaw.PID_Angle.Set_Integral_Error(0.0f);
        Gimbal.Motor_Pitch.PID_Angle.Set_Integral_Error(0.0f);
    }
    s_prev_frame_vision = vision_frame_now;

#if POSTURE_GYRO_COMPENSATION_ENABLE
    // 反向补偿交给 Posture 算：它拿底盘 Z 角速度与世界系误差积分，
    // 输出一个和底盘自转对抗的 yaw 角速度增量。默认常开，没有操作开关。
    Posture.Set_Enabled(1U);
    // 世界系误差积分用速度环同一路反馈（LSQ + 两级低通），
    // 不用 CAN 原始角速度：42~90 Hz 极限环会把它冲成假误差，积分一直泄放/打满。
    Posture.TIM_1ms_Calculate_PeriodElapsedCallback(ramped_yaw_omega,
                                                     s_yaw_home_ff_rate,
                                                     vision_takeover,
                                                     Gimbal.Motor_Yaw.Get_Speed_Feedback());
    gyro_comp_omega = Posture.Get_Compensation_Omega();
    Gimbal_Gyro_Compensation_Armed = Posture.Get_Armed_State();
    Gimbal_Gyro_Compensation_Value = gyro_comp_omega;
    Gimbal_Gyro_Angle_Error = Posture.Get_Angle_Error();
    Gimbal_Gyro_Chassis_GZ = Posture.Get_Chassis_Omega();
#else
    Gimbal_Gyro_Compensation_Armed = 0U;
#endif

    Math_Constrain(&pitch_target_omega, -GIMBAL_TEST_PITCH_MAX_OMEGA, GIMBAL_TEST_PITCH_MAX_OMEGA);

    // 1 kHz 调度：斜坡步长按 1 ms 折算。
    // v16：摇杆指令先过一阶低通（0 = 关闭）再做斜坡，低速轻推不再是一拍阶跃；
    // 满杆阶跃时低通输出仍远大于 300 rad/s² 斜坡步长，响应时间基本不变。
    {
        const float stick_tau = GIMBAL_TEST_YAW_STICK_LPF_TAU;
        if (stick_tau > 0.0f)
        {
            const float alpha = kControlDt / (stick_tau + kControlDt);
            yaw_stick_omega_filtered += (yaw_stick_omega - yaw_stick_omega_filtered) * alpha;
            yaw_stick_omega = yaw_stick_omega_filtered;
        }
        else
        {
            yaw_stick_omega_filtered = yaw_stick_omega;
        }
    }
    ramped_yaw_omega = SlewToward(ramped_yaw_omega, yaw_stick_omega,
                                  GIMBAL_TEST_YAW_OMEGA_SLEW_RATE * 0.001f);
    ramped_pitch_omega = SlewToward(ramped_pitch_omega, pitch_target_omega,
                                    GIMBAL_TEST_OMEGA_SLEW_RATE * 0.001f);
    // v13：手动路径的 yaw 指令是世界系角速度（纯摇杆），底盘偏航角速度由 Gimbal
    // 层在目标角/前馈里统一减去；不再把旧 Posture 补偿积分进目标角。
    // 视觉路径保持 v12b 相对域语义：摇杆 + 旧反向补偿一起送进速度环。
    const float stick_cap = GIMBAL_TEST_YAW_MAX_OMEGA;
    const float comp_cap = GIMBAL_TEST_GYRO_COMP_OMEGA_MAX;
    float yaw_stick_part = ramped_yaw_omega;
    float yaw_comp_part = gyro_comp_omega;
    Math_Constrain(&yaw_stick_part, -stick_cap, stick_cap);
    Math_Constrain(&yaw_comp_part, -comp_cap, comp_cap);
    float yaw_vision_omega = yaw_stick_part + yaw_comp_part;
    Math_Constrain(&yaw_vision_omega, -(stick_cap + comp_cap), (stick_cap + comp_cap));
    // 本拍实际使用的 yaw 指令角速度：
    //   手动世界系 = 纯摇杆；视觉相对域 = 摇杆 + 反向补偿。
    const float yaw_total_omega = vision_takeover ? yaw_vision_omega : yaw_stick_part;
    Gimbal_Yaw_Speed_Command = yaw_total_omega;
    // 避免一上电目标角就是 0 而导致电机绕整圈。
    if (!s_yaw_target_abs_init)
    {
        s_yaw_target_abs = Gimbal.Get_Now_Yaw_World_Angle();
        s_yaw_target_abs_init = true;
    }

    // 整机：A 键在 yaw 速控和位控之间切换（mode_switch_* 声明已上移到早退分支前）

    // B 键 = pitch 一键回水平 + 底盘就近转去对准云台（云台相对地面不动）

    const uint8_t pitch_home_key = DR16.Get_Keyboard_Key_B();
    const bool pitch_home_pressed = (pitch_home_key == DR16_Key_Status_TRIG_FREE_PRESSED) ||
                                    (pitch_home_key == DR16_Key_Status_PRESSED);
    // B 键的必须先松开保护
    if (!pitch_home_pressed)
    {
        s_pitch_home_key_release_seen = true;
    }
    else if (!s_pitch_home_key_previous && s_pitch_home_key_release_seen)
    {
        // 目标角从当前世界系实际角重新起步：斜坡接管，快速拉回世界水平。
        s_pitch_target_abs = Gimbal.Get_Now_Pitch_World_Angle();
        s_pitch_home_ramp = true;
        s_pitch_home_ff_ticks = 0U;
        s_pitch_home_tail_timeout_ticks = 0U;
        // B 键复位走快速那条斜坡。
        s_pitch_home_by_key = true;
        // 复位后误差还没进带内时，用更高的积分增益整定。
        s_pitch_level_boost = true;
        // 归位整段：高增益位置环 + 关掉反向制动。
        s_pitch_home_seq = true;
        s_pitch_home_seq_ticks = 0U;
        // 底盘去对准云台：云台反向补偿常开，保持世界系朝向，
        // 底盘在 Chassis_Control 里按最近的转向把车头转到枪口方向。
        // IMU 未就绪时反向补偿不工作，yaw 会跟着底盘一起转、heading 永远
        // 不收敛，底盘只会烧着原地转，必须等反向补偿已武装才允许对准。
        if (yaw_heading_ready && (Gimbal_Gyro_Compensation_Armed == 1U))
        {
            Chassis_Align_Mode_Status = true;
        }
    }
    s_pitch_home_key_previous = pitch_home_pressed;

    // A 键短按：切 yaw 速控 / 位控。
    if (!mode_key_now)
    {
        mode_switch_release_seen = true;
    }
    else if (!mode_switch_previous && mode_switch_release_seen)
    {
        Gimbal_Yaw_Speed_Mode = (Gimbal_Yaw_Speed_Mode == 0U) ? 1U : 0U;
        mode_switch_release_seen = false;
    }
    mode_switch_previous = mode_key_now;

    // 视觉接管出现的那一拍自动切到位控；A 键始终可用，不被强制。
    if (vision_takeover && (!s_had_target))
    {
        Gimbal_Yaw_Speed_Mode = 0U;
    }
    s_had_target = vision_takeover;

    // 视觉给的是度，转弧度
    constexpr float kDegToRad = 0.017453292519943295f;

    // pitch 的目标角：一种控制律、两种模式完全一致
    // v13：手动/归位路径的目标角是世界系仰角（Gimbal 层减去底盘俯仰角再进位置环）；
    // 视觉路径保持相对底盘软件俯仰角语义，目标单独存 s_vision_pitch_target。
    // pitch_cmd_omega：本拍下发给 Gimbal 的世界系目标角速度（不含归位斜坡速率）。
    float pitch_cmd_omega = 0.0f;
    {
        // 归位斜坡这一拍的目标角速率（实际俯仰角域，正 = 抬头）。
        // 位置环是纯 P：跟匀速斜坡之间差一个 v/Kp 的稳态滞后，
        // 斜坡末尾会剩一段位置误差顶着转子慢慢磨。速率当前馈进去就没有。
        float pitch_home_ff = 0.0f;
        // 世界系目标换算到相对底盘域用的底盘俯仰偏移（与 Gimbal 层同一判定）。
        const float pitch_chassis_off =
            Gimbal.Get_Now_Pitch_World_Angle() - Gimbal.Get_Now_Pitch_Angle();
        if (pitch_level_ready && (!s_pitch_target_abs_init))
        {
            if (imu_boot_ok)
            {
                // 再以 HOME_RAMP_RATE 慢速斜坡走向世界水平角。
                s_pitch_target_abs      = Gimbal.Get_Now_Pitch_World_Angle();
                s_pitch_target_abs_init = true;
                s_pitch_home_ramp       = true;
                s_pitch_home_ff_ticks = 0U;
                s_pitch_home_tail_timeout_ticks = 0U;
                // 上电归位走慢速那条。
                s_pitch_home_by_key     = false;
                // 上电归位整段同样用高增益。
                s_pitch_home_seq        = true;
                s_pitch_home_seq_ticks  = 0U;
            }
            else
            {
                // IMU 标定窗口期间目标跟随当前角，等 IMU 就绪再回正。
                s_pitch_target_abs = Gimbal.Get_Now_Pitch_World_Angle();
            }
        }
        // (1) 摇杆这一拍的增量（两种模式完全一样）
        const float pitch_target_step = ramped_pitch_omega * kControlDt;
        // (2) 视觉有目标时只换来源，控制律不变（中科大同款）
        // 视觉给的是绝对角度，零点没锁存时它与当前实际角不同域，不能下发。
        if (pitch_level_ready && vision_takeover)
        {
            s_pitch_home_ramp = false;
            s_pitch_home_seq = false;
            const float vision_pitch = vision_pitch_deg * kDegToRad;
            if (!s_was_vision_mode)
            {
                s_vision_pitch_target = Unwrap_Near_Reference(
                    Gimbal.Get_Now_Pitch_Angle(), vision_pitch);
            }
            else
            {
                s_vision_pitch_target = Unwrap_Near_Reference(
                    s_vision_pitch_target, vision_pitch);
            }
            s_vision_pitch_target += pitch_target_step;
            s_target_pitch_angle = s_vision_pitch_target;
            pitch_cmd_omega = ramped_pitch_omega;
        }
        else if (s_pitch_home_ramp)
        {
            // 归位斜坡：目标角（世界系）以斜坡速率走向世界水平角。
            if (Math_Abs(ramped_pitch_omega) > GIMBAL_TEST_STOP_BAND)
            {
                s_pitch_home_ramp = false;
                s_pitch_home_seq = false;
                // 操作者接管：按限位制动曲线推进世界系目标。
                const float rel_t = s_pitch_target_abs - pitch_chassis_off;
                pitch_cmd_omega = Pitch_Stick_Omega_Limited(ramped_pitch_omega, rel_t, kControlDt);
                s_pitch_target_abs += pitch_cmd_omega * kControlDt;
            }
            else
            {
                const float rate = (s_pitch_home_by_key
                                   ? GIMBAL_TEST_PITCH_RESET_RAMP_RATE
                                   : GIMBAL_TEST_PITCH_HOME_RAMP_RATE);
                const float before = s_pitch_target_abs;
                const bool arrived =
                    Pitch_Home_Ramp_Step(s_pitch_target_abs, rate, kControlDt);
                // 本拍斜坡实际走的速率（带符号），当前馈用。
                pitch_home_ff = (s_pitch_target_abs - before) / kControlDt;
                // 钳到斜坡速率：到位那一步目标是一次性跳到终点的，
                // 差值/dt 会算出一个假的大脉冲（前馈不能拿它用）。
                if (pitch_home_ff > rate) { pitch_home_ff = rate; }
                else if (pitch_home_ff < -rate) { pitch_home_ff = -rate; }
                if (arrived)
                {
                    // 2026-12-29 尾段重写：
                    // 旧逻辑在目标到位后给 ±HOME_RAMP_RATE 的继电式前馈，
                    // 且实际角首次穿过 TAIL_BAND 时立刻结束斜坡并清掉位置/速度
                    // 积分。低刚度+静摩擦下，这样会在水平附近冲过头，清积分后
                    // 只剩很小的 P 力矩顶不住静摩擦，卡住数秒才靠积分突然弹出。
                    // 现在：目标停稳后不再加强制速率前馈；按"误差在 TAIL_BAND 内
                    // 且速度小于 SETTLE_OMEGA 连续 TAIL_TICKS 拍"判稳，超时兜底。
                    // 结束时不带清积分——积分正是低刚度下顶住静摩擦的保持力矩。
                    pitch_home_ff = 0.0f;
                    const float d_home = GIMBAL_TEST_PITCH_HOME_ANGLE -
                                        Gimbal.Get_Now_Pitch_World_Angle();
                    const float home_speed = Gimbal.Motor_Pitch.Get_Speed_Feedback();
                    const bool settled_now =
                        (Math_Abs(d_home) <= GIMBAL_TEST_PITCH_HOME_TAIL_BAND) &&
                        (Math_Abs(home_speed) <= GIMBAL_TEST_PITCH_HOME_SETTLE_OMEGA);
                    if (settled_now)
                    {
                        ++s_pitch_home_ff_ticks;
                    }
                    else
                    {
                        s_pitch_home_ff_ticks = 0U;
                    }
                    ++s_pitch_home_tail_timeout_ticks;
                    if ((s_pitch_home_ff_ticks >= GIMBAL_TEST_PITCH_HOME_TAIL_TICKS) ||
                        (s_pitch_home_tail_timeout_ticks >= GIMBAL_TEST_PITCH_HOME_TAIL_TIMEOUT_TICKS))
                    {
                        s_pitch_home_ramp = false;
                        s_pitch_home_seq = false;
                        s_pitch_level_boost = true;
                        s_pitch_home_ff_ticks = 0U;
                        s_pitch_home_tail_timeout_ticks = 0U;
                        if (s_pitch_home_by_key)
                        {
                            s_pitch_target_abs = GIMBAL_TEST_PITCH_HOME_ANGLE;
                        }
                    }
                }
            }
            s_target_pitch_angle = s_pitch_target_abs;
        }
        else if (pitch_level_ready)
        {
            // 手动：世界系目标角积分摇杆角速度，靠近操作窗口时按 sqrt 制动曲线减速。
            const float rel_t = s_pitch_target_abs - pitch_chassis_off;
            pitch_cmd_omega = Pitch_Stick_Omega_Limited(ramped_pitch_omega, rel_t, kControlDt);
            s_pitch_target_abs += pitch_cmd_omega * kControlDt;
            s_target_pitch_angle = s_pitch_target_abs;
        }
        else
        {
            // 水平零位没校准：目标跟随当前角。
            s_pitch_target_abs = Gimbal.Get_Now_Pitch_World_Angle();
            s_target_pitch_angle = s_pitch_target_abs;
            pitch_cmd_omega = 0.0f;
        }
        // (3) 操作窗口在相对底盘域：世界目标本身保持"世界系意图"，不把相对钳位
        // 结果写回（否则底盘俯仰变化时会把原世界仰角丢掉）；相对钳位由 Gimbal
        // 层的 Target_Manager 执行。这里只负责被墙挡住时不再朝墙外送前馈。
        if (!s_pitch_home_ramp && (!vision_takeover) && pitch_level_ready)
        {
            const float rel_t = s_pitch_target_abs - pitch_chassis_off;
            if (((rel_t >= GIMBAL_TEST_PITCH_OP_MAX_ANGLE) && (pitch_cmd_omega > 0.0f)) ||
                ((rel_t <= GIMBAL_TEST_PITCH_OP_MIN_ANGLE) && (pitch_cmd_omega < 0.0f)))
            {
                pitch_cmd_omega = 0.0f;
            }
            s_target_pitch_angle = s_pitch_target_abs;
        }
        if (vision_takeover)
        {
            s_target_pitch_angle = s_vision_pitch_target;
        }
        // 位置环 K_I 分级：反馈目标/实际角与当前使用的坐标系一致（世界系或视觉相对域）。
        {
            const float fb_target = vision_takeover ? s_vision_pitch_target : s_pitch_target_abs;
            const float fb_now = vision_takeover ? Gimbal.Get_Now_Pitch_Angle()
                                            : Gimbal.Get_Now_Pitch_World_Angle();
            Pitch_Set_K_I_Keep_Output(Gimbal.Motor_Pitch.PID_Angle,
                Pitch_Angle_Ki(s_pitch_level_boost, fb_target, fb_now));
        }

        // 归位整段（斜坡 + 尾段稳停）：位置环用归位增益，速度环积分加强
        // 收集静摩擦保持力矩。尾段只在"稳停判定通过/超时"后结束，不再因为
        // |d_home| <= HOME_BAND(0.05 rad，约 2.9°) 就提前退出。
        if (s_pitch_home_seq)
        {
            if ((!s_pitch_home_ramp) ||
                (Math_Abs(ramped_pitch_omega) > GIMBAL_TEST_STOP_BAND) ||
                (++s_pitch_home_seq_ticks > 5000U))
            {
                s_pitch_home_seq = false;
            }
        }
        Gimbal.Motor_Pitch.PID_Angle.Set_K_P(
            s_pitch_home_seq ? GIMBAL_TEST_PITCH_HOME_ANGLE_KP : GIMBAL_TEST_PITCH_ANGLE_KP);
        Pitch_Set_K_I_Keep_Output(Gimbal.Motor_Pitch.PID_Omega,
            s_pitch_home_seq ? GIMBAL_TEST_PITCH_HOME_SPEED_KI : GIMBAL_TEST_SPEED_KI);
        // 归位斜坡走完就恢复反向制动：斜坡期间目标在动，制动项跟目标对打；
        // 把"归位斜坡进行中"告诉云台层（那里也要豁免窗口钳位）。
        Gimbal.Set_Pitch_Home_Ramp_Active(s_pitch_home_ramp ? 1U : 0U);
        Gimbal.Set_Pitch_Home_Ramp_Rate(pitch_home_ff);
        // 把归位状态报给遥测（第 12 路 home）。
        Gimbal_Pitch_Home_State = s_pitch_home_ramp
                                  ? (s_pitch_home_by_key ? 2U : 1U)
                                  : 0U;
    }

    // ── yaw 回车头斜坡：提前算，斜坡速率要作为速度前馈 ──────────────
    // yaw 的位置环只有比例项（Ki = 0），跟一个匀速移动的目标会有 v/Kp 的
    // 稳态滞后：斜坡 2.2 rad/s、Kp = 7 ⇒ 差 0.31 rad（18°）。
    // 实测回车头最后总是差 10~17° 就是这个。把斜坡自己的速率当前馈喂进
    // 速度环，位置误差就不再累积。
    float yaw_home_ff = 0.0f;
    // 本拍回车头斜坡是否在跑。斜坡期间目标角归斜坡管，锁角不许覆盖它。
    bool yaw_ramp_ran = false;
    if ((!vision_takeover) && s_yaw_home_ramp)
    {
        yaw_ramp_ran = true;
        // 操作者一动就让位。
        if (Math_Abs(ramped_yaw_omega) > GIMBAL_TEST_STOP_BAND)
        {
            s_yaw_home_ramp = false;
            yaw_ramp_ran = false;
        }
        else
        {
            // 世界系回车头目标跟随当前底盘朝向（底盘在归位期间转动也不会指偏）。
            const float yaw_off_now =
                Gimbal.Get_Now_Yaw_World_Angle() - Gimbal.Get_Now_Yaw_Angle();
            s_yaw_home_goal = Unwrap_Near_Reference(
                s_yaw_target_abs,
                Gimbal.Get_Yaw_Heading_Position() + yaw_off_now);
            const float rate = GIMBAL_TEST_YAW_HOME_RAMP_RATE;
            const float before = s_yaw_target_abs;
            const bool arrived =
                Yaw_Home_Ramp_Step(Gimbal, s_yaw_target_abs, s_yaw_home_goal,
                                    rate, kControlDt);
            if (arrived)
            {
                s_yaw_home_ramp = false;
            }
            // 本拍斜坡实际走的速率（带符号），当前馈用。
            yaw_home_ff = (s_yaw_target_abs - before) / kControlDt;
            // 钳到斜坡速率：到位那一步目标是一次性跳到终点的，
            // 差值/dt 会算出一个假的大脉冲（前馈不能拿它用）。
            if (yaw_home_ff > rate) { yaw_home_ff = rate; }
            else if (yaw_home_ff < -rate) { yaw_home_ff = -rate; }
            if (arrived) { yaw_home_ff = 0.0f; }
        }
    }
    // 斜坡速率留一份给世界系误差积分当参考（上一拍的值）。
    s_yaw_home_ff_rate = yaw_home_ff;

    // ── yaw 模式判定 ──────────────────────────────────────────────
    // 速控：摇杆角速度直接进速度环。位控：摇杆角速度积分成目标角。
    // 两种模式在「松杆」这一刻做同一件事：记下松手瞬间的位置，先让速度环
    // 把转子刹停，停稳后回到松手那个位置（不是滑停后的位置）。
    const bool stick_active = (Math_Abs(ramped_yaw_omega) > GIMBAL_TEST_STOP_BAND);
    const bool yaw_stick_pushing =
        (Gimbal_Yaw_Speed_Mode != 0U) && stick_active && (!s_yaw_home_ramp);

    // 松手瞬间的实际角：刹停结束后位置环就回到这里。
    // 期间小陀螺在转，相对角会被底盘自转带走，用反向补偿量积回来，
    // 锁住的仍是松手那一刻的世界系朝向。
    const float yaw_speed_now = Gimbal.Motor_Yaw.Get_Speed_Feedback();
    // v13：世界系锁定时松杆刹停判据用枪口世界系角速度（电机相对角速度 + 底盘偏航角速度）。
    // 否则底盘在转时相对角速度里始终带着 -底盘角速度，刹停判据永远不过只能等 500 ms 超时。
    const float yaw_world_speed_now =
        yaw_speed_now +
        ((Gimbal.Get_Yaw_World_Active() != 0U) ? Gimbal.Get_Chassis_Yaw_Rate() : 0.0f);
    // 松手那一拍转子还在转（实测 3~4 rad/s）：这时让位置环接管，等于让
    // 位置环去拽一个还在飞的转子 —— 转子冲过锁存点再被拉回来，表现就是
    // 松手后晃一下。所以先留在速度环里刹停，停稳了再锁角。
    // 视觉驱动时目标角来自视觉，不走这套（视觉目标才是真值）。
    const bool stick_released = (s_yaw_stick_moving && (!stick_active));
    s_yaw_stick_moving = stick_active;

    // 推杆 ⇒ 控制权立刻回到操作者（刹停作废）。
    if (stick_active)
    {
        s_yaw_braking = false;
        s_yaw_brake_ticks = 0U;
    }
    else if (stick_released && (!vision_takeover) && (!s_yaw_home_ramp))
    {
        // 松手这一拍：转子还在飞，先刹停。
        s_yaw_braking = true;
        s_yaw_brake_ticks = 0U;
        // 刹停期间位置环目标跟着实际角走：位置积分没有意义，先清掉，
        // 免得刹车尾段攒出的残留积分在锁角瞬间把目标顶偏。
        Gimbal.Motor_Yaw.PID_Angle.Set_Integral_Error(0.0f);
        // 位控下速度环的积分还顶着转子，刹停前清掉。
        if (Gimbal_Yaw_Speed_Mode == 0U)
        {
            Gimbal.Motor_Yaw.PID_Omega.Set_Integral_Error(0.0f);
        }
    }
    if (s_yaw_braking)
    {
        bool brake_done = false;
        if (s_yaw_home_ramp || vision_takeover)
        {
            // 回车头斜坡或视觉接管：立刻把位置环交回去，不等刹停。
            brake_done = true;
        }
        else if (Math_Abs(yaw_world_speed_now) <= GIMBAL_TEST_STOP_BAND)
        {
            brake_done = true;
        }
        else if (++s_yaw_brake_ticks > 500U)
        {
            // 兜底：刹不停也要交回位控，不能一直挂在速度环上。
            brake_done = true;
        }
        if (brake_done)
        {
            s_yaw_braking = false;
            // 速度环积分在刹停期间攒的是反向制动量，带进位控会顶一下。
            Gimbal.Motor_Yaw.PID_Omega.Set_Integral_Error(0.0f);
            // 位置环积分从锁定时刻重新开始，不继承刹车期间的状态。
            Gimbal.Motor_Yaw.PID_Angle.Set_Integral_Error(0.0f);
            // 回车头斜坡有自己的目标角，别拿当前位置把它盖掉。
            if (!yaw_ramp_ran)
            {
                // 2026-12-25 第四轮：锁在停稳位置，不再回到松手瞬间的位置。
                // 实车 042020 trace：松手位置 0.221 rad，刹停后实际 0.130 rad；
                // 旧逻辑把目标跳回 0.221，位置环瞬间给 +1.37 rad/s / +1.42 A 把云台拉回去，
                // 手感就是“松杆刹不住、过冲后回弹”。现在停哪锁哪，不回拉。
                s_yaw_target_abs = Gimbal.Get_Now_Yaw_World_Angle();
                s_target_yaw_angle = s_yaw_target_abs;
            }
        }
    }
    // 速控（含刹停过程）走速度环，其余走位置环。
    const bool yaw_speed_active =
        yaw_stick_pushing || (s_yaw_braking && (Gimbal_Yaw_Speed_Mode != 0U));

    // 两条位控路径的共同速度前馈（回车头斜坡的速率也算进去）。
    Gimbal.Set_Target_Yaw_Omega(yaw_total_omega + yaw_home_ff);
    // 惯量前馈参考只取世界系指令角速度（摇杆斜坡 + 回车头斜坡，不含陀螺补偿）：
    // 世界系锁定时枪口世界系角加速度≈0，底盘转动/陀螺补偿不应被当成加速指令。
    Gimbal.Set_Target_Yaw_Inertia_Ref_Omega(ramped_yaw_omega + yaw_home_ff);
    Gimbal.Set_Target_Pitch_Omega(pitch_cmd_omega);

    if (yaw_speed_active)
    {
        // ── 速控：摇杆角速度直接进速度环，没有位置环 ──────────────
        s_was_vision_mode = false;
        Gimbal_Vision_Driving = 0U;
        Gimbal_Yaw_Home_State = 0U;
        Gimbal_Debug_Control_Type = 3U;  // 手动速控
        Gimbal.Set_Gimbal_Control_Type(Gimbal_Control_Type_OMEGA);
        // 速控期间目标角不积分：位置环不参与，锁角值在刹停结束时刷新。
        Gimbal.Set_Target_Yaw_Angle(s_yaw_target_abs);
        Gimbal.Set_Target_Pitch_Angle(s_target_pitch_angle);
        return;
    }

    if (vision_takeover)
    {
        // 摇杆优先：操作者一动就取消回车头斜坡（与手动路径同一条规则）。
        if (s_yaw_home_ramp &&
            (Math_Abs(ramped_yaw_omega) > GIMBAL_TEST_STOP_BAND))
        {
            s_yaw_home_ramp = false;
        }
        if (!s_was_vision_mode)
        {
            // 刚切进视觉：回车头的斜坡让位，目标角直接取视觉绝对角（相对域）。
            s_yaw_home_ramp = false;
            s_vision_yaw_target = Unwrap_Near_Reference(
                Gimbal.Get_Now_Yaw_Angle(), vision_yaw_deg * kDegToRad);
            s_target_yaw_angle = s_vision_yaw_target;
            // 视觉目标接管：清掉手动锁角期间攒的位置积分，从视觉目标重新开始。
            Gimbal.Motor_Yaw.PID_Angle.Set_Integral_Error(0.0f);
        }
        else
        {
            // 跟随视觉绝对角 + 操作手微调（摇杆角速度 × 控制周期）。
            s_yaw_home_ramp = false;
            s_vision_yaw_target =
                Unwrap_Near_Reference(s_vision_yaw_target,
                                      vision_yaw_deg * kDegToRad) +
                yaw_total_omega * kControlDt;
            s_target_yaw_angle = s_vision_yaw_target;
        }
        s_was_vision_mode = true;
        Gimbal_Vision_Driving = 1U;
    }
    else
    {
        // ── 手动：位置环，目标角 = 摇杆角速度积分 ──────────────────
        s_was_vision_mode = false;
        Gimbal_Vision_Driving = 0U;
        Gimbal_Debug_Control_Type = 1U;  // 手动位控
        Gimbal.Set_Gimbal_Control_Type(Gimbal_Control_Type_ANGLE);

        // yaw 的目标角是持久绝对角；回车头斜坡进行中时由斜坡接管（斜坡在上面算）。
        if (!s_yaw_home_ramp)
        {
            if (s_yaw_braking)
            {
                // 刹停期间：目标角跟着实际世界角走，位置环不发力。
                // 否则位置环会拽住还在飞的转子：冲过锁存点再被拉回来。
                s_yaw_target_abs = Gimbal.Get_Now_Yaw_World_Angle();
            }
            else
            {
                s_yaw_target_abs += yaw_total_omega * kControlDt;
            }
        }
        s_target_yaw_angle = s_yaw_target_abs;
        Gimbal_Yaw_Home_State = s_yaw_home_ramp ? 1U : 0U;
        // pitch 的目标角必须下发！
        Gimbal.Set_Target_Yaw_Angle(s_target_yaw_angle);
        Gimbal.Set_Target_Pitch_Angle(s_target_pitch_angle);
        return;
    }

    // pitch 有机械行程，必须限位（yaw 可 360 度转，不限）。
    Math_Constrain(&s_target_pitch_angle,
                   Gimbal.Get_Pitch_Min_Limit(), Gimbal.Get_Pitch_Max_Limit());

    // 视觉驱动时没有回车头斜坡。
    Gimbal_Yaw_Home_State = 0U;
    Gimbal.Set_Target_Yaw_Angle(s_target_yaw_angle);
    Gimbal.Set_Target_Pitch_Angle(s_target_pitch_angle);
    Gimbal_Debug_Control_Type = 2U;  // 视觉位控
    Gimbal.Set_Gimbal_Control_Type(Gimbal_Control_Type_ANGLE);
}
