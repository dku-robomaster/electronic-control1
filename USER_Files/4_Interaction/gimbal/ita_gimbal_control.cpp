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
#include <math.h>

// 反向补偿（底盘偏航前馈）的武装状态。遥测 gyroArm 列直接打这个,
volatile uint8_t Gimbal_Gyro_Compensation_Armed = 0U;

// yaw 控制模式（A 键 toggle）：1 = 速控，0 = 位控。上电默认速控。
volatile uint8_t Gimbal_Yaw_Speed_Mode = 1U;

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

// pitch 归位斜坡：把目标角以给定速率推向水平角。
float Pitch_Home_Ramp_Step(float &target, float rate, float dt)
{
    const float d = GIMBAL_TEST_PITCH_HOME_ANGLE - target;
    const float ad = Math_Abs(d);
    if (ad <= GIMBAL_TEST_PITCH_HOME_BAND)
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

    // 归位尾段的超时计数（1 kHz）：目标角已经到位、实际角还没跟上时，
    // 速率前馈最多再顶这么久，超时就交给位置环。
    static uint16_t s_pitch_home_ff_ticks = 0U;

    // 整机：A 键在 yaw 速控和位控之间切换（声明提前到早退分支之前，
    // 便于 yaw 掉线重同步时统一复位状态）。
    static bool mode_switch_previous = false;
    static bool mode_switch_release_seen = false;

    // 视觉 / 手动路径的持久状态：声明提前到早退分支之前，供 yaw 掉线重同步重置。
    static bool  s_had_target = false;
    static float s_target_yaw_angle = 0.0f;
    static float s_target_pitch_angle = 0.0f;
    static bool  s_was_vision_mode = false;
    static bool  s_yaw_stick_raw_prev = false;
    static bool  s_yaw_release_valid = false;
    static float s_yaw_release_target = 0.0f;
    static bool  s_yaw_stick_moving = false;
    static bool  s_yaw_braking = false;
    static uint16_t s_yaw_brake_ticks = 0U;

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
        s_pitch_target_abs     = Gimbal.Get_Now_Pitch_Angle();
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
        s_yaw_home_goal = Unwrap_Near_Reference(Gimbal.Get_Now_Yaw_Angle(),
                                                Gimbal.Get_Yaw_Heading_Position());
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
                s_yaw_target_abs = Gimbal.Get_Now_Yaw_Angle();
                s_yaw_target_abs_init = true;
                s_target_yaw_angle = s_yaw_target_abs;
                s_yaw_home_ramp = false;
                s_yaw_home_goal = s_yaw_target_abs;
                s_yaw_home_ff_rate = 0.0f;
                s_yaw_stick_moving = false;
                s_yaw_braking = false;
                s_yaw_brake_ticks = 0U;
                s_yaw_release_valid = false;
                s_yaw_stick_raw_prev = false;
                ramped_yaw_omega = 0.0f;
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
        // 输出全部归零，云台不动。
        Gimbal.Set_Target_Pitch_Angle(Gimbal.Get_Now_Pitch_Angle());
        Gimbal.Set_Target_Yaw_Angle(Gimbal.Get_Now_Yaw_Angle());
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

        s_pitch_home_key_previous = false;
        s_pitch_home_key_release_seen = false;
        Gimbal_Gyro_Compensation_Armed = 0U;
        Gimbal_Vision_Driving = 0U;
        Gimbal_Debug_Control_Type = 1U;

        // yaw：掉线时停在当前位置（目标角跟着实际角走）。
        // 回车头的斜坡继续走完 —— 归位是安全动作，不该依赖操作者链路。
        if (!s_yaw_target_abs_init)
        {
            s_yaw_target_abs = Gimbal.Get_Now_Yaw_Angle();
            s_yaw_target_abs_init = true;
        }
        if (s_yaw_home_ramp)
        {
            if (Yaw_Home_Ramp_Step(Gimbal, s_yaw_target_abs, s_yaw_home_goal,
                                   GIMBAL_TEST_YAW_HOME_RAMP_RATE, kControlDt))
            {
                s_yaw_home_ramp = false;
            }
        }
        else
        {
            // 目标角跟着实际角走：位置环不发力，yaw 原地停住。
            s_yaw_target_abs = Gimbal.Get_Now_Yaw_Angle();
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
                s_pitch_target_abs = Gimbal.Get_Now_Pitch_Angle();
                s_pitch_target_abs_init = true;
                s_pitch_home_ramp = true;
                s_pitch_home_ff_ticks = 0U;
                s_pitch_home_by_key = false;
            }
            else
            {
                // IMU 标定窗口期间目标跟随当前角，等 IMU 就绪再回正。
                s_pitch_target_abs = Gimbal.Get_Now_Pitch_Angle();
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
                // 同主路径：目标角到位不代表实际角到位，
                // 速率前馈给到实际角也到位为止。
                const float d_home = GIMBAL_TEST_PITCH_HOME_ANGLE -
                                    Gimbal.Get_Now_Pitch_Angle();
                if ((Math_Abs(d_home) > GIMBAL_TEST_PITCH_HOME_TAIL_BAND) &&
                    (++s_pitch_home_ff_ticks < GIMBAL_TEST_PITCH_HOME_TAIL_TICKS))
                {
                    pitch_home_ff = (d_home > 0.0f)
                                    ? GIMBAL_TEST_PITCH_HOME_RAMP_RATE
                                    : -GIMBAL_TEST_PITCH_HOME_RAMP_RATE;
                }
                else
                {
                    s_pitch_home_ramp = false;
                    s_pitch_level_boost = true;
                    pitch_home_ff = 0.0f;
                    Gimbal.Motor_Pitch.PID_Angle.Set_Integral_Error(0.0f);
                    Gimbal.Motor_Pitch.PID_Omega.Set_Integral_Error(0.0f);
                }
            }
        }
        Gimbal.Motor_Pitch.PID_Angle.Set_K_I(
            Pitch_Angle_Ki(s_pitch_level_boost, s_pitch_target_abs,
                           Gimbal.Get_Now_Pitch_Angle()));
        // 上电归位期间同样用高增益，并关掉零目标反向制动。
        Gimbal.Motor_Pitch.PID_Angle.Set_K_P(
            s_pitch_home_ramp ? GIMBAL_TEST_PITCH_HOME_ANGLE_KP : GIMBAL_TEST_PITCH_ANGLE_KP);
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
    float pitch_target_omega = -right_y * GIMBAL_TEST_PITCH_MAX_OMEGA;
    // 陀螺补偿量单独保存，在摇杆斜坡之后再叠加。
    float gyro_comp_omega = 0.0f;

    // 有没有可信的视觉目标：链路在线 且 本帧 valid=1。
    // 提前算：反向补偿的世界系误差积分要判断视觉是否接管。
    const bool has_target =
        (Manifold.Get_Status() == Manifold_Status_ENABLE) &&
        (Manifold.Get_Vision_Target_Valid() != 0U);

#if POSTURE_GYRO_COMPENSATION_ENABLE
    // 反向补偿交给 Posture 算：它拿底盘 Z 角速度与世界系误差积分，
    // 输出一个和底盘自转对抗的 yaw 角速度增量。默认常开，没有操作开关。
    Posture.Set_Enabled(1U);
    // 世界系误差积分用速度环同一路反馈（LSQ + 两级低通），
    // 不用 CAN 原始角速度：42~90 Hz 极限环会把它冲成假误差，积分一直泄放/打满。
    Posture.TIM_1ms_Calculate_PeriodElapsedCallback(ramped_yaw_omega,
                                                     s_yaw_home_ff_rate,
                                                     has_target,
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
    ramped_yaw_omega = SlewToward(ramped_yaw_omega, yaw_stick_omega,
                                  GIMBAL_TEST_YAW_OMEGA_SLEW_RATE * 0.001f);
    ramped_pitch_omega = SlewToward(ramped_pitch_omega, pitch_target_omega,
                                    GIMBAL_TEST_OMEGA_SLEW_RATE * 0.001f);
    // 摇杆 + 陀螺补偿 = 送进速度环的总速度目标。
    float yaw_total_omega;
    // 补偿单独一份，后面锁角时要用它跟踪底盘自转（世界系保持）。
    float yaw_gyro_part = 0.0f;
    // 钳位时给补偿留份额。
    {
        // 补偿有自己的份额，不再和摇杆抢同一个限幅。
        const float stick_cap = GIMBAL_TEST_YAW_MAX_OMEGA;
        const float comp_cap = GIMBAL_TEST_GYRO_COMP_OMEGA_MAX;
        float stick_part = ramped_yaw_omega;
        float comp_part = gyro_comp_omega;
        Math_Constrain(&stick_part, -stick_cap, stick_cap);
        Math_Constrain(&comp_part, -comp_cap, comp_cap);
        yaw_total_omega = stick_part + comp_part;
        Math_Constrain(&yaw_total_omega, -(stick_cap + comp_cap), (stick_cap + comp_cap));
        yaw_gyro_part = comp_part;
    }
    Gimbal_Yaw_Speed_Command = yaw_total_omega;
    // 避免一上电目标角就是 0 而导致电机绕整圈。
    if (!s_yaw_target_abs_init)
    {
        s_yaw_target_abs = Gimbal.Get_Now_Yaw_Angle();
        s_yaw_target_abs_init = true;
    }

    // 整机：A 键在 yaw 速控和位控之间切换（mode_switch_* 已在函数开头声明）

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
        // 目标角从当前实际角重新起步：斜坡接管，快速拉回水平。
        s_pitch_target_abs = Gimbal.Get_Now_Pitch_Angle();
        s_pitch_home_ramp = true;
        s_pitch_home_ff_ticks = 0U;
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

    // 视觉目标出现的那一拍自动切到位控；A 键始终可用，不被强制。
    if (has_target && (!s_had_target))
    {
        Gimbal_Yaw_Speed_Mode = 0U;
    }
    s_had_target = has_target;

    // 视觉给的是度，转弧度
    constexpr float kDegToRad = 0.017453292519943295f;

    // pitch 的目标角：一种控制律、两种模式完全一致
    {
        // 归位斜坡这一拍的目标角速率（实际俯仰角域，正 = 抬头）。
        // 位置环是纯 P：跟匀速斜坡之间差一个 v/Kp 的稳态滞后，
        // 斜坡末尾会剩一段位置误差顶着转子慢慢磨。速率当前馈进去就没有。
        float pitch_home_ff = 0.0f;
        if (pitch_level_ready && (!s_pitch_target_abs_init))
        {
            if (imu_boot_ok)
            {
                // 再以 HOME_RAMP_RATE 慢速斜坡走向水平。
                s_pitch_target_abs      = Gimbal.Get_Now_Pitch_Angle();
                s_pitch_target_abs_init = true;
                s_pitch_home_ramp       = true;
                s_pitch_home_ff_ticks = 0U;
                // 上电归位走慢速那条。
                s_pitch_home_by_key     = false;
                // 上电归位整段同样用高增益。
                s_pitch_home_seq        = true;
                s_pitch_home_seq_ticks  = 0U;
            }
            else
            {
                // IMU 标定窗口期间目标跟随当前角，等 IMU 就绪再回正。
                s_pitch_target_abs = Gimbal.Get_Now_Pitch_Angle();
            }
        }
        // (1) 摇杆这一拍的增量（两种模式完全一样）
        const float pitch_target_step = ramped_pitch_omega * kControlDt;
        // (2) 视觉有目标时只换来源，控制律不变（中科大同款）
        // 视觉给的是绝对角度，零点没锁存时它与当前实际角不同域，不能下发。
        if (pitch_level_ready && has_target)
        {
            s_pitch_home_ramp = false;
            s_pitch_home_seq = false;
            s_pitch_target_abs = Unwrap_Near_Reference(
                s_pitch_target_abs, Manifold.Get_Vision_Pitch_Command() * kDegToRad)
                + pitch_target_step;
        }
        else if (s_pitch_home_ramp)
        {
            // 归位斜坡：目标角以斜坡速率走向水平角。
            if (Math_Abs(ramped_pitch_omega) > GIMBAL_TEST_STOP_BAND)
            {
                s_pitch_home_ramp = false;
                s_pitch_home_seq = false;
                s_pitch_target_abs += pitch_target_step;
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
                    // 目标角到水平角 ≠ 实际角到水平角：位置环是纯 P，
                    // 匀速斜坡末尾天然差一段滞后。这段差原本只剩位置环的小 P 顶着，
                    // 电流顶不过带载 pitch 轴的静摩擦，转子只能黏着一点一点磨。
                    // 速率前馈要一直给到实际角也到水平角为止。
                    const float d_home = GIMBAL_TEST_PITCH_HOME_ANGLE -
                                        Gimbal.Get_Now_Pitch_Angle();
                    if ((Math_Abs(d_home) > GIMBAL_TEST_PITCH_HOME_TAIL_BAND) &&
                        (++s_pitch_home_ff_ticks < GIMBAL_TEST_PITCH_HOME_TAIL_TICKS))
                    {
                        // 尾段用慢速那条：近水平处速度环能给的刹车电流有限，
                        // 冲太快会荡过水平角。
                        pitch_home_ff = (d_home > 0.0f)
                                        ? GIMBAL_TEST_PITCH_HOME_RAMP_RATE
                                        : -GIMBAL_TEST_PITCH_HOME_RAMP_RATE;
                    }
                    else
                    {
                        s_pitch_home_ramp = false;
                        s_pitch_level_boost = true;
                        pitch_home_ff = 0.0f;
                        // 实际角到了就清积分：残留积分会把刹车顶掉，
                        // 到位后还要再爬一段才停，看着像"卡一下"。
                        Gimbal.Motor_Pitch.PID_Angle.Set_Integral_Error(0.0f);
                        Gimbal.Motor_Pitch.PID_Omega.Set_Integral_Error(0.0f);
                        if (s_pitch_home_by_key)
                        {
                            s_pitch_target_abs = GIMBAL_TEST_PITCH_HOME_ANGLE;
                        }
                    }
                }
            }
        }
        else
        {
            s_pitch_target_abs += pitch_target_step;
        }
        // (3) 硬钳到操作窗口 —— 这堵墙由位置环执行（位置误差真实存在）
        if (!s_pitch_home_ramp && pitch_level_ready)
        {
            Math_Constrain(&s_pitch_target_abs,
                           GIMBAL_TEST_PITCH_OP_MIN_ANGLE, GIMBAL_TEST_PITCH_OP_MAX_ANGLE);
        }

        s_target_pitch_angle = s_pitch_target_abs;
        Gimbal.Motor_Pitch.PID_Angle.Set_K_I(
            Pitch_Angle_Ki(s_pitch_level_boost, s_pitch_target_abs,
                           Gimbal.Get_Now_Pitch_Angle()));

        // 归位整段（斜坡 + 收敛尾巴）：位置环换高比例增益，收敛不再是指数爬行；
        // 同时关掉零目标反向制动，归位期间制动项不偷驱动电流。
        if (s_pitch_home_seq)
        {
            const float d_home = GIMBAL_TEST_PITCH_HOME_ANGLE - Gimbal.Get_Now_Pitch_Angle();
            if ((Math_Abs(d_home) <= GIMBAL_TEST_PITCH_HOME_BAND) ||
                (Math_Abs(ramped_pitch_omega) > GIMBAL_TEST_STOP_BAND) ||
                (++s_pitch_home_seq_ticks > 3000U))
            {
                s_pitch_home_seq = false;
            }
        }
        Gimbal.Motor_Pitch.PID_Angle.Set_K_P(
            s_pitch_home_seq ? GIMBAL_TEST_PITCH_HOME_ANGLE_KP : GIMBAL_TEST_PITCH_ANGLE_KP);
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
    if ((!has_target) && s_yaw_home_ramp)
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
    const bool yaw_stick_raw_active = (right_x != 0.0f);
    if (has_target || s_yaw_home_ramp)
    {
        s_yaw_release_valid = false;
    }
    if (yaw_stick_raw_active)
    {
        s_yaw_release_valid = false;
    }
    else if (s_yaw_stick_raw_prev && (!has_target) && (!s_yaw_home_ramp))
    {
        s_yaw_release_target = Gimbal.Get_Now_Yaw_Angle();
        s_yaw_release_valid = true;
    }
    s_yaw_stick_raw_prev = yaw_stick_raw_active;
    if (s_yaw_release_valid)
    {
        s_yaw_release_target += yaw_gyro_part * kControlDt;
    }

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
    else if (stick_released && (!has_target) && (!s_yaw_home_ramp))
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
        if (s_yaw_home_ramp || has_target)
        {
            // 回车头斜坡或视觉接管：立刻把位置环交回去，不等刹停。
            brake_done = true;
        }
        else if (Math_Abs(yaw_speed_now) <= GIMBAL_TEST_STOP_BAND)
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
                s_yaw_target_abs = Gimbal.Get_Now_Yaw_Angle();
                s_target_yaw_angle = s_yaw_target_abs;
                s_yaw_release_valid = false;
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
    Gimbal.Set_Target_Pitch_Omega(ramped_pitch_omega);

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

    if (has_target)
    {
        // 摇杆优先：操作者一动就取消回车头斜坡（与手动路径同一条规则）。
        if (s_yaw_home_ramp &&
            (Math_Abs(ramped_yaw_omega) > GIMBAL_TEST_STOP_BAND))
        {
            s_yaw_home_ramp = false;
        }
        if (!s_was_vision_mode)
        {
            // 刚切进视觉：回车头的斜坡让位，目标角直接取视觉绝对角。
            s_yaw_home_ramp = false;
            s_yaw_target_abs = Unwrap_Near_Reference(
                Gimbal.Get_Now_Yaw_Angle(), Manifold.Get_Vision_Yaw_Command() * kDegToRad);
            s_target_yaw_angle = s_yaw_target_abs;
            // 视觉目标接管：清掉手动锁角期间攒的位置积分，从视觉目标重新开始。
            Gimbal.Motor_Yaw.PID_Angle.Set_Integral_Error(0.0f);
        }
        else
        {
            // 跟随视觉绝对角 + 操作手微调（摇杆角速度 × 控制周期）。
            s_yaw_home_ramp = false;
            s_yaw_target_abs =
                Unwrap_Near_Reference(s_yaw_target_abs,
                                      Manifold.Get_Vision_Yaw_Command() * kDegToRad) +
                yaw_total_omega * kControlDt;
            s_target_yaw_angle = s_yaw_target_abs;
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
                // 刹停期间：目标角跟着实际角走，位置环不发力。
                // 否则位置环会拽住还在飞的转子：冲过锁存点再被拉回来。
                s_yaw_target_abs = Gimbal.Get_Now_Yaw_Angle();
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
