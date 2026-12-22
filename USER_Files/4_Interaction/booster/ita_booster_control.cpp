/**
 * @file ita_booster_control.cpp
 * @brief 发射机构交互控制：Xbox 扳机分档触发单发与连发，并维护本地热量估计
 * @author yssickjgd (1345578933@qq.com)
 * @version 1.0
 * @copyright USTC-RoboWalker (c) 2023-2024
 *
 * 交互层采用四态有限状态机：
 * 失能(DISABLE) / 停火(CEASEFIRE) / 单发(SPOT) / 连发(CONTINUOUS)
 */
#include "../robot/ita_robot.h"
#include "booster_heat_config.h"
#include <math.h>

extern volatile uint8_t DR16_Launcher_RB;
extern volatile uint8_t DR16_Launcher_RT;
extern volatile uint32_t DR16_Last_Frame_Tick;
// 热量 FSM 状态：
// 0 = Safe（全速） 1 = Warn（限频） 2 = Danger（停火）
volatile uint8_t Booster_Heat_FSM_State = 0U;

namespace
{
constexpr float kShotAngleRad = 2.0f * PI / 8.0f;
constexpr float kHeatPerShot = 10.0f;
// 热量上限 80，冷却速率 12/s。
constexpr float kHeatLimit = 80.0f;
constexpr float kHeatCooldownPerSecond = 12.0f;
constexpr float kMaxPlausibleFeederDeltaPerMs = 0.20f;
constexpr uint32_t kRemoteTimeoutMs = 250U;

// RT 档位判据（DR16 的 RT 是 0..240 的模拟量）。
constexpr uint8_t kRtPressThreshold = 102U;
constexpr uint32_t kRtContinuousHoldMs = 300U;

// Local fallback estimator for operation without an initialized Referee link.
#if BOOSTER_HEAT_ENABLE
float g_local_heat = 0.0f;
float g_feeder_progress = 0.0f;
float g_previous_feeder_angle = 0.0f;
bool g_feeder_angle_initialized = false;
#endif

void UpdateLocalHeat(Class_Robot &robot)
{
#if BOOSTER_HEAT_ENABLE
    const float now_angle = robot.Booster.Motor_Driver.Get_Now_Angle();
    if (robot.Booster.Motor_Driver.Get_Status() == Motor_DJI_Status_ENABLE)
    {
        if (!g_feeder_angle_initialized)
        {
            g_previous_feeder_angle = now_angle;
            g_feeder_angle_initialized = true;
        }
        else
        {
            const float delta = now_angle - g_previous_feeder_angle;
            g_previous_feeder_angle = now_angle;
            if (fabsf(delta) <= kMaxPlausibleFeederDeltaPerMs)
            {
                g_feeder_progress += delta;
                while (g_feeder_progress >= kShotAngleRad)
                {
                    g_local_heat += kHeatPerShot;
                    g_feeder_progress -= kShotAngleRad;
                }
                // Retain a bounded negative remainder after anti-jam backoff.
                while (g_feeder_progress <= -kShotAngleRad)
                {
                    g_feeder_progress += kShotAngleRad;
                }
            }
        }
    }
    else
    {
        g_feeder_angle_initialized = false;
    }

    g_local_heat -= kHeatCooldownPerSecond * 0.001f;
    if (g_local_heat < 0.0f) g_local_heat = 0.0f;
    if (g_local_heat > kHeatLimit) g_local_heat = kHeatLimit;

    robot.Booster.Set_Now_Heat(g_local_heat);

    // 热量上限 / 冷却速率：裁判系统在线可信时用裁判系统下发的值。
    if (robot.Referee.Get_Status() == Referee_Status_ENABLE &&
        robot.Referee.Get_Referee_Trust_Status() == Referee_Data_Status_ENABLE)
    {
        const float referee_limit = (float)robot.Referee.Get_Self_Booster_Heat_Max();
        const float referee_cd = (float)robot.Referee.Get_Self_Booster_Heat_CD();
        robot.Booster.Set_Heat_Limit_Max((referee_limit > 0.0f) ? referee_limit : kHeatLimit);
        robot.Booster.Set_Heat_CD((referee_cd > 0.0f) ? referee_cd : kHeatCooldownPerSecond);
    }
    else
    {
        // 裁判系统没接：先用本地常量顶上（比赛是步兵对抗赛 80/12）。
        robot.Booster.Set_Heat_Limit_Max(kHeatLimit);
        robot.Booster.Set_Heat_CD(kHeatCooldownPerSecond);
    }
#else
    // 热量机制关掉：拨盘转多少都不记热量，遥测里的热量恒 0。
    robot.Booster.Set_Now_Heat(0.0f);
    robot.Booster.Set_Heat_Limit_Max(kHeatLimit);
    robot.Booster.Set_Heat_CD(kHeatCooldownPerSecond);
#endif
}

void AbortFeeder(Class_Robot &robot)
{
    // 只有 M2006 真正掉线时才把拨盘切到零电流。
    auto &feeder = robot.Booster.Motor_Driver;
    feeder.Set_Control_Method(Motor_DJI_Control_Method_CURRENT);
    feeder.Set_Target_Current(0.0f);
    feeder.Set_Target_Omega(0.0f);
    feeder.Set_Feedforward_Current(0.0f);
    feeder.Set_Feedforward_Omega(0.0f);
    feeder.PID_Angle.Set_Integral_Error(0.0f);
    feeder.PID_Omega.Set_Integral_Error(0.0f);
}

#if BOOSTER_HEAT_ENABLE
/**
 * @brief 取当前有效的射击热量
 * @note 裁判系统在线且可信时，裁判系统的热量才是判罚依据，
 *
 * 本地估算只当备份。裁判系统没接（现在就是这种情况，
 * ita_robot.cpp:154 的 Referee.Init 还是注释状态）时用本地估算。
 */
float GetEffectiveHeat(Class_Robot &robot)
{
    if (robot.Referee.Get_Status() == Referee_Status_ENABLE &&
        robot.Referee.Get_Referee_Trust_Status() == Referee_Data_Status_ENABLE)
    {
        return ((float)robot.Referee.Get_Booster_17mm_1_Heat());
    }
    return (robot.Booster.Get_Now_Heat());
}
#endif

// 中科大三态 FSM（Safe / Warn / Danger）

// 全速区上沿：heat <= Safe 时射频拉满
constexpr float kHeatFSM_Safe = Params::booster_heat_limit_slowdown_threshold;
// 危险线：heat > Danger 时连发停火
constexpr float kHeatFSM_Danger = Params::booster_heat_limit_ceasefire_threshold;
// 全速射速（发/秒）= params.yaml 的 booster.target_ammo_shoot_frequency
constexpr float kHeatFSM_RateMax = Params::booster_target_ammo_shoot_frequency;
// / 预警区下限射速（发/秒）
constexpr float kHeatFSM_RateMin = 4.0f;
// / Danger 的恢复线(迟滞), 热量单位。
constexpr float kHeatFSM_Resume = Params::booster_heat_limit_resume_threshold;

// 单发的硬上限(兜底), 热量单位。
constexpr float kHeatSingle_HardMax = 70.0f;

enum Enum_Heat_FSM_State
{
    HEAT_FSM_SAFE = 0,
    HEAT_FSM_WARN = 1,
    HEAT_FSM_DANGER = 2,
};

// 当前 FSM 状态
Enum_Heat_FSM_State g_heat_fsm_state = HEAT_FSM_SAFE;
// 当前限频后的射速（发/秒）
float g_heat_rate_limit = kHeatFSM_RateMax;

#if BOOSTER_HEAT_ENABLE
/**
 * @brief 预警区的射速映射（线性下降）
 *
 * rate(heat) = RateMax - (RateMax - RateMin) * (heat - Safe)/(Danger - Safe)
 * heat = 40 -> 15 发/s（全速）
 */
static float HeatFSM_Rate_For_Heat(float heat)
{
    const float span = (kHeatFSM_Danger - kHeatFSM_Safe);
    float rate = kHeatFSM_RateMax -
                 (kHeatFSM_RateMax - kHeatFSM_RateMin) *
                 ((heat - kHeatFSM_Safe) / span);
    if (rate < kHeatFSM_RateMin) rate = kHeatFSM_RateMin;
    if (rate > kHeatFSM_RateMax) rate = kHeatFSM_RateMax;
    return rate;
}
#endif

/**
 * @brief 更新热量 FSM（每拍调用一次）
 * @return 当前状态
 *
 * 射速映射线性，Safe -> Danger 之间连续下降：
 * rate(heat) = RateMax - (RateMax - RateMin) × (heat - Safe)/(Danger - Safe)
 */
Enum_Heat_FSM_State UpdateHeatFSM(Class_Robot &robot)
{
#if BOOSTER_HEAT_ENABLE
    const float heat = GetEffectiveHeat(robot);

    // Danger 带迟滞。
    if (g_heat_fsm_state == HEAT_FSM_DANGER)
    {
        if (heat > kHeatFSM_Resume)
        {
            g_heat_rate_limit = 0.0f;  // 保持 Danger：停火
        }
        else
        {
            g_heat_fsm_state = (heat <= kHeatFSM_Safe) ? HEAT_FSM_SAFE : HEAT_FSM_WARN;
            g_heat_rate_limit = HeatFSM_Rate_For_Heat(heat);
        }
    }
    else if (heat <= kHeatFSM_Safe)
    {
        g_heat_fsm_state = HEAT_FSM_SAFE;
        g_heat_rate_limit = kHeatFSM_RateMax;
    }
    else if (heat <= kHeatFSM_Danger)
    {
        g_heat_fsm_state = HEAT_FSM_WARN;
        g_heat_rate_limit = HeatFSM_Rate_For_Heat(heat);
    }
    else
    {
        g_heat_fsm_state = HEAT_FSM_DANGER;
        g_heat_rate_limit = 0.0f;
    }
    // 把限频写回发射机构：拨盘目标角速度 = 射速 × 2π/爪数。
    robot.Booster.Set_Max_Ammo_Shoot_Frequency(g_heat_rate_limit);
    Booster_Heat_FSM_State = (uint8_t)g_heat_fsm_state;
    return g_heat_fsm_state;
#else
    // 热量机制关掉：不算热量、不限频、不拦发。
    // 射速固定在 Safe 区的全速（射速上限本身没变）。
    g_heat_fsm_state = HEAT_FSM_SAFE;
    g_heat_rate_limit = kHeatFSM_RateMax;
    robot.Booster.Set_Max_Ammo_Shoot_Frequency(g_heat_rate_limit);
    Booster_Heat_FSM_State = BOOSTER_HEAT_DISABLED_MARKER;
    return g_heat_fsm_state;
#endif
}

/**
 * @brief 现在允不允许再打
 * @param single_shot true = 单发（点射），false = 连发
 *
 * 中科大视频原话："单发不加热量限制，只有连发加"。
 * 理由：单发是操作手点按触发，间隔长，不会连续爆热量；
 */
bool HeatAllowsFire(Class_Robot &robot, bool single_shot)
{
#if BOOSTER_HEAT_ENABLE
    // Danger 段一发都不打。
    if (g_heat_fsm_state == HEAT_FSM_DANGER)
    {
        return false;
    }
    if (single_shot)
    {
        // 硬上限兜底：heat + 10 <= 80 = Q0，绝不触发裁判系统锁定。
        return (GetEffectiveHeat(robot) <= kHeatSingle_HardMax);
    }
    return true;
#else
    // 热量机制关掉：一律放行。
    (void)robot;
    (void)single_shot;
    return true;
#endif
}

bool FrictionWheelsReady(Class_Robot &robot)
{
    const float target = robot.Booster.Get_Friction_Omega();
    if (robot.Booster.Motor_Friction_Left.Get_Status() != Motor_DJI_Status_ENABLE ||
        robot.Booster.Motor_Friction_Right.Get_Status() != Motor_DJI_Status_ENABLE)
        return false;

    const float left = robot.Booster.Motor_Friction_Left.Get_Now_Filter_Omega();
    const float right = robot.Booster.Motor_Friction_Right.Get_Now_Filter_Omega();
    // 方向要对，转速要落在目标附近的窗口里。
    const float ready_tol = (Params::booster_friction_ready_tolerance);
    const bool in_window = (left >= target * (1.0f - ready_tol) &&
                            left <= target * (1.0f + ready_tol) &&
                            right <= -target * (1.0f - ready_tol) &&
                            right >= -target * (1.0f + ready_tol));
    static int32_t ready_count = 0;
    if (!in_window)
    {
        ready_count = 0;
        return false;
    }
    if (ready_count < 20)
    {
        ++ready_count;
        return false;
    }
    return true;
}
}

void Class_Robot::Booster_Control()
{
    // 交互层状态。
    static bool rb_previous = false;
    static bool rb_release_seen = false;
    static bool friction_enabled = false;
    static bool trigger_armed = false;
    // 排队中的扳机直接存在 Booster 里。
    static bool rt_pressed_previous = false;
    static uint32_t rt_pressed_ms = 0U;
    // 卡弹回拨锁存：防卡弹确认/处理期间强制停火，扳机必须松开再按才能重新发射。
    static bool jam_lockout = false;

#if LAUNCHER_BENCH
    // 台架版不做热量：不算热量、不限频、不拦发，射速固定为全速。
    Booster.Set_Max_Ammo_Shoot_Frequency(LAUNCHER_BENCH_SHOOT_FREQUENCY);
#else
    UpdateLocalHeat(*this);
    // 热量 FSM 必须在热量与热量上限都更新之后刷新。
    UpdateHeatFSM(*this);
#endif

    const uint32_t now = HAL_GetTick();
    const bool remote_alive = (DR16_Last_Frame_Tick != 0U) &&
        ((now - DR16_Last_Frame_Tick) <= kRemoteTimeoutMs) &&
        (DR16.Get_Status() == DR16_Status_ENABLE);
    const uint8_t rt = DR16_Launcher_RT;

    // 遥控器掉线：无条件失能，但保留摩擦轮的开关意图。
    if (!remote_alive)
    {
#if LAUNCHER_BENCH
        // 台架上位机掉线/重连后必须重新按 F 才允许起转。
        friction_enabled = false;
#endif
        rb_release_seen = false;
        rb_previous = false;
        trigger_armed = false;
        jam_lockout = false;
        Booster.Set_Feeder_Pending_Shot(false);
        rt_pressed_ms = 0U;
        Booster.Set_Feeder_Continuous_Request(false);
        Booster.Set_Booster_Control_Type(Booster_Control_Type_DISABLE);
        return;
    }

#if LAUNCHER_BENCH
    // 台架调速：键鼠上位机用 mouse_z = 目标 rad/s × 10；限幅后写回摩擦轮目标。
    {
        const int16_t gear_raw = Now_UART_Rx_Data.Mouse_Z;
        if (gear_raw > 0)
        {
            float gear = (float)gear_raw * 0.1f;
            Math_Constrain(&gear, LAUNCHER_BENCH_GEAR_MIN_RAD_S, LAUNCHER_BENCH_GEAR_MAX_RAD_S);
            Booster.Set_Friction_Omega(gear);
        }
    }
#endif

    // 原来这里有一行 `#if RM_BENCH_FRICTION_GEAR`，
    if (DR16_Launcher_RB == 0U)
    {
        rb_release_seen = true;
    }
    const bool rb_pressed = (DR16_Launcher_RB != 0U);


    // RB 改成短按 toggle。
    if (rb_pressed && !rb_previous)
    {
        if (rb_release_seen)
        {
            friction_enabled = !friction_enabled;
            if (!friction_enabled)
            {
                Booster.Set_Feeder_Continuous_Request(false);
                trigger_armed = false;
                Booster.Set_Feeder_Pending_Shot(false);
                rt_pressed_ms = 0U;
            }
        }
    }
    rb_previous = rb_pressed;

    // 摩擦轮没开 => 发射机构失能, RT 完全无效。
    if (!friction_enabled)
    {
        Booster.Set_Feeder_Continuous_Request(false);
        Booster.Set_Booster_Control_Type(Booster_Control_Type_DISABLE);
        Booster.Set_Feeder_Pending_Shot(false);
        jam_lockout = false;
        rt_pressed_ms = 0U;
        return;
    }

    // 拨盘电机掉线：不允许发射，拨盘切回停火并清零电流。
    if (Booster.Motor_Driver.Get_Status() != Motor_DJI_Status_ENABLE)
    {
        AbortFeeder(*this);
        Booster.Set_Feeder_Continuous_Request(false);
        Booster.Set_Booster_Control_Type(Booster_Control_Type_CEASEFIRE);
        trigger_armed = false;
        jam_lockout = false;
        Booster.Set_Feeder_Pending_Shot(false);
        rt_pressed_ms = 0U;
        return;
    }

    // 卡弹回拨锁存：防卡弹确认/处理期间交互层不许把状态改回连发；
    // 扳机一直按着也不许在回拨结束后自动重新起发，必须松开扳机再按。
    {
        const uint8_t jam_state = Booster.Get_Jamming_FSM_Status();
        if (jam_state == FSM_Anti_Jamming_Status_JAMMING_CONFIRM ||
            jam_state == FSM_Anti_Jamming_Status_PROCESSING)
        {
            jam_lockout = true;
        }
        if (jam_lockout)
        {
            Booster.Set_Feeder_Continuous_Request(false);
            Booster.Set_Feeder_Pending_Shot(false);
            Booster.Set_Booster_Control_Type(Booster_Control_Type_CEASEFIRE);
            rt_pressed_ms = 0U;
            trigger_armed = false;
            rt_pressed_previous = (rt > kRtPressThreshold);
            if ((rt <= kRtPressThreshold) &&
                (jam_state == FSM_Anti_Jamming_Status_NORMAL))
            {
                // 扳机已松开且卡弹回拨结束：解除锁存，重新武装。
                jam_lockout = false;
                trigger_armed = true;
            }
            return;
        }
    }

    // RT 档位。
    const bool rt_pressed = (rt > kRtPressThreshold);
    // RT 的按下沿：遥控帧率只有 50 Hz, 电平会保持 20 ms,
    const bool rt_press_edge = (rt_pressed && !rt_pressed_previous);
    rt_pressed_previous = rt_pressed;
    if (rt_pressed)
    {
        ++rt_pressed_ms;
    }
    else
    {
        rt_pressed_ms = 0U;
    }
    const bool continuous_intent = (rt_pressed_ms >= kRtContinuousHoldMs);

    // 连发态的退出条件改成迟滞。
    if (Booster.Get_Booster_Control_Type() == Booster_Control_Type_CONTINUOUS)
    {
        if (rt_pressed)
        {
            // 连发中：热量到顶前主动停火。
            if (!HeatAllowsFire(*this, false))
            {
                Booster.Set_Feeder_Continuous_Request(false);
                Booster.Set_Booster_Control_Type(Booster_Control_Type_CEASEFIRE);
                trigger_armed = false;
                Booster.Set_Feeder_Pending_Shot(false);
                return;
            }
            Booster.Set_Feeder_Continuous_Request(true);
        }
        else
        {
            Booster.Set_Feeder_Continuous_Request(false);
            Booster.Set_Booster_Control_Type(Booster_Control_Type_CEASEFIRE);
            trigger_armed = false;
            Booster.Set_Feeder_Pending_Shot(false);
        }
        return;
    }

    // 扳机排队 —— 解决"快速短按两下 RT 只能打一发"。
    if (continuous_intent)
    {
        // 连发入口也要看热量：
        if (!HeatAllowsFire(*this, false))
        {
            Booster.Set_Feeder_Continuous_Request(false);
            Booster.Set_Booster_Control_Type(Booster_Control_Type_CEASEFIRE);
            return;
        }
        if (!FrictionWheelsReady(*this))
        {
            // 摩擦轮没就绪：保持停火，等就绪后自动进入连发（不丢扳机意图）。
            Booster.Set_Booster_Control_Type(Booster_Control_Type_CEASEFIRE);
            return;
        }
        Booster.Set_Feeder_Continuous_Request(true);
        // 取消在途单发，让连发无缝接管。
        Booster.Abort_Feeder_Shot();
        Booster.Set_Booster_Control_Type(Booster_Control_Type_CONTINUOUS);
        trigger_armed = false;
        Booster.Set_Feeder_Pending_Shot(false);
        return;
    }

    if (Booster.Get_Feeder_Shot_Active())
    {
        // 本发还在进行中：这一扳不能丢，记下来等本发结束补发。
        if (rt_press_edge)
        {
            Booster.Set_Feeder_Pending_Shot(true);
        }
        return;
    }

    if (Booster.Get_Feeder_Pending_Shot())
    {
        // 排队的扳机：本发已结束，摩擦轮就绪就补发（不再要求"再按一次"）。
        if (!FrictionWheelsReady(*this))
        {
            // 摩擦轮没就绪：不丢这一扳，等就绪后自动补发。
            return;
        }
        // 也不发：保持排队，等热量降下来自动补发。
        if (!HeatAllowsFire(*this, true))
        {
            Booster.Set_Booster_Control_Type(Booster_Control_Type_CEASEFIRE);
            return;
        }
        Booster.Set_Feeder_Pending_Shot(false);
        Booster.Set_Feeder_Continuous_Request(false);
        Booster.Set_Booster_Control_Type(Booster_Control_Type_SPOT);
        trigger_armed = false;
        return;
    }

    // RT 松开 => 停火 + 重新武装（下一扳可以再打一发）。
    if (!rt_pressed)
    {
        trigger_armed = true;
        Booster.Set_Booster_Control_Type(Booster_Control_Type_CEASEFIRE);
        return;
    }

    // 单发：边缘触发，一次扳机动作最多一发。
    if (!trigger_armed)
    {
        return;
    }
    if (!FrictionWheelsReady(*this))
    {
        // 摩擦轮没就绪：不消耗这一扳，等就绪后自动补发。
        return;
    }

    // 单发也要看热量，但走单发放行线。
    if (!HeatAllowsFire(*this, true))
    {
        Booster.Set_Feeder_Pending_Shot(true);
        Booster.Set_Booster_Control_Type(Booster_Control_Type_CEASEFIRE);
        trigger_armed = false;
        return;
    }

    Booster.Set_Feeder_Continuous_Request(false);
    Booster.Set_Booster_Control_Type(Booster_Control_Type_SPOT);
    trigger_armed = false;
}
