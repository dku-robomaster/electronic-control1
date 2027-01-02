/**
 * @file crt_gimbal_motor.cpp
 * @author yssickjgd (1345578933@qq.com)
 * @brief 云台电机
 * @version 0.1
 * @copyright USTC-RoboWalker (c) 2024
 */

/* 头文件包含 ---- */

#include "crt_gimbal_motor.h"
#include "crt_gimbal_trace.h"
#include "crt_gimbal_bench_id.h"
#include <math.h>

// TIM2 的 1 ms 中断里跑着 gimbal + launcher + chassis 的
volatile uint32_t Gimbal_Ctrl_Tick_Count = 0U;
volatile uint32_t Gimbal_Ctrl_Last_Tick = 0U;

/**
 * @brief 惯量前馈：由参考速度差分得到参考角加速度，输出 J*alpha/kt 电流
 *
 * 参考速度只取世界系指令角速度（摇杆斜坡 + 回车头斜坡，不含陀螺补偿），
 * 由云台层通过 Set_Inertia_Ref_Omega 传进来。默认 gain=0 时返回 0。
 * 世界系锁定时枪口世界系角加速度≈0，不该因底盘转动/陀螺补偿跳变注入脉冲。
 */
static float Gimbal_Inertia_FF_Step(float ref_omega, float &prev_omega, float &alpha_f,
                                    uint8_t &valid, float inertia, float gain,
                                    float max_current, float tau)
{
    if ((gain <= 0.0f) || (inertia <= 0.0f) || (GIMBAL_TEST_MOTOR_KT <= 1e-6f))
    {
        prev_omega = ref_omega;
        alpha_f = 0.0f;
        valid = 0U;
        return (0.0f);
    }
    if (valid == 0U)
    {
        prev_omega = ref_omega;
        alpha_f = 0.0f;
        valid = 1U;
        return (0.0f);
    }
    const float dt = 0.001f;
    const float alpha_raw = (ref_omega - prev_omega) / dt;
    prev_omega = ref_omega;
    const float k = dt / (tau + dt);
    alpha_f += (alpha_raw - alpha_f) * k;
    float i_ff = gain * inertia * alpha_f / GIMBAL_TEST_MOTOR_KT;
    if (i_ff > max_current) { i_ff = max_current; }
    if (i_ff < -max_current) { i_ff = -max_current; }
    return (i_ff);
}

/**
 * @brief 二阶陷波器（RBJ notch biquad，Direct Form I，1 kHz）
 *
 * y[n] = b0*x[n] + b1*x[n-1] + b2*x[n-2] - a1*y[n-1] - a2*y[n-2]
 * a1/a2 已按 a0 归一化（带符号，见调用处）。只用于 pitch 速度反馈模态抑制。
 */
static float Gimbal_Notch_Step(float x, float b0, float b1, float b2,
                               float a1, float a2,
                               float &x1, float &x2, float &y1, float &y2)
{
    const float y = b0 * x + b1 * x1 + b2 * x2 - a1 * y1 - a2 * y2;
    x2 = x1;
    x1 = x;
    y2 = y1;
    y1 = y;
    return (y);
}

/**
 * @brief 初始化 yaw 轴的惯量前馈 + ESO（参数在 params.yaml，默认关闭）
 */
void Class_Gimbal_Yaw_Motor_DJI_GM6020::Init_Assist()
{
    ESO.Init(GIMBAL_TEST_YAW_INERTIA, GIMBAL_TEST_MOTOR_KT,
             GIMBAL_TEST_YAW_SPEED_FF_SLOPE, GIMBAL_TEST_YAW_SPEED_FF_BASE,
             GIMBAL_TEST_ESO_FRICTION_VC, GIMBAL_TEST_YAW_ESO_BANDWIDTH,
             GIMBAL_TEST_ESO_GAIN, GIMBAL_TEST_ESO_DISTURB_LIMIT,
             GIMBAL_TEST_ESO_COMP_LIMIT, GIMBAL_TEST_ESO_COMP_SLEW);
    ESO.Set_Enabled((GIMBAL_TEST_YAW_ESO_ENABLE != 0) ? 1U : 0U);
    ESO_Active = 0U;
    ESO_Last_Applied_Current = 0.0f;
    ESO_Last_Gravity_FF = 0.0f;
    Inertia_Ref_Omega = 0.0f;
    Inertia_Ref_Omega_Prev = 0.0f;
    Inertia_Alpha_Filtered = 0.0f;
    Inertia_Valid = 0U;
    Inertia_FF_Current = 0.0f;
    Angle_Damp_Filtered = 0.0f;

    // v15：yaw 速度反馈陷波器系数（f0<=0 或 Q<=0 时直通）。
    Speed_Notch_X1 = 0.0f;
    Speed_Notch_X2 = 0.0f;
    Speed_Notch_Y1 = 0.0f;
    Speed_Notch_Y2 = 0.0f;
    Speed_Feedback_Control = 0.0f;
    External_Speed_Feedback = 0.0f;
    External_Speed_Enable = 0U;
    External_Speed_Blend_Target = 0.0f;
    External_Speed_Blend = 0.0f;
    Speed_Feedback_Used = 0.0f;
    {
        const float fs = 1000.0f;
        const float f0 = GIMBAL_TEST_YAW_SPEED_NOTCH_HZ;
        const float q = GIMBAL_TEST_YAW_SPEED_NOTCH_Q;
        if ((f0 > 0.0f) && (f0 < (0.45f * fs)) && (q > 0.0f))
        {
            const float w0 = 6.2831853072f * f0 / fs;
            const float cw = cosf(w0);
            const float sw = sinf(w0);
            const float alpha = sw / (2.0f * q);
            const float a0 = 1.0f + alpha;
            Speed_Notch_B0 = 1.0f / a0;
            Speed_Notch_B1 = -2.0f * cw / a0;
            Speed_Notch_B2 = 1.0f / a0;
            Speed_Notch_A1 = -2.0f * cw / a0;
            Speed_Notch_A2 = (1.0f - alpha) / a0;
            Speed_Notch_Enable = 1U;
        }
        else
        {
            Speed_Notch_B0 = 1.0f;
            Speed_Notch_B1 = 0.0f;
            Speed_Notch_B2 = 0.0f;
            Speed_Notch_A1 = 0.0f;
            Speed_Notch_A2 = 0.0f;
            Speed_Notch_Enable = 0U;
        }
    }
    // v16：yaw 第二级速度反馈陷波器（串联在第一级之后，f0<=0 或 Q<=0 时直通）。
    Speed_Notch2_X1 = 0.0f;
    Speed_Notch2_X2 = 0.0f;
    Speed_Notch2_Y1 = 0.0f;
    Speed_Notch2_Y2 = 0.0f;
    {
        const float fs = 1000.0f;
        const float f0 = GIMBAL_TEST_YAW_SPEED_NOTCH2_HZ;
        const float q = GIMBAL_TEST_YAW_SPEED_NOTCH2_Q;
        if ((f0 > 0.0f) && (f0 < (0.45f * fs)) && (q > 0.0f))
        {
            const float w0 = 6.2831853072f * f0 / fs;
            const float cw = cosf(w0);
            const float sw = sinf(w0);
            const float alpha = sw / (2.0f * q);
            const float a0 = 1.0f + alpha;
            Speed_Notch2_B0 = 1.0f / a0;
            Speed_Notch2_B1 = -2.0f * cw / a0;
            Speed_Notch2_B2 = 1.0f / a0;
            Speed_Notch2_A1 = -2.0f * cw / a0;
            Speed_Notch2_A2 = (1.0f - alpha) / a0;
            Speed_Notch2_Enable = 1U;
        }
        else
        {
            Speed_Notch2_B0 = 1.0f;
            Speed_Notch2_B1 = 0.0f;
            Speed_Notch2_B2 = 0.0f;
            Speed_Notch2_A1 = 0.0f;
            Speed_Notch2_A2 = 0.0f;
            Speed_Notch2_Enable = 0U;
        }
    }
    // v20：yaw 第三级速度反馈陷波器（串联在前两级之后，f0<=0 或 Q<=0 时直通）。
    Speed_Notch3_X1 = 0.0f;
    Speed_Notch3_X2 = 0.0f;
    Speed_Notch3_Y1 = 0.0f;
    Speed_Notch3_Y2 = 0.0f;
    {
        const float fs = 1000.0f;
        const float f0 = GIMBAL_TEST_YAW_SPEED_NOTCH3_HZ;
        const float q = GIMBAL_TEST_YAW_SPEED_NOTCH3_Q;
        if ((f0 > 0.0f) && (f0 < (0.45f * fs)) && (q > 0.0f))
        {
            const float w0 = 6.2831853072f * f0 / fs;
            const float cw = cosf(w0);
            const float sw = sinf(w0);
            const float alpha = sw / (2.0f * q);
            const float a0 = 1.0f + alpha;
            Speed_Notch3_B0 = 1.0f / a0;
            Speed_Notch3_B1 = -2.0f * cw / a0;
            Speed_Notch3_B2 = 1.0f / a0;
            Speed_Notch3_A1 = -2.0f * cw / a0;
            Speed_Notch3_A2 = (1.0f - alpha) / a0;
            Speed_Notch3_Enable = 1U;
        }
        else
        {
            Speed_Notch3_B0 = 1.0f;
            Speed_Notch3_B1 = 0.0f;
            Speed_Notch3_B2 = 0.0f;
            Speed_Notch3_A1 = 0.0f;
            Speed_Notch3_A2 = 0.0f;
            Speed_Notch3_Enable = 0U;
        }
    }
    // v17：yaw 位置环纠偏输出陷波器（f0<=0 或 Q<=0 时直通）。
    Angle_Out_Notch_X1 = 0.0f;
    Angle_Out_Notch_X2 = 0.0f;
    Angle_Out_Notch_Y1 = 0.0f;
    Angle_Out_Notch_Y2 = 0.0f;
    {
        const float fs = 1000.0f;
        const float f0 = GIMBAL_TEST_YAW_ANGLE_OUT_NOTCH_HZ;
        const float q = GIMBAL_TEST_YAW_ANGLE_OUT_NOTCH_Q;
        if ((f0 > 0.0f) && (f0 < (0.45f * fs)) && (q > 0.0f))
        {
            const float w0 = 6.2831853072f * f0 / fs;
            const float cw = cosf(w0);
            const float sw = sinf(w0);
            const float alpha = sw / (2.0f * q);
            const float a0 = 1.0f + alpha;
            Angle_Out_Notch_B0 = 1.0f / a0;
            Angle_Out_Notch_B1 = -2.0f * cw / a0;
            Angle_Out_Notch_B2 = 1.0f / a0;
            Angle_Out_Notch_A1 = -2.0f * cw / a0;
            Angle_Out_Notch_A2 = (1.0f - alpha) / a0;
            Angle_Out_Notch_Enable = 1U;
        }
        else
        {
            Angle_Out_Notch_B0 = 1.0f;
            Angle_Out_Notch_B1 = 0.0f;
            Angle_Out_Notch_B2 = 0.0f;
            Angle_Out_Notch_A1 = 0.0f;
            Angle_Out_Notch_A2 = 0.0f;
            Angle_Out_Notch_Enable = 0U;
        }
    }
}

/**
 * @brief 初始化 pitch 轴的惯量前馈 + ESO（参数在 params.yaml，默认关闭）
 */
void Class_Gimbal_Pitch_Motor_DJI_GM6020::Init_Assist()
{
    ESO.Init(GIMBAL_TEST_PITCH_INERTIA, GIMBAL_TEST_MOTOR_KT,
             GIMBAL_TEST_PITCH_SPEED_FF_SLOPE, GIMBAL_TEST_PITCH_SPEED_FF_BASE,
             GIMBAL_TEST_ESO_FRICTION_VC, GIMBAL_TEST_PITCH_ESO_BANDWIDTH,
             GIMBAL_TEST_ESO_GAIN, GIMBAL_TEST_ESO_DISTURB_LIMIT,
             GIMBAL_TEST_ESO_COMP_LIMIT, GIMBAL_TEST_ESO_COMP_SLEW);
    ESO.Set_Enabled((GIMBAL_TEST_PITCH_ESO_ENABLE != 0) ? 1U : 0U);
    ESO_Active = 0U;
    ESO_Last_Applied_Current = 0.0f;
    ESO_Last_Gravity_FF = 0.0f;
    Inertia_Ref_Omega = 0.0f;
    Inertia_Ref_Omega_Prev = 0.0f;
    Inertia_Alpha_Filtered = 0.0f;
    Inertia_Valid = 0U;
    Inertia_FF_Current = 0.0f;

    // v12b：pitch 速度反馈陷波器系数（参数 f0<=0 或 Q<=0 时直通）。
    Speed_Notch_X1 = 0.0f;
    Speed_Notch_X2 = 0.0f;
    Speed_Notch_Y1 = 0.0f;
    Speed_Notch_Y2 = 0.0f;
    Speed_Feedback_Notched = 0.0f;
    External_Speed_Feedback = 0.0f;
    External_Speed_Enable = 0U;
    External_Speed_Blend_Target = 0.0f;
    External_Speed_Blend = 0.0f;
    Speed_Feedback_Used = 0.0f;
    {
        const float fs = 1000.0f;
        const float f0 = GIMBAL_TEST_PITCH_SPEED_NOTCH_HZ;
        const float q = GIMBAL_TEST_PITCH_SPEED_NOTCH_Q;
        if ((f0 > 0.0f) && (f0 < (0.45f * fs)) && (q > 0.0f))
        {
            const float w0 = 6.2831853072f * f0 / fs;
            const float cw = cosf(w0);
            const float sw = sinf(w0);
            const float alpha = sw / (2.0f * q);
            const float a0 = 1.0f + alpha;
            Speed_Notch_B0 = 1.0f / a0;
            Speed_Notch_B1 = -2.0f * cw / a0;
            Speed_Notch_B2 = 1.0f / a0;
            Speed_Notch_A1 = -2.0f * cw / a0;
            Speed_Notch_A2 = (1.0f - alpha) / a0;
            Speed_Notch_Enable = 1U;
        }
        else
        {
            Speed_Notch_B0 = 1.0f;
            Speed_Notch_B1 = 0.0f;
            Speed_Notch_B2 = 0.0f;
            Speed_Notch_A1 = 0.0f;
            Speed_Notch_A2 = 0.0f;
            Speed_Notch_Enable = 0U;
        }
    }
    // v15：pitch 第二级陷波器（串联在第一级之后，f0<=0 或 Q<=0 时直通）。
    Speed_Notch2_X1 = 0.0f;
    Speed_Notch2_X2 = 0.0f;
    Speed_Notch2_Y1 = 0.0f;
    Speed_Notch2_Y2 = 0.0f;
    {
        const float fs = 1000.0f;
        const float f0 = GIMBAL_TEST_PITCH_SPEED_NOTCH2_HZ;
        const float q = GIMBAL_TEST_PITCH_SPEED_NOTCH2_Q;
        if ((f0 > 0.0f) && (f0 < (0.45f * fs)) && (q > 0.0f))
        {
            const float w0 = 6.2831853072f * f0 / fs;
            const float cw = cosf(w0);
            const float sw = sinf(w0);
            const float alpha = sw / (2.0f * q);
            const float a0 = 1.0f + alpha;
            Speed_Notch2_B0 = 1.0f / a0;
            Speed_Notch2_B1 = -2.0f * cw / a0;
            Speed_Notch2_B2 = 1.0f / a0;
            Speed_Notch2_A1 = -2.0f * cw / a0;
            Speed_Notch2_A2 = (1.0f - alpha) / a0;
            Speed_Notch2_Enable = 1U;
        }
        else
        {
            Speed_Notch2_B0 = 1.0f;
            Speed_Notch2_B1 = 0.0f;
            Speed_Notch2_B2 = 0.0f;
            Speed_Notch2_A1 = 0.0f;
            Speed_Notch2_A2 = 0.0f;
            Speed_Notch2_Enable = 0U;
        }
    }
    // v20：pitch 第三级速度反馈陷波器（串联在前两级之后，f0<=0 或 Q<=0 时直通）。
    Speed_Notch3_X1 = 0.0f;
    Speed_Notch3_X2 = 0.0f;
    Speed_Notch3_Y1 = 0.0f;
    Speed_Notch3_Y2 = 0.0f;
    {
        const float fs = 1000.0f;
        const float f0 = GIMBAL_TEST_PITCH_SPEED_NOTCH3_HZ;
        const float q = GIMBAL_TEST_PITCH_SPEED_NOTCH3_Q;
        if ((f0 > 0.0f) && (f0 < (0.45f * fs)) && (q > 0.0f))
        {
            const float w0 = 6.2831853072f * f0 / fs;
            const float cw = cosf(w0);
            const float sw = sinf(w0);
            const float alpha = sw / (2.0f * q);
            const float a0 = 1.0f + alpha;
            Speed_Notch3_B0 = 1.0f / a0;
            Speed_Notch3_B1 = -2.0f * cw / a0;
            Speed_Notch3_B2 = 1.0f / a0;
            Speed_Notch3_A1 = -2.0f * cw / a0;
            Speed_Notch3_A2 = (1.0f - alpha) / a0;
            Speed_Notch3_Enable = 1U;
        }
        else
        {
            Speed_Notch3_B0 = 1.0f;
            Speed_Notch3_B1 = 0.0f;
            Speed_Notch3_B2 = 0.0f;
            Speed_Notch3_A1 = 0.0f;
            Speed_Notch3_A2 = 0.0f;
            Speed_Notch3_Enable = 0U;
        }
    }
    // v20：pitch 位置环纠偏输出陷波器（f0<=0 或 Q<=0 时直通）。
    Angle_Out_Notch_X1 = 0.0f;
    Angle_Out_Notch_X2 = 0.0f;
    Angle_Out_Notch_Y1 = 0.0f;
    Angle_Out_Notch_Y2 = 0.0f;
    Angle_Out_Notch_Valid = 0U;
    {
        const float fs = 1000.0f;
        const float f0 = GIMBAL_TEST_PITCH_ANGLE_OUT_NOTCH_HZ;
        const float q = GIMBAL_TEST_PITCH_ANGLE_OUT_NOTCH_Q;
        if ((f0 > 0.0f) && (f0 < (0.45f * fs)) && (q > 0.0f))
        {
            const float w0 = 6.2831853072f * f0 / fs;
            const float cw = cosf(w0);
            const float sw = sinf(w0);
            const float alpha = sw / (2.0f * q);
            const float a0 = 1.0f + alpha;
            Angle_Out_Notch_B0 = 1.0f / a0;
            Angle_Out_Notch_B1 = -2.0f * cw / a0;
            Angle_Out_Notch_B2 = 1.0f / a0;
            Angle_Out_Notch_A1 = -2.0f * cw / a0;
            Angle_Out_Notch_A2 = (1.0f - alpha) / a0;
            Angle_Out_Notch_Enable = 1U;
        }
        else
        {
            Angle_Out_Notch_B0 = 1.0f;
            Angle_Out_Notch_B1 = 0.0f;
            Angle_Out_Notch_B2 = 0.0f;
            Angle_Out_Notch_A1 = 0.0f;
            Angle_Out_Notch_A2 = 0.0f;
            Angle_Out_Notch_Enable = 0U;
        }
    }
}

// ── 内环不再按 GIMBAL_MECHANISM_READY 分叉 ────────────────────────
/**
 * @brief 力矩源语义下的速度目标处理
 *
 * 认定 0x2FE 是速度源，据此做了两件事，全部推翻：
 */
float Gimbal_Torque_Source_Target(float speed_target, float now_omega, Class_PID &pid)
{
    (void)now_omega;
    if (Math_Abs(speed_target) < GIMBAL_TEST_STOP_BAND)
    {
        speed_target = 0.0f;
    }
    if (speed_target == 0.0f)
    {
        // 目标为 0 时必须清积分，残留积分会让电机在零点附近被推着走。
        pid.Set_Integral_Error(0.0f);
    }
    return speed_target;
}

// yaw 轴的振荡检测结果：频率(Hz) 与角度摆幅(rad)。0 = 未检出振荡。
volatile float Gimbal_Yaw_Osc_Frequency = 0.0f;
volatile float Gimbal_Yaw_Osc_Amplitude = 0.0f;
// pitch 轴的振荡检测结果：频率(Hz) 与角度摆幅(rad)。0 = 未检出振荡。
volatile float Gimbal_Pitch_Osc_Frequency = 0.0f;
volatile float Gimbal_Pitch_Osc_Amplitude = 0.0f;

namespace
{
float Gimbal_Test_Slew_Current(float target_current, float &limited_current)
{
    const float max_step = GIMBAL_TEST_CURRENT_SLEW_RATE * 0.001f;
    const float delta = target_current - limited_current;
    if (delta > max_step)
    {
        limited_current += max_step;
    }
    else if (delta < -max_step)
    {
        limited_current -= max_step;
    }
    else
    {
        limited_current = target_current;
    }
    return limited_current;
}



/**
 * @brief 速度环电流前馈
 *
 * 力矩源（0x2FE = 电流指令）语义下，电机在滚动状态下稳在 w_ref 上需要的
 * 电流是反电动势拖曳曲线：
 */
float Gimbal_Speed_Current_Feedforward(float omega_ref,
                                       float ff_base, float ff_slope)
{
    // 前馈 = 指令侧速度处的拖曳曲线
    const float u = omega_ref / GIMBAL_TEST_SPEED_FF_SMOOTH_OMEGA;
    const float soft_sign = u / (1.0f + Math_Abs(u));
    return ff_slope * omega_ref + ff_base * soft_sign;
}

/**
 * @brief 编码器速度估计（破断判据专用）
 *
 * 实测:
 * 编码器说转子 |v| < 0.05 rad/s（基本没动）的帧里,
 */
float Gimbal_Encoder_Omega_Window(float now_angle, float &ref_angle,
                                  float &omega, int32_t &window_count,
                                  uint8_t &valid, int32_t window_ticks)
{
    if (valid == 0U)
    {
        ref_angle = now_angle;
        omega = 0.0f;
        window_count = 0;
        valid = 1U;
        return 0.0f;
    }

    ++window_count;
    if (window_count >= window_ticks)
    {
        const float delta = now_angle - ref_angle;
        const float raw_omega = delta / ((float)window_ticks * 0.001f);
        // 速度估计的加速度限幅
        const float max_step = GIMBAL_TEST_ENCODER_OMEGA_ACCEL_LIMIT *
                               ((float)window_ticks * 0.001f);
        if (raw_omega > (omega + max_step))
        {
            omega = omega + max_step;
        }
        else if (raw_omega < (omega - max_step))
        {
            omega = omega - max_step;
        }
        else
        {
            omega = raw_omega;
        }
        ref_angle = now_angle;
        window_count = 0;
    }
    return omega;
}

// 10 ms 窗口差分速度估计：破断 / 堵转 / 超速判据用。
float Gimbal_Breakaway_Encoder_Omega(float now_angle, float &ref_angle,
                                     float &omega, int32_t &window_count,
                                     uint8_t &valid)
{
    return Gimbal_Encoder_Omega_Window(now_angle, ref_angle, omega, window_count,
                                        valid, (int32_t)GIMBAL_TEST_BREAKAWAY_ENC_WINDOW_TICKS);
}

// 3 拍原始差分速度估计：只给诊断缓冲做对照，不进控制环。
float Gimbal_Encoder_Omega_Window_Fast(float now_angle, float &ref_angle,
                                       float &omega, int32_t &window_count,
                                       uint8_t &valid, int32_t window_ticks)
{
    if (valid == 0U)
    {
        ref_angle = now_angle;
        omega = 0.0f;
        window_count = 0;
        valid = 1U;
        return 0.0f;
    }

    ++window_count;
    if (window_count >= window_ticks)
    {
        const float delta = now_angle - ref_angle;
        omega = delta / ((float)window_ticks * 0.001f);
        ref_angle = now_angle;
        window_count = 0;
    }
    return omega;
}


/**
 * @brief 最小二乘滑窗速度估计
 *
 * 把窗口内 N 拍角度拟合成一条直线，斜率即角速度。
 * 速度环反馈、松杆制动与振荡检测都用这一路。
 */
float Gimbal_Encoder_Omega_LSQ(float now_angle, float *ring, uint8_t &head,
                               uint8_t &count, float &omega, uint8_t &valid,
                               int32_t window_ticks)
{
    if (window_ticks < 2)
    {
        window_ticks = 2;
    }
    if (window_ticks > (int32_t)GIMBAL_TEST_SPEED_LSQ_MAX_TICKS)
    {
        window_ticks = (int32_t)GIMBAL_TEST_SPEED_LSQ_MAX_TICKS;
    }

    if (valid == 0U)
    {
        head = 0U;
        count = 0U;
        omega = 0.0f;
        valid = 1U;
    }

    ring[head] = now_angle;
    head = (uint8_t)((head + 1U) % (uint8_t)window_ticks);
    if (count < (uint8_t)window_ticks)
    {
        ++count;
    }

    // 窗口没填满之前不给速度：样本太少时斜率没有意义。
    if (count < (uint8_t)window_ticks)
    {
        omega = 0.0f;
        return 0.0f;
    }

    const float tbar = ((float)window_ticks - 1.0f) * 0.5f;
    float sum_y = 0.0f;
    for (int32_t k = 0; k < window_ticks; ++k)
    {
        sum_y += ring[(uint8_t)((head + (uint8_t)k) % (uint8_t)window_ticks)];
    }
    const float mean_y = sum_y / (float)window_ticks;

    float num = 0.0f;
    float den = 0.0f;
    for (int32_t k = 0; k < window_ticks; ++k)
    {
        const float tk = (float)k - tbar;
        const float y = ring[(uint8_t)((head + (uint8_t)k) % (uint8_t)window_ticks)];
        num += tk * (y - mean_y);
        den += tk * tk;
    }
    omega = num / (den * 0.001f);
    return omega;
}

/**
 * @brief 零目标反向制动：操作者松杆后，给还在转的转子补一份纯阻尼力矩
 *
 * 速度取速度环的同一路估计；电流自己限幅，给 PID 和前馈留余量。
 */
float Gimbal_Zero_Target_Brake_Current(float stick_omega, float now_omega,
                                       float gain, float max_current, float max_omega)
{
    if (gain <= 0.0f)
    {
        return 0.0f;
    }
    // 操作者还在推杆 => 绝不介入（不跟人抢云台）
    if (Math_Abs(stick_omega) >= GIMBAL_TEST_STOP_BAND)
    {
        return 0.0f;
    }
    const float aw = Math_Abs(now_omega);
    if (aw <= GIMBAL_TEST_STOP_BAND)
    {
        return 0.0f;
    }
    // 高速段不介入：那一段由速度环自己收。制动在这里只剩开关作用，
    // 加上反馈延迟就成了自持极限环（松杆后嗡嗡震）。
    if (aw > max_omega)
    {
        return 0.0f;
    }
    float mag = gain * (aw - GIMBAL_TEST_STOP_BAND);
    // 制动自己有上限：别把总指令顶到电流权限上，截断会把阻尼变成开关。
    if (mag > max_current)
    {
        mag = max_current;
    }
    return (now_omega > 0.0f) ? (-mag) : mag;
}

}

/**
 * @brief 静摩擦破断补偿：把"顶摩擦"的电流补到标定门槛
 *
 * 补偿量 = 门槛 - 当前顶摩擦的电流（不够才补），不是固定加一个值：
 * 固定值在轻载轴上够、在带载轴上不够，两头都对不上。
 * current_cmd 是速度环自己的电流（只用来顶摩擦），
 * total_cmd 是含重力前馈的总指令（只用来判是不是真卡死）。
 */
float Gimbal_Stiction_Breakaway(float demand, float current_cmd, float total_cmd,
                                 float omega_slow, float breakaway_threshold,
                                 uint8_t &armed, uint16_t &arm_ticks,
                                 uint8_t &inhibited, uint16_t &inhibit_ticks,
                                 uint16_t &release_ticks, uint16_t &rearm_ticks,
                                 uint8_t &fault)
{
    const bool has_demand = (Math_Abs(demand) > GIMBAL_TEST_BREAKAWAY_TRIGGER);
    // 破断只在速度环真的有目标时才允许施加。
    const bool speed_loop_active = (Math_Abs(demand) > GIMBAL_TEST_STOP_BAND);
    if (!has_demand)
    {
        armed = 0U;
        arm_ticks = 0U;
        inhibited = 0U;
        inhibit_ticks = 0U;
        release_ticks = 0U;
        rearm_ticks = 0U;
        fault &= (uint8_t)(~GIMBAL_TEST_FAULT_BREAKAWAY_TIMEOUT);
        return 0.0f;
    }
    if (inhibited != 0U)
    {
        // 超时锁存改成冷却后允许重试，不再锁到需求撤销为止。
        ++inhibit_ticks;
        if (inhibit_ticks >= (uint16_t)GIMBAL_TEST_BREAKAWAY_RETRY_COOLDOWN_TICKS)
        {
            inhibited = 0U;
            inhibit_ticks = 0U;
        }
        return 0.0f;
    }
    if (armed == 0U)
    {
        // 撤除后的重新武装冷却：
        if (rearm_ticks > 0U)
        {
            --rearm_ticks;
            return 0.0f;
        }
        // "卡住"的判据改成量化精确的一条：
        if (Math_Abs(omega_slow) >= GIMBAL_TEST_BREAKAWAY_STUCK_OMEGA)
        {
            return 0.0f;
        }
        if (!speed_loop_active)
        {
            return 0.0f;
        }
        armed = 1U;
        arm_ticks = 0U;
        release_ticks = 0U;
    }
    // 已武装：用10 ms 慢窗口判断转子有没有真的滚起来。
    {
        // 撤除门限 = 需求 × 比例：判"转子滚起来了"，不判"跑到指令速度"。
        float exit_omega = GIMBAL_TEST_BREAKAWAY_MOVING_OMEGA;
        const float demand_abs = Math_Abs(demand);
        const float demand_gate = demand_abs * GIMBAL_TEST_BREAKAWAY_RELEASE_RATIO;
        if (demand_gate < exit_omega)
        {
            exit_omega = demand_gate;
        }
        // 撤除门限最少是"转子动了"（一个编码器线）。
        const float exit_floor = GIMBAL_TEST_BREAKAWAY_STUCK_OMEGA;
        if (exit_omega < exit_floor)
        {
            exit_omega = exit_floor;
        }
        if (Math_Abs(omega_slow) >= exit_omega)
        {
            if (release_ticks < 0xFFFFU)
            {
                ++release_ticks;
            }
            if (release_ticks >= (uint16_t)GIMBAL_TEST_BREAKAWAY_RELEASE_TICKS)
            {
                armed = 0U;
                arm_ticks = 0U;
                release_ticks = 0U;
                rearm_ticks = (uint16_t)GIMBAL_TEST_BREAKAWAY_REARM_COOLDOWN_TICKS;
                return 0.0f;
            }
        }
        else
        {
            release_ticks = 0U;
        }
    }
    ++arm_ticks;
    if (arm_ticks >= (uint16_t)GIMBAL_TEST_BREAKAWAY_TIMEOUT_TICKS)
    {
        arm_ticks = 0U;
        // 只有转子真的没动才算堵死。
        // 转子还在慢速加速时，补偿本来就该持续到释放门限。
        const bool rotor_stuck =
            (Math_Abs(omega_slow) < GIMBAL_TEST_BREAKAWAY_STUCK_OMEGA);
        if (rotor_stuck &&
            (Math_Abs(demand) > (GIMBAL_TEST_BREAKAWAY_STUCK_OMEGA * 2.0f)) &&
            (Math_Abs(total_cmd) >= GIMBAL_TEST_BREAKAWAY_FAULT_CURRENT))
        {
            inhibited = 1U;
            inhibit_ticks = 0U;
            fault |= GIMBAL_TEST_FAULT_BREAKAWAY_TIMEOUT;
            armed = 0U;
            return 0.0f;
        }
        // 没到硬顶就继续补：撤掉补偿会形成"给一阵、停一阵"的脉冲，
        // 转子被顶一下又黏回去，看着就是一点一点地磨。
    }
    // 补偿量 = 把顶摩擦的电流补到门槛。
    // 电流与需求反向时是速度环在刹车，不顶。
    const float have = Math_Abs(current_cmd);
    float assist = 0.0f;
    if ((have < breakaway_threshold) && ((current_cmd * demand) >= 0.0f))
    {
        assist = breakaway_threshold - have;
    }
    return (demand > 0.0f) ? assist : -assist;
}


// 极性开关在云台头文件里定义，没定义就直接编译报错。
#ifndef GIMBAL_MECHANISM_READY
#error "GIMBAL_MECHANISM_READY must be defined for gimbal motor polarity selection"
#endif

/* Private macros ------------------------------------------------------------*/

/* 私有类型 ---- */

/* 私有变量 ------ */

/* Private function declarations ---------------------------------------------*/

/* 函数原型声明 -- */

/**
 * @brief TIM定时器中断定期检测电机是否存活
 */
void Class_Gimbal_Yaw_Motor_DJI_GM6020::TIM_100ms_Alive_PeriodElapsedCallback()
{
    // 判断该时间段内是否接收过电机数据
    if (Flag == Pre_Flag)
    {
        // 电机断开连接
        Motor_DJI_Status = Motor_DJI_Status_DISABLE;
        PID_Angle.Set_Integral_Error(0.0f);
        PID_Omega.Set_Integral_Error(0.0f);
        PID_Current.Set_Integral_Error(0.0f);
    }
    else
    {
        // 电机保持连接
        Motor_DJI_Status = Motor_DJI_Status_ENABLE;
    }
    Pre_Flag = Flag;
}

/**
 * @brief TIM定时器中断计算回调函数，计算周期取决于电机反馈周期
 */
void Class_Gimbal_Yaw_Motor_DJI_GM6020::TIM_Calculate_PeriodElapsedCallback()
{
    // 堵转卸力的状态：掉线时必须清掉，
    // 否则重新使能时还压着电流。
    static float    relay_ang_ref = 0.0f;
    static float    relay_omega = 0.0f;
    static uint16_t relay_period = 0U;
    static uint16_t relay_ticks = 0U;
    static uint8_t  relay_init = 0U;
    static uint8_t  relay_latched = 0U;

    // 控制环执行频率探针（见文件顶部的说明）。
    ++Gimbal_Ctrl_Tick_Count;
    Gimbal_Ctrl_Last_Tick = HAL_GetTick();

    // 电机掉线：不驱动、不累计故障，输出归零。
    // 掉线的那台由这一层自己停住 —— 云台层不为它连坐另一台。
    if (Motor_DJI_Status != Motor_DJI_Status_ENABLE)
    {
        Target_Current = 0.0f;
        Feedforward_Current = 0.0f;
        Target_Omega = 0.0f;
        Feedforward_Omega = 0.0f;
        Speed_Target = 0.0f;
        Demand_Omega = 0.0f;
        PID_Angle.Set_Integral_Error(0.0f);
        PID_Omega.Set_Integral_Error(0.0f);
        PID_Current.Set_Integral_Error(0.0f);
        Gimbal_Fault = 0U;
        // 堵转卸力的锁存也要清：重新使能时不能还压着电流。
        relay_ang_ref = Rx_Data.Now_Angle;
        relay_omega = 0.0f;
        relay_period = 0U;
        relay_ticks = 0U;
        relay_init = 0U;
        relay_latched = 0U;
        // 惯量前馈 + ESO：掉线时必须清状态，重新使能后从当前测量重新对齐。
        ESO.Reset();
        Inertia_Valid = 0U;
        Inertia_Alpha_Filtered = 0.0f;
        Inertia_FF_Current = 0.0f;
        ESO_Last_Applied_Current = 0.0f;
        ESO_Last_Gravity_FF = 0.0f;
        // 速度估计与两级控制低通的状态一并清除，重新在线后从当前编码器重新建立。
        Speed_Lsq = 0.0f;
        Speed_Fb_Control = 0.0f;
        Speed_Fb_Control2 = 0.0f;
        Speed_Feedback_Control = 0.0f;
        Speed_Notch_X1 = 0.0f;
        Speed_Notch_X2 = 0.0f;
        Speed_Notch_Y1 = 0.0f;
        Speed_Notch_Y2 = 0.0f;
        Speed_Notch2_X1 = 0.0f;
        Speed_Notch2_X2 = 0.0f;
        Speed_Notch2_Y1 = 0.0f;
        Speed_Notch2_Y2 = 0.0f;
        Speed_Notch3_X1 = 0.0f;
        Speed_Notch3_X2 = 0.0f;
        Speed_Notch3_Y1 = 0.0f;
        Speed_Notch3_Y2 = 0.0f;
        Speed_Lsq_Valid = 0U;
        Pos_Out_Filter1 = 0.0f;
        Pos_Out_Filter2 = 0.0f;
        Pos_Out_Filter_Valid = 0U;
        Angle_Out_Notch_X1 = 0.0f;
        Angle_Out_Notch_X2 = 0.0f;
        Angle_Out_Notch_Y1 = 0.0f;
        Angle_Out_Notch_Y2 = 0.0f;
        Angle_Damp_Filtered = 0.0f;
        // v12b：掉线前的交付失配/破断锁存一并清掉，重新上线第一拍按正常控制走。
        Delivery_Mismatch_Ticks = 0U;
        Delivery_Fast_Ticks = 0U;
        Delivery_Failed = 0U;
        Breakaway_Level = 0.0f;
        Breakaway_Armed = 0U;
        Breakaway_Arm_Ticks = 0U;
        Breakaway_Inhibited = 0U;
        Breakaway_Inhibit_Ticks = 0U;
        Breakaway_Release_Ticks = 0U;
        Breakaway_Rearm_Ticks = 0U;
        Breakaway_State = 0U;
        Out = 0;
        Output();
        return;
    }

    // 编码器速度估计在 PID_Calculate() 之前算好：
    Gimbal_Breakaway_Encoder_Omega(Rx_Data.Now_Angle, Breakaway_Enc_Angle_Ref,
                                   Breakaway_Enc_Omega, Breakaway_Enc_Window_Count,
                                   Breakaway_Enc_Valid);
    // 慢估计的一阶低通。
    {
        const float fb_alpha = 0.001f / (GIMBAL_TEST_SPEED_FB_FILTER_TAU + 0.001f);
        Speed_Fb_Filtered += (Breakaway_Enc_Omega - Speed_Fb_Filtered) * fb_alpha;
    }
    // 3 拍原始差分：只给诊断缓冲做对照，不进控制环。
    Gimbal_Encoder_Omega_Window_Fast(Rx_Data.Now_Angle, Speed_Fb_Fast_Angle_Ref,
                                     Speed_Fb_Fast, Speed_Fb_Fast_Window_Count,
                                     Speed_Fb_Fast_Valid,
                                     (int32_t)GIMBAL_TEST_SPEED_FB_FAST_WINDOW_TICKS);
    // 最小二乘滑窗速度估计：振荡检测与诊断保留原始量。
    Gimbal_Encoder_Omega_LSQ(Rx_Data.Now_Angle, Speed_Lsq_Ring, Speed_Lsq_Head,
                             Speed_Lsq_Count, Speed_Lsq, Speed_Lsq_Valid,
                             (int32_t)GIMBAL_TEST_SPEED_LSQ_WINDOW_TICKS);
    // yaw 速度环控制反馈：LSQ 之后再加两级串联一阶低通，压掉转子侧弹性耦合
    // 42~90 Hz 的多个极限环（见 yaw_speed_fb_lpf_tau / yaw_speed_fb_lpf2_tau）。
    // 原始 Speed_Lsq 仍进振荡检测和 trace，便于继续定位机械问题。
    {
        const float lpf_tau1 = GIMBAL_TEST_YAW_SPEED_FB_LPF_TAU;
        const float lpf_alpha1 = (lpf_tau1 > 0.0f) ? (0.001f / (lpf_tau1 + 0.001f)) : 1.0f;
        Speed_Fb_Control += (Speed_Lsq - Speed_Fb_Control) * lpf_alpha1;
        const float lpf_tau2 = GIMBAL_TEST_YAW_SPEED_FB_LPF2_TAU;
        const float lpf_alpha2 = (lpf_tau2 > 0.0f) ? (0.001f / (lpf_tau2 + 0.001f)) : 1.0f;
        Speed_Fb_Control2 += (Speed_Fb_Control - Speed_Fb_Control2) * lpf_alpha2;
    }
    // v15：速度环实际反馈再过一级可调陷波器（yaw_speed_notch_hz/q；0 = 直通）。
    // 只压转子侧结构模态频点，低频（2~5 Hz）相位滞后只有几度。
    // v16：串联第二级陷波器（yaw_speed_notch2_hz/q），覆盖 v15 trace 实测的
    // 38.5~40.8 Hz 与 55~67 Hz 两个转子侧模态簇。
    {
        float fb_stage = Speed_Fb_Control2;
        if (Speed_Notch_Enable != 0U)
        {
            fb_stage = Gimbal_Notch_Step(
                fb_stage, Speed_Notch_B0, Speed_Notch_B1, Speed_Notch_B2,
                Speed_Notch_A1, Speed_Notch_A2,
                Speed_Notch_X1, Speed_Notch_X2, Speed_Notch_Y1, Speed_Notch_Y2);
        }
        if (Speed_Notch2_Enable != 0U)
        {
            fb_stage = Gimbal_Notch_Step(
                fb_stage, Speed_Notch2_B0, Speed_Notch2_B1, Speed_Notch2_B2,
                Speed_Notch2_A1, Speed_Notch2_A2,
                Speed_Notch2_X1, Speed_Notch2_X2, Speed_Notch2_Y1, Speed_Notch2_Y2);
        }
        // v20：第三级速度反馈陷波，覆盖 65 Hz 模态并补足 46~57 Hz 过渡带。
        if (Speed_Notch3_Enable != 0U)
        {
            fb_stage = Gimbal_Notch_Step(
                fb_stage, Speed_Notch3_B0, Speed_Notch3_B1, Speed_Notch3_B2,
                Speed_Notch3_A1, Speed_Notch3_A2,
                Speed_Notch3_X1, Speed_Notch3_X2, Speed_Notch3_Y1, Speed_Notch3_Y2);
        }
        Speed_Feedback_Control = fb_stage;
    }
    // 振荡检测：1 kHz 统计转子速度的完整半周期数与速度峰值。
    // 遥测是 150 ms 采样，对几十赫兹的振荡是严重混叠，
    // 串口波特率也撑不起提速 —— 所以在这里算成标量再上报。
    {
        static uint16_t s_half_cnt = 0U;
        static uint16_t s_win = 0U;
        static int8_t s_dir = 0;
        static float s_w_peak = 0.0f;
        static float s_ang_min = 0.0f;
        static float s_ang_max = 0.0f;

        // 振荡检测用 3 拍原始差分：LSQ16 对 88 Hz 已衰减到接近 0，
        // 用 LSQ 会漏报高频振荡，导致 yawOsc* 遥测和自动 trace 不触发。
        const float w = Speed_Fb_Fast;
        // 迟滞过零：必须越过【另一侧】门限才算一次完整半周期，
        // 速度在零附近抖动不会被反复计数。
        if ((s_dir >= 0) && (w < -GIMBAL_TEST_OSC_MIN_OMEGA))
        {
            s_dir = -1;
            ++s_half_cnt;
        }
        else if ((s_dir <= 0) && (w > GIMBAL_TEST_OSC_MIN_OMEGA))
        {
            s_dir = 1;
            ++s_half_cnt;
        }
        if (Math_Abs(w) > s_w_peak)
        {
            s_w_peak = Math_Abs(w);
        }

        if (s_win == 0U)
        {
            s_ang_min = Rx_Data.Now_Angle;
            s_ang_max = Rx_Data.Now_Angle;
        }
        else
        {
            if (Rx_Data.Now_Angle < s_ang_min) { s_ang_min = Rx_Data.Now_Angle; }
            if (Rx_Data.Now_Angle > s_ang_max) { s_ang_max = Rx_Data.Now_Angle; }
        }
        ++s_win;

        if (s_win >= (uint16_t)GIMBAL_TEST_OSC_WINDOW_TICKS)
        {
            const float span = s_ang_max - s_ang_min;
            // 位置基本没动、而速度反复换向 —— 那是振荡，不是正常运动。
            const bool detected =
                (span < GIMBAL_TEST_OSC_MAX_SPAN) &&
                (s_half_cnt >= (uint16_t)GIMBAL_TEST_OSC_MIN_ZERO_COUNT);
            if (detected)
            {
                const float freq = 0.5f * (float)s_half_cnt;
                Gimbal_Yaw_Osc_Frequency = freq;
                // 摆幅由速度峰值折算：角度摆幅 = 速度峰值 / 角频率。
                // 报的是纯振荡幅度，不含窗口内的漂移。
                Gimbal_Yaw_Osc_Amplitude = s_w_peak / (6.2831853f * freq);
            }
            else
            {
                Gimbal_Yaw_Osc_Frequency = 0.0f;
                Gimbal_Yaw_Osc_Amplitude = 0.0f;
            }
#if GIMBAL_TRACE_ENABLE
            // 台架辨识期间不驱动振荡 trace 状态机（PRBS 本来就会制造过零）。
            if (!Bench_ID_Busy() && !Bench_ID_Hold())
            {
                Gimbal_Trace_Report_Oscillation(detected);
            }
#endif
            s_half_cnt = 0U;
            s_win = 0U;
            s_w_peak = 0.0f;
        }
    }

#if GIMBAL_TRACE_ENABLE
    // 台架辨识：绕过 PID/破断/斜坡/保护，直接输出 PRBS 原始电流码值。
    // 放在速度估计之后：LSQ/破断/超速判据的估计量本拍仍然刷新，
    // 出场后恢复正常控制时状态是新鲜的。
    if (Bench_ID_Driven(BENCH_ID_AXIS_YAW))
    {
        const int16_t cmd = Bench_ID_Current_Counts(BENCH_ID_AXIS_YAW);
        Target_Current = (float)cmd / Current_To_Out;
        Feedforward_Current = 0.0f;
        Target_Omega = 0.0f;
        Feedforward_Omega = 0.0f;
        Speed_Target = 0.0f;
        Demand_Omega = 0.0f;
        Speed_Lsq = 0.0f;
        Speed_Fb_Control = 0.0f;
        Speed_Fb_Control2 = 0.0f;
        Speed_Feedback_Control = 0.0f;
        Speed_Notch_X1 = 0.0f;
        Speed_Notch_X2 = 0.0f;
        Speed_Notch_Y1 = 0.0f;
        Speed_Notch_Y2 = 0.0f;
        Speed_Notch2_X1 = 0.0f;
        Speed_Notch2_X2 = 0.0f;
        Speed_Notch2_Y1 = 0.0f;
        Speed_Notch2_Y2 = 0.0f;
        Speed_Notch3_X1 = 0.0f;
        Speed_Notch3_X2 = 0.0f;
        Speed_Notch3_Y1 = 0.0f;
        Speed_Notch3_Y2 = 0.0f;
        Angle_Out_Notch_X1 = 0.0f;
        Angle_Out_Notch_X2 = 0.0f;
        Angle_Out_Notch_Y1 = 0.0f;
        Angle_Out_Notch_Y2 = 0.0f;
        Angle_Damp_Filtered = 0.0f;
        Speed_Feedforward_Current = 0.0f;
        Breakaway_Level = 0.0f;
        Breakaway_Armed = 0U;
        Breakaway_Arm_Ticks = 0U;
        Breakaway_Inhibited = 0U;
        Breakaway_Inhibit_Ticks = 0U;
        Breakaway_Release_Ticks = 0U;
        Breakaway_Rearm_Ticks = 0U;
        Breakaway_State = 0U;
        Delivery_Mismatch_Ticks = 0U;
        Delivery_Fast_Ticks = 0U;
        Delivery_Failed = 0U;
        Gimbal_Fault = 0U;
        PID_Angle.Set_Integral_Error(0.0f);
        PID_Omega.Set_Integral_Error(0.0f);
        PID_Current.Set_Integral_Error(0.0f);
        ESO.Reset();
        Inertia_Valid = 0U;
        Inertia_Alpha_Filtered = 0.0f;
        Inertia_FF_Current = 0.0f;
        ESO_Last_Applied_Current = 0.0f;
        ESO_Last_Gravity_FF = 0.0f;
        // 不乘 GIMBAL_TEST_YAW_CURRENT_SIGN：用电机原始坐标（正码值 → 正角加速度），
        // 与编码器累加角同向，保证 identify.py 拟合出 kt/J > 0。
        Out = (float)cmd;
        Output();
        return;
    }
#endif

    // 积分状态的"冻结基准"。
    const float gimbal_integral_before = PID_Omega.Get_Integral_Error();

    PID_Calculate();

    if (Driver_Version == Motor_DJI_GM6020_Driver_Version_DEFAULT)
    {
        float tmp_value = Target_Voltage + Feedforward_Voltage;
        Math_Constrain(&tmp_value, -Voltage_Max, Voltage_Max);
        Out = tmp_value * Voltage_To_Out;
    }
    else if (Driver_Version == Motor_DJI_GM6020_Driver_Version_2023)
    {
        float tmp_value = Target_Current + Feedforward_Current;
        // 速度电流前馈已经移到 PID_Calculate 里做

        // 起动补偿：裸电机静摩擦破断电流实测在 (90,100] mA（见 gimbal_test_config.h）。
        if ((Delivery_Failed != 0U) || (GIMBAL_TEST_YAW_BREAKAWAY_ENABLE == 0))
        {
            Breakaway_Armed = 0U;
            Breakaway_Arm_Ticks = 0U;
            Breakaway_Inhibited = 0U;
            Breakaway_Inhibit_Ticks = 0U;
            Breakaway_Release_Ticks = 0U;
            Breakaway_Rearm_Ticks = 0U;
            Gimbal_Fault &= (uint8_t)(~GIMBAL_TEST_FAULT_BREAKAWAY_TIMEOUT);
            Breakaway_Level = 0.0f;
        }
        else
        {
            Breakaway_Level = Gimbal_Stiction_Breakaway(Demand_Omega, Target_Current,
                                                         tmp_value, Breakaway_Enc_Omega,
                                                         GIMBAL_TEST_YAW_BREAKAWAY_CURRENT,
                                                         Breakaway_Armed,
                                                         Breakaway_Arm_Ticks, Breakaway_Inhibited,
                                                         Breakaway_Inhibit_Ticks,
                                                         Breakaway_Release_Ticks,
                                                         Breakaway_Rearm_Ticks,
                                                         Gimbal_Fault);
        }
        // 破断状态机的状态位。
        Breakaway_State = (uint8_t)((Breakaway_Armed != 0U ? 0x01U : 0x00U) |
                                    (Breakaway_Inhibited != 0U ? 0x02U : 0x00U) |
                                    (Delivery_Failed != 0U ? 0x04U : 0x00U));
        if ((Breakaway_Level != 0.0f) && (Target_Current * Demand_Omega >= 0.0f))
        {
            tmp_value += Breakaway_Level;
        }
        // 速度环抗积分饱和(Yaw)。
        {
            static uint16_t stuck_ticks = 0U;
            const bool demand_present = (Math_Abs(Demand_Omega) > GIMBAL_TEST_STOP_BAND);
            const bool rotor_stalled = (Math_Abs(Breakaway_Enc_Omega) < GIMBAL_TEST_STUCK_OMEGA_LIMIT);
            // 新增电流门槛：只有"已经在硬顶"才算真堵转。
            // 只看速度环自己的电流：重力前馈是静态挂机电流，不算硬顶。
            const bool current_high =
                (Math_Abs(Target_Current) >= GIMBAL_TEST_STUCK_FREEZE_CURRENT);
            if (demand_present && rotor_stalled && current_high)
            {
                if (stuck_ticks < (uint16_t)GIMBAL_TEST_STUCK_TICKS)
                {
                    ++stuck_ticks;
                }
            }
            else
            {
                stuck_ticks = 0U;
            }
            if (stuck_ticks >= (uint16_t)GIMBAL_TEST_STUCK_TICKS)
            {
                PID_Omega.Set_Integral_Error(gimbal_integral_before);
            }
        }
        // 抗积分冻结：只在速度误差不反映有效信息时冻结。
        // 破断武装不冻结：破断恰恰是"要动却动不了"的时候，
        // 冻住积分就是冻住唯一能把电流攒到破断门槛以上的手段。
        if (Delivery_Failed != 0U)
        {
            PID_Omega.Set_Integral_Error(gimbal_integral_before);
        }
        // 超速保护：超过阈值后施加反向制动力矩。
        if (Motor_DJI_Control_Method == Motor_DJI_Control_Method_OMEGA ||
            Motor_DJI_Control_Method == Motor_DJI_Control_Method_ANGLE)
        {
            // 超速保护改成比例制动。
            const float overspeed = Math_Abs(Breakaway_Enc_Omega) - GIMBAL_TEST_OVERSPEED_LIMIT;
            static uint16_t overspeed_persist_ticks = 0U;
            if (overspeed > 0.0f)
            {
                if (overspeed_persist_ticks < 0xFFFFU)
                {
                    ++overspeed_persist_ticks;
                }
            }
            else
            {
                overspeed_persist_ticks = 0U;
            }
            if ((overspeed > 0.0f) &&
                (overspeed_persist_ticks >= (uint16_t)GIMBAL_TEST_OVERSPEED_PERSIST_TICKS))
            {
                // 反向制动力矩：正转超速给负电流，反转超速给正电流。
                Speed_Target = 0.0f;
                PID_Omega.Set_Integral_Error(0.0f);
                // 刹车电流改成加性：BASE + GAIN * 超速量。
                float brake_current = GIMBAL_TEST_OVERSPEED_BRAKE_BASE +
                                      GIMBAL_TEST_OVERSPEED_BRAKE_GAIN * overspeed;
                if (brake_current > GIMBAL_TEST_OVERSPEED_BRAKE_CURRENT)
                {
                    brake_current = GIMBAL_TEST_OVERSPEED_BRAKE_CURRENT;
                }
                // 叠加一个【与转速反向】的制动力矩。
                // 叠加一个与转速反向的制动力矩。
                // 只减不换：总电流仍是【叠加】出来的，方向由叠加结果决定。
                if (Breakaway_Enc_Omega > 0.0f)
                {
                    tmp_value -= brake_current;
                }
                else
                {
                    tmp_value += brake_current;
                }
            }
        }
        // 堵转卸力：电机在硬顶而转子不动，就把电流压下来。
        // 撞机械极限时位置环会把速度目标顶满、电流顶到权限，
        // 不卸力就是拿电机去磨机械极限。
        {
            // "转子动没动"要看一段距离：10 ms 差分上的编码器噪声就有 ±0.3 rad/s。
            if (relay_init == 0U)
            {
                relay_ang_ref = Rx_Data.Now_Angle;
                relay_init = 1U;
            }
            else
            {
                ++relay_period;
                if (relay_period >= 100U)
                {
                    relay_period = 0U;
                    relay_omega = (Rx_Data.Now_Angle - relay_ang_ref) / 0.1f;
                    relay_ang_ref = Rx_Data.Now_Angle;
                }
            }
            const bool demand_present = (Math_Abs(Demand_Omega) > GIMBAL_TEST_STOP_BAND);
            const bool rotor_stalled = (Math_Abs(relay_omega) < GIMBAL_TEST_STUCK_OMEGA_LIMIT);
            // 门槛挂在各轴速度环的权限上：堵死时电流命令会顶到速度环上限，
            // 门槛必须落在上限之内，否则卸力永远不会触发。
            const bool pushing_hard =
                (Math_Abs(Target_Current) >=
                 (GIMBAL_TEST_YAW_STALL_RELAY_TRIGGER_RATIO * GIMBAL_TEST_YAW_SPEED_PID_OUT_MAX));
            if (demand_present && rotor_stalled && pushing_hard)
            {
                if (relay_ticks < (uint16_t)GIMBAL_TEST_STALL_RELAY_TICKS)
                {
                    ++relay_ticks;
                }
            }
            else
            {
                relay_ticks = 0U;
            }
            if (relay_ticks >= (uint16_t)GIMBAL_TEST_STALL_RELAY_TICKS)
            {
                relay_latched = 1U;
            }
            // 需求撤了或者转子动了，就放开。
            if (!demand_present || !rotor_stalled)
            {
                relay_latched = 0U;
            }
            if (relay_latched != 0U)
            {
                if (tmp_value > GIMBAL_TEST_STALL_RELAY_CURRENT)
                {
                    tmp_value = GIMBAL_TEST_STALL_RELAY_CURRENT;
                }
                else if (tmp_value < -GIMBAL_TEST_STALL_RELAY_CURRENT)
                {
                    tmp_value = -GIMBAL_TEST_STALL_RELAY_CURRENT;
                }
                PID_Omega.Set_Integral_Error(gimbal_integral_before);
            }
        }
        Math_Constrain(&tmp_value, -Current_Max, Current_Max);
        static float limited_current = 0.0f;
        tmp_value = Gimbal_Test_Slew_Current(tmp_value, limited_current);
        Out = GIMBAL_TEST_YAW_CURRENT_SIGN * tmp_value * Current_To_Out;
        // ESO 下一拍用：本拍实际下发总电流 + 重力前馈（yaw 为 0）。
        ESO_Last_Applied_Current = GIMBAL_TEST_YAW_CURRENT_SIGN * tmp_value;
        ESO_Last_Gravity_FF = GIMBAL_TEST_YAW_CURRENT_SIGN * Feedforward_Current;
        // 交付失配判据。
        if ((Math_Abs(tmp_value) > GIMBAL_TEST_DELIVERY_CHECK_CURRENT) &&
            (Math_Abs(Rx_Data.Now_Current) <
             (Math_Abs(tmp_value) * GIMBAL_TEST_DELIVERY_CHECK_RATIO)))
        {
            ++Delivery_Mismatch_Ticks;
            if (Delivery_Mismatch_Ticks >= (uint16_t)GIMBAL_TEST_DELIVERY_CHECK_TICKS)
            {
                Gimbal_Fault |= GIMBAL_TEST_FAULT_DELIVERY_MISMATCH;
            }
            // 快速判据(20 ms): 电调当前没有在执行。
            ++Delivery_Fast_Ticks;
            if (Delivery_Fast_Ticks >= (uint16_t)GIMBAL_TEST_DELIVERY_FAST_TICKS)
            {
                Delivery_Failed = 1U;
                Gimbal_Fault |= GIMBAL_TEST_FAULT_DELIVERY_FAST;
                PID_Omega.Set_Integral_Error(0.0f);
            }
        }
        else
        {
            Delivery_Mismatch_Ticks = 0U;
            Delivery_Fast_Ticks = 0U;
            // 2026-12-28 无 IMU 过渡：快速交付失配改为锁存，只有电机掉线/禁用/重新使能
            // 路径才清 Delivery_Failed（防止输出归零后判据自我清除、反复打嗝）。
            if (Delivery_Failed == 0U)
            {
                Gimbal_Fault &= (uint8_t)(~GIMBAL_TEST_FAULT_DELIVERY_FAST);
            }
        }

        // 2026-12-28：交付失效锁存后强制该轴零输出（含重力/速度前馈），
        // 编码器/电调反馈丢失时不再继续顶电流，直到重新使能。
        if (Delivery_Failed != 0U)
        {
            PID_Omega.Set_Integral_Error(0.0f);
            limited_current = 0.0f;
            tmp_value = 0.0f;
            Out = 0.0f;
            ESO_Last_Applied_Current = 0.0f;
        }
    }

    Output();

    if (Power_Limit_Status == Motor_DJI_Power_Limit_Status_DISABLE)
    {
        Feedforward_Voltage = 0.0f;
        Feedforward_Current = 0.0f;
        Feedforward_Omega = 0.0f;
    }

#if GIMBAL_TRACE_ENABLE
    // 诊断缓冲：1 kHz 记一拍，检测到振荡后由主循环分片导出。
    // 第 5 路 omega_fb 记速度环实际反馈（LSQ + 两级低通），
    // 原始 LSQ 仍在 omega_lsq，便于对照低通前后的高频分量。
    Gimbal_Trace_Push((float)Rx_Data.Pre_Encoder, Speed_Fb_Fast, Breakaway_Enc_Omega,
                      Speed_Lsq, Speed_Fb_Control2, Target_Angle, Rx_Data.Now_Angle,
                      (Target_Angle - Rx_Data.Now_Angle), Speed_Target,
                      Target_Current, Rx_Data.Now_Current, Rx_Data.Now_Omega,
                      External_Speed_Feedback, Speed_Feedback_Used);
#endif
}

/**
 * @brief 计算PID
 */
void Class_Gimbal_Yaw_Motor_DJI_GM6020::PID_Calculate()
{
    // 编码器速度反馈。
    const float encoder_speed_feedback = Speed_Feedback_Control;
    // 云台头陀螺速度反馈混合（gimbal_imu_speed_feedback_mask）：
    //   enable=0/陀螺离线时立即退回编码器；enable=1 时按参数比例斜坡平滑接入。
    {
        const float target_blend =
            (External_Speed_Enable != 0U) ? External_Speed_Blend_Target : 0.0f;
        const float tgt = (target_blend < 0.0f) ? 0.0f
                        : ((target_blend > 1.0f) ? 1.0f : target_blend);
        if (External_Speed_Enable == 0U)
        {
            External_Speed_Blend = 0.0f;
        }
        else
        {
            const float step = GIMBAL_TEST_IMU_BLEND_RAMP_RATE * 0.001f;
            if (External_Speed_Blend < tgt)
            {
                External_Speed_Blend += step;
                if (External_Speed_Blend > tgt) { External_Speed_Blend = tgt; }
            }
            else if (External_Speed_Blend > tgt)
            {
                External_Speed_Blend -= step;
                if (External_Speed_Blend < tgt) { External_Speed_Blend = tgt; }
            }
        }
        if (External_Speed_Blend < 0.0f) { External_Speed_Blend = 0.0f; }
        if (External_Speed_Blend > 1.0f) { External_Speed_Blend = 1.0f; }
    }
    const float speed_feedback =
        (External_Speed_Blend > 0.0f)
            ? (encoder_speed_feedback +
               External_Speed_Blend *
                   (External_Speed_Feedback - encoder_speed_feedback))
            : encoder_speed_feedback;
    Speed_Feedback_Used = speed_feedback;

    // ESO 扰动补偿 + 惯量前馈（默认关闭；params.yaml 打开后生效）。
    float assist_eso_current = 0.0f;
    float assist_inertia_current = 0.0f;
    {
        const bool closed_loop =
            (Motor_DJI_Control_Method == Motor_DJI_Control_Method_ANGLE) ||
            (Motor_DJI_Control_Method == Motor_DJI_Control_Method_OMEGA);
        if ((ESO_Active != 0U) && closed_loop)
        {
            // 位置/速度都在编码器原始坐标（Rx_Data.Now_Angle / Speed_Fb_Control2），
            // 电流用上一拍实际下发值（已扣重力前馈）。
            ESO.Update(Rx_Data.Now_Angle, Speed_Fb_Control2,
                       ESO_Last_Applied_Current, ESO_Last_Gravity_FF, 0.001f);
            assist_eso_current = ESO.Get_Comp_Current_A();
            // 惯量前馈参考只取世界系指令角速度（摇杆斜坡/回车头斜坡），
            // 不含陀螺补偿：世界系保持时枪口世界系角加速度≈0，不应因
            // 底盘转动/补偿跳变注入 ±0.3 A 脉冲（会激出 2 Hz 欠阻尼振荡）。
            const float ref_omega = Inertia_Ref_Omega;
            assist_inertia_current = Gimbal_Inertia_FF_Step(
                ref_omega, Inertia_Ref_Omega_Prev, Inertia_Alpha_Filtered,
                Inertia_Valid, GIMBAL_TEST_YAW_INERTIA,
                GIMBAL_TEST_YAW_INERTIA_FF_GAIN, GIMBAL_TEST_YAW_INERTIA_FF_MAX,
                GIMBAL_TEST_INERTIA_FF_FILTER_TAU);
            Inertia_FF_Current = assist_inertia_current;
        }
        else
        {
            ESO.Reset();
            Inertia_Valid = 0U;
            Inertia_Alpha_Filtered = 0.0f;
            Inertia_FF_Current = 0.0f;
        }
    }

    // 陀螺仪离线，则使用电机原本的编码器数据进行反馈
    switch (Motor_DJI_Control_Method)
    {
    case (Motor_DJI_Control_Method_VOLTAGE):
    {
        if (Driver_Version == Motor_DJI_GM6020_Driver_Version_DEFAULT)
        {

        }
        else if (Driver_Version == Motor_DJI_GM6020_Driver_Version_2023)
        {
            Target_Voltage = 0.0f;
            Target_Current = 0.0f;
            // 电流/电压模式下没有速度目标，电流前馈必须为 0,
            Speed_Target = 0.0f;
        }

        break;
    }
    case (Motor_DJI_Control_Method_CURRENT):
    {
        if (Driver_Version == Motor_DJI_GM6020_Driver_Version_DEFAULT)
        {

            PID_Current.Set_Target(Target_Current + Feedforward_Current);
            PID_Current.Set_Now(Rx_Data.Now_Current);
            PID_Current.TIM_Calculate_PeriodElapsedCallback();

            Target_Voltage = PID_Current.Get_Out();
        }
        else if (Driver_Version == Motor_DJI_GM6020_Driver_Version_2023)
        {
            // 电流模式下没有速度目标，速度前馈必须为 0,
            Speed_Target = 0.0f;
        }

        break;
    }
    case (Motor_DJI_Control_Method_OMEGA):
    {
        // 速控模式不跑位置环阻尼，清掉低通状态避免切回位控时残留。
        Angle_Damp_Filtered = 0.0f;
        if (Driver_Version == Motor_DJI_GM6020_Driver_Version_DEFAULT)
        {
            PID_Omega.Set_Target(Target_Omega + Feedforward_Omega);
            PID_Omega.Set_Now(speed_feedback);
            PID_Omega.TIM_Calculate_PeriodElapsedCallback();

            Target_Current = PID_Omega.Get_Out();


            PID_Current.Set_Target(Target_Current + Feedforward_Current);
            PID_Current.Set_Now(Rx_Data.Now_Current);
            PID_Current.TIM_Calculate_PeriodElapsedCallback();

            Target_Voltage = PID_Current.Get_Out();
        }
        else if (Driver_Version == Motor_DJI_GM6020_Driver_Version_2023)
        {
            // 原始需求单独留一份：超速保护会清零 Speed_Target,
            Demand_Omega = Target_Omega + Feedforward_Omega;
            // 纯速度模式下，总速度目标就是 Target_Omega + 前馈。
            Speed_Target = Demand_Omega;
            // 停机带 + 停机时清积分（超速处理改到 TIM 回调里做反向制动）。
            Speed_Target = Gimbal_Torque_Source_Target(Speed_Target, speed_feedback,
                                                       PID_Omega);
            PID_Omega.Set_Target(Speed_Target);
            // 恢复有符号误差。取 min（实际，目标） 是"速度源"
            PID_Omega.Set_Now(speed_feedback);
            PID_Omega.TIM_Calculate_PeriodElapsedCallback();

            Target_Current = PID_Omega.Get_Out();
            // 电流前馈拖曳摩擦工作点前馈 + PI 残差（重新标定）。
            Speed_Feedforward_Current = Gimbal_Speed_Current_Feedforward(
                Speed_Target, GIMBAL_TEST_YAW_SPEED_FF_BASE,
                GIMBAL_TEST_YAW_SPEED_FF_SLOPE);
            Target_Current += Speed_Feedforward_Current;
            // 零目标反向制动（松杆滑行）。速度取速度环同一路估计：延迟最小，且没有量化台阶。
            Target_Current += Gimbal_Zero_Target_Brake_Current(
                Demand_Omega, speed_feedback,
                GIMBAL_TEST_YAW_ZERO_BRAKE_GAIN, GIMBAL_TEST_YAW_ZERO_BRAKE_CURRENT_MAX,
                GIMBAL_TEST_ZERO_BRAKE_MAX_OMEGA);
            // ESO 扰动补偿 + 惯量前馈（默认关闭；params.yaml 打开后生效）。
            Target_Current += GIMBAL_TEST_YAW_CURRENT_SIGN *
                              (assist_eso_current + assist_inertia_current);
        }

        break;
    }
    case (Motor_DJI_Control_Method_ANGLE):
    {
        if (Driver_Version == Motor_DJI_GM6020_Driver_Version_DEFAULT)
        {
            PID_Angle.Set_Target(Target_Angle);
            PID_Angle.Set_Now(Rx_Data.Now_Angle);
            PID_Angle.TIM_Calculate_PeriodElapsedCallback();

            Target_Omega = PID_Angle.Get_Out();

            PID_Omega.Set_Target(Target_Omega + Feedforward_Omega);
            PID_Omega.Set_Now(speed_feedback);
            PID_Omega.TIM_Calculate_PeriodElapsedCallback();

            Target_Current = PID_Omega.Get_Out();


            PID_Current.Set_Target(Target_Current + Feedforward_Current);
            PID_Current.Set_Now(Rx_Data.Now_Current);
            PID_Current.TIM_Calculate_PeriodElapsedCallback();

            Target_Voltage = PID_Current.Get_Out();
        }
        else if (Driver_Version == Motor_DJI_GM6020_Driver_Version_2023)
        {
            PID_Angle.Set_Target(Target_Angle);
            PID_Angle.Set_Now(Rx_Data.Now_Angle);
            // 静止小静差：泄放位置环积分，避免积分长期顶静摩擦造成持续电流/堵转脉动。
            {
                const float angle_err = Target_Angle - Rx_Data.Now_Angle;
                if ((Math_Abs(angle_err) < GIMBAL_TEST_ANGLE_I_REST_DEADBAND) &&
                    (Math_Abs(encoder_speed_feedback) < GIMBAL_TEST_ANGLE_I_REST_SPEED))
                {
                    float decay = 1.0f - GIMBAL_TEST_ANGLE_I_REST_DECAY * 0.001f;
                    if (decay < 0.0f) decay = 0.0f;
                    PID_Angle.Set_Integral_Error(PID_Angle.Get_Integral_Error() * decay);
                    // 2026-12-27 第2轮：静止时一并泄放速度环积分。
                    // 实机遥测：停稳后 yawSpeedCmd≈0、yawPosErr≈0.006 rad，但 yawCur 长期
                    // 保持 +0.2~0.35 A（速度环积分记忆顶静摩擦），一拨就弹/自激。
                    // 静止判据只覆盖“已到位且几乎不动”，运动/纠偏过程中不触发。
                    PID_Omega.Set_Integral_Error(PID_Omega.Get_Integral_Error() * decay);
                }
            }
            // 2027-01-02 位置积分反向泄放：取消积分分离后提高 Ki 会让外力持续顶偏时
            // 积分攒得很大，外力撤去/松手瞬间积分仍顶原方向造成回弹。误差方向与
            // 位置积分输出相反（说明已经在回纠偏）且反向误差超过噪声门限时，
            // 按固定速率回收位置积分输出（rad/s per s），防止松手过冲。
            {
                const float k_i_angle = PID_Angle.Get_K_I();
                const float angle_err_now = Target_Angle - Rx_Data.Now_Angle;
                const float i_out_angle = PID_Angle.Get_Integral_Error() * k_i_angle;
                if ((k_i_angle > 0.0f) && ((angle_err_now * i_out_angle) < 0.0f) &&
                    (Math_Abs(angle_err_now) >= GIMBAL_TEST_ANGLE_I_REVERSE_BLEED_MIN_ERR))
                {
                    const float max_step = GIMBAL_TEST_ANGLE_I_REVERSE_BLEED_RATE * 0.001f;
                    float i_out_next = i_out_angle +
                                       ((i_out_angle > 0.0f) ? -max_step : max_step);
                    if ((i_out_next * i_out_angle) <= 0.0f) { i_out_next = 0.0f; }
                    PID_Angle.Set_Integral_Error(i_out_next / k_i_angle);
                }
            }
            PID_Angle.TIM_Calculate_PeriodElapsedCallback();

            Target_Omega = PID_Angle.Get_Out();
            // 位置环纠偏速度两级低通：27 Hz 结构模态处位置环输出与速度前馈
            // （softsign 零附近斜率 0.9 A/(rad/s)）共同形成 5.2 A/rad 的控制器增益，
            // 与 i_cmd→θ = 0.193∠-132.5° rad/A 组成 1.0∠0° 的正反馈。
            // 这里只滤纠偏速度，操作员/陀螺补偿前馈 Feedforward_Omega 原样通过。
            {
                const float angle_out_tau = GIMBAL_TEST_YAW_ANGLE_OUT_LPF_TAU;
                if (Pos_Out_Filter_Valid == 0U)
                {
                    Pos_Out_Filter1 = Target_Omega;
                    Pos_Out_Filter2 = Target_Omega;
                    Pos_Out_Filter_Valid = 1U;
                    Angle_Out_Notch_X1 = Target_Omega;
                    Angle_Out_Notch_X2 = Target_Omega;
                    Angle_Out_Notch_Y1 = Target_Omega;
                    Angle_Out_Notch_Y2 = Target_Omega;
                }
                if (angle_out_tau > 0.0f)
                {
                    const float angle_out_alpha = 0.001f / (angle_out_tau + 0.001f);
                    Pos_Out_Filter1 += (Target_Omega - Pos_Out_Filter1) * angle_out_alpha;
                    Pos_Out_Filter2 += (Pos_Out_Filter1 - Pos_Out_Filter2) * angle_out_alpha;
                    Target_Omega = Pos_Out_Filter2;
                }
                // v17：位置环纠偏输出陷波，压住结构模态在位置→速度指令路径上的环路增益。
                if (Angle_Out_Notch_Enable != 0U)
                {
                    Target_Omega = Gimbal_Notch_Step(
                        Target_Omega, Angle_Out_Notch_B0, Angle_Out_Notch_B1, Angle_Out_Notch_B2,
                        Angle_Out_Notch_A1, Angle_Out_Notch_A2,
                        Angle_Out_Notch_X1, Angle_Out_Notch_X2,
                        Angle_Out_Notch_Y1, Angle_Out_Notch_Y2);
                }
            }
            // 位置环低速阻尼（v14 锁死）：对"速度反馈 - 前馈指令"的偏差做 PD 里的 D 项。
            // 手推/惯性冲击时速度偏离指令，立刻给出反向速度纠正；静止时偏差为 0
            // 不引入额外电流。低通 25 ms 把 30 Hz 以上分量的相位滞后排除在环外，
            // 不会像直接用速度反馈那样抬高速度环增益引发高频自激。
            {
                const float damp_raw =
                    -GIMBAL_TEST_YAW_ANGLE_DAMP *
                    (speed_feedback - Feedforward_Omega);
                const float damp_tau = GIMBAL_TEST_ANGLE_DAMP_TAU;
                const float damp_alpha =
                    (damp_tau > 0.0f) ? (0.001f / (damp_tau + 0.001f)) : 1.0f;
                Angle_Damp_Filtered += (damp_raw - Angle_Damp_Filtered) * damp_alpha;
                float damp = Angle_Damp_Filtered;
                Math_Constrain(&damp, -GIMBAL_TEST_YAW_ANGLE_DAMP_MAX,
                               GIMBAL_TEST_YAW_ANGLE_DAMP_MAX);
                Target_Omega += damp;
            }

            // 总速度目标 = 角度环纠偏 + 摇杆角速度前馈。
            float speed_target = Target_Omega + Feedforward_Omega;
            // 钳位改用总速度上限。
            Math_Constrain(&speed_target, -GIMBAL_TEST_MAX_OMEGA_TOTAL,
                           GIMBAL_TEST_MAX_OMEGA_TOTAL);
            // 原始需求单独留一份（见 OMEGA 分支的说明）。
            Demand_Omega = speed_target;
            // 位置环的纠偏量原样通过；速度环积分改成反号才清。
            // v13：不再用 stop_band 把 |Feedforward_Omega|<0.1 切零。原逻辑会同时
            // 把速度目标里的小前馈（缓慢推杆/轻微底盘补偿/归位尾段）整段丢掉，
            // 形成 0.1 rad/s 台阶和低速死区，是"不丝滑、一卡一卡"的直接来源之一。
            // 摩擦前馈的 softsign 在零速附近本身连续平滑，不需要额外截断。
            const float ff_speed_target = Feedforward_Omega;
            speed_target = Target_Omega + ff_speed_target;
            Math_Constrain(&speed_target, -GIMBAL_TEST_MAX_OMEGA_TOTAL,
                           GIMBAL_TEST_MAX_OMEGA_TOTAL);
            // 反向迟滞保护：不再一步归零。
            {
                const float k_i = PID_Omega.Get_K_I();
                const float i_out_now = PID_Omega.Get_Integral_Error() * k_i;
                if ((k_i > 0.0f) && ((speed_target * i_out_now) < 0.0f))
                {
                    // 判据用总速度目标（位置环纠偏 + 摇杆前馈）：
                    // 松杆回位/扰动恢复时前馈为 0，只有位置环纠偏给出反向速度目标，
                    // 若只看前馈则反向积分永不泄放，尾部拖 11~29 mrad、恢复 1 s 以上。
                    if (Math_Abs(speed_target) >= GIMBAL_TEST_SPEED_I_REVERSE_FREEZE)
                    {
                        const float max_step =
                            GIMBAL_TEST_SPEED_I_REVERSE_DECAY_RATE * 0.001f;
                        float i_out_next =
                            i_out_now + ((i_out_now > 0.0f) ? -max_step : max_step);
                        if ((i_out_next * i_out_now) <= 0.0f) { i_out_next = 0.0f; }
                        PID_Omega.Set_Integral_Error(i_out_next / k_i);
                    }
                }
            }
            Speed_Target = speed_target;
            PID_Omega.Set_Target(speed_target);
            // 恢复有符号误差。取 min（实际，目标） 会让误差恒
            PID_Omega.Set_Now(speed_feedback);
            PID_Omega.TIM_Calculate_PeriodElapsedCallback();

            Target_Current = PID_Omega.Get_Out();
            // 电流前馈拖曳摩擦工作点前馈 + PI 残差（重新标定）。
            // 2026-12-27 v9：ANGLE 分支摩擦前馈改用前馈指令 ff_speed_target，
            // 不再用含位置环输出的 speed_target —— 否则 softsign 零附近斜率
            // 0.9 A/(rad/s) 会把位置误差直接变成电流（位置环额外前向增益），
            // 把位置环穿越频率推到 2 Hz 且相位裕度转负，底盘扰动后 2 Hz 振荡。
            Speed_Feedforward_Current = Gimbal_Speed_Current_Feedforward(
                ff_speed_target, GIMBAL_TEST_YAW_SPEED_FF_BASE,
                GIMBAL_TEST_YAW_SPEED_FF_SLOPE);
            Target_Current += Speed_Feedforward_Current;
            // ESO 扰动补偿 + 惯量前馈（默认关闭；params.yaml 打开后生效）。
            Target_Current += GIMBAL_TEST_YAW_CURRENT_SIGN *
                              (assist_eso_current + assist_inertia_current);
            // 位控模式不加零目标反向制动：回位靠位置环，阻尼靠速度环比例项。
            // 再叠一条速度反馈阻尼会抬高速度环增益，延迟反馈环就会自持振荡。
        }

        break;
    }
    default:
    {
        if (Driver_Version == Motor_DJI_GM6020_Driver_Version_DEFAULT)
        {
            Target_Voltage = 0.0f;
        }
        else if (Driver_Version == Motor_DJI_GM6020_Driver_Version_2023)
        {
            Target_Current = 0.0f;
        }

        break;
    }
    }

}

/**
 * @brief TIM定时器中断定期检测电机是否存活
 */
void Class_Gimbal_Pitch_Motor_DJI_GM6020::TIM_100ms_Alive_PeriodElapsedCallback()
{
    // 判断该时间段内是否接收过电机数据
    if (Flag == Pre_Flag)
    {
        // 电机断开连接
        Motor_DJI_Status = Motor_DJI_Status_DISABLE;
        PID_Angle.Set_Integral_Error(0.0f);
        PID_Omega.Set_Integral_Error(0.0f);
        PID_Current.Set_Integral_Error(0.0f);
    }
    else
    {
        // 电机保持连接
        Motor_DJI_Status = Motor_DJI_Status_ENABLE;
    }
    Pre_Flag = Flag;
}

/**
 * @brief TIM定时器中断计算回调函数，计算周期取决于电机反馈周期
 */
void Class_Gimbal_Pitch_Motor_DJI_GM6020::TIM_Calculate_PeriodElapsedCallback()
{
    // 堵转卸力的状态：掉线时必须清掉，
    // 否则重新使能时还压着电流。
    static float    relay_ang_ref = 0.0f;
    static float    relay_omega = 0.0f;
    static uint16_t relay_period = 0U;
    static uint16_t relay_ticks = 0U;
    static uint8_t  relay_init = 0U;
    static uint8_t  relay_latched = 0U;
    // 交付失效锁存的自动重试计数（1 ms 一拍）。
    static uint16_t delivery_retry_ticks = 0U;

    // 电机掉线：不驱动、不累计故障，输出归零。
    // 掉线的那台由这一层自己停住 —— 云台层不为它连坐另一台。
    if (Motor_DJI_Status != Motor_DJI_Status_ENABLE)
    {
        Target_Current = 0.0f;
        Feedforward_Current = 0.0f;
        Target_Omega = 0.0f;
        Feedforward_Omega = 0.0f;
        Speed_Target = 0.0f;
        Demand_Omega = 0.0f;
        PID_Angle.Set_Integral_Error(0.0f);
        PID_Omega.Set_Integral_Error(0.0f);
        PID_Current.Set_Integral_Error(0.0f);
        Gimbal_Fault = 0U;
        // 堵转卸力的锁存也要清：重新使能时不能还压着电流。
        relay_ang_ref = Rx_Data.Now_Angle;
        relay_omega = 0.0f;
        relay_period = 0U;
        relay_ticks = 0U;
        relay_init = 0U;
        relay_latched = 0U;
        // 惯量前馈 + ESO：掉线时必须清状态，重新使能后从当前测量重新对齐。
        ESO.Reset();
        Inertia_Valid = 0U;
        Inertia_Alpha_Filtered = 0.0f;
        Inertia_FF_Current = 0.0f;
        ESO_Last_Applied_Current = 0.0f;
        ESO_Last_Gravity_FF = 0.0f;
        // v12b：掉线前的交付失配/破断锁存与陷波器状态一并清掉。
        Delivery_Mismatch_Ticks = 0U;
        Delivery_Fast_Ticks = 0U;
        Delivery_Failed = 0U;
        delivery_retry_ticks = 0U;
        Breakaway_Level = 0.0f;
        Breakaway_Armed = 0U;
        Breakaway_Arm_Ticks = 0U;
        Breakaway_Inhibited = 0U;
        Breakaway_Inhibit_Ticks = 0U;
        Breakaway_Release_Ticks = 0U;
        Breakaway_Rearm_Ticks = 0U;
        Breakaway_State = 0U;
        Speed_Notch_X1 = 0.0f;
        Speed_Notch_X2 = 0.0f;
        Speed_Notch_Y1 = 0.0f;
        Speed_Notch_Y2 = 0.0f;
        Speed_Notch2_X1 = 0.0f;
        Speed_Notch2_X2 = 0.0f;
        Speed_Notch2_Y1 = 0.0f;
        Speed_Notch2_Y2 = 0.0f;
        Speed_Notch3_X1 = 0.0f;
        Speed_Notch3_X2 = 0.0f;
        Speed_Notch3_Y1 = 0.0f;
        Speed_Notch3_Y2 = 0.0f;
        Angle_Out_Notch_X1 = 0.0f;
        Angle_Out_Notch_X2 = 0.0f;
        Angle_Out_Notch_Y1 = 0.0f;
        Angle_Out_Notch_Y2 = 0.0f;
        Angle_Out_Notch_Valid = 0U;
        Speed_Feedback_Notched = 0.0f;
        Out = 0;
        Output();
        return;
    }

    // 角度测量带限：两阶一阶低通。编码器读数里的高频成分不能直接进
    // 位置环和速度估计 —— 位置环比例增益 7、速度环比例增益 0.25 会把
    // 它放大成满幅电流，转子变成高频嗡嗡响，电流预算也被吃光。
    {
        const float fb_alpha = 0.001f / (GIMBAL_TEST_PITCH_ANGLE_FB_FILTER_TAU + 0.001f);
        if (Angle_Fb_Filtered_Valid == 0U)
        {
            // 编码器基准还没建立时原始角度没有意义，等第一帧再起带限。
            if (Rx_Data.Encoder_Ready != 0U)
            {
                Angle_Fb_Filtered      = Rx_Data.Now_Angle;
                Angle_Fb_Filtered_2nd  = Rx_Data.Now_Angle;
                Angle_Fb_Filtered_Valid = 1U;
            }
        }
        else
        {
            Angle_Fb_Filtered     += (Rx_Data.Now_Angle - Angle_Fb_Filtered) * fb_alpha;
            Angle_Fb_Filtered_2nd += (Angle_Fb_Filtered - Angle_Fb_Filtered_2nd) * fb_alpha;
        }
    }
    // 快速速度估计（理由同 Yaw）：也走带限角度，超速保护才不会被噪声误触发。
    Gimbal_Encoder_Omega_Window_Fast(Angle_Fb_Filtered_2nd, Speed_Fb_Fast_Angle_Ref,
                                     Speed_Fb_Fast, Speed_Fb_Fast_Window_Count,
                                     Speed_Fb_Fast_Valid,
                                     (int32_t)GIMBAL_TEST_SPEED_FB_FAST_WINDOW_TICKS);
    {
        const float fb_alpha = 0.001f / (GIMBAL_TEST_SPEED_FB_FAST_FILTER_TAU + 0.001f);
        Speed_Fb_Fast_Filtered += (Speed_Fb_Fast - Speed_Fb_Fast_Filtered) * fb_alpha;
    }
    // 破断/堵转判据的速度估计：吃带限角。
    // 原始角里的高频成分在 10 ms 差分上会变成假速度，
    // "转子到底动没动"就成了随机的。
    {
        const float brk_angle = (Angle_Fb_Filtered_Valid != 0U) ? Angle_Fb_Filtered_2nd
                                                                 : Rx_Data.Now_Angle;
        Gimbal_Breakaway_Encoder_Omega(brk_angle, Breakaway_Enc_Angle_Ref,
                                       Breakaway_Enc_Omega, Breakaway_Enc_Window_Count,
                                       Breakaway_Enc_Valid);
        // 慢估计的一阶低通（只给破断/堵转判据用）。
        const float fb_alpha = 0.001f / (GIMBAL_TEST_SPEED_FB_FILTER_TAU + 0.001f);
        Speed_Fb_Filtered += (Breakaway_Enc_Omega - Speed_Fb_Filtered) * fb_alpha;
    }
    // 最小二乘滑窗速度估计：速度环反馈用这一路（与 Yaw 同款）。
    Gimbal_Encoder_Omega_LSQ(Angle_Fb_Filtered_2nd, Speed_Lsq_Ring, Speed_Lsq_Head,
                             Speed_Lsq_Count, Speed_Lsq, Speed_Lsq_Valid,
                             (int32_t)GIMBAL_TEST_PITCH_SPEED_LSQ_WINDOW_TICKS);
    // v12b：控制环用的速度反馈过一个 20.5 Hz 陷波器，只压结构模态；
    // v15：串联第二级可调陷波（pitch_speed_notch2_hz/q），覆盖松轴后下移的 ~9.4 Hz 模态。
    // Speed_Lsq 原样保留给振荡检测 / ESO / 遥测。
    {
        float fb_stage = Speed_Lsq;
        if (Speed_Notch_Enable != 0U)
        {
            fb_stage = Gimbal_Notch_Step(
                fb_stage, Speed_Notch_B0, Speed_Notch_B1, Speed_Notch_B2,
                Speed_Notch_A1, Speed_Notch_A2,
                Speed_Notch_X1, Speed_Notch_X2, Speed_Notch_Y1, Speed_Notch_Y2);
        }
        if (Speed_Notch2_Enable != 0U)
        {
            fb_stage = Gimbal_Notch_Step(
                fb_stage, Speed_Notch2_B0, Speed_Notch2_B1, Speed_Notch2_B2,
                Speed_Notch2_A1, Speed_Notch2_A2,
                Speed_Notch2_X1, Speed_Notch2_X2, Speed_Notch2_Y1, Speed_Notch2_Y2);
        }
        // v20：第三级速度反馈陷波，压 42 Hz 结构模态。
        if (Speed_Notch3_Enable != 0U)
        {
            fb_stage = Gimbal_Notch_Step(
                fb_stage, Speed_Notch3_B0, Speed_Notch3_B1, Speed_Notch3_B2,
                Speed_Notch3_A1, Speed_Notch3_A2,
                Speed_Notch3_X1, Speed_Notch3_X2, Speed_Notch3_Y1, Speed_Notch3_Y2);
        }
        Speed_Feedback_Notched = fb_stage;
    }
    // 振荡检测：1 kHz 统计转子速度的完整半周期数与速度峰值。
    // 遥测 150 ms 采样对几十赫兹的振荡是严重混叠，所以在这里算成标量再上报。
    {
        static uint16_t s_half_cnt = 0U;
        static uint16_t s_win = 0U;
        static int8_t s_dir = 0;
        static float s_w_peak = 0.0f;
        static float s_ang_min = 0.0f;
        static float s_ang_max = 0.0f;

        const float w = Speed_Lsq;
        // 迟滞过零：必须越过另一侧门限才算一次完整半周期。
        if ((s_dir >= 0) && (w < -GIMBAL_TEST_OSC_MIN_OMEGA))
        {
            s_dir = -1;
            ++s_half_cnt;
        }
        else if ((s_dir <= 0) && (w > GIMBAL_TEST_OSC_MIN_OMEGA))
        {
            s_dir = 1;
            ++s_half_cnt;
        }
        if (Math_Abs(w) > s_w_peak)
        {
            s_w_peak = Math_Abs(w);
        }
        if (s_win == 0U)
        {
            s_ang_min = Rx_Data.Now_Angle;
            s_ang_max = Rx_Data.Now_Angle;
        }
        else
        {
            if (Rx_Data.Now_Angle < s_ang_min) { s_ang_min = Rx_Data.Now_Angle; }
            if (Rx_Data.Now_Angle > s_ang_max) { s_ang_max = Rx_Data.Now_Angle; }
        }
        ++s_win;

        if (s_win >= (uint16_t)GIMBAL_TEST_OSC_WINDOW_TICKS)
        {
            const float span = s_ang_max - s_ang_min;
            // 位置基本没动、而速度反复换向 —— 那是振荡，不是正常运动。
            const bool detected =
                (span < GIMBAL_TEST_PITCH_OSC_MAX_SPAN) &&
                (s_half_cnt >= (uint16_t)GIMBAL_TEST_OSC_MIN_ZERO_COUNT);
            if (detected)
            {
                const float freq = 0.5f * (float)s_half_cnt;
                Gimbal_Pitch_Osc_Frequency = freq;
                // 摆幅由速度峰值折算：角度摆幅 = 速度峰值 / 角频率。
                Gimbal_Pitch_Osc_Amplitude = s_w_peak / (6.2831853f * freq);
            }
            else
            {
                Gimbal_Pitch_Osc_Frequency = 0.0f;
                Gimbal_Pitch_Osc_Amplitude = 0.0f;
            }
            s_half_cnt = 0U;
            s_win = 0U;
            s_w_peak = 0.0f;
        }
    }
#if GIMBAL_TRACE_ENABLE
    // 台架辨识：绕过 PID/破断/斜坡/保护，直接输出 PRBS 原始电流码值（与 Yaw 相同）。
    if (Bench_ID_Driven(BENCH_ID_AXIS_PITCH))
    {
        const int16_t cmd = Bench_ID_Current_Counts(BENCH_ID_AXIS_PITCH);
        // 带载档叠加固件重力前馈：Output() 已按当前俯仰角算好（软件坐标）。
        // 正常路径是 Out = SIGN * (Target + Feedforward) * Current_To_Out，
        // 这里 PRBS 用原始码值，重力前馈按同一符号折算成 raw 码值后相加。
        // ch0 仍只记 PRBS 原始码值（identify 拟合不含重力项）。
        float gravity_ff = 0.0f;
#if BENCH_ID_PITCH_GRAVITY_FF_ENABLE
        gravity_ff = Feedforward_Current;
#endif
        Target_Current = (float)cmd / Current_To_Out;
        Feedforward_Current = 0.0f;
        Target_Omega = 0.0f;
        Feedforward_Omega = 0.0f;
        Speed_Target = 0.0f;
        Demand_Omega = 0.0f;
        Speed_Feedforward_Current = 0.0f;
        Breakaway_Level = 0.0f;
        Breakaway_Armed = 0U;
        Breakaway_Arm_Ticks = 0U;
        Breakaway_Inhibited = 0U;
        Breakaway_Inhibit_Ticks = 0U;
        Breakaway_Release_Ticks = 0U;
        Breakaway_Rearm_Ticks = 0U;
        Breakaway_State = 0U;
        Delivery_Mismatch_Ticks = 0U;
        Delivery_Fast_Ticks = 0U;
        Delivery_Failed = 0U;
        Gimbal_Fault = 0U;
        Stuck_Flag = 0U;
        Feedforward_Omega_Last = 0.0f;
        PID_Angle.Set_Integral_Error(0.0f);
        PID_Omega.Set_Integral_Error(0.0f);
        PID_Current.Set_Integral_Error(0.0f);
        ESO.Reset();
        Inertia_Valid = 0U;
        Inertia_Alpha_Filtered = 0.0f;
        Inertia_FF_Current = 0.0f;
        ESO_Last_Applied_Current = 0.0f;
        ESO_Last_Gravity_FF = 0.0f;
        Speed_Notch_X1 = 0.0f;
        Speed_Notch_X2 = 0.0f;
        Speed_Notch_Y1 = 0.0f;
        Speed_Notch_Y2 = 0.0f;
        Speed_Notch2_X1 = 0.0f;
        Speed_Notch2_X2 = 0.0f;
        Speed_Notch2_Y1 = 0.0f;
        Speed_Notch2_Y2 = 0.0f;
        Speed_Notch3_X1 = 0.0f;
        Speed_Notch3_X2 = 0.0f;
        Speed_Notch3_Y1 = 0.0f;
        Speed_Notch3_Y2 = 0.0f;
        Angle_Out_Notch_X1 = 0.0f;
        Angle_Out_Notch_X2 = 0.0f;
        Angle_Out_Notch_Y1 = 0.0f;
        Angle_Out_Notch_Y2 = 0.0f;
        Angle_Out_Notch_Valid = 0U;
        Speed_Feedback_Notched = 0.0f;
        // 不乘 GIMBAL_TEST_PITCH_CURRENT_SIGN：原始电机坐标，保证 kt/J > 0。
        Out = (float)cmd +
              GIMBAL_TEST_PITCH_CURRENT_SIGN * gravity_ff * Current_To_Out;
        Output();
        return;
    }
#endif

    // 积分状态的"冻结基准"。
    const float gimbal_integral_before = PID_Omega.Get_Integral_Error();

    PID_Calculate();

    if (Driver_Version == Motor_DJI_GM6020_Driver_Version_DEFAULT)
    {
        float tmp_value = Target_Voltage + Feedforward_Voltage;
        Math_Constrain(&tmp_value, -Voltage_Max, Voltage_Max);
        Out = tmp_value * Voltage_To_Out;
    }
    else if (Driver_Version == Motor_DJI_GM6020_Driver_Version_2023)
    {
        float tmp_value = Target_Current + Feedforward_Current;
        // 速度电流前馈已经移到 PID_Calculate 里做（理由同 Yaw）:

        // 起动补偿：裸电机静摩擦破断电流实测在 (90,100] mA（理由同 Yaw）。
        if ((Delivery_Failed != 0U) || (GIMBAL_TEST_PITCH_BREAKAWAY_ENABLE == 0))
        {
            Breakaway_Armed = 0U;
            Breakaway_Arm_Ticks = 0U;
            Breakaway_Inhibited = 0U;
            Breakaway_Inhibit_Ticks = 0U;
            Breakaway_Release_Ticks = 0U;
            Breakaway_Rearm_Ticks = 0U;
            Gimbal_Fault &= (uint8_t)(~GIMBAL_TEST_FAULT_BREAKAWAY_TIMEOUT);
            Breakaway_Level = 0.0f;
        }
        else
        {
            Breakaway_Level = Gimbal_Stiction_Breakaway(Demand_Omega, Target_Current,
                                                         tmp_value, Breakaway_Enc_Omega,
                                                         GIMBAL_TEST_PITCH_BREAKAWAY_CURRENT,
                                                         Breakaway_Armed,
                                                         Breakaway_Arm_Ticks, Breakaway_Inhibited,
                                                         Breakaway_Inhibit_Ticks,
                                                         Breakaway_Release_Ticks,
                                                         Breakaway_Rearm_Ticks,
                                                         Gimbal_Fault);
        }
        // 破断状态机的状态位。
        Breakaway_State = (uint8_t)((Breakaway_Armed != 0U ? 0x01U : 0x00U) |
                                    (Breakaway_Inhibited != 0U ? 0x02U : 0x00U) |
                                    (Delivery_Failed != 0U ? 0x04U : 0x00U));
        if ((Breakaway_Level != 0.0f) && (Target_Current * Demand_Omega >= 0.0f))
        {
            tmp_value += Breakaway_Level;
        }
        // 速度环抗积分饱和（Pitch, 同 Yaw）。
        {
            static uint16_t stuck_ticks = 0U;
            const bool demand_present = (Math_Abs(Demand_Omega) > GIMBAL_TEST_STOP_BAND);
            const bool rotor_stalled = (Math_Abs(Breakaway_Enc_Omega) < GIMBAL_TEST_STUCK_OMEGA_LIMIT);
            // 新增电流门槛：只有"已经在硬顶"才算真堵转。
            // 只看速度环自己的电流：重力前馈是静态挂机电流，不算硬顶。
            const bool current_high =
                (Math_Abs(Target_Current) >= GIMBAL_TEST_STUCK_FREEZE_CURRENT);
            if (demand_present && rotor_stalled && current_high)
            {
                if (stuck_ticks < (uint16_t)GIMBAL_TEST_STUCK_TICKS)
                {
                    ++stuck_ticks;
                }
            }
            else
            {
                stuck_ticks = 0U;
            }
            // 真堵转标志对外可见（遥测第 44 路 bit0）。
            Stuck_Flag = (stuck_ticks >= (uint16_t)GIMBAL_TEST_STUCK_TICKS) ? 1U : 0U;
            if (stuck_ticks >= (uint16_t)GIMBAL_TEST_STUCK_TICKS)
            {
                PID_Omega.Set_Integral_Error(gimbal_integral_before);
            }
        }
        // 抗积分冻结：只在速度误差不反映有效信息时冻结。
        // 破断武装不冻结：破断恰恰是"要动却动不了"的时候，
        // 冻住积分就是冻住唯一能把电流攒到破断门槛以上的手段。
        if (Delivery_Failed != 0U)
        {
            PID_Omega.Set_Integral_Error(gimbal_integral_before);
        }
        // 超速保护 （同 Yaw）: 施加反向制动力矩。
        if (Motor_DJI_Control_Method == Motor_DJI_Control_Method_OMEGA ||
            Motor_DJI_Control_Method == Motor_DJI_Control_Method_ANGLE)
        {
            // 同 Yaw, 超速保护改成比例制动。
            const float overspeed = Math_Abs(Speed_Fb_Fast_Filtered) - GIMBAL_TEST_OVERSPEED_LIMIT;
            static uint16_t overspeed_persist_ticks = 0U;
            if (overspeed > 0.0f)
            {
                if (overspeed_persist_ticks < 0xFFFFU)
                {
                    ++overspeed_persist_ticks;
                }
            }
            else
            {
                overspeed_persist_ticks = 0U;
            }
            if ((overspeed > 0.0f) &&
                (overspeed_persist_ticks >= (uint16_t)GIMBAL_TEST_OVERSPEED_PERSIST_TICKS))
            {
                Speed_Target = 0.0f;
                PID_Omega.Set_Integral_Error(0.0f);
                // 刹车电流改成加性：BASE + GAIN * 超速量。
                float brake_current = GIMBAL_TEST_OVERSPEED_BRAKE_BASE +
                                      GIMBAL_TEST_OVERSPEED_BRAKE_GAIN * overspeed;
                if (brake_current > GIMBAL_TEST_OVERSPEED_BRAKE_CURRENT)
                {
                    brake_current = GIMBAL_TEST_OVERSPEED_BRAKE_CURRENT;
                }
                // 叠加一个【与转速反向】的制动力矩。
                // 叠加一个与转速反向的制动力矩。
                // 只减不换：总电流仍是【叠加】出来的，方向由叠加结果决定。
                if (Speed_Fb_Fast_Filtered > 0.0f)
                {
                    tmp_value -= brake_current;
                }
                else
                {
                    tmp_value += brake_current;
                }
            }
        }
        // 堵转卸力：电机在硬顶而转子不动，就把电流压下来。
        // 撞机械极限时位置环会把速度目标顶满、电流顶到权限，
        // 不卸力就是拿电机去磨机械极限。
        {
            // "转子动没动"要看一段距离：10 ms 差分上的编码器噪声就有 ±0.3 rad/s。
            if (relay_init == 0U)
            {
                relay_ang_ref = Angle_Fb_Filtered_2nd;
                relay_init = 1U;
            }
            else
            {
                ++relay_period;
                if (relay_period >= 100U)
                {
                    relay_period = 0U;
                    relay_omega = (Angle_Fb_Filtered_2nd - relay_ang_ref) / 0.1f;
                    relay_ang_ref = Angle_Fb_Filtered_2nd;
                }
            }
            const bool demand_present = (Math_Abs(Demand_Omega) > GIMBAL_TEST_STOP_BAND);
            const bool rotor_stalled = (Math_Abs(relay_omega) < GIMBAL_TEST_STUCK_OMEGA_LIMIT);
            // 门槛挂在各轴速度环的权限上：堵死时电流命令会顶到速度环上限，
            // 门槛必须落在上限之内，否则卸力永远不会触发。
            // 只看速度环自己的电流，不含重力前馈：重力前馈静止挂机时也在。
            const bool pushing_hard =
                (Math_Abs(Target_Current) >=
                 (GIMBAL_TEST_STALL_RELAY_TRIGGER_RATIO * GIMBAL_TEST_PITCH_SPEED_PID_OUT_MAX));
            if (demand_present && rotor_stalled && pushing_hard)
            {
                if (relay_ticks < (uint16_t)GIMBAL_TEST_STALL_RELAY_TICKS)
                {
                    ++relay_ticks;
                }
            }
            else
            {
                relay_ticks = 0U;
            }
            if (relay_ticks >= (uint16_t)GIMBAL_TEST_STALL_RELAY_TICKS)
            {
                relay_latched = 1U;
            }
            // 需求撤了或者转子动了，就放开。
            if (!demand_present || !rotor_stalled)
            {
                relay_latched = 0U;
            }
            if (relay_latched != 0U)
            {
                // 2027-01-02 新机械：pitch 卸力上限必须保留重力前馈。
                // tmp_value 含重力前馈（新机械约 -0.46~-0.62 A），若仍按
                // stall_relay_current(0.2 A) 对称钳位，锁存后顶不住重力，云台头会下坠。
                // 改为 |重力前馈| + stall_relay_current：净推力仍只留 0.2 A，
                // 但重力方向余量永远覆盖当前角度的重力保持电流。
                const float pitch_relay_limit =
                    Math_Abs(Feedforward_Current) + GIMBAL_TEST_STALL_RELAY_CURRENT;
                if (tmp_value > pitch_relay_limit)
                {
                    tmp_value = pitch_relay_limit;
                }
                else if (tmp_value < -pitch_relay_limit)
                {
                    tmp_value = -pitch_relay_limit;
                }
                PID_Omega.Set_Integral_Error(gimbal_integral_before);
            }
        }
        Math_Constrain(&tmp_value, -Current_Max, Current_Max);
        // 俯仰速度环的总电流权限, A：比电流权限更紧，先到这里就削平。
        if (Motor_DJI_Control_Method == Motor_DJI_Control_Method_OMEGA ||
            Motor_DJI_Control_Method == Motor_DJI_Control_Method_ANGLE)
        {
            Math_Constrain(&tmp_value, -GIMBAL_TEST_PITCH_SPEED_CORRECTION_MAX,
                           GIMBAL_TEST_PITCH_SPEED_CORRECTION_MAX);
        }
        static float limited_current = 0.0f;
        tmp_value = Gimbal_Test_Slew_Current(tmp_value, limited_current);
        Out = GIMBAL_TEST_PITCH_CURRENT_SIGN * tmp_value * Current_To_Out;
        // ESO 下一拍用：本拍实际下发总电流 + 重力前馈。
        ESO_Last_Applied_Current = GIMBAL_TEST_PITCH_CURRENT_SIGN * tmp_value;
        ESO_Last_Gravity_FF = GIMBAL_TEST_PITCH_CURRENT_SIGN * Feedforward_Current;
        // 交付失配判据，与 Yaw 相同。
        if ((Math_Abs(tmp_value) > GIMBAL_TEST_DELIVERY_CHECK_CURRENT) &&
            (Math_Abs(Rx_Data.Now_Current) <
             (Math_Abs(tmp_value) * GIMBAL_TEST_DELIVERY_CHECK_RATIO)))
        {
            ++Delivery_Mismatch_Ticks;
            if (Delivery_Mismatch_Ticks >= (uint16_t)GIMBAL_TEST_DELIVERY_CHECK_TICKS)
            {
                Gimbal_Fault |= GIMBAL_TEST_FAULT_DELIVERY_MISMATCH;
            }
            // 快速判据(20 ms): 电调当前没有在执行。
            ++Delivery_Fast_Ticks;
            if (Delivery_Fast_Ticks >= (uint16_t)GIMBAL_TEST_DELIVERY_FAST_TICKS)
            {
                Delivery_Failed = 1U;
                delivery_retry_ticks = 0U;
                Gimbal_Fault |= GIMBAL_TEST_FAULT_DELIVERY_FAST;
                PID_Omega.Set_Integral_Error(0.0f);
            }
        }
        else
        {
            Delivery_Mismatch_Ticks = 0U;
            Delivery_Fast_Ticks = 0U;
            // 2026-12-28 无 IMU 过渡：快速交付失配改为锁存，只有电机掉线/禁用/重新使能
            // 路径才清 Delivery_Failed（防止输出归零后判据自我清除、反复打嗝）。
            // 2027-01-02：恢复阶段增加冷却后自动重试，避免 CAN1 瞬时丢帧造成永久锁死。
            if (Delivery_Failed == 0U)
            {
                delivery_retry_ticks = 0U;
                Gimbal_Fault &= (uint8_t)(~GIMBAL_TEST_FAULT_DELIVERY_FAST);
            }
        }

        // 2026-12-28：交付失效锁存后强制该轴零输出（含重力/速度前馈）；
        // pitch 断轴/掉线时立即卸力，直到重新使能。
        if (Delivery_Failed != 0U)
        {
            PID_Omega.Set_Integral_Error(0.0f);
            limited_current = 0.0f;
            tmp_value = 0.0f;
            Out = 0.0f;
            ESO_Last_Applied_Current = 0.0f;
            // 2027-01-02：锁存期间保持零输出，冷却到期后放行一次重试。
            // 若只是 CAN1 瞬时丢帧，总线恢复后即可重新建立电流；若电调真不执行，会再次锁回。
            if (delivery_retry_ticks < 0xFFFFU)
            {
                ++delivery_retry_ticks;
            }
            if (delivery_retry_ticks >= (uint16_t)GIMBAL_TEST_PITCH_DELIVERY_RETRY_TICKS)
            {
                delivery_retry_ticks = 0U;
                Delivery_Failed = 0U;
                Delivery_Fast_Ticks = 0U;
                Delivery_Mismatch_Ticks = 0U;
                Gimbal_Fault &= (uint8_t)(~GIMBAL_TEST_FAULT_DELIVERY_FAST);
                Gimbal_Fault &= (uint8_t)(~GIMBAL_TEST_FAULT_DELIVERY_MISMATCH);
            }
        }
    }

    Output();

    // 先留一份副本再清零：
    Feedforward_Omega_Last = Feedforward_Omega;

    if (Power_Limit_Status == Motor_DJI_Power_Limit_Status_DISABLE)
    {
        Feedforward_Voltage = 0.0f;
        Feedforward_Current = 0.0f;
        Feedforward_Omega = 0.0f;
    }

#if GIMBAL_TRACE_ENABLE
    // 2027-01-01：pitch 轴 1 kHz 诊断通道，与 yaw 同拍写在同一行。
    // i_cmd 含重力/摩擦前馈（Target_Current + Feedforward_Current），供辨识直接用。
    Gimbal_Trace_Push_Pitch(Target_Angle, Rx_Data.Now_Angle, Speed_Feedback_Notched,
                            Speed_Target, Target_Current + Feedforward_Current,
                            Rx_Data.Now_Current,
                            External_Speed_Feedback, Speed_Feedback_Used);
#endif
}

/**
 * @brief 计算PID
 */
void Class_Gimbal_Pitch_Motor_DJI_GM6020::PID_Calculate()
{
    // 速度环反馈用最小二乘滑窗估计：与 yaw 同款，量化噪声小一个量级。
    // v12b：控制环改用过了 20.5 Hz 陷波器的版本（Speed_Lsq 原始值仍给 ESO/诊断）。
    // 编码器速度反馈。
    const float encoder_speed_feedback = Speed_Feedback_Notched;
    // 云台头陀螺速度反馈混合（gimbal_imu_speed_feedback_mask）：
    //   enable=0/陀螺离线时立即退回编码器；enable=1 时按参数比例斜坡平滑接入。
    {
        const float target_blend =
            (External_Speed_Enable != 0U) ? External_Speed_Blend_Target : 0.0f;
        const float tgt = (target_blend < 0.0f) ? 0.0f
                        : ((target_blend > 1.0f) ? 1.0f : target_blend);
        if (External_Speed_Enable == 0U)
        {
            External_Speed_Blend = 0.0f;
        }
        else
        {
            const float step = GIMBAL_TEST_IMU_BLEND_RAMP_RATE * 0.001f;
            if (External_Speed_Blend < tgt)
            {
                External_Speed_Blend += step;
                if (External_Speed_Blend > tgt) { External_Speed_Blend = tgt; }
            }
            else if (External_Speed_Blend > tgt)
            {
                External_Speed_Blend -= step;
                if (External_Speed_Blend < tgt) { External_Speed_Blend = tgt; }
            }
        }
        if (External_Speed_Blend < 0.0f) { External_Speed_Blend = 0.0f; }
        if (External_Speed_Blend > 1.0f) { External_Speed_Blend = 1.0f; }
    }
    const float speed_feedback =
        (External_Speed_Blend > 0.0f)
            ? (encoder_speed_feedback +
               External_Speed_Blend *
                   (External_Speed_Feedback - encoder_speed_feedback))
            : encoder_speed_feedback;
    Speed_Feedback_Used = speed_feedback;

    // ESO 扰动补偿 + 惯量前馈（默认关闭；params.yaml 打开后生效）。
    float assist_eso_current = 0.0f;
    float assist_inertia_current = 0.0f;
    {
        const bool closed_loop =
            (Motor_DJI_Control_Method == Motor_DJI_Control_Method_ANGLE) ||
            (Motor_DJI_Control_Method == Motor_DJI_Control_Method_OMEGA);
        if ((ESO_Active != 0U) && closed_loop)
        {
            // 位置/速度都在电机原始坐标（Rx_Data.Now_Angle / Speed_Lsq），
            // 电流用上一拍实际下发值（已扣重力前馈）。
            ESO.Update(Rx_Data.Now_Angle, Speed_Lsq,
                       ESO_Last_Applied_Current, ESO_Last_Gravity_FF, 0.001f);
            assist_eso_current = ESO.Get_Comp_Current_A();
            // 2026-12-27 v11：ANGLE 模式的惯量参考改用云台层单独传入的
            // 摇杆/回正指令角速度，不能用 Feedforward_Omega —— 后者还叠加了
            // 限位回拉项（与位置误差成正比），在 30° 墙附近随 20 Hz 振荡来回
            // 变号，被差分后变成 ±0.2 A 饱和方波，持续给极限环注能。
            const float ref_omega =
                (Motor_DJI_Control_Method == Motor_DJI_Control_Method_OMEGA)
                    ? Target_Omega
                    : Inertia_Ref_Omega;
            assist_inertia_current = Gimbal_Inertia_FF_Step(
                ref_omega, Inertia_Ref_Omega_Prev, Inertia_Alpha_Filtered,
                Inertia_Valid, GIMBAL_TEST_PITCH_INERTIA,
                GIMBAL_TEST_PITCH_INERTIA_FF_GAIN, GIMBAL_TEST_PITCH_INERTIA_FF_MAX,
                GIMBAL_TEST_INERTIA_FF_FILTER_TAU);
            Inertia_FF_Current = assist_inertia_current;
        }
        else
        {
            ESO.Reset();
            Inertia_Valid = 0U;
            Inertia_Alpha_Filtered = 0.0f;
            Inertia_FF_Current = 0.0f;
        }
    }
    // 位置环阻尼源：速度反馈。误差差分带基线再加低通后相位滞后太大，
    // 在振荡频段阻尼会变成负阻尼。

    // 陀螺仪离线，则使用电机原本的编码器数据进行反馈
    switch (Motor_DJI_Control_Method)
    {
    case (Motor_DJI_Control_Method_VOLTAGE):
    {
        if (Driver_Version == Motor_DJI_GM6020_Driver_Version_DEFAULT)
        {

        }
        else if (Driver_Version == Motor_DJI_GM6020_Driver_Version_2023)
        {
            Target_Voltage = 0.0f;
            Target_Current = 0.0f;
            // 电流/电压模式下没有速度目标，电流前馈必须为 0,
            Speed_Target = 0.0f;
        }

        break;
    }
    case (Motor_DJI_Control_Method_CURRENT):
    {
        if (Driver_Version == Motor_DJI_GM6020_Driver_Version_DEFAULT)
        {
            PID_Current.Set_Target(Target_Current + Feedforward_Current);
            PID_Current.Set_Now(Rx_Data.Now_Current);
            PID_Current.TIM_Calculate_PeriodElapsedCallback();

            Out = PID_Current.Get_Out();
        }
        else if (Driver_Version == Motor_DJI_GM6020_Driver_Version_2023)
        {
            // 电流模式下没有速度目标，速度前馈必须为 0,
            Speed_Target = 0.0f;
        }

        break;
    }
    case (Motor_DJI_Control_Method_OMEGA):
    {
        if (Driver_Version == Motor_DJI_GM6020_Driver_Version_DEFAULT)
        {
            PID_Omega.Set_Target(Target_Omega + Feedforward_Omega);
            PID_Omega.Set_Now(speed_feedback);
            PID_Omega.TIM_Calculate_PeriodElapsedCallback();

            Target_Current = PID_Omega.Get_Out();

            PID_Current.Set_Target(Target_Current + Feedforward_Current);
            PID_Current.Set_Now(Rx_Data.Now_Current);
            PID_Current.TIM_Calculate_PeriodElapsedCallback();

            Target_Voltage = PID_Current.Get_Out();
        }
        else if (Driver_Version == Motor_DJI_GM6020_Driver_Version_2023)
        {
            // 原始需求单独留一份：超速保护会清零 Speed_Target,
            Demand_Omega = Target_Omega + Feedforward_Omega;
            // 纯速度模式下，总速度目标就是 Target_Omega + 前馈。
            Speed_Target = Demand_Omega;
            // 停机带 + 停机时清积分（超速处理改到 TIM 回调里做反向制动）。
            Speed_Target = Gimbal_Torque_Source_Target(Speed_Target, speed_feedback,
                                                       PID_Omega);
            PID_Omega.Set_Target(Speed_Target);
            // 恢复有符号误差。取 min（实际，目标） 是"速度源"
            PID_Omega.Set_Now(speed_feedback);
            PID_Omega.TIM_Calculate_PeriodElapsedCallback();

            Target_Current = PID_Omega.Get_Out();
            // 电流前馈拖曳摩擦工作点前馈 + PI 残差（重新标定）。
            Speed_Feedforward_Current = Gimbal_Speed_Current_Feedforward(
                Speed_Target, GIMBAL_TEST_PITCH_SPEED_FF_BASE,
                GIMBAL_TEST_PITCH_SPEED_FF_SLOPE);
            Target_Current += Speed_Feedforward_Current;
            // ESO 扰动补偿 + 惯量前馈（默认关闭；params.yaml 打开后生效）。
            Target_Current += GIMBAL_TEST_PITCH_CURRENT_SIGN *
                              (assist_eso_current + assist_inertia_current);
            // 松杆后的收停交给位置环，这里不叠加速器。
        }

        break;
    }
    case (Motor_DJI_Control_Method_ANGLE):
    {
        if (Driver_Version == Motor_DJI_GM6020_Driver_Version_DEFAULT)
        {
            PID_Angle.Set_Target(Target_Angle);
            PID_Angle.Set_Now(Rx_Data.Now_Angle);
            PID_Angle.TIM_Calculate_PeriodElapsedCallback();

            Target_Omega = PID_Angle.Get_Out();

            PID_Omega.Set_Target(Target_Omega + Feedforward_Omega);
            PID_Omega.Set_Now(speed_feedback);
            PID_Omega.TIM_Calculate_PeriodElapsedCallback();

            Target_Current = PID_Omega.Get_Out();

            PID_Current.Set_Target(Target_Current + Feedforward_Current);
            PID_Current.Set_Now(Rx_Data.Now_Current);
            PID_Current.TIM_Calculate_PeriodElapsedCallback();

            Target_Voltage = PID_Current.Get_Out();
        }
        else if (Driver_Version == Motor_DJI_GM6020_Driver_Version_2023)
        {
            PID_Angle.Set_Target(Target_Angle);
            PID_Angle.Set_Now(Angle_Fb_Filtered_2nd);
            // 静止小静差：泄放位置环积分，避免积分长期顶静摩擦（pitch 堵转脉动/堵转标志）。
            {
                const float angle_err = Target_Angle - Angle_Fb_Filtered_2nd;
                if ((Math_Abs(angle_err) < GIMBAL_TEST_ANGLE_I_REST_DEADBAND) &&
                    (Math_Abs(encoder_speed_feedback) < GIMBAL_TEST_ANGLE_I_REST_SPEED))
                {
                    float decay = 1.0f - GIMBAL_TEST_ANGLE_I_REST_DECAY * 0.001f;
                    if (decay < 0.0f) decay = 0.0f;
                    PID_Angle.Set_Integral_Error(PID_Angle.Get_Integral_Error() * decay);
                    // 2026-12-27 v8 回滚：不同时泄放 PID_Omega 积分（第二版改动，需单独验证）。
                }
            }
            // 2027-01-02 位置积分反向泄放（同 Yaw）：误差方向与位置积分输出相反且
            // 反向误差超过噪声门限时按固定速率回收积分输出，避免手推/外力撤去后回弹。
            {
                const float k_i_angle = PID_Angle.Get_K_I();
                const float angle_err_now = Target_Angle - Angle_Fb_Filtered_2nd;
                const float i_out_angle = PID_Angle.Get_Integral_Error() * k_i_angle;
                if ((k_i_angle > 0.0f) && ((angle_err_now * i_out_angle) < 0.0f) &&
                    (Math_Abs(angle_err_now) >= GIMBAL_TEST_ANGLE_I_REVERSE_BLEED_MIN_ERR))
                {
                    const float max_step = GIMBAL_TEST_ANGLE_I_REVERSE_BLEED_RATE * 0.001f;
                    float i_out_next = i_out_angle +
                                       ((i_out_angle > 0.0f) ? -max_step : max_step);
                    if ((i_out_next * i_out_angle) <= 0.0f) { i_out_next = 0.0f; }
                    PID_Angle.Set_Integral_Error(i_out_next / k_i_angle);
                }
            }
            PID_Angle.TIM_Calculate_PeriodElapsedCallback();

            Target_Omega = PID_Angle.Get_Out();
            // v20：pitch 位置环纠偏输出陷波（只滤位置环输出，操作员/陀螺前馈
            // Feedforward_Omega 原样通过）。11.5 Hz 结构模态在位置通道上增益很高，
            // 不做这一级衰减时，提高 Kp / 缩短角度带限后位置环会自己激起 11.5 Hz 极限环。
            if (Angle_Out_Notch_Enable != 0U)
            {
                if (Angle_Out_Notch_Valid == 0U)
                {
                    Angle_Out_Notch_X1 = Target_Omega;
                    Angle_Out_Notch_X2 = Target_Omega;
                    Angle_Out_Notch_Y1 = Target_Omega;
                    Angle_Out_Notch_Y2 = Target_Omega;
                    Angle_Out_Notch_Valid = 1U;
                }
                Target_Omega = Gimbal_Notch_Step(
                    Target_Omega, Angle_Out_Notch_B0, Angle_Out_Notch_B1, Angle_Out_Notch_B2,
                    Angle_Out_Notch_A1, Angle_Out_Notch_A2,
                    Angle_Out_Notch_X1, Angle_Out_Notch_X2,
                    Angle_Out_Notch_Y1, Angle_Out_Notch_Y2);
            }

            // 位置环阻尼：把"误差变化率"反馈进位置环（PD 里的 D 项）。
            // 用误差差分而不是目标角差分：目标角每拍都被交互层重写，
            // 它的差分里混着交互层的跳变；误差差分与位置环同源同相位。
            // 误差差分含编码器量化噪声，先低通再进环。
            {
                const float damp_raw =
                    -GIMBAL_TEST_PITCH_ANGLE_DAMP * speed_feedback;
                // 阻尼增量本身的低通：避免量化噪声一步一抖。
                Angle_Damp_Filtered += (damp_raw - Angle_Damp_Filtered) *
                                       (0.001f / (GIMBAL_TEST_ANGLE_DAMP_TAU + 0.001f));
                float damp = Angle_Damp_Filtered;
                Math_Constrain(&damp, -GIMBAL_TEST_PITCH_ANGLE_DAMP_MAX,
                               GIMBAL_TEST_PITCH_ANGLE_DAMP_MAX);
                Target_Omega += damp;
            }

            // 总速度目标 = 角度环纠偏 + 摇杆角速度前馈。
            float speed_target = Target_Omega + Feedforward_Omega;
            // 2027-01-01 P0：总速度钳到摇杆最大角速度（pitch_max_omega）。
            // 旧实现只钳 MAX_OMEGA_TOTAL(19.5)，角度环输出会叠在摇杆前馈上，
            // 满杆时总速度实测 4.1~4.36 rad/s（> 3.4），限位制动曲线/看门狗失配，
            // pitch 越窗到 0.758 rad（距机械上限仅 0.095 rad）。
            Math_Constrain(&speed_target, -GIMBAL_TEST_PITCH_MAX_OMEGA,
                           GIMBAL_TEST_PITCH_MAX_OMEGA);
            // 墙的总速度限幅（只对 Pitch 生效）
            if (Speed_Limit_Enable != 0U)
            {
                Math_Constrain(&speed_target, Speed_Limit_Min, Speed_Limit_Max);
            }
            // 原始需求单独留一份（见 OMEGA 分支的说明）。
            Demand_Omega = speed_target;
            // 位置环的纠偏量原样通过；速度环积分改成反号才清。
            // 2026-12-27 v13：与 yaw 一致，不再用 stop_band 把 |Feedforward_Omega|<0.1
            // 切零。原逻辑把缓慢推杆/归位尾段/世界系底盘补偿的小前馈整段丢掉，
            // 形成 0.1 rad/s 台阶和低速死区，是 pitch "一卡一卡、不丝滑"的直接来源之一。
            const float ff_speed_target = Feedforward_Omega;
            speed_target = Target_Omega + ff_speed_target;
            // 2027-01-01 P0：重算后的总速度同样钳到 pitch_max_omega（见上）。
            Math_Constrain(&speed_target, -GIMBAL_TEST_PITCH_MAX_OMEGA,
                           GIMBAL_TEST_PITCH_MAX_OMEGA);
            // 墙的总速度限幅再钳一次：上面那份在重算时被覆盖掉了，
            // 限速等于没生效 —— pitch 全速冲向窗口边缘，
            // 预制动再把方向整个翻过来，变成撞墙式来回振荡。
            if (Speed_Limit_Enable != 0U)
            {
                Math_Constrain(&speed_target, Speed_Limit_Min, Speed_Limit_Max);
            }
            // 同步需求值（供静摩擦/脱困逻辑与遥测使用），与最终下发一致。
            Demand_Omega = speed_target;
            // 反向迟滞保护：不再一步归零。
            {
                const float k_i = PID_Omega.Get_K_I();
                const float i_out_now = PID_Omega.Get_Integral_Error() * k_i;
                if ((k_i > 0.0f) && ((speed_target * i_out_now) < 0.0f))
                {
                    // 同 Yaw：判据用总速度目标（位置环纠偏 + 摇杆前馈）。
                    if (Math_Abs(speed_target) >= GIMBAL_TEST_SPEED_I_REVERSE_FREEZE)
                    {
                        const float max_step =
                            GIMBAL_TEST_SPEED_I_REVERSE_DECAY_RATE * 0.001f;
                        float i_out_next =
                            i_out_now + ((i_out_now > 0.0f) ? -max_step : max_step);
                        if ((i_out_next * i_out_now) <= 0.0f) { i_out_next = 0.0f; }
                        PID_Omega.Set_Integral_Error(i_out_next / k_i);
                    }
                }
            }
            Speed_Target = speed_target;
            PID_Omega.Set_Target(speed_target);
            // 恢复有符号误差。取 min（实际，目标） 会让误差恒
            PID_Omega.Set_Now(speed_feedback);
            PID_Omega.TIM_Calculate_PeriodElapsedCallback();

            Target_Current = PID_Omega.Get_Out();
            // 电流前馈拖曳摩擦工作点前馈 + PI 残差（重新标定）。
            // 2026-12-27 v13：同 yaw v9，摩擦前馈改用纯前馈指令 ff_speed_target，
            // 不用含位置环纠偏的 speed_target —— 否则 softsign 零附近斜率约
            // 0.33 A/(rad/s) 会把位置误差直接变成电流（位置环额外前向增益），
            // 吃掉相位裕度、底盘扰动/手推后更容易激起 pitch 振荡。
            Speed_Feedforward_Current = Gimbal_Speed_Current_Feedforward(
                ff_speed_target, GIMBAL_TEST_PITCH_SPEED_FF_BASE,
                GIMBAL_TEST_PITCH_SPEED_FF_SLOPE);
            Target_Current += Speed_Feedforward_Current;
            // ESO 扰动补偿 + 惯量前馈（默认关闭；params.yaml 打开后生效）。
            Target_Current += GIMBAL_TEST_PITCH_CURRENT_SIGN *
                              (assist_eso_current + assist_inertia_current);
            // 松杆后的收停交给位置环：目标角冻结，位置误差换算成纠偏速度。
        }

        break;
    }
    default:
    {
        if (Driver_Version == Motor_DJI_GM6020_Driver_Version_DEFAULT)
        {
            Target_Voltage = 0.0f;
        }
        else if (Driver_Version == Motor_DJI_GM6020_Driver_Version_2023)
        {
            Target_Current = 0.0f;
        }

        break;
    }
    }

}

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
