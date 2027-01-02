/**
 * @file crt_gimbal_observer.cpp
 * @brief 三阶线性扩张状态观测器（算法见 crt_gimbal_observer.h）
 */
#include "crt_gimbal_observer.h"
#include <math.h>

namespace
{
inline float Obs_Clamp(float v, float lo, float hi)
{
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}
}

void Class_Gimbal_ESO::Init(float inertia, float kt, float ff_slope, float ff_base,
                            float vc, float bandwidth, float gain,
                            float disturb_limit, float comp_limit, float comp_slew)
{
    J = (inertia > 1e-5f) ? inertia : 1e-5f;
    Kt = (kt > 1e-3f) ? kt : 1e-3f;
    B = ff_slope * Kt;
    Tau_C = ff_base * Kt;
    Vc = (vc > 1e-3f) ? vc : 1e-3f;
    Bandwidth = bandwidth;
    Gain = gain;
    Disturb_Limit = disturb_limit;
    Comp_Limit_A = (comp_limit > 0.0f) ? (comp_limit / Kt) : 0.0f;
    Comp_Slew_A = (comp_slew > 0.0f) ? (comp_slew / Kt) : 0.0f;
    Reset();
    Enabled = ((bandwidth > 0.0f) && (gain > 0.0f)) ? 1U : 0U;
}

void Class_Gimbal_ESO::Reset()
{
    P = 0.0f;
    V = 0.0f;
    D = 0.0f;
    Last_V = 0.0f;
    Comp_Current_A = 0.0f;
    Disturb_A = 0.0f;
    Ready = 0U;
}

void Class_Gimbal_ESO::Update(float pos_meas, float vel_meas, float last_total_current_A,
                              float last_gravity_ff_A, float dt)
{
    if ((Enabled == 0U) || (Bandwidth <= 0.0f) || (dt <= 0.0f) || (Gain <= 0.0f))
    {
        Comp_Current_A = 0.0f;
        Disturb_A = 0.0f;
        Ready = 0U;
        return;
    }

    if (Ready == 0U)
    {
        // 第一拍：用当前测量对齐状态，从 0 扰动起步，不产生冲击。
        P = pos_meas;
        V = vel_meas;
        D = 0.0f;
        Last_V = vel_meas;
        Comp_Current_A = 0.0f;
        Disturb_A = 0.0f;
        Ready = 1U;
        return;
    }

    // 上一拍的净力矩：总电流减掉重力前馈（重力力矩被重力前馈抵消），再扣标称摩擦。
    const float v_ref = Last_V;
    const float u_nm = Kt * (last_total_current_A - last_gravity_ff_A)
                       - B * v_ref - Tau_C * tanhf(v_ref / Vc)
                       + D;
    const float acc = u_nm / J;

    const float pred_p = P + dt * V + 0.5f * dt * dt * acc;
    const float pred_v = V + dt * acc;
    const float innov = pos_meas - pred_p;

    const float wh = Bandwidth * dt;
    const float q = -expm1f(-wh);
    const float l1 = -expm1f(-3.0f * wh);
    const float l2 = 1.5f * q * q * (2.0f - q) / dt;
    const float l3 = J * q * q * q / (dt * dt);

    const float d_next = D + l3 * innov;
    P = pred_p + l1 * innov;
    V = pred_v + l2 * innov;
    D = Obs_Clamp(d_next, -Disturb_Limit, Disturb_Limit);

    Disturb_A = D / Kt;

    // 补偿电流：目标 = -gain * d / kt，限幅后再限斜率（仿真同款）。
    const float target = Obs_Clamp(-Gain * D / Kt, -Comp_Limit_A, Comp_Limit_A);
    const float step = Comp_Slew_A * dt;
    Comp_Current_A = Obs_Clamp(target, Comp_Current_A - step, Comp_Current_A + step);

    Last_V = vel_meas;
}

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
