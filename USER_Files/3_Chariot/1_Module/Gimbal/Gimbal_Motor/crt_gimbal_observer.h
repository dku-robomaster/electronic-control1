/**
 * @file crt_gimbal_observer.h
 * @brief 云台扩张状态观测器（ESO）—— 与 gimbal_sim/observer.py 同一套三阶线性 ESO
 *
 * 模型（与 PID 电流/角度坐标一致，单位 N·m / rad / rad/s）：
 *     J * omega_dot = kt * (i_total - i_gravity_ff)
 *                     - B * omega - tau_c * tanh(omega / vc) + d
 *   d 是"残余扰动转矩"（摩擦未建模部分、线缆力矩、重力标定误差、J 误差、外力）。
 *   这里把重力前馈电流从总电流里扣掉，是因为重力力矩被重力前馈抵消，
 *   不扣的话 ESO 会把已补掉的重力当成扰动再补一遍（pitch 上是正反馈）。
 *
 * 更新算法与仿真 observer.py 的 ESO.update 逐式一致：
 *   q  = 1 - exp(-w*h)
 *   l1 = 1 - exp(-3*w*h)
 *   l2 = 1.5*q^2*(2-q)/h
 *   l3 = J*q^3/h^2
 * 补偿：target = clamp(-gain*d/kt, -comp_limit, comp_limit)，再限斜率。
 *
 * 默认关闭（enabled=0）：Update 直接清状态返回 0，不影响现有控制。
 */
#ifndef CRT_GIMBAL_OBSERVER_H
#define CRT_GIMBAL_OBSERVER_H

#include <stdint.h>

class Class_Gimbal_ESO
{
public:
    /**
     * @brief 初始化观测器参数（在电机 Init 时调用一次）
     * @param inertia        转动惯量 J, kg·m^2
     * @param kt             力矩常数, N·m/A
     * @param ff_slope       固件摩擦前馈斜率, A/(rad/s) → B = ff_slope * kt
     * @param ff_base        固件摩擦前馈底值, A → tau_c = ff_base * kt
     * @param vc             库仑摩擦平滑速度, rad/s
     * @param bandwidth      观测带宽 ωo, rad/s（0 = 关）
     * @param gain           扰动补偿比例, 0~1（0 = 只观测不补偿）
     * @param disturb_limit  d 限幅, N·m
     * @param comp_limit     补偿力矩限幅, N·m
     * @param comp_slew      补偿力矩变化率限幅, N·m/s
     */
    void Init(float inertia, float kt, float ff_slope, float ff_base, float vc,
              float bandwidth, float gain, float disturb_limit,
              float comp_limit, float comp_slew);

    /// 清状态（上电、失能、台架、交付失效/堵转时调用）。
    void Reset();

    /**
     * @brief 1 kHz 推进一次观测器
     * @param pos_meas             位置测量（编码器原始角，PID 坐标）, rad
     * @param vel_meas             速度测量（速度环反馈 LSQ）, rad/s
     * @param last_total_current_A 上一拍实际下发的总电流指令（限幅/斜坡之后，符号域与 PID 一致）, A
     * @param last_gravity_ff_A    上一拍重力前馈电流（电机坐标；yaw 为 0）, A
     * @param dt                   周期, s（本工程固定 0.001）
     */
    void Update(float pos_meas, float vel_meas, float last_total_current_A,
                float last_gravity_ff_A, float dt);

    /// 本拍补偿电流, A（直接叠加到速度环输出的 Target_Current 上）。
    float Get_Comp_Current_A() const { return (Comp_Current_A); }

    /// 估计扰动换算成电流, A（遥测/诊断用；d / kt）。
    float Get_Disturb_Current_A() const { return (Disturb_A); }

    /// 观测器是否真正在运行（enabled 且带宽 > 0）。
    bool Is_Active() const { return (Enabled != 0U); }

    /// 开关（align 用）：0 = 强制关并清状态。
    void Set_Enabled(uint8_t enable) { Enabled = enable; }

private:
    // 参数
    float J = 0.0f;
    float Kt = 0.741f;
    float B = 0.0f;
    float Tau_C = 0.0f;
    float Vc = 0.04f;
    float Bandwidth = 0.0f;
    float Gain = 0.0f;
    float Disturb_Limit = 1.0f;
    float Comp_Limit_A = 0.4f;
    float Comp_Slew_A = 30.0f;
    uint8_t Enabled = 0U;

    // 状态
    float P = 0.0f;
    float V = 0.0f;
    float D = 0.0f;            // 残余扰动转矩, N·m
    float Last_V = 0.0f;       // 上一拍速度测量
    float Comp_Current_A = 0.0f;
    float Disturb_A = 0.0f;
    uint8_t Ready = 0U;
};

#endif /* CRT_GIMBAL_OBSERVER_H */

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
