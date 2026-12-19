/**
 * @file crt_gimbal_trace.h
 * @brief yaw 轴 1 kHz 诊断环形缓冲
 *
 * 150 ms 的串口遥测对十几赫兹的振荡是严重混叠，真实频率和波形都拿不到。
 * 这里在 1 kHz 控制中断里按拍记录关键量，检测到振荡就冻结，
 * 再由主循环分片导出 —— 控制中断不受影响，串口也不会被塞爆。
 */

#ifndef CRT_GIMBAL_TRACE_H
#define CRT_GIMBAL_TRACE_H

#include <stdint.h>

// 诊断 trace 的编译期总开关（1 = 编进去，0 = 整个模块不编译）。
// 默认 1（调试版）；比赛版由 cmake -DGIMBAL_TRACE_ENABLE=OFF 关掉，
// 省下 52 KB 环形缓冲的 RAM，也免掉导出时堵主循环的那 12 秒。
//
// ⚠ 缓冲数组本体在 crt_gimbal_trace.cpp 里，也在同一个 #if 内 ——
//   只关调用点、不关数组，RAM 一分都不省。
#ifndef GIMBAL_TRACE_ENABLE
#define GIMBAL_TRACE_ENABLE 1
#endif

#if GIMBAL_TRACE_ENABLE

/* 通道定义（导出顺序即下标顺序） */
#define GIMBAL_TRACE_CH_TICK_US     0U   // 本拍与上一拍的间隔, us
#define GIMBAL_TRACE_CH_ENC_RAW     1U   // 原始编码器计数, 0~8191
#define GIMBAL_TRACE_CH_OMEGA_RAW3  2U   // 3 拍原始差分速度（诊断用，不进控制环）
#define GIMBAL_TRACE_CH_OMEGA_SLOW  3U   // 10 拍差分 + 加速度限幅，未低通（诊断用）
#define GIMBAL_TRACE_CH_OMEGA_LSQ   4U   // 最小二乘滑窗速度（速度环反馈用）
#define GIMBAL_TRACE_CH_OMEGA_FB    5U   // 10 拍差分+限幅+8 ms 低通（慢估计，诊断用）
#define GIMBAL_TRACE_CH_YAW_TARGET  6U   // 目标角, rad
#define GIMBAL_TRACE_CH_YAW_NOW     7U   // 实际角, rad
#define GIMBAL_TRACE_CH_POS_ERR     8U   // 位置误差, rad
#define GIMBAL_TRACE_CH_POS_OUT     9U   // 送进速度环的总速度目标, rad/s
#define GIMBAL_TRACE_CH_I_CMD       10U  // 速度环输出电流, A
#define GIMBAL_TRACE_CH_I_FB        11U  // 电调反馈电流, A
#define GIMBAL_TRACE_CH_OMEGA_ESC   12U  // 电调回传转速, rad/s
#define GIMBAL_TRACE_CHANNEL_NUM    13U

/* 缓冲深度：1024 拍 = 1.024 s @ 1 kHz */
#define GIMBAL_TRACE_DEPTH          1024U

/**
 * @brief 初始化：使能 DWT 周期计数器并清空缓冲
 */
void Gimbal_Trace_Init(void);

/**
 * @brief 1 kHz 写入一拍。缓冲已冻结时自动丢弃。
 */
void Gimbal_Trace_Push(float enc_raw, float omega_raw3, float omega_slow,
                       float omega_lsq, float omega_fb, float yaw_target,
                       float yaw_now, float pos_err, float pos_out,
                       float i_cmd, float i_fb, float omega_esc);

/**
 * @brief 振荡检测器每完成一个统计窗口调用一次
 *
 * @param detected 该窗口是否检出振荡
 */
void Gimbal_Trace_Report_Oscillation(bool detected);

/**
 * @brief 主循环调用：正在导出时发一片数据
 *
 * @return true 仍在导出（调用方应暂停常规遥测）；false 空闲
 */
bool Gimbal_Trace_Service(void);

#endif /* GIMBAL_TRACE_ENABLE */

#endif /* CRT_GIMBAL_TRACE_H */
