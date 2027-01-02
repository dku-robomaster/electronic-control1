/**
 * @file crt_gimbal_bench_id.h
 * @brief 台架系统辨识：1 kHz 抓取 + PRBS 电流激励（仅 Debug / GIMBAL_TRACE_ENABLE）
 *
 * 目的：用裸 GM6020 或装上机械/负载后的云台辨识 J / B / tau_c / 电流环延迟
 * （identify.py fit）。68 路遥测只有 150 ms，做不了惯量辨识；这里在 TIM2 1 kHz
 * 中断里直接记录原始码值，抓满 6 s（6000 拍）后由主循环分片从 USART1 导出成
 * #TRACE_BENCH 文本，再由 gimbal_sim/parse_bench_trace.py 解析成 identify.py 的 CSV。
 *
 * 触发：按住手柄 X（bit12）+ START（bit13，Get_Keyboard_Key_C）。
 *      - 只一台电机在线（裸台架）：自动选在线的轴，兼容旧流程；
 *      - 两轴都在线（整车/装机械）：还必须同时按住 Q（选 yaw，bit6）或
 *        E（选 pitch，bit7）之一，否则忽略，防整车误触发。Q/E 都按或都不按都忽略。
 *      再次按下组合键（或 DR16 掉线）中止当前激励；已采数据保留导出。
 * 约束：
 *   - 未选中的轴在台架期间保持正常位置环（pitch 有重力前馈），不会被 PRBS 驱动；
 *   - 激励坐标是【电机原始坐标】（电流码值与编码器累加角同向，不乘固件电流符号），
 *     保证 identify.py 拟合出的 kt/J > 0；
 *   - 带载档（BENCH_ID_LOADED_TEST=1）pitch 台架叠加固件重力前馈（软件坐标，乘
 *     GIMBAL_TEST_PITCH_CURRENT_SIGN），输出 = PRBS 原始码值 + 重力前馈码值；
 *     ch0 仍只记录 PRBS 原始码值；
 *   - 只改 Debug 预设（GIMBAL_TRACE_ENABLE=1）；Match/Bench 整块不编译。
 */

#ifndef CRT_GIMBAL_BENCH_ID_H
#define CRT_GIMBAL_BENCH_ID_H

// 复用诊断 trace 的编译期开关：Debug 默认 1，Match/Bench 由 cmake 传 OFF。
#include "crt_gimbal_trace.h"
#include <stdint.h>

#if GIMBAL_TRACE_ENABLE

/* 轴定义（与 Struct_Bench_ID_Input 的下标一致） ---------------------- */
#define BENCH_ID_AXIS_YAW        0U
#define BENCH_ID_AXIS_PITCH      1U

/* 结束原因（导出头行 st= 字段） ------------------------------------- */
#define BENCH_ID_ST_FULL         0U   // 正常采满 6000 拍
#define BENCH_ID_ST_ANGLE        1U   // |θ_rel| 超过 BENCH_ID_ANGLE_LIMIT_RAD
#define BENCH_ID_ST_OMEGA        2U   // |ω| 超过 BENCH_ID_OMEGA_LIMIT_RAD_S
#define BENCH_ID_ST_MOTOR        3U   // 电机离线 / 编码器未就绪
#define BENCH_ID_ST_NO_RX        4U   // CAN 反馈超过 20 ms 没更新
#define BENCH_ID_ST_USER         5U   // 组合键中止
#define BENCH_ID_ST_LINK         6U   // DR16 掉线中止

/* 测试档位（二选一，改后重新编译烧录 Debug 预设） ---------------------
 * 1 = 带载测试（云台已装机械/负载，两轴在线）：
 *       - 上电不 HOLD，正常闭环位置保持；pitch 台架分支叠加固件重力前馈；
 *       - PRBS 1638 码值(±0.30 A) / 10 ms 换向；
 *       - 角度看门狗收紧到 0.35 rad、速度 6.0 rad/s（带载时 pitch 残余重力
 *         会把轴推走，激励过大会撞机械；触发看门狗即减小激励/检查 gravity 标定）；
 *       - 两轴在线时必须 Q/E 选轴（X+START+Q = yaw，X+START+E = pitch）。
 * 0 = 裸电机台架（仅裸 GM6020 单轴在线）：
 *       - 上电先 HOLD 零电流（防普通闭环在 J≈2e-4 空载下自激），采完保持零电流；
 *       - PRBS 546 码值(±0.10 A) / 5 ms 换向（2026-12-22 实测：6000 拍完整，
 *         峰值 |ω|=8.6 rad/s、|θ|=0.92 rad）；
 *       - 单轴在线自动选轴，无需 Q/E。
 * ⚠ 带载档（1）的 Debug hex 绝不能在裸电机上烧：普通闭环会自激。
 *   裸电机档（0）的 Debug hex 在带载时上电即 HOLD 零电流、激励过小，无有效数据。
 */
#define BENCH_ID_LOADED_TEST         1U

/* 可调常量（改后重新编译烧录 Debug 预设） --------------------------- */
// 采样深度：6000 拍 = 6.0 s @ 1 kHz（3 通道 × 2 B × 6000 = 36 KB CCMRAM）
#define BENCH_ID_DEPTH           6000U
// 起振前零电流等待：100 ms，让电机/线缆稳定
#define BENCH_ID_ARM_TICKS       100U
// 结束时零电流保持：50 ms
#define BENCH_ID_STOP_TICKS      50U

#if BENCH_ID_LOADED_TEST
/* 带载档参数 ----------------------------------------------------------- */
// PRBS 换向时钟，ms（每拍 1 ms）：带载 yaw 实测高频有效惯量很小，5 ms 覆盖到 100 Hz 模态
#define BENCH_ID_PRBS_CLOCK_TICKS 5U
// PRBS 幅值：原始电流码值，16384 = 3.0 A → 546 ≈ ±0.10 A（0.30 A 在 12 ms 就超过速度看门狗）
#define BENCH_ID_PRBS_AMP_COUNTS 546
// 2026-12-29：±0.10 A / 5 ms 实测低于静摩擦门槛（yaw 全程仅 16 计数、pitch 仅 6 计数，
// 刚体几乎不动），只测到转子侧高频模态与量化。提高到静摩擦以上并放慢换向时钟：
//   yaw   ±0.30 A / 10 ms（预估峰值 |θ|≈0.06~0.17 rad、|ω|≈0.3~0.7 rad/s）
//   pitch ±0.20 A / 8 ms （叠加 +0.025 A 重力前馈后预估 |θ|≈0.16~0.28 rad）
// 仍远小于角度看门狗 0.35 rad 与速度看门狗 6 rad/s。
#define BENCH_ID_PRBS_CLOCK_YAW_TICKS   10U
#define BENCH_ID_PRBS_CLOCK_PITCH_TICKS 8U
// 2027-01-01 新机械复盘（暂恢复原值，待单轴放宽看门狗后再用）：
//   yaw 库仑摩擦 ≈0.41 A（logs/friction_yaw_longhold_old_20270101.csv），旧 ±0.30 A(1638)
//   低于破断门槛几乎不动（R²=0.28）；提到 ±0.80 A(4369) 后，10 ms 换向会激起 27~72 Hz
//   结构模态（fit 全滞后 kt/J<=0，5 Hz 低通仅得 J≈0.022、R²≈0.69），改 30 ms 又会在
//   179 ms 撞 0.35 rad 角度看门狗中止。当前 bench 角度/速度看门狗两轴共用，yaw 需单独放宽
//   （或改用闭环保数据拟合）后再做带载 yaw 辨识。
#define BENCH_ID_PRBS_AMP_YAW_COUNTS    1638
#define BENCH_ID_PRBS_AMP_PITCH_COUNTS  1092
// 安全看门狗：带载 pitch 残余重力会推轴，限制收紧
#define BENCH_ID_ANGLE_LIMIT_RAD     0.35f
#define BENCH_ID_OMEGA_LIMIT_RAD_S   6.0f
// pitch 台架输出叠加固件重力前馈（必须先在实车标定好 gravity）
#define BENCH_ID_PITCH_GRAVITY_FF_ENABLE 1U
// 不 HOLD：正常 P1 行为，上电即正常云台控制，采集完恢复控制
#define BENCH_ID_HOLD_ON_BOOT        0U
#else
/* 裸电机台架参数 ------------------------------------------------------- */
// PRBS 换向时钟，ms（每拍 1 ms）：裸电机 5 ms 实测 6000 拍完整
// （10 ms + 1638 在裸电机 24 拍就触发速度看门狗）
#define BENCH_ID_PRBS_CLOCK_TICKS 5U
// PRBS 幅值：原始电流码值，546 ≈ ±0.10 A
#define BENCH_ID_PRBS_AMP_COUNTS 546
#define BENCH_ID_PRBS_CLOCK_YAW_TICKS   5U
#define BENCH_ID_PRBS_CLOCK_PITCH_TICKS 5U
#define BENCH_ID_PRBS_AMP_YAW_COUNTS    546
#define BENCH_ID_PRBS_AMP_PITCH_COUNTS  546
// 安全看门狗：裸台架空载阈值
#define BENCH_ID_ANGLE_LIMIT_RAD     3.0f
#define BENCH_ID_OMEGA_LIMIT_RAD_S   18.0f
#define BENCH_ID_PITCH_GRAVITY_FF_ENABLE 0U
// 裸电机安全冻结：上电先 HOLD 零电流、不走普通闭环，采完继续保持到断电
#define BENCH_ID_HOLD_ON_BOOT        1U
#endif

#define BENCH_ID_RX_STALE_TICKS      20U

/**
 * @brief 每拍传给台架模块的电机反馈（在 Class_Gimbal::TIM_1ms_Control 开头构造）
 */
struct Struct_Bench_ID_Input
{
    float Angle_Rad[2];      // 电机原始累加角, rad（Get_Now_Angle）
    float I_Fb_A[2];         // 电调反馈电流, A（Get_Now_Current）
    float Esc_Omega[2];      // 电调回传转速, rad/s（Get_Now_Omega）
    uint8_t Online[2];       // 1 = 电机 ENABLE 且编码器基准已建立
    uint32_t Rx_Count[2];    // 反馈帧累计计数（诊断 CAN 是否还在更新）
};

/**
 * @brief 初始化（上电调用一次，清状态到 IDLE；不清 36 KB 缓冲本体）
 */
void Bench_ID_Init(void);

/**
 * @brief 1 kHz 调用：组合键触发 / 中止 + 电机在线判定
 *
 * @param combo_pressed 组合键当前是否按下（X + START）
 * @param link_ok       1 = DR16 在线
 * @param yaw_eligible  1 = yaw 电机 ENABLE 且编码器就绪
 * @param pitch_eligible 1 = pitch 电机 ENABLE 且编码器就绪
 * @param sel_yaw_axis  1 = Q 键按下（双轴在线时选 yaw 轴）
 * @param sel_pitch_axis 1 = E 键按下（双轴在线时选 pitch 轴）
 */
void Bench_ID_Poll(uint8_t combo_pressed, uint8_t link_ok,
                   uint8_t yaw_eligible, uint8_t pitch_eligible,
                   uint8_t sel_yaw_axis, uint8_t sel_pitch_axis);

/**
 * @brief 台架状态机是否正接管电机（ARM / RUN / STOP）
 *
 * 为 true 时：交互层与云台输出让位，电机层直接输出台架电流；
 * 为 false 时（IDLE / FROZEN / DUMPING）：正常云台控制恢复。
 */
bool Bench_ID_Busy(void);

/**
 * @brief 是否处于裸电机安全冻结（上电 HOLD / 采集结束后 HOLD）
 *
 * 为 true 时交互层与云台输出让位，但 68 路遥测仍正常发送（供监测）。
 */
bool Bench_ID_Hold(void);

/**
 * @brief 该轴这一拍是否由台架激励接管（仅选中的那一轴；HOLD 时两轴零流）
 */
bool Bench_ID_Driven(uint8_t axis);

/**
 * @brief 该轴本拍应输出的原始电流码值（16384 = 3 A）
 *
 * ARM/STOP 时为 0；RUN 时为 PRBS 当前电平 ±BENCH_ID_PRBS_AMP_COUNTS。
 * 非选中轴返回 0。
 */
int16_t Bench_ID_Current_Counts(uint8_t axis);

/**
 * @brief 1 kHz 控制中断里调用一拍（在 Class_Gimbal::TIM_1ms_Control 开头）
 */
void Bench_ID_Tick(const Struct_Bench_ID_Input *in);

/**
 * @brief 主循环调用：冻结后分片导出（每次最多 16 行）
 *
 * @return true 正在导出（调用方应暂停 68 路遥测与 Gimbal_Trace_Service）；false 空闲/已发完
 */
bool Bench_ID_Service(void);

#endif /* GIMBAL_TRACE_ENABLE */

#endif /* CRT_GIMBAL_BENCH_ID_H */
