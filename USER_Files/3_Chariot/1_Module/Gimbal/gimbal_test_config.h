/**
 * @file gimbal_test_config.h
 * @brief 云台参数：执行器实测模型、速度环增益、破断与超速保护阈值
 * @author yssickjgd (1345578933@qq.com)
 * @version 1.0
 * @copyright USTC-RoboWalker (c) 2023-2024
 */
#ifndef GIMBAL_TEST_CONFIG_H
#define GIMBAL_TEST_CONFIG_H

// 参数值来自 USER_Files/params.yaml 的 gimbal 段，由 gen_params.py 生成
#include <stdint.h>
#include "params_generated.h"

// 云台手转标定模式（独立构建 preset：Calib，CMake 传 GIMBAL_CALIB_MODE=1）。
// 默认 0：正常控制固件。标定构建只保留云台解算/遥测，两轴零力矩、全车执行器零输出。
#ifndef GIMBAL_CALIB_MODE
#define GIMBAL_CALIB_MODE 0
#endif

// 云台控制器与电机驱动两个编译单元共用本文件。
#define GIMBAL_MECHANISM_READY 1U

// 振荡检测判据：过零计数、统计窗口、位置摆幅上限。
// 半周期数下限决定能抓到的最低频率：8 个半周期 = 4 Hz，
// 正好盖住 150 ms 遥测看不见的那一段（奈奎斯特 3.33 Hz 以上）。
#define GIMBAL_TEST_OSC_MIN_OMEGA      (0.5f)
#define GIMBAL_TEST_OSC_WINDOW_TICKS   (1000U)
#define GIMBAL_TEST_OSC_MAX_SPAN       (0.5f)
// pitch 振荡检测的位置摆幅上限, rad：pitch 的操作窗口比 yaw 宽，摆幅判据放宽。
// v15：0.7 -> 2.0。v14 实车机械轴被震松后，编码器侧振荡摆幅超过 0.7 rad，
// 检测器因 span 超限一直报 0（pitchOscHz=0），看不到真实频率。
#define GIMBAL_TEST_PITCH_OSC_MAX_SPAN  (2.0f)
#define GIMBAL_TEST_OSC_MIN_ZERO_COUNT (8U)

// 电流极性保持 +1.0。
#define GIMBAL_TEST_YAW_CURRENT_SIGN (Params::gimbal_yaw_current_sign)
#define GIMBAL_TEST_PITCH_CURRENT_SIGN (Params::gimbal_pitch_current_sign)

/**
 * 执行器模型
 */
// ─── 编码器速度估计的加速度限幅, rad/s^2 ────────────────────────────
#define GIMBAL_TEST_ENCODER_OMEGA_ACCEL_LIMIT (Params::gimbal_encoder_omega_accel_limit)

// ─── 超速刹车需要的连续拍数─────────────────────────────────────────
#define GIMBAL_TEST_OVERSPEED_PERSIST_TICKS ((uint32_t)Params::gimbal_overspeed_persist_ticks)

// 重力补偿的幅值, A。
#define GIMBAL_TEST_PITCH_GRAVITY_FF (Params::gimbal_pitch_gravity_ff)

// 重力补偿的幅值上限, A。防止标定值填错导致电调被顶爆。
#define GIMBAL_TEST_PITCH_GRAVITY_FF_MAX (Params::gimbal_pitch_gravity_ff_max)

// ─── 重力补偿的符号, +1.0 / -1.0 ──────────────────────────────
#define GIMBAL_TEST_PITCH_GRAVITY_FF_SIGN (Params::gimbal_pitch_gravity_ff_sign)

// ─── 重力模型的零点偏置, rad ────────────────────────────────────
#define GIMBAL_TEST_PITCH_GRAVITY_FF_ANGLE_OFFSET (Params::gimbal_pitch_gravity_ff_angle_offset)

// ─── 俯仰软件限位（单位 rad）────────────────────────────────────────
#define GIMBAL_TEST_PITCH_MIN_ANGLE (Params::gimbal_pitch_min_angle)  // rad，机械防撞下限
#define GIMBAL_TEST_PITCH_MAX_ANGLE (Params::gimbal_pitch_max_angle)  // rad，机械防撞上限

// pitch操作窗口—— 水平上下三十度
#define GIMBAL_TEST_PITCH_OP_MIN_ANGLE (Params::gimbal_pitch_op_min_angle)  // rad，真实水平 -30°
#define GIMBAL_TEST_PITCH_OP_MAX_ANGLE (Params::gimbal_pitch_op_max_angle)  // rad，真实水平 +30°

// 回正触发的迟滞带, rad。
#define GIMBAL_TEST_PITCH_RECOVER_MARGIN (Params::gimbal_pitch_recover_margin)

// pitch自动回零（回水平）
#define GIMBAL_TEST_PITCH_HOME_ENABLE 1U
#define GIMBAL_TEST_PITCH_HOME_ANGLE (Params::gimbal_pitch_home_angle)  // rad，水平0 + 静差补偿
#define GIMBAL_TEST_PITCH_HOME_BAND (Params::gimbal_pitch_home_band)  // rad，到位死区
#define GIMBAL_TEST_PITCH_HOME_RATE (Params::gimbal_pitch_home_rate)  // rad/s，回正速度

// 回正斜坡的近目标减速带, rad。
#define GIMBAL_TEST_PITCH_HOME_SLOW_BAND (Params::gimbal_pitch_home_slow_band)

// pitch 限位的"越界余量", rad。
#define GIMBAL_TEST_PITCH_LIMIT_MARGIN (Params::gimbal_pitch_limit_margin)
// 上电归位的慢速斜坡速率, rad/s。
#define GIMBAL_TEST_PITCH_HOME_RAMP_RATE (Params::gimbal_pitch_home_ramp_rate)  // rad/s
// 归位尾段：实际角进入这个范围就交还给位置环, rad。
#define GIMBAL_TEST_PITCH_HOME_TAIL_BAND (Params::gimbal_pitch_home_tail_band)
// 归位尾段稳停连续满足拍数, 1 ms 一拍（原先为尾段速率前馈最长拍数, 2026-12-29 改语义）。
#define GIMBAL_TEST_PITCH_HOME_TAIL_TICKS ((uint32_t)Params::gimbal_pitch_home_tail_ticks)
// 归位尾段稳停判定速度门限, rad/s。
#define GIMBAL_TEST_PITCH_HOME_SETTLE_OMEGA (Params::gimbal_pitch_home_settle_omega)
// 归位尾段最长等待拍数, 1 ms 一拍。
#define GIMBAL_TEST_PITCH_HOME_TAIL_TIMEOUT_TICKS ((uint32_t)Params::gimbal_pitch_home_tail_timeout_ticks)
// B 键复位专用的斜坡速率, rad/s
#define GIMBAL_TEST_PITCH_RESET_RAMP_RATE (Params::gimbal_pitch_reset_ramp_rate)  // rad/s
// 墙的越界回拉：与摇杆无关，纯安全项。
#define GIMBAL_TEST_PITCH_WALL_RECOVER_GAIN (Params::gimbal_pitch_wall_recover_gain)  // rad/s per rad
#define GIMBAL_TEST_PITCH_WALL_RECOVER_MAX (Params::gimbal_pitch_wall_recover_max)  // rad/s，回拉速度上限

// ─── 回正结束后的冷却期, 拍 @1 kHz ──────────────────────────────────
#define GIMBAL_TEST_PITCH_HOME_COOLDOWN_TICKS ((uint32_t)Params::gimbal_pitch_home_cooldown_ticks)

// 墙对摇杆前馈的限速斜率, rad/s per rad。
// 线性坡道：贴墙时命令归零，位置停在墙上；斜率与墙回拉增益相同，墙附近推/拉对称。
#define GIMBAL_TEST_PITCH_LIMIT_FF_GAIN (Params::gimbal_pitch_limit_ff_gain)
// 限速减速度, rad/s^2。
#define GIMBAL_TEST_PITCH_LIMIT_DECEL (Params::gimbal_pitch_limit_decel)

// 世界系锁角总开关（1 = 开，0 = 退回相对底盘锁定）。
#define GIMBAL_TEST_YAW_WORLD_HOLD_ENABLE (Params::gimbal_yaw_world_hold_enable)
#define GIMBAL_TEST_PITCH_WORLD_HOLD_ENABLE (Params::gimbal_pitch_world_hold_enable)
// 世界系底盘角加速度惯性前馈：平滑时间常数, 增益与电流限幅（按轴）。
#define GIMBAL_TEST_CHASSIS_ACCEL_LPF_TAU (Params::gimbal_chassis_accel_lpf_tau)
#define GIMBAL_TEST_CHASSIS_YAW_ACCEL_FF_GAIN (Params::gimbal_chassis_yaw_accel_ff_gain)
#define GIMBAL_TEST_CHASSIS_YAW_ACCEL_FF_MAX (Params::gimbal_chassis_yaw_accel_ff_max)
#define GIMBAL_TEST_CHASSIS_PITCH_ACCEL_FF_GAIN (Params::gimbal_chassis_pitch_accel_ff_gain)
#define GIMBAL_TEST_CHASSIS_PITCH_ACCEL_FF_MAX (Params::gimbal_chassis_pitch_accel_ff_max)
// 静摩擦破断脉冲开关（1 = 开，0 = 关）。
#define GIMBAL_TEST_PITCH_BREAKAWAY_ENABLE (Params::gimbal_pitch_breakaway_enable)
#define GIMBAL_TEST_YAW_BREAKAWAY_ENABLE (Params::gimbal_yaw_breakaway_enable)

// 摇杆给出的最大角速度（按轴）。总速度的上限见 MAX_OMEGA_TOTAL。
#define GIMBAL_TEST_YAW_MAX_OMEGA (Params::gimbal_yaw_max_omega)
#define GIMBAL_TEST_PITCH_MAX_OMEGA (Params::gimbal_pitch_max_omega)

// 总速度目标的上限, rad/s。
#define GIMBAL_TEST_MAX_OMEGA_TOTAL (Params::gimbal_max_omega_total)

// 反向补偿在 yaw 总速度目标里能占的份额上限, rad/s。
#define GIMBAL_TEST_GYRO_COMP_OMEGA_MAX (Params::gimbal_gyro_comp_omega_max)
// 按轴的电流权限, A。
#define GIMBAL_TEST_YAW_CURRENT_MAX (Params::gimbal_yaw_current_max)
#define GIMBAL_TEST_PITCH_CURRENT_MAX (Params::gimbal_pitch_current_max)

/**
 * 云台速度环重设计 —— 依据
 */
// 速度环比例增益, A/(rad/s)。俯仰用这个值。
#define GIMBAL_TEST_PITCH_SPEED_KP (Params::gimbal_pitch_speed_kp)
// 偏航轴的速度环比例增益, A/(rad/s)
#define GIMBAL_TEST_YAW_SPEED_KP (Params::gimbal_yaw_speed_kp)
// 零目标反向制动增益, A/(rad/s)
#define GIMBAL_TEST_YAW_ZERO_BRAKE_GAIN (Params::gimbal_yaw_zero_brake_gain)
// 零目标反向制动的电流上限, A
#define GIMBAL_TEST_YAW_ZERO_BRAKE_CURRENT_MAX (Params::gimbal_yaw_zero_brake_current_max)
// 速度环积分增益, A/(rad/s)。权限很小，只做慢速微调。
#define GIMBAL_TEST_SPEED_KI (Params::gimbal_speed_ki)
// 慢速度估计的一阶低通时间常数, s（只给诊断缓冲做对照）。
#define GIMBAL_TEST_SPEED_FB_FILTER_TAU (Params::gimbal_speed_fb_filter_tau)
// 快速速度估计的窗口拍数（1 ms 一拍）：只做诊断对照，不进控制环。
#define GIMBAL_TEST_SPEED_FB_FAST_WINDOW_TICKS (Params::gimbal_speed_fb_fast_window_ticks)
// 快速速度估计的一阶低通时间常数, s。
#define GIMBAL_TEST_SPEED_FB_FAST_FILTER_TAU (Params::gimbal_speed_fb_fast_filter_tau)
// 最小二乘滑窗速度估计的窗口拍数（1 ms 一拍）：两轴的速度环反馈都用这一路。
// 参数名沿用 yaw 的历史名。
#define GIMBAL_TEST_SPEED_LSQ_WINDOW_TICKS (Params::gimbal_yaw_speed_lsq_window_ticks)
// yaw 速度反馈（LSQ 之后）的一阶低通时间常数, s：抑制转子侧弹性耦合的 87~92 Hz 极限环。
#define GIMBAL_TEST_YAW_SPEED_FB_LPF_TAU (Params::gimbal_yaw_speed_fb_lpf_tau)
// 第二级一阶低通时间常数，s（两级串联；0 = 不启用第二级）。
#define GIMBAL_TEST_YAW_SPEED_FB_LPF2_TAU (Params::gimbal_yaw_speed_fb_lpf2_tau)
// yaw 位置环输出（纠偏速度）两级串联一阶低通时间常数, s（0 = 不启用）。
#define GIMBAL_TEST_YAW_ANGLE_OUT_LPF_TAU (Params::gimbal_yaw_angle_out_lpf_tau)
// 滑窗缓冲的编译期上限, 拍。
#define GIMBAL_TEST_SPEED_LSQ_MAX_TICKS (32U)
// pitch 角度测量的带限时间常数, s：两阶一阶低通。
#define GIMBAL_TEST_PITCH_ANGLE_FB_FILTER_TAU (Params::gimbal_pitch_angle_fb_filter_tau)
// pitch 速度估计的最小二乘滑窗拍数（pitch 自己一档）。
#define GIMBAL_TEST_PITCH_SPEED_LSQ_WINDOW_TICKS (Params::gimbal_pitch_speed_lsq_window_ticks)
// pitch 速度反馈陷波中心频率, Hz（0 = 关闭，v12b 抑制 20.5 Hz 结构模态）。
#define GIMBAL_TEST_PITCH_SPEED_NOTCH_HZ (Params::gimbal_pitch_speed_notch_hz)
// pitch 速度反馈陷波器品质因数。
#define GIMBAL_TEST_PITCH_SPEED_NOTCH_Q (Params::gimbal_pitch_speed_notch_q)
// v15：pitch 第二级速度反馈陷波器（0 = 关闭；机械更换后按实测模态重新填）。
#define GIMBAL_TEST_PITCH_SPEED_NOTCH2_HZ (Params::gimbal_pitch_speed_notch2_hz)
#define GIMBAL_TEST_PITCH_SPEED_NOTCH2_Q (Params::gimbal_pitch_speed_notch2_q)
// v20：pitch 第三级速度反馈陷波器（串联在前两级之后，0 = 关闭）。
// 低延迟反馈下 42 Hz 结构模态会进入环路；第三级对准该模态，
// 与 21 Hz / 11.7 Hz 两级一起把 10~70 Hz 的环路增益压住。
#define GIMBAL_TEST_PITCH_SPEED_NOTCH3_HZ (Params::gimbal_pitch_speed_notch3_hz)
#define GIMBAL_TEST_PITCH_SPEED_NOTCH3_Q (Params::gimbal_pitch_speed_notch3_q)
// v20：pitch 位置环纠偏输出（Target_Omega）陷波器（0 = 关闭）。
// pitch 位置反馈不过速度反馈陷波；提高 K 并缩短角度滤波后，11.5 Hz 模态在
// 位置→速度指令路径上的环路增益会超过 1，必须单独在角度输出路径衰减。
#define GIMBAL_TEST_PITCH_ANGLE_OUT_NOTCH_HZ (Params::gimbal_pitch_angle_out_notch_hz)
#define GIMBAL_TEST_PITCH_ANGLE_OUT_NOTCH_Q (Params::gimbal_pitch_angle_out_notch_q)
// v15：yaw 速度反馈陷波器（0 = 关闭；中心频率/品质因数随机械装配调整）。
#define GIMBAL_TEST_YAW_SPEED_NOTCH_HZ (Params::gimbal_yaw_speed_notch_hz)
#define GIMBAL_TEST_YAW_SPEED_NOTCH_Q (Params::gimbal_yaw_speed_notch_q)
// v16：yaw 第二级速度反馈陷波器（串联在第一级之后，0 = 关闭）。
// v15 实车 trace 读到两个转子侧模态簇（38.5~40.8 Hz 与 55~67 Hz），单个 46 Hz 陷波
// 对两簇分别只压约 4 dB / 1 dB，故改为 41 Hz + 62 Hz 两级并联覆盖。
#define GIMBAL_TEST_YAW_SPEED_NOTCH2_HZ (Params::gimbal_yaw_speed_notch2_hz)
#define GIMBAL_TEST_YAW_SPEED_NOTCH2_Q (Params::gimbal_yaw_speed_notch2_q)
// v20：yaw 第三级速度反馈陷波器（串联在前两级之后，0 = 关闭）。
// 覆盖 65 Hz 转子侧模态，并与 33 Hz / 46.5 Hz 两级形成 25~80 Hz 连续宽覆盖。
#define GIMBAL_TEST_YAW_SPEED_NOTCH3_HZ (Params::gimbal_yaw_speed_notch3_hz)
#define GIMBAL_TEST_YAW_SPEED_NOTCH3_Q (Params::gimbal_yaw_speed_notch3_q)
// v17：yaw 位置环纠偏输出（Target_Omega，两级低通之后）的陷波器（0 = 关闭）。
// 位置环用真实编码器角反馈，不经速度反馈陷波；刚度提高后结构模态在位置→电流
// 路径上的环路增益会抬高，这里只衰减模态频段，避免位置环自己激起 30~60 Hz 振荡。
#define GIMBAL_TEST_YAW_ANGLE_OUT_NOTCH_HZ (Params::gimbal_yaw_angle_out_notch_hz)
#define GIMBAL_TEST_YAW_ANGLE_OUT_NOTCH_Q (Params::gimbal_yaw_angle_out_notch_q)
// 零目标反向制动的最高介入速度, rad/s：超过它就不再介入。
#define GIMBAL_TEST_ZERO_BRAKE_MAX_OMEGA (Params::gimbal_zero_brake_max_omega)

// 速度环总电流权限, A。
#define GIMBAL_TEST_PITCH_SPEED_CORRECTION_MAX (Params::gimbal_pitch_speed_correction_max)

// 速度环 PID 自身的输出限幅, A。
#define GIMBAL_TEST_YAW_SPEED_PID_OUT_MAX (Params::gimbal_yaw_speed_pid_out_max)
#define GIMBAL_TEST_PITCH_SPEED_PID_OUT_MAX (Params::gimbal_pitch_speed_pid_out_max)

// 积分上限, A。必须小于 PID 输出限幅。
#define GIMBAL_TEST_SPEED_I_OUT_MAX (Params::gimbal_speed_i_out_max)

// 按实测拖曳曲线的电流前馈（按轴）
#define GIMBAL_TEST_YAW_SPEED_FF_BASE (Params::gimbal_yaw_speed_ff_base)
#define GIMBAL_TEST_YAW_SPEED_FF_SLOPE (Params::gimbal_yaw_speed_ff_slope)
#define GIMBAL_TEST_PITCH_SPEED_FF_BASE (Params::gimbal_pitch_speed_ff_base)
#define GIMBAL_TEST_PITCH_SPEED_FF_SLOPE (Params::gimbal_pitch_speed_ff_slope)
// tanh 平滑的拐点, rad/s（编码器速度量化步长 0.077 rad/s）
#define GIMBAL_TEST_SPEED_FF_SMOOTH_OMEGA (Params::gimbal_speed_ff_smooth_omega)

// 角度环输出的限幅, rad/s。
#define GIMBAL_TEST_ANGLE_OMEGA_MAX (Params::gimbal_angle_omega_max)

// 回车头的到位死区, rad。
#define GIMBAL_TEST_YAW_HOME_BAND (Params::gimbal_yaw_home_band)
// 回车头斜坡的近目标减速带, rad。
#define GIMBAL_TEST_YAW_HOME_SLOW_BAND (Params::gimbal_yaw_home_slow_band)
// 上电回车头的斜坡速率, rad/s。
#define GIMBAL_TEST_YAW_HOME_RAMP_RATE (Params::gimbal_yaw_home_ramp_rate)
// B 键底盘对准云台的比例增益, rad/s per rad。
#define GIMBAL_TEST_CHASSIS_ALIGN_KP (Params::gimbal_chassis_align_kp)
// B 键底盘对准云台的到位死区, rad。
#define GIMBAL_TEST_CHASSIS_ALIGN_BAND (Params::gimbal_chassis_align_band)
// B 键底盘对准云台的减速角加速度, rad/s^2。
#define GIMBAL_TEST_CHASSIS_ALIGN_DECEL (Params::gimbal_chassis_align_decel)

// pitch 水平零位：枪管相对底盘水平时，pitch 电机单圈绝对编码器的读数, rad。
#define GIMBAL_TEST_PITCH_ABS_HOME_RAW (Params::gimbal_pitch_abs_home_raw)

// 角度环（位置环）增益, rad/s per rad（2026-12-25 第四轮：yaw/pitch 拆开，不能再共用）。
// pitch 激进增益会撞 39 Hz 结构模态自激，yaw 没有该问题，必须独立整定。
#define GIMBAL_TEST_YAW_ANGLE_KP (Params::gimbal_yaw_angle_kp)
#define GIMBAL_TEST_PITCH_ANGLE_KP (Params::gimbal_pitch_angle_kp)
// 位置环的小积分—— 消除重力残差/线缆/摩擦造成的静差。
// 残余的那点电流靠积分补齐，收敛速度 ≈ Ki / ANGLE_KP。
#define GIMBAL_TEST_YAW_ANGLE_KI (Params::gimbal_yaw_angle_ki)
#define GIMBAL_TEST_PITCH_ANGLE_KI (Params::gimbal_pitch_angle_ki)
#define GIMBAL_TEST_ANGLE_I_OUT_MAX (Params::gimbal_angle_i_out_max)  // rad/s，位置环积分输出限幅
// 位置环积分分离阈值, rad（0 = 关闭）：大误差/归位/受碰时清掉积分且不累积。
#define GIMBAL_TEST_YAW_ANGLE_I_SEPARATE (Params::gimbal_yaw_angle_i_separate)
#define GIMBAL_TEST_PITCH_ANGLE_I_SEPARATE (Params::gimbal_pitch_angle_i_separate)
// 静止积分泄放：|角度误差| < DEADBAND 且 |速度反馈| < SPEED 时积分按 DECAY(1/s) 衰减。
#define GIMBAL_TEST_ANGLE_I_REST_DEADBAND (Params::gimbal_angle_i_rest_deadband)
#define GIMBAL_TEST_ANGLE_I_REST_SPEED (Params::gimbal_angle_i_rest_speed)
#define GIMBAL_TEST_ANGLE_I_REST_DECAY (Params::gimbal_angle_i_rest_decay)
// 位置积分反向泄放速率, rad/s per s（两轴共用；0 = 关闭）
#define GIMBAL_TEST_ANGLE_I_REVERSE_BLEED_RATE (Params::gimbal_angle_i_reverse_bleed_rate)
// 位置积分反向泄放的最小反向误差门限, rad（两轴共用）
#define GIMBAL_TEST_ANGLE_I_REVERSE_BLEED_MIN_ERR (Params::gimbal_angle_i_reverse_bleed_min_err)
// 归位/复位整定用的积分增益：位置误差还没进带内时用它，快一倍。
#define GIMBAL_TEST_ANGLE_KI_BOOST (Params::gimbal_angle_ki_boost)
// 归位整段用的位置环比例增益, rad/s per rad。
#define GIMBAL_TEST_PITCH_HOME_ANGLE_KP (Params::gimbal_pitch_home_angle_kp)
// 归位整段用的速度环积分增益, A/(rad/s)。
#define GIMBAL_TEST_PITCH_HOME_SPEED_KI (Params::gimbal_pitch_home_speed_ki)
// 整定带：位置误差小于它就退回常规积分增益, rad。
#define GIMBAL_TEST_ANGLE_LEVEL_BAND (Params::gimbal_angle_level_band)
// pitch 位置环的阻尼（速度反馈）增益，无量纲。
#define GIMBAL_TEST_PITCH_ANGLE_DAMP (Params::gimbal_pitch_angle_damp)
// 位置环阻尼项的限幅, rad/s。
#define GIMBAL_TEST_PITCH_ANGLE_DAMP_MAX (Params::gimbal_pitch_angle_damp_max)
// yaw 位置环低速阻尼增益（作用于 速度反馈-前馈速度）及其限幅, rad/s。
#define GIMBAL_TEST_YAW_ANGLE_DAMP (Params::gimbal_yaw_angle_damp)
#define GIMBAL_TEST_YAW_ANGLE_DAMP_MAX (Params::gimbal_yaw_angle_damp_max)
// 阻尼增量的一阶低通时间常数, s。滤掉编码器量化噪声。
#define GIMBAL_TEST_ANGLE_DAMP_TAU (Params::gimbal_angle_damp_tau)

// 回正分级：距离超过 FAST_BAND 用 RECOVER_RATE 快速拉回，否则用 HOME_RATE。
#define GIMBAL_TEST_PITCH_HOME_FAST_BAND (Params::gimbal_pitch_home_fast_band)
#define GIMBAL_TEST_PITCH_HOME_RECOVER_RATE (Params::gimbal_pitch_home_recover_rate)

// 停机带, rad/s: 目标速度低于该值时按"停机"处理（撤流 + 清积分）。
#define GIMBAL_TEST_STOP_BAND (Params::gimbal_stop_band)

// 速度环的堵转冻结门限与计时, rad/s / 次。
#define GIMBAL_TEST_STUCK_OMEGA_LIMIT (Params::gimbal_stuck_omega_limit)  // rad/s，转子低于它算"没转"
#define GIMBAL_TEST_STUCK_TICKS ((uint32_t)Params::gimbal_stuck_ticks)  // 300 ms

// 堵转冻结的电流门槛, A。
#define GIMBAL_TEST_STUCK_FREEZE_CURRENT (Params::gimbal_stuck_freeze_current)  // A，总下发电流超过它才算真堵转

// 积分分离阈值, rad/s: 误差超过该值时积分清零，防止飞转时攒积分。
#define GIMBAL_TEST_SPEED_I_SEPARATE (Params::gimbal_speed_i_separate)

// 超速保护阈值, rad/s。
#define GIMBAL_TEST_OVERSPEED_LIMIT (Params::gimbal_overspeed_limit)

// 起动（静摩擦死区）补偿门槛, A：顶摩擦的电流补到这个值。
// 两轴分开标：yaw 轻载，pitch 带载还要顶重力，同一个值两头都不对。
#define GIMBAL_TEST_PITCH_BREAKAWAY_CURRENT (Params::gimbal_pitch_breakaway_current)
#define GIMBAL_TEST_YAW_BREAKAWAY_CURRENT (Params::gimbal_yaw_breakaway_current)
// 语义变更这个值现在是一次性破断电流，不是"随速度衰减的补偿量"。
#define GIMBAL_TEST_BREAKAWAY_TIMEOUT_TICKS ((uint32_t)Params::gimbal_breakaway_timeout_ticks)

// 云台故障位定义。
#define GIMBAL_TEST_FAULT_BREAKAWAY_TIMEOUT 0x01U
// bit1: 交付失配 —— 指令电流超过 DELIVERY_CHECK_CURRENT, 但电调反馈电流
#define GIMBAL_TEST_FAULT_DELIVERY_MISMATCH 0x02U
// bit2: 交付失效快速判据 —— 指令电流够大但电调反馈跟不上,
#define GIMBAL_TEST_FAULT_DELIVERY_FAST 0x04U

// 交付失配判据的三个门限。
#define GIMBAL_TEST_DELIVERY_CHECK_CURRENT (Params::gimbal_delivery_check_current)
// 反馈电流必须达到指令的这个比例才算交付。
#define GIMBAL_TEST_DELIVERY_CHECK_RATIO (Params::gimbal_delivery_check_ratio)
// 持续时间，控制拍(1 kHz)。200 ms 足够滤掉上电瞬间与单帧异常。
#define GIMBAL_TEST_DELIVERY_CHECK_TICKS ((uint32_t)Params::gimbal_delivery_check_ticks)
// 交付失效的快速门限，控制拍(1 kHz)。20 ms。
#define GIMBAL_TEST_DELIVERY_FAST_TICKS ((uint32_t)Params::gimbal_delivery_fast_ticks)
// pitch 交付失效锁存后的自动重试冷却拍数, 1 ms 一拍。
#define GIMBAL_TEST_PITCH_DELIVERY_RETRY_TICKS ((uint32_t)Params::gimbal_pitch_delivery_retry_ticks)

// 编码器线数与单线弧度。
#define GIMBAL_TEST_ENCODER_LINES_PER_REV ((uint32_t)Params::gimbal_encoder_lines_per_rev)
#define GIMBAL_TEST_ENCODER_LINE_RAD \
    (6.28318531f / (float)GIMBAL_TEST_ENCODER_LINES_PER_REV)
#define GIMBAL_TEST_BREAKAWAY_ENC_WINDOW_TICKS ((uint32_t)Params::gimbal_breakaway_enc_window_ticks)
// 武装门限 = 1 线/窗口 = 0.07670 rad/s （转子 10 ms 内完全没动）
#define GIMBAL_TEST_BREAKAWAY_STUCK_OMEGA (Params::gimbal_breakaway_stuck_omega)
// 撤除门限 = 6 线/窗口 = 0.46022 rad/s （转子 10 ms 内动了 >= 6 线）
#define GIMBAL_TEST_BREAKAWAY_MOVING_OMEGA (Params::gimbal_breakaway_moving_omega)
// 破断撤除门限取需求的比例
#define GIMBAL_TEST_BREAKAWAY_RELEASE_RATIO (Params::gimbal_breakaway_release_ratio)
// 破断的撤除确认/重新武装冷却
#define GIMBAL_TEST_BREAKAWAY_RELEASE_TICKS ((uint32_t)Params::gimbal_breakaway_release_ticks)
#define GIMBAL_TEST_BREAKAWAY_REARM_COOLDOWN_TICKS ((uint32_t)Params::gimbal_breakaway_rearm_cooldown_ticks)
// 编译期校验：两个门限必须恰好等于整数线数（量化精确，不是"差不多"）。
static_assert((int)(GIMBAL_TEST_BREAKAWAY_STUCK_OMEGA * 0.010f /
                     GIMBAL_TEST_ENCODER_LINE_RAD + 0.5f) == 1,
              "breakaway arm threshold must be exactly 1 encoder line per window");
static_assert((int)(GIMBAL_TEST_BREAKAWAY_MOVING_OMEGA * 0.010f /
                     GIMBAL_TEST_ENCODER_LINE_RAD + 0.5f) == 6,
              "breakaway exit threshold must be exactly 6 encoder lines per window");
// 超速刹车：反向制动力矩的底值、比例增益与上限, A。
#define GIMBAL_TEST_OVERSPEED_BRAKE_BASE (Params::gimbal_overspeed_brake_base)
#define GIMBAL_TEST_OVERSPEED_BRAKE_GAIN (Params::gimbal_overspeed_brake_gain)
#define GIMBAL_TEST_OVERSPEED_BRAKE_CURRENT (Params::gimbal_overspeed_brake_current)
// 速度环抗积分饱和的"转子未起动"门限, rad/s。
#define GIMBAL_TEST_BREAKAWAY_RETRY_COOLDOWN_TICKS ((uint32_t)Params::gimbal_breakaway_retry_cooldown_ticks)
// 判定"有速度需求"的指令阈值, rad/s。
#define GIMBAL_TEST_BREAKAWAY_TRIGGER (Params::gimbal_breakaway_trigger)
// 破断超时判为卡死的电流门槛, A：电机没在硬顶就不算卡死。
#define GIMBAL_TEST_BREAKAWAY_FAULT_CURRENT (Params::gimbal_breakaway_fault_current)
// 堵转卸力：触发门槛（各轴速度环输出上限的比例）、卸力后的电流上限与判定拍数。
// v16：yaw 单独一档门槛。yaw 没有机械终点，锁角时手推/顶住要能把电流顶满保持
// （"推不动"），若沿用 0.9 会在硬顶 300 ms 后把电流卸到 0.2 A 变软，故 yaw 设为
// >1.0（等于关闭 yaw 的卸力）；pitch 仍用原 0.9 保护机械限位。
#define GIMBAL_TEST_STALL_RELAY_TRIGGER_RATIO (Params::gimbal_stall_relay_trigger_ratio)
#define GIMBAL_TEST_YAW_STALL_RELAY_TRIGGER_RATIO (Params::gimbal_yaw_stall_relay_trigger_ratio)
#define GIMBAL_TEST_STALL_RELAY_CURRENT (Params::gimbal_stall_relay_current)
#define GIMBAL_TEST_STALL_RELAY_TICKS ((uint32_t)Params::gimbal_stall_relay_ticks)
// 摇杆角速度斜坡, rad/s per s（pitch 用）。
#define GIMBAL_TEST_OMEGA_SLEW_RATE (Params::gimbal_omega_slew_rate)
// yaw 摇杆角速度斜坡, rad/s per s。
#define GIMBAL_TEST_YAW_OMEGA_SLEW_RATE (Params::gimbal_yaw_omega_slew_rate)
// v16：yaw 摇杆指令的一阶低通时间常数, s（0 = 关闭）。
// DR16 摇杆每帧给一步角速度（过死区那一拍 0→0.2 rad/s），轻推时直接成一拍阶跃；
// 6 ms 低通把每帧台阶抹成斜坡，同时满杆阶跃仍由 300 rad/s² 斜坡限制主导（几乎不变慢）。
#define GIMBAL_TEST_YAW_STICK_LPF_TAU (Params::gimbal_yaw_stick_lpf_tau)
// 电流指令的斜坡, A/s。
#define GIMBAL_TEST_CURRENT_SLEW_RATE (Params::gimbal_current_slew_rate)
// 速度环积分的反向泄放
#define GIMBAL_TEST_SPEED_I_REVERSE_DECAY_RATE (Params::gimbal_speed_i_reverse_decay_rate)  // A/s
// 速度环积分反向泄放的起效阈值, rad/s。
#define GIMBAL_TEST_SPEED_I_REVERSE_FREEZE (Params::gimbal_speed_i_reverse_freeze)  // rad/s

/**
 * 最优方案：惯量前馈 + 扩张状态观测器（ESO）
 * 2026-12-26 起按"保守档"启用：惯量前馈 gain=1.0（限幅 yaw 0.3 / pitch 0.2 A）、
 * ESO enable=1（yaw 15 / pitch 20 rad/s、gain 0.5、补偿限幅 0.25 N·m）。
 * 参数全在 params.yaml；把 *_inertia_ff_gain / *_eso_enable 改回 0 即回退到未启用行为。
 * J 尚未带载辨识（台架入口 X+START+Q/E，见 gimbal_sim/BENCH_6020.md）。
 */
// GM6020 力矩常数, N·m/A
#define GIMBAL_TEST_MOTOR_KT (Params::gimbal_motor_kt)
// yaw / pitch 转动惯量, kg·m^2（实测值）
#define GIMBAL_TEST_YAW_INERTIA (Params::gimbal_yaw_inertia)
#define GIMBAL_TEST_PITCH_INERTIA (Params::gimbal_pitch_inertia)
// 参考角加速度前馈增益（0 = 关）
#define GIMBAL_TEST_YAW_INERTIA_FF_GAIN (Params::gimbal_yaw_inertia_ff_gain)
#define GIMBAL_TEST_PITCH_INERTIA_FF_GAIN (Params::gimbal_pitch_inertia_ff_gain)
// 惯量前馈电流限幅, A
#define GIMBAL_TEST_YAW_INERTIA_FF_MAX (Params::gimbal_yaw_inertia_ff_max)
#define GIMBAL_TEST_PITCH_INERTIA_FF_MAX (Params::gimbal_pitch_inertia_ff_max)
// 参考角加速度低通时间常数, s
#define GIMBAL_TEST_INERTIA_FF_FILTER_TAU (Params::gimbal_inertia_ff_filter_tau)
// ESO 开关（1 = 开）
#define GIMBAL_TEST_YAW_ESO_ENABLE (Params::gimbal_yaw_eso_enable)
#define GIMBAL_TEST_PITCH_ESO_ENABLE (Params::gimbal_pitch_eso_enable)
// ESO 观测带宽, rad/s
#define GIMBAL_TEST_YAW_ESO_BANDWIDTH (Params::gimbal_yaw_eso_bandwidth)
#define GIMBAL_TEST_PITCH_ESO_BANDWIDTH (Params::gimbal_pitch_eso_bandwidth)
// ESO 补偿比例 / 扰动限幅 (N·m) / 补偿限幅 (N·m) / 补偿斜率 (N·m/s) / 摩擦平滑速度 (rad/s)
#define GIMBAL_TEST_ESO_GAIN (Params::gimbal_eso_gain)
#define GIMBAL_TEST_ESO_DISTURB_LIMIT (Params::gimbal_eso_disturb_limit)
#define GIMBAL_TEST_ESO_COMP_LIMIT (Params::gimbal_eso_comp_limit)
#define GIMBAL_TEST_ESO_COMP_SLEW (Params::gimbal_eso_comp_slew)
#define GIMBAL_TEST_ESO_FRICTION_VC (Params::gimbal_eso_friction_vc)

// ── 云台头 DM-IMU-L1（CAN1 0x2C，角速度 500 Hz）新方案参数 ──────────
// 速度环反馈接入掩码：bit0=yaw，bit1=pitch，0=只读不改控制（默认）。
#define GIMBAL_TEST_IMU_SPEED_FEEDBACK_MASK ((uint32_t)Params::gimbal_imu_speed_feedback_mask)
// 陀螺反馈与编码器反馈的混合比例：0=纯编码器，1=纯陀螺。
#define GIMBAL_TEST_IMU_SPEED_FEEDBACK_BLEND (Params::gimbal_imu_speed_feedback_blend)
// 混合比例变化率, 1/s（接入/退出时平滑过渡）。
#define GIMBAL_TEST_IMU_BLEND_RAMP_RATE (Params::gimbal_imu_blend_ramp_rate)
// 陀螺角速度一阶低通时间常数, s。
#define GIMBAL_TEST_IMU_RATE_LPF_TAU (Params::gimbal_imu_rate_lpf_tau)
// 陀螺帧超时判据, ms。
#define GIMBAL_TEST_IMU_TIMEOUT_MS ((uint32_t)Params::gimbal_imu_timeout_ms)
// 陀螺量程, dps。
#define GIMBAL_TEST_IMU_GYRO_FS_DPS (Params::gimbal_imu_gyro_fs_dps)
// 投影符号校准（+1/-1）。
#define GIMBAL_TEST_IMU_YAW_SIGN (Params::gimbal_imu_yaw_sign)
#define GIMBAL_TEST_IMU_PITCH_SIGN (Params::gimbal_imu_pitch_sign)
// 相对角速度是否扣除底盘角速度（1=扣，需 BMI088 世界系有效；0=不扣，仅静止台架）。
#define GIMBAL_TEST_IMU_CHASSIS_RATE_COMP_ENABLE ((uint32_t)Params::gimbal_imu_chassis_rate_comp_enable)

#endif
