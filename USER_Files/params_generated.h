// 这个文件由 gen_params.py 从 params.yaml 生成，不要手改。
// 改参数请去改 yaml，然后重新编译。

#ifndef PARAMS_GENERATED_H
#define PARAMS_GENERATED_H

namespace Params
{
    // 圆周率, 仅用于计算下面的 constexpr 表达式；单精度与原工程 PI 宏一致。
    constexpr float kPi = 3.14159265358979323846f;
    // ── motor ──
    constexpr float motor_c620_power_k0[4] = {0.0171687401695532f, 0.0171687401695532f, 0.0171687401695532f, 0.0171687401695532f};  // 功率模型系数按电机分开，c620 列表顺序 = [右后, 左后, 左前, 右前]（同 Motor_Wheel[0..3]）
    constexpr float motor_c620_power_k1[4] = {4.319062337601348e-05f, 4.319062337601348e-05f, 4.319062337601348e-05f, 4.319062337601348e-05f};  // 功率模型 k1, W/(rad/s)^2
    constexpr float motor_c620_power_k2[4] = {0.12785662198126574f, 0.12785662198126574f, 0.12785662198126574f, 0.12785662198126574f};  // 功率模型 k2, W/A^2
    constexpr float motor_c620_power_a[4] = {1.598658371452403f, 1.598658371452403f, 1.598658371452403f, 1.598658371452403f};  // 功率模型常数项, W
    constexpr float motor_c620_current_max = 20.0f;  // C620 电流权限, A（必须与输出编码满量程一致）
    constexpr float motor_gm6020_power_k0[2] = {0.813f, 0.813f};  // gm6020 列表顺序 = [yaw, pitch]
    constexpr float motor_gm6020_power_k1[2] = {-0.0005f, -0.0005f};  // 功率模型 k1（直驱）, W/(rad/s)^2
    constexpr float motor_gm6020_power_k2[2] = {6.0021f, 6.0021f};  // 功率模型 k2（直驱）, W/A^2
    constexpr float motor_gm6020_power_a[2] = {1.3715f, 1.3715f};  // 功率模型常数项（直驱）, W

    // ── chassis ──
    constexpr float chassis_power_limit_max = 120.0f;  // 底盘功率上限, W（裁判系统在线时以其下发值为准）
    constexpr float chassis_wheel_resistance_omega_threshold = 1.0f;  // 摩擦阻力连续化的角速度阈值, rad/s
    constexpr float chassis_torque_constant = 0.3f;  // M3508 输出力矩常数, N·m/A: 输出力矩 = 电流 × 0.3, 所以电流 = 力矩 / 0.3。
    constexpr float chassis_wheel_pid_kp[4] = {0.15f, 0.15f, 0.15f, 0.15f};  // 四轮轮速 PID 比例增益, N·m/(rad/s); 顺序=右后/左后/左前/右前
    constexpr float chassis_wheel_pid_ki[4] = {0.12f, 0.12f, 0.12f, 0.12f};  // 四轮轮速 PID 积分增益, N·m/(rad/s·s); 顺序=右后/左后/左前/右前
    constexpr float chassis_wheel_pid_kd[4] = {0.0f, 0.0f, 0.0f, 0.0f};  // 四轮轮速 PID 微分增益, N·m/(rad/s²); 顺序=右后/左后/左前/右前
    constexpr float chassis_wheel_pid_feedforward[4] = {0.0f, 0.0f, 0.0f, 0.0f};  // 四轮轮速 PID 目标变化前馈增益; 顺序=右后/左后/左前/右前
    constexpr float chassis_wheel_pid_i_out_max[4] = {0.9f, 0.9f, 0.9f, 0.9f};  // 四轮轮速 PID 积分项输出上限, N·m; 顺序=右后/左后/左前/右前
    constexpr float chassis_wheel_pid_out_max[4] = {6.0f, 6.0f, 6.0f, 6.0f};  // 四轮轮速 PID 总输出上限, N·m; 顺序=右后/左后/左前/右前
    constexpr float chassis_wheel_pid_d_t[4] = {0.002f, 0.002f, 0.002f, 0.002f};  // 四轮轮速 PID 计算周期, s; 顺序=右后/左后/左前/右前
    constexpr float chassis_wheel_pid_dead_zone[4] = {0.0f, 0.0f, 0.0f, 0.0f};  // 四轮轮速 PID 误差死区, rad/s; 顺序=右后/左后/左前/右前
    constexpr bool chassis_wheel_pid_anti_windup[4] = {true, true, true, true};  // 四轮轮速 PID 条件积分抗饱和开关; 顺序=右后/左后/左前/右前
    constexpr float chassis_yaw_rate_loop_kp = 0.4f;  // 轮端力矩修正 N·m / (rad/s)
    constexpr float chassis_yaw_rate_loop_ki = 0.3f;  // N·m / (rad/s·s)
    constexpr float chassis_yaw_rate_loop_kd = 0.0f;  // 暂不使用 D
    constexpr float chassis_yaw_rate_loop_i_out_max = 0.5f;  // 积分项输出上限, N·m/轮
    constexpr float chassis_yaw_rate_loop_out_max = 6.0f;  // 外环总输出上限, N·m/轮（与轮速环/平动环统一）
    constexpr float chassis_yaw_rate_loop_deadband = 0.03f;  // 刹停分支横摆环输出死区, rad/s；低于它不输出并清积分
    constexpr float chassis_straight_heading_kp = 2.0f;  // 目标横摆角速度 / 航向误差, 1/s
    constexpr float chassis_straight_heading_rate_max = 0.4f;  // 航向保持生成的目标角速度限幅, rad/s
    constexpr int chassis_straight_heading_stop_hold_ticks = 1000;  // 停稳后保留航向参考的拍数(2ms/拍)；1000=2s，快速反向在此窗口内沿用原直线
    constexpr float chassis_stop_brake_straight_heading_min_omega = 1000.0f;  // 刹车中停用“按旧航向硬拧车头”的角速度目标，只做横摆阻尼
    constexpr float chassis_straight_yaw_kp = 0.85f;  // 轮端力矩修正 N·m / (rad/s)
    constexpr float chassis_straight_yaw_ki = 0.3f;  // N·m / (rad/s·s)
    constexpr float chassis_stop_brake_straight_yaw_kp = 0.8f;  // 纯平移刹停横摆环 P, 轮端力矩 N·m/(rad/s)/轮
    constexpr float chassis_stop_brake_straight_yaw_ki = 0.3f;  // 纯平移刹停横摆环 I, N·m/(rad/s·s)/轮
    constexpr float chassis_stop_brake_straight_yaw_current_max = 2.0f;  // 纯平移刹停每轮横摆修正电流限幅, A
    constexpr float chassis_stop_brake_straight_yaw_headroom = 1.5f;  // 纯平移刹停横摆修正额外电流余量, A/轮
    constexpr float chassis_translation_loop_kp = 50.0f;  // 整车广义力 N / (m/s)
    constexpr float chassis_translation_loop_ki = 30.0f;  // 整车广义力 N / (m/s·s)
    constexpr float chassis_translation_loop_kd = 0.0f;  // 暂不使用 D
    constexpr float chassis_translation_loop_i_out_max = 2.0f;  // 每个平动轴积分输出上限, N
    constexpr float chassis_translation_loop_out_max = 6.0f;  // 每个平动轴总输出上限, N（与轮速环/角速度环统一）
    constexpr float chassis_spin_translation_trim_kp = 0.8f;  // 速度修正量 (m/s) / 操作系速度误差 (m/s)
    constexpr float chassis_spin_translation_trim_ki = 4.0f;  // 速度修正量 (m/s) / (m/s·s)
    constexpr float chassis_spin_translation_trim_i_out_max = 0.15f;  // 速度修正积分项上限, m/s
    constexpr float chassis_spin_translation_trim_out_max = 0.4f;  // 速度修正量每轴总上限, m/s
    constexpr float chassis_outer_loop_d_t = 0.002f;  // 外环计算周期, s
    constexpr bool chassis_outer_loop_anti_windup = true;  // 外环条件积分抗饱和
    constexpr float chassis_gearbox_rate = (3591.0f / 187.0f);  // 轮向电机减速比
    constexpr float chassis_wheel_radius = 0.076f;  // 轮组半径, m
    constexpr float chassis_wheel_to_core_distance[4] = {0.35f, 0.35f, 0.35f, 0.35f};  // 四轮轮心到底盘中心的距离列表, m; 顺序 wheel[0..3]=右后/左后/左前/右前
    constexpr float chassis_center_height = 0.15f;  // 底盘重心高度, m（几何量, 不是轮心高度）
    constexpr float chassis_mass = 10.0f;  // ── 底盘斜坡重力前馈 ──
    constexpr float chassis_gravity_acceleration = 9.80665f;  // 重力加速度, m/s²
    constexpr float chassis_gravity_comp_scale = 0.0f;  // 前馈比例, 1.0 = 按 mass*g*sin(坡角)全补; 当前无坡道需求, 置 0 关闭备用功能,
    constexpr float chassis_gravity_comp_sign = 1.0f;  // 前馈方向符号, +1 / -1（若实车表现为往坡下加速, 先改成 -1 验证安装轴向）
    constexpr float chassis_gravity_comp_force_max = 40.0f;  // 补偿总力上限, N（防姿态角异常时猛冲）
    constexpr float chassis_gravity_comp_deadband = 0.015f;  // 坡度死区, 无量纲（水平面附近 sinθ 很小时不补, 防 pitch/roll 零偏造成平路自走）
    constexpr float chassis_wheel_position_angle[4] = {((7.0f * kPi) / 4.0f), ((5.0f * kPi) / 4.0f), ((3.0f * kPi) / 4.0f), (kPi / 4.0f)};  // 四轮位置角, rad; 顺序=右后/左后/左前/右前
    constexpr float chassis_wheel_azimuth[4] = {(kPi / 4.0f), ((7.0f * kPi) / 4.0f), ((5.0f * kPi) / 4.0f), ((3.0f * kPi) / 4.0f)};  // 四轮有效推力方向角, rad; 顺序=右后/左后/左前/右前
    constexpr float chassis_stop_omega_deadband = 0.3f;  // 四轮都低于它就判定车没动, rad/s（正解速度强制为 0）
    constexpr float chassis_stop_brake_gain = 4.0f;  // 刹停增益, A/(rad/s)
    constexpr float chassis_stop_brake_current_max = 3.5f;  // 旋转/混合轮速制动电流上限, A（不变）
    constexpr float chassis_stop_brake_total_current_max = 3.5f;  // 旋转/混合刹停分支每轮总电流上限, A；0 = 不额外限制
    constexpr float chassis_stop_brake_omega_deadband = 0.15f;  // 轮速制动渐退门限, rad/s；同时是停稳确认的轮速门限（四轮最大轮速低于它才计入静止）
    constexpr float chassis_stop_brake_yaw_rate_deadband = 0.05f;  // 停稳确认的 AHRS 横摆角速度门限, rad/s
    constexpr int chassis_stop_brake_hold_ticks = 50;  // 轮速与横摆同时低于门限并连续保持这么多拍（2 ms 一拍）才释放电流；0 = 不自动释放
    constexpr float chassis_stop_brake_current_step = 2.0f;  // 刹停分支的电流指令变化率上限, A/2ms；松杆咬合更快
    constexpr float chassis_stop_brake_translation_gain = 6.0f;  // 纯平移刹停增益, A/(rad/s)
    constexpr float chassis_stop_brake_translation_current_max = 6.0f;  // 纯平移轮速制动/单轮总电流基座上限, A；完整抱死会滑得更远，不再盲目加高
    constexpr float chassis_stop_brake_translation_fade_omega = 0.3f;  // 纯平移低速渐退起始轮速, rad/s；0.3 以上满增益，0.3→0.15 渐退（断流点更高，会先锁存）。
    constexpr float chassis_stop_brake_translation_cutoff_omega = 0.25f;  // 纯平移刹停到该轮速以下直接锁存断流，rad/s；此后不再施加反向电流或横摆电流。
    constexpr float chassis_stop_brake_rearm_omega = 0.8f;  // 停稳锁存后的重新开刹轮速门限, rad/s；外力把车推到这个轮速以上才重新抓地。
    constexpr bool chassis_stop_brake_abs_enable = true;  // 直线刹停防抱死开关
    constexpr float chassis_stop_brake_abs_ref_min_omega = 2.0f;  // 最高轮速低于此值不启用 ABS(交给原 0.15~0.3 渐退), rad/s
    constexpr float chassis_stop_brake_abs_full_ratio = 0.75f;  // 最低轮速 >= 最高轮速×此比例：不降额
    constexpr float chassis_stop_brake_abs_zero_ratio = 0.35f;  // 最低轮速 <= 最高轮速×此比例：降到最低保留比例
    constexpr float chassis_current_step_normal = 1.5f;  // 正常驱动分支的电流指令变化率上限, A/2ms。0.5 -> 1.5：从满正向电流换到满反向电流
    constexpr float chassis_ramp_step_lin_accel = 0.025f;  // 平动目标斜坡加速步长: 每2ms线速度最多增加量, m/s; 0.025/0.002=12.5 m/s²。
    constexpr float chassis_ramp_step_lin_decel = 0.12f;  // 平动目标斜坡减速步长: 每2ms线速度最多减少量, m/s; 0.12/0.002=60 m/s²。
    constexpr float chassis_ramp_step_ang_accel = 0.06f;  // 旋转目标斜坡加速步长: 每2ms角速度最多增加量, rad/s; 0.06/0.002=30 rad/s²。
    constexpr float chassis_ramp_step_ang_decel = 0.12f;  // 旋转目标斜坡减速步长: 每2ms角速度最多减少量, rad/s; 0.12/0.002=60 rad/s²。
    constexpr float chassis_dynamic_resistance[4] = {0.0f, 0.0f, 0.0f, 0.0f};  // 四个轮子的动摩擦电流, A（0 = 不补）。顺序同 wheel[0..3] = 右后/左后/左前/右前。

    // ── power_control ──
    constexpr float power_control_buffer_energy_target = 60.0f;  // 缓冲能量外环目标, J；2027 联盟赛规则缓冲能量上限 Q=60 J，也作为满能量目标。
    constexpr float power_control_energy_pid_kp = 2.0f;  // 能量外环比例增益, W/J；能量低于目标时降低允许功率上限给缓冲充电。
    constexpr float power_control_energy_pid_ki = 0.0f;  // 能量外环积分增益, W/(J·s)；目标在物理上限，初值置0防积分长期压低功率。
    constexpr float power_control_energy_pid_kd = 0.0f;  // 能量外环微分增益, W·s/J；缓冲能量是10Hz整数，初值不用D。
    constexpr float power_control_energy_pid_i_out_max = 0.0f;  // 能量外环积分项输出上限, W（Ki=0时不用）。
    constexpr float power_control_energy_pid_out_max = 30.0f;  // 能量外环修正幅值上限, W；限制最多从裁判功率上限中扣多少。
    constexpr float power_control_energy_pid_d_t = 0.1f;  // 能量外环周期, s；与裁判0x0202的10Hz更新一致。
    constexpr float power_control_energy_pid_dead_zone = 0.1f;  // 能量外环误差死区, J；过滤1J量化边界附近的抖动。
    constexpr bool power_control_energy_pid_anti_windup = true;  // 能量外环条件积分抗饱和开关。

    // ── gimbal ──
    constexpr float gimbal_yaw_current_sign = 1.0f;  // yaw 电流极性, +1 / -1
    constexpr float gimbal_pitch_current_sign = 1.0f;  // pitch 电流极性, +1 / -1
    constexpr float gimbal_yaw_current_max = 3.0f;  // 2026-12-29 第③步恢复正式限流：yaw 电机电流权限 2.0->3.0 A
    constexpr float gimbal_pitch_current_max = 1.8f;  // 2026-12-29 第③步恢复正式限流：pitch 电机电流权限 1.2->1.8 A
    constexpr float gimbal_encoder_omega_accel_limit = 200.0f;  // 慢速估计的加速度限幅, rad/s^2
    constexpr float gimbal_speed_fb_filter_tau = 0.008f;  // 慢速估计低通时间常数, s（两轴共用，只给破断/堵转判据用）
    constexpr int gimbal_speed_fb_fast_window_ticks = 3;  // 快速速度估计窗口拍数, 1 ms 一拍（两轴共用）
    constexpr float gimbal_speed_fb_fast_filter_tau = 0.003f;  // 快速速度估计低通时间常数, s（两轴共用）
    constexpr int gimbal_yaw_speed_lsq_window_ticks = 8;  // 2026-12-28 v19：6 -> 9。v18 实车 56.9 Hz 自激复盘：LSQ6+6 ms 低通在 56.9 Hz
    constexpr float gimbal_yaw_speed_fb_lpf_tau = 0.012f;  // 2026-12-28 v19：0.006 -> 0.007（v17 为 0.008）。比 v18 的 6 ms 加严，配合 LSQ9 把
    constexpr float gimbal_yaw_speed_fb_lpf2_tau = 0.0f;  // yaw 速度反馈第二级一阶低通时间常数, s（0 = 不启用第二级）。
    constexpr float gimbal_yaw_angle_out_lpf_tau = 0.0f;  // 2026-12-28 v19：0.004 -> 0.003。位置输出陷波保持关闭；缩短到 3 ms 使 4~6 Hz 位置环
    constexpr float gimbal_yaw_angle_out_notch_hz = 0.0f;  // yaw 位置环纠偏输出陷波中心频率, Hz（0 = 关闭；v17 新增）
    constexpr float gimbal_yaw_angle_out_notch_q = 1.7794f;  // yaw 位置环纠偏输出陷波品质因数（Q=0.7 → 33 Hz 处 -3 dB 带宽约 47 Hz）
    constexpr float gimbal_yaw_speed_notch_hz = 62.5f;  // 2026-12-28 v19：33 -> 36，Q 0.6 -> 1.0。与 70/Q0.7 组成 30~85 Hz 连续宽覆盖：
    constexpr float gimbal_yaw_speed_notch_q = 2.0f;  // 2026-12-28 v19：0.6 -> 1.0。36 Hz 处 -3 dB 带宽约 36 Hz（覆盖约 18~54 Hz）；
    constexpr float gimbal_yaw_speed_notch2_hz = 0.0f;  // 2026-12-28 v19：68 -> 70，Q 0.8 -> 0.7。v18 的 68/Q0.8 把 56.9 Hz 只压 -10.7 dB，
    constexpr float gimbal_yaw_speed_notch2_q = 1.1528f;  // 2026-12-28 v19：0.8 -> 0.7。70 Hz 处 -3 dB 带宽约 100 Hz（-3 dB 覆盖约 20~120 Hz），
    constexpr float gimbal_yaw_speed_notch3_hz = 0.0f;  // 2026-12-28 v20 新增：yaw 第三级速度反馈陷波中心频率, Hz（0 = 关闭）。
    constexpr float gimbal_yaw_speed_notch3_q = 0.8828f;  // 2026-12-28 v20 新增：yaw 第三级速度反馈陷波品质因数（Q=0.8828，带宽约 73.6 Hz）。
    constexpr float gimbal_chassis_yaw_rate_lpf_tau = 0.003f;  // 底盘航向角速度（世界系）低通时间常数, s（世界系 yaw 锁角前馈用）
    constexpr float gimbal_chassis_pitch_lpf_tau = 0.008f;  // 底盘俯仰角低通时间常数, s（旧版对 AHRS Angle_Pitch 滤波用）
    constexpr float gimbal_chassis_pitch_rate_lpf_tau = 0.004f;  // 底盘俯仰角速度低通时间常数, s（世界系 pitch 锁角前馈用）
    constexpr float gimbal_chassis_accel_lpf_tau = 0.012f;  // 底盘角加速度（由滤波后的角速度差分）低通时间常数, s（世界系惯性前馈用）
    constexpr float gimbal_chassis_yaw_accel_ff_gain = 1.0f;  // 世界系 yaw 底盘角加速度前馈增益（1 = 全量按 -J*alpha/kt 抵消惯性力矩，0 = 关闭）
    constexpr float gimbal_chassis_yaw_accel_ff_max = 1.6f;  // 世界系 yaw 底盘角加速度前馈电流限幅, A
    constexpr float gimbal_chassis_pitch_accel_ff_gain = 1.0f;  // 世界系 pitch 底盘角加速度前馈增益（1 = 全量按 +J*alpha/kt 抵消惯性力矩，0 = 关闭）
    constexpr float gimbal_chassis_pitch_accel_ff_max = 0.8f;  // 世界系 pitch 底盘角加速度前馈电流限幅, A
    constexpr int gimbal_yaw_world_hold_enable = 1;  // 世界系 yaw 锁角总开关（1 = 开，0 = 退回到相对底盘锁角）
    constexpr int gimbal_pitch_world_hold_enable = 1;  // 世界系 pitch 锁角总开关（1 = 开，0 = 退回到相对底盘水平锁角）
    constexpr int gimbal_pitch_speed_lsq_window_ticks = 12;  // 2026-12-28 v19：12 -> 24，恢复 v17 稳定组合。v18 实车（031625）pitch 先在 0~2.6 s
    constexpr float gimbal_pitch_speed_notch_hz = 0.0f;  // pitch 速度反馈陷波中心频率, Hz（0 = 关闭）。
    constexpr float gimbal_pitch_speed_notch_q = 1.66f;  // 2026-12-28 v19：1.2 -> 1.5，恢复 v17 的 20.5 Hz 常规带宽（-3 dB 约 14.8~28.5 Hz），
    constexpr float gimbal_pitch_speed_notch2_hz = 0.0f;  // 2026-12-28 v19：30 -> 11。v18 实车 031625 的 11.5/11.0/12.0/10.5 Hz 大极限环（0.32~0.45 rad、
    constexpr float gimbal_pitch_speed_notch2_q = 2.26f;  // 2026-12-28 v19：保持 Q=2.0，中心改到 11 Hz 后 -3 dB 带宽约 5.5 Hz（覆盖约 8.25~13.75 Hz），
    constexpr float gimbal_pitch_speed_notch3_hz = 0.0f;  // 2026-12-28 v20 终版：新增 pitch 第三级速度反馈陷波中心频率, Hz（0 = 关闭）。
    constexpr float gimbal_pitch_speed_notch3_q = 0.42f;  // 2026-12-28 v20 终版：Q=0.42（很宽的带阻，配合 1.0 ms 角度带限压住 42/97 Hz 模态路径）。
    constexpr float gimbal_pitch_angle_out_notch_hz = 0.0f;  // 2026-12-28 v20 终版：pitch 位置环纠偏输出陷波中心频率, Hz（0 = 关闭）。
    constexpr float gimbal_pitch_angle_out_notch_q = 1.44f;  // 2026-12-28 v20 终版：Q=1.44（-3 dB 约 7.5 Hz）。
    constexpr float gimbal_pitch_angle_fb_filter_tau = 0.004f;  // 2026-12-28 v19：0.011 -> 0.015，恢复 v17 稳定带。与 LSQ24 一起把 42/43.5 Hz 结构模态的
    constexpr float gimbal_pitch_min_angle = -0.6764855f;  // pitch 机械保护下限, rad（相对底盘水平, 水平=0, 抬头为正）
    constexpr float gimbal_pitch_max_angle = 0.6596117f;  // pitch 机械保护上限, rad（相对底盘水平, 抬头为正）
    constexpr float gimbal_pitch_op_min_angle = (-((30.0f * kPi) / 180.0f));  // pitch 操作窗口下限, rad; 直接写 -30deg 即相对底盘水平 -30°
    constexpr float gimbal_pitch_op_max_angle = ((30.0f * kPi) / 180.0f);  // pitch 操作窗口上限, rad; 直接写 30deg 即相对底盘水平 +30°
    constexpr float gimbal_pitch_recover_margin = 0.15f;  // 回正触发的迟滞带, rad
    constexpr float gimbal_pitch_limit_margin = 0.05f;  // pitch 限位的越界余量, rad
    constexpr float gimbal_pitch_limit_decel = 15.0f;  // 2027-01-01 P0：35->15，低增益速度环+反馈延迟下 35 刹不住，先保安全
    constexpr float gimbal_pitch_limit_ff_gain = 30.0f;  // 限位前馈的斜率, rad/s per rad
    constexpr float gimbal_pitch_home_angle = 0.003f;  // 上电/回正的目标 pitch 角, rad（水平0 + 0.003静差补偿）
    constexpr float gimbal_pitch_home_band = 0.05f;  // 回正到位死区, rad
    constexpr float gimbal_pitch_home_rate = 0.8f;  // 回正速度, rad/s
    constexpr float gimbal_pitch_home_slow_band = 0.15f;  // 回正斜坡的近目标减速带, rad
    constexpr float gimbal_pitch_home_tail_band = 0.02f;  // 2027-01-01 Step5f：0.005->0.02，静摩擦残差 ~0.014 rad 导致尾段等到 2.5s 超时
    constexpr int gimbal_pitch_home_tail_ticks = 200;  // 回正尾段稳停连续满足拍数, 1 ms 一拍（角误差在 tail_band 内且速度≤settle_omega 连续保持即判定到位）
    constexpr float gimbal_pitch_home_settle_omega = 0.06f;  // 回正尾段稳停判定用的速度门限, rad/s
    constexpr int gimbal_pitch_home_tail_timeout_ticks = 2500;  // 回正尾段最长等待拍数, 1 ms 一拍
    constexpr float gimbal_pitch_home_ramp_rate = 1.5f;  // 上电回正斜坡速率, rad/s
    constexpr float gimbal_pitch_reset_ramp_rate = 2.2f;  // B 键复位斜坡速率, rad/s
    constexpr float gimbal_pitch_home_angle_kp = 8.0f;  // 归位整段的位置环比例增益, rad/s per rad
    constexpr float gimbal_pitch_home_speed_ki = 0.4f;  // 归位整段速度环积分增益, A/(rad/s)（仅 pitch 归位整段生效, 结束后切回 speed_ki）
    constexpr float gimbal_pitch_home_fast_band = 0.6f;  // 回正分级切换的角距离, rad
    constexpr float gimbal_pitch_home_recover_rate = 1.5f;  // 远距离回正的速度, rad/s
    constexpr int gimbal_pitch_home_cooldown_ticks = 300;  // 回正结束后的冷却拍数, 1 ms 一拍
    constexpr float gimbal_pitch_wall_recover_gain = 0.0f;  // 2027-01-01 Step5c：3.0->0（顶墙 4~5Hz 极限环排查，保留速度钳位与 decel15）
    constexpr float gimbal_pitch_wall_recover_max = 1.0f;  // 越界回拉的速度上限, rad/s
    constexpr float gimbal_yaw_angle_kp = 38.0f;  // 2026-12-29 第③步：12.0->26.0（K=18.2）→ 2027-01-02 手感复调 30.0（K=21.0）→ 第6步 34.0（K=23.8）→ 第9步 38.0（K=26.6）
    constexpr float gimbal_pitch_angle_kp = 20.0f;  // 2027-01-02 第13步：保留20.0（复测干净，K=8.0 A/rad，无振上限）
    constexpr float gimbal_angle_i_out_max = 2.5f;  // 角度环积分输出限幅, rad/s（两轴共用）
    constexpr float gimbal_yaw_angle_ki = 8.0f;  // yaw 位置环积分增益, rad/s per rad
    constexpr float gimbal_pitch_angle_ki = 8.0f;  // pitch 位置环积分增益, rad/s per rad
    constexpr float gimbal_yaw_angle_i_separate = 0.0f;  // yaw 位置环积分分离阈值, rad（0 = 关闭）
    constexpr float gimbal_pitch_angle_i_separate = 0.0f;  // pitch 位置环积分分离阈值, rad（0 = 关闭；|误差| >= 它时清掉积分且不积累，误差回带内再恢复）
    constexpr float gimbal_angle_i_rest_deadband = 0.004f;  // 位置环静止积分泄放门限, rad（两轴共用）：|误差| < 它且 |速度反馈| < angle_i_rest_speed 时，
    constexpr float gimbal_angle_i_rest_speed = 0.04f;  // 静止积分泄放的速度反馈门限, rad/s（两轴共用）
    constexpr float gimbal_angle_i_rest_decay = 0.3f;  // 静止积分泄放速率, 1/s（指数衰减时间常数 = 1/它）
    constexpr float gimbal_angle_i_reverse_bleed_rate = 10.0f;  // 位置积分反向泄放速率, rad/s per s（两轴共用；0 = 关闭）
    constexpr float gimbal_angle_i_reverse_bleed_min_err = 0.002f;  // 位置积分反向泄放的最小反向误差门限, rad（两轴共用；避开编码器 0.0008 rad 量化与测量噪声）
    constexpr float gimbal_angle_ki_boost = 8.0f;  // 归位整定用的角度环积分增益, rad/s per rad（pitch 归位用）
    constexpr float gimbal_angle_level_band = 0.02f;  // 退回常规积分增益的整定带, rad
    constexpr float gimbal_angle_omega_max = 4.0f;  // 角度环输出限幅, rad/s（两轴共用）
    constexpr float gimbal_pitch_angle_damp = 0.25f;  // 2027-01-01 Step4：0->0.25，角度环速度反馈阻尼，压阶跃过冲/0.5Hz~振铃
    constexpr float gimbal_pitch_angle_damp_max = 1.0f;  // 位置环阻尼项限幅, rad/s（pitch 用）
    constexpr float gimbal_yaw_angle_damp = 0.0f;  // 2026-12-27 v14：yaw 位置环低速阻尼增益（无量纲，作用于 速度反馈-前馈速度 增量）。
    constexpr float gimbal_yaw_angle_damp_max = 2.0f;  // yaw 位置环阻尼项限幅, rad/s
    constexpr float gimbal_angle_damp_tau = 0.006f;  // 2027-01-01 Step5d：0.025->0.006，减小阻尼项低通滞后，让 4~5Hz 处阻尼有效
    constexpr float gimbal_pitch_speed_kp = 0.4f;  // 2027-01-02 刚度复调：0.40 + angle_kp15.0，K=6.00
    constexpr float gimbal_yaw_speed_kp = 0.7f;  // 2026-12-29 第③步：0.45->0.70，与 yaw_angle_kp 26 配成 K=18.2 A/rad
    constexpr float gimbal_speed_ki = 0.4f;  // 速度环积分增益, A/(rad/s)（两轴共用）
    constexpr float gimbal_speed_i_out_max = 0.45f;  // 速度环积分限幅, A（两轴共用）
    constexpr float gimbal_speed_i_separate = 0.0f;  // 速度环积分分离阈值, rad/s（两轴共用，0 = 关闭）
    constexpr float gimbal_speed_i_reverse_decay_rate = 10.0f;  // 速度环积分的反向泄放速率, A/s（两轴共用）
    constexpr float gimbal_speed_i_reverse_freeze = 0.1f;  // 积分反向泄放的起效阈值, rad/s（两轴共用；判据是总速度目标 |位置环纠偏 + 前馈|）
    constexpr float gimbal_yaw_speed_pid_out_max = 2.0f;  // 2026-12-29 第③步：1.5->2.0 A，向正式 2.4 A 过渡，yaw_current_max 3.0 A 兜底
    constexpr float gimbal_pitch_speed_pid_out_max = 1.3f;  // 2026-12-29 第③步恢复正式限幅：0.9->1.3 A，pitch_current_max 1.8 A 兜底
    constexpr float gimbal_pitch_speed_correction_max = 2.0f;  // pitch 速度环总电流权限, A
    constexpr float gimbal_pitch_gravity_ff = 0.62f;  // pitch 重力补偿电流, A
    constexpr float gimbal_pitch_gravity_ff_max = 1.0f;  // pitch 重力补偿电流上限, A
    constexpr float gimbal_pitch_gravity_ff_sign = -1.0f;  // pitch 重力补偿符号, +1 / -1
    constexpr float gimbal_pitch_gravity_ff_angle_offset = 2.31f;  // pitch 重力模型 sin(俯仰角+偏置) 的相位偏置, rad（已按水平0坐标折算）
    constexpr float gimbal_yaw_speed_ff_base = 0.44f;  // yaw 前馈底值, A
    constexpr float gimbal_yaw_speed_ff_slope = 0.0f;  // yaw 前馈斜率, A/(rad/s)
    constexpr float gimbal_pitch_speed_ff_base = 0.12f;  // pitch 前馈底值, A
    constexpr float gimbal_pitch_speed_ff_slope = 0.0f;  // pitch 前馈斜率, A/(rad/s)
    constexpr float gimbal_speed_ff_smooth_omega = 0.12f;  // 前馈 tanh 平滑的拐点, rad/s（两轴共用）
    constexpr float gimbal_motor_kt = 0.741f;  // GM6020 力矩常数 kt, N·m/A（手册标称；辨识与惯量前馈/ESO 换算共用）
    constexpr float gimbal_yaw_inertia = 0.039f;  // yaw 轴总转动惯量, kg·m^2（参考模型假设值，尚未带载台架辨识）
    constexpr float gimbal_pitch_inertia = 0.025f;  // pitch 轴总转动惯量, kg·m^2（同样是假设值，须带载辨识后写回）
    constexpr float gimbal_yaw_inertia_ff_gain = 0.0f;  // yaw 参考角加速度前馈增益（0 = 关；1 = 全量 J*alpha_ref/kt）
    constexpr float gimbal_pitch_inertia_ff_gain = 0.0f;  // pitch 参考角加速度前馈增益（0 = 关）
    constexpr float gimbal_yaw_inertia_ff_max = 1.2f;  // yaw 惯量前馈电流限幅, A
    constexpr float gimbal_pitch_inertia_ff_max = 0.9f;  // pitch 惯量前馈电流限幅, A
    constexpr float gimbal_inertia_ff_filter_tau = 0.01f;  // 参考角加速度低通时间常数, s
    constexpr int gimbal_yaw_eso_enable = 0;  // yaw ESO 开关（1 = 开；默认 0 关，不改变现有整定行为）
    constexpr int gimbal_pitch_eso_enable = 0;  // pitch ESO 开关（1 = 开；默认 0 关）
    constexpr float gimbal_yaw_eso_bandwidth = 15.0f;  // yaw ESO 观测带宽, rad/s（仿真用 80；实车编码器延迟下建议 30~60 起步）
    constexpr float gimbal_pitch_eso_bandwidth = 20.0f;  // pitch ESO 观测带宽, rad/s（pitch 速度窗更长，暂同值，实测后再调）
    constexpr float gimbal_eso_gain = 0.5f;  // ESO 扰动补偿比例, 0~1（两轴共用）
    constexpr float gimbal_eso_disturb_limit = 1.0f;  // ESO 估计扰动限幅, N·m（两轴共用）
    constexpr float gimbal_eso_comp_limit = 0.25f;  // ESO 补偿力矩限幅, N·m（两轴共用）
    constexpr float gimbal_eso_comp_slew = 25.0f;  // ESO 补偿力矩变化率上限, N·m/s（两轴共用）
    constexpr float gimbal_eso_friction_vc = 0.04f;  // ESO 库仑摩擦 tanh 平滑速度, rad/s（两轴共用）
    constexpr float gimbal_yaw_heading_raw = 5.0851464f;  // 车头基准：枪口指向车头时的单圈绝对角, rad（0 = 未标定）
    constexpr float gimbal_yaw_home_band = 0.02f;  // 回车头的到位死区, rad
    constexpr float gimbal_yaw_home_slow_band = 0.2f;  // 回车头斜坡的近目标减速带, rad
    constexpr float gimbal_yaw_home_ramp_rate = 1.5f;  // 上电回车头的斜坡速率, rad/s
    constexpr float gimbal_chassis_align_kp = 10.0f;  // B 键底盘对准云台的比例增益, rad/s per rad
    constexpr float gimbal_chassis_align_band = 0.02f;  // B 键底盘对准云台的到位死区, rad
    constexpr float gimbal_chassis_align_decel = 5.0f;  // B 键底盘对准云台的减速角加速度, rad/s^2
    constexpr float gimbal_yaw_zero_brake_gain = 0.4f;  // yaw 零目标反向制动增益, A/(rad/s)（松杆滑行时补阻尼力矩）
    constexpr float gimbal_yaw_zero_brake_current_max = 0.3f;  // yaw 零目标反向制动的电流上限, A（必须小于 yaw_current_max）
    constexpr float gimbal_zero_brake_max_omega = 0.85f;  // 零目标反向制动的最高介入速度, rad/s（两轴共用）
    constexpr float gimbal_pitch_abs_home_raw = 6.2586416f;  // 真实水平处的单圈绝对角, rad
    constexpr float gimbal_yaw_max_omega = 6.5f;  // yaw 摇杆给出的最大角速度, rad/s
    constexpr float gimbal_pitch_max_omega = 3.4f;  // pitch 摇杆给出的最大角速度, rad/s
    constexpr float gimbal_max_omega_total = 19.5f;  // 两轴总速度目标上限, rad/s（须大于 yaw_max_omega + gyro_comp_omega_max）
    constexpr float gimbal_gyro_comp_omega_max = 13.0f;  // 反向补偿在 yaw 总速度目标里能占的份额上限, rad/s（需覆盖小陀螺满速 4π）
    constexpr float gimbal_overspeed_limit = 20.0f;  // 超速保护阈值, rad/s（两轴共用）
    constexpr int gimbal_overspeed_persist_ticks = 30;  // 超速刹车连续命中拍数, 1 ms 一拍（两轴共用）
    constexpr float gimbal_pitch_breakaway_current = 0.18f;  // 静摩擦破断门槛, A（顶摩擦的电流补到这个值）
    constexpr float gimbal_yaw_breakaway_current = 0.2f;  // yaw 静摩擦破断门槛, A（顶摩擦的电流补到这个值）
    constexpr int gimbal_pitch_breakaway_enable = 0;  // pitch 静摩擦破断脉冲开关（1 = 开，0 = 关）
    constexpr int gimbal_yaw_breakaway_enable = 0;  // yaw 静摩擦破断脉冲开关（1 = 开，0 = 关）
    constexpr int gimbal_breakaway_timeout_ticks = 150;  // 破断电流的最长持续拍数, 1 ms 一拍
    constexpr int gimbal_breakaway_enc_window_ticks = 10;  // 破断检测的编码器窗口拍数, 1 ms 一拍
    constexpr float gimbal_breakaway_stuck_omega = 0.0767f;  // 破断武装门限, rad/s（必须等于 1 线/窗口）
    constexpr float gimbal_breakaway_moving_omega = 0.4602f;  // 破断撤除门限, rad/s（必须等于 6 线/窗口）
    constexpr float gimbal_breakaway_release_ratio = 0.5f;  // 破断撤除门限取需求的比例
    constexpr int gimbal_breakaway_release_ticks = 20;  // 破断撤除确认拍数, 1 ms 一拍
    constexpr int gimbal_breakaway_rearm_cooldown_ticks = 80;  // 破断重新武装的冷却拍数, 1 ms 一拍
    constexpr int gimbal_breakaway_retry_cooldown_ticks = 300;  // 破断超时后的重试冷却拍数, 1 ms 一拍
    constexpr float gimbal_breakaway_trigger = 0.2f;  // 判定有速度需求的指令阈值, rad/s
    constexpr float gimbal_breakaway_fault_current = 0.8f;  // 破断超时判为卡死的电流门槛, A
    constexpr float gimbal_stuck_omega_limit = 0.15f;  // 判定转子没转的角速度阈值, rad/s
    constexpr int gimbal_stuck_ticks = 300;  // 堵转判定的持续拍数, 1 ms 一拍
    constexpr float gimbal_stuck_freeze_current = 0.95f;  // 判定真堵转的电流门槛, A
    constexpr float gimbal_stall_relay_trigger_ratio = 1.1f;  // 堵转卸力的触发门槛, 各轴速度环输出上限的比例
    constexpr float gimbal_yaw_stall_relay_trigger_ratio = 1.1f;  // yaw 堵转卸力的触发门槛, 占 yaw 速度环输出上限的比例（> 1.0 = 永不触发）
    constexpr float gimbal_stall_relay_current = 0.2f;  // 堵转卸力后的电流上限, A
    constexpr int gimbal_stall_relay_ticks = 300;  // 堵转卸力的判定持续拍数, 1 ms 一拍
    constexpr float gimbal_delivery_check_current = 0.06f;  // 交付失配判据的指令电流门槛, A
    constexpr float gimbal_delivery_check_ratio = 0.2f;  // 反馈电流占指令电流的比例下限
    constexpr int gimbal_delivery_check_ticks = 200;  // 交付失配判定的持续拍数, 1 ms 一拍
    constexpr int gimbal_delivery_fast_ticks = 20;  // 交付失效快速判据的拍数, 1 ms 一拍
    constexpr int gimbal_pitch_delivery_retry_ticks = 200;  // pitch 交付失效锁存后的自动重试冷却拍数, 1 ms 一拍
    constexpr float gimbal_overspeed_brake_base = 0.2f;  // 超速制动的电流底值, A（两轴共用）
    constexpr float gimbal_overspeed_brake_gain = 0.03f;  // 超速制动的比例增益, A/(rad/s)（两轴共用）
    constexpr float gimbal_overspeed_brake_current = 0.65f;  // 超速制动的电流上限, A（两轴共用）
    constexpr float gimbal_gyro_gain = 1.0f;  // 陀螺反向补偿增益, 无量纲
    constexpr float gimbal_gyro_deadzone = 0.05f;  // 陀螺补偿死区, rad/s
    constexpr float gimbal_gyro_angle_int_ki = 0.8f;  // 反向补偿角度误差积分增益, rad/s per rad
    constexpr float gimbal_gyro_angle_int_max = 0.6f;  // 反向补偿角度误差积分上限, rad
    constexpr float gimbal_gyro_angle_int_decay = 2.0f;  // 角度误差积分的衰减速率, 1/s
    constexpr float gimbal_gyro_angle_int_err_max = 2.0f;  // 超过它就不累积误差积分, rad/s
    constexpr float gimbal_gyro_angle_int_slew = 1.5f;  // 角度误差积分的变化率上限, rad/s
    constexpr float gimbal_gyro_angle_int_contrib_max = 0.2f;  // 角度误差积分对补偿量的贡献上限, rad/s
    constexpr float gimbal_gyro_angle_int_leak = 0.05f;  // 角度误差积分的泄漏速率, 1/s
    constexpr float gimbal_gyro_max_comp_omega = 13.0f;  // 底盘 Z 角速度与反向补偿量自身的幅值上限, rad/s
    constexpr float gimbal_gyro_lpf_alpha = 0.25f;  // 陀螺补偿的一阶低通系数, 每周期
    constexpr float gimbal_gyro_comp_slew_rate = 100.0f;  // 陀螺补偿量的变化率上限, rad/s per s
    constexpr float gimbal_omega_slew_rate = 120.0f;  // 摇杆角速度的斜坡, rad/s per s（pitch 用）
    constexpr float gimbal_yaw_omega_slew_rate = 300.0f;  // yaw 摇杆角速度的斜坡, rad/s per s
    constexpr float gimbal_yaw_stick_lpf_tau = 0.006f;  // yaw 摇杆角速度指令进入斜坡前的一阶低通时间常数, s（0 = 关闭，直通）
    constexpr float gimbal_current_slew_rate = 1200.0f;  // 电流指令的斜坡, A/s
    constexpr float gimbal_stop_band = 0.1f;  // 停机带, rad/s（目标速度低于它就撤流并清积分）
    constexpr int gimbal_imu_speed_feedback_mask = 0;  // ── 云台头 DM-IMU-L1（CAN1 0x2C，主动上报角速度 500 Hz）──
    constexpr float gimbal_imu_speed_feedback_blend = 1.0f;  // 陀螺反馈与编码器反馈的混合比例：0 = 纯编码器，1 = 纯陀螺；速度环反馈 =
    constexpr float gimbal_imu_blend_ramp_rate = 2.0f;  // 接入/退出混合比例的变化率, 1/s（2.0 => 0.5 s 从 0 平滑过渡到 1，避免切换台阶）
    constexpr float gimbal_imu_rate_lpf_tau = 0.002f;  // 陀螺角速度一阶低通时间常数, s（0 = 不滤）
    constexpr int gimbal_imu_timeout_ms = 50;  // 陀螺帧超时判据, ms：超过这个帧龄视为离线，速度环自动回退编码器反馈
    constexpr float gimbal_imu_gyro_fs_dps = 2000.0f;  // DM-IMU-L1 陀螺量程, dps（必须与上位机配置一致；当前模块设为 ±2000 dps）
    constexpr float gimbal_imu_yaw_sign = 1.0f;  // 陀螺投影符号：yaw 世界系角速度方向校准（+1/-1）。
    constexpr float gimbal_imu_pitch_sign = 1.0f;  // 陀螺 pitch 投影符号（-gy 得抬头为正，再反号成 pitch 电机域）。
    constexpr float gimbal_imu_bias_x = 0.0f;  // 陀螺 X 轴零偏, rad/s（静态遥测均值）
    constexpr float gimbal_imu_bias_y = 0.0f;  // 陀螺 Y 轴零偏, rad/s（静态遥测均值）
    constexpr float gimbal_imu_bias_z = 0.0f;  // 陀螺 Z 轴零偏, rad/s（静态遥测均值）
    constexpr int gimbal_imu_chassis_rate_comp_enable = 1;  // 相对角速度换算是否扣除底盘角速度（1 = 扣 Posture 的底盘 yaw/pitch 角速度；
    constexpr int gimbal_encoder_lines_per_rev = 8192;  // 编码器线数（硬件常数，编译期校验用）

    // ── booster ──
    constexpr float booster_jam_driver_torque_threshold = 0.6f;  // 卡弹判据的电流阈值, A
    constexpr float booster_jam_driver_speed_threshold = 0.5f;  // 判定卡弹时允许的最大转速, rad/s（输出轴）
    constexpr float booster_jam_driver_position_stall_threshold = 0.03f;  // 位置无进展的判定阈值, rad
    constexpr int booster_jam_jamming_stall_time_threshold = 120;  // 位置无进展的判定时长, ms
    constexpr float booster_jam_jamming_target_omega_min = 1.0f;  // 卡弹判据里的速度目标下限, rad/s
    constexpr float booster_jam_driver_position_progress_threshold = 0.03f;  // 嫌疑期内允许的位置变化量, rad
    constexpr int booster_jam_jamming_suspect_time_threshold = 120;  // 卡弹判定的持续时长, ms
    constexpr int booster_jam_jamming_solving_time_threshold = 600;  // 卡弹回拨的最长持续时间（超时保护）, ms
    constexpr float booster_jam_driver_back_angle = (kPi / 4.0f);  // 卡弹处理时的回退角度, rad
    constexpr float booster_jam_driver_back_angle_tolerance = 0.03f;  // 卡弹回拨到位角度容差, rad（剩余角度进入该范围即认为回拨完成）
    constexpr float booster_jam_driver_back_omega_gain = 8.0f;  // 卡弹回拨速度增益, (rad/s)/rad（剩余角度 × 增益 = 回拨目标角速度，约 0.3 s 到位）
    constexpr float booster_ammo_num_per_round = 8.0f;  // 拨弹盘一圈的子弹数
    constexpr float booster_feeder_angle_kp = 4.0f;  // 拨盘角度环比例增益, rad/s per rad
    constexpr float booster_feeder_angle_out_max = 4.0f;  // 拨盘角度环输出限幅, rad/s
    constexpr float booster_feeder_speed_kp = 0.8f;  // 拨盘速度环比例增益, A/(rad/s)
    constexpr float booster_feeder_speed_ki = 2.0f;  // 拨盘速度环积分增益, A/(rad/s·s)。消除负载下的稳态转速跌落
    constexpr float booster_feeder_speed_i_out_max = 2.5f;  // 拨盘速度环积分输出限幅, A（重载连发时由积分承担平均负载，避免约 1.5% 射速静差）
    constexpr float booster_feeder_speed_out_max = 3.0f;  // 拨盘速度环输出限幅, A
    constexpr float booster_feeder_current_max = 3.0f;  // 拨盘电机电流权限, A
    constexpr float booster_feeder_max_omega = 40.0f;  // 拨盘失控保护阈值, rad/s（输出轴）
    constexpr float booster_feeder_overspeed_brake_current = 3.0f;  // 拨盘超速保护的反向制动电流, A
    constexpr float booster_feeder_shot_angle_tolerance = 0.01f;  // 单发到位角度容差, rad（输出轴）
    constexpr int booster_feeder_shot_timeout = 600;  // 单发超时, ms
    constexpr float booster_feeder_shot_cruise_omega = 5.0f;  // 单发的巡航速度, rad/s
    constexpr float booster_feeder_shot_accel = 45.0f;  // 单发起步段的加速度上限, rad/s^2
    constexpr float booster_feeder_shot_servo_tau = 0.048f;  // 速度环的等效时间常数, s
    constexpr float booster_feeder_shot_stop_omega = 0.4f;  // 减速到该转速以下这一发才算结束, rad/s
    constexpr float booster_target_ammo_shoot_frequency = 15.0f;  // 拨弹盘目标射速, 发/s（参考中科大 15 发/s）
    constexpr float booster_feeder_plan_max_omega = 14.0f;  // 速度规划的上限, rad/s（15 发/s 需 15*2π/8≈11.78 rad/s，留余量到 14）
    constexpr float booster_feeder_plan_accel = 300.0f;  // 速度规划的斜坡限制, rad/s^2
    constexpr int booster_feeder_continuous_max_durationms = 30000;  // 单次连发的最长时长, ms
    constexpr float booster_feeder_brake_omega = 0.6f;  // 停火时的制动速度目标, rad/s
    constexpr float booster_feeder_brake_stop_omega = 0.3f;  // 低于该转速判定已刹停, rad/s
    constexpr float booster_feeder_stall_boost_current = 1.5f;  // 堵转助推电流, A
    constexpr float booster_feeder_stall_boost_min_omega = 1.0f;  // 助推生效所需的最低速度目标, rad/s
    constexpr float booster_feeder_stall_advance_threshold = 0.03f;  // 位置推进判定阈值, rad
    constexpr int booster_feeder_stall_advance_timeout = 60;  // 位置无进展多久闩锁助推, ms
    constexpr int booster_feeder_stall_boost_max_duration = 300;  // 单次助推的最长时长, ms
    constexpr float booster_friction_omega = 700.0f;  // 摩擦轮目标角速度, rad/s（默认/比赛 700：最新间距下 750 弹速已超过 25 m/s；台架换挡仍可临时切）
    constexpr float booster_friction_omega_slew_rate = 500.0f;  // 摩擦轮目标转速的斜坡, rad/s^2（300→500：起步更快，配合 10 A 上限仍远未饱和）
    constexpr float booster_friction_speed_ff = 0.00026f;  // 摩擦轮速度环的电流前馈, A/(rad/s)（真实物理 A；= 旧 0.00013 × 2，修正 C620 标定后等价）
    constexpr float booster_friction_speed_ff_base = 0.07f;  // 拖曳曲线的库仑项, A（= 旧 0.035 × 2，真实物理 A）
    constexpr float booster_friction_accel_ff = 0.0028f;  // 加速度前馈增益, A/(rad/s^2)（= 旧 0.0014 × 2，真实物理 A）
    constexpr float booster_friction_speed_kp = 0.2f;  // 摩擦轮速度环比例增益, A/(rad/s)（真实物理 A；0.30 实测回弹过大，回调到 0.20）
    constexpr float booster_friction_speed_ki = 1.6f;  // 摩擦轮速度环积分增益, A/(rad/s·s)（真实物理 A；2.4 实测过冲时积分仍在推，回调到 1.6）
    constexpr float booster_friction_speed_i_separate = 0.0f;  // 摩擦轮速度环积分分离阈值, rad/s
    constexpr float booster_friction_speed_i_out_max = 1.5f;  // 摩擦轮速度环积分限幅, A（真实物理 A；3.0 时回弹阶段正向积分抵消刹车，回调到 1.5）
    constexpr float booster_friction_speed_out_max = 10.0f;  // 摩擦轮速度环输出限幅, A（真实物理 A；与电流硬上限一致，抗饱和判断才准确）
    constexpr float booster_friction_current_max = 10.0f;  // 摩擦轮电流硬上限, A（真实物理 A；M3508 额定连续 10 A，C620 最大持续 20 A，故取额定 10 A）
    constexpr float booster_friction_brake_gain = 0.04f;  // 摩擦轮主动制动增益, A per (rad/s)（真实物理 A；= 旧 0.02 × 2）
    constexpr float booster_friction_brake_current_max = 4.0f;  // 摩擦轮失能主动制动的电流上限, A（真实物理 A；= 旧 2.0 标称=4.0 物理）
    constexpr float booster_friction_brake_zero_omega = 1.0f;  // 摩擦轮主动制动的零速锁存阈值, rad/s
    constexpr float booster_friction_ready_tolerance = 0.05f;  // 摩擦轮就绪的转速允许偏差（目标转速的比例；0.25→0.05，避免升速途中就允许发射导致初速偏低）
    constexpr float booster_friction_breakaway_current = 1.1f;  // 静摩擦起动补偿电流, A（真实物理 A；= 旧 0.55 标称=1.1 物理；0 = 关闭）
    constexpr float booster_friction_breakaway_exit_omega = 4.0f;  // 起动补偿的速度退出阈值, rad/s
    constexpr float booster_friction_breakaway_rearm_omega = 1.5f;  // 起动补偿的重新武装阈值, rad/s
    constexpr int booster_friction_breakaway_timeout_ms = 120;  // 起动补偿的最长持续时间, ms
    constexpr float booster_friction_breakaway_attack_a_per_ms = 0.02f;  // 起动补偿的上升斜率, A/ms（真实物理 A；= 旧 0.01 × 2）
    constexpr float booster_friction_breakaway_release_a_per_ms = 0.1f;  // 起动补偿的下降斜率, A/ms（真实物理 A；= 旧 0.05 × 2）
    constexpr float booster_friction_breakaway_omega = 3.0f;  // 判定轮子已转起来的转速阈值, rad/s
    constexpr float booster_friction_overspeed_brake_gain = 0.012f;  // 超速比例刹车增益, A/(rad/s)（真实物理 A；= 旧 0.006 × 2）
    constexpr float booster_friction_overspeed_limit_factor = 1.35f;  // 超速阈值 = 该系数 x 目标转速
    constexpr float booster_friction_overspeed_brake_max = 1.2f;  // 超速制动的电流上限, A（真实物理 A；= 旧 0.6 标称=1.2 物理）
    constexpr float booster_friction_esc_fault_command_ma = 500.0f;  // ESC 故障判据的指令电流门槛, mA（真实物理 A 口径；500 mA）
    constexpr float booster_friction_esc_fault_feedback_ma = 100.0f;  // ESC 故障判据的反馈电流门槛, mA（真实物理 A 口径；= 旧 50 mA 显示值对应的 100 mA 物理）
    constexpr float booster_friction_esc_fault_omega = 1.0f;  // ESC 故障判据的转速门槛, rad/s
    constexpr int booster_friction_esc_fault_timeout_ms = 300;  // ESC 故障判据的持续时间, ms
    constexpr float booster_heat_limit_ceasefire_threshold = 60.0f;  // 热量到这条线就停火, 热量单位
    constexpr float booster_heat_limit_slowdown_threshold = 40.0f;  // 热量到这条线开始降频, 热量单位
    constexpr float booster_heat_limit_resume_threshold = 50.0f;  // 停火后的恢复线（迟滞）, 热量单位

    // ── interaction ──
    constexpr float interaction_chassis_velocity_max_normal = 3.2f;  // 底盘操作速度上限。正常模式 vs 超级电容加速模式（后者目前未启用）。
    constexpr float interaction_chassis_velocity_max_boost = 4.4f;  // 超级电容加速模式最大平移速度, m/s
    constexpr float interaction_chassis_omega_max_normal = 6.4f;  // 旋转按钮按下时的目标角速度幅值, rad/s。加速模式 5π≈15.708。
    constexpr float interaction_chassis_omega_max_boost = (5.0f * kPi);  // 超级电容加速模式最大自转角速度, rad/s
    constexpr float interaction_dr16_rocker_offset = 1024.0f;  // 手柄摇杆中点原始值
    constexpr float interaction_dr16_rocker_num = 660.0f;  // 手柄摇杆半行程刻度
    constexpr float interaction_dr16_rocker_dead_zone = 0.03f;  // 手柄摇杆死区, 0~1
    constexpr float interaction_dr16_rocker_yaw_resolution = (kPi / 1000.0f);  // 手柄 X 轴到 yaw 角速度的系数, rad/s per 计数
    constexpr float interaction_dr16_rocker_pitch_resolution = (kPi / 2000.0f);  // 手柄 Y 轴到 pitch 角速度的系数, rad/s per 计数
    constexpr float interaction_dr16_mouse_yaw_angle_resolution = 1.0f;  // 鼠标 X 轴到 yaw 角的系数, rad per 计数
    constexpr float interaction_dr16_mouse_pitch_angle_resolution = 0.6f;  // 鼠标 Y 轴到 pitch 角的系数, rad per 计数
    constexpr float interaction_dr16_mouse_friction_omega_resolution = 500.0f;  // 滚轮到摩擦轮转速的系数, rad/s per 计数
    constexpr float interaction_ahrs_chassis_omega_feedforward = 0.065f;  // 底盘 yaw 角速度前馈时间超前量, s（来自陀螺，0 = 关闭）。
    constexpr float interaction_chassis_omega_feedforward = 0.1f;  // 云台跟随底盘的前馈系数
    constexpr int interaction_restrict_enable_buffer_energy = 20;  // 缓冲能量低于它才允许重新开超容, J
    constexpr int interaction_restrict_disable_buffer_energy = 55;  // 缓冲能量高于它就断开超容, J
    constexpr float interaction_autoaiming_chassis_omega_feedforward = 0.016f;  // 自瞄时底盘跟随的前馈系数

    // ── camera_lever ──
    constexpr float camera_lever_yaw_axis_x = 0.0f;  // 底盘中心 → yaw 轴的水平偏移，车体系 x（向右为正），m
    constexpr float camera_lever_yaw_axis_y = 0.0f;  // 底盘中心 → yaw 轴的水平偏移，车体系 y（向前为正），m
    constexpr float camera_lever_pitch_axis_z = 0.0f;  // yaw 轴参考点 → pitch 轴中心的高度（向上为正），m
    constexpr float camera_lever_camera_x = 0.0f;  // pitch 轴中心 → 相机光心的 x 偏移（yaw 局部系，向右为正），m
    constexpr float camera_lever_camera_y = 0.0f;  // pitch 轴中心 → 相机光心的 y 偏移（pitch 水平零位的前向），m
    constexpr float camera_lever_camera_z = 0.0f;  // pitch 轴中心 → 相机光心的 z 偏移（pitch 水平零位的向上），m
}

#endif
