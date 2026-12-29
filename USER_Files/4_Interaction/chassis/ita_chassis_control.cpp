/**
 * @file    ita_chassis_control.cpp
 * @brief   底盘交互控制：功率管理、小陀螺/底盘对准云台、完整速度规划链
 * @author  yssickjgd (1345578933@qq.com)
 * @version 1.0
 *
 * @copyright USTC-RoboWalker (c) 2023-2024
 *
 * 和 ita_gimbal_control.cpp / ita_booster_control.cpp 平级：
 * 三者都是 Class_Robot 的成员函数实现，只是按部件拆到不同文件。
 * 底盘特有的逻辑（功率上限、超容补偿、小陀螺、B 键底盘对准云台、
 * 云台系<->底盘系速度换算）都收在这里。
 */
#include "../robot/ita_robot.h"
#include <math.h>

// 云台反向补偿是否已武装（=1 表示 IMU 在线且反向补偿在输出）。
extern volatile uint8_t Gimbal_Gyro_Compensation_Armed;

void Class_Robot::Chassis_Control()
{
    // 无 yaw 云台时用底盘自身陀螺：记录本次连续旋转开始时车头的世界航向角。
static float s_no_gimbal_spin_reference = 0.0f;
static bool s_no_gimbal_spin_reference_valid = false;
static float s_no_gimbal_spin_reference_offset = 0.0f;

    // 能量外环只修正在线时的功率上限；只有链路在线、可信且0x0201/0x0202都新鲜时才启用。
    static float s_chassis_power_limit_adjusted = Params::chassis_power_limit_max;
    static uint16_t s_energy_pid_divider = 0U;
    const bool referee_power_reliable =
        (Referee.Get_Status() == Referee_Status_ENABLE) &&
        (Referee.Get_Referee_Trust_Status() == Referee_Data_Status_ENABLE) &&
        (Referee.Get_Robot_Status_Ready() == Referee_Data_Status_ENABLE) &&
        (Referee.Get_Power_Heat_Ready() == Referee_Data_Status_ENABLE);

    if (referee_power_reliable)
    {
        // 外环按100ms运行，与裁判0x0202的10Hz更新一致；中间保持上次目标。
        if (s_energy_pid_divider == 0U)
        {
            const float referee_power_limit_max = Referee.Get_Self_Chassis_Power_Max();
            const float power_feedforward = (referee_power_limit_max >= 1.0f)
                                            ? referee_power_limit_max : 25.0f;
            // 标准PID误差=E目标-E当前：能量不足时Out为正，因此修正量取负号去压低功率目标。
            PID_Chassis_Energy.Set_Target(Params::power_control_buffer_energy_target);
            PID_Chassis_Energy.Set_Now(Referee.Get_Chassis_Energy_Buffer());
            PID_Chassis_Energy.TIM_Calculate_PeriodElapsedCallback();
            float energy_power_correction = -PID_Chassis_Energy.Get_Out();
            float adjusted_limit = power_feedforward + energy_power_correction;
            if (adjusted_limit < 0.0f) adjusted_limit = 0.0f;
            const float target_upper = power_feedforward + Params::power_control_energy_pid_out_max;
            if (adjusted_limit > target_upper) adjusted_limit = target_upper;
            s_chassis_power_limit_adjusted = adjusted_limit;
        }
        if (++s_energy_pid_divider >= 100U) s_energy_pid_divider = 0U;
    }
    else
    {
        // 无可靠裁判：关掉能量外环，底盘功率上限直接使用设定值120W。
        PID_Chassis_Energy.Set_Integral_Error(0.0f);
        s_energy_pid_divider = 0U;
        s_chassis_power_limit_adjusted = Params::chassis_power_limit_max;
    }
    // 该上限直接交给底盘：估计功率不超限就原样放行，超限才按比例缩放四轮电流。
    Chassis.Set_Power_Limit_Max(s_chassis_power_limit_adjusted);

    // 速度上限与加减速规划控制
    float tmp_chassis_velocity_max, tmp_chassis_omega_max;
    if (Supercap_Accelerate_Status == true)
    {
        tmp_chassis_velocity_max = Params::interaction_chassis_velocity_max_boost;
        tmp_chassis_omega_max = Params::interaction_chassis_omega_max_boost;
    }
    else
    {
        tmp_chassis_velocity_max = Params::interaction_chassis_velocity_max_normal;
        tmp_chassis_omega_max = Params::interaction_chassis_omega_max_normal;
    }

    // 判断遥控器状态是否正常，不在线或急停直接断控
    // 注意：DR16.Init() 仅挂句柄, Status 需要 Alive 收到一帧后才置 ENABLE;
    // 在收到第一帧之前 Get_Left_Switch() 默认返回 DOWN (= 0),
    // 会立刻把底盘断控，跟"4 电机能转"项目里的 60W 兜底冲突.
    // 调试模式：把 init_finished 加进来，启动 1s 内允许底盘跑 （摇杆值此时为 0, 实际速度 = 0）.
    if (init_finished == false)
    {
        // 上电前 1ms: 啥都不干
        Chassis_Align_Mode_Status = false;
        s_no_gimbal_spin_reference_valid = false;
        Chassis.Set_Chassis_Control_Type(Chassis_Control_Type_DISABLE);
        return;
    }
    if (DR16.Get_Status() == DR16_Status_DISABLE) //|| DR16.Get_Left_Switch() == DR16_Switch_Status_DOWN)
    {
        Chassis_Align_Mode_Status = false;
        s_no_gimbal_spin_reference_valid = false;
        Chassis.Set_Chassis_Control_Type(Chassis_Control_Type_DISABLE);
        return;
    }
    else
    {
        // 竞赛模式
        Chassis.Set_Chassis_Control_Type(Chassis_Control_Type_NORMAL);

        // 底盘速度期望值
        volatile float tmp_expect_direction_omega;
        // 遥控器摇杆值
        float dr16_left_x = DR16.Get_Left_X();
        float dr16_left_y = DR16.Get_Left_Y();
        // 排除死区
        dr16_left_x = Math_Abs(dr16_left_x) > DR16_Rocker_Dead_Zone ? dr16_left_x : 0.0f;
        dr16_left_y = Math_Abs(dr16_left_y) > DR16_Rocker_Dead_Zone ? dr16_left_y : 0.0f;

        // 摇杆控制
        // 车体坐标系按前进/左右平移定义，使用左摇杆 Y 作为前后、X 作为左右。
        tmp_expect_direction_omega = 0;

        // 小陀螺状态控制

        if (Chassis_Gyroscope_Mode_Status == Robot_Gyroscope_Type_CLOCKWISE)
        {
            tmp_expect_direction_omega -= tmp_chassis_omega_max;
        }
        else if (Chassis_Gyroscope_Mode_Status == Robot_Gyroscope_Type_COUNTERCLOCKWISE)
        {
            tmp_expect_direction_omega += tmp_chassis_omega_max;
        }

        // B 键底盘对准云台：云台保持世界系朝向，底盘按最近的转向把车头
        // 转到枪口方向（相对车头角 → 0）。只动角速度通道，平移不受影响。
        // 到位、摇杆一动、切小陀螺、云台基准没建立、超时都退出。
        {
            static uint16_t s_align_ticks = 0U;
            static bool s_align_prev = false;
            if (Chassis_Align_Mode_Status && !s_align_prev)
            {
                s_align_ticks = 0U;
            }
            s_align_prev = Chassis_Align_Mode_Status;
            if (Chassis_Align_Mode_Status)
            {
                const float heading = Math_Modulus_Normalization(
                    Gimbal.Get_Yaw_Heading_Angle(), 2.0f * PI);
                const bool align_cancel =
                    (Chassis_Gyroscope_Mode_Status != Robot_Gyroscope_Type_DISABLE) ||
                    (Gimbal.Get_Yaw_Heading_Ready() == 0U) ||
                    // 反向补偿未武装（IMU 未就绪/掉线）时 yaw 会跟着底盘转，
                    // 继续对准只会原地空转，立即取消。
                    (Gimbal_Gyro_Compensation_Armed != 1U) ||
                    (dr16_left_x != 0.0f) || (dr16_left_y != 0.0f) ||
                    // 到位后还要等车体真正停稳再退出，否则低速越过死区时
                    // 直接撤销指令会靠惯性滑出一段残余角。
                    ((Math_Abs(heading) <= GIMBAL_TEST_CHASSIS_ALIGN_BAND) &&
                     (Math_Abs(Chassis.Get_Now_AHRS_Omega()) < 0.25f)) ||
                    (++s_align_ticks > 5000U);
                if (align_cancel)
                {
                    Chassis_Align_Mode_Status = false;
                    s_align_ticks = 0U;
                }
                else
                {
                    // 比例项定方向，减速包络保证按斜坡能力停住不过冲。
                    const float abs_h = Math_Abs(heading);
                    float align_omega = GIMBAL_TEST_CHASSIS_ALIGN_KP * abs_h;
                    const float brake_env =
                        sqrtf(2.0f * GIMBAL_TEST_CHASSIS_ALIGN_DECEL * abs_h);
                    if (align_omega > brake_env) align_omega = brake_env;
                    if (align_omega > tmp_chassis_omega_max) align_omega = tmp_chassis_omega_max;
                    // heading 为正 = 枪口在车头逆时针侧（左侧）⇒ 底盘逆时针（负向）转。
                    tmp_expect_direction_omega = (heading > 0.0f) ? -align_omega : align_omega;
                }
            }
        }

    // ── 操作手柄目标映射到底盘坐标；目标斜坡由 Chassis 内部 Velocity_Ramp_Update 完成 ──
    // 操作系正前 = 云台枪口方向（枪口系）。有可信云台相对角和车头基准时，左摇杆按
    // 枪口系解释，小陀螺自转中同样跟随枪口；没有云台基准时，小陀螺阶段退回进入旋转
    // 时的车头航向参考，不旋转时退回车头系。
    // ① 左摇杆 X,Y 先做圆形限幅: 模长超过1才整体缩回单位圆, 斜推满杆不会得到√2倍速度。
    float stick_x = dr16_left_x;
    float stick_y = dr16_left_y;
    const float stick_norm = sqrtf(stick_x * stick_x + stick_y * stick_y);
    if (stick_norm > 1.0f)
    {
        stick_x /= stick_norm;
        stick_y /= stick_norm;
    }
    // 操作系目标: X前、Y右。左摇杆前推时 Get_Left_Y 为正，直接作为前行分量；
    // X 右推为正，不再取负。底盘末端再按实测轴向换算（见下面 Set_Target_*）。
    // 2026-12-27 v11：此前这里误写成 -stick_y，导致枪口系前后整体反向
    // （前推后退、后推前进），左右轴不受影响；只改这一轴的符号。
    const float target_vx_g = stick_y * tmp_chassis_velocity_max;
    const float target_vy_g = stick_x * tmp_chassis_velocity_max;

    // ② 操纵向 -> 底盘系原始目标, 并补偿参考方向相对车头的采样延迟。
    //    · 有 yaw 云台且车头基准已建立: 操纵向 = 枪口系，用编码器相对角。
    //      小陀螺自转中也一样跟随枪口 —— 右摇杆转动云台时，左摇杆的平移
    //      方向实时同步，不再冻结在进入自转瞬间的车头方向。
    //    · 无 yaw 云台或基准未建立: 小陀螺阶段以进入旋转瞬间的车头陀螺航向
    //      为固定参考；不旋转时以当前车头为正前方。
    //    yaw_now 的变化率与底盘顺时针角速度反号，外推要用减号。
    const float chassis_omega_now = Chassis.Get_Now_AHRS_Omega();
    float yaw_now = 0.0f;
    const bool spinning = (Chassis_Gyroscope_Mode_Status != Robot_Gyroscope_Type_DISABLE);
    // 上一拍实际使用的操纵向：无云台基准回退到陀螺参考时沿用它保持连续，
    // 避免参考切换瞬间平移方向跳变。
    static float s_last_yaw_now = 0.0f;
    if (Gimbal.Get_Yaw_Heading_Ready() != 0U)
    {
        // 枪口系（含小陀螺自转中）：始终取云台相对车头角。
        yaw_now = -Gimbal.Get_Yaw_Heading_Angle();
        s_no_gimbal_spin_reference_valid = false;
    }
    else if (spinning && Chassis.Is_Gyro_Yaw_Angle_Valid())
    {
        // 无云台基准的小陀螺回退：固定“进入旋转瞬间的参考方向 + 底盘陀螺
        // 连续航向”，不让没有云台基准时退化成车头系。
        const float gyro_yaw = Chassis.Get_Gyro_Yaw_Angle();
        if (!s_no_gimbal_spin_reference_valid)
        {
            s_no_gimbal_spin_reference = gyro_yaw;
            s_no_gimbal_spin_reference_offset = s_last_yaw_now;
            s_no_gimbal_spin_reference_valid = true;
        }
        yaw_now = s_no_gimbal_spin_reference_offset +
                  (s_no_gimbal_spin_reference - gyro_yaw);
    }
    else
    {
        // 没有云台基准且不在旋转: 以当前车头为正前方。
        s_no_gimbal_spin_reference_valid = false;
        yaw_now = 0.0f;
    }
    s_last_yaw_now = yaw_now;
    const float yaw_feedforward =
        yaw_now - chassis_omega_now * AHRS_Chassis_Omega_Feedforward;
    // 把本拍操作系→车体系实际使用的参考角交给底盘；
    // 小陀螺平动外环用同一个角做逆变换，避免两边航向零位不一致。
    Chassis.Set_Reference_Yaw(yaw_feedforward);
    const float cos_fwd = arm_cos_f32(yaw_feedforward);
    const float sin_fwd = arm_sin_f32(yaw_feedforward);
    const float tmp_chassis_velocity_x = target_vx_g * cos_fwd + target_vy_g * (-sin_fwd);
    const float tmp_chassis_velocity_y = target_vx_g * sin_fwd + target_vy_g * cos_fwd;

    // ③ 写给底盘的是未经斜坡的原始目标; 下面由 Chassis 自己的斜坡产生 Smooth 值。
    //    tmp_chassis_velocity_x / tmp_chassis_velocity_y 是操作系两轴旋转到底盘后的分量。
    //    实车标定（2026-12-27 实测）：底盘四轮正转推力方向与 Wheel_Azimuth 整体反 180°，
    //    即 +Y 指令物理后退、+X 指令物理向右、+Ω 指令物理顺时针。
    //    两条平移轴在这里统一取反；操作系前向的符号已在上面的 target_vx_g 修正。
    Chassis.Set_Target_Velocity_X(-tmp_chassis_velocity_y);
    Chassis.Set_Target_Velocity_Y(-tmp_chassis_velocity_x);
    Chassis.Set_Target_Omega(tmp_expect_direction_omega);
    }
}
