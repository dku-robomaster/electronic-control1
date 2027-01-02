/**
 * @file crt_gimbal.cpp
 * @author yssickjgd (1345578933@qq.com)
 * @brief 云台电控
 * @version 0.1
 * @copyright USTC-RoboWalker (c) 2023
 */

/**
 * @brief 云台陀螺仪对应关系
 *
 * x pitch
 * z yaw
 */

/* 头文件包含 ---- */

#include "crt_gimbal.h"
#include "Gimbal_Motor/crt_gimbal_bench_id.h"

// 俯仰轴重力前馈的实际下发值, A。
volatile float Gimbal_Pitch_Gravity_FF = 0.0f;

// pitch 的堵转标志, 0/1。
// 1 = 电机有电流但角度 200 ms 内没变⇒ 顶住了（机械干涉 / 机构卡死）。
volatile uint8_t Gimbal_Pitch_Stall_Flag = 0U;

// "上电归位斜坡进行中"标志（跨文件共享）。
// 1 = 交互层正在把目标角以斜坡带回水平。
volatile uint8_t Gimbal_Pitch_Home_Ramp_Active = 0U;


/**
 * @brief 云台初始化
 */
void Class_Gimbal::Init()
{
    // yaw轴电机初始化

    // PID初始化
    // yaw 位置环：P + 带积分分离的小积分（消除松杆锁角在持续外力/线缆扭矩下的静差；
    // 积分分离 + 条件抗饱和保证松手/受碰大误差和归位斜坡时不攒饱和积分）。
    // yaw 没有重力，积分分离阈值与 pitch 共用同一个参数。
    Motor_Yaw.PID_Angle.Init(GIMBAL_TEST_YAW_ANGLE_KP, GIMBAL_TEST_YAW_ANGLE_KI, 0.0f, 0.0f,
                              GIMBAL_TEST_ANGLE_I_OUT_MAX, GIMBAL_TEST_ANGLE_OMEGA_MAX, 0.001f,
                              0.0f, 0.0f, 0.0f, GIMBAL_TEST_YAW_ANGLE_I_SEPARATE);
    Motor_Yaw.PID_Angle.Set_Integral_Anti_Windup(true);
    // 速度环 = P 修正 + I。
    Motor_Yaw.PID_Omega.Init(GIMBAL_TEST_YAW_SPEED_KP, GIMBAL_TEST_SPEED_KI, 0.0f, 0.0f,
                             GIMBAL_TEST_SPEED_I_OUT_MAX, GIMBAL_TEST_YAW_SPEED_PID_OUT_MAX, 0.001f,
                             0.0f, 0.0f, 0.0f, GIMBAL_TEST_SPEED_I_SEPARATE);
    Motor_Yaw.PID_Omega.Set_Integral_Anti_Windup(true);
    // GM6020 physical ID 5: feedback 0x209, 2023 current command group 0x2FE bytes 0-1.
    // 2026-12-23 CAN1/CAN2 互换：yaw 走 CAN2（与底盘同一条总线）；pitch 走 CAN1。
    Motor_Yaw.Init(&hcan2, Motor_DJI_ID_0x209, Motor_DJI_Control_Method_CURRENT, 0, Motor_DJI_GM6020_Driver_Version_2023, Motor_DJI_Power_Limit_Status_DISABLE, 24.0f, GIMBAL_TEST_YAW_CURRENT_MAX);
    Motor_Yaw.Set_Power_Parameters(Params::motor_gm6020_power_k0[0],
                                   Params::motor_gm6020_power_k1[0],
                                   Params::motor_gm6020_power_k2[0],
                                   Params::motor_gm6020_power_a[0]);

    // pitch轴电机初始化

    // PID初始化
    // 角度环积分分离：大阶跃/归位/受碰大偏差时误差 >= 分离阈值就不攒角度积分
    // （Ti≈8.7 s 太慢，条件抗饱和只在输出饱和时拦截，大阶跃后会剩静差）。
    Motor_Pitch.PID_Angle.Init(GIMBAL_TEST_PITCH_ANGLE_KP, GIMBAL_TEST_PITCH_ANGLE_KI, 0.0f, 0.0f,
                               GIMBAL_TEST_ANGLE_I_OUT_MAX, GIMBAL_TEST_ANGLE_OMEGA_MAX, 0.001f,
                               0.0f, 0.0f, 0.0f, GIMBAL_TEST_PITCH_ANGLE_I_SEPARATE);
    // 位置环输出饱和时不再攒积分，避免归位结束后把云台甩出去。
    Motor_Pitch.PID_Angle.Set_Integral_Anti_Windup(true);
    // 同 Yaw, 速度环 = P 修正 + I。
    Motor_Pitch.PID_Omega.Init(GIMBAL_TEST_PITCH_SPEED_KP, GIMBAL_TEST_SPEED_KI, 0.0f, 0.0f,
                               GIMBAL_TEST_SPEED_I_OUT_MAX, GIMBAL_TEST_PITCH_SPEED_PID_OUT_MAX, 0.001f,
                               0.0f, 0.0f, 0.0f, GIMBAL_TEST_SPEED_I_SEPARATE);
    Motor_Pitch.PID_Omega.Set_Integral_Anti_Windup(true);
    // GM6020 physical ID 6: feedback 0x20A, 2023 current command group 0x2FE bytes 2-3.
    // 2026-12-23 CAN1/CAN2 互换：pitch 走 CAN1（与发射机构同一条总线）。
    Motor_Pitch.Init(&hcan1, Motor_DJI_ID_0x20A, Motor_DJI_Control_Method_CURRENT, 0, Motor_DJI_GM6020_Driver_Version_2023, Motor_DJI_Power_Limit_Status_DISABLE, 24.0f, GIMBAL_TEST_PITCH_CURRENT_MAX);
    Motor_Pitch.Set_Power_Parameters(Params::motor_gm6020_power_k0[1],
                                     Params::motor_gm6020_power_k1[1],
                                     Params::motor_gm6020_power_k2[1],
                                     Params::motor_gm6020_power_a[1]);

    // 惯量前馈 + ESO（默认关闭；机械装好实测参数后再在 params.yaml 打开）
    Motor_Yaw.Init_Assist();
    Motor_Pitch.Init_Assist();

#if LAUNCHER_BENCH
    // 台架模式：两轴始终位控（上电归位后锁住位置）。
    Gimbal_Control_Type = Gimbal_Control_Type_ANGLE;
#endif
}

/**
 * @brief TIM定时器中断定期检测电机是否存活
 */
void Class_Gimbal::TIM_100ms_Alive_PeriodElapsedCallback()
{
    Motor_Yaw.TIM_100ms_Alive_PeriodElapsedCallback();
    Motor_Pitch.TIM_100ms_Alive_PeriodElapsedCallback();
}

/**
 * @brief TIM定时器中断解算回调函数
 */
void Class_Gimbal::TIM_1ms_Resolution_PeriodElapsedCallback()
{
    Self_Resolution();
}

/**
 * @brief TIM定时器中断解算回调函数
 */
void Class_Gimbal::TIM_1ms_Control_PeriodElapsedCallback()
{
#if GIMBAL_TRACE_ENABLE
    // 台架辨识：先推进状态机（本拍可能刚切进 ARM/RUN/STOP），
    // 随后电机层按台架状态决定是直出电流还是走正常串级控制。
    Struct_Bench_ID_Input bench_in;
    bench_in.Angle_Rad[0] = Motor_Yaw.Get_Now_Angle();
    bench_in.Angle_Rad[1] = Motor_Pitch.Get_Now_Angle();
    bench_in.I_Fb_A[0] = Motor_Yaw.Get_Now_Current();
    bench_in.I_Fb_A[1] = Motor_Pitch.Get_Now_Current();
    bench_in.Esc_Omega[0] = Motor_Yaw.Get_Now_Omega();
    bench_in.Esc_Omega[1] = Motor_Pitch.Get_Now_Omega();
    bench_in.Online[0] = ((Motor_Yaw.Get_Status() == Motor_DJI_Status_ENABLE) &&
                          (Motor_Yaw.Get_Encoder_Ready() != 0U)) ? 1U : 0U;
    bench_in.Online[1] = ((Motor_Pitch.Get_Status() == Motor_DJI_Status_ENABLE) &&
                          (Motor_Pitch.Get_Encoder_Ready() != 0U)) ? 1U : 0U;
    bench_in.Rx_Count[0] = CAN1_Yaw_Rx_Count + CAN2_Yaw_Rx_Count;
    bench_in.Rx_Count[1] = CAN1_Pitch_Rx_Count + CAN2_Pitch_Rx_Count;
    Bench_ID_Tick(&bench_in);
#endif

    Output();

    Motor_Yaw.TIM_Calculate_PeriodElapsedCallback();
    Motor_Pitch.TIM_Calculate_PeriodElapsedCallback();
}

// pitch操作窗口与回正
static bool  pitch_home_armed    = false;  // 正在回正
static float pitch_home_target   = 0.0f;  // 回正过程中的目标俯仰角, 相对底盘水平, 抬头为正
static float pitch_home_goal     = 0.0f;  // 回正终点俯仰角, 相对底盘水平, 抬头为正
static bool  pitch_home_just_end = false;  // 上一拍刚结束回正
static uint16_t pitch_home_ticks  = 0U;  // 回正计时（超时保护）
// 回正结束后的冷却计数（防止立刻重新武装）。
static uint16_t pitch_home_cooldown = 0U;

/**
 * @brief 由单圈绝对编码器算出 pitch 的零点偏移
 *
 * 回调函数用的角度坐标: 相对底盘水平, 水平=0, 抬头为正, rad。
 * 计算出的俯仰角 = -累加角 - Pitch_Angle_Offset。
 * 已知水平处的单圈绝对角 home_raw 和当前单圈 raw_now, 取最近一圈差 d,
 * 则水平处的累加角 = acc_now + d。令该处俯仰角为 0, 得 offset = -(acc_now+d)。
 */
static float Gimbal_Pitch_Abs_Offset(float acc_now, float raw_now, float home_raw)
{
    float d = home_raw - raw_now;
    while (d > PI)  { d -= 2.0f * PI; }
    while (d < -PI) { d += 2.0f * PI; }
    return (-(acc_now + d));
}

/**
 * @brief 自身解算
 */
void Class_Gimbal::Self_Resolution()
{
    Now_Yaw_Angle = Motor_Yaw.Get_Now_Angle();

    // 世界系姿态每 1 ms 更新（底盘偏航/俯仰角与角速度），必须在读取世界系
    // 角度之前完成；不依赖操作链路状态。
    if (Posture != nullptr)
    {
        Posture->Update_World_Frame();
    }

    // ── yaw 车头基准 ─────────────────────────────────────────────
    // 车头基准由 Posture 锁定：它要编码器就绪才敢锁。
    if (Posture != nullptr)
    {
        Posture->Update_Heading_Sample(
            Now_Yaw_Angle,
            Motor_Yaw.Get_Single_Turn_Angle(),
            ((Motor_Yaw.Get_Status() == Motor_DJI_Status_ENABLE) &&
             (Motor_Yaw.Get_Encoder_Ready() != 0U)) ? 1U : 0U);
    }

    // ── pitch 零点锁存 ─────────────────────────────────────────────
    // 前提：编码器基准已建立。基准没建立时单圈绝对角是假的，
    // 锁出来的零点永远错。
    bool pitch_latched_now = false;
    if (!Pitch_Angle_Offset_Locked &&
        (Motor_Pitch.Get_Status() == Motor_DJI_Status_ENABLE) &&
        (Motor_Pitch.Get_Encoder_Ready() != 0U))
    {
        // 用已标定的水平单圈角把编码器原始角换算成相对底盘水平的实际俯仰角。
        if (GIMBAL_TEST_PITCH_ABS_HOME_RAW > 0.0f)
        {
            Pitch_Angle_Offset = Gimbal_Pitch_Abs_Offset(
                Motor_Pitch.Get_Now_Angle(),
                Motor_Pitch.Get_Single_Turn_Angle(),
                GIMBAL_TEST_PITCH_ABS_HOME_RAW);
            Pitch_Angle_Offset_Locked = true;
            pitch_latched_now = true;
        }
    }

    // pitch 实际俯仰角：相对底盘水平为0，抬头为正，单位 rad，连续累加不做 2π 归一化。
    // 用带限角度：墙的回拉、窗口判定、重力前馈都必须看干净信号，
    // 否则原始角度上的噪声会被回拉增益放大成假的速度需求。
    Now_Pitch_Angle = -Motor_Pitch.Get_Now_Angle_Filtered() - Pitch_Angle_Offset;

    // ── 云台头 DM-IMU-L1（只读陀螺）1 kHz 解算 ─────────────────────
    // 物理投影（假设模块安装 X 前 / Y 左 / Z 上，随俯仰头绕 Y 轴转 θ，抬头为正）：
    //   世界竖直轴在 IMU 体系 = (sinθ, 0, cosθ)
    //   => 世界 yaw 角速度 ω_yaw = gx*sinθ + gz*cosθ（再按 imu_yaw_sign 对齐电机方向）
    //   => 抬头为正的 pitch 角速度 ω_pitch = -gy（再按 imu_pitch_sign 校准）
    // 速度环工作在电机/相对底盘域：减去 Posture 的底盘角速度；
    // pitch 电机编码器域与软件抬头域反号，故取负。
    // 控制接入由 gimbal_imu_speed_feedback_mask 控制（默认 0 = 只读）；
    // 另需 imu_fresh、comp_ok 与 pitch 零点已锁存（θ 有物理意义）才允许接入控制。
    {
        if (IMU != nullptr)
        {
            IMU->TIM_1ms_Update();
        }
        const uint8_t imu_fresh = (IMU != nullptr) ? IMU->Get_Valid() : 0U;
        if (imu_fresh != 0U)
        {
            IMU_Gyro_X = IMU->Get_Rate_X();
            IMU_Gyro_Y = IMU->Get_Rate_Y();
            IMU_Gyro_Z = IMU->Get_Rate_Z();
        }
        else
        {
            IMU_Gyro_X = 0.0f;
            IMU_Gyro_Y = 0.0f;
            IMU_Gyro_Z = 0.0f;
        }

        const uint8_t world_ready =
            ((Posture != nullptr) && (Posture->Get_World_Ready() != 0U)) ? 1U : 0U;
        const float chassis_pitch =
            (world_ready != 0U) ? Posture->Get_Chassis_Pitch_Angle() : 0.0f;
        const float pitch_world = Now_Pitch_Angle + chassis_pitch;
        const float s = arm_sin_f32(pitch_world);
        const float c = arm_cos_f32(pitch_world);

        IMU_Yaw_Rate = GIMBAL_TEST_IMU_YAW_SIGN * (IMU_Gyro_X * s + IMU_Gyro_Z * c);
        IMU_Pitch_Rate = GIMBAL_TEST_IMU_PITCH_SIGN * (-IMU_Gyro_Y);

        const uint8_t comp_en = (GIMBAL_TEST_IMU_CHASSIS_RATE_COMP_ENABLE != 0U) ? 1U : 0U;
        const uint8_t comp_ok = ((comp_en == 0U) || (world_ready != 0U)) ? 1U : 0U;
        const float chassis_yaw_rate =
            ((comp_en != 0U) && (world_ready != 0U)) ? Posture->Get_Chassis_Yaw_Rate() : 0.0f;
        const float chassis_pitch_rate =
            ((comp_en != 0U) && (world_ready != 0U)) ? Posture->Get_Chassis_Pitch_Rate() : 0.0f;

        if (imu_fresh != 0U)
        {
            IMU_Yaw_Rate_Rel = IMU_Yaw_Rate - chassis_yaw_rate;
            IMU_Pitch_Rate_Rel = -(IMU_Pitch_Rate - chassis_pitch_rate);
        }
        else
        {
            // 陀螺离线时相对角速度输出 0：不把 -底盘角速度 当成“陀螺相对角速度”
            // 显示在遥测里；控制侧本来也由 assist=0 挡住。
            IMU_Yaw_Rate_Rel = 0.0f;
            IMU_Pitch_Rate_Rel = 0.0f;
        }

        const uint32_t mask = GIMBAL_TEST_IMU_SPEED_FEEDBACK_MASK;
        // pitch 零点未锁存时 Now_Pitch_Angle 没有物理意义（投影角 θ 不可信），
        // 此时即使陀螺在线也只读、不允许接入控制；锁存后下一拍自动允许。
        const uint8_t pitch_angle_ok = Pitch_Angle_Offset_Locked ? 1U : 0U;
        const uint8_t use_ok =
            ((imu_fresh != 0U) && (comp_ok != 0U) && (pitch_angle_ok != 0U)) ? 1U : 0U;
        IMU_Yaw_Assist = ((use_ok != 0U) && ((mask & 1U) != 0U)) ? 1U : 0U;
        IMU_Pitch_Assist = ((use_ok != 0U) && ((mask & 2U) != 0U)) ? 1U : 0U;
        IMU_Active_Flags = (uint8_t)(((imu_fresh != 0U) ? 1U : 0U) |
                                     ((IMU_Yaw_Assist != 0U) ? 2U : 0U) |
                                     ((IMU_Pitch_Assist != 0U) ? 4U : 0U));
    }

    if (pitch_latched_now)
    {
        // 刚建立零点时位置环的目标与积分必须对齐到新坐标, 否则旧目标/积分会造成冲击。
        Target_Pitch_Angle = Now_Pitch_Angle;
        Motor_Pitch.PID_Angle.Set_Integral_Error(0.0f);
        Motor_Pitch.PID_Omega.Set_Integral_Error(0.0f);
        // 回正状态机里也都是旧域的量，一起清掉。
        pitch_home_armed    = false;
        pitch_home_just_end = false;
        pitch_home_ticks    = 0U;
        pitch_home_cooldown = 0U;
        pitch_home_target   = Now_Pitch_Angle;
        pitch_home_goal     = Now_Pitch_Angle;
    }
}

/**
 * @brief pitch 目标角管理：只做操作窗口钳位
 *
 * v15 重写：删掉"实际角越出窗口+0.15 就把目标角改写成回水平/缓慢回正"的
 * 状态机。v14 实车 213213 日志暴露了两个问题：
 *  1) 目标停在 +30° 边界（0.5236 rad）时，世界系/相对系换算的微小偏移让
 *     commanded_target 略大于 op_max，旧逻辑把回正目标设成 HOME_ANGLE(0.003)，
 *     而不是窗口内最近的边界；
 *  2) 回正结束后下一拍目标又跳回 0.52 rad，目标阶跃反复给云台注能，配合松机械
 *     把 9 Hz 级振荡持续顶起来（遥测里 pitchTarget 在 0.528 / 0.857 之间跳）。
 *
 * 世界系锁角后位置环误差本身就是世界系角度误差，目标钳在操作窗口内后，
 * 外力/扰动把实际角推出窗口时位置环直接产生回拉速度；不需要额外改写目标角。
 * 归位斜坡（B 键/上电）仍由交互层斜坡负责，这里只保证目标不超出操作窗口。
 */
static float Gimbal_Pitch_Target_Manager(float commanded_target, float sw_now,
                                         float stick_omega)
{
#if GIMBAL_TEST_PITCH_HOME_ENABLE
    (void)sw_now;
    (void)stick_omega;
    // 旧状态机状态全部退出并清零，避免残留武装状态影响后续逻辑。
    pitch_home_armed    = false;
    pitch_home_just_end = false;
    pitch_home_ticks    = 0U;
    pitch_home_cooldown = 0U;
    pitch_home_target   = commanded_target;
    pitch_home_goal     = commanded_target;

    float result = commanded_target;
    Math_Constrain(&result, GIMBAL_TEST_PITCH_OP_MIN_ANGLE,
                   GIMBAL_TEST_PITCH_OP_MAX_ANGLE);
    return result;
#else
    (void)sw_now;
    (void)stick_omega;
    return commanded_target;
#endif
}

/**
 * @brief 墙的越界回拉—— 墙真正的执行器
 *
 * t=169.65~170.69：摇杆 0.00、前馈 0.000，但 pitchAng 冲到 1.987，
 * 超出操作窗口上沿(1.721) 0.27 rad；操作窗口到机械上限(2.050) 只有 0.329 rad。
 */
static float Gimbal_Pitch_Wall_Recovery(float sw_now, float min_sw, float max_sw)
{
    // 墙 = 接近即预制动+越界即强回拉
    float v = 0.0f;

    if (sw_now > max_sw)
    {
        // 已经越上沿：回拉（朝内 = 软件负 = 低头）
        v = -GIMBAL_TEST_PITCH_WALL_RECOVER_GAIN * (sw_now - max_sw);
        if (v < -GIMBAL_TEST_PITCH_WALL_RECOVER_MAX)
        {
            v = -GIMBAL_TEST_PITCH_WALL_RECOVER_MAX;
        }
    }
    else if (sw_now < min_sw)
    {
        // 已经越下沿：回拉（朝内 = 软件正 = 抬头）
        v = -GIMBAL_TEST_PITCH_WALL_RECOVER_GAIN * (sw_now - min_sw);
        if (v > GIMBAL_TEST_PITCH_WALL_RECOVER_MAX)
        {
            v = GIMBAL_TEST_PITCH_WALL_RECOVER_MAX;
        }
    }
    // 撤销接近即预制动
    return v;
}

/**
 * @brief 墙的总速度限幅：把"按 decel 还刹得住"的速度上限下发给 pitch 电机
 *
 * t=90.12 ang=1.368 tgt=1.437 scmd=-2.556（摇杆推满，向上 2.56 rad/s）
 * t=90.26 ang=1.679 tgt=1.721 scmd=-0.372（摇杆前馈已被清零）
 */
static void Gimbal_Pitch_Apply_Wall_Speed_Limit(
    Class_Gimbal_Pitch_Motor_DJI_GM6020 &motor, float sw_now)
{
    // 抬头方向的速度上限（实际俯仰角域，正 = 抬头）
    float v_up = GIMBAL_TEST_MAX_OMEGA_TOTAL;
    // 低头方向的速度上限（实际俯仰角域，负 = 低头，这里存绝对值）
    float v_dn = GIMBAL_TEST_MAX_OMEGA_TOTAL;

    const float d_up = GIMBAL_TEST_PITCH_OP_MAX_ANGLE - sw_now;
    if (d_up > 0.0f)
    {
        const float v = sqrtf(2.0f * GIMBAL_TEST_PITCH_LIMIT_DECEL * d_up);
        if (v < v_up)
        {
            v_up = v;
        }
    }
    else
    {
        // 2027-01-01 P0：已越过上沿则禁止继续向外（抬头）加速。
        // 旧实现 d<=0 时保持 MAX_OMEGA_TOTAL(19.5)，越界瞬间反而放开速度上限，
        // 满杆顶墙会冲到 0.60~0.63 rad 并激起 4~5 Hz 来回振。
        v_up = 0.0f;
    }
    const float d_dn = sw_now - GIMBAL_TEST_PITCH_OP_MIN_ANGLE;
    if (d_dn > 0.0f)
    {
        const float v = sqrtf(2.0f * GIMBAL_TEST_PITCH_LIMIT_DECEL * d_dn);
        if (v < v_dn)
        {
            v_dn = v;
        }
    }
    else
    {
        // 已越过下沿则禁止继续向外（低头）加速。
        v_dn = 0.0f;
    }

    // 电机编码器域：正 = 低头、负 = 抬头（与俯仰角取反）
    motor.Set_Speed_Limit(-v_up, v_dn, 1U);
}

/**
 * @brief pitch 限位对速度前馈的修正
 *
 * 队友的实现里，限位只做了 `Math_Constrain(&Target_Pitch_Angle, Min, Max)`
 * —— 那只是把目标角钳住。但摇杆角速度是作为速度前馈直接送进
 */
static float Gimbal_Pitch_Limit_Feedforward(float ff_sw, float sw_now,
                                            float min_sw, float max_sw)
{
    if (ff_sw > 0.0f)
    {
        // 摇杆在往上推
        const float d = max_sw - sw_now;  // 距上限还剩多少
        if (d <= 0.0f)
        {
            // 已经越过上沿还在往上推 ⇒ 摇杆前馈归零。
            return 0.0f;
        }
        // 离墙越近，允许的摇杆前馈越小。
        // 斜率取有限值：sqrt 刹车曲线在墙处斜率无穷，
        // 摇杆轻推时目标角在墙上下反复穿越，位置环被摇杆前馈和墙的回拉
        // 来回掰，电机在限位处来回弹。
        // 物理层面的刹车由总速度限幅（sqrt）负责，这里只管"别一下推太猛"。
        {
            const float v_max = GIMBAL_TEST_PITCH_LIMIT_FF_GAIN * d;
            if (v_max < fabsf(ff_sw))
            {
                return v_max;
            }
        }
    }
    else if (ff_sw < 0.0f)
    {
        // 摇杆在往下推
        const float d = sw_now - min_sw;  // 距下限还剩多少
        if (d <= 0.0f)
        {
            // 与上沿对称
            return 0.0f;
        }
        {
            const float v_max = GIMBAL_TEST_PITCH_LIMIT_FF_GAIN * d;
            if (v_max < fabsf(ff_sw))
            {
                return -v_max;
            }
        }
    }
    else
    {
        // 摇杆回中（ff_sw == 0）时不在这里回拉。
    }
    return ff_sw;
}

#if LAUNCHER_BENCH
/**
 * @brief 台架模式输出：上电 yaw 回车头、pitch 回水平，随后锁住两轴位置
 *
 * 台架在测试发射机构时云台也一起上电，要求两轴像整机松开摇杆一样锁住位置：
 *   - yaw：用 yaw_heading_raw 车头基准（Posture，仅需编码器）把目标角
 *     斜坡到最近的车头等价角，到位后目标角冻结；
 *   - pitch：用 pitch_abs_home_raw 零点把目标角斜坡到水平角，到位后冻结；
 *   - 两轴都用整机同一套串级位置/速度控制与重力前馈。
 */
static float Gimbal_Wrap_Near(float reference, float angle)
{
    constexpr float kPi = 3.14159265358979323846f;
    constexpr float kTwoPi = 6.28318530717958647692f;
    float d = fmodf(angle - reference, kTwoPi);
    if (d > kPi) { d -= kTwoPi; }
    else if (d < -kPi) { d += kTwoPi; }
    return reference + d;
}

void Class_Gimbal::Bench_Hold_Output()
{
    static bool yaw_ramp_started = false;
    static bool yaw_ramp_active = false;
    static uint16_t yaw_ramp_ticks = 0U;
    static float yaw_goal = 0.0f;

    static bool pitch_ramp_started = false;
    static bool pitch_ramp_active = false;
    static uint16_t pitch_ramp_ticks = 0U;

    Gimbal_Control_Type = Gimbal_Control_Type_ANGLE;

    // ── yaw：上电回车头，到位后位置锁定 ──────────────────────────
    float yaw_ff = 0.0f;
    const bool yaw_heading_ready =
        (Posture != nullptr) && (Posture->Get_Heading_Ready() != 0U);
    if (!yaw_heading_ready)
    {
        // 车头基准未建立（编码器未就绪）：目标锁当前角，防止甩动。
        yaw_ramp_started = false;
        yaw_ramp_active = false;
        yaw_ramp_ticks = 0U;
        Target_Yaw_Angle = Now_Yaw_Angle;
    }
    else
    {
        if (!yaw_ramp_started)
        {
            yaw_ramp_started = true;
            yaw_ramp_active = true;
            yaw_ramp_ticks = 0U;
            Target_Yaw_Angle = Now_Yaw_Angle;
            yaw_goal = Gimbal_Wrap_Near(Now_Yaw_Angle, Posture->Get_Heading_Position());
            Motor_Yaw.PID_Angle.Set_Integral_Error(0.0f);
            Motor_Yaw.PID_Omega.Set_Integral_Error(0.0f);
        }
        if (yaw_ramp_active)
        {
            const float d = yaw_goal - Target_Yaw_Angle;
            const float ad = Math_Abs(d);
            if (ad <= GIMBAL_TEST_YAW_HOME_BAND)
            {
                Target_Yaw_Angle = yaw_goal;
                yaw_ramp_active = false;
            }
            else
            {
                float rate = GIMBAL_TEST_YAW_HOME_RAMP_RATE;
                if (ad < GIMBAL_TEST_YAW_HOME_SLOW_BAND)
                {
                    rate *= (ad / GIMBAL_TEST_YAW_HOME_SLOW_BAND);
                }
                float step = rate * 0.001f;
                if (step > ad) { step = ad; }
                const float signed_step = (d > 0.0f) ? step : -step;
                Target_Yaw_Angle += signed_step;
                yaw_ff = signed_step / 0.001f;
                if (++yaw_ramp_ticks > 8000U)
                {
                    Target_Yaw_Angle = yaw_goal;
                    yaw_ramp_active = false;
                    yaw_ff = 0.0f;
                }
            }
        }
        else
        {
            // 到位后目标角冻结：等价于整机松开摇杆后的锁角。
            Target_Yaw_Angle = yaw_goal;
        }
    }
    Target_Yaw_Omega = yaw_ramp_active ? yaw_ff : 0.0f;
    Motor_Yaw.Set_Control_Method(Motor_DJI_Control_Method_ANGLE);
    Motor_Yaw.Set_Target_Angle(Target_Yaw_Angle);
    Motor_Yaw.Set_Feedforward_Omega(Target_Yaw_Omega);
    Motor_Yaw.Set_Inertia_Ref_Omega(0.0f);
    Motor_Yaw.Set_Feedforward_Current(0.0f);
    Motor_Yaw.Set_ESO_Active(0U);

    // ── pitch：上电回水平，到位后位置锁定 ───────────────────────
    float pitch_ff = 0.0f;
    if (!Pitch_Angle_Offset_Locked)
    {
        // 零点未锁存前目标锁当前角，避免基准锁上瞬间位置阶跃。
        pitch_ramp_started = false;
        pitch_ramp_active = false;
        pitch_ramp_ticks = 0U;
        Target_Pitch_Angle = Now_Pitch_Angle;
        Target_Pitch_Omega = 0.0f;
        Motor_Pitch.Set_Control_Method(Motor_DJI_Control_Method_ANGLE);
        Motor_Pitch.Set_Target_Angle(-(Target_Pitch_Angle + Pitch_Angle_Offset));
        Motor_Pitch.Set_Target_Omega(0.0f);
        Motor_Pitch.Set_Feedforward_Omega(0.0f);
        Motor_Pitch.Set_Inertia_Ref_Omega(0.0f);
        Motor_Pitch.Set_Feedforward_Current(0.0f);
        Motor_Pitch.Set_ESO_Active(0U);
        Gimbal_Pitch_Gravity_FF = 0.0f;
        Gimbal_Pitch_Stall_Flag = 0U;
        return;
    }

    // 零点锁存后：从当前实际角起步，斜坡走向水平目标。
    if (!pitch_ramp_started)
    {
        pitch_ramp_started = true;
        pitch_ramp_active = true;
        pitch_ramp_ticks = 0U;
        Target_Pitch_Angle = Now_Pitch_Angle;
        Motor_Pitch.PID_Angle.Set_Integral_Error(0.0f);
        Motor_Pitch.PID_Omega.Set_Integral_Error(0.0f);
    }

    if (pitch_ramp_active)
    {
        const float goal = GIMBAL_TEST_PITCH_HOME_ANGLE;
        const float d = goal - Target_Pitch_Angle;
        const float ad = Math_Abs(d);
        if (ad <= GIMBAL_TEST_PITCH_HOME_BAND)
        {
            Target_Pitch_Angle = goal;
            pitch_ramp_active = false;
        }
        else
        {
            float rate = GIMBAL_TEST_PITCH_HOME_RAMP_RATE;
            if (ad < GIMBAL_TEST_PITCH_HOME_SLOW_BAND)
            {
                rate *= (ad / GIMBAL_TEST_PITCH_HOME_SLOW_BAND);
            }
            float step = rate * 0.001f;
            if (step > ad) { step = ad; }
            const float signed_step = (d > 0.0f) ? step : -step;
            Target_Pitch_Angle += signed_step;
            pitch_ff = signed_step / 0.001f;
            if (++pitch_ramp_ticks > 5000U)
            {
                Target_Pitch_Angle = goal;
                pitch_ramp_active = false;
                pitch_ff = 0.0f;
            }
        }
    }
    else
    {
        // 到位后目标角冻结：等价于整机松开摇杆后的锁角。
        Target_Pitch_Angle = GIMBAL_TEST_PITCH_HOME_ANGLE;
    }

    Target_Pitch_Omega = 0.0f;
    Motor_Pitch.Set_Control_Method(Motor_DJI_Control_Method_ANGLE);
    Motor_Pitch.Set_Target_Angle(-(Target_Pitch_Angle + Pitch_Angle_Offset));
    Motor_Pitch.Set_Target_Omega(0.0f);
    // 电机编码器域正方向与软件俯仰角相反，斜坡速率前馈取反。
    Motor_Pitch.Set_Feedforward_Omega(-pitch_ff);
    Motor_Pitch.Set_ESO_Active(0U);
    // 操作窗口速度限幅（沿用整机同一套墙的限速）。
    Gimbal_Pitch_Apply_Wall_Speed_Limit(Motor_Pitch, Now_Pitch_Angle);

    // 重力前馈：与整机同一公式。
    float gravity_ff = GIMBAL_TEST_PITCH_GRAVITY_FF_SIGN * GIMBAL_TEST_PITCH_GRAVITY_FF *
                       arm_sin_f32(Now_Pitch_Angle + GIMBAL_TEST_PITCH_GRAVITY_FF_ANGLE_OFFSET);
    Math_Constrain(&gravity_ff, -GIMBAL_TEST_PITCH_GRAVITY_FF_MAX,
                   GIMBAL_TEST_PITCH_GRAVITY_FF_MAX);
    Motor_Pitch.Set_Feedforward_Current(gravity_ff);
    Gimbal_Pitch_Gravity_FF = gravity_ff;
    Gimbal_Pitch_Stall_Flag = Motor_Pitch.Get_Stuck_Flag();
}
#endif

/**
 * @brief 输出到电机
 */
void Class_Gimbal::Output()
{
#if LAUNCHER_BENCH
    Bench_Hold_Output();
#else /* !LAUNCHER_BENCH */
#if GIMBAL_TRACE_ENABLE
    if (Bench_ID_Hold() ||
        (Bench_ID_Driven(BENCH_ID_AXIS_YAW) && Bench_ID_Driven(BENCH_ID_AXIS_PITCH)))
    {
        // 台架接管期间关掉 ESO/惯量前馈。
        Motor_Yaw.Set_ESO_Active(0U);
        Motor_Pitch.Set_ESO_Active(0U);
        // 台架辨识接管两轴（含 HOLD）：交互层已把目标锁到当前角并清零积分；
        // 这里再把云台层的回正/重力前馈/堵转状态清掉，两轴目标对齐实际角，
        // 避免台架结束切回正常控制时目标跳变。
        pitch_home_armed = false;
        pitch_home_just_end = false;
        pitch_home_ticks = 0U;
        pitch_home_cooldown = 0U;
        pitch_home_target = Now_Pitch_Angle;
        pitch_home_goal = Now_Pitch_Angle;

        Gimbal_Pitch_Stall_Flag = 0U;
        Gimbal_Pitch_Gravity_FF = 0.0f;
        Gimbal_Pitch_Home_Ramp_Active = 0U;
        Pitch_Home_Ramp_Rate = 0.0f;

        Target_Yaw_Angle = Now_Yaw_Angle;
        Target_Pitch_Angle = Now_Pitch_Angle;
        Target_Yaw_Omega = 0.0f;
        Target_Pitch_Omega = 0.0f;
        Gimbal_Control_Type = Gimbal_Control_Type_ANGLE;

        Motor_Yaw.Set_Control_Method(Motor_DJI_Control_Method_ANGLE);
        Motor_Pitch.Set_Control_Method(Motor_DJI_Control_Method_ANGLE);
        Motor_Yaw.Set_Target_Angle(Now_Yaw_Angle);
        Motor_Pitch.Set_Target_Angle(-(Now_Pitch_Angle + Pitch_Angle_Offset));
        Motor_Yaw.Set_Target_Omega(0.0f);
        Motor_Pitch.Set_Target_Omega(0.0f);
        Motor_Yaw.Set_Feedforward_Omega(0.0f);
        Motor_Pitch.Set_Feedforward_Omega(0.0f);
        Motor_Yaw.Set_Inertia_Ref_Omega(0.0f);
        Motor_Yaw.Set_Feedforward_Current(0.0f);
        Motor_Pitch.Set_Inertia_Ref_Omega(0.0f);
        Motor_Pitch.Set_Feedforward_Current(0.0f);
        Motor_Yaw.Set_Target_Current(0.0f);
        Motor_Pitch.Set_Target_Current(0.0f);
        Motor_Yaw.Set_External_Speed_Feedback(0.0f, 0U, 0.0f);
        Motor_Pitch.Set_External_Speed_Feedback(0.0f, 0U, 0.0f);
        IMU_Active_Flags = (uint8_t)(IMU_Active_Flags & 1U);

        Motor_Yaw.PID_Angle.Set_Integral_Error(0.0f);
        Motor_Yaw.PID_Omega.Set_Integral_Error(0.0f);
        Motor_Yaw.PID_Current.Set_Integral_Error(0.0f);
        Motor_Pitch.PID_Angle.Set_Integral_Error(0.0f);
        Motor_Pitch.PID_Omega.Set_Integral_Error(0.0f);
        Motor_Pitch.PID_Current.Set_Integral_Error(0.0f);
        return;
    }
#endif

#if GIMBAL_TRACE_ENABLE
    // 单轴台架：被驱动轴由电机层直接输出 PRBS；另一轴正常位控保持（pitch 有重力
    // 前馈），但屏蔽回正与墙回拉，避免保持目标被自动回正改掉。
    const bool bench_single_axis =
        (Bench_ID_Driven(BENCH_ID_AXIS_YAW) != Bench_ID_Driven(BENCH_ID_AXIS_PITCH));
    if (bench_single_axis)
    {
        pitch_home_armed = false;
        pitch_home_just_end = false;
        pitch_home_ticks = 0U;
        pitch_home_target = Now_Pitch_Angle;
        pitch_home_goal = Now_Pitch_Angle;
        Gimbal_Pitch_Home_Ramp_Active = 0U;
        Pitch_Home_Ramp_Rate = 0.0f;
    }
#else
    constexpr bool bench_single_axis = false;
#endif

    // pitch 堵转标志：直接取电机层那一套判据（有需求 + 转子没动 + 电流硬顶
    // 持续够久），门槛与口径只在这里定义一次。
    Gimbal_Pitch_Stall_Flag = Motor_Pitch.Get_Stuck_Flag();

    // 不再因为模式切换就丢掉位置基准。

    // 失能保持的锁存标志。
    static bool gimbal_disable_hold_latched = false;
    if (Gimbal_Control_Type != Gimbal_Control_Type_DISABLE)
    {
        gimbal_disable_hold_latched = false;
    }

    if (Gimbal_Control_Type == Gimbal_Control_Type_DISABLE)
    {
        // 失能/保持模式：陀螺反馈一律退回编码器，避免异常切换。
        Motor_Yaw.Set_External_Speed_Feedback(0.0f, 0U, 0.0f);
        Motor_Pitch.Set_External_Speed_Feedback(0.0f, 0U, 0.0f);
        IMU_Active_Flags = (uint8_t)(IMU_Active_Flags & 1U);
        // 失能时关掉 ESO/惯量前馈。
        Motor_Yaw.Set_ESO_Active(0U);
        Motor_Pitch.Set_ESO_Active(0U);
        // 失能时位置保持而不是"零电流自由滑行"。
        Motor_Yaw.Set_Control_Method(Motor_DJI_Control_Method_ANGLE);
        Motor_Pitch.Set_Control_Method(Motor_DJI_Control_Method_ANGLE);

        // 失能时锁存一次当前角做位置保持。
        if (!gimbal_disable_hold_latched)
        {
            gimbal_disable_hold_latched = true;
            Motor_Yaw.Set_Target_Angle(Motor_Yaw.Get_Now_Angle());
            Motor_Pitch.Set_Target_Angle(Motor_Pitch.Get_Now_Angle());

            Motor_Yaw.PID_Angle.Set_Integral_Error(0.0f);
            Motor_Yaw.PID_Omega.Set_Integral_Error(0.0f);
            Motor_Yaw.PID_Current.Set_Integral_Error(0.0f);
            Motor_Pitch.PID_Angle.Set_Integral_Error(0.0f);
            Motor_Pitch.PID_Omega.Set_Integral_Error(0.0f);
            Motor_Pitch.PID_Current.Set_Integral_Error(0.0f);
        }

        Motor_Yaw.Set_Target_Current(0.0f);
        Motor_Yaw.Set_Target_Omega(0.0f);
        Motor_Yaw.Set_Feedforward_Omega(0.0f);
        Motor_Yaw.Set_Inertia_Ref_Omega(0.0f);
        Motor_Yaw.Set_Feedforward_Current(0.0f);
        Motor_Pitch.Set_Inertia_Ref_Omega(0.0f);
        Motor_Pitch.Set_Target_Current(0.0f);
        Motor_Pitch.Set_Target_Omega(0.0f);
        Motor_Pitch.Set_Feedforward_Omega(0.0f);
        // 失能时保留重力前馈：
        {
            const float gravity_angle =
                Now_Pitch_Angle +
                (((Posture != nullptr) && (Posture->Get_World_Ready() != 0U))
                     ? Posture->Get_Chassis_Pitch_Angle() : 0.0f);
            float gravity_ff = GIMBAL_TEST_PITCH_GRAVITY_FF_SIGN * GIMBAL_TEST_PITCH_GRAVITY_FF *
                              arm_sin_f32(gravity_angle + GIMBAL_TEST_PITCH_GRAVITY_FF_ANGLE_OFFSET);
            Math_Constrain(&gravity_ff, -GIMBAL_TEST_PITCH_GRAVITY_FF_MAX,
                           GIMBAL_TEST_PITCH_GRAVITY_FF_MAX);
            Motor_Pitch.Set_Feedforward_Current(gravity_ff);
        }
    }
    else if ((Gimbal_Control_Type == Gimbal_Control_Type_ANGLE) ||
             (Gimbal_Control_Type == Gimbal_Control_Type_OMEGA))
    {
        // 闭环控制时允许 ESO/惯量前馈（两者是否真正生效仍取决于 params.yaml 开关）。
        // 单轴台架时两轴都按台架处理，关掉。
        const uint8_t assist_active = bench_single_axis ? 0U : 1U;
        Motor_Yaw.Set_ESO_Active(assist_active);
        Motor_Pitch.Set_ESO_Active(assist_active);
        // pitch 永远位控；yaw 按控制类型走位控或速控。
        const bool yaw_speed_only =
            (Gimbal_Control_Type == Gimbal_Control_Type_OMEGA);
        Motor_Yaw.Set_Control_Method(yaw_speed_only ? Motor_DJI_Control_Method_OMEGA
                                                    : Motor_DJI_Control_Method_ANGLE);
        Motor_Pitch.Set_Control_Method(Motor_DJI_Control_Method_ANGLE);

        // ── 云台头陀螺 → 速度环反馈（新方案，默认 mask=0 不启用）──
        // 单轴台架（assist_active=0）强制回退编码器；陀螺离线/BMI088 世界系无效时
        // 由 IMU_*_Assist=0 自动回退编码器。
        const uint8_t yaw_imu_en =
            ((IMU_Yaw_Assist != 0U) && (assist_active != 0U)) ? 1U : 0U;
        const uint8_t pitch_imu_en =
            ((IMU_Pitch_Assist != 0U) && (assist_active != 0U)) ? 1U : 0U;
        Motor_Yaw.Set_External_Speed_Feedback(
            IMU_Yaw_Rate_Rel, yaw_imu_en, GIMBAL_TEST_IMU_SPEED_FEEDBACK_BLEND);
        Motor_Pitch.Set_External_Speed_Feedback(
            IMU_Pitch_Rate_Rel, pitch_imu_en, GIMBAL_TEST_IMU_SPEED_FEEDBACK_BLEND);
        // 遥测状态位：bit0 数据新鲜；bit1/2 本拍实际接入对应轴速度环。
        IMU_Active_Flags = (uint8_t)((IMU_Active_Flags & 1U) |
                                     ((yaw_imu_en != 0U) ? 2U : 0U) |
                                     ((pitch_imu_en != 0U) ? 4U : 0U));

        // ── 世界系锁角：目标角/前馈换算到电机域 ────────────────────
        // 世界系活跃时（IMU 在线且该轴目标按世界系解释）：
        //   yaw  电机目标 = 世界目标 - 底盘偏航角；电机前馈 = 世界指令 - 底盘偏航角速度
        //   pitch 软件相对角目标 = 世界目标 - 底盘俯仰角；电机目标再取反加零偏
        // 这样位置环误差直接就是"世界系角度误差"，底盘转动/点头被测量和前馈
        // 同时抵消，而不是靠纯前馈积分慢慢追（v12b 松杆锁角失效的根因）。
        const uint8_t yaw_world_active = Get_Yaw_World_Active();
        const uint8_t pitch_world_active = Get_Pitch_World_Active();
        const float yaw_world_off =
            (yaw_world_active != 0U) ? Posture->Get_Chassis_Yaw_Angle() : 0.0f;
        const float yaw_rate_off =
            (yaw_world_active != 0U) ? Posture->Get_Chassis_Yaw_Rate() : 0.0f;
        const float pitch_world_off =
            (pitch_world_active != 0U) ? Posture->Get_Chassis_Pitch_Angle() : 0.0f;
        const float pitch_rate_off =
            (pitch_world_active != 0U) ? Posture->Get_Chassis_Pitch_Rate() : 0.0f;

        // 位置环/限位管理器都在"相对底盘软件俯仰角域"里工作。
        float pitch_rel_target = Target_Pitch_Angle - pitch_world_off;

        // ⚠ 这里不能调 _Motor_Nearest_Transposition()。
        {
            // 水平零位没校准前俯仰角没有物理意义，一律不动目标。
            // 单轴台架时另一轴按冻结目标保持，不走回正状态机。
            if (Pitch_Angle_Offset_Locked && !bench_single_axis)
            {
                if (pitch_home_just_end)
                {
                    // 下一拍才交回命令目标 => 目标角连续。
                    pitch_home_just_end = false;
                    pitch_rel_target = pitch_home_goal;
                }
                pitch_rel_target = Gimbal_Pitch_Target_Manager(pitch_rel_target,
                                                               Now_Pitch_Angle,
                                                               Target_Pitch_Omega);
            }
            // 机械防撞窗口兜底（操作窗口 ⊂ 机械窗口，平时不生效）。
            Math_Constrain(&pitch_rel_target, Min_Pitch_Angle, Max_Pitch_Angle);
            // 回写世界系/相对域持久目标（管理器在边界上钳位后保持连续）。
            Target_Pitch_Angle = pitch_rel_target + pitch_world_off;
        }


        if (yaw_speed_only)
        {
            // 速控：世界系指令角速度换算到电机域（减去底盘偏航角速度）。
            Motor_Yaw.Set_Target_Omega(Target_Yaw_Omega - yaw_rate_off);
            Motor_Yaw.Set_Feedforward_Omega(0.0f);
            Motor_Yaw.Set_Inertia_Ref_Omega(Target_Yaw_Inertia_Ref_Omega);
            // 位置环不在跑，积分必须清掉，否则切回位控时会顶一下。
            Motor_Yaw.PID_Angle.Set_Integral_Error(0.0f);
        }
        else
        {
            Motor_Yaw.Set_Target_Angle(Target_Yaw_Angle - yaw_world_off);
            // ── 摇杆速度前馈（世界系指令 - 底盘实测角速度）────────────
            Motor_Yaw.Set_Feedforward_Omega(Target_Yaw_Omega - yaw_rate_off);
            // 惯量前馈参考：世界系指令角速度（不含底盘补偿）。
            Motor_Yaw.Set_Inertia_Ref_Omega(Target_Yaw_Inertia_Ref_Omega);
        }
        Motor_Pitch.Set_Target_Angle(-(pitch_rel_target + Pitch_Angle_Offset));
        // ── pitch 限位作用在速度前馈上────────────
        {
            // 回拉项与摇杆无关，任何时候都加：
            const float pitch_ff_sw = (pitch_home_armed
                ? 0.0f
                : Gimbal_Pitch_Limit_Feedforward(
                    Target_Pitch_Omega, Now_Pitch_Angle,
                    GIMBAL_TEST_PITCH_OP_MIN_ANGLE, GIMBAL_TEST_PITCH_OP_MAX_ANGLE))
                // 归位斜坡期间墙的回拉不叠加：斜坡本身就在把云台拉回窗口内，
                // 两项同向相加会把起步速度顶到斜坡速率的两三倍。
                + (((Gimbal_Pitch_Home_Ramp_Active != 0U) || bench_single_axis)
                    ? 0.0f
                    : Gimbal_Pitch_Wall_Recovery(Now_Pitch_Angle,
                        GIMBAL_TEST_PITCH_OP_MIN_ANGLE, GIMBAL_TEST_PITCH_OP_MAX_ANGLE));
            // Pitch 的编码器正方向与软件正方向相反 ⇒ 取反。
            // 归位斜坡的速率也并进来；世界系补偿项 +底盘俯仰角速度 使电机
            // 相对角跟踪 (世界目标 - 底盘俯仰)，底盘抬头时枪口仍保持世界仰角。
            Motor_Pitch.Set_Feedforward_Omega(-(pitch_ff_sw + Pitch_Home_Ramp_Rate) + pitch_rate_off);
            // 惯量前馈参考只取世界系指令角速度 + 回正斜坡速率（编码器域取反），
            // 不含限位回拉与底盘补偿：回拉是位置反馈量，底盘运动是外部扰动，
            // 混进参考角速度会在限位/底盘扰动处被差分放大成高频电流脉冲。
            Motor_Pitch.Set_Inertia_Ref_Omega(-(Target_Pitch_Omega + Pitch_Home_Ramp_Rate));
            // 墙的总速度限幅（位置环输出 + 摇杆前馈 一起限幅），按相对角执行。
            Gimbal_Pitch_Apply_Wall_Speed_Limit(Motor_Pitch, Now_Pitch_Angle);
        }
        // ── yaw 底盘角加速度惯性前馈 ─────────────────────────────────
        // 世界系 yaw 角 = 电机角 + 底盘偏航角，世界目标不变时电机需要以
        // -α_chassis 的角加速度运动（力矩 J*α/kt）。底盘急转/起停时云台自身
        // 惯量会受到反作用力矩，前馈只依赖底盘状态、不经过位置环，不改变反馈
        // 环路稳定性，用来压住"底盘一动云台就跟着晃"。
        {
            float yaw_chassis_ff = 0.0f;
            if ((yaw_world_active != 0U) && (assist_active != 0U) &&
                (Posture != nullptr))
            {
                float i_ff = -GIMBAL_TEST_YAW_INERTIA *
                             Posture->Get_Chassis_Yaw_Accel() /
                             GIMBAL_TEST_MOTOR_KT *
                             GIMBAL_TEST_CHASSIS_YAW_ACCEL_FF_GAIN;
                Math_Constrain(&i_ff, -GIMBAL_TEST_CHASSIS_YAW_ACCEL_FF_MAX,
                               GIMBAL_TEST_CHASSIS_YAW_ACCEL_FF_MAX);
                yaw_chassis_ff = i_ff;
            }
            Motor_Yaw.Set_Feedforward_Current(yaw_chassis_ff);
        }

        // ── 俯仰轴重力补偿 ───────────────────────────────────────────
        {
            // 模型加零点偏置：I = SIGN * K * sin(世界仰角 + 重力模型相位偏置)。
            // 重力力矩取决于枪口相对世界水平的角度，底盘俯仰时应加底盘俯仰角。
            const float gravity_angle =
                Now_Pitch_Angle +
                (((Posture != nullptr) && (Posture->Get_World_Ready() != 0U))
                     ? Posture->Get_Chassis_Pitch_Angle() : 0.0f);
            float gravity_ff = GIMBAL_TEST_PITCH_GRAVITY_FF_SIGN * GIMBAL_TEST_PITCH_GRAVITY_FF *
                              arm_sin_f32(gravity_angle + GIMBAL_TEST_PITCH_GRAVITY_FF_ANGLE_OFFSET);
            Math_Constrain(&gravity_ff, -GIMBAL_TEST_PITCH_GRAVITY_FF_MAX,
                           GIMBAL_TEST_PITCH_GRAVITY_FF_MAX);
            // pitch 底盘角加速度惯性前馈：软件俯仰角 = 世界角 - 底盘俯仰角，
            // 电机编码器域再取反 ⇒ 编码器目标加速度 = +α_chassis，力矩 +J*α/kt。
            float pitch_chassis_ff = 0.0f;
            if ((pitch_world_active != 0U) && (assist_active != 0U) &&
                (Posture != nullptr))
            {
                float i_ff = GIMBAL_TEST_PITCH_INERTIA *
                             Posture->Get_Chassis_Pitch_Accel() /
                             GIMBAL_TEST_MOTOR_KT *
                             GIMBAL_TEST_CHASSIS_PITCH_ACCEL_FF_GAIN;
                Math_Constrain(&i_ff, -GIMBAL_TEST_CHASSIS_PITCH_ACCEL_FF_MAX,
                               GIMBAL_TEST_CHASSIS_PITCH_ACCEL_FF_MAX);
                pitch_chassis_ff = i_ff;
            }
            float total_ff = gravity_ff + pitch_chassis_ff;
            Math_Constrain(&total_ff, -GIMBAL_TEST_PITCH_CURRENT_MAX,
                           GIMBAL_TEST_PITCH_CURRENT_MAX);
            Motor_Pitch.Set_Feedforward_Current(total_ff);
            Gimbal_Pitch_Gravity_FF = gravity_ff;
        }
    }
#endif /* !LAUNCHER_BENCH */
}

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
