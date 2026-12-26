/**
 * @file crt_chassis.cpp
 * @author yssickjgd (1345578933@qq.com)
 * @brief 底盘电控 — 麦轮版 (基于 yssickjgd 1.2 舵轮底盘改造)
 * @version 2.0
 * @date 2023-08-29 0.1 23赛季定稿
 * @date 2023-11-19 1.1 修改为四轮底盘
 * @date 2024-01-17 1.2 新增速度规划等算法, 将各个算法解耦合
 * @date 2026-08-22 2.0 改造为四轮麦克纳姆轮底盘, 删除所有舵向电机
 *
 * @copyright USTC-RoboWalker (c) 2023-2026
 *
 */

/**
 * @brief 轮组编号 (麦轮, X 型布局)
 * 俯视车头朝上, +X 车右, +Y 车头, +Z 朝上, 角度从 +X 向 +Y 逆时针为正。
 * 左前=wheel[2]/0x201, 右前=wheel[3]/0x202, 左后=wheel[1]/0x204, 右后=wheel[0]/0x203。
 *
 * Wheel_Position_Angle[i] 是第 i 个轮心绕底盘中心的实车方位角。
 * Wheel_Azimuth[i] 是第 i 个电机原始正转时的有效推力方向角; 原 Wheel_Direction 的
 * 左侧电机 -1 已折进角度, 所以 Wheel_Azimuth 不再等于“轮子往车头滚时的物理方向”。
 */

/* Includes ------------------------------------------------------------------*/

#include "crt_chassis.h"

#include <math.h>

/* Private macros ------------------------------------------------------------*/

/* Private types -------------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/

/* Private function declarations ---------------------------------------------*/

/* Function prototypes -------------------------------------------------------*/

/**
 * @brief 底盘初始化
 *
 * @param __Chassis_Control_Type 底盘控制方式, 改成麦轮方式
 * @param __Speed 底盘速度限制最大值
 */
void Class_Chassis::Init()
{
    // 四轮独立轮速 PID: 目标来自运动学逆解, 反馈是该轮编码器实测转速, 输出轮端力矩 N·m。
    for (int i = 0; i < 4; i++)
    {
        PID_Wheel[i].Init(Params::chassis_wheel_pid_kp[i],
                          Params::chassis_wheel_pid_ki[i],
                          Params::chassis_wheel_pid_kd[i],
                          Params::chassis_wheel_pid_feedforward[i],
                          Params::chassis_wheel_pid_i_out_max[i],
                          Params::chassis_wheel_pid_out_max[i],
                          Params::chassis_wheel_pid_d_t[i],
                          Params::chassis_wheel_pid_dead_zone[i],
                          0.0f, 0.0f, 0.0f,
                          PID_D_First_DISABLE,
                          Params::chassis_wheel_pid_anti_windup[i]);
    }

    // 偏航角外环: 角度误差 rad -> 角速度修正 rad/s。
    PID_YawAngle.Init(Params::chassis_yaw_angle_kp,
                      Params::chassis_yaw_angle_ki,
                      Params::chassis_yaw_angle_kd,
                      Params::chassis_yaw_angle_feedforward,
                      Params::chassis_yaw_angle_i_out_max,
                      Params::chassis_yaw_angle_out_max,
                      Params::chassis_yaw_angle_d_t,
                      0.0f, 0.0f, 0.0f, 0.0f,
                      PID_D_First_DISABLE,
                      Params::chassis_yaw_angle_anti_windup);

    // 轮向电机初始化 (C620 × 4, 麦轮无需舵向电机)
    // 减速比在 params.yaml 的 chassis.gearbox_rate —— 换减速箱只改那里
    // 2026-12-23 CAN1/CAN2 互换：底盘 4 轮走 CAN2（命令帧 0x200）。
    Motor_Wheel[0].Init(&hcan2, Motor_DJI_ID_0x203, Motor_DJI_Control_Method_CURRENT, Params::chassis_gearbox_rate, Motor_DJI_Power_Limit_Status_ENABLE, Params::motor_c620_current_max);
    Motor_Wheel[1].Init(&hcan2, Motor_DJI_ID_0x204, Motor_DJI_Control_Method_CURRENT, Params::chassis_gearbox_rate, Motor_DJI_Power_Limit_Status_ENABLE, Params::motor_c620_current_max);
    Motor_Wheel[2].Init(&hcan2, Motor_DJI_ID_0x201, Motor_DJI_Control_Method_CURRENT, Params::chassis_gearbox_rate, Motor_DJI_Power_Limit_Status_ENABLE, Params::motor_c620_current_max);
    Motor_Wheel[3].Init(&hcan2, Motor_DJI_ID_0x202, Motor_DJI_Control_Method_CURRENT, Params::chassis_gearbox_rate, Motor_DJI_Power_Limit_Status_ENABLE, Params::motor_c620_current_max);
}

/**
 * @brief TIM定时器中断定期检测电机是否存活
 *
 */
void Class_Chassis::TIM_100ms_Alive_PeriodElapsedCallback()
{
    for (int i = 0; i < 4; i++)
    {
        Motor_Wheel[i].TIM_100ms_Alive_PeriodElapsedCallback();
    }
    _Stationary_Gyro_Bias_Update();
}

/**
 * @brief 静止确认与陀螺三轴在线零偏更新门控，由 100 ms 存活回调调用。
 *
 * 只有底盘处于使能、操作手原始目标全为 0、四轮在线且四个编码器角速度都接近 0，
 * 连续保持 0.5 s 才允许 AHRS 累计残余角速度。任何一拍不满足立即撤销许可，
 * AHRS 同步清空半窗累计；因此行驶、旋转、制动过程中都不会污染零偏。
 */
void Class_Chassis::_Stationary_Gyro_Bias_Update()
{
    if (AHRS_Chassis == nullptr)
    {
        Stationary_Gyro_Ticks = 0U;
        return;
    }
    if (AHRS_Chassis->Get_Status() != AHRS_BMI088_Status_ENABLE)
    {
        Stationary_Gyro_Ticks = 0U;
        AHRS_Chassis->Set_Zero_Rate_Update(false);
        return;
    }

    constexpr float kStationaryWheelOmegaMax = 0.2f;  // rad/s，约为轮缘线速度 0.015 m/s
    constexpr uint16_t kStationaryHoldTicks = 5U;     // 5 × 100 ms = 0.5 s
    const bool command_zero =
        fabsf(Target_Velocity_X) < 0.001f &&
        fabsf(Target_Velocity_Y) < 0.001f &&
        fabsf(Target_Omega)      < 0.001f;
    bool stationary = (Chassis_Control_Type == Chassis_Control_Type_NORMAL) && command_zero;
    if (stationary)
    {
        for (int i = 0; i < 4; i++)
        {
            const float wheel_omega = Motor_Wheel[i].Get_Now_Omega();
            if (Motor_Wheel[i].Get_Status() != Motor_DJI_Status_ENABLE ||
                isnan(wheel_omega) || fabsf(wheel_omega) > kStationaryWheelOmegaMax)
            {
                stationary = false;
                break;
            }
        }
    }

    if (!stationary)
    {
        Stationary_Gyro_Ticks = 0U;
        AHRS_Chassis->Set_Zero_Rate_Update(false);
        return;
    }
    if (Stationary_Gyro_Ticks < kStationaryHoldTicks) ++Stationary_Gyro_Ticks;
    if (Stationary_Gyro_Ticks >= kStationaryHoldTicks)
    {
        AHRS_Chassis->Set_Zero_Rate_Update(true);
    }
}

/**
 * @brief TIM定时器中断解算回调函数
 *
 */
void Class_Chassis::TIM_2ms_Resolution_PeriodElapsedCallback()
{
    /* [2026-09-15 修复] 陀螺仪未就绪时跳过自身解算
     * 原因: 上电后 BMI088 需要 1000ms 零偏校准, 期间 Get_Angle_Pitch/Roll 是初值 0,
     *       Get_Omega_Z 也是初值 0 (Status==DISABLE 时), 此时 PID 反馈全为 0 但 PID 内部
     *       状态未定义, 容易产生残量输出, 表现就是"上电后慢慢开始转".
     * 改为: AHRS 未 ENABLE 时直接 return, 不更新 Now_Velocity/X/Y/Omega 也不更新 Angle_*,
     *       保留上一周期 (或初值 0) 的状态, 直到 AHRS 就绪再开始真实解算.
     */
    if (AHRS_Chassis == nullptr ||
        AHRS_Chassis->Get_Status() != AHRS_BMI088_Status_ENABLE)
    {
        return;
    }

    Self_Resolution();
}

/**
 * @brief TIM定时器中断控制回调函数
 *
 */
void Class_Chassis::TIM_2ms_Control_PeriodElapsedCallback()
{  
    // 从静止保持切回运动要快：控制周期一看到非零原始指令，立即撤销零速许可，
    // 不等 100 ms 存活节拍，避免起步头几拍的真实转动被静止保持吞掉。
    if (Stationary_Gyro_Ticks != 0U && AHRS_Chassis != nullptr)
    {
        const bool command_active =
            fabsf(Target_Velocity_X) >= 0.001f ||
            fabsf(Target_Velocity_Y) >= 0.001f ||
            fabsf(Target_Omega)      >= 0.001f;
        if (command_active)
        {
            Stationary_Gyro_Ticks = 0U;
            AHRS_Chassis->Set_Zero_Rate_Update(false);
        }
    }
    Velocity_Ramp_Update();

    Velocity_Trim_Update();

    Yaw_Angle_Loop_Update();

    Kinematics_Inverse_Resolution();

    Output_To_Dynamics();

    // 轮端力矩换算电流、前馈、刹停、输出与功率限制都在这里一次完成。
    Output_To_Motor();
}

/**
 * @brief 自身解算 (麦轮平动正解算 + AHRS 姿态反馈)
 *
 * 自转角速度不从轮速反推(麦轮编码器只能直接给平动的最小二乘反馈), 用陀螺仪:
 * Get_Now_AHRS_Omega() / Angle_Pitch / Angle_Roll。
 *
 */
void Class_Chassis::Self_Resolution()
{
    // 根据轮向电机编码器计算底盘速度 (麦轮下舵向固定为 Wheel_Azimuth[i])

    Now_Velocity_X = 0.0f;
    Now_Velocity_Y = 0.0f;

    // 死区检测: 4 个电机转速都很小时, 强制底盘速度为 0,
    // 避免编码器零点噪声/静摩擦残量使 PID 输入不为零导致电机空转
    float max_wheel_omega_abs = 0.0f;
    for (int i = 0; i < 4; i++)
    {
        max_wheel_omega_abs = fmaxf(max_wheel_omega_abs, fabsf(Motor_Wheel[i].Get_Now_Omega()));
    }
    bool chassis_is_still = (max_wheel_omega_abs < Params::chassis_stop_omega_deadband);

    // 麦轮正解（最小二乘）：ω_i*R = vx*cos(az_i) + vy*sin(az_i)（自转项因 Σcos=Σsin=0 抵消）。
    // 法方程对角为 Σcos²、Σsin²；±45° 布局下两者都等于 2，不是 4。
    // 2026-12-27 v12 修复：原代码直接除以 4，把真实速度算成一半（影响遥测/视觉/trim 反馈）。
    float sum_cos2 = 0.0f;
    float sum_sin2 = 0.0f;
    for (int i = 0; i < 4; i++)
    {
        const float c = arm_cos_f32(Wheel_Azimuth[i]);
        const float s = arm_sin_f32(Wheel_Azimuth[i]);
        sum_cos2 += c * c;
        sum_sin2 += s * s;
    }
    if (sum_cos2 < 1e-3f) sum_cos2 = 1.0f;
    if (sum_sin2 < 1e-3f) sum_sin2 = 1.0f;

    for (int i = 0; i < 4; i++)
    {
        // 麦轮: 推力方向固定为 Wheel_Azimuth[i]; 已无 Wheel_Direction, 编码器原始正转即本模型正转
        float steer_angle = Wheel_Azimuth[i];
        float wheel_omega = Motor_Wheel[i].Get_Now_Omega();

        if (!chassis_is_still)
        {
            Now_Velocity_X += wheel_omega * arm_cos_f32(steer_angle) * Wheel_Radius;
            Now_Velocity_Y += wheel_omega * arm_sin_f32(steer_angle) * Wheel_Radius;
        }
    }
    Now_Velocity_X /= sum_cos2;
    Now_Velocity_Y /= sum_sin2;

    // 姿态解算 (来自陀螺仪, 带 NaN 保护)
    float pitch = -AHRS_Chassis->Get_Angle_Pitch();
    float roll = AHRS_Chassis->Get_Angle_Roll();
    if (isnan(pitch) == true || isnan(roll) == true)
    {
        Angle_Pitch = 0.0f;
        Angle_Roll = 0.0f;
    }
    else
    {
        Angle_Pitch = pitch;
        Angle_Roll = roll;
    }

    // 竖直向上的单位向量在底盘坐标(+X 右, +Y 前, +Z 上)的分量(斜坡法向, 与重力反向)。
    // AHRS 仍是旧的车体轴(前/左/上): 旧 forward=pitch 方向, 旧 left=-sin(roll)。
    // 换到新底盘轴: +X右 = -旧左 = +sin(roll); +Y前 = 旧前 = sin(pitch)cos(roll)。
    // 水平静止时为 (0,0,1)。
    Slope_Direction_X = arm_sin_f32(roll);
    Slope_Direction_Y = arm_sin_f32(pitch) * arm_cos_f32(roll);
    Slope_Direction_Z = arm_cos_f32(pitch) * arm_cos_f32(roll);

}

/**
 * @brief 偏航控制：有旋转指令时只跟踪速度；无旋转指令时把停稳处锁为新航向并保持直行。
 */
void Class_Chassis::Yaw_Angle_Loop_Update()
{
    constexpr float kRotationRequestEpsilon = 0.001f;
    constexpr float kOmegaFeedforwardEpsilon = 0.01f;
    constexpr float kYawLockOmegaMax = 0.15f;        // rad/s，低于它认为旋转已停稳
    constexpr uint16_t kYawLockWaitMaxTicks = 200U;  // 2 ms × 200 = 0.4 s 最长等待

    const bool gyro_ok = (AHRS_Chassis != nullptr) &&
                         (AHRS_Chassis->Get_Status() == AHRS_BMI088_Status_ENABLE);
    if (!gyro_ok)
    {
        Gyro_Yaw_Angle_Valid = false;
        Yaw_Angle_Hold_Ready = false;
        Yaw_Lock_Settle_Ticks = 0U;
        Effective_Target_Omega = Target_Omega_Smooth;  // 没陀螺角度时退化为原来的速度模式
        PID_YawAngle.Set_Target(0.0f);
        PID_YawAngle.Set_Now(0.0f);
        PID_YawAngle.Set_Integral_Error(0.0f);
        PID_YawAngle.TIM_Calculate_PeriodElapsedCallback();
        return;
    }

    // BMI088 的 Angle_Yaw 是 ±π 的融合角, 且其正方向与执行器正角速度相反。
    // 先取反到执行器同向, 再按相邻拍增量展开成连续角, 跨 ±π 时不会跳成几千度误差。
    const float raw_yaw = -AHRS_Chassis->Get_Angle_Yaw();
    if (!Gyro_Yaw_Angle_Valid)
    {
        Gyro_Yaw_Raw_Prev = raw_yaw;
        Gyro_Yaw_Angle = raw_yaw;
        Gyro_Yaw_Angle_Valid = true;
    }
    else
    {
        float delta = raw_yaw - Gyro_Yaw_Raw_Prev;
        while (delta > PI)  delta -= 2.0f * PI;
        while (delta < -PI) delta += 2.0f * PI;
        Gyro_Yaw_Angle += delta;
        Gyro_Yaw_Raw_Prev = raw_yaw;
    }

    const bool disabled = (Chassis_Control_Type == Chassis_Control_Type_DISABLE);
    const bool dead_zone = !disabled &&
        fabsf(Target_Velocity_X_Smooth) < 0.01f &&
        fabsf(Target_Velocity_Y_Smooth) < 0.01f &&
        fabsf(Target_Omega_Smooth)    < 0.01f;
    if (disabled || dead_zone)
    {
        Yaw_Angle_Hold_Ready = false;
        Yaw_Lock_Settle_Ticks = 0U;
        Effective_Target_Omega = 0.0f;
        PID_YawAngle.Set_Target(0.0f);
        PID_YawAngle.Set_Now(0.0f);
        PID_YawAngle.Set_Integral_Error(0.0f);
        PID_YawAngle.TIM_Calculate_PeriodElapsedCallback();
        return;
    }

    const float omega_ff = Target_Omega_Smooth;
    const bool operator_requests_rotation = fabsf(Target_Omega) >= kRotationRequestEpsilon;
    const bool omega_feedforward_active = fabsf(omega_ff) >= kOmegaFeedforwardEpsilon;

    // 旋转指令存在：只把斜坡后的手柄角速度送给轮速逆解，不累加角度、不运行位置环。
    // 实际追不上时，下一拍仍然只追当时的手柄速度，不会留下以后再补的角度。
    if (operator_requests_rotation || omega_feedforward_active)
    {
        Yaw_Angle_Hold_Ready = false;
        Yaw_Lock_Settle_Ticks = 0U;
        PID_YawAngle.Set_Target(0.0f);
        PID_YawAngle.Set_Now(0.0f);
        PID_YawAngle.Set_Integral_Error(0.0f);
        PID_YawAngle.TIM_Calculate_PeriodElapsedCallback();
        Effective_Target_Omega = omega_ff;
        return;
    }

    // 手柄已松开、旋转前馈也降到 0，但惯性和制动可能还在转。只等很短一段时间，
    // 等车体基本停稳再把“当前实际航向”锁成新的直行保持目标，避免刚松手就回拉。
    if (!Yaw_Angle_Hold_Ready)
    {
        const float yaw_rate = Get_Now_AHRS_Omega();
        if ((fabsf(yaw_rate) > kYawLockOmegaMax) &&
            (Yaw_Lock_Settle_Ticks < kYawLockWaitMaxTicks))
        {
            ++Yaw_Lock_Settle_Ticks;
            PID_YawAngle.Set_Target(0.0f);
            PID_YawAngle.Set_Now(0.0f);
            PID_YawAngle.Set_Integral_Error(0.0f);
            PID_YawAngle.TIM_Calculate_PeriodElapsedCallback();
            Effective_Target_Omega = omega_ff;
            return;
        }
        Target_Gyro_Yaw_Angle = Gyro_Yaw_Angle;
        Yaw_Angle_Hold_Ready = true;
        Yaw_Lock_Settle_Ticks = 0U;
        PID_YawAngle.Set_Integral_Error(0.0f);
    }

    // 直行保持：目标固定为锁角时的航向；车实际偏多少，角度 PID 的输出就是多少修正。
    PID_YawAngle.Set_Target(Target_Gyro_Yaw_Angle);
    PID_YawAngle.Set_Now(Gyro_Yaw_Angle);
    PID_YawAngle.TIM_Calculate_PeriodElapsedCallback();
    float omega_trim = PID_YawAngle.Get_Out();
    if (isnan(omega_trim)) omega_trim = 0.0f;
    Effective_Target_Omega = omega_trim;
}

/**
 * @brief 平动速度闭环修正（PI）
 *
 * 误差 = 斜坡后的目标速度 - 编码器正解速度（Now_Velocity_X/Y，v12 已修正为真实值）。
 * 输出 Velocity_Trim_X/Y 叠加进逆解，补偿开环轮速跟踪差、轮间差异与小陀螺时的平移漂移。
 * 失能 / 零指令死区 / 松杆刹停时清零，避免残留修正量在下次起步时产生冲击。
 */
void Class_Chassis::Velocity_Trim_Update()
{
    const bool disabled = (Chassis_Control_Type == Chassis_Control_Type_DISABLE);
    const bool dead_zone = !disabled &&
        fabsf(Target_Velocity_X_Smooth) < 0.01f &&
        fabsf(Target_Velocity_Y_Smooth) < 0.01f &&
        fabsf(Target_Omega_Smooth)    < 0.01f;
    // 松杆后 Output_To_Motor 立即切反向刹停，不经过轮速 PID；此时清掉 trim，
    // 避免下次起步带上一轮残留的修正量。
    const bool operator_released =
        fabsf(Target_Velocity_X) < 0.001f &&
        fabsf(Target_Velocity_Y) < 0.001f &&
        fabsf(Target_Omega)      < 0.001f;
    if (disabled || dead_zone || operator_released)
    {
        Velocity_Trim_X = 0.0f;
        Velocity_Trim_Y = 0.0f;
        Velocity_Trim_Int_X = 0.0f;
        Velocity_Trim_Int_Y = 0.0f;
        return;
    }

    constexpr float kDt = 0.002f;
    const float kp = Params::chassis_velocity_trim_kp;
    const float ki = Params::chassis_velocity_trim_ki;
    const float out_max = Params::chassis_velocity_trim_max;
    const float i_max = Params::chassis_velocity_trim_i_max;

    // 误差 = 斜坡后的目标速度 - 编码器正解速度（v12 已修正为真实值）
    const float ex = Target_Velocity_X_Smooth - Now_Velocity_X;
    const float ey = Target_Velocity_Y_Smooth - Now_Velocity_Y;

    Velocity_Trim_Int_X += ki * ex * kDt;
    Velocity_Trim_Int_Y += ki * ey * kDt;
    if (Velocity_Trim_Int_X >  i_max) Velocity_Trim_Int_X =  i_max;
    if (Velocity_Trim_Int_X < -i_max) Velocity_Trim_Int_X = -i_max;
    if (Velocity_Trim_Int_Y >  i_max) Velocity_Trim_Int_Y =  i_max;
    if (Velocity_Trim_Int_Y < -i_max) Velocity_Trim_Int_Y = -i_max;

    float trim_x = kp * ex + Velocity_Trim_Int_X;
    float trim_y = kp * ey + Velocity_Trim_Int_Y;
    if (trim_x >  out_max) trim_x =  out_max;
    if (trim_x < -out_max) trim_x = -out_max;
    if (trim_y >  out_max) trim_y =  out_max;
    if (trim_y < -out_max) trim_y = -out_max;
    Velocity_Trim_X = trim_x;
    Velocity_Trim_Y = trim_y;
}

/**
 * @brief 运动学逆解算 (麦轮: 反解到每个轮子的"沿推力方向"的线速度)
 *
 */
void Class_Chassis::Kinematics_Inverse_Resolution()
{
    // 逆解使用「斜坡目标 + 速度闭环修正」：trim 直接叠加在轮速目标上，闭环补跟踪差/打滑。
    const float vx_cmd = Target_Velocity_X_Smooth + Velocity_Trim_X;
    const float vy_cmd = Target_Velocity_Y_Smooth + Velocity_Trim_Y;
    for (int i = 0; i < 4; i++)
    {
        // 轮心速度（由平动+转动合成）
        float vx_c = vx_cmd - Effective_Target_Omega * Wheel_To_Core_Distance[i] * arm_sin_f32(Wheel_Position_Angle[i]);
        float vy_c = vy_cmd + Effective_Target_Omega * Wheel_To_Core_Distance[i] * arm_cos_f32(Wheel_Position_Angle[i]);
        
        // 沿推力方向投影
        float v_linear = vx_c * arm_cos_f32(Wheel_Azimuth[i]) + vy_c * arm_sin_f32(Wheel_Azimuth[i]);
        
        // 转换为轮子角速度（带符号）
        Target_Wheel_Omega[i] = v_linear / Wheel_Radius;
    }
}

/**
 * @brief 输出到动力学状态
 *
 */
void Class_Chassis::Output_To_Dynamics()
{
    const bool disabled = (Chassis_Control_Type == Chassis_Control_Type_DISABLE);
    const bool dead_zone = !disabled &&
        fabsf(Target_Velocity_X_Smooth) < 0.01f &&
        fabsf(Target_Velocity_Y_Smooth) < 0.01f &&
        fabsf(Target_Omega_Smooth)    < 0.01f;

    // 失能或零指令死区: 四轮 PID 清零; 零指令随后由 Dynamics 反向电流刹停。
    if (disabled || dead_zone)
    {
        for (int i = 0; i < 4; i++)
        {
            PID_Wheel[i].Set_Target(0.0f);
            PID_Wheel[i].Set_Now(0.0f);
            PID_Wheel[i].Set_Integral_Error(0.0f);
            PID_Wheel[i].TIM_Calculate_PeriodElapsedCallback();
            Wheel_PID_Sign[i] = 0;
        }
        return;
    }

    for (int i = 0; i < 4; i++)
    {
        const float target_omega = Target_Wheel_Omega[i];
        int32_t sign = 0;
        if (target_omega > 0.0f) sign = 1;
        else if (target_omega < 0.0f) sign = -1;
        if (sign == 0 || sign != Wheel_PID_Sign[i])
        {
            PID_Wheel[i].Set_Integral_Error(0.0f);
            Wheel_PID_Sign[i] = sign;
        }
        float now_omega = Motor_Wheel[i].Get_Now_Omega();
        if (isnan(now_omega)) now_omega = 0.0f;
        PID_Wheel[i].Set_Target(target_omega);
        PID_Wheel[i].Set_Now(now_omega);
        PID_Wheel[i].TIM_Calculate_PeriodElapsedCallback();
    }
}

/**
 * @brief 计算四轮目标电流并直接输出到电机、执行功率限制
 *
 */
void Class_Chassis::Output_To_Motor()
{
    const bool disabled = (Chassis_Control_Type == Chassis_Control_Type_DISABLE);
    const bool dead_zone = !disabled &&
        fabsf(Target_Velocity_X_Smooth) < 0.01f &&
        fabsf(Target_Velocity_Y_Smooth) < 0.01f &&
        fabsf(Target_Omega_Smooth)    < 0.01f;
    // 操作手已经松杆，但平滑目标还在沿斜坡衰减。此时继续走轮速 PID 会追着
    // 下降的假目标走，真实车速跟不上就变成慢慢溜；松杆当拍就应改用反向制动。
    const bool operator_released =
        fabsf(Target_Velocity_X) < 0.001f &&
        fabsf(Target_Velocity_Y) < 0.001f &&
        fabsf(Target_Omega)      < 0.001f;
    const float MAX_CURRENT_STEP = 0.5f;  // 每 2 ms 电流指令最多变化 0.5 A

    if (disabled)
    {
        // 失能: 清掉电流和斜率状态, 下面发 0。
        Stop_Brake_Use_Translation = false;
        for (int i = 0; i < 4; i++)
        {
            Target_Wheel_Current[i] = 0.0f;
            Last_Target_Wheel_Current[i] = 0.0f;
        }
    }
    else if (dead_zone || operator_released)
    {
        // 松杆或平滑目标进入零死区后主动刹停: 不走轮速 PID, 按各轮实测转速给反向电流。
        const float STOP_BRAKE_GAIN = Stop_Brake_Use_Translation
                                      ? Params::chassis_stop_brake_translation_gain
                                      : Params::chassis_stop_brake_gain;
        const float STOP_BRAKE_CURRENT_MAX = Stop_Brake_Use_Translation
                                             ? Params::chassis_stop_brake_translation_current_max
                                             : Params::chassis_stop_brake_current_max;
        const float STOP_BRAKE_OMEGA_DEADBAND = Params::chassis_stop_brake_omega_deadband;
        for (int i = 0; i < 4; i++)
        {
            const float raw_omega = Motor_Wheel[i].Get_Now_Omega();
            float brake_current = 0.0f;
            if (fabsf(raw_omega) > STOP_BRAKE_OMEGA_DEADBAND)
            {
                brake_current = -STOP_BRAKE_GAIN * raw_omega;
                if (brake_current >  STOP_BRAKE_CURRENT_MAX) brake_current =  STOP_BRAKE_CURRENT_MAX;
                if (brake_current < -STOP_BRAKE_CURRENT_MAX) brake_current = -STOP_BRAKE_CURRENT_MAX;
            }
            // 起步基准取电机实测电流，不能拿功率限制前的请求电流。驱动时请求可能
            // 已到 ±20 A，而功率环实际只放行了几安；沿用请求值会让斜率限制先把
            // 反向制动"退"过零点，前几十毫秒仍在按原方向驱动，表现为平动溜车。
            float current_now = Motor_Wheel[i].Get_Now_Current();
            if (isnan(current_now)) current_now = 0.0f;
            const float current_max = Motor_Wheel[i].Get_Current_Max();
            if (current_now >  current_max) current_now =  current_max;
            if (current_now < -current_max) current_now = -current_max;
            float step = brake_current - current_now;
            if (step >  MAX_CURRENT_STEP) step =  MAX_CURRENT_STEP;
            if (step < -MAX_CURRENT_STEP) step = -MAX_CURRENT_STEP;
            float next_current = current_now + step;
            if (fabsf(next_current) < 0.005f) next_current = 0.0f;
            Last_Target_Wheel_Current[i] = next_current;
            Target_Wheel_Current[i] = next_current;
        }
    }
    else
    {
        // 按操作手原始指令记住这次运动的类型；松手后原始目标变0时不改标志，
        // 让斜坡衰减到零进入刹停分支时仍使用这次运动对应的刹停强度。
        const bool commanded_translation =
            fabsf(Target_Velocity_X) > 0.001f || fabsf(Target_Velocity_Y) > 0.001f;
        const bool commanded_rotation = fabsf(Target_Omega) > 0.001f;
        if (commanded_rotation)
        {
            Stop_Brake_Use_Translation = false; // 旋转或混合运动用普通刹停参数
        }
        else if (commanded_translation)
        {
            Stop_Brake_Use_Translation = true;  // 只有纯平移指令才用平移刹停参数
        }

        // 底盘斜坡重力前馈（备用, 当前 gravity_comp_scale=0 不生效）。
        float gravity_force_x = 0.0f;
        float gravity_force_y = 0.0f;
        const float slope_tangent = sqrtf(Slope_Direction_X * Slope_Direction_X +
                                          Slope_Direction_Y * Slope_Direction_Y);
        if (Slope_Direction_Z > 0.3f && slope_tangent > Params::chassis_gravity_comp_deadband)
        {
            const float gravity_comp_gain = Params::chassis_mass * Params::chassis_gravity_acceleration
                                          * Params::chassis_gravity_comp_scale
                                          * Params::chassis_gravity_comp_sign;
            gravity_force_x = gravity_comp_gain * Slope_Direction_X;
            gravity_force_y = gravity_comp_gain * Slope_Direction_Y;
            const float gravity_force_abs = sqrtf(gravity_force_x * gravity_force_x +
                                                  gravity_force_y * gravity_force_y);
            const float gravity_force_max = Params::chassis_gravity_comp_force_max;
            if (gravity_force_abs > gravity_force_max)
            {
                const float scale = gravity_force_max / gravity_force_abs;
                gravity_force_x *= scale;
                gravity_force_y *= scale;
            }
        }

        for (int i = 0; i < 4; i++)
        {
            float omega_now = Motor_Wheel[i].Get_Now_Omega();
            if (isnan(omega_now)) omega_now = 0.0f;

            // 四轮轮速 PID 输出的是轮端力矩指令 N·m。
            float torque_cmd = PID_Wheel[i].Get_Out();
            if (isnan(torque_cmd)) torque_cmd = 0.0f;

            // 备用斜坡重力前馈: 整车前馈力投影到该轮方向, 乘轮半径得力臂扭矩。
            const float gravity_force_wheel =
                gravity_force_x * arm_cos_f32(Wheel_Azimuth[i]) +
                gravity_force_y * arm_sin_f32(Wheel_Azimuth[i]);
            torque_cmd += gravity_force_wheel * Wheel_Radius;

            // M3508: 输出力矩 = 电流 × torque_constant, 所以电流 = 力矩 / torque_constant。
            float current = torque_cmd / Params::chassis_torque_constant;

            // 动摩擦前馈: 沿目标转动方向补一个很小的经验电流, 单位 A。
            if (Target_Wheel_Omega[i] > Wheel_Resistance_Omega_Threshold)
                current += Dynamic_Resistance_Wheel_Current[i];
            else if (Target_Wheel_Omega[i] < -Wheel_Resistance_Omega_Threshold)
                current -= Dynamic_Resistance_Wheel_Current[i];
            else
                current += omega_now / Wheel_Resistance_Omega_Threshold
                         * Dynamic_Resistance_Wheel_Current[i];

            // 电流指令变化率限制: 每 2 ms 最多变化 ±0.5 A, 不是幅值上限。
            float step = current - Last_Target_Wheel_Current[i];
            if (step >  MAX_CURRENT_STEP) step =  MAX_CURRENT_STEP;
            if (step < -MAX_CURRENT_STEP) step = -MAX_CURRENT_STEP;
            current = Last_Target_Wheel_Current[i] + step;
            Last_Target_Wheel_Current[i] = current;
            Target_Wheel_Current[i] = current;
        }
    }

    // 把刚算出的四轮目标电流发给 C620; 失能时强制发 0。
    for (int i = 0; i < 4; i++)
    {
        Motor_Wheel[i].Set_Control_Method(Motor_DJI_Control_Method_CURRENT);
        Motor_Wheel[i].Set_Target_Current(disabled ? 0.0f : Target_Wheel_Current[i]);
    }

    // 每个电机先算本拍的预测功率, 再按底盘总可用功率统一下发功率因数。
    for (int i = 0; i < 4; i++)
    {
        Motor_Wheel[i].TIM_Calculate_PeriodElapsedCallback();
    }

    _Power_Limit_Control();

    // 各电机按 Wheel_Factor 限功率、钳到 Current_Max=20A, 最后才生成发往电调的电流帧。
    for (int i = 0; i < 4; i++)
    {
        Motor_Wheel[i].TIM_Power_Limit_After_Calculate_PeriodElapsedCallback();
    }
}

/**
 * @brief 功率控制
 *
 */
void Class_Chassis::_Power_Limit_Control()
{
    // 外环直接给出修正后的功率上限；该值就是本次功率限制的目标，不再有功率PID内环。
    Power_Budget = Power_Limit_Max;
    if (Chassis_Control_Type == Chassis_Control_Type_DISABLE)
    {
        Wheel_Factor = 1.0f;
        return;
    }

    // 求出0~1的公共电流缩放系数k。四轮原目标电流均乘同一个k，保持轮间电流/力矩比例。
    Wheel_Factor = __Calculate_Power_Scale(Power_Budget);
    if (Wheel_Factor < 0.0f) Wheel_Factor = 0.0f;
    if (Wheel_Factor > 1.0f) Wheel_Factor = 1.0f;

    for (int i = 0; i < 4; i++)
    {
        float requested_current = Motor_Wheel[i].Get_Target_Current();
        const float current_max = Motor_Wheel[i].Get_Current_Max();
        if (requested_current > current_max) requested_current = current_max;
        if (requested_current < -current_max) requested_current = -current_max;
        // 实际写入电调的值 = 轮速PID算出的目标电流 × k。
        Motor_Wheel[i].Set_Target_Current(requested_current * Wheel_Factor);
    }
}

/**
 * @brief 用四轮功率模型反解公共电流缩放系数k
 *
 * 单轮模型: P_i(kI_i)=K2*I_i^2*k^2 + K0*I_i*w_i*k + (K1*w_i^2+A)。
 * 四轮求和: P(k)=a*k^2+b*k+c。I_i为功率限制前轮速PID给出的目标电流，w_i为实测转子角速度。
 * k限定0~1；若k=1时总功率就不超过目标，返回1不放大电流。若超限，取使总功率等于目标的较大根。
 */
float Class_Chassis::__Calculate_Power_Scale(float power_target)
{
    float a = 0.0f;
    float b = 0.0f;
    float c = 0.0f;
    for (int i = 0; i < 4; i++)
    {
        float current = Motor_Wheel[i].Get_Target_Current();
        const float current_max = Motor_Wheel[i].Get_Current_Max();
        if (current > current_max) current = current_max;
        if (current < -current_max) current = -current_max;
        const float omega = Motor_Wheel[i].Get_Rotor_Omega();
        const float k0 = Motor_Wheel[i].Get_Power_K_0();
        const float k1 = Motor_Wheel[i].Get_Power_K_1();
        const float k2 = Motor_Wheel[i].Get_Power_K_2();
        const float constant = Motor_Wheel[i].Get_Power_A();
        if (isnan(current) || isnan(omega) || isnan(k0) || isnan(k1) || isnan(k2) || isnan(constant)) continue;
        a += k2 * current * current;
        b += k0 * current * omega;
        c += k1 * omega * omega + constant;
    }

    const float power_at_full_current = a + b + c;
    if (power_at_full_current <= power_target)
    {
        return 1.0f; // 请求本身不超限，不缩放，更不能放大电流。
    }

    if (a <= 1e-12f)
    {
        return 1.0f; // 四轮请求电流均为0，缩放电流无法改变模型的静止功耗项。
    }

    // P(k)是开口向上的抛物线。先找[0,1]内的最低可达功率点。
    float vertex = -b / (2.0f * a);
    if (vertex < 0.0f) vertex = 0.0f;
    if (vertex > 1.0f) vertex = 1.0f;
    const float min_power = a * vertex * vertex + b * vertex + c;

    // 目标低于这条曲线能降到的最小功率：选[0,1]内让功率最小的k（尽力减小）。
    if (power_target <= min_power)
    {
        return vertex;
    }

    // 目标位于最低点与k=1功率之间，求 P(k)=target 的两个根，取较大的可行根。
    const float discriminant = b * b - 4.0f * a * (c - power_target);
    if (discriminant <= 0.0f)
    {
        return vertex;
    }
    float root = sqrtf(discriminant);
    float k = (-b + root) / (2.0f * a);
    if (k < 0.0f) k = 0.0f;
    if (k > 1.0f) k = 1.0f;
    return k;
}

void Class_Chassis::Velocity_Ramp_Update()
{
    // 底盘目标速度的唯一一层斜坡: 交互层 Set_Target_* 给原始目标, 这里每2ms限制变化量。
    // 平滑输出 Target_*_Smooth 才给逆解、轮速 PID 和偏航角外环使用。
    static bool prev_disabled = true;
    const bool now_disabled = (Chassis_Control_Type == Chassis_Control_Type_DISABLE);
    if (now_disabled)
    {
        Target_Velocity_X_Smooth = 0.0f;
        Target_Velocity_Y_Smooth = 0.0f;
        Target_Omega_Smooth      = 0.0f;
        prev_disabled = true;
        return;
    }
    if (prev_disabled)
    {
        // 刚从失能恢复: 平滑起点取当前实测, 避免拿0和实际速度之间的突变去冲击电机。
        Target_Velocity_X_Smooth = Now_Velocity_X;
        Target_Velocity_Y_Smooth = Now_Velocity_Y;
        Target_Omega_Smooth      = 0.0f;
        prev_disabled = false;
        return;
    }

    const float max_step_lin_accel = Params::chassis_ramp_step_lin_accel;
    const float max_step_lin_decel = Params::chassis_ramp_step_lin_decel;
    const float max_step_ang_accel = Params::chassis_ramp_step_ang_accel;
    const float max_step_ang_decel = Params::chassis_ramp_step_ang_decel;
    float dvx = Target_Velocity_X - Target_Velocity_X_Smooth;
    float dvy = Target_Velocity_Y - Target_Velocity_Y_Smooth;
    float dw  = Target_Omega - Target_Omega_Smooth;
    // 目标变化方向与当前平滑值相反 => 正在减速(含回零和换向过零前), 用减速步长;
    // 同向或从零起步 => 正在加速, 用加速步长。换向过零后自动切回加速步长。
    const float step_vx = (Target_Velocity_X_Smooth * dvx < 0.0f)
                              ? max_step_lin_decel : max_step_lin_accel;
    const float step_vy = (Target_Velocity_Y_Smooth * dvy < 0.0f)
                              ? max_step_lin_decel : max_step_lin_accel;
    const float step_w  = (Target_Omega_Smooth * dw < 0.0f)
                              ? max_step_ang_decel : max_step_ang_accel;
    if      (dvx >  step_vx) dvx =  step_vx;
    else if (dvx < -step_vx) dvx = -step_vx;
    if      (dvy >  step_vy) dvy =  step_vy;
    else if (dvy < -step_vy) dvy = -step_vy;
    if      (dw >  step_w) dw =  step_w;
    else if (dw < -step_w) dw = -step_w;
    Target_Velocity_X_Smooth += dvx;
    Target_Velocity_Y_Smooth += dvy;
    Target_Omega_Smooth      += dw;

    const float dead_zone = 0.005f;
    if (fabsf(Target_Velocity_X_Smooth) < dead_zone) Target_Velocity_X_Smooth = 0.0f;
    if (fabsf(Target_Velocity_Y_Smooth) < dead_zone) Target_Velocity_Y_Smooth = 0.0f;
    if (fabsf(Target_Omega_Smooth)      < dead_zone) Target_Omega_Smooth      = 0.0f;
}

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
