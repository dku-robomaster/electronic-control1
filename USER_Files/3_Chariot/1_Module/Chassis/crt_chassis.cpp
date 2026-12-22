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

    // 功率内环: 目标 W, 反馈为四轮反馈电流估算的实际总功率 W, 输出为功率预算修正 W。
    PID_Power.Init(Params::power_control_power_pid_kp,
                   Params::power_control_power_pid_ki,
                   Params::power_control_power_pid_kd,
                   0.0f,
                   Params::power_control_power_pid_i_out_max,
                   Params::power_control_power_pid_out_max,
                   Params::power_control_power_pid_d_t,
                   Params::power_control_power_pid_dead_zone,
                   0.0f, 0.0f, 0.0f,
                   PID_D_First_DISABLE,
                   Params::power_control_power_pid_anti_windup);

    // 轮向电机初始化 (C620 × 4, 麦轮无需舵向电机)
    // 减速比在 params.yaml 的 chassis.gearbox_rate —— 换减速箱只改那里

    Motor_Wheel[0].Init(&hcan1, Motor_DJI_ID_0x203, Motor_DJI_Control_Method_CURRENT, Params::chassis_gearbox_rate, Motor_DJI_Power_Limit_Status_ENABLE, Params::motor_c620_current_max);
    Motor_Wheel[1].Init(&hcan1, Motor_DJI_ID_0x204, Motor_DJI_Control_Method_CURRENT, Params::chassis_gearbox_rate, Motor_DJI_Power_Limit_Status_ENABLE, Params::motor_c620_current_max);
    Motor_Wheel[2].Init(&hcan1, Motor_DJI_ID_0x201, Motor_DJI_Control_Method_CURRENT, Params::chassis_gearbox_rate, Motor_DJI_Power_Limit_Status_ENABLE, Params::motor_c620_current_max);
    Motor_Wheel[3].Init(&hcan1, Motor_DJI_ID_0x202, Motor_DJI_Control_Method_CURRENT, Params::chassis_gearbox_rate, Motor_DJI_Power_Limit_Status_ENABLE, Params::motor_c620_current_max);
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
    Velocity_Ramp_Update();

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

    for (int i = 0; i < 4; i++)
    {
        // 麦轮: 推力方向固定为 Wheel_Azimuth[i]; 已无 Wheel_Direction, 编码器原始正转即本模型正转
        float steer_angle = Wheel_Azimuth[i];
        float wheel_omega = Motor_Wheel[i].Get_Now_Omega();

        if (!chassis_is_still)
        {
            Now_Velocity_X += (wheel_omega * arm_cos_f32(steer_angle) * Wheel_Radius) / 4.0f;
            Now_Velocity_Y += (wheel_omega * arm_sin_f32(steer_angle) * Wheel_Radius) / 4.0f;
        }
    }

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
 * @brief 偏航角外环: 陀螺角度反馈, 输出角速度修正; 与角速度前馈合成最终期望角速度
 *
 */
void Class_Chassis::Yaw_Angle_Loop_Update()
{
    const bool gyro_ok = (AHRS_Chassis != nullptr) &&
                         (AHRS_Chassis->Get_Status() == AHRS_BMI088_Status_ENABLE);
    if (!gyro_ok)
    {
        Gyro_Yaw_Angle_Valid = false;
        Yaw_Angle_Hold_Ready = false;
        Prev_Yaw_Command_Direction = 0;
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
        Prev_Yaw_Command_Direction = 0;
        Effective_Target_Omega = 0.0f;
        PID_YawAngle.Set_Target(0.0f);
        PID_YawAngle.Set_Now(0.0f);
        PID_YawAngle.Set_Integral_Error(0.0f);
        PID_YawAngle.TIM_Calculate_PeriodElapsedCallback();
        return;
    }

    const float omega_ff = Target_Omega_Smooth;
    if (!Yaw_Angle_Hold_Ready)
    {
        // 使能/重新起步: 目标角从当前实际航向开始, 第一拍修正为 0。
        Target_Gyro_Yaw_Angle = Gyro_Yaw_Angle;
        Yaw_Angle_Hold_Ready = true;
        Prev_Yaw_Command_Direction = 0;
        PID_YawAngle.Set_Integral_Error(0.0f);
    }
    else
    {
        int32_t dir = 0;
        if (omega_ff > 0.05f) dir = 1;
        else if (omega_ff < -0.05f) dir = -1;
        // 正转直接给反转: 旧方向留下的超前角立刻作废, 从当前实际航向重新起算。
        if (dir != 0 && Prev_Yaw_Command_Direction != 0 && dir != Prev_Yaw_Command_Direction)
        {
            Target_Gyro_Yaw_Angle = Gyro_Yaw_Angle;
            PID_YawAngle.Set_Integral_Error(0.0f);
        }
        if (dir != 0) Prev_Yaw_Command_Direction = dir;
        // 手柄角度指令 = 期望角速度积分。目标连续累加, 不受 ±π 限制。
        Target_Gyro_Yaw_Angle += omega_ff * Params::chassis_yaw_angle_d_t;
    }

    // 防参考角累积失控: 高速旋转实际跟不上时, 目标最多领先实际 max_lead;
    // 松杆后目标不会留在几百弧度之外, 不会一直追旧目标。
    const float max_lead = Params::chassis_yaw_angle_max_lead;
    if (Target_Gyro_Yaw_Angle > Gyro_Yaw_Angle + max_lead)
        Target_Gyro_Yaw_Angle = Gyro_Yaw_Angle + max_lead;
    else if (Target_Gyro_Yaw_Angle < Gyro_Yaw_Angle - max_lead)
        Target_Gyro_Yaw_Angle = Gyro_Yaw_Angle - max_lead;

    PID_YawAngle.Set_Target(Target_Gyro_Yaw_Angle);
    PID_YawAngle.Set_Now(Gyro_Yaw_Angle);
    PID_YawAngle.TIM_Calculate_PeriodElapsedCallback();
    float omega_trim = PID_YawAngle.Get_Out();
    if (isnan(omega_trim)) omega_trim = 0.0f;
    Effective_Target_Omega = omega_ff + omega_trim;
}

/**
 * @brief 运动学逆解算 (麦轮: 反解到每个轮子的"沿推力方向"的线速度)
 *
 */
void Class_Chassis::Kinematics_Inverse_Resolution()
{
    for (int i = 0; i < 4; i++)
    {
        // 轮心速度（由平动+转动合成）
        float vx_c = Target_Velocity_X_Smooth - Effective_Target_Omega * Wheel_To_Core_Distance[i] * arm_sin_f32(Wheel_Position_Angle[i]);
        float vy_c = Target_Velocity_Y_Smooth + Effective_Target_Omega * Wheel_To_Core_Distance[i] * arm_cos_f32(Wheel_Position_Angle[i]);
        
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
    else if (dead_zone)
    {
        // 零指令主动刹停: 不走轮速 PID, 按各轮实测转速给反向电流。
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
            float step = brake_current - Last_Target_Wheel_Current[i];
            if (step >  MAX_CURRENT_STEP) step =  MAX_CURRENT_STEP;
            if (step < -MAX_CURRENT_STEP) step = -MAX_CURRENT_STEP;
            Last_Target_Wheel_Current[i] += step;
            if (fabsf(Last_Target_Wheel_Current[i]) < 0.005f) Last_Target_Wheel_Current[i] = 0.0f;
            Target_Wheel_Current[i] = Last_Target_Wheel_Current[i];
        }
    }
    else
    {
        // 记下当前是否纯平移, 供随后零指令刹停选对应强度。
        Stop_Brake_Use_Translation =
            (fabsf(Target_Velocity_X_Smooth) > 0.05f || fabsf(Target_Velocity_Y_Smooth) > 0.05f) &&
            (fabsf(Target_Omega_Smooth) < 0.05f);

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
    // 内环测量：四轮反馈电流×转速估算的实际功率之和（拖拽/制动负功率也计入净值）。
    float raw_estimated_power = 0.0f;
    for (int i = 0; i < 4; i++)
    {
        raw_estimated_power += Motor_Wheel[i].Get_Now_Power();
    }
    const float filter_tau = Params::power_control_estimated_power_filter_tau;
    if (filter_tau > 0.0f)
    {
        const float alpha = Params::power_control_power_pid_d_t / (filter_tau + Params::power_control_power_pid_d_t);
        Now_Power_Estimate += alpha * (raw_estimated_power - Now_Power_Estimate);
    }
    else
    {
        Now_Power_Estimate = raw_estimated_power;
    }

    if (Chassis_Control_Type == Chassis_Control_Type_DISABLE)
    {
        PID_Power.Set_Integral_Error(0.0f);
        PID_Power.Set_Target(0.0f);
        PID_Power.Set_Now(Now_Power_Estimate);
        PID_Power.TIM_Calculate_PeriodElapsedCallback();
        Power_Budget = 0.0f;
        Wheel_Factor = 1.0f;
        for (int i = 0; i < 4; i++)
        {
            Motor_Wheel[i].Set_Power_Factor(1.0f);
        }
        return;
    }

    // 内环位置式PID：目标=Power_Limit_Max（有裁判时是能量外环修正后的预算目标，否则是120W）。
    // 输出是功率修正；与目标前馈相加得到本拍允许功率，再由原比例因子分配到各正功率轮。
    PID_Power.Set_Target(Power_Limit_Max);
    PID_Power.Set_Now(Now_Power_Estimate);
    PID_Power.TIM_Calculate_PeriodElapsedCallback();
    Power_Budget = Power_Limit_Max + PID_Power.Get_Out();
    if (Power_Budget < 0.0f)
    {
        Power_Budget = 0.0f;
    }

    float available_power = Power_Budget;
    float consume_power = 0.0f;
    float wheel_consume_power = 0.0f;
    float wheel_power_single[4];

    for (int i = 0; i < 4; i++)
    {
        // 获取轮向电机功率估计值
        wheel_power_single[i] = Motor_Wheel[i].Get_Power_Estimate();
        // 正功计入消耗, 负功计入补偿
        if (wheel_power_single[i] > 0)
        {
            consume_power += wheel_power_single[i];
            wheel_consume_power += wheel_power_single[i];
        }
        else
        {
            available_power += -wheel_power_single[i];
        }
    }

    // 轮向电机功率控制 (麦轮: 100% 功率预算给轮向)

    Wheel_Factor = __Wheel_Power_Limit_Control(available_power, wheel_consume_power);
    for (int i = 0; i < 4; i++)
    {
        if (wheel_power_single[i] > 0)
        {
            Motor_Wheel[i].Set_Power_Factor(Wheel_Factor);
        }
        else
        {
            Motor_Wheel[i].Set_Power_Factor(1.0f);
        }
    }
}

/**
 * @brief 轮向电机功率控制
 *
 * @param wheel_available_power 轮向电机可用功率
 * @param wheel_consume_power 轮向电机消耗功率
 * @return 功率因数
 */
float Class_Chassis::__Wheel_Power_Limit_Control(float wheel_available_power, float wheel_consume_power)
{
    if (wheel_consume_power <= wheel_available_power)
    {
        // 无需功率控制
        return (1.0f);
    }
    else
    {
        // 功率分配因子计算
        return (wheel_available_power / wheel_consume_power);
    }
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

    const float max_step_lin = Params::chassis_ramp_step_lin;
    const float max_step_ang = Params::chassis_ramp_step_ang;
    float dvx = Target_Velocity_X - Target_Velocity_X_Smooth;
    float dvy = Target_Velocity_Y - Target_Velocity_Y_Smooth;
    float dw  = Target_Omega - Target_Omega_Smooth;
    if      (dvx >  max_step_lin) dvx =  max_step_lin;
    else if (dvx < -max_step_lin) dvx = -max_step_lin;
    if      (dvy >  max_step_lin) dvy =  max_step_lin;
    else if (dvy < -max_step_lin) dvy = -max_step_lin;
    if      (dw >  max_step_ang) dw =  max_step_ang;
    else if (dw < -max_step_ang) dw = -max_step_ang;
    Target_Velocity_X_Smooth += dvx;
    Target_Velocity_Y_Smooth += dvy;
    Target_Omega_Smooth      += dw;

    const float dead_zone = 0.005f;
    if (fabsf(Target_Velocity_X_Smooth) < dead_zone) Target_Velocity_X_Smooth = 0.0f;
    if (fabsf(Target_Velocity_Y_Smooth) < dead_zone) Target_Velocity_Y_Smooth = 0.0f;
    if (fabsf(Target_Omega_Smooth)      < dead_zone) Target_Omega_Smooth      = 0.0f;
}

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
