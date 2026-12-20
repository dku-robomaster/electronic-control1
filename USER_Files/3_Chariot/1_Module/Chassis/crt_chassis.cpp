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
        PID_Wheel[i].Init(Params::chassis_wheel_pid_kp,
                          Params::chassis_wheel_pid_ki,
                          Params::chassis_wheel_pid_kd,
                          Params::chassis_wheel_pid_feedforward,
                          Params::chassis_wheel_pid_i_out_max,
                          Params::chassis_wheel_pid_out_max,
                          Params::chassis_wheel_pid_d_t,
                          Params::chassis_wheel_pid_dead_zone,
                          0.0f, 0.0f, 0.0f,
                          PID_D_First_DISABLE,
                          Params::chassis_wheel_pid_anti_windup);
    }

    // 偏航角速度外环: 陀螺仪反馈, 输出附加到四轮内环目标上的共同角速度修正 rad/s。
    PID_Omega.Init(Params::chassis_yaw_rate_kp,
                   Params::chassis_yaw_rate_ki,
                   Params::chassis_yaw_rate_kd,
                   Params::chassis_yaw_rate_feedforward,
                   Params::chassis_yaw_rate_i_out_max,
                   Params::chassis_yaw_rate_out_max,
                   Params::chassis_yaw_rate_d_t,
                   0.0f, 0.0f, 0.0f, 0.0f,
                   PID_D_First_DISABLE,
                   Params::chassis_yaw_rate_anti_windup);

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

    Kinematics_Inverse_Resolution();

    Output_To_Dynamics();

    Dynamics_Inverse_Resolution();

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
 * @brief 运动学逆解算 (麦轮: 反解到每个轮子的"沿推力方向"的线速度)
 *
 */
void Class_Chassis::Kinematics_Inverse_Resolution()
{
    for (int i = 0; i < 4; i++)
    {
        // 轮心速度（由平动+转动合成）
        float vx_c = Target_Velocity_X_Smooth - Target_Omega_Smooth * Wheel_To_Core_Distance[i] * arm_sin_f32(Wheel_Position_Angle[i]);
        float vy_c = Target_Velocity_Y_Smooth + Target_Omega_Smooth * Wheel_To_Core_Distance[i] * arm_cos_f32(Wheel_Position_Angle[i]);
        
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

    // 失能或零指令死区: 外环、四轮内环全部清零; 零指令随后由 Dynamics 反向电流刹停。
    if (disabled || dead_zone)
    {
        PID_Omega.Set_Target(0.0f);
        PID_Omega.Set_Now(0.0f);
        PID_Omega.Set_Integral_Error(0.0f);
        PID_Omega.TIM_Calculate_PeriodElapsedCallback();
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

    // 外环: 陀螺仪实测偏航角速度 vs 目标偏航角速度。纯平移时目标也是 0, 所以横移
    // 被侧向力带偏时它照样出力。输出不是电流, 而是额外的目标偏航角速度 rad/s。
    float omega_fb = Get_Now_AHRS_Omega();
    if (isnan(omega_fb)) omega_fb = 0.0f;
    PID_Omega.Set_Target(Target_Omega_Smooth);
    PID_Omega.Set_Now(omega_fb);
    PID_Omega.TIM_Calculate_PeriodElapsedCallback();
    float yaw_rate_correction = PID_Omega.Get_Out();
    if (isnan(yaw_rate_correction)) yaw_rate_correction = 0.0f;

    // 内环: 逆解轮速 + 外环修正折算到每个轮子的共同附加角速度, 再各自做轮速 PID。
    // 逆解中纯自转贡献为 TargetOmega * d / R, 四轮原始符号相同; 外环修正同样走该比例。
    for (int i = 0; i < 4; i++)
    {
        const float rot_dir = -(arm_cos_f32(Wheel_Azimuth[i] + PI / 2.0f) * arm_cos_f32(Wheel_Position_Angle[i])
                              + arm_sin_f32(Wheel_Azimuth[i] + PI / 2.0f) * arm_sin_f32(Wheel_Position_Angle[i]));
        const float track_target = Target_Wheel_Omega[i]
                                 + yaw_rate_correction * Wheel_To_Core_Distance[i] / Wheel_Radius * rot_dir;

        int32_t sign = 0;
        if (track_target > 0.0f) sign = 1;
        else if (track_target < 0.0f) sign = -1;
        if (sign == 0 || sign != Wheel_PID_Sign[i])
        {
            PID_Wheel[i].Set_Integral_Error(0.0f);
            Wheel_PID_Sign[i] = sign;
        }
        float now_omega = Motor_Wheel[i].Get_Now_Omega();
        if (isnan(now_omega)) now_omega = 0.0f;
        PID_Wheel[i].Set_Target(track_target);
        PID_Wheel[i].Set_Now(now_omega);
        PID_Wheel[i].TIM_Calculate_PeriodElapsedCallback();
    }
}

/**
 * @brief 动力学逆解算 (麦轮: 把 (Fx, Fy) 沿每个轮的推力方向分解为扭矩, 麦轮下 Torque 项为 0)
 *
 */
/**
 * @brief 动力学逆解算 (麦轮: 按优先级分配平动/旋转电流预算)
 */
void Class_Chassis::Dynamics_Inverse_Resolution()
{
    // 失能: 清掉电流斜率状态; 输出由 Output_To_Motor 强制为 0。
    if (Chassis_Control_Type == Chassis_Control_Type_DISABLE)
    {
        Stop_Brake_Use_Translation = false;
        for (int i = 0; i < 4; i++)
        {
            Target_Wheel_Current[i] = 0.0f;
            Last_Target_Wheel_Current[i] = 0.0f;
        }
        return;
    }

    const bool chassis_dead_zone = (fabsf(Target_Velocity_X_Smooth) < 0.01f &&
                                    fabsf(Target_Velocity_Y_Smooth) < 0.01f &&
                                    fabsf(Target_Omega_Smooth)    < 0.01f);
    if (chassis_dead_zone)
    {
        // 零指令主动刹停: 不使用轮速 PID, 直接按实测轮速给反向电流。
        const float STOP_BRAKE_GAIN = Stop_Brake_Use_Translation
                                      ? Params::chassis_stop_brake_translation_gain
                                      : Params::chassis_stop_brake_gain;
        const float STOP_BRAKE_CURRENT_MAX = Stop_Brake_Use_Translation
                                             ? Params::chassis_stop_brake_translation_current_max
                                             : Params::chassis_stop_brake_current_max;
        const float STOP_BRAKE_OMEGA_DEADBAND = Params::chassis_stop_brake_omega_deadband;
        const float STOP_BRAKE_CURRENT_STEP = 0.5f;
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
            if (step >  STOP_BRAKE_CURRENT_STEP) step =  STOP_BRAKE_CURRENT_STEP;
            if (step < -STOP_BRAKE_CURRENT_STEP) step = -STOP_BRAKE_CURRENT_STEP;
            Last_Target_Wheel_Current[i] += step;
            if (fabsf(Last_Target_Wheel_Current[i]) < 0.005f) Last_Target_Wheel_Current[i] = 0.0f;
            Target_Wheel_Current[i] = Last_Target_Wheel_Current[i];
        }
        return;
    }

    // 记下当前是否纯平移, 供随后零指令刹停选对应强度。
    Stop_Brake_Use_Translation =
        (fabsf(Target_Velocity_X_Smooth) > 0.05f || fabsf(Target_Velocity_Y_Smooth) > 0.05f) &&
        (fabsf(Target_Omega_Smooth) < 0.05f);

    // 底盘斜坡重力前馈（备用, 当前 gravity_comp_scale=0 不生效）。
    // 得到车体水平面内的前馈力 Fx/Fy, 后面按轮投影变成力矩叠加到 PID 输出。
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

    const float MAX_CURRENT_STEP = 0.5f;  // 每 2 ms 电流指令最多变化 0.5 A

    for (int i = 0; i < 4; i++)
    {
        float omega_now = Motor_Wheel[i].Get_Now_Omega();
        if (isnan(omega_now)) omega_now = 0.0f;

        // 外环逆解给出的该轮目标转速 vs 该轮编码器实测转速 -> 本轮的轮速 PID。
        // PID_Wheel 输出轮端目标力矩 N·m; M3508: 力矩 = 电流 × torque_constant。
        float torque_cmd = PID_Wheel[i].Get_Out();
        if (isnan(torque_cmd)) torque_cmd = 0.0f;

        // 备用斜坡重力的轮端力矩前馈: 力投影到该轮有效方向, 再乘轮半径。
        const float gravity_force_wheel =
            gravity_force_x * arm_cos_f32(Wheel_Azimuth[i]) +
            gravity_force_y * arm_sin_f32(Wheel_Azimuth[i]);
        torque_cmd += gravity_force_wheel * Wheel_Radius;

        float current = torque_cmd / Params::chassis_torque_constant;

        // 动摩擦前馈仍然保留: 它只是在 PID 电流上补一个很小的经验量, 单位 A。
        if (Target_Wheel_Omega[i] > Wheel_Resistance_Omega_Threshold)
            current += Dynamic_Resistance_Wheel_Current[i];
        else if (Target_Wheel_Omega[i] < -Wheel_Resistance_Omega_Threshold)
            current -= Dynamic_Resistance_Wheel_Current[i];
        else
            current += omega_now / Wheel_Resistance_Omega_Threshold
                     * Dynamic_Resistance_Wheel_Current[i];

        // 电流指令变化率限制: 防止电压还没建立就一下打满电流。
        float step = current - Last_Target_Wheel_Current[i];
        if (step >  MAX_CURRENT_STEP) step =  MAX_CURRENT_STEP;
        if (step < -MAX_CURRENT_STEP) step = -MAX_CURRENT_STEP;
        current = Last_Target_Wheel_Current[i] + step;
        Last_Target_Wheel_Current[i] = current;
        Target_Wheel_Current[i] = current;
    }
}

/**
 * @brief 输出到电机
 *
 */
void Class_Chassis::Output_To_Motor()
{
    switch (Chassis_Control_Type)
    {
    case (Chassis_Control_Type_DISABLE):
    {
        // 底盘失能
        for (int i = 0; i < 4; i++)
        {
            Motor_Wheel[i].Set_Control_Method(Motor_DJI_Control_Method_CURRENT);
            Motor_Wheel[i].Set_Target_Current(0.0f);
        }

        break;
    }
    case (Chassis_Control_Type_NORMAL):
    {
        // 麦轮: 4 个轮向电机全部电流模式
        for (int i = 0; i < 4; i++)
        {
            Motor_Wheel[i].Set_Control_Method(Motor_DJI_Control_Method_CURRENT);
            Motor_Wheel[i].Set_Target_Current(Target_Wheel_Current[i]);
        }
        break;
    }
    }

    for (int i = 0; i < 4; i++)
    {
        Motor_Wheel[i].TIM_Calculate_PeriodElapsedCallback();
    }

    _Power_Limit_Control();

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
    float available_power = Power_Limit_Max;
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
    // 目标已由交互层的 Slope_Speed_X/Y、Slope_Omega 做过斜坡, 这里不再做第二层斜率限制。
    // 只负责失能清零, 以及把极小残留目标归零, 让后面干净地进入主动刹停死区。
    if (Chassis_Control_Type == Chassis_Control_Type_DISABLE)
    {
        Target_Velocity_X_Smooth = 0.0f;
        Target_Velocity_Y_Smooth = 0.0f;
        Target_Omega_Smooth      = 0.0f;
        return;
    }

    Target_Velocity_X_Smooth = Target_Velocity_X;
    Target_Velocity_Y_Smooth = Target_Velocity_Y;
    Target_Omega_Smooth      = Target_Omega;

    const float dead_zone = 0.005f;
    if (fabsf(Target_Velocity_X_Smooth) < dead_zone) Target_Velocity_X_Smooth = 0.0f;
    if (fabsf(Target_Velocity_Y_Smooth) < dead_zone) Target_Velocity_Y_Smooth = 0.0f;
    if (fabsf(Target_Omega_Smooth)      < dead_zone) Target_Omega_Smooth      = 0.0f;
}

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
