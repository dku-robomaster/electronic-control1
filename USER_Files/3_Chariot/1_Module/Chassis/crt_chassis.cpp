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
    // PID初始化
    // 参数都在 USER_Files/params.yaml 的 chassis.pid 下面

    // 底盘速度xPID, 输出摩擦力
    PID_Velocity_X.Init(Params::chassis_pid_velocity_x_kp,
                        Params::chassis_pid_velocity_x_ki,
                        Params::chassis_pid_velocity_x_kd,
                        Params::chassis_pid_velocity_x_feedforward,
                        Params::chassis_pid_velocity_x_i_out_max,
                        Params::chassis_pid_velocity_x_out_max,
                        Params::chassis_pid_velocity_x_d_t);

    // 底盘速度yPID, 输出摩擦力
    PID_Velocity_Y.Init(Params::chassis_pid_velocity_y_kp,
                        Params::chassis_pid_velocity_y_ki,
                        Params::chassis_pid_velocity_y_kd,
                        Params::chassis_pid_velocity_y_feedforward,
                        Params::chassis_pid_velocity_y_i_out_max,
                        Params::chassis_pid_velocity_y_out_max,
                        Params::chassis_pid_velocity_y_d_t);

    // 底盘角速度PID, 输出扭矩
    PID_Omega.Init(Params::chassis_pid_omega_kp,
                   Params::chassis_pid_omega_ki,
                   Params::chassis_pid_omega_kd,
                   Params::chassis_pid_omega_feedforward,
                   Params::chassis_pid_omega_i_out_max,
                   Params::chassis_pid_omega_out_max,
                   Params::chassis_pid_omega_d_t);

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
    switch (Chassis_Control_Type)
    {
    case (Chassis_Control_Type_DISABLE):
    {
        // 底盘失能
        for (int i = 0; i < 4; i++)
        {
            PID_Velocity_X.Set_Integral_Error(0.0f);
            PID_Velocity_Y.Set_Integral_Error(0.0f);
            PID_Omega.Set_Integral_Error(0.0f);
        }

        break;
    }
    case (Chassis_Control_Type_NORMAL):
    {
        // 死区检测: 三个目标都接近 0 时, 强制底盘停下, 防止积分累积与回中不复位
        bool chassis_dead_zone = (fabsf(Target_Velocity_X_Smooth) < 0.01f &&
                                  fabsf(Target_Velocity_Y_Smooth) < 0.01f &&
                                  fabsf(Target_Omega_Smooth)    < 0.01f);

        if (chassis_dead_zone)
        {
            // 死区: 强制 PID 输入与积分全部归零, 不再调用 TIM_Calculate_PeriodElapsedCallback
            // 这样 Get_Out() 在 Dynamics_Inverse_Resolution 中一定为 0, 电机立即停转
            PID_Velocity_X.Set_Target(0.0f);
            PID_Velocity_X.Set_Now(0.0f);
            PID_Velocity_X.Set_Integral_Error(0.0f);
            PID_Velocity_X.TIM_Calculate_PeriodElapsedCallback();   // ← 补上，强制 Out=0

            PID_Velocity_Y.Set_Target(0.0f);
            PID_Velocity_Y.Set_Now(0.0f);
            PID_Velocity_Y.Set_Integral_Error(0.0f);
            PID_Velocity_Y.TIM_Calculate_PeriodElapsedCallback();

            PID_Omega.Set_Target(0.0f);
            PID_Omega.Set_Now(0.0f);
            PID_Omega.Set_Integral_Error(0.0f);
            PID_Omega.TIM_Calculate_PeriodElapsedCallback();
                }
        else
        {
            PID_Velocity_X.Set_Target(Target_Velocity_X_Smooth);
            PID_Velocity_X.Set_Now(Now_Velocity_X);
            PID_Velocity_X.TIM_Calculate_PeriodElapsedCallback();

            PID_Velocity_Y.Set_Target(Target_Velocity_Y_Smooth);
            PID_Velocity_Y.Set_Now(Now_Velocity_Y);
            PID_Velocity_Y.TIM_Calculate_PeriodElapsedCallback();

            PID_Omega.Set_Target(Target_Omega_Smooth);
            float omega_fb = Get_Now_AHRS_Omega();
            if (isnan(omega_fb)) omega_fb = 0.0f;
            PID_Omega.Set_Now(omega_fb);
            PID_Omega.TIM_Calculate_PeriodElapsedCallback();
        }

        break;
    }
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
    // 失能时输出本来就被 Output_To_Motor() 强制为 0; 这里同步清掉斜率状态,
    // 避免下次使能时拿失能前的 Last_Target_Wheel_Current 做起点产生电流跳变。
    if (Chassis_Control_Type == Chassis_Control_Type_DISABLE)
    {
        Translation_Yaw_Integral = 0.0f;
        Stop_Brake_Use_Translation = false;
        for (int i = 0; i < 4; i++)
        {
            Target_Wheel_Current[i] = 0.0f;
            Last_Target_Wheel_Current[i] = 0.0f;
            Wheel_Speed_Trim_Integral[i] = 0.0f;
            Wheel_Speed_Trim_Sign[i] = 0;
        }
        return;
    }

    bool chassis_dead_zone = (fabsf(Target_Velocity_X_Smooth) < 0.01f &&
                              fabsf(Target_Velocity_Y_Smooth) < 0.01f &&
                              fabsf(Target_Omega_Smooth)    < 0.01f);

    if (chassis_dead_zone)
    {
        Translation_Yaw_Integral = 0.0f;
        // 零指令主动刹停。原实现直接 Target_Wheel_Current = 0:
        //   电流虽然切断, 但架空日志里右前/左后仍靠惯性多转 1s 左右, 残余轮速沿对角线
        //   把车带向前/后。PID 积分在 Output_To_Dynamics() 的死区分支每拍都清零,
        //   不是积分残留; 这里是轮子自身动能, 必须给反向电流才会快速消掉。
        // 刹停电流 = -K * 原始轮速, 并沿用输出斜率限制; 轮速低于阈值就不再补, 防止静止抖动。
        // 纯平移的惯性能量大, 单独用更强的反向电流; 旋转继续沿用已经够用的原刹停强度。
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
            Wheel_Speed_Trim_Integral[i] = 0.0f;
            Wheel_Speed_Trim_Sign[i] = 0;
            float brake_current = 0.0f;
            if (fabsf(raw_omega) > STOP_BRAKE_OMEGA_DEADBAND)
            {
                brake_current = -STOP_BRAKE_GAIN * raw_omega;
                if (brake_current >  STOP_BRAKE_CURRENT_MAX) brake_current =  STOP_BRAKE_CURRENT_MAX;
                if (brake_current < -STOP_BRAKE_CURRENT_MAX) brake_current = -STOP_BRAKE_CURRENT_MAX;
            }
            // 关键: 刹停/再起步都必须从上一拍实际输出接着爬, 不能从旧值跳变。
            float step = brake_current - Last_Target_Wheel_Current[i];
            if (step >  STOP_BRAKE_CURRENT_STEP) step =  STOP_BRAKE_CURRENT_STEP;
            if (step < -STOP_BRAKE_CURRENT_STEP) step = -STOP_BRAKE_CURRENT_STEP;
            Last_Target_Wheel_Current[i] += step;
            if (fabsf(Last_Target_Wheel_Current[i]) < 0.005f) Last_Target_Wheel_Current[i] = 0.0f;
            Target_Wheel_Current[i] = Last_Target_Wheel_Current[i];
        }
        return;
    }

    // 记下当前是纯平移还是含自转指令, 供随后进入零指令刹停时选择对应的刹停强度。
    Stop_Brake_Use_Translation =
        (fabsf(Target_Velocity_X_Smooth) > 0.05f || fabsf(Target_Velocity_Y_Smooth) > 0.05f) &&
        (fabsf(Target_Omega_Smooth) < 0.05f);

    float force_x    = PID_Velocity_X.Get_Out();
    float force_y    = PID_Velocity_Y.Get_Out();
    float yaw_torque = PID_Omega.Get_Out();
    if (isnan(force_x))    force_x    = 0.0f;
    if (isnan(force_y))    force_y    = 0.0f;
    if (isnan(yaw_torque)) yaw_torque = 0.0f;

    // ---------- Step 0: 底盘斜坡重力前馈 ----------
    // 车体水平面内的竖直向上分量为 (Slope_X, Slope_Y); 重力在车体平面的分量与之反向,
    // 大小为 m*g*sin(坡角), 方向朝坡下。要抵消它, 驱动前馈应朝坡上加:
    //   F_ff = +m*g*(Slope_X, Slope_Y), 限总幅值; 再与 PID 输出的 traction force 相加,
    //   后面照常沿各轮 Azimuth 投影、乘轮半径和力-电流系数, 不另写一套分配。
    // 仅在有运动目标(non-deadzone)时生效: 松杆停车仍由零指令/主动刹停接管, 不会自己冲坡。
    // 坡很平(tangent<deadband)或姿态异常(Z<=0.3)不补, 避免估计零偏让平路自己走。
    {
        const float slope_tangent = sqrtf(Slope_Direction_X * Slope_Direction_X +
                                          Slope_Direction_Y * Slope_Direction_Y);
        if (Slope_Direction_Z > 0.3f && slope_tangent > Params::chassis_gravity_comp_deadband)
        {
            const float gravity_comp_gain = Params::chassis_mass * Params::chassis_gravity_acceleration
                                          * Params::chassis_gravity_comp_scale
                                          * Params::chassis_gravity_comp_sign;
            float gravity_force_x = gravity_comp_gain * Slope_Direction_X;
            float gravity_force_y = gravity_comp_gain * Slope_Direction_Y;
            const float gravity_force_abs = sqrtf(gravity_force_x * gravity_force_x +
                                                  gravity_force_y * gravity_force_y);
            const float gravity_force_max = Params::chassis_gravity_comp_force_max;
            if (gravity_force_abs > gravity_force_max)
            {
                const float scale = gravity_force_max / gravity_force_abs;
                gravity_force_x *= scale;
                gravity_force_y *= scale;
            }
            force_x += gravity_force_x;
            force_y += gravity_force_y;
        }
    }

    // ---------- Step 0.5: 纯平移时的偏航角速度慢积分 ----------
    // 只靠 PID_Omega 的 P=0.3 对付平移侧向力产生的恒定偏航扰动, 会有稳态角速度误差;
    // 角速度误差对时间积分就是车头角度不断累加。这里只对“想直走”的工况补小 I:
    //   · 目标自转≈0 且平移目标非零才工作; 一旦要自转或停车立刻清零, 不拖累旋转快停。
    //   · 误差符号与 PID_Omega 完全一致: error = Target_Omega(0) - 陀螺反馈。
    //   · 实测角速度绝对值超过阈值时认为是大扰动/刚换向, 本拍冻结积分(抗饱和)。
    const bool translation_only =
        (fabsf(Target_Velocity_X_Smooth) > 0.05f || fabsf(Target_Velocity_Y_Smooth) > 0.05f) &&
        (fabsf(Target_Omega_Smooth) < 0.01f);
    if (translation_only)
    {
        const float yaw_rate_fb = Get_Now_AHRS_Omega();
        const float yaw_rate_error = 0.0f - yaw_rate_fb;
        if (fabsf(yaw_rate_fb) < Params::chassis_translation_yaw_freeze_omega)
        {
            const float trim_max = Params::chassis_translation_yaw_i_max;
            Translation_Yaw_Integral += Params::chassis_translation_yaw_ki * yaw_rate_error * 0.002f;
            if (Translation_Yaw_Integral >  trim_max) Translation_Yaw_Integral =  trim_max;
            if (Translation_Yaw_Integral < -trim_max) Translation_Yaw_Integral = -trim_max;
        }
        yaw_torque += Translation_Yaw_Integral;
    }
    else
    {
        Translation_Yaw_Integral = 0.0f;
    }

    // ---------- Step 1.5: 旋转环稳态前馈 ----------
    // PID_Omega 是纯 P (Kp=0.3, Ki=0)，稳态误差一定存在：想要 3 rad/s、实际只有 2.4，
    // 剩下的 0.6 是被摩擦和轮子打滑吃掉的，纯 P 靠误差比例永远补不平。
    // 按转向补一个常值电流把它顶回来（阈值以下不补，防止静止时抖）。
    // 注意 yaw_torque 的单位就是 A（下面 i_rot = yaw_torque * rot_dir，rot_dir = ±1）。
    // ⚠ 必须在 Step 1 之前加，否则 i_rot 已经用旧值算完了。
    if (fabsf(Target_Omega_Smooth) > Omega_Steady_Feedforward_Deadband)
    {
        yaw_torque += (Target_Omega_Smooth > 0.0f ? 1.0f : -1.0f)
                    * Omega_Steady_Feedforward_Current;
    }
    if (isnan(yaw_torque)) yaw_torque = 0.0f;

    // ---------- 可调参数 ----------
    // 单轮电流硬上限 (C620 额定 10A, 留 20% 余量)
    const float MAX_WHEEL_CURRENT     = 8.0f;

    // ---------- Step 1: 分别算出平动/旋转分量 ----------
    float i_trans[4];
    float i_rot[4];

    for (int i = 0; i < 4; i++)
    {
        // 平动分量: 把 (Fx, Fy) 沿该轮推力方向投影
        float f_trans = force_x * arm_cos_f32(Wheel_Azimuth[i])
                      + force_y * arm_sin_f32(Wheel_Azimuth[i]);
        const float K_FORCE_TO_CURRENT = 10.0f;
        i_trans[i] = f_trans * Wheel_Radius * K_FORCE_TO_CURRENT;

        // 旋转分量
        float rot_dir = -(arm_cos_f32(Wheel_Azimuth[i] + PI / 2.0f) * arm_cos_f32(Wheel_Position_Angle[i])
                        + arm_sin_f32(Wheel_Azimuth[i] + PI / 2.0f) * arm_sin_f32(Wheel_Position_Angle[i]));
        i_rot[i] = yaw_torque * rot_dir;
    }

    float demand[4];
    float max_demand_abs = 0.0f;
    for (int i = 0; i < 4; i++)
    {
        demand[i] = i_trans[i] + i_rot[i];
        float ad = fabsf(demand[i]);
        if (ad > max_demand_abs) max_demand_abs = ad;
    }
    float total_scale = 1.0f;
    if (max_demand_abs > MAX_WHEEL_CURRENT)
    {
        total_scale = MAX_WHEEL_CURRENT / max_demand_abs;
    }

    // ---------- Step 3: 合成 + 前馈 + 最终钳位 + 斜率限制 ----------
    const float MAX_FF_CURRENT      = 1.5f;
    const float MAX_CURRENT_STEP    = 0.5f;   // 每 2ms 最多变化 0.3A
    const float WHEEL_TRIM_DT       = 0.002f; // 本函数由 TIM2 每 2 ms 调用一次

    // 四轮轮速误差的公共部分(整体没跟上目标)交给整车 PID 和功率限制处理。
    // 关键: 统一成“沿目标转向的进度误差” progress = sign(TargetOmega) * (TargetOmega - 实际Omega)。
    // 对目标为负的轮子, 直接拿带符号误差会把“快了”和“慢了”弄反; 乘目标方向符号后,
    // 四个轮子都是 progress 越大越落后。再减四轮平均进度, 慢轮平衡误差为正, 快轮为负。
    float wheel_speed_error_progress[4];
    float wheel_speed_error_mean = 0.0f;
    for (int i = 0; i < 4; i++)
    {
        const float raw_omega = Motor_Wheel[i].Get_Now_Omega();
        const float target_omega = Target_Wheel_Omega[i];
        float target_sign = 0.0f;
        if (target_omega > 0.0f) target_sign = 1.0f;
        else if (target_omega < 0.0f) target_sign = -1.0f;
        wheel_speed_error_progress[i] = target_sign * (target_omega - raw_omega);
        wheel_speed_error_mean += wheel_speed_error_progress[i];
    }
    wheel_speed_error_mean *= 0.25f;

    for (int i = 0; i < 4; i++)
    {
        // 1) 合成电流 (平动 + 旋转等权相加，再整体等比缩到单轮上限)
        float current = demand[i] * total_scale;

        // 2) 速度误差前馈
        float wheel_omega_fb = Motor_Wheel[i].Get_Now_Omega();

        float ff = Wheel_Speed_Limit_Factor *
           (Target_Wheel_Omega[i] - wheel_omega_fb);
        if (ff >  MAX_FF_CURRENT) ff =  MAX_FF_CURRENT;
        if (ff < -MAX_FF_CURRENT) ff = -MAX_FF_CURRENT;
        current += ff;

        // 2b) 轮速误差积分修正 (PI 的 I 部分): 只保留相对四轮平均进度的不平衡误差。
        //     慢轮 progress 大于平均 -> balance 为正 -> 乘目标方向符号后沿目标方向加电流;
        //     快轮 progress 小于平均 -> balance 为负 -> 沿目标方向反向减电流(相对制动)。
        float balance_error = wheel_speed_error_progress[i] - wheel_speed_error_mean;
        if (balance_error >  Params::chassis_wheel_speed_trim_error_max)
            balance_error =  Params::chassis_wheel_speed_trim_error_max;
        if (balance_error < -Params::chassis_wheel_speed_trim_error_max)
            balance_error = -Params::chassis_wheel_speed_trim_error_max;

        int32_t target_sign = 0;
        if (Target_Wheel_Omega[i] > 0.0f) target_sign = 1;
        else if (Target_Wheel_Omega[i] < 0.0f) target_sign = -1;
        // 换向或该轮目标过零: 丢掉旧方向积累的偏置, 重新学习当前方向的负载差。
        if (target_sign == 0 || target_sign != Wheel_Speed_Trim_Sign[i])
        {
            Wheel_Speed_Trim_Integral[i] = 0.0f;
            Wheel_Speed_Trim_Sign[i] = target_sign;
        }
        else
        {
            float candidate = Wheel_Speed_Trim_Integral[i]
                            + ((float)target_sign) * Params::chassis_wheel_speed_trim_ki
                              * balance_error * WHEEL_TRIM_DT;
            // 抗积分饱和: 每个轮子的积分修正本身有硬上限, 公共功率饱和时由“减平均误差”
            // 保证这里不会因四轮共同的大误差而无界累积。
            const float trim_max = Params::chassis_wheel_speed_trim_i_max;
            if (candidate >  trim_max) candidate =  trim_max;
            if (candidate < -trim_max) candidate = -trim_max;
            Wheel_Speed_Trim_Integral[i] = candidate;
        }
        current += Wheel_Speed_Trim_Integral[i];

        // 3) 动摩擦阻力前馈
        if (Target_Wheel_Omega[i] > Wheel_Resistance_Omega_Threshold)
            current += Dynamic_Resistance_Wheel_Current[i];
        else if (Target_Wheel_Omega[i] < -Wheel_Resistance_Omega_Threshold)
            current -= Dynamic_Resistance_Wheel_Current[i];
        else
            current += wheel_omega_fb
           / Wheel_Resistance_Omega_Threshold
           * Dynamic_Resistance_Wheel_Current[i];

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
    // 软复位 / DISABLE 重入 时清零 ramp 残留 (static 变量不会被 HAL_NVIC_SystemReset 清掉)
    // 上电 / Init / 失能 -> 立刻清 ramp, 防止"按 HOME 重启后第一帧带非零目标"自转
    static bool prev_disabled = true;
    bool now_disabled = (Chassis_Control_Type == Chassis_Control_Type_DISABLE);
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
        // 刚由 DISABLE 切到 NORMAL, 立刻把 ramp 拉到当前 target, 避免延迟建压
    Target_Velocity_X_Smooth = Now_Velocity_X;   // 用反馈值作 ramp 起点
    Target_Velocity_Y_Smooth = Now_Velocity_Y;
    Target_Omega_Smooth      = 0.0f;
    prev_disabled = false;
    return;
    }

    // 斜率限制 (控制周期 2 ms): 线速度统一一个步长, 角速度单独一个步长。
    //   ramp_step_lin = 0.035 m/s / 2 ms -> 17.5 m/s², 加减速、正反转共用。
    //   ramp_step_ang = 0.08 rad/s / 2 ms -> 40 rad/s², 加减速、正反转共用。
    const float max_step_lin = Params::chassis_ramp_step_lin;
    const float max_step_ang = Params::chassis_ramp_step_ang;

    // 平移只限速度大小, 方向直接取目标方向(矢量模长限幅):
    // 目标矢量在底盘系里会随车头旋转(小陀螺/底盘对准), 逐轴限幅会把旋转
    // 产生的增量也按斜率削掉, 自转越快平移被压得越狠; 按模长限幅后旋转
    // 不占斜率预算, 单轴直行时结果和逐轴限幅一致.
    const float speed_now = sqrtf(Target_Velocity_X_Smooth * Target_Velocity_X_Smooth +
                                  Target_Velocity_Y_Smooth * Target_Velocity_Y_Smooth);
    const float speed_tgt = sqrtf(Target_Velocity_X * Target_Velocity_X +
                                  Target_Velocity_Y * Target_Velocity_Y);
    float speed_new = speed_now;
    if (speed_tgt >= speed_now)
    {
        speed_new = (speed_tgt - speed_now > max_step_lin) ? (speed_now + max_step_lin) : speed_tgt;
    }
    else
    {
        speed_new = (speed_now - speed_tgt > max_step_lin) ? (speed_now - max_step_lin) : speed_tgt;
    }

    const float dead_zone = 0.005f;
    if (speed_new < dead_zone)
    {
        Target_Velocity_X_Smooth = 0.0f;
        Target_Velocity_Y_Smooth = 0.0f;
    }
    else if (speed_tgt > 0.0f)
    {
        const float ratio = speed_new / speed_tgt;
        Target_Velocity_X_Smooth = Target_Velocity_X * ratio;
        Target_Velocity_Y_Smooth = Target_Velocity_Y * ratio;
    }
    else
    {
        // 目标为零: 沿当前方向减速
        const float ratio = speed_new / speed_now;
        Target_Velocity_X_Smooth *= ratio;
        Target_Velocity_Y_Smooth *= ratio;
    }

    // 旋转逐轴限幅
    float dw = Target_Omega - Target_Omega_Smooth;
    if      (dw >  max_step_ang) dw =  max_step_ang;
    else if (dw < -max_step_ang) dw = -max_step_ang;
    Target_Omega_Smooth += dw;
    if (fabsf(Target_Omega_Smooth) < dead_zone) Target_Omega_Smooth = 0.0f;
}

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
