/**
 * @file crt_booster.cpp
 * @brief 发射机构控制流程实现：卡弹保护状态机、摩擦轮转速斜坡、拨弹盘单发/连发速度规划与各模式输出
 * @author yssickjgd (1345578933@qq.com)
 * @version 1.0
 * @copyright USTC-RoboWalker (c) 2023
 */

/* 头文件包含 ----------------------------------------------------------------*/

#include "crt_booster.h"
#include <math.h>  // 梯形速度规划要用 sqrtf()

/* 私有宏定义 ----------------------------------------------------------------*/

/* 私有类型 ------------------------------------------------------------------*/

/* 私有变量 ------------------------------------------------------------------*/

/* 私有函数声明 ------------------------------------------------------------*/

/* 函数原型声明 ------------------------------------------------------------*/

/**
 * @brief 卡弹保护有限自动机
 */
void Class_FSM_Anti_Jamming::TIM_1ms_Calculate_PeriodElapsedCallback()
{
    Status[Now_Status_Serial].Count_Time++;

    // 位置连续无进展检测（卡弹的物理定义）。
    const bool firing_now = (Booster->Booster_Control_Type == Booster_Control_Type_SPOT) ||
                            (Booster->Booster_Control_Type == Booster_Control_Type_CONTINUOUS);
    // 规划速度还没起来（单发起步最初几拍）时，拨盘本来就几乎不动，不能算卡弹。
    const bool wants_to_move = (Math_Abs(Booster->Feeder_Plan_Omega) >= Jamming_Target_Omega_Min);
    {
        const float now_angle = Booster->Motor_Driver.Get_Now_Angle();
        if (!Jamming_Stall_Initialized || !firing_now || !wants_to_move)
        {
            // 没在发射或规划速度还没起来 => 这段"静止"不能算成卡弹
            Jamming_Stall_Reference_Angle = now_angle;
            Jamming_Stall_Count = 0;
            Jamming_Stall_Initialized = true;
        }
        else if (Math_Abs(now_angle - Jamming_Stall_Reference_Angle) >=
                 Driver_Position_Stall_Threshold)
        {
            // 位置确实在前进 => 刷新参考角，计数清零
            Jamming_Stall_Reference_Angle = now_angle;
            Jamming_Stall_Count = 0;
        }
        else
        {
            ++Jamming_Stall_Count;
        }
    }

    switch (Now_Status_Serial)
    {
    case (FSM_Anti_Jamming_Status_NORMAL):
    {
        // 正常状态
        const float feeder_current = Booster->Motor_Driver.Get_Now_Current();
        const float feeder_omega = Booster->Motor_Driver.Get_Now_Omega();
        const bool stuck = (feeder_omega > -Driver_Speed_Threshold) &&
                           (feeder_omega < Driver_Speed_Threshold);
        const bool high_current = (feeder_current >= Driver_Torque_Threshold);
        const bool position_stalled = (Jamming_Stall_Count >= Jamming_Stall_Time_Threshold);

        if (firing_now && wants_to_move && stuck && high_current && position_stalled)
        {
            // 卡弹嫌疑状态。记下当前位置，后面用来判断"卡弹是不是自己解开了"。
            Jamming_Suspect_Start_Angle = Booster->Motor_Driver.Get_Now_Angle();
            Set_Status(FSM_Anti_Jamming_Status_JAMMING_SUSPECT);
        }

        break;
    }
    case (FSM_Anti_Jamming_Status_JAMMING_SUSPECT):
    {
        // 卡弹嫌疑状态
        const float feeder_current = Booster->Motor_Driver.Get_Now_Current();
        const float feeder_omega = Booster->Motor_Driver.Get_Now_Omega();
        const float feeder_angle = Booster->Motor_Driver.Get_Now_Angle();

        // 卡弹是不是自己解开了? 拨盘又动了超过阈值 => 解除嫌疑。
        const bool moved = (Math_Abs(feeder_angle - Jamming_Suspect_Start_Angle) >=
                            Driver_Position_Progress_Threshold);
        // 电流或转速恢复正常 => 不是卡弹。
        const bool still_stuck = (feeder_current >= Driver_Torque_Threshold) &&
                                 (feeder_omega > -Driver_Speed_Threshold) &&
                                 (feeder_omega < Driver_Speed_Threshold);

        if (!firing_now || !wants_to_move || moved || !still_stuck)
        {
            // 扳机已松 / 规划已停 / 拨盘在动 / 电流或转速恢复 -> 正常状态
            Set_Status(FSM_Anti_Jamming_Status_NORMAL);
        }
        else if (Status[Now_Status_Serial].Count_Time >= Jamming_Suspect_Time_Threshold)
        {
            // 长时间大扭矩->卡弹反应状态
            ++Jamming_Count;
            Set_Status(FSM_Anti_Jamming_Status_JAMMING_CONFIRM);
        }

        break;
    }
    case (FSM_Anti_Jamming_Status_JAMMING_CONFIRM):
    {
        // 卡弹反应状态->准备卡弹处理
        const float now_angle = Booster->Motor_Driver.Get_Now_Angle();

        // 清空单发/连发规划器与堵转助推状态，避免回拨结束后沿旧状态立刻重新起发。
        Booster->Feeder_Shot_Active = false;
        Booster->Feeder_Shot_Arrived = false;
        Booster->Feeder_Shot_Count = 0;
        Booster->Feeder_Continuous_Request = false;
        Booster->Feeder_Plan_Omega = 0.0f;
        Booster->Feeder_Continuous_Progress = 0.0f;
        Booster->Feeder_Continuous_Last_Angle_Valid = false;
        Booster->Feeder_Stall_Boost_Latched = false;
        Booster->Feeder_Stall_Advance_Count = 0;
        Booster->Feeder_Stall_Reference_Angle = now_angle;
        Booster->Set_Feeder_Pending_Shot(false);
        Booster->Set_Booster_Control_Type(Booster_Control_Type_CEASEFIRE);

        // 位置停滞检测复位：回拨本身是主动反转，不能被当成"卡住"。
        Jamming_Stall_Reference_Angle = now_angle;
        Jamming_Stall_Count = 0;
        Jamming_Stall_Initialized = true;

        // 回拨一个完整爪距(2*PI/8 = 45°)：记下目标角，先切速度环把输出压住，
        // 下一拍起由 PROCESSING 按剩余角度主动回拨。
        Jamming_Back_Target_Angle = now_angle - Driver_Back_Angle;
        Booster->Motor_Driver.Set_Control_Method(Motor_DJI_Control_Method_OMEGA);
        Booster->Motor_Driver.Set_Target_Omega(0.0f);
        Booster->Motor_Driver.PID_Angle.Set_Integral_Error(0.0f);
        Booster->Motor_Driver.PID_Omega.Set_Integral_Error(0.0f);

        Set_Status(FSM_Anti_Jamming_Status_PROCESSING);

        break;
    }
    case (FSM_Anti_Jamming_Status_PROCESSING):
    {
        // 卡弹处理状态：按剩余角度闭环回拨，到位或超时退出。
        // 角度环是纯 P（Kp=4）时间常数 0.25 s，600 ms 内回不到容差带，
        // 所以这里改用速度环，目标角速度 = 增益 × 剩余角度，收敛快一个量级。
        const float now_angle = Booster->Motor_Driver.Get_Now_Angle();
        const float now_omega = Booster->Motor_Driver.Get_Now_Omega();
        const float remaining = Jamming_Back_Target_Angle - now_angle;
        // 到位判据：进入容差带且转速已降下来，避免带着惯性冲过目标角。
        const bool arrived = (Math_Abs(remaining) <= Driver_Back_Angle_Tolerance) &&
                             (Math_Abs(now_omega) <= 1.0f);

        if (arrived)
        {
            // 到位：锁存回拨目标角，交给 CEASEFIRE 的角度保持（不再刹车截断）。
            Booster->Motor_Driver.Set_Control_Method(Motor_DJI_Control_Method_ANGLE);
            Booster->Motor_Driver.Set_Target_Angle(Jamming_Back_Target_Angle);
            Booster->Motor_Driver.PID_Angle.Set_Integral_Error(0.0f);
            Booster->Motor_Driver.PID_Omega.Set_Integral_Error(0.0f);
            Set_Status(FSM_Anti_Jamming_Status_NORMAL);
        }
        else if (Status[Now_Status_Serial].Count_Time >= Jamming_Solving_Time_Threshold)
        {
            // 超时保护：锁在当前角度，避免对着阻挡持续顶。
            Booster->Motor_Driver.Set_Control_Method(Motor_DJI_Control_Method_ANGLE);
            Booster->Motor_Driver.Set_Target_Angle(now_angle);
            Booster->Motor_Driver.PID_Angle.Set_Integral_Error(0.0f);
            Booster->Motor_Driver.PID_Omega.Set_Integral_Error(0.0f);
            Set_Status(FSM_Anti_Jamming_Status_NORMAL);
        }
        else
        {
            // 目标角速度 = 增益 × 剩余角度，限幅到角度环输出上限。
            float omega_target = Driver_Back_Omega_Gain * remaining;
            Math_Constrain(&omega_target, -Booster->Feeder_Angle_Out_Max,
                           Booster->Feeder_Angle_Out_Max);
            Booster->Motor_Driver.Set_Control_Method(Motor_DJI_Control_Method_OMEGA);
            Booster->Motor_Driver.Set_Target_Omega(omega_target);
        }

        break;
    }
    }
}

/**
 * @brief 发射机构初始化
 */
void Class_Booster::Init()
{
    // 上电默认失能；只有交互层确认 RB 先释放、后按下才允许启动摩擦轮。
    Booster_Control_Type = Booster_Control_Type_DISABLE;

    // 正常状态，卡弹嫌疑状态，卡弹反应状态，卡弹处理状态
    FSM_Anti_Jamming.Booster = this;
    FSM_Anti_Jamming.Init(4, FSM_Anti_Jamming_Status_NORMAL);

    // 拨弹盘电机初始化

    // PID初始化
    Motor_Driver.PID_Angle.Init(Feeder_Angle_KP, 0.0f, 0.0f, 0.0f,
                                  Feeder_Angle_Out_Max, Feeder_Angle_Out_Max);
    // 内环速度环：PI + 条件积分抗饱和，电流上限 3 A。
    Motor_Driver.PID_Omega.Init(Feeder_Speed_KP, Feeder_Speed_KI, 0.0f, 0.0f,
                                  Feeder_Speed_I_Out_Max, Feeder_Speed_Out_Max);
    Motor_Driver.PID_Omega.Set_Integral_Anti_Windup(true);
    // 电机初始化（2026-12-23 CAN1/CAN2 互换：发射机构走 CAN1，命令帧 0x1FF）
    Motor_Driver.Init(&hcan1, Motor_DJI_ID_0x205, Motor_DJI_Control_Method_OMEGA,
                      36.0f, Feeder_Current_Max);

    // 摩擦轮电机左

    // 滤波器初始化（2 拍滑动平均，约 0.5 ms 群延迟；原 6 拍会把单发掉速尖峰削平）
    Motor_Friction_Left.Filter_Fourier_Omega.Init(0.0f, 0.0f, Filter_Fourier_Type_LOWPASS, 25.0f, 0.0f, 1000.0f);
    // PID初始化
    Motor_Friction_Left.PID_Omega.Init(Friction_Speed_KP, Friction_Speed_KI, 0.0f, 0.0f,
                                        Friction_Speed_I_Out_Max, Friction_Speed_Out_Max, 0.001f, 0.0f, 0.0f, 0.0f,
                                        Friction_Speed_I_Separate);
    Motor_Friction_Left.PID_Omega.Set_Integral_Anti_Windup(true);
    Motor_Friction_Left.Speed_FF = Friction_Speed_FF;
    // 拖曳曲线的库仑项 + 加速度前馈（斜坡跟踪用）。
    Motor_Friction_Left.Speed_FF_Base = Friction_Speed_FF_Base;
    Motor_Friction_Left.Accel_FF = Friction_Accel_FF;
    // 把超速比例刹车与起动补偿的参数下发到电机层。
    Motor_Friction_Left.Overspeed_Brake_Gain = Friction_Overspeed_Brake_Gain;
    // 超速阈值系数与刹车电流上限（独立于总权限，避免"满权限反向"）。
    Motor_Friction_Left.Overspeed_Limit_Factor = Friction_Overspeed_Limit_Factor;
    Motor_Friction_Left.Overspeed_Brake_Max = Friction_Overspeed_Brake_Max;
    Motor_Friction_Left.Breakaway_Current = Friction_Breakaway_Current;
    Motor_Friction_Left.Breakaway_Timeout_Ms = Friction_Breakaway_Timeout_Ms;
    // 起动补偿的斜坡与"已经转起来"阈值。
    Motor_Friction_Left.Breakaway_Attack_A_Per_Ms = Friction_Breakaway_Attack_A_Per_Ms;
    Motor_Friction_Left.Breakaway_Release_A_Per_Ms = Friction_Breakaway_Release_A_Per_Ms;
    Motor_Friction_Left.Breakaway_Omega = Friction_Breakaway_Omega;
    // 起动补偿的速度退出阈值与迟滞重新武装阈值。
    Motor_Friction_Left.Breakaway_Exit_Omega = Friction_Breakaway_Exit_Omega;
    Motor_Friction_Left.Breakaway_Rearm_Omega = Friction_Breakaway_Rearm_Omega;
    // ESC "不导通" 故障判据。
    Motor_Friction_Left.ESC_Fault_Command_mA = Friction_ESC_Fault_Command_mA;
    Motor_Friction_Left.ESC_Fault_Feedback_mA = Friction_ESC_Fault_Feedback_mA;
    Motor_Friction_Left.ESC_Fault_Omega = Friction_ESC_Fault_Omega;
    Motor_Friction_Left.ESC_Fault_Timeout_Ms = Friction_ESC_Fault_Timeout_Ms;
    // 电机初始化（CAN1）
    Motor_Friction_Left.Init(&hcan1, Motor_DJI_ID_0x206, Motor_DJI_Control_Method_OMEGA, 1.0f, Motor_DJI_Power_Limit_Status_DISABLE, Friction_Current_Max);

    // 摩擦轮电机右

    // 滤波器初始化（同左轮：2 拍滑动平均）
    Motor_Friction_Right.Filter_Fourier_Omega.Init(0.0f, 0.0f, Filter_Fourier_Type_LOWPASS, 25.0f, 0.0f, 1000.0f);
    // PID初始化
    Motor_Friction_Right.PID_Omega.Init(Friction_Speed_KP, Friction_Speed_KI, 0.0f, 0.0f,
                                         Friction_Speed_I_Out_Max, Friction_Speed_Out_Max, 0.001f, 0.0f, 0.0f, 0.0f,
                                         Friction_Speed_I_Separate);
    Motor_Friction_Right.PID_Omega.Set_Integral_Anti_Windup(true);
    Motor_Friction_Right.Speed_FF = Friction_Speed_FF;
    // 拖曳曲线的库仑项 + 加速度前馈（与左轮完全一致）。
    Motor_Friction_Right.Speed_FF_Base = Friction_Speed_FF_Base;
    Motor_Friction_Right.Accel_FF = Friction_Accel_FF;
    // 同左轮。
    Motor_Friction_Right.Overspeed_Brake_Gain = Friction_Overspeed_Brake_Gain;
    Motor_Friction_Right.Overspeed_Limit_Factor = Friction_Overspeed_Limit_Factor;
    Motor_Friction_Right.Overspeed_Brake_Max = Friction_Overspeed_Brake_Max;
    Motor_Friction_Right.Breakaway_Current = Friction_Breakaway_Current;
    Motor_Friction_Right.Breakaway_Timeout_Ms = Friction_Breakaway_Timeout_Ms;
    // 同左轮。
    Motor_Friction_Right.Breakaway_Attack_A_Per_Ms = Friction_Breakaway_Attack_A_Per_Ms;
    Motor_Friction_Right.Breakaway_Release_A_Per_Ms = Friction_Breakaway_Release_A_Per_Ms;
    Motor_Friction_Right.Breakaway_Omega = Friction_Breakaway_Omega;
    // 同左轮。
    Motor_Friction_Right.Breakaway_Exit_Omega = Friction_Breakaway_Exit_Omega;
    Motor_Friction_Right.Breakaway_Rearm_Omega = Friction_Breakaway_Rearm_Omega;
    // 同左轮。
    Motor_Friction_Right.ESC_Fault_Command_mA = Friction_ESC_Fault_Command_mA;
    Motor_Friction_Right.ESC_Fault_Feedback_mA = Friction_ESC_Fault_Feedback_mA;
    Motor_Friction_Right.ESC_Fault_Omega = Friction_ESC_Fault_Omega;
    Motor_Friction_Right.ESC_Fault_Timeout_Ms = Friction_ESC_Fault_Timeout_Ms;
    // 电机初始化（CAN1）
    Motor_Friction_Right.Init(&hcan1, Motor_DJI_ID_0x207, Motor_DJI_Control_Method_OMEGA, 1.0f, Motor_DJI_Power_Limit_Status_DISABLE, Friction_Current_Max);
}

/**
 * @brief TIM定时器中断定期检测电机是否存活
 */
void Class_Booster::TIM_100ms_Alive_PeriodElapsedCallback()
{
    Motor_Driver.TIM_100ms_Alive_PeriodElapsedCallback();
    Motor_Friction_Left.TIM_100ms_Alive_PeriodElapsedCallback();
    Motor_Friction_Right.TIM_100ms_Alive_PeriodElapsedCallback();
}

/**
 * @brief 定时器计算函数
 */
void Class_Booster::TIM_1ms_Calculate_PeriodElapsedCallback()
{
    FSM_Anti_Jamming.TIM_1ms_Calculate_PeriodElapsedCallback();

    // 摩擦轮目标转速斜坡。
    {
        const float max_step = Friction_Omega_Slew_Rate * 0.001f;
        const bool disabled = (Booster_Control_Type == Booster_Control_Type_DISABLE);
        const float target_left = disabled ? 0.0f : Friction_Omega;
        const float target_right = disabled ? 0.0f : -Friction_Omega;

        const float delta_left = target_left - Friction_Target_Omega_Left;
        if (delta_left > max_step)
            Friction_Target_Omega_Left += max_step;
        else if (delta_left < -max_step)
            Friction_Target_Omega_Left -= max_step;
        else
            Friction_Target_Omega_Left = target_left;

        const float delta_right = target_right - Friction_Target_Omega_Right;
        if (delta_right > max_step)
            Friction_Target_Omega_Right += max_step;
        else if (delta_right < -max_step)
            Friction_Target_Omega_Right -= max_step;
        else
            Friction_Target_Omega_Right = target_right;
    }

    // 拨弹单发状态机：必须持续到角度到位或超时才能退出 SPOT。
    if (Feeder_Shot_Active)
    {
        ++Feeder_Shot_Count;

        const float feeder_now = Motor_Driver.Get_Now_Angle();
        const float remainder = Feeder_Shot_Target_Angle - feeder_now;
        const float abs_remainder = Math_Abs(remainder);
        // 失控保护：输出轴转速超过阈值说明这一发已经跑飞。
        const bool runaway = (Motor_Driver.Get_Now_Omega() > Feeder_Max_Omega) ||
                             (Motor_Driver.Get_Now_Omega() < -Feeder_Max_Omega);

        // 到位判定采用单向粘滞。
        if (!Feeder_Shot_Arrived && (abs_remainder <= Feeder_Shot_Angle_Tolerance))
        {
            Feeder_Shot_Arrived = true;
        }

        // 用速度环的一阶等效模型规划速度，输出速度目标给速度环。
        float v_target = 0.0f;
        {
            const float sign = (remainder >= 0.0f) ? 1.0f : -1.0f;
            const float v_now = Math_Abs(Motor_Driver.Get_Now_Omega());
            // 剩余距离允许的最大速度（线性停止模型）。
            float v_limit = abs_remainder / Feeder_Shot_Servo_Tau;
            // 起步可达的最大速度（加速度受限）。
            float v_achievable = sqrtf(v_now * v_now +
                                       2.0f * Feeder_Shot_Accel * abs_remainder);
            if (v_achievable > Feeder_Shot_Cruise_Omega)
            {
                v_achievable = Feeder_Shot_Cruise_Omega;
            }
            // 硬安全上限：拨盘速度目标不得超过 Feeder_Plan_Max_Omega。
            if (v_achievable > Feeder_Plan_Max_Omega)
            {
                v_achievable = Feeder_Plan_Max_Omega;
            }
            if (v_limit > v_achievable)
            {
                v_limit = v_achievable;
            }
            v_target = sign * v_limit;
        }
        // 速度目标按加速度限制逼近，避免起动瞬间电流阶跃踢飞打印件。
        const float max_delta = Feeder_Plan_Accel * 0.001f;
        const float delta_v = v_target - Feeder_Plan_Omega;
        if (delta_v > max_delta)
        {
            Feeder_Plan_Omega += max_delta;
        }
        else if (delta_v < -max_delta)
        {
            Feeder_Plan_Omega -= max_delta;
        }
        else
        {
            Feeder_Plan_Omega = v_target;
        }

        // 堵转助推：拨盘推不动时把总指令电流抬起来。
        {
            const float plan_abs = Math_Abs(Feeder_Plan_Omega);
            const float angle_now = Motor_Driver.Get_Now_Angle();

            // 位置推进量（相对"最近一次确实在前进时的角度"）
            const float advance = Math_Abs(angle_now - Feeder_Stall_Reference_Angle);
            if (advance >= Feeder_Stall_Advance_Threshold)
            {
                // 位置确实在前进 => 刷新参考角，解除闩锁，计时清零
                Feeder_Stall_Reference_Angle = angle_now;
                Feeder_Stall_Advance_Count = 0;
                Feeder_Stall_Boost_Latched = false;
            }
            else
            {
                ++Feeder_Stall_Advance_Count;
            }

            if (!Feeder_Stall_Boost_Latched &&
                !Feeder_Shot_Arrived &&
                Feeder_Stall_Advance_Count >= Feeder_Stall_Advance_Timeout &&
                plan_abs >= Feeder_Stall_Boost_Min_Omega)
            {
                // 位置连续无进展 => 闩锁助推
                Feeder_Stall_Boost_Latched = true;
                Feeder_Stall_Boost_Start_Count = Feeder_Shot_Count;
            }

            if (Feeder_Stall_Boost_Latched &&
                !Feeder_Shot_Arrived &&
                Feeder_Shot_Count - Feeder_Stall_Boost_Start_Count <=
                    Feeder_Stall_Boost_Max_Duration)
            {
                // 速度环输出是上一拍的 Target_Current。
                const float cmd_now = Motor_Driver.Get_Target_Current();
                const float need = Feeder_Stall_Boost_Current - cmd_now;
                if (need > 0.0f)
                {
                    Motor_Driver.Set_Feedforward_Current((Feeder_Plan_Omega > 0.0f) ? need : -need);
                }
            }
            else if (Feeder_Stall_Boost_Latched &&
                     (Feeder_Shot_Arrived ||
                      Feeder_Shot_Count - Feeder_Stall_Boost_Start_Count >
                          Feeder_Stall_Boost_Max_Duration))
            {
                // 到位锁存 / 闩锁超时 => 解除
                Feeder_Stall_Boost_Latched = false;
            }
        }

        // 结束条件：到位且已经减速下来。
        const bool slowed_down = (Math_Abs(Motor_Driver.Get_Now_Omega()) <=
                                  Feeder_Shot_Stop_Omega);
        if ((Feeder_Shot_Arrived && slowed_down) || runaway ||
            Feeder_Shot_Count >= Feeder_Shot_Timeout)
        {
            Feeder_Shot_Active = false;
            // 锁存当前角度作为保持目标：之后外扰产生角度误差，角度环给出保持力矩,
            Motor_Driver.Set_Target_Angle(Motor_Driver.Get_Now_Angle());
            Motor_Driver.PID_Angle.Set_Integral_Error(0.0f);
            Feeder_Plan_Omega = 0.0f;

            if (!runaway)
            {
                ++Feeder_Total_Shots;
            }

            // 单发到位后不再无条件停火。
            if (runaway)
            {
                Feeder_Continuous_Request = false;
                Set_Booster_Control_Type(Booster_Control_Type_CEASEFIRE);
            }
            else if (Feeder_Continuous_Request)
            {
                // 用 setter 而不是直接赋值：
                Set_Booster_Control_Type(Booster_Control_Type_CONTINUOUS);
            }
            else
            {
                Set_Booster_Control_Type(Booster_Control_Type_CEASEFIRE);
            }
        }
    }

    // DISABLE 优先级最高：即使防卡弹 FSM 正处于 PROCESSING，也必须每周期清零三台电机。
    if (Booster_Control_Type == Booster_Control_Type_DISABLE ||
        FSM_Anti_Jamming.Get_Now_Status_Serial() == FSM_Anti_Jamming_Status_NORMAL ||
        FSM_Anti_Jamming.Get_Now_Status_Serial() == FSM_Anti_Jamming_Status_JAMMING_SUSPECT)
    {
        Output();
    }

    Motor_Driver.TIM_Calculate_PeriodElapsedCallback();
    Motor_Friction_Left.TIM_Calculate_PeriodElapsedCallback();
    Motor_Friction_Right.TIM_Calculate_PeriodElapsedCallback();
}

/**
 * @brief 立刻结束在途单发，并把速度目标接到当前转速上
 * @note 交互层从"单发"切到"连发"时调用。
 *
 * 连发的物理含义是"拨盘持续匀速旋转，弹丸被连续推出",
 * 根本不存在"一发一发"的概念，所以在途的那一发没有继续跑完的必要。
 */
void Class_Booster::Abort_Feeder_Shot()
{
    if (!Feeder_Shot_Active)
    {
        // 没有在途单发：只要保证速度目标从当前转速接上去即可。
        Feeder_Plan_Omega = Motor_Driver.Get_Now_Omega();
        return;
    }

    Feeder_Shot_Active = false;
    Feeder_Shot_Arrived = false;
    Feeder_Shot_Count = 0;
    // 锁存当前角度：之后回到停火态时 ANGLE 环用得上。
    Motor_Driver.Set_Target_Angle(Motor_Driver.Get_Now_Angle());
    Motor_Driver.PID_Angle.Set_Integral_Error(0.0f);
    Motor_Driver.PID_Omega.Set_Integral_Error(0.0f);
    // 关键把速度目标接到当前实际转速。
    Feeder_Plan_Omega = Motor_Driver.Get_Now_Omega();
}

/**
 * @brief 输出到电机
 */
void Class_Booster::Output()
{
    switch (Booster_Control_Type)
    {
    case (Booster_Control_Type_DISABLE):
    {
        // 摩擦轮改成"主动制动", 不再用零电流自由滑行。
        Motor_Driver.Set_Control_Method(Motor_DJI_Control_Method_CURRENT);

        Motor_Friction_Left.Set_Control_Method(Motor_DJI_Control_Method_CURRENT);
        Motor_Friction_Right.Set_Control_Method(Motor_DJI_Control_Method_CURRENT);

        // 制动电流必须限幅，并且加零速锁存。
        float friction_brake_left = 0.0f;
        const float friction_omega_left = Motor_Friction_Left.Get_Now_Filter_Omega();
        if (Math_Abs(friction_omega_left) > Friction_Brake_Zero_Omega)
        {
            friction_brake_left = -Friction_Brake_Gain * friction_omega_left;
            Math_Constrain(&friction_brake_left, -Friction_Brake_Current_Max, Friction_Brake_Current_Max);
        }
        float friction_brake_right = 0.0f;
        const float friction_omega_right = Motor_Friction_Right.Get_Now_Filter_Omega();
        if (Math_Abs(friction_omega_right) > Friction_Brake_Zero_Omega)
        {
            friction_brake_right = -Friction_Brake_Gain * friction_omega_right;
            Math_Constrain(&friction_brake_right, -Friction_Brake_Current_Max, Friction_Brake_Current_Max);
        }

        Motor_Driver.PID_Angle.Set_Integral_Error(0.0f);
        Motor_Driver.PID_Omega.Set_Integral_Error(0.0f);
        Motor_Friction_Left.PID_Angle.Set_Integral_Error(0.0f);
        Motor_Friction_Left.PID_Omega.Set_Integral_Error(0.0f);
        Motor_Friction_Right.PID_Angle.Set_Integral_Error(0.0f);
        Motor_Friction_Right.PID_Omega.Set_Integral_Error(0.0f);

        Motor_Driver.Set_Target_Current(0.0f);
        Motor_Driver.Set_Target_Omega(0.0f);
        Motor_Driver.Set_Feedforward_Current(0.0f);
        Motor_Driver.Set_Feedforward_Omega(0.0f);

        // 摩擦轮：目标转速由斜坡给出（DISABLE 时斜坡目标为 0 -> 主动刹停）
        Motor_Friction_Left.Set_Target_Current(friction_brake_left);
        Motor_Friction_Left.Set_Target_Omega(Friction_Target_Omega_Left);
        Motor_Friction_Left.Set_Feedforward_Current(0.0f);
        Motor_Friction_Left.Set_Feedforward_Omega(0.0f);

        Motor_Friction_Right.Set_Target_Current(friction_brake_right);
        Motor_Friction_Right.Set_Target_Omega(Friction_Target_Omega_Right);
        Motor_Friction_Right.Set_Feedforward_Current(0.0f);
        Motor_Friction_Right.Set_Feedforward_Omega(0.0f);

        // 真正失能时单发状态机一并复位，避免下次 RB 释放时接着上一发冲。
        Feeder_Shot_Active = false;
        // 连发请求一并复位：RB 释放后重新武装时不能自动接着连发。
        Feeder_Continuous_Request = false;
        // 规划器状态一并复位：否则下次起发时规划速度不是从 0 开始。
        Feeder_Shot_Arrived = false;
        Feeder_Plan_Omega = 0.0f;
        // 连发计发的状态一并复位：失能后拨盘可能被外力拨动。
        Feeder_Continuous_Progress = 0.0f;
        Feeder_Continuous_Last_Angle_Valid = false;

        break;
    }
    case (Booster_Control_Type_CEASEFIRE):
    {
        // 停火：摩擦轮继续恒速待命。
        Motor_Friction_Left.Set_Control_Method(Motor_DJI_Control_Method_OMEGA);
        Motor_Friction_Right.Set_Control_Method(Motor_DJI_Control_Method_OMEGA);

        // 连发退出时拨盘还在高速旋转，先把它刹下来。
        const float feeder_omega_now = Motor_Driver.Get_Now_Omega();
        if (Motor_Driver.Get_Control_Method() == Motor_DJI_Control_Method_ANGLE)
        {
            // 已在角度保持模式：目标角由单发结束或卡弹回拨到位时一次性锁存，
            // 这里不能再切速度模式反向刹车，否则会把没走完的回拨目标角截在半路。
        }
        else if (Math_Abs(feeder_omega_now) > Feeder_Brake_Stop_Omega)
        {
            Motor_Driver.Set_Control_Method(Motor_DJI_Control_Method_OMEGA);
            Motor_Driver.Set_Target_Omega((feeder_omega_now > 0.0f) ?
                                          (-Feeder_Brake_Omega) : Feeder_Brake_Omega);
            Feeder_Plan_Omega = 0.0f;
        }
        else
        {
            // 从 DISABLE / OMEGA 恢复：回到角度保持模式，目标锁定在当前角度。
            Motor_Driver.Set_Control_Method(Motor_DJI_Control_Method_ANGLE);
            Motor_Driver.Set_Target_Angle(Motor_Driver.Get_Now_Angle());
            Motor_Driver.PID_Angle.Set_Integral_Error(0.0f);
            Motor_Driver.PID_Omega.Set_Integral_Error(0.0f);
        }
        // ANGLE 模式：目标角度在单发结束/中止时一次性锁存，这里不再刷新。

        Motor_Friction_Left.Set_Target_Omega(Friction_Target_Omega_Left);
        Motor_Friction_Right.Set_Target_Omega(Friction_Target_Omega_Right);

        break;
    }
    case (Booster_Control_Type_SPOT):
    {
        // 单发模式
        Motor_Friction_Left.Set_Control_Method(Motor_DJI_Control_Method_OMEGA);
        Motor_Friction_Right.Set_Control_Method(Motor_DJI_Control_Method_OMEGA);

        if (!Feeder_Shot_Active)
        {
            // 本发开始前先确认拨盘没有在失控旋转。
            const float feeder_omega = Motor_Driver.Get_Now_Omega();
            if (feeder_omega > Feeder_Max_Omega || feeder_omega < -Feeder_Max_Omega)
            {
                Feeder_Shot_Active = false;
                // 失控时无条件撤销连发请求（安全优先）。
                Feeder_Continuous_Request = false;
                Set_Booster_Control_Type(Booster_Control_Type_CEASEFIRE);
                break;
            }
            // 第一次进入 SPOT: 设定本发目标角度并清积分。
            Feeder_Shot_Target_Angle = Motor_Driver.Get_Now_Angle() +
                                       2.0f * PI / Ammo_Num_Per_Round;
            Feeder_Shot_Count = 0;
            // 粘滞到位标志必须在本发开始时清零。
            Feeder_Shot_Arrived = false;
            Feeder_Plan_Omega = 0.0f;
            Feeder_Shot_Active = true;
            // 堵转助推的状态必须在本发开始时清零。
            Feeder_Stall_Reference_Angle = Motor_Driver.Get_Now_Angle();
            Feeder_Stall_Advance_Count = 0;
            Feeder_Stall_Boost_Latched = false;
            Feeder_Stall_Boost_Start_Count = 0;
            Motor_Driver.PID_Angle.Set_Integral_Error(0.0f);
            Motor_Driver.PID_Omega.Set_Integral_Error(0.0f);
        }
        // 单发用速度模式，速度目标由位置规划器给出。
        Motor_Driver.Set_Control_Method(Motor_DJI_Control_Method_OMEGA);
        Motor_Driver.Set_Target_Omega(Feeder_Plan_Omega);

        Motor_Friction_Left.Set_Target_Omega(Friction_Target_Omega_Left);
        Motor_Friction_Right.Set_Target_Omega(Friction_Target_Omega_Right);

        break;
    }
    case (Booster_Control_Type_CONTINUOUS):
    {
        // 连发模式：拨盘持续匀速旋转。

        // 连发时按转过的角度补计发数。
        {
            const float now_angle = Motor_Driver.Get_Now_Angle();
            if (Feeder_Continuous_Last_Angle_Valid)
            {
                const float delta = now_angle - Feeder_Continuous_Last_Angle;
                // 正常连发时每毫秒最多走 12 mrad(12 rad/s)。
                if ((delta > 0.0f) && (delta < 0.05f))
                {
                    Feeder_Continuous_Progress += delta;
                    const float shot_step = 2.0f * PI / Ammo_Num_Per_Round;
                    while (Feeder_Continuous_Progress >= shot_step)
                    {
                        Feeder_Continuous_Progress -= shot_step;
                        ++Feeder_Total_Shots;
                    }
                }
                else if (delta < 0.0f)
                {
                    // 反向（比如防卡弹回拨）不计发数。
                    Feeder_Continuous_Progress = 0.0f;
                }
            }
            Feeder_Continuous_Last_Angle = now_angle;
            Feeder_Continuous_Last_Angle_Valid = true;
        }

        Motor_Driver.Set_Control_Method(Motor_DJI_Control_Method_OMEGA);
        Motor_Friction_Left.Set_Control_Method(Motor_DJI_Control_Method_OMEGA);
        Motor_Friction_Right.Set_Control_Method(Motor_DJI_Control_Method_OMEGA);

        // 这里不再有"在途单发接管连发"的分支。

        // 目标角速度 = 目标射速 * 单发步进角。
        const float continuous_target =
            Target_Ammo_Shoot_Frequency * 2.0f * PI / Ammo_Num_Per_Round;
        // 硬安全上限（见 crt_booster.h 的 Feeder_Plan_Max_Omega）。
        const float continuous_target_clamped =
            (continuous_target > Feeder_Plan_Max_Omega) ? Feeder_Plan_Max_Omega
                                                         : continuous_target;
        // 起步/变速斜坡（与单发规划器同一套加速度限制）。
        {
            const float max_delta = Feeder_Plan_Accel * 0.001f;
            const float delta = continuous_target_clamped - Feeder_Plan_Omega;
            if (delta > max_delta)
            {
                Feeder_Plan_Omega += max_delta;
            }
            else if (delta < -max_delta)
            {
                Feeder_Plan_Omega -= max_delta;
            }
            else
            {
                // 必须用钳位后的目标收敛。
                Feeder_Plan_Omega = continuous_target_clamped;
            }
        }

        // 连发时长保护：超过上限强制停火，交给交互层重新武装。
        if (Feeder_Continuous_Duration_Count >= Feeder_Continuous_Max_DurationMs)
        {
            Feeder_Continuous_Request = false;
            Set_Booster_Control_Type(Booster_Control_Type_CEASEFIRE);
            break;
        }
        ++Feeder_Continuous_Duration_Count;

        Motor_Driver.Set_Control_Method(Motor_DJI_Control_Method_OMEGA);
        Motor_Driver.Set_Target_Omega(Feeder_Plan_Omega);

        Motor_Friction_Left.Set_Target_Omega(Friction_Target_Omega_Left);
        Motor_Friction_Right.Set_Target_Omega(Friction_Target_Omega_Right);

        break;
    }
    }

    // 拨盘超速保护 （放在 switch 之后，优先级最高）。
    const float feeder_omega = Motor_Driver.Get_Now_Omega();
    if ((feeder_omega > Feeder_Max_Omega) || (feeder_omega < -Feeder_Max_Omega))
    {
        Motor_Driver.Set_Control_Method(Motor_DJI_Control_Method_CURRENT);
        Motor_Driver.Set_Target_Current((feeder_omega > 0.0f) ?
                                        -Feeder_Overspeed_Brake_Current :
                                         Feeder_Overspeed_Brake_Current);
        Motor_Driver.PID_Angle.Set_Integral_Error(0.0f);
        Motor_Driver.PID_Omega.Set_Integral_Error(0.0f);
    }
}

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
