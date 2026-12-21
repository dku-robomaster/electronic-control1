/**
 * @file crt_booster_motor.cpp
 * @brief 摩擦轮电机实现：电流标定修正、拖曳与加速度前馈合成、起动补偿与超速比例刹车、ESC 不导通故障检测
 * @author yssickjgd (1345578933@qq.com)
 * @version 1.0
 * @copyright USTC-RoboWalker (c) 2024
 */

/* 头文件包含 ----------------------------------------------------------------*/

#include "crt_booster_motor.h"

/* 私有宏定义 ----------------------------------------------------------------*/

/* 私有类型 ------------------------------------------------------------------*/

/* 私有变量 ------------------------------------------------------------------*/

/* 私有函数声明 ------------------------------------------------------------*/

/* 函数原型声明 ------------------------------------------------------------*/

/**
 * @brief 摩擦轮电机初始化
 * @note 明确 C620 的电流标定。官方 C620 使用说明 V1.0：
 *       CAN 电流给定 -16384 ~ 16384 对应 -20 A ~ 20 A（最大持续电流 20 A）。
 *
 * 之前这里误写成 16384/10，等于把每条电流指令都放大 2 倍（标称 3 A 实际 6 A），
 * 同时把反馈电流读数压缩成真值的一半。现已改回与基类一致的 16384/20，
 * 现在参数里的 A 就是物理电流 A，遥测 frLcmd/frLcur 也是真实物理电流。
 */
void Class_Booster_Friction_Motor_DJI_C620::Init(CAN_HandleTypeDef *hcan,
                                                  Enum_Motor_DJI_ID __CAN_Rx_ID,
                                                  Enum_Motor_DJI_Control_Method __Motor_DJI_Control_Method,
                                                  float __Gearbox_Rate,
                                                  Enum_Motor_DJI_Power_Limit_Status __Power_Limit_Status,
                                                  float __Current_Max)
{
    Class_Motor_DJI_C620::Init(hcan, __CAN_Rx_ID, __Motor_DJI_Control_Method, __Gearbox_Rate,
                                __Power_Limit_Status, __Current_Max);

    // 16384 counts == ±20 A（C620 手册）。与基类一致，这里显式写出防止再被误改。
    Current_To_Out = 16384.0f / 20.0f;
    Theoretical_Output_Current_Max = 20.0f;
}

/**
 * @brief TIM定时器中断计算回调函数，计算周期取决于电机反馈周期
 */
void Class_Booster_Friction_Motor_DJI_C620::TIM_Calculate_PeriodElapsedCallback()
{
    Filter_Fourier_Omega.Set_Now(Rx_Data.Now_Omega);
    Filter_Fourier_Omega.TIM_Calculate_PeriodElapsedCallback();

    PID_Calculate();

    // 速度环的电流前馈= 拖曳曲线 + 加速度 前馈
    const float delta_omega = Target_Omega - Prev_Target_Omega;
    Prev_Target_Omega = Target_Omega;
    // 控制周期 1 ms(Class_Booster::TIM_1ms_Calculate_PeriodElapsedCallback)
    const float target_accel = delta_omega * 1000.0f;

    float tmp_value = Target_Current + Feedforward_Current;

    // 前馈只对速度环有意义。
    if (Motor_DJI_Control_Method == Motor_DJI_Control_Method_OMEGA ||
        Motor_DJI_Control_Method == Motor_DJI_Control_Method_ANGLE)
    {
        float feedforward = Target_Omega * Speed_FF;
        if (Target_Omega > 0.0f)
        {
            feedforward += Speed_FF_Base;
        }
        else if (Target_Omega < 0.0f)
        {
            feedforward -= Speed_FF_Base;
        }
        feedforward += Accel_FF * target_accel;
        // 加速度前馈的贡献不能超过总权限（否则斜坡一步就能把轮子甩出去）
        Math_Constrain(&feedforward, -Current_Max, Current_Max);
        tmp_value += feedforward;
    }

    Math_Constrain(&tmp_value, -Current_Max, Current_Max);
    // 记录最终下发值（含前馈与限幅），供遥测显示真实的驱动电流。
    Applied_Current = tmp_value;
    Out = tmp_value * Current_To_Out;

    // ESC "不导通" 故障检测。
    {
        const float command_mA = Math_Abs(tmp_value) * 1000.0f;
        const float feedback_mA = Math_Abs(Rx_Data.Now_Current) * 1000.0f;
        const float omega = Math_Abs(Filter_Fourier_Omega.Get_Out());
        if ((command_mA > ESC_Fault_Command_mA) &&
            (feedback_mA < ESC_Fault_Feedback_mA) &&
            (omega < ESC_Fault_Omega))
        {
            if (ESC_Fault_Count < ESC_Fault_Timeout_Ms)
            {
                ++ESC_Fault_Count;
            }
        }
        else
        {
            ESC_Fault_Count = 0U;
        }
        ESC_Fault = (ESC_Fault_Count >= ESC_Fault_Timeout_Ms);
    }

    Output();
}

/**
 * @brief 计算PID
 */
void Class_Booster_Friction_Motor_DJI_C620::PID_Calculate()
{
    switch (Motor_DJI_Control_Method)
    {
    case (Motor_DJI_Control_Method_CURRENT):
    {
        break;
    }
    case (Motor_DJI_Control_Method_OMEGA):
    {
        PID_Omega.Set_Target(Target_Omega + Feedforward_Omega);
        PID_Omega.Set_Now(Filter_Fourier_Omega.Get_Out());
        PID_Omega.TIM_Calculate_PeriodElapsedCallback();

        Target_Current = PID_Omega.Get_Out();

        // 超速保护。
        const float now_omega = Filter_Fourier_Omega.Get_Out();
        const float overspeed_limit = Overspeed_Limit_Factor *
                                      (Target_Omega > 0.0f ? Target_Omega : -Target_Omega);
        if ((overspeed_limit > 1.0f) &&
            ((now_omega > overspeed_limit) || (now_omega < -overspeed_limit)))
        {
            const float overspeed = Math_Abs(now_omega) - overspeed_limit;
            float brake_current = Overspeed_Brake_Gain * overspeed;
            if (brake_current > Overspeed_Brake_Max)
            {
                brake_current = Overspeed_Brake_Max;
            }
            Target_Current = (now_omega > 0.0f) ? -brake_current : brake_current;
            // 超速时清积分，避免解除保护后残留积分再次把轮子推满。
            PID_Omega.Set_Integral_Error(0.0f);
        }
        else
        {
            // 起动（静摩擦）补偿 —— 保底语义 + 斜坡 + 速度门控 + 迟滞。
            const float error = Target_Omega - now_omega;
            const bool has_demand = (Target_Omega > 0.5f) || (Target_Omega < -0.5f);
            const float abs_now = Math_Abs(now_omega);

            // 迟滞：越过退出阈值就解除武装，掉到重新武装阈值以下才恢复。
            if (abs_now < Breakaway_Rearm_Omega)
            {
                Breakaway_Armed = true;
            }
            else if (abs_now >= Breakaway_Exit_Omega)
            {
                Breakaway_Armed = false;
            }

            float target_level = 0.0f;
            if (has_demand && Breakaway_Armed && (abs_now < Breakaway_Exit_Omega))
            {
                if (Breakaway_Count < (int32_t)Breakaway_Timeout_Ms)
                {
                    ++Breakaway_Count;
                    target_level = (error < 0.0f) ? -Breakaway_Current : Breakaway_Current;
                }
                else
                {
                    // 超时 -> 计数器清零，下一个周期重新武装。
                    Breakaway_Count = 0;
                    target_level = 0.0f;
                }
            }
            else
            {
                Breakaway_Count = 0;
                target_level = 0.0f;
            }

            if (Breakaway_Level < target_level)
            {
                Breakaway_Level += Breakaway_Attack_A_Per_Ms;
                if (Breakaway_Level > target_level) Breakaway_Level = target_level;
            }
            else if (Breakaway_Level > target_level)
            {
                Breakaway_Level -= Breakaway_Release_A_Per_Ms;
                if (Breakaway_Level < target_level) Breakaway_Level = target_level;
            }

            // 保底：只保证幅值够破断静摩擦，绝不额外叠加。
            if (Breakaway_Level != 0.0f &&
                Math_Abs(Target_Current) < Math_Abs(Breakaway_Level))
            {
                Target_Current = Breakaway_Level;
            }
        }

        break;
    }
    case (Motor_DJI_Control_Method_ANGLE):
    {
        PID_Angle.Set_Target(Target_Angle);
        PID_Angle.Set_Now(Rx_Data.Now_Angle);
        PID_Angle.TIM_Calculate_PeriodElapsedCallback();

        Target_Omega = PID_Angle.Get_Out();

        PID_Omega.Set_Target(Target_Omega + Feedforward_Omega);
        PID_Omega.Set_Now(Filter_Fourier_Omega.Get_Out());
        PID_Omega.TIM_Calculate_PeriodElapsedCallback();

        Target_Current = PID_Omega.Get_Out();

        break;
    }
    default:
    {
        Target_Current = 0.0f;

        break;
    }
    }
    Feedforward_Current = 0.0f;
    Feedforward_Omega = 0.0f;
}

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
