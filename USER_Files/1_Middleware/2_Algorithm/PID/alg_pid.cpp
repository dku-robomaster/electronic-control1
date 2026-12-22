/**
 * @file    alg_pid.cpp
 * @brief   PID 算法实现：位置式 PID 控制器，支持前馈、死区、变速积分、积分分离与条件积分抗饱和
 * @author  yssickjgd 1345578933@qq.com
 * @version 1.0
 *
 * @copyright USTC-RoboWalker (c) 2023
 *
 */

/* 头文件包含 ---- */

#include "alg_pid.h"

/* 私有宏定义 -- */

/* 私有类型 ---- */

/* 私有变量 ------ */

/* 私有函数声明 -- */

/* 函数原型声明 -- */

/**
 * @brief PID 初始化
 *
 * @param __K_P                    P 值
 * @param __K_I                    I 值
 * @param __K_D                    D 值
 * @param __K_F                    前馈
 * @param __I_Out_Max              积分限幅
 * @param __Out_Max                输出限幅
 * @param __D_T                    积分计算的时间片长度
 * @param __Dead_Zone              死区误差阈值
 * @param __I_Variable_Speed_A     变速积分误差阈值 A
 * @param __I_Variable_Speed_B     变速积分误差阈值 B
 * @param __I_Separate_Threshold   积分分离误差阈值
 * @param __D_First                是否开启微分先行
 * @param __Integral_Anti_Windup   是否开启条件积分抗饱和
 */
void Class_PID::Init(float __K_P, float __K_I, float __K_D, float __K_F, float __I_Out_Max, float __Out_Max, float __D_T, float __Dead_Zone, float __I_Variable_Speed_A, float __I_Variable_Speed_B, float __I_Separate_Threshold, Enum_PID_D_First __D_First, bool __Integral_Anti_Windup)
{
    K_P = __K_P;
    K_I = __K_I;
    K_D = __K_D;
    K_F = __K_F;
    I_Out_Max = __I_Out_Max;
    Out_Max = __Out_Max;
    D_T = __D_T;
    Dead_Zone = __Dead_Zone;
    I_Variable_Speed_A = __I_Variable_Speed_A;
    I_Variable_Speed_B = __I_Variable_Speed_B;
    I_Separate_Threshold = __I_Separate_Threshold;
    D_First = __D_First;
    Integral_Anti_Windup = __Integral_Anti_Windup;
}

/**
 * @brief PID 调整值，计算周期与 D_T 相同
 *
 * @return 输出值
 */
void Class_PID::TIM_Calculate_PeriodElapsedCallback()
{
    float p_out = 0.0f;
    float i_out = 0.0f;
    float d_out = 0.0f;
    float f_out = 0.0f;
    float error;
    float abs_error;
    float speed_ratio;

    error = Target - Now;
    abs_error = Math_Abs(error);

    if (abs_error < Dead_Zone)
    {
        Target = Now;
        error = 0.0f;
        abs_error = 0.0f;
    }
    else if (error > 0.0f && abs_error > Dead_Zone)
    {
        error -= Dead_Zone;
    }
    else if (error < 0.0f && abs_error > Dead_Zone)
    {
        error += Dead_Zone;
    }

    p_out = K_P * error;

    if (I_Variable_Speed_A == 0.0f && I_Variable_Speed_B == 0.0f)
    {
        speed_ratio = 1.0f;
    }
    else if (abs_error <= I_Variable_Speed_A)
    {
        speed_ratio = 1.0f;
    }
    else if (abs_error < I_Variable_Speed_B)
    {
        speed_ratio = (I_Variable_Speed_B - abs_error) /
                      (I_Variable_Speed_B - I_Variable_Speed_A);
    }
    else
    {
        speed_ratio = 0.0f;
    }

    if (D_First == PID_D_First_DISABLE)
    {
        d_out = K_D * (error - Pre_Error) / D_T;
    }
    else
    {
        d_out = -K_D * (Now - Pre_Now) / D_T;
    }
    f_out = K_F * (Target - Pre_Target);

    // K_I 为 0 表示该环路有意做成纯 P 环，不积累无用的积分状态
    // （空载裸电机台架测试需要这一点）。
    if (K_I == 0.0f)
    {
        Integral_Error = 0.0f;
        i_out = 0.0f;
    }
    // 除非为已知会饱和的执行器（云台角速度 PID）显式开启抗积分饱和，
    // 否则保持 USTC 原有的积分通路不变。
    else if (!Integral_Anti_Windup)
    {
        if (I_Out_Max != 0.0f && K_I != 0.0f)
        {
            Math_Constrain(&Integral_Error, -I_Out_Max / K_I, I_Out_Max / K_I);
        }

        if (I_Separate_Threshold == 0.0f)
        {
            Integral_Error += speed_ratio * D_T * error;
            i_out = K_I * Integral_Error;
        }
        else if (abs_error < I_Separate_Threshold)
        {
            Integral_Error += speed_ratio * D_T * error;
            i_out = K_I * Integral_Error;
        }
        else
        {
            Integral_Error = 0.0f;
            i_out = 0.0f;
        }
    }
    else
    {
        const float previous_integral_error = Integral_Error;
        float candidate_integral_error = previous_integral_error;

        if (I_Separate_Threshold != 0.0f && abs_error >= I_Separate_Threshold)
        {
            candidate_integral_error = 0.0f;
        }
        else
        {
            candidate_integral_error += speed_ratio * D_T * error;
        }

        if (I_Out_Max != 0.0f && K_I != 0.0f)
        {
            Math_Constrain(&candidate_integral_error, -I_Out_Max / K_I, I_Out_Max / K_I);
        }

        const float candidate_i_out = K_I * candidate_integral_error;
        const float candidate_unsaturated_out = p_out + candidate_i_out + d_out + f_out;
        const bool has_upper_limit = (Out_Max != 0.0f);
        const bool has_lower_limit = Output_Lower_Limit_Enable || (Out_Max != 0.0f);
        const float lower_limit = Output_Lower_Limit_Enable ? Out_Min : -Out_Max;
        const bool pushes_high_saturation =
            has_upper_limit && (candidate_unsaturated_out > Out_Max) && (error > 0.0f);
        const bool pushes_low_saturation =
            has_lower_limit && (candidate_unsaturated_out < lower_limit) && (error < 0.0f);

        // 只拒绝会继续推向饱和方向的积分。误差反向时，
        // 允许积分回退已经积累的状态。
        if (!pushes_high_saturation && !pushes_low_saturation)
        {
            Integral_Error = candidate_integral_error;
        }
        i_out = K_I * Integral_Error;
    }

    Out = p_out + i_out + d_out + f_out;
    if (Output_Lower_Limit_Enable)
    {
        if (Out < Out_Min) Out = Out_Min;
        if (Out_Max != 0.0f && Out > Out_Max) Out = Out_Max;
    }
    else if (Out_Max != 0.0f)
    {
        Math_Constrain(&Out, -Out_Max, Out_Max);
    }

    Pre_Now = Now;
    Pre_Target = Target;
    Pre_Out = Out;
    Pre_Error = error;
}

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
