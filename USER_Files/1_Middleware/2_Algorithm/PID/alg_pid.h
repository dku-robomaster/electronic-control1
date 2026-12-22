/**
 * @file    alg_pid.h
 * @brief   PID 算法：提供位置式 PID 控制器，支持前馈、死区、变速积分、积分分离与条件积分抗饱和
 * @author  yssickjgd (1345578933@qq.com)
 * @version 1.0
 *
 * @copyright USTC-RoboWalker (c) 2023
 *
 */

#ifndef ALG_PID_H
#define ALG_PID_H

/* 头文件包含 ---- */

#include "1_Middleware/1_Driver/Math/drv_math.h"

/* 宏定义 -------- */

/* 类型定义 ------ */

/**
 * @brief 微分先行
 *
 */
enum Enum_PID_D_First
{
    PID_D_First_DISABLE = 0,
    PID_D_First_ENABLE,
};

/**
 * @brief PID 算法，可复用
 *
 */
class Class_PID
{
public:
    void Init(float __K_P, float __K_I, float __K_D, float __K_F = 0.0f, float __I_Out_Max = 0.0f, float __Out_Max = 0.0f, float __D_T = 0.001f, float __Dead_Zone = 0.0f, float __I_Variable_Speed_A = 0.0f, float __I_Variable_Speed_B = 0.0f, float __I_Separate_Threshold = 0.0f, Enum_PID_D_First __D_First = PID_D_First_DISABLE, bool __Integral_Anti_Windup = false);

    inline float Get_Integral_Error();

    inline float Get_Out();

    // 遥测需要把速度环拆成 P 项和 I 项，才能读出稳态平衡电流。
    // I 项输出 = K_I * Integral_Error。
    inline float Get_K_I();

    inline void Set_K_P(float __K_P);

    inline void Set_K_I(float __K_I);

    inline void Set_K_D(float __K_D);

    inline void Set_K_F(float __K_F);

    inline void Set_I_Out_Max(float __I_Out_Max);

    inline void Set_Out_Max(float __Out_Max);

    // 启用非对称下限；不启用时保持原来的 ±Out_Max 对称限幅。
    inline void Set_Out_Min(float __Out_Min);

    inline void Set_I_Variable_Speed_A(float __Variable_Speed_I_A);

    inline void Set_I_Variable_Speed_B(float __Variable_Speed_I_B);

    inline void Set_I_Separate_Threshold(float __I_Separate_Threshold);

    inline void Set_Target(float __Target);

    inline void Set_Now(float __Now);

    inline void Set_Integral_Error(float __Integral_Error);

    // 可选的条件积分，默认关闭，以保持既有 USTC 环路的原有行为。
    inline void Set_Integral_Anti_Windup(bool __Enable);

    void TIM_Calculate_PeriodElapsedCallback();

protected:
    // 初始化相关常量

    // PID 计时器周期，s
    float D_T;
    // 死区，Error 在其绝对值内不输出
    float Dead_Zone;
    // 微分先行
    Enum_PID_D_First D_First;

    // 内部变量

    // 之前的当前值
    float Pre_Now = 0.0f;
    // 之前的目标值
    float Pre_Target = 0.0f;
    // 之前的输出值
    float Pre_Out = 0.0f;
    // 前向误差
    float Pre_Error = 0.0f;

    // 读变量

    // 输出值
    float Out = 0.0f;

    // 写变量

    // PID 的 P
    float K_P = 0.0f;
    // PID 的 I
    float K_I = 0.0f;
    // PID 的 D
    float K_D = 0.0f;
    // 前馈
    float K_F = 0.0f;

    // 积分限幅，0 为不限制
    float I_Out_Max = 0;
    // 输出限幅，0 为不限制
    float Out_Max = 0;
    // 可选输出下限；默认不启用，仍按 -Out_Max 限制。
    float Out_Min = 0.0f;
    bool Output_Lower_Limit_Enable = false;

    // 变速积分定速内段阈值，0 为不限制
    float I_Variable_Speed_A = 0.0f;
    // 变速积分变速区间，0 为不限制
    float I_Variable_Speed_B = 0.0f;
    // 积分分离阈值，需为正数，0 为不限制
    float I_Separate_Threshold = 0.0f;

    // 目标值
    float Target = 0.0f;
    // 当前值
    float Now = 0.0f;

    // 读写变量

    // 积分值
    float Integral_Error = 0.0f;

    bool Integral_Anti_Windup = false;
};

/* 外部变量 ------ */

/* 函数声明 ------ */

/**
 * @brief 获取积分值
 *
 * @return 积分值
 */
inline float Class_PID::Get_Integral_Error()
{
    return (Integral_Error);
}

/**
 * @brief 获取输出值
 *
 * @return float 输出值
 */
inline float Class_PID::Get_Out()
{
    return (Out);
}

/**
 * @brief 获取积分增益
 *
 * @return 积分增益 K_I
 */
inline float Class_PID::Get_K_I()
{
    return (K_I);
}

/**
 * @brief 设定 PID 的 P
 *
 * @param __K_P PID 的 P
 */
inline void Class_PID::Set_K_P(float __K_P)
{
    K_P = __K_P;
}

/**
 * @brief 设定 PID 的 I
 *
 * @param __K_I PID 的 I
 */
inline void Class_PID::Set_K_I(float __K_I)
{
    K_I = __K_I;
}

/**
 * @brief 设定 PID 的 D
 *
 * @param __K_D PID 的 D
 */
inline void Class_PID::Set_K_D(float __K_D)
{
    K_D = __K_D;
}

/**
 * @brief 设定前馈
 *
 * @param __K_F 前馈增益
 */
inline void Class_PID::Set_K_F(float __K_F)
{
    K_F = __K_F;
}

/**
 * @brief 设定积分限幅，0 为不限制
 *
 * @param __I_Out_Max 积分限幅，0 为不限制
 */
inline void Class_PID::Set_I_Out_Max(float __I_Out_Max)
{
    I_Out_Max = __I_Out_Max;
}

/**
 * @brief 设定输出限幅，0 为不限制
 *
 * @param __Out_Max 输出限幅，0 为不限制
 */
inline void Class_PID::Set_Out_Max(float __Out_Max)
{
    Out_Max = __Out_Max;
}

inline void Class_PID::Set_Out_Min(float __Out_Min)
{
    Out_Min = __Out_Min;
    Output_Lower_Limit_Enable = true;
}

/**
 * @brief 设定定速内段阈值，0 为不限制
 *
 * @param __I_Variable_Speed_A 定速内段阈值，0 为不限制
 */
inline void Class_PID::Set_I_Variable_Speed_A(float __I_Variable_Speed_A)
{
    I_Variable_Speed_A = __I_Variable_Speed_A;
}

/**
 * @brief 设定变速区间，0 为不限制
 *
 * @param __I_Variable_Speed_B 变速区间，0 为不限制
 */
inline void Class_PID::Set_I_Variable_Speed_B(float __I_Variable_Speed_B)
{
    I_Variable_Speed_B = __I_Variable_Speed_B;
}

/**
 * @brief 设定积分分离阈值，需为正数，0 为不限制
 *
 * @param __I_Separate_Threshold 积分分离阈值，需为正数，0 为不限制
 */
inline void Class_PID::Set_I_Separate_Threshold(float __I_Separate_Threshold)
{
    I_Separate_Threshold = __I_Separate_Threshold;
}

/**
 * @brief 设定目标值
 *
 * @param __Target 目标值
 */
inline void Class_PID::Set_Target(float __Target)
{
    Target = __Target;
}

/**
 * @brief 设定当前值
 *
 * @param __Now 当前值
 */
inline void Class_PID::Set_Now(float __Now)
{
    Now = __Now;
}

/**
 * @brief 设定积分值，一般用于积分清零
 *
 * @param __Integral_Error 积分值
 */
inline void Class_PID::Set_Integral_Error(float __Integral_Error)
{
    Integral_Error = __Integral_Error;
}

inline void Class_PID::Set_Integral_Anti_Windup(bool __Enable)
{
    Integral_Anti_Windup = __Enable;
}

#endif

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
