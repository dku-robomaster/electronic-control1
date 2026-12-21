/**
 * @file crt_booster_motor.h
 * @brief 摩擦轮电机封装：在 DJI C620 基类之上补齐电流标定，并实现拖曳/加速度前馈、起动补偿与超速比例刹车
 * @author yssickjgd (1345578933@qq.com)
 * @version 1.0
 * @copyright USTC-RoboWalker (c) 2024
 */

#ifndef CRT_BOOSTER_MOTOR_H
#define CRT_BOOSTER_MOTOR_H

/* 头文件包含 ----------------------------------------------------------------*/

#include "2_Device/Motor/dvc_motor_dji.h"
#include "1_Middleware/2_Algorithm/Filter/alg_filter.h"

/* 宏定义 --------------------------------------------------------------------*/

/* 类型定义 ------------------------------------------------------------------*/

class Class_Gimbal_Pitch_Motor_DJI_GM6020;

/**
 * @brief 摩擦轮电机：在 DJI C620 基类之上增加转速滤波与速度环前馈、起动补偿、超速比例刹车
 */
class Class_Booster_Friction_Motor_DJI_C620 : public Class_Motor_DJI_C620
{
public:
    /**
     * @brief 转速反馈滤波（2 拍滑动平均，1 kHz 采样下约 0.5 ms 群延迟）。
     * @note 原来用 6 拍（约 3 ms 延迟），单发挤压仅持续几毫秒，
     *       6 拍平均把掉速尖峰削掉一半，电流反应滞后（日志里掉 38 rad/s 时
     *       下发电流只到 1.35 A）。缩短到 2 拍既保留量化平滑，
     *       又让速度环能及时看到挤压尖峰、更快补转矩。
     */
    Class_Filter_Fourier<1> Filter_Fourier_Omega;

    /**
     * @brief 摩擦轮电机初始化
     * @note 覆写基类 Init 只为显式固定 C620 的电流标定：
     *
     * 官方 C620 使用说明 V1.0：电流给定范围 -16384 ~ 16384 对应 -20 A ~ 20 A。
     * 基类 Class_Motor_DJI_C620::Current_To_Out = 16384.0f/20.0f 正确；
     * 参数与遥测中的电流单位均为真实物理 A。
     */
    void Init(CAN_HandleTypeDef *hcan, Enum_Motor_DJI_ID __CAN_Rx_ID,
              Enum_Motor_DJI_Control_Method __Motor_DJI_Control_Method = Motor_DJI_Control_Method_OMEGA,
              float __Gearbox_Rate = 3591.0f / 187.0f,
              Enum_Motor_DJI_Power_Limit_Status __Power_Limit_Status = Motor_DJI_Power_Limit_Status_DISABLE,
              float __Current_Max = 20.0f);

    inline float Get_Now_Filter_Omega();

    /**
     * @brief 速度环的电流前馈, A per (rad/s) = 1/Kv
     * @note 前馈给基准电流, Kp 只修正误差。纯 P 速度环的环路增益太大,
     *
     * 闭环会自激。
     */
    float Speed_FF = 0.0f;

    /**
     * @brief 拖曳曲线前馈的库仑项, A（按目标方向取符号）。
     * @note 由 Class_Booster::Init 用 Friction_Speed_FF_Base 写入。
     *
     * I_ff = sign(w) * (Speed_FF_Base + |w| * Speed_FF)
     */
    float Speed_FF_Base = 0.0f;

    /**
     * @brief 加速度前馈增益, A per (rad/s^2)。
     * @note 由 Class_Booster::Init 用 Friction_Accel_FF 写入。
     *
     * 斜坡跟踪靠它：只用稳态前馈时，斜坡跟踪误差 = ramp*K/(Kp+B),
     * 200 rad/s^2 的斜坡误差高达 42 rad/s（目标才 40），根本追不上。
     */
    float Accel_FF = 0.0f;

    /**
     * @brief 上一拍的有效目标转速, rad/s。
     * @note 用来算 dTarget_Omega/dt（加速度前馈用）。
     */
    float Prev_Target_Omega = 0.0f;

    /**
     * @brief 速度环输出限幅（稳态）, A。
     * @note 由 Class_Booster::Init 用 Friction_Speed_Out_Max 写入。
     *
     * 稳态只要 ~0.15 A 就能维持 40 rad/s(Kv=267), 给 0.5 A 已有 3 倍余量。
     */
    float Speed_Out_Max = 0.5f;

    /**
     * @brief 本拍实际下发给电调的电流（A，已含前馈并经过限幅）。
     * @note 遥测 frLcmd/frRcmd 上报的就是这个值，而不是 PID-only 的 Target_Current。
     */
    float Applied_Current = 0.0f;

    inline float Get_Applied_Current();

    /**
     * @brief 超速比例刹车增益, A per (rad/s)。
     * @note 由 Class_Booster::Init 用 Friction_Overspeed_Brake_Gain 写入。
     *
     * 比例刹车替换了早期的 bang-bang 超速继电器（那是极限环的根源）。
     */
    float Overspeed_Brake_Gain = 0.005f;

    /**
     * @brief 超速阈值 = 该系数 x 目标转速, rad/s。
     * @note 系数取 2.0 时，即 40 rad/s 目标 -> 80 rad/s 触发,
     *
     * 但直驱轮 1 A 的自由转速就有 267 rad/s, 起动补偿期间轮子轻松越过
     * 80 rad/s, 于是比例刹车立刻反向，轮子掉回来又重新起动 => 极限环
     */
    float Overspeed_Limit_Factor = 3.0f;

    /**
     * @brief 超速制动的电流上限, A。
     * @note 刹车电流若只被 Current_Max(1.5 A)限幅，就等于"满权限反向",
     *
     * 方向一下就翻过去。限到 0.8 A 让它只是把轮子拉回来，不会翻向。
     */
    float Overspeed_Brake_Max = 0.8f;

    /**
     * @brief 起动（静摩擦）补偿电流, A。0 = 关闭。
     * @note 由 Class_Booster::Init 用 Friction_Breakaway_Current 写入。
     *
     * 取值不能按"越大越好"来定：补偿电流越大, 轮子自由转速越高,
     *
     * 越难停在目标转速上。
     */
    float Breakaway_Current = 0.0f;

    /**
     * @brief 起动补偿最长持续时间, ms。
     */
    uint32_t Breakaway_Timeout_Ms = 300U;

    /**
     * @brief 起动补偿计时器（每轴独立）。
     */
    int32_t Breakaway_Count = 0;

    /**
     * @brief 起动补偿的当前水平, A（带符号）。
     * @note 起动补偿是保底语义（不是叠加），并且有上升/下降斜坡：
     *
     * 轮子一动就按 0.050 A/ms 撤掉，避免多余力矩把轮子甩过头。
     */
    float Breakaway_Level = 0.0f;

    /**
     * @brief 起动补偿的上升斜率, A/ms。
     */
    float Breakaway_Attack_A_Per_Ms = 0.010f;

    /**
     * @brief 起动补偿的下降斜率, A/ms。
     */
    float Breakaway_Release_A_Per_Ms = 0.050f;

    /**
     * @brief 判定"轮子已经转起来"的转速阈值, rad/s。
     * @note 低于目标 40 rad/s 的 7.5%。取大一点会让起动补偿多顶一会儿,
     *
     * 取小一点能在轮子刚动时就撤掉(指令通道有 ~100 ms 陈旧度,
     * 多顶 100 ms 就是 690*(0.45-0.15)*0.1 = 21 rad/s 的超调)。
     */
    float Breakaway_Omega = 3.0f;

    /**
     * @brief 起动补偿的速度退出阈值, rad/s。
     * @note 由 Class_Booster::Init 用 Friction_Breakaway_Exit_Omega 写入。
     *
     * 转速超过它就撤除起动补偿 —— 补偿继续加会把轮子甩过头。
     */
    float Breakaway_Exit_Omega = 4.0f;

    /**
     * @brief 起动补偿的重新武装阈值, rad/s（迟滞）。
     * @note 由 Class_Booster::Init 用 Friction_Breakaway_Rearm_Omega 写入。
     */
    float Breakaway_Rearm_Omega = 1.5f;

    /**
     * @brief 起动补偿的武装状态。
     * @note 越过 Breakaway_Exit_Omega 就解除武装，掉到 Breakaway_Rearm_Omega
     *
     * 以下才重新武装。防止在 [1.5, 4] rad/s 区间反复给/撤 => 颤动。
     */
    bool Breakaway_Armed = true;

    /**
     * @brief ESC"不导通"故障判据参数。
     * @note 由 Class_Booster::Init 用 Friction_ESC_Fault_* 写入。
     *
     * 指令电流够大、反馈电流几乎为 0、转速几乎为 0, 持续超时
     * => 判定电调没有真正驱动电机（硬件级问题）。
     */
    float ESC_Fault_Command_mA = 250.0f;
    float ESC_Fault_Feedback_mA = 50.0f;
    float ESC_Fault_Omega = 1.0f;
    uint32_t ESC_Fault_Timeout_Ms = 300U;

    /**
     * @brief ESC 故障计时器, 1 ms。
     */
    uint32_t ESC_Fault_Count = 0U;

    /**
     * @brief ESC 故障标志。
     * @note 遥测列 fricFault 打出来。1 = 该轮的 ESC 疑似不导通。
     */
    bool ESC_Fault = false;

    void TIM_Calculate_PeriodElapsedCallback();

protected:

    void PID_Calculate();

};

/* 外部变量 ------------------------------------------------------------------*/

/* 函数声明 ------------------------------------------------------------------*/

/**
 * @brief 获取当前滤波后的速度, rad/s
 * @return float 当前滤波后的速度, rad/s
 */
inline float Class_Booster_Friction_Motor_DJI_C620::Get_Now_Filter_Omega()
{
    return (Filter_Fourier_Omega.Get_Out());
}

/**
 * @brief 获取本拍实际下发给电调的电流, A（含前馈与限幅）
 * @return float 下发电流, A
 */
inline float Class_Booster_Friction_Motor_DJI_C620::Get_Applied_Current()
{
    return (Applied_Current);
}

#endif

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
