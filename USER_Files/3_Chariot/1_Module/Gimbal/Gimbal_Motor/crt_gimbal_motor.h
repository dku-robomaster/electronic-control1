/**
 * @file crt_gimbal_motor.h
 * @author yssickjgd (1345578933@qq.com)
 * @brief 云台电机
 * @version 0.1
 * @copyright USTC-RoboWalker (c) 2024
 */

#ifndef CRT_GIMBAL_MOTOR_H
#define CRT_GIMBAL_MOTOR_H

#include "../gimbal_test_config.h"

/* 头文件包含 ---- */

#include "2_Device/AHRS/AHRS_BMI088/dvc_ahrs_bmi088.h"
#include "2_Device/Motor/dvc_motor_dji.h"
#include "1_Middleware/2_Algorithm/Filter/alg_filter.h"
#include "crt_gimbal_observer.h"

/* 宏定义 -------- */

/* 外部变量 ------ */

// yaw 轴的振荡检测结果：频率(Hz) 与角度摆幅(rad)。0 = 未检出振荡。
extern volatile float Gimbal_Yaw_Osc_Frequency;
extern volatile float Gimbal_Yaw_Osc_Amplitude;
// pitch 轴的振荡检测结果：频率(Hz) 与角度摆幅(rad)。0 = 未检出振荡。
extern volatile float Gimbal_Pitch_Osc_Frequency;
extern volatile float Gimbal_Pitch_Osc_Amplitude;

/* 类型定义 ------ */

class Class_Gimbal_Pitch_Motor_DJI_GM6020;

/**
 * @brief Specialized, yaw轴电机
 */
class Class_Gimbal_Yaw_Motor_DJI_GM6020 : public Class_Motor_DJI_GM6020
{
public:

    // 读取真正送进速度环的总速度目标, rad/s。
    inline float Get_Speed_Target();

    // 读取原始速度需求, rad/s。
    inline float Get_Demand_Omega();

    // 读取当前破断保底电平, A（带符号）。0 = 保底未生效。
    inline float Get_Breakaway_Level();

    // 读取编码器速度估计, rad/s。破断判据用的就是这个量。
    inline float Get_Breakaway_Encoder_Omega();

    // 读取速度环真正用的反馈（LSQ + 两级抑制低通）, rad/s。
    inline float Get_Speed_Feedback();

    // 云台头陀螺外部速度环反馈（电机域, rad/s）、启用与混合比例目标（0=纯编码器,1=纯陀螺）。
    inline void Set_External_Speed_Feedback(float omega, uint8_t enable, float blend_target);

    // 本拍实际送入速度环的反馈（编码器/陀螺混合后）, rad/s。
    inline float Get_Speed_Feedback_Used();

    // 读取云台故障位掩码，每轴独立。
    inline uint8_t Get_Gimbal_Fault();

    // 读取破断状态机的状态位掩码，每轴独立。
    inline uint8_t Get_Breakaway_State();

    // 读取本拍实际施加的电流前馈, A（带符号），每轴独立。
    inline float Get_Speed_Feedforward();

    // 初始化惯量前馈 + ESO（Init 时调用一次）
    void Init_Assist();

    // 云台层每拍设置：1 = 允许 ESO/惯量前馈工作；0 = 强制关并清状态。
    inline void Set_ESO_Active(uint8_t active);

    // 云台层每拍设置：惯量前馈参考角速度（世界系指令，不含陀螺补偿）, rad/s
    inline void Set_Inertia_Ref_Omega(float omega);

    // 本拍惯量前馈电流, A（电机原始坐标域，带符号）
    inline float Get_Inertia_FF_Current();

    // 本拍 ESO 扰动补偿电流, A（电机原始坐标域）
    inline float Get_ESO_Comp_Current();

    // ESO 估计扰动换算成等效电流, A（d / kt）
    inline float Get_ESO_Disturb_Current();

    // 云台层当前是否允许 ESO 工作（1 = 闭环且非台架）
    inline uint8_t Get_ESO_Active();

    // 参数是否启用 ESO（带宽 > 0 且增益 > 0 且开关打开）
    inline bool Is_ESO_Enabled();

    // 惯量前馈是否在更新（gain > 0 且 ESO 激活后下一拍起为 1）
    inline uint8_t Get_Inertia_Valid();

    void TIM_100ms_Alive_PeriodElapsedCallback();

    void TIM_Calculate_PeriodElapsedCallback();


protected:
    // 初始化相关常量

    // 常量

    // 内部变量
    // 最优方案：ESO 观测器 + 惯量前馈状态
    Class_Gimbal_ESO ESO;
    uint8_t ESO_Active = 0U;
    float ESO_Last_Applied_Current = 0.0f;   // 上一拍实际下发的总电流（PID 坐标域）, A
    float ESO_Last_Gravity_FF = 0.0f;        // 上一拍重力前馈电流（电机坐标域）, A
    float Inertia_Ref_Omega = 0.0f;          // 惯量前馈参考速度（世界系指令）, rad/s
    float Inertia_Ref_Omega_Prev = 0.0f;     // 上一拍参考速度, rad/s
    float Inertia_Alpha_Filtered = 0.0f;     // 低通后的参考角加速度, rad/s^2
    uint8_t Inertia_Valid = 0U;
    float Inertia_FF_Current = 0.0f;         // 本拍惯量前馈电流, A
    float Breakaway_Level = 0.0f;
    float Breakaway_Enc_Angle_Ref = 0.0f;
    float Breakaway_Enc_Omega = 0.0f;
    int32_t Breakaway_Enc_Window_Count = 0;
    uint8_t Breakaway_Enc_Valid = 0U;
    uint16_t Breakaway_Inhibit_Ticks = 0U;
    // 破断状态机的状态位掩码。
    uint8_t Breakaway_State = 0U;
    // 一次性破断（前馈）的状态机。
    uint8_t Breakaway_Armed = 0U;
    uint16_t Breakaway_Arm_Ticks = 0U;
    uint8_t Breakaway_Inhibited = 0U;
    // 破断的撤除确认计数（连续满足撤除门限的拍数）
    uint16_t Breakaway_Release_Ticks = 0U;
    uint16_t Breakaway_Rearm_Ticks = 0U;
    // 慢速度估计的一阶低通输出：只给诊断缓冲做对照，不进控制环。
    float Speed_Fb_Filtered = 0.0f;
    // 3 拍原始差分速度：只给诊断缓冲做对照，不进控制环。
    float Speed_Fb_Fast = 0.0f;
    float Speed_Fb_Fast_Angle_Ref = 0.0f;
    int32_t Speed_Fb_Fast_Window_Count = 0;
    uint8_t Speed_Fb_Fast_Valid = 0U;
    // 最小二乘滑窗速度估计：振荡检测与诊断用原始量。
    float Speed_Lsq_Ring[GIMBAL_TEST_SPEED_LSQ_MAX_TICKS] = {0.0f};
    uint8_t Speed_Lsq_Head = 0U;
    uint8_t Speed_Lsq_Count = 0U;
    uint8_t Speed_Lsq_Valid = 0U;
    float Speed_Lsq = 0.0f;
    // yaw 速度环实际反馈 = Speed_Lsq 再经两级串联一阶低通（时间常数见
    // yaw_speed_fb_lpf_tau / yaw_speed_fb_lpf2_tau）。电机转子与云台头/线缆在
    // 40~90 Hz 存在多个弹性耦合模态时，直接用 LSQ 反馈会把模态自激；
    // 两级低通把 32~110 Hz 的环路增益压下来，同时保留几 Hz 以内的锁角带宽。
    float Speed_Fb_Control = 0.0f;
    float Speed_Fb_Control2 = 0.0f;
    // v15：yaw 速度反馈陷波器（RBJ 二阶，1 kHz），参数见 yaw_speed_notch_hz/q。
    // v14 实车在 41~46 Hz / 61.5 Hz 出现持续极限环（电流 ±2 A）；结构模态频率随
    // 机械装配/松紧变化，换机械后只需改中心频率即可重新对准，不改代码。
    // Speed_Fb_Control2 仍是未陷波量（trace/对照用），控制环用 Speed_Feedback_Control。
    float Speed_Notch_B0 = 1.0f;
    float Speed_Notch_B1 = 0.0f;
    float Speed_Notch_B2 = 0.0f;
    float Speed_Notch_A1 = 0.0f;
    float Speed_Notch_A2 = 0.0f;
    float Speed_Notch_X1 = 0.0f;
    float Speed_Notch_X2 = 0.0f;
    float Speed_Notch_Y1 = 0.0f;
    float Speed_Notch_Y2 = 0.0f;
    uint8_t Speed_Notch_Enable = 0U;
    // v16：yaw 第二级速度反馈陷波器（串联在第一级之后，参数 yaw_speed_notch2_hz/q）。
    float Speed_Notch2_B0 = 1.0f;
    float Speed_Notch2_B1 = 0.0f;
    float Speed_Notch2_B2 = 0.0f;
    float Speed_Notch2_A1 = 0.0f;
    float Speed_Notch2_A2 = 0.0f;
    float Speed_Notch2_X1 = 0.0f;
    float Speed_Notch2_X2 = 0.0f;
    float Speed_Notch2_Y1 = 0.0f;
    float Speed_Notch2_Y2 = 0.0f;
    uint8_t Speed_Notch2_Enable = 0U;
    // v20：yaw 第三级速度反馈陷波器（串联在前两级之后，参数 yaw_speed_notch3_hz/q）。
    // 覆盖 27~34 Hz、45~48 Hz、65 Hz 三簇实测结构模态；反馈链用 Speed_Feedback_Control。
    float Speed_Notch3_B0 = 1.0f;
    float Speed_Notch3_B1 = 0.0f;
    float Speed_Notch3_B2 = 0.0f;
    float Speed_Notch3_A1 = 0.0f;
    float Speed_Notch3_A2 = 0.0f;
    float Speed_Notch3_X1 = 0.0f;
    float Speed_Notch3_X2 = 0.0f;
    float Speed_Notch3_Y1 = 0.0f;
    float Speed_Notch3_Y2 = 0.0f;
    uint8_t Speed_Notch3_Enable = 0U;
    float Speed_Feedback_Control = 0.0f;
    // ── 云台头陀螺外部速度反馈（云台层每拍设置）──
    float External_Speed_Feedback = 0.0f;    // 陀螺相对角速度（电机域）, rad/s
    uint8_t External_Speed_Enable = 0U;      // 1 = 允许接入
    float External_Speed_Blend_Target = 0.0f;// 目标混合比例 0~1
    float External_Speed_Blend = 0.0f;       // 斜坡后的当前混合比例
    float Speed_Feedback_Used = 0.0f;        // 本拍实际送进速度环的反馈, rad/s
    // yaw 位置环输出（纠偏速度）两级串联一阶低通状态。
    // 27 Hz 结构模态在位置→电流路径上环路增益 ≈ 1.0，低通把该频段指令衰减并移相。
    float Pos_Out_Filter1 = 0.0f;
    float Pos_Out_Filter2 = 0.0f;
    uint8_t Pos_Out_Filter_Valid = 0U;
    // v17：位置环纠偏输出陷波器（RBJ 二阶，1 kHz，串联在两级低通之后），
    // 参数见 yaw_angle_out_notch_hz/q；f0<=0 或 Q<=0 时直通。
    float Angle_Out_Notch_B0 = 1.0f;
    float Angle_Out_Notch_B1 = 0.0f;
    float Angle_Out_Notch_B2 = 0.0f;
    float Angle_Out_Notch_A1 = 0.0f;
    float Angle_Out_Notch_A2 = 0.0f;
    float Angle_Out_Notch_X1 = 0.0f;
    float Angle_Out_Notch_X2 = 0.0f;
    float Angle_Out_Notch_Y1 = 0.0f;
    float Angle_Out_Notch_Y2 = 0.0f;
    uint8_t Angle_Out_Notch_Enable = 0U;
    // 位置环低速阻尼增量（rad/s）的低通输出（v14 yaw 锁死用）。
    float Angle_Damp_Filtered = 0.0f;
    // 交付失配判据的计数器与故障位掩码。
    uint16_t Delivery_Mismatch_Ticks = 0U;
    // 交付失效的快速判据状态与计数器（每轴独立）。
    uint8_t Delivery_Failed = 0U;
    uint16_t Delivery_Fast_Ticks = 0U;
    uint8_t Gimbal_Fault = 0U;
        // 送进速度环的总速度目标, rad/s
    float Speed_Target = 0.0f;
    // 原始速度需求, rad/s （不受超速保护清零影响）。
    float Demand_Omega = 0.0f;
    // 本拍实际施加的电流前馈, A（带符号）。
    float Speed_Feedforward_Current = 0.0f;

    // 读变量

    // 写变量

    // 读写变量

    // 内部函数

    void PID_Calculate();

};

/**
 * @brief Specialized, pitch轴电机
 */
class Class_Gimbal_Pitch_Motor_DJI_GM6020 : public Class_Motor_DJI_GM6020
{
public:
    // 读取真正送进速度环的总速度目标, rad/s （与 Yaw 相同）。
    inline float Get_Speed_Target();

    // 读取原始速度需求, rad/s （与 Yaw 相同）。
    inline float Get_Demand_Omega();

    // 读取当前破断保底电平, A（带符号） （与 Yaw 相同）。
    inline float Get_Breakaway_Level();

    // 读取编码器速度估计, rad/s （与 Yaw 相同）。
    inline float Get_Breakaway_Encoder_Omega();

    // 读取速度环真正用的反馈（最小二乘滑窗估计）, rad/s （与 Yaw 相同）。
    inline float Get_Speed_Feedback();

    // 云台头陀螺外部速度环反馈（电机域, rad/s）、启用与混合比例目标（0=纯编码器,1=纯陀螺）。
    inline void Set_External_Speed_Feedback(float omega, uint8_t enable, float blend_target);

    // 本拍实际送入速度环的反馈（编码器/陀螺混合后）, rad/s。
    inline float Get_Speed_Feedback_Used();

    // 读取带限后的角度测量, rad（位置环与云台层共用这一路）。
    inline float Get_Now_Angle_Filtered();

    // 读取真堵转标志, 0/1（与电机层的堵转判据同源）。
    inline uint8_t Get_Stuck_Flag();

    // 读取云台故障位掩码，每轴独立 （与 Yaw 相同）。
    inline uint8_t Get_Gimbal_Fault();

    // 读取破断状态机的状态位掩码 （与 Yaw 相同）。
    inline uint8_t Get_Breakaway_State();

    // 读取本拍实际施加的电流前馈, A （与 Yaw 相同）。
    inline float Get_Speed_Feedforward();

    // 读取本拍实际下发的速度前馈, rad/s。
    inline float Get_Feedforward_Omega_Last();

    // 设置总速度目标的限幅（电机域, rad/s）。
    inline void Set_Speed_Limit(float min_omega, float max_omega, uint8_t enable);

    // 初始化惯量前馈 + ESO（Init 时调用一次）
    void Init_Assist();

    // 云台层每拍设置：1 = 允许 ESO/惯量前馈工作；0 = 强制关并清状态。
    inline void Set_ESO_Active(uint8_t active);

    // 云台层每拍设置：惯量前馈参考角速度（摇杆/回正指令，不含限位回拉）, rad/s
    inline void Set_Inertia_Ref_Omega(float omega);

    // 本拍惯量前馈电流, A（电机原始坐标域，带符号）
    inline float Get_Inertia_FF_Current();

    // 本拍 ESO 扰动补偿电流, A（电机原始坐标域）
    inline float Get_ESO_Comp_Current();

    // ESO 估计扰动换算成等效电流, A（d / kt）
    inline float Get_ESO_Disturb_Current();

    // 云台层当前是否允许 ESO 工作（1 = 闭环且非台架）
    inline uint8_t Get_ESO_Active();

    // 参数是否启用 ESO（带宽 > 0 且增益 > 0 且开关打开）
    inline bool Is_ESO_Enabled();

    // 惯量前馈是否在更新（gain > 0 且 ESO 激活后下一拍起为 1）
    inline uint8_t Get_Inertia_Valid();

    void TIM_100ms_Alive_PeriodElapsedCallback();

    void TIM_Calculate_PeriodElapsedCallback();

protected:
    // 初始化相关常量

    // 常量

    // 内部变量
    // 最优方案：ESO 观测器 + 惯量前馈状态
    Class_Gimbal_ESO ESO;
    uint8_t ESO_Active = 0U;
    float ESO_Last_Applied_Current = 0.0f;   // 上一拍实际下发的总电流（PID 坐标域）, A
    float ESO_Last_Gravity_FF = 0.0f;        // 上一拍重力前馈电流（电机坐标域）, A
    float Inertia_Ref_Omega = 0.0f;          // 惯量前馈参考速度（摇杆/回正指令）, rad/s
    float Inertia_Ref_Omega_Prev = 0.0f;     // 上一拍参考速度, rad/s
    float Inertia_Alpha_Filtered = 0.0f;     // 低通后的参考角加速度, rad/s^2
    uint8_t Inertia_Valid = 0U;
    float Inertia_FF_Current = 0.0f;         // 本拍惯量前馈电流, A
    float Breakaway_Level = 0.0f;
    float Breakaway_Enc_Angle_Ref = 0.0f;
    float Breakaway_Enc_Omega = 0.0f;
    int32_t Breakaway_Enc_Window_Count = 0;
    uint8_t Breakaway_Enc_Valid = 0U;
    uint16_t Breakaway_Inhibit_Ticks = 0U;
    // 破断状态机的状态位掩码。
    uint8_t Breakaway_State = 0U;
    // 一次性破断（前馈）的状态机。
    uint8_t Breakaway_Armed = 0U;
    uint16_t Breakaway_Arm_Ticks = 0U;
    uint8_t Breakaway_Inhibited = 0U;
    // 破断的撤除确认计数（连续满足撤除门限的拍数）
    uint16_t Breakaway_Release_Ticks = 0U;
    uint16_t Breakaway_Rearm_Ticks = 0U;
    // 慢速度估计的一阶低通输出（破断/堵转判据用，不进控制环）。
    float Speed_Fb_Filtered = 0.0f;
    // 快速速度估计：短窗口差分，不做加速度限幅。速度环反馈用这一路。
    float Speed_Fb_Fast = 0.0f;
    float Speed_Fb_Fast_Angle_Ref = 0.0f;
    int32_t Speed_Fb_Fast_Window_Count = 0;
    uint8_t Speed_Fb_Fast_Valid = 0U;
    // 快速速度估计的一阶低通输出（只做诊断对照，不进控制环）。
    float Speed_Fb_Fast_Filtered = 0.0f;
    // 最小二乘滑窗速度估计：速度环反馈与位置环阻尼都用这一路（与 yaw 同款）。
    float Speed_Lsq_Ring[GIMBAL_TEST_SPEED_LSQ_MAX_TICKS] = {0.0f};
    uint8_t Speed_Lsq_Head = 0U;
    uint8_t Speed_Lsq_Count = 0U;
    uint8_t Speed_Lsq_Valid = 0U;
    float Speed_Lsq = 0.0f;
    // v12b：速度反馈陷波器（RBJ 二阶，1 kHz），只压 pitch 20.5 Hz 结构模态。
    // Speed_Lsq 仍是未陷波的原始估计（ESO/振荡检测/遥测用），控制环用 Speed_Feedback_Notched。
    float Speed_Notch_B0 = 1.0f;
    float Speed_Notch_B1 = 0.0f;
    float Speed_Notch_B2 = 0.0f;
    float Speed_Notch_A1 = 0.0f;
    float Speed_Notch_A2 = 0.0f;
    float Speed_Notch_X1 = 0.0f;
    float Speed_Notch_X2 = 0.0f;
    float Speed_Notch_Y1 = 0.0f;
    float Speed_Notch_Y2 = 0.0f;
    uint8_t Speed_Notch_Enable = 0U;
    float Speed_Feedback_Notched = 0.0f;
    // ── 云台头陀螺外部速度反馈（云台层每拍设置）──
    float External_Speed_Feedback = 0.0f;    // 陀螺相对角速度（电机域）, rad/s
    uint8_t External_Speed_Enable = 0U;      // 1 = 允许接入
    float External_Speed_Blend_Target = 0.0f;// 目标混合比例 0~1
    float External_Speed_Blend = 0.0f;       // 斜坡后的当前混合比例
    float Speed_Feedback_Used = 0.0f;        // 本拍实际送进速度环的反馈, rad/s
    // v15：pitch 第二级速度反馈陷波器（串联在第一级之后）。
    // v14 实车机械轴被震松后，转子侧弹性模态频率从 20.5 Hz 附近下移到 ~9.4 Hz
    // （由 6.5 Hz 遥测的角度/LSQ 速度幅值比与相位关系反推，混叠候选里只有 ~9.4 Hz
    // 的转子振幅在物理上可能）；第一级 20.5 Hz 陷波对 9.4 Hz 只有 -0.6 dB，压不住。
    // 两个中心频率都是参数，机械修好/更换后按 pitchOscHz 实测改这两个数即可。
    float Speed_Notch2_B0 = 1.0f;
    float Speed_Notch2_B1 = 0.0f;
    float Speed_Notch2_B2 = 0.0f;
    float Speed_Notch2_A1 = 0.0f;
    float Speed_Notch2_A2 = 0.0f;
    float Speed_Notch2_X1 = 0.0f;
    float Speed_Notch2_X2 = 0.0f;
    float Speed_Notch2_Y1 = 0.0f;
    float Speed_Notch2_Y2 = 0.0f;
    uint8_t Speed_Notch2_Enable = 0U;
    // v20：pitch 第三级速度反馈陷波器（参数 pitch_speed_notch3_hz/q）。
    float Speed_Notch3_B0 = 1.0f;
    float Speed_Notch3_B1 = 0.0f;
    float Speed_Notch3_B2 = 0.0f;
    float Speed_Notch3_A1 = 0.0f;
    float Speed_Notch3_A2 = 0.0f;
    float Speed_Notch3_X1 = 0.0f;
    float Speed_Notch3_X2 = 0.0f;
    float Speed_Notch3_Y1 = 0.0f;
    float Speed_Notch3_Y2 = 0.0f;
    uint8_t Speed_Notch3_Enable = 0U;
    // v20：pitch 位置环纠偏输出陷波器（f0<=0 或 Q<=0 时直通）。
    // 角度测量二阶低通之后位置通道仍有较高增益；该陷波只衰减 11.5 Hz 模态频段。
    float Angle_Out_Notch_B0 = 1.0f;
    float Angle_Out_Notch_B1 = 0.0f;
    float Angle_Out_Notch_B2 = 0.0f;
    float Angle_Out_Notch_A1 = 0.0f;
    float Angle_Out_Notch_A2 = 0.0f;
    float Angle_Out_Notch_X1 = 0.0f;
    float Angle_Out_Notch_X2 = 0.0f;
    float Angle_Out_Notch_Y1 = 0.0f;
    float Angle_Out_Notch_Y2 = 0.0f;
    uint8_t Angle_Out_Notch_Enable = 0U;
    uint8_t Angle_Out_Notch_Valid = 0U;
    // 角度测量带限：两阶一阶低通。高频噪声不许直接进位置环和速度估计。
    float Angle_Fb_Filtered = 0.0f;
    float Angle_Fb_Filtered_2nd = 0.0f;
    uint8_t Angle_Fb_Filtered_Valid = 0U;
    // 交付失配判据的计数器与故障位掩码。
    uint16_t Delivery_Mismatch_Ticks = 0U;
    // 交付失效的快速判据状态与计数器（每轴独立）。
    uint8_t Delivery_Failed = 0U;
    uint16_t Delivery_Fast_Ticks = 0U;
    uint8_t Gimbal_Fault = 0U;
    // 真堵转标志：有需求、转子没动、电流硬顶，持续够久才置位。
    uint8_t Stuck_Flag = 0U;
    // 送进速度环的总速度目标, rad/s （: 电流前馈必须用这个值）
    float Speed_Target = 0.0f;
    // 原始速度需求, rad/s （不受超速保护清零影响）。
    float Demand_Omega = 0.0f;
    // 本拍实际施加的电流前馈, A（带符号） （与 Yaw 相同）。
    float Speed_Feedforward_Current = 0.0f;
    // 本拍实际下发的速度前馈, rad/s（带符号）。
    volatile float Feedforward_Omega_Last = 0.0f;
    // 墙的总速度限幅（电机域, rad/s）。
    float Speed_Limit_Min = 0.0f;  // 电机域下限（负 = 抬头方向）
    float Speed_Limit_Max = 0.0f;  // 电机域上限（正 = 低头方向）
    uint8_t Speed_Limit_Enable = 0U;  // 0 = 不限幅
    // 阻尼增量（rad/s）的低通输出。
    float Angle_Damp_Filtered = 0.0f;

    // 读变量

    // 写变量

    // 读写变量

    // 内部函数

    void PID_Calculate();

};

/* 外部变量 ------ */

/* 函数声明 ------ */

/**
 * @brief 获取真正送进速度环的总速度目标, rad/s
 * @return float 总速度目标, rad/s
 */
inline float Class_Gimbal_Yaw_Motor_DJI_GM6020::Get_Speed_Target()
{
    return (Speed_Target);
}

/**
 * @brief 获取真正送进速度环的总速度目标, rad/s （与 Yaw 相同）
 * @return float 总速度目标, rad/s
 */
inline float Class_Gimbal_Pitch_Motor_DJI_GM6020::Get_Speed_Target()
{
    return (Speed_Target);
}

/**
 * @brief 获取原始速度需求, rad/s （与 Yaw 相同）
 * @return float 原始速度需求, rad/s
 */
inline float Class_Gimbal_Yaw_Motor_DJI_GM6020::Get_Demand_Omega()
{
    return (Demand_Omega);
}

/**
 * @brief 获取原始速度需求, rad/s
 * @return float 原始速度需求, rad/s
 */
inline float Class_Gimbal_Pitch_Motor_DJI_GM6020::Get_Demand_Omega()
{
    return (Demand_Omega);
}

/**
 * @brief 获取当前破断保底电平, A （与 Yaw 相同）
 * @return float 保底电平, A （带符号; 0 = 保底未生效）
 */
inline float Class_Gimbal_Yaw_Motor_DJI_GM6020::Get_Breakaway_Level()
{
    return (Breakaway_Level);
}

/**
 * @brief 获取当前破断保底电平, A
 * @return float 保底电平, A （带符号; 0 = 保底未生效）
 */
inline float Class_Gimbal_Pitch_Motor_DJI_GM6020::Get_Breakaway_Level()
{
    return (Breakaway_Level);
}

/**
 * @brief 获取带限后的角度测量, rad
 * @note 编码器读数里混着高频成分，位置环、速度估计、云台层必须看同一份信号，
 *       否则墙的回拉（增益 8）会把噪声放大成假的速度需求。
 * @return float 带限角度, rad
 */
inline float Class_Gimbal_Pitch_Motor_DJI_GM6020::Get_Now_Angle_Filtered()
{
    return ((Angle_Fb_Filtered_Valid != 0U) ? Angle_Fb_Filtered_2nd
                                          : Rx_Data.Now_Angle);
}

/**
 * @brief 获取编码器速度估计, rad/s （与 Yaw 相同）
 * @return float 编码器窗口差分速度, rad/s
 */
inline float Class_Gimbal_Yaw_Motor_DJI_GM6020::Get_Breakaway_Encoder_Omega()
{
    return (Breakaway_Enc_Omega);
}

/**
 * @brief 获取编码器速度估计, rad/s
 * @return float 编码器窗口差分速度, rad/s
 */
inline float Class_Gimbal_Pitch_Motor_DJI_GM6020::Get_Breakaway_Encoder_Omega()
{
    return (Breakaway_Enc_Omega);
}

/**
 * @brief 获取速度环真正用的反馈, rad/s
 * @return float 最小二乘滑窗估计再经控制低通后的角速度, rad/s
 */
inline float Class_Gimbal_Yaw_Motor_DJI_GM6020::Get_Speed_Feedback()
{
    return (Speed_Feedback_Control);
}

/**
 * @brief 获取云台故障位掩码 （与 Yaw 相同）
 * @return uint8_t bit0 = 破断超时, bit1 = 交付失配
 */
inline uint8_t Class_Gimbal_Yaw_Motor_DJI_GM6020::Get_Gimbal_Fault()
{
    return (Gimbal_Fault);
}

/**
 * @brief 获取速度环真正用的反馈, rad/s
 * @return float 最小二乘滑窗估计再经两级陷波后的角速度, rad/s
 */
inline float Class_Gimbal_Pitch_Motor_DJI_GM6020::Get_Speed_Feedback()
{
    return (Speed_Feedback_Notched);
}

/**
 * @brief 获取真堵转标志
 * @return uint8_t 1 = 真堵转（有需求、转子没动、电流硬顶且持续够久）
 */
inline uint8_t Class_Gimbal_Pitch_Motor_DJI_GM6020::Get_Stuck_Flag()
{
    return (Stuck_Flag);
}

/**
 * @brief 获取云台故障位掩码
 * @return uint8_t bit0 = 破断超时, bit1 = 交付失配
 */
inline uint8_t Class_Gimbal_Pitch_Motor_DJI_GM6020::Get_Gimbal_Fault()
{
    return (Gimbal_Fault);
}

/**
 * @brief 获取破断状态机的状态位掩码 （与 Yaw 相同）
 * @return uint8_t bit0 = 已武装, bit1 = 超时锁存, bit2 = 交付失效
 */
inline uint8_t Class_Gimbal_Yaw_Motor_DJI_GM6020::Get_Breakaway_State()
{
    return (Breakaway_State);
}

/**
 * @brief 获取破断状态机的状态位掩码
 * @return uint8_t bit0 = 已武装, bit1 = 超时锁存, bit2 = 交付失效
 */
inline uint8_t Class_Gimbal_Pitch_Motor_DJI_GM6020::Get_Breakaway_State()
{
    return (Breakaway_State);
}

/**
 * @brief 获取本拍实际施加的电流前馈 （与 Yaw 相同）
 * @return float 电流前馈, A （带符号）
 */
inline float Class_Gimbal_Yaw_Motor_DJI_GM6020::Get_Speed_Feedforward()
{
    return (Speed_Feedforward_Current);
}

inline float Class_Gimbal_Yaw_Motor_DJI_GM6020::Get_Inertia_FF_Current()
{
    return (Inertia_FF_Current);
}

inline float Class_Gimbal_Yaw_Motor_DJI_GM6020::Get_ESO_Comp_Current()
{
    return (ESO.Get_Comp_Current_A());
}

inline float Class_Gimbal_Yaw_Motor_DJI_GM6020::Get_ESO_Disturb_Current()
{
    return (ESO.Get_Disturb_Current_A());
}

inline uint8_t Class_Gimbal_Yaw_Motor_DJI_GM6020::Get_ESO_Active()
{
    return (ESO_Active);
}

inline bool Class_Gimbal_Yaw_Motor_DJI_GM6020::Is_ESO_Enabled()
{
    return (ESO.Is_Active());
}

inline uint8_t Class_Gimbal_Yaw_Motor_DJI_GM6020::Get_Inertia_Valid()
{
    return (Inertia_Valid);
}

/**
 * @brief 获取本拍实际施加的电流前馈
 * @return float 电流前馈, A （带符号）
 */
inline float Class_Gimbal_Pitch_Motor_DJI_GM6020::Get_Speed_Feedforward()
{
    return (Speed_Feedforward_Current);
}

inline float Class_Gimbal_Pitch_Motor_DJI_GM6020::Get_Inertia_FF_Current()
{
    return (Inertia_FF_Current);
}

inline float Class_Gimbal_Pitch_Motor_DJI_GM6020::Get_ESO_Comp_Current()
{
    return (ESO.Get_Comp_Current_A());
}

inline float Class_Gimbal_Pitch_Motor_DJI_GM6020::Get_ESO_Disturb_Current()
{
    return (ESO.Get_Disturb_Current_A());
}

inline uint8_t Class_Gimbal_Pitch_Motor_DJI_GM6020::Get_ESO_Active()
{
    return (ESO_Active);
}

inline bool Class_Gimbal_Pitch_Motor_DJI_GM6020::Is_ESO_Enabled()
{
    return (ESO.Is_Active());
}

inline uint8_t Class_Gimbal_Pitch_Motor_DJI_GM6020::Get_Inertia_Valid()
{
    return (Inertia_Valid);
}

/**
 * @brief 获取本拍实际下发的速度前馈
 *
 * Feedforward_Omega 每个控制周期末尾会被清零，直接读永远是 0。
 * 这份副本给遥测（第 60 列 pitchFF）用，限位前馈到底有没有出力才能观测。
 */
inline float Class_Gimbal_Pitch_Motor_DJI_GM6020::Get_Feedforward_Omega_Last()
{
    return (Feedforward_Omega_Last);
}

/**
 * @brief 设置总速度目标的限幅（电机域, rad/s）
 * @param min_omega 电机域下限（负 = 抬头方向）
 * @param max_omega 电机域上限（正 = 低头方向）
 * @param enable 0 = 不限幅
 */
inline void Class_Gimbal_Pitch_Motor_DJI_GM6020::Set_Speed_Limit(float min_omega,
                                                                 float max_omega,
                                                                 uint8_t enable)
{
    Speed_Limit_Min    = min_omega;
    Speed_Limit_Max    = max_omega;
    Speed_Limit_Enable = (enable != 0U) ? 1U : 0U;
}

/// 云台层每拍设置惯量前馈参考角速度（世界系指令，不含陀螺补偿, rad/s）。
inline void Class_Gimbal_Yaw_Motor_DJI_GM6020::Set_Inertia_Ref_Omega(float omega)
{
    Inertia_Ref_Omega = omega;
}

/// 云台层每拍设置 ESO/惯量前馈是否允许工作（0 = 关闭并清状态）。
inline void Class_Gimbal_Yaw_Motor_DJI_GM6020::Set_ESO_Active(uint8_t active)
{
    ESO_Active = (active != 0U) ? 1U : 0U;
    if (ESO_Active == 0U)
    {
        ESO.Reset();
        Inertia_Valid = 0U;
        Inertia_Alpha_Filtered = 0.0f;
        Inertia_FF_Current = 0.0f;
    }
}

/// 云台层每拍设置 ESO/惯量前馈是否允许工作（0 = 关闭并清状态）。
inline void Class_Gimbal_Pitch_Motor_DJI_GM6020::Set_ESO_Active(uint8_t active)
{
    ESO_Active = (active != 0U) ? 1U : 0U;
    if (ESO_Active == 0U)
    {
        ESO.Reset();
        Inertia_Valid = 0U;
        Inertia_Alpha_Filtered = 0.0f;
        Inertia_FF_Current = 0.0f;
    }
}

/// 云台层每拍设置 pitch 惯量前馈参考角速度（不含墙回拉）, rad/s。
inline void Class_Gimbal_Pitch_Motor_DJI_GM6020::Set_Inertia_Ref_Omega(float omega)
{
    Inertia_Ref_Omega = omega;
}

// ── 云台头陀螺外部速度反馈接口 ──
/// 云台层每拍设置外部（陀螺）速度反馈：电机域相对角速度, rad/s；enable=1 才允许接入。
inline void Class_Gimbal_Yaw_Motor_DJI_GM6020::Set_External_Speed_Feedback(float omega, uint8_t enable, float blend_target)
{
    External_Speed_Feedback = omega;
    External_Speed_Enable = (enable != 0U) ? 1U : 0U;
    External_Speed_Blend_Target = blend_target;
}

inline float Class_Gimbal_Yaw_Motor_DJI_GM6020::Get_Speed_Feedback_Used()
{
    return (Speed_Feedback_Used);
}

inline void Class_Gimbal_Pitch_Motor_DJI_GM6020::Set_External_Speed_Feedback(float omega, uint8_t enable, float blend_target)
{
    External_Speed_Feedback = omega;
    External_Speed_Enable = (enable != 0U) ? 1U : 0U;
    External_Speed_Blend_Target = blend_target;
}

inline float Class_Gimbal_Pitch_Motor_DJI_GM6020::Get_Speed_Feedback_Used()
{
    return (Speed_Feedback_Used);
}

#endif

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
