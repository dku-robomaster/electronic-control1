/**
 * @file crt_booster.h
 * @brief 发射机构总控：摩擦轮与拨弹盘的工作模式、单发/连发速度规划、卡弹保护与热量限频参数
 * @author yssickjgd (1345578933@qq.com)
 * @version 1.0
 * @copyright USTC-RoboWalker (c) 2023
 */

#ifndef CRT_BOOSTER_H
#define CRT_BOOSTER_H

// 参数值来自 USER_Files/params.yaml 的 booster 段，由 gen_params.py 生成
#include "params_generated.h"

/* 头文件包含 ----------------------------------------------------------------*/

#include "3_Chariot/1_Module/Booster/Booster_Motor/crt_booster_motor.h"
#include "2_Device/Motor/dvc_motor_dji.h"
#include "1_Middleware/2_Algorithm/FSM/alg_fsm.h"

/* 宏定义 --------------------------------------------------------------------*/

/* 类型定义 ------------------------------------------------------------------*/

/**
 * @brief 发射机构工作模式
 *
 * DISABLE 失能：三台电机停机，摩擦轮主动制动
 * CEASEFIRE 停火：摩擦轮恒速待命，拨弹盘不发射
 */
enum Enum_Booster_Control_Type
{
    Booster_Control_Type_DISABLE = 0,  // 失能
    Booster_Control_Type_CEASEFIRE = 1,  // 停火
    Booster_Control_Type_SPOT = 2,  // 单发
    Booster_Control_Type_CONTINUOUS = 3,  // 连发（拨盘持续旋转）
};

/**
 * @brief 防卡弹状态机状态
 */
enum Enum_FSM_Anti_Jamming_Status
{
    FSM_Anti_Jamming_Status_NORMAL = 0,  // 正常
    FSM_Anti_Jamming_Status_JAMMING_SUSPECT,  // 卡弹嫌疑
    FSM_Anti_Jamming_Status_JAMMING_CONFIRM,  // 卡弹确认
    FSM_Anti_Jamming_Status_PROCESSING,  // 卡弹处理（回拨中）
};

/**
 * @brief 热量检测状态
 */
enum Enum_FSM_Heat_Detect_Status
{
    FSM_Heat_Detect_Status_NORMAL = 0,  // 正常
    FSM_Heat_Detect_Status_SHOOT_SUSPECT,  // 发射嫌疑
    FSM_Heat_Detect_Status_SHOOT_FINISHED,  // 发射结束
    FSM_Heat_Detect_Status_FRICTION_STOP,  // 摩擦轮停转
};

class Class_Booster;

/**
 * @brief 卡弹保护有限自动机
 */
class Class_FSM_Anti_Jamming : public Class_FSM
{
public:
    Class_Booster *Booster;

    void TIM_1ms_Calculate_PeriodElapsedCallback();

    // 读取累计确认的卡弹次数。
    inline uint32_t Get_Jamming_Count()
    {
        return (Jamming_Count);
    }

protected:

    // 卡弹判据的电流阈值, A。
    float Driver_Torque_Threshold = (Params::booster_jam_driver_torque_threshold);
    // 判定卡弹时允许的最大转速, rad/s （输出轴）。
    float Driver_Speed_Threshold = (Params::booster_jam_driver_speed_threshold);
    // 位置连续无进展的判定阈值, rad。
    float Driver_Position_Stall_Threshold = (Params::booster_jam_driver_position_stall_threshold);
    // 位置连续无进展的判定时长, ms。
    int32_t Jamming_Stall_Time_Threshold = ((int32_t)Params::booster_jam_jamming_stall_time_threshold);
    // 卡弹判据里的速度目标下限, rad/s。
    float Jamming_Target_Omega_Min = (Params::booster_jam_jamming_target_omega_min);
    // 嫌疑期内允许的位置变化量, rad。
    float Driver_Position_Progress_Threshold = (Params::booster_jam_driver_position_progress_threshold);
    // 卡弹判定持续时间阈值，超出被认为卡弹
    uint32_t Jamming_Suspect_Time_Threshold = ((uint32_t)Params::booster_jam_jamming_suspect_time_threshold);
    // 卡弹回拨的最长持续时间（超时保护）
    uint32_t Jamming_Solving_Time_Threshold = ((uint32_t)Params::booster_jam_jamming_solving_time_threshold);
    // 卡弹处理回退角度
    float Driver_Back_Angle = (Params::booster_jam_driver_back_angle);
    // 卡弹回拨到位角度容差, rad（输出轴）
    float Driver_Back_Angle_Tolerance = (Params::booster_jam_driver_back_angle_tolerance);
    // 卡弹回拨速度增益, (rad/s)/rad
    float Driver_Back_Omega_Gain = (Params::booster_jam_driver_back_omega_gain);

    // 本次卡弹回拨的目标角度, rad（确认时刻角度 - 回退角度）
    float Jamming_Back_Target_Angle = 0.0f;

    // 卡弹次数计数器，每确认一次卡弹 +1。
    uint32_t Jamming_Count = 0U;
    // 位置停滞检测的状态
    float Jamming_Stall_Reference_Angle = 0.0f;
    int32_t Jamming_Stall_Count = 0;
    bool Jamming_Stall_Initialized = false;
    // 进入嫌疑态时记下的拨盘位置，用来判断"卡弹是不是自己解开了"。
    float Jamming_Suspect_Start_Angle = 0.0f;
};

/**
 * @brief 发射机构类
 */
class Class_Booster
{
public:

    // 卡弹保护有限自动机
    Class_FSM_Anti_Jamming FSM_Anti_Jamming;

    friend class Class_FSM_Anti_Jamming;

    // 拨弹盘电机
    Class_Motor_DJI_C610 Motor_Driver;

    // 摩擦轮电机左
    Class_Booster_Friction_Motor_DJI_C620 Motor_Friction_Left;

    // 摩擦轮电机右
    Class_Booster_Friction_Motor_DJI_C620 Motor_Friction_Right;

    void Init();

    inline Enum_Booster_Control_Type Get_Booster_Control_Type();

    inline float Get_Friction_Omega();

    /**
     * @brief 当前射击热量
     * @note 遥测列 heat。交互层用它做"热量到顶主动停火"的判据。
     *
     * 现在是本地估算（每转过一个爪距 +10），接上裁判系统后
     * 应改读 Referee.Get_Booster_17mm_1_Heat()。
     */
    inline float Get_Now_Heat();

    /**
     * @brief 热量上限 Q0
     * @note 遥测列 heatMax。交互层用它算"离停火还差几发"。
     */
    inline float Get_Heat_Limit_Max();

    /**
     * @brief 热量冷却速率, 每秒
     */
    inline float Get_Heat_CD();

    // 斜坡后的有效目标转速(与 Get_Friction_Omega() 的命令值不同)。
    inline float Get_Friction_Target_Omega_Left();

    inline float Get_Friction_Target_Omega_Right();

    inline bool Get_Feeder_Shot_Active();
    inline bool Get_Feeder_Continuous_Request();
    inline void Set_Feeder_Continuous_Request(bool __Enable);

    /**
     * @brief 读写"排队中的扳机"
     * @note 交互层在在途单发期间收到 RT 按下沿时置位。
     *
     * 本发结束后清零并补发一发。
     */
    inline bool Get_Feeder_Pending_Shot();
    inline void Set_Feeder_Pending_Shot(bool __Enable);

    /**
     * @brief 立刻结束在途单发，并把速度目标接到当前转速上
     * @note 交互层从"单发"切到"连发"时调用。
     *
     * 连发的物理含义是"拨盘持续匀速旋转，弹丸被连续推出",
     * 根本不存在"一发一发"的概念，所以在途的那一发没有继续跑完的必要。
     */
    void Abort_Feeder_Shot();

    // 拨盘位置规划器当前输出的角速度, rad/s。
    inline float Get_Feeder_Plan_Omega();

    // 累计完成的发射发数。
    inline uint32_t Get_Feeder_Total_Shots();

    // 累计确认的卡弹次数。
    inline uint32_t Get_Jamming_Count();

    // 防卡弹 FSM 的当前状态。
    inline uint8_t Get_Jamming_FSM_Status();

    inline void Set_Now_Heat(float __Now_Heat);

    inline void Set_Heat_Limit_Max(float __Heat_Limit_Max);

    inline void Set_Heat_CD(float __Heat_CD);

    inline void Set_Booster_Control_Type(Enum_Booster_Control_Type __Booster_Control_Type);

    inline void Set_Friction_Omega(float __Friction_Omega);

    inline void Set_Max_Ammo_Shoot_Frequency(float __Max_Ammo_Shoot_Frequency);

    void TIM_100ms_Alive_PeriodElapsedCallback();

    void TIM_1ms_Calculate_PeriodElapsedCallback();

protected:

    // 拨弹盘一圈子弹数
    float Ammo_Num_Per_Round = (Params::booster_ammo_num_per_round);
    // 单发到位角度容差，输出轴 rad
    float Feeder_Shot_Angle_Tolerance = (Params::booster_feeder_shot_angle_tolerance);
    // 单发超时, 1 ms 计数
    int32_t Feeder_Shot_Timeout = ((int32_t)Params::booster_feeder_shot_timeout);

    // 当前热量
    float Now_Heat = 0.0f;
    // 热量限制上限
    float Heat_Limit_Max = 0.0f;
    // 热量冷却速度
    float Heat_CD = 0.0f;

    // 发射机构状态
    Enum_Booster_Control_Type Booster_Control_Type = Booster_Control_Type_DISABLE;

    // 摩擦轮目标角速度, rad/s
    float Friction_Omega = (Params::booster_friction_omega);

    // 拨弹盘目标每秒子弹数
    float Target_Ammo_Shoot_Frequency = (Params::booster_target_ammo_shoot_frequency);

    // 拨盘单发速度规划参数
    float Feeder_Shot_Cruise_Omega = (Params::booster_feeder_shot_cruise_omega);
    // 起步段的加速度上限, rad/s^2（用于限制"从当前速度能加速到多少"）。
    float Feeder_Shot_Accel = (Params::booster_feeder_shot_accel);
    // 速度环的等效时间常数规划用, s。
    float Feeder_Shot_Servo_Tau = (Params::booster_feeder_shot_servo_tau);
    // 到位后必须减速到该转速以下，这一发才算结束。
    float Feeder_Shot_Stop_Omega = (Params::booster_feeder_shot_stop_omega);
    // 拨盘速度目标的上限, rad/s。
    float Feeder_Plan_Max_Omega = (Params::booster_feeder_plan_max_omega);
    // 规划速度的斜坡限制, rad/s^2。
    float Feeder_Plan_Accel = (Params::booster_feeder_plan_accel);

    // 摩擦轮目标转速的斜坡, rad/s^2
    float Friction_Omega_Slew_Rate = (Params::booster_friction_omega_slew_rate);

    // 摩擦轮目标转速的当前值（斜坡输出）, rad/s
    float Friction_Target_Omega_Left = 0.0f;
    float Friction_Target_Omega_Right = 0.0f;

    // 摩擦轮速度环的电流前馈, A per (rad/s) = 1/Kv
    float Friction_Speed_FF = (Params::booster_friction_speed_ff);
    // 拖曳曲线的库仑项, A（按目标方向取符号）。
    float Friction_Speed_FF_Base = (Params::booster_friction_speed_ff_base);
    // 加速度前馈增益, A per (rad/s^2) = K（加速度常数）。
    float Friction_Accel_FF = (Params::booster_friction_accel_ff);
    // 摩擦轮速度环 P 项, A per (rad/s)。
    float Friction_Speed_KP = (Params::booster_friction_speed_kp);
    // 摩擦轮速度环积分增益, A/(rad/s)
    float Friction_Speed_KI = (Params::booster_friction_speed_ki);
    // 摩擦轮速度环积分分离阈值, rad/s。
    float Friction_Speed_I_Separate = (Params::booster_friction_speed_i_separate);
    // 摩擦轮速度环积分上限, A。
    float Friction_Speed_I_Out_Max = (Params::booster_friction_speed_i_out_max);
    // 摩擦轮速度环输出限幅（稳态）, A。
    float Friction_Speed_Out_Max = (Params::booster_friction_speed_out_max);
    // 摩擦轮电流硬上限, A。
    float Friction_Current_Max = (Params::booster_friction_current_max);
    // 摩擦轮主动制动增益, A per (rad/s)（失能时把轮子刹住）。
    float Friction_Brake_Gain = (Params::booster_friction_brake_gain);
    // 摩擦轮主动制动的电流上限, A（与驱动电流上限解耦）。
    float Friction_Brake_Current_Max = (Params::booster_friction_brake_current_max);
    // 摩擦轮主动制动的零速锁存阈值, rad/s。
    float Friction_Brake_Zero_Omega = (Params::booster_friction_brake_zero_omega);
    // 起动（静摩擦）补偿电流, A。0 = 关闭。
    float Friction_Breakaway_Current = (Params::booster_friction_breakaway_current);
    // 起动补偿的速度退出阈值, rad/s。
    float Friction_Breakaway_Exit_Omega = (Params::booster_friction_breakaway_exit_omega);
    // 起动补偿的重新武装阈值, rad/s（迟滞）。
    float Friction_Breakaway_Rearm_Omega = (Params::booster_friction_breakaway_rearm_omega);
    // 起动补偿最长持续时间, ms。
    uint32_t Friction_Breakaway_Timeout_Ms = ((uint32_t)Params::booster_friction_breakaway_timeout_ms);
    // 起动补偿的上升斜率, A/ms。0.45 A 用 45 ms 升满。
    float Friction_Breakaway_Attack_A_Per_Ms = (Params::booster_friction_breakaway_attack_a_per_ms);
    // 起动补偿的下降斜率, A/ms。0.45 A 用 9 ms 撤完。
    float Friction_Breakaway_Release_A_Per_Ms = (Params::booster_friction_breakaway_release_a_per_ms);
    // 判定"轮子已经转起来"的转速阈值, rad/s。
    float Friction_Breakaway_Omega = (Params::booster_friction_breakaway_omega);
    // 超速比例刹车增益, A per (rad/s)。
    float Friction_Overspeed_Brake_Gain = (Params::booster_friction_overspeed_brake_gain);
    // 超速阈值 = 该系数 x 目标转速。
    float Friction_Overspeed_Limit_Factor = (Params::booster_friction_overspeed_limit_factor);
    // 超速制动的电流上限, A。
    float Friction_Overspeed_Brake_Max = (Params::booster_friction_overspeed_brake_max);
    // ESC"不导通"故障判据：指令电流超过该阈值(mA),
    float Friction_ESC_Fault_Command_mA = (Params::booster_friction_esc_fault_command_ma);
    float Friction_ESC_Fault_Feedback_mA = (Params::booster_friction_esc_fault_feedback_ma);
    float Friction_ESC_Fault_Omega = (Params::booster_friction_esc_fault_omega);
    uint32_t Friction_ESC_Fault_Timeout_Ms = ((uint32_t)Params::booster_friction_esc_fault_timeout_ms);

    // 单发进行中标志
    bool Feeder_Shot_Active = false;
    // 单发目标角度，输出轴 rad
    float Feeder_Shot_Target_Angle = 0.0f;
    // 单发已用时间, 1 ms
    int32_t Feeder_Shot_Count = 0;
    // 单发粘滞到位标志。
    bool Feeder_Shot_Arrived = false;
    // 拨盘位置规划器当前输出的角速度, rad/s。
    float Feeder_Plan_Omega = 0.0f;
    // 拨盘角度环比例增益, rad/s per rad
    float Feeder_Angle_KP = (Params::booster_feeder_angle_kp);
    // 拨盘角度环输出限幅, rad/s
    float Feeder_Angle_Out_Max = (Params::booster_feeder_angle_out_max);
    // 拨盘速度环比例增益, A/(rad/s)
    float Feeder_Speed_KP = (Params::booster_feeder_speed_kp);
    // 拨盘速度环积分增益, A/(rad/s·s)
    float Feeder_Speed_KI = (Params::booster_feeder_speed_ki);
    // 拨盘速度环积分输出限幅, A
    float Feeder_Speed_I_Out_Max = (Params::booster_feeder_speed_i_out_max);
    // 拨盘速度环输出限幅, A
    float Feeder_Speed_Out_Max = (Params::booster_feeder_speed_out_max);
    // 拨盘电机电流权限, A
    float Feeder_Current_Max = (Params::booster_feeder_current_max);
    // 拨盘超速保护的反向制动电流, A
    float Feeder_Overspeed_Brake_Current = (Params::booster_feeder_overspeed_brake_current);
    // 连发已持续时间, 1 ms。
    uint32_t Feeder_Continuous_Duration_Count = 0U;
    // 单次连发允许的最长持续时间, ms。
    uint32_t Feeder_Continuous_Max_DurationMs = ((uint32_t)Params::booster_feeder_continuous_max_durationms);
    // 停火时拨盘的制动速度目标, rad/s。
    float Feeder_Brake_Omega = (Params::booster_feeder_brake_omega);
    // 拨盘转速低于该值时认为已刹停，可以切回 ANGLE 位置保持。
    float Feeder_Brake_Stop_Omega = (Params::booster_feeder_brake_stop_omega);
    // 累计发射发数。
    uint32_t Feeder_Total_Shots = 0U;
    // 拨弹盘失控保护：输出轴转速超过该阈值(rad/s)时立即中止本发。
    float Feeder_Max_Omega = (Params::booster_feeder_max_omega);

    // 拨盘堵转助推电流
    float Feeder_Stall_Boost_Current = (Params::booster_feeder_stall_boost_current);
    // 助推生效所需的最低速度目标, rad/s。
    float Feeder_Stall_Boost_Min_Omega = (Params::booster_feeder_stall_boost_min_omega);
    // 位置推进判定阈值, rad。
    float Feeder_Stall_Advance_Threshold = (Params::booster_feeder_stall_advance_threshold);
    // 位置连续无进展多久才闩锁助推, ms
    int32_t Feeder_Stall_Advance_Timeout = ((int32_t)Params::booster_feeder_stall_advance_timeout);
    // 单次助推的最长持续时间, ms。
    int32_t Feeder_Stall_Boost_Max_Duration = ((int32_t)Params::booster_feeder_stall_boost_max_duration);

    // 堵转助推的闩锁状态
    float Feeder_Stall_Reference_Angle = 0.0f;
    int32_t Feeder_Stall_Advance_Count = 0;
    bool Feeder_Stall_Boost_Latched = false;
    int32_t Feeder_Stall_Boost_Start_Count = 0;

    // 连发时按转过的角度补计发数的状态。
    float Feeder_Continuous_Progress = 0.0f;
    float Feeder_Continuous_Last_Angle = 0.0f;
    bool Feeder_Continuous_Last_Angle_Valid = false;

    // 连续发射（长按 RT）请求。
    bool Feeder_Continuous_Request = false;

    // 排队中的扳机。
    bool Feeder_Pending_Shot = false;

    void Output();
};

/* 外部变量 ------------------------------------------------------------------*/

/* 函数声明 ------------------------------------------------------------------*/

/**
 * @brief 获取发射机构状态
 * @return float 发射机构状态
 */
inline Enum_Booster_Control_Type Class_Booster::Get_Booster_Control_Type()
{
    return (Booster_Control_Type);
}

/**
 * @brief 获取拨盘位置规划器当前输出的角速度
 * @note 单发与连发都用速度模式跑拨盘，这个值就是下发给速度环的目标。
 *
 * 遥测列 feedPlan_mrad_s。
 */
inline float Class_Booster::Get_Feeder_Plan_Omega()
{
    return (Feeder_Plan_Omega);
}

/**
 * @brief 获取累计完成的发射发数
 * @note 遥测列 feedShots, 用来直接核对射速。
 * @return uint32_t 累计发数
 */
inline uint32_t Class_Booster::Get_Feeder_Total_Shots()
{
    return (Feeder_Total_Shots);
}

/**
 * @brief 获取累计确认的卡弹次数
 * @note 遥测列 jamCount。
 * @return uint32_t 卡弹确认次数
 */
inline uint32_t Class_Booster::Get_Jamming_Count()
{
    return (FSM_Anti_Jamming.Get_Jamming_Count());
}

/**
 * @brief 获取防卡弹 FSM 的当前状态
 * @note 遥测列 jamFSM。0=正常 1=嫌疑 2=确认 3=处理（回拨）。
 * @return uint8_t FSM 状态
 */
inline uint8_t Class_Booster::Get_Jamming_FSM_Status()
{
    return ((uint8_t)FSM_Anti_Jamming.Get_Now_Status_Serial());
}

/**
 * @brief 获取摩擦轮角速度
 * @return float 摩擦轮角速度
 */
inline float Class_Booster::Get_Friction_Omega()
{
    return (Friction_Omega);
}

/**
 * @brief 获取当前射击热量
 * @return float 热量
 */
inline float Class_Booster::Get_Now_Heat()
{
    return (Now_Heat);
}

/**
 * @brief 获取热量上限 Q0
 * @return float 热量上限
 */
inline float Class_Booster::Get_Heat_Limit_Max()
{
    return (Heat_Limit_Max);
}

/**
 * @brief 获取热量冷却速率
 * @return float 每秒冷却量
 */
inline float Class_Booster::Get_Heat_CD()
{
    return (Heat_CD);
}

/**
 * @brief 获取摩擦轮斜坡后的实际目标转速（左轮）
 * @note Get_Friction_Omega() 返回的是命令值, 不是真正下发给
 *
 * 电机速度环的目标。遥测 frTarget_mrad_s 打的就是这个有效目标。
 */
inline float Class_Booster::Get_Friction_Target_Omega_Left()
{
    return (Friction_Target_Omega_Left);
}

/**
 * @brief 获取摩擦轮斜坡后的实际目标转速（右轮）
 * @return float 摩擦轮右轮的有效目标转速, rad/s
 */
inline float Class_Booster::Get_Friction_Target_Omega_Right()
{
    return (Friction_Target_Omega_Right);
}

/**
 * @brief 获取单发是否正在进行
 * @note 交互层用它判断"松开扳机"时是否应该中断拨盘动作。
 * @return bool 单发正在进行
 */
inline bool Class_Booster::Get_Feeder_Shot_Active()
{
    return (Feeder_Shot_Active);
}

/**
 * @brief 设定连续发射请求
 * @param __Enable true = 长按 RT, 单发到位后自动起下一发
 * @note 交互层按 RT 档位设置：46..102 单发, >102 连发。
 *
 * 失控保护会无条件清掉它。
 */
inline void Class_Booster::Set_Feeder_Continuous_Request(bool __Enable)
{
    Feeder_Continuous_Request = __Enable;
}

/**
 * @brief 读取连续发射请求
 * @return bool 连续发射请求
 */
inline bool Class_Booster::Get_Feeder_Continuous_Request()
{
    return (Feeder_Continuous_Request);
}

/**
 * @brief 读取排队中的扳机
 * @return bool true = 有一扳已经按下，正在等本发结束
 */
inline bool Class_Booster::Get_Feeder_Pending_Shot()
{
    return (Feeder_Pending_Shot);
}

/**
 * @brief 设定排队中的扳机
 * @param __Enable true = 有一扳待发
 */
inline void Class_Booster::Set_Feeder_Pending_Shot(bool __Enable)
{
    Feeder_Pending_Shot = (__Enable != false);
}

/**
 * @brief 设定当前热量
 * @param __Now_Heat 当前热量
 */
inline void Class_Booster::Set_Now_Heat(float __Now_Heat)
{
    Now_Heat = __Now_Heat;
}

/**
 * @brief 设定热量限制上限
 * @param __Heat_Limit_Max 热量限制上限
 */
inline void Class_Booster::Set_Heat_Limit_Max(float __Heat_Limit_Max)
{
    Heat_Limit_Max = __Heat_Limit_Max;
}

/**
 * @brief 设定热量冷却速度
 * @param __Heat_CD 热量冷却速度
 */
inline void Class_Booster::Set_Heat_CD(float __Heat_CD)
{
    Heat_CD = __Heat_CD;
}

/**
 * @brief 设定发射机构状态
 * @param __Booster_Control_Type 发射机构状态
 * @note 进入连发态时清零连发时长计时器。
 *
 * 交互层每毫秒都会重复下发同一个状态，所以只在状态发生变化时清零。
 */
inline void Class_Booster::Set_Booster_Control_Type(Enum_Booster_Control_Type __Booster_Control_Type)
{
    if ((__Booster_Control_Type == Booster_Control_Type_CONTINUOUS) &&
        (Booster_Control_Type != Booster_Control_Type_CONTINUOUS))
    {
        Feeder_Continuous_Duration_Count = 0U;
        // 连发从静止切入速度环：清掉上一次角度保持残留的积分。
        Motor_Driver.PID_Omega.Set_Integral_Error(0.0f);
    }
    else if ((__Booster_Control_Type == Booster_Control_Type_CEASEFIRE) &&
             (Booster_Control_Type != Booster_Control_Type_CEASEFIRE))
    {
        // 退出带载工况（连发/单发结束）：清掉摩擦轮速度环积分，
        // 避免停火后高积分残留把轮子推过速。
        Motor_Friction_Left.PID_Omega.Set_Integral_Error(0.0f);
        Motor_Friction_Right.PID_Omega.Set_Integral_Error(0.0f);
    }
    Booster_Control_Type = __Booster_Control_Type;
}

/**
 * @brief 设定摩擦轮角速度
 * @param __Friction_Omega 摩擦轮角速度
 */
inline void Class_Booster::Set_Friction_Omega(float __Friction_Omega)
{
    Friction_Omega = __Friction_Omega;
}

/**
 * @brief 设定拨弹盘最大每秒子弹数
 * @param __Max_Ammo_Shoot_Frequency 拨弹盘最大每秒子弹数
 */
inline void Class_Booster::Set_Max_Ammo_Shoot_Frequency(float __Max_Ammo_Shoot_Frequency)
{
    Target_Ammo_Shoot_Frequency = __Max_Ammo_Shoot_Frequency;
}

#endif

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
