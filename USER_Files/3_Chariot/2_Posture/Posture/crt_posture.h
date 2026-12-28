/**
 * @file crt_posture.h
 * @brief 姿态感知：车头基准、底盘 Z 角速度反向补偿、世界系角度误差积分
 */

#ifndef CRT_POSTURE_H
#define CRT_POSTURE_H

#include "params_generated.h"
#include "1_Middleware/1_Driver/Math/drv_math.h"
#include "2_Device/AHRS/AHRS_BMI088/dvc_ahrs_bmi088.h"

// 反向补偿的总开关（0 = 编译期关掉）
#define POSTURE_GYRO_COMPENSATION_ENABLE 1U

// 反向补偿用的参数，值都在 params.yaml 的 gimbal 段。
// 陀螺前馈增益（无量纲）。
#define POSTURE_GYRO_GAIN (Params::gimbal_gyro_gain)
// 陀螺死区, rad/s。
#define POSTURE_GYRO_DEADZONE (Params::gimbal_gyro_deadzone)
// 底盘 Z 角速度与反向补偿量自身的幅值上限, rad/s。
#define POSTURE_GYRO_MAX_COMP_OMEGA (Params::gimbal_gyro_max_comp_omega)
// 陀螺一阶低通系数（每周期）。
#define POSTURE_GYRO_LPF_ALPHA (Params::gimbal_gyro_lpf_alpha)
// 陀螺补偿量的变化率限制, rad/s per s。
#define POSTURE_GYRO_COMP_SLEW_RATE (Params::gimbal_gyro_comp_slew_rate)
// 世界系角度误差积分, rad/s per rad。
#define POSTURE_GYRO_ANGLE_INT_KI (Params::gimbal_gyro_angle_int_ki)
#define POSTURE_GYRO_ANGLE_INT_MAX (Params::gimbal_gyro_angle_int_max)  // rad
// 积分的治自激参数（反号泄放）。
#define POSTURE_GYRO_ANGLE_INT_DECAY (Params::gimbal_gyro_angle_int_decay)
// 误差超过这个值就不累积, rad/s
#define POSTURE_GYRO_ANGLE_INT_ERR_MAX (Params::gimbal_gyro_angle_int_err_max)
// 积分变化率上限, rad/s
#define POSTURE_GYRO_ANGLE_INT_SLEW (Params::gimbal_gyro_angle_int_slew)
// 积分对补偿量的贡献上限, rad/s
#define POSTURE_GYRO_ANGLE_INT_CONTRIB_MAX (Params::gimbal_gyro_angle_int_contrib_max)
// 积分的"泄漏"：每秒衰减的比例。
#define POSTURE_GYRO_ANGLE_INT_LEAK (Params::gimbal_gyro_angle_int_leak)
// 车头基准：枪口指向车头时的单圈绝对角, rad（0 = 未标定）。
#define POSTURE_YAW_HEADING_RAW (Params::gimbal_yaw_heading_raw)

// 底盘偏航角速度低通时间常数, s（世界系 yaw 速度前馈用）。
#define POSTURE_CHASSIS_YAW_RATE_LPF_TAU (Params::gimbal_chassis_yaw_rate_lpf_tau)
// 底盘俯仰角速度低通时间常数, s（世界系 pitch 速度前馈与陀螺积分用）。
#define POSTURE_CHASSIS_PITCH_RATE_LPF_TAU (Params::gimbal_chassis_pitch_rate_lpf_tau)
// 底盘角加速度低通时间常数, s（世界系底盘惯性前馈用）。
#define POSTURE_CHASSIS_ACCEL_LPF_TAU (Params::gimbal_chassis_accel_lpf_tau)

/**
 * @brief 整车姿态感知
 *
 * 只用 C 板上的 BMI088 做底盘 Z 轴角速度，不再依赖外部 AHRS。
 * 对外提供两件事：
 *   ① 车头基准：枪口指向车头时的 yaw 角，底盘据此换算行进方向。
 *   ② 反向补偿：底盘自转时给 yaw 一个对抗的角速度增量，枪口保持世界系朝向。
 */
class Class_Posture
{
public:

    // 绑定底盘惯性计。
    void Init(Class_AHRS_BMI088 *__AHRS_Chassis);

    /**
     * @brief 每拍更新反向补偿
     * @param __Yaw_Stick_Omega 摇杆斜坡后的 yaw 角速度（上一拍的值）
     * @param __Yaw_Home_Ramp_Rate 回车头斜坡速率（上一拍的值）
     * @param __Vision_Active 视觉是否接管（接管时世界系误差不再累积）
     * @param __Yaw_Actual_Omega yaw 电机实际角速度
     */
    void TIM_1ms_Calculate_PeriodElapsedCallback(float __Yaw_Stick_Omega,
                                                 float __Yaw_Home_Ramp_Rate,
                                                 bool __Vision_Active,
                                                 float __Yaw_Actual_Omega);

    /**
     * @brief 每拍更新世界系姿态（连续 yaw 角、底盘俯仰角与角速度）
     *
     * 每 1 ms 必须调用一次（在云台自身解算里调），不受操作链路状态影响；
     * IMU 离线时冻结角度、角速度置 0，位置变换退化为相对底盘锁定。
     */
    void Update_World_Frame();

    /**
     * @brief 喂入 yaw 编码器角，编码器就绪后锁定车头基准
     * @param __Yaw_Angle_Now yaw 当前累加角
     * @param __Yaw_Single_Turn_Angle yaw 单圈绝对角
     * @param __Encoder_Ready 编码器基准是否已建立
     */
    void Update_Heading_Sample(float __Yaw_Angle_Now,
                               float __Yaw_Single_Turn_Angle,
                               uint8_t __Encoder_Ready);

    // 车头基准是否已建立。
    inline uint8_t Get_Heading_Ready();
    // 相对车头的 yaw 角, rad（0 = 枪口指向车头）。
    inline float Get_Heading_Angle();
    // 车头在编码器累加角域的位置, rad。
    inline float Get_Heading_Position();
    // 车头处的单圈绝对角, rad（0 = 未标定）。
    inline float Get_Heading_Raw();

    // 反向补偿量, rad/s。
    inline float Get_Compensation_Omega();
    // 累积的世界系角度误差, rad。
    inline float Get_Angle_Error();
    // 底盘 Z 轴角速度, rad/s。
    inline float Get_Chassis_Omega();
    // 补偿武装状态：0 = 开关关闭, 1 = 已武装, 2 = 惯性计没数据。
    inline uint8_t Get_Armed_State();
    // 反向补偿开关。
    inline void Set_Enabled(uint8_t __Enable);
    inline uint8_t Get_Enabled();
    // 清零世界系角度误差积分（yaw 电机掉线恢复重同步时调用，v12b）。
    void Reset_Angle_Error();

    // 底盘在世界系里的连续偏航角, rad（= +∫ 世界竖直轴角速度，与云台 yaw 同向）。
    inline float Get_Chassis_Yaw_Angle();
    // 底盘偏航角速度, rad/s（滤波后，与云台 yaw 同向）。
    inline float Get_Chassis_Yaw_Rate();
    // 底盘抬头为正的俯仰角, rad（三轴陀螺四元数积分姿态 + 静止重力再对齐）。
    inline float Get_Chassis_Pitch_Angle();
    // 底盘抬头为正的俯仰角速度, rad/s（= -AHRS Omega_Y，滤波后）。
    inline float Get_Chassis_Pitch_Rate();
    // 底盘偏航角加速度, rad/s^2（滤波后，与云台 yaw 同向）。
    inline float Get_Chassis_Yaw_Accel();
    // 底盘俯仰角加速度, rad/s^2（抬头为正，滤波后）。
    inline float Get_Chassis_Pitch_Accel();
    // 世界系姿态是否有效（IMU 在线且数据新鲜）。
    inline uint8_t Get_World_Ready();

protected:

    Class_AHRS_BMI088 *AHRS_Chassis = nullptr;

    // 车头基准
    float Heading_Yaw_Now = 0.0f;
    float Heading_Offset = 0.0f;
    float Heading_Raw = 0.0f;
    float Heading_Abs_Acc = 0.0f;
    float Heading_Abs_Raw = 0.0f;
    bool Heading_Locked = false;

    // 反向补偿
    uint8_t Enabled = 0U;
    uint8_t Armed_State = 0U;
    float Filtered_Chassis_GZ = 0.0f;
    float Applied_Comp = 0.0f;
    float Angle_Error_Int = 0.0f;
    float Compensation_Omega = 0.0f;
    float Chassis_GZ = 0.0f;

    // ── 世界系姿态（yaw 连续角、pitch 抬头为正）──
    uint8_t World_Ready = 0U;
    uint8_t World_Rate_Valid = 0U;
    uint8_t Yaw_Angle_Valid = 0U;
    float Chassis_Yaw_Angle = 0.0f;
    float Chassis_Yaw_Rate = 0.0f;
    float Chassis_Yaw_Raw_Prev = 0.0f;
    float Chassis_Yaw_Accel = 0.0f;
    uint8_t Chassis_Pitch_Valid = 0U;
    float Chassis_Pitch_Angle = 0.0f;
    float Chassis_Pitch_Rate = 0.0f;
    float Chassis_Pitch_Accel = 0.0f;
    // 三轴陀螺积分姿态四元数（与 AHRS 同一 Z-Y-X 约定），用于消除底盘自转
    // 与横滚/安装倾角耦合造成的俯仰积分漂移。
    float Att_Q0 = 1.0f;
    float Att_Q1 = 0.0f;
    float Att_Q2 = 0.0f;
    float Att_Q3 = 0.0f;
    // 上电首次有效时的重力融合俯仰角，作为相对俯仰的零基准（抵消安装倾角）。
    uint8_t Pitch_Gravity_Ref_Valid = 0U;
    float Pitch_Gravity_Ref = 0.0f;
};

/**
 * @brief 车头基准是否已建立
 * @return uint8_t 1 = 已建立, 0 = 未建立
 */
inline uint8_t Class_Posture::Get_Heading_Ready()
{
    return (Heading_Locked ? 1U : 0U);
}

/**
 * @brief 相对车头的 yaw 角
 * @return float 0 = 枪口指向车头, rad
 */
inline float Class_Posture::Get_Heading_Angle()
{
    return (Heading_Yaw_Now - Heading_Offset);
}

/**
 * @brief 车头在编码器累加角域的位置
 * @return float rad
 */
inline float Class_Posture::Get_Heading_Position()
{
    return (Heading_Offset);
}

/**
 * @brief 车头处的单圈绝对角
 * @return float rad（0 = 未标定）
 */
inline float Class_Posture::Get_Heading_Raw()
{
    return (Heading_Raw);
}

/**
 * @brief 反向补偿量
 * @return float rad/s
 */
inline float Class_Posture::Get_Compensation_Omega()
{
    return (Compensation_Omega);
}

/**
 * @brief 累积的世界系角度误差
 * @return float rad
 */
inline float Class_Posture::Get_Angle_Error()
{
    return (Angle_Error_Int);
}

/**
 * @brief 底盘 Z 轴角速度
 * @return float rad/s
 */
inline float Class_Posture::Get_Chassis_Omega()
{
    return (Chassis_GZ);
}

/**
 * @brief 补偿武装状态
 * @return uint8_t 0 = 开关关闭, 1 = 已武装, 2 = 惯性计没数据
 */
inline uint8_t Class_Posture::Get_Armed_State()
{
    return (Armed_State);
}

/**
 * @brief 打开/关闭反向补偿
 * @param __Enable 1 = 开, 0 = 关
 */
inline void Class_Posture::Set_Enabled(uint8_t __Enable)
{
    Enabled = (__Enable != 0U) ? 1U : 0U;
}

/**
 * @brief 反向补偿开关
 * @return uint8_t 1 = 开, 0 = 关
 */
inline uint8_t Class_Posture::Get_Enabled()
{
    return (Enabled);
}

inline float Class_Posture::Get_Chassis_Yaw_Angle()
{
    return (Chassis_Yaw_Angle);
}

inline float Class_Posture::Get_Chassis_Yaw_Rate()
{
    return (Chassis_Yaw_Rate);
}

inline float Class_Posture::Get_Chassis_Pitch_Angle()
{
    return (Chassis_Pitch_Angle);
}

inline float Class_Posture::Get_Chassis_Pitch_Rate()
{
    return (Chassis_Pitch_Rate);
}

inline float Class_Posture::Get_Chassis_Yaw_Accel()
{
    return (Chassis_Yaw_Accel);
}

inline float Class_Posture::Get_Chassis_Pitch_Accel()
{
    return (Chassis_Pitch_Accel);
}

inline uint8_t Class_Posture::Get_World_Ready()
{
    return (World_Ready);
}

#endif
