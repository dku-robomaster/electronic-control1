/**
 * @file crt_posture.cpp
 * @brief 姿态感知实现：车头基准锁定、底盘 Z 角速度反向补偿、世界系角度误差积分
 */

#include "crt_posture.h"

/* 私有宏定义 ----------------------------------------------------------------*/

/* 私有类型 ------------------------------------------------------------------*/

/* 私有变量 ------------------------------------------------------------------*/

/* 私有函数声明 ------------------------------------------------------------*/

/* 函数原型声明 ------------------------------------------------------------*/

/**
 * @brief 由单圈绝对编码器算出 yaw 的车头基准位置
 *
 * 车头处的累加角 = 当前累加角 + d，d 是车头单圈角与当前单圈角之差（取最近圈）。
 */
static float Posture_Heading_Position(float acc_now, float raw_now, float heading_raw)
{
    float d = heading_raw - raw_now;
    while (d > PI)  { d -= 2.0f * PI; }
    while (d < -PI) { d += 2.0f * PI; }
    return (acc_now + d);
}

/**
 * @brief 绑定底盘惯性计
 */
void Class_Posture::Init(Class_AHRS_BMI088 *__AHRS_Chassis)
{
    AHRS_Chassis = __AHRS_Chassis;
}

/**
 * @brief 喂入 yaw 编码器角，编码器就绪后锁定车头基准
 */
void Class_Posture::Update_Heading_Sample(float __Yaw_Angle_Now,
                                           float __Yaw_Single_Turn_Angle,
                                           uint8_t __Encoder_Ready)
{
    Heading_Yaw_Now = __Yaw_Angle_Now;

    // 编码器基准没建立时单圈绝对角是假的，锁出来的车头永远错。
    if (Heading_Locked || (__Encoder_Ready == 0U))
    {
        return;
    }
    if (POSTURE_YAW_HEADING_RAW <= 0.0f)
    {
        return;
    }
    Heading_Abs_Acc = __Yaw_Angle_Now;
    Heading_Abs_Raw = __Yaw_Single_Turn_Angle;
    Heading_Raw = (POSTURE_YAW_HEADING_RAW);
    Heading_Offset = Posture_Heading_Position(Heading_Abs_Acc, Heading_Abs_Raw, Heading_Raw);
    Heading_Locked = true;
}

/**
 * @brief 清零世界系角度误差积分（v12b：yaw 电机掉线恢复后重同步用）
 */
void Class_Posture::Reset_Angle_Error()
{
    Angle_Error_Int = 0.0f;
}

/**
 * @brief 每拍更新反向补偿
 *
 * 补偿方向与底盘自转相反：底盘顺时针自转时给 yaw 一个逆时针的角速度增量，
 * 枪口的世界系朝向就不跟着底盘转。
 */
void Class_Posture::TIM_1ms_Calculate_PeriodElapsedCallback(float __Yaw_Stick_Omega,
                                                            float __Yaw_Home_Ramp_Rate,
                                                            bool __Vision_Active,
                                                            float __Yaw_Actual_Omega)
{
#if POSTURE_GYRO_COMPENSATION_ENABLE
    // IMU 数据超过 100 ms 没更新就当没有数据。
    const bool imu_ok = (AHRS_Chassis != nullptr) &&
                        (AHRS_Chassis->Get_Status() == AHRS_BMI088_Status_ENABLE) &&
                        ((HAL_GetTick() - AHRS_Chassis->Get_Last_Sample_Tick()) <= 100U);

    if (Enabled == 0U)
    {
        // 开关关闭：状态清零，下次打开时补偿从 0 重新爬。
        Armed_State = 0U;
        Filtered_Chassis_GZ = 0.0f;
        Applied_Comp = 0.0f;
        Angle_Error_Int = 0.0f;
        Compensation_Omega = 0.0f;
        Chassis_GZ = 0.0f;
        return;
    }

    // 三态：一眼能看出是"没武装"还是"没数据"。
    Armed_State = (imu_ok ? 1U : 2U);
    if (imu_ok)
    {
        const float chassis_gz = AHRS_Chassis->Get_Omega_Z();
        // 低通累加器永不清零，死区只作用在输出侧。
        Filtered_Chassis_GZ += POSTURE_GYRO_LPF_ALPHA *
                               (chassis_gz - Filtered_Chassis_GZ);
        Math_Constrain(&Filtered_Chassis_GZ,
                       -POSTURE_GYRO_MAX_COMP_OMEGA,
                       POSTURE_GYRO_MAX_COMP_OMEGA);
        Chassis_GZ = chassis_gz;
    }

    float comp_raw = -POSTURE_GYRO_GAIN * Filtered_Chassis_GZ;
    {
        float int_contrib = -POSTURE_GYRO_ANGLE_INT_KI * Angle_Error_Int;
        Math_Constrain(&int_contrib,
                       -POSTURE_GYRO_ANGLE_INT_CONTRIB_MAX,
                       POSTURE_GYRO_ANGLE_INT_CONTRIB_MAX);
        comp_raw += int_contrib;
    }

    // 世界系角度误差积分。
    if (imu_ok)
    {
        // 参考量 = 摇杆速率 + 回车头斜坡速率。
        // 斜坡期间云台本来就在动，只按摇杆速率算会把"主动回车头"
        // 当成世界系漂移攒进积分。
        const float world_rate_err = (__Yaw_Actual_Omega + Filtered_Chassis_GZ) -
                                     (__Yaw_Stick_Omega + __Yaw_Home_Ramp_Rate);
        const float world_err_abs = Math_Abs(world_rate_err);
        float int_delta = 0.0f;
        // 视觉接管时目标角由视觉给，"世界系漂移"这个量本身没有意义：
        // 只让积分自然泄放，不往里攒。
        if (!__Vision_Active)
        {
            if (world_err_abs <= POSTURE_GYRO_ANGLE_INT_ERR_MAX)
            {
                // 正常跟踪：按误差累积
                int_delta = world_rate_err * 0.001f;
            }
            // 剧烈扰动不累积，否则积分会一路打到轨，变成方波源
            // 反号 => 限速泄放（把积分往 0 拉，但每拍只拉一点点）
            if ((world_rate_err * Angle_Error_Int) < 0.0f &&
                (world_err_abs > POSTURE_GYRO_DEADZONE))
            {
                const float decay_step = POSTURE_GYRO_ANGLE_INT_DECAY * 0.001f;
                int_delta -= (Angle_Error_Int > 0.0f) ? decay_step : -decay_step;
            }
        }
        // 积分变化率限速
        const float int_slew_step = POSTURE_GYRO_ANGLE_INT_SLEW * 0.001f;
        Math_Constrain(&int_delta, -int_slew_step, int_slew_step);
        Angle_Error_Int += int_delta;
        // 泄漏：长时间不动时残留的积分慢慢归零，避免下次一启用就跳一下。
        Angle_Error_Int *= (1.0f - POSTURE_GYRO_ANGLE_INT_LEAK * 0.001f);
        Math_Constrain(&Angle_Error_Int,
                       -POSTURE_GYRO_ANGLE_INT_MAX,
                       POSTURE_GYRO_ANGLE_INT_MAX);
    }

    if (Math_Abs(comp_raw) < POSTURE_GYRO_DEADZONE)
    {
        comp_raw = 0.0f;
    }
    Math_Constrain(&comp_raw,
                   -POSTURE_GYRO_MAX_COMP_OMEGA,
                   POSTURE_GYRO_MAX_COMP_OMEGA);

    // 补偿量的变化率限制。
    {
        const float comp_slew_step = POSTURE_GYRO_COMP_SLEW_RATE * 0.001f;
        const float comp_delta = comp_raw - Applied_Comp;
        if (comp_delta > comp_slew_step)
        {
            Applied_Comp += comp_slew_step;
        }
        else if (comp_delta < -comp_slew_step)
        {
            Applied_Comp -= comp_slew_step;
        }
        else
        {
            Applied_Comp = comp_raw;
        }
    }
    Compensation_Omega = Applied_Comp;
#else
    (void)__Yaw_Stick_Omega;
    (void)__Yaw_Home_Ramp_Rate;
    (void)__Vision_Active;
    (void)__Yaw_Actual_Omega;
    Armed_State = 0U;
    Compensation_Omega = 0.0f;
#endif
}
