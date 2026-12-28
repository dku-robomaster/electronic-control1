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
 * @brief 每拍更新世界系姿态（连续 yaw 角、底盘俯仰角与角速度）
 *
 * 2026-12-27 v13：云台位置锁定的"世界系"基准。
 *  · yaw 世界角 = 云台 yaw 电机角 + 底盘偏航角。底盘偏航角在云台电机正方向坐标系里
 *    取 +AHRS Angle_Yaw（= +∫Omega_Z）：实车遥测 03:40 高速自转段
 *    median(dθ_yaw/dt / chassisGz) = -1.003 且 θ_yaw + ∫chassisGz 有界，
 *    说明旧反向补偿的 comp = -Omega_Z 正好抵消底盘自转，即世界系
 *    θ_world = θ_motor + Angle_Yaw。按相邻拍增量展开成连续角，跨 ±π 不跳变；
 *    角速度取 +World_Omega_Z（投影到世界竖直轴），一阶低通。
 *  · pitch 世界角 = 云台 pitch 软件角 + 底盘俯仰角；底盘俯仰角取 -Omega_Y 低通后
 *    积分（抬头为正，与 chassis Slope_Direction_Y 同符号）。
 *    2026-12-27 v14：不再使用 -AHRS Angle_Pitch。该角是陀螺积分 + 加速度计 Mahony
 *    融合结果，底盘前后加减速时线性加速度会把融合角带偏，导致世界系俯仰目标跟着
 *    漂移、云台随底盘平动点头。陀螺零偏由 AHRS 静止保持在线收敛，积分漂移可忽略。
 *  · 底盘角加速度（yaw / pitch）= 滤波后角速度的 1 ms 差分再低通，供云台层
 *    做底盘惯性反作用力矩前馈（J*α/kt），只依赖底盘状态，不改变反馈环路。
 * 该函数只依赖 IMU 数据是否新鲜，不受遥控器/云台模式影响，每 1 ms 由
 * Class_Gimbal::Self_Resolution() 调用一次。IMU 离线时角度与 valid 标志冻结
 * （避免重新上线时目标跳变），角速度与角加速度清零。
 */
void Class_Posture::Update_World_Frame()
{
#if POSTURE_GYRO_COMPENSATION_ENABLE
    const bool imu_ok = (AHRS_Chassis != nullptr) &&
                        (AHRS_Chassis->Get_Status() == AHRS_BMI088_Status_ENABLE) &&
                        ((HAL_GetTick() - AHRS_Chassis->Get_Last_Sample_Tick()) <= 100U);
    if (!imu_ok)
    {
        // IMU 离线：角度冻结在最后有效值，角速度与角加速度清零。Gimbal 层检测
        // World_Ready=0 时会自动退回到"相对底盘"锁定（不补偿、不注入假前馈）。
        World_Ready = 0U;
        World_Rate_Valid = 0U;
        Chassis_Yaw_Rate = 0.0f;
        Chassis_Pitch_Rate = 0.0f;
        Chassis_Yaw_Accel = 0.0f;
        Chassis_Pitch_Accel = 0.0f;
        Chassis_Pitch_Valid = 0U;
        return;
    }
    // 离线恢复后的第一拍不对角速度做差分：上一拍角速度已被清零，
    // 直接差分会得到一个 (raw - 0)/0.001 的巨大假加速度尖峰。
    const uint8_t rate_valid_prev = World_Rate_Valid;

    // ── 底盘偏航角（连续展开）──
    // 云台电机正方向坐标里底盘偏航贡献 = +Angle_Yaw（遥测已验证，见函数头注释）。
    const float yaw_raw = AHRS_Chassis->Get_Angle_Yaw();
    if (Yaw_Angle_Valid == 0U)
    {
        Chassis_Yaw_Angle = yaw_raw;
        Chassis_Yaw_Raw_Prev = yaw_raw;
        Yaw_Angle_Valid = 1U;
    }
    else
    {
        float delta = yaw_raw - Chassis_Yaw_Raw_Prev;
        while (delta > PI)  { delta -= 2.0f * PI; }
        while (delta < -PI) { delta += 2.0f * PI; }
        Chassis_Yaw_Angle += delta;
        Chassis_Yaw_Raw_Prev = yaw_raw;
    }

    // ── 底盘偏航角速度（与云台 yaw 同向）与角加速度 ──
    {
        const float yaw_rate_raw = AHRS_Chassis->Get_World_Omega_Z();
        const float tau = POSTURE_CHASSIS_YAW_RATE_LPF_TAU;
        const float alpha = (tau > 0.0f) ? (0.001f / (tau + 0.001f)) : 1.0f;
        const float yaw_rate_prev = Chassis_Yaw_Rate;
        Chassis_Yaw_Rate += (yaw_rate_raw - Chassis_Yaw_Rate) * alpha;
        Math_Constrain(&Chassis_Yaw_Rate,
                       -POSTURE_GYRO_MAX_COMP_OMEGA,
                       POSTURE_GYRO_MAX_COMP_OMEGA);
        if (rate_valid_prev != 0U)
        {
            const float accel_raw = (Chassis_Yaw_Rate - yaw_rate_prev) / 0.001f;
            const float tau_acc = POSTURE_CHASSIS_ACCEL_LPF_TAU;
            const float alpha_acc =
                (tau_acc > 0.0f) ? (0.001f / (tau_acc + 0.001f)) : 1.0f;
            Chassis_Yaw_Accel += (accel_raw - Chassis_Yaw_Accel) * alpha_acc;
        }
        else
        {
            Chassis_Yaw_Accel = 0.0f;
        }
    }

    // ── 底盘俯仰角速度 / 角（抬头为正）与角加速度 ──
    // 2026-12-29 v15：旧实现只对 -Omega_Y 积分。底盘自转时，横滚/安装倾角会把
    // 偏航角速度投影到机体 Y 轴，实测 004853/005239 两份日志每段自转后世界系
    // 俯仰偏置漂移 0.2~1.3 rad（方向随自转方向翻转），导致 pitch 目标被相对
    // 窗口 ±30° 钳死、回水平严重偏斜。改为三轴陀螺四元数积分取完整 Z-Y-X
    // 欧拉俯仰角；静止保持期间再向 AHRS 重力融合角缓慢对齐，消掉零偏和初值。
    {
        const float roll_ah = AHRS_Chassis->Get_Angle_Roll();
        const float pitch_ah = AHRS_Chassis->Get_Angle_Pitch();
        const float yaw_ah = AHRS_Chassis->Get_Angle_Yaw();
        if (Chassis_Pitch_Valid == 0U)
        {
            const float cr = cosf(0.5f * roll_ah);
            const float sr = sinf(0.5f * roll_ah);
            const float cp = cosf(0.5f * pitch_ah);
            const float sp = sinf(0.5f * pitch_ah);
            const float cy = cosf(0.5f * yaw_ah);
            const float sy = sinf(0.5f * yaw_ah);
            // q = qz(yaw) * qy(pitch) * qx(roll)，与 AHRS Mahony 提取公式一致。
            Att_Q0 = cy * cr * cp + sy * sr * sp;
            Att_Q1 = cy * sr * cp - sy * cr * sp;
            Att_Q2 = cy * cr * sp + sy * sr * cp;
            Att_Q3 = -cy * sr * sp + sy * cr * cp;
            const float norm = sqrtf(Att_Q0 * Att_Q0 + Att_Q1 * Att_Q1 +
                                     Att_Q2 * Att_Q2 + Att_Q3 * Att_Q3);
            if (norm > 0.0f)
            {
                const float inv = 1.0f / norm;
                Att_Q0 *= inv; Att_Q1 *= inv; Att_Q2 *= inv; Att_Q3 *= inv;
            }
            if (Pitch_Gravity_Ref_Valid == 0U)
            {
                Pitch_Gravity_Ref = pitch_ah;
                Pitch_Gravity_Ref_Valid = 1U;
            }
            Chassis_Pitch_Rate = 0.0f;
            Chassis_Pitch_Accel = 0.0f;
            Chassis_Pitch_Valid = 1U;
        }

        // 三轴陀螺四元数积分（与 AHRS 同一 Hamilton 约定，dt = 1 ms）。
        {
            const float gx = AHRS_Chassis->Get_Omega_X() * 0.0005f;
            const float gy = AHRS_Chassis->Get_Omega_Y() * 0.0005f;
            const float gz = AHRS_Chassis->Get_Omega_Z() * 0.0005f;
            const float qa = Att_Q0;
            const float qb = Att_Q1;
            const float qc = Att_Q2;
            Att_Q0 += (-qb * gx - qc * gy - Att_Q3 * gz);
            Att_Q1 += ( qa * gx + qc * gz - Att_Q3 * gy);
            Att_Q2 += ( qa * gy - qb * gz + Att_Q3 * gx);
            Att_Q3 += ( qa * gz + qb * gy - qc * gx);
            const float norm = sqrtf(Att_Q0 * Att_Q0 + Att_Q1 * Att_Q1 +
                                     Att_Q2 * Att_Q2 + Att_Q3 * Att_Q3);
            if (norm > 0.0f)
            {
                const float inv = 1.0f / norm;
                Att_Q0 *= inv; Att_Q1 *= inv; Att_Q2 *= inv; Att_Q3 *= inv;
            }
        }

        // 静止保持期间：向 AHRS 的重力融合姿态缓慢对齐（tau = 0.4 s）。
        // 此时轮速为 0、角速度为 0，加速度计只感受重力，融合角是可信基准。
        if (AHRS_Chassis->Get_Zero_Rate_Hold_Active())
        {
            const float cr = cosf(0.5f * AHRS_Chassis->Get_Angle_Roll());
            const float sr = sinf(0.5f * AHRS_Chassis->Get_Angle_Roll());
            const float cp = cosf(0.5f * AHRS_Chassis->Get_Angle_Pitch());
            const float sp = sinf(0.5f * AHRS_Chassis->Get_Angle_Pitch());
            const float cy = cosf(0.5f * AHRS_Chassis->Get_Angle_Yaw());
            const float sy = sinf(0.5f * AHRS_Chassis->Get_Angle_Yaw());
            float ah0 = cy * cr * cp + sy * sr * sp;
            float ah1 = cy * sr * cp - sy * cr * sp;
            float ah2 = cy * cr * sp + sy * sr * cp;
            float ah3 = -cy * sr * sp + sy * cr * cp;
            const float dot = Att_Q0 * ah0 + Att_Q1 * ah1 + Att_Q2 * ah2 + Att_Q3 * ah3;
            if (dot < 0.0f)
            {
                ah0 = -ah0; ah1 = -ah1; ah2 = -ah2; ah3 = -ah3;
            }
            const float alpha_align = 0.001f / (0.4f + 0.001f);
            Att_Q0 += (ah0 - Att_Q0) * alpha_align;
            Att_Q1 += (ah1 - Att_Q1) * alpha_align;
            Att_Q2 += (ah2 - Att_Q2) * alpha_align;
            Att_Q3 += (ah3 - Att_Q3) * alpha_align;
            const float norm = sqrtf(Att_Q0 * Att_Q0 + Att_Q1 * Att_Q1 +
                                     Att_Q2 * Att_Q2 + Att_Q3 * Att_Q3);
            if (norm > 0.0f)
            {
                const float inv = 1.0f / norm;
                Att_Q0 *= inv; Att_Q1 *= inv; Att_Q2 *= inv; Att_Q3 *= inv;
            }
        }

        // 提取 Z-Y-X 欧拉横滚/俯仰（与 AHRS 的提取公式一致）。
        const float roll_q = atan2f(Att_Q0 * Att_Q1 + Att_Q2 * Att_Q3,
                                    0.5f - Att_Q1 * Att_Q1 - Att_Q2 * Att_Q2);
        float sin_pitch = -2.0f * (Att_Q1 * Att_Q3 - Att_Q0 * Att_Q2);
        if (sin_pitch > 1.0f) { sin_pitch = 1.0f; }
        else if (sin_pitch < -1.0f) { sin_pitch = -1.0f; }
        const float pitch_q = asinf(sin_pitch);
        // 相对上电零基准的俯仰角，抬头为正（与 chassis slope 同向）。
        Chassis_Pitch_Angle = -(pitch_q - Pitch_Gravity_Ref);

        // 精确欧拉俯仰角速度：θ̇ = ω_y·cosφ - ω_z·sinφ（机体轴系）。
        // 取反得到抬头为正的底盘俯仰角速度，供世界系前馈与角加速度使用。
        const float pitch_rate_raw =
            -(AHRS_Chassis->Get_Omega_Y() * cosf(roll_q) -
              AHRS_Chassis->Get_Omega_Z() * sinf(roll_q));
        const float tau_r = POSTURE_CHASSIS_PITCH_RATE_LPF_TAU;
        const float alpha_r = (tau_r > 0.0f) ? (0.001f / (tau_r + 0.001f)) : 1.0f;
        const float pitch_rate_prev = Chassis_Pitch_Rate;
        Chassis_Pitch_Rate += (pitch_rate_raw - Chassis_Pitch_Rate) * alpha_r;
        // 角速度限幅沿用反向补偿上限，防止陀螺异常尖峰把前馈带飞。
        Math_Constrain(&Chassis_Pitch_Rate,
                       -POSTURE_GYRO_MAX_COMP_OMEGA,
                       POSTURE_GYRO_MAX_COMP_OMEGA);
        if (rate_valid_prev != 0U)
        {
            const float accel_raw = (Chassis_Pitch_Rate - pitch_rate_prev) / 0.001f;
            const float tau_acc = POSTURE_CHASSIS_ACCEL_LPF_TAU;
            const float alpha_acc =
                (tau_acc > 0.0f) ? (0.001f / (tau_acc + 0.001f)) : 1.0f;
            Chassis_Pitch_Accel += (accel_raw - Chassis_Pitch_Accel) * alpha_acc;
        }
        else
        {
            Chassis_Pitch_Accel = 0.0f;
        }
    }
    World_Rate_Valid = 1U;
    World_Ready = 1U;
#else
    World_Ready = 0U;
    World_Rate_Valid = 0U;
    Chassis_Yaw_Rate = 0.0f;
    Chassis_Pitch_Rate = 0.0f;
    Chassis_Yaw_Accel = 0.0f;
    Chassis_Pitch_Accel = 0.0f;
#endif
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
