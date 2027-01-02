/**
 * @file    dvc_dm_imu_l1.cpp
 * @brief   达妙 DM-IMU-L1 CAN 只读驱动实现
 */

#include "dvc_dm_imu_l1.h"

#include "params_generated.h"
#include "stm32f4xx_hal.h"
#include <math.h>

// 全局单例（CAN RX 中断写，1 kHz 控制中断与主循环读）
Class_DM_IMU_L1 DM_IMU_L1;

namespace
{
// deg -> rad/s（与官方 dmimu_core.c 的 0.0174532925f 一致）
constexpr float kDeg_to_Rad = 0.0174532925f;
// 控制周期, s
constexpr float kCtrl_dt = 0.001f;
}  // namespace

void Class_DM_IMU_L1::Init()
{
    Raw_Gx = 0.0f;
    Raw_Gy = 0.0f;
    Raw_Gz = 0.0f;
    Frame_Seq = 0U;
    Last_Rx_Tick = 0U;
    Frame_Count = 0U;
    Gyro_Count = 0U;
    Bad_Count = 0U;

    Seen_Seq = 0U;
    Filter_Seeded = 0U;
    Valid = 0U;
    Age_Ms = DM_IMU_L1_AGE_INVALID;
    Target_X = 0.0f;
    Target_Y = 0.0f;
    Target_Z = 0.0f;
    Rate_X = 0.0f;
    Rate_Y = 0.0f;
    Rate_Z = 0.0f;
}

void Class_DM_IMU_L1::CAN_Rx_ISR(uint32_t std_id, uint8_t ide, uint8_t rtr,
                                 uint8_t dlc, const uint8_t data[8], uint32_t tick_ms)
{
    // 只认标准数据帧 0x2C；其它 ID / 扩展帧 / 遥控帧直接忽略
    if ((std_id != DM_IMU_L1_CAN_MST_ID) || (ide != 0U) || (rtr != 0U) || (data == nullptr))
    {
        return;
    }

    ++Frame_Count;

    // 只解析角速度帧：DLC 必须 8，data[0] 必须 0x02
    if ((dlc != 8U) || (data[0] != DM_IMU_L1_FRAME_TYPE_GYRO))
    {
        ++Bad_Count;
        return;
    }

    const uint16_t raw_x = (uint16_t)((uint16_t)data[2] | ((uint16_t)data[3] << 8));
    const uint16_t raw_y = (uint16_t)((uint16_t)data[4] | ((uint16_t)data[5] << 8));
    const uint16_t raw_z = (uint16_t)((uint16_t)data[6] | ((uint16_t)data[7] << 8));

    // 量程由参数给出（用户模块配置 2000 dps）。half <= 0 时视为配置错误，
    // 不更新数据但计数，便于遥测里看出问题。
    const float half = Params::gimbal_imu_gyro_fs_dps * kDeg_to_Rad;
    if (half <= 0.0f)
    {
        ++Bad_Count;
        return;
    }
    const float scale = (2.0f * half) / 65535.0f;
    const float gx = scale * (float)raw_x - half;
    const float gy = scale * (float)raw_y - half;
    const float gz = scale * (float)raw_z - half;
    // 16 位原始值线性映射到 [-half, +half]，理论上不会越界；做个有限性兜底
    if (!(isfinite(gx) && isfinite(gy) && isfinite(gz)))
    {
        ++Bad_Count;
        return;
    }

    Raw_Gx = gx;
    Raw_Gy = gy;
    Raw_Gz = gz;
    Last_Rx_Tick = tick_ms;
    ++Gyro_Count;
    ++Frame_Seq;
}

void Class_DM_IMU_L1::TIM_1ms_Update()
{
    const uint32_t now = HAL_GetTick();
    const uint32_t gyro_count = Gyro_Count;
    const uint32_t last_tick = Last_Rx_Tick;
    const uint32_t seq = Frame_Seq;

    if (gyro_count == 0U)
    {
        Age_Ms = DM_IMU_L1_AGE_INVALID;
        Valid = 0U;
        Filter_Seeded = 0U;
        return;
    }

    const uint32_t age = now - last_tick;
    Age_Ms = (age > 0xFFFFU) ? (uint16_t)0xFFFFU : (uint16_t)age;
    const uint32_t timeout_ms = (Params::gimbal_imu_timeout_ms > 0)
                                    ? (uint32_t)Params::gimbal_imu_timeout_ms
                                    : 1U;
    Valid = (age <= timeout_ms) ? 1U : 0U;

    if (Valid == 0U)
    {
        // 掉线：下次恢复时直接以新数据为主，避免滤波器从上电旧值慢慢爬
        Filter_Seeded = 0U;
        return;
    }

    if ((seq != Seen_Seq) || (Filter_Seeded == 0U))
    {
        Seen_Seq = seq;
        Target_X = Raw_Gx - Params::gimbal_imu_bias_x;
        Target_Y = Raw_Gy - Params::gimbal_imu_bias_y;
        Target_Z = Raw_Gz - Params::gimbal_imu_bias_z;
    }

    if (Filter_Seeded == 0U)
    {
        Rate_X = Target_X;
        Rate_Y = Target_Y;
        Rate_Z = Target_Z;
        Filter_Seeded = 1U;
        return;
    }

    // 一阶低通（每 1 ms 一拍；IMU 500 Hz 零阶保持，滤波时间常数按 1 kHz 算）
    const float tau = Params::gimbal_imu_rate_lpf_tau;
    const float alpha = (tau > 0.0f) ? (kCtrl_dt / (tau + kCtrl_dt)) : 1.0f;
    Rate_X += (Target_X - Rate_X) * alpha;
    Rate_Y += (Target_Y - Rate_Y) * alpha;
    Rate_Z += (Target_Z - Rate_Z) * alpha;
}
