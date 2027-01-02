/**
 * @file    dvc_dm_imu_l1.h
 * @brief   达妙 DM-IMU-L1 六轴 IMU（云台头安装）CAN 只读驱动
 *
 * 当前模块配置（用户已通过上位机设置并保存）：
 *   通信方式 CAN、主动上报、MST_ID = 0x2C、1 Mbps、
 *   只开角速度帧（类型 0x02）、500 Hz、安装方向 0。
 *
 * ⚠ MST_ID 说明：DM-IMU 上位机/官方示例驱动里主机 ID 是 8 位（两位十六进制，
 *   dmimu_types.h 的 mst_id 为 uint8_t，默认 0x11），不是 11 位全范围；
 *   所以不能设 0x7FE。这里选 0x2C：8 位内、不是出厂默认 0x11、也不与
 *   本车 CAN1/CAN2 上已有 ID（0x1FF/0x200/0x201~0x20A/0x2FE/0x310/0x311）冲突。
 *   改了模块 MST_ID 后必须保存并断电重启模块才生效，固件这里要同步改。
 *
 * 角速度帧格式（固件 v2.1.0.0，官方示例 dmimu_can.c）：
 *   标准帧，DLC = 8：
 *     data[0]    = 0x02（帧类型：角速度）
 *     data[1]    = 未使用（加速度帧里是温度）
 *     data[2..3] = gx 原始 uint16（小端）
 *     data[4..5] = gy 原始 uint16（小端）
 *     data[6..7] = gz 原始 uint16（小端）
 *   换算：value = raw / 65535 * 2 * half - half，half = 量程(dps) * 0.0174532925 rad/s。
 *   用户配置量程 ±2000 dps -> half ≈ 34.91 rad/s（官方示例常数 34.88 与 2000 dps
 *   相差 0.08%，这里按参数 gimbal_imu_gyro_fs_dps 精确换算，量程改了只改参数）。
 *
 * 本驱动只收不发，不向 CAN 写任何帧；ISR 只做解码与计数，1 ms 周期里做
 * 帧龄判断、偏置扣除与一阶低通。默认控制层不用它（gimbal_imu_speed_feedback_mask=0），
 * 先把遥测读出来核对安装方向/符号/噪声，再逐步接入速度环。
 */

#ifndef DVC_DM_IMU_L1_H
#define DVC_DM_IMU_L1_H

#include <stdint.h>

// 模块主动上报使用的 CAN 主机 ID（上位机里设置的 MST_ID，8 位；与模块设置必须一致）
#define DM_IMU_L1_CAN_MST_ID        0x2CU
// 帧类型：角速度
#define DM_IMU_L1_FRAME_TYPE_GYRO   0x02U
// Get_Age_Ms() 的无效值（从未收到合法角速度帧）
#define DM_IMU_L1_AGE_INVALID       0xFFFFU

/**
 * @brief DM-IMU-L1 只读驱动
 */
class Class_DM_IMU_L1
{
public:
    // 清空全部状态（上电调用一次）
    void Init();

    // CAN 接收中断里调用（CAN1/CAN2 均可）。参数直接取 HAL RxHeader / Rx_Buffer。
    // std_id: 标准帧 ID；ide: 0=标准帧 1=扩展帧；rtr: 0=数据帧 1=遥控帧；
    // dlc: 数据长度；data: 8 字节数据；tick_ms: HAL_GetTick() 时刻。
    void CAN_Rx_ISR(uint32_t std_id, uint8_t ide, uint8_t rtr, uint8_t dlc,
                    const uint8_t data[8], uint32_t tick_ms);

    // 1 kHz 周期调用：帧龄/有效标志、扣偏置、一阶低通。
    void TIM_1ms_Update();

    // 滤波后的传感器体系角速度, rad/s（已扣参数偏置）
    inline float Get_Rate_X() { return Rate_X; }
    inline float Get_Rate_Y() { return Rate_Y; }
    inline float Get_Rate_Z() { return Rate_Z; }

    // 数据是否有效：收到过合法角速度帧且帧龄 <= gimbal_imu_timeout_ms
    inline uint8_t Get_Valid() { return Valid; }
    // 距最近一帧合法角速度的毫秒数；从未收到时为 DM_IMU_L1_AGE_INVALID
    inline uint16_t Get_Age_Ms() { return Age_Ms; }
    // 0x2C 上的总帧数（任意类型）
    inline uint32_t Get_Frame_Count() { return Frame_Count; }
    // 合法角速度帧计数
    inline uint32_t Get_Gyro_Count() { return Gyro_Count; }
    // 0x2C 上非角速度/格式不对的帧计数（用于确认模块输出开关与帧类型）
    inline uint32_t Get_Bad_Count() { return Bad_Count; }

protected:
    // ── CAN RX 中断写、1 ms 读 ──
    volatile float Raw_Gx = 0.0f;
    volatile float Raw_Gy = 0.0f;
    volatile float Raw_Gz = 0.0f;
    volatile uint32_t Frame_Seq = 0U;      // 每收到一帧合法角速度 +1
    volatile uint32_t Last_Rx_Tick = 0U;   // 最近一帧合法角速度的 HAL_GetTick
    volatile uint32_t Frame_Count = 0U;    // 0x2C 总帧数
    volatile uint32_t Gyro_Count = 0U;     // 合法角速度帧计数
    volatile uint32_t Bad_Count = 0U;      // 0x2C 上的坏帧/非角速度帧

    // ── 1 ms 侧状态 ──
    uint32_t Seen_Seq = 0U;
    uint8_t Filter_Seeded = 0U;
    uint8_t Valid = 0U;
    uint16_t Age_Ms = DM_IMU_L1_AGE_INVALID;
    float Target_X = 0.0f;
    float Target_Y = 0.0f;
    float Target_Z = 0.0f;
    float Rate_X = 0.0f;
    float Rate_Y = 0.0f;
    float Rate_Z = 0.0f;
};

// 全局单例：drv_can 接收中断里直接喂它，云台/遥测通过它读取
extern Class_DM_IMU_L1 DM_IMU_L1;

#endif /* DVC_DM_IMU_L1_H */
