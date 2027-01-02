/**
 * @file crt_gimbal_trace.cpp
 * @brief yaw 轴 1 kHz 诊断环形缓冲的实现
 */

#include "crt_gimbal_trace.h"

#include "stm32f4xx.h"
#include "2_Device/DR16/dvc_dr16.h"

// 比赛版（GIMBAL_TRACE_ENABLE=0）整个模块不编译：
// 环形缓冲那 52 KB 一点 RAM 都不占，导出服务也没有了。
#if GIMBAL_TRACE_ENABLE

/* 私有类型 ------------------------------------------------------------*/

enum TraceState
{
    TRACE_RECORDING = 0,   // 正常记录
    TRACE_FROZEN,           // 已冻结，等待主循环开始导出
    TRACE_DUMPING,          // 正在分片导出
    TRACE_COOLDOWN,         // 导出完成，等振荡消失后重新武装
};

/* 私有变量 ----------------------------------------------------------*/

namespace
{

// 92 KB：23 路（yaw 13 + pitch 6 + 陀螺/混合反馈 4）× 1024 拍 × 4 字节。放普通 RAM（128 KB）。
float s_buf[GIMBAL_TRACE_DEPTH][GIMBAL_TRACE_CHANNEL_NUM];

volatile TraceState s_state = TRACE_RECORDING;
volatile uint16_t s_head = 0U;    // 下一个写入位置
volatile uint16_t s_count = 0U;   // 已存样本数

uint16_t s_dump_pos = 0U;         // 导出游标（相对最旧样本）
uint16_t s_dump_total = 0U;
uint8_t s_quiet_windows = 0U;
uint32_t s_last_cyccnt = 0U;

// 每次主循环调用最多发这么多行：一行约 130 字节 ≈ 11 ms，
// 8 行 ≈ 90 ms，期间 TIM2 的 1 kHz 控制中断照常抢占。
constexpr uint16_t kChunkLines = 8U;

char s_line[GIMBAL_TRACE_CHANNEL_NUM * 16 + 16];

/**
 * @brief 最旧样本的下标
 */
inline uint16_t oldest_index()
{
    if (s_count >= GIMBAL_TRACE_DEPTH)
    {
        return s_head;   // 满环：最旧的就是下一个要写的位置
    }
    return (uint16_t)((s_head + GIMBAL_TRACE_DEPTH - s_count) % GIMBAL_TRACE_DEPTH);
}

/**
 * @brief 往 s_line 里追加一个空格 + 定点数
 */
inline uint16_t append_value(uint16_t length, float value, uint8_t decimals)
{
    if (length > 0U)
    {
        s_line[length++] = ' ';
    }
    length += DR16_Format_Fixed(&s_line[length], value, decimals);
    return length;
}

}  // namespace

/* 函数实现 ----------------------------------------------------------*/

void Gimbal_Trace_Init(void)
{
    // DWT 周期计数器：168 MHz，1 tick ≈ 5.95 ns，用来看拍间隔与抖动。
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    s_state = TRACE_RECORDING;
    s_head = 0U;
    s_count = 0U;
    s_dump_pos = 0U;
    s_dump_total = 0U;
    s_quiet_windows = 0U;
    s_last_cyccnt = 0U;
}

void Gimbal_Trace_Push(float enc_raw, float omega_raw3, float omega_slow,
                       float omega_lsq, float omega_fb, float yaw_target,
                       float yaw_now, float pos_err, float pos_out,
                       float i_cmd, float i_fb, float omega_esc,
                       float imu_yaw_rel, float yaw_fb_used)
{
    if (s_state != TRACE_RECORDING)
    {
        return;
    }

    const uint32_t now = DWT->CYCCNT;
    // 主频 168 MHz → 微秒
    const float tick_us = (float)(now - s_last_cyccnt) / 168.0f;
    s_last_cyccnt = now;

    float *row = s_buf[s_head];
    row[GIMBAL_TRACE_CH_TICK_US]    = tick_us;
    row[GIMBAL_TRACE_CH_ENC_RAW]    = enc_raw;
    row[GIMBAL_TRACE_CH_OMEGA_RAW3] = omega_raw3;
    row[GIMBAL_TRACE_CH_OMEGA_SLOW] = omega_slow;
    row[GIMBAL_TRACE_CH_OMEGA_LSQ]  = omega_lsq;
    row[GIMBAL_TRACE_CH_OMEGA_FB]   = omega_fb;
    row[GIMBAL_TRACE_CH_YAW_TARGET] = yaw_target;
    row[GIMBAL_TRACE_CH_YAW_NOW]    = yaw_now;
    row[GIMBAL_TRACE_CH_POS_ERR]    = pos_err;
    row[GIMBAL_TRACE_CH_POS_OUT]    = pos_out;
    row[GIMBAL_TRACE_CH_I_CMD]      = i_cmd;
    row[GIMBAL_TRACE_CH_I_FB]       = i_fb;
    row[GIMBAL_TRACE_CH_OMEGA_ESC]  = omega_esc;
    // pitch 通道由紧随其后的 pitch 回调 Gimbal_Trace_Push_Pitch 写进同一行；
    // 若该拍 pitch 回调提前返回，写 0 而不是上一拍旧值。
    row[GIMBAL_TRACE_CH_PITCH_TARGET]    = 0.0f;
    row[GIMBAL_TRACE_CH_PITCH_NOW]       = 0.0f;
    row[GIMBAL_TRACE_CH_PITCH_SPEED_FB]  = 0.0f;
    row[GIMBAL_TRACE_CH_PITCH_SPEED_TGT] = 0.0f;
    row[GIMBAL_TRACE_CH_PITCH_I_CMD]     = 0.0f;
    row[GIMBAL_TRACE_CH_PITCH_I_FB]      = 0.0f;
    // 陀螺/混合反馈 4 路：yaw 两路本函数写，pitch 两路由 Push_Pitch 回填；
    // 若该拍 pitch 回调提前返回，保持 0 而不是旧值。
    row[GIMBAL_TRACE_CH_IMU_YAW_REL]     = imu_yaw_rel;
    row[GIMBAL_TRACE_CH_IMU_PITCH_REL]   = 0.0f;
    row[GIMBAL_TRACE_CH_YAW_FB_USED]     = yaw_fb_used;
    row[GIMBAL_TRACE_CH_PITCH_FB_USED]   = 0.0f;

    s_head = (uint16_t)((s_head + 1U) % GIMBAL_TRACE_DEPTH);
    if (s_count < GIMBAL_TRACE_DEPTH)
    {
        ++s_count;
    }
}

void Gimbal_Trace_Push_Pitch(float pitch_target, float pitch_now,
                             float pitch_speed_fb, float pitch_speed_tgt,
                             float pitch_i_cmd, float pitch_i_fb,
                             float imu_pitch_rel, float pitch_fb_used)
{
    if (s_state != TRACE_RECORDING)
    {
        return;
    }
    // yaw 的 Push 刚把 s_head 前移一格，这里回填到同一行。
    const uint16_t last =
        (uint16_t)((s_head + GIMBAL_TRACE_DEPTH - 1U) % GIMBAL_TRACE_DEPTH);
    float *row = s_buf[last];
    row[GIMBAL_TRACE_CH_PITCH_TARGET]    = pitch_target;
    row[GIMBAL_TRACE_CH_PITCH_NOW]       = pitch_now;
    row[GIMBAL_TRACE_CH_PITCH_SPEED_FB]  = pitch_speed_fb;
    row[GIMBAL_TRACE_CH_PITCH_SPEED_TGT] = pitch_speed_tgt;
    row[GIMBAL_TRACE_CH_PITCH_I_CMD]     = pitch_i_cmd;
    row[GIMBAL_TRACE_CH_PITCH_I_FB]      = pitch_i_fb;
    row[GIMBAL_TRACE_CH_IMU_PITCH_REL]   = imu_pitch_rel;
    row[GIMBAL_TRACE_CH_PITCH_FB_USED]   = pitch_fb_used;
}

void Gimbal_Trace_Report_Oscillation(bool detected)
{
    switch (s_state)
    {
    case TRACE_RECORDING:
        // 至少攒够半秒再冻结，否则导出的数据说明不了问题。
        if (detected && (s_count >= (GIMBAL_TRACE_DEPTH / 2U)))
        {
            s_state = TRACE_FROZEN;
        }
        break;

    case TRACE_COOLDOWN:
        // 振荡还在就继续等；连续两个窗口安静才重新武装，避免反复刷屏。
        if (detected)
        {
            s_quiet_windows = 0U;
        }
        else if (++s_quiet_windows >= 2U)
        {
            s_quiet_windows = 0U;
            s_state = TRACE_RECORDING;
        }
        break;

    default:
        break;
    }
}

void Gimbal_Trace_Request_Dump(void)
{
    if (s_state == TRACE_RECORDING)
    {
        if (s_count >= (GIMBAL_TRACE_DEPTH / 8U))
        {
            s_state = TRACE_FROZEN;
        }
    }
    else if (s_state == TRACE_COOLDOWN)
    {
        // 导出刚结束：清空并重新武装，下一拍开始记录（再按一次冻结）。
        s_state = TRACE_RECORDING;
        s_quiet_windows = 0U;
        s_head = 0U;
        s_count = 0U;
    }
}

bool Gimbal_Trace_Service(void)
{
    if (s_state == TRACE_FROZEN)
    {
        s_dump_total = s_count;
        s_dump_pos = 0U;
        s_state = TRACE_DUMPING;

        uint16_t length = 0;
        s_line[length++] = '#';
        s_line[length++] = 'T';
        s_line[length++] = 'R';
        s_line[length++] = 'A';
        s_line[length++] = 'C';
        s_line[length++] = 'E';
        s_line[length++] = '_';
        s_line[length++] = 'B';
        s_line[length++] = 'E';
        s_line[length++] = 'G';
        s_line[length++] = 'I';
        s_line[length++] = 'N';
        length = append_value(length, (float)s_dump_total, 0U);
        s_line[length++] = '\r';
        s_line[length++] = '\n';
        DR16_Send_Raw((const uint8_t *)s_line, length);
        return true;
    }

    if (s_state != TRACE_DUMPING)
    {
        return false;
    }

    const uint16_t start = oldest_index();
    for (uint16_t i = 0U; (i < kChunkLines) && (s_dump_pos < s_dump_total); ++i, ++s_dump_pos)
    {
        const float *row = s_buf[(uint16_t)((start + s_dump_pos) % GIMBAL_TRACE_DEPTH)];

        uint16_t length = 0;
        s_line[length++] = '#';
        s_line[length++] = 'T';
        s_line[length++] = 'R';
        s_line[length++] = 'A';
        s_line[length++] = 'C';
        s_line[length++] = 'E';
        length = append_value(length, row[GIMBAL_TRACE_CH_TICK_US], 1U);
        length = append_value(length, row[GIMBAL_TRACE_CH_ENC_RAW], 0U);
        length = append_value(length, row[GIMBAL_TRACE_CH_OMEGA_RAW3], 4U);
        length = append_value(length, row[GIMBAL_TRACE_CH_OMEGA_SLOW], 4U);
        length = append_value(length, row[GIMBAL_TRACE_CH_OMEGA_LSQ], 4U);
        length = append_value(length, row[GIMBAL_TRACE_CH_OMEGA_FB], 4U);
        length = append_value(length, row[GIMBAL_TRACE_CH_YAW_TARGET], 5U);
        length = append_value(length, row[GIMBAL_TRACE_CH_YAW_NOW], 5U);
        length = append_value(length, row[GIMBAL_TRACE_CH_POS_ERR], 5U);
        length = append_value(length, row[GIMBAL_TRACE_CH_POS_OUT], 4U);
        length = append_value(length, row[GIMBAL_TRACE_CH_I_CMD], 4U);
        length = append_value(length, row[GIMBAL_TRACE_CH_I_FB], 4U);
        length = append_value(length, row[GIMBAL_TRACE_CH_OMEGA_ESC], 4U);
        length = append_value(length, row[GIMBAL_TRACE_CH_PITCH_TARGET], 5U);
        length = append_value(length, row[GIMBAL_TRACE_CH_PITCH_NOW], 5U);
        length = append_value(length, row[GIMBAL_TRACE_CH_PITCH_SPEED_FB], 4U);
        length = append_value(length, row[GIMBAL_TRACE_CH_PITCH_SPEED_TGT], 4U);
        length = append_value(length, row[GIMBAL_TRACE_CH_PITCH_I_CMD], 4U);
        length = append_value(length, row[GIMBAL_TRACE_CH_PITCH_I_FB], 4U);
        length = append_value(length, row[GIMBAL_TRACE_CH_IMU_YAW_REL], 4U);
        length = append_value(length, row[GIMBAL_TRACE_CH_IMU_PITCH_REL], 4U);
        length = append_value(length, row[GIMBAL_TRACE_CH_YAW_FB_USED], 4U);
        length = append_value(length, row[GIMBAL_TRACE_CH_PITCH_FB_USED], 4U);
        s_line[length++] = '\r';
        s_line[length++] = '\n';
        DR16_Send_Raw((const uint8_t *)s_line, length);
    }

    if (s_dump_pos >= s_dump_total)
    {
        uint16_t length = 0;
        s_line[length++] = '#';
        s_line[length++] = 'T';
        s_line[length++] = 'R';
        s_line[length++] = 'A';
        s_line[length++] = 'C';
        s_line[length++] = 'E';
        s_line[length++] = '_';
        s_line[length++] = 'E';
        s_line[length++] = 'N';
        s_line[length++] = 'D';
        s_line[length++] = '\r';
        s_line[length++] = '\n';
        DR16_Send_Raw((const uint8_t *)s_line, length);

        s_state = TRACE_COOLDOWN;
        s_quiet_windows = 0U;
        s_head = 0U;
        s_count = 0U;
        return false;
    }

    return true;
}

#endif /* GIMBAL_TRACE_ENABLE */
