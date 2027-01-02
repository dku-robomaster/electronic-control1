/**
 * @file crt_gimbal_bench_id.cpp
 * @brief 台架系统辨识：1 kHz 抓取 + PRBS 电流激励的实现
 *
 * 状态机（1 kHz Tick 推进）：
 *   IDLE --(X+START，单轴在线自动选轴 / 双轴在线再按 Q 或 E 选轴)--> ARM(100 ms 零电流)
 *        --> RUN(6000 拍 PRBS, 每拍记 3 个 int16) --> STOP(50 ms 零电流)
 *        --> FROZEN --(主循环分片导出)--> DUMPING --> IDLE
 * 任何中止（角度/速度/离线/CAN 停更/再次按键/DR16 掉线）都先 STOP 零电流，
 * 已采样本保留导出（n 可能小于 6000）。
 * 裸电机档（BENCH_ID_LOADED_TEST=0，HOLD_ON_BOOT=1）全程 HOLD 零电流，导出后回
 * HOLD 直到断电；带载档（=1）不 HOLD，导出完成后回到正常控制。
 *
 * 缓冲布局（3 通道 × 6000 拍 × 2 B = 36 KB，放 .ccmram，不依赖初值）：
 *   ch0 = i_cmd 原始电流码值（16384 = 3.0 A）
 *   ch1 = 相对起点的编码器累加计数（8192 = 2π rad）
 *   ch2 = 电调反馈电流码值（16384 = 3.0 A，诊断用）
 */

#include "crt_gimbal_bench_id.h"

#include "2_Device/DR16/dvc_dr16.h"

#if GIMBAL_TRACE_ENABLE

namespace
{

enum BenchState : uint8_t
{
    BENCH_ST_IDLE = 0,
    BENCH_ST_ARM,
    BENCH_ST_RUN,
    BENCH_ST_STOP,
    BENCH_ST_FROZEN,
    BENCH_ST_DUMPING,
    BENCH_ST_HOLD,      // 裸电机安全冻结：零电流、等 X+START、或采完保持
};

static_assert(BENCH_ID_DEPTH <= 65535U, "BENCH_ID_DEPTH 必须能放进 uint16_t");

constexpr float kTwoPi = 6.28318530717958647692f;
constexpr float kCountsPerRad = 8192.0f / kTwoPi;   // 编码器计数 / rad
constexpr float kRadPerCount = kTwoPi / 8192.0f;
constexpr float kCurrentCountsPerA = 16384.0f / 3.0f;

// 36 KB 缓冲本体：放 CCMRAM（64 KB），只写 [0, s_count)，服务在冻结后读取。
// 不写初值、不依赖启动拷贝（链接脚本 .ccmram 没有启动初始化）。
volatile int16_t s_buf[BENCH_ID_DEPTH][3]
    __attribute__((section(".ccmram"), aligned(4)));

volatile uint8_t s_state = BENCH_ST_IDLE;
volatile uint8_t s_axis = BENCH_ID_AXIS_YAW;
volatile uint8_t s_status = BENCH_ID_ST_FULL;
volatile uint16_t s_count = 0U;        // RUN 已记录样本数 = 当前拍下标
volatile int16_t s_cmd_now = 0;        // 本拍输出电流码值
volatile uint16_t s_arm_ticks = 0U;
volatile uint16_t s_stop_ticks = 0U;
volatile uint8_t s_hold_done = 0U;     // HOLD 模式下已采完一次，不再重复触发

// PRBS（x^7 + x^6 + 1，初值 0x7F，与 identify.prbs_bits() 一致）
volatile uint8_t s_prbs_state = 0x7FU;
volatile uint8_t s_prbs_clock = 0U;

// 相对角度零点（RUN 起始时刻的编码器计数）
volatile int32_t s_enc_zero = 0;

// 编码器 8 拍跨度差分测速用的历史环（只存相对计数）
int16_t s_hist[8] = {0};
uint8_t s_hist_idx = 0U;
uint8_t s_hist_count = 0U;

// CAN 反馈计数存活看门狗
volatile uint32_t s_rx_last = 0U;
volatile uint16_t s_rx_stale = 0U;

// 导出状态（仅主循环访问）
uint16_t s_dump_total = 0U;
uint16_t s_dump_pos = 0U;
uint8_t s_dump_axis = BENCH_ID_AXIS_YAW;
uint8_t s_dump_status = BENCH_ID_ST_FULL;

char s_line[128];

inline float abs_float(float v)
{
    return (v < 0.0f) ? -v : v;
}

inline int32_t round_i32(float v)
{
    return (v >= 0.0f) ? (int32_t)(v + 0.5f) : (int32_t)(v - 0.5f);
}

inline int16_t clamp_i16(int32_t v)
{
    if (v > 32767)
    {
        return 32767;
    }
    if (v < -32768)
    {
        return -32768;
    }
    return (int16_t)v;
}

inline void begin_stop(uint8_t status)
{
    s_status = status;
    s_cmd_now = 0;
    s_stop_ticks = 0U;
    s_state = BENCH_ST_STOP;
}

// 按轴取 PRBS 幅值（码值）
inline int16_t prbs_amp_counts(void)
{
    return (s_axis == BENCH_ID_AXIS_PITCH) ? (int16_t)BENCH_ID_PRBS_AMP_PITCH_COUNTS
                                           : (int16_t)BENCH_ID_PRBS_AMP_YAW_COUNTS;
}

// 按轴取 PRBS 换向时钟（ms）
inline uint8_t prbs_clock_ticks(void)
{
    return (s_axis == BENCH_ID_AXIS_PITCH) ? (uint8_t)BENCH_ID_PRBS_CLOCK_PITCH_TICKS
                                           : (uint8_t)BENCH_ID_PRBS_CLOCK_YAW_TICKS;
}

// 推一位 PRBS 并更新本拍电流码值
inline void prbs_step(void)
{
    const uint8_t b = (uint8_t)(((s_prbs_state >> 6) ^ (s_prbs_state >> 5)) & 0x01U);
    s_prbs_state = (uint8_t)(((s_prbs_state << 1) | b) & 0x7FU);
    const int16_t amp = prbs_amp_counts();
    s_cmd_now = (b != 0U) ? amp : (int16_t)(-amp);
}

// ── 文本格式化（不用 printf %f / %d，自己拼；导出都在主循环） ─────────
inline void line_str(uint16_t &len, const char *s)
{
    while (*s != '\0')
    {
        s_line[len++] = *s++;
    }
}

inline void line_uint(uint16_t &len, uint32_t v)
{
    char tmp[10];
    uint8_t n = 0U;
    do
    {
        tmp[n++] = (char)('0' + (v % 10U));
        v /= 10U;
    } while (v != 0U);
    while (n > 0U)
    {
        s_line[len++] = tmp[--n];
    }
}

// 按小端字节序输出 16 位值为 4 个 hex 字符（低字节在前）
inline void line_hex16(uint16_t &len, int16_t value)
{
    static const char kHex[] = "0123456789abcdef";
    const uint16_t u = (uint16_t)value;
    const uint8_t b0 = (uint8_t)(u & 0xFFU);
    const uint8_t b1 = (uint8_t)(u >> 8);
    s_line[len++] = kHex[(b0 >> 4) & 0x0FU];
    s_line[len++] = kHex[b0 & 0x0FU];
    s_line[len++] = kHex[(b1 >> 4) & 0x0FU];
    s_line[len++] = kHex[b1 & 0x0FU];
}

}  // namespace

void Bench_ID_Init(void)
{
#if BENCH_ID_HOLD_ON_BOOT
    s_state = BENCH_ST_HOLD;
#else
    s_state = BENCH_ST_IDLE;
#endif
    s_hold_done = 0U;
    s_axis = BENCH_ID_AXIS_YAW;
    s_status = BENCH_ID_ST_FULL;
    s_count = 0U;
    s_cmd_now = 0;
    s_arm_ticks = 0U;
    s_stop_ticks = 0U;
    s_prbs_state = 0x7FU;
    s_prbs_clock = 0U;
    s_enc_zero = 0;
    s_hist_idx = 0U;
    s_hist_count = 0U;
    s_rx_last = 0U;
    s_rx_stale = 0U;
    s_dump_total = 0U;
    s_dump_pos = 0U;
    s_dump_axis = BENCH_ID_AXIS_YAW;
    s_dump_status = BENCH_ID_ST_FULL;
}

void Bench_ID_Poll(uint8_t combo_pressed, uint8_t link_ok,
                   uint8_t yaw_eligible, uint8_t pitch_eligible,
                   uint8_t sel_yaw_axis, uint8_t sel_pitch_axis)
{
    // 按住只触发一次；松开后重新武装。
    static uint8_t s_combo_latched = 0U;
    if (combo_pressed == 0U)
    {
        s_combo_latched = 0U;
    }
    const bool edge = (combo_pressed != 0U) && (s_combo_latched == 0U);
    if (edge)
    {
        s_combo_latched = 1U;
    }

    const uint8_t st = s_state;
    if (st == BENCH_ST_HOLD)
    {
        if (s_hold_done != 0U)
        {
            return;   // 采完保持零电流，直到断电重启
        }
    }
    if ((st == BENCH_ST_IDLE) || (st == BENCH_ST_HOLD))
    {
        if (!edge || (link_ok == 0U))
        {
            return;
        }
        const bool y = (yaw_eligible != 0U);
        const bool p = (pitch_eligible != 0U);
        uint8_t axis = BENCH_ID_AXIS_YAW;
        if (y && p)
        {
            // 双轴在线（整车/装机械）：必须 Q/E 恰好按一个选轴，否则忽略，防误触发。
            const bool q = (sel_yaw_axis != 0U);
            const bool e = (sel_pitch_axis != 0U);
            if (q == e)
            {
                return;
            }
            axis = q ? BENCH_ID_AXIS_YAW : BENCH_ID_AXIS_PITCH;
        }
        else if (y != p)
        {
            // 单轴在线（裸电机台架）：自动选在线的轴，无需 Q/E。
            axis = y ? BENCH_ID_AXIS_YAW : BENCH_ID_AXIS_PITCH;
        }
        else
        {
            return;   // 都不在线
        }
        s_axis = axis;
        s_status = BENCH_ID_ST_FULL;
        s_count = 0U;
        s_cmd_now = 0;
        s_arm_ticks = 0U;
        s_stop_ticks = 0U;
        s_prbs_state = 0x7FU;
        s_prbs_clock = 0U;
        s_hist_idx = 0U;
        s_hist_count = 0U;
        s_rx_last = 0U;
        s_rx_stale = 0U;
        s_state = BENCH_ST_ARM;
        return;
    }

    // 只有激励进行中（ARM/RUN）才接受中止；STOP 已经在零电流收尾，
    // 不再改写状态码（避免把已采满的 FULL 覆盖成 USER）。
    if ((st == BENCH_ST_ARM) || (st == BENCH_ST_RUN))
    {
        if (link_ok == 0U)
        {
            begin_stop(BENCH_ID_ST_LINK);
        }
        else if (edge)
        {
            begin_stop(BENCH_ID_ST_USER);
        }
    }
}

bool Bench_ID_Busy(void)
{
    const uint8_t st = s_state;
    return (st == BENCH_ST_ARM) || (st == BENCH_ST_RUN) || (st == BENCH_ST_STOP);
}

bool Bench_ID_Hold(void)
{
    const uint8_t st = s_state;
    if (st == BENCH_ST_HOLD)
    {
        return true;
    }
#if BENCH_ID_HOLD_ON_BOOT
    // 采完冻结期间也保持零电流（导出 6000 行期间正常控制不接管）
    if ((st == BENCH_ST_FROZEN) || (st == BENCH_ST_DUMPING))
    {
        return true;
    }
#endif
    return false;
}

bool Bench_ID_Driven(uint8_t axis)
{
    if (axis > BENCH_ID_AXIS_PITCH)
    {
        return false;
    }
    const uint8_t st = s_state;
    if (st == BENCH_ST_HOLD)
    {
        // HOLD 里两轴都零电流，避免未接/已接电机的普通闭环自己跑起来
        return true;
    }
#if BENCH_ID_HOLD_ON_BOOT
    if ((st == BENCH_ST_FROZEN) || (st == BENCH_ST_DUMPING))
    {
        return true;
    }
#endif
    return ((st == BENCH_ST_ARM) || (st == BENCH_ST_RUN) || (st == BENCH_ST_STOP)) &&
           (s_axis == axis);
}

int16_t Bench_ID_Current_Counts(uint8_t axis)
{
    if (!Bench_ID_Driven(axis))
    {
        return 0;
    }
    const uint8_t st = s_state;
    if ((st == BENCH_ST_HOLD) || (st == BENCH_ST_FROZEN) || (st == BENCH_ST_DUMPING))
    {
        return 0;
    }
    return s_cmd_now;
}

void Bench_ID_Tick(const Struct_Bench_ID_Input *in)
{
    if (in == nullptr)
    {
        return;
    }

    const uint8_t st = s_state;
    if ((st == BENCH_ST_IDLE) || (st == BENCH_ST_FROZEN) ||
        (st == BENCH_ST_DUMPING) || (st == BENCH_ST_HOLD))
    {
        return;
    }

    const uint8_t axis = s_axis;
    if (axis > BENCH_ID_AXIS_PITCH)
    {
        begin_stop(BENCH_ID_ST_MOTOR);
        return;
    }

    if (st == BENCH_ST_STOP)
    {
        s_cmd_now = 0;
        if (s_stop_ticks < 0xFFFFU)
        {
            ++s_stop_ticks;
        }
        if (s_stop_ticks >= BENCH_ID_STOP_TICKS)
        {
            s_state = BENCH_ST_FROZEN;
        }
        return;
    }

    // ARM / RUN 共同看门狗：电机在线 + CAN 反馈仍在更新。
    if (in->Online[axis] == 0U)
    {
        begin_stop(BENCH_ID_ST_MOTOR);
        return;
    }
    if (in->Rx_Count[axis] != s_rx_last)
    {
        s_rx_last = in->Rx_Count[axis];
        s_rx_stale = 0U;
    }
    else if (s_rx_stale < 0xFFFFU)
    {
        ++s_rx_stale;
    }
    if (s_rx_stale > BENCH_ID_RX_STALE_TICKS)
    {
        begin_stop(BENCH_ID_ST_NO_RX);
        return;
    }

    const int32_t enc_now = round_i32(in->Angle_Rad[axis] * kCountsPerRad);

    if (st == BENCH_ST_ARM)
    {
        s_cmd_now = 0;
        if (s_arm_ticks < BENCH_ID_ARM_TICKS)
        {
            ++s_arm_ticks;
            return;   // 前 100 拍保持零电流
        }
        // ARM 结束：以当前角为零点，立即进入 RUN 并施加第 0 位。
        s_enc_zero = enc_now;
        s_count = 0U;
        s_prbs_state = 0x7FU;
        s_prbs_clock = 0U;
        s_hist_idx = 0U;
        s_hist_count = 0U;
        prbs_step();
        s_state = BENCH_ST_RUN;
    }
    else   // BENCH_ST_RUN
    {
        if (s_count >= BENCH_ID_DEPTH)
        {
            // 采满：下一拍起零电流收尾（本拍不输出 PRBS）。
            begin_stop(BENCH_ID_ST_FULL);
            return;
        }
        ++s_prbs_clock;
        if (s_prbs_clock >= prbs_clock_ticks())
        {
            s_prbs_clock = 0U;
            prbs_step();
        }
    }

    // ── RUN：安全看门狗 + 记录 ─────────────────────────────────────
    const int32_t enc_rel32 = enc_now - s_enc_zero;
    const float theta_rel = (float)enc_rel32 * kRadPerCount;

    float enc_w = 0.0f;
    if (s_hist_count >= 8U)
    {
        // s_hist[s_hist_idx] 是 8 拍前写入的样本（更新前）。
        enc_w = (float)((int16_t)enc_rel32 - s_hist[s_hist_idx]) * kRadPerCount * 125.0f;
    }

    if (abs_float(theta_rel) > BENCH_ID_ANGLE_LIMIT_RAD)
    {
        begin_stop(BENCH_ID_ST_ANGLE);
        return;
    }
    if ((abs_float(in->Esc_Omega[axis]) > BENCH_ID_OMEGA_LIMIT_RAD_S) ||
        (abs_float(enc_w) > BENCH_ID_OMEGA_LIMIT_RAD_S))
    {
        begin_stop(BENCH_ID_ST_OMEGA);
        return;
    }

    const int16_t enc16 = clamp_i16(enc_rel32);
    const int16_t ifb16 = clamp_i16(round_i32(in->I_Fb_A[axis] * kCurrentCountsPerA));

    s_buf[s_count][0] = s_cmd_now;
    s_buf[s_count][1] = enc16;
    s_buf[s_count][2] = ifb16;
    ++s_count;

    s_hist[s_hist_idx] = enc16;
    s_hist_idx = (uint8_t)((s_hist_idx + 1U) & 0x07U);
    if (s_hist_count < 8U)
    {
        ++s_hist_count;
    }
}

bool Bench_ID_Service(void)
{
    if (s_state == BENCH_ST_FROZEN)
    {
        s_dump_total = s_count;
        s_dump_pos = 0U;
        s_dump_axis = s_axis;
        s_dump_status = s_status;
        s_state = BENCH_ST_DUMPING;

        uint16_t len = 0U;
        line_str(len, "#TRACE_BENCH_BEGIN v=1 axis=");
        line_uint(len, (uint32_t)s_dump_axis);
        line_str(len, " n=");
        line_uint(len, (uint32_t)s_dump_total);
        line_str(len, " st=");
        line_uint(len, (uint32_t)s_dump_status);
        line_str(len, " amp=");
        line_uint(len, (uint32_t)((s_dump_axis == BENCH_ID_AXIS_PITCH)
                                      ? BENCH_ID_PRBS_AMP_PITCH_COUNTS
                                      : BENCH_ID_PRBS_AMP_YAW_COUNTS));
        line_str(len, " clk=");
        line_uint(len, (uint32_t)((s_dump_axis == BENCH_ID_AXIS_PITCH)
                                      ? BENCH_ID_PRBS_CLOCK_PITCH_TICKS
                                      : BENCH_ID_PRBS_CLOCK_YAW_TICKS));
        line_str(len, " depth=");
        line_uint(len, (uint32_t)BENCH_ID_DEPTH);
        line_str(len, " prof=");
        line_uint(len, (uint32_t)BENCH_ID_LOADED_TEST);
        line_str(len, "\r\n");
        DR16_Send_Raw((const uint8_t *)s_line, len);
        return true;
    }

    if (s_state != BENCH_ST_DUMPING)
    {
        return false;
    }

    // 每次主循环最多发 16 行（16 × 27 B ≈ 37.5 ms @115200），期间 TIM2 控制中断照常抢占。
    uint8_t lines = 0U;
    while ((lines < 16U) && (s_dump_pos < s_dump_total))
    {
        const uint16_t idx = s_dump_pos;
        const int16_t v0 = s_buf[idx][0];
        const int16_t v1 = s_buf[idx][1];
        const int16_t v2 = s_buf[idx][2];

        uint16_t len = 0U;
        line_str(len, "#TRACE_BENCH ");
        line_hex16(len, v0);
        line_hex16(len, v1);
        line_hex16(len, v2);
        line_str(len, "\r\n");
        DR16_Send_Raw((const uint8_t *)s_line, len);

        ++s_dump_pos;
        ++lines;
    }

    if (s_dump_pos >= s_dump_total)
    {
        uint16_t len = 0U;
        line_str(len, "#TRACE_END_BENCH\r\n");
        DR16_Send_Raw((const uint8_t *)s_line, len);
#if BENCH_ID_HOLD_ON_BOOT
        s_hold_done = 1U;
        s_state = BENCH_ST_HOLD;
#else
        s_state = BENCH_ST_IDLE;
#endif
        return false;
    }

    return true;
}

#endif /* GIMBAL_TRACE_ENABLE */
