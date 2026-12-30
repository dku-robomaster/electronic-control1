/**
 * @file dvc_manifold.h
 * @author yssickjgd (1345578933@qq.com)   原始 Manifold 驱动
 * @brief 视觉链路桥接：Jetson ↔ C 板
 * @version 2.4
 * @date 2023-08-29 0.1 23赛季定稿
 * @date 2024-01-18 1.1 新协议
 * @date 2024-07-11 1.2 新协议
 * @date 2026-11-13 2.0 换成视觉框架 protocol.yaml 的帧格式
 * @date 2026-12-24 2.1 传输层从 UART 换到 CAN1（A5 帧按 7 字节分片）
 * @date 2026-12-29 2.2 同步协议 VER 7：ec_to_vision 改为 32 字节 / 整帧 39 字节 / 6 片
 * @date 2026-12-29 2.3 assist_to_ec 升 VER 3：末尾加 will_hit（整帧 61 字节 / 9 片）
 * @date 2026-12-30 2.4 同步协议 VER 8：ec_to_vision 末尾加 self_color（33 字节 / 整帧 40 字节 / 6 片）
 *
 * @copyright USTC-RoboWalker (c) 2023-2024
 *
 */

/**
 * @brief 2.1 相对 2.0 的变化（重要，先读这段）
 *
 * 1) **传输层：UART → CAN1**（Manifold 不再占用任何 UART；USART1 仍归 DR16 手柄/遥测）
 *    A5 帧本身的格式（SOF/CMD/VER/LEN/PAYLOAD/CRC16，见 dvc_manifold_proto.h）
 *    **一个字节都没变**，还是协议唯一真相。变的只是把它装进 CAN：
 *
 *    CAN 经典数据帧一帧只有 8 字节，装不下 42~61 字节的 A5 帧，所以分片：
 *      标准数据帧，11 位 ID，DLC = 8，1 Mbps（和 CAN1 上电机一致）
 *
 *      ID 0x310  Jetson → C 板   cmd 1 vision_to_ec（整帧 42 B → 6 片）
 *                                cmd 3 assist_to_ec（整帧 61 B → 9 片）
 *      ID 0x311  C 板 → Jetson   cmd 2 ec_to_vision（整帧 40 B → 6 片）
 *
 *      Data[0]    = 分片序号 idx（每个 A5 帧都从 0 开始，逐片 +1）
 *      Data[1..7] = A5 帧字节流的第 7*idx .. 7*idx+6 字节
 *      最后一帧 Data[1..7] 里多出来的字节补 0，接收端按 A5 帧长度只取有效字节
 *
 *    接收：idx==0 清掉任何未拼完的残帧重新开始；idx 必须严格连续，否则丢弃
 *          当前拼帧直到下一个 idx==0；拼满后校验 LEN 与 CRC16，再交给 Handle_Frame。
 *    发送：C 板每 Tx_Interval_Ms（默认 20 ms）编一帧 cmd 2，按片发；只在 CAN1
 *          三个发送邮箱全空时才入队下一片 —— 邮箱要留给 0x1FF / 0x2FE 两个
 *          电机命令帧，视觉分片不能占着邮箱把它们挡掉（见 Can_Tx_Pump 注释）。
 *
 * 2) **分片 ID 取得比电机命令还大（0x310/0x311 > 0x2FE）是有意的**
 *    CAN 按 ID 数值仲裁，数值越小优先级越高。CAN1 上已有 0x1FF（发射机构命令）、
 *    0x2FE（云台命令）和 0x205~0x20A 反馈；视觉分片必须在 0x2FE 之后，
 *    否则它会抢在云台命令前面上总线（曾经的 Fix40 问题）。
 *    代价是视觉分片在总线拥挤时会让路，链路的实时性靠 20 ms 周期 + 分片重试兜底。
 *
 * 3) **上层接口没变**：Get_Vision_* / Set_* 全部保持原样；
 *    ita_robot.cpp 只改 Init 参数（&huart6 → &hcan1）。
 */

/**
 * @brief 2.4 相对 2.3 的变化（2026-12-30，protocol.yaml meta v8）
 *
 * ec_to_vision 升到 VER 8，末尾追加 self_color（u8，偏移 +32）：
 *   0 = 红方（上电默认），1 = 蓝方，含义是 C 板当前我方阵营。
 *   固定区 32 B → 33 B，整帧 39 B → 40 B，CAN 分片仍是 6 片
 *   （40 = 5×7 + 5，最后一帧 Data[1..5] 有效、Data[6..7] 补 0）。
 *   由 ita_robot.cpp 的手柄 Y 键短按红↔蓝切换 Manifold_Self_Color，
 *   Manifold_Data_Update() 每拍调 Set_Self_Color() 写入，TIM_10ms_Send 编帧自动带上。
 */

/**
 * @brief 2.3 相对 2.2 的变化（2026-12-29，protocol.yaml meta v7）
 *
 * assist_to_ec 升到 VER 3，末尾追加 will_hit（u8，偏移 +53）：
 *   1 = Jetson 判定“按当前实际云台姿态，此刻开火会命中”；
 *   0 = 不会命中 / 无目标 / 数据过期。
 * 固定区 53 B → 54 B，整帧 60 B → 61 B，CAN 分片仍是 9 片
 * （61 = 8×7 + 5，最后一帧 Data[1..5] 有效、Data[6..7] 补 0）。
 * 新读取接口：Get_Assist_Will_Hit()。
 */

/**
 * @brief 2.2 相对 2.1 的变化（2026-12-29，protocol.yaml meta v6）
 *
 * 1) **ec_to_vision 升到 VER 7**（重新跑 gen_c_header.py 生成，不要手改生成文件）
 *      固定区 40 B → 32 B，整帧 47 B → 39 B，CAN 分片 7 片 → 6 片。
 *      字段：v0 / dial_ready / mode / shoot_count / gun_yaw_deg / gun_pitch_deg /
 *            ts_ms / cam_vx / cam_vy / cam_vz。
 *      · chassis_yaw_rate_deg_s、friction_omega_rad_s 已从协议删除，
 *        Set_Chassis_Yaw_Rate() / Set_Friction_Omega() 退化成只存值、不发送；
 *      · chassis_vx/vy/vz 改名 cam_vx/vy/vz，写接口改为 Set_Cam_Velocity_X/Y/Z()，
 *        旧名 Set_Chassis_Velocity_X/Y/Z() 保留为转调别名；
 *      · v0 由裁判系统 0x0207 的弹丸初速经 Set_Bullet_Speed() 填入，没有有效值时填 0。
 * 2) **在线判定只看 cmd1（vision_to_ec）**：assist_to_ec 只是给操作手的提示帧，
 *    不能把“视觉在线”保活；cmd1 超过 1 秒没来就 DISABLE，云台退出视觉接管。
 */

/**
 * @brief 2.0 相对 1.2 的变化（重要，先读这段）
 *
 * 1) **线上格式整个换掉了**
 *    旧：0xCDAB 帧头 + 12 字节定长载荷，无校验。
 *    新：SOF(0xA5) | CMD | VER | LEN(u16 LE) | PAYLOAD | CRC16(CCITT-FALSE)
 *    —— 和 Jetson 端 `jetson/config/protocol.yaml` 逐字节一致。
 *
 * 2) **方向反过来了**
 *    旧：视觉给"角度增量"，电控给"敌方颜色/优先级/底盘速度"。
 *    新：视觉给"云台绝对角指令 + 目标信息"（cmd 1），电控给"弹速/热量/拨弹/
 *        真实云台角"（cmd 2），另外视觉还发一路"给操作手的标记坐标"（cmd 3）。
 *
 * 3) **字段表不再手写**
 *    字段表在 `dvc_manifold_proto.h`，那个文件由
 *    `视觉框架/tools/gen_c_header.py` 从 protocol.yaml 生成。
 *    加字段 = 改 yaml + 跑一次生成器，C 板代码一行都不用动。
 *
 * 4) **旧接口保留但语义变了**，见下面 @deprecated 注释。
 *    上层（ita_robot.cpp）不用改就能编译，但云台那部分迟早要按新语义重写。
 *
 * @brief 坐标定义
 * 前x左y上z, 右手系决定旋转, ypr旋转顺序
 */

#ifndef DVC_MANIFOLD_H
#define DVC_MANIFOLD_H

/* Includes ------------------------------------------------------------------*/

#include "1_Middleware/1_Driver/Math/drv_math.h"
#include "1_Middleware/1_Driver/CAN/drv_can.h"
#include "dvc_manifold_proto.h"

/* Exported macros -----------------------------------------------------------*/

/**
 * @brief CAN1 上视觉链路的两个标准帧 ID（分片传输，见文件头 2.1 说明）
 *
 * 取 0x310 / 0x311：比 CAN1 上所有电机帧（0x1FF / 0x205~0x20A / 0x2FE）都大，
 * 仲裁优先级最低，总线上忙时视觉流量让路给电机命令与反馈。
 * 不要改回 0x210/0x211 —— 那两个 ID 小于 0x2FE，会抢在云台命令前面上总线。
 */
#define MANIFOLD_CAN_ID_VISION_TO_EC 0x310U
#define MANIFOLD_CAN_ID_EC_TO_VISION 0x311U

/* CAN 经典数据帧固定 8 字节：Data[0] = 分片序号，Data[1..7] = 7 字节 A5 帧数据 */
#define MANIFOLD_CAN_FRAME_BYTES 8U
#define MANIFOLD_CAN_FRAG_BYTES  7U

/**
 * @brief 传输层说明（2026-12-24 起：CAN1；不再占用 UART，USART1 归 DR16）
 *
 * 硬件：Jetson（CAN 接口 / USB-CAN 适配器）↔ C 板 CAN1（PD0 RX / PD1 TX，1 Mbps）。
 *   CAN1 同时挂发射机构（0x205~0x207，命令 0x1FF）与云台 Pitch（0x20A，命令 0x2FE）；
 *   视觉分片走 0x310 / 0x311，仲裁优先级低于全部电机帧。
 *
 * main.cpp 里对应：
 *     CAN_Init(&hcan1, CAN_Booster_Pitch_Call_Back);
 *     CAN_Booster_Pitch_Call_Back() 的 case 0x310 → robot.Manifold.CAN_RxCpltCallback()
 *     ita_robot.cpp: Manifold.Init(&hcan1);
 *
 * 接线与分片细节见同目录 README.md。
 */

/**
 * @brief 拼帧缓冲区大小（字节）
 *
 * CAN 分片拼帧用：一次只拼一帧 A5 帧，最大合法帧 = 5(帧头) + 256(最大载荷) + 2(CRC)。
 * 512 字节留足余量。与 UART 时代的跨空闲中断拼半帧不同，分片是帧对齐的，
 * 这个缓冲里不会再出现"两帧挤在一起"的情况。
 */
#define MANIFOLD_RX_BUFFER_SIZE 512

/* 缓冲必须放得下一个"最大合法帧"，否则那种帧永远拼不齐
 * （RM_PROTO_MAX_PAYLOAD 在 dvc_manifold_proto.h 里，加帧加字段时它可能会变大） */
static_assert(MANIFOLD_RX_BUFFER_SIZE >= RM_PROTO_MAX_PAYLOAD + 7,
              "MANIFOLD_RX_BUFFER_SIZE 太小，放不下最大合法帧（帧头 5 + 载荷 + CRC 2）");

/* Exported types ------------------------------------------------------------*/

/**
 * @brief 视觉Manifold状态
 *
 */
enum Enum_Manifold_Status
{
    Manifold_Status_DISABLE = 0,
    Manifold_Status_ENABLE,
};

/**
 * @brief 我方阵营（历史名 Enemy_Color；0=红方 1=蓝方，与 ec_to_vision.self_color 数值一致）
 *
 * VER 8 起我方阵营重新上报：Manifold_Self_Color 默认 Manifold_Enemy_Color_RED(0)，
 * 手柄 Y 键短按在红↔蓝之间切换，Manifold_Data_Update() 调 Set_Self_Color() 写入
 * Ec_Data.self_color 并随 cmd 2 发出，视觉只处理敌方=相反颜色的目标。
 * ⚠ Set_Enemy_Color()/Get_Enemy_Color() 是旧接口的本地存值，不影响 self_color。
 */
enum Enum_Manifold_Enemy_Color : uint8_t
{
    Manifold_Enemy_Color_RED = 0,
    Manifold_Enemy_Color_BLUE,
};

/**
 * @brief 敌方机器人ID
 *
 * @deprecated 保留给旧上层代码用。新的原始值用 Get_Vision_Target_ID()（1~7，255=无）。
 */
enum Enum_Manifold_Enemy_ID : uint8_t
{
    Manifold_Enemy_ID_NONE_0 = 0,
    Manifold_Enemy_ID_HERO_1,
    Manifold_Enemy_ID_ENGINEER_2,
    Manifold_Enemy_ID_INFANTRY_3,
    Manifold_Enemy_ID_INFANTRY_4,
    Manifold_Enemy_ID_INFANTRY_5,
    Manifold_Enemy_ID_SENTRY_7,
    Manifold_Enemy_ID_OUTPOST,
    Manifold_Enemy_ID_RUNE,
    Manifold_Enemy_ID_UNKNOWN,
};

/**
 * @brief 自瞄算法优先级
 *
 * @deprecated 新协议里没有这个字段。Set_Aiming_Priority() 保留但不发送。
 */
enum Enum_Manifold_Aiming_Priority : uint8_t
{
    Manifold_Aiming_Priority_ARMOR = 0,
    Manifold_Aiming_Priority_RUNE,
};

/**
 * @brief 视觉输出模式（位置环 / 速度环）
 *
 * ⚠ **这个必须和 Jetson 端 rm_config.yaml 的 transport.ec.output_mode 一致**，
 *   不一致的话 C 板会拿错那一组数去驱动云台。
 *
 * Jetson 端在 position 模式下发 yaw_deg/pitch_deg（角速度那组填 0），
 * 在 velocity 模式下发 yaw_rate_deg_s/pitch_rate_deg_s（角度那组填 0）。
 */
enum Enum_Manifold_Output_Mode : uint8_t
{
    Manifold_Output_Mode_POSITION = 0,   /**< 用 yaw_deg / pitch_deg */
    Manifold_Output_Mode_VELOCITY = 1,   /**< 用 yaw_rate_deg_s / pitch_rate_deg_s */
};

/**
 * @brief Specialized, 单独自瞄接口
 *
 */
class Class_Manifold
{
public:
    /**
     * @brief 初始化
     *
     * @param __hcan 绑定的 CAN 句柄（CAN1：&hcan1）
     */
    void Init(CAN_HandleTypeDef *__hcan);

    /* ───────────────────────────────────────────────────────────────────
     *  链路状态与统计
     * ─────────────────────────────────────────────────────────────────── */

    /**
     * @brief 获取视觉链路在线状态（1 秒内收到过有效 cmd1 帧 = 在线）
     *
     * 只统计 cmd1 vision_to_ec（云台指令 + 目标信息）。cmd3 assist_to_ec 不参与判活。
     */
    inline Enum_Manifold_Status Get_Status();

    /**
     * @brief 收到过的有效帧总数
     */
    inline uint32_t Get_Rx_Frame_Count();

    /**
     * @brief 发出去的帧总数
     */
    inline uint32_t Get_Tx_Frame_Count();

    /**
     * @brief CRC 校验失败的帧数（链路质量的第一指标）
     */
    inline uint32_t Get_Crc_Error_Count();

    /**
     * @brief 重同步次数（发现垃圾字节、挪位置重新找帧头的次数）
     */
    inline uint32_t Get_Resync_Count();

    /**
     * @brief 视觉帧丢包数（按 seq 跳变统计）
     */
    inline uint32_t Get_Lost_Frame_Count();

    /**
     * @brief 载荷长度和预期不符的次数
     *
     * 比预期短 → 字段不全，这一帧被丢掉（对方可能是旧版本）
     * 比预期长 → 对方是更新版本（字段加在末尾），多出来的已忽略
     *
     * ⚠ 这个数不为 0 就说明**两边的协议文件没同步**，
     *   或者对方改了字段宽度（那种情况 CRC 照样通过，但字段会错位）。
     */
    inline uint32_t Get_Length_Mismatch_Count();

    /**
     * @brief 因为上一帧还没发完（总线太挤 / 邮箱一直被占）而丢掉整帧的次数
     *
     * 正常应该一直是 0。一直涨说明 CAN1 太挤，20 ms 内连 6 片都推不完。
     */
    inline uint32_t Get_Tx_Skipped_Count();

    /**
     * @brief CAN 分片/拼帧错误次数（分片序号不连续、残帧、帧头/长度非法、DLC 不对）
     */
    inline uint32_t Get_Can_Frag_Error_Count();

    /**
     * @brief 最近一次收到有效帧的时刻（HAL tick，毫秒）
     */
    inline uint32_t Get_Last_Rx_Tick();

    /**
     * @brief 设置发送周期（毫秒）。默认 20 ms（50 Hz）。
     *
     * @param __ms 周期，0 = 不发送
     */
    inline void Set_Tx_Interval_Ms(uint16_t __ms);

    /**
     * @brief 获取发送周期（毫秒）
     */
    inline uint16_t Get_Tx_Interval_Ms();

    /* ───────────────────────────────────────────────────────────────────
     *  视觉 → 电控（cmd 1，vision_to_ec）
     *
     *  ⚠ 角度单位是**度**，不是弧度。视觉内部算弧度，发帧前乘 57.29578。
     *    这条踩过坑：按弧度理解的话云台会疯狂空转。
     * ─────────────────────────────────────────────────────────────────── */

    /**
     * @brief 云台偏航指令（度，右为正）
     */
    inline float Get_Vision_Yaw_Command();

    /**
     * @brief 云台俯仰指令（度，上为正）
     */
    inline float Get_Vision_Pitch_Command();

    /**
     * @brief 云台偏航角速度指令（度/秒）—— 只在速度环模式下有意义
     */
    inline float Get_Vision_Yaw_Rate_Command();

    /**
     * @brief 云台俯仰角速度指令（度/秒）—— 只在速度环模式下有意义
     */
    inline float Get_Vision_Pitch_Rate_Command();

    /**
     * @brief 到目标板心的水平距离（米）
     */
    inline float Get_Vision_Target_Distance();

    /**
     * @brief 目标绕竖直轴的角速度估计（度/秒，EKF 出的）
     *
     * 电控可以用它判"是不是小陀螺"，决定要不要进反陀螺射击。
     */
    inline float Get_Vision_Target_Omega();

    /**
     * @brief 视觉是否认为有有效目标（1 = 有）
     *
     * ⚠ 别无条件信它 —— 电控侧自己也要校验（距离是否合理、角度是否跳变）。
     */
    inline uint8_t Get_Vision_Target_Valid();

    /**
     * @brief 视觉建议的档位（0=MANUAL 1=ASSIST 2=AUTO）
     *
     * 这只是建议，实际档位由电控/操作手决定。
     */
    inline uint8_t Get_Vision_Mode();

    /**
     * @brief 目标装甲板编号（1~7，255 = 无目标）
     *
     * ⚠ 这是**装甲板编号**，不是裁判系统的机器人 ID：
     *     1~5 = 数字板，6 = 大装甲 BO，7 = 小装甲 BS。
     *   要机器人 ID（1=英雄 2=工程 3/4/5=步兵 7=哨兵）请用裁判系统那边。
     */
    inline uint8_t Get_Vision_Target_ID();

    /**
     * @brief 状态位：bit0 = 灰板（阵亡机器人）/ bit1 = 疑似小陀螺 / bit2 = 相机自运动未补偿
     *
     * 2026-11-20：**暂不参与任何决策**，只保留数据。等裁判系统到位后，把这几位移进
     * 官方 0x0310 帧发送给操作手端（同一个出口顺带把 fire_ready 也送过去）。
     * 现在的状态是"收下来，别扔，也别拿它做判断"。
     */
    inline uint8_t Get_Vision_Target_Flags();

    /**
     * @brief 视觉对"这一枪有没有把握"的**提示**（1 = 有，0 = 没把握）
     *
     * 条件由视觉那边算：有目标、距离在 1.2~7 m、目标转速收敛到可预测、不是纯外推帧。
     *
     * ⚠ **这不是许可，C 板不拿它裁决开火。** 2026-11-20 起明确：
     *   开火只由扳机（右拨杆 / 鼠标左键）、自瞄空闲状态、摩擦轮与拨弹状态决定，
     *   跟这个字段无关。理由是视觉看不到热量和卡弹，让它参与裁决只会多一个误判源。
     *
     * 它的用处是**给操作手看**：以后由 C 板包进官方 0x0310 帧，经图传链路送到
     * 操作手端，操作手屏幕上显示"视觉：可打 / 别打"。PC 端已经在 debug 帧里能看到。
     *
     * ⚠ 也别无条件相信它 —— 视觉掉线时这几位是上一帧的残留，
     *   配合 Get_Status() 一起判。
     */
    inline uint8_t Get_Vision_Fire_Ready();

    /**
     * @brief 视觉帧序号（每帧 +1，回绕）
     */
    inline uint16_t Get_Vision_Seq();

    /**
     * @brief 视觉侧时间戳（毫秒，单调时钟）
     */
    inline uint32_t Get_Vision_Timestamp();

    /**
     * @brief 最近一次收到 cmd 1 的时刻（HAL tick，毫秒）
     */
    inline uint32_t Get_Vision_Last_Tick();

    /**
     * @brief 取一份视觉指令的快照（在关中断的短临界区里整体拷贝）
     *
     * @param out 输出结构体
     *
     * @note 视觉帧是在 CAN 接收中断里写的，主循环直接读结构体成员有可能读到
     *       "新的 yaw + 旧的 pitch"这种**撕裂**的一帧。
     *       要一组自洽的数据就用这个 —— 拷贝只有 35 字节，临界区极短。
     */
    inline void Get_Vision_Snapshot(Struct_RM_VisionToEc *out);

    /**
     * @brief 收到的 cmd 1 的协议版本号
     *
     * 跟 Jetson 端 protocol.yaml 里那一帧的 ver 对比，
     * 不一致说明两边协议文件没同步（字段会错位）。
     */
    inline uint8_t Get_Vision_Version();

    /**
     * @brief 收到的 cmd 3 的协议版本号
     */
    inline uint8_t Get_Assist_Version();

    /* ───────────────────────────────────────────────────────────────────
     *  操作手提示（cmd 3，assist_to_ec）
     *
     *  这一路是给"操作手端自定义终端程序"用的：像素坐标 + 数字，
     *  C 板之后要把它塞进官方 0x0310 帧转发到图传链路。
     *  这一步只负责**收下并解析**，转发是下一步的事。
     * ─────────────────────────────────────────────────────────────────── */

    /**
     * @brief 提示帧是否有效（1 = 有目标，坐标可用）
     */
    inline uint8_t Get_Assist_Valid();

    /**
     * @brief 提示帧的目标板编号（1~7，255 = 无）
     */
    inline uint8_t Get_Assist_Target_ID();

    /**
     * @brief 提示帧的目标距离（米，数字播报用）
     */
    inline float Get_Assist_Distance();

    /**
     * @brief 绿环（建议命中点）像素 x
     */
    inline float Get_Assist_Aim_Px_X();

    /**
     * @brief 绿环（建议命中点）像素 y
     */
    inline float Get_Assist_Aim_Px_Y();

    /**
     * @brief 十字（当前炮口落点）像素 x
     */
    inline float Get_Assist_Drop_Px_X();

    /**
     * @brief 十字（当前炮口落点）像素 y
     */
    inline float Get_Assist_Drop_Px_Y();

    /**
     * @brief 预测命中点像素 x
     */
    inline float Get_Assist_Target_Px_X();

    /**
     * @brief 预测命中点像素 y
     */
    inline float Get_Assist_Target_Px_Y();

    /**
     * @brief 上面那些像素坐标对应的图像宽度
     */
    inline uint16_t Get_Assist_Image_Width();

    /**
     * @brief 上面那些像素坐标对应的图像高度
     */
    inline uint16_t Get_Assist_Image_Height();

    /**
     * @brief 弹丸飞行时间（毫秒，数字播报用）
     */
    inline float Get_Assist_Flight_Time();

    /**
     * @brief 提示帧里的当前云台偏航（度）
     */
    inline float Get_Assist_Yaw();

    /**
     * @brief 提示帧里的当前云台俯仰（度）
     */
    inline float Get_Assist_Pitch();

    /**
     * @brief 像素坐标在哪台相机的画面坐标系里
     *
     * 0 = 视觉相机（工业相机 1440×1080，现在发的就是这个）
     * 1 = 图传相机（官方 720P，要做完双目外参标定才用）
     *
     * 两台相机位置不同，要把标记画在图传画面上，得先用
     * 「视觉相机→图传相机」的相对位姿 + 图传相机内参把点投影过去。
     */
    inline uint8_t Get_Assist_Px_Frame();

    /**
     * @brief Jetson 判定“当前开火会命中”的信号（1 = 会命中，0 = 不会 / 无目标 / 数据过期）
     *
     * assist_to_ec VER 3 新增（偏移 +53）。判据用的是电控回传的真实云台角
     * （gun_yaw_deg / gun_pitch_deg）与视觉的目标预测命中位置、装甲板半尺寸；
     * 只是给电控/操作手的提示，**不是开火许可**，不替代扳机、热量、卡弹等
     * 电控自己的开火裁决。读取时配合 Get_Assist_Last_Tick() 判新鲜度。
     */
    inline uint8_t Get_Assist_Will_Hit();

    /**
     * @brief 提示帧序号
     */
    inline uint16_t Get_Assist_Seq();

    /**
     * @brief 提示帧时间戳（毫秒）
     */
    inline uint32_t Get_Assist_Timestamp();

    /**
     * @brief 最近一次收到 cmd 3 的时刻（HAL tick，毫秒）
     */
    inline uint32_t Get_Assist_Last_Tick();

    /* ───────────────────────────────────────────────────────────────────
     *  输出模式（位置环 / 速度环）
     * ─────────────────────────────────────────────────────────────────── */

    /**
     * @brief 设定视觉输出模式，**必须和 Jetson 端 output_mode 一致**
     */
    inline void Set_Output_Mode(Enum_Manifold_Output_Mode __mode);

    /**
     * @brief 视觉输出模式（位置环 / 速度环）
     */
    inline Enum_Manifold_Output_Mode Get_Output_Mode();

    /**
     * @brief 云台偏航指令（**按当前输出模式取**）
     *
     *   位置环 → yaw_deg（度）
     *   速度环 → yaw_rate_deg_s（度/秒）
     *
     * ⚠ 返回值的**单位随模式变**，调用点必须知道当前是哪种模式
     *   （Get_Output_Mode()），或者干脆在配置里固定一种模式。
     *   存在这个函数的意义是"不会拿错那一组"——
     *   拿错的话，要么云台不动（角度恒为 0），要么疯狂空转（把角速度当角度使）。
     */
    inline float Get_Gimbal_Yaw_Command();

    /**
     * @brief 云台俯仰指令（**按当前输出模式取**）
     *
     *   位置环 → pitch_deg（度）
     *   速度环 → pitch_rate_deg_s（度/秒）
     *
     * ⚠ 同 Get_Gimbal_Yaw_Command()：单位随模式变。
     */
    inline float Get_Gimbal_Pitch_Command();

    /* ───────────────────────────────────────────────────────────────────
     *  电控 → 视觉（cmd 2，ec_to_vision）—— 写接口
     *
     *  默认全是 0：v0=0 表示"电控没测弹速"（视觉端 ≤1.0 不覆盖配置），
     *  其余字段等裁判系统 / 发射机构 / 云台做完再填。
     * ─────────────────────────────────────────────────────────────────── */

    /**
     * @brief 设定弹丸初速（米/秒）：裁判系统 0x0207 实时射击数据里的弹丸初速
     *
     * 由电控从 Referee.Get_Shot_Speed() 取来转发（见 ita_vision_control.cpp）。
     * >1.0 时视觉端用它覆盖配置里的 v0；填 0 或 ≤1.0 表示没有有效弹速
     * （裁判系统还没接 / 0x0207 未就绪 / 数据过期），视觉回到默认 22 m/s。
     */
    inline void Set_Bullet_Speed(float __v0);

    /**
     * @brief 设定拨弹机构就绪标志（1 = 有弹、没卡弹）
     */
    inline void Set_Dial_Ready(uint8_t __dial_ready);

    /**
     * @brief 设定 C 板当前档位（0=MANUAL 1=ASSIST 2=AUTO）
     */
    inline void Set_Mode(uint8_t __mode);

    /**
     * @brief 设定累计发射数
     */
    inline void Set_Shoot_Count(uint16_t __shoot_count);

    /**
     * @brief 设定云台真实偏航角（度，编码器读数）
     *
     * 这是标定"相机→枪口"外参最关键的数据：让云台转到几个已知角度，
     * 对比视觉算出的角度，差值就是外参误差。
     */
    inline void Set_Gun_Yaw(float __deg);

    /**
     * @brief 设定云台真实俯仰角（度，编码器读数）
     */
    inline void Set_Gun_Pitch(float __deg);

    /**
     * @brief 设定相机/枪口安装点的平动速度在**相机系**里的 x 分量（米/秒，向右为正）
     *
     * 电控按底盘和云台运动合成并旋到相机系，视觉直接拿去算自运动补偿
     * （q(t_hit) + v_cam·t_flight），**不要再转一次**。
     * 对应 protocol.yaml VER 7 的 cam_vx（偏移 +20，与旧 chassis_vx 同位置）。
     */
    inline void Set_Cam_Velocity_X(float __vx);

    /**
     * @brief 设定相机/枪口安装点的平动速度在**相机系**里的 y 分量（米/秒，向下为正）
     *
     * ⚠ 相机系的 y 是**竖直向下**（OpenCV 约定），不是左右。对应 cam_vy。
     */
    inline void Set_Cam_Velocity_Y(float __vy);

    /**
     * @brief 设定相机/枪口安装点的平动速度在**相机系**里的 z 分量（米/秒，向前为正）
     *
     * ⚠ 前进方向的这一项最容易漏 —— 斜着打的时候它才是主要误差来源。对应 cam_vz。
     */
    inline void Set_Cam_Velocity_Z(float __vz);

    /**
     * @brief 设定我方阵营（ec_to_vision.self_color，VER 8 新增，u8，偏移 +32）
     *
     * 0 = 红方（上电默认），1 = 蓝方。由 Y 键短按切换 Manifold_Self_Color，
     * Manifold_Data_Update() 每拍写入，TIM_10ms_Send 编 40 B 整帧时自动带上。
     */
    inline void Set_Self_Color(uint8_t __self_color);

    /**
     * @brief 获取当前写入的我方阵营（0=红方 1=蓝方）
     */
    inline uint8_t Get_Self_Color();

    /* ───────────────────────────────────────────────────────────────────
     *  VER 7 已删除字段的旧接口（@deprecated，只存值、不发送）
     * ─────────────────────────────────────────────────────────────────── */

    /**
     * @brief 设定底盘自转角速度（度/秒）
     *
     * @deprecated protocol.yaml VER 5 起已删除 chassis_yaw_rate_deg_s 字段，
     *             这里只存值，不会发出去。
     */
    inline void Set_Chassis_Yaw_Rate(float __deg_per_s);

    /**
     * @brief 设定摩擦轮**实测**角速度（弧度/秒）
     *
     * @deprecated protocol.yaml VER 6 起已删除 friction_omega_rad_s 字段；
     *             弹速改用裁判系统 0x0207 的弹丸初速（Set_Bullet_Speed）。
     *             这里只存值，不会发出去。
     */
    inline void Set_Friction_Omega(float __rad_per_s);

    /**
     * @brief 旧名兼容：等价于 Set_Cam_Velocity_X()（VER 7 起字段改名 cam_vx）
     *
     * @deprecated 请改用 Set_Cam_Velocity_X()。
     */
    inline void Set_Chassis_Velocity_X(float __vx);

    /**
     * @brief 旧名兼容：等价于 Set_Cam_Velocity_Y()（VER 7 起字段改名 cam_vy）
     *
     * @deprecated 请改用 Set_Cam_Velocity_Y()。
     */
    inline void Set_Chassis_Velocity_Y(float __vy);

    /**
     * @brief 旧名兼容：等价于 Set_Cam_Velocity_Z()（VER 7 起字段改名 cam_vz）
     *
     * @deprecated 请改用 Set_Cam_Velocity_Z()。
     */
    inline void Set_Chassis_Velocity_Z(float __vz);

    /* ───────────────────────────────────────────────────────────────────
     *  旧接口兼容层（@deprecated）
     *
     *  ⚠ 语义和新协议对不上的，这里都做了明确的降级处理并写在注释里。
     *     云台那部分代码重新启用之前，请按上面的新接口重写一遍。
     * ─────────────────────────────────────────────────────────────────── */

    /**
     * @brief 获取发射状态
     *
     * @deprecated 新协议没有独立的"发射标志"字段，这里退化成返回 valid（有目标）。
     */
    inline uint8_t Get_Shoot_Flag();

    /**
     * @brief 获取云台Pitch角度增量
     *
     * @deprecated **语义变了**：新协议给的是**绝对角指令**，不是增量。
     *             这里恒返回 0，请改用 Get_Vision_Pitch_Command()。
     */
    inline float Get_Gimbal_Pitch_Angle_Increment();

    /**
     * @brief 获取云台Yaw角度增量
     *
     * @deprecated **语义变了**：新协议给的是**绝对角指令**，不是增量。
     *             这里恒返回 0，请改用 Get_Vision_Yaw_Command()。
     */
    inline float Get_Gimbal_Yaw_Angle_Increment();

    /**
     * @brief 获取云台Pitch角速度前馈
     *
     * @deprecated 新协议的 omega_deg_s 是**目标**角速度，不是云台角速度前馈。
     *             这里恒返回 0。
     */
    inline float Get_Gimbal_Pitch_Omega_FeedForward();

    /**
     * @brief 获取云台Yaw角速度前馈
     *
     * @deprecated 同上，恒返回 0。
     */
    inline float Get_Gimbal_Yaw_Omega_FeedForward();

    /**
     * @brief 获取瞄准的敌方机器人信息
     *
     * @deprecated 改用 Get_Vision_Target_ID()（原始装甲板编号 1~7）。
     *
     *             ⚠ 注意语义差别：视觉端的 target_id 是**装甲板编号**
     *               （1~5 = 数字板，6 = 大装甲 BO，7 = 小装甲 BS，255 = 无），
     *               不是裁判系统的机器人 ID（1=英雄 2=工程 3/4/5=步兵 7=哨兵）。
     *               两套编号不是一回事，所以这里只翻译有把握的那几条：
     *                 · 步兵 3/4/5 号机器人的装甲板数字确实是 1/2/3 → 能翻译
     *                 · 其余（4/5/6/7）各赛季编号约定有出入，不猜，返回 UNKNOWN
     *               要权威的机器人 ID，请用裁判系统那边（Referee.Get_Robot_ID()）。
     */
    inline Enum_Manifold_Enemy_ID Get_Enemy_ID();

    /**
     * @brief 获取算法置信度
     *
     * @deprecated 新协议没有置信度字段，恒返回 0。
     */
    inline uint16_t Get_Confidence_Level();

    /**
     * @brief 获取目标云台偏航角（**弧度**）
     *
     * @deprecated 旧协议是"当前角 + 增量"，新协议直接给绝对角，语义等价。
     *             这里做 度→弧度 转换，保持旧调用点不用改单位。
     */
    inline float Get_Target_Gimbal_Yaw();

    /**
     * @brief 获取目标云台俯仰角（**弧度**）
     *
     * @deprecated 同 Get_Target_Gimbal_Yaw()。
     */
    inline float Get_Target_Gimbal_Pitch();

    /**
     * @brief 获取敌方颜色
     *
     * @deprecated 旧接口本地存值，返回 Set_Enemy_Color() 存下来的值，不上报；
     *             我方阵营请用 Get_Self_Color()。
     */
    inline Enum_Manifold_Enemy_Color Get_Enemy_Color();

    /**
     * @brief 设定自瞄算法优先级
     *
     * @deprecated 新协议没这个字段，值不会发出去。
     */
    inline void Set_Aiming_Priority(Enum_Manifold_Aiming_Priority __Aiming_Priority);

    /**
     * @brief 设定速度vx
     *
     * @deprecated **协议缺口**：新协议里没有底盘速度字段，视觉端的反陀螺
     *             现在拿不到底盘角速度。要用得往 protocol.yaml 的
     *             ec_to_vision 里加字段（见 Manifold/README.md 的"协议缺口"一节）。
     *             这里只把值存下来，不发送。
     */
    inline void Set_Velocity_X(float __Velocity_X);

    /**
     * @brief 设定速度vy
     *
     * @deprecated 同 Set_Velocity_X()，协议缺口，值不会发出去。
     */
    inline void Set_Velocity_Y(float __Velocity_Y);

    /**
     * @brief 设定敌方颜色
     *
     * @deprecated 旧接口，只存本地 Enemy_Color，不影响 ec_to_vision.self_color；
     *             我方阵营请用 Set_Self_Color()。
     */
    inline void Set_Enemy_Color(Enum_Manifold_Enemy_Color __Enemy_Color);

    /**
     * @brief 设定当前云台角度
     *
     * @deprecated 旧协议用"当前角 + 增量"算绝对角，新协议直接给绝对角，
     *             不需要了。这里保留空实现。
     */
    inline void Set_Now_Gimbal_Yaw(float __Now_Gimbal_Yaw);

    /**
     * @brief 设定当前云台角度
     *
     * @deprecated 同 Set_Now_Gimbal_Yaw()。
     */
    inline void Set_Now_Gimbal_Pitch(float __Now_Gimbal_Pitch);

    /* ───────────────────────────────────────────────────────────────────
     *  中断回调（由上层 / main.cpp 挂接）
     * ─────────────────────────────────────────────────────────────────── */

    /**
     * @brief CAN 接收回调：把 0x310 上的分片拼回一帧 A5 帧再分发
     *
     * @param Rx_Frame 收到的 CAN 帧（标准数据帧，DLC=8；由 main.cpp 的 CAN1 回调按 ID 转发进来）
     *
     * @note 在 CAN RX 中断里执行。只做 memcpy + CRC16 + 结构体拷贝，几微秒。
     */
    void CAN_RxCpltCallback(Struct_CAN_Rx_Buffer *Rx_Frame);

    /**
     * @brief 1 秒定时：判断视觉是否还活着
     */
    void TIM_1000ms_Alive_PeriodElapsedCallback();

    /**
     * @brief 按周期把电控的数据（cmd 2）分片发到 CAN1（ID 0x311）
     *
     * 主循环每拍调一次：推进上一帧剩下的分片；到发送时刻就编新帧。
     */
    void TIM_10ms_Send_PeriodElapsedCallback();

protected:
    // 初始化相关常量

    // 绑定的 CAN 句柄（CAN1）
    CAN_HandleTypeDef *CAN_Handler = nullptr;

    // 常量

    // 内部变量

    // ── 接收 ──
    // 分片拼帧缓冲（一次只装一帧 A5 帧）
    uint8_t Rx_Buffer[MANIFOLD_RX_BUFFER_SIZE];
    uint16_t Rx_Buffer_Length = 0;
    // 当前 A5 帧的整帧长度（帧头 5 + 载荷 + CRC 2；0 = 还没读到帧头）
    uint16_t Rx_Expected_Total = 0;
    // 期望的下一个分片序号（不连续就丢残帧，等下一个 idx==0）
    uint8_t Rx_Next_Frag = 0;
    // 视觉 → 电控（cmd 1）
    Struct_RM_VisionToEc Vision_Data;
    // 操作手提示（cmd 3）
    Struct_RM_AssistToEc Assist_Data;
    // 收到的 cmd 1 的协议版本
    uint8_t Vision_Ver = 0;
    // 收到的 cmd 3 的协议版本
    uint8_t Assist_Ver = 0;
    // 上一个 cmd 1 的 seq（用来算丢包）
    uint16_t Vision_Seq_Previous = 0;
    bool Vision_Seq_Valid = false;

    // ── 统计 ──
    uint32_t Rx_Frame_Count = 0;
    uint32_t Tx_Frame_Count = 0;
    uint32_t Crc_Error_Count = 0;
    uint32_t Resync_Count = 0;
    uint32_t Lost_Frame_Count = 0;
    uint32_t Length_Mismatch_Count = 0;
    uint32_t Tx_Skipped_Count = 0;
    uint32_t Can_Frag_Error_Count = 0;
    uint32_t Vision_Frame_Count = 0;
    uint32_t Assist_Frame_Count = 0;
    uint32_t Last_Rx_Tick = 0;
    uint32_t Last_Vision_Tick = 0;
    uint32_t Last_Assist_Tick = 0;
    // 上一秒的 cmd1 收帧计数（用来判断云台指令链路还活着没有；cmd3 不参与）
    uint32_t Pre_Vision_Frame_Count = 0;

    // ── 发送 ──
    // 电控 → 视觉（cmd 2）。VER 8 起含 self_color（0=红 1=蓝）；Init 清零默认红方
    Struct_RM_EcToVision Ec_Data;
    // 等待分片发送的 A5 整帧（ec_to_vision VER8 整帧 5+33+2=40 字节，缓冲留 64）
    uint8_t Can_Tx_Buffer[64];
    uint16_t Can_Tx_Length = 0;    // 整帧字节数
    uint16_t Can_Tx_Sent = 0;      // 已经发出去的字节数
    uint8_t Can_Tx_Frag = 0;       // 下一个要发的分片序号
    bool Can_Tx_Pending = false;   // 还有分片没发完
    // 发送周期（毫秒），默认 20 ms = 50 Hz
    uint16_t Tx_Interval_Ms = 20;
    // 下次允许发送的时刻（HAL tick）
    uint32_t Next_Tx_Tick = 0;
    // 是否已经发过（用来判断"第一次调用"）
    bool Tx_Started = false;

    // ── 配置 ──
    // 视觉输出模式（位置环 / 速度环）
    Enum_Manifold_Output_Mode Output_Mode = Manifold_Output_Mode_POSITION;
    // 旧接口保留的设置（Enemy_Color 只是旧接口本地存值，不上报；上报用 Ec_Data.self_color）
    Enum_Manifold_Enemy_Color Enemy_Color = Manifold_Enemy_Color_RED;
    Enum_Manifold_Aiming_Priority Aiming_Priority = Manifold_Aiming_Priority_ARMOR;
    float Velocity_X = 0.0f;
    float Velocity_Y = 0.0f;
    float Chassis_Yaw_Rate = 0.0f;   // VER 5 起协议已删该字段：只存值、不发送
    float Friction_Omega = 0.0f;     // VER 6 起协议已删该字段：只存值、不发送
    float Now_Gimbal_Yaw = 0.0f;
    float Now_Gimbal_Pitch = 0.0f;

    // 视觉Manifold状态
    Enum_Manifold_Status Manifold_Status = Manifold_Status_DISABLE;

    // 读写变量

    // 内部函数

    /**
     * @brief 处理一帧
     *
     * @param cmd     命令字
     * @param ver     协议版本
     * @param payload 载荷
     * @param length  载荷长度
     */
    void Handle_Frame(uint8_t cmd, uint8_t ver, const uint8_t *payload, uint16_t length);

    /**
     * @brief 把待发 A5 帧的下一片送上 CAN1
     *
     * 只在 CAN1 三个发送邮箱全空时才入队（给 0x1FF/0x2FE 电机命令帧留邮箱）。
     */
    void Can_Tx_Pump();
};

/* Exported variables --------------------------------------------------------*/

/* Exported function declarations --------------------------------------------*/

/**
 * @brief 获取Manifold在线状态
 *
 * @return Enum_Manifold_Status Manifold在线状态
 */
inline Enum_Manifold_Status Class_Manifold::Get_Status()
{
    return (Manifold_Status);
}

/**
 * @brief 收到过的有效帧总数
 */
inline uint32_t Class_Manifold::Get_Rx_Frame_Count()
{
    return (Rx_Frame_Count);
}

/**
 * @brief 发出去的帧总数
 */
inline uint32_t Class_Manifold::Get_Tx_Frame_Count()
{
    return (Tx_Frame_Count);
}

/**
 * @brief CRC 校验失败的帧数
 */
inline uint32_t Class_Manifold::Get_Crc_Error_Count()
{
    return (Crc_Error_Count);
}

/**
 * @brief 重同步次数
 */
inline uint32_t Class_Manifold::Get_Resync_Count()
{
    return (Resync_Count);
}

/**
 * @brief 视觉帧丢包数
 */
inline uint32_t Class_Manifold::Get_Lost_Frame_Count()
{
    return (Lost_Frame_Count);
}

/**
 * @brief 载荷长度和预期不符的次数
 */
inline uint32_t Class_Manifold::Get_Length_Mismatch_Count()
{
    return (Length_Mismatch_Count);
}

/**
 * @brief 因为上一帧还没发完而丢掉整帧的次数
 */
inline uint32_t Class_Manifold::Get_Tx_Skipped_Count()
{
    return (Tx_Skipped_Count);
}

/**
 * @brief CAN 分片/拼帧错误次数
 */
inline uint32_t Class_Manifold::Get_Can_Frag_Error_Count()
{
    return (Can_Frag_Error_Count);
}

/**
 * @brief 最近一次收到有效帧的时刻
 */
inline uint32_t Class_Manifold::Get_Last_Rx_Tick()
{
    return (Last_Rx_Tick);
}

/**
 * @brief 设置发送周期
 */
inline void Class_Manifold::Set_Tx_Interval_Ms(uint16_t __ms)
{
    Tx_Interval_Ms = __ms;
}

/**
 * @brief 获取发送周期
 */
inline uint16_t Class_Manifold::Get_Tx_Interval_Ms()
{
    return (Tx_Interval_Ms);
}

/**
 * @brief 云台偏航指令（度）
 */
inline float Class_Manifold::Get_Vision_Yaw_Command()
{
    return (Vision_Data.yaw_deg);
}

/**
 * @brief 云台俯仰指令（度）
 */
inline float Class_Manifold::Get_Vision_Pitch_Command()
{
    return (Vision_Data.pitch_deg);
}

/**
 * @brief 云台偏航角速度指令（度/秒）
 */
inline float Class_Manifold::Get_Vision_Yaw_Rate_Command()
{
    return (Vision_Data.yaw_rate_deg_s);
}

/**
 * @brief 云台俯仰角速度指令（度/秒）
 */
inline float Class_Manifold::Get_Vision_Pitch_Rate_Command()
{
    return (Vision_Data.pitch_rate_deg_s);
}

/**
 * @brief 到目标板心的水平距离（米）
 */
inline float Class_Manifold::Get_Vision_Target_Distance()
{
    return (Vision_Data.distance);
}

/**
 * @brief 目标角速度估计（度/秒）
 */
inline float Class_Manifold::Get_Vision_Target_Omega()
{
    return (Vision_Data.omega_deg_s);
}

/**
 * @brief 是否有效目标
 */
inline uint8_t Class_Manifold::Get_Vision_Target_Valid()
{
    return (Vision_Data.valid);
}

/**
 * @brief 视觉建议档位
 */
inline uint8_t Class_Manifold::Get_Vision_Mode()
{
    return (Vision_Data.mode);
}

/**
 * @brief 目标板编号
 */
inline uint8_t Class_Manifold::Get_Vision_Target_ID()
{
    return (Vision_Data.target_id);
}

/**
 * @brief 状态位
 */
inline uint8_t Class_Manifold::Get_Vision_Target_Flags()
{
    return (Vision_Data.flags);
}

/**
 * @brief 视觉帧序号
 */
inline uint16_t Class_Manifold::Get_Vision_Seq()
{
    return (Vision_Data.seq);
}

/**
 * @brief 视觉给的开火许可（1 = 几何上现在可以打）
 */
inline uint8_t Class_Manifold::Get_Vision_Fire_Ready()
{
    return (Vision_Data.fire_ready);
}

/**
 * @brief 视觉侧时间戳
 */
inline uint32_t Class_Manifold::Get_Vision_Timestamp()
{
    return (Vision_Data.ts_ms);
}

/**
 * @brief 最近一次收到 cmd 1 的时刻
 */
inline uint32_t Class_Manifold::Get_Vision_Last_Tick()
{
    return (Last_Vision_Tick);
}

/**
 * @brief 取一份视觉指令的快照（在关中断的短临界区里整体拷贝）
 */
inline void Class_Manifold::Get_Vision_Snapshot(Struct_RM_VisionToEc *out)
{
    if (out == nullptr)
    {
        return;
    }
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    *out = Vision_Data;
    if (primask == 0U)
    {
        __enable_irq();
    }
}

/**
 * @brief 收到的 cmd 1 的协议版本号
 */
inline uint8_t Class_Manifold::Get_Vision_Version()
{
    return (Vision_Ver);
}

/**
 * @brief 收到的 cmd 3 的协议版本号
 */
inline uint8_t Class_Manifold::Get_Assist_Version()
{
    return (Assist_Ver);
}

/**
 * @brief 提示帧是否有效
 */
inline uint8_t Class_Manifold::Get_Assist_Valid()
{
    return (Assist_Data.valid);
}

/**
 * @brief 提示帧目标板编号
 */
inline uint8_t Class_Manifold::Get_Assist_Target_ID()
{
    return (Assist_Data.target_id);
}

/**
 * @brief 提示帧目标距离
 */
inline float Class_Manifold::Get_Assist_Distance()
{
    return (Assist_Data.dist_m);
}

/**
 * @brief 绿环像素 x
 */
inline float Class_Manifold::Get_Assist_Aim_Px_X()
{
    return (Assist_Data.aim_px_x);
}

/**
 * @brief 绿环像素 y
 */
inline float Class_Manifold::Get_Assist_Aim_Px_Y()
{
    return (Assist_Data.aim_px_y);
}

/**
 * @brief 十字像素 x
 */
inline float Class_Manifold::Get_Assist_Drop_Px_X()
{
    return (Assist_Data.drop_px_x);
}

/**
 * @brief 十字像素 y
 */
inline float Class_Manifold::Get_Assist_Drop_Px_Y()
{
    return (Assist_Data.drop_px_y);
}

/**
 * @brief 预测命中点像素 x
 */
inline float Class_Manifold::Get_Assist_Target_Px_X()
{
    return (Assist_Data.target_px_x);
}

/**
 * @brief 预测命中点像素 y
 */
inline float Class_Manifold::Get_Assist_Target_Px_Y()
{
    return (Assist_Data.target_px_y);
}

/**
 * @brief 图像宽度
 */
inline uint16_t Class_Manifold::Get_Assist_Image_Width()
{
    return (Assist_Data.img_w);
}

/**
 * @brief 图像高度
 */
inline uint16_t Class_Manifold::Get_Assist_Image_Height()
{
    return (Assist_Data.img_h);
}

/**
 * @brief 弹丸飞行时间
 */
inline float Class_Manifold::Get_Assist_Flight_Time()
{
    return (Assist_Data.flight_ms);
}

/**
 * @brief 提示帧里的当前云台偏航
 */
inline float Class_Manifold::Get_Assist_Yaw()
{
    return (Assist_Data.yaw_deg);
}

/**
 * @brief 提示帧里的当前云台俯仰
 */
inline float Class_Manifold::Get_Assist_Pitch()
{
    return (Assist_Data.pitch_deg);
}

/**
 * @brief 像素坐标所属的相机坐标系
 */
inline uint8_t Class_Manifold::Get_Assist_Px_Frame()
{
    return (Assist_Data.px_frame);
}

/**
 * @brief Jetson 判定“当前开火会命中”（1 = 会命中，0 = 不会 / 无目标 / 数据过期）
 */
inline uint8_t Class_Manifold::Get_Assist_Will_Hit()
{
    return (Assist_Data.will_hit);
}

/**
 * @brief 提示帧序号
 */
inline uint16_t Class_Manifold::Get_Assist_Seq()
{
    return (Assist_Data.seq);
}

/**
 * @brief 提示帧时间戳
 */
inline uint32_t Class_Manifold::Get_Assist_Timestamp()
{
    return (Assist_Data.ts_ms);
}

/**
 * @brief 最近一次收到 cmd 3 的时刻
 */
inline uint32_t Class_Manifold::Get_Assist_Last_Tick()
{
    return (Last_Assist_Tick);
}

/**
 * @brief 设定视觉输出模式
 */
inline void Class_Manifold::Set_Output_Mode(Enum_Manifold_Output_Mode __mode)
{
    Output_Mode = __mode;
}

/**
 * @brief 获取视觉输出模式
 */
inline Enum_Manifold_Output_Mode Class_Manifold::Get_Output_Mode()
{
    return (Output_Mode);
}

/**
 * @brief 云台偏航指令（按当前输出模式取）
 */
inline float Class_Manifold::Get_Gimbal_Yaw_Command()
{
    if (Output_Mode == Manifold_Output_Mode_VELOCITY)
    {
        return (Vision_Data.yaw_rate_deg_s);
    }
    return (Vision_Data.yaw_deg);
}

/**
 * @brief 云台俯仰指令（按当前输出模式取）
 */
inline float Class_Manifold::Get_Gimbal_Pitch_Command()
{
    if (Output_Mode == Manifold_Output_Mode_VELOCITY)
    {
        return (Vision_Data.pitch_rate_deg_s);
    }
    return (Vision_Data.pitch_deg);
}

/**
 * @brief 设定弹丸初速（裁判系统 0x0207 实时弹丸初速；0 = 无有效值）
 */
inline void Class_Manifold::Set_Bullet_Speed(float __v0)
{
    Ec_Data.v0 = __v0;
}

/**
 * @brief 设定拨弹机构就绪标志
 */
inline void Class_Manifold::Set_Dial_Ready(uint8_t __dial_ready)
{
    Ec_Data.dial_ready = __dial_ready;
}

/**
 * @brief 设定档位
 */
inline void Class_Manifold::Set_Mode(uint8_t __mode)
{
    Ec_Data.mode = __mode;
}

/**
 * @brief 设定累计发射数
 */
inline void Class_Manifold::Set_Shoot_Count(uint16_t __shoot_count)
{
    Ec_Data.shoot_count = __shoot_count;
}

/**
 * @brief 设定云台真实偏航角
 */
inline void Class_Manifold::Set_Gun_Yaw(float __deg)
{
    Ec_Data.gun_yaw_deg = __deg;
}

/**
 * @brief 设定云台真实俯仰角
 */
inline void Class_Manifold::Set_Gun_Pitch(float __deg)
{
    Ec_Data.gun_pitch_deg = __deg;
}

/**
 * @brief 设定底盘自转角速度（度/秒）
 *
 * @deprecated VER 5 起协议已删 chassis_yaw_rate_deg_s：只存值，不发送
 */
inline void Class_Manifold::Set_Chassis_Yaw_Rate(float __deg_per_s)
{
    Chassis_Yaw_Rate = __deg_per_s;
}

/**
 * @brief 设定相机/枪口安装点平动速度（相机系 x 分量，向右为正，米/秒）→ cam_vx
 */
inline void Class_Manifold::Set_Cam_Velocity_X(float __vx)
{
    Ec_Data.cam_vx = __vx;
}

/**
 * @brief 设定相机/枪口安装点平动速度（相机系 y 分量，竖直向下为正，米/秒）→ cam_vy
 */
inline void Class_Manifold::Set_Cam_Velocity_Y(float __vy)
{
    Ec_Data.cam_vy = __vy;
}

/**
 * @brief 设定相机/枪口安装点平动速度（相机系 z 分量，向前为正，米/秒）→ cam_vz
 */
inline void Class_Manifold::Set_Cam_Velocity_Z(float __vz)
{
    Ec_Data.cam_vz = __vz;
}

/**
 * @brief 设定我方阵营（ec_to_vision.self_color，VER 8：0=红方 1=蓝方）
 */
inline void Class_Manifold::Set_Self_Color(uint8_t __self_color)
{
    Ec_Data.self_color = __self_color;
}

/**
 * @brief 获取当前写入的我方阵营（0=红方 1=蓝方）
 */
inline uint8_t Class_Manifold::Get_Self_Color()
{
    return (Ec_Data.self_color);
}

/**
 * @brief 旧名兼容：等价于 Set_Cam_Velocity_X()（VER 7 起字段改名 cam_vx）
 *
 * @deprecated 请改用 Set_Cam_Velocity_X()
 */
inline void Class_Manifold::Set_Chassis_Velocity_X(float __vx)
{
    Set_Cam_Velocity_X(__vx);
}

/**
 * @brief 旧名兼容：等价于 Set_Cam_Velocity_Y()（VER 7 起字段改名 cam_vy）
 *
 * @deprecated 请改用 Set_Cam_Velocity_Y()
 */
inline void Class_Manifold::Set_Chassis_Velocity_Y(float __vy)
{
    Set_Cam_Velocity_Y(__vy);
}

/**
 * @brief 旧名兼容：等价于 Set_Cam_Velocity_Z()（VER 7 起字段改名 cam_vz）
 *
 * @deprecated 请改用 Set_Cam_Velocity_Z()
 */
inline void Class_Manifold::Set_Chassis_Velocity_Z(float __vz)
{
    Set_Cam_Velocity_Z(__vz);
}

/**
 * @brief 设定摩擦轮实测角速度（弧度/秒）
 *
 * @deprecated VER 6 起协议已删 friction_omega_rad_s：只存值，不发送
 */
inline void Class_Manifold::Set_Friction_Omega(float __rad_per_s)
{
    Friction_Omega = __rad_per_s;
}

/**
 * @brief 获取发射状态
 *
 * @deprecated 退化成返回 valid
 */
inline uint8_t Class_Manifold::Get_Shoot_Flag()
{
    return (Vision_Data.valid);
}

/**
 * @brief 获取云台Pitch角度增量
 *
 * @deprecated 恒返回 0
 */
inline float Class_Manifold::Get_Gimbal_Pitch_Angle_Increment()
{
    return (0.0f);
}

/**
 * @brief 获取云台Yaw角度增量
 *
 * @deprecated 恒返回 0
 */
inline float Class_Manifold::Get_Gimbal_Yaw_Angle_Increment()
{
    return (0.0f);
}

/**
 * @brief 获取云台Pitch角速度前馈
 *
 * @deprecated 恒返回 0
 */
inline float Class_Manifold::Get_Gimbal_Pitch_Omega_FeedForward()
{
    return (0.0f);
}

/**
 * @brief 获取云台Yaw角速度前馈
 *
 * @deprecated 恒返回 0
 */
inline float Class_Manifold::Get_Gimbal_Yaw_Omega_FeedForward()
{
    return (0.0f);
}

/**
 * @brief 获取瞄准的敌方机器人信息
 *
 * @deprecated 板号 → 旧枚举的翻译。翻译不出来的返回 UNKNOWN。
 */
inline Enum_Manifold_Enemy_ID Class_Manifold::Get_Enemy_ID()
{
    // ⚠ 视觉端给的是**装甲板编号**（1~5 数字板 / 6 大装甲 / 7 小装甲 / 255 无），
    //   不是裁判系统的机器人 ID（1=英雄 2=工程 3/4/5=步兵 7=哨兵）。
    //   两套编号不是一回事，这里只翻译有把握的：
    //     · 步兵 3/4/5 号机器人的装甲板数字确实是 1/2/3 → 能翻译
    //     · 其余各赛季编号约定有出入，不猜，返回 UNKNOWN
    switch (Vision_Data.target_id)
    {
    case 0:
    case 255:
        return (Manifold_Enemy_ID_NONE_0);
    case 1:
        return (Manifold_Enemy_ID_INFANTRY_3);
    case 2:
        return (Manifold_Enemy_ID_INFANTRY_4);
    case 3:
        return (Manifold_Enemy_ID_INFANTRY_5);
    default:
        return (Manifold_Enemy_ID_UNKNOWN);
    }
}

/**
 * @brief 获取算法置信度
 *
 * @deprecated 恒返回 0
 */
inline uint16_t Class_Manifold::Get_Confidence_Level()
{
    return (0);
}

/**
 * @brief 获取目标云台偏航角（弧度）
 *
 * @deprecated 新协议给的是绝对角，这里做 度→弧度 转换
 */
inline float Class_Manifold::Get_Target_Gimbal_Yaw()
{
    return (Vision_Data.yaw_deg * DEG_TO_RAD);
}

/**
 * @brief 获取目标云台俯仰角（弧度）
 *
 * @deprecated 新协议给的是绝对角，这里做 度→弧度 转换
 */
inline float Class_Manifold::Get_Target_Gimbal_Pitch()
{
    return (Vision_Data.pitch_deg * DEG_TO_RAD);
}

/**
 * @brief 获取敌方颜色
 *
 * @deprecated 旧接口本地存值；不读取 ec_to_vision.self_color，请用 Get_Self_Color()
 */
inline Enum_Manifold_Enemy_Color Class_Manifold::Get_Enemy_Color()
{
    return (Enemy_Color);
}

/**
 * @brief 设定自瞄算法优先级
 *
 * @deprecated 值不会发出去
 */
inline void Class_Manifold::Set_Aiming_Priority(Enum_Manifold_Aiming_Priority __Aiming_Priority)
{
    Aiming_Priority = __Aiming_Priority;
}

/**
 * @brief 设定速度vx
 *
 * @deprecated 协议缺口，值不会发出去
 */
inline void Class_Manifold::Set_Velocity_X(float __Velocity_X)
{
    Velocity_X = __Velocity_X;
}

/**
 * @brief 设定速度vy
 *
 * @deprecated 协议缺口，值不会发出去
 */
inline void Class_Manifold::Set_Velocity_Y(float __Velocity_Y)
{
    Velocity_Y = __Velocity_Y;
}

/**
 * @brief 设定敌方颜色
 *
 * @deprecated 只存本地 Enemy_Color，不影响 Ec_Data.self_color；请用 Set_Self_Color()
 */
inline void Class_Manifold::Set_Enemy_Color(Enum_Manifold_Enemy_Color __Enemy_Color)
{
    Enemy_Color = __Enemy_Color;
}

/**
 * @brief 设定当前云台角度
 *
 * @deprecated 空实现
 */
inline void Class_Manifold::Set_Now_Gimbal_Yaw(float __Now_Gimbal_Yaw)
{
    Now_Gimbal_Yaw = __Now_Gimbal_Yaw;
}

/**
 * @brief 设定当前云台角度
 *
 * @deprecated 空实现
 */
inline void Class_Manifold::Set_Now_Gimbal_Pitch(float __Now_Gimbal_Pitch)
{
    Now_Gimbal_Pitch = __Now_Gimbal_Pitch;
}

#endif

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
