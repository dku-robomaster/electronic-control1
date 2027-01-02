/**
 * @file    drv_can.cpp
 * @brief   CAN 驱动实现：仿照 SCUT-Robotlab 改写的 CAN 通信初始化与配置流程，负责 CAN1/CAN2 的收发管理、发送邮箱所有权与链路诊断统计
 * @author  yssickjgd (1345578933@qq.com)
 * @version 1.0
 *
 * @copyright USTC-RoboWalker (c) 2022
 *
 */

/* 头文件包含 ---- */

#include "drv_can.h"
#include "4_Interaction/config/launcher_bench_config.h"
#include "2_Device/AHRS/DM_IMU_L1/dvc_dm_imu_l1.h"

/* 私有宏定义 -- */

/* 私有类型 ---- */

/* 私有变量 ------ */

Struct_CAN_Manage_Object CAN1_Manage_Object = {0};
Struct_CAN_Manage_Object CAN2_Manage_Object = {0};

// CAN 通信发送缓冲区
uint8_t CAN1_0x1ff_Tx_Data[8];
uint8_t CAN1_0x200_Tx_Data[8];
uint8_t CAN1_0x2ff_Tx_Data[8];
uint8_t CAN1_0x2fe_Tx_Data[8];
uint8_t CAN1_0x1fe_Tx_Data[8];

uint8_t CAN2_0x1ff_Tx_Data[8];
uint8_t CAN2_0x200_Tx_Data[8];
uint8_t CAN2_0x2ff_Tx_Data[8];
uint8_t CAN2_0x2fe_Tx_Data[8];
uint8_t CAN2_0x1fe_Tx_Data[8];

uint8_t CAN_Supercap_Tx_Data[8];

volatile uint32_t CAN1_Gimbal_Tx_OK_Count = 0U;
volatile uint32_t CAN1_Gimbal_Tx_Fail_Count = 0U;
volatile uint32_t CAN1_Gimbal_Tx_Last_Status = 0U;

// =======================================================================
// 【2026-12-23 CAN1/CAN2 设备互换】
//   互换前：CAN1 = 底盘 + Yaw；      CAN2 = 发射机构 + Pitch
//   互换后：CAN1 = 发射机构（拨盘/摩擦轮 0x205~0x207，命令 0x1FF）
//                + 云台 Pitch（0x20A，命令 0x2FE）
//           CAN2 = 底盘四轮（0x201~0x204，命令 0x200）
//                + 云台 Yaw（0x209，命令 0x2FE）
//   外设初始化 / 位时序 / 中断优先级不变；改动的是电机 Init 的 hcan 指针、
//   TIM_CAN 里每条总线的发送帧、main.cpp 的回调分发。
//   下面 2026-11-21/22 的记录是历史排查记录，总线归属以本段为准。
// =======================================================================

// =======================================================================
// CAN1 发送链路的硬件级判决 + 邮箱所有权管理
//
// -----------------------------------------------------------------------
// 【问题一】"入队成功" 被当成了 "上总线成功"
//
//   原来的判决量只有 CAN1_Gimbal_Tx_OK_Count / _Fail_Count，
//   它们统计的是 HAL_CAN_AddTxMessage() 的返回值。
//   HAL_CAN_AddTxMessage() 返回 HAL_OK 的含义是：
//       "数据已经写进 TX 邮箱，并请求硬件发送"      （入队）
//   而【仲裁】与【真正发送】发生在【之后】，由硬件完成，返回值管不着。
//
//   配合 hcan1.Init.AutoRetransmission = DISABLE:
//       帧因仲裁失败被输掉时，硬件【结束】这次请求，不会重试。
//   于是"这帧被丢了"这件事，在入队统计里【完全看不见】。
//   因此"CAN 已排除"这一结论，不能建立在入队统计之上：
//       入队成功、失败数恒 0、错误计数恒 0 这三个量全都测不到仲裁丢帧。
//
// -----------------------------------------------------------------------
// 【问题二】为什么仲裁失败会打掉云台
//
//   CAN1 上所有电机共用一条总线，标准数据帧按 ID 数值仲裁, ID 越小优先级越高。
//   本工程的帧 ID:
//       0x1FF 发射机构命令   0x205~0x208 发射机构反馈   （优先级高）
//       0x209 / 0x20A 云台反馈                          （优先级高）
//       0x2FE 云台命令                                   （优先级最低）
//   => 云台【自己的反馈帧】都比云台【命令帧】优先。
//   接 5 个电机时反馈帧变多，仲裁冲突变频繁，而优先级最低的 0x2FE
//   正是每次冲突的输家。
//
//   现象链：命令帧断续 -> 电调收到的电流指令不连续 -> 电机一顿一顿;
//   更糟的是电调长时间收不到命令会退出/进入保护 -> 反馈电流掉到 0。
//   台架实测到的 "canY = -55.9 mA 而 ycur = 0" 与该现象链吻合,
//   拔掉发射机构【电源线】而保留 CAN 线的对照实验(反馈帧消失,
//   总线负载下降，仲裁不再冲突)同样吻合。
//
// -----------------------------------------------------------------------
// 【三层设计】（缺一不可）
//
//   (1) 自动重发：hcan1.Init.AutoRetransmission = ENABLE
//       仲裁输掉的帧留在邮箱里继续争取，不再静默丢弃。
//
//   (2) 邮箱所有权：同一组最多保留【一条】在途命令。
//       命令是电流指令，【新的取代旧的】; 让旧帧在邮箱里排队毫无价值,
//       反而会占住邮箱让新帧发不出去。
//       发下一条时缓冲区里是【最新】的内容，所以"跳过本拍"不会丢信息。
//
//   (3) 新鲜度：在途命令超过 CAN1_TX_STALE_MS（2 ms = 一个命令周期）仍未完成,
//       就【请求取消】它; 取消完成后立刻换最新的一条发出去。
//       没有这一条，开启自动重发之后一条卡住的帧会一直占住邮箱。
//
// 【TSR 的 W1C 陷阱】（这是最容易写错的地方）
//   bxCAN 的 TSR 里 RQCPx / TXOKx / ALSTx / TERRx / ABRQx 都是
//   "写 1 清零"(W1C)。而 HAL 的 HAL_CAN_AbortTxRequest() 用的是
//       SET_BIT(hcan->Instance->TSR, CAN_TSR_ABRQ0)
//   SET_BIT 是读改写：先把整个 TSR 读出来 OR 上 ABRQ, 再写回去。
//   读出来的那些完成标志被一起写回 1 => 【被误清】,
//   于是"这帧到底发成功没有"就永远统计不到了。
//   => 本模块所有对 TSR 的写操作都【只写目标位】：
//       hcan1.Instance->TSR = CAN_TSR_ABRQ0 << (8U * i);
//   写 0 对 W1C 位没有任何影响，所以只写目标位是安全的。
// =======================================================================

#define CAN1_TX_MAILBOX_COUNT 3U
#define CAN1_TX_GROUP_NONE 0xFFU

// 【2026-11-25】CAN1 发送链路的看门狗与自愈。
//
// 【为什么要做这件事 —— 2026-11-24 22:53 日志(225329)给出的证据】
//   底盘四轮在 CAN1 上【有反馈】：轮速读数是整数 RPM 换算出来的
//   (13.285 / 19.93 / 26.57 mrad/s 分别对应电机 2/3/4 RPM)，
//   只有电调回了帧才会有这种数，所以 CAN1 的【接收】是通的，
//   而且 0x201~0x204 这四个 ID 也确实在总线上。
//   但同一个日志里 tx1Done / tx1Drop / tx1Arb【全程为 0】：
//     · 不是"发出去但被丢"      —— 那 tx1Drop 会涨
//     · 不是"仲裁失败"          —— 那 tx1Arb 会涨
//     · 也不是"在途被取消"      —— 那 tx1Drop 同样会涨
//   三者同时为 0，只有一个解释：
//     【0x200 帧从来没有被成功放进 HAL 的发送邮箱】，
//   即 HAL_CAN_AddTxMessage() 每次都返回 HAL_ERROR。
//   HAL 那边只有两种可能：
//     (a) hcan->State 不是 HAL_CAN_STATE_READY
//         （error passive / bus-off 之后 HAL 状态会卡在 ERROR，
//           此时 AddTxMessage 直接 return HAL_ERROR，RX 却还能收）
//     (b) 三个发送邮箱全被"在途"的帧占死
//         （总线上没人 ACK 时，硬件会一直重发，帧永远不完成）
//
// 【本模块的应对】
//   1) 底盘 0x200 帧【无条件发送】，不再等"电调应答过"（见下方发送循环）。
//   2) 每 100 ms 检查一次：尝试发送过、但 300 ms 内一次都没成功上总线
//      ⇒ 认定外设状态卡死 ⇒ 取消在途请求 + 清邮箱账本 + 复位 ESR 错误标志
//      + 把 HAL 状态拉回 READY。
//   3) 一切动作都计数，遥测里能直接看到"自愈了几次"。
//
// 【为什么原来那个"有应答才发"的门控在整车上是危险的】
//   台架上 CAN1 上什么都没有，门控是为了省总线负载。
//   但整车上 CAN1 只有底盘四轮，0x200 永远是有效帧 ——
//   而门控一旦因为"电调还没应答"而关上，就再也打不开：
//   电调收不到命令 ⇒ 不应答 ⇒ 门控不开 ⇒ 永远收不到命令。
//   这是一个自锁。整车上必须无条件发。
volatile uint32_t CAN1_Recovery_Count = 0U;
volatile uint32_t CAN1_Tx_Last_Attempt_Tick = 0U;
// CAN2 的同名量：看门狗判据要区分"还在发"和"发出去了"。
volatile uint32_t CAN2_Tx_Last_Attempt_Tick = 0U;

// 【2026-11-22】总线编号。
//   队友把【云台 + 发射机构】从 CAN1 搬到了 CAN2，底盘留在 CAN1。
//   Fix40 的整套"邮箱所有权 + 仲裁判决"机制原本只挂在 hcan1 上，
//   于是云台/发射机构搬到 CAN2 之后：
//     · 拿不到邮箱所有权（同一组最多一条在途命令），
//     · 拿不到过期帧取消，
//     · 所有 TX 计数器都不再统计它们 —— 丢帧【完全看不见】。
//   ⇒ 这里把整套机制改成【按总线索引】，两条总线一视同仁。
#define CAN_BUS_COUNT      2U
#define CAN_BUS_1          0U
#define CAN_BUS_2          1U

// bxCAN 的 TSR 位布局（ST CMSIS 定义，与硬件一致）：
//   bit 0   RQCP0   bit 1  TXOK0   bit 2  ALST0   bit 3  TERR0   bit 7  ABRQ0
//   bit 8   RQCP1   bit 9  TXOK1   bit 10 ALST1   bit 11 TERR1   bit 15 ABRQ1
//   bit 16  RQCP2   bit 17 TXOK2   bit 18 ALST2   bit 19 TERR2   bit 23 ABRQ2
//   bit 24:25 CODE   bit 26 TME0   bit 27 TME1    bit 28 TME2
// => 邮箱 i 的状态位【按 8 步进】（RQCP/TXOK/ALST/TERR 在 8i..8i+3, ABRQ 在 8i+7）,
//    但 TME 是【连续字段】(26/27/28), 不能用 << (8*i) !
//    若误写成 CAN_TSR_TME0 << (8U * i), 对 i=1,2 会算出 bit 34 / bit 42（非法位）,
//    结果是"邮箱 1/2 永远被判断成不空" -> 永远发不出去。下面的断言把这条钉死。
static_assert(CAN_TSR_RQCP1_Pos == (CAN_TSR_RQCP0_Pos + 8), "TSR mailbox stride");
static_assert(CAN_TSR_TXOK1_Pos == (CAN_TSR_TXOK0_Pos + 8), "TSR mailbox stride");
static_assert(CAN_TSR_ALST1_Pos == (CAN_TSR_ALST0_Pos + 8), "TSR mailbox stride");
static_assert(CAN_TSR_TERR1_Pos == (CAN_TSR_TERR0_Pos + 8), "TSR mailbox stride");
static_assert(CAN_TSR_ABRQ1_Pos == (CAN_TSR_ABRQ0_Pos + 8), "TSR abort bit stride");
static_assert(CAN_TSR_RQCP2_Pos == (CAN_TSR_RQCP0_Pos + 16), "TSR mailbox stride");
static_assert(CAN_TSR_TME1_Pos == (CAN_TSR_TME0_Pos + 1), "TME is a contiguous field");
static_assert(CAN_TSR_TME2_Pos == (CAN_TSR_TME0_Pos + 2), "TME is a contiguous field");

// 邮箱 i 是否空闲（TME 是连续字段，单独处理）
static inline uint32_t CAN1_TSR_TME_Mask(uint8_t i)
{
    return (1UL << (CAN_TSR_TME0_Pos + i));
}

typedef struct {
    uint8_t group;        // 0=0x200, 1=0x1FF, 2=0x2FE, 0xFF=空闲
    uint8_t aborting;     // 已请求取消
    uint32_t enqueue_tick;
} CAN1_Mailbox_State;

// 【2026-11-22】改成按总线索引：CAN_Tx_Mailbox[总线][邮箱]。
//   之前只有 CAN_Tx_Mailbox[3]，只服务 hcan1。
static CAN1_Mailbox_State CAN_Tx_Mailbox[CAN_BUS_COUNT][CAN1_TX_MAILBOX_COUNT];

/**
 * @brief 取总线的编号
 *
 * @param hcan CAN 句柄
 * @return uint8_t CAN_BUS_1 / CAN_BUS_2，不是已知总线返回 0xFF
 */
static uint8_t CAN_Bus_Index(CAN_HandleTypeDef *hcan)
{
    if (hcan == NULL) return 0xFFU;
    if (hcan->Instance == CAN1) return CAN_BUS_1;
    if (hcan->Instance == CAN2) return CAN_BUS_2;
    return 0xFFU;
}

volatile uint32_t CAN1_Tx_HW_Done_Count = 0U;
volatile uint32_t CAN1_Tx_HW_Drop_Count = 0U;
volatile uint32_t CAN1_Tx_HW_Arb_Count = 0U;
volatile uint32_t CAN1_Tx_HW_Abort_Count = 0U;
volatile uint32_t CAN1_Tx_HW_Skip_Count = 0U;
volatile uint32_t CAN1_Tx_HW_Last_Tick = 0U;
volatile uint32_t CAN1_Gimbal_Tx_HW_Done_Count = 0U;
volatile uint32_t CAN1_Gimbal_Tx_HW_Drop_Count = 0U;
volatile uint32_t CAN1_Gimbal_Tx_HW_Arb_Count = 0U;
volatile uint32_t CAN1_Yaw_Rx_Count = 0U;
volatile uint32_t CAN1_Pitch_Rx_Count = 0U;
volatile uint32_t CAN1_Yaw_Rx_Last_Tick = 0U;
volatile uint32_t CAN1_Pitch_Rx_Last_Tick = 0U;

// 各指令帧组的计数（组号与帧 ID 的对应关系见 drv_can.h）
volatile uint32_t CAN1_Tx_0x200_OK_Count = 0U;
volatile uint32_t CAN1_Tx_0x200_Fail_Count = 0U;
volatile uint32_t CAN1_Tx_0x1FF_OK_Count = 0U;
volatile uint32_t CAN1_Tx_0x1FF_Fail_Count = 0U;
// 2026-12-23 互换：底盘 0x200 命令帧改走 CAN2。
volatile uint32_t CAN2_Tx_0x200_OK_Count = 0U;
volatile uint32_t CAN2_Tx_0x200_Fail_Count = 0U;
volatile uint32_t CAN1_Rx_0x200_Count = 0U;
volatile uint32_t CAN1_Rx_0x1FF_Count = 0U;
volatile uint32_t CAN1_Rx_0x2FE_Count = 0U;
volatile uint32_t CAN1_Group_Last_Rx_Tick[3] = {0U, 0U, 0U};
volatile uint8_t CAN1_Group_Ever_Alive[3] = {0U, 0U, 0U};

// 0x1FF 组逐电机诊断 （发射机构拨盘/左轮/右轮）
volatile uint32_t CAN1_Rx_0x205_Count = 0U;
volatile uint32_t CAN1_Rx_0x206_Count = 0U;
volatile uint32_t CAN1_Rx_0x207_Count = 0U;
volatile uint32_t CAN1_Rx_0x205_Last_Tick = 0U;
volatile uint32_t CAN1_Rx_0x206_Last_Tick = 0U;
volatile uint32_t CAN1_Rx_0x207_Last_Tick = 0U;

// =======================================================================
// 【2026-11-22 新增】CAN2 的同款判决量。
//
//   2026-12-23 CAN1/CAN2 设备互换后，CAN2 承载【底盘 + 云台 Yaw】：
//     0x200 命令帧 -> 底盘四轮(0x201~0x204)
//     0x2FE 命令帧 -> 云台 Yaw(0x209)
//   （CAN1 承载发射机构 0x1FF + 云台 Pitch 0x2FE）
//
//   CAN 按 ID 仲裁，ID 越小优先级越高 => 0x2FE 是全总线最低优先级，
//   每次仲裁冲突都是输家。NART=1 时输掉的帧【根本没上过总线】。
//   所以 CAN2 上【必须】有和 CAN1 同款的硬件级判决量，否则这一轮的修复
//   依然是盲飞。
// =======================================================================
volatile uint32_t CAN2_Tx_HW_Done_Count = 0U;
volatile uint32_t CAN2_Tx_HW_Drop_Count = 0U;
volatile uint32_t CAN2_Tx_HW_Arb_Count = 0U;
volatile uint32_t CAN2_Tx_HW_Abort_Count = 0U;
volatile uint32_t CAN2_Tx_HW_Skip_Count = 0U;
volatile uint32_t CAN2_Tx_HW_Last_Tick = 0U;
// 仅 0x2FE（云台）组
volatile uint32_t CAN2_Gimbal_Tx_HW_Done_Count = 0U;
volatile uint32_t CAN2_Gimbal_Tx_HW_Drop_Count = 0U;
volatile uint32_t CAN2_Gimbal_Tx_HW_Arb_Count = 0U;
// 仅 0x1FF（发射机构）组——互换后挂在 CAN1 上
volatile uint32_t CAN1_Booster_Tx_HW_Done_Count = 0U;
volatile uint32_t CAN1_Booster_Tx_HW_Drop_Count = 0U;
volatile uint32_t CAN1_Booster_Tx_HW_Arb_Count = 0U;
// 入队结果（只说明"外设接受了发送请求"，不代表真的上了总线）
volatile uint32_t CAN2_Gimbal_Tx_OK_Count = 0U;
volatile uint32_t CAN2_Gimbal_Tx_Fail_Count = 0U;
volatile uint32_t CAN2_Gimbal_Tx_Last_Status = 0U;
volatile uint32_t CAN2_Tx_0x1FF_OK_Count = 0U;
volatile uint32_t CAN2_Tx_0x1FF_Fail_Count = 0U;
// CAN2 上的反馈帧计数与帧龄
volatile uint32_t CAN2_Yaw_Rx_Count = 0U;
volatile uint32_t CAN2_Pitch_Rx_Count = 0U;
volatile uint32_t CAN2_Yaw_Rx_Last_Tick = 0U;
volatile uint32_t CAN2_Pitch_Rx_Last_Tick = 0U;
volatile uint32_t CAN2_Rx_0x205_Count = 0U;
volatile uint32_t CAN2_Rx_0x206_Count = 0U;
volatile uint32_t CAN2_Rx_0x207_Count = 0U;
volatile uint32_t CAN2_Rx_0x205_Last_Tick = 0U;
volatile uint32_t CAN2_Rx_0x206_Last_Tick = 0U;
volatile uint32_t CAN2_Rx_0x207_Last_Tick = 0U;
volatile uint32_t CAN2_Rx_0x200_Count = 0U;
volatile uint32_t CAN2_Rx_0x1FF_Count = 0U;
volatile uint32_t CAN2_Rx_0x2FE_Count = 0U;
volatile uint32_t CAN2_Group_Last_Rx_Tick[3] = {0U, 0U, 0U};
volatile uint8_t CAN2_Group_Ever_Alive[3] = {0U, 0U, 0U};

// 只有当某组电调中至少有一台在总线上应答过，才发送该组的指令帧。
// 台架使用两块独立的 C 板（云台板与发射机构板），每块只承载九个电机中的一部分,
// 因此三个指令帧组中有两个是空帧，只会白白占用一个 CAN 发送邮箱和
// 约 130 us 的总线时间。台架实测：发射机构板的 0x2FE 发送失败率高达 17.7%
// （邮箱满），而云台板为 0 %, 两者唯一的结构性差别就是那两个额外的空帧。
// 该组一旦出现过应答就保持使能（见下方发送循环），使掉线的电调仍能收到
// 电机层为它写的零电流帧。

/**
 * @brief 把电机反馈 ID 映射到它所属的指令帧组
 *
 * @param ID 电机反馈帧标准 ID
 * @return int8_t 组号 (0=0x200, 1=0x1FF, 2=0x2FE), 不属于任何组返回 -1
 */
static int8_t CAN1_Rx_Group(uint16_t ID)
{
    if (ID >= 0x201U && ID <= 0x204U) return 0;
    if (ID >= 0x205U && ID <= 0x208U) return 1;
    if (ID >= 0x209U && ID <= 0x20BU) return 2;
    return -1;
}


/* 私有函数声明 -- */

/* 函数原型声明 -- */

/**
 * @brief 初始化 CAN 总线
 *
 * @param hcan CAN编号
 * @param Callback_Function 处理回调函数
 */
void CAN_Init(CAN_HandleTypeDef *hcan, CAN_Call_Back Callback_Function)
{
    if (hcan == NULL) return;

    // 邮箱账本必须先清成"空闲"：静态数组零初始化后 group=0，
    // 而 0 正好是 0x200 指令帧的组号 —— 会被当成"0x200 还有一条在途"，
    // 于是底盘的指令帧永远发不出去（电机一帧电流都收不到）。
    {
        const uint8_t init_bus = CAN_Bus_Index(hcan);
        if (init_bus < CAN_BUS_COUNT)
        {
            for (uint8_t i = 0U; i < CAN1_TX_MAILBOX_COUNT; ++i)
            {
                CAN_Tx_Mailbox[init_bus][i].group = CAN1_TX_GROUP_NONE;
                CAN_Tx_Mailbox[init_bus][i].aborting = 0U;
                CAN_Tx_Mailbox[init_bus][i].enqueue_tick = 0U;
            }
        }
    }

    if (hcan->Instance == CAN1)
    {
        CAN1_Manage_Object.CAN_Handler = hcan;
        CAN1_Manage_Object.Callback_Function = Callback_Function;

        /* CAN1 是共享总线：所有标准数据帧一次性全收进 FIFO0。
           Mask_ID=0 表示所有 ID 位都是不关心位。不要再给 FIFO1 加一个
           全收滤波器：同一帧电调数据会被分发两次。*/
        CAN_Filter_Mask_Config(hcan, CAN_FILTER(0) | CAN_FIFO_0 | CAN_STDID | CAN_DATA_TYPE, 0, 0);
    }
    else if (hcan->Instance == CAN2)
    {
        CAN2_Manage_Object.CAN_Handler = hcan;
        CAN2_Manage_Object.Callback_Function = Callback_Function;
        // CAN2 同样只用一个全收滤波器; 只有将来某个 CAN2 设备需要独立的
        // FIFO 时，才补上选择性滤波器。
        CAN_Filter_Mask_Config(hcan, CAN_FILTER(14) | CAN_FIFO_0 | CAN_STDID | CAN_DATA_TYPE, 0, 0);
    }

    /* 滤波器必须在退出初始化模式之前配置好。*/
    if (HAL_CAN_Start(hcan) != HAL_OK) return;
    __HAL_CAN_ENABLE_IT(hcan, CAN_IT_RX_FIFO0_MSG_PENDING);
    __HAL_CAN_ENABLE_IT(hcan, CAN_IT_RX_FIFO1_MSG_PENDING);
}

/**
 * @brief 配置 CAN 的滤波器
 *
 * @param hcan CAN编号
 * @param Object_Para 编号[3:] | FIFOx[2:2] | ID类型[1:1] | 帧类型[0:0]
 * @param ID ID
 * @param Mask_ID 屏蔽位(0x7ff, 0x1fffffff)
 */
void CAN_Filter_Mask_Config(CAN_HandleTypeDef *hcan, uint8_t Object_Para, uint32_t ID, uint32_t Mask_ID)
{
    CAN_FilterTypeDef can_filter_init_structure;

    // 看第0位ID, 判断是数据帧还是遥控帧
    // 遥控帧暂不处理
    if (Object_Para & 0x01)
    {
        return;
    }

    // 看第1位ID, 判断是标准帧还是扩展帧
    // 扩展帧暂不处理
    if ((Object_Para & 0x02) >> 1)
    {
        return;
    }

    // 标准帧

    // ID配置，标准帧的ID是11bit, 按规定放在高16bit中的[15:5]位
    // 掩码后ID的高16bit
    can_filter_init_structure.FilterIdHigh = (ID & 0x7FF) << 5;
    // 掩码后ID的低16bit
    can_filter_init_structure.FilterIdLow = 0x0000;
    // 掩码后屏蔽位的高16bit
    can_filter_init_structure.FilterMaskIdHigh = (Mask_ID & 0x7FF) << 5;
    // 掩码后屏蔽位的低16bit
    can_filter_init_structure.FilterMaskIdLow = 0x0000;

    // 滤波器配置
    // 滤波器序号, 0-27, 共28个滤波器, can1是0~13, can2是14~27
    can_filter_init_structure.FilterBank = (Object_Para >> 3) & 0x1F;
    // 滤波器模式，设置ID掩码模式
    can_filter_init_structure.FilterMode = CAN_FILTERMODE_IDMASK;
    // 32位滤波
    can_filter_init_structure.FilterScale = CAN_FILTERSCALE_32BIT;
    // 使能滤波器
    can_filter_init_structure.FilterActivation = ENABLE;

    // 从机模式配置
    // 从机模式选择开始单元，一般均分14个单元给CAN1和CAN2
    can_filter_init_structure.SlaveStartFilterBank = 14;

    // 滤波器绑定FIFOx, 只能绑定一个
    can_filter_init_structure.FilterFIFOAssignment = (Object_Para >> 2) & 0x01;

    HAL_CAN_ConfigFilter(hcan, &can_filter_init_structure);
}

/**
 * @brief 把命令帧 ID 映射到它所属的指令帧组
 *
 * @param ID 命令帧标准 ID
 * @return 组号 (0=0x200, 1=0x1FF, 2=0x2FE), 不属于任何组返回 0xFF
 */
static uint8_t CAN1_Tx_Group_Of(uint16_t ID)
{
    if (ID == 0x200U) return 0U;
    if (ID == 0x1FFU) return 1U;
    if (ID == 0x2FEU) return 2U;
    return CAN1_TX_GROUP_NONE;
}

/**
 * @brief 回收已完成的发送邮箱，并统计硬件级发送结果
 *
 * 必须在 1 kHz 上跑(命令帧是 500 Hz, 但邮箱状态要按拍回收,
 * 否则会把"已经发完的帧"当成"还在途", 白白拖慢下一条命令)。
 *
 * 对 TSR 的写只写目标位：W1C 的位写 0 没有任何影响。
 *
 * 【2026-11-22】改成按总线传参：两条总线各有自己的邮箱状态与计数器。
 *   之前这个函数硬编码 hcan1，云台/发射机构搬到 CAN2 之后，
 *   CAN2 上【一次都没被统计过】—— 丢帧完全不可见。
 */
static void CAN_Tx_Mailbox_Poll(CAN_HandleTypeDef *hcan, uint8_t bus)
{
    if (hcan == NULL || hcan->Instance == NULL) return;
    if (bus >= CAN_BUS_COUNT) return;

    CAN1_Mailbox_State *mb = CAN_Tx_Mailbox[bus];

    // 指针选中该总线对应的计数器
    volatile uint32_t *hw_done = (bus == CAN_BUS_2) ? &CAN2_Tx_HW_Done_Count : &CAN1_Tx_HW_Done_Count;
    volatile uint32_t *hw_drop = (bus == CAN_BUS_2) ? &CAN2_Tx_HW_Drop_Count : &CAN1_Tx_HW_Drop_Count;
    volatile uint32_t *hw_arb  = (bus == CAN_BUS_2) ? &CAN2_Tx_HW_Arb_Count  : &CAN1_Tx_HW_Arb_Count;
    volatile uint32_t *hw_tick = (bus == CAN_BUS_2) ? &CAN2_Tx_HW_Last_Tick  : &CAN1_Tx_HW_Last_Tick;
    volatile uint32_t *g_done  = (bus == CAN_BUS_2) ? &CAN2_Gimbal_Tx_HW_Done_Count : &CAN1_Gimbal_Tx_HW_Done_Count;
    volatile uint32_t *g_drop  = (bus == CAN_BUS_2) ? &CAN2_Gimbal_Tx_HW_Drop_Count : &CAN1_Gimbal_Tx_HW_Drop_Count;
    volatile uint32_t *g_arb   = (bus == CAN_BUS_2) ? &CAN2_Gimbal_Tx_HW_Arb_Count  : &CAN1_Gimbal_Tx_HW_Arb_Count;
    volatile uint32_t *b_done  = (bus == CAN_BUS_1) ? &CAN1_Booster_Tx_HW_Done_Count : (volatile uint32_t *)0;
    volatile uint32_t *b_drop  = (bus == CAN_BUS_1) ? &CAN1_Booster_Tx_HW_Drop_Count : (volatile uint32_t *)0;
    volatile uint32_t *b_arb   = (bus == CAN_BUS_1) ? &CAN1_Booster_Tx_HW_Arb_Count  : (volatile uint32_t *)0;

    const uint32_t tsr = hcan->Instance->TSR;
    uint32_t clear = 0U;
    for (uint8_t i = 0U; i < CAN1_TX_MAILBOX_COUNT; ++i)
    {
        if (mb[i].group == CAN1_TX_GROUP_NONE) continue;
        const uint32_t rqcp = CAN_TSR_RQCP0 << (8U * i);
        if ((tsr & rqcp) == 0U) continue;     // 还没完成
        const uint32_t txok = CAN_TSR_TXOK0 << (8U * i);
        const uint32_t alst = CAN_TSR_ALST0 << (8U * i);
        const uint32_t terr = CAN_TSR_TERR0 << (8U * i);
        const bool ok = (tsr & txok) != 0U;
        const bool arb = (tsr & alst) != 0U;
        const uint8_t g = mb[i].group;
        if (ok)
        {
            ++(*hw_done);
            *hw_tick = HAL_GetTick();
            if (g == 2U) ++(*g_done);
            if ((g == 1U) && (b_done != (volatile uint32_t *)0)) ++(*b_done);
        }
        else
        {
            ++(*hw_drop);
            if (g == 2U) ++(*g_drop);
            if ((g == 1U) && (b_drop != (volatile uint32_t *)0)) ++(*b_drop);
        }
        if (arb)
        {
            ++(*hw_arb);
            if (g == 2U) ++(*g_arb);
            if ((g == 1U) && (b_arb != (volatile uint32_t *)0)) ++(*b_arb);
        }
        clear |= rqcp | txok | alst | terr;
        mb[i].group = CAN1_TX_GROUP_NONE;
        mb[i].aborting = 0U;
    }
    if (clear != 0U) { hcan->Instance->TSR = clear; }

    // 预清空闲邮箱的状态位：这些位是 W1C, 复用邮箱时必须先清干净,
    // 否则会读到上一帧遗留的 TXOK, 把本次的失败误判成成功。
    const uint32_t tsr2 = hcan->Instance->TSR;
    uint32_t pre = 0U;
    for (uint8_t i = 0U; i < CAN1_TX_MAILBOX_COUNT; ++i)
    {
        if (mb[i].group != CAN1_TX_GROUP_NONE) continue;
        const uint32_t tme = CAN1_TSR_TME_Mask(i);
        if ((tsr2 & tme) == 0U) continue;     // 还占着
        pre |= (CAN_TSR_RQCP0 | CAN_TSR_TXOK0 | CAN_TSR_ALST0 | CAN_TSR_TERR0) << (8U * i);
    }
    if (pre != 0U) { hcan->Instance->TSR = pre; }
}

/**
 * @brief 发送数据帧
 *
 * @param hcan CAN编号
 * @param ID ID
 * @param Data 被发送的数据指针
 * @param Length 长度
 * @return 执行状态
 */
uint8_t CAN_Send_Data(CAN_HandleTypeDef *hcan, uint16_t ID, uint8_t *Data, uint16_t Length)
{
    CAN_TxHeaderTypeDef tx_header;
    uint32_t used_mailbox;

    //检测传参是否正确
    assert_param(hcan != NULL);

    tx_header.StdId = ID;
    tx_header.ExtId = 0;
    tx_header.IDE = 0;
    tx_header.RTR = 0;
    tx_header.DLC = Length;

    // ------------------------------------------------------------------
    // 同一组最多保留【一条】在途命令 + 新鲜度取消
    // ------------------------------------------------------------------
    // 【2026-11-22】原来这里是 `(hcan == &hcan1)`，云台/发射机构搬到 CAN2 之后
    // 它们【拿不到这套保护】：仲裁输掉的帧会一直占着邮箱、过期帧不会被取消、
    // 而且所有计数器都不统计它们。现在改成按总线索引，两条总线一视同仁。
    const uint8_t bus = CAN_Bus_Index(hcan);
    const uint8_t group = CAN1_Tx_Group_Of(ID);
    if ((bus < CAN_BUS_COUNT) && (group != CAN1_TX_GROUP_NONE))
    {
        CAN1_Mailbox_State *mb = CAN_Tx_Mailbox[bus];
        volatile uint32_t *abort_cnt = (bus == CAN_BUS_2) ? &CAN2_Tx_HW_Abort_Count : &CAN1_Tx_HW_Abort_Count;
        volatile uint32_t *skip_cnt  = (bus == CAN_BUS_2) ? &CAN2_Tx_HW_Skip_Count  : &CAN1_Tx_HW_Skip_Count;

        int8_t in_flight = -1;
        for (uint8_t i = 0U; i < CAN1_TX_MAILBOX_COUNT; ++i)
        {
            if (mb[i].group == group) { in_flight = static_cast<int8_t>(i); break; }
        }
        if (in_flight >= 0)
        {
            const uint32_t age = HAL_GetTick() - mb[in_flight].enqueue_tick;
            // 硬件说这个邮箱已经空了（TME=1）：那条帧要么已经上了总线，
            // 要么已经被取消。账本必须跟着清 —— 否则这一组会被永久当成
            // "还在途"，它的指令帧再也发不出去（电机一帧电流都收不到）。
            if (((hcan->Instance->TSR & CAN1_TSR_TME_Mask((uint8_t)in_flight)) != 0U) &&
                (age >= 1U))
            {
                mb[in_flight].group = CAN1_TX_GROUP_NONE;
                mb[in_flight].aborting = 0U;
                in_flight = -1;
            }
        }
        if (in_flight >= 0)
        {
            // 上一条还在途。命令是电流指令，新的取代旧的,
            // 让旧帧继续排队毫无价值，反而占住邮箱。
            const uint32_t age = HAL_GetTick() - mb[in_flight].enqueue_tick;
            if ((age >= (uint32_t)CAN1_TX_STALE_MS) &&
                (mb[in_flight].aborting == 0U))
            {
                // 【W1C 安全】只写 ABRQ 这一次邮箱的位。
                //   不能用 HAL_CAN_AbortTxRequest(): 它是 SET_BIT（读改写）,
                //   会把读到的 RQCP/TXOK 一起写回去从而误清完成标志。
                hcan->Instance->TSR = (CAN_TSR_ABRQ0 << (8U * (uint32_t)in_flight));
                mb[in_flight].aborting = 1U;
                ++(*abort_cnt);
            }
            ++(*skip_cnt);
            // 本拍不发。等旧帧完成（或被取消）后，下一次发送用的就是
            // 缓冲区里的【最新】内容，所以这里跳过不会丢信息。
            return static_cast<uint8_t>(HAL_BUSY);
        }
    }

    const HAL_StatusTypeDef status = HAL_CAN_AddTxMessage(hcan, &tx_header, Data, &used_mailbox);
    if ((bus < CAN_BUS_COUNT) && (group != CAN1_TX_GROUP_NONE) && (status == HAL_OK))
    {
        // 记录这个邮箱属于哪一组、什么时候入队（供新鲜度判据用）。
        CAN1_Mailbox_State *mb = CAN_Tx_Mailbox[bus];
        uint8_t idx = 0U;
        while (((used_mailbox >> idx) & 1U) == 0U) { ++idx; }
        if (idx < CAN1_TX_MAILBOX_COUNT)
        {
            mb[idx].group = group;
            mb[idx].aborting = 0U;
            mb[idx].enqueue_tick = HAL_GetTick();
        }
    }
    if (bus == CAN_BUS_1)
    {
        // 每个指令帧组都要计数，不能只统计 0x2FE。发射机构板需要
        // 0x1FF 的计数，才能把"电调根本没收到命令"与"电调收到了却不应答"
        // 这两种情况区分开。
        // 2026-12-23 互换后 CAN1 发 0x1FF（发射机构）与 0x2FE（云台 Pitch）；
        // 0x200 已搬到 CAN2（CAN1_Tx_0x200_* 保留但不再增长）。
        if (ID == 0x2FEU)
        {
            CAN1_Gimbal_Tx_Last_Status = static_cast<uint32_t>(status);
            if (status == HAL_OK) ++CAN1_Gimbal_Tx_OK_Count;
            else ++CAN1_Gimbal_Tx_Fail_Count;
        }
        if (ID == 0x200U)
        {
            if (status == HAL_OK) ++CAN1_Tx_0x200_OK_Count;
            else ++CAN1_Tx_0x200_Fail_Count;
        }
        else if (ID == 0x1FFU)
        {
            if (status == HAL_OK) ++CAN1_Tx_0x1FF_OK_Count;
            else ++CAN1_Tx_0x1FF_Fail_Count;
        }
    }
    else if (bus == CAN_BUS_2)
    {
        // 【2026-11-22 新增】CAN2 的入队计数。
        // 2026-12-23 互换后 CAN2 同时跑 0x200（底盘）与 0x2FE（云台 Yaw）
        // 两组命令帧，两组都要计数，否则分不清"云台没收到"和"底盘没收到"。
        if (ID == 0x2FEU)
        {
            CAN2_Gimbal_Tx_Last_Status = static_cast<uint32_t>(status);
            if (status == HAL_OK) ++CAN2_Gimbal_Tx_OK_Count;
            else ++CAN2_Gimbal_Tx_Fail_Count;
        }
        if (ID == 0x200U)
        {
            if (status == HAL_OK) ++CAN2_Tx_0x200_OK_Count;
            else ++CAN2_Tx_0x200_Fail_Count;
        }
        else if (ID == 0x1FFU)
        {
            if (status == HAL_OK) ++CAN2_Tx_0x1FF_OK_Count;
            else ++CAN2_Tx_0x1FF_Fail_Count;
        }
    }
    return static_cast<uint8_t>(status);
}
/**
 * @brief CAN 总线自愈：外设状态卡死时把它拉回来
 *
 * @param hcan CAN 句柄
 * @param bus  总线编号
 *
 * @note 只做【不改变位时序、不改变滤波器配置】的动作：
 *   ① 取消三个发送邮箱里的在途请求（ABRQ 是 W1C，只写目标位）；
 *   ② 清掉本模块记录的邮箱归属（否则下一次发送会因为"上一帧还在途"被跳过）；
 *   ③ 清 ESR 里的 error-passive / warning / bus-fault 标志；
 *   ④ HAL 状态被卡在 ERROR 时强行拉回 READY
 *      —— HAL_CAN_AddTxMessage() 只在 State == READY/LISTENING 时才肯收帧，
 *         一旦卡在 ERROR，它会永远 return HAL_ERROR，而接收完全不受影响，
 *         这正是"能收到电调反馈、一帧命令都发不出去"的成因。
 */
static void CAN_Recover_Bus(CAN_HandleTypeDef *hcan, uint8_t bus)
{
    if (hcan == NULL || hcan->Instance == NULL) return;
    if (bus >= CAN_BUS_COUNT) return;

    // ① 取消在途请求。只写 ABRQ 位，W1C，不会误清别的完成标志。
    hcan->Instance->TSR = (CAN_TSR_ABRQ0 << 0) |
                          (CAN_TSR_ABRQ1 << 8) |
                          (CAN_TSR_ABRQ2 << 16);

    // ② 清邮箱账本
    for (uint8_t i = 0U; i < CAN1_TX_MAILBOX_COUNT; ++i)
    {
        CAN_Tx_Mailbox[bus][i].group = CAN1_TX_GROUP_NONE;
        CAN_Tx_Mailbox[bus][i].aborting = 0U;
    }

    // ③ 清错误标志（EPVF=error passive、EWGF=warning error，都是 W1C）
    //    BOFF 是只读位（由硬件在恢复后自己清），不能写。
    hcan->Instance->ESR = (CAN_ESR_EPVF | CAN_ESR_EWGF);

    // ④ HAL 状态
    if (hcan->State != HAL_CAN_STATE_READY)
    {
        hcan->State = HAL_CAN_STATE_READY;
        hcan->ErrorCode = 0U;
    }

    if (bus == CAN_BUS_1) { ++CAN1_Recovery_Count; }
}

/**
 * @brief CAN 的 TIM 定时器中断发送回调函数
 *
 */
void TIM_CAN_PeriodElapsedCallback()
{
    static int mod10 = 0;

    // 邮箱回收与硬件级发送统计必须【每 1 ms 跑一次】。
    //   下面命令帧是 500 Hz（分频），但邮箱状态必须按拍回收：
    //   否则一条已经发完的帧会被当成"还在途", 白白占住邮箱 2 ms,
    //   下一个命令周期只能跳过 —— 有效命令频率会掉到 250 Hz。
    // 台架版只初始化 CAN1，只回收 CAN1；正常版两条总线都回收。
#if LAUNCHER_BENCH
    // 台架版：CAN1（发射机构+Pitch）与 CAN2（Yaw）都回收邮箱。
    CAN_Tx_Mailbox_Poll(&hcan1, CAN_BUS_1);
    CAN_Tx_Mailbox_Poll(&hcan2, CAN_BUS_2);
#else
    CAN_Tx_Mailbox_Poll(&hcan1, CAN_BUS_1);
    CAN_Tx_Mailbox_Poll(&hcan2, CAN_BUS_2);
#endif

    mod10++;

#if CAN1_TX_DIVIDER_ENABLE
    // 指令帧降到 500 Hz。
    //   总线负载预算：7 个 ESC 的反馈帧 5600 帧/s + 本机 2 帧 x 1000 Hz 时,
    //   负载约 69%, 邮箱经常满 -> 0x1FF 指令帧 14.2% 发送失败。
    //   指令帧降到 500 Hz 后负载降到约 60%。DJI ESC 会保持上一条指令,
    //   500 Hz 对电流环完全够用。
    static uint8_t tx_div = 0U;
    if (tx_div)
    {
        tx_div = 0U;
        return;
    }
    tx_div = 1U;
#endif

    // 指令帧分组（与 USTC Motor_DJI::allocate_tx_data 一致）：
    // 0x200: 底盘 C620, ID 0x201..0x204;
    // 0x1FF: 拨盘 M2006/C610 ID 0x205 + 直驱 GM3508/C620 ID 0x206,0x207;
    // 0x2FE: GM6020, 反馈 ID 0x209/0x20A, 采用 USTC 2023 版电流驱动。
    // 2023 版驱动按反馈 ID 决定指令帧组：0x205..0x208 用 0x1FE,
    // 而 0x209..0x20B 用 0x2FE。本工程选定的云台 ID 属于后者。
    //
    // 2026-12-23 CAN1/CAN2 设备互换后的分配：
    //   CAN1 = 发射机构（0x205~0x207，命令 0x1FF）+ 云台 Pitch（0x20A，命令 0x2FE）
    //   CAN2 = 底盘四轮（0x201~0x204，命令 0x200）+ 云台 Yaw（0x209，命令 0x2FE）
    // 各命令帧缓冲由电机 Init(&hcanX, ...) 自动选到该总线的 CANx_0x1ff/0x200/0x2fe，
    // 所以必须发到对应的总线，发错总线电机收不到指令。
    // 不做 "有应答才发" 的门控：整车上这些帧都是有效命令，门控一旦关上会自锁
    //（电调没收到命令 ⇒ 不回帧 ⇒ 门控不开 ⇒ 永远收不到命令）。

#if LAUNCHER_BENCH
    // ── 台架版 CAN1：发射机构 0x1FF（拨盘 0x205 + 摩擦轮 0x206/0x207）──
    // 台架同时驱动云台 pitch（0x20A）与 yaw（0x209），命令帧都在 0x2FE：
    //   CAN1: Pitch bytes 2~3 + 发射机构 0x1FF
    //   CAN2: Yaw   bytes 0~1
    // 两轴指令字节互相同步到两条总线，电调接错总线也能收到自己的那份。
    CAN1_Tx_Last_Attempt_Tick = HAL_GetTick();
    CAN_Send_Data(&hcan1, 0x1ff, CAN1_0x1ff_Tx_Data, 8);
    CAN1_0x2fe_Tx_Data[0] = CAN2_0x2fe_Tx_Data[0];
    CAN1_0x2fe_Tx_Data[1] = CAN2_0x2fe_Tx_Data[1];
    CAN_Send_Data(&hcan1, 0x2fe, CAN1_0x2fe_Tx_Data, 8);

    // ── CAN1 看门狗 ──────────────────────────────────────────────
    {
        static uint32_t last_watchdog_tick = 0U;
        const uint32_t now = HAL_GetTick();
        if ((now - last_watchdog_tick) >= 100U)
        {
            last_watchdog_tick = now;
            if ((now - CAN1_Tx_Last_Attempt_Tick) < 300U &&
                (now - CAN1_Tx_HW_Last_Tick) > 300U)
            {
                CAN_Recover_Bus(&hcan1, CAN_BUS_1);
            }
        }
    }

    // ── 台架版 CAN2：云台 Yaw 0x2FE（GM6020 0x209，2023 电流驱动，bytes 0~1）──
    CAN2_Tx_Last_Attempt_Tick = HAL_GetTick();
    CAN2_0x2fe_Tx_Data[2] = CAN1_0x2fe_Tx_Data[2];
    CAN2_0x2fe_Tx_Data[3] = CAN1_0x2fe_Tx_Data[3];
    CAN_Send_Data(&hcan2, 0x2fe, CAN2_0x2fe_Tx_Data, 8);

    // ── CAN2 看门狗：与 CAN1 对称 ────────────────────────────────
    {
        static uint32_t last_watchdog_tick = 0U;
        const uint32_t now = HAL_GetTick();
        if ((now - last_watchdog_tick) >= 100U)
        {
            last_watchdog_tick = now;
            if ((now - CAN2_Tx_Last_Attempt_Tick) < 300U &&
                (now - CAN2_Tx_HW_Last_Tick) > 300U)
            {
                CAN_Recover_Bus(&hcan2, CAN_BUS_2);
            }
        }
    }
#else /* !LAUNCHER_BENCH */

    // ── CAN1：发射机构 0x1FF + 云台 Pitch 0x2FE ──────────────────────
    //   0x1FF: 发射机构 C620（拨盘 0x205 / 摩擦轮 0x206、0x207）
    //   0x2FE: 云台 GM6020（Pitch 0x20A），用的是
    //          Motor_DJI_GM6020_Driver_Version_2023 的电流驱动，按反馈 ID
    //          落在 0x209~0x20B 这一组，控制帧是 0x2FE 而不是 0x2FF。
    //          Pitch 的电流在 bytes 2~3。
    //   Tx 缓冲由电机 Init(&hcan1, ...) 自动指到 CAN1_0x1ff/0x2fe。
    CAN1_Tx_Last_Attempt_Tick = HAL_GetTick();
    CAN_Send_Data(&hcan1, 0x1ff, CAN1_0x1ff_Tx_Data, 8);
    // Yaw 的 bytes 0~1 从 CAN2 同步过来：两条总线的 0x2FE 载荷保持一致，
    // 云台电调接在哪条总线上都能收到自己 ID 对应的字节。
    CAN1_0x2fe_Tx_Data[0] = CAN2_0x2fe_Tx_Data[0];
    CAN1_0x2fe_Tx_Data[1] = CAN2_0x2fe_Tx_Data[1];
    CAN_Send_Data(&hcan1, 0x2fe, CAN1_0x2fe_Tx_Data, 8);

    // ── CAN1 看门狗：发得出但上不去总线 ⇒ 外设状态卡死 ⇒ 自愈 ──────
    // 判据：最近一次【尝试发送】在 300 ms 以内（说明还在发），
    //       但最近一次【成功上总线】在 300 ms 以外（说明一帧都没成）。
    {
        static uint32_t last_watchdog_tick = 0U;
        const uint32_t now = HAL_GetTick();
        if ((now - last_watchdog_tick) >= 100U)
        {
            last_watchdog_tick = now;
            if ((now - CAN1_Tx_Last_Attempt_Tick) < 300U &&
                (now - CAN1_Tx_HW_Last_Tick) > 300U)
            {
                CAN_Recover_Bus(&hcan1, CAN_BUS_1);
            }
        }
    }

    // ── CAN2：底盘 0x200 + 云台 Yaw 0x2FE ────────────────────────────
    //   0x200: 底盘四轮 C620（反馈 0x201~0x204），载荷 CAN2_0x200_Tx_Data
    //   0x2FE: 云台 GM6020（Yaw 0x209），Yaw 的电流在 bytes 0~1
    //   Tx 缓冲由电机 Init(&hcan2, ...) 自动指到 CAN2_0x200/0x2fe。
    //   不做 "有应答才发" 的门控：整车上这两帧都是有效命令；而且刚上电
    //   若等应答再发，电调收不到指令会停在零电流，反而更难自恢复。
    CAN2_Tx_Last_Attempt_Tick = HAL_GetTick();
    CAN_Send_Data(&hcan2, 0x200, CAN2_0x200_Tx_Data, 8);
    // Pitch 的 bytes 2~3 从 CAN1 同步过来（同样是为了换线不用重烧固件）。
    CAN2_0x2fe_Tx_Data[2] = CAN1_0x2fe_Tx_Data[2];
    CAN2_0x2fe_Tx_Data[3] = CAN1_0x2fe_Tx_Data[3];
    CAN_Send_Data(&hcan2, 0x2fe, CAN2_0x2fe_Tx_Data, 8);

    // ── CAN2 看门狗：与 CAN1 对称 ────────────────────────────────
    // 判据和 CAN1 一样：还在尝试发，但 300 ms 内一帧都没成功上总线 ⇒ 外设状态卡死。
    // 没有它的话，CAN2 一旦卡在 ERROR，HAL_CAN_AddTxMessage 会永远出错，
    // 等电源恢复后也发不出去。
    {
        static uint32_t last_watchdog_tick = 0U;
        const uint32_t now = HAL_GetTick();
        if ((now - last_watchdog_tick) >= 100U)
        {
            last_watchdog_tick = now;
            if ((now - CAN2_Tx_Last_Attempt_Tick) < 300U &&
                (now - CAN2_Tx_HW_Last_Tick) > 300U)
            {
                CAN_Recover_Bus(&hcan2, CAN_BUS_2);
            }
        }
    }
#endif /* !LAUNCHER_BENCH */

    if (mod10 == 10 - 1)
    {
        mod10 = 0;
        // CAN1 超级电容
        // CAN_Send_Data(&hcan1, 0x220, CAN_Supercap_Tx_Data, 8);
    }
}

/**
 * @brief HAL 库 CAN 接收 FIFO0 中断
 *
 * @param hcan CAN编号
 */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    // 选择回调函数
    if (hcan->Instance == CAN1)
    {
        if (HAL_CAN_GetRxMessage(hcan, CAN_FILTER_FIFO0, &CAN1_Manage_Object.Rx_Buffer.Header, CAN1_Manage_Object.Rx_Buffer.Data) == HAL_OK)
        {
            const uint32_t tick = HAL_GetTick();
            // 云台头 DM-IMU-L1 角速度帧（0x2C，主动上报 500 Hz）：只读解码，不参与发电
            if (CAN1_Manage_Object.Rx_Buffer.Header.StdId == DM_IMU_L1_CAN_MST_ID)
            {
                DM_IMU_L1.CAN_Rx_ISR(
                    (uint32_t)CAN1_Manage_Object.Rx_Buffer.Header.StdId,
                    (uint8_t)((CAN1_Manage_Object.Rx_Buffer.Header.IDE == CAN_ID_STD) ? 0U : 1U),
                    (uint8_t)((CAN1_Manage_Object.Rx_Buffer.Header.RTR == CAN_RTR_DATA) ? 0U : 1U),
                    (uint8_t)CAN1_Manage_Object.Rx_Buffer.Header.DLC,
                    CAN1_Manage_Object.Rx_Buffer.Data, tick);
            }
            if (CAN1_Manage_Object.Rx_Buffer.Header.StdId == 0x209U)
            {
                ++CAN1_Yaw_Rx_Count;
                CAN1_Yaw_Rx_Last_Tick = tick;
            }
            else if (CAN1_Manage_Object.Rx_Buffer.Header.StdId == 0x20AU)
            {
                ++CAN1_Pitch_Rx_Count;
                CAN1_Pitch_Rx_Last_Tick = tick;
            }
            // 0x1FF 组逐电机帧计数与帧龄。
            if (CAN1_Manage_Object.Rx_Buffer.Header.StdId == 0x205U)
            {
                ++CAN1_Rx_0x205_Count;
                CAN1_Rx_0x205_Last_Tick = tick;
            }
            else if (CAN1_Manage_Object.Rx_Buffer.Header.StdId == 0x206U)
            {
                ++CAN1_Rx_0x206_Count;
                CAN1_Rx_0x206_Last_Tick = tick;
            }
            else if (CAN1_Manage_Object.Rx_Buffer.Header.StdId == 0x207U)
            {
                ++CAN1_Rx_0x207_Count;
                CAN1_Rx_0x207_Last_Tick = tick;
            }
            // 记录这台电调属于哪个指令帧组，使发送回调能跳过本板上
            // 没有电调的组。
            const int8_t group = CAN1_Rx_Group(CAN1_Manage_Object.Rx_Buffer.Header.StdId);
            if (group >= 0)
            {
                CAN1_Group_Last_Rx_Tick[group] = tick;
                CAN1_Group_Ever_Alive[group] = 1U;
                if (group == 0) ++CAN1_Rx_0x200_Count;
                else if (group == 1) ++CAN1_Rx_0x1FF_Count;
                else ++CAN1_Rx_0x2FE_Count;
            }
            if (CAN1_Manage_Object.Callback_Function != NULL)
                CAN1_Manage_Object.Callback_Function(&CAN1_Manage_Object.Rx_Buffer);
        }
    }
    else if (hcan->Instance == CAN2)
    {
        // ⚠ 必须检查返回值。Rx_Buffer 是 CAN2 上所有电调【共享】的一份,
        //   读失败时 Data[8] 保留的是【上一个到达的帧】（很可能是 0x20A 的），
        //   而回调照样会被调用 —— 于是 Motor_Driver 会拿 Pitch 的数据当自己的,
        //   表现为拨弹抖动/乱转，且只在读失败那一帧出现，极难复现。
        //   CAN1 分支一直有这个判断，CAN2 分支之前漏了。
        if (HAL_CAN_GetRxMessage(hcan, CAN_FILTER_FIFO0,
                                 &CAN2_Manage_Object.Rx_Buffer.Header,
                                 CAN2_Manage_Object.Rx_Buffer.Data) == HAL_OK)
        {
            // DM-IMU-L1 若改接到 CAN2，也在这里只读解码（当前实际接 CAN1）
            if (CAN2_Manage_Object.Rx_Buffer.Header.StdId == DM_IMU_L1_CAN_MST_ID)
            {
                DM_IMU_L1.CAN_Rx_ISR(
                    (uint32_t)CAN2_Manage_Object.Rx_Buffer.Header.StdId,
                    (uint8_t)((CAN2_Manage_Object.Rx_Buffer.Header.IDE == CAN_ID_STD) ? 0U : 1U),
                    (uint8_t)((CAN2_Manage_Object.Rx_Buffer.Header.RTR == CAN_RTR_DATA) ? 0U : 1U),
                    (uint8_t)CAN2_Manage_Object.Rx_Buffer.Header.DLC,
                    CAN2_Manage_Object.Rx_Buffer.Data, HAL_GetTick());
            }
            // DLC 必须是 8：电调反馈固定 8 字节，短帧说明这一帧不完整
            if (CAN2_Manage_Object.Rx_Buffer.Header.DLC == 8U)
            {
                // 【2026-11-22 新增】CAN2 的反馈帧计数与帧龄。
                //   作用：把"命令帧有没有上总线"和"电调有没有回话"分开。
                //   遥测里 tx2Drop 涨而 rx209 不涨 => 命令没发出去；
                //   tx2Done 涨而 rx209 掉 => 电调掉线/供电问题。
                const uint32_t tick = HAL_GetTick();
                const uint16_t sid = CAN2_Manage_Object.Rx_Buffer.Header.StdId;
                if (sid == 0x209U)
                {
                    ++CAN2_Yaw_Rx_Count;
                    CAN2_Yaw_Rx_Last_Tick = tick;
                }
                else if (sid == 0x20AU)
                {
                    ++CAN2_Pitch_Rx_Count;
                    CAN2_Pitch_Rx_Last_Tick = tick;
                }
                else if (sid == 0x205U)
                {
                    ++CAN2_Rx_0x205_Count;
                    CAN2_Rx_0x205_Last_Tick = tick;
                }
                else if (sid == 0x206U)
                {
                    ++CAN2_Rx_0x206_Count;
                    CAN2_Rx_0x206_Last_Tick = tick;
                }
                else if (sid == 0x207U)
                {
                    ++CAN2_Rx_0x207_Count;
                    CAN2_Rx_0x207_Last_Tick = tick;
                }
                const int8_t group = CAN1_Rx_Group(sid);
                if (group >= 0)
                {
                    CAN2_Group_Last_Rx_Tick[group] = tick;
                    CAN2_Group_Ever_Alive[group] = 1U;
                    if (group == 0) ++CAN2_Rx_0x200_Count;
                    else if (group == 1) ++CAN2_Rx_0x1FF_Count;
                    else ++CAN2_Rx_0x2FE_Count;
                }
                if (CAN2_Manage_Object.Callback_Function != NULL)
                    CAN2_Manage_Object.Callback_Function(&CAN2_Manage_Object.Rx_Buffer);
            }
        }
    }
}

/**
 * @brief HAL 库 CAN 接收 FIFO1 中断
 *
 * @param hcan CAN编号
 */
void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    // 选择回调函数
    if (hcan->Instance == CAN1)
    {
        HAL_CAN_GetRxMessage(hcan, CAN_FILTER_FIFO1, &CAN1_Manage_Object.Rx_Buffer.Header, CAN1_Manage_Object.Rx_Buffer.Data);
        CAN1_Manage_Object.Callback_Function(&CAN1_Manage_Object.Rx_Buffer);
    }
    else if (hcan->Instance == CAN2)
    {
        if (HAL_CAN_GetRxMessage(hcan, CAN_FILTER_FIFO1,
                                 &CAN2_Manage_Object.Rx_Buffer.Header,
                                 CAN2_Manage_Object.Rx_Buffer.Data) == HAL_OK)
        {
            if (CAN2_Manage_Object.Rx_Buffer.Header.DLC == 8U &&
                CAN2_Manage_Object.Callback_Function != NULL)
            {
                CAN2_Manage_Object.Callback_Function(&CAN2_Manage_Object.Rx_Buffer);
            }
        }
    }
}

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
