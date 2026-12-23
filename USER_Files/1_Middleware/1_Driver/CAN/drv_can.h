/**
 * @file    drv_can.h
 * @brief   CAN 驱动：仿照 SCUT-Robotlab 改写的 CAN 通信初始化与配置流程，负责 CAN1/CAN2 的收发管理、滤波器配置与发送链路诊断
 * @author  yssickjgd (1345578933@qq.com)
 * @version 1.0
 *
 * @copyright USTC-RoboWalker (c) 2022
 *
 */

#ifndef DRV_CAN_H
#define DRV_CAN_H

/* 头文件包含 ---- */

#include "stm32f4xx_hal.h"

/* 宏定义 -------- */

// 滤波器编号
#define CAN_FILTER(x) ((x) << 3)

// 接收队列
#define CAN_FIFO_0 (0 << 2)

// 标准帧或扩展帧
#define CAN_STDID (0 << 1)

// 数据帧或遥控帧
#define CAN_DATA_TYPE (0 << 0)

/* 类型定义 ------ */

/**
 * @brief CAN 接收帧结构体
 *
 */
typedef struct {
    CAN_RxHeaderTypeDef Header;
    uint8_t Data[8];
}Struct_CAN_Rx_Buffer;

/**
 * @brief CAN 通信接收回调函数数据类型
 *
 */
typedef void (*CAN_Call_Back)(Struct_CAN_Rx_Buffer *);

/**
 * @brief CAN 通信处理结构体
 *
 */
typedef struct{
    CAN_HandleTypeDef *CAN_Handler;
    Struct_CAN_Rx_Buffer Rx_Buffer;
    CAN_Call_Back Callback_Function;
}Struct_CAN_Manage_Object;

/* 外部变量 ------ */

extern CAN_HandleTypeDef hcan1;
extern CAN_HandleTypeDef hcan2;

extern Struct_CAN_Manage_Object CAN1_Manage_Object;
extern Struct_CAN_Manage_Object CAN2_Manage_Object;

extern uint8_t CAN1_0x1ff_Tx_Data[];
extern uint8_t CAN1_0x200_Tx_Data[];
extern uint8_t CAN1_0x2ff_Tx_Data[];
extern uint8_t CAN1_0x2fe_Tx_Data[];
extern uint8_t CAN1_0x1fe_Tx_Data[];  // 适配不同版本的电机固件

extern uint8_t CAN2_0x1ff_Tx_Data[];
extern uint8_t CAN2_0x200_Tx_Data[];
extern uint8_t CAN2_0x2ff_Tx_Data[];
extern uint8_t CAN2_0x2fe_Tx_Data[];
extern uint8_t CAN2_0x1fe_Tx_Data[];

extern uint8_t CAN_Supercap_Tx_Data[];

// CAN1 云台链路诊断量：0x2FE 命令帧的入队结果，以及 0x209/0x20A 反馈帧的到达情况。
// 2026-12-23 CAN1/CAN2 设备互换后：CAN1 = 发射机构 + 云台 Pitch（0x20A），
// CAN2 = 底盘 + 云台 Yaw（0x209）。两条总线的 0x2FE 载荷互为镜像，诊断量两路都保留。
extern volatile uint32_t CAN1_Gimbal_Tx_OK_Count;
extern volatile uint32_t CAN1_Gimbal_Tx_Fail_Count;
extern volatile uint32_t CAN1_Gimbal_Tx_Last_Status;
extern volatile uint32_t CAN1_Yaw_Rx_Count;
extern volatile uint32_t CAN1_Pitch_Rx_Count;
extern volatile uint32_t CAN1_Yaw_Rx_Last_Tick;
extern volatile uint32_t CAN1_Pitch_Rx_Last_Tick;

// 按指令帧组统计的诊断量，用于区分"某一路电机失联"与"整条总线异常"。
//   组 0 = 0x200，底盘 C620，反馈帧 ID 0x201..0x204（互换后在 CAN2）
//   组 1 = 0x1FF，拨盘 C610 + 摩擦轮 C620，反馈帧 ID 0x205..0x208（互换后在 CAN1）
//   组 2 = 0x2FE，云台 GM6020，反馈帧 ID 0x209..0x20A（两条总线各一轴）
extern volatile uint32_t CAN1_Tx_0x200_OK_Count;
extern volatile uint32_t CAN1_Tx_0x200_Fail_Count;
extern volatile uint32_t CAN1_Tx_0x1FF_OK_Count;
extern volatile uint32_t CAN1_Tx_0x1FF_Fail_Count;
extern volatile uint32_t CAN2_Tx_0x200_OK_Count;
extern volatile uint32_t CAN2_Tx_0x200_Fail_Count;
extern volatile uint32_t CAN1_Rx_0x200_Count;
extern volatile uint32_t CAN1_Rx_0x1FF_Count;
extern volatile uint32_t CAN1_Rx_0x2FE_Count;
extern volatile uint32_t CAN1_Group_Last_Rx_Tick[3];  // 各组最近一次收到反馈帧的时刻，用于计算帧龄
extern volatile uint8_t CAN1_Group_Ever_Alive[3];  // 各组是否曾经应答过，决定该组是否需要发送

// 【2026-11-25】CAN1 发送链路自愈相关。
//   CAN1_Recovery_Count : 自愈动作触发次数（>0 说明 CAN1 外设状态真的卡死过）
//   CAN1_Tx_Last_Attempt_Tick : 最近一次【尝试】向 CAN1 发送指令帧的时刻
extern volatile uint32_t CAN1_Recovery_Count;
extern volatile uint32_t CAN1_Tx_Last_Attempt_Tick;
// CAN2 最近一次【尝试】发送的时刻（CAN2 自愈看门狗用）
extern volatile uint32_t CAN2_Tx_Last_Attempt_Tick;

// CAN1 发送链路的硬件级判决量。
//
// 只统计 HAL_CAN_AddTxMessage() 的返回值是不够的：该返回值仅代表帧已写入
// TX 邮箱并请求硬件发送（入队成功），并不代表帧真的上了总线。仲裁与真正的
// 发送发生在入队之后，由硬件完成，返回值管不着。关闭自动重发时，仲裁失败
// 被输掉的帧 HAL 依然返回 HAL_OK，入队统计测不出丢帧。
//
// 下面这组量直接读 TSR 寄存器，测的是硬件的最终结果：
//   TxHW_Done : TSR 的 TXOKx = 1，硬件报告这帧真的发出去了
//   TxHW_Drop : TSR 的 RQCPx = 1 但 TXOKx = 0，请求结束但没发成（被我们取消，或总线错误）
//   TxHW_Arb  : TSR 的 ALSTx = 1，这帧经历过仲裁失败
//   TxHW_Abort: 我们主动请求取消的次数（见 CAN1_TX_STALE_MS）
//   TxHW_Skip : 因"上一帧还在途"而跳过本拍发送的次数
//   TxHW_Last_Tick: 最近一次成功发送的时刻，据此算出的命令帧龄健康时为 0~2 ms
// 有了它们，"命令到底有没有上总线"就有了直接证据。
extern volatile uint32_t CAN1_Tx_HW_Done_Count;
extern volatile uint32_t CAN1_Tx_HW_Drop_Count;
extern volatile uint32_t CAN1_Tx_HW_Arb_Count;
extern volatile uint32_t CAN1_Tx_HW_Abort_Count;
extern volatile uint32_t CAN1_Tx_HW_Skip_Count;
extern volatile uint32_t CAN1_Tx_HW_Last_Tick;
// 仅 0x2FE（云台）组，便于与云台行为直接对拍
extern volatile uint32_t CAN1_Gimbal_Tx_HW_Done_Count;
extern volatile uint32_t CAN1_Gimbal_Tx_HW_Drop_Count;
extern volatile uint32_t CAN1_Gimbal_Tx_HW_Arb_Count;
// 0x1FF 组逐电机诊断（发射机构拨盘/左轮/右轮）。
//   发射机构曾出现"指令已经变了但反馈电流 300~600 ms 之后才变"、
//   以及"指令恒定 2 A 长达 1.8 s 而反馈电流只有 3 mA"的现象，需要确认
//   命令是否真的上了总线。这些计数配合帧龄可以一次分清三种情况：
//   (a) 命令没发出去        -> 发送计数不增长
//   (b) 命令发出去了但被丢  -> 发送计数增长而反馈不动，且帧龄正常
//   (c) 反馈本身是坏数据    -> 帧龄正常但读数不合理
extern volatile uint32_t CAN1_Rx_0x205_Count;
extern volatile uint32_t CAN1_Rx_0x206_Count;
extern volatile uint32_t CAN1_Rx_0x207_Count;
extern volatile uint32_t CAN1_Rx_0x205_Last_Tick;
extern volatile uint32_t CAN1_Rx_0x206_Last_Tick;
extern volatile uint32_t CAN1_Rx_0x207_Last_Tick;

// =======================================================================
// 【2026-11-22 新增】CAN2 的判决量。
//
//   2026-12-23 CAN1/CAN2 设备互换后，CAN2 承载【底盘 + 云台 Yaw】：
//     0x200 命令帧 -> 底盘四轮(0x201~0x204)
//     0x2FE 命令帧 -> 云台 Yaw(0x209)
//   （CAN1 承载发射机构 0x1FF + 云台 Pitch 0x2FE）
//
//   TxHW_Done : 硬件报告【真的上了总线】的帧数 (TSR 的 TXOKx)
//   TxHW_Drop : 没发成的帧数
//   TxHW_Arb  : 经历过仲裁失败的帧数（ALSTx）—— 0x2FE 是全总线最低优先级，
//               这一项只要在涨，就说明命令帧在丢，电调收到的电流指令不连续
//   TxHW_Abort: 过期在途帧被取消的次数
//   TxHW_Skip : 因"上一帧还在途"而跳过本拍发送的次数
//   TxHW_Last_Tick : 最近一次成功上总线的时刻
//
//   判决口径（Fix40 的三层判据）：
//     tx2Done 涨 + tx2Drop 不涨  =>  命令帧确实上总线了
//     tx2Drop 涨                   =>  帧被丢了（仲裁失败或邮箱满）
//     tx2Done 涨 + rx209 掉        =>  电调没回话（掉线/供电），不是发送问题
// =======================================================================
extern volatile uint32_t CAN2_Tx_HW_Done_Count;
extern volatile uint32_t CAN2_Tx_HW_Drop_Count;
extern volatile uint32_t CAN2_Tx_HW_Arb_Count;
extern volatile uint32_t CAN2_Tx_HW_Abort_Count;
extern volatile uint32_t CAN2_Tx_HW_Skip_Count;
extern volatile uint32_t CAN2_Tx_HW_Last_Tick;
extern volatile uint32_t CAN2_Gimbal_Tx_HW_Done_Count;
extern volatile uint32_t CAN2_Gimbal_Tx_HW_Drop_Count;
extern volatile uint32_t CAN2_Gimbal_Tx_HW_Arb_Count;
// 仅 0x1FF（发射机构）组——互换后发射机构在 CAN1，统计挂在 CAN1 上。
extern volatile uint32_t CAN1_Booster_Tx_HW_Done_Count;
extern volatile uint32_t CAN1_Booster_Tx_HW_Drop_Count;
extern volatile uint32_t CAN1_Booster_Tx_HW_Arb_Count;
extern volatile uint32_t CAN2_Gimbal_Tx_OK_Count;
extern volatile uint32_t CAN2_Gimbal_Tx_Fail_Count;
extern volatile uint32_t CAN2_Gimbal_Tx_Last_Status;
extern volatile uint32_t CAN2_Tx_0x1FF_OK_Count;
extern volatile uint32_t CAN2_Tx_0x1FF_Fail_Count;
extern volatile uint32_t CAN2_Yaw_Rx_Count;
extern volatile uint32_t CAN2_Pitch_Rx_Count;
extern volatile uint32_t CAN2_Yaw_Rx_Last_Tick;
extern volatile uint32_t CAN2_Pitch_Rx_Last_Tick;
extern volatile uint32_t CAN2_Rx_0x205_Count;
extern volatile uint32_t CAN2_Rx_0x206_Count;
extern volatile uint32_t CAN2_Rx_0x207_Count;
extern volatile uint32_t CAN2_Rx_0x205_Last_Tick;
extern volatile uint32_t CAN2_Rx_0x206_Last_Tick;
extern volatile uint32_t CAN2_Rx_0x207_Last_Tick;
extern volatile uint32_t CAN2_Rx_0x200_Count;
extern volatile uint32_t CAN2_Rx_0x1FF_Count;
extern volatile uint32_t CAN2_Rx_0x2FE_Count;
extern volatile uint32_t CAN2_Group_Last_Rx_Tick[3];
extern volatile uint8_t CAN2_Group_Ever_Alive[3];

// CAN 指令帧发送周期（1 ms 分频）。
//   总线负载预算的由来：总线上同时挂了 7 个电机（4 底盘 C620 + 3 发射机构），
//   反馈帧约 5600 帧/s，本机再发 2 帧 x 1000 Hz = 2000 帧/s；
//   CAN1 波特率 1 Mbps（Prescaler 3 -> 42MHz/3/14TQ = 1 Mbps），
//   单帧约 91 us -> 负载约 69%，邮箱经常满 -> 0x1FF 指令帧 14.2% 发送失败。
//   把指令帧降到 500 Hz 可以把负载降到约 60%，给邮箱留出余量。
//   置 1 = 500 Hz（默认），置 0 = 1000 Hz。
#define CAN1_TX_DIVIDER_ENABLE 1U

// 指令帧的过期门限，ms。
//   命令周期是 500 Hz = 2 ms，所以一条在途命令超过 2 ms 还没上总线，
//   它就已经被下一条命令取代了 => 请求取消，释放邮箱，换最新的一条发出去。
//   2 ms 是工程选择，不是实测最优值：若统计显示取消过于频繁
//   （txHwAbort 远大于 txHwDone），说明总线负载太高，需要回头看负载预算。
#define CAN1_TX_STALE_MS 2U

/* 函数声明 ------ */

void CAN_Init(CAN_HandleTypeDef *hcan, CAN_Call_Back Callback_Function);

void CAN_Filter_Mask_Config(CAN_HandleTypeDef *hcan, uint8_t Object_Para, uint32_t ID, uint32_t Mask_ID);

uint8_t CAN_Send_Data(CAN_HandleTypeDef *hcan, uint16_t ID, uint8_t *Data, uint16_t Length);

void TIM_CAN_PeriodElapsedCallback();

#endif

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
