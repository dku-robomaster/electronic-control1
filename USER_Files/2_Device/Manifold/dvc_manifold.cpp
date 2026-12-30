/**
 * @file dvc_manifold.cpp
 * @author yssickjgd (1345578933@qq.com)
 * @brief 视觉链路桥接：Jetson ↔ C 板（CAN1 分片传输）
 * @version 2.4
 * @date 2023-08-29 0.1 23赛季定稿
 * @date 2024-01-18 1.1 新协议
 * @date 2024-07-11 1.2 新协议
 * @date 2026-11-13 2.0 换成视觉框架 protocol.yaml 的帧格式
 * @date 2026-12-24 2.1 传输层从 UART 换到 CAN1（A5 帧按 7 字节分片）
 * @date 2026-12-29 2.2 同步 protocol.yaml VER 7（ec_to_vision 32 B 载荷 / 39 B 整帧 / 6 片）
 * @date 2026-12-29 2.3 assist_to_ec VER 3（末尾加 will_hit，54 B 载荷 / 61 B 整帧 / 9 片）
 * @date 2026-12-30 2.4 同步 protocol.yaml VER 8（ec_to_vision 末尾加 self_color：33 B 载荷 / 40 B 整帧 / 6 片）
 *
 * @copyright USTC-RoboWalker (c) 2023-2024
 *
 */

/* Includes ------------------------------------------------------------------*/

#include "dvc_manifold.h"

/* Private macros ------------------------------------------------------------*/

/* Private types -------------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/

/* Private function declarations ---------------------------------------------*/

static_assert(RM_VER_EC_TO_VISION == 8U, "dvc_manifold.cpp 的注释/缓冲按 ec_to_vision VER 8 维护");
static_assert(RM_LEN_EC_TO_VISION == 33U, "ec_to_vision VER 8 固定区应为 33 字节（含末尾 self_color）");
static_assert(RM_PROTO_HEADER_SIZE + RM_LEN_EC_TO_VISION + RM_PROTO_CRC_SIZE == 40U,
              "ec_to_vision VER 8 整帧应为 5+33+2=40 字节");
static_assert(RM_PROTO_HEADER_SIZE + RM_LEN_EC_TO_VISION + RM_PROTO_CRC_SIZE <= 64U,
              "Can_Tx_Buffer 放不下 ec_to_vision 整帧");

/* Function prototypes -------------------------------------------------------*/

/**
 * @brief 视觉链路初始化（CAN1）
 *
 * @param __hcan 绑定的 CAN 句柄（CAN1：&hcan1）
 */
void Class_Manifold::Init(CAN_HandleTypeDef *__hcan)
{
    if (__hcan == nullptr || __hcan->Instance == nullptr)
    {
        CAN_Handler = nullptr;
        return;
    }

    CAN_Handler = __hcan;

    // 收发的数据全部清零
    Rx_Buffer_Length = 0;
    Rx_Expected_Total = 0;
    Rx_Next_Frag = 0;
    memset(Rx_Buffer, 0, sizeof(Rx_Buffer));
    memset(&Vision_Data, 0, sizeof(Vision_Data));
    memset(&Assist_Data, 0, sizeof(Assist_Data));
    memset(&Ec_Data, 0, sizeof(Ec_Data));

    // 发送状态清零
    Can_Tx_Length = 0;
    Can_Tx_Sent = 0;
    Can_Tx_Frag = 0;
    Can_Tx_Pending = false;
    memset(Can_Tx_Buffer, 0, sizeof(Can_Tx_Buffer));

    Vision_Ver = 0;
    Assist_Ver = 0;
    Vision_Seq_Previous = 0;
    Vision_Seq_Valid = false;

    Pre_Vision_Frame_Count = Vision_Frame_Count;
    Next_Tx_Tick = 0;
}

/**
 * @brief CAN1 接收回调：把 0x310 上的分片拼回一帧 A5 帧
 *
 * @param Rx_Frame 收到的 CAN 帧（标准数据帧，DLC=8）
 *
 * @note 分片格式（与 dvc_manifold.h 文件头 2.1 说明一致）：
 *       Data[0] = 分片序号 idx（每个 A5 帧从 0 开始）
 *       Data[1..7] = A5 帧字节流第 7*idx .. 7*idx+6 字节
 *
 *       拼帧规则：
 *         · idx==0 → 丢掉任何未拼完的残帧，重新开始（残帧计数）
 *         · idx!=0 且不连续 / 没有在拼的帧 → 丢弃当前拼帧，等下一个 idx==0
 *         · 拼满后校验 LEN 与 CRC16，通过就交给 Handle_Frame
 *       最后一帧 Data[1..7] 里多出来的补零字节不拼进去（按 A5 帧长度截断）。
 *
 *       这里只做 memcpy + CRC16（≤ 60 字节）+ 结构体拷贝，在 CAN RX 中断里
 *       几微秒完成；和 UART 时代在 DMA 空闲中断里拆帧的耗时同一量级。
 */
void Class_Manifold::CAN_RxCpltCallback(Struct_CAN_Rx_Buffer *Rx_Frame)
{
    if (Rx_Frame == nullptr || CAN_Handler == nullptr)
    {
        return;
    }

    // 只认视觉 → 电控的分片 ID；其它 ID 在 main.cpp 的 switch 里已经分流，不该走到这里
    if (Rx_Frame->Header.StdId != MANIFOLD_CAN_ID_VISION_TO_EC)
    {
        return;
    }

    // 必须标准数据帧、DLC 恰好 8：
    //   短帧里 Data[DLC..7] 是上一个帧的残留字节，拼进去就是脏数据
    if ((Rx_Frame->Header.IDE != 0U) || (Rx_Frame->Header.RTR != 0U) ||
        (Rx_Frame->Header.DLC != MANIFOLD_CAN_FRAME_BYTES))
    {
        Can_Frag_Error_Count++;
        Rx_Buffer_Length = 0;
        Rx_Expected_Total = 0;
        Rx_Next_Frag = 0;
        return;
    }

    const uint8_t frag = Rx_Frame->Data[0];
    const uint8_t *frag_payload = &Rx_Frame->Data[1];

    if (frag == 0U)
    {
        // 新的一帧开始：上一帧没拼完（丢了片 / 被截断 / 发送端重启）的残帧直接丢
        if (Rx_Buffer_Length != 0U)
        {
            Can_Frag_Error_Count++;
        }
        Rx_Buffer_Length = 0;
        Rx_Expected_Total = 0;

        // 首片 7 字节已经覆盖 A5 帧头 5 字节：先验帧头与 LEN，明显不是帧就丢
        if (frag_payload[0] != RM_PROTO_SOF)
        {
            Can_Frag_Error_Count++;
            Rx_Next_Frag = 0;
            return;
        }
        const uint16_t payload_len = (uint16_t)((uint16_t)frag_payload[3] |
                                                ((uint16_t)frag_payload[4] << 8));
        if (payload_len > RM_PROTO_MAX_PAYLOAD)
        {
            Can_Frag_Error_Count++;
            Rx_Next_Frag = 0;
            return;
        }
        Rx_Expected_Total = (uint16_t)(RM_PROTO_HEADER_SIZE + payload_len + RM_PROTO_CRC_SIZE);
    }
    else
    {
        // 分片必须严格按序到达
        if ((Rx_Buffer_Length == 0U) || (frag != Rx_Next_Frag))
        {
            // 有半截拼帧却对不上号 → 丢残帧，等下一个 idx==0
            if (Rx_Buffer_Length != 0U)
            {
                Can_Frag_Error_Count++;
                Rx_Buffer_Length = 0;
                Rx_Expected_Total = 0;
            }
            Rx_Next_Frag = 0;
            return;
        }
    }

    Rx_Next_Frag = (uint8_t)(frag + 1U);

    // 只取属于这一帧的字节：最后一帧里补齐到 8 字节的 0 不算
    uint16_t copy_len = MANIFOLD_CAN_FRAG_BYTES;
    const uint16_t remaining = (uint16_t)(Rx_Expected_Total - Rx_Buffer_Length);
    if (copy_len > remaining)
    {
        copy_len = remaining;
    }
    memcpy(&Rx_Buffer[Rx_Buffer_Length], frag_payload, copy_len);
    Rx_Buffer_Length = (uint16_t)(Rx_Buffer_Length + copy_len);

    if (Rx_Buffer_Length < Rx_Expected_Total)
    {
        return;   // 还没拼满，等下一片
    }

    // 拼满一帧 → 校验 CRC16（覆盖 SOF..PAYLOAD 末尾，不含 CRC 自身）
    const uint16_t body_len = (uint16_t)(Rx_Expected_Total - RM_PROTO_CRC_SIZE);
    const uint16_t want = (uint16_t)((uint16_t)Rx_Buffer[body_len] |
                                     ((uint16_t)Rx_Buffer[body_len + 1U] << 8));
    const uint16_t got = rm_proto_crc16(Rx_Buffer, body_len);
    if (want != got)
    {
        Crc_Error_Count++;
        Resync_Count++;
    }
    else
    {
        const uint16_t payload_len = (uint16_t)((uint16_t)Rx_Buffer[3] |
                                                ((uint16_t)Rx_Buffer[4] << 8));
        Handle_Frame(Rx_Buffer[1],
                     Rx_Buffer[2],
                     &Rx_Buffer[RM_PROTO_HEADER_SIZE],
                     payload_len);
    }

    Rx_Buffer_Length = 0;
    Rx_Expected_Total = 0;
    Rx_Next_Frag = 0;
}

/**
 * @brief 处理一帧
 *
 * @param cmd 命令字
 * @param ver 协议版本
 * @param payload 载荷
 * @param length 载荷长度
 */
void Class_Manifold::Handle_Frame(uint8_t cmd, uint8_t ver, const uint8_t *payload, uint16_t length)
{
    Rx_Frame_Count++;
    Last_Rx_Tick = HAL_GetTick();

    switch (cmd)
    {
    case RM_CMD_VISION_TO_EC:
    {
        // ⚠ 载荷长度必须检查。
        //   CRC 是按**实际收到的字节**算的，所以对方改了字段宽度（比如 seq u16→u32）
        //   CRC 照样通过，但后面的字段全错位了 —— 静默的错数据比丢帧危险得多。
        //   靠长度检查把它变成"可观测的丢帧"。
        if (length < RM_LEN_VISION_TO_EC)
        {
            // 字段不全：丢掉这一帧（缺的字段补 0 反而会像"没有目标"，
            // 不如干脆不更新，省得上层拿到半旧半新的数据）
            Length_Mismatch_Count++;
            break;
        }
        if (length > RM_LEN_VISION_TO_EC)
        {
            // 对方版本更新（字段加在末尾）：只取自己认识的那一段，多出来的忽略
            Length_Mismatch_Count++;
        }

        // 先清零再拷贝：万一对方发的是旧版本（字段少），缺的部分就是 0，
        // valid 之类自然落在 0 上 —— 降级成"没有目标"，比解出垃圾安全。
        Struct_RM_VisionToEc tmp;
        memset(&tmp, 0, sizeof(tmp));
        memcpy(&tmp, payload, (length < sizeof(tmp)) ? (size_t)length : sizeof(tmp));

        Vision_Data = tmp;
        Vision_Ver = ver;
        Vision_Frame_Count++;
        Last_Vision_Tick = Last_Rx_Tick;

        // 丢包统计：seq 每帧 +1，跳了就是丢了
        if (Vision_Seq_Valid)
        {
            uint16_t diff = (uint16_t)(Vision_Data.seq - Vision_Seq_Previous);
            // 只统计"小幅前跳"：
            //   · diff ≥ 0x8000 → 往回跳，是对面重启了（seq 归零），重新对齐，不算丢包
            //   · diff 很大（> 256）→ 对面重启或长时间断链，也不当成丢包
            //     （不然每次 Jetson 重启都会记一笔"丢了 6 万帧"，看着像链路崩了）
            //   · 正常的 65535 → 0 回绕算 diff = 1，不受影响
            if (diff > 1 && diff < 256)
            {
                Lost_Frame_Count += (uint16_t)(diff - 1);
            }
        }
        Vision_Seq_Previous = Vision_Data.seq;
        Vision_Seq_Valid = true;
        break;
    }
    case RM_CMD_ASSIST_TO_EC:
    {
        if (length < RM_LEN_ASSIST_TO_EC)
        {
            Length_Mismatch_Count++;
            break;
        }
        if (length > RM_LEN_ASSIST_TO_EC)
        {
            Length_Mismatch_Count++;
        }

        Struct_RM_AssistToEc tmp;
        memset(&tmp, 0, sizeof(tmp));
        memcpy(&tmp, payload, (length < sizeof(tmp)) ? (size_t)length : sizeof(tmp));

        Assist_Data = tmp;
        Assist_Ver = ver;
        Assist_Frame_Count++;
        Last_Assist_Tick = Last_Rx_Tick;
        break;
    }
    default:
        // 不认识的命令字：忽略。以后协议加新帧，这里也不会崩。
        break;
    }
}

/**
 * @brief TIM定时器中断定期检测视觉是否存活
 *
 * @note CAN 接收是中断驱动的，不需要 UART 时代那种"掉线后重拉 DMA 接收"；
 *       总线级卡死由 drv_can.cpp 的 CAN_Recover_Bus 看门狗处理。
 */
void Class_Manifold::TIM_1000ms_Alive_PeriodElapsedCallback()
{
    // 只按 cmd1（vision_to_ec）判活：它才是云台指令帧。
    // cmd3（assist_to_ec）只是给操作手的提示，单独收到它不能说明云台还在被控制，
    // 否则 Jetson 只发提示不发指令时云台会继续用旧角度。
    if (Vision_Frame_Count == Pre_Vision_Frame_Count)
    {
        // 视觉断开连接
        Manifold_Status = Manifold_Status_DISABLE;
    }
    else
    {
        // 视觉保持连接
        Manifold_Status = Manifold_Status_ENABLE;
    }
    Pre_Vision_Frame_Count = Vision_Frame_Count;
}

/**
 * @brief 把待发 A5 帧的下一片送上 CAN1
 *
 * @note 只在 CAN1 三个发送邮箱全空时才入队一片 —— 把邮箱留给 0x1FF / 0x2FE
 *       两个电机命令帧（drv_can.cpp 的 TIM_CAN 每 2 ms 各发一条）。
 *       如果视觉分片占着邮箱，电机命令的 HAL_CAN_AddTxMessage 会直接失败，
 *       电流指令就断拍了；分片 ID 0x311 的仲裁优先级本来就最低，更不能再占邮箱。
 *
 *       ⚠ 与 TIM2 ISR 里的 CAN_Send_Data 并发调用 HAL_CAN_AddTxMessage：
 *         HAL 选邮箱是"读 TSR → 写邮箱"两步，不加临界区两边可能选中同一个邮箱。
 *         临界区只包住"查空闲 + 入队"这几微秒（PRIMASK 保存/恢复）。
 */
void Class_Manifold::Can_Tx_Pump()
{
    if (CAN_Handler == nullptr || CAN_Handler->Instance == nullptr)
    {
        Can_Tx_Pending = false;
        return;
    }
    if (!Can_Tx_Pending)
    {
        return;
    }

    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    const uint32_t tme_all = (CAN_TSR_TME0 | CAN_TSR_TME1 | CAN_TSR_TME2);
    uint8_t status = (uint8_t)HAL_BUSY;
    if ((CAN_Handler->Instance->TSR & tme_all) == tme_all)
    {
        uint8_t data[MANIFOLD_CAN_FRAME_BYTES] = {0};
        data[0] = Can_Tx_Frag;
        const uint16_t remain = (uint16_t)(Can_Tx_Length - Can_Tx_Sent);
        const uint16_t chunk = (remain > MANIFOLD_CAN_FRAG_BYTES) ? MANIFOLD_CAN_FRAG_BYTES : remain;
        memcpy(&data[1], &Can_Tx_Buffer[Can_Tx_Sent], chunk);
        status = CAN_Send_Data(CAN_Handler, MANIFOLD_CAN_ID_EC_TO_VISION, data, MANIFOLD_CAN_FRAME_BYTES);
        if (status == (uint8_t)HAL_OK)
        {
            Can_Tx_Sent = (uint16_t)(Can_Tx_Sent + chunk);
            Can_Tx_Frag++;
        }
    }

    if (primask == 0U)
    {
        __enable_irq();
    }

    if ((status == (uint8_t)HAL_OK) && (Can_Tx_Sent >= Can_Tx_Length))
    {
        Can_Tx_Pending = false;
        Tx_Frame_Count++;
    }
}

/**
 * @brief 按周期把电控这边的数据（cmd 2）分片发到 CAN1
 *
 * @note 主循环每拍调一次（robot.Loop()）：
 *         · 还没到发送时刻 → 继续把上一帧剩下的分片推完（Can_Tx_Pump）
 *         · 到发送时刻 → 若上一帧还没发完（总线太挤）就丢掉剩余分片、计
 *           Tx_Skipped_Count，这一拍发新编的帧；旧数据对视觉没有意义，不攒着补发
 *       一帧 40 字节（VER 8）= 6 片（5×7+5，最后一片 5 字节有效、2 字节补 0）；
 *       邮箱全空时一片约 100~120 us（1 Mbps），
 *       正常情况下不到 1 ms 就发完，远小于 20 ms 周期。
 */
void Class_Manifold::TIM_10ms_Send_PeriodElapsedCallback()
{
    if (CAN_Handler == nullptr || CAN_Handler->Instance == nullptr)
    {
        return;
    }
    if (Tx_Interval_Ms == 0)
    {
        return;
    }

    uint32_t now = HAL_GetTick();

    // 第一次调用：立刻发一帧
    if (!Tx_Started)
    {
        Tx_Started = true;
        Next_Tx_Tick = now;
    }
    // 还没到发送时刻：把上一帧剩下的分片继续推
    if ((int32_t)(now - Next_Tx_Tick) < 0)
    {
        Can_Tx_Pump();
        return;
    }

    // 到发送时刻：上一帧还没发完 → 剩下的分片丢掉（不补发旧数据），丢帧要能看见
    if (Can_Tx_Pending)
    {
        Tx_Skipped_Count++;
        Can_Tx_Pending = false;
    }

    // 用累加而不是 now + 周期 —— 累加才能保证长期频率准。
    // （主循环 1 ms 调一次的话，用 now + 周期每次都会多抖 1 ms，实际会掉到 48 Hz）
    Next_Tx_Tick += Tx_Interval_Ms;
    // 落后太多就重新对齐（别攒出一串补发的帧）。
    // 判据是"加完周期之后仍然落在过去" → 说明上一次被拖慢了；
    // 如果不重对齐，下一次 1 ms 后就会再发一帧（两帧只隔 1 ms）。
    if ((int32_t)(now - Next_Tx_Tick) >= 0)
    {
        Next_Tx_Tick = now + Tx_Interval_Ms;
    }

    // 时间戳由 C 板自己填
    Ec_Data.ts_ms = now;

    // VER 8：Ec_Data 末尾的 self_color 由 Set_Self_Color() 每拍写入，
    // 这里用 sizeof(Ec_Data)=33 与 RM_VER_EC_TO_VISION=8 自动带进 40 B 整帧。
    const uint16_t length = rm_proto_encode(RM_CMD_EC_TO_VISION,
                                            RM_VER_EC_TO_VISION,
                                            (const uint8_t *)&Ec_Data,
                                            (uint16_t)sizeof(Ec_Data),
                                            Can_Tx_Buffer,
                                            (uint16_t)sizeof(Can_Tx_Buffer));
    if (length == 0)
    {
        return;
    }

    Can_Tx_Length = length;
    Can_Tx_Sent = 0;
    Can_Tx_Frag = 0;
    Can_Tx_Pending = true;

    // 立刻尝试发第一片（邮箱忙就下一拍再推）
    Can_Tx_Pump();
}

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
