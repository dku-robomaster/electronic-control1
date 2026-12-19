/**
 * @file dvc_manifold.cpp
 * @author yssickjgd (1345578933@qq.com)
 * @brief 视觉链路桥接：Jetson ↔ C 板
 * @version 2.0
 * @date 2023-08-29 0.1 23赛季定稿
 * @date 2024-01-18 1.1 新协议
 * @date 2024-07-11 1.2 新协议
 * @date 2026-11-13 2.0 换成视觉框架 protocol.yaml 的帧格式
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

/* Function prototypes -------------------------------------------------------*/

/**
 * @brief 视觉链路初始化
 *
 * @param huart 指定的UART
 * @param __Frame_Header @deprecated 旧协议的帧头标，新协议固定 0xA5，不使用
 */
void Class_Manifold::Init(UART_HandleTypeDef *huart, uint16_t __Frame_Header)
{
    if (huart == nullptr)
    {
        return;
    }

    if (huart->Instance == USART1)
    {
        UART_Manage_Object = &UART1_Manage_Object;
    }
    else if (huart->Instance == USART2)
    {
        UART_Manage_Object = &UART2_Manage_Object;
    }
    else if (huart->Instance == USART3)
    {
        UART_Manage_Object = &UART3_Manage_Object;
    }
    else if (huart->Instance == UART4)
    {
        UART_Manage_Object = &UART4_Manage_Object;
    }
    else if (huart->Instance == UART5)
    {
        UART_Manage_Object = &UART5_Manage_Object;
    }
    else if (huart->Instance == USART6)
    {
        UART_Manage_Object = &UART6_Manage_Object;
    }
    else
    {
        UART_Manage_Object = nullptr;
        return;
    }

    Frame_Header = __Frame_Header;

    // 收发的数据全部清零
    Rx_Buffer_Length = 0;
    memset(&Vision_Data, 0, sizeof(Vision_Data));
    memset(&Assist_Data, 0, sizeof(Assist_Data));
    memset(&Ec_Data, 0, sizeof(Ec_Data));

    Vision_Ver = 0;
    Assist_Ver = 0;
    Vision_Seq_Previous = 0;
    Vision_Seq_Valid = false;

    Pre_Rx_Frame_Count = Rx_Frame_Count;
    Next_Tx_Tick = 0;
}

/**
 * @brief UART通信接收回调函数
 *
 * @param Rx_Data 接收的数据
 * @param Length 接收的长度
 *
 * @note 收到的是"一段字节"，不是"一帧"。
 *       UART 用的是 ReceiveToIdle DMA，一次空闲中断可能带来半帧、
 *       一帧半、或者两帧 —— 所以这里先攒进自己的缓冲，再统一拆帧。
 */
void Class_Manifold::UART_RxCpltCallback(uint8_t *Rx_Data, uint16_t Length)
{
    if (Rx_Data == nullptr || Length == 0)
    {
        return;
    }

    // 防御：一次回调带来的数据不可能超过内部缓冲的容量。
    // （驱动的 DMA 缓冲是 UART_BUFFER_SIZE = 256 字节，比这里小；
    //   但万一以后有人改了驱动，这里不能被带崩 —— 超了就只留最新的那段。）
    if (Length > MANIFOLD_RX_BUFFER_SIZE)
    {
        Rx_Data += (uint16_t)(Length - MANIFOLD_RX_BUFFER_SIZE);
        Length = MANIFOLD_RX_BUFFER_SIZE;
    }

    // 缓冲满了就丢最老的一段（正常链路下不会走到这里）
    if ((uint32_t)Rx_Buffer_Length + Length > MANIFOLD_RX_BUFFER_SIZE)
    {
        uint16_t drop = (uint16_t)((uint32_t)Rx_Buffer_Length + Length - MANIFOLD_RX_BUFFER_SIZE);
        memmove(Rx_Buffer, Rx_Buffer + drop, (size_t)(Rx_Buffer_Length - drop));
        Rx_Buffer_Length = (uint16_t)(Rx_Buffer_Length - drop);
        Resync_Count++;
    }

    memcpy(Rx_Buffer + Rx_Buffer_Length, Rx_Data, Length);
    Rx_Buffer_Length = (uint16_t)(Rx_Buffer_Length + Length);

    Parse_Frames();
}

/**
 * @brief 从 from 开始，找下一个能解出**完整且 CRC 通过**的帧的位置
 *
 * @param from    起始位置
 * @param out_pos 找到时写入帧的起始位置
 * @return true = 找到了
 *
 * @note 这个函数是给"某个候选帧没收全"的情况兜底的。
 *       串口是**有序**字节流：真帧没收全时，它后面不可能先出现一个完整的帧。
 *       所以如果后面确实找得到一个完整且 CRC 正确的帧，
 *       那前面那个"没收全"的候选帧头就是**噪声里的 0xA5**，
 *       得跳过它 —— 不然解析器会一直等一个永远等不齐的帧，链路看起来像死了。
 */
bool Class_Manifold::Find_Next_Valid_Frame(uint16_t from, uint16_t *out_pos)
{
    for (uint16_t i = from; i < Rx_Buffer_Length; i++)
    {
        if (Rx_Buffer[i] != RM_PROTO_SOF)
        {
            continue;
        }
        // 头没收全 → 后面的更不可能完整
        if ((uint32_t)Rx_Buffer_Length - i < RM_PROTO_HEADER_SIZE)
        {
            return false;
        }
        uint16_t payload_len = (uint16_t)((uint16_t)Rx_Buffer[i + 3] |
                                          ((uint16_t)Rx_Buffer[i + 4] << 8));
        if (payload_len > RM_PROTO_MAX_PAYLOAD)
        {
            continue;
        }
        uint16_t total = (uint16_t)(RM_PROTO_HEADER_SIZE + payload_len + RM_PROTO_CRC_SIZE);
        if ((uint32_t)Rx_Buffer_Length - i < total)
        {
            continue;   // 这个也不完整，继续找下一个候选
        }
        uint16_t want = (uint16_t)((uint16_t)Rx_Buffer[i + RM_PROTO_HEADER_SIZE + payload_len] |
                                    ((uint16_t)Rx_Buffer[i + RM_PROTO_HEADER_SIZE + payload_len + 1] << 8));
        uint16_t got = rm_proto_crc16(&Rx_Buffer[i], (uint16_t)(RM_PROTO_HEADER_SIZE + payload_len));
        if (want != got)
        {
            continue;
        }
        *out_pos = i;
        return true;
    }
    return false;
}

/**
 * @brief 从接收缓冲里拆出所有完整帧
 *
 * 拆帧规则（和 Jetson 端 jetson/src/transport.cpp 一致）：
 *   · 从任意位置开始扫帧头 0xA5，前面的垃圾不影响这一帧
 *   · 头没收全 → 等下一批
 *   · 载荷没收全 → 等下一批（但会先看看后面有没有完整的帧，
 *     有的话说明当前这个帧头是噪声 → 见 Find_Next_Valid_Frame 的注释）
 *     ⚠ 这里**不能**用"后面还有别的 0xA5 就是垃圾"这种土办法 ——
 *       载荷里本来就会出现 0xA5 字节，那样会误杀正在收的半帧。
 *   · CRC 不对 → 挪一位重新找帧头（计入 Crc_Error_Count / Resync_Count）
 */
void Class_Manifold::Parse_Frames()
{
    uint16_t pos = 0;

    while (pos < Rx_Buffer_Length)
    {
        bool got_frame = false;
        uint16_t scan = pos;

        while (scan < Rx_Buffer_Length)
        {
            if (Rx_Buffer[scan] != RM_PROTO_SOF)
            {
                scan++;
                continue;
            }

            // 帧头没收全 → 等下一批数据
            if ((uint32_t)Rx_Buffer_Length - scan < RM_PROTO_HEADER_SIZE)
            {
                break;
            }

            uint16_t payload_len = (uint16_t)((uint16_t)Rx_Buffer[scan + 3] |
                                               ((uint16_t)Rx_Buffer[scan + 4] << 8));

            // 长度离谱 → 这根本不是帧头，是垃圾
            if (payload_len > RM_PROTO_MAX_PAYLOAD)
            {
                Resync_Count++;
                scan++;
                continue;
            }

            uint16_t total = (uint16_t)(RM_PROTO_HEADER_SIZE + payload_len + RM_PROTO_CRC_SIZE);

            // 载荷没收全
            if ((uint32_t)Rx_Buffer_Length - scan < total)
            {
                // 先看看后面有没有一个完整的、CRC 正确的帧。
                // 有 → 当前这个帧头是噪声里的 0xA5，跳过它。
                // 没有 → 真的还没收全，等下一批。
                uint16_t next_pos = 0;
                if (Find_Next_Valid_Frame((uint16_t)(scan + 1), &next_pos))
                {
                    Resync_Count++;
                    scan = next_pos;
                    continue;
                }
                break;
            }

            // 完整帧 → 校 CRC
            uint16_t want = (uint16_t)((uint16_t)Rx_Buffer[scan + RM_PROTO_HEADER_SIZE + payload_len] |
                                        ((uint16_t)Rx_Buffer[scan + RM_PROTO_HEADER_SIZE + payload_len + 1] << 8));
            uint16_t got = rm_proto_crc16(&Rx_Buffer[scan], (uint16_t)(RM_PROTO_HEADER_SIZE + payload_len));
            if (want != got)
            {
                Crc_Error_Count++;
                Resync_Count++;
                scan++;
                continue;
            }

            // 解出来了
            Handle_Frame(Rx_Buffer[scan + 1],
                         Rx_Buffer[scan + 2],
                         &Rx_Buffer[scan + RM_PROTO_HEADER_SIZE],
                         payload_len);
            scan = (uint16_t)(scan + total);
            got_frame = true;
            break;
        }

        pos = scan;
        if (!got_frame)
        {
            // 没拆出完整帧：剩下的留在缓冲里等下一批
            break;
        }
    }

    // 丢掉已经处理完 / 已判定为垃圾的部分
    if (pos > 0)
    {
        memmove(Rx_Buffer, Rx_Buffer + pos, (size_t)(Rx_Buffer_Length - pos));
        Rx_Buffer_Length = (uint16_t)(Rx_Buffer_Length - pos);
    }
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
 */
void Class_Manifold::TIM_1000ms_Alive_PeriodElapsedCallback()
{
    // 判断这一秒里有没有收到过**有效帧**
    if (Rx_Frame_Count == Pre_Rx_Frame_Count)
    {
        // 视觉断开连接
        Manifold_Status = Manifold_Status_DISABLE;

        if (UART_Manage_Object != nullptr && UART_Manage_Object->UART_Handler != nullptr)
        {
            // 重新拉起接收（DMA 被噪声打挂过的话，这里能救回来）
            UART_Reinit(UART_Manage_Object->UART_Handler);
        }
    }
    else
    {
        // 视觉保持连接
        Manifold_Status = Manifold_Status_ENABLE;
    }
    Pre_Rx_Frame_Count = Rx_Frame_Count;
}

/**
 * @brief TIM定时器中断：把电控这边的数据（cmd 2）发给视觉
 *
 */
void Class_Manifold::TIM_10ms_Send_PeriodElapsedCallback()
{
    if (UART_Manage_Object == nullptr || UART_Manage_Object->UART_Handler == nullptr)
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
    // 还没到发送时刻
    if ((int32_t)(now - Next_Tx_Tick) < 0)
    {
        return;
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

    // ⚠ 顺序很重要：**先判忙，再往缓冲里写**。
    //   反过来的话，上一帧的 DMA 还在发，缓冲已经被这一帧的内容覆盖掉了，
    //   发出去的就是半新半旧的一团乱码。
    //   这里只能看 gState（发送状态）。HAL_UART_GetState() 会把接收状态也算进去，
    //   而 ReceiveToIdle DMA 下 RxState 一直是 BUSY_RX，
    //   拿它判断会导致**一帧都发不出去**。
    if (UART_Manage_Object->UART_Handler->gState != HAL_UART_STATE_READY)
    {
        // 上一次 DMA 还没发完，这一帧只能丢掉（不能攒着补发，
        // 补发的旧数据对视觉没有意义）。丢了几帧要能看见。
        Tx_Skipped_Count++;
        return;
    }

    // 时间戳由 C 板自己填
    Ec_Data.ts_ms = now;

    uint8_t *tx_buffer = UART_Manage_Object->Tx_Buffer;
    uint16_t length = rm_proto_encode(RM_CMD_EC_TO_VISION,
                                      RM_VER_EC_TO_VISION,
                                      (const uint8_t *)&Ec_Data,
                                      (uint16_t)sizeof(Ec_Data),
                                      tx_buffer,
                                      UART_BUFFER_SIZE);
    if (length == 0)
    {
        return;
    }

    if (UART_Send_Data(UART_Manage_Object->UART_Handler, tx_buffer, length) == HAL_OK)
    {
        Tx_Frame_Count++;
    }
}

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
