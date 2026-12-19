/**
 * @file drv_uart.c
 * @author yssickjgd (1345578933@qq.com)
 * @brief 仿照SCUT-Robotlab改写的UART通信初始化与配置流程
 * @version 0.1
 * @date 2022-08-05
 *
 * @copyright USTC-RoboWalker (c) 2022
 *
 */

/* Includes ------------------------------------------------------------------*/

#include "drv_uart.h"

/* Private macros ------------------------------------------------------------*/

/* Private types -------------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/

bool init_finished = false;

Struct_UART_Manage_Object UART1_Manage_Object = {0};
Struct_UART_Manage_Object UART2_Manage_Object = {0};
Struct_UART_Manage_Object UART3_Manage_Object = {0};
Struct_UART_Manage_Object UART4_Manage_Object = {0};
Struct_UART_Manage_Object UART5_Manage_Object = {0};
Struct_UART_Manage_Object UART6_Manage_Object = {0}; 

/* Private function declarations ---------------------------------------------*/

/* function prototypes -------------------------------------------------------*/

/**
 * @brief 启动 Receive-to-IDLE DMA，并关闭 DMA 半传输中断。
 *
 * 【2026-11-22 恢复】这个助手函数在队友的合并里被删掉了，导致下面两个问题：
 *
 *   (1) HT（半传输）中断被重新打开，而本工程的 DR16 桥接帧是 23 字节、
 *       DMA 缓冲区只有 32 字节（main.cpp: UART_Init(&huart1, ..., 32)）。
 *       保留默认 HT 中断时，一帧 23 字节会在第 16 字节处触发一次 HT 回调，
 *       DMA 被【重启】，整帧被切成两段（16 + 7）。后果：
 *         · 每次回调都要重新拼帧，ISR 开销翻倍；
 *         · 32 字节缓冲区只剩 9 字节余量，两帧连着来就溢出 -> ORE ->
 *           UART_Reinit -> DR16 判 DISABLE -> 云台顿一下、摩擦轮停转。
 *       这正是队友自己在 ita_booster_control.cpp 里写的现象链：
 *       "链路抖一下（>= 100 ms 没字节）-> 本拍 DISABLE -> 摩擦轮按斜坡刹停"。
 *
 *   (2) 队友在 HAL_UART_ErrorCallback 里直接调 HAL_UARTEx_ReceiveToIdle_DMA，
 *       但那个函数开头判 `if (huart->RxState == HAL_UART_STATE_READY)`，
 *       否则直接返回 HAL_BUSY 什么都不做 —— 而 DMA 出错时 HAL 已经把
 *       传输中止了，RxState 还停在 BUSY_RX，所以"重新拉起来"其实是空操作，
 *       链路直接死掉。⇒ 错误回调里必须先 Abort 把 RxState 复位回 READY。
 *
 * 控制接收只需要 IDLE / Transfer-Complete 事件，HT 完全可以关掉。
 */
static HAL_StatusTypeDef UART_Start_ReceiveToIdle_DMA(
    UART_HandleTypeDef *huart, uint8_t *buffer, uint16_t length)
{
    if (huart == nullptr || buffer == nullptr || length == 0 || huart->hdmarx == nullptr)
    {
        return HAL_ERROR;
    }

    // ------------------------------------------------------------------
    // 【2026-11-27 第十七轮】启动前【先清掉残留的错误标志】。
    //
    // 【实测根因】台架版 booster_telemetry_20261127_161023.csv：
    //   41 帧判定 DR16 掉线（mok=1），全部发生在摩擦轮高速旋转后的
    //   【急刹】时刻（frL 从 717 rad/s 掉到 0，frLcmd=-1200 mA）。
    //   摩擦轮急刹时电源/地线被大电流拉出尖峰，UART 收到 ORE/FE，
    //   HAL_UART_ErrorCallback 会 Abort 并重新拉起 —— 但 ORE 标志
    //   在 HAL 内部可能还挂着，重新拉起后【下一次】接收立刻又报错，
    //   于是链路反复挂掉 => 100 ms 存活检测判 DISABLE。
    //
    //   ⇒ 重新拉起之前先清错误标志，让接收从干净状态开始。
    //   （__HAL_UART_CLEAR_OREFLAG 同时清 RXNE/ORE/FE/PE/NE，
    //     读一次 SR 再读一次 DR 是清 ORE 的标准做法。）
    // ------------------------------------------------------------------
    if (huart->Instance == USART1)
    {
        //   F4 的 __HAL_UART_CLEAR_OREFLAG = 读一次 SR 再读一次 DR
        //   （【读 DR】才会把 ORE/FE/NE/PE 真正清掉）。
        //   注意 F4 上 PEFLAG / FEFLAG / NEFLAG / OREFLAG 四个宏是
        //   同一个实现，所以调一次就够（原来按 F7 的写法调了四个不存在的宏）。
        __HAL_UART_CLEAR_OREFLAG(huart);
    }

    HAL_StatusTypeDef status = HAL_UARTEx_ReceiveToIdle_DMA(huart, buffer, length);
    if (status == HAL_OK)
    {
        __HAL_DMA_DISABLE_IT(huart->hdmarx, DMA_IT_HT);
    }
    return status;
}

/**
 * @brief 初始化UART
 *
 * @param huart UART编号
 * @param Callback_Function 处理回调函数
 */
void UART_Init(UART_HandleTypeDef *huart, UART_Call_Back Callback_Function, uint16_t Rx_Buffer_Length)
{
    if (huart->Instance == USART1)
    {
        UART1_Manage_Object.UART_Handler = huart;
        UART1_Manage_Object.Callback_Function = Callback_Function;
        UART1_Manage_Object.Rx_Buffer_Length = Rx_Buffer_Length;
        UART_Start_ReceiveToIdle_DMA(huart, UART1_Manage_Object.Rx_Buffer, UART1_Manage_Object.Rx_Buffer_Length);
    }
    else if (huart->Instance == USART2)
    {
        UART2_Manage_Object.UART_Handler = huart;
        UART2_Manage_Object.Callback_Function = Callback_Function;
        UART2_Manage_Object.Rx_Buffer_Length = Rx_Buffer_Length;
        UART_Start_ReceiveToIdle_DMA(huart, UART2_Manage_Object.Rx_Buffer, UART2_Manage_Object.Rx_Buffer_Length);
    }
    else if (huart->Instance == USART3)
    {
        UART3_Manage_Object.UART_Handler = huart;
        UART3_Manage_Object.Callback_Function = Callback_Function;
        UART3_Manage_Object.Rx_Buffer_Length = Rx_Buffer_Length;
        UART_Start_ReceiveToIdle_DMA(huart, UART3_Manage_Object.Rx_Buffer, UART3_Manage_Object.Rx_Buffer_Length);
    }
    else if (huart->Instance == UART4)
    {
        UART4_Manage_Object.UART_Handler = huart;
        UART4_Manage_Object.Callback_Function = Callback_Function;
        UART4_Manage_Object.Rx_Buffer_Length = Rx_Buffer_Length;
        UART_Start_ReceiveToIdle_DMA(huart, UART4_Manage_Object.Rx_Buffer, UART4_Manage_Object.Rx_Buffer_Length);
    }
    else if (huart->Instance == UART5)
    {
        UART5_Manage_Object.UART_Handler = huart;
        UART5_Manage_Object.Callback_Function = Callback_Function;
        UART5_Manage_Object.Rx_Buffer_Length = Rx_Buffer_Length;
        UART_Start_ReceiveToIdle_DMA(huart, UART5_Manage_Object.Rx_Buffer, UART5_Manage_Object.Rx_Buffer_Length);
    }
    else if (huart->Instance == USART6)
    {
        UART6_Manage_Object.UART_Handler = huart;
        UART6_Manage_Object.Callback_Function = Callback_Function;
        UART6_Manage_Object.Rx_Buffer_Length = Rx_Buffer_Length;
        UART_Start_ReceiveToIdle_DMA(huart, UART6_Manage_Object.Rx_Buffer, UART6_Manage_Object.Rx_Buffer_Length);
    }
}

/**
 * @brief 发送数据帧
 *
 * @param huart UART编号
 * @param Data 被发送的数据指针
 * @param Length 长度
 * @return uint8_t 执行状态
 */
uint8_t UART_Send_Data(UART_HandleTypeDef *huart, uint8_t *Data, uint16_t Length)
{
    return (HAL_UART_Transmit_DMA(huart, Data, Length));
}

/**
 * @brief UART的TIM定时器中断发送回调函数
 *
 * @note 2026-11-13：原来这里是 serialplot 的"每轮发一次"：
 *         HAL_UART_Transmit(&huart6, UART6_Manage_Object.Tx_Buffer, 1 + 2*sizeof(float), 10);
 *       它把 USART6 发送缓冲的**前 9 字节**阻塞式打出去，每轮主循环一次。
 *       serialplot 并到 USART1 之后，这段就成了纯粹的干扰：
 *       它抢 USART6（现在是视觉链路），把视觉帧的前 9 字节反复吐到线上，
 *       抓包能看到 a5 02 03 2e 00 00 00 00 00 每 9 字节重复一次，
 *       真正的 53 字节帧被挤在中间。已删。
 *
 *       留着这个空函数只是为了不打断 drv_uart.h 的接口，
 *       以后要发就别再往 USART6 上塞了 —— USART6 归视觉链路独占。
 */
void TIM_UART_PeriodElapsedCallback()
{
}

/**
 * @brief 掉线重新初始化UART
 *
 * @param huart UART编号
 *
 * @note ⚠ **必须先 Abort 再 ReceiveToIdle**：
 *   HAL_UARTEx_ReceiveToIdle_DMA 开头判 `if (huart->RxState == HAL_UART_STATE_READY)`，
 *   否则直接返回 HAL_BUSY 什么都不做。而 ReceiveToIdle DMA 正常跑着的时候
 *   RxState 一直是 BUSY_RX —— 不先中止的话，这个"重新初始化"其实是个空操作，
 *   掉线了也拉不起来。
 */
void UART_Reinit(UART_HandleTypeDef *huart)
{
    // 先中止当前接收（把 RxState 复位回 READY）
    HAL_UART_AbortReceive(huart);

    if (huart->Instance == USART1)
    {
        UART_Start_ReceiveToIdle_DMA(huart, UART1_Manage_Object.Rx_Buffer, UART1_Manage_Object.Rx_Buffer_Length);
    }
    else if (huart->Instance == USART2)
    {
        UART_Start_ReceiveToIdle_DMA(huart, UART2_Manage_Object.Rx_Buffer, UART2_Manage_Object.Rx_Buffer_Length);
    }
    else if (huart->Instance == USART3)
    {
        UART_Start_ReceiveToIdle_DMA(huart, UART3_Manage_Object.Rx_Buffer, UART3_Manage_Object.Rx_Buffer_Length);
    }
    else if (huart->Instance == UART4)
    {
        UART_Start_ReceiveToIdle_DMA(huart, UART4_Manage_Object.Rx_Buffer, UART4_Manage_Object.Rx_Buffer_Length);
    }
    else if (huart->Instance == UART5)
    {
        UART_Start_ReceiveToIdle_DMA(huart, UART5_Manage_Object.Rx_Buffer, UART5_Manage_Object.Rx_Buffer_Length);
    }
    else if (huart->Instance == USART6)
    {
        UART_Start_ReceiveToIdle_DMA(huart, UART6_Manage_Object.Rx_Buffer, UART6_Manage_Object.Rx_Buffer_Length);
    }
}

/**
 * @brief HAL库UART接收DMA空闲中断
 *
 * @param huart UART编号
 * @param Size 长度
 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    //选择回调函数
    if (huart->Instance == USART1)
    {
        if (UART1_Manage_Object.Callback_Function != nullptr)
        {
            UART1_Manage_Object.Callback_Function(UART1_Manage_Object.Rx_Buffer, Size);
        }
        UART_Start_ReceiveToIdle_DMA(huart, UART1_Manage_Object.Rx_Buffer, UART1_Manage_Object.Rx_Buffer_Length);
    }
    else if (huart->Instance == USART2)
    {
        if (UART2_Manage_Object.Callback_Function != nullptr)
        {
            UART2_Manage_Object.Callback_Function(UART2_Manage_Object.Rx_Buffer, Size);
        }
        UART_Start_ReceiveToIdle_DMA(huart, UART2_Manage_Object.Rx_Buffer, UART2_Manage_Object.Rx_Buffer_Length);
    }
    else if (huart->Instance == USART3)
    {
        if (UART3_Manage_Object.Callback_Function != nullptr)
        {
            UART3_Manage_Object.Callback_Function(UART3_Manage_Object.Rx_Buffer, Size);
        }
        UART_Start_ReceiveToIdle_DMA(huart, UART3_Manage_Object.Rx_Buffer, UART3_Manage_Object.Rx_Buffer_Length);
    }
    else if (huart->Instance == UART4)
    {
        if (UART4_Manage_Object.Callback_Function != nullptr)
        {
            UART4_Manage_Object.Callback_Function(UART4_Manage_Object.Rx_Buffer, Size);
        }
        UART_Start_ReceiveToIdle_DMA(huart, UART4_Manage_Object.Rx_Buffer, UART4_Manage_Object.Rx_Buffer_Length);
    }
    else if (huart->Instance == UART5)
    {
        if (UART5_Manage_Object.Callback_Function != nullptr)
        {
            UART5_Manage_Object.Callback_Function(UART5_Manage_Object.Rx_Buffer, Size);
        }
        UART_Start_ReceiveToIdle_DMA(huart, UART5_Manage_Object.Rx_Buffer, UART5_Manage_Object.Rx_Buffer_Length);
    }
    else if (huart->Instance == USART6)
    {
        if (UART6_Manage_Object.Callback_Function != nullptr)
        {
            UART6_Manage_Object.Callback_Function(UART6_Manage_Object.Rx_Buffer, Size);
        }
        UART_Start_ReceiveToIdle_DMA(huart, UART6_Manage_Object.Rx_Buffer, UART6_Manage_Object.Rx_Buffer_Length);
    }
}

/**
 * @brief HAL库UART错误中断
 *
 * @param huart UART编号
 *
 * @note 错误之后 DMA 接收已经停了，必须重新拉起来，否则这条链路就死了。
 *       ⚠ 这里**必须覆盖所有用到的串口** —— 之前只处理了 USART1 和 USART6，
 *         USART3（视觉链路）出一次 ORE/FE 之后就再也没人管了，链路直接死掉。
 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    // 【2026-11-22】必须先 Abort 再重新拉起，否则"重新拉起"是空操作。
    //
    //   HAL_UARTEx_ReceiveToIdle_DMA 开头判 `if (huart->RxState == HAL_UART_STATE_READY)`，
    //   否则直接返回 HAL_BUSY 什么都不做。而 DMA 模式下所有错误都是【阻塞型】的
    //   （HAL 文档："all errors in DMA mode" 会中止传输），中止之后 RxState 仍然
    //   停在 HAL_UART_STATE_BUSY_RX —— 所以不先 Abort 把 RxState 复位回 READY，
    //   下面每一句 ReceiveToIdle 都是 HAL_BUSY，这条链路就彻底死了。
    //
    //   HAL_UART_AbortReceive 是同步的：它会停掉 DMA、复位 RxState 并清错误标志。
    HAL_UART_AbortReceive(huart);

    if (huart->Instance == USART1)
    {
        UART_Start_ReceiveToIdle_DMA(huart, UART1_Manage_Object.Rx_Buffer, UART1_Manage_Object.Rx_Buffer_Length);
    }
    else if (huart->Instance == USART2)
    {
        UART_Start_ReceiveToIdle_DMA(huart, UART2_Manage_Object.Rx_Buffer, UART2_Manage_Object.Rx_Buffer_Length);
    }
    else if (huart->Instance == USART3)
    {
        UART_Start_ReceiveToIdle_DMA(huart, UART3_Manage_Object.Rx_Buffer, UART3_Manage_Object.Rx_Buffer_Length);
    }
    else if (huart->Instance == UART4)
    {
        UART_Start_ReceiveToIdle_DMA(huart, UART4_Manage_Object.Rx_Buffer, UART4_Manage_Object.Rx_Buffer_Length);
    }
    else if (huart->Instance == UART5)
    {
        UART_Start_ReceiveToIdle_DMA(huart, UART5_Manage_Object.Rx_Buffer, UART5_Manage_Object.Rx_Buffer_Length);
    }
    else if (huart->Instance == USART6)
    {
        UART_Start_ReceiveToIdle_DMA(huart, UART6_Manage_Object.Rx_Buffer, UART6_Manage_Object.Rx_Buffer_Length);
    }
}

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
