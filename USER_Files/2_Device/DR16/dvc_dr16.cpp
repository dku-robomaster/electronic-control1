/**
 * @file    dvc_dr16.cpp
 * @brief   DR16 遥控器接收与解析实现：帧同步、CRC 校验与摇杆/按键状态判定
 * @author  yssickjgd (1345578933@qq.com)
 * @version 1.0
 *
 * @copyright USTC-RoboWalker (c) 2023
 *
 */

/* 头文件包含 ---- */

#include "dvc_dr16.h"
#include <cstring>

/* 私有宏定义 -- */

/* 私有类型 ---- */

/* 私有变量 ------ */

// DR16 当前接收的源数据，在多个翻译单元间共享，故定义放在此，头文件中仅保留 extern 声明
Struct_DR16_UART_Data Now_UART_Rx_Data;
volatile uint8_t DR16_Launcher_RB = 0U;
volatile uint8_t DR16_Launcher_RT = 0U;
volatile uint32_t DR16_Last_Frame_Tick = 0U;
// 掉线宽限期, ms：超过这个时间没收到帧才判掉线。
// 0 = 不宽限。

#define DR16_OFFLINE_GRACE_MS 400U

/* 私有函数声明 -- */

namespace
{

/**
 * @brief 把 float 写成定点小数（newlib-nano 的 printf 不支持 %f，只能自己来）
 *
 * @param out      输出缓冲
 * @param value    数值
 * @param decimals 小数位数（0~4）
 * @return uint16_t 写进去的字节数
 */
uint16_t _Format_Fixed(char *out, float value, uint8_t decimals)
{
    // nan/inf 一律当 0，别把 "nan" 三个字母塞进数据流让上位机解析失败
    if (value != value || value > 1.0e30f || value < -1.0e30f)
    {
        value = 0.0f;
    }
    // 【2026-11-22】钳位从 ±32767 放宽到 ±999999。
    //   原来按 int16 范围钳，害处有两处，都是实测踩出来的：
    //     · 累计计数器（tx2Done / rx209 / rx20a）超过 32767 之后【钉死在 32767】，
    //       于是"电调还有没有回话"这个判据彻底失效 —— 分不清"没回话"
    //       和"只是计数超了"。实测日志里三个计数器全部顶到 32767 就是这个原因。
    //     · 摩擦轮转速目标 40 rad/s = 40000 mrad/s > 32767，
    //       永远只能看到 32767，看不到真实转速。
    //   新的上限要同时满足两个约束：
    //     scaled = value * 1000 存在 uint32 里 → value < 4294967
    //     integer_part 要装得进 tmp[] → 6 位整数
    //   取 999999：scaled = 9.99999e8 < 4.29e9 ✓，integer_part 6 位 ✓
    if (value > 999999.0f)
    {
        value = 999999.0f;
    }
    else if (value < -999999.0f)
    {
        value = -999999.0f;
    }

    uint32_t scale = 1;
    for (uint8_t i = 0; i < decimals; i++)
    {
        scale *= 10;
    }

    bool negative = (value < 0.0f);
    if (negative)
    {
        value = -value;
    }
    uint32_t scaled = (uint32_t)(value * (float)scale + 0.5f);
    uint32_t integer_part = scaled / scale;
    uint32_t frac_part = scaled - integer_part * scale;

    uint16_t n = 0;
    if (negative)
    {
        out[n++] = '-';
    }

    char tmp[12];
    uint8_t t = 0;
    if (integer_part == 0)
    {
        tmp[t++] = '0';
    }
    while (integer_part > 0)
    {
        tmp[t++] = (char)('0' + (integer_part % 10));
        integer_part /= 10;
    }
    while (t > 0)
    {
        out[n++] = tmp[--t];
    }

    if (decimals > 0)
    {
        out[n++] = '.';
        uint32_t div = scale / 10;
        for (uint8_t i = 0; i < decimals; i++)
        {
            out[n++] = (char)('0' + ((frac_part / div) % 10));
            div /= 10;
        }
    }
    return n;
}

}  // namespace

uint16_t DR16_Format_Fixed(char *out, float value, uint8_t decimals)
{
    return _Format_Fixed(out, value, decimals);
}

void DR16_Send_Raw(const uint8_t *data, uint16_t length)
{
    for (uint16_t i = 0; i < length; i++)
    {
        while ((USART1->SR & USART_SR_TXE) == 0U)
        {
        }
        USART1->DR = data[i];
    }
    while ((USART1->SR & USART_SR_TC) == 0U)
    {
    }
}

/* 函数原型声明 -- */

/**
 * @brief   绑定遥控器DR16所在的 UART
 *
 * @param  huart 指定的UART
 */
void Class_DR16::Init(UART_HandleTypeDef *huart)
{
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
}

/**
 * @brief   UART 接收完成回调，累加接收计数并解析数据
 *
 * @param  Rx_Data 接收的数据
 * @param  Length 接收数据长度
 */
void Class_DR16::UART_RxCpltCallback(uint8_t *Rx_Data, uint16_t Length)
{
    // 接收计数滑动窗口，用于判断遥控器DR16是否在线
    Flag += 1;

    Data_Process(Length);
}

/**
 * @brief   100 ms 存活检测：判断遥控器DR16是否在线，掉线时重初始化 UART
 *
 */
void Class_DR16::TIM_100ms_Alive_PeriodElapsedCallback()
{
    // 判断该时间段内是否接收过遥控器DR16数据
    // 【2026-11-27 第二十一轮】掉线判据改成【距上次收到帧的时间】，
    // 并加一个【宽限期】。
    //
    // 【实测】booster_telemetry_20261127_200243.csv（台架）：
    //   mok = input_ok*2 + motors_ok，mok=1 就是"上位机输入掉了"。
    //   本次共 5 段、累计 3.18 s（占整段 4.6%），全在 t=21~26。
    //   掉线期间固件清空输出 => 发射机构失能 => 摩擦轮停转
    //   => 用户看到的"摩擦轮中途掉线"。
    //   根因不在硬件：tx2Done / rx209 计数器全程单调递增、fricFault 全程 0，
    //   CAN 链路一次没断；是【上位机停止发帧】。
    //   最常见的原因是 Windows 控制台被鼠标拖选而暂停
    //   （上位机脚本开头就有这条警告）。
    //
    // 【为什么旧判据太脆】
    //   旧判据是"连续两次 100 ms 检查里 Flag 没翻转" => 最快 100 ms 就判掉线。
    //   而上位机 71 Hz 发帧、串口偶尔丢一两帧很正常，
    //   一次 100 ms 的空档就会让整台机器失能（发射机构停转、云台清零）。
    //
    // 【现在】以【最后收到帧的时刻】为准，超过 GRACE_MS(400) 才判掉线。
    //   400 ms 足够覆盖偶发丢帧/上位机短暂卡顿，
    //   又远短于"真的掉线了"的判定需要（人眼反应 0.5 s 级别）。
    const uint32_t now_tick = HAL_GetTick();
    if ((now_tick - DR16_Last_Frame_Tick) > DR16_OFFLINE_GRACE_MS)
    {
        // 遥控器DR16断开连接
        DR16_Status = DR16_Status_DISABLE;

        UART_Reinit(UART_Manage_Object->UART_Handler);
    }
    else
    {
        // 遥控器DR16保持连接
        DR16_Status = DR16_Status_ENABLE;
    }
    Pre_Flag = Flag;
}

/**
 * @brief   1 ms 计算回调：判定拨动开关与键盘按键的触发边沿
 *
 */
void Class_DR16::TIM_1ms_Calculate_PeriodElapsedCallback()
{
    Struct_DR16_UART_Data *tmp_buffer = &Now_UART_Rx_Data;

    // 拨动开关状态判定
    _Judge_Switch(&Data.Left_Switch, tmp_buffer->Switch_1, Pre_UART_Rx_Data.Switch_1);
    _Judge_Switch(&Data.Right_Switch, tmp_buffer->Switch_2, Pre_UART_Rx_Data.Switch_2);

    // 判断鼠标触发
    //_Judge_Key(&Data.Mouse_Left_Key, tmp_buffer->Mouse_Left_Key, Pre_UART_Rx_Data.Mouse_Left_Key);
    //_Judge_Key(&Data.Mouse_Right_Key, tmp_buffer->Mouse_Right_Key, Pre_UART_Rx_Data.Mouse_Right_Key);

    // 判断键盘触发
    for (int i = 0; i < 16; i++)
    {
        _Judge_Key(&Data.Keyboard_Key[i], ((tmp_buffer->Keyboard_Key) >> i) & 0x1, ((Pre_UART_Rx_Data.Keyboard_Key) >> i) & 0x1);
    }

    // 保留数据
    memcpy(&Pre_UART_Rx_Data, tmp_buffer, 18 * sizeof(uint8_t));
}

/**
 * @brief   同步并解析接收到的 DR16 扩展帧
 *
 */
void Class_DR16::Data_Process(uint16_t Length)
{
    static uint8_t  fifo[128];
    static uint16_t fifo_len = 0;

    uint8_t *buf = UART_Manage_Object->Rx_Buffer;

    // 追加本次收到的字节；溢出保护
    if (fifo_len + Length > sizeof(fifo))
        fifo_len = 0;
    memcpy(fifo + fifo_len, buf, Length);
    fifo_len += Length;

    uint16_t i = 0;
    while ((uint16_t)(fifo_len - i) >= 23)
    {
        // 滑动窗口搜索帧头
        if (fifo[i] != 0xAA || fifo[i + 1] != 0x55)
        {
            i++;
            continue;
        }

        // 扩展帧 CRC8 校验：覆盖 18 字节 DR16 载荷 + RB + RT，CRC8 位于 i+22
        uint8_t crc = 0xFF;
        for (int k = i + 2; k < i + 22; k++)
        {
            crc ^= fifo[k];
            for (int j = 0; j < 8; j++)
                crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0xD5)
                                   : (uint8_t)(crc << 1);
        }
        if (crc != fifo[i + 22])
        {
            i++;            // 校验失败，帧头可能是伪帧头，向后滑动 1 字节
            continue;
        }

        // 命中完整合法帧，开始解析
        memcpy(&Now_UART_Rx_Data, fifo + i + 2, 18);
        DR16_Launcher_RB = fifo[i + 20] ? 1U : 0U;
        DR16_Launcher_RT = fifo[i + 21];
        // ⚠ 键盘位图 bit5~7 不能拿来传参数：bit5 是 CTRL，
        //   固件在读它，填错会让底盘整个分支不跑。
        DR16_Last_Frame_Tick = HAL_GetTick();
        Struct_DR16_UART_Data *tmp_buffer = (Struct_DR16_UART_Data *)(fifo + i + 2);

        Data.Right_X = (tmp_buffer->Channel_0 - Rocker_Offset) / Rocker_Num;
        Data.Right_Y = (tmp_buffer->Channel_1 - Rocker_Offset) / Rocker_Num;
        Data.Left_X  = (tmp_buffer->Channel_2 - Rocker_Offset) / Rocker_Num;
        Data.Left_Y  = (tmp_buffer->Channel_3 - Rocker_Offset) / Rocker_Num;

        Data.Home = tmp_buffer->Home ;
        Data.Gyroscope = tmp_buffer->Gyroscope;
        // mouse_z 是协议里的自定义通道，当前固件不使用。
        Data.Mouse_Z = tmp_buffer->Mouse_Z;
        Data.CW = tmp_buffer->CW;
        Data.CCW = tmp_buffer->CCW;

        Data.Yaw = (tmp_buffer->Channel_Yaw - Rocker_Offset) / Rocker_Num;

        i += 23;            // 跳到下一帧
    }

    // 未消费完的残帧移动到 FIFO 头部，等待下次拼接
    if (i > 0)
    {
        memmove(fifo, fifo + i, fifo_len - i);
        fifo_len -= i;
    }
}
/**
 * @brief   根据前后两次采样判定拨动开关的当前状态与触发边沿
 *
 */
void Class_DR16::_Judge_Switch(Enum_DR16_Switch_Status *Switch, uint8_t Status, uint8_t Pre_Status)
{
    // 带触发的判断
    switch (Pre_Status)
    {
    case (DR16_SWITCH_UP):
    {
        switch (Status)
        {
        case (DR16_SWITCH_UP):
        {
            *Switch = DR16_Switch_Status_UP;

            break;
        }
        case (DR16_SWITCH_DOWN):
        {
            *Switch = DR16_Switch_Status_TRIG_MIDDLE_DOWN;

            break;
        }
        case (DR16_SWITCH_MIDDLE):
        {
            *Switch = DR16_Switch_Status_TRIG_UP_MIDDLE;

            break;
        }
        }

        break;
    }
    case (DR16_SWITCH_DOWN):
    {
        switch (Status)
        {
        case (DR16_SWITCH_UP):
        {
            *Switch = DR16_Switch_Status_TRIG_MIDDLE_UP;

            break;
        }
        case (DR16_SWITCH_DOWN):
        {
            *Switch = DR16_Switch_Status_DOWN;

            break;
        }
        case (DR16_SWITCH_MIDDLE):
        {
            *Switch = DR16_Switch_Status_TRIG_DOWN_MIDDLE;

            break;
        }
        }

        break;
    }
    case (DR16_SWITCH_MIDDLE):
    {
        switch (Status)
        {
        case (DR16_SWITCH_UP):
        {
            *Switch = DR16_Switch_Status_TRIG_MIDDLE_UP;

            break;
        }
        case (DR16_SWITCH_DOWN):
        {
            *Switch = DR16_Switch_Status_TRIG_MIDDLE_DOWN;

            break;
        }
        case (DR16_SWITCH_MIDDLE):
        {
            *Switch = DR16_Switch_Status_MIDDLE;

            break;
        }
        }

        break;
    }
    }
}

/**
 * @brief   根据前后两次采样判定按键的按下状态与触发边沿
 *
 */
void Class_DR16::_Judge_Key(Enum_DR16_Key_Status *Key, uint8_t Status, uint8_t Pre_Status)
{
    // 带触发的判断
    switch (Pre_Status)
    {
    case (DR16_KEY_FREE):
    {
        switch (Status)
        {
        case (DR16_KEY_FREE):
        {
            *Key = DR16_Key_Status_FREE;

            break;
        }
        case (DR16_KEY_PRESSED):
        {
            *Key = DR16_Key_Status_TRIG_FREE_PRESSED;

            break;
        }
        }

        break;
    }
    case (DR16_KEY_PRESSED):
    {
        switch (Status)
        {
        case (DR16_KEY_FREE):
        {
            *Key = DR16_Key_Status_TRIG_PRESSED_FREE;

            break;
        }
        case (DR16_KEY_PRESSED):
        {
            *Key = DR16_Key_Status_PRESSED;

            break;
        }
        }

        break;
    }
    }
}

/**
 * @brief 把一组数回传给上位机（画图用）
 *
 * @param values 数值数组
 * @param num    个数（≤ DR16_TELEMETRY_MAX_CHANNEL）
 *
 * @note 一行 ASCII：`1.234 -0.500 3.300\r\n`
 *       上位机按空格分列，有几列画几路 —— 所以这边加一路、上位机不用改。
 *       走 USART1 的发送方向（PA9），和手柄接收（PB7）是全双工的两条线。
 */
void Class_DR16::Send_Telemetry(const float *values, uint8_t num)
{
    if (values == nullptr || num == 0)
    {
        return;
    }
    if (num > DR16_TELEMETRY_MAX_CHANNEL)
    {
        num = DR16_TELEMETRY_MAX_CHANNEL;
    }

    // 一行最坏 ≈ 通道数 × 13 字节（103 路约 1.34 kB，2 M 波特阻塞约 6.7 ms，150 ms 一次）。
    // 这里**故意不用** UART_Manage_Object 和 DMA 发送。
    // 原因有两个，都是实测踩过的：
    //   ① UART_Manage_Object->UART_Handler 依赖 DR16.Init() 先于 UART_Init() 的调用顺序，
    //      一旦顺序变了就是静默 return，一个字节都发不出去、也不报错；
    //   ② USART1 同时在跑 DMA 接收（手柄帧），HAL 的发送状态机会停在非 READY 上，
    //      用 gState 当发送许可同样会把每一帧挡掉。
    // 直接拿 huart1 做阻塞发送，绕过这两处。
    //
    // 发送缓冲按通道上限分配：每路最坏 16 字节（12 字符 + 空格 + 余量）。
    static uint8_t txbuf[DR16_TELEMETRY_MAX_CHANNEL * 16];
    uint16_t length = 0;
    for (uint8_t i = 0; i < num; i++)
    {
        // 每路最坏 11 字符（符号 + 6 位整数 + '.' + 3 位小数）+ 1 个空格 = 12
        if (length + 16 > sizeof(txbuf))
        {
            break;
        }
        if (i > 0)
        {
            txbuf[length++] = ' ';
        }
        length += _Format_Fixed((char *)txbuf + length, values[i], 3);
    }
    txbuf[length++] = '\r';
    txbuf[length++] = '\n';

    // ⚠ 这里**不用** HAL_UART_Transmit。
    //   它在进门第一件事就是检查 huart->gState == HAL_UART_STATE_READY，
    //   不满足直接 return HAL_BUSY —— 一个字节都不发、也不报错。
    //   而 USART1 同时还挂着 DR16 的 DMA 接收，那个状态机一旦不在 READY，
    //   之后每一次发送都会被静默挡掉。实测现象就是：BOOT 打点能出来，
    //   之后的 INIT_OK / LINK_OK / 遥测全都发不出去，但 buf 里数据是齐的
    //   （从 RAM 里读 txbuf 能看到 "16105.000 0.000 000 "）。
    //   所以这里直接写寄存器：只等 TXE/TC，不看任何 HAL 状态。
    //   67 字节 @2000000 ≈ 0.34 ms，20 Hz 发送占 0.7% 时间，不影响 1 ms 的 TIM2 控制中断。
    DR16_Send_Raw(txbuf, length);
}

void Class_DR16::Send_Control_Notice(const char *notice)
{
    if (notice == nullptr)
    {
        return;
    }
    uint8_t txbuf[32];
    uint16_t length = 0U;
    while ((notice[length] != '\0') && (length + 2U < sizeof(txbuf)))
    {
        txbuf[length] = (uint8_t)notice[length];
        ++length;
    }
    txbuf[length++] = '\r';
    txbuf[length++] = '\n';
    DR16_Send_Raw(txbuf, length);
}

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
