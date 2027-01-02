/**
 * @file    dvc_dr16.h
 * @brief   DR16 遥控器接收与解析：摇杆归一化、拨动开关与键盘按键的状态判定
 * @author  yssickjgd (1345578933@qq.com)
 * @version 1.0
 *
 * @copyright USTC-RoboWalker (c) 2022
 *
 */

#ifndef DVC_DR16_H
#define DVC_DR16_H

/* 头文件包含 ---- */

// 步兵车原版工程的 UART 驱动路径与 C 板不同，此处保留原路径注释备查
// #include "1_Middleware/1_Driver/UART/drv_uart.h"
#include "1_Middleware/1_Driver/UART/drv_uart.h"
#include "params_generated.h"

/* 宏定义 -------- */

// 拨动开关位置
#define DR16_SWITCH_UP (1)
#define DR16_SWITCH_DOWN (2)
#define DR16_SWITCH_MIDDLE (3)

// 按键开关位置
#define DR16_KEY_FREE (0)
#define DR16_KEY_PRESSED (1)

// 键盘按键在按键位图中的位序号
#define DR16_KEY_W 0
#define DR16_KEY_S 1
#define DR16_KEY_A 2
#define DR16_KEY_D 3
#define DR16_KEY_SHIFT 4
#define DR16_KEY_CTRL 5
#define DR16_KEY_Q 6
#define DR16_KEY_E 7
#define DR16_KEY_R 8
#define DR16_KEY_F 9
#define DR16_KEY_G 10
#define DR16_KEY_Z 11
#define DR16_KEY_X 12
#define DR16_KEY_C 13
#define DR16_KEY_V 14
#define DR16_KEY_B 15

/* ─────────────────────────────────────────────────────────────────────
 *  Keyboard_Key 这个 16 位位图里，手柄按键和"电脑键盘语义"的键是混装的。
 *
 *  位      来源          含义
 *  bit0    手柄左摇杆    "W"（向上推）
 *  bit1    手柄左摇杆    "S"（向下推）
 *  bit2    手柄左摇杆    "A"（向左推）   ← 注意：这不是手柄 A 键！
 *  bit3    手柄左摇杆    "D"（向右推）
 *  bit4    【手柄 Y】    我方红蓝阵营切换（短按红↔蓝，上电默认红；DR16 在线即可。
 *                        上位机 dr16_bridge.py 把 Y 按住写进 bit4，固件取按下沿）
 *  bit12   【手柄 X】    自瞄三模式切换键（短按 2=AUTO → 1=ASSIST → 0=OFF → 2；
 *                        仅视觉链路在线时有效，实际实现见 ita_gimbal_control.cpp）
 *
 *  手柄的 A 键没有进位图，它走的是 Switch_1 拨杆位（采集端模拟成 2/3 两档）。
 *  所以 Get_Keyboard_Key_A() 读的是"左摇杆向左"，不是 A 键 —— 这是最容易
 *  看错的地方。手柄按键请统一用下面 Get_Pad_Button_*，语义不会混。
 * ───────────────────────────────────────────────────────────────────── */


/**
 * @brief 回传给上位机的数据最多几路
 *
 * 一行一条，用空格隔开，末尾 CRLF。
 *
 * 【2026-11-22】16 -> 32 路：新增了 CAN2 的发送链路判决量与摩擦轮交付判据，
 *   没有它们就没法判断"改了 CAN 自动重发到底有没有用"。
 *
 * 【2026-11-24】34 -> 39 路：新增 5 路发射机构专用量
 *   （热量 / 卡弹FSM / 累计发数 / 累计卡弹 / 摩擦轮档位）。
 *   单独调发射机构时，没有这 5 路就完全看不见"热量到没到顶""有没有卡弹"
 *   "到底打了几发""现在几档"，只能靠肉眼看。
 *
 * 【2027-01-02】92 -> 103 路：原 1~92 列顺序完全不变，末尾追加 11 路云台头
 *   DM-IMU-L1 只读陀螺状态（三轴角速度、投影世界系角速度、相对底盘速度、
 *   帧龄、合法帧数、坏帧数、接入状态位），用于核对安装方向/符号/噪声后
 *   再把陀螺接入速度环（gimbal_imu_speed_feedback_mask 默认 0 = 只读）。
 *
 * 【2026-12-26】68 -> 92 路：原 1~68 列顺序完全不变（旧日志/工具继续可读），
 *   末尾追加 24 路：
 *     底盘 4 轮目标转速 / 目标与实测平移速度 / 目标与有效自转 ω / 功率缩放与预算；
 *     云台惯量前馈、ESO 补偿与扰动估计电流、辅助控制状态位；
 *     发射摩擦轮目标转速、拨盘规划转速与电流、热量上限。
 *   目的是让三界面遥测上位机（底盘/云台/发射机构）显示"目标 vs 实际"。
 *
 * 带宽核算（改这一行时务必重算）：
 *   每路最坏 12 字符 + 1 空格 => 103 路最坏 103*13 + 2 = 1341 字节/行。
 *   发送周期 150 ms => 最坏 8.9 kB/s；
 *   USART1 是 2000000 8N1 = 200 kB/s，占用约 4.5%。
 *   发送端是阻塞式的（见 dvc_dr16.cpp），一行最坏 1341/200000 = 6.7 ms 阻塞主循环。
 *
 *   ⇒ 阻塞只影响主循环（Manifold 视觉发帧、LED、UI），
 *     **不影响 1 kHz 的云台/发射机构控制**（那些跑在 TIM2 中断里）。
 *   ⇒ 这个上限只是"静默截断"的兜底：超过它的路数根本不会发出去，
 *     所以实际道数必须 <= 上限（main.cpp 里有 static_assert 把关）。
 */
#define DR16_TELEMETRY_MAX_CHANNEL 108

/**
 * @brief 把 float 写成定点小数（newlib-nano 的 printf 不支持 %f）
 *
 * @param out      输出缓冲
 * @param value    数值
 * @param decimals 小数位数（0~4）
 * @return uint16_t 写进去的字节数
 */
uint16_t DR16_Format_Fixed(char *out, float value, uint8_t decimals);

/**
 * @brief 直接写 USART1 寄存器发送一段原始字节
 *
 * 不用 HAL_UART_Transmit：它进门就检查 gState == READY，而 USART1
 * 同时挂着 DMA 接收，状态机不在 READY 时会被静默挡掉。
 */
void DR16_Send_Raw(const uint8_t *data, uint16_t length);

/* 类型定义 ------ */

/**
 * @brief   遥控器DR16状态
 *
 */
enum Enum_DR16_Status
{
    DR16_Status_DISABLE = 0,
    DR16_Status_ENABLE,
};

/**
 * @brief   拨动开关状态
 *
 */
enum Enum_DR16_Switch_Status
{
    DR16_Switch_Status_UP = 0,
    DR16_Switch_Status_TRIG_UP_MIDDLE,
    DR16_Switch_Status_TRIG_MIDDLE_UP,
    DR16_Switch_Status_MIDDLE,
    DR16_Switch_Status_TRIG_MIDDLE_DOWN,
    DR16_Switch_Status_TRIG_DOWN_MIDDLE,
    DR16_Switch_Status_DOWN,
};

/**
 * @brief   按键状态
 *
 */
enum Enum_DR16_Key_Status
{
    DR16_Key_Status_FREE = 0,
    DR16_Key_Status_TRIG_FREE_PRESSED,
    DR16_Key_Status_TRIG_PRESSED_FREE,
    DR16_Key_Status_PRESSED,
};

/**
 * @brief   DR16 源数据，按位域打包的原始帧
 *
 */
struct Struct_DR16_UART_Data
{
    uint64_t Channel_0 : 11;
    uint64_t Channel_1 : 11;
    uint64_t Channel_2 : 11;
    uint64_t Channel_3 : 11;
    uint64_t Switch_2 : 2;
    uint64_t Switch_1 : 2;
    int16_t Home : 16;
    int16_t Gyroscope : 16;
    int16_t Mouse_Z : 16;
    uint64_t CW : 8;
    uint64_t CCW : 8;
    uint64_t Keyboard_Key : 16;
    uint64_t Channel_Yaw : 11;
} __attribute__((packed));

extern Struct_DR16_UART_Data Now_UART_Rx_Data;

// 自定义扩展帧中的发射机构遥控字段（由 USART1/DR16 接收解析更新）
extern volatile uint8_t DR16_Launcher_RB;
extern volatile uint8_t DR16_Launcher_RT;
extern volatile uint32_t DR16_Last_Frame_Tick;


/**
 * @brief   DR16 处理后的数据：摇杆已归一化到 -1~1，鼠标信息尚待标定
 *
 */
struct Struct_DR16_Data
{
    float Right_X;
    float Right_Y;
    float Left_X;
    float Left_Y;
    Enum_DR16_Switch_Status Left_Switch;
    Enum_DR16_Switch_Status Right_Switch;
    float Home;
    float Gyroscope;
    float Mouse_Z;
    float CW;
    float CCW;
    Enum_DR16_Key_Status Mouse_Left_Key;
    Enum_DR16_Key_Status Mouse_Right_Key;
    Enum_DR16_Key_Status Keyboard_Key[16];
    float Yaw;
};

/**
 * @brief   DR16 遥控器
 *
 */
class Class_DR16
{
public:
    void Init(UART_HandleTypeDef *huart);

    inline Enum_DR16_Status Get_Status();

    inline float Get_Right_X();

    inline float Get_Right_Y();

    inline float Get_Left_X();

    inline float Get_Left_Y();

    inline Enum_DR16_Switch_Status Get_Left_Switch();

    inline Enum_DR16_Switch_Status Get_Right_Switch();

    inline float Get_Home();

    inline float Get_Gyroscope();


    inline float Get_CW();

    inline float Get_CCW();

    inline Enum_DR16_Key_Status Get_Mouse_Left_Key();

    inline Enum_DR16_Key_Status Get_Mouse_Right_Key();

    inline Enum_DR16_Key_Status Get_Keyboard_Key_W();

    inline Enum_DR16_Key_Status Get_Keyboard_Key_S();

    inline Enum_DR16_Key_Status Get_Keyboard_Key_A();

    inline Enum_DR16_Key_Status Get_Keyboard_Key_D();

    inline Enum_DR16_Key_Status Get_Keyboard_Key_Shift();

    inline Enum_DR16_Key_Status Get_Keyboard_Key_Ctrl();

    inline Enum_DR16_Key_Status Get_Keyboard_Key_Q();

    inline Enum_DR16_Key_Status Get_Keyboard_Key_E();

    inline Enum_DR16_Key_Status Get_Keyboard_Key_R();

    inline Enum_DR16_Key_Status Get_Keyboard_Key_F();

    inline Enum_DR16_Key_Status Get_Keyboard_Key_G();

    inline Enum_DR16_Key_Status Get_Keyboard_Key_Z();

    inline Enum_DR16_Key_Status Get_Keyboard_Key_X();

    inline Enum_DR16_Key_Status Get_Keyboard_Key_C();

    inline Enum_DR16_Key_Status Get_Keyboard_Key_V();

    inline Enum_DR16_Key_Status Get_Keyboard_Key_B();

    /**
     * @brief 手柄 X 键（键盘位 bit12）
     */
    /**
     * @brief 手柄 A 键（借 Keyboard_Key 的 bit11）
     *
     * @note 协议键表里没有"手柄 A"，采集端把它放在 bit11（原本是 Z 键的位）。
     *       所以 Get_Keyboard_Key_Z() 读到的是手柄 A 键，别用。
     */
    inline Enum_DR16_Key_Status Get_Pad_Button_A();

    inline Enum_DR16_Key_Status Get_Pad_Button_X();

    /**
     * @brief 手柄 Y 键（键盘位 bit4，即协议里的 SHIFT 位）：我方红蓝阵营切换
     *
     * @note 上位机 dr16_bridge.py 把 Y 按住映射到 bit4（DR16_KEY_SHIFT），
     *       按下恒为 1；固件 ita_robot.cpp 的 Status_Control() 取按下沿短按切换。
     */
    inline Enum_DR16_Key_Status Get_Pad_Button_Y();

    /**
     * @brief 手柄 START 键（键盘位 bit13，采集端借协议里的 C 键位）
     */
    inline Enum_DR16_Key_Status Get_Pad_Button_Start();

    inline float Get_Yaw();

    void UART_RxCpltCallback(uint8_t *Rx_Data, uint16_t Length);

    /**
     * @brief 把一组数回传给上位机（画图用）
     *
     * @param values 数值数组
     * @param num    个数（≤ DR16_TELEMETRY_MAX_CHANNEL）
     *
     * 一行 ASCII：`1.234 -0.500 3.300\r\n`，上位机按空格分列、有几列画几路。
     * 走 USART1 的发送方向（PA9），和手柄接收（PB7）是全双工两条线。
     */
    void Send_Telemetry(const float *values, uint8_t num);

    /**
     * @brief 给上位机发送控制通知行（#RESET / #BOOTLOADER），不进入数值绘制。
     */
    void Send_Control_Notice(const char *notice);

    void TIM_100ms_Alive_PeriodElapsedCallback();

    void TIM_1ms_Calculate_PeriodElapsedCallback();

protected:
    // 初始化相关常量

    // 绑定的UART
    Struct_UART_Manage_Object *UART_Manage_Object;

    // 常量

    // 摇杆偏移量（params.yaml: interaction.dr16_rocker_offset）
    float Rocker_Offset = Params::interaction_dr16_rocker_offset;
    // 摇杆总刻度（params.yaml: interaction.dr16_rocker_num）
    float Rocker_Num = Params::interaction_dr16_rocker_num;

    // 内部变量

    // 前一时刻的遥控器DR16状态信息
    Struct_DR16_UART_Data Pre_UART_Rx_Data;
    // 当前时刻的遥控器DR16接收flag
    uint32_t Flag = 0;
    // 前一时刻的遥控器DR16接收flag
    uint32_t Pre_Flag = 0;

    // 遥控器DR16状态
    Enum_DR16_Status DR16_Status = DR16_Status_DISABLE;
    // 遥控器DR16对外接口信息
    Struct_DR16_Data Data;

    // 内部函数

    void Data_Process(uint16_t Length);

    void _Judge_Switch(Enum_DR16_Switch_Status *Switch, uint8_t Status, uint8_t Pre_Status);

    void _Judge_Key(Enum_DR16_Key_Status *Key, uint8_t Status, uint8_t Pre_Status);
};

/* 外部变量 ------ */

/* 函数声明 ------ */

/**
 * @brief   获取遥控器DR16在线状态
 *
 * @return  Enum_DR16_Status 遥控器DR16在线状态
 */
inline Enum_DR16_Status Class_DR16::Get_Status()
{
    return (DR16_Status);
}

/**
 * @brief   获取遥控器DR16右侧x轴摇杆状态
 *
 * @return  float 遥控器DR16右侧x轴摇杆状态
 */
inline float Class_DR16::Get_Right_X()
{
    return (Data.Right_X);
}

/**
 * @brief   获取遥控器DR16右侧y轴摇杆状态
 *
 * @return  float 遥控器DR16右侧y轴摇杆状态
 */
inline float Class_DR16::Get_Right_Y()
{
    return (Data.Right_Y);
}

/**
 * @brief   获取遥控器DR16左侧x轴摇杆状态
 *
 * @return  float 遥控器DR16左侧x轴摇杆状态
 */
inline float Class_DR16::Get_Left_X()
{
    return (Data.Left_X);
}

/**
 * @brief   获取遥控器DR16左侧y轴摇杆状态
 *
 * @return  float 遥控器DR16左侧y轴摇杆状态
 */
inline float Class_DR16::Get_Left_Y()
{
    return (-Data.Left_Y);
}

/**
 * @brief   获取遥控器DR16左侧拨动开关状态
 *
 * @return  Enum_DR16_Switch_Status 遥控器DR16左侧拨动开关状态
 */
inline Enum_DR16_Switch_Status Class_DR16::Get_Left_Switch()
{
    return (Data.Left_Switch);
}

/**
 * @brief   获取遥控器DR16右侧拨动开关状态
 *
 * @return  Enum_DR16_Switch_Status 遥控器DR16右侧拨动开关状态
 */
inline Enum_DR16_Switch_Status Class_DR16::Get_Right_Switch()
{
    return (Data.Right_Switch);
}

/**
 * @brief   获取鼠标x轴状态
 *
 * @return  float 鼠标x轴状态
 */
inline float Class_DR16::Get_Home()
{
    return (Data.Home);
}

/**
 * @brief   小陀螺状态（已废止）
 *
 * @return  float 小陀螺状态
 */
inline float Class_DR16::Get_Gyroscope()
{
    return (Data.Gyroscope);
}

inline float Class_DR16::Get_CW()
{
    return (Data.CW);
}

inline float Class_DR16::Get_CCW()
{
    return (Data.CCW);
}


/**
 * @brief   获取鼠标左键状态
 *
 * @return  Enum_DR16_Key_Status 鼠标左键状态
 */
inline Enum_DR16_Key_Status Class_DR16::Get_Mouse_Left_Key()
{
    return (Data.Mouse_Left_Key);
}

/**
 * @brief   获取鼠标右键状态
 *
 * @return  Enum_DR16_Key_Status 鼠标右键状态
 */
inline Enum_DR16_Key_Status Class_DR16::Get_Mouse_Right_Key()
{
    return (Data.Mouse_Right_Key);
}

/**
 * @brief   获取键盘W键状态
 *
 * @return  Enum_DR16_Key_Status 键盘W键状态
 */
inline Enum_DR16_Key_Status Class_DR16::Get_Keyboard_Key_W()
{
    return (Data.Keyboard_Key[DR16_KEY_W]);
}

/**
 * @brief   获取键盘S键状态
 *
 * @return  Enum_DR16_Key_Status 键盘S键状态
 */
inline Enum_DR16_Key_Status Class_DR16::Get_Keyboard_Key_S()
{
    return (Data.Keyboard_Key[DR16_KEY_S]);
}

/**
 * @brief   获取键盘A键状态
 *
 * @return  Enum_DR16_Key_Status 键盘A键状态
 */
inline Enum_DR16_Key_Status Class_DR16::Get_Keyboard_Key_A()
{
    return (Data.Keyboard_Key[DR16_KEY_A]);
}

/**
 * @brief   获取键盘D键状态
 *
 * @return  Enum_DR16_Key_Status 键盘D键状态
 */
inline Enum_DR16_Key_Status Class_DR16::Get_Keyboard_Key_D()
{
    return (Data.Keyboard_Key[DR16_KEY_D]);
}

/**
 * @brief   获取键盘Shift键状态
 *
 * @return  Enum_DR16_Key_Status 键盘Shift键状态
 */
inline Enum_DR16_Key_Status Class_DR16::Get_Keyboard_Key_Shift()
{
    return (Data.Keyboard_Key[DR16_KEY_SHIFT]);
}

/**
 * @brief   获取键盘Ctrl键状态
 *
 * @return  Enum_DR16_Key_Status 键盘Ctrl键状态
 */
inline Enum_DR16_Key_Status Class_DR16::Get_Keyboard_Key_Ctrl()
{
    return (Data.Keyboard_Key[DR16_KEY_CTRL]);
}

/**
 * @brief   获取键盘Q键状态
 *
 * @return  Enum_DR16_Key_Status 键盘Q键状态
 */
inline Enum_DR16_Key_Status Class_DR16::Get_Keyboard_Key_Q()
{
    return (Data.Keyboard_Key[DR16_KEY_Q]);
}

/**
 * @brief   获取键盘E键状态
 *
 * @return  Enum_DR16_Key_Status 键盘E键状态
 */
inline Enum_DR16_Key_Status Class_DR16::Get_Keyboard_Key_E()
{
    return (Data.Keyboard_Key[DR16_KEY_E]);
}

/**
 * @brief   获取键盘R键状态
 *
 * @return  Enum_DR16_Key_Status 键盘R键状态
 */
inline Enum_DR16_Key_Status Class_DR16::Get_Keyboard_Key_R()
{
    return (Data.Keyboard_Key[DR16_KEY_R]);
}

/**
 * @brief   获取键盘F键状态
 *
 * @return  Enum_DR16_Key_Status 键盘F键状态
 */
inline Enum_DR16_Key_Status Class_DR16::Get_Keyboard_Key_F()
{
    return (Data.Keyboard_Key[DR16_KEY_F]);
}

/**
 * @brief   获取键盘G键状态
 *
 * @return  Enum_DR16_Key_Status 键盘G键状态
 */
inline Enum_DR16_Key_Status Class_DR16::Get_Keyboard_Key_G()
{
    return (Data.Keyboard_Key[DR16_KEY_G]);
}

/**
 * @brief   获取键盘Z键状态
 *
 * @return  Enum_DR16_Key_Status 键盘Z键状态
 */
inline Enum_DR16_Key_Status Class_DR16::Get_Keyboard_Key_Z()
{
    return (Data.Keyboard_Key[DR16_KEY_Z]);
}

/**
 * @brief   获取键盘X键状态
 *
 * @return  Enum_DR16_Key_Status 键盘X键状态
 *
 * @note    采集端 dr16_bridge.py 把手柄 X 映射到这一位（bit12）。
 *          固件用它做自瞄三模式切换（上电默认 2=AUTO，仅视觉链路在线时有效），
 *          不是云台反向补偿开关（反向补偿常开）。
 */
inline Enum_DR16_Key_Status Class_DR16::Get_Keyboard_Key_X()
{
    return (Data.Keyboard_Key[DR16_KEY_X]);
}

/**
 * @brief   获取键盘C键状态
 *
 * @return  Enum_DR16_Key_Status 键盘C键状态
 */
inline Enum_DR16_Key_Status Class_DR16::Get_Keyboard_Key_C()
{
    return (Data.Keyboard_Key[DR16_KEY_C]);
}

/**
 * @brief   获取键盘V键状态
 *
 * @return  Enum_DR16_Key_Status 键盘V键状态
 */
inline Enum_DR16_Key_Status Class_DR16::Get_Keyboard_Key_V()
{
    return (Data.Keyboard_Key[DR16_KEY_V]);
}

/**
 * @brief   获取键盘B键状态
 *
 * @return  Enum_DR16_Key_Status 键盘B键状态
 */
inline Enum_DR16_Key_Status Class_DR16::Get_Keyboard_Key_B()
{
    return (Data.Keyboard_Key[DR16_KEY_B]);
}

/**
 * @brief 手柄 X 键（键盘位 bit12）
 *
 * @note 采集端 dr16_bridge.py 把手柄 X 映射到 Keyboard_Key 的 bit12。
 *       命名上刻意不用 Get_Keyboard_Key_X()，避免被误认成"电脑键盘的 X"。
 */
inline Enum_DR16_Key_Status Class_DR16::Get_Pad_Button_A()
{
    return (Data.Keyboard_Key[DR16_KEY_Z]);
}

inline Enum_DR16_Key_Status Class_DR16::Get_Pad_Button_X()
{
    return (Data.Keyboard_Key[DR16_KEY_X]);
}

/**
 * @brief 手柄 Y 键（键盘位 bit4，即协议里的 SHIFT 位）
 *
 * @note 采集端把手柄 Y 映射到 bit4（DR16_KEY_SHIFT），按住=1。
 *       固件里这一位用于我方红蓝阵营切换：按下沿 + 先见松开保护，短按切一次，
 *       长按只算一次，上电默认红方（见 ita_robot.cpp 的 Status_Control()）。
 */
inline Enum_DR16_Key_Status Class_DR16::Get_Pad_Button_Y()
{
    return (Data.Keyboard_Key[DR16_KEY_SHIFT]);
}

/**
 * @brief 手柄 START 键（键盘位 bit13）
 *
 * @note 采集端 dr16_bridge.py 把 START 映射到 Keyboard_Key 的 bit13（原 C 键位）。
 *       固件用这一位请求全失能并跳回 Bootloader；原来的 Home 字段保留给 BACK 复位。
 */
inline Enum_DR16_Key_Status Class_DR16::Get_Pad_Button_Start()
{
    return (Data.Keyboard_Key[DR16_KEY_C]);
}

/**
 * @brief   获取遥控器DR16yaw轴状态
 *
 * @return  float 遥控器DR16yaw轴状态
 */
inline float Class_DR16::Get_Yaw()
{
    return (Data.Yaw);
}

#endif

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
