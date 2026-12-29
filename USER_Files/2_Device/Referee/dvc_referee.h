/**
 * @file dvc_referee.h
 * @brief 裁判系统串口常规链路接收驱动
 * @note 字段布局依据《RoboMaster 2027 机甲大师高校系列赛通信协议 V1.0.0（20261029）》。
 *       串口 115200 8N1；帧头 5B + cmd_id 2B + data nB + CRC16 2B。
 *       本类只保存协议中实际下发的数据，不再保存旧协议的底盘电压/电流/功率。
 */

#ifndef DVC_REFEREE_H
#define DVC_REFEREE_H

#include "1_Middleware/1_Driver/UART/drv_uart.h"
#include <stdint.h>

enum Enum_Referee_Status
{
    Referee_Status_DISABLE = 0,
    Referee_Status_ENABLE,
};

enum Enum_Referee_Data_Status : uint8_t
{
    Referee_Data_Status_DISABLE = 0,
    Referee_Data_Status_ENABLE,
};

/** 2027 常规链路的命令码。 */
enum Enum_Referee_Command_ID : uint16_t
{
    Referee_Command_ID_GAME_STATUS = 0x0001,
    Referee_Command_ID_GAME_RESULT = 0x0002,
    Referee_Command_ID_GAME_ROBOT_HP = 0x0003,
    Referee_Command_ID_EVENT_SELF_DATA = 0x0101,
    Referee_Command_ID_EVENT_SELF_REFEREE_WARNING = 0x0104,
    Referee_Command_ID_EVENT_SELF_DART_STATUS = 0x0105,
    Referee_Command_ID_ROBOT_STATUS = 0x0201,
    Referee_Command_ID_ROBOT_POWER_HEAT = 0x0202,
    Referee_Command_ID_ROBOT_POSITION = 0x0203,
    Referee_Command_ID_ROBOT_BUFF = 0x0204,
    Referee_Command_ID_ROBOT_DAMAGE = 0x0206,
    Referee_Command_ID_ROBOT_BOOSTER = 0x0207,
    Referee_Command_ID_ROBOT_REMAINING_AMMO = 0x0208,
    Referee_Command_ID_ROBOT_RFID = 0x0209,
    Referee_Command_ID_ROBOT_DART_COMMAND = 0x020A,
    Referee_Command_ID_ROBOT_GROUND_LOCATION = 0x020B,
    Referee_Command_ID_ROBOT_RADAR_MARK = 0x020C,
    Referee_Command_ID_ROBOT_SENTRY_DECISION = 0x020D,
    Referee_Command_ID_ROBOT_RADAR_DECISION = 0x020E,
    Referee_Command_ID_INTERACTION = 0x0301,
};

/** 机器人 ID：1~11 为红方，101~111 为蓝方；2/102 在 2027 协议中为保留位。 */
enum Enum_Referee_Data_Robots_ID : uint8_t
{
    Referee_Data_Robots_ID_NO = 0,
    Referee_Data_Robots_ID_RED_HERO_1 = 1,
    Referee_Data_Robots_ID_RED_RESERVED_2 = 2,
    Referee_Data_Robots_ID_RED_INFANTRY_3 = 3,
    Referee_Data_Robots_ID_RED_INFANTRY_4 = 4,
    Referee_Data_Robots_ID_RED_INFANTRY_5 = 5,
    Referee_Data_Robots_ID_RED_AERIAL_6 = 6,
    Referee_Data_Robots_ID_RED_SENTRY_7 = 7,
    Referee_Data_Robots_ID_RED_DART_8 = 8,
    Referee_Data_Robots_ID_RED_RADAR_9 = 9,
    Referee_Data_Robots_ID_RED_BASE_10 = 10,
    Referee_Data_Robots_ID_RED_OUTPOST_11 = 11,
    Referee_Data_Robots_ID_BLUE_HERO_1 = 101,
    Referee_Data_Robots_ID_BLUE_RESERVED_2 = 102,
    Referee_Data_Robots_ID_BLUE_INFANTRY_3 = 103,
    Referee_Data_Robots_ID_BLUE_INFANTRY_4 = 104,
    Referee_Data_Robots_ID_BLUE_INFANTRY_5 = 105,
    Referee_Data_Robots_ID_BLUE_AERIAL_6 = 106,
    Referee_Data_Robots_ID_BLUE_SENTRY_7 = 107,
    Referee_Data_Robots_ID_BLUE_DART_8 = 108,
    Referee_Data_Robots_ID_BLUE_RADAR_9 = 109,
    Referee_Data_Robots_ID_BLUE_BASE_10 = 110,
    Referee_Data_Robots_ID_BLUE_OUTPOST_11 = 111,
};

enum Enum_Referee_Game_Status_Type : uint8_t
{
    Referee_Game_Status_Type_RMUC = 1,
    Referee_Game_Status_Type_SINGLE = 2,
    Referee_Game_Status_Type_ICRA = 3,
    Referee_Game_Status_Type_RMUL_3V3 = 4,
    Referee_Game_Status_Type_RMUL_1V1 = 5,
};

enum Enum_Referee_Game_Status_Stage : uint8_t
{
    Referee_Game_Status_Stage_NOT_STARTED = 0,
    Referee_Game_Status_Stage_READY = 1,
    Referee_Game_Status_Stage_15s_SELF_TESTING = 2,
    Referee_Game_Status_Stage_5S_COUNTDOWN = 3,
    Referee_Game_Status_Stage_BATTLE = 4,
    Referee_Game_Status_Stage_SETTLEMENT = 5,
};

enum Enum_Referee_Game_Result : uint8_t
{
    Referee_Game_Result_DRAW = 0,
    Referee_Game_Result_RED_WIN = 1,
    Referee_Game_Result_BLUE_WIN = 2,
};

/* 以下结构体大小就是 2027 协议表中的 data 字节数，不包含尾部 CRC16。 */
struct __attribute__((packed)) Struct_Referee_Rx_Data_Game_Status
{
    uint8_t Type_And_Stage;
    uint16_t Remaining_Time;
    uint64_t Timestamp;
};

struct __attribute__((packed)) Struct_Referee_Rx_Data_Game_Result
{
    uint8_t Winner;
};

struct __attribute__((packed)) Struct_Referee_Rx_Data_Game_Robot_HP
{
    uint16_t Ally_1_Robot_HP;
    uint16_t Reserved;
    uint16_t Ally_3_Robot_HP;
    uint16_t Ally_4_Robot_HP;
    int16_t Damage_Difference;
    uint16_t Ally_7_Robot_HP;
    uint16_t Outpost_R_HP;
    uint16_t Ally_Base_HP;
    uint16_t Outpost_B_HP;
    uint16_t Enemy_Base_HP;
    uint16_t Ally_Control_Degree;
    uint16_t Enemy_Control_Degree;
};

struct __attribute__((packed)) Struct_Referee_Rx_Data_Event_Self_Data
{
    uint32_t Event_Data;
    uint32_t Event_Data_2;
};

struct __attribute__((packed)) Struct_Referee_Rx_Data_Event_Referee_Warning
{
    uint8_t Level;
    uint8_t Offending_Robot_ID;
    uint8_t Count;
};

struct __attribute__((packed)) Struct_Referee_Rx_Data_Event_Dart_Status
{
    uint8_t Dart_Remaining_Time;
    uint16_t Dart_Info;
};

/** 0x0201：机器人性能体系数据，10 Hz，17 B。 */
struct __attribute__((packed)) Struct_Referee_Rx_Data_Robot_Status
{
    Enum_Referee_Data_Robots_ID Robot_ID;
    uint8_t Level;
    uint16_t Current_HP;
    uint16_t Maximum_HP;
    uint16_t Shooter_Barrel_Cooling_Value;
    uint16_t Shooter_Barrel_Heat_Limit;
    uint16_t Chassis_Power_Limit;
    float Bullet_Speed_Limit;
    uint8_t Power_Management_Output;
};

/**
 * 0x0202：实时底盘缓冲能量和射击热量数据，10 Hz，14 B。
 * 前 8 B 在 2027 协议中为保留位，不再提供底盘电压、电流或实际功率。
 */
struct __attribute__((packed)) Struct_Referee_Rx_Data_Robot_Power_Heat
{
    uint16_t Reserved_0;
    uint16_t Reserved_1;
    float Reserved_2;
    uint16_t Buffer_Energy;
    uint16_t Shooter_17mm_Barrel_Heat;
    uint16_t Shooter_42mm_Barrel_Heat;
};

struct __attribute__((packed)) Struct_Referee_Rx_Data_Robot_Position
{
    float X;
    float Y;
    float Angle;
};

struct __attribute__((packed)) Struct_Referee_Rx_Data_Robot_Buff
{
    uint8_t Recovery_Buff;
    uint16_t Cooling_Buff;
    uint8_t Defence_Buff;
    uint8_t Vulnerability_Buff;
    uint16_t Attack_Buff;
};

struct __attribute__((packed)) Struct_Referee_Rx_Data_Robot_Damage
{
    uint8_t Armor_And_Reason;
    uint16_t Hit_Sequence;
    int16_t Hit_Position_X;
    int16_t Hit_Position_Y;
};

struct __attribute__((packed)) Struct_Referee_Rx_Data_Robot_Booster
{
    uint8_t Bullet_Type;
    uint8_t Shooter_Number;
    uint8_t Launching_Frequency;
    float Initial_Speed;
};

struct __attribute__((packed)) Struct_Referee_Rx_Data_Robot_Remaining_Ammo
{
    uint16_t Allowance_17mm;
    uint16_t Allowance_42mm;
    uint16_t Remaining_Gold_Coin;
    uint16_t Allowance_Fortress;
};

struct __attribute__((packed)) Struct_Referee_Rx_Data_Robot_RFID
{
    uint32_t RFID_Status;
    uint16_t RFID_Status_2;
};

struct __attribute__((packed)) Struct_Referee_Rx_Data_Robot_Dart_Command
{
    uint8_t Status;
    uint8_t Reserved;
    uint16_t Target_Change_Time;
    uint16_t Latest_Launch_Cmd_Time;
};

struct __attribute__((packed)) Struct_Referee_Rx_Data_Robot_Ground_Location
{
    float Heavy_X;
    float Heavy_Y;
    float Reserved_0;
    float Reserved_1;
    float Standard_3_X;
    float Standard_3_Y;
    float Standard_4_X;
    float Standard_4_Y;
    float Reserved_2;
    float Reserved_3;
};

struct __attribute__((packed)) Struct_Referee_Rx_Data_Robot_Radar_Mark
{
    uint16_t Mark_Progress;
};

struct __attribute__((packed)) Struct_Referee_Rx_Data_Robot_Sentry_Decision
{
    uint32_t Sentry_Info;
    uint16_t Sentry_Info_2;
    uint64_t Sentry_Info_3;
};

struct __attribute__((packed)) Struct_Referee_Rx_Data_Robot_Radar_Decision
{
    uint8_t Radar_Info;
    uint8_t Radar_Info_2;
    uint16_t Fortify_Center_X;
    uint16_t Fortify_Center_Y;
    uint16_t Fortify_Radius;
};

class Class_Referee
{
public:
    /** 绑定已配置的串口。调用前 main 需把该 UART 的回调设为 UART_Referee_Call_Back。 */
    void Init(UART_HandleTypeDef *huart, uint8_t __Frame_Header = 0xA5);
    void UART_RxCpltCallback(uint8_t *Rx_Data, uint16_t Length);
    void TIM_1000ms_Alive_PeriodElapsedCallback();

    inline Enum_Referee_Status Get_Status();
    inline Enum_Referee_Data_Status Get_Referee_Trust_Status();
    inline Enum_Referee_Data_Status Get_Robot_Status_Ready();
    inline Enum_Referee_Data_Status Get_Power_Heat_Ready();
    inline Enum_Referee_Data_Status Get_Shot_Speed_Ready();

    inline Enum_Referee_Game_Status_Type Get_Game_Type();
    inline Enum_Referee_Game_Status_Stage Get_Game_Stage();
    inline uint16_t Get_Remaining_Time();
    inline uint64_t Get_Timestamp();
    inline Enum_Referee_Game_Result Get_Result();
    inline int16_t Get_Game_Damage_Difference();
    inline uint16_t Get_Game_Ally_Base_HP();
    inline uint16_t Get_Game_Enemy_Base_HP();
    inline uint32_t Get_Event_Data();
    inline uint32_t Get_Event_Data_2();
    inline uint8_t Get_Referee_Warning_Level();
    inline uint8_t Get_Referee_Warning_Robot_ID();
    inline uint8_t Get_Referee_Warning_Count();
    inline uint8_t Get_Dart_Remaining_Time();
    inline uint16_t Get_Dart_Info();

    inline Enum_Referee_Data_Robots_ID Get_Self_ID();
    inline uint8_t Get_Self_Level();
    inline uint16_t Get_Self_HP();
    inline uint16_t Get_Self_HP_Max();
    inline float Get_Self_Bullet_Speed_Limit();
    inline uint16_t Get_Self_Booster_Heat_CD();
    inline uint16_t Get_Self_Booster_Heat_Max();
    inline uint16_t Get_Self_Chassis_Power_Max();
    inline Enum_Referee_Data_Status Get_Self_PM01_Gimbal_Status();
    inline Enum_Referee_Data_Status Get_Self_PM01_Chassis_Status();
    inline Enum_Referee_Data_Status Get_Self_PM01_Booster_Status();
    inline uint16_t Get_Chassis_Energy_Buffer();
    inline uint16_t Get_Booster_17mm_1_Heat();
    inline uint16_t Get_Booster_42mm_Heat();
    inline float Get_Self_Position_X();
    inline float Get_Self_Position_Y();
    inline float Get_Self_Position_Angle();
    inline uint8_t Get_Buff_Recovery();
    inline uint16_t Get_Buff_Cooling();
    inline uint8_t Get_Buff_Defence();
    inline uint8_t Get_Buff_Vulnerability();
    inline uint16_t Get_Buff_Attack();
    inline uint8_t Get_Hurt_Armor_ID();
    inline uint8_t Get_Hurt_Reason();
    inline uint16_t Get_Hurt_Sequence();
    inline uint8_t Get_Shot_Bullet_Type();
    inline uint8_t Get_Shot_Shooter_Number();
    inline uint8_t Get_Shot_Frequency();
    inline float Get_Shot_Speed();
    inline uint16_t Get_17mm_Remaining();
    inline uint16_t Get_42mm_Remaining();
    inline uint32_t Get_RFID_Status();
    inline uint16_t Get_RFID_Status_2();
    inline uint16_t Get_Mark_Progress();

    inline void Set_Referee_Trust_Status(Enum_Referee_Data_Status __Status);

private:
    void Dispatch(uint16_t Command_ID, const uint8_t *Data, uint16_t Data_Length);
    static uint8_t Verify_CRC_8(const uint8_t *Message, uint32_t Length);
    static uint16_t Verify_CRC_16(const uint8_t *Message, uint32_t Length);

    Struct_UART_Manage_Object *UART_Manage_Object = nullptr;
    uint8_t Frame_Header = 0xA5;

    uint32_t Valid_Frame_Count = 0U;
    uint32_t Pre_Valid_Frame_Count = 0U;
    Enum_Referee_Status Referee_Status = Referee_Status_DISABLE;
    Enum_Referee_Data_Status Referee_Trust_Status = Referee_Data_Status_ENABLE;
    Enum_Referee_Data_Status Robot_Status_Ready = Referee_Data_Status_DISABLE;
    Enum_Referee_Data_Status Power_Heat_Ready = Referee_Data_Status_DISABLE;
    Enum_Referee_Data_Status Robot_Booster_Ready = Referee_Data_Status_DISABLE;
    uint32_t Robot_Status_Last_Tick = 0U;
    uint32_t Power_Heat_Last_Tick = 0U;
    uint32_t Robot_Booster_Last_Tick = 0U;

    // 接收拼帧缓存：DMA IDLE 回调可能给一帧、半帧或多帧。
    uint8_t Rx_Assembly[256] = {0};
    uint16_t Rx_Assembly_Length = 0U;

    Struct_Referee_Rx_Data_Game_Status Game_Status = {};
    Struct_Referee_Rx_Data_Game_Result Game_Result = {};
    Struct_Referee_Rx_Data_Game_Robot_HP Game_Robot_HP = {};
    Struct_Referee_Rx_Data_Event_Self_Data Event_Self_Data = {};
    Struct_Referee_Rx_Data_Event_Referee_Warning Event_Referee_Warning = {};
    Struct_Referee_Rx_Data_Event_Dart_Status Event_Dart_Status = {};
    Struct_Referee_Rx_Data_Robot_Status Robot_Status = {};
    Struct_Referee_Rx_Data_Robot_Power_Heat Robot_Power_Heat = {};
    Struct_Referee_Rx_Data_Robot_Position Robot_Position = {};
    Struct_Referee_Rx_Data_Robot_Buff Robot_Buff = {};
    Struct_Referee_Rx_Data_Robot_Damage Robot_Damage = {};
    Struct_Referee_Rx_Data_Robot_Booster Robot_Booster = {};
    Struct_Referee_Rx_Data_Robot_Remaining_Ammo Robot_Remaining_Ammo = {};
    Struct_Referee_Rx_Data_Robot_RFID Robot_RFID = {};
    Struct_Referee_Rx_Data_Robot_Dart_Command Robot_Dart_Command = {};
    Struct_Referee_Rx_Data_Robot_Ground_Location Robot_Ground_Location = {};
    Struct_Referee_Rx_Data_Robot_Radar_Mark Robot_Radar_Mark = {};
    Struct_Referee_Rx_Data_Robot_Sentry_Decision Robot_Sentry_Decision = {};
    Struct_Referee_Rx_Data_Robot_Radar_Decision Robot_Radar_Decision = {};
};

inline Enum_Referee_Status Class_Referee::Get_Status() { return Referee_Status; }
inline Enum_Referee_Data_Status Class_Referee::Get_Referee_Trust_Status() { return Referee_Trust_Status; }
inline Enum_Referee_Data_Status Class_Referee::Get_Robot_Status_Ready()
{
    return (Robot_Status_Ready == Referee_Data_Status_ENABLE &&
            static_cast<uint32_t>(HAL_GetTick() - Robot_Status_Last_Tick) <= 300U)
           ? Referee_Data_Status_ENABLE : Referee_Data_Status_DISABLE;
}
inline Enum_Referee_Data_Status Class_Referee::Get_Power_Heat_Ready()
{
    return (Power_Heat_Ready == Referee_Data_Status_ENABLE &&
            static_cast<uint32_t>(HAL_GetTick() - Power_Heat_Last_Tick) <= 300U)
           ? Referee_Data_Status_ENABLE : Referee_Data_Status_DISABLE;
}
/**
 * @brief 0x0207 实时射击数据是否新鲜（≤300 ms 收到过有效的 0x0207）
 *
 * 视觉弹速 v0 只从这里取。裁判系统没接 / 0x0207 没来 / 数据过期都返回 DISABLE，
 * 调用方填 v0=0，视觉端回退默认弹速。
 */
inline Enum_Referee_Data_Status Class_Referee::Get_Shot_Speed_Ready()
{
    return (Robot_Booster_Ready == Referee_Data_Status_ENABLE &&
            static_cast<uint32_t>(HAL_GetTick() - Robot_Booster_Last_Tick) <= 300U)
           ? Referee_Data_Status_ENABLE : Referee_Data_Status_DISABLE;
}
inline Enum_Referee_Game_Status_Type Class_Referee::Get_Game_Type() { return static_cast<Enum_Referee_Game_Status_Type>(Game_Status.Type_And_Stage & 0x0FU); }
inline Enum_Referee_Game_Status_Stage Class_Referee::Get_Game_Stage() { return static_cast<Enum_Referee_Game_Status_Stage>((Game_Status.Type_And_Stage >> 4) & 0x0FU); }
inline uint16_t Class_Referee::Get_Remaining_Time() { return Game_Status.Remaining_Time; }
inline uint64_t Class_Referee::Get_Timestamp() { return Game_Status.Timestamp; }
inline Enum_Referee_Game_Result Class_Referee::Get_Result() { return static_cast<Enum_Referee_Game_Result>(Game_Result.Winner); }
inline int16_t Class_Referee::Get_Game_Damage_Difference() { return Game_Robot_HP.Damage_Difference; }
inline uint16_t Class_Referee::Get_Game_Ally_Base_HP() { return Game_Robot_HP.Ally_Base_HP; }
inline uint16_t Class_Referee::Get_Game_Enemy_Base_HP() { return Game_Robot_HP.Enemy_Base_HP; }
inline uint32_t Class_Referee::Get_Event_Data() { return Event_Self_Data.Event_Data; }
inline uint32_t Class_Referee::Get_Event_Data_2() { return Event_Self_Data.Event_Data_2; }
inline uint8_t Class_Referee::Get_Referee_Warning_Level() { return Event_Referee_Warning.Level; }
inline uint8_t Class_Referee::Get_Referee_Warning_Robot_ID() { return Event_Referee_Warning.Offending_Robot_ID; }
inline uint8_t Class_Referee::Get_Referee_Warning_Count() { return Event_Referee_Warning.Count; }
inline uint8_t Class_Referee::Get_Dart_Remaining_Time() { return Event_Dart_Status.Dart_Remaining_Time; }
inline uint16_t Class_Referee::Get_Dart_Info() { return Event_Dart_Status.Dart_Info; }
inline Enum_Referee_Data_Robots_ID Class_Referee::Get_Self_ID() { return Robot_Status.Robot_ID; }
inline uint8_t Class_Referee::Get_Self_Level() { return Robot_Status.Level; }
inline uint16_t Class_Referee::Get_Self_HP() { return Robot_Status.Current_HP; }
inline uint16_t Class_Referee::Get_Self_HP_Max() { return Robot_Status.Maximum_HP; }
inline float Class_Referee::Get_Self_Bullet_Speed_Limit() { return Robot_Status.Bullet_Speed_Limit; }
inline uint16_t Class_Referee::Get_Self_Booster_Heat_CD() { return Robot_Status.Shooter_Barrel_Cooling_Value; }
inline uint16_t Class_Referee::Get_Self_Booster_Heat_Max() { return Robot_Status.Shooter_Barrel_Heat_Limit; }
inline uint16_t Class_Referee::Get_Self_Chassis_Power_Max() { return Robot_Status.Chassis_Power_Limit; }
inline Enum_Referee_Data_Status Class_Referee::Get_Self_PM01_Gimbal_Status() { return (Robot_Status.Power_Management_Output & 0x01U) ? Referee_Data_Status_ENABLE : Referee_Data_Status_DISABLE; }
inline Enum_Referee_Data_Status Class_Referee::Get_Self_PM01_Chassis_Status() { return (Robot_Status.Power_Management_Output & 0x02U) ? Referee_Data_Status_ENABLE : Referee_Data_Status_DISABLE; }
inline Enum_Referee_Data_Status Class_Referee::Get_Self_PM01_Booster_Status() { return (Robot_Status.Power_Management_Output & 0x04U) ? Referee_Data_Status_ENABLE : Referee_Data_Status_DISABLE; }
inline uint16_t Class_Referee::Get_Chassis_Energy_Buffer() { return Robot_Power_Heat.Buffer_Energy; }
inline uint16_t Class_Referee::Get_Booster_17mm_1_Heat() { return Robot_Power_Heat.Shooter_17mm_Barrel_Heat; }
inline uint16_t Class_Referee::Get_Booster_42mm_Heat() { return Robot_Power_Heat.Shooter_42mm_Barrel_Heat; }
inline float Class_Referee::Get_Self_Position_X() { return Robot_Position.X; }
inline float Class_Referee::Get_Self_Position_Y() { return Robot_Position.Y; }
inline float Class_Referee::Get_Self_Position_Angle() { return Robot_Position.Angle; }
inline uint8_t Class_Referee::Get_Buff_Recovery() { return Robot_Buff.Recovery_Buff; }
inline uint16_t Class_Referee::Get_Buff_Cooling() { return Robot_Buff.Cooling_Buff; }
inline uint8_t Class_Referee::Get_Buff_Defence() { return Robot_Buff.Defence_Buff; }
inline uint8_t Class_Referee::Get_Buff_Vulnerability() { return Robot_Buff.Vulnerability_Buff; }
inline uint16_t Class_Referee::Get_Buff_Attack() { return Robot_Buff.Attack_Buff; }
inline uint8_t Class_Referee::Get_Hurt_Armor_ID() { return Robot_Damage.Armor_And_Reason & 0x0FU; }
inline uint8_t Class_Referee::Get_Hurt_Reason() { return (Robot_Damage.Armor_And_Reason >> 4) & 0x0FU; }
inline uint16_t Class_Referee::Get_Hurt_Sequence() { return Robot_Damage.Hit_Sequence; }
inline uint8_t Class_Referee::Get_Shot_Bullet_Type() { return Robot_Booster.Bullet_Type; }
inline uint8_t Class_Referee::Get_Shot_Shooter_Number() { return Robot_Booster.Shooter_Number; }
inline uint8_t Class_Referee::Get_Shot_Frequency() { return Robot_Booster.Launching_Frequency; }
inline float Class_Referee::Get_Shot_Speed() { return Robot_Booster.Initial_Speed; }
inline uint16_t Class_Referee::Get_17mm_Remaining() { return Robot_Remaining_Ammo.Allowance_17mm; }
inline uint16_t Class_Referee::Get_42mm_Remaining() { return Robot_Remaining_Ammo.Allowance_42mm; }
inline uint32_t Class_Referee::Get_RFID_Status() { return Robot_RFID.RFID_Status; }
inline uint16_t Class_Referee::Get_RFID_Status_2() { return Robot_RFID.RFID_Status_2; }
inline uint16_t Class_Referee::Get_Mark_Progress() { return Robot_Radar_Mark.Mark_Progress; }
inline void Class_Referee::Set_Referee_Trust_Status(Enum_Referee_Data_Status __Status) { Referee_Trust_Status = __Status; }

#endif
