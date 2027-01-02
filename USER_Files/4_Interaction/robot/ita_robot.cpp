/**
 * @file ita_robot.cpp
 * @author yssickjgd (1345578933@qq.com)
 * @brief 人机交互控制逻辑
 * @version 1.1

 *
 * @copyright USTC-RoboWalker (c) 2023-2024
 *
 */

/* 头文件包含 ---- */

#include "ita_robot.h"
#include "3_Chariot/1_Module/Gimbal/Gimbal_Motor/crt_gimbal_bench_id.h"
#include "3_Chariot/1_Module/Gimbal/Gimbal_Motor/crt_gimbal_trace.h"
#include "1_Middleware/1_Driver/CAN/drv_can.h"

#include <cstring>

namespace {

void Zero_All_Can_Tx_Buffers()
{
    std::memset(CAN1_0x1ff_Tx_Data, 0, 8U);
    std::memset(CAN1_0x200_Tx_Data, 0, 8U);
    std::memset(CAN1_0x2ff_Tx_Data, 0, 8U);
    std::memset(CAN1_0x2fe_Tx_Data, 0, 8U);
    std::memset(CAN1_0x1fe_Tx_Data, 0, 8U);
    std::memset(CAN2_0x1ff_Tx_Data, 0, 8U);
    std::memset(CAN2_0x200_Tx_Data, 0, 8U);
    std::memset(CAN2_0x2ff_Tx_Data, 0, 8U);
    std::memset(CAN2_0x2fe_Tx_Data, 0, 8U);
    std::memset(CAN2_0x1fe_Tx_Data, 0, 8U);
    std::memset(CAN_Supercap_Tx_Data, 0, 8U);
}

}  // namespace

/**
 * @brief 控制交互端初始化
 *
 */
void Class_Robot::Init()
{
    Bootloader_Start_Armed = false;
    Bootloader_Shutdown_Active = false;
    Bootloader_Shutdown_Ticks = 0U;
    Application_Reset_Active = false;
    Application_Reset_Ticks = 0U;

    // 云台头 DM-IMU-L1 只读驱动复位（CAN 中断随后开始填充，遥测/控制都能读到空状态）
    DM_IMU_L1.Init();

#if LAUNCHER_BENCH
    // 台架版：发射机构 + 云台两轴（上电 yaw 回车头 / pitch 回水平后锁住位置）；
    // 键鼠上位机帧走 USART1（DR16 链路）。
    DR16.Init(&huart1);
    Gimbal.Init();
    // 车头基准只依赖 yaw 编码器，不需要 BMI088；反向补偿在台架不启用。
    Gimbal.Set_Posture(&Posture);
    Gimbal.Set_IMU(&DM_IMU_L1);
    Booster.Init();
    Booster.Set_Booster_Control_Type(Booster_Control_Type_DISABLE);
#else
    // 底盘超级电容功率控制PID初始化
    //PID_Supercap_Chassis_Power.Init(0.10f, 1.5f, 0.0f, 0.0f, 120.0f, 120.0f, 0.1f, 0.0f, 0.0f, 0.0f, 45.0f);

    // 缓冲能量外环: 反馈 J, 输出 W 的功率修正；位置式PID，初值以P为主。
    PID_Chassis_Energy.Init(Params::power_control_energy_pid_kp,
                            Params::power_control_energy_pid_ki,
                            Params::power_control_energy_pid_kd,
                            0.0f,
                            Params::power_control_energy_pid_i_out_max,
                            Params::power_control_energy_pid_out_max,
                            Params::power_control_energy_pid_d_t,
                            Params::power_control_energy_pid_dead_zone,
                            0.0f, 0.0f, 0.0f,
                            PID_D_First_DISABLE,
                            Params::power_control_energy_pid_anti_windup);

    // 遥控器初始化（USART1，DR16 链路）
    DR16.Init(&huart1);

    //六轴惯性测量单位初始化
    BMI088_Chassis.Init(&hspi1, GPIOA, GPIO_PIN_4, GPIOB, GPIO_PIN_0);

    // 姿态感知绑定底盘惯性计
    Posture.Init(&BMI088_Chassis);

    // 视觉Manifold初始化（CAN1：与发射机构/Pitch 共用总线，视觉分片走 0x310/0x311）
    Manifold.Init(&hcan1);

    // 超级电容初始化
    // 参数：can线+can地址
    //Supercap.Init()

    // 底盘初始化
    Chassis.Init();
    Chassis.AHRS_Chassis = &BMI088_Chassis;

    // 云台初始化：速度环反馈默认走编码器；云台头 DM-IMU-L1 仅绑定，
    // 是否接入由 params.yaml 的 gimbal_imu_speed_feedback_mask 决定（默认 0 只读）。
    Gimbal.Init();
    Gimbal.Set_Posture(&Posture);
    Gimbal.Set_IMU(&DM_IMU_L1);
    // 发射机构参数只保留单一数据源（crt_booster.h + 交互层），不要在 Init 后覆盖。
    // 旧版在这里覆盖目标射频、摩擦轮转速和热量上限，会导致连发卡顿、提速无效。
    Booster.Init();
    Booster.Set_Booster_Control_Type(Booster_Control_Type_DISABLE);
    // 摩擦轮目标转速：crt_booster.h 的 Friction_Omega = 700 rad/s（定稿）
    // 拨盘目标射速  : crt_booster.h 的 Target_Ammo_Shoot_Frequency = 12 发/s（定稿）
    // 热量上限/冷却 : ita_booster_control.cpp 每拍下发 700 / 10（RM 规则值）
#endif
}

/**
 * @brief 控制交互端循环任务
 *
 */
void Class_Robot::Loop()
{
    if (Bootloader_Shutdown_Active || Application_Reset_Active)
    {
        return;
    }

#if !LAUNCHER_BENCH
    // BMI088 SPI reads execute in foreground context, never inside TIM2 ISR.
    BMI088_Chassis.Sample_Task();

    // ── 视觉链路 ──────────────────────────────────────────────────
    //先消费 Jetson 回来的云台绝对角，再把本地状态回填，
    // 最后按 50 Hz 发出去。
    Manifold_Control();
    Manifold_Data_Update();
    Manifold.TIM_10ms_Send_PeriodElapsedCallback();
    // 视觉存活检测：1 秒一次。没收到帧就把 Manifold 判 DISABLE，云台退出视觉注入，转手动位控。
    {
        static uint32_t last_manifold_alive = 0;
        if (HAL_GetTick() - last_manifold_alive >= 1000)
        {
            last_manifold_alive = HAL_GetTick();
            TIM_1000ms_Alive_PeriodElapsedCallback();
        }
    }

    //超级电容信息发送
    //Supercap.TIM_10ms_Send_PeriodElapsedCallback()

#endif
}

/**
 * @brief 1 秒存活检测
 *
 * 视觉与裁判系统
 */
void Class_Robot::TIM_1000ms_Alive_PeriodElapsedCallback()
{
#if !LAUNCHER_BENCH
    Referee_Alive_PeriodElapsedCallback();
    Manifold.TIM_1000ms_Alive_PeriodElapsedCallback();
    // Supercap.TIM_1000ms_Alive_PeriodElapsedCallback();
#endif
}

/**
 * @brief TIM定时器中断定期检测模块是否存活
 *
 */
void Class_Robot::TIM_100ms_Alive_PeriodElapsedCallback()
{
#if LAUNCHER_BENCH
    DR16.TIM_100ms_Alive_PeriodElapsedCallback();
    Gimbal.TIM_100ms_Alive_PeriodElapsedCallback();
    Booster.TIM_100ms_Alive_PeriodElapsedCallback();
#else
    DR16.TIM_100ms_Alive_PeriodElapsedCallback();

    Chassis.TIM_100ms_Alive_PeriodElapsedCallback();
    BMI088_Chassis.TIM_100ms_Alive_PeriodElapsedCallback();
    Gimbal.TIM_100ms_Alive_PeriodElapsedCallback();
    Booster.TIM_100ms_Alive_PeriodElapsedCallback();
#endif
}

/**
 * @brief 定时器计算函数
 *
 */
void Class_Robot::TIM_2ms_Calculate_PeriodElapsedCallback()
{
#if !LAUNCHER_BENCH
    Chassis.TIM_2ms_Resolution_PeriodElapsedCallback();
    Chassis.TIM_2ms_Control_PeriodElapsedCallback();
#endif
}

/**
 * @brief 定时器计算函数
 *
 */
void Class_Robot::TIM_1ms_Calculate_Callback()
{
#if LAUNCHER_BENCH
    // 台架版：键鼠上位机帧（DR16 兼容）→ 发射机构交互状态机 → 电机控制环；
    // 云台两轴独立闭环：上电归位后位置锁定，不接受摇杆输入。
    DR16.TIM_1ms_Calculate_PeriodElapsedCallback();
    if (DR16.Get_Status() == DR16_Status_ENABLE)
    {
        if (DR16.Get_Home() == 1.0f && !Bootloader_Shutdown_Active &&
            !Application_Reset_Active)
        {
            Application_Reset_Active = true;
            Application_Reset_Ticks = 0U;
            Booster.Set_Booster_Control_Type(Booster_Control_Type_DISABLE);
        }
    }
    const Enum_DR16_Key_Status start_key = DR16.Get_Pad_Button_Start();
    if (DR16.Get_Status() == DR16_Status_ENABLE)
    {
        if (start_key == DR16_Key_Status_FREE ||
            start_key == DR16_Key_Status_TRIG_PRESSED_FREE)
        {
            Bootloader_Start_Armed = true;
        }
        if (Bootloader_Start_Armed && start_key != DR16_Key_Status_FREE &&
            !Bootloader_Shutdown_Active && !Application_Reset_Active)
        {
            Bootloader_Shutdown_Active = true;
            Bootloader_Shutdown_Ticks = 0U;
            Booster.Set_Booster_Control_Type(Booster_Control_Type_DISABLE);
            // 双模式无线桥的 MODE 引脚：应用常驻高，回 Bootloader 前先拉低。
            HAL_GPIO_WritePin(GPIOE, GPIO_PIN_9, GPIO_PIN_RESET);
        }
    }
    if (Bootloader_Shutdown_Active)
    {
        Zero_All_Can_Tx_Buffers();
        if (Bootloader_Shutdown_Ticks < Bootloader_Zero_Output_Ticks)
        {
            ++Bootloader_Shutdown_Ticks;
        }
        return;
    }
    if (Application_Reset_Active)
    {
        Zero_All_Can_Tx_Buffers();
        if (Application_Reset_Ticks < Bootloader_Zero_Output_Ticks)
        {
            ++Application_Reset_Ticks;
        }
        return;
    }
    Status_Control();
    Booster_Control();
    Gimbal.TIM_1ms_Resolution_PeriodElapsedCallback();
    Gimbal.TIM_1ms_Control_PeriodElapsedCallback();
    Booster.TIM_1ms_Calculate_PeriodElapsedCallback();
#else
    // 遥控器处理上升沿下降沿
    DR16.TIM_1ms_Calculate_PeriodElapsedCallback();

    // Home 字段（减号 / 复位键）：不直接硬件复位，先进入 30 ms 全零电流的
    // Application 内重启流程；重新进应用时不会经过 Bootloader。
    if (DR16.Get_Status() == DR16_Status_ENABLE)
    {
        if (DR16.Get_Home() == 1.0f && !Bootloader_Shutdown_Active &&
            !Application_Reset_Active)
        {
            Application_Reset_Active = true;
            Application_Reset_Ticks = 0U;
            Chassis.Set_Chassis_Control_Type(Chassis_Control_Type_DISABLE);
            Gimbal.Set_Gimbal_Control_Type(Gimbal_Control_Type_DISABLE);
            Booster.Set_Booster_Control_Type(Booster_Control_Type_DISABLE);
        }
    }

    // START：先松开过一次才武装；按下后锁存，持续按住也只进入一次。
    const Enum_DR16_Key_Status start_key = DR16.Get_Pad_Button_Start();
    if (DR16.Get_Status() == DR16_Status_ENABLE)
    {
        if (start_key == DR16_Key_Status_FREE ||
            start_key == DR16_Key_Status_TRIG_PRESSED_FREE)
        {
            Bootloader_Start_Armed = true;
        }
        if (Bootloader_Start_Armed && start_key != DR16_Key_Status_FREE &&
            !Bootloader_Shutdown_Active && !Application_Reset_Active)
        {
            Bootloader_Shutdown_Active = true;
            Bootloader_Shutdown_Ticks = 0U;
            Chassis.Set_Chassis_Control_Type(Chassis_Control_Type_DISABLE);
            Gimbal.Set_Gimbal_Control_Type(Gimbal_Control_Type_DISABLE);
            Booster.Set_Booster_Control_Type(Booster_Control_Type_DISABLE);
            // 双模式无线桥的 MODE 引脚：应用常驻高，回 Bootloader 前先拉低。
            HAL_GPIO_WritePin(GPIOE, GPIO_PIN_9, GPIO_PIN_RESET);
        }
    }
    if (Bootloader_Shutdown_Active)
    {
        Zero_All_Can_Tx_Buffers();
        if (Bootloader_Shutdown_Ticks < Bootloader_Zero_Output_Ticks)
        {
            ++Bootloader_Shutdown_Ticks;
        }
        return;
    }
    if (Application_Reset_Active)
    {
        Zero_All_Can_Tx_Buffers();
        if (Application_Reset_Ticks < Bootloader_Zero_Output_Ticks)
        {
            ++Application_Reset_Ticks;
        }
        return;
    }

#if GIMBAL_TRACE_ENABLE
    // 台架辨识触发：手柄 X（bit12）；单轴在线（裸台架）自动选轴，双轴在线
    // （整车/装机械）还必须同时按住 Q（选 yaw，bit6）或 E（选 pitch，bit7）。
    // START 已用于安全回 Bootloader，台架组合键不再占用 START。
    {
        const uint8_t key_x = (uint8_t)DR16.Get_Pad_Button_X();
        const uint8_t key_q = (uint8_t)DR16.Get_Keyboard_Key_Q();
        const uint8_t key_e = (uint8_t)DR16.Get_Keyboard_Key_E();
        const bool x_down = (key_x == (uint8_t)DR16_Key_Status_TRIG_FREE_PRESSED) ||
                            (key_x == (uint8_t)DR16_Key_Status_PRESSED);
        const bool q_down = (key_q == (uint8_t)DR16_Key_Status_TRIG_FREE_PRESSED) ||
                            (key_q == (uint8_t)DR16_Key_Status_PRESSED);
        const bool e_down = (key_e == (uint8_t)DR16_Key_Status_TRIG_FREE_PRESSED) ||
                            (key_e == (uint8_t)DR16_Key_Status_PRESSED);
        const uint8_t link_ok = (DR16.Get_Status() == DR16_Status_ENABLE) ? 1U : 0U;
        const uint8_t yaw_ok = ((Gimbal.Motor_Yaw.Get_Status() == Motor_DJI_Status_ENABLE) &&
                                (Gimbal.Motor_Yaw.Get_Encoder_Ready() != 0U)) ? 1U : 0U;
        const uint8_t pitch_ok = ((Gimbal.Motor_Pitch.Get_Status() == Motor_DJI_Status_ENABLE) &&
                                  (Gimbal.Motor_Pitch.Get_Encoder_Ready() != 0U)) ? 1U : 0U;
        Bench_ID_Poll(x_down ? 1U : 0U, link_ok, yaw_ok, pitch_ok,
                      q_down ? 1U : 0U, e_down ? 1U : 0U);
    }
    // 手动 1 kHz trace：手柄 Y（键盘位 bit4）按下沿触发，冻结并导出最近 1.024 s。
    // 给底盘窜动/摇杆转动/对准过程留完整波形（控制逻辑不受影响）。
    {
        const uint8_t key_y = (uint8_t)DR16.Get_Pad_Button_Y();
        const bool y_down = (key_y == (uint8_t)DR16_Key_Status_TRIG_FREE_PRESSED) ||
                            (key_y == (uint8_t)DR16_Key_Status_PRESSED);
        static bool s_trace_key_prev = false;
        if (y_down && !s_trace_key_prev && !Bench_ID_Busy())
        {
            Gimbal_Trace_Request_Dump();
        }
        s_trace_key_prev = y_down;
    }
#endif

#if GIMBAL_CALIB_MODE
    // 云台手转标定模式：只做云台解算（编码器/姿态读数）与遥测；
    // 底盘、云台闭环、发射机构全部不驱动，每拍把全车 CAN 指令缓冲清零（两轴零力矩）。
    Gimbal.TIM_1ms_Resolution_PeriodElapsedCallback();
    Zero_All_Can_Tx_Buffers();
#else
    Status_Control();

    //超级电容控制
    //Supercap_Control();

    Chassis_Control();
    Gimbal_Control();
    Gimbal.TIM_1ms_Resolution_PeriodElapsedCallback();
    Gimbal.TIM_1ms_Control_PeriodElapsedCallback();
    // Xbox 发射逻辑与中科大发射机构独立封装；先更新模式，再执行电机控制环。
    Booster_Control();
    Booster.TIM_1ms_Calculate_PeriodElapsedCallback();
#endif
#endif
}

/**
 * @brief 状态控制逻辑
 *
 */
// Status_Control 在 1 ms 周期更新小陀螺状态；Chassis_Control 同样处于启用状态。
void Class_Robot::Status_Control()
{
    // 判断遥控器状态是否正常，不在线或急停直接断控
    if (DR16.Get_Status() == DR16_Status_DISABLE)
    {
        return;
    }
    // 手柄 Y 键（键盘位 bit4 / DR16_KEY_SHIFT，上位机按住写 1）：我方阵营红↔蓝切换。
    // 上电默认红方（Manifold_Self_Color = Manifold_Enemy_Color_RED = 0）。
    // 与 X 键同一套按下沿检测 + 先见松开保护：上电时按住或长按只算一次，
    // 必须先见到松开、再见到按下才切下一个。只要求 DR16 在线（离线在上面已 return），
    // 不要求视觉链路在线。实际值由 Manifold_Data_Update() 写入 ec_to_vision.self_color。
    const uint8_t self_color_key_state = DR16.Get_Pad_Button_Y();
    const bool self_color_key_now =
        (self_color_key_state == DR16_Key_Status_TRIG_FREE_PRESSED) ||
        (self_color_key_state == DR16_Key_Status_PRESSED);
    static bool self_color_key_previous = false;
    static bool self_color_key_release_seen = false;
    if (!self_color_key_now)
    {
        self_color_key_release_seen = true;
    }
    else if (!self_color_key_previous && self_color_key_release_seen)
    {
        self_color_key_release_seen = false;
        if (Manifold_Self_Color == Manifold_Enemy_Color_RED)
        {
            Manifold_Self_Color = Manifold_Enemy_Color_BLUE;
        }
        else
        {
            Manifold_Self_Color = Manifold_Enemy_Color_RED;
        }
    }
    self_color_key_previous = self_color_key_now;

    // 小陀螺（旋转）模式：顺时针/逆时针由 CW/CCW 输入决定。
    if (DR16.Get_CCW() == 1)
    {
        Chassis_Gyroscope_Mode_Status = Robot_Gyroscope_Type_COUNTERCLOCKWISE;
    }
    else if (DR16.Get_CW() == 1)
    {
        Chassis_Gyroscope_Mode_Status = Robot_Gyroscope_Type_CLOCKWISE;
    }
    else
    {
        Chassis_Gyroscope_Mode_Status = Robot_Gyroscope_Type_DISABLE;
    }
}

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
