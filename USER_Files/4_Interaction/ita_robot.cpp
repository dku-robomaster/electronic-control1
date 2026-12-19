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

/* Private macros ------------------------------------------------------------*/

/* 私有类型 ---- */

/* 私有变量 ------ */

// 爆发优先热量打表
static const float booster_burst_first_heat_max[10] = {200.0f,
                                                       250.0f,
                                                       300.0f,
                                                       350.0f,
                                                       400.0f,
                                                       450.0f,
                                                       500.0f,
                                                       550.0f,
                                                       600.0f,
                                                       650.0f,};

// 爆发优先冷却打表
static const float booster_burst_first_heat_cd[10] = {10.0f,
                                                      15.0f,
                                                      20.0f,
                                                      25.0f,
                                                      30.0f,
                                                      35.0f,
                                                      40.0f,
                                                      45.0f,
                                                      50.0f,
                                                      60.0f,};

// 冷却优先热量打表
static const float booster_cd_first_heat_max[10] = {50.0f,
                                                    85.0f,
                                                    120.0f,
                                                    155.0f,
                                                    190.0f,
                                                    225.0f,
                                                    260.0f,
                                                    295.0f,
                                                    330.0f,
                                                    400.0f,};

// 冷却优先冷却打表
static const float booster_cd_first_heat_cd[10] = {40.0f,
                                                   45.0f,
                                                   50.0f,
                                                   55.0f,
                                                   60.0f,
                                                   65.0f,
                                                   70.0f,
                                                   75.0f,
                                                   80.0f,
                                                   80.0f,};

/* Private function declarations ---------------------------------------------*/

/* 函数原型声明 -- */

/**
 * @brief 长按左键有限自动机
 *
 */
 

/**
 * @brief 热量自检测逻辑
 *
 */
 

/**
 * @brief 控制交互端初始化
 *
 */
void Class_Robot::Init()
{
    /*
    // 未按过状态，松开状态，按下状态，长按状态
    FSM_DR16_Left_Mouse_Press_Hold.Robot = this;
    FSM_DR16_Left_Mouse_Press_Hold.Init(4, FSM_Press_Hold_Status_STOP);

    // 热量自检测逻辑初始化
    FSM_Heat_Detector.Robot = this;
    FSM_Heat_Detector.Init(2, FSM_Heat_Detector_Status_CLOSE);

    // 一键调头定时器初始化
    Timer_Turn_About.Init(3000);

    // 视觉切换目标定时器初始化
    Timer_Switch_Target.Init(1);

    // 能量机关切换回装甲板定时器初始化
    Timer_Rune_To_Armor.Init(1);*/

    // 底盘跟随PID初始化，纯P控制
    PID_Chassis_Follow.Init(3.0f, 0.0f, 0.0f, 0.0f, 4.0f * PI, 4.0f * PI);

    // 底盘超级电容功率控制PID初始化
    //PID_Supercap_Chassis_Power.Init(0.10f, 1.5f, 0.0f, 0.0f, 120.0f, 120.0f, 0.1f, 0.0f, 0.0f, 0.0f, 45.0f);

    // 底盘裁判系统功率控制PID初始化
    //PID_Referee_Chassis_Power.Init(0.05f, 1.5f, 0.0f, 0.0f, 120.0f, 120.0f, 0.1f, 0.0f, 0.0f, 0.0f, 45.0f);

    // 底盘斜坡函数初始化
    // 底盘斜坡函数：加速 2.5 m/s²（起步不冲），减速 6.0 m/s²（松手要停得住）。
    // 原来是 3.0 / 5.0，X 轴比 Y 轴还慢，3 m/s 松手要 1 秒、走出 1.5 m。
    // ⚠ 6.0 已接近地面摩擦极限（μ·g ≈ 6~7 m/s²），再往上会打滑，打滑后反而溜更远。
    // 加速保持 2.5 m/s²; 减速从 10 提到 15 m/s², 配合 chassis.ramp_step_lin_down=0.03(15 m/s²)
    // 让平移松杆后的速度目标更快归零(旋转的 Slope_Omega/ramp_step_ang 不再加码)。
    Slope_Speed_X.Init(2.5f / 1000.0f, 15.0f / 1000.0f);
    Slope_Speed_Y.Init(2.5f / 1000.0f, 15.0f / 1000.0f);
    // 角速度斜坡: 加速仍为 12.57 rad/s²; 减速单独加到 80 rad/s²,
    // 配合 chassis.ramp_step_ang=0.08(40 rad/s²) 让满角速度目标约 0.31 s 归零。
    Slope_Omega.Init(4.0f * PI / 1000.0f, 80.0f / 1000.0f);

    // 遥控器初始化
    DR16.Init(&huart1);

    //六轴惯性测量单位初始化
    BMI088_Chassis.Init(&hspi1, GPIOA, GPIO_PIN_4, GPIOB, GPIO_PIN_0);

    // 姿态感知绑定底盘惯性计
    Posture.Init(&BMI088_Chassis);

    // 视觉Manifold初始化
    // 视觉Manifold初始化（融合后接在 USART6，C 板的 J29 三线口；
    // 队友工程里原本挂的是 UART3，C 板上没有引出，所以一直是注释状态）
    Manifold.Init(&huart6);

    // 超级电容初始化
    // ⚠ 超级电容暂时【没有接入】，这一行保持注释状态。
    //
    // 后果（不是 bug，是现状，别被下面那些代码误导）：
    //   · Supercap 对象从未 Init，Get_Status() 恒为 Supercap_24_Status_DISABLE；
    //   · 所以 Chassis_Control() 里"超容在线则加功率"那一段永远进不去；
    //   · Supercap_Control() 整个函数没有任何调用点；
    //   · 下面两个 TIM 回调照调不误（对象存在、BSS 清零，不会崩），
    //     但它们算出来的东西没有任何地方消费。
    //
    // 等真的装了超容再打开这一行，并确认：
    //   CAN 总线（现在是 CAN1 还是单独一条）、容量、充电/放电电流上限、
    //   以及 chassis_power_first_power / chassis_hp_first_power 那两张表要不要跟着改。
    //Supercap.Init(&hcan1);

    // 裁判系统
    //Referee.Init(&huart6);

    // 底盘初始化
    Chassis.Init();
    Chassis.AHRS_Chassis = &BMI088_Chassis;

    // 云台初始化：速度环反馈走编码器差分。
    Gimbal.Init();
    Gimbal.Set_Posture(&Posture);

    // 中科大发射机构：M2006(C610)+双 GM3508(C620)。
    // 默认失能；RB 短按一次开启摩擦轮（停火），再短按一次关闭（失能）。
    //
    // 【关键修复】删掉这里的三个 Set_* 覆盖。
    //   它们会在 Init 之后把 crt_booster.h 里【唯一的数据源】覆盖掉,
    //   导致前面几轮改的发射机构参数【根本没生效】—— 这是 最大的坑：
    //     Set_Max_Ammo_Shoot_Frequency(15.0f) 覆盖了 crt_booster.h 的 8.0
    //       => 连发实际跑在 15 发/s = 11.78 rad/s,
    //          实测 222154 里连发段拨盘稳在 10.9 rad/s（精确吻合）,
    //          比队友工程验证过的 6.283 rad/s(60 RPM)高 74%,
    //          本地热量估算 5 秒打满 700 => 频率归零 => 拨盘停转
    //          => "转一下停一下"的极限环 => 反馈的"连续的单发在卡顿"。
    //     Set_Friction_Omega(40.0f) 覆盖了 crt_booster.h 的 60.0
    //       => 此前"摩擦轮提速"完全没生效（实测 frTarget 恒为 40000 mrad/s）。
    //     Set_Heat_Limit_Max(100.0f) 覆盖了交互层每拍下发的 700
    //       => 热量上限只剩 100, 连发几乎立刻就停。
    //   保留单一数据源（crt_booster.h + 交互层），参数改动才不会再"改了个寂寞"。
    Booster.Init();
    Booster.Set_Booster_Control_Type(Booster_Control_Type_DISABLE);
    // 摩擦轮目标转速：crt_booster.h 的 Friction_Omega = 700 rad/s（定稿）
    //   【2026-11-26】对齐上游中科大框架原版（也是 700），比赛固件恒定此值。
    // 拨盘目标射速  : crt_booster.h 的 Target_Ammo_Shoot_Frequency = 12 发/s（定稿）
    // 热量上限/冷却 : ita_booster_control.cpp 每拍下发 700 / 10（RM 规则值）
}

/**
 * @brief 控制交互端循环任务
 *
 */
void Class_Robot::Loop()
{
    // BMI088 SPI reads execute in foreground context, never inside TIM2 ISR.
    BMI088_Chassis.Sample_Task();

    // ── 视觉链路 ──────────────────────────────────────────────────
    // 三件事按顺序：先消费 Jetson 回来的云台绝对角，再把本地状态回填，
    // 最后按 50 Hz 发出去。放在 Loop 里而不是 main，是因为这些都是
    // Class_Robot 的成员（Manifold_Control 还是 protected）。
    Manifold_Control();
    Manifold_Data_Update();
    Manifold.TIM_10ms_Send_PeriodElapsedCallback();

    // 视觉存活检测：1 秒一次。没收到帧就把 Manifold 判 DISABLE，
    // Gimbal_Control() 里那道 Get_Status() 门随之关闭，云台退回速控。
    {
        static uint32_t last_manifold_alive = 0;
        if (HAL_GetTick() - last_manifold_alive >= 1000)
        {
            last_manifold_alive = HAL_GetTick();
            TIM_1000ms_Alive_PeriodElapsedCallback();
        }
    }

    // UI 初始化交给 Referee 调试时再启用，当前底盘调试不依赖
    /*
    if (UI_Init_Status == false)
    {
        Referee.Set_Referee_UI_Change_Flag_Clear();
        Referee_Draw_Static_UI();
        UI_Init_Status = true;
    }
    else
    {
        Referee_Draw_Dynamic_UI();
    }
    */
}

/**
 * @brief TIM定时器中断定期检测模块是否存活
 *
 */
/**
 * @brief 1 秒存活检测
 *
 * @note 目前只检视觉（Manifold）。另外两个先注释掉：
 *       · Referee（裁判系统）：串口还没接，Init 没调用，检了也没意义；
 *       · Supercap（超级电容）：同样没装。
 *       两者都等硬件到位后把注释去掉即可，结构不用改。
 */
void Class_Robot::TIM_1000ms_Alive_PeriodElapsedCallback()
{
    // Referee.TIM_1000ms_Alive_PeriodElapsedCallback();
    Manifold.TIM_1000ms_Alive_PeriodElapsedCallback();
    // Supercap.TIM_1000ms_Alive_PeriodElapsedCallback();
}

/**
 * @brief TIM定时器中断定期检测模块是否存活
 *
 */
void Class_Robot::TIM_100ms_Alive_PeriodElapsedCallback()
{
    DR16.TIM_100ms_Alive_PeriodElapsedCallback();

    Chassis.TIM_100ms_Alive_PeriodElapsedCallback();
    BMI088_Chassis.TIM_100ms_Alive_PeriodElapsedCallback();
    Gimbal.TIM_100ms_Alive_PeriodElapsedCallback();
    Booster.TIM_100ms_Alive_PeriodElapsedCallback();
}

/**
 * @brief 定时器计算函数
 *
 */
 /*
void Class_Robot::TIM_100ms_Calculate_Callback()
{
    // 底盘功率控制PID
    if (Supercap.Get_Status() == Supercap_24_Status_ENABLE)
    {
        if (Referee.Get_Status() == Referee_Status_DISABLE || Referee.Get_Referee_Trust_Status() == Referee_Data_Status_DISABLE)
        {
            // 裁判系统掉线或远端信息不可信
            if (Robot_Chassis_Type == Robot_Chassis_Type_POWER)
            {
                PID_Supercap_Chassis_Power.Set_Target(chassis_power_first_power[Robot_Level - 1]);
            }
            else if (Robot_Chassis_Type == Robot_Chassis_Type_HP)
            {
                PID_Supercap_Chassis_Power.Set_Target(chassis_hp_first_power[Robot_Level - 1]);
            }
        }
        else
        {
            // 裁判系统可信

            PID_Supercap_Chassis_Power.Set_Target(Referee.Get_Self_Chassis_Power_Max());
        }
        PID_Supercap_Chassis_Power.Set_Now(Supercap.Get_Chassis_Power());
        PID_Supercap_Chassis_Power.TIM_Calculate_PeriodElapsedCallback();
        PID_Referee_Chassis_Power.Set_Integral_Error(0.0f);
    }
    else if (Referee.Get_Status() == Referee_Status_ENABLE && Referee.Get_Referee_Trust_Status() == Referee_Data_Status_ENABLE)
    {
        PID_Referee_Chassis_Power.Set_Target(Referee.Get_Self_Chassis_Power_Max());
        PID_Referee_Chassis_Power.Set_Now(Referee.Get_Chassis_Power());
        PID_Referee_Chassis_Power.TIM_Calculate_PeriodElapsedCallback();
        PID_Supercap_Chassis_Power.Set_Integral_Error(0.0f);
    }
    else
    {
        PID_Supercap_Chassis_Power.Set_Integral_Error(0.0f);
        PID_Referee_Chassis_Power.Set_Integral_Error(0.0f);
    }
}*/

/**
 * @brief 定时器计算函数
 *
 */
 /*
void Class_Robot::TIM_10ms_Calculate_PeriodElapsedCallback()
{
    Manifold_Control();

    Manifold.TIM_10ms_Send_PeriodElapsedCallback();

    // 同上：超容未接入，这里发出去的帧没人收，等装了再启用。
    Supercap.TIM_10ms_Send_PeriodElapsedCallback();
}*/

/**
 * @brief 定时器计算函数
 *
 */
void Class_Robot::TIM_2ms_Calculate_PeriodElapsedCallback()
{
    Chassis.TIM_2ms_Resolution_PeriodElapsedCallback();
    Chassis.TIM_2ms_Control_PeriodElapsedCallback();
}

/**
 * @brief 定时器计算函数
 *
 */
void Class_Robot::TIM_1ms_Calculate_Callback()
{
    // 一键调头定时器
    //Timer_Turn_About.TIM_1ms_Calculate_PeriodElapsedCallback();
    // 视觉切换目标定时器
    //Timer_Switch_Target.TIM_1ms_Calculate_PeriodElapsedCallback();
    // 能量机关切换回装甲板定时器
    //Timer_Rune_To_Armor.TIM_1ms_Calculate_PeriodElapsedCallback();
    // 长按左键有限自动机
    //FSM_DR16_Left_Mouse_Press_Hold.TIM_1ms_Calculate_PeriodElapsedCallback();

    // 遥控器处理上升沿下降沿
    DR16.TIM_1ms_Calculate_PeriodElapsedCallback();

    // IMU sampling runs in Class_Robot::Loop() outside this interrupt.
    // The ISR consumes the most recent validated sample only.

    Status_Control();
    //Supercap_Control();
    // Xbox 左摇杆、LB/LT 小陀螺和云台跟随在交互层统一解算底盘目标。
    Chassis_Control();
    Gimbal_Control();
    Gimbal.TIM_1ms_Resolution_PeriodElapsedCallback();
    Gimbal.TIM_1ms_Control_PeriodElapsedCallback();
    // Xbox 发射逻辑与中科大发射机构独立封装；先更新模式，再执行电机控制环。
    Booster_Control();
    Booster.TIM_1ms_Calculate_PeriodElapsedCallback();
}

/**
 * @brief 裁判系统画静态UI
 *
 */
 /*
void Class_Robot::Referee_Draw_Static_UI()
{
    // 底盘警戒线左
    Struct_Referee_Data_Interaction_Graphic_Config *graphic_chassis_warning_left_line = Referee.Set_Referee_UI_Line(0, 0, Referee_Data_Interaction_Graphic_Color_ORANGE, 5, 400, 0, 660, 540);
    // 底盘警戒线右
    Struct_Referee_Data_Interaction_Graphic_Config *graphic_chassis_warning_right_line = Referee.Set_Referee_UI_Line(0, 1, Referee_Data_Interaction_Graphic_Color_ORANGE, 5, 1550, 0, 1290, 540);
    // 弹道竖直线
    Struct_Referee_Data_Interaction_Graphic_Config *graphic_booster_aiming_straight_line = Referee.Set_Referee_UI_Line(0, 2, Referee_Data_Interaction_Graphic_Color_MAIN, 2, 975, 350, 975, 500);
    // 近战准星直线
    Struct_Referee_Data_Interaction_Graphic_Config *graphic_booster_near_line  = Referee.Set_Referee_UI_Line(0, 3, Referee_Data_Interaction_Graphic_Color_MAIN, 2, 975 - 140, 400, 975 + 140, 400);
    // 中距离准星矩形
    Struct_Referee_Data_Interaction_Graphic_Config *graphic_booster_middle_rectangle = Referee.Set_Referee_UI_Rectangle(0, 4, Referee_Data_Interaction_Graphic_Color_MAIN, 2, 960, 540, 990, 500);
    // 发送当前五个图形
    Referee.UART_Send_Interaction_UI_Graphic_5(graphic_chassis_warning_left_line, graphic_chassis_warning_right_line, graphic_booster_aiming_straight_line, graphic_booster_near_line , graphic_booster_middle_rectangle);
    // 准备发送下一组
    HAL_Delay(34);

    // 云台航向指示直线
    Struct_Referee_Data_Interaction_Graphic_Config *graphic_gimbal_vision_line = Referee.Set_Referee_UI_Line(1, 0, Referee_Data_Interaction_Graphic_Color_MAIN, 4, 960, 100, 960, 150);
    // 裁判系统备用状态标记圆
    Struct_Referee_Data_Interaction_Graphic_Config *graphic_referee_status_circle = Referee.Set_Referee_UI_Circle(2, 1, Referee_Data_Interaction_Graphic_Color_WHITE, 5, 1440 + 7 / 2 + 15, 375, 15);
    // 裁判系统备用颜色标记圆
    Struct_Referee_Data_Interaction_Graphic_Config *graphic_referee_color_status_circle = Referee.Set_Referee_UI_Circle(2, 2, Referee_Data_Interaction_Graphic_Color_WHITE, 5, 1440 + 7 / 2 + 15 * 6, 375, 15);
    // 裁判系统备用底盘标记圆
    Struct_Referee_Data_Interaction_Graphic_Config *graphic_referee_chassis_status_circle = Referee.Set_Referee_UI_Circle(2, 3, Referee_Data_Interaction_Graphic_Color_WHITE, 5, 1440 + 7 / 2 + 15 * 11, 375, 15);
    // 裁判系统备用发射机构标记圆
    Struct_Referee_Data_Interaction_Graphic_Config *graphic_referee_booster_status_circle = Referee.Set_Referee_UI_Circle(2, 4, Referee_Data_Interaction_Graphic_Color_WHITE, 5, 1440 + 7 / 2 + 15 * 15, 375, 15);
    // 发送当前五个图形
    Referee.UART_Send_Interaction_UI_Graphic_5(graphic_gimbal_vision_line, graphic_referee_status_circle, graphic_referee_color_status_circle, graphic_referee_chassis_status_circle, graphic_referee_booster_status_circle);
    // 准备发送下一组
    HAL_Delay(34);

    // 裁判系统备用字符串
    Struct_Referee_Data_Interaction_Graphic_Config *graphic_ref_color_chs_bst_lv_string = Referee.Set_Referee_UI_String(2, 0, Referee_Data_Interaction_Graphic_Color_ORANGE, 3, 1440, 350, 15, 30);
    // 发送当前字符串
    Referee.UART_Send_Interaction_UI_Graphic_String(graphic_ref_color_chs_bst_lv_string, "ref_color_chs_bst_lv");
    // 准备发送下一组
    HAL_Delay(34);
}*/

/**
 * @brief 裁判系统画动态UI
 *
 */
 /*
void Class_Robot::Referee_Draw_Dynamic_UI()
{
    // 底盘速度模式字符串
    Struct_Referee_Data_Interaction_Graphic_Config *graphic_chassis_speed_mode_string;
    // 发送当前字符串
    if(Supercap_Accelerate_Status == true && Supercap_Burst_Mode_Status == true)
    {
        graphic_chassis_speed_mode_string = Referee.Set_Referee_UI_String(3, 0, Referee_Data_Interaction_Graphic_Color_GREEN, 6, 1680, 640, 40, 30);
        Referee.UART_Send_Interaction_UI_Graphic_String(graphic_chassis_speed_mode_string, "burst");
    }
    else if(Supercap_Accelerate_Status == true && Supercap_Burst_Mode_Status == false)
    {
        graphic_chassis_speed_mode_string = Referee.Set_Referee_UI_String(3, 0, Referee_Data_Interaction_Graphic_Color_GREEN, 6, 1680, 640, 40, 30);
        Referee.UART_Send_Interaction_UI_Graphic_String(graphic_chassis_speed_mode_string, "accel");
    }
    else
    {
        graphic_chassis_speed_mode_string = Referee.Set_Referee_UI_String(3, 0, Referee_Data_Interaction_Graphic_Color_ORANGE, 4, 1680, 640, 40, 30);
        Referee.UART_Send_Interaction_UI_Graphic_String(graphic_chassis_speed_mode_string, "normal");
    }
    // 准备发送下一组
    HAL_Delay(34);

    // 底盘姿态模式字符串
    Struct_Referee_Data_Interaction_Graphic_Config *graphic_chassis_posture_mode_string;
    // 发送当前字符串
    if(Chassis_Gyroscope_Mode_Status == Robot_Gyroscope_Type_CLOCKWISE || Chassis_Gyroscope_Mode_Status == Robot_Gyroscope_Type_COUNTERCLOCKWISE)
    {
        // 小陀螺特殊模式
        graphic_chassis_posture_mode_string = Referee.Set_Referee_UI_String(3, 1, Referee_Data_Interaction_Graphic_Color_GREEN, 6, 1680, 560, 40, 30);
        Referee.UART_Send_Interaction_UI_Graphic_String(graphic_chassis_posture_mode_string, "gyro");
    }
    else
    {
        // 否则底盘跟随
        graphic_chassis_posture_mode_string = Referee.Set_Referee_UI_String(3, 1, Referee_Data_Interaction_Graphic_Color_ORANGE, 4, 1680, 560, 40, 30);
        Referee.UART_Send_Interaction_UI_Graphic_String(graphic_chassis_posture_mode_string, "follow");
    }
    // 准备发送下一组
    HAL_Delay(34);

    // 自瞄识别模式字符串
    Struct_Referee_Data_Interaction_Graphic_Config *graphic_autoaiming_mode_string;
    // 发送当前字符串
    if(Manifold_Aiming_Priority == Manifold_Aiming_Priority_RUNE)
    {
        // 能量机关特殊模式
        graphic_autoaiming_mode_string = Referee.Set_Referee_UI_String(7, 1, Referee_Data_Interaction_Graphic_Color_GREEN, 6, 1680, 480, 40, 30);
        Referee.UART_Send_Interaction_UI_Graphic_String(graphic_autoaiming_mode_string, "rune");
    }
    else
    {
        // 否则装甲板
        graphic_autoaiming_mode_string = Referee.Set_Referee_UI_String(7, 1, Referee_Data_Interaction_Graphic_Color_ORANGE, 4, 1680, 480, 40, 30);
        Referee.UART_Send_Interaction_UI_Graphic_String(graphic_autoaiming_mode_string, "armor");
    }
    // 准备发送下一组
    HAL_Delay(34);

    // 底盘功率标记整数
    bool tmp_chassis_alive_flag = true;
    for(int i = 0; i < 4; i++)
    {
        // 底盘掉线
        if(Chassis.Motor_Steer[i].Get_Status() == Motor_DJI_Status_DISABLE || Chassis.Motor_Wheel[i].Get_Status() == Motor_DJI_Status_DISABLE)
        {
            tmp_chassis_alive_flag = false;
            break;
        }
    }
    Struct_Referee_Data_Interaction_Graphic_Config *graphic_chassis_power_integer;
    if(tmp_chassis_alive_flag == false)
    {
        // 底盘掉线
        graphic_chassis_power_integer = Referee.Set_Referee_UI_Integer(3, 2, Referee_Data_Interaction_Graphic_Color_PURPLE, 5, 1720, 750, 50, Referee.Get_Self_Chassis_Power_Max());
    }
    else
    {
        // 底盘在线
        graphic_chassis_power_integer = Referee.Set_Referee_UI_Integer(3, 2, Referee_Data_Interaction_Graphic_Color_GREEN, 5, 1720, 750, 50, Referee.Get_Self_Chassis_Power_Max());
    }
    // 底盘方向指示
    float delta_angle = Gimbal.Get_Now_Yaw_Angle();
    float tmp_x = 50 * arm_cos_f32(PI / 4.0f - delta_angle);
    float tmp_y = 50 * arm_sin_f32(PI / 4.0f - delta_angle);
    // 底盘方向指示线前
    Struct_Referee_Data_Interaction_Graphic_Config *graphic_chassis_status_line_front;
    graphic_chassis_status_line_front = Referee.Set_Referee_UI_Line(3, 3, Referee_Data_Interaction_Graphic_Color_WHITE, 3, uint32_t(960 + tmp_x), uint32_t(100 + tmp_y), uint32_t(960 - tmp_y), uint32_t(100 + tmp_x));
    // 底盘方向指示线后
    Struct_Referee_Data_Interaction_Graphic_Config *graphic_chassis_status_line_back;
    graphic_chassis_status_line_back = Referee.Set_Referee_UI_Line(3, 4, Referee_Data_Interaction_Graphic_Color_MAIN, 3, uint32_t(960 - tmp_x), uint32_t(100 - tmp_y), uint32_t(960 + tmp_y), uint32_t(100 - tmp_x));
    // 底盘方向指示线左
    Struct_Referee_Data_Interaction_Graphic_Config *graphic_chassis_status_line_left;
    graphic_chassis_status_line_left = Referee.Set_Referee_UI_Line(3, 5, Referee_Data_Interaction_Graphic_Color_WHITE, 3, uint32_t(960 - tmp_x), uint32_t(100 - tmp_y), uint32_t(960 - tmp_y), uint32_t(100 + tmp_x));
    // 底盘方向指示线右
    Struct_Referee_Data_Interaction_Graphic_Config *graphic_chassis_status_line_right;
    graphic_chassis_status_line_right = Referee.Set_Referee_UI_Line(3, 6, Referee_Data_Interaction_Graphic_Color_WHITE, 3, uint32_t(960 + tmp_x), uint32_t(100 + tmp_y), uint32_t(960 + tmp_y), uint32_t(100 - tmp_x));
    Referee.UART_Send_Interaction_UI_Graphic_5(graphic_chassis_power_integer, graphic_chassis_status_line_front, graphic_chassis_status_line_back, graphic_chassis_status_line_left, graphic_chassis_status_line_right);
    HAL_Delay(34);

    // 裁判系统备用状态标记圆
    Struct_Referee_Data_Interaction_Graphic_Config *graphic_referee_status_circle;
    if (Referee.Get_Status() == Referee_Status_DISABLE || Referee.Get_Referee_Trust_Status() == Referee_Data_Status_DISABLE)
    {
        // 裁判系统踢出
        graphic_referee_status_circle = Referee.Set_Referee_UI_Circle(5, 0, Referee_Data_Interaction_Graphic_Color_BLACK, 15, 1440 + 7 / 2 + 15, 375, 7);
    }
    else
    {
        // 裁判系统在线
        graphic_referee_status_circle = Referee.Set_Referee_UI_Circle(5, 0, Referee_Data_Interaction_Graphic_Color_MAIN, 15, 1440 + 7 / 2 + 15, 375, 7);
    }
    // 裁判系统备用颜色标记圆
    Struct_Referee_Data_Interaction_Graphic_Config *graphic_referee_color_status_circle;
    if (Manifold_Self_Color == Manifold_Enemy_Color_RED)
    {
        // 自家设定红色
        graphic_referee_color_status_circle = Referee.Set_Referee_UI_Circle(5, 1, Referee_Data_Interaction_Graphic_Color_PINK, 15, 1440 + 7 / 2 + 15 * 6, 375, 7);
    }
    else if (Manifold_Self_Color == Manifold_Enemy_Color_BLUE)
    {
        // 自家设定蓝色
        graphic_referee_color_status_circle = Referee.Set_Referee_UI_Circle(5, 1, Referee_Data_Interaction_Graphic_Color_CYAN, 15, 1440 + 7 / 2 + 15 * 6, 375, 7);
    }
    // 裁判系统备用底盘标记圆
    Struct_Referee_Data_Interaction_Graphic_Config *graphic_referee_chassis_status_circle;
    if (Robot_Chassis_Type == Robot_Chassis_Type_HP)
    {
        // 血量优先
        graphic_referee_chassis_status_circle = Referee.Set_Referee_UI_Circle(5, 2, Referee_Data_Interaction_Graphic_Color_CYAN, 15, 1440 + 7 / 2 + 15 * 11, 375, 7);
    }
    else if (Robot_Chassis_Type == Robot_Chassis_Type_POWER)
    {
        // 功率优先
        graphic_referee_chassis_status_circle = Referee.Set_Referee_UI_Circle(5, 2, Referee_Data_Interaction_Graphic_Color_PINK, 15, 1440 + 7 / 2 + 15 * 11, 375, 7);
    }
    // 裁判系统备用发射机构标记圆
    Struct_Referee_Data_Interaction_Graphic_Config *graphic_referee_booster_status_circle;
    if (Robot_Booster_Type == Robot_Booster_Type_CD)
    {
        // 冷却优先
        graphic_referee_booster_status_circle = Referee.Set_Referee_UI_Circle(5, 3, Referee_Data_Interaction_Graphic_Color_CYAN, 15, 1440 + 7 / 2 + 15 * 15, 375, 7);
    }
    else if (Robot_Booster_Type == Robot_Booster_Type_BURST)
    {
        // 爆发优先
        graphic_referee_booster_status_circle = Referee.Set_Referee_UI_Circle(5, 3, Referee_Data_Interaction_Graphic_Color_PINK, 15, 1440 + 7 / 2 + 15 * 15, 375, 7);
    }
    // 裁判系统备用等级整数
    Struct_Referee_Data_Interaction_Graphic_Config *graphic_referee_level_status_integer = Referee.Set_Referee_UI_Integer(5, 4, Referee_Data_Interaction_Graphic_Color_GREEN, 3, 1440 + 15 * 18, 375, 15, Robot_Level);
    Referee.UART_Send_Interaction_UI_Graphic_5(graphic_referee_status_circle, graphic_referee_color_status_circle, graphic_referee_chassis_status_circle, graphic_referee_booster_status_circle, graphic_referee_level_status_integer);
    // 准备发送下一组
    HAL_Delay(34);

    // 超级电容放电状态矩形
    Struct_Referee_Data_Interaction_Graphic_Config *graphic_supercap_working_status_rectangle;
    if (Supercap_Enable == false)
    {
        // 操作手踢出超级电容
        graphic_supercap_working_status_rectangle = Referee.Set_Referee_UI_Rectangle(6, 0, Referee_Data_Interaction_Graphic_Color_BLACK, 10, 760, 210, 760 + 1900 / 5, 180);
    }
    else if (Supercap.Get_Status() == false)
    {
        // 超级电容掉线
        graphic_supercap_working_status_rectangle = Referee.Set_Referee_UI_Rectangle(6, 0, Referee_Data_Interaction_Graphic_Color_PURPLE, 10, 760, 210, 760 + 1900 / 5, 180);
    }
    else if (Supercap_Accelerate_Status == true)
    {
        if(Supercap_Burst_Mode_Status == false)
        {
            // 加速模式
            graphic_supercap_working_status_rectangle = Referee.Set_Referee_UI_Rectangle(6, 0, Referee_Data_Interaction_Graphic_Color_YELLOW, 10, 760, 210, 760 + 1900 / 5, 180);
        }
        else if (Supercap_Burst_Mode_Status == true)
        {
            // 爆发模式
            graphic_supercap_working_status_rectangle = Referee.Set_Referee_UI_Rectangle(6, 0, Referee_Data_Interaction_Graphic_Color_ORANGE, 10, 760, 210, 760 + 1900 / 5, 180);
        }
    }
    else
    {
        // 常规工作模式
        graphic_supercap_working_status_rectangle = Referee.Set_Referee_UI_Rectangle(6, 0, Referee_Data_Interaction_Graphic_Color_WHITE, 10, 760, 210, 760 + 1900 / 5, 180);
    }
    // 超级电容能量矩形
    Struct_Referee_Data_Interaction_Graphic_Config *graphic_supercap_energy_rectangle;
    if (Supercap.Get_Energy_Status() == Supercap_24_Energy_Status_NORMAL)
    {
        // 正常电量
        graphic_supercap_energy_rectangle = Referee.Set_Referee_UI_Rectangle(6, 1, Referee_Data_Interaction_Graphic_Color_GREEN, 20, 765, 195, 765 + Supercap.Get_Now_Energy() / 5, 195);
    }
    else if (Supercap.Get_Energy_Status() == Supercap_24_Energy_Status_WARNING)
    {
        // 警告电量
        graphic_supercap_energy_rectangle = Referee.Set_Referee_UI_Rectangle(6, 1, Referee_Data_Interaction_Graphic_Color_YELLOW, 20, 765, 195, 765 + Supercap.Get_Now_Energy() / 5, 195);
    }
    else
    {
        // 低电量
        graphic_supercap_energy_rectangle = Referee.Set_Referee_UI_Rectangle(6, 1, Referee_Data_Interaction_Graphic_Color_PURPLE, 20, 765, 195, 765 + Supercap.Get_Now_Energy() / 5, 195);
    }
    Referee.UART_Send_Interaction_UI_Graphic_2(graphic_supercap_working_status_rectangle, graphic_supercap_energy_rectangle);
    // 准备发送下一组
    HAL_Delay(34);

    // 超级电容电量整型
    Struct_Referee_Data_Interaction_Graphic_Config *graphic_supercap_energy_integer;
    if (Supercap.Get_Energy_Status() == Supercap_24_Energy_Status_NORMAL)
    {
        // 正常电量
        graphic_supercap_energy_integer = Referee.Set_Referee_UI_Integer(6, 2, Referee_Data_Interaction_Graphic_Color_GREEN, 3, 765, 155, 30, Supercap.Get_Now_Energy());
    }
    else if (Supercap.Get_Energy_Status() == Supercap_24_Energy_Status_WARNING)
    {
        // 警告电量
        graphic_supercap_energy_integer = Referee.Set_Referee_UI_Integer(6, 2, Referee_Data_Interaction_Graphic_Color_YELLOW, 3, 765, 155, 30, Supercap.Get_Now_Energy());
    }
    else
    {
        // 低电量
        graphic_supercap_energy_integer = Referee.Set_Referee_UI_Integer(6, 2, Referee_Data_Interaction_Graphic_Color_PURPLE, 3, 765, 155, 30, Supercap.Get_Now_Energy());
    }
    // 云台灯条yaw角圆弧

    // 云台Pitch角浮点数
    Struct_Referee_Data_Interaction_Graphic_Config *graphic_pitch_float;
    if(Gimbal.Motor_Yaw.Get_Status() == Motor_DJI_Status_DISABLE || Gimbal.Motor_Pitch.Get_Status() == Motor_DJI_Status_DISABLE)
    {
        // 云台掉线
        graphic_pitch_float = Referee.Set_Referee_UI_Float(4, 1, Referee_Data_Interaction_Graphic_Color_PURPLE, 5, 50, 780, 40, Math_Modulus_Normalization(Gimbal.Get_Now_Pitch_Angle(), 2.0f * PI) / DEG_TO_RAD);
    }
    else
    {
        // 云台在线
        graphic_pitch_float = Referee.Set_Referee_UI_Float(4, 1, Referee_Data_Interaction_Graphic_Color_GREEN, 5, 50, 780, 40, Math_Modulus_Normalization(Gimbal.Get_Now_Pitch_Angle(), 2.0f * PI) / DEG_TO_RAD);
    }
    // 自瞄方框
    Struct_Referee_Data_Interaction_Graphic_Config *graphic_autoaiming_range_rectangle;
    if (Manifold.Get_Status() == Manifold_Status_DISABLE)
    {
        // 自瞄掉线
        graphic_autoaiming_range_rectangle = Referee.Set_Referee_UI_Rectangle(7, 0, Referee_Data_Interaction_Graphic_Color_PURPLE, 1, 700, 340, 1200, 750);
    }
    else if (Timer_Switch_Target.Get_Now_Status() == Timer_Status_RESET || Timer_Switch_Target.Get_Now_Status() == Timer_Status_WAIT)
    {
        if(Manifold_Autoaiming_Status == false)
        {
            // 抓到目标但未跟随
            graphic_autoaiming_range_rectangle = Referee.Set_Referee_UI_Rectangle(7, 0, Referee_Data_Interaction_Graphic_Color_YELLOW, 3, 700, 340, 1200, 750);
        }
        else
        {
            // 抓到且跟随目标
            graphic_autoaiming_range_rectangle = Referee.Set_Referee_UI_Rectangle(7, 0, Referee_Data_Interaction_Graphic_Color_GREEN, 3, 700, 340, 1200, 750);
        }
    }
    else
    {
        // 未抓到目标
        graphic_autoaiming_range_rectangle = Referee.Set_Referee_UI_Rectangle(7, 0, Referee_Data_Interaction_Graphic_Color_WHITE, 1, 700, 340, 1200, 750);
    }
    // 摩擦轮转速整型
    Struct_Referee_Data_Interaction_Graphic_Config *graphic_friction_omega_integer;
    if(Booster.Motor_Friction_Right.Get_Status() == Motor_DJI_Status_DISABLE || Booster.Motor_Friction_Left.Get_Status() == Motor_DJI_Status_DISABLE || Booster.Motor_Driver.Get_Status() == Motor_DJI_Status_DISABLE)
    {
        // 发射机构掉线
        graphic_friction_omega_integer = Referee.Set_Referee_UI_Integer(8, 0, Referee_Data_Interaction_Graphic_Color_PURPLE, 5, 50, 850, 50, Booster.Get_Friction_Omega());
    }
    else if (FSM_Heat_Detector.Get_Now_Status_Serial() == FSM_Heat_Detector_Status_CLOSE)
    {
        // 发射机构在线但未启用
        graphic_friction_omega_integer = Referee.Set_Referee_UI_Integer(8, 0, Referee_Data_Interaction_Graphic_Color_WHITE, 5, 50, 850, 50, Booster.Get_Friction_Omega());
    }
    else
    {
        // 发射机构启用
        graphic_friction_omega_integer = Referee.Set_Referee_UI_Integer(8, 0, Referee_Data_Interaction_Graphic_Color_GREEN, 5, 50, 850, 50, Booster.Get_Friction_Omega());
    }
    Referee.UART_Send_Interaction_UI_Graphic_5(graphic_supercap_energy_integer, graphic_pitch_float, graphic_pitch_float, graphic_autoaiming_range_rectangle, graphic_friction_omega_integer);
    // 准备发送下一组
    HAL_Delay(34);

    // 系统警告信息
    Struct_Referee_Data_Interaction_Graphic_Config *graphic_competition_warning = Referee.Set_Referee_UI_String(9, 0, Referee_Data_Interaction_Graphic_Color_ORANGE, 4, 960 - 14 * 30 - 20, 800, 30, 30);
    // 发送当前字符串
    if (Referee.Get_Self_PM01_Booster_Status() == Referee_Data_Status_DISABLE)
    {
        // 发射机构未激活
        Referee.UART_Send_Interaction_UI_Graphic_String(graphic_competition_warning, "_____booster_deactivated_____");
    }
    else if (Referee.Get_17mm_Remaining() < 20)
    {
        // 缺子弹
        Referee.UART_Send_Interaction_UI_Graphic_String(graphic_competition_warning, "_________lack_bullet_________");
    }
    else if (Chassis_Gyroscope_Mode_Status != Robot_Gyroscope_Type_DISABLE && Chassis.Get_Now_Omega() < 0.5f)
    {
        // 小陀螺堵墙
        Referee.UART_Send_Interaction_UI_Graphic_String(graphic_competition_warning, "____gyro_fail,_leave wall____");
    }
    else
    {
        // 没有警告
        Referee.UART_Send_Interaction_UI_Graphic_String(graphic_competition_warning, " ");
    }
    // 准备发送下一组
    HAL_Delay(34);
}*/

/**
 * @brief 状态控制逻辑
 *
 */
// Status_Control 在 1 ms 周期更新小陀螺/底盘跟随状态；Chassis_Control 同样处于启用状态。
void Class_Robot::Status_Control()
{
    // ── 整车复位（最高优先级，放在所有模式判断之前）───────────────
    //
    // 原来这段嵌在下面的 if (Ctrl == FREE) 分支里，要走到它必须先满足
    // "Ctrl 未按下"。只要 Ctrl 的状态判断出任何异常、或者上层提前 return，
    // 按 BACK 就完全没反应 —— 而它是电机失控时唯一的软件救命键，
    // 不能挂在任何条件后面。
    //
    // 现在紧跟在线判断之后：只要有帧、且 home == 1，立刻复位。
    // 上位机连发 3 帧（约 42 ms）保证丢一两帧也能收到。
    if (DR16.Get_Home() == 1)
    {
        HAL_NVIC_SystemReset();
    }

    // 判断遥控器状态是否正常，不在线或急停直接断控
    if (DR16.Get_Status() == DR16_Status_DISABLE) //|| DR16.Get_Left_Switch() == DR16_Switch_Status_DOWN)
    {
        return;
    }
    else
    {

        // 整车状态控制
        if (DR16.Get_Keyboard_Key_Ctrl() == DR16_Key_Status_FREE)
        {
            // 没有按下Ctrl

            // 小陀螺（旋转）模式
            //
            // Yaw 轴 360 度机械行程，顺时针/逆时针由 CW/CCW 输入决定。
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

            // 底盘跟随（toggle，和 X 键开反向补偿是同一套做法）
            //
            // 之前这里每次调用都先无条件写 Chassis_Follow_Mode_Status = false，
            // 只有 Q/E 按下那一拍才置 true，下一拍立刻被清回去 —— 跟随实际只
            // 存活 1 ms，跟没做一样。现在改成边沿翻转的持久状态：
            //   按一下 Y -> 开，再按一下 -> 关，中间一直保持。
            //
            // Y 键在 DR16 里是键盘位 bit4（采集端把 Xbox Y 映射到这一位），
            // 和 X 键（右拨杆）互不干扰。
            {
                static bool follow_key_previous = false;
                static bool follow_key_release_seen = false;
                const uint8_t key_state = DR16.Get_Pad_Button_Y();
                const bool key_now = (key_state == DR16_Key_Status_TRIG_FREE_PRESSED) ||
                                     (key_state == DR16_Key_Status_PRESSED);
                if (!key_now)
                {
                    follow_key_release_seen = true;
                }
                else if (!follow_key_previous && follow_key_release_seen)
                {
                    // 只在"按下沿"翻转一次。上电必须见过一次松开才允许首次开启，
                    // 避免开机时正好按着 Y 直接进跟随。
                    Chassis_Follow_Mode_Status = !Chassis_Follow_Mode_Status;
                }
                follow_key_previous = key_now;
            }
            // 整车复位已经提到函数最前面，这里不再重复检查。
            // 超级电容模式
            /*if (DR16.Get_Pad_Button_Y() == DR16_Key_Status_PRESSED)
            {
                Supercap_Accelerate_Status = true;
                Supercap_Burst_Mode_Status = false;
            }
            else if (DR16.Get_Keyboard_Key_B() == DR16_Key_Status_PRESSED)
            {
                Supercap_Accelerate_Status = true;
                Supercap_Burst_Mode_Status = true;
            }
            else
            {
                Supercap_Accelerate_Status = false;
            }*/

            /*// 自瞄模式
            if (DR16.Get_Mouse_Right_Key() == DR16_Key_Status_PRESSED)
            {
                Manifold_Autoaiming_Status = true;
            }
            else
            {
                Manifold_Autoaiming_Status = false;
            }*/

            /*// 能量机关
            if(DR16.Get_Keyboard_Key_V() == DR16_Key_Status_TRIG_FREE_PRESSED)
            {
                if(Manifold_Aiming_Priority == Manifold_Aiming_Priority_RUNE)
                {
                    Manifold_Aiming_Priority = Manifold_Aiming_Priority_ARMOR;
                    FSM_DR16_Left_Mouse_Press_Hold.Set_Hold_Time_Threshold(FSM_DR16_Left_Mouse_Press_Hold.Get_Default_Hold_Time_Threshold());
                }
                else
                {
                    Manifold_Aiming_Priority = Manifold_Aiming_Priority_RUNE;
                    Timer_Rune_To_Armor.Set_Delay(30000);
                    FSM_DR16_Left_Mouse_Press_Hold.Set_Hold_Time_Threshold(1000);
                }
            }
            if(FSM_DR16_Left_Mouse_Press_Hold.Get_Now_Status_Serial() == FSM_Press_Hold_Status_HOLD)
            {
                Manifold_Aiming_Priority = Manifold_Aiming_Priority_ARMOR;
            }*/
        }

        /*else if (DR16.Get_Keyboard_Key_Ctrl() == DR16_Key_Status_PRESSED)
        {
            // 按下了Ctrl

            if (DR16.Get_Pad_Button_Y() == DR16_Key_Status_FREE)
            {
                // 没有按下Shift

            }
            else if (DR16.Get_Pad_Button_Y() == DR16_Key_Status_PRESSED)
            {*/
                // 按下了Shift

                /*// 是否启用超级电容
                if (DR16.Get_Keyboard_Key_C() == DR16_Key_Status_TRIG_FREE_PRESSED)
                {
                    Math_Boolean_Logical_Not(&Supercap_Enable);
                }*/

                /*// 设置自瞄己方颜色
                if (DR16.Get_Keyboard_Key_Q() == DR16_Key_Status_TRIG_FREE_PRESSED)
                {
                    Referee.Set_Referee_Trust_Status(Referee_Data_Status_DISABLE);
                    if(Manifold_Self_Color == Manifold_Enemy_Color_RED)
                    {
                        Manifold_Self_Color = Manifold_Enemy_Color_BLUE;
                    }
                    else if(Manifold_Self_Color == Manifold_Enemy_Color_BLUE)
                    {
                        Manifold_Self_Color = Manifold_Enemy_Color_RED;
                    }
                }*/

                /*// 踢出裁判系统
                if (DR16.Get_Keyboard_Key_X() == DR16_Key_Status_TRIG_FREE_PRESSED)
                {
                    if (Referee.Get_Referee_Trust_Status() == Referee_Data_Status_ENABLE)
                    {
                        Referee.Set_Referee_Trust_Status(Referee_Data_Status_DISABLE);
                    }
                    else if (Referee.Get_Referee_Trust_Status() == Referee_Data_Status_DISABLE)
                    {
                        Referee.Set_Referee_Trust_Status(Referee_Data_Status_ENABLE);
                    }
                }*/

                // 设置底盘属性
                /*if (DR16.Get_Keyboard_Key_A() == DR16_Key_Status_TRIG_FREE_PRESSED)
                {
                    //Referee.Set_Referee_Trust_Status(Referee_Data_Status_DISABLE);
                    if(Robot_Chassis_Type == Robot_Chassis_Type_HP)
                    {
                        Robot_Chassis_Type = Robot_Chassis_Type_POWER;
                    }
                    else if(Robot_Chassis_Type == Robot_Chassis_Type_POWER)
                    {
                        Robot_Chassis_Type = Robot_Chassis_Type_HP;
                    }
                }*/

               /*// 设置发射机构属性
                if (DR16.Get_Keyboard_Key_S() == DR16_Key_Status_TRIG_FREE_PRESSED)
                {
                    Referee.Set_Referee_Trust_Status(Referee_Data_Status_DISABLE);
                    if(Robot_Booster_Type == Robot_Booster_Type_CD)
                    {
                        Robot_Booster_Type = Robot_Booster_Type_BURST;
                    }
                    else if(Robot_Booster_Type == Robot_Booster_Type_BURST)
                    {
                        Robot_Booster_Type = Robot_Booster_Type_CD;
                    }
                }

                // 设置等级
                if (DR16.Get_Keyboard_Key_E() == DR16_Key_Status_TRIG_FREE_PRESSED)
                {
                    Referee.Set_Referee_Trust_Status(Referee_Data_Status_DISABLE);
                    Robot_Level++;
                    Math_Constrain(&Robot_Level, (int32_t) 1, (int32_t) 10);
                }
                else if (DR16.Get_Keyboard_Key_D() == DR16_Key_Status_TRIG_FREE_PRESSED)
                {
                    Referee.Set_Referee_Trust_Status(Referee_Data_Status_DISABLE);
                    Robot_Level--;
                    Math_Constrain(&Robot_Level, (int32_t) 1, (int32_t) 10);
                }

                // 刷新UI
                if (DR16.Get_Keyboard_Key_R() == DR16_Key_Status_TRIG_FREE_PRESSED)
                {
                    UI_Init_Status = false;
                }
            }
        }*/
    }
/*
    if(Referee.Get_Status() == Referee_Status_ENABLE && Referee.Get_Referee_Trust_Status() == Referee_Data_Status_ENABLE)
    {
        if(Referee.Get_Self_ID() == Referee_Data_Robots_ID_RED_INFANTRY_3 || Referee.Get_Self_ID() == Referee_Data_Robots_ID_RED_INFANTRY_4 || Referee.Get_Self_ID() == Referee_Data_Robots_ID_RED_INFANTRY_5)
        {
            Manifold_Self_Color = Manifold_Enemy_Color_RED;
        }
        else if(Referee.Get_Self_ID() == Referee_Data_Robots_ID_BLUE_INFANTRY_3 || Referee.Get_Self_ID() == Referee_Data_Robots_ID_BLUE_INFANTRY_4 || Referee.Get_Self_ID() == Referee_Data_Robots_ID_BLUE_INFANTRY_5)
        {
            Manifold_Self_Color = Manifold_Enemy_Color_BLUE;
        }

        Robot_Level = Referee.Get_Self_Level();
    }
    if(Timer_Rune_To_Armor.Get_Now_Status() == Timer_Status_TIMEOUT)
    {
        Manifold_Aiming_Priority = Manifold_Aiming_Priority_ARMOR;
    }*/
}

/**
 * @brief 视觉Manifold控制逻辑
 *
 */
 /**
 * @brief 视觉链路最小接入：判存活 + 判目标有效 + 把绝对角指令转成云台目标角
 *
 * @note 1) 视觉发的是【绝对目标角，单位是度】。协议文件里明确写了
 *          "传输单位是度不是弧度，按弧度理解云台会疯狂空转"。
 *       2) Set_Now_Gimbal_Yaw/Pitch 在新协议里已经是空实现（deprecated），
 *          视觉直接给绝对角，所以这里不再上报当前角。
 *       3) 视觉给的是绝对角，交互层统一消费；这里不设云台目标角。
 */
void Class_Robot::Manifold_Control()
{
    // 视觉的"消费端"统一在 Gimbal_Control() 里：
    //   那里用 A 键的 Gimbal_Yaw_Speed_Mode 决定走位控还是速控，
    //   再结合这里的 Get_Status() / Get_Vision_Target_Valid() 判断目标有效性。
    //
    // 所以这里**不能再设云台目标角** —— 两个函数都在 1 kHz 上跑，
    // 谁后调谁生效，会变成每拍互相覆盖。这里只保留一个统一入口，
    // 将来把开火许可、弹速档位接进来时放这儿。
    (void)Manifold;
}

/**
 * @brief 超级电容控制逻辑
 *
 */
 /*
// ⚠ 本车【没有装超级电容】，这个函数目前没有任何调用点
//   （下面 "//Supercap_Control();" 那行是注释掉的）。
//   函数体是照 USTC 框架留的，等装了超容、Supercap.Init() 打开之后再启用。
//   在装之前不要根据这里的 0.8f 系数去推断实际功率上限 ——
//   实际值来自 Chassis_Control() 里按等级查的那两张表。
void Class_Robot::Supercap_Control()
{
    // 根据裁判系统是否在线与可信决定功率
    if (Referee.Get_Status() == Referee_Status_DISABLE || Referee.Get_Referee_Trust_Status() == Referee_Data_Status_DISABLE)
    {
        if (Robot_Chassis_Type == Robot_Chassis_Type_POWER)
        {
            Supercap.Set_Power_Limit_Max(chassis_power_first_power[Robot_Level - 1] * 0.8f);
        }
        else if (Robot_Chassis_Type == Robot_Chassis_Type_HP)
        {
            Supercap.Set_Power_Limit_Max(chassis_hp_first_power[Robot_Level - 1] * 0.8f);
        }
    }
    else
    {
        Supercap.Set_Power_Limit_Max(Referee.Get_Self_Chassis_Power_Max() * 0.8f);
    }

    Supercap.Set_Buffer_Energy_Loop_Status(Supercap_24_Data_Status_ENABLE);
    Supercap.Set_Chassis_Buffer_Energy(Referee.Get_Chassis_Energy_Buffer());
    Supercap.Set_Power_Compensate_Max(300.0f);

    // 超级电容开启状态控制

    Enum_Supercap_24_Data_Status tmp_status = Supercap_24_Data_Status_ENABLE;

    // 只按"遥控器是否在线"判断。原来还带一个 || Get_Left_Switch() == DOWN，
    // 但采集端已经把 Switch_1 固定成下档（手柄没有物理拨档），
    // 那一半永远为真 —— 等于超容永远失能，是个死判断。
    if (DR16.Get_Status() == DR16_Status_DISABLE)
    {
        // 遥控器断掉则失能超级电容
        Supercap_Auto_Restart_Flag = false;
        tmp_status = Supercap_24_Data_Status_DISABLE;
    }
    else if (Supercap_Enable == false)
    {
        // 操作手手动关闭则失能超级电容
        Supercap_Auto_Restart_Flag = false;
        tmp_status = Supercap_24_Data_Status_DISABLE;
    }
    else if (Gimbal.Motor_Yaw.Get_Status() == Motor_DJI_Status_DISABLE && Gimbal.Motor_Pitch.Get_Status() == Motor_DJI_Status_DISABLE)
    {
        // 云台掉电则失能超级电容
        Supercap_Auto_Restart_Flag = false;
        tmp_status = Supercap_24_Data_Status_DISABLE;
    }
    else if(Referee.Get_Status() == Referee_Status_ENABLE && Referee.Get_Referee_Trust_Status() == Referee_Data_Status_ENABLE && Referee.Get_Self_PM01_Chassis_Status() == Referee_Data_Status_DISABLE)
    {
        // 底盘裁判系统掉电则失能超级电容
        Supercap_Auto_Restart_Flag = false;
        tmp_status = Supercap_24_Data_Status_DISABLE;
    }
    else
    {
        // 缓冲能量耗尽后超级电容的控制
        if (Referee.Get_Chassis_Energy_Buffer() <= Restrict_Enable_Buffer_Energy)
        {
            // 如果仅仅因为缓冲能量即将耗尽，则失能超级电容，同时准备下次开启
            Supercap_Auto_Restart_Flag = true;
            tmp_status = Supercap_24_Data_Status_DISABLE;
        }
        else if (Referee.Get_Chassis_Energy_Buffer() >= Restrict_Disable_Buffer_Energy && Supercap_Auto_Restart_Flag == true)
        {
            // 缓冲能量恢复满，且是仅仅因为缓冲能量即将耗尽而失能，则开启超级电容
            Supercap_Auto_Restart_Flag = false;
            tmp_status = Supercap_24_Data_Status_ENABLE;
        }
        else if (Supercap_Auto_Restart_Flag == true)
        {
            // 自动重启期间，超级电容关闭
            tmp_status = Supercap_24_Data_Status_DISABLE;
        }
    }
    Supercap.Set_Supercap_Enable_Status(tmp_status);
}
}*/

/*
 * @brief 底盘控制逻辑
 *
 */
void Class_Robot::Manifold_Data_Update()
{
    // ① 摩擦轮实测角速度（视觉端拿它换算弹速v0 = ω × 半径 × 滑动系数）
    Manifold.Set_Friction_Omega(Booster.Motor_Friction_Left.Get_Now_Filter_Omega());

    // ② 底盘自转角速度：Chassis.Get_Now_AHRS_Omega() 按顺时针为正返回，和云台 yaw 同号。
    Manifold.Set_Chassis_Yaw_Rate(Chassis.Get_Now_AHRS_Omega() * 180.0f / PI);

    // ③ 相机平动速度（相机系）
    //    底盘速度是"前进/横移"两个分量，先按云台 yaw 旋到云台朝向：
    //        fwd = vx·cosψ − vy·sinψ   （前进分量）
    //        lat = vx·sinψ + vy·cosψ   （横移分量）
    //    再映射到相机系：z=前、x=右、y=下。
    //    ⚠ lat 的左右正负取决于底盘轮子的安装方向，**上台架对一下**：
    //      机器人往左平移时 lat 应该是正的（这时 v_cam.x 才是负的）。
    //      符号搞反了补偿会变成加倍打偏，比不补偿还糟。
    const float yaw = Gimbal.Get_Now_Yaw_Angle();
    const float cos_y = arm_cos_f32(yaw);
    const float sin_y = arm_sin_f32(yaw);
    // Chassis 现在是 +X=车右 / +Y=车头；先换回本段公式用的 前进 vx / 左移 vy。
    const float vx_forward = Chassis.Get_Now_Velocity_Y();
    const float vy_left = -Chassis.Get_Now_Velocity_X();
    const float fwd = vx_forward * cos_y - vy_left * sin_y;
    const float lat = vx_forward * sin_y + vy_left * cos_y;
    Manifold.Set_Chassis_Velocity_Z(fwd);   // 相机系 z = 向前
    Manifold.Set_Chassis_Velocity_X(-lat);  // 相机系 x = 向右（lat 是左正）
    Manifold.Set_Chassis_Velocity_Y(0.0f);  // 相机系 y = 竖直向下，无升降速度
}

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
