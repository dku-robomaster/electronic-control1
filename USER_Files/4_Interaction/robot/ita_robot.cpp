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

/**
 * @brief 控制交互端初始化
 *
 */
void Class_Robot::Init()
{

#if LAUNCHER_BENCH
    // 台架版：只初始化发射机构；键鼠上位机帧走 USART1（COM5，DR16 链路）。
    DR16.Init(&huart1);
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

    // 遥控器初始化
    DR16.Init(&huart1);

    //六轴惯性测量单位初始化
    BMI088_Chassis.Init(&hspi1, GPIOA, GPIO_PIN_4, GPIOB, GPIO_PIN_0);

    // 姿态感知绑定底盘惯性计
    Posture.Init(&BMI088_Chassis);

    // 视觉Manifold初始化
    Manifold.Init(&huart6);

    // 超级电容初始化
    // 参数：can线+can地址
    //Supercap.Init()

    // 底盘初始化
    Chassis.Init();
    Chassis.AHRS_Chassis = &BMI088_Chassis;

    // 云台初始化：速度环反馈走编码器差分。
    Gimbal.Init();
    Gimbal.Set_Posture(&Posture);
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
    // 台架版：键鼠上位机帧（DR16 兼容）→ 发射机构交互状态机 → 电机控制环。
    DR16.TIM_1ms_Calculate_PeriodElapsedCallback();
    Status_Control();
    Booster_Control();
    Booster.TIM_1ms_Calculate_PeriodElapsedCallback();
#else
    // 遥控器处理上升沿下降沿
    DR16.TIM_1ms_Calculate_PeriodElapsedCallback();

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
}

/**
 * @brief 状态控制逻辑
 *
 */
// Status_Control 在 1 ms 周期更新小陀螺状态；Chassis_Control 同样处于启用状态。
void Class_Robot::Status_Control()
{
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

        }

    }
}

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
