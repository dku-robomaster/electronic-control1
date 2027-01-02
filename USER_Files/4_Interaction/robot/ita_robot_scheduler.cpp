/**
 * @file    ita_robot_scheduler.cpp
 * @brief   TIM2 1 ms 调度器：整机与云台 1 ms，底盘 2 ms，电机存活检测 100 ms
 * @author  yssickjgd (1345578933@qq.com)
 * @version 1.0
 *
 * @copyright USTC-RoboWalker (c) 2023-2024
 *
 */

#include "ita_robot_scheduler.h"
#include "ita_robot.h"
#include "1_Middleware/1_Driver/CAN/drv_can.h"
#include <cstdint>

extern Class_Robot robot;

void Robot_TIM2_PeriodElapsedCallback(void)
{
    static uint8_t divider_2ms = 0U;
    static uint8_t divider_100ms = 0U;

    // Keep sensor/input and gimbal calculations on a fixed 1 ms cadence.
    robot.TIM_1ms_Calculate_Callback();

    // START 停机关断：只继续发零电流帧，不再跑底盘/云台/发射控制与存活检查。
    if (robot.Is_Bootloader_Shutdown_Active() || robot.Is_Application_Reset_Active())
    {
        TIM_CAN_PeriodElapsedCallback();
        return;
    }

#if GIMBAL_CALIB_MODE
    // 云台手转标定模式：1 ms 回调里已把 CAN 指令缓冲清零，这里只补发零指令；
    // 不跑 2 ms 底盘控制、不跑 100 ms 存活状态机，避免任何执行器被驱动。
    TIM_CAN_PeriodElapsedCallback();
    return;
#endif

    // Chassis feedback/control is intentionally updated every 2 ms, before TX.
    if (++divider_2ms >= 2U)
    {
        divider_2ms = 0U;
        robot.TIM_2ms_Calculate_PeriodElapsedCallback();
    }

    if (++divider_100ms >= 100U)
    {
        divider_100ms = 0U;
        robot.TIM_100ms_Alive_PeriodElapsedCallback();
    }

    // Send the freshest command buffers after this tick's control calculations.
    TIM_CAN_PeriodElapsedCallback();
}
