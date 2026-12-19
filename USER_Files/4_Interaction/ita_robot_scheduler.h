/**
 * @file    ita_robot_scheduler.h
 * @brief   整机定时调度器声明：TIM2 1 ms 中断的统一任务分发入口
 * @author  yssickjgd (1345578933@qq.com)
 * @version 1.0
 *
 * @copyright USTC-RoboWalker (c) 2023-2024
 *
 */
#ifndef ITA_ROBOT_SCHEDULER_H
#define ITA_ROBOT_SCHEDULER_H

#ifdef __cplusplus
extern "C" {
#endif

void Robot_TIM2_PeriodElapsedCallback(void);

#ifdef __cplusplus
}
#endif

#endif
