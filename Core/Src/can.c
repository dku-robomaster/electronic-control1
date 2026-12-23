/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    can.c
  * @brief   This file provides code for the configuration
  *          of the CAN instances.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "can.h"

/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

CAN_HandleTypeDef hcan1;
CAN_HandleTypeDef hcan2;

/* CAN1 init function */
void MX_CAN1_Init(void)
{

  /* USER CODE BEGIN CAN1_Init 0 */

  /* USER CODE END CAN1_Init 0 */

  /* USER CODE BEGIN CAN1_Init 1 */
  /* 2026-12-23 CAN1/CAN2 设备互换后的分配：
   *   CAN1 = 发射机构（拨盘 0x205 / 摩擦轮 0x206,0x207，命令 0x1FF）
   *        + 云台 Pitch（反馈 0x20A，命令 0x2FE）
   *   CAN2 = 底盘四轮（反馈 0x201~0x204，命令 0x200）
   *        + 云台 Yaw（反馈 0x209，命令 0x2FE）
   * 位时序 / 自动重发 / 中断优先级与外设分配无关，保持原配置不变。 */

  /* USER CODE END CAN1_Init 1 */
  hcan1.Instance = CAN1;
  hcan1.Init.Prescaler = 3;
  hcan1.Init.Mode = CAN_MODE_NORMAL;
  hcan1.Init.SyncJumpWidth = CAN_SJW_1TQ;
  // 2026-11-20 对照实验：CAN1 由 BS1=12/BS2=1（采样点 92.9%）
  //   改成 BS1=11/BS2=2（85.7%），与 CAN2 完全一致。
  //   目的：排除"两条总线采样点不同"这个变量。
  //   如果底盘电机改完也出问题 => 85.7% 这套位时序就是错的，两路都该换回 92.9%；
  //   如果底盘仍然正常、CAN2 仍然乱 => 问题不在位时序，去查 CAN2 过滤器/收发器。
  hcan1.Init.TimeSeg1 = CAN_BS1_11TQ;
  hcan1.Init.TimeSeg2 = CAN_BS2_2TQ;
  hcan1.Init.TimeTriggeredMode = DISABLE;
  hcan1.Init.AutoBusOff = ENABLE;
  hcan1.Init.AutoWakeUp = DISABLE;
  /* Fix40: CAN1 开启自动重发（2026-11-22 恢复）。
   *
   * AutoRetransmission = DISABLE 时(bxCAN 的 NART=1), 一帧如果因为仲裁失败
   * 被输掉, 硬件会【直接结束】这次请求, 不会重试, 而帧【根本没上过总线】。
   * 配合 CAN1 上"云台命令帧 ID 最小(0x2FE)、优先级最低"的结构,
   * 接 5 个电机时反馈帧变多, 仲裁冲突频繁, 云台命令帧就成了每次的输家,
   * 表现为"转一会卡一下突然加速再继续"。
   *
   * 开启自动重发后, 仲裁输掉的帧会留在邮箱里继续争取。
   * 【配套】drv_can.cpp 实现了"同一组最多一条在途命令 + 2 ms 新鲜度取消",
   * 否则一条卡住的帧会一直占住邮箱。
   *
   * 注：这段在队友的 infantry1 合并里被回退成了 DISABLE，
   *     而云台+发射机构又被搬到了 CAN2 上（CAN2 从来没开过自动重发），
   *     等于把 Fix40 的修复和它的保护对象一起弄丢了。 */
  hcan1.Init.AutoRetransmission = ENABLE;
  hcan1.Init.ReceiveFifoLocked = DISABLE;
  hcan1.Init.TransmitFifoPriority = DISABLE;
  if (HAL_CAN_Init(&hcan1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CAN1_Init 2 */

  /* USER CODE END CAN1_Init 2 */

}
/* CAN2 init function */
void MX_CAN2_Init(void)
{

  /* USER CODE BEGIN CAN2_Init 0 */

  /* USER CODE END CAN2_Init 0 */

  /* USER CODE BEGIN CAN2_Init 1 */

  /* USER CODE END CAN2_Init 1 */
  hcan2.Instance = CAN2;
  hcan2.Init.Prescaler = 3;
  hcan2.Init.Mode = CAN_MODE_NORMAL;
  hcan2.Init.SyncJumpWidth = CAN_SJW_1TQ;
  // 恢复原始配置 BS1=11 / BS2=2（采样点 85.7%），与 CAN1 一致。
  hcan2.Init.TimeSeg1 = CAN_BS1_11TQ;
  hcan2.Init.TimeSeg2 = CAN_BS2_2TQ;
  hcan2.Init.TimeTriggeredMode = DISABLE;
  hcan2.Init.AutoBusOff = ENABLE;
  hcan2.Init.AutoWakeUp = DISABLE;
  /* CAN2 开启自动重发（2026-11-22 新增，2026-12-23 总线互换后继续保留）。
   *
   * CAN2 现在承载【底盘 + 云台 Yaw】：0x201~0x204（底盘）与 0x209（Yaw）的
   * 反馈帧，命令帧 0x200（底盘）与 0x2FE（云台）。
   *
   * CAN 按 ID 仲裁，ID 越小优先级越高：反馈帧（0x201~0x204 / 0x209）优先，
   * 命令帧里 0x200 居中、0x2FE 全总线最低。所以【0x2FE 是每次仲裁冲突的输家】。
   *
   * NART=1（AutoRetransmission=DISABLE）时，输掉仲裁 = 这一帧根本没上过总线，
   * 电调收到的电流指令不连续 -> "转一会顿一下"；连续丢帧时电调会退出，
   * 反馈电流掉到 0。CAN1（发射机构 + Pitch）同理也有 0x2FE 最低优先级问题。
   * 两条总线都开自动重发，云台电调换到任一条总线都不用改配置。 */
  hcan2.Init.AutoRetransmission = ENABLE;
  hcan2.Init.ReceiveFifoLocked = DISABLE;
  hcan2.Init.TransmitFifoPriority = DISABLE;
  if (HAL_CAN_Init(&hcan2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CAN2_Init 2 */

  /* USER CODE END CAN2_Init 2 */

}

static uint32_t HAL_RCC_CAN1_CLK_ENABLED=0;

void HAL_CAN_MspInit(CAN_HandleTypeDef* canHandle)
{

  GPIO_InitTypeDef GPIO_InitStruct = {0};
  if(canHandle->Instance==CAN1)
  {
  /* USER CODE BEGIN CAN1_MspInit 0 */

  /* USER CODE END CAN1_MspInit 0 */
    /* CAN1 clock enable */
    HAL_RCC_CAN1_CLK_ENABLED++;
    if(HAL_RCC_CAN1_CLK_ENABLED==1){
      __HAL_RCC_CAN1_CLK_ENABLE();
    }

    __HAL_RCC_GPIOD_CLK_ENABLE();
    /**CAN1 GPIO Configuration
    PD0     ------> CAN1_RX
    PD1     ------> CAN1_TX
    */
    GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF9_CAN1;
    HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

    /* CAN1 interrupt Init */
    /* 【中断优先级方案】2026-11-22 记录
     *
     *   TIM2 (1 kHz 控制环) = 0   <- 最高，任何中断都不能抢它
     *   CAN1_RX0/RX1        = 1
     *   CAN2_RX0/RX1        = 1
     *
     *   Fix34 的教训：CAN 接收中断【抢占】控制中断时，ESC 收到新电流指令的
     *   延迟从 <=1 帧涨到 p90=3 帧（150 ms），而那段延迟里"保底替换了速度环
     *   输出"完全没有刹车能力，转子一路冲到 30 rad/s。
     *
     *   现在把 TIM2 提到 0，CAN 接收一律放 1：
     *     · CAN 接收【不能】抢控制环  ✓
     *     · 控制环能【抢占】CAN 接收（CAN 接收被推迟 <= 一个 TIM2 ISR 时长），
     *       这只影响反馈处理速度，不影响控制环的实时性。
     *   CAN1 FIFO0 深度 3 帧；5 电机时反馈间隔 200 us；TIM2 ISR 最坏 ~40 us
     *   => 仍有 160 us 余量，不会溢出丢帧。上板后用 rx209 速率核验。
     *
     *   ⚠ multi_pid_motor.ioc 的 NVIC 表已同步成同样的值，
     *     CubeMX 重新生成不会把 CAN1_RX 变回 0（那会重新引入抢占）。 */
    HAL_NVIC_SetPriority(CAN1_RX0_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(CAN1_RX0_IRQn);
    HAL_NVIC_SetPriority(CAN1_RX1_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(CAN1_RX1_IRQn);
  /* USER CODE BEGIN CAN1_MspInit 1 */

  /* USER CODE END CAN1_MspInit 1 */
  }
  else if(canHandle->Instance==CAN2)
  {
  /* USER CODE BEGIN CAN2_MspInit 0 */

  /* USER CODE END CAN2_MspInit 0 */
    /* CAN2 clock enable */
    __HAL_RCC_CAN2_CLK_ENABLE();
    HAL_RCC_CAN1_CLK_ENABLED++;
    if(HAL_RCC_CAN1_CLK_ENABLED==1){
      __HAL_RCC_CAN1_CLK_ENABLE();
    }

    __HAL_RCC_GPIOB_CLK_ENABLE();
    /**CAN2 GPIO Configuration
    PB5     ------> CAN2_RX
    PB6     ------> CAN2_TX
    */
    GPIO_InitStruct.Pin = GPIO_PIN_5|GPIO_PIN_6;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF9_CAN2;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* USER CODE BEGIN CAN2_MspInit 1 */
    /* CAN2 接收中断。CAN1/CAN2 的 IER 各自独立，drv_can 的 CAN_Init(&hcan2, ...)
       只打开了 CAN_IT_RX_FIFO0_MSG_PENDING，NVIC 这一层原来没人开，FIFO0 里的帧
       就一直躺着没人读：云台 0x209/0x20A 和发射机构 0x205~0x207 的反馈全部收不到，
       电机状态一直停在 DISABLE。优先级和 CAN1 保持一致（0,0）。*/
    HAL_NVIC_SetPriority(CAN2_RX0_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(CAN2_RX0_IRQn);
    HAL_NVIC_SetPriority(CAN2_RX1_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(CAN2_RX1_IRQn);
  /* USER CODE END CAN2_MspInit 1 */
  }
}

void HAL_CAN_MspDeInit(CAN_HandleTypeDef* canHandle)
{

  if(canHandle->Instance==CAN1)
  {
  /* USER CODE BEGIN CAN1_MspDeInit 0 */

  /* USER CODE END CAN1_MspDeInit 0 */
    /* Peripheral clock disable */
    HAL_RCC_CAN1_CLK_ENABLED--;
    if(HAL_RCC_CAN1_CLK_ENABLED==0){
      __HAL_RCC_CAN1_CLK_DISABLE();
    }

    /**CAN1 GPIO Configuration
    PD0     ------> CAN1_RX
    PD1     ------> CAN1_TX
    */
    HAL_GPIO_DeInit(GPIOD, GPIO_PIN_0|GPIO_PIN_1);

    /* CAN1 interrupt Deinit */
    HAL_NVIC_DisableIRQ(CAN1_RX0_IRQn);
    HAL_NVIC_DisableIRQ(CAN1_RX1_IRQn);
  /* USER CODE BEGIN CAN1_MspDeInit 1 */

  /* USER CODE END CAN1_MspDeInit 1 */
  }
  else if(canHandle->Instance==CAN2)
  {
  /* USER CODE BEGIN CAN2_MspDeInit 0 */

  /* USER CODE END CAN2_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_CAN2_CLK_DISABLE();
    HAL_RCC_CAN1_CLK_ENABLED--;
    if(HAL_RCC_CAN1_CLK_ENABLED==0){
      __HAL_RCC_CAN1_CLK_DISABLE();
    }

    /**CAN2 GPIO Configuration
    PB5     ------> CAN2_RX
    PB6     ------> CAN2_TX
    */
    HAL_GPIO_DeInit(GPIOB, GPIO_PIN_5|GPIO_PIN_6);

  /* USER CODE BEGIN CAN2_MspDeInit 1 */
    HAL_NVIC_DisableIRQ(CAN2_RX0_IRQn);
    HAL_NVIC_DisableIRQ(CAN2_RX1_IRQn);
  /* USER CODE END CAN2_MspDeInit 1 */
  }
}

/* USER CODE BEGIN 1 */
/**
  * @brief CAN2 接收中断入口。
  *
  * 放在 can.c 的 USER CODE 区而不是 stm32f4xx_it.c：.ioc 的 NVIC 表里没有
  * CAN2_RX0/RX1，CubeMX 重新生成时 it.c 会把非 USER CODE 的段落整段删掉，
  * 而这两个函数一丢，CAN2 的 RX0/RX1 中断就会掉进 Default_Handler 的死循环。
  * 若以后在 CubeMX 里把 CAN2 RX0/RX1 勾上，记得把这里删掉，否则会重复定义。
  */
void CAN2_RX0_IRQHandler(void)
{
    HAL_CAN_IRQHandler(&hcan2);
}

void CAN2_RX1_IRQHandler(void)
{
    HAL_CAN_IRQHandler(&hcan2);
}
/* USER CODE END 1 */
