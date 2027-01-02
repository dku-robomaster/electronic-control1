/* USER CODE BEGIN Header */
/**
 * @file : main.c
 * @brief : Chassis + USTC Booster + Gimbal + DR16 + BMI088
 *
 * *****************************************************************************
 * *****************************************************************************
 */
/* USER CODE END Header */
/* 头文件包含 ---- */
#include "main.h"
#include "can.h"
#include "dma.h"
#include "stm32f4xx_hal.h"
#include "stm32f4xx_hal_def.h"
#include "stm32f4xx_hal_uart.h"
#include "usart.h"
#include "gpio.h"
#include "tim.h"
#include "spi.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "2_Device/Motor/dvc_motor_dji.h"
#include "2_Device/DR16/dvc_dr16.h"
#include "2_Device/AHRS/AHRS_BMI088/dvc_ahrs_bmi088.h"
#include "3_Chariot/1_Module/Chassis/crt_chassis.h"
#include "3_Chariot/1_Module/Gimbal/Gimbal_Motor/crt_gimbal_trace.h"
#include "3_Chariot/1_Module/Gimbal/Gimbal_Motor/crt_gimbal_bench_id.h"
#include "4_Interaction/robot/ita_robot.h"
#include "1_Middleware/1_Driver/UART/drv_uart.h"
extern volatile uint8_t DR16_Launcher_RB;
extern volatile uint8_t DR16_Launcher_RT;
// 反向补偿武装状态。
extern volatile uint8_t Gimbal_Gyro_Compensation_Armed;
// 反向补偿的内部状态。
extern volatile float Gimbal_Gyro_Compensation_Value;  // 补偿量, rad/s
extern volatile float Gimbal_Gyro_Angle_Error;  // 累积的世界系角度误差, rad
extern volatile float Gimbal_Gyro_Chassis_GZ;  // 底盘 Z 轴角速度, rad/s
extern volatile float Gimbal_Yaw_Speed_Command;  // yaw 总速度目标, rad/s
extern volatile float Gimbal_Yaw_Osc_Frequency;  // yaw 振荡频率, Hz（0 = 无）
extern volatile float Gimbal_Yaw_Osc_Amplitude;  // yaw 振荡角度摆幅, rad（0 = 无）
extern volatile float Gimbal_Pitch_Osc_Frequency;  // pitch 振荡频率, Hz（0 = 无）
extern volatile float Gimbal_Pitch_Osc_Amplitude;  // pitch 振荡角度摆幅, rad（0 = 无）
// 云台控制环执行频率探针（说明见 crt_gimbal_motor.cpp 顶部）。
extern volatile uint32_t Gimbal_Ctrl_Tick_Count;
extern volatile uint32_t Gimbal_Ctrl_Last_Tick;
#include "1_Middleware/1_Driver/CAN/drv_can.h"
#include "1_Middleware/1_Driver/TIM/drv_tim.h"
#include "4_Interaction/robot/ita_robot_scheduler.h"
#include <cstdint>
#include <cstdio>
#include <cstring>

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* 私有宏定义 -- */
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* 私有变量 ------ */

/* USER CODE BEGIN PV */

// Class_AHRS_BMI088 BMI088_Chassis;
Class_Robot robot;

// Application 位于 0x08020000（sector 5 起），sector 0 起为 Bootloader。
constexpr uint32_t kBootloaderBaseAddress = 0x08000000UL;
constexpr uint32_t kApplicationBaseAddress = 0x08020000UL;
constexpr uint32_t kApplicationEndAddress = 0x08100000UL;  // 896 KiB 应用区上界（不含）
constexpr uint32_t kSramStartAddress = 0x20000000UL;
constexpr uint32_t kSramEndAddress = 0x20020000UL;

/**
 * @brief 安全关机完成后，停止应用外设并跳转到指定固件的复位入口。
 *
 * 调用前 TIM2 调度器已连续 30 ms 发送四轮/云台/发射机构全 0 A。
 * 这里恢复默认时钟/外设状态，切换向量表与栈，再把控制权交给目标 Reset_Handler。
 * 目标为 Application 时用于软件复位整车控制；目标为 Bootloader 时用于重新无线烧录。
 */
[[noreturn]] __attribute__((noinline)) static void Jump_To_Firmware_Image(
    uint32_t image_base, uint32_t image_limit, bool enter_bootloader)
{
    const uint32_t image_stack =
        *reinterpret_cast<volatile uint32_t *>(image_base);
    const uint32_t image_reset =
        *reinterpret_cast<volatile uint32_t *>(image_base + 4UL);
    const uint32_t image_entry = image_reset & ~1UL;

    // 向量表异常时不允许把 MSP/PC 跳到非法地址；硬件复位仍由 Bootloader 接管。
    if ((image_stack < kSramStartAddress) || (image_stack > kSramEndAddress) ||
        ((image_stack & 0x7UL) != 0UL) || ((image_reset & 1UL) == 0UL) ||
        (image_entry < image_base) || (image_entry >= image_limit))
    {
        HAL_GPIO_WritePin(GPIOE, GPIO_PIN_9,
                          enter_bootloader ? GPIO_PIN_RESET : GPIO_PIN_SET);
        NVIC_SystemReset();
        __builtin_unreachable();
    }

    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_9,
                      enter_bootloader ? GPIO_PIN_RESET : GPIO_PIN_SET);
    __disable_irq();

    HAL_TIM_Base_Stop_IT(&htim2);
    HAL_TIM_Base_DeInit(&htim2);
    HAL_UART_DeInit(&huart1);
    HAL_CAN_Stop(&hcan1);
    HAL_CAN_DeInit(&hcan1);
#if !LAUNCHER_BENCH
    HAL_CAN_Stop(&hcan2);
    HAL_CAN_DeInit(&hcan2);
    HAL_SPI_DeInit(&hspi1);
#endif

    SysTick->CTRL = 0UL;
    SysTick->LOAD = 0UL;
    SysTick->VAL = 0UL;
    SCB->ICSR = SCB_ICSR_PENDSTCLR_Msk | SCB_ICSR_PENDSVCLR_Msk;
    HAL_DeInit();
    (void)HAL_RCC_DeInit();

    for (uint32_t i = 0U; i < 8U; ++i)
    {
        NVIC->ICER[i] = 0xFFFFFFFFUL;
        NVIC->ICPR[i] = 0xFFFFFFFFUL;
    }
    SCB->VTOR = image_base;
    __DSB();
    __ISB();

    // 切 MSP 后不能再从旧栈取任何局部变量，因此栈切换、开中断和分支放在同一段汇编。
    __asm volatile(
        "msr msp, %0\n\t"
        "dsb\n\t"
        "isb\n\t"
        "cpsie i\n\t"
        "bx %1\n\t"
        :
        : "r"(image_stack), "r"(image_reset)
        : "memory");
    __builtin_unreachable();
}

/* USER CODE END PV */

/* 私有函数声明 -- */
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/**
 * @brief 调试用：记录 0x205 和 0x20A 两帧反馈的原始字节
 * @note 这两个值在回调里原样抄下来（Rx_Buffer->Data 的前 4 字节），
 * 不经过 Data_Process、不经过任何电机对象。用来回答一个问题：
 * 拨弹和云台 Pitch 拿到的到底是不是同一份反馈。
 */
static volatile int16_t g_raw205_angle = 0;
static volatile int16_t g_raw205_omega = 0;
static volatile int16_t g_raw20A_angle = 0;
static volatile int16_t g_raw20A_omega = 0;

/**
 * @brief CAN1 接收回调 —— 发射机构 + 云台 Pitch + Manifold 视觉分片
 * @note CAN1 承载发射机构（0x205~0x207，控制帧 0x1FF）与云台 Pitch（0x20A，
 *       控制帧 0x2FE）；云台两轴反馈（0x209 Yaw / 0x20A Pitch）两条总线都收，
 *       电调接在 CAN1 还是 CAN2 上都能解析，换线不用重烧固件。
 *       2026-12-24 起 Manifold 视觉链路也走 CAN1（A5 帧按 7 字节分片）：
 *       0x310 = Jetson → C 板（cmd1 vision_to_ec / cmd3 assist_to_ec），
 *       C 板 → Jetson 用 0x311（见 dvc_manifold.h 的分片说明）。
 */
void CAN_Booster_Pitch_Call_Back(Struct_CAN_Rx_Buffer *Rx_Buffer)
{
    switch (Rx_Buffer->Header.StdId)
    {
        case (MANIFOLD_CAN_ID_VISION_TO_EC):
        {
            // 视觉链路分片：拼帧 / CRC 校验在 Class_Manifold 内部完成
            robot.Manifold.CAN_RxCpltCallback(Rx_Buffer);
        }
        break;
        case (0x205):
        {
            g_raw205_angle = (int16_t)((uint16_t)Rx_Buffer->Data[0] |
                                       ((uint16_t)Rx_Buffer->Data[1] << 8));
            g_raw205_omega = (int16_t)((uint16_t)Rx_Buffer->Data[2] |
                                       ((uint16_t)Rx_Buffer->Data[3] << 8));
            robot.Booster.Motor_Driver.CAN_RxCpltCallback(Rx_Buffer->Data);
        }
        break;
        case (0x206):
        {
            robot.Booster.Motor_Friction_Left.CAN_RxCpltCallback(Rx_Buffer->Data);
        }
        break;
        case (0x207):
        {
            robot.Booster.Motor_Friction_Right.CAN_RxCpltCallback(Rx_Buffer->Data);
        }
        break;
        case (0x209):
        {
            // 云台 Yaw 反馈两条总线都收（互换后 yaw 在 CAN2）。
            robot.Gimbal.Motor_Yaw.CAN_RxCpltCallback(Rx_Buffer->Data);
        }
        break;
        case (0x20A):
        {
            g_raw20A_angle = (int16_t)((uint16_t)Rx_Buffer->Data[0] |
                                       ((uint16_t)Rx_Buffer->Data[1] << 8));
            g_raw20A_omega = (int16_t)((uint16_t)Rx_Buffer->Data[2] |
                                       ((uint16_t)Rx_Buffer->Data[3] << 8));
            robot.Gimbal.Motor_Pitch.CAN_RxCpltCallback(Rx_Buffer->Data);
        }
        break;
        default:
            break;
    }
}

/**
 * @brief CAN2 接收回调 —— 底盘 + 云台（2026-12-23 CAN1/CAN2 互换后）
 * @note CAN2 承载底盘 4 轮（0x201~0x204，控制帧 0x200）与云台 Yaw（0x209，
 *       控制帧 0x2FE）；0x20A Pitch 两条总线都收，与 CAN1 回调保持一致。
 */
void CAN_Chassis_Yaw_Call_Back(Struct_CAN_Rx_Buffer *Rx_Buffer)
{
    switch (Rx_Buffer->Header.StdId)
    {
        case (0x201):
        {
            robot.Chassis.Motor_Wheel[2].CAN_RxCpltCallback(Rx_Buffer->Data);  // 左前 -> wheel[2]
        }
        break;
        case (0x202):
        {
            robot.Chassis.Motor_Wheel[3].CAN_RxCpltCallback(Rx_Buffer->Data);  // 右前 -> wheel[3]
        }
        break;
        case (0x203):
        {
            robot.Chassis.Motor_Wheel[0].CAN_RxCpltCallback(Rx_Buffer->Data);  // 右后 -> wheel[0]
        }
        break;
        case (0x204):
        {
            robot.Chassis.Motor_Wheel[1].CAN_RxCpltCallback(Rx_Buffer->Data);  // 左后 -> wheel[1]
        }
        break;
        case (0x209):
        {
            // yaw 的反馈两条总线都收：电调接在哪条总线上都能用。
            robot.Gimbal.Motor_Yaw.CAN_RxCpltCallback(Rx_Buffer->Data);
        }
        break;
        case (0x20A):
        {
            g_raw20A_angle = (int16_t)((uint16_t)Rx_Buffer->Data[0] |
                                       ((uint16_t)Rx_Buffer->Data[1] << 8));
            g_raw20A_omega = (int16_t)((uint16_t)Rx_Buffer->Data[2] |
                                       ((uint16_t)Rx_Buffer->Data[3] << 8));
            robot.Gimbal.Motor_Pitch.CAN_RxCpltCallback(Rx_Buffer->Data);
        }
        break;
        default:
            break;
    }
}

#if LAUNCHER_BENCH
/**
 * @brief 台架版 CAN1/CAN2 接收回调 —— 发射机构三台电机（0x205 / 0x206 / 0x207）
 *        + 云台两轴（0x209 Yaw / 0x20A Pitch）
 * @note CAN1 = 发射机构 + Pitch，CAN2 = Yaw（与整机一致）；Yaw/Pitch 反馈两条
 *       总线都收，电调接错总线也能解析。
 */
void CAN_Launcher_Bench_Call_Back(Struct_CAN_Rx_Buffer *Rx_Buffer)
{
    switch (Rx_Buffer->Header.StdId)
    {
        case (0x205):
        {
            robot.Booster.Motor_Driver.CAN_RxCpltCallback(Rx_Buffer->Data);
        }
        break;
        case (0x206):
        {
            robot.Booster.Motor_Friction_Left.CAN_RxCpltCallback(Rx_Buffer->Data);
        }
        break;
        case (0x207):
        {
            robot.Booster.Motor_Friction_Right.CAN_RxCpltCallback(Rx_Buffer->Data);
        }
        break;
        case (0x209):
        {
            robot.Gimbal.Motor_Yaw.CAN_RxCpltCallback(Rx_Buffer->Data);
        }
        break;
        case (0x20A):
        {
            robot.Gimbal.Motor_Pitch.CAN_RxCpltCallback(Rx_Buffer->Data);
        }
        break;
        default:
            break;
    }
}
#endif

/**
 * @brief DR16 遥控器接收回调（USART1，DMA 空闲中断）
 * @note DR16 实例由 Class_Robot 持有 (robot.DR16), 其 Init(&huart1) 在 robot.Init()
 * 内部完成，把 UART_Manage_Object 指向 &UART1_Manage_Object。
 * 此处直接把 DMA 收下来的 buffer 喂给 robot.DR16,
 */
void UART_DR16_Call_Back(uint8_t *Buffer, uint16_t Length)
{
    robot.DR16.UART_RxCpltCallback(Buffer, Length);
}

/* Manifold 视觉链路 2026-12-24 起改走 CAN1（0x310/0x311 分片），不再有 UART 接收回调 */

/* USER CODE END 0 */

/**
 * @brief The application entry point.
 * @retval int
 */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
      HAL_Init();

  /* USER CODE BEGIN Init */
  // bootloader 跳转前可能关了全局中断（PRIMASK=1），进入应用后重新开启；
  // 否则 SysTick / TIM2 / CAN / UART 中断都不会响应。
  __enable_irq();
  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
#if LAUNCHER_BENCH
  // 台架版：CAN1 = 发射机构 + 云台 Pitch，CAN2 = 云台 Yaw；USART1 走 DR16 链路。
  MX_CAN1_Init();
  MX_CAN2_Init();
  MX_USART1_UART_Init();
  MX_TIM2_Init();
#else
  MX_CAN1_Init();
  MX_CAN2_Init();
  // DR16 手柄 / 遥测：USART1（huart1，程序里的 1 / 硬件 UART2）；
  // Manifold 视觉链路 2026-12-24 起改走 CAN1（分片 0x310/0x311），USART6 不再初始化。
  MX_USART1_UART_Init();
  MX_TIM2_Init();
  MX_SPI1_Init();
#endif
  /* USER CODE BEGIN 2 */
#if LAUNCHER_BENCH
  robot.Init();
  CAN_Init(&hcan1, CAN_Launcher_Bench_Call_Back);
  CAN_Init(&hcan2, CAN_Launcher_Bench_Call_Back);
  UART_Init(&huart1, UART_DR16_Call_Back, 64);
#else
  robot.Init();
  // 2026-12-23 CAN1/CAN2 互换：
  //   CAN1 = 发射机构（0x205~0x207）+ 云台 Pitch（0x20A）
  //          + Manifold 视觉分片（0x310/0x311，2026-12-24 新增）
  //   CAN2 = 底盘 4 轮（0x201~0x204）+ 云台 Yaw（0x209）
  CAN_Init(&hcan1, CAN_Booster_Pitch_Call_Back);
  CAN_Init(&hcan2, CAN_Chassis_Yaw_Call_Back);
  // DR16 手柄/遥测走 USART1（PB7 RX / PA9 TX，64 字节缓冲）。
  // Manifold 视觉链路走 CAN1，不再有 UART 初始化/回调。
  UART_Init(&huart1, UART_DR16_Call_Back, 64);
#endif

#if GIMBAL_TRACE_ENABLE
  Gimbal_Trace_Init();
  Bench_ID_Init();
#endif
  // TIM2 is configured for 1 kHz. The callback owns all robot/gimbal periodic tasks.
  TIM_Init(&htim2, Robot_TIM2_PeriodElapsedCallback);
  init_finished = true;
  if (HAL_TIM_Base_Start_IT(&htim2) != HAL_OK) Error_Handler();

    /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
    while (1)
    {
      // Chassis, gimbal, launcher and CAN are all dispatched by the TIM2 scheduler.
      robot.Loop();  // BMI088 SPI sampling runs here, outside the 1 ms ISR.
      // 视觉链路（接收 / 回填 / 发送 / 1 秒存活）都在 Class_Robot::Loop() 里。
      if (robot.Is_Application_Reset_Ready())
      {
        robot.DR16.Send_Control_Notice("#RESET");
        Jump_To_Firmware_Image(kApplicationBaseAddress, kApplicationEndAddress, false);
      }
      if (robot.Is_Bootloader_Jump_Ready())
      {
        robot.DR16.Send_Control_Notice("#BOOTLOADER");
        Jump_To_Firmware_Image(kBootloaderBaseAddress, kApplicationBaseAddress, true);
      }

#if LAUNCHER_BENCH
      // 台架遥测：与正常版同一条 USART1 DR16 遥测通道
      {
        constexpr uint32_t kBenchTelemetryPeriodMs = 25U;
        static uint32_t last_bench_telemetry_tick = 0U;
        if (HAL_GetTick() - last_bench_telemetry_tick >= kBenchTelemetryPeriodMs)
        {
          last_bench_telemetry_tick = HAL_GetTick();
          Class_Booster &b = robot.Booster;
          float telemetry[] = {
              b.Motor_Friction_Left.Get_Now_Omega(),
              b.Motor_Friction_Right.Get_Now_Omega(),
              b.Get_Friction_Target_Omega_Left(),
              b.Get_Friction_Target_Omega_Right(),
              b.Motor_Friction_Left.Get_Applied_Current() * 1000.0f,
              b.Motor_Friction_Right.Get_Applied_Current() * 1000.0f,
              b.Motor_Friction_Left.Get_Now_Current() * 1000.0f,
              b.Motor_Friction_Right.Get_Now_Current() * 1000.0f,
              b.Get_Friction_Omega(),
              b.Motor_Driver.Get_Now_Omega(),
              b.Get_Feeder_Plan_Omega(),
              b.Motor_Driver.Get_Now_Angle(),
              (float)b.Get_Feeder_Total_Shots(),
              (float)b.Get_Booster_Control_Type(),
              (float)b.Get_Jamming_FSM_Status(),
              (float)b.Get_Jamming_Count(),
              0.0f,  // 16 stat
              1.0f,  // 17 bench 身份位
              b.Motor_Driver.Get_Target_Current() * 1000.0f,  // 18 feedCmd 拨盘指令电流 mA
              b.Motor_Driver.Get_Now_Current() * 1000.0f,     // 19 feedCur 拨盘反馈电流 mA
          };
          uint16_t stat = 0U;
          if (b.Motor_Driver.Get_Status() == Motor_DJI_Status_ENABLE) stat |= 1U;
          if (b.Motor_Friction_Left.Get_Status() == Motor_DJI_Status_ENABLE) stat |= 2U;
          if (b.Motor_Friction_Right.Get_Status() == Motor_DJI_Status_ENABLE) stat |= 4U;
          if (robot.DR16.Get_Status() == DR16_Status_ENABLE) stat |= 8U;
          if (b.Motor_Friction_Left.ESC_Fault) stat |= 16U;
          if (b.Motor_Friction_Right.ESC_Fault) stat |= 32U;
          telemetry[16] = (float)stat;
          static_assert(sizeof(telemetry) / sizeof(telemetry[0]) == 20U,
                        "台架遥测 20 个通道");
          static_assert(20U <= DR16_TELEMETRY_MAX_CHANNEL,
                        "遥测道数不得超过 DR16_TELEMETRY_MAX_CHANNEL");
          robot.DR16.Send_Telemetry(telemetry, 20);
        }
      }
#else
      // 回传画图数据给上位机（USART1 的发送方向 PA9 -> dr16_bridge.py 的画图窗口）
      {
        extern volatile uint8_t DR16_Launcher_RT;
        extern volatile uint8_t Gimbal_Vision_Driving;
        extern volatile uint8_t Gimbal_Debug_Input_Ok;
        extern volatile uint8_t Gimbal_Debug_Motors_Ok;

        extern volatile uint8_t Gimbal_Debug_Control_Type;
        // yaw 回车头状态
        extern volatile uint8_t Gimbal_Yaw_Home_State;
        // 云台归位状态
        extern volatile uint8_t Gimbal_Pitch_Home_State;

        // 诊断缓冲 / 台架辨识导出走同一条 USART1：任一导出或台架采集进行时
        // 暂停整车遥测，且两个 service 互斥，避免同一条串口被两路分片交叉。
#if GIMBAL_TRACE_ENABLE
        const bool bench_busy = Bench_ID_Busy();
        const bool bench_dumping = Bench_ID_Service();
        const bool trace_dumping =
            (!bench_busy && !bench_dumping) ? Gimbal_Trace_Service() : false;
#else
        const bool bench_busy = false;
        const bool bench_dumping = false;
        const bool trace_dumping = false;
#endif

      // 发送周期 150 ms。
        constexpr uint32_t kTelemetryPeriodMs = 150U;
        static uint32_t last_telemetry_tick = 0;
        if (!trace_dumping && !bench_busy && !bench_dumping &&
            (HAL_GetTick() - last_telemetry_tick >= kTelemetryPeriodMs))
        {
          last_telemetry_tick = HAL_GetTick();
          // 回传 9 个电机的当前转速 (mrad/s) + 底盘 IMU 的 Yaw 角 (deg)。
          // 1~4 底盘两路 CAN 四个轮子, 5~6 云台, 7 拨盘, 8~9 左右摩擦轮, 10 底盘 IMU Yaw。
          // 测速网站按第 8、9 路读 frL/frR；新增通道只能往后追加，不能挪前 9 路。
          const float telemetry[] = {
              robot.Chassis.Motor_Wheel[2].Get_Now_Omega() * 1000.0f,  // 1 wLF 左前
              robot.Chassis.Motor_Wheel[3].Get_Now_Omega() * 1000.0f,  // 2 wRF 右前
              robot.Chassis.Motor_Wheel[0].Get_Now_Omega() * 1000.0f,  // 3 wRB 右后
              robot.Chassis.Motor_Wheel[1].Get_Now_Omega() * 1000.0f,  // 4 wLB 左后
              robot.Gimbal.Motor_Yaw.Get_Now_Omega() * 1000.0f,        // 5 yaw
              robot.Gimbal.Motor_Pitch.Get_Now_Omega() * 1000.0f,      // 6 pitch
              robot.Booster.Motor_Driver.Get_Now_Omega() * 1000.0f,    // 7 dial
              robot.Booster.Motor_Friction_Left.Get_Now_Omega() * 1000.0f,   // 8 frL
              robot.Booster.Motor_Friction_Right.Get_Now_Omega() * 1000.0f,  // 9 frR
              robot.BMI088_Chassis.Get_Angle_Yaw() * 57.29577951308232f,     // 10 imuYawDeg 底盘 IMU 融合 Yaw, 度
          };
          static_assert(sizeof(telemetry) / sizeof(telemetry[0]) == 10U,
                        "telemetry 元素数必须 = Send_Telemetry 的道数 = 10");
          static_assert(10U <= DR16_TELEMETRY_MAX_CHANNEL,
                        "遥测道数不得超过 DR16_TELEMETRY_MAX_CHANNEL");
          robot.DR16.Send_Telemetry(telemetry, 10);
        }
      }
#endif
      HAL_Delay(1);
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
 * @brief System Clock Configuration
 * @retval None
 */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /**
   */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /**
   * in the RCC_OscInitTypeDef structure.
   */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /**
   */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
 * @brief This function is executed in case of error occurrence.
 * @retval None
 */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
  /* #warning "Using the full assertion could interferes with the performance." */
  /* assert_param(expr); */
#endif /* USE_FULL_ASSERT */
