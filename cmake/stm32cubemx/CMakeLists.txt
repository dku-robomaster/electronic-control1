cmake_minimum_required(VERSION 3.22)
# Enable CMake support for ASM and C languages
enable_language(C ASM)
# STM32CubeMX generated symbols (macros)
set(MX_Defines_Syms 
	USE_HAL_DRIVER 
	STM32F407xx
    $<$<CONFIG:Debug>:DEBUG>
)

# STM32CubeMX generated include paths
set(MX_Include_Dirs
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Core/Inc
    ${CMAKE_CURRENT_SOURCE_DIR}/../../USER_Files
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Drivers/STM32F4xx_HAL_Driver/Inc
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Drivers/STM32F4xx_HAL_Driver/Inc/Legacy
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Drivers/CMSIS/Device/ST/STM32F4xx/Include
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Drivers/CMSIS/Include
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Middlewares/ST/ARM/DSP/Inc
)

# STM32CubeMX generated application sources
# 用 GLOB 收集 Core/Src 下所有 .c .cpp .cxx（不包括 .s）
file(GLOB APP_SRCS_CONFIGURE_DEPENDS
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Core/Src/*.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Core/Src/*.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Core/Src/*.cxx
    ${CMAKE_CURRENT_SOURCE_DIR}/../../USER_Files/1_Middleware/1_Driver/CAN/*.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../USER_Files/1_Middleware/1_Driver/Math/*.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../USER_Files/1_Middleware/1_Driver/Tim/*.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../USER_Files/1_Middleware/1_Driver/UART/*.cpp
    #${CMAKE_CURRENT_SOURCE_DIR}/../../USER_Files/1_Middleware/1_Driver/WDG/*.cpp
    #${CMAKE_CURRENT_SOURCE_DIR}/../../USER_Files/1_Middleware/1_Driver/SPI/*.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../USER_Files/1_Middleware/2_Algorithm/PID/*.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../USER_Files/1_Middleware/2_Algorithm/Slope/*.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../USER_Files/1_Middleware/2_Algorithm/Filter/*.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../USER_Files/1_Middleware/2_Algorithm/FSM/*.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../USER_Files/1_Middleware/2_Algorithm/Queue/*.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../USER_Files/1_Middleware/2_Algorithm/Timer/*.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../USER_Files/2_Device/DR16/*.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../USER_Files/2_Device/Manifold/*.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../USER_Files/2_Device/Motor/*.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../USER_Files/2_Device/Referee/*.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../USER_Files/2_Device/AHRS/AHRS_BMI088/*.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../USER_Files/2_Device/AHRS/DM_IMU_L1/*.cpp
    # Serialplot 已并入 USART1（跟手柄回传共用），模块删掉，这里不再编译
    ${CMAKE_CURRENT_SOURCE_DIR}/../../USER_Files/3_Chariot/1_Module/Booster/*.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../USER_Files/3_Chariot/1_Module/Booster/Booster_Motor/*.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../USER_Files/3_Chariot/1_Module/Gimbal/*.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../USER_Files/3_Chariot/1_Module/Gimbal/Gimbal_Motor/*.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../USER_Files/3_Chariot/2_Posture/Posture/*.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../USER_Files/3_Chariot/1_Module/Chassis/*.cpp
    # 交互层按功能分目录: robot/chassis/gimbal/booster/supercap/vision/referee
    ${CMAKE_CURRENT_SOURCE_DIR}/../../USER_Files/4_Interaction/*/*.cpp
   )

set(MX_Application_Src
    ${APP_SRCS_CONFIGURE_DEPENDS}
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Core/Src/stm32f4xx_it.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Core/Src/stm32f4xx_hal_msp.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Core/Src/sysmem.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Core/Src/syscalls.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../startup_stm32f407xx.s
)

# STM32 HAL/LL Drivers
set(STM32_Drivers_Src
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_can.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_rcc.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_rcc_ex.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_flash.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_flash_ex.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_flash_ramfunc.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_gpio.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_dma_ex.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_dma.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_pwr.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_pwr_ex.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_cortex.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_exti.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_spi.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_tim.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_tim_ex.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_uart.c
)

# Drivers Midllewares



# Link directories setup
set(MX_LINK_DIRS

)
# Project static libraries
set(MX_LINK_LIBS 
    STM32_Drivers
    ${TOOLCHAIN_LINK_LIBRARIES}
    
)
# Interface library for includes and symbols
add_library(stm32cubemx INTERFACE)
target_include_directories(stm32cubemx INTERFACE ${MX_Include_Dirs})
target_compile_definitions(stm32cubemx INTERFACE ${MX_Defines_Syms})

# Create STM32_Drivers static library
add_library(STM32_Drivers OBJECT)
target_sources(STM32_Drivers PRIVATE ${STM32_Drivers_Src})
target_link_libraries(STM32_Drivers PUBLIC stm32cubemx)


# Add STM32CubeMX generated application sources to the project
target_sources(${CMAKE_PROJECT_NAME} PRIVATE ${MX_Application_Src})

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE ${MX_LINK_DIRS})

# Add libraries to the project
target_link_libraries(${CMAKE_PROJECT_NAME} ${MX_LINK_LIBS})

# Add the map file to the list of files to be removed with 'clean' target
set_target_properties(${CMAKE_PROJECT_NAME} PROPERTIES ADDITIONAL_CLEAN_FILES ${CMAKE_PROJECT_NAME}.map)

# Validate that STM32CubeMX code is compatible to C standard
if((CMAKE_C_STANDARD EQUAL 90) OR (CMAKE_C_STANDARD EQUAL 99))
    message(ERROR "Generated code requires C11 or higher")
endif()

# ---------------------------------------------------------------------------
# 发射机构【热量限制】开关
#
# 默认值在 USER_Files/4_Interaction/booster/booster_heat_config.h 里（宏 BOOSTER_HEAT_ENABLE）。
# 这里只提供【命令行覆盖】通道，不改默认值：
#   cmake -S infantry1 -B build/xxx -DBOOSTER_HEAT_ENABLE=ON    → 热量限制生效
#   cmake -S infantry1 -B build/xxx -DBOOSTER_HEAT_ENABLE=OFF   → 热量限制关掉
#   不给这个变量                                       → 用头文件里的默认值
#
# 为什么不能直接用 CMAKE_CXX_FLAGS 传 -D：
#   本工程的编译选项是 set(CMAKE_CXX_FLAGS ...) 写死的，
#   命令行传进来的 CMAKE_CXX_FLAGS 会被覆盖掉，宏根本进不了编译命令。
# ---------------------------------------------------------------------------
if(BOOSTER_HEAT_ENABLE STREQUAL "ON")
    target_compile_definitions(stm32cubemx INTERFACE BOOSTER_HEAT_ENABLE=1)
    message(STATUS ">>> 发射机构热量限制：已开启 <<<")
elseif(BOOSTER_HEAT_ENABLE STREQUAL "OFF")
    target_compile_definitions(stm32cubemx INTERFACE BOOSTER_HEAT_ENABLE=0)
    message(STATUS ">>> 发射机构热量限制：已关闭（调试用）<<<")
endif()

# ---------------------------------------------------------------------------
# 发射机构台架固件开关
#
#   cmake --preset Bench   → 发射机构（CAN1 三台电机）+ 云台两轴（CAN2 yaw 回车头 / CAN1 pitch 回水平，到位后锁角）
#                            + USART1（COM5）DR16 链路
#   无底盘、无 IMU、无视觉；热量机制强制关闭。
# ---------------------------------------------------------------------------
if(LAUNCHER_BENCH STREQUAL "ON")
    if(BOOSTER_HEAT_ENABLE STREQUAL "ON")
        message(FATAL_ERROR "台架版不做热量：BOOSTER_HEAT_ENABLE 不能同时为 ON")
    endif()
    target_compile_definitions(stm32cubemx INTERFACE LAUNCHER_BENCH=1)
    message(STATUS ">>> 发射机构台架固件：发射机构 + 云台两轴归位锁角，无底盘/IMU/视觉，无热量 <<<")
endif()

# ---------------------------------------------------------------------------
# 云台【诊断 trace】开关
#
# 诊断 trace = 1 kHz 环形缓冲（13 路 × 1024 拍 = 52 KB 普通 RAM），
# 振荡检测到就冻结波形，分片从 USART1 导出成 #TRACE 文本。
#
# 默认值在 USER_Files/3_Chariot/1_Module/Gimbal/Gimbal_Motor/crt_gimbal_trace.h
# 里（宏 GIMBAL_TRACE_ENABLE）。这里只提供【命令行覆盖】通道：
#   cmake -S ... -B build/Debug -DGIMBAL_TRACE_ENABLE=ON   → 诊断 trace 生效
#   cmake -S ... -B build/Match -DGIMBAL_TRACE_ENABLE=OFF  → 诊断 trace 不编译进来
#   不给这个变量                                        → 用头文件里的默认值
#
# 比赛版关掉它：52 KB 缓冲不占 RAM，导出时也不会把主循环堵住 12 秒。
# 振荡检测本身不受影响 —— 它只算频率和摆幅，报到遥测 65~68 路。
#
# 为什么不能直接用 CMAKE_CXX_FLAGS 传 -D：同上面的热量开关。
# ---------------------------------------------------------------------------
if(GIMBAL_TRACE_ENABLE STREQUAL "ON")
    target_compile_definitions(stm32cubemx INTERFACE GIMBAL_TRACE_ENABLE=1)
    message(STATUS ">>> 云台诊断 trace：已开启 <<<")
elseif(GIMBAL_TRACE_ENABLE STREQUAL "OFF")
    target_compile_definitions(stm32cubemx INTERFACE GIMBAL_TRACE_ENABLE=0)
    message(STATUS ">>> 云台诊断 trace：已关闭（比赛版）<<<")
endif()

# ---------------------------------------------------------------------------
# 云台手转标定模式（独立构建 preset：Calib）
#
#   cmake --preset Calib → 生成 build/Calib/multi_pid_motor.elf
#
# 标定固件只做两件事：
#   1) 云台两轴零力矩（每 1 ms 把全车 CAN 指令缓冲清零，不跑任何闭环/前馈/回正），
#      可以手转 yaw/pitch；
#   2) 遥测实时上报两轴单圈绝对编码器读数（104 yawEncRaw / 105 pitchEncRaw rad，
#      106 yawEncDeg / 107 pitchEncDeg deg），用于记录 params.yaml 的
#      yaw_heading_raw / pitch_abs_home_raw。
# 标定固件不驱动底盘和发射机构；注意 pitch 断电/零力矩后会因重力下坠，
# 上电和手转前先托住枪头。
# ---------------------------------------------------------------------------
if(GIMBAL_CALIB_MODE STREQUAL "ON")
    if(LAUNCHER_BENCH STREQUAL "ON")
        message(FATAL_ERROR "GIMBAL_CALIB_MODE 不能与 LAUNCHER_BENCH 同时为 ON")
    endif()
    target_compile_definitions(stm32cubemx INTERFACE GIMBAL_CALIB_MODE=1)
    message(STATUS ">>> 云台手转标定模式：已开启（两轴零力矩 + 原始编码器遥测）<<<")
elseif(GIMBAL_CALIB_MODE STREQUAL "OFF")
    target_compile_definitions(stm32cubemx INTERFACE GIMBAL_CALIB_MODE=0)
endif()

# 【参数生成】USER_Files/params.yaml  ->  USER_Files/params_generated.h
#
# 改参数只改 yaml，重新编译时自动重新生成头文件。
# 生成物写在源目录里（不是 build 目录），这样 IDE 能跳转、也能直接归档。
# 只有 yaml 比头文件新，或者 gen_params.py 改过，才会重跑。
# ---------------------------------------------------------------------------
set(PARAMS_DIR    ${CMAKE_CURRENT_SOURCE_DIR}/../../USER_Files)
set(PARAMS_YAML   ${PARAMS_DIR}/params.yaml)
set(PARAMS_SCRIPT ${PARAMS_DIR}/gen_params.py)
set(PARAMS_HEADER ${PARAMS_DIR}/params_generated.h)

find_program(PARAMS_PYTHON NAMES python python3 py HINTS ENV PATH)
if(NOT PARAMS_PYTHON)
    message(FATAL_ERROR
        "找不到 python：params.yaml 没法生成 params_generated.h。"
        "把 python 加进 PATH，或者手动执行 "
        "${PARAMS_SCRIPT} ${PARAMS_YAML} ${PARAMS_HEADER}")
endif()

add_custom_command(
    OUTPUT  ${PARAMS_HEADER}
    COMMAND ${PARAMS_PYTHON} ${PARAMS_SCRIPT} ${PARAMS_YAML} ${PARAMS_HEADER}
    DEPENDS ${PARAMS_YAML} ${PARAMS_SCRIPT}
    COMMENT "从 params.yaml 生成 params_generated.h"
    VERBATIM
)

add_custom_target(params_generate DEPENDS ${PARAMS_HEADER})
add_dependencies(${CMAKE_PROJECT_NAME} params_generate)
