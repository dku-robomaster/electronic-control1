cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME multi_pid_motor)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
)

# Add project symbols (macros)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)

# ---------------------------------------------------------------------------
# 【2026-11-22 新增】链接后自动生成 .hex / .bin
#
# 为什么加这个：STM32CubeProgrammer / J-Flash / 各种串口下载工具要的是
# .hex 或 .bin，而链接器只产出 .elf。队友那版工程缺这一步，
# 表现就是"烧录工具里找不到可烧的文件"或者"烧的是上一版"。
#
# 路径为什么用相对名（$<TARGET_FILE_NAME:...>）而不是 $<TARGET_FILE:...>：
#   本工程在中文路径下（D:\DKU\Robomaster\RM电控调试\...），
#   ninja 会把命令交给 cmd.exe（OEM 代码页 936），绝对路径里的中文
#   会被重编码损坏 —— 链接阶段就栽在过同一个坑（-L 路径找不到
#   -larm_cortexM4lf_math）。custom command 的工作目录默认就是
#   产物所在目录，用纯 ASCII 的文件名可以完全绕开中文路径。
#   VERBATIM 让 CMake 自己处理引号转义，不依赖 shell。
# ---------------------------------------------------------------------------
find_program(ARM_OBJCOPY
    NAMES arm-none-eabi-objcopy
    HINTS ENV PATH
    PATHS "D:/DKU/Robomaster/Arm/GNU Toolchain mingw-w64-i686-arm-none-eabi/bin"
)
if(ARM_OBJCOPY)
    add_custom_command(TARGET ${CMAKE_PROJECT_NAME} POST_BUILD
        COMMAND ${ARM_OBJCOPY} -O ihex
                $<TARGET_FILE_NAME:${CMAKE_PROJECT_NAME}> ${CMAKE_PROJECT_NAME}.hex
        COMMAND ${ARM_OBJCOPY} -O binary
                $<TARGET_FILE_NAME:${CMAKE_PROJECT_NAME}> ${CMAKE_PROJECT_NAME}.bin
        WORKING_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}
        COMMENT "Generating .hex / .bin for flash programming"
        VERBATIM
    )
else()
    message(WARNING "arm-none-eabi-objcopy not found: .hex/.bin will NOT be generated. "
                    "Add the toolchain bin dir to PATH before configuring.")
endif()
