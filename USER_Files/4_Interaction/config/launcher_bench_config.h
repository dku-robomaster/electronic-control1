/**
 * @file    launcher_bench_config.h
 * @brief   发射机构台架固件开关与台架专用常量
 *
 * LAUNCHER_BENCH = 1（CMake 预设 Bench）：
 *   - 初始化发射机构（CAN1：拨盘 0x205，摩擦轮 0x206 / 0x207；2026-12-23 与 CAN2 互换后）
 *   - 云台两轴都初始化并闭环控制：上电 yaw 回车头（CAN2 0x209 / 0x2FE）、
 *     pitch 回水平（CAN1 0x20A / 0x2FE），到位后两轴位置锁定
 *   - 不初始化底盘、IMU、视觉
 *   - 不算热量、不限频、不拦发
 *   - 键鼠上位机经 USART1（COM5，DR16 链路）下发 23 字节扩展帧；
 *     遥测同样走 USART1 的 DR16 通道
 */
#ifndef LAUNCHER_BENCH_CONFIG_H
#define LAUNCHER_BENCH_CONFIG_H

#ifndef LAUNCHER_BENCH
#define LAUNCHER_BENCH 0
#endif

/* 台架调速范围（rad/s）：上位机用 mouse_z = 目标 × 10 下发，固件限幅。
 * 上限 1000：台架日志显示摩擦轮空载/带载极限约 1020 rad/s，
 * 1050 以上目标不可达只会让电流长期饱和（反而看不出挤压掉速）。 */
#define LAUNCHER_BENCH_GEAR_MIN_RAD_S 300.0f
#define LAUNCHER_BENCH_GEAR_MAX_RAD_S 1000.0f

/* 台架连发射速（发/秒），与热量关闭时的全速射速一致 */
#define LAUNCHER_BENCH_SHOOT_FREQUENCY 15.0f

#endif /* LAUNCHER_BENCH_CONFIG_H */
