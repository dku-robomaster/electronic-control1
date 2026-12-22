/**
 * @file    booster_heat_config.h
 * @brief   发射机构【热量限制】开关
 *
 * 【热量限制是什么】
 *   规则：每打一发 +10 热量，热量上限 80，冷却 12/s。
 *   固件靠这套热量做三件事（全在 ita_booster_control.cpp 里）：
 *     ① 累计本地热量       UpdateLocalHeat()
 *     ② 按热量线性限频     UpdateHeatFSM()
 *     ③ 热量到顶拦住这一发 HeatAllowsFire()
 *
 * 【怎么关掉 / 打开】
 *   改下面这一行 BOOSTER_HEAT_ENABLE，然后重新编译：
 *     1 = 按规则算热量（比赛用这个）
 *     0 = 完全不算热量（调试用）
 *
 * 【当前状态】
 *   现在是 0 —— 调试阶段暂时关掉热量限制。
 *   ★ 比赛上场前必须把它改回 1 并重新编译 ★
 *
 * 【关掉之后是什么样】
 *   · 本地热量恒 0，遥测 heat 通道读数恒 0
 *   · 不限频：射速一直是 Safe 区的 12 发/s（射速上限本身没变）
 *   · 不拦发：热量再高也不会停火
 *   · 遥测 fGear 通道输出 253，一眼看出当前没在限热量
 *     （0/1/2 = Safe/Warn/Danger，台架固件用 254）
 *
 * 【管不到的地方】
 *   裁判系统自己的热量我们管不了（现在裁判系统没接），
 *   这个开关只管固件自己这套热量估算。
 *
 * @copyright USTC-RoboWalker (c) 2023-2024
 */
#ifndef BOOSTER_HEAT_CONFIG_H
#define BOOSTER_HEAT_CONFIG_H

/* 1 = 按规则算热量；0 = 不算热量（调试用） */
#ifndef BOOSTER_HEAT_ENABLE
#define BOOSTER_HEAT_ENABLE 0
#endif

/* 热量限制关闭时，遥测 fGear 通道输出的身份位 */
#define BOOSTER_HEAT_DISABLED_MARKER 253U

#endif /* BOOSTER_HEAT_CONFIG_H */
