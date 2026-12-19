#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
手柄桥接 + 画图上位机

链路:
    手柄(XInput, USB) -> 本脚本 -> USB-UART -> STM32 USART1
    STM32 USART1 -> USB-UART -> 本脚本 -> 画图 / 转发

    ⚠ 板子上没有真的 DR16 接收机：手柄套了 DBUS 的壳。
      协议照抄大疆 DR16 接收机的帧，波特率按本工程的配置用 115200 8N1
      （真 DBUS 是 100 kbps 8E1，这里不是）。

协议（PC -> C 板）: **23 字节**
    0xAA 0x55 + 18 字节 DR16 payload + RB + RT + CRC8
    ⚠ 必须 23 字节。C 板 dvc_dr16.cpp 的解析条件是 fifo_len >= 23、
       CRC 覆盖 i+2..i+21、校验位在 i+22、RB=i+20、RT=i+21、然后 i+=23。
       发 21 字节（原版）会被当成残帧永久丢弃 —— 手柄完全没反应。

    偏移(bit) 长度  字段
      0         11    Channel_0   (右摇杆 X)
      11        11    Channel_1   (右摇杆 Y)
      22        11    Channel_2   (左摇杆 X)
      33        11    Channel_3   (左摇杆 Y)
      44         2    Switch_2    (低位在前：bit44-45 = Switch_2, bit46-47 = Switch_1)
      46         2    Switch_1
      48        16    Home        ← BACK 键 3 帧脉冲，触发 C 板 HAL_NVIC_SystemReset()
      64        16    Gyroscope   (不用，恒 0)
      80        16    Mouse_Z     (不用，恒 0)
      96         8    CW          (LT 行程 >=0.55)
     104         8    CCW         (LB 按住)
     112        16    键盘位图
     128        11    Channel_Yaw (另一套 11 位方案，必须给中位 1024)
    末两字节 RB(0/1) 和 RT(0~255)

    键盘位图（dvc_dr16.h 的 DR16_KEY_*）:
      bit0 W   bit1 S   bit2 A   bit3 D   bit4 SHIFT=Y
      bit11 Z=A键   bit12 X   bit13 C   bit15 B
    ⚠ bit5(CTRL) 必须恒 0：固件用它做底盘使能，写进去底盘会完全没反应。

    Home 为什么只发 3 帧：固件收到 home=1 直接 HAL_NVIC_SystemReset()。
    发 1 帧怕丢，按住不放又会在 MCU 重启后再次喂 1 而陷入无限重启。
    3 帧 = 42 ms，既盖得住丢帧，又短于重启后的启动时间。

协议（C 板 -> PC，回传）: 两种格式都认
    ① 一行 ASCII，空格隔开的定点小数，CRLF 结尾（本工程原版）:
           1.234 -0.500 3.300
    ② CSV：`H,<字段名列表>` 表头 + `T,<值列表>` 数据（固件另一套）
   有几列就画几路 —— 所以 C 板那边加减通道，这个脚本不用改。

用法:
    python dr16_bridge.py --port COM12                 # 默认：推流 + 开窗口画图
    python dr16_bridge.py --port COM12 --no-plot       # 只推流 + 打印回传数据
    python dr16_bridge.py --port COM12 --log           # 同时把回传数据存成 CSV
    python dr16_bridge.py --port COM12 --log --log-dir D:/logs
    python dr16_bridge.py --port COM12 --forward COM7  # 把回传行转发给别的串口
    python dr16_bridge.py --port COM12 --monitor-only  # 只读手柄，不发任何帧
    python dr16_bridge.py --calibrate                  # 交互式校准按键映射

--log 的行为:
    默认目录是脚本同级的 logs/，文件名 telemetry_YYYYmmdd_HHMMSS.csv。
    表头 = host_time + 68 路通道名（见 DEFAULT_NAMES），每行一个 150 ms 采样。
    utf-8-sig 带 BOM，Excel 双击不乱码；每写一行都 flush，
    按 Ctrl+C 最多丢最后一行。不加 --log 就不写 CSV。
    #TRACE 波形落盘（trace_时间戳.txt）：只有【调试版】固件会发这个，
    比赛版固件不编译诊断 trace，所以那边永远没有 #TRACE 行。

手柄按键 -> C 板功能:
    左摇杆        底盘前后 / 左右平动
    右摇杆        云台 Yaw / Pitch
    A            yaw 速控 / 位控切换（按下沿）
    X            云台反向补偿 toggle（按下沿）
    Y            底盘跟随 toggle（按下沿）
    B            pitch 回水平 + yaw 回车头（按下沿）
    START        固件当前没占用这个位，先占着
    RB           摩擦轮开关 toggle（短按开、再短按关）
    LB           小陀螺逆时针
    LT           小陀螺顺时针（行程 >=0.55）
    RT           扳机（行程 >40% 算按下；按下沿单发，按住 >=300 ms 连发）
    BACK         整机软复位（3 帧脉冲，按住也只触发一次）
"""

import argparse
import csv
import json
import os
import statistics
import sys
import time

import pygame
import serial

# 只有 --list 用得到，缺了也不影响别的功能。
try:
    from serial.tools import list_ports
except ImportError:
    list_ports = None

# ---------------------------------------------------------------------------
# 摇杆映射: pygame [-1,+1] -> DR16 raw
# DR16 协议: 中位 1024, 量程 ±660, 11-bit (范围 [364, 1684])
# pygame axis 编号 (Xbox 手柄):
#   0=LX  1=LY  2=LT  3=RX  4=RY  5=RT
# 注意: 协议头里 ch0/ch1=右摇杆, ch2/ch3=左摇杆
# ---------------------------------------------------------------------------
ROCKER_CENTER = 1024
ROCKER_RANGE = 660

# Xbox(XInput) 按钮编号，pygame/SDL 在 Windows 上是这一套

# 默认映射（标准 XInput）。对不上就 python dr16_bridge.py --calibrate，
# 会把真实编号写进 controller_map.json，下次启动自动读取覆盖。
# 扳机允许是【模拟轴】或【数字按键】两种，映射里这样表达：
#   axes 里给轴号            -> 用行程（trigger_level）算 0~1
#   axes 里给 None + buttons 里给 lt_btn/rt_btn -> 按下就是 1.0
#
# LT/RT 是数字键的手柄：轴 4/5 恒为 +1.000 不动，单按 RT 只报 button 9。
DEFAULT_AXES = {"lx": 0, "ly": 1, "rx": 3, "ry": 4, "lt": None, "rt": None}
DEFAULT_BUTTONS = {"a": 0, "b": 1, "x": 2, "y": 3, "lb": 4, "rb": 5,
                   "back": 6, "start": 7,
                   "lt_btn": None, "rt_btn": None}

STICK_DEADZONE = 0.08
CALIBRATION_SAMPLES = 35
CALIBRATION_INTERVAL = 0.015
SEND_PERIOD = 0.014        # 14 ms = 71 Hz，与 DR16 接收机帧率对齐
CW_TRIGGER_LEVEL = 0.55    # LT 行程超过它才算"按下顺时针小陀螺"

# 画图窗口
#
# 68 个通道全画在一个窗口里必然看不清（每路只剩十几像素，波形被压成线），
# 所以改成：每路固定 PLOT_BAND_H 像素高，一屏放几路就放几路，放不下滚轮翻页。
# 另外默认只画 KEY_CHANNELS 里的关键通道，按 K 可以切成全通道。
PLOT_W, PLOT_H = 1100, 900        # 窗口的最大尺寸，实际按屏幕再夹一次
PLOT_FPS = 30
HISTORY_POINTS = 300          # 每路保留多少个点
PLOT_BAND_H = 68              # 每路小带的固定高度（波形 + 标签）
PLOT_TOP = 34                 # 标题栏高度
PLOT_BOTTOM = 24              # 底部状态栏高度

# 默认视图只画这些通道（按通道名，不按下标 —— 固件加减通道不会错位）。
# 覆盖：云台两轴的位置/速度/电流、发射机构的关键量、链路健康度。
KEY_CHANNELS = (
    "yaw", "pitch",            # 云台两轴转速 mrad/s
    "yawAng", "pitchAng",     # 云台两轴角度 rad
    "yawPosErr",               # yaw 位置误差 rad
    "pitchTarget",             # pitch 目标角 rad（看限位有没有起作用）
    "yawCmd", "yawCur",       # yaw 指令 / 反馈电流 mA
    "pitchCmd", "pitchCur",   # pitch 指令 / 反馈电流 mA
    "pitchGravFF",             # pitch 重力前馈 mA
    "dial", "frL", "frR",     # 拨盘 / 摩擦轮转速
    "heat", "feedShots",      # 热量 / 累计发数
    "yawOscHz", "pitchOscHz", # 振荡检测频率
    "yawFault", "pitchFault", # 云台故障位
    "tx1Drop", "tx2Drop",     # CAN 丢帧
    "mok",                     # 手柄/电机链路状态
)

# 遥测通道名，顺序由 Core/Src/main.cpp 的 telemetry 数组写死。
# 通道数对不上时本脚本会退化成 ch1..chN，日志就不好读了，所以这里必须同步。
#
# 单位（通道号与 DEFAULT_NAMES 一一对应）：
#   1~9   转速 mrad/s（底盘 4 轮 / 云台 2 轴 / 拨盘 / 摩擦轮 2 个）
#   10~16 状态量（RT、发射机构状态、home、视觉链路、视觉驱动、控制类型、mok）
#         其中 15 ctrl = 云台控制类型：0=失能 1=手动位控 2=视觉位控 3=手动速控
#   17~24 累计计数 / 毫秒数（CAN2 与 CAN1 的发送链路判决量）
#   25    encReady：基准与状态位 bit0=yaw编码器 bit1=pitch编码器
#         bit2=yaw车头基准已建立 bit3=yaw回车头斜坡中
#   26    yawDemand：yaw 原始速度需求 rad/s
#   27    fricFault：摩擦轮 ESC 故障位掩码（bit0=左轮 bit1=右轮）
#   28~31 电流 mA（摩擦轮 指令 / 反馈）
#   32    pitchAng: pitch 软件角 rad（正=抬头）—— 限位标定的读数依据
#   33~34 右摇杆 X/Y，-1~+1（0=中位）—— 摇杆输入，用来和云台输出对时间
#   35    heat: 当前射击热量（规则每发 +10，步兵对抗赛 Q0=80）
#   36    jamFSM: 防卡弹状态机 0=正常 1=嫌疑 2=确认 3=处理(回拨)中
#   37    feedShots: 累计发射发数（射速 = 增量/时间）
#   38    jamCount: 累计确认卡弹次数
#   39    yawPosErr: yaw 的位置误差（目标角 - 实际角）rad —— 位置环行为的读数
#   40~53 底盘 CAN1 判决量 + 云台诊断量
#     40 tx200OK  : CAN1 0x200 帧【入队成功】次数
#     41 tx1Drop  : CAN1 硬件级丢帧数
#     42 yawFault : yaw 故障位掩码（bit0=破断超时）
#     43 pitchEstW: pitch 编码器窗口速度估计 rad/s（速度环的反馈）
#     44 pitchFault: pitch 故障位 bit0=堵转 bit1~3=电机故障位
#     45 chassisMode: 底盘控制类型（0=DISABLE 1=NORMAL）
#     46 chassisVx : 底盘目标前后速度 m/s
#     47~48 stickLX/stickLY: 【左摇杆】X/Y（底盘用）
#     49~50 whCmd/whCur : 左前轮 指令/反馈 电流 mA
#     51~52 pitchCmd/pitchCur : pitch 电机 指令/反馈 电流 mA
#     53 yawSpeedCmd: yaw 速度环的总速度目标 rad/s
#   54~57 云台两轴的角与电流
#     54 yawAng : yaw 相对车头的角 rad（0 = 枪口指向车头）
#     55 yawCmd / 56 yawCur : yaw 电机 指令/反馈 电流 mA
#     57 pitchGravFF : pitch 重力前馈 mA
#   58~64 把"黑箱"打开
#     58 pitchTarget   : pitch 目标角（软件角 rad）★限位有没有起作用
#     59 pitchSpeedCmd : pitch 速度环总速度目标 rad/s
#     60 pitchFF       : pitch 限位修正后的前馈角速度 rad/s
#     61 chassisGz     : 底盘 Z 轴角速度 rad/s（反向补偿的输入）
#     62 gyroArm       : 反向补偿武装状态 0=关 1=武装 2=IMU 没数据
#     63 gyroComp      : 反向补偿量 rad/s
#     64 gyroAngleErr  : 累积的世界系角度误差 rad（积分项状态）
#   65~68 振荡检测（固件内 1 kHz 统计，遥测只报结果）
#     65 yawOscHz  : yaw 振荡频率 Hz（0 = 未检出）
#     66 yawOscAmp : yaw 振荡时的角度摆幅 rad（0 = 未检出）
#     67 pitchOscHz  : pitch 振荡频率 Hz（0 = 未检出）
#     68 pitchOscAmp : pitch 振荡时的角度摆幅 rad（0 = 未检出）
#
# ⚠ 道数必须和固件 Core/Src/main.cpp 里的 telemetry 数组【严格一致】。
#   固件多发一列的话，本脚本会判定"道数对不上"，退化成 ch1..chN，
#   所有具名列全部丢失，CSV 表头变成无意义的编号。
#
#     以后发现表头是 ch1..chN，先核对固件那一版到底发了多少路。
#
# 名字用 ASCII：画图窗口的字体是 consolas，中文会画成方块。
DEFAULT_NAMES = ["wLF", "wRF", "wRB", "wLB", "yaw", "pitch",
                 "dial", "frL", "frR", "RT", "mode", "home", "vlink", "vassist",
                 "ctrl", "mok",
                 # --- CAN2 判决量 + 摩擦轮 ---
                 "tx2Done",    # CAN2 真的上总线的帧数（累计）
                 "tx2Drop",    # CAN2 没发成的帧数（累计）
                 "pitchZero",  # pitch 零点基准是否已建立（1=已建立）
                 "tx2Age",     # 距最近一次 CAN2 成功上总线的 ms（健康 0~2）
                 "yawEstW",    # yaw 速度环反馈（快速速度估计）, rad/s
                 "rx209",      # 云台 Yaw 反馈帧计数
                 "rx20a",      # 云台 Pitch 反馈帧计数
                 "tx1Done",    # CAN1 真的上总线的帧数
                 # 基准与状态位 bit0=yaw编码器 bit1=pitch编码器
                 # bit2=yaw车头基准已建立 bit3=yaw回车头斜坡中
                 "encReady",
                 "yawDemand",  # yaw 原始速度需求, rad/s
                 "fricFault",  # 摩擦轮 ESC 故障位（bit0 左 / bit1 右）
                 "frLcmd",     # 摩擦轮左 指令电流 mA
                 "frRcmd",     # 摩擦轮右 指令电流 mA
                 "frLcur",     # 摩擦轮左 反馈电流 mA
                 "frRcur",     # 摩擦轮右 反馈电流 mA
                 "pitchAng",     # pitch 软件角 rad（正=抬头）★限位标定读数
                 "stickRX",      # 右摇杆 X -1~+1（0=中位）对应云台 Yaw
                 "stickRY",      # 右摇杆 Y -1~+1 对应云台 Pitch
                 # --- 发射机构专用 ---
                 "heat",         # 当前射击热量（每发 +10，Q0=80）
                 "jamFSM",       # 防卡弹 FSM 0=正常 1=嫌疑 2=确认 3=回拨中
                 "feedShots",    # 累计发射发数（射速 = 增量/时间）
                 "jamCount",     # 累计确认卡弹次数
                 # yaw 的位置误差（目标角 - 实际角）, rad
                 "yawPosErr",
                 # --- 底盘 CAN1 判决量 + pitch 电流 ---
                 "tx200OK",      # CAN1 0x200 帧【入队成功】次数
                 "tx1Drop",      # CAN1 硬件级丢帧数（yaw 搬到 CAN1 后看这一路）
                 "yawFault",     # yaw 故障位掩码
                 # can1Free/can1State 两路换成云台诊断量
                 "pitchEstW",    # pitch 编码器窗口速度估计 rad/s（速度环的反馈）
                 "pitchFault",   # pitch 故障位 bit0=堵转 bit1~3=电机故障位
                 "chassisMode",  # 底盘控制类型 0=DISABLE 1=NORMAL
                 "chassisVx",    # 底盘目标前后速度 m/s
                 "stickLX",      # 左摇杆 X（底盘左右）
                 "stickLY",      # 左摇杆 Y（底盘前后）
                 "whCmd",        # 左前轮 指令电流 mA
                 "whCur",        # 左前轮 反馈电流 mA
                 "pitchCmd",     # pitch 电机 指令电流 mA
                 "pitchCur",     # pitch 电机 反馈电流 mA
                 "yawSpeedCmd",  # yaw 速度环的总速度目标, rad/s
                 # --- 云台两轴对照量 ---
                 "yawAng",       # yaw 相对车头的角 rad（0 = 枪口指向车头）
                 "yawCmd",       # yaw 电机 指令电流 mA
                 "yawCur",       # yaw 电机 反馈电流 mA
                 "pitchGravFF",  # pitch 重力前馈 mA（I = K*sin(θ) 的下发值）
                 # --- 把黑箱打开 ---
                 "pitchTarget",    # pitch 目标角（软件角 rad）★限位有没有起作用
                 "pitchSpeedCmd",  # pitch 速度环总速度目标 rad/s（软件正方向）
                 "pitchFF",        # pitch 限位修正后的前馈角速度 rad/s
                 "chassisGz",      # 底盘 Z 轴角速度 rad/s（反向补偿的输入）
                 "gyroArm",        # 反向补偿武装状态 0=关 1=武装 2=IMU 没数据
                 "gyroComp",       # 反向补偿量 rad/s
                 "gyroAngleErr",   # 累积的世界系角度误差 rad（积分项状态）
                 # --- yaw 振荡检测（固件内 1 kHz 统计，遥测只报结果）---
                 "yawOscHz",       # yaw 振荡频率 Hz（0 = 未检出振荡）
                 "yawOscAmp",      # yaw 振荡的角度摆幅 rad（0 = 未检出振荡）
                 # --- pitch 振荡检测（固件内 1 kHz 统计，遥测只报结果）---
                 "pitchOscHz",     # pitch 振荡频率 Hz（0 = 未检出振荡）
                 "pitchOscAmp"]    # pitch 振荡的角度摆幅 rad（0 = 未检出振荡）
#
# ⚠ stickRX/stickRY 的【符号约定】：
#   stickRX 右推为正（SDL X 轴）
#   stickRY 下推为正、上推为负（SDL Y 轴向下为正）
#   而云台遥测用的是【电机编码器】角速度，所以：
#     stickRX 与 yaw 遥测【反号】（相关 -0.97），stickRY 与 pitch 遥测【同号】。
#   这是编码器符号约定，不是故障。读 CSV 时记住：
#     stickRY 正 = 推下；yaw 遥测为负 = 云台往右转。

def _window_size():
    """按屏幕实际大小定窗口。

    固定 900 高在 1280x800 的笔记本上，底下会掉到屏幕外看不见，
    所以按屏幕实际分辨率夹一下，每屏行数跟着变。
    """
    dw, dh = 1920, 1080
    try:
        sizes = pygame.display.get_desktop_sizes()
        if sizes:
            dw, dh = sizes[0]
    except Exception:
        try:
            info = pygame.display.Info()
            dw, dh = info.current_w, info.current_h
        except Exception:
            pass
    return (max(640, min(PLOT_W, dw - 60)),
            max(420, min(PLOT_H, dh - 90)))


def _pick_font(size):
    """挑一个既有中文字形、又等宽的字体。

    标题栏和状态栏里有中文，Consolas 没有中文字形，会画成方块；
    SimHei / 宋体的 ASCII 是半角等宽，数字列还能对齐。
    """
    for name in ("simhei", "simsun", "msyh", "microsoftyahei", "consolas"):
        path = pygame.font.match_font(name)
        if path:
            return pygame.font.Font(path, size)
    return pygame.font.SysFont(None, size)


BAND_COLORS = [
    (90, 200, 255), (255, 170, 90), (140, 240, 140), (240, 130, 200),
    (230, 230, 120), (170, 160, 255), (255, 120, 120), (120, 255, 230),
]


def clamp_f(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else (hi if v > hi else v)


def apply_deadzone(value: float, center: float = 0.0,
                   deadzone: float = STICK_DEADZONE) -> float:
    """扣掉手柄中位偏差，再按死区压掉零点抖动，结果重新归一化到 [-1, 1]。"""
    v = clamp_f(value - center, -1.0, 1.0)
    mag = abs(v)
    if mag <= deadzone:
        return 0.0
    return (1.0 if v > 0.0 else -1.0) * ((mag - deadzone) / (1.0 - deadzone))


def rocker_raw(v: float, center: int = ROCKER_CENTER, rng: int = ROCKER_RANGE) -> int:
    return int(clamp_f(round(center + v * rng), 364, 1684))


def trigger_level(value: float, rest: float) -> float:
    """SDL/XInput 的扳机轴有两种习惯：静止 -1 或静止 0，都按"离静止位置的行程"算。"""
    return clamp_f(value - rest, 0.0, 1.0)


def crc8_dji(data: bytes) -> int:
    """DJI 接收机标准 CRC8: poly=0xD5, init=0xFF, refin=false, refout=false"""
    crc = 0xFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 0x80:
                crc = ((crc << 1) ^ 0xD5) & 0xFF
            else:
                crc = (crc << 1) & 0xFF
    return crc


class Telemetry:
    """把 C 板上报的一行拆成若干路，各自存一段历史。

    两种格式都吃：
      ① "1.234 -0.500 3.300"            空格分隔浮点（本工程原版）
      ② "H,ms,rx,age" + "T,12,3,45"      CSV 表头 + 数据（固件另一套）
    """

    def __init__(self, history: int = HISTORY_POINTS, log_path=None,
                 trace_path=None) -> None:
        self.history = history
        self.series = []          # list[list[float]]
        self.names = []
        self.last_raw = ""
        self.rx_bytes = 0
        self.rx_lines = 0
        self.bad_lines = 0
        self.csv_header = None    # 收到 "H," 之后才有

        # ── CSV 存盘 ──
        # log_path 为 None 就完全不碰文件；给了路径才开一个 csv 一路写。
        # 表头在【第一次拿到数据】时才写，因为通道数那一刻才确定。
        self.log_path = log_path
        self.log_file = None
        self.log_writer = None
        self.log_rows = 0
        self.log_skipped = 0
        self.log_columns = 0
        self._open_log()

        # ── #TRACE 环形缓冲存盘 ──
        # 固件检出振荡后分片导出的 1 kHz 波形，行前缀 #TRACE。
        # 这类行不是遥测，绝不能混进画图和 CSV，单独原样落盘。
        self.trace_path = trace_path
        self.trace_file = None
        self.trace_rows = 0
        self.trace_dumps = 0
        self._open_trace()

    # ------------------------------------------------------------------ 存盘

    def _open_log(self) -> None:
        """打开 CSV 文件；路径为空就什么都不做。"""
        if not self.log_path:
            return
        directory = os.path.dirname(os.path.abspath(self.log_path))
        if directory:
            os.makedirs(directory, exist_ok=True)
        # newline="" 是 csv 模块的要求；utf-8-sig 带 BOM，Excel 双击不乱码
        self.log_file = open(self.log_path, "w", newline="", encoding="utf-8-sig")
        self.log_writer = csv.writer(self.log_file)

    def _open_trace(self) -> None:
        """只记路径，不建文件。

        比赛版固件不编译诊断 trace，永远不会有 #TRACE 行 ——
        构造时就建文件的话，每次跑都留一个 0 字节的垃圾文件。
        真的收到第一行 #TRACE 时再建（见 _feed_trace）。
        """
        self.trace_file = None

    def _create_trace_file(self):
        """真正要写 #TRACE 时才建文件；建不出来就返回 None。"""
        if not self.trace_path:
            return None
        try:
            directory = os.path.dirname(os.path.abspath(self.trace_path))
            if directory:
                os.makedirs(directory, exist_ok=True)
            return open(self.trace_path, "a", newline="", encoding="utf-8")
        except Exception:
            return None

    def _feed_trace(self, text: str) -> None:
        """#TRACE 行原样落盘。写失败绝不影响主流程。"""
        self.trace_rows += 1
        # 懒创建：真收到 #TRACE 了才建文件。
        if self.trace_file is None:
            self.trace_file = self._create_trace_file()
        if self.trace_file is None:
            return
        if text.startswith("#TRACE_BEGIN"):
            self.trace_dumps += 1
            try:
                self.trace_file.write(
                    "# dump %d @ %.3f\n" % (self.trace_dumps, time.time()))
            except Exception:
                pass
        try:
            self.trace_file.write(text + "\n")
            if text.startswith("#TRACE_END"):
                self.trace_file.flush()
        except Exception:
            pass

    def _log(self, values) -> None:
        """把一行数据写进 CSV。写失败绝不影响主流程。"""
        if self.log_writer is None:
            return
        try:
            if self.log_columns == 0:
                # 第一次有数据才写表头：道数此刻才知道
                self.log_columns = len(values)
                names = (self.names if len(self.names) == self.log_columns
                         else ["ch%d" % (i + 1) for i in range(self.log_columns)])
                self.log_writer.writerow(["host_time"] + names)
                self.log_file.flush()
            elif len(values) != self.log_columns:
                # 道数和表头对不上就跳过这一行，避免把表格写歪
                self.log_skipped += 1
                return
            self.log_writer.writerow(
                ["%.3f" % time.time()] + ["%.4f" % float(v) for v in values])
            self.log_file.flush()
            self.log_rows += 1
        except Exception:
            pass

    def stats_line(self) -> str:
        """一行接收统计。

        把"没收到字节"和"收到了没存下来"分开：
            rx_bytes / rx_lines  -> 固件到底发了没有
            good / bad          -> 收到了能不能解析
            log_rows / skipped  -> 解析了有没有写进 CSV
        """
        good = self.rx_lines - self.bad_lines
        return ("[统计] 收到 %.1f kB / %d 行 | 解析成功 %d / 失败 %d "
                "| 已写 %d 行 / 跳过 %d"
                "| #TRACE %d 行 / %d 次导出"
                % (self.rx_bytes / 1024.0, self.rx_lines, good, self.bad_lines,
                   self.log_rows, self.log_skipped,
                   self.trace_rows, self.trace_dumps))

    def close(self) -> None:
        if self.log_file is not None:
            try:
                self.log_file.close()
            except Exception:
                pass
            self.log_file = None
            self.log_writer = None
        if self.trace_file is not None:
            try:
                self.trace_file.close()
            except Exception:
                pass
            self.trace_file = None

    def _values_from_csv_line(self, text: str):
        """'T,12,3,45' -> [12.0, 3.0, 45.0]；表头没来之前返回 None。"""
        if self.csv_header is None:
            return None
        parts = text[2:].split(",")
        if len(parts) != len(self.csv_header):
            return None
        try:
            return [float(p) for p in parts]
        except ValueError:
            return None

    def feed(self, raw: bytes) -> None:
        self.rx_lines += 1
        try:
            text = raw.decode("ascii", errors="ignore").strip()
        except Exception:
            self.bad_lines += 1
            return
        if not text:
            return
        self.last_raw = text

        # ⓪ #TRACE 环形缓冲：不是遥测，单独落盘后直接返回，
        #    绝不能走到下面的浮点解析去把画图通道冲掉。
        if text.startswith("#TRACE"):
            self._feed_trace(text)
            return

        # ① CSV 表头
        if text.startswith("H,"):
            header = text[2:].split(",")
            if header != self.csv_header:
                self.csv_header = header
                self.series = [[] for _ in header]
                self.names = list(header)
            return

        # ② CSV 数据
        if text.startswith("T,"):
            values = self._values_from_csv_line(text)
            if values is None:
                self.bad_lines += 1
                return
            self._push(values)
            return

        # ③ 空格分隔浮点
        try:
            values = [float(p) for p in text.split()]
        except ValueError:
            self.bad_lines += 1
            return
        if not values:
            return
        self._push(values)

    def _push(self, values) -> None:
        if len(values) != len(self.series):
            self.series = [[] for _ in values]
            # 道数和固件那边对得上就用真名，对不上退回 ch1..chN，免得张冠李戴。
            if len(values) == len(DEFAULT_NAMES):
                self.names = list(DEFAULT_NAMES)
            else:
                self.names = ["ch%d" % (i + 1) for i in range(len(values))]
        for i, v in enumerate(values):
            s = self.series[i]
            s.append(v)
            if len(s) > self.history:
                del s[0:len(s) - self.history]
        self._log(values)


class PlotWindow:
    """每个通道一条独立刻度的小带（速度、角速度单位不同，共用一根轴会互相压扁）。

    68 路全画在一个窗口里每路只剩十几像素，看不出波形，所以：
      * 每路固定 PLOT_BAND_H 高，一屏放几路就放几路；
      * 滚轮上下翻页；
      * 默认只画 KEY_CHANNELS 里的关键通道（按 K 切成全通道）。
    """

    def __init__(self, title: str = "C board telemetry") -> None:
        pygame.display.init()
        pygame.font.init()
        self.W, self.H = _window_size()
        self.screen = pygame.display.set_mode((self.W, self.H))
        pygame.display.set_caption(title)
        self.font = _pick_font(14)
        self.small = _pick_font(12)
        self.closed = False
        self._last_draw = 0.0
        # 视图状态
        self._offset = 0        # 当前页的第一路在视图列表里的下标
        self._key_only = True   # 默认只看关键通道
        self._view = []         # 当前要画的通道下标
        self._pages = 1
        self._page = 0

    # ---------------------------------------------------------------- 视图

    def _select(self, tel: Telemetry) -> list:
        """挑出这一屏要画的通道下标。

        关键通道按名字找；固件改了通道顺序也不会错位。
        """
        names = tel.names or []
        if self._key_only and names:
            wanted = set(KEY_CHANNELS)
            picked = [i for i, n in enumerate(names) if n in wanted]
            if picked:
                return picked
            # 一个都没匹配上（固件改了名）——退回全画，别给用户一片空白。
            return list(range(len(tel.series)))
        return list(range(len(tel.series)))

    def _rows_per_page(self) -> int:
        avail = self.H - PLOT_TOP - PLOT_BOTTOM
        return max(1, avail // PLOT_BAND_H)

    # ---------------------------------------------------------------- 事件

    def poll(self) -> bool:
        for e in pygame.event.get():
            if e.type == pygame.QUIT:
                self.closed = True
            elif e.type == pygame.KEYDOWN:
                if e.key == pygame.K_ESCAPE:
                    self.closed = True
                elif e.key == pygame.K_k:
                    # K：只看关键通道 <-> 全通道
                    self._key_only = not self._key_only
                    self._offset = 0
                elif e.key == pygame.K_PAGEUP:
                    self._offset = max(0, self._offset - self._rows_per_page())
                elif e.key == pygame.K_PAGEDOWN:
                    self._offset += self._rows_per_page()
                elif e.key == pygame.K_HOME:
                    self._offset = 0
                elif e.key == pygame.K_END:
                    self._offset = max(0, (self._pages - 1) * self._rows_per_page())
            elif e.type == pygame.MOUSEWHEEL:
                # 滚轮：上滚看前面的，下滚看后面的
                self._offset -= e.y * self._rows_per_page()
                self._offset = max(0, self._offset)
        return not self.closed

    # ---------------------------------------------------------------- 绘制

    def draw(self, tel: Telemetry, moved: bool, dt_ms: float) -> None:
        # ---- 视图列表与分页 ----
        # 状态每次调用都算，不放在帧率限流后面：限流命中时页码会停在旧值
        self._view = self._select(tel)
        rpp = self._rows_per_page()
        self._pages = max(1, (len(self._view) + rpp - 1) // rpp)
        if self._offset >= len(self._view):
            self._offset = max(0, (self._pages - 1) * rpp)
        self._page = min(self._pages - 1, self._offset // rpp)

        now = time.perf_counter()
        if now - self._last_draw < 1.0 / PLOT_FPS:
            return
        self._last_draw = now

        self.screen.fill((16, 18, 22))
        n = len(tel.series)
        shown = self._view[self._offset:self._offset + rpp]

        view_name = "关键通道" if self._key_only else "全部通道"
        title = self.font.render(
            "pad -> USART1 %s | %d ch (显示 %s) | 第 %d/%d 页 | %.0f ms | 滚轮翻页  K=切换视图  PgUp/PgDn  ESC=退出"
            % ("ON" if moved else "IDLE", n, view_name, self._page + 1, self._pages, dt_ms),
            True, (200, 210, 220))
        self.screen.blit(title, (10, 8))

        if n == 0:
            msg = self.font.render("waiting for telemetry lines ...", True, (140, 150, 160))
            self.screen.blit(msg, (12, PLOT_TOP + 10))
            raw = self.small.render("last: " + tel.last_raw[:120], True, (100, 110, 120))
            self.screen.blit(raw, (12, self.H - PLOT_BOTTOM))
            pygame.display.flip()
            return

        # ---- 逐路画 ----
        for row, idx in enumerate(shown):
            y0 = PLOT_TOP + row * PLOT_BAND_H
            color = BAND_COLORS[idx % len(BAND_COLORS)]
            band = pygame.Rect(8, y0, self.W - 16, PLOT_BAND_H - 4)
            pygame.draw.rect(self.screen, (26, 30, 36), band)
            series = tel.series[idx] if idx < len(tel.series) else []
            if not series:
                continue

            lo, hi = min(series), max(series)
            if hi - lo < 1e-6:
                lo, hi = lo - 1.0, hi + 1.0
            pad = (hi - lo) * 0.12
            lo, hi = lo - pad, hi + pad

            name = tel.names[idx] if idx < len(tel.names) else str(idx)
            label = self.small.render("%-10s %12.3f   [%10.3f .. %10.3f]"
                                      % (name, series[-1], min(series), max(series)),
                                      True, color)
            self.screen.blit(label, (12, y0 + 3))

            inner = pygame.Rect(8, y0 + 17, self.W - 16, PLOT_BAND_H - 22)
            if inner.height < 4:
                continue
            step = inner.width / max(1, tel.history - 1)
            pts = []
            for k, v in enumerate(series):
                x = inner.x + (tel.history - len(series) + k) * step
                y = inner.bottom - (v - lo) / (hi - lo) * inner.height
                pts.append((x, y))
            if len(pts) >= 2:
                pygame.draw.lines(self.screen, color, False, pts, 1)
            pygame.draw.circle(self.screen, color, (pts[-1][0], pts[-1][1]), 2)

        # ---- 底部状态栏 ----
        first = self._offset + 1 if self._view else 0
        last = min(self._offset + rpp, len(self._view))
        foot = self.small.render(
            "通道 %d~%d / 共 %d   |   %s   |   K 切换关键/全部   滚轮或 PgUp/PgDn 翻页"
            % (first, last, len(self._view), view_name),
            True, (130, 140, 150))
        self.screen.blit(foot, (10, self.H - PLOT_BOTTOM + 4))
        pygame.display.flip()


class DR16Bridge:
    def __init__(self, port: str, baud: int = 115200, print_data: bool = False,
                 print_period: float = 0.1, make_plot: bool = True,
                 forward_port: str = None, forward_baud: int = 115200,
                 monitor_only: bool = False, log_path: str = None,
                 trace_path: str = None,
                 strict: bool = True) -> None:
        self.port = port
        self.print_data = print_data
        self.print_period = max(0.014, print_period)
        self.monitor_only = monitor_only

        # 手柄映射：默认用标准 XInput 编号，有 controller_map.json 就用它覆盖
        self.ax = dict(DEFAULT_AXES)
        self.btn = dict(DEFAULT_BUTTONS)
        self._load_map()

        pygame.init()
        pygame.joystick.init()
        if pygame.joystick.get_count() == 0:
            print("[!] 未检测到手柄, 请连接后重试", file=sys.stderr)
            sys.exit(1)
        self.joy = pygame.joystick.Joystick(0)
        self.joy.init()
        print(f"[+] 手柄已连接: {self.joy.get_name()}  axes={self.joy.get_numaxes()} "
              f"buttons={self.joy.get_numbuttons()} hats={self.joy.get_numhats()}")

        if self.joy.get_numaxes() < 6:
            print(f"[!] 手柄只有 {self.joy.get_numaxes()} 个轴，Xbox 应该是 6 个"
                  f"（LX/LY/LT/RX/RY/RT），映射会错位", file=sys.stderr)

        # 摇杆/扳机中位校准：手柄放着不动时读到的不是精确的 0 / -1，
        # 不校准的话车会自己往一个方向漂。
        #
        # strict=False 只给 --calibrate 用：那时映射本来就是错的，
        # 中位不可信是【预期】的，绝不能退出把校准入口挡死。
        self.stick_centers, self.trigger_rest = self._calibrate_neutral(strict=strict)

        self.ser = None
        if not monitor_only:
            try:
                self.ser = serial.Serial(port=port, baudrate=baud,
                                         bytesize=serial.EIGHTBITS,
                                         parity=serial.PARITY_NONE,
                                         stopbits=serial.STOPBITS_ONE,
                                         timeout=0, write_timeout=0.2)
            except serial.SerialException as e:
                print(f"[!] 无法打开串口 {port}: {e}", file=sys.stderr)
                sys.exit(1)
            # Windows 下 CH340/CP2102 上电会拉高 DTR/RTS 触发 MCU 复位, 必须关掉
            self.ser.dtr = False
            self.ser.rts = False
            print(f"[+] 串口已打开: {port} @ {baud} 8N1 (23 字节 DR16 扩展帧 + 回传)")
            print("[+] 接线: USB-UART TX -> PB7(USART1_RX), USB-UART RX -> PA9(USART1_TX), GND-GND")
        else:
            print("[+] 监视模式：只读手柄，不打开串口、不发送任何帧")

        # 回传
        # 给了 --log 才写文件；否则 Telemetry 完全不碰磁盘
        self.tel = Telemetry(log_path=log_path, trace_path=trace_path)
        self._rx_buf = bytearray()
        self._forward = None
        if forward_port and not monitor_only:
            try:
                self._forward = serial.Serial(port=forward_port, baudrate=forward_baud,
                                              timeout=0)
                print(f"[+] 回传行转发到: {forward_port}")
            except serial.SerialException as e:
                print(f"[!] 打不开转发串口 {forward_port}: {e}", file=sys.stderr)

        # 画图窗口
        self.plot = None
        if make_plot and not monitor_only:
            try:
                self.plot = PlotWindow()
            except Exception as e:
                print(f"[!] 开图窗失败（没有显示环境？）: {e}", file=sys.stderr)
                print("[!] 继续推流，只是不画图。需要画图请在有桌面的环境跑，或用 --no-plot")
                self.plot = None

        self._last_pad_ms = 0.0
        self._last_debug = 0.0
        self._home_pressed = False      # BACK 键上一帧是否按着（做上升沿用）
        self._home_frames = 0            # 还剩几帧要发 home=1（见 _build_frame 的说明）
        self.last_frame_desc = ""

        # 输入自检看门狗的状态。
        # 输入根本没进到板子时，固件和日志里都看不出来，只能靠上位机自己说。
        self._all_zero_since = None      # 全零状态的起始时刻
        self._zero_warned = False        # 本轮全零【只告警一次】（原来每 5 s 刷一次）
        self._selftest_tick = 0.0        # 上次自检打印的时刻

    # ------------------------------------------------------------------ 校准

    def _axis_of(self, key):
        """映射里的轴号；None 表示这个功能不是轴（比如数字扳机）。"""
        idx = self.ax.get(key)
        return idx if isinstance(idx, int) else None

    def _calibrate_neutral(self, strict=True):
        print("[校准] 请松开摇杆、LT/RT、LB/RB、A/X/Y，正在测量静止位置…")
        # 采样**全部**轴：校准之后 ry/rx 的编号可能不是 0~3，只算 4 个会越界。
        n_axes = self.joy.get_numaxes()
        samples = []
        for _ in range(CALIBRATION_SAMPLES):
            pygame.event.pump()
            samples.append([self.joy.get_axis(i) for i in range(n_axes)])
            time.sleep(CALIBRATION_INTERVAL)

        centers = [statistics.median(row[i] for row in samples) for i in range(n_axes)]

        # 握着杆/按着扳机启动，会把"偏离"当成中位，之后车就一直往一边跑。
        #
        # 【映射指向不存在的轴】只报警、不退出：--calibrate 走的就是这条路，
        # 映射本来就是错的才需要重新校准，直接退出会把校准本身挡死。
        for key in ('lx', 'ly', 'rx', 'ry'):
            ai = self._axis_of(key)
            if ai is None or ai >= n_axes:
                print(f"[!] 映射里 {key} 指向 {ai}，但手柄只有 {n_axes} 个轴；"
                      f"这一路先按 0 处理，跑一次 --calibrate 重认", file=sys.stderr)
                continue
            center = centers[ai]
            spread = max(row[ai] for row in samples) - min(row[ai] for row in samples)
            # ── 读数卡在端点(±1.000)且一动不动 ────────────────────────
            #   SDL2 的 Xbox 轴顺序是 0=LX 1=LY 2=RX 3=RY 4=LT 5=RT，
            #   而【扳机轴未拉时读数就是 -1.000】(SDL 把行程 0~1 映射到 -1~+1)，
            #   所以"恒 -1.000"对 4/5 来说完全正常，不该当成死轴。
            #
            # 静止采样无法区分下面两种情况（读数完全一样）：
            #   (a) 启动时正把这个摇杆推到底；
            #   (b) 映射把 LT/RT 扳机轴当成了摇杆轴（手柄不提供那个方向）。
            # 所以这里只给出【两种可能】的提示，并按 strict 决定是否退出：
            #   strict（正常运行）-> 退出。推着摇杆启动就必须退出，
            #                         否则中位被当成 ±1，输出会变成满偏，车会冲出去。
            #   非 strict（--calibrate）-> 只警告、继续。
            #                         ★ 这才是关键：--calibrate 恰恰是用来修 (b) 的，
            #                           退出就把校准入口自己挡死了。
            if abs(center) >= 0.95 and spread <= 0.02:
                print(f"[!] 摇杆 {key}(轴 {ai}) 读数卡在 {center:+.3f} 且完全不动。", file=sys.stderr)
                print(f"    两种可能：(a) 你正把这个摇杆推到底；"
                      f"(b) 这块手柄不提供这个方向（把 LT/RT 扳机轴当摇杆轴用了）。",
                      file=sys.stderr)
                print(f"    松开摇杆后重新运行本命令可排除 (a)；若仍然如此，跑 --calibrate 重新认轴。",
                      file=sys.stderr)
                if strict:
                    sys.exit(1)
                continue
            if abs(center) > 0.20 or spread > 0.15:
                print(f"[!] 摇杆 {key}(轴 {ai}) 校准不安全"
                      f"(center={center:+.3f}, spread={spread:.3f})；"
                      f"松开摇杆后重新启动", file=sys.stderr)
                if strict:
                    sys.exit(1)
                print("    (--calibrate 模式：继续，这个轴交给下面的自动认轴流程)", file=sys.stderr)
                continue

        # 扳机的静止值：只有"用轴"的扳机才需要；数字扳机记 None。
        trigger_rest = {}
        for key in ('lt', 'rt'):
            ai = self._axis_of(key)
            if ai is None or ai >= n_axes:
                if ai is not None:
                    # 静默当作"没有扳机"是个坑：按了 RT 没反应，会去怀疑固件。
                    print(f"[!] 映射里 {key} 指向轴 {ai}，手柄只有 {n_axes} 个轴："
                          f"这一路【不会产生行程】，按了也不会有反应。"
                          f"跑一次 --calibrate 重认", file=sys.stderr)
                trigger_rest[key] = None
                continue
            trigger_rest[key] = centers[ai]
            spread = max(row[ai] for row in samples) - min(row[ai] for row in samples)
            if spread > 0.15:
                print(f"[!] {key.upper()} 扳机校准不稳定(spread={spread:.3f})；松开后重新启动",
                      file=sys.stderr)
                if strict:
                    sys.exit(1)
                print("    (--calibrate 模式：继续)", file=sys.stderr)

        n_btn = self.joy.get_numbuttons()
        for key, name in (('a', 'A'), ('x', 'X'), ('y', 'Y'), ('lb', 'LB'), ('rb', 'RB'),
                          ('lt_btn', 'LT'), ('rt_btn', 'RT')):
            btn = self.btn.get(key)
            if isinstance(btn, int) and 0 <= btn < n_btn and self.joy.get_button(btn):
                print(f"[!] 启动校准时 {name} 必须松开（它是有功能的按键，"
                      f"按住启动会把状态带进第一帧）", file=sys.stderr)
                if strict:
                    sys.exit(1)
                print("    (--calibrate 模式：继续)", file=sys.stderr)

        def _rest_text(key):
            rest = trigger_rest[key]
            return "数字键" if rest is None else f"{rest:+.3f}"

        print("[校准] 摇杆中心:" + ", ".join(f"{x:+.3f}" for x in centers)
              + f" | LT rest={_rest_text('lt')}, RT rest={_rest_text('rt')}")
        return centers, trigger_rest

    # ------------------------------------------------------------------ 映射

    MAP_FILE = "controller_map.json"

    def _map_path(self):
        return os.path.join(os.path.dirname(os.path.abspath(__file__)), self.MAP_FILE)

    def _load_map(self) -> None:
        path = self._map_path()
        if not os.path.exists(path):
            return
        try:
            with open(path, encoding="utf-8") as f:
                data = json.load(f)
            for k, v in (data.get("axes") or {}).items():
                if k in self.ax:
                    self.ax[k] = None if v is None else int(v)
            for k, v in (data.get("buttons") or {}).items():
                if k in self.btn:
                    self.btn[k] = None if v is None else int(v)
            print("[映射] 已从 %s 载入: axes=%s buttons=%s" % (path, self.ax, self.btn))
        except Exception as e:
            print("[映射] 读 %s 失败（用默认值）: %s" % (path, e))

    def _save_map(self) -> None:
        path = self._map_path()
        with open(path, "w", encoding="utf-8") as f:
            json.dump({"axes": self.ax, "buttons": self.btn}, f,
                      ensure_ascii=False, indent=2)
        print("[映射] 已写入 %s" % path)

    def _stick(self, key: str) -> float:
        ai = self._axis_of(key)
        if ai is None or ai >= len(self.stick_centers):
            return 0.0
        return apply_deadzone(self.joy.get_axis(ai), self.stick_centers[ai])

    def _trigger(self, role: str) -> float:
        """扳机行程 0~1。映射里给了 *_btn 的数字扳机：按下就是 1.0，松开 0.0。"""
        btn = self.btn.get(role + "_btn")
        if isinstance(btn, int) and 0 <= btn < self.joy.get_numbuttons():
            return 1.0 if self.joy.get_button(btn) else 0.0
        ai = self._axis_of(role)
        rest = (self.trigger_rest or {}).get(role)
        if ai is None or rest is None or ai >= self.joy.get_numaxes():
            return 0.0
        return trigger_level(self.joy.get_axis(ai), rest)

    def _button_pressed(self, key: str) -> bool:
        """某个按键是否按着。映射里是 None 或越界编号时一律当作没按。"""
        idx = self.btn.get(key)
        if not isinstance(idx, int) or idx < 0 or idx >= self.joy.get_numbuttons():
            return False
        return bool(self.joy.get_button(idx))

    def _zero_frame(self) -> bytes:
        """手柄不可用时发的【中位安全帧】：摇杆回中、按键全松。

        这是【合法帧】—— CRC 覆盖范围与固件 dvc_dr16.cpp 一致，
        所以固件看到的是"遥控器在线，但没人操作"：摇杆全回中、
        按键全松、RB=0，行为跟操作者松手一样（固件里锁存的状态，
        比如底盘跟随，照旧保持）。

        跟"上位机整个停掉"不同：那样固件 400 ms 后判掉线，
        底盘直接失能、云台走掉线分支。
        """
        raw48 = (ROCKER_CENTER & 0x7FF) | ((ROCKER_CENTER & 0x7FF) << 11) \
            | ((ROCKER_CENTER & 0x7FF) << 22) | ((ROCKER_CENTER & 0x7FF) << 33) \
            | ((2 & 0x3) << 2 | (2 & 0x3)) << 44
        payload = (raw48.to_bytes(6, "little")
                   + (0).to_bytes(2, "little", signed=True)      # home
                   + (0).to_bytes(2, "little", signed=True)      # gyroscope
                   + (0).to_bytes(2, "little", signed=True)      # mouse_z
                   + bytes([0, 0])                              # cw/ccw
                   + (0).to_bytes(2, "little")                  # keys
                   + ROCKER_CENTER.to_bytes(2, "little"))        # yaw channel
        extended = payload + bytes([0, 0])
        # CRC 只覆盖帧头之后的 20 字节（18 字节载荷 + RB + RT），
        # 跟固件 dvc_dr16.cpp 的校验范围一致 —— 把帧头算进去固件一律拒收。
        return b"\xAA\x55" + extended + bytes([crc8_dji(extended)])

    # ------------------------------------------------------------------ 输入自检

    def _ensure_joystick(self) -> bool:
        """手柄掉线重连。

        手柄被 USB 省电 / 接触不良断掉之后，pygame 的 joystick 对象会失效，
        get_axis() 直接抛异常，整个推流循环会跟着崩掉。
        掉线就尝试重新打开；实在不行就退化成"全 0 帧"继续推流，
        让固件那边走【遥控器掉线 -> 全部输出归零】的安全分支。
        """
        try:
            if self.joy.get_init():
                return True
        except Exception:
            pass
        print("[!] 手柄已断开，正在尝试重新连接…", file=sys.stderr)
        try:
            pygame.joystick.quit()
            pygame.joystick.init()
            if pygame.joystick.get_count() > 0:
                self.joy = pygame.joystick.Joystick(0)
                self.joy.init()
                print("[+] 手柄已重新连接: %s" % self.joy.get_name())
                self._all_zero_since = None
                return True
        except Exception as e:
            print("[!] 手柄重连失败: %s" % e, file=sys.stderr)
        return False

    def _input_selftest(self, now: float) -> None:
        """输入自检 + 全零看门狗。

        做两件事：
          1) 每 2 秒打印一次【原始轴值 + 当前按下的按钮编号】。
             手柄是不是活的、映射指到哪个轴，一眼就能看出来。
          2) 连续 3 秒【四个摇杆都在中位、扳机没动、所有按钮都没按】时，
             打印一条醒目告警（每 5 秒最多一次），直接告诉用户去查哪几项。

        第 2 条要靠上位机自己说：输入没进到板子时，
        固件和日志里都是【看不见】的。
        """
        if now - self._selftest_tick < 2.0:
            return
        self._selftest_tick = now
        if not self._ensure_joystick():
            return
        j = self.joy
        try:
            n_axes = j.get_numaxes()
            axes = [j.get_axis(i) for i in range(n_axes)]
            pressed = [i for i in range(j.get_numbuttons()) if j.get_button(i)]
        except Exception as e:
            print("[!] 读手柄失败（可能已拔掉）: %s" % e, file=sys.stderr)
            return

        moved = False
        for key in ('lx', 'ly', 'rx', 'ry'):
            try:
                if abs(self._stick(key)) > 0.02:
                    moved = True
            except Exception:
                pass
        try:
            trig = (self._trigger('lt') > 0.02) or (self._trigger('rt') > 0.02)
        except Exception:
            trig = False

        # 这条告警【本来就不是错误】—— 操作手没碰手柄时，
        # 四个摇杆/扳机/按钮【本来就该是 0】。
        # 它真正的用途是"手柄插着但输入进不来"（映射指到死轴、手柄没进 XInput 模式），
        # 所以每一轮"没有输入"只提示【一次】，输入恢复时再提示一次。
        if moved or trig or pressed:
            if self._all_zero_since is not None:
                print("[IN] 手柄输入已恢复。", flush=True)
                self._zero_warned = False
            self._all_zero_since = None
        else:
            if self._all_zero_since is None:
                self._all_zero_since = now
            elif (now - self._all_zero_since > 3.0) and not self._zero_warned:
                self._zero_warned = True
                print("[IN] 手柄已经 3 秒没有任何输入（摇杆/扳机/按钮都是 0）。"
                      "如果你只是没在操作，这很正常；"
                      "如果不是，请依次检查："
                      "①下面这行 axes 里手柄是不是真的有响应（扳机显示 -1.00 是正常的）；"
                      "②手柄是不是要先按一下某个键才进入 XInput 模式；"
                      "③映射是不是指到了死轴 —— "
                      "跑 python dr16_bridge.py --calibrate 重新认一次。",
                      flush=True)

        print("[IN] axes=" + ",".join("%+.2f" % a for a in axes)
              + "  buttons=" + (",".join(str(b) for b in pressed) if pressed else "-")
              + "  映射=" + str(self.ax))

    # ------------------------------------------------------------------ 帧

    def _build_frame(self) -> bytes:
        """拼 23 字节帧: 0xAA 0x55 [18 字节 payload] [RB] [RT] [CRC8]"""
        pygame.event.pump()
        # 拿不到输入就发一帧全 0（= 松开所有摇杆和按键），
        # 固件那边会走【遥控器掉线 -> 输出全归零】的安全分支。
        if not self._ensure_joystick():
            return self._zero_frame()

        lx = self._stick('lx')
        ly = self._stick('ly')
        rx = self._stick('rx')
        ry = self._stick('ry')

        # DR16 通道顺序: ch0/ch1 = 右摇杆, ch2/ch3 = 左摇杆
        ch0 = rocker_raw(rx)
        ch1 = rocker_raw(ry)
        ch2 = rocker_raw(lx)
        ch3 = rocker_raw(ly)

        # 拨杆字段（Switch_1 / Switch_2）：协议里本来给物理三档开关用，手柄没有，
        # 所以两个都固定填"下档"，固件那边也不再读它们。
        # 手柄按键全部走下面的 16 位位图，每一位就是一个按键的 0/1，不再绕拨杆。
        s1 = 2
        s2 = 2

        # 键盘位：摇杆方向当 W/S/A/D；Y 键占 bit4（拨盘电流探针专用）
        keys = 0
        if ly < -0.5:
            keys |= 1 << 0   # W
        if ly > 0.5:
            keys |= 1 << 1   # S
        if lx < -0.5:
            keys |= 1 << 2   # A
        if lx > 0.5:
            keys |= 1 << 3   # D
        if self._button_pressed('y'):
            keys |= 1 << 4   # 底盘跟随 toggle（固件 ita_robot.cpp 的 Status_Control）
        if self._button_pressed('x'):
            keys |= 1 << 12  # 云台反向补偿 toggle（DR16_KEY_X）
        if self._button_pressed('a'):
            keys |= 1 << 11  # yaw 速控/位控 toggle（借 DR16_KEY_Z 的位，A 不在协议键表里）
        if self._button_pressed('b'):
            keys |= 1 << 15  # pitch 回水平 + yaw 回车头（DR16_KEY_B）
        if self._button_pressed('start'):
            keys |= 1 << 13  # C 键（DR16_KEY_C）= START。固件当前没占用这个位。
        # ⚠ 不要再往键盘位图的 bit5~7 写东西：bit5 是 DR16_KEY_CTRL，
        #   固件里 ita_robot.cpp / ita_chassis_control.cpp 都在读它，
        #   写进去会让【底盘完全没反应】。

        switch_packed = ((s1 & 0x3) << 2) | (s2 & 0x3)   # Switch_2 低位、Switch_1 高位

        raw48 = ((ch0 & 0x7FF)
                 | ((ch1 & 0x7FF) << 11)
                 | ((ch2 & 0x7FF) << 22)
                 | ((ch3 & 0x7FF) << 33)
                 | ((switch_packed & 0xF) << 44))

        # home：Xbox BACK 按下后【连发 3 帧 1】（约 42 ms），然后回 0。
        #
        # 为什么不是只发一帧：71 Hz 下一帧只有 14 ms，这一帧只要丢一次
        # （串口抖动、C 板没拼出完整帧），整个按键就完全失效 —— 而 home 是
        # 电机疯转时唯一的救命键，不能有丢帧风险。
        #
        # 为什么不是按住就一直发：固件那边是 if (Get_Home() == 1) 就软复位。
        # 一直发的话，MCU 重启后又立刻收到 1，会陷入无限重启，连断电的窗口都没有。
        # 3 帧 = 42 ms，既覆盖得住在丢一帧的情况，又短于 MCU 复位后的启动时间
        # （SystemInit + HAL_Init + 外设初始化通常 50~100 ms），所以重启后收不到 1。
        back_pressed = self._button_pressed('back')
        if back_pressed and not self._home_pressed:
            self._home_frames = 3
        home = 1 if self._home_frames > 0 else 0
        if self._home_frames > 0:
            self._home_frames -= 1
        self._home_pressed = back_pressed

        zero2 = (0).to_bytes(2, "little", signed=True)
        home2 = home.to_bytes(2, "little", signed=True)
        # Channel_Yaw 是另一套 11 位方案用的，必须给中位 1024
        yaw_channel = ROCKER_CENTER.to_bytes(2, "little")

        # 小陀螺：LT 行程当顺时针，LB 按住当逆时针
        lt_level = self._trigger('lt')
        cw = 1 if lt_level >= CW_TRIGGER_LEVEL else 0
        ccw = 1 if self._button_pressed('lb') else 0

        # ------------------------------------------------------------------
        # mouse_z（DR16 bytes 10~11）恒写 0。
        #   摩擦轮转速比赛档位固定 ⇒ 整个上位机不存在任何能改摩擦轮转速的输入。
        #   mouse_z 是 int16，固件里有 Get_Mouse_Z() getter 但无调用点。
        # ------------------------------------------------------------------
        mouse_z = 0
        mouse_z2 = mouse_z.to_bytes(2, "little", signed=True)

        payload = (
            raw48.to_bytes(6, "little")
            + home2          # home（单帧脉冲，触发固件软复位）
            + zero2          # gyroscope
            + mouse_z2       # mouse_z：自定义通道，固件不用
            + bytes([cw & 0xFF, ccw & 0xFF])
            + (keys & 0xFFFF).to_bytes(2, "little")
            + yaw_channel
        )
        assert len(payload) == 18, f"payload len {len(payload)} != 18"

        # RB = 摩擦轮开关；RT = 0~255 的行程（单发/连发档）
        rb = 1 if self._button_pressed('rb') else 0
        rt_level = self._trigger('rt')
        rt = int(clamp_f(round(rt_level * 255.0), 0, 255))

        extended = payload + bytes([rb & 0xFF, rt & 0xFF])
        crc = crc8_dji(extended)     # 覆盖 18 字节 payload + RB + RT
        frame = b"\xAA\x55" + extended + bytes([crc])
        assert len(frame) == 23, f"frame len {len(frame)} != 23"

        self.last_frame_desc = (
            f"ch0={ch0:4d} ch1={ch1:4d} ch2={ch2:4d} ch3={ch3:4d} "
            f"S1={s1} S2={s2} keys=0x{keys:04X} home={home} "
            f"cw={cw} ccw={ccw} RB={rb} RT={rt:3d} mouseZ={mouse_z}")
        return frame

    # ------------------------------------------------------------------ 回传

    def _poll_telemetry(self) -> None:
        """把串口里攒着的数据读出来，按行切开交给 Telemetry。

        行长度**不固定**：C 板加一路通道，这边自动多画一条。
        所以不能按固定字节数读，必须按 '\\n' 分帧。
        """
        if self.ser is None:
            return
        try:
            waiting = self.ser.in_waiting
            if waiting:
                data = self.ser.read(waiting)
                self.tel.rx_bytes += len(data)
                self._rx_buf += data
        except serial.SerialException:
            return

        while True:
            idx = self._rx_buf.find(b"\n")
            if idx < 0:
                break
            line = bytes(self._rx_buf[:idx]).strip()
            del self._rx_buf[:idx + 1]
            if line:
                self.tel.feed(line)
                if self._forward is not None:
                    try:
                        self._forward.write(line + b"\r\n")
                    except serial.SerialException:
                        pass

        # 半行太长说明对不上（不是我们的格式），丢掉免得无限涨
        if len(self._rx_buf) > 4096:
            self._rx_buf.clear()
            self.tel.bad_lines += 1

    # ------------------------------------------------------------------ 主循环

    def run(self) -> None:
        if self.monitor_only:
            self._run_monitor()
            return

        try:
            print("[*] 开始推流 (Ctrl+C 退出)")
            next_tick = time.perf_counter()
            next_print = next_tick
            last_loop = next_tick
            last_stats = next_tick
            while True:
                now = time.perf_counter()
                dt_ms = (now - last_loop) * 1000.0
                last_loop = now

                frame = self._build_frame()
                try:
                    if self.print_data and now >= next_print:
                        print(f"[TX] {self.last_frame_desc}"
                              + (f"  <== {self.tel.last_raw}" if self.tel.last_raw else ""),
                              flush=True)
                        next_print = time.perf_counter() + self.print_period
                    self.ser.write(frame)
                    self._last_pad_ms = now
                except serial.SerialException as e:
                    print(f"[!] 串口写入失败: {e}", file=sys.stderr)
                    break

                self._poll_telemetry()

                # 输入自检（顺带检测手柄掉线）。
                self._input_selftest(now)

                if self.plot is not None:
                    if not self.plot.poll():
                        print("[*] 窗口关闭，退出")
                        break
                    pad_moved = (now - self._last_pad_ms) < 0.5
                    self.plot.draw(self.tel, pad_moved, dt_ms)

                # 每 5 秒打一行接收统计：
                #   "日志是空的"时，这一行能直接区分
                #   "固件没发"和"发了但没存下来"。
                if now - last_stats >= 5.0:
                    last_stats = now
                    print(self.tel.stats_line(), flush=True)

                next_tick += SEND_PERIOD
                sleep_for = next_tick - time.perf_counter()
                if sleep_for > 0:
                    time.sleep(sleep_for)
                else:
                    next_tick = time.perf_counter()
        except KeyboardInterrupt:
            print("\n[*] 退出")
        finally:
            self._shutdown()

    def _run_monitor(self) -> None:
        """只读手柄，不打开串口。用来确认键位映射和摇杆中位，不会动车。"""
        print("[监视] Ctrl+C 退出；不会向 C 板发送任何数据。")
        try:
            while True:
                pygame.event.pump()
                now = time.monotonic()
                if now - self._last_debug >= 0.25:
                    self._last_debug = now
                    j = self.joy
                    axes = [f"{j.get_axis(i):+.3f}" for i in range(min(6, j.get_numaxes()))]
                    # 把所有按下的按钮编号打出来：映射设错了也能一眼看出真实编号
                    pressed = [i for i in range(j.get_numbuttons()) if j.get_button(i)]
                    print(
                        "[RAW] axes=" + ",".join(axes)
                        + f" LT={self._trigger('lt'):.2f}"
                        + f" RT={self._trigger('rt'):.2f}"
                        + f" | 按下的按钮编号 = {pressed}"
                        + f" | 映射: a={self.btn['a']} b={self.btn['b']} x={self.btn['x']}"
                        + f" y={self.btn['y']} lb={self.btn['lb']} rb={self.btn['rb']}",
                        flush=True)
                time.sleep(0.02)
        except KeyboardInterrupt:
            print("\n[*] 退出")
        finally:
            self._shutdown()

    def _shutdown(self) -> None:
        # 先把 CSV 落盘再关串口，免得最后几行丢在缓冲里
        try:
            self.tel.close()
        except Exception:
            pass
        try:
            self.joy.quit()
        except Exception:
            pass
        if self.ser is not None:
            try:
                self.ser.close()
            except Exception:
                pass
        if self._forward is not None:
            try:
                self._forward.close()
            except Exception:
                pass
        pygame.quit()



def run_calibration(bridge) -> None:
    """交互式映射校准：一步步问，自动认出每个功能落在哪个轴/按钮上。"""
    joy = bridge.joy
    print("\n=== 手柄映射校准 ===")
    print("会依次让你推摇杆、拉扳机、按键。轴要采样 2 秒，按钮等你按下。")
    print("Ctrl+C 随时退出（不保存）。\n")

    axes = {}
    axis_steps = [
        ("lx", "把【左摇杆】向左右推到极限并保持"),
        ("ly", "把【左摇杆】向上下推到极限并保持"),
        ("rx", "把【右摇杆】向左右推到极限并保持"),
        ("ry", "把【右摇杆】向上下推到极限并保持"),
        ("lt", "把【LT 扳机】拉到底并保持"),
        ("rt", "把【RT 扳机】拉到底并保持"),
    ]
    n_axes = joy.get_numaxes()
    for key, prompt in axis_steps:
        print("-> " + prompt)
        try:
            input("   准备好后按回车，开始 2 秒采样...")
        except EOFError:
            pass
        pygame.event.pump()
        base = [joy.get_axis(i) for i in range(n_axes)]
        best_i, best_d = -1, 0.0
        t0 = time.time()
        while time.time() - t0 < 2.0:
            pygame.event.pump()
            for i in range(n_axes):
                d = abs(joy.get_axis(i) - base[i])
                if d > best_d:
                    best_d, best_i = d, i
            time.sleep(0.01)
        if best_i >= 0 and best_d > 0.2:
            axes[key] = best_i
            print("   轴 %d（变化 %.2f）" % (best_i, best_d))
        else:
            cur = bridge.ax.get(key)
            print("   没检测到明显变化，保留原值 %s" % ("无" if cur is None else cur))
        print("   请把摇杆/扳机松开")
        time.sleep(0.6)

    buttons = {}
    n_btn = joy.get_numbuttons()

    # 数字扳机：轴一直不动、按扳机只报按键的手柄。
    # 上面没认出轴的扳机在这里按按键认。
    for key, name in (("lt", "LT"), ("rt", "RT")):
        if key in axes:
            buttons[key + "_btn"] = None      # 认成了轴，就不再拿按键顶
            continue
        print("-> 按一下【%s】（它如果是按键而不是轴）" % name)
        got = None
        while got is None:
            pygame.event.pump()
            for i in range(n_btn):
                if joy.get_button(i):
                    got = i
                    break
            time.sleep(0.01)
        buttons[key + "_btn"] = got
        axes[key] = None
        print("   按钮 %d" % got)
        while any(joy.get_button(i) for i in range(n_btn)):
            pygame.event.pump()
            time.sleep(0.01)
        time.sleep(0.2)
    button_steps = [("a", "A"), ("b", "B"), ("x", "X"), ("y", "Y"),
                    ("lb", "LB"), ("rb", "RB"), ("back", "BACK"), ("start", "START")]
    for key, name in button_steps:
        print("-> 按一下【%s】" % name)
        got = None
        while got is None:
            pygame.event.pump()
            for i in range(n_btn):
                if joy.get_button(i):
                    got = i
                    break
            time.sleep(0.01)
        buttons[key] = got
        print("   按钮 %d" % got)
        while any(joy.get_button(i) for i in range(n_btn)):
            pygame.event.pump()
            time.sleep(0.01)
        time.sleep(0.2)

    bridge.ax.update(axes)
    bridge.btn.update(buttons)
    bridge._save_map()
    print("\n校准完成。下次启动会自动读这份映射。")
    print("  轴:", bridge.ax)
    print("  键:", bridge.btn)

def main() -> None:
    parser = argparse.ArgumentParser(
        description="手柄桥接 + 画图上位机 (XInput 手柄 -> STM32 USART1 的 23 字节 DR16 扩展帧)")
    parser.add_argument("--port", default="COM12", help="串口号, 如 COM3 / COM5")
    parser.add_argument("--baud", type=int, default=115200,
                        help="波特率, 默认 115200（要跟 C 板 usart.c 里的一致）")
    parser.add_argument("--list", action="store_true", help="列出可用串口后退出")
    parser.add_argument("--print-data", action="store_true", help="打印即将发送的帧 + 最近一行回传")
    parser.add_argument("--print-period", type=float, default=0.1, help="打印间隔秒数，默认 0.1")
    parser.add_argument("--no-plot", action="store_true", help="不开画图窗口")
    parser.add_argument("--forward", default=None, metavar="PORT",
                        help="把回传行原样转发到另一个串口（接 serialplot 之类的应用）")
    parser.add_argument("--forward-baud", type=int, default=115200, help="转发串口波特率")
    parser.add_argument("--monitor-only", action="store_true",
                        help="只读手柄并打印，不打开串口、不发送任何帧")
    parser.add_argument("--calibrate", action="store_true",
                        help="交互式校准手柄映射，结果存 controller_map.json")
    parser.add_argument("--log", action="store_true",
                        help="把回传数据存成 CSV（logs/telemetry_时间戳.csv）")
    parser.add_argument("--log-dir", default="logs",
                        help="CSV 输出目录，默认脚本同级的 logs")
    args = parser.parse_args()

    if args.list:
        if list_ports is None:
            print("[!] 当前 pyserial 不含 list_ports，列不出串口", file=sys.stderr)
            return
        for p in list_ports.comports():
            print(p.device, "-", p.description)
        return

    if args.calibrate:
        # 校准只需要手柄，不碰串口。
        # strict=False：中位不可信是【预期】的（映射本来就是错的才来校准），
        # 绝不能在这里退出把校准入口自己挡死。
        bridge = DR16Bridge(port=args.port, baud=args.baud, monitor_only=True, strict=False)
        run_calibration(bridge)
        bridge._shutdown()
        return

    stamp = time.strftime("%Y%m%d_%H%M%S")
    base = args.log_dir
    if not os.path.isabs(base):
        base = os.path.join(os.path.dirname(os.path.abspath(__file__)), base)

    log_path = None
    if args.log:
        log_path = os.path.join(base, "telemetry_%s.csv" % stamp)
        print("[记录] 数据将写入 %s" % log_path)

    # #TRACE 环形缓冲无条件落盘：它是 yaw 振荡的波形证据，
    # 不该取决于有没有加 --log。
    # 只有【调试版】固件会发 #TRACE（比赛版不编译诊断 trace）。
    trace_path = os.path.join(base, "trace_%s.txt" % stamp)
    print("[记录] #TRACE 波形将写入 %s（仅调试版固件会产生内容）" % trace_path)

    bridge = DR16Bridge(port=args.port, baud=args.baud, print_data=args.print_data,
                        print_period=args.print_period, make_plot=not args.no_plot,
                        forward_port=args.forward, forward_baud=args.forward_baud,
                        monitor_only=args.monitor_only, log_path=log_path,
                        trace_path=trace_path)
    bridge.run()


if __name__ == "__main__":
    main()
