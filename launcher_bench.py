#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
发射机构台架版（Bench 固件）键鼠上位机

链路（与正常版相同的 COM5 / USART1 DR16 通道）：
    PC COM5 <-> C 板 USART1（PB7 收 / PA9 发），2000000 8N1。

发送协议（与固件 dvc_dr16.cpp 一致，23 字节）：
    0xAA 0x55 | 18 字节 DR16 载荷 | RB | RT | CRC8
    - RB   : 1 帧脉冲触发摩擦轮开关 toggle（固件要求先见 0 再见 1）
    - RT   : 240 = 按下；短按(<0.3s) 单发，按住(>=0.3s) 连发
    - Home : 1 触发主板复位（固件 Status_Control: HAL_NVIC_SystemReset）
    - Mouse_Z : int16 = 目标摩擦轮转速(rad/s) * 10，固件限幅 300~1000

接收遥测（台架固件经同一条 USART1 的 DR16 遥测通道回传，25ms 一行）：
    20 个空格分隔的数值，顺序与 BENCH_CHANNELS 一致：
    frL frR frLt frRt frLcmd frRcmd frLcur frRcur gear
    feed feedPlan feedAng shots ctrl jamFSM jamCount stat bench
    feedCmd feedCur

功能：
    - 键鼠控制：F 摩擦轮开关；左键/空格 单发/连发；滚轮/↑↓ 换挡；R 复位；Esc 退出
    - 实时 HUD：左轮、右轮各一张独立卡片（当前转速/目标/偏差 Δ、最近一发掉速与回弹、
      近 6s 每发掉速中位/最深/离散 σ/回弹中位与最大）；右侧为挡位与拨盘/发射卡片
    - 串口波形（两组，均左右分栏、同量程、左右轮不重叠）：
        上：摩擦轮偏差 Δ = 实际 - 目标（0 线以下=挤压掉速，以上=回弹）
        下：最近 16 发每发挤压柱图（左柱=掉速深度，右柱=回弹峰值，越齐越稳）
    - 自动 CSV 日志：logs/launcher_bench_YYYYmmdd_HHMMSS.csv

用法：
    python launcher_bench.py                       # COM5, 绘图 + 日志
    python launcher_bench.py --port COM6
    python launcher_bench.py --no-plot             # 不开窗口，只发心跳并打印数据
    python launcher_bench.py --no-log              # 不写 CSV
    python launcher_bench.py --selftest            # 协议/解析/渲染自测
"""

import os

os.environ.setdefault("PYGAME_HIDE_SUPPORT_PROMPT", "1")

import argparse
import csv
import math
import sys
import threading
import time
from collections import deque

import pygame
import serial

# ── 协议常量 ────────────────────────────────────────────────────────────────
ROCKER_CENTER = 1024
ROCKER_RANGE = 660
FRAME_LEN = 23

RT_LEVEL = 240
RB_PULSE_FRAMES = 4          # 50Hz 下发 4 帧 = 80ms，固件 1kHz 采样足够
HOME_PULSE_FRAMES = 3        # 复位帧
SEND_PERIOD = 0.020          # 50Hz

# 挡位：固件允许 300~1000 rad/s（台架实测转速上限约 1020 rad/s）
GEARS = (500, 600, 650, 700, 750, 800, 850, 900, 950, 1000)
# 默认 700：最新摩擦轮间距下 750 rad/s 弹速已超过 25 m/s（比赛必须避免）；
# 换挡功能保留，滚轮/↑↓ 仍可临时切到 750~1000 做台架测试。
DEFAULT_GEAR = 700
GEAR_MIN = 300.0
GEAR_MAX = 1000.0
# 比赛安全提示阈值：>=750 rad/s 在 HUD 上标黄警告。
RISK_GEAR_MIN = 750.0

TELEMETRY_HISTORY = 240      # 40Hz 下 6 秒
TELEMETRY_STALE_S = 0.5
UI_DEADMAN_S = 0.5           # 主循环卡住超过该时间自动松开扳机
# 与 params.yaml booster.friction_ready_tolerance 一致
READY_TOL = 0.05

# 每发挤压事件识别（界面用，与离线分析同口径）：
DIP_EVENT_TH = -10.0             # 偏差(|实际|-|目标|)低于该值算一次掉速；空载噪声约 ±2~3
REBOUND_WINDOW = 4               # 掉速结束后向后看 4 拍（100ms）找回弹峰值
EVENT_TARGET_STABLE_TOL = 2.0    # 事件窗口内目标变化超过该值就不算（排除升速/换挡斜坡）
MAX_BAR_EVENTS = 16              # 柱图显示最近多少发


def gear_risk(gear_rad_s: float) -> bool:
    """>=750 rad/s 在当前摩擦轮间距下弹速可能超过 25 m/s，比赛需避免。"""
    return gear_rad_s >= RISK_GEAR_MIN

# 遥测通道（与 main.cpp 台架遥测数组顺序一致）
BENCH_CHANNELS = (
    "frL", "frR", "frLt", "frRt", "frLcmd", "frRcmd",
    "frLcur", "frRcur", "gear", "feed", "feedPlan", "feedAng",
    "shots", "ctrl", "jamFSM", "jamCount", "stat", "bench",
    "feedCmd", "feedCur",
)

CTRL_NAMES = {0: "失能", 1: "停火", 2: "单发", 3: "连发"}
JAM_NAMES = {0: "正常", 1: "嫌疑", 2: "确认卡弹", 3: "回拨处理"}

# ── 配色 ────────────────────────────────────────────────────────────────────
COL_BG = (15, 19, 27)
COL_PANEL = (25, 31, 43)
COL_PANEL_HI = (33, 41, 56)
COL_BORDER = (52, 63, 82)
COL_GRID = (42, 50, 66)
COL_TEXT = (232, 238, 246)
COL_MUTED = (138, 153, 174)
COL_FAINT = (96, 110, 130)
COL_OK = (92, 224, 144)
COL_WARN = (255, 192, 88)
COL_BAD = (255, 108, 108)
COL_CYAN = (90, 200, 255)
COL_CYAN_DIM = (96, 150, 190)
COL_ORANGE = (255, 170, 90)
COL_ORANGE_DIM = (204, 140, 84)
COL_GREEN = (140, 240, 140)
COL_YELLOW = (240, 220, 110)
COL_PINK = (240, 130, 200)


# ── 协议编解码 ──────────────────────────────────────────────────────────────
def crc8_dji(data: bytes) -> int:
    """DJI 接收机 CRC8：poly=0xD5, init=0xFF。"""
    crc = 0xFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 0x80:
                crc = ((crc << 1) ^ 0xD5) & 0xFF
            else:
                crc = (crc << 1) & 0xFF
    return crc


def clamp_gear(gear_rad_s: float) -> float:
    if gear_rad_s < GEAR_MIN:
        return GEAR_MIN
    if gear_rad_s > GEAR_MAX:
        return GEAR_MAX
    return gear_rad_s


def encode_frame(gear_rad_s: float, home: int = 0, rb: int = 0,
                 rt: int = 0) -> bytes:
    """组 23 字节扩展帧。gear_rad_s 写入 Mouse_Z = gear*10。"""
    gear = clamp_gear(float(gear_rad_s))
    mouse_z = int(round(gear * 10.0))
    if mouse_z > 32767:
        mouse_z = 32767
    if mouse_z < -32768:
        mouse_z = -32768

    center = ROCKER_CENTER & 0x7FF
    raw48 = (center | (center << 11) | (center << 22) | (center << 33)
             | (((2 & 0x3) << 2 | (2 & 0x3)) << 44))
    payload = (raw48.to_bytes(6, "little")
               + (int(home) & 0xFFFF).to_bytes(2, "little")      # Home
               + (0).to_bytes(2, "little", signed=True)          # Gyroscope
               + mouse_z.to_bytes(2, "little", signed=True)      # Mouse_Z
               + bytes([0, 0])                                   # CW / CCW
               + (0).to_bytes(2, "little")                       # 键盘位图
               + center.to_bytes(2, "little"))                   # Yaw 通道
    extended = payload + bytes([1 if rb else 0, int(rt) & 0xFF])
    return b"\xAA\x55" + extended + bytes([crc8_dji(extended)])


# ── 键盘/鼠标发送状态 ────────────────────────────────────────────────────────
class TxState:
    """主线程写、串口线程按 50Hz 取帧。带 UI 死手开关。"""

    def __init__(self, gear: float = DEFAULT_GEAR, gears=GEARS):
        self.lock = threading.Lock()
        self.gears = tuple(gears)
        self.gear = clamp_gear(float(gear))
        if self.gear in self.gears:
            self.gear_index = self.gears.index(self.gear)
        else:
            self.gear_index = min(range(len(self.gears)),
                                  key=lambda i: abs(self.gears[i] - self.gear))
        self.rt_held = False
        self.rb_pulse = 0
        self.home_pulse = 0
        self.ui_tick = time.monotonic()
        self._frames_built = 0

    def keepalive(self) -> None:
        with self.lock:
            self.ui_tick = time.monotonic()

    def set_rt(self, held: bool) -> None:
        with self.lock:
            self.rt_held = bool(held)
            self.ui_tick = time.monotonic()

    def clear_rt(self) -> None:
        with self.lock:
            self.rt_held = False

    def reset_after_link(self) -> None:
        """串口刚连上/刚断开：丢弃挂起动作，第一帧固定发全 0。"""
        with self.lock:
            self.rt_held = False
            self.rb_pulse = 0
            self.home_pulse = 0
            self._frames_built = 0
            self.ui_tick = time.monotonic()

    def trigger_rb_pulse(self, frames: int = RB_PULSE_FRAMES) -> None:
        with self.lock:
            self.rb_pulse = max(self.rb_pulse, frames)

    def trigger_home_pulse(self, frames: int = HOME_PULSE_FRAMES) -> None:
        with self.lock:
            self.home_pulse = max(self.home_pulse, frames)

    def step_gear(self, delta: int) -> None:
        with self.lock:
            self.gear_index = max(0, min(len(self.gears) - 1,
                                         self.gear_index + delta))
            self.gear = clamp_gear(float(self.gears[self.gear_index]))

    def snapshot(self):
        with self.lock:
            return {
                "gear": self.gear,
                "gear_index": self.gear_index,
                "rt": self.rt_held,
                "rb_pulse": self.rb_pulse,
                "home_pulse": self.home_pulse,
                "rb": self.rb_pulse > 0,
                "home": self.home_pulse > 0,
            }

    def build_frame(self):
        now = time.monotonic()
        with self.lock:
            # 主循环卡住（拖窗口/系统卡顿）时自动松开扳机，避免一直连发。
            if self.rt_held and (now - self.ui_tick) > UI_DEADMAN_S:
                self.rt_held = False
            rb = 0
            if self.rb_pulse > 0 and self._frames_built > 0:
                # 固件按上升沿 toggle：连续保持 rb_pulse 帧高电平只算一次。
                # 连上后的第一帧强制发 0，保证固件先见到 RB=0（release_seen）。
                rb = 1
                self.rb_pulse -= 1
            self._frames_built += 1
            home = 0
            if self.home_pulse > 0:
                home = 1
                self.home_pulse -= 1
            rt = RT_LEVEL if self.rt_held else 0
            gear = self.gear
            snap = {"gear": gear, "rb": rb, "rt": rt, "home": home}
        return encode_frame(gear, home=home, rb=rb, rt=rt), snap


# ── 遥测解析与历史 ──────────────────────────────────────────────────────────
class BenchTelemetry:
    def __init__(self, history: int = TELEMETRY_HISTORY):
        self.history = history
        self.lock = threading.Lock()
        self.rx_bytes = 0
        self.rx_lines = 0
        self.good_rows = 0
        self.bad_lines = 0
        self.non_bench_lines = 0
        self.last_rx = 0.0
        self.last_raw = ""
        self._rx_buf = b""
        self._reset_series(BENCH_CHANNELS)

    def _reset_series(self, names):
        self.names = list(names)
        self.series = {n: deque(maxlen=self.history) for n in self.names}
        self.latest = {n: float("nan") for n in self.names}

    def feed_line(self, text: str):
        """解析一行空格分隔的 20 路遥测；有效时返回 (names, values, tokens)。"""
        text = text.strip()
        if not text:
            return None
        with self.lock:
            self.rx_lines += 1
            self.last_raw = text
            parts = text.split()
            if len(parts) != len(self.names):
                self.non_bench_lines += 1
                return None
            try:
                values = [float(p) for p in parts]
            except ValueError:
                self.bad_lines += 1
                return None
            for i, name in enumerate(self.names):
                self.latest[name] = values[i]
                self.series[name].append(values[i])
            self.good_rows += 1
            self.last_rx = time.perf_counter()
            return list(self.names), values, parts

    def feed_bytes(self, data: bytes, on_row=None):
        """串口线程调用：拼行、解析，有效行回调 on_row(names, values, tokens)。"""
        if not data:
            return
        with self.lock:
            self.rx_bytes += len(data)
            buf = self._rx_buf + data
            if len(buf) > 8192:
                buf = buf[-4096:]
        lines = buf.split(b"\n")
        self._rx_buf = lines[-1]
        for raw in lines[:-1]:
            text = raw.decode("ascii", errors="ignore").strip()
            if not text:
                continue
            row = self.feed_line(text)
            if row is not None and on_row is not None:
                on_row(*row)

    def note_reset(self):
        """串口重连时丢弃半行。"""
        with self.lock:
            self._rx_buf = b""

    def snapshot(self):
        with self.lock:
            return {
                "names": list(self.names),
                "latest": dict(self.latest),
                "series": {k: list(v) for k, v in self.series.items()},
                "rx_bytes": self.rx_bytes,
                "rx_lines": self.rx_lines,
                "good_rows": self.good_rows,
                "bad_lines": self.bad_lines,
                "non_bench_lines": self.non_bench_lines,
                "last_rx": self.last_rx,
                "last_raw": self.last_raw,
            }


# ── CSV 日志 ────────────────────────────────────────────────────────────────
class CsvLogger:
    def __init__(self, path):
        self.path = path
        self.lock = threading.Lock()
        self.writer = None
        self.file = None
        self.rows = 0
        self.skipped = 0
        self.columns = 0
        self.header = None
        if path:
            directory = os.path.dirname(os.path.abspath(path))
            if directory:
                os.makedirs(directory, exist_ok=True)
            self.file = open(path, "w", newline="", encoding="utf-8-sig")
            self.writer = csv.writer(self.file)

    def write(self, names, values, tokens, snap):
        if self.writer is None:
            return
        with self.lock:
            try:
                if self.header is None:
                    self.header = ["host_time"] + list(names) + [
                        "cmd_gear", "cmd_rt", "cmd_rb", "cmd_home"]
                    self.columns = len(self.header)
                    self.writer.writerow(self.header)
                    self.file.flush()
                if len(values) != len(names) or \
                        len(self.header) != len(values) + 5:
                    self.skipped += 1
                    return
                self.writer.writerow(
                    ["%.3f" % time.time()]
                    + [t.strip() for t in tokens]
                    + ["%.1f" % snap["gear"],
                       "1" if snap["rt"] else "0",
                       "1" if snap["rb"] else "0",
                       "1" if snap["home"] else "0"])
                self.file.flush()
                self.rows += 1
            except Exception:
                self.skipped += 1

    def close(self):
        if self.file is not None:
            try:
                self.file.close()
            except Exception:
                pass
            self.file = None
            self.writer = None


# ── 串口状态与后台线程 ──────────────────────────────────────────────────────
class LinkState:
    def __init__(self):
        self.lock = threading.Lock()
        self.connected = False
        self.error = ""
        self.connected_since = 0.0
        self.connect_count = 0

    def set_connected(self, ok: bool, error: str = ""):
        with self.lock:
            was = self.connected
            self.connected = bool(ok)
            self.error = error
            if ok and not was:
                self.connected_since = time.monotonic()
                self.connect_count += 1

    def snapshot(self):
        with self.lock:
            return {
                "connected": self.connected,
                "error": self.error,
                "connected_since": self.connected_since,
                "connect_count": self.connect_count,
            }


class SerialWorker(threading.Thread):
    """单线程读写：50Hz 发帧 + 持续收遥测；掉线每秒重连。"""

    def __init__(self, port, baud, tx: TxState, tel: BenchTelemetry,
                 logger: CsvLogger, link: LinkState):
        super().__init__(daemon=True)
        self.port = port
        self.baud = baud
        self.tx = tx
        self.tel = tel
        self.logger = logger
        self.link = link
        self._stop = threading.Event()
        self._ser = None

    def stop(self):
        self._stop.set()

    def _close_ser(self, error=None):
        if self._ser is not None:
            try:
                self._ser.close()
            except Exception:
                pass
            self._ser = None
        self.tx.reset_after_link()
        if error is not None:
            self.link.set_connected(False, str(error))

    def _open_ser(self):
        ser = serial.Serial(port=self.port, baudrate=self.baud,
                            timeout=0, write_timeout=0.05)
        # 打开串口时把 DTR/RTS 拉低，避免 USB-UART 上电拉复位 MCU
        try:
            ser.setDTR(False)
            ser.setRTS(False)
        except Exception:
            pass
        return ser

    def run(self):
        last_attempt = -10.0
        next_tx = time.perf_counter()
        while not self._stop.is_set():
            if self._ser is None:
                now = time.monotonic()
                if now - last_attempt >= 1.0:
                    last_attempt = now
                    try:
                        self._ser = self._open_ser()
                    except Exception as e:
                        self.link.set_connected(False, str(e))
                        self.tx.clear_rt()
                        time.sleep(0.05)
                        continue
                    self.tel.note_reset()
                    self.tx.reset_after_link()
                    self.link.set_connected(True, "")
                    next_tx = time.perf_counter()
                else:
                    time.sleep(0.05)
                    continue

            try:
                waiting = self._ser.in_waiting
                if waiting > 0:
                    data = self._ser.read(waiting)
                    self.tel.feed_bytes(data, on_row=self._on_telemetry_row)
            except Exception as e:
                self._close_ser(e)
                continue

            now = time.perf_counter()
            if now >= next_tx:
                next_tx += SEND_PERIOD
                if next_tx < now:
                    next_tx = now + SEND_PERIOD
                frame, snap = self.tx.build_frame()
                try:
                    self._ser.write(frame)
                except Exception as e:
                    self._close_ser(e)
                    continue
            time.sleep(0.002)

        self._close_ser(None)

    def _on_telemetry_row(self, names, values, tokens):
        if self.logger is not None:
            self.logger.write(names, values, tokens, self.tx.snapshot())


# ── 界面 ────────────────────────────────────────────────────────────────────
def _pick_font(size: int, bold: bool = False):
    names = ("microsoftyahei", "msyh", "simhei", "simsun", "consolas")
    for name in names:
        path = pygame.font.match_font(name, bold=bold)
        if path:
            try:
                return pygame.font.Font(path, size)
            except Exception:
                continue
    return pygame.font.SysFont(None, size)


def _fmt(v, decimals=1, default="--"):
    if v is None:
        return default
    try:
        f = float(v)
    except (TypeError, ValueError):
        return default
    if math.isnan(f) or math.isinf(f):
        return default
    return ("%." + str(decimals) + "f") % f


def _fmt_signed(v, decimals=1, default="--"):
    if v is None:
        return default
    try:
        f = float(v)
    except (TypeError, ValueError):
        return default
    if math.isnan(f) or math.isinf(f):
        return default
    return ("%+." + str(decimals) + "f") % f


def friction_deviation(series, actual_key, target_key):
    """摩擦轮偏差序列 = |实际| - |目标|（负值 = 被子弹挤压掉速）。"""
    actual = series.get(actual_key) or []
    target = series.get(target_key) or []
    n = min(len(actual), len(target))
    if n == 0:
        return []
    out = []
    for a, t in zip(actual[-n:], target[-n:]):
        if math.isnan(a) or math.isnan(t):
            out.append(float("nan"))
        else:
            out.append(abs(a) - abs(t))
    return out


def deviation_stats(err_l, err_r):
    """统计窗口内最大掉速（偏差低于目标的幅度）与单轮峰峰值波动。"""
    both = [x for x in list(err_l) + list(err_r)
            if not (math.isnan(x) or math.isinf(x))]
    if not both:
        return None, None
    drop = max(0.0, -min(both))
    swings = []
    for seq in (err_l, err_r):
        good = [x for x in seq if not (math.isnan(x) or math.isinf(x))]
        if good:
            swings.append(max(good) - min(good))
    swing = max(swings) if swings else 0.0
    return drop, swing


def _finite(xs):
    out = []
    for x in xs:
        try:
            f = float(x)
        except (TypeError, ValueError):
            continue
        if not (math.isnan(f) or math.isinf(f)):
            out.append(f)
    return out


def _mean_finite(xs):
    good = _finite(xs)
    return sum(good) / len(good) if good else float("nan")


def _last_finite(xs):
    for x in reversed(list(xs)):
        try:
            f = float(x)
        except (TypeError, ValueError):
            continue
        if not (math.isnan(f) or math.isinf(f)):
            return f
    return float("nan")


def _median(xs):
    s = sorted(xs)
    n = len(s)
    if n == 0:
        return float("nan")
    mid = n // 2
    return s[mid] if n % 2 else 0.5 * (s[mid - 1] + s[mid])


def _tail(seq, n):
    seq = list(seq or [])
    if n <= 0:
        return []
    return seq[-n:] if len(seq) > n else seq


def split_dip_events(err, target=None, threshold=DIP_EVENT_TH,
                     rebound_window=REBOUND_WINDOW):
    """从偏差序列(|实际|-|目标|)拆出每次挤压事件 -> [(掉速深度, 回弹峰值), ...]。

    掉速深度 = 连续低于 threshold 的那段里谷底的绝对值（正数，rad/s）。
    回弹峰值 = 掉速结束后、下一发开始前（最多 rebound_window 拍）的最大偏差，
               还没恢复完/没有后续样本时为 nan。
    target 给定时排除目标在斜坡变化期间的假掉速（升速/换挡时实际转速落后于目标）。
    """
    err = list(err or [])
    n = len(err)
    tgt = None
    if target is not None and len(target) >= n and n > 0:
        tgt = list(target)[-n:]
    runs = []
    i = 0
    while i < n:
        v = err[i]
        if isinstance(v, (int, float)) and not math.isnan(v) and v < threshold:
            j = i
            while j + 1 < n:
                w = err[j + 1]
                if isinstance(w, (int, float)) and not math.isnan(w) and w < threshold:
                    j += 1
                else:
                    break
            k = min(range(i, j + 1), key=lambda idx: err[idx])
            runs.append((i, j, k))
            i = j + 1
        else:
            i += 1
    events = []
    for ri, (i, j, k) in enumerate(runs):
        if tgt is not None:
            lo = max(0, i - 1)
            hi = min(n, j + 2)
            tv = _finite(tgt[lo:hi])
            if tv and (max(tv) - min(tv) > EVENT_TARGET_STABLE_TOL):
                continue
            if abs(tgt[k]) < 100.0:
                continue
        depth = -err[k]
        rebound = float("nan")
        look_end = min(n, j + 1 + rebound_window)
        if ri + 1 < len(runs):
            look_end = min(look_end, runs[ri + 1][0])
        if look_end > j + 1:
            gap = _finite(err[j + 1:look_end])
            if gap:
                rebound = max(gap)
        events.append((depth, rebound))
    return events


def shot_stats(events):
    """每发统计：掉速中位/最深/离散 σ 与回弹中位/最大；events 为空返回 None。"""
    if not events:
        return None
    depths = [d for d, _ in events if d is not None and not math.isnan(d)]
    rebs = [r for _, r in events
            if r is not None and not (isinstance(r, float) and math.isnan(r))]
    if not depths:
        return None
    mean_d = sum(depths) / len(depths)
    var_d = sum((d - mean_d) ** 2 for d in depths) / len(depths)
    return {
        "n": len(depths),
        "dip_med": _median(depths),
        "dip_max": max(depths),
        "dip_min": min(depths),
        "dip_std": math.sqrt(var_d),
        "reb_n": len(rebs),
        "reb_med": _median(rebs) if rebs else float("nan"),
        "reb_max": max(rebs) if rebs else float("nan"),
    }


def _text_preview(text, limit=40):
    s = str(text).replace("\r", "\\r").replace("\n", "\\n")
    return s if len(s) <= limit else s[:limit] + "..."


class BenchUI:
    def __init__(self, width: int, height: int, port: str = "COM5",
                 baud: int = 2000000, gears=GEARS):
        self.w = int(width)
        self.h = int(height)
        self.port = port
        self.baud = baud
        self.gears = tuple(gears)
        self.flash_msg = ""
        self.flash_until = 0.0
        self.f_title = _pick_font(20, bold=True)
        self.f_card_title = _pick_font(14)
        self.f_big = _pick_font(30, bold=True)
        self.f_huge = _pick_font(34, bold=True)
        self.f_val = _pick_font(21, bold=True)
        self.f_body = _pick_font(14)
        self.f_small = _pick_font(12)
        self.f_legend = _pick_font(13)
        self.f_badge = _pick_font(15, bold=True)
        self._shots_base = None

    # ---- 基础绘制工具 ----
    def _text(self, surf, text, x, y, font, color, anchor="topleft"):
        img = font.render(str(text), True, color)
        rect = img.get_rect(**{anchor: (int(x), int(y))})
        surf.blit(img, rect)
        return rect

    def _fit(self, text, font, max_w):
        text = str(text)
        if font.size(text)[0] <= max_w:
            return text
        suffix = "..."
        while text and font.size(text + suffix)[0] > max_w:
            text = text[:-1]
        return text + suffix

    def _panel(self, surf, rect):
        pygame.draw.rect(surf, COL_PANEL, rect, border_radius=10)
        pygame.draw.rect(surf, COL_BORDER, rect, width=1, border_radius=10)

    def flash(self, text, seconds=1.2):
        self.flash_msg = text
        self.flash_until = time.monotonic() + seconds

    def _pill(self, surf, text, right_x, center_y, bg, fg, font=None):
        font = font or self.f_small
        tw, th = font.size(text)
        pad_x, pad_y = 9, 4
        rect = pygame.Rect(int(right_x - tw - 2 * pad_x),
                           int(center_y - th / 2 - pad_y),
                           tw + 2 * pad_x, th + 2 * pad_y)
        pygame.draw.rect(surf, bg, rect, border_radius=9)
        self._text(surf, text, rect.centerx, rect.centery, font, fg,
                   anchor="center")
        return rect

    def _dot(self, surf, x, y, color, r=5):
        pygame.draw.circle(surf, color, (int(x), int(y)), r)

    def _rich_line(self, surf, x, y, parts, max_w=None):
        """顺序绘制不同字号/颜色的片段（midleft 对齐）；超宽时截断最后一段。"""
        parts = list(parts)
        if max_w is not None:
            total = sum(font.size(text)[0] for text, font, _color in parts)
            if total > max_w:
                fixed = sum(font.size(text)[0] for text, font, _color in parts[:-1])
                last_text, last_font, last_col = parts[-1]
                parts[-1] = (self._fit(last_text, last_font, max(0, max_w - fixed)),
                             last_font, last_col)
        cx = x
        last_rect = None
        for text, font, col in parts:
            last_rect = self._text(surf, text, cx, y, font, col, anchor="midleft")
            cx = last_rect.right
        return last_rect

    # ---- 主渲染 ----
    def render(self, surf, snap, link, tx, now: float,
               log_name: str = "", log_rows: int = 0):
        surf.fill(COL_BG)
        latest = snap["latest"]
        series = snap["series"]
        names = snap["names"]

        def v(name, default=float("nan")):
            return latest.get(name, default)

        age = None
        if snap["last_rx"] > 0:
            age = now - snap["last_rx"]
        telem_fresh = (age is not None and age <= TELEMETRY_STALE_S)
        bench_ok = (not math.isnan(v("bench"))) and abs(v("bench") - 1.0) < 0.5
        ctrl = int(v("ctrl", 0)) if not math.isnan(v("ctrl")) else -1
        jam_fsm = int(v("jamFSM", 0)) if not math.isnan(v("jamFSM")) else -1
        stat_valid = not math.isnan(v("stat"))
        stat = int(v("stat", 0)) if stat_valid else 0
        shots_total = int(v("shots", 0)) if not math.isnan(v("shots")) else 0

        # ── 顶栏 ──────────────────────────────────────────────────────────
        top_h = 44
        pygame.draw.rect(surf, (20, 25, 35), (0, 0, self.w, top_h))
        pygame.draw.line(surf, COL_BORDER, (0, top_h), (self.w, top_h))
        title_rect = self._text(surf, "发射机构台架 · 键鼠上位机", 14,
                                top_h / 2, self.f_title, COL_TEXT,
                                anchor="midleft")

        last_raw = snap.get("last_raw", "")
        if not link["connected"]:
            pill_text, pill_bg, pill_fg = "串口离线", (80, 34, 38), COL_BAD
            status = "串口未连接: " + (link["error"] or self.port)
            status_col = COL_BAD
        elif not telem_fresh:
            if snap["rx_lines"] == 0:
                pill_text, pill_bg, pill_fg = "等待遥测", (80, 62, 28), COL_WARN
                if snap["rx_bytes"] > 0:
                    status = "%s 收 %d 字节无完整行（波特率/串口?）" % (
                        self.port, snap["rx_bytes"])
                else:
                    status = "%s 已打开，等待台架固件遥测（板子在跑吗？）" % self.port
                status_col = COL_WARN
            elif snap["non_bench_lines"] > 5 and snap["good_rows"] == 0:
                pill_text, pill_bg, pill_fg = "固件不对", (80, 34, 38), COL_BAD
                status = "收到非台架数据: '%s'（应为 20 路空格分隔遥测，确认烧的 Bench 固件）" % (
                    _text_preview(last_raw, 32))
                status_col = COL_BAD
            else:
                pill_text, pill_bg, pill_fg = "遥测中断", (80, 62, 28), COL_WARN
                if snap["good_rows"] == 0 and snap["bad_lines"] > 0:
                    status = "收到 %d 行但解析失败(坏行 %d): '%s'" % (
                        snap["rx_lines"], snap["bad_lines"],
                        _text_preview(last_raw, 30))
                else:
                    status = "%s 已打开，遥测已停 %.1fs" % (
                        self.port, age if age is not None else 0.0)
                status_col = COL_WARN
        elif not bench_ok:
            pill_text, pill_bg, pill_fg = "固件不对", (80, 34, 38), COL_BAD
            status = "bench 标识异常(%s)，请确认烧录的是 Bench 固件" % _fmt(v("bench"), 0)
            status_col = COL_BAD
        else:
            pill_text, pill_bg, pill_fg = "在线", (26, 74, 52), COL_OK
            status = "%s @ %d · 40Hz 文本遥测" % (self.port, self.baud)
            status_col = COL_MUTED

        pill_rect = self._pill(surf, pill_text, self.w - 12, top_h / 2,
                               pill_bg, pill_fg, font=self.f_badge)
        status_x = title_rect.right + 16
        self._text(surf, self._fit(status, self.f_small,
                                   max(40, pill_rect.left - status_x - 12)),
                   status_x, top_h / 2, self.f_small, status_col,
                   anchor="midleft")

        # ── 派生量：左右轮偏差序列、每发挤压事件（掉速/回弹）与统计 ──────
        # 偏差 = |实际| - |目标|：负值就是被子弹挤压时的掉速，正值是恢复回弹。
        err_l = friction_deviation(series, "frL", "frLt")
        err_r = friction_deviation(series, "frR", "frRt")
        events_l = split_dip_events(err_l, _tail(series.get("frLt"), len(err_l)))
        events_r = split_dip_events(err_r, _tail(series.get("frRt"), len(err_r)))
        st_l = shot_stats(events_l)
        st_r = shot_stats(events_r)
        mean_l = _mean_finite(err_l)
        mean_r = _mean_finite(err_r)

        # ── HUD 区：左轮 | 右轮 | 挡位 + 拨盘/发射 侧栏 ──────────────────
        margin = 12
        gap = 10
        hud_y = 52
        hud_h = 168
        sidebar_w = 204
        wheel_w = (self.w - 2 * margin - sidebar_w - 2 * gap) // 2
        left_rect = pygame.Rect(margin, hud_y, wheel_w, hud_h)
        right_rect = pygame.Rect(left_rect.right + gap, hud_y, wheel_w, hud_h)
        side_x = right_rect.right + gap
        side_w = self.w - margin - side_x
        gear_rect = pygame.Rect(side_x, hud_y, side_w, 60)
        feed_rect = pygame.Rect(side_x, gear_rect.bottom + 6, side_w,
                                hud_y + hud_h - gear_rect.bottom - 6)

        self._render_wheel_card(surf, left_rect, "左轮", COL_CYAN, v("frL"),
                                v("frLt"), err_l, events_l, st_l, mean_l,
                                telem_fresh, ctrl, stat, stat_valid, 4)
        self._render_wheel_card(surf, right_rect, "右轮", COL_ORANGE, v("frR"),
                                v("frRt"), err_r, events_r, st_r, mean_r,
                                telem_fresh, ctrl, stat, stat_valid, 5)
        self._render_gear_card(surf, gear_rect, tx)
        self._render_feeder_card(surf, feed_rect, v, ctrl, jam_fsm, shots_total)

        # ── 波形区：上=偏差波形，下=每发挤压柱图（均左右分栏、同量程）────
        footer_h = 44
        plots_y = hud_y + hud_h + 8
        plots_bottom = self.h - footer_h - 6
        band_gap = 8
        avail = max(180, plots_bottom - plots_y - band_gap)
        band1 = int(avail * 0.56)
        band2 = avail - band1
        y = plots_y
        self._render_split_plot(
            surf, pygame.Rect(margin, y, self.w - 2 * margin, band1),
            "摩擦轮偏差 Δ = 实际 - 目标 (rad/s) · 0 线以下=挤压掉速，以上=回弹 · 左右分栏同量程",
            [("左轮  当前 Δ %s" % _fmt_signed(_last_finite(err_l), 1), COL_CYAN,
              [("errL", COL_CYAN, "", None)]),
             ("右轮  当前 Δ %s" % _fmt_signed(_last_finite(err_r), 1), COL_ORANGE,
              [("errR", COL_ORANGE, "", None)])],
            {"errL": err_l, "errR": err_r}, names, min_sym=20.0, step=10.0)
        y += band1 + band_gap
        self._render_split_bars_plot(
            surf, pygame.Rect(margin, y, self.w - 2 * margin, band2),
            "每发挤压对比（最近 %d 发，rad/s）· 左柱=掉速深度，右柱=回弹峰值 · 左右分栏同量程，柱子越齐越稳" % MAX_BAR_EVENTS,
            [("左轮", COL_CYAN, events_l), ("右轮", COL_ORANGE, events_r)])

        # ── 底栏 ──────────────────────────────────────────────────────────
        foot_y = self.h - footer_h
        pygame.draw.rect(surf, (20, 25, 35), (0, foot_y, self.w, footer_h))
        pygame.draw.line(surf, COL_BORDER, (0, foot_y), (self.w, foot_y))
        hints = ("F 摩擦轮开关  |  左键/空格 发射：短按单发 / 按住≥0.3s 连发  |  "
                 "滚轮/↑↓ 换挡  |  R 复位主板  |  Esc 退出")
        self._text(surf, self._fit(hints, self.f_body, self.w - 24),
                   12, foot_y + 13, self.f_body, COL_TEXT, anchor="midleft")
        sx = 12
        sy = foot_y + 32
        for label, bit in (("拨盘", 0), ("左摩擦", 1), ("右摩擦", 2), ("键鼠", 3)):
            ok = bool((stat >> bit) & 1) if stat_valid else False
            col = COL_OK if (stat_valid and ok) else (COL_BAD if stat_valid else COL_FAINT)
            self._dot(surf, sx + 4, sy, col, r=4)
            r = self._text(surf, label, sx + 12, sy, self.f_small,
                           COL_TEXT if (stat_valid and ok) else COL_MUTED,
                           anchor="midleft")
            sx = r.right + 10
        fault = stat_valid and (((stat >> 4) & 1) or ((stat >> 5) & 1))
        if not stat_valid:
            fault_text = "--"
        elif ((stat >> 4) & 1) and ((stat >> 5) & 1):
            fault_text = "左+右"
        elif (stat >> 4) & 1:
            fault_text = "左"
        elif (stat >> 5) & 1:
            fault_text = "右"
        else:
            fault_text = "无"
        r = self._text(surf, "ESC故障: " + fault_text, sx, sy, self.f_small,
                       COL_BAD if fault else COL_MUTED, anchor="midleft")
        sx = r.right + 10
        t_text = "未收到" if age is None else "%.0f ms" % (age * 1000.0)
        bench_text = "1" if bench_ok else ("异常" if telem_fresh else "--")
        info = "· 遥测 %s · bench %s · 收 %d B / %d 行 (有效 %d · 坏 %d · 异 %d) · 日志: %s (%d 行)" % (
            t_text, bench_text, snap["rx_bytes"], snap["rx_lines"],
            snap["good_rows"], snap["bad_lines"], snap["non_bench_lines"],
            log_name or "未开启", log_rows)
        self._text(surf, self._fit(info, self.f_small, max(40, self.w - 12 - sx)),
                   sx, sy, self.f_small, COL_MUTED, anchor="midleft")
        if self.flash_msg and time.monotonic() < self.flash_until:
            self._pill(surf, self.flash_msg, self.w - 12, foot_y - 22,
                       (80, 62, 28), COL_TEXT, font=self.f_body)

    # ---- 卡片：单侧摩擦轮（左右轮用同一套版式，方便逐项对读）----
    def _render_wheel_card(self, surf, rect, label, wheel_color, actual, target,
                           err, events, st, mean_dev, telem_fresh, ctrl,
                           stat, stat_valid, fault_bit):
        self._panel(surf, rect)
        x0 = rect.x + 12
        right = rect.right - 12

        # 标题 + 状态徽标（遥测不新鲜时整卡主色变暗，避免把旧数据当成实时值）
        main_col = wheel_color if telem_fresh else COL_FAINT
        self._dot(surf, x0 + 4, rect.y + 18, main_col, r=5)
        r_title = self._text(surf, label, x0 + 14, rect.y + 18, self.f_badge,
                             main_col, anchor="midleft")
        self._text(surf, "rad/s", r_title.right + 8, rect.y + 19, self.f_small,
                   COL_FAINT, anchor="midleft")

        fault = stat_valid and bool((stat >> fault_bit) & 1)
        ready = False
        if not (math.isnan(actual) or math.isnan(target)) and abs(target) > 1.0:
            in_band = abs(abs(actual) - abs(target)) <= abs(target) * READY_TOL
            ready = in_band and (actual > 0 if label == "左轮" else actual < 0)
        if fault:
            pill_text, pill_bg, pill_fg = "ESC故障", (80, 34, 38), COL_BAD
        elif not telem_fresh:
            pill_text, pill_bg, pill_fg = "无数据", (54, 60, 74), COL_MUTED
        elif ctrl == 0:
            pill_text, pill_bg, pill_fg = "按 F 使能", (80, 62, 28), COL_WARN
        elif ctrl == 3:
            pill_text, pill_bg, pill_fg = "连发", (26, 74, 52), COL_OK
        elif ctrl == 2:
            pill_text, pill_bg, pill_fg = "单发", (66, 62, 26), COL_YELLOW
        elif ready:
            pill_text, pill_bg, pill_fg = "就绪", (26, 74, 52), COL_OK
        elif ctrl == 1:
            pill_text, pill_bg, pill_fg = "未就绪", (80, 62, 28), COL_WARN
        else:
            pill_text, pill_bg, pill_fg = "失能", (54, 60, 74), COL_MUTED
        self._pill(surf, pill_text, rect.right - 10, rect.y + 18, pill_bg, pill_fg,
                   font=self.f_badge)

        # 当前转速（大号）+ 目标 + 当前偏差
        self._text(surf, _fmt(abs(actual) if not math.isnan(actual) else None, 1),
                   x0, rect.y + 53, self.f_huge, main_col, anchor="midleft")
        self._text(surf, "目标 " + _fmt(abs(target) if not math.isnan(target) else None, 1),
                   right, rect.y + 38, self.f_small, COL_MUTED, anchor="midright")
        dev_now = (abs(actual) - abs(target)) \
            if not (math.isnan(actual) or math.isnan(target)) else float("nan")
        if math.isnan(dev_now):
            dev_col = COL_FAINT
        elif dev_now < -3.0:
            dev_col = COL_ORANGE
        elif dev_now > 3.0:
            dev_col = COL_YELLOW
        else:
            dev_col = COL_OK
        self._text(surf, "Δ " + _fmt_signed(dev_now, 1), right, rect.y + 62,
                   self.f_val, dev_col, anchor="midright")

        pygame.draw.line(surf, COL_GRID, (x0, rect.y + 85), (right, rect.y + 85), 1)

        # 最近一发：掉速深度 / 回弹峰值
        last_dip = events[-1][0] if events else None
        last_reb = events[-1][1] if events else None
        has_reb = last_reb is not None and not (isinstance(last_reb, float) and math.isnan(last_reb))
        dip_txt = _fmt_signed(-last_dip, 1) if last_dip is not None else "--"
        reb_txt = _fmt_signed(last_reb, 1) if has_reb else ("…" if events else "--")
        self._rich_line(surf, x0, rect.y + 105, [
            ("最近一发 ", self.f_small, COL_MUTED),
            ("掉速 ", self.f_small, COL_MUTED),
            (dip_txt, self.f_val, COL_ORANGE if last_dip is not None else COL_FAINT),
            (" rad/s  ", self.f_small, COL_FAINT),
            ("回弹 ", self.f_small, COL_MUTED),
            (reb_txt, self.f_val, COL_PINK if has_reb else COL_FAINT),
            (" rad/s", self.f_small, COL_FAINT)], max_w=right - x0)

        # 近 6s 每发统计
        mean_txt = _fmt_signed(mean_dev, 1)
        if st is None:
            if not telem_fresh or math.isnan(actual):
                line1 = "等待遥测数据"
                line2 = "回弹 -- · 平均偏差 --"
            else:
                line1 = "近6s 未见发射掉速（空载/空发无挤压）"
                line2 = "回弹 -- · 平均偏差 %s" % mean_txt
        else:
            line1 = "近6s 检出 %d 发 · 掉速 中位 %s 最深 %s σ %s" % (
                st["n"], _fmt_signed(-st["dip_med"], 1),
                _fmt_signed(-st["dip_max"], 1), _fmt(st["dip_std"], 1))
            if st["reb_n"] > 0:
                line2 = "回弹 中位 %s 最大 %s · 平均偏差 %s" % (
                    _fmt_signed(st["reb_med"], 1), _fmt_signed(st["reb_max"], 1),
                    mean_txt)
            else:
                line2 = "回弹 -- · 平均偏差 %s" % mean_txt
        self._text(surf, self._fit(line1, self.f_small, right - x0), x0,
                   rect.y + 133, self.f_small, COL_MUTED, anchor="midleft")
        self._text(surf, self._fit(line2, self.f_small, right - x0), x0,
                   rect.y + 151, self.f_small, COL_MUTED, anchor="midleft")

    # ---- 卡片：挡位 ----
    def _render_gear_card(self, surf, rect, tx):
        self._panel(surf, rect)
        x0 = rect.x + 12
        right = rect.right - 12
        snap = tx.snapshot()
        gear = snap["gear"]
        idx = snap["gear_index"]
        risk = gear_risk(gear)
        self._text(surf, "挡位", x0, rect.y + 14, self.f_small, COL_MUTED,
                   anchor="midleft")
        if risk:
            self._text(surf, "≥750慎用", right, rect.y + 14, self.f_small,
                       COL_WARN, anchor="midright")
        self._text(surf, "%.0f" % gear, x0, rect.y + 38, self.f_big,
                   COL_WARN if risk else COL_YELLOW, anchor="midleft")
        self._text(surf, "rad/s", right, rect.y + 33, self.f_small, COL_MUTED,
                   anchor="midright")
        self._text(surf, "第 %d / %d 挡" % (idx + 1, len(self.gears)), right,
                   rect.y + 48, self.f_small, COL_TEXT, anchor="midright")

    # ---- 卡片：拨盘 / 发射 ----
    def _render_feeder_card(self, surf, rect, v, ctrl, jam_fsm, shots_total):
        self._panel(surf, rect)
        x0 = rect.x + 12
        right = rect.right - 12
        self._text(surf, "拨盘 / 发射", x0, rect.y + 15, self.f_small, COL_MUTED,
                   anchor="midleft")

        ctrl_map = {
            0: ("失能", (80, 34, 38), COL_BAD),
            1: ("停火", (30, 58, 76), COL_CYAN),
            2: ("单发", (66, 62, 26), COL_YELLOW),
            3: ("连发", (26, 74, 52), COL_OK),
        }
        c_name, c_bg, c_fg = ctrl_map.get(ctrl, ("--", (54, 60, 74), COL_MUTED))
        self._pill(surf, c_name, right + 4, rect.y + 15, c_bg, c_fg, font=self.f_small)

        feed = v("feed")
        feed_plan = v("feedPlan")
        rate_scale = 8.0 / (2.0 * math.pi)
        rate_feed = abs(feed) * rate_scale if not math.isnan(feed) else float("nan")
        rate_plan = abs(feed_plan) * rate_scale if not math.isnan(feed_plan) else float("nan")
        self._rich_line(surf, x0, rect.y + 40, [
            ("射速 ", self.f_small, COL_MUTED),
            (_fmt(rate_feed, 1), self.f_badge, COL_GREEN),
            (" / " + _fmt(rate_plan, 1), self.f_body, COL_MUTED),
            (" 发/s", self.f_small, COL_MUTED)], max_w=right - x0)
        self._text(surf, self._fit("拨盘 %s / %s rad/s" % (_fmt(feed, 2), _fmt(feed_plan, 2)),
                                   self.f_small, right - x0),
                   x0, rect.y + 58, self.f_small, COL_MUTED, anchor="midleft")

        if self._shots_base is None and not math.isnan(v("shots")):
            self._shots_base = shots_total
        if self._shots_base is None:
            session = 0
        elif shots_total < self._shots_base:
            self._shots_base = shots_total  # MCU 复位后累计归零，重设基线
            session = 0
        else:
            session = shots_total - self._shots_base
        self._text(surf, "本次 %d · 累计 %d" % (session, shots_total),
                   x0, rect.y + 75, self.f_small, COL_MUTED, anchor="midleft")

        feed_cur = v("feedCur")
        cur_text = "电流 %s A" % _fmt(None if math.isnan(feed_cur) else feed_cur / 1000.0, 2)
        jam_name = JAM_NAMES.get(jam_fsm, "--")
        jam_count = int(v("jamCount", 0)) if not math.isnan(v("jamCount")) else 0
        jam_col = COL_OK if jam_fsm == 0 else (
            COL_WARN if jam_fsm == 1 else (COL_BAD if jam_fsm > 1 else COL_MUTED))
        self._text(surf, cur_text, x0, rect.y + 92, self.f_small, COL_MUTED,
                   anchor="midleft")
        self._text(surf, "卡弹 %s(%d)" % (jam_name, jam_count), right,
                   rect.y + 92, self.f_small, jam_col, anchor="midright")

    # ---- 波形面板 ----
    @staticmethod
    def _plot_range(entries, series, fixed_range=None, min_sym=None, step=None):
        """计算纵轴范围：固定范围，或按所有曲线最大幅值对称取整。"""
        if fixed_range is not None:
            vmin, vmax = fixed_range
        else:
            peak = 0.0
            for key, _color, _label, transform in entries:
                data = series.get(key)
                if not data:
                    continue
                for val in data:
                    if transform is not None:
                        val = transform(val)
                    if not math.isnan(val) and abs(val) > peak:
                        peak = abs(val)
            base = min_sym if min_sym is not None else 1.0
            st = step if step is not None else 1.0
            mag = max(base, math.ceil(peak / st) * st)
            vmin, vmax = -mag, mag
        if vmax <= vmin:
            vmax = vmin + 1.0
        return vmin, vmax

    def _draw_grid(self, surf, left, right, top, bottom, vmin, vmax):
        """画网格/刻度/0 线，返回 0 线 y 坐标（不在范围里则 None）。"""
        grid_n = 4
        for k in range(grid_n + 1):
            t = k / float(grid_n)
            yy = int(bottom - (bottom - top) * t)
            col = COL_BORDER if (k == 0 or k == grid_n) else COL_GRID
            pygame.draw.line(surf, col, (left, yy), (right, yy), 1)
            val = vmin + (vmax - vmin) * t
            if abs(val) < 0.05:
                label = "0"
            elif vmin < -1e-6:
                label = "%+.0f" % val
            else:
                label = "%.0f" % val
            self._text(surf, label, left - 6, yy, self.f_small, COL_FAINT,
                       anchor="midright")
        if vmin < 0.0 < vmax:
            zero_y = int(bottom - (0.0 - vmin) / (vmax - vmin) * (bottom - top))
            pygame.draw.line(surf, (84, 102, 132), (left, zero_y),
                             (right, zero_y), 1)
            return zero_y
        return None

    def _draw_plot_area(self, surf, left, right, top, bottom, entries, series,
                        vmin, vmax):
        """在指定矩形内画网格/刻度/0 线与曲线（不含面板与标题）。"""
        self._draw_grid(surf, left, right, top, bottom, vmin, vmax)

        has_data = any(series.get(key) for key, _c, _l, _t in entries)
        if not has_data:
            self._text(surf, "等待遥测数据", (left + right) // 2,
                       (top + bottom) // 2, self.f_body, COL_MUTED,
                       anchor="center")
            return

        # 画曲线（倒序绘制，让图例靠前的实际值压在最上面）
        x_min = left
        x_max = right - 1
        span = max(1, TELEMETRY_HISTORY - 1)
        for key, color, _label, transform in reversed(entries):
            data = series.get(key)
            if not data:
                continue
            offset = TELEMETRY_HISTORY - len(data)
            pts = []
            for i, val in enumerate(data):
                if transform is not None:
                    val = transform(val)
                if math.isnan(val) or math.isinf(val):
                    if len(pts) >= 2:
                        pygame.draw.lines(surf, color, False, pts, 2)
                    pts = []
                    continue
                if val < vmin:
                    val = vmin
                elif val > vmax:
                    val = vmax
                px = x_min + (offset + i) * (x_max - x_min) / float(span)
                py = bottom - (val - vmin) / (vmax - vmin) * (bottom - top)
                pts.append((int(px), int(py)))
            if len(pts) >= 2:
                pygame.draw.lines(surf, color, False, pts, 2)
            elif len(pts) == 1:
                pygame.draw.circle(surf, color, pts[0], 2)

    def _render_split_plot(self, surf, rect, title, groups, series, names=None,
                           fixed_range=None, min_sym=None, step=None):
        """左右分栏波形：左轮画在左半边、右轮画在右半边，共用纵轴量程。

        groups: [(子标题, 子标题颜色, entries), ...]；entries 的 label 为空时不画图例。
        """
        self._panel(surf, rect)
        x0 = rect.x + 12
        self._text(surf, self._fit(title, self.f_legend, rect.width - 24), x0,
                   rect.y + 8, self.f_legend, COL_TEXT)

        all_entries = []
        for _subtitle, _sub_color, entries in groups:
            all_entries.extend(entries)
        vmin, vmax = self._plot_range(all_entries, series, fixed_range,
                                      min_sym, step)

        gap_x = 26
        total_w = rect.width - 24
        half_w = (total_w - gap_x) // 2
        if half_w < 120:
            return
        top = rect.y + 52
        bottom = rect.bottom - 8
        if bottom - top < 30:
            return

        mid_x = x0 + half_w + gap_x // 2
        pygame.draw.line(surf, COL_BORDER, (mid_x, rect.y + 8),
                         (mid_x, rect.bottom - 8), 1)

        sub_y = rect.y + 34
        for gi, (subtitle, sub_color, entries) in enumerate(groups):
            hx = x0 + gi * (half_w + gap_x)
            r = self._text(surf, self._fit(subtitle, self.f_legend, half_w - 4),
                           hx, sub_y, self.f_legend, sub_color, anchor="midleft")
            lx = r.right + 14
            for key, color, label, _transform in entries:
                if not label:
                    continue
                need = 18 + self.f_legend.size(label)[0] + 14
                if lx + need > hx + half_w - 4:
                    break
                pygame.draw.line(surf, color, (lx, sub_y), (lx + 14, sub_y), 3)
                r = self._text(surf, label, lx + 18, sub_y, self.f_legend,
                               COL_MUTED, anchor="midleft")
                lx = r.right + 14
            left = hx + 46
            right = hx + half_w - 4
            if right - left >= 80:
                self._draw_plot_area(surf, left, right, top, bottom, entries,
                                     series, vmin, vmax)

    def _render_split_bars_plot(self, surf, rect, title, groups):
        """每发挤压柱图：每次事件一组柱，向下=掉速深度，向上=回弹峰值；左右分栏同量程。

        groups: [(子标题, 颜色, events), ...]，events=[(掉速深度, 回弹峰值或 nan), ...]。
        """
        self._panel(surf, rect)
        x0 = rect.x + 12
        self._text(surf, self._fit(title, self.f_legend, rect.width - 24), x0,
                   rect.y + 8, self.f_legend, COL_TEXT)

        peak = 0.0
        for _sub, _col, events in groups:
            for dip, reb in events:
                if dip is not None:
                    peak = max(peak, dip)
                if reb is not None and not (isinstance(reb, float) and math.isnan(reb)):
                    peak = max(peak, reb)
        mag = max(40.0, math.ceil(peak / 10.0) * 10.0)
        vmin, vmax = -mag, mag

        gap_x = 26
        total_w = rect.width - 24
        half_w = (total_w - gap_x) // 2
        if half_w < 120:
            return
        top = rect.y + 52
        bottom = rect.bottom - 8
        if bottom - top < 30:
            return

        mid_x = x0 + half_w + gap_x // 2
        pygame.draw.line(surf, COL_BORDER, (mid_x, rect.y + 8),
                         (mid_x, rect.bottom - 8), 1)

        sub_y = rect.y + 34
        for gi, (subtitle, col, events) in enumerate(groups):
            hx = x0 + gi * (half_w + gap_x)
            r = self._text(surf, subtitle, hx, sub_y, self.f_legend, col,
                           anchor="midleft")
            lx = r.right + 14
            # 图例：左柱=掉速（轮色），右柱=回弹（粉）
            pygame.draw.rect(surf, col, (lx, sub_y - 3, 8, 6))
            r = self._text(surf, "掉速", lx + 12, sub_y, self.f_small, COL_MUTED,
                           anchor="midleft")
            lx = r.right + 12
            pygame.draw.rect(surf, COL_PINK, (lx, sub_y - 3, 8, 6))
            r = self._text(surf, "回弹", lx + 12, sub_y, self.f_small, COL_MUTED,
                           anchor="midleft")
            lx = r.right + 12
            self._text(surf, "最近 %d 发" % min(len(events), MAX_BAR_EVENTS),
                       lx, sub_y, self.f_small, COL_FAINT, anchor="midleft")

            left = hx + 46
            right = hx + half_w - 4
            if right - left < 80:
                continue
            zero_y = self._draw_grid(surf, left, right, top, bottom, vmin, vmax)
            if zero_y is None:
                continue
            if not events:
                self._text(surf, "等待发射数据", (left + right) // 2,
                           (top + bottom) // 2, self.f_body, COL_MUTED,
                           anchor="center")
                continue
            self._draw_bar_events(surf, left, right, top, bottom, vmin, vmax,
                                  zero_y, events[-MAX_BAR_EVENTS:], col)

    def _draw_bar_events(self, surf, left, right, top, bottom, vmin, vmax,
                         zero_y, events, wheel_col):
        """每发一组柱：左柱向下（-掉速深度，轮色），右柱向上（+回弹峰值，粉）。"""
        slots = MAX_BAR_EVENTS
        slot_w = (right - left) / float(slots)
        bar_w = max(4, min(10, int(slot_w * 0.34)))
        start = slots - len(events)

        def y_of(val):
            val = max(vmin, min(vmax, val))
            return int(bottom - (val - vmin) / (vmax - vmin) * (bottom - top))

        for k, (dip, reb) in enumerate(events):
            cx = int(left + (start + k + 0.5) * slot_w)
            if dip is not None and dip > 0.0:
                y = y_of(-dip)
                pygame.draw.rect(surf, wheel_col,
                                 (cx - bar_w - 1, zero_y, bar_w, max(1, y - zero_y)),
                                 border_radius=2)
            if reb is not None and not (isinstance(reb, float) and math.isnan(reb)) and reb > 0.0:
                y = y_of(reb)
                pygame.draw.rect(surf, COL_PINK,
                                 (cx + 1, y, bar_w, max(1, zero_y - y)),
                                 border_radius=2)

    def _render_plot(self, surf, rect, title, entries, series, names,
                     fixed_range=None, min_sym=None, step=None):
        """通用单栏曲线面板（保留给后续扩展；当前界面用左右分栏版本）。"""
        self._panel(surf, rect)
        x0 = rect.x + 12
        y0 = rect.y + 8
        self._text(surf, title, x0, y0, self.f_legend, COL_TEXT)
        lx = x0 + self.f_legend.size(title)[0] + 22
        for key, color, label, _transform in entries:
            need = 18 + self.f_legend.size(label)[0] + 14
            if lx + need > rect.right - 12:
                break
            pygame.draw.line(surf, color, (lx, y0 + 8), (lx + 14, y0 + 8), 3)
            r = self._text(surf, label, lx + 18, y0 + 8, self.f_legend,
                           COL_MUTED, anchor="midleft")
            lx = r.right + 14
        left = rect.x + 58
        right = rect.right - 12
        top = rect.y + 34
        bottom = rect.bottom - 8
        if right - left < 80 or bottom - top < 34:
            return
        vmin, vmax = self._plot_range(entries, series, fixed_range, min_sym, step)
        self._draw_plot_area(surf, left, right, top, bottom, entries, series,
                             vmin, vmax)
# ── 运行入口 ────────────────────────────────────────────────────────────────
def _print_port_info(port):
    """启动时列出可用串口，选错口/驱动没装一眼能看出来。"""
    try:
        from serial.tools import list_ports
        ports = list(list_ports.comports())
    except Exception:
        ports = []
    if not ports:
        print("[!] 没发现可用串口")
        return
    desc = []
    found = None
    for p in ports:
        text = ("%s %s" % (p.device, p.description or "")).strip()
        desc.append(text)
        if str(p.device).upper() == str(port).upper():
            found = text
    print("[+] 可用串口: " + " | ".join(desc))
    if found:
        print("[+] 目标串口 %s: %s" % (port, found))
    else:
        print("[!] 目标串口 %s 不在列表里（--port 改一下？）" % port)


def _default_log_path(log_dir=None, stamp=None):
    if log_dir is None:
        log_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)), "logs")
    os.makedirs(log_dir, exist_ok=True)
    stamp = stamp or time.strftime("%Y%m%d_%H%M%S")
    return os.path.join(log_dir, "launcher_bench_%s.csv" % stamp)


def _window_size():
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
    return (max(1000, min(1180, dw - 60)),
            max(680, min(760, dh - 100)))


def run_gui(args, tx, tel, logger, link):
    pygame.init()
    w, h = _window_size()
    screen = pygame.display.set_mode((w, h))
    try:
        # 关掉文本输入 / IME 组合，避免中文输入法吞掉 F、空格等按键
        pygame.key.stop_text_input()
    except Exception:
        pass
    pygame.display.set_caption("发射机构台架 · 键鼠上位机 (%s)" % args.port)
    clock = pygame.time.Clock()
    ui = BenchUI(w, h, args.port, args.baud, tx.gears)
    log_name = os.path.basename(logger.path) if logger and logger.path else ""

    worker = SerialWorker(args.port, args.baud, tx, tel, logger, link)
    worker.start()

    if hasattr(pygame, "WINDOWFOCUSLOST"):
        focus_lost = pygame.WINDOWFOCUSLOST
    else:
        focus_lost = -1
    if hasattr(pygame, "WINDOWFOCUSGAINED"):
        focus_gained = pygame.WINDOWFOCUSGAINED
    else:
        focus_gained = -1

    def _warn_if_disabled():
        c = tel.snapshot()["latest"].get("ctrl", float("nan"))
        if not math.isnan(c) and int(c) == 0:
            ui.flash("当前失能：先按 F 使能摩擦轮")

    running = True
    try:
        while running:
            tx.keepalive()
            for event in pygame.event.get():
                if event.type == pygame.QUIT:
                    running = False
                elif event.type == focus_lost:
                    tx.set_rt(False)
                elif event.type == focus_gained:
                    try:
                        pygame.key.stop_text_input()
                    except Exception:
                        pass
                elif event.type == pygame.KEYDOWN:
                    if event.key == pygame.K_ESCAPE:
                        running = False
                    elif event.key == pygame.K_f:
                        tx.trigger_rb_pulse()
                        ui.flash("F：摩擦轮开关已发送")
                    elif event.key == pygame.K_r:
                        tx.trigger_home_pulse()
                    elif event.key in (pygame.K_UP, pygame.K_KP_PLUS,
                                       pygame.K_EQUALS):
                        tx.step_gear(+1)
                    elif event.key in (pygame.K_DOWN, pygame.K_KP_MINUS):
                        tx.step_gear(-1)
                    elif event.key == pygame.K_SPACE:
                        tx.set_rt(True)
                        _warn_if_disabled()
                elif event.type == pygame.KEYUP:
                    if event.key == pygame.K_SPACE:
                        tx.set_rt(False)
                elif event.type == pygame.MOUSEBUTTONDOWN:
                    if event.button == 1:
                        tx.set_rt(True)
                        _warn_if_disabled()
                elif event.type == pygame.MOUSEBUTTONUP:
                    if event.button == 1:
                        tx.set_rt(False)
                elif event.type == pygame.MOUSEWHEEL:
                    # pygame 2 同时会发旧式 button 4/5，只在这里处理一次
                    if event.y > 0:
                        tx.step_gear(+1)
                    elif event.y < 0:
                        tx.step_gear(-1)
            snap = tel.snapshot()
            ui.render(screen, snap, link.snapshot(), tx, time.perf_counter(),
                      log_name=log_name,
                      log_rows=logger.rows if logger else 0)
            pygame.display.flip()
            clock.tick(30)
    finally:
        worker.stop()
        worker.join(timeout=1.5)
        if logger is not None:
            logger.close()
        pygame.quit()


def run_console(args, tx, tel, logger, link):
    """无窗口模式：持续发心跳帧（不操作按键），定期打印最新遥测与统计。"""
    worker = SerialWorker(args.port, args.baud, tx, tel, logger, link)
    worker.start()
    print("[*] 控制台模式：只发心跳帧（不模拟按键），Ctrl+C 退出")
    last_print = 0.0
    try:
        while True:
            now = time.monotonic()
            if now - last_print >= 0.5:
                last_print = now
                snap = tel.snapshot()
                ls = link.snapshot()
                if ls["connected"]:
                    link_text = "%s 已打开" % args.port
                else:
                    link_text = "串口离线: %s" % ls["error"]
                if snap["good_rows"] > 0:
                    vals = snap["latest"]
                    def g(n, dec=1):
                        return _fmt(vals.get(n), dec)
                    print("[%s] 链路:%s | frL=%s frR=%s (目标 %s/%s) | "
                          "gear=%s | 拨盘 %s/%s | 电流 %s/%s mA | shots=%s | ctrl=%s | "
                          "jam=%s(%s)" % (
                              time.strftime("%H:%M:%S"), link_text,
                              g("frL"), g("frR"), g("frLt"), g("frRt"),
                              g("gear", 0), g("feed", 2), g("feedPlan", 2),
                              g("feedCmd", 0), g("feedCur", 0),
                              g("shots", 0), g("ctrl", 0),
                              g("jamFSM", 0), g("jamCount", 0)))
                else:
                    sample = snap.get("last_raw", "")
                    if snap["rx_lines"] == 0:
                        hint = " [有字节无换行: 波特率/串口?]"
                    elif snap["bad_lines"] > 0:
                        hint = " [收到 %d 行但解析失败: 检查串口/波特率]" % snap["bad_lines"]
                    elif snap["non_bench_lines"] > 5:
                        hint = " [收到非台架格式: 确认烧的是 Bench 固件]"
                    else:
                        hint = ""
                    extra = ""
                    if sample:
                        extra += " 最后行='%s'" % _text_preview(sample, 48)
                    print("[%s] 链路:%s | %d B / %d 行 有效 0 坏行 %d 格式不符 %d%s%s" % (
                        time.strftime("%H:%M:%S"), link_text, snap["rx_bytes"],
                        snap["rx_lines"], snap["bad_lines"],
                        snap["non_bench_lines"], extra, hint))
            time.sleep(0.05)
    except KeyboardInterrupt:
        print("\n[*] 退出")
    finally:
        worker.stop()
        worker.join(timeout=1.5)
        if logger is not None:
            logger.close()


# ── 自测 ────────────────────────────────────────────────────────────────────
def _selftest_reference_crc(data: bytes) -> int:
    """独立实现一份 CRC 作为对照。"""
    crc = 0xFF
    for byte in data:
        crc ^= byte
        for i in range(8):
            top = crc & 0x80
            crc = (crc << 1) & 0xFF
            if top:
                crc ^= 0xD5
    return crc


def run_selftest(shot_dir=None):
    results = []

    def check(name, cond):
        results.append((name, bool(cond)))

    # 1) 帧结构
    frame = encode_frame(750.0, home=0, rb=0, rt=0)
    check("帧长=23", len(frame) == 23)
    check("帧头 AA 55", frame[0] == 0xAA and frame[1] == 0x55)
    check("CRC 与参考实现一致", frame[22] == _selftest_reference_crc(frame[2:22]))
    raw48 = int.from_bytes(frame[2:8], "little")
    check("四通道回中", all(((raw48 >> (11 * i)) & 0x7FF) == ROCKER_CENTER
                            for i in range(4)))
    check("拨杆中位", ((raw48 >> 44) & 0x3) == 2 and ((raw48 >> 46) & 0x3) == 2)
    check("Home=0", int.from_bytes(frame[8:10], "little", signed=True) == 0)
    check("Mouse_Z=7500", int.from_bytes(frame[12:14], "little", signed=True) == 7500)
    check("键盘位图=0", int.from_bytes(frame[16:18], "little") == 0)
    check("Yaw 回中", int.from_bytes(frame[18:20], "little") == ROCKER_CENTER)
    check("RB/RT 位", frame[20] == 0 and frame[21] == 0)

    frame2 = encode_frame(800.0, home=1, rb=1, rt=240)
    check("RB=1 位", frame2[20] == 1)
    check("RT=240 位", frame2[21] == 240)
    check("Home=1", int.from_bytes(frame2[8:10], "little", signed=True) == 1)
    check("Mouse_Z=8000", int.from_bytes(frame2[12:14], "little", signed=True) == 8000)
    check("CRC 覆盖 20 字节", frame2[22] == _selftest_reference_crc(frame2[2:22]))
    check("下限幅 300", int.from_bytes(
        encode_frame(100.0)[12:14], "little", signed=True) == 3000)
    check("上限幅 1000", int.from_bytes(
        encode_frame(2000.0)[12:14], "little", signed=True) == 10000)
    check("挡位表上限 1000", max(GEARS) == 1000)
    check("默认挡位 700", abs(DEFAULT_GEAR - 700.0) < 1e-6)
    check("默认帧 Mouse_Z=7000", int.from_bytes(
        encode_frame(DEFAULT_GEAR)[12:14], "little", signed=True) == 7000)
    check("≥750 挡位风险提示", (not gear_risk(700.0)) and gear_risk(750.0)
          and gear_risk(1000.0))
    g_step = TxState(750)
    g_step.step_gear(1)
    check("滚轮单次只走一档", abs(g_step.snapshot()["gear"] - 800) < 1e-6)

    # 2) 脉冲序列
    tx = TxState(750)
    tx.trigger_rb_pulse(4)
    f, _ = tx.build_frame()
    check("连上后首帧 RB 先发 0", f[20] == 0)
    rbs = []
    for _ in range(6):
        f, _ = tx.build_frame()
        rbs.append(f[20])
    check("RB 脉冲 4 帧后归 0", rbs == [1, 1, 1, 1, 0, 0])
    tx.trigger_home_pulse(3)
    homes = []
    for _ in range(4):
        f, _ = tx.build_frame()
        homes.append(int.from_bytes(f[8:10], "little", signed=True))
    check("Home 脉冲 3 帧后归 0", homes == [1, 1, 1, 0])
    tx.set_rt(True)
    f, _ = tx.build_frame()
    check("RT 按住=240", f[21] == 240)
    tx.set_rt(False)
    f, _ = tx.build_frame()
    check("RT 松开=0", f[21] == 0)
    tx.step_gear(+1)
    check("滚轮升挡 750->800", abs(tx.snapshot()["gear"] - 800.0) < 1e-6)
    tx.step_gear(-1)
    check("滚轮降挡 800->750", abs(tx.snapshot()["gear"] - 750.0) < 1e-6)
    tx.trigger_rb_pulse(2)
    snap_rb = tx.snapshot()
    check("快照带 rb/home 供日志使用", snap_rb["rb"] is True and snap_rb["home"] is False)

    # 3) 遥测解析（20 路空格分隔）
    values = [717.2, -716.8, 750.0, -750.0, 1234.0, -1234.0,
              1200.0, -1200.0, 750.0, 12.0, 12.0, 3.14,
              42.0, 1.0, 0.0, 0.0, 63.0, 1.0, 1350.0, 1280.0]
    row = " ".join("%.3f" % x for x in values)
    tel0 = BenchTelemetry()
    tel0.feed_bytes((row + "\r\n").encode())
    snap0 = tel0.snapshot()
    check("20 路空格遥测直接解析", snap0["good_rows"] == 1)
    check("通道顺序与 BENCH_CHANNELS 对齐",
          len(BENCH_CHANNELS) == 20 and
          abs(snap0["latest"]["frL"] - 717.2) < 1e-6 and
          abs(snap0["latest"]["stat"] - 63.0) < 1e-6 and
          abs(snap0["latest"]["bench"] - 1.0) < 1e-6 and
          abs(snap0["latest"]["feedCmd"] - 1350.0) < 1e-6 and
          abs(snap0["latest"]["feedCur"] - 1280.0) < 1e-6)
    check("序列入历史", len(snap0["series"]["frL"]) == 1)
    # 跨包拆行
    tel2 = BenchTelemetry()
    split = len(row) // 2
    tel2.feed_bytes(row[:split].encode())
    check("半行不解析", tel2.snapshot()["good_rows"] == 0)
    tel2.feed_bytes((row[split:] + "\r\n").encode())
    check("半行拼接后解析", tel2.snapshot()["good_rows"] == 1)
    # 列数不符 / 非数字
    tel2.feed_bytes(b"0.1 0.2 0.3\r\n")
    check("列数不符计入格式不符", tel2.snapshot()["non_bench_lines"] == 1)
    bad20 = (" ".join(["x"] * 20) + "\r\n").encode()
    tel2.feed_bytes(bad20)
    check("非数字计入坏行", tel2.snapshot()["bad_lines"] == 1)
    # 多空格兼容
    tel3 = BenchTelemetry()
    tel3.feed_bytes(("  " + row.replace(" ", "  ") + "  \r\n").encode())
    check("多空格分隔兼容", tel3.snapshot()["good_rows"] == 1)

    # 3.5) CSV 日志：快照字段齐全时每行都写出
    import tempfile
    fd, tmp_csv = tempfile.mkstemp(suffix=".csv")
    os.close(fd)
    csv_log = CsvLogger(tmp_csv)
    names_csv, values_csv, tokens_csv = tel0.feed_line(row)
    csv_log.write(names_csv, values_csv, tokens_csv, snap_rb)
    csv_log.close()
    with open(tmp_csv, "r", encoding="utf-8-sig") as fh:
        csv_lines = fh.read().splitlines()
    check("CSV 日志写出一行", csv_log.rows == 1 and csv_log.skipped == 0)
    check("CSV 日志 2 行 × 25 列",
          len(csv_lines) == 2 and len(csv_lines[1].split(",")) == 25)
    try:
        os.remove(tmp_csv)
    except OSError:
        pass

    # 3.8) 摩擦轮偏差序列与掉速/波动统计
    fake_series = {
        "frL": [750.0, 730.0, 760.0],
        "frLt": [750.0, 750.0, 750.0],
        "frR": [-750.0, -748.0, -750.0],
        "frRt": [-750.0, -750.0, -750.0],
    }
    err_l = friction_deviation(fake_series, "frL", "frLt")
    err_r = friction_deviation(fake_series, "frR", "frRt")
    check("偏差序列=实际幅值-目标幅值",
          err_l == [0.0, -20.0, 10.0] and err_r == [0.0, -2.0, 0.0])
    drop_stat, swing_stat = deviation_stats(err_l, err_r)
    check("掉速/波动统计", drop_stat is not None and
          abs(drop_stat - 20.0) < 1e-6 and abs(swing_stat - 30.0) < 1e-6)

    # 3.9) 每发挤压事件（掉速深度 / 回弹峰值）与统计
    ev_err = [0.0, -5.0, -25.0, -12.0, 2.0, 12.0, 0.0, -30.0, -15.0, 5.0, 0.0]
    ev_tgt = [700.0] * len(ev_err)
    evs = split_dip_events(ev_err, ev_tgt)
    check("每发挤压事件: 掉速深度+回弹峰值",
          len(evs) == 2 and abs(evs[0][0] - 25.0) < 1e-6 and
          abs(evs[0][1] - 12.0) < 1e-6 and abs(evs[1][0] - 30.0) < 1e-6 and
          abs(evs[1][1] - 5.0) < 1e-6)
    ramp = split_dip_events([-20.0, -30.0, -25.0, 0.0], [0.0, 12.5, 25.0, 37.5])
    check("升速/换挡斜坡不误判为掉速", ramp == [])
    tail_ev = split_dip_events([0.0, -15.0], [700.0, 700.0])
    check("正在下陷的一发回弹为 nan",
          len(tail_ev) == 1 and math.isnan(tail_ev[0][1]))
    est = shot_stats(evs)
    check("每发统计: 中位/最深/σ/回弹", est is not None and
          est["n"] == 2 and abs(est["dip_med"] - 27.5) < 1e-6 and
          abs(est["dip_max"] - 30.0) < 1e-6 and abs(est["dip_std"] - 2.5) < 1e-6 and
          abs(est["reb_med"] - 8.5) < 1e-6 and abs(est["reb_max"] - 12.0) < 1e-6)
    check("无事件统计为空", shot_stats([]) is None)

    # 4) 渲染冒烟（dummy 驱动，不需要真实窗口）
    # 用 240 行（6s @ 40Hz）合成遥测驱动界面：3 拍一发，掉速有轻散、回弹带超调，
    # 保证偏差/每发事件/柱图/统计等派生显示都被走到。
    demo_tel = BenchTelemetry()
    for i in range(TELEMETRY_HISTORY):
        k = i // 3
        phase = i % 3
        dip_l = 24.0 + 5.0 * math.sin(k * 0.9)
        dip_r = 22.0 + 5.0 * math.sin(k * 0.9 + 0.3)
        reb_l = 8.0 + 3.0 * math.sin(k * 1.3 + 0.4)
        reb_r = 9.0 + 2.5 * math.sin(k * 1.3 + 1.0)
        dev_l = -dip_l if phase == 0 else (reb_l if phase == 1 else 0.0)
        dev_r = -dip_r if phase == 0 else (reb_r if phase == 1 else 0.0)
        cmd_l = 250.0 + 4200.0 * max(0.0, -dev_l) / 29.0
        cmd_r = -(250.0 + 4200.0 * max(0.0, -dev_r) / 27.0)
        vals = [
            700.0 + dev_l, -(700.0 + dev_r), 700.0, -700.0,
            cmd_l, cmd_r,
            cmd_l * 0.95 + 40.0 * math.sin(i * 0.7),
            cmd_r * 0.95 - 40.0 * math.sin(i * 0.9 + 0.5),
            700.0,
            11.2 + 0.25 * math.sin(i * 0.5), 11.781, 0.02 * i,
            1000.0 + int(i * 15.0 / 40.0), 3.0, 0.0, 2.0, 15.0, 1.0,
            1400.0 + 120.0 * math.sin(i * 0.3), 1380.0 + 110.0 * math.sin(i * 0.3 + 0.2),
        ]
        demo_tel.feed_line(" ".join("%.3f" % x for x in vals))
    demo_snap = demo_tel.snapshot()
    try:
        os.environ.setdefault("SDL_VIDEODRIVER", "dummy")
        pygame.display.init()
        pygame.font.init()
        for (w, h) in ((1180, 760), (1000, 680)):
            surf = pygame.Surface((w, h))
            ui = BenchUI(w, h)
            ui._shots_base = 1000
            fake_link = {"connected": True, "error": "", "connected_since": 0.0,
                         "connect_count": 1}
            render_tx = TxState(DEFAULT_GEAR)
            ui.render(surf, demo_snap, fake_link, render_tx,
                      time.perf_counter() + 0.05,
                      log_name="launcher_bench_demo.csv", log_rows=42)
            if shot_dir:
                os.makedirs(shot_dir, exist_ok=True)
                path = os.path.join(shot_dir, "selftest_%dx%d.png" % (w, h))
                pygame.image.save(surf, path)
        check("渲染 1180x760 / 1000x680 无异常", True)
        # 空遥测 + 串口离线状态：所有派生量为空时界面也不能崩
        empty_snap = BenchTelemetry().snapshot()
        offline_link = {"connected": False, "error": "COM5 未打开",
                        "connected_since": 0.0, "connect_count": 0}
        for (w, h) in ((1180, 760), (1000, 680)):
            surf = pygame.Surface((w, h))
            ui = BenchUI(w, h)
            ui.render(surf, empty_snap, offline_link, TxState(DEFAULT_GEAR),
                      time.perf_counter())
            if shot_dir:
                path = os.path.join(shot_dir, "offline_%dx%d.png" % (w, h))
                pygame.image.save(surf, path)
        check("空数据/离线状态渲染无异常", True)
    except Exception as e:
        check("渲染无异常: %s" % e, False)

    passed = sum(1 for _, ok in results if ok)
    failed = len(results) - passed
    for name, ok in results:
        print("[%s] %s" % ("PASS" if ok else "FAIL", name))
    print("自测结果: %d PASS / %d FAIL" % (passed, failed))
    return 0 if failed == 0 else 1


def main():
    parser = argparse.ArgumentParser(
        description="发射机构台架版（Bench 固件）键鼠上位机")
    parser.add_argument("--port", default="COM5", help="串口，默认 COM5")
    parser.add_argument("--baud", type=int, default=2000000, help="波特率，默认 2000000")
    parser.add_argument("--gear", type=float, default=DEFAULT_GEAR,
                        help="初始挡位 rad/s，默认 %d" % DEFAULT_GEAR)
    parser.add_argument("--gears", default=",".join(str(g) for g in GEARS),
                        help="挡位列表（逗号分隔），默认 " +
                             ",".join(str(g) for g in GEARS))
    parser.add_argument("--no-plot", action="store_true",
                        help="不开绘图窗口，只发心跳并打印遥测")
    parser.add_argument("--no-log", action="store_true",
                        help="不写 CSV 日志")
    parser.add_argument("--log-dir", default=None, help="日志目录，默认 ./logs")
    parser.add_argument("--selftest", action="store_true", help="运行自测并退出")
    parser.add_argument("--shot-dir", default=None,
                        help="自测时把渲染结果存到该目录")
    args = parser.parse_args()

    if args.selftest:
        sys.exit(run_selftest(args.shot_dir))

    try:
        gears = tuple(float(x.strip()) for x in args.gears.split(",") if x.strip())
        gears = tuple(clamp_gear(g) for g in gears) or GEARS
    except Exception:
        print("[!] --gears 格式不对，使用默认挡位", file=sys.stderr)
        gears = GEARS

    tx = TxState(args.gear, gears)
    tel = BenchTelemetry()
    link = LinkState()
    logger = None
    if not args.no_log:
        stamp = time.strftime("%Y%m%d_%H%M%S")
        log_path = _default_log_path(args.log_dir, stamp)
        logger = CsvLogger(log_path)
        print("[+] 日志: %s" % log_path)
    print("[+] 串口: %s @ %d 8N1 | 链路: C 板 USART1（DR16，默认 COM5）" %
          (args.port, args.baud))
    _print_port_info(args.port)
    print("[+] 按键: F 摩擦轮开关 | 左键/空格 发射(短按单发/按住≥0.3s连发) | "
          "滚轮/↑↓ 换挡(默认 700；≥750 弹速可能超 25 m/s) | R 复位主板 | Esc 退出")

    if args.no_plot:
        run_console(args, tx, tel, logger, link)
    else:
        run_gui(args, tx, tel, logger, link)

    snap = tel.snapshot()
    print("[统计] 收到 %d 字节 / %d 行 | 有效 %d / 异常 %d | 画图 %d 行" % (
        snap["rx_bytes"], snap["rx_lines"], snap["good_rows"],
        snap["bad_lines"], logger.rows if logger else 0))


if __name__ == "__main__":
    main()
