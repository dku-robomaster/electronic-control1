#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
发射机构台架版（Bench 固件）键鼠上位机

链路（与正常版相同的 COM5 / USART1 DR16 通道）：
    PC COM5 <-> C 板 USART1（PB7 收 / PA9 发），115200 8N1。

发送协议（与固件 dvc_dr16.cpp 一致，23 字节）：
    0xAA 0x55 | 18 字节 DR16 载荷 | RB | RT | CRC8
    - RB   : 1 帧脉冲触发摩擦轮开关 toggle（固件要求先见 0 再见 1）
    - RT   : 240 = 按下；短按(<0.3s) 单发，按住(>=0.3s) 连发
    - Home : 1 触发主板复位（固件 Status_Control: HAL_NVIC_SystemReset）
    - Mouse_Z : int16 = 目标摩擦轮转速(rad/s) * 10，固件限幅 300~1200

接收遥测（台架固件经同一条 USART1 的 DR16 遥测通道回传，25ms 一行）：
    18 个空格分隔的数值，顺序与 BENCH_CHANNELS 一致：
    frL frR frLt frRt frLcmd frRcmd frLcur frRcur gear
    feed feedPlan feedAng shots ctrl jamFSM jamCount stat bench

功能：
    - 键鼠控制：F 摩擦轮开关；左键/空格 单发/连发；滚轮/↑↓ 换挡；R 复位；Esc 退出
    - 实时 HUD：左右摩擦轮转速/目标/差值/就绪、挡位、拨盘状态与发数、卡弹、状态位
    - 串口波形：摩擦轮转速、摩擦轮电流、拨盘速度三组曲线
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

# 挡位：固件允许 300~1200 rad/s
GEARS = (500, 600, 650, 700, 750, 800, 850, 900, 950, 1000, 1050, 1100,
         1150, 1200)
DEFAULT_GEAR = 750
GEAR_MIN = 300.0
GEAR_MAX = 1200.0

TELEMETRY_HISTORY = 240      # 40Hz 下 6 秒
TELEMETRY_STALE_S = 0.5
UI_DEADMAN_S = 0.5           # 主循环卡住超过该时间自动松开扳机
# 与 params.yaml booster.friction_ready_tolerance 一致
READY_TOL = 0.25

# 遥测通道（与 main.cpp 台架遥测数组顺序一致）
BENCH_CHANNELS = (
    "frL", "frR", "frLt", "frRt", "frLcmd", "frRcmd",
    "frLcur", "frRcur", "gear", "feed", "feedPlan", "feedAng",
    "shots", "ctrl", "jamFSM", "jamCount", "stat", "bench",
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
        """解析一行空格分隔的 18 路遥测；有效时返回 (names, values, tokens)。"""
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


def _text_preview(text, limit=40):
    s = str(text).replace("\r", "\\r").replace("\n", "\\n")
    return s if len(s) <= limit else s[:limit] + "..."


class BenchUI:
    def __init__(self, width: int, height: int, port: str = "COM5",
                 baud: int = 115200, gears=GEARS):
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
                status = "收到非台架数据: '%s'（应为 18 路空格分隔遥测，确认烧的 Bench 固件）" % (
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

        # ── HUD 卡片 ──────────────────────────────────────────────────────
        margin = 12
        gap = 10
        hud_y = 52
        hud_h = 148
        usable = self.w - 2 * margin - 3 * gap
        ratios = (0.28, 0.19, 0.27, 0.26)
        widths = [int(usable * r) for r in ratios]
        widths[-1] = usable - sum(widths[:-1])
        xs = []
        cursor = margin
        for w in widths:
            xs.append(cursor)
            cursor += w + gap

        self._render_wheels_card(surf, pygame.Rect(xs[0], hud_y, widths[0], hud_h),
                                 v, telem_fresh, ctrl)
        self._render_gear_card(surf, pygame.Rect(xs[1], hud_y, widths[1], hud_h),
                               tx)
        self._render_feeder_card(surf, pygame.Rect(xs[2], hud_y, widths[2], hud_h),
                                 v, ctrl, jam_fsm, shots_total)
        self._render_status_card(surf, pygame.Rect(xs[3], hud_y, widths[3], hud_h),
                                 v, stat, stat_valid, snap, link, telem_fresh,
                                 age, bench_ok)

        # ── 三组波形 ──────────────────────────────────────────────────────
        footer_h = 44
        plots_y = hud_y + hud_h + 8
        plots_bottom = self.h - footer_h - 6
        band_gap = 8
        band_h = max(110, (plots_bottom - plots_y - 2 * band_gap) // 3)
        y = plots_y
        self._render_plot(
            surf, pygame.Rect(margin, y, self.w - 2 * margin, band_h),
            "摩擦轮转速 (rad/s) · 最近 %.0f s" % (
                TELEMETRY_HISTORY / 40.0),
            [("frL", COL_CYAN, "左 frL", abs),
             ("frR", COL_ORANGE, "右 |frR|", abs),
             ("frLt", COL_CYAN_DIM, "目标左", abs),
             ("frRt", COL_ORANGE_DIM, "目标右", abs)],
            series, names, fixed_range=(0.0, 1200.0))
        y += band_h + band_gap
        self._render_plot(
            surf, pygame.Rect(margin, y, self.w - 2 * margin, band_h),
            "摩擦轮电流 (mA)", [
                ("frLcmd", COL_CYAN, "左指令", None),
                ("frRcmd", COL_ORANGE, "右指令", None),
                ("frLcur", (150, 214, 255), "左实测", None),
                ("frRcur", (255, 208, 155), "右实测", None)],
            series, names, min_sym=1000.0, step=500.0)
        y += band_h + band_gap
        self._render_plot(
            surf, pygame.Rect(margin, y, self.w - 2 * margin, band_h),
            "拨盘角速度 (rad/s)", [
                ("feed", COL_GREEN, "实际 feed", None),
                ("feedPlan", COL_YELLOW, "规划 feedPlan", None)],
            series, names, min_sym=4.0, step=2.0)

        # ── 底栏 ──────────────────────────────────────────────────────────
        foot_y = self.h - footer_h
        pygame.draw.rect(surf, (20, 25, 35), (0, foot_y, self.w, footer_h))
        pygame.draw.line(surf, COL_BORDER, (0, foot_y), (self.w, foot_y))
        hints = ("F 摩擦轮开关  |  左键/空格 发射：短按单发 / 按住≥0.3s 连发  |  "
                 "滚轮/↑↓ 换挡  |  R 复位主板  |  Esc 退出")
        self._text(surf, self._fit(hints, self.f_body, self.w - 24),
                   12, foot_y + 14, self.f_body, COL_TEXT, anchor="midleft")
        info = "串口收 %d B / %d 行 (有效 %d / 坏行 %d / 格式不符 %d) · 日志: %s (%d 行)" % (
            snap["rx_bytes"], snap["rx_lines"], snap["good_rows"],
            snap["bad_lines"], snap["non_bench_lines"],
            log_name or "未开启", log_rows)
        self._text(surf, self._fit(info, self.f_small, self.w - 24),
                   12, foot_y + 34, self.f_small, COL_MUTED, anchor="midleft")
        if self.flash_msg and time.monotonic() < self.flash_until:
            self._pill(surf, self.flash_msg, self.w - 12, foot_y - 22,
                       (80, 62, 28), COL_TEXT, font=self.f_body)

    # ---- 卡片 1：摩擦轮 ----
    def _render_wheels_card(self, surf, rect, v, telem_fresh, ctrl=0):
        self._panel(surf, rect)
        x = rect.x + 12
        y = rect.y + 8
        self._text(surf, "摩擦轮 (rad/s)", x, y, self.f_card_title, COL_MUTED)

        frl = v("frL")
        frr = v("frR")
        frlt = v("frLt")
        frrt = v("frRt")
        gear = v("gear")
        enabled_l = not math.isnan(frl)
        left_ok = False
        right_ok = False
        if telem_fresh and not math.isnan(gear) and gear > 1.0:
            tol = READY_TOL
            if not math.isnan(frlt) and not math.isnan(frl):
                left_ok = abs(frl - frlt) <= abs(frlt) * tol and frl > 0
            if not math.isnan(frrt) and not math.isnan(frr):
                right_ok = (abs(frr - frrt) <= abs(frrt) * tol) and frr < 0
        ready = left_ok and right_ok

        row1 = rect.y + 36
        self._text(surf, "左", x, row1, self.f_body, COL_MUTED, anchor="midleft")
        self._text(surf, _fmt(frl, 1), x + 26, row1, self.f_val, COL_CYAN,
                   anchor="midleft")
        self._text(surf, "→ " + _fmt(frlt, 1), rect.right - 12, row1,
                   self.f_body, COL_CYAN_DIM, anchor="midright")

        row2 = rect.y + 70
        self._text(surf, "右", x, row2, self.f_body, COL_MUTED, anchor="midleft")
        self._text(surf, _fmt(frr, 1), x + 26, row2, self.f_val, COL_ORANGE,
                   anchor="midleft")
        self._text(surf, "→ " + _fmt(frrt, 1), rect.right - 12, row2,
                   self.f_body, COL_ORANGE_DIM, anchor="midright")

        row3 = rect.y + 108
        diff = float("nan")
        if not math.isnan(frl) and not math.isnan(frr):
            diff = abs(abs(frl) - abs(frr))
        pct = float("nan")
        if not math.isnan(diff) and not math.isnan(frl) and abs(frl) > 1.0:
            pct = diff / abs(frl) * 100.0
        if math.isnan(diff):
            diff_text = "差值 --"
        else:
            diff_text = "差值 %s (%.1f%%)" % (
                _fmt(diff, 1), pct if not math.isnan(pct) else 0.0)
        self._text(surf, diff_text, x, row3 + 8, self.f_body, COL_TEXT,
                   anchor="midleft")
        if not telem_fresh or not enabled_l:
            badge, bg, fg = "无数据", (54, 60, 74), COL_MUTED
        elif ctrl == 0:
            badge, bg, fg = "按 F 使能", (80, 62, 28), COL_WARN
        elif ready:
            badge, bg, fg = "就绪", (26, 74, 52), COL_OK
        elif gear <= 1.0:
            badge, bg, fg = "失能", (54, 60, 74), COL_MUTED
        else:
            badge, bg, fg = "未就绪", (80, 62, 28), COL_WARN
        self._pill(surf, badge, rect.right - 10, row3 + 11, bg, fg,
                   font=self.f_badge)

    # ---- 卡片 2：挡位 ----
    def _render_gear_card(self, surf, rect, tx):
        self._panel(surf, rect)
        x = rect.x + 12
        y = rect.y + 8
        self._text(surf, "挡位 (滚轮/↑↓)", x, y, self.f_card_title, COL_MUTED)
        snap = tx.snapshot()
        gear = snap["gear"]
        idx = snap["gear_index"]
        self._text(surf, "%.0f" % gear, x, rect.y + 48, self.f_big, COL_YELLOW,
                   anchor="midleft")
        self._text(surf, "rad/s", rect.right - 12, rect.y + 52, self.f_body,
                   COL_MUTED, anchor="midright")
        self._text(surf, "第 %d / %d 挡" % (idx + 1, len(self.gears)), x,
                   rect.y + 84, self.f_body, COL_TEXT, anchor="midleft")
        dots_y = rect.y + 118
        label = "%d~%d" % (GEAR_MIN, GEAR_MAX)
        label_w = self.f_small.size(label)[0]
        avail = max(40, rect.width - 24 - label_w - 8)
        step = avail / max(1, len(self.gears) - 1)
        radius = max(2, min(4, int(step / 2.0 - 0.5)))
        for i in range(len(self.gears)):
            cx = int(x + 4 + i * step)
            if i == idx:
                pygame.draw.circle(surf, COL_YELLOW, (cx, dots_y),
                                   min(5, radius + 2))
            else:
                pygame.draw.circle(surf, COL_FAINT, (cx, dots_y), radius)
        self._text(surf, label, rect.right - 12,
                   rect.y + 118, self.f_small, COL_FAINT, anchor="midright")

    # ---- 卡片 3：拨盘 / 发射 ----
    def _render_feeder_card(self, surf, rect, v, ctrl, jam_fsm, shots_total):
        self._panel(surf, rect)
        x = rect.x + 12
        y = rect.y + 8
        self._text(surf, "拨盘 / 发射", x, y, self.f_card_title, COL_MUTED)

        ctrl_name = CTRL_NAMES.get(ctrl, "无数据")
        if ctrl == 0:
            ctrl_col = COL_BAD
        elif ctrl == 1:
            ctrl_col = COL_CYAN
        elif ctrl == 2:
            ctrl_col = COL_YELLOW
        elif ctrl == 3:
            ctrl_col = COL_OK
        else:
            ctrl_col = COL_MUTED
        row1 = rect.y + 38
        self._text(surf, "状态", x, row1, self.f_small, COL_MUTED,
                   anchor="midleft")
        self._text(surf, ctrl_name, x + 42, row1, self.f_val, ctrl_col,
                   anchor="midleft")

        if self._shots_base is None and not math.isnan(v("shots")):
            self._shots_base = shots_total
        if self._shots_base is None:
            session = 0
        elif shots_total < self._shots_base:
            # MCU 复位后累计发数归零，重设基线
            self._shots_base = shots_total
            session = 0
        else:
            session = shots_total - self._shots_base
        self._text(surf, "本次 %d  |  累计 %d" % (session, shots_total),
                   x, rect.y + 70, self.f_body, COL_TEXT, anchor="midleft")

        feed = v("feed")
        feed_plan = v("feedPlan")
        self._text(surf, "拨盘 %s · 规划 %s rad/s" % (
            _fmt(feed, 2), _fmt(feed_plan, 2)),
            x, rect.y + 94, self.f_body, COL_TEXT, anchor="midleft")

        jam_col = COL_OK if jam_fsm == 0 else (
            COL_WARN if jam_fsm == 1 else (COL_BAD if jam_fsm > 1 else COL_MUTED))
        jam_name = JAM_NAMES.get(jam_fsm, "--")
        jam_count = int(v("jamCount", 0)) if not math.isnan(v("jamCount")) else 0
        self._text(surf, "卡弹: %s · %d 次" % (jam_name, jam_count),
                   x, rect.y + 118, self.f_body, jam_col, anchor="midleft")

    # ---- 卡片 4：状态位 ----
    def _render_status_card(self, surf, rect, v, stat, stat_valid, snap, link,
                            telem_fresh, age, bench_ok):
        self._panel(surf, rect)
        x = rect.x + 12
        y = rect.y + 8
        self._text(surf, "电机 / 链路", x, y, self.f_card_title, COL_MUTED)

        def bit(n):
            return (stat >> n) & 1

        row1 = rect.y + 34
        items = (("拨盘", bit(0)), ("左摩擦", bit(1)), ("右摩擦", bit(2)))
        cx = x
        for label, ok in items:
            if not stat_valid:
                col = COL_FAINT
            else:
                col = COL_OK if ok else COL_BAD
            self._dot(surf, cx + 4, row1, col)
            rect_t = self._text(surf, label, cx + 13, row1, self.f_body,
                                COL_TEXT if (ok and stat_valid) else COL_MUTED,
                                anchor="midleft")
            cx = rect_t.right + 12

        row2 = rect.y + 60
        link_ok = bit(3)
        self._dot(surf, x + 4, row2,
                  COL_OK if (link_ok and stat_valid) else
                  (COL_BAD if stat_valid else COL_FAINT))
        self._text(surf, "键鼠链路", x + 13, row2, self.f_body,
                   COL_TEXT if (link_ok and stat_valid) else COL_MUTED,
                   anchor="midleft")
        fault = stat_valid and (bit(4) or bit(5))
        if not stat_valid:
            fault_text = "--"
        elif bit(4) and bit(5):
            fault_text = "左+右"
        elif bit(4):
            fault_text = "左"
        elif bit(5):
            fault_text = "右"
        else:
            fault_text = "无"
        self._text(surf, "ESC故障: " + fault_text,
                   rect.right - 12, row2, self.f_body,
                   COL_BAD if fault else COL_MUTED, anchor="midright")

        row3 = rect.y + 86
        if age is None:
            t_text = "遥测: 未收到"
        else:
            t_text = "遥测: %.0f ms 前 · %d 行" % (age * 1000.0, snap["good_rows"])
        self._text(surf, t_text, x, row3, self.f_small, COL_MUTED,
                   anchor="midleft")

        row4 = rect.y + 110
        if bench_ok:
            text, col = "固件标识 bench=1", COL_OK
        elif telem_fresh:
            text, col = "固件标识异常 bench!=1", COL_BAD
        else:
            text, col = "等待固件标识", COL_FAINT
        self._text(surf, text, x, row4, self.f_small, col, anchor="midleft")

        row5 = rect.y + 130
        extra = "收 %d B/%d 行 · 重连 %d 次" % (
            snap["rx_bytes"], snap["rx_lines"], link["connect_count"])
        self._text(surf, self._fit(extra, self.f_small, rect.width - 24),
                   x, row5, self.f_small, COL_FAINT, anchor="midleft")

    # ---- 波形面板 ----
    def _render_plot(self, surf, rect, title, entries, series, names,
                     fixed_range=None, min_sym=None, step=None):
        self._panel(surf, rect)
        x0 = rect.x + 12
        y0 = rect.y + 8
        self._text(surf, title, x0, y0, self.f_legend, COL_TEXT)

        # 图例：从标题右侧依次排，放不下就截断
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
        bottom = rect.bottom - 10
        if right - left < 80 or bottom - top < 40:
            return

        # 计算纵轴范围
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
                    if not math.isnan(val):
                        if abs(val) > peak:
                            peak = abs(val)
            base = min_sym if min_sym is not None else 1.0
            st = step if step is not None else 1.0
            mag = max(base, math.ceil(peak / st) * st)
            vmin, vmax = -mag, mag
        if vmax <= vmin:
            vmax = vmin + 1.0

        # 网格与刻度
        grid_n = 4
        for k in range(grid_n + 1):
            t = k / float(grid_n)
            yy = int(bottom - (bottom - top) * t)
            if k == 0 or k == grid_n:
                col = COL_BORDER
            else:
                col = COL_GRID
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

        has_data = any(series.get(key) for key, _c, _l, _t in entries)
        if not has_data:
            self._text(surf, "等待遥测数据", rect.centerx,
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
                          "gear=%s | 拨盘 %s/%s | shots=%s | ctrl=%s | "
                          "jam=%s(%s)" % (
                              time.strftime("%H:%M:%S"), link_text,
                              g("frL"), g("frR"), g("frLt"), g("frRt"),
                              g("gear", 0), g("feed", 2), g("feedPlan", 2),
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
    check("上限幅 1200", int.from_bytes(
        encode_frame(2000.0)[12:14], "little", signed=True) == 12000)
    check("挡位表上限 1200", max(GEARS) == 1200)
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

    # 3) 遥测解析（18 路空格分隔）
    values = [717.2, -716.8, 750.0, -750.0, 1234.0, -1234.0,
              1200.0, -1200.0, 750.0, 12.0, 12.0, 3.14,
              42.0, 1.0, 0.0, 0.0, 63.0, 1.0]
    row = " ".join("%.3f" % x for x in values)
    tel0 = BenchTelemetry()
    tel0.feed_bytes((row + "\r\n").encode())
    snap0 = tel0.snapshot()
    check("18 路空格遥测直接解析", snap0["good_rows"] == 1)
    check("通道顺序与 BENCH_CHANNELS 对齐",
          len(BENCH_CHANNELS) == 18 and
          abs(snap0["latest"]["frL"] - 717.2) < 1e-6 and
          abs(snap0["latest"]["stat"] - 63.0) < 1e-6 and
          abs(snap0["latest"]["bench"] - 1.0) < 1e-6)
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
    bad18 = (" ".join(["x"] * 18) + "\r\n").encode()
    tel2.feed_bytes(bad18)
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
    check("CSV 日志 2 行 × 23 列",
          len(csv_lines) == 2 and len(csv_lines[1].split(",")) == 23)
    try:
        os.remove(tmp_csv)
    except OSError:
        pass

    # 4) 渲染冒烟（dummy 驱动，不需要真实窗口）
    try:
        os.environ.setdefault("SDL_VIDEODRIVER", "dummy")
        pygame.display.init()
        pygame.font.init()
        for (w, h) in ((1180, 760), (1000, 680)):
            surf = pygame.Surface((w, h))
            ui = BenchUI(w, h)
            fake_link = {"connected": True, "error": "", "connected_since": 0.0,
                         "connect_count": 1}
            ui.render(surf, snap0, fake_link, tx, time.perf_counter() + 0.05,
                      log_name="launcher_bench_demo.csv", log_rows=42)
            if shot_dir:
                os.makedirs(shot_dir, exist_ok=True)
                path = os.path.join(shot_dir, "selftest_%dx%d.png" % (w, h))
                pygame.image.save(surf, path)
        check("渲染 1180x760 / 1000x680 无异常", True)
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
    parser.add_argument("--baud", type=int, default=115200, help="波特率，默认 115200")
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
          "滚轮/↑↓ 换挡 | R 复位主板 | Esc 退出")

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
