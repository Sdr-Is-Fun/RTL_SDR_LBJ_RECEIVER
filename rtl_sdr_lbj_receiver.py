#!/usr/bin/env python3
# SDR-LBJ
# Copyright (C) 2026 Sdr-Is-Fun
# SPDX-License-Identifier: GPL-3.0-or-later
#
# This program is free software: you can redistribute it and/or modify
# it under the terms of the GNU General Public License as published by
# the Free Software Foundation, either version 3 of the License, or
# (at your option) any later version.
#
# This program is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
# GNU General Public License for more details.
#
# You should have received a copy of the GNU General Public License
# along with this program.  If not, see <https://www.gnu.org/licenses/>.

"""RTL-SDR LBJ 接收程序。

从 rtl_tcp 或原始 IQ 文件读取 960 kS/s 数据，解码 LBJ 报文并在终端显示列车信息。
启动与连接方法见 README.md，命令行参数见 --help。
"""
from __future__ import annotations
import argparse, os, sys, time, socket, struct, threading, re, unicodedata, queue
import subprocess
from collections import deque
import math
import numpy as np
from numpy.typing import NDArray
import scipy.signal as ssig
from scipy.signal import firwin, lfilter, lfilter_zi

if os.name == 'nt': os.system('')

# ═══════════════════════════════════════════════════════════
#  固定参数与默认设置
# ═══════════════════════════════════════════════════════════
BASEBAND_RATE = 48_000
BAUD_RATE     = 1200
HW_GAIN_DB    = 15.7
PPM           = 1
TCP_HOST      = "127.0.0.1"
TCP_PORT      = 1234

# 固定 960 kS/s 工作点
RTL_SAMPLE_RATE      = 960_000
HALFBAND_STAGES      = 2
MID_RATE             = 240_000
TONE_GRID_HZ         = 1200.0       # 每个单音的搜索半宽，单位 Hz
TONE_GRID_STEP_HZ    = 300.0        # 相邻频点间隔，单位 Hz
TONE_DEV_MIN_HZ      = 2500.0       # 单音偏离中心频率的允许范围，单位 Hz
TONE_DEV_MAX_HZ      = 6500.0
TONE_CENTER_MAX_HZ   = 1500.0       # 估计的中心频率修正超过此值视为估计失败
TONE_PEAK_RATIO      = 2.0          # 单音峰值功率与频谱中值的最小比值
BLOCK_SIZE           = 65_536
DEFAULT_DC_OFFSET_HZ = 50_000.0
DEFAULT_BW_KHZ       = 35.0
DEFAULT_AFC_MAX_HZ   = 8_000.0
DEFAULT_RSSI_THRESHOLD_DB = -55.0
DEFAULT_RSSI_HYST_DB      = 4.0
DEFAULT_RSSI_HOLD_MS      = 700.0
DEFAULT_RSSI_MARGIN_DB    = 3.0     # 自动门控的开启余量，单位 dB
DEFAULT_BW_NARROW_KHZ     = 20.0    # 窄带解码带宽，单位 kHz
DEFAULT_FM_CLIP           = 0.45    # 鉴频输出限幅，归一化到采样率的一半
DEFAULT_ETA_MAX_SECONDS   = 6 * 3600

# rtl_tcp 上报型号和档数。增益表采用 librtlsdr 的标称值，单位为 0.1 dB。
_R82XX_STEPS = (0, 9, 14, 27, 37, 77, 87, 125, 144, 157, 166, 197, 207, 229,
                254, 280, 297, 328, 338, 364, 372, 386, 402, 421, 434, 439, 445, 480, 496)
TUNER_NAMES = {1: "E4000", 2: "FC0012", 3: "FC0013", 4: "FC2580", 5: "R820T", 6: "R828D"}
TUNER_STEPS = {
    "E4000": (-10, 15, 40, 65, 90, 115, 140, 165, 190, 215, 240, 290, 340, 420),
    "FC0012": (-99, -40, 71, 179, 192),
    "FC0013": (-99, -73, -65, -63, -60, -58, -54, 58, 61, 63, 65, 67,
               68, 70, 71, 179, 181, 182, 184, 186, 188, 191, 197),
    "FC2580": (),  # 驱动表中单个 0 表示不提供手动增益
    "R820T": _R82XX_STEPS,
    "R828D": _R82XX_STEPS,
}


class TunerGains:
    """按 RTL0 握手信息或指定型号选择增益表。自动识别失败时停用手动选档。"""

    def __init__(self, header, override="AUTO"):
        if len(header) != 12 or header[:4] != b"RTL0":
            raise ValueError("无效的 rtl_tcp 握手头，期望 RTL0 和 12 字节设备信息")
        self.tuner_type, self.count = struct.unpack(">II", header[4:])
        reported = TUNER_NAMES.get(self.tuner_type, f"未知({self.tuner_type})")
        self.name = reported if override == "AUTO" else override
        self.steps = TUNER_STEPS.get(self.name, ())
        self.note = ""
        if override != "AUTO":
            self.note = f"手动选表，服务端上报 {reported}"
        elif self.name == "FC2580":
            self.note = "无手动增益档位"
        elif not self.steps:
            self.note = "型号未知，可用 --tuner 指定"
        elif self.count not in (0, len(self.steps)):
            self.note = f"上报 {self.count} 档与标称 {len(self.steps)} 档不符，可用 --tuner 指定"
            self.steps = ()
        elif not self.count:
            self.note = "未上报档数，使用型号标称表"

    def nearest(self, db):
        if not self.steps:
            raise ValueError(self.note or "无可用手动增益表")
        if db is None:
            if self.name in ("FC0012", "FC0013"):
                return self.steps[-1]
            db = HW_GAIN_DB
        if not math.isfinite(db):
            raise ValueError("增益必须是有限数值")
        return min(self.steps, key=lambda step: abs(step - db * 10))


CMD_SET_FREQ=0x01; CMD_SET_SAMPLERATE=0x02; CMD_SET_GAINMODE=0x03
CMD_SET_GAIN=0x04; CMD_SET_FREQCORR=0x05; CMD_SET_AGC=0x08

# ═══════════════════════════════════════════════════════════
#  全局状态
# ═══════════════════════════════════════════════════════════
CLOCK = time.time   # 文件回放按样点时间计算报文间隔和会话超时。
UI_STATE = {"running":True,"keywords":[],"input_mode":False,
    "filter_mode":"highlight","strict_filter":True,"show_err_warn":True,"show_help":False,
    "details":False, "stop_notice":None, "file_done":False}
LATEST_RAW_DATA = {"train":"----","direction":"未知","speed":"---",
    "position":"---.-","loco":"----","loco_code":"---","route":"----","route_valid":False,"is_detailed":False,"addr_nonstd":False}
DASHBOARD_DATA = {"freq":433.0000e6,"gain":None,"tuner_name":"等待握手","gain_note":"","ppm":PPM,
    "sample_rate_k":960,"rssi":-140.0,"cs_threshold":DEFAULT_RSSI_THRESHOLD_DB,
    "rssi_gate":"OFF","rssi_hold_ms":0.0,
    "afc_hz":0.0,"afc_err_hz":0.0,"afc_score":0.0,
    "user_km":None,"current_route":"----","current_route_km":None,"current_route_km_text":"---",
    "route_km_map":{},"known_routes":[],"eta_seconds":None,"eta_deadline":None,"eta_route_inferred":False,"eta_time":"--:--:--","eta_distance_km":None,
    "eta_status":"等待信号","eta_train":"----","eta_route":"----",
    "train":"----","direction":"未知","speed":"---","position":"---.-",
    "loco":"----","loco_code":"---","route":"----","category":"等待信号...",
    "is_detailed":False,"is_hit":False,"warning":"","warning_time":0.0,
    "dc_offset_hz":DEFAULT_DC_OFFSET_HZ,"bw_khz":DEFAULT_BW_KHZ,
    "target_peak_freq_hz":None,"target_peak_delta_hz":None,"target_peak_db":None}
SPECTRUM_WIDTH = 32
SPECTRUM_STATE = {"smoothed": np.full(SPECTRUM_WIDTH, -120.0, dtype=np.float64)}

# ═══════════════════════════════════════════════════════════
#  工具
# ═══════════════════════════════════════════════════════════
def get_display_width(t):
    return sum(2 if unicodedata.east_asian_width(c) in 'WF' else 1 for c in str(t))
def pad_text(t, w):
    return str(t)+' '*max(0, w-get_display_width(str(t)))
def trim_text(t, w):
    s = str(t)
    out = []
    used = 0
    for c in s:
        cw = 2 if unicodedata.east_asian_width(c) in 'WF' else 1
        if used + cw > w:
            break
        out.append(c)
        used += cw
    return ''.join(out)
def fit_text(t, w):
    s = trim_text(t, w)
    return s + ' ' * max(0, w - get_display_width(s))
def get_keypress():
    """非阻塞读取单个按键，返回小写字符或 None。"""
    if os.name == 'nt':
        try:
            import msvcrt
            if not msvcrt.kbhit():
                return None
            ch = msvcrt.getwch()
            # 跳过方向键和功能键的双字节序列。
            if ch in ('\x00', '\xe0'):
                if msvcrt.kbhit():
                    msvcrt.getwch()
                return None
            return ch.lower()
        except Exception:
            return None

    # 使用终端的单字符模式，读取后恢复原设置。
    try:
        import select, tty, termios
        fd = sys.stdin.fileno()
        old_attr = termios.tcgetattr(fd)
        try:
            tty.setcbreak(fd)
            if select.select([sys.stdin], [], [], 0.0)[0]:
                ch = sys.stdin.read(1)
                return ch.lower() if ch else None
        finally:
            termios.tcsetattr(fd, termios.TCSADRAIN, old_attr)
    except Exception:
        pass
    return None

# ═══════════════════════════════════════════════════════════
#  列车类别
# ═══════════════════════════════════════════════════════════
def format_countdown(seconds):
    """按剩余时间显示秒、分秒或时分秒。秒数向上取整。"""
    s = int(math.ceil(max(0.0, seconds)))
    if s < 60:
        return f"{s}s"
    if s < 3600:
        return f"{s // 60}:{s % 60:02d}"
    return f"{s // 3600}:{(s % 3600) // 60:02d}:{s % 60:02d}"

# 2026 版车次分类采用闭区间。未命中号段时使用对应字头的默认类别。
_TRAIN_2026 = {
    "DJ": ("动车组检测、确认列车", (
        (1, 398, "动检列车(250km/h以上)-直通"),
        (399, 400, "动检列车(250km/h以上)"),
        (401, 998, "动检列车(250km/h以上)-管内"),
        (1001, 1398, "动检列车(250km/h及以下)-直通"),
        (1399, 1400, "动检列车(250km/h及以下)"),
        (1401, 1998, "动检列车(250km/h及以下)-管内"),
        (2001, 2998, "动车组确认列车(250km/h以上)-直通"),
        (2999, 3000, "动车组确认列车(250km/h以上)"),
        (3001, 5998, "动车组确认列车(250km/h以上)-管内"),
        (6001, 6998, "动车组确认列车(250km/h及以下)-直通"),
        (6999, 7000, "动车组确认列车(250km/h及以下)"),
        (7001, 9998, "动车组确认列车(250km/h及以下)-管内"),
    )),
    "DH": ("动车组快运列车", (
        (1, 398, "动车组快运列车(250km/h以上)-直通"),
        (399, 400, "动车组快运列车(250km/h以上)"),
        (401, 998, "动车组快运列车(250km/h以上)-管内"),
        (1001, 1398, "动车组快运列车(250km/h及以下)-直通"),
        (1399, 1400, "动车组快运列车(250km/h及以下)"),
        (1401, 1998, "动车组快运列车(250km/h及以下)-管内"),
    )),
    "B": ("货运班列", (
        (1, 198, "特快班列(160km/h)"),
        (201, 698, "快速多式联运班列-直通"),
        (699, 700, "快速多式联运班列"),
        (701, 998, "快速多式联运班列-管内"),
        (1001, 1698, "快速城际班列-直通"),
        (1699, 1700, "快速城际班列"),
        (1701, 1998, "快速城际班列-管内"),
        (2001, 2998, "快速中欧班列"),
        (3001, 3998, "快速中亚班列"),
        (4001, 4998, "普快多式联运班列-直通"),
        (4999, 5000, "普快多式联运班列"),
        (5001, 5998, "普快多式联运班列-管内"),
        (6001, 6998, "普快城际班列-直通"),
        (6999, 7000, "普快城际班列"),
        (7001, 7998, "普快城际班列-管内"),
        (8001, 8998, "普快中欧班列"),
        (9001, 9998, "普快中亚班列"),
    )),
    "X": ("高速旅客列车(CR450)", (
        (1, 9998, "高速旅客列车(CR450)"),
        (55001, 55398, "350km/h以上动车组试运转列车-直通"),
        (55399, 55998, "350km/h以上动车组试运转列车"),
    )),
    "G": ("高速旅客列车(350km/h)", (
        (1, 4998, "高速旅客列车(350km/h)-直通"),
        (5001, 9998, "高速旅客列车(350km/h)-管内"),
        (55001, 55398, "350km/h动车组试运转列车-直通"),
        (55399, 55400, "350km/h动车组试运转列车"),
        (55401, 55998, "350km/h动车组试运转列车-管内"),
    )),
    "T": ("高速旅客列车(300km/h)", (
        (1, 4998, "高速旅客列车(300km/h)-直通"),
        (5001, 9998, "高速旅客列车(300km/h)-管内"),
        (55001, 55398, "300km/h（310km/h）动车组试运转列车-直通"),
        (55399, 55400, "300km/h（310km/h）动车组试运转列车"),
        (55401, 55998, "300km/h（310km/h）动车组试运转列车-管内"),
    )),
    "K": ("高速旅客列车(250km/h)", (
        (1, 4998, "高速旅客列车(250km/h)-直通"),
        (5001, 9998, "高速旅客列车(250km/h)-管内"),
        (55001, 55398, "200km/h（含）-250km/h（含）动车组试运转列车-直通"),
        (55399, 55400, "200km/h（含）-250km/h（含）动车组试运转列车"),
        (55401, 55998, "200km/h（含）-250km/h（含）动车组试运转列车-管内"),
    )),
    "D": ("动集旅客列车", (
        (1, 1998, "动集旅客列车(160km/h)-直通"),
        (2001, 2498, "动集旅客列车(200km/h)-直通"),
        (2499, 2500, "动集旅客列车(200km/h)"),
        (2501, 2998, "动集旅客列车(200km/h)-管内"),
        (3001, 9998, "动集旅客列车(160km/h)-管内"),
        (55001, 55398, "动力集中动车组试运转列车-直通"),
        (55399, 55400, "动力集中动车组试运转列车"),
        (55401, 55998, "动力集中动车组试运转列车-管内"),
    )),
    "Z": ("直达特快列车", (
        (1, 998, "直达特快列车-直通"),
        (1001, 1998, "直达特快列车-管内"),
    )),
    "N": ("特快旅客列车", (
        (1, 998, "特快旅客列车-直通"),
        (1001, 1998, "特快旅客列车-管内"),
    )),
    "V": ("普速旅客列车", (
        (1, 2998, "普快旅客列车-直通"),
        (2999, 3000, "普快旅客列车"),
        (3001, 5998, "普快旅客列车-管内"),
        (6001, 6498, "普通旅客快车-直通"),
        (6499, 6500, "普通旅客快车"),
        (6501, 6998, "普通旅客快车-管内"),
        (7001, 7498, "普通旅客慢车-直通"),
        (7499, 7500, "普通旅客慢车"),
        (7501, 7998, "普通旅客慢车-管内"),
    )),
    "Y": ("普速旅游列车", (
        (1, 98, "普速旅游专线列车(160km/h)-直通"),
        (99, 100, "普速旅游专线列车(160km/h)"),
        (101, 298, "普速旅游专线列车(160km/h)-管内"),
        (299, 300, "普速旅游专线列车"),
        (301, 598, "普速旅游专线列车(120km/h)-直通"),
        (599, 600, "普速旅游专线列车(120km/h)"),
        (601, 998, "普速旅游专线列车(120km/h)-管内"),
        (1001, 1998, "图定普速旅游专列(120km/h)-直通"),
        (1999, 2000, "图定普速旅游专列(120km/h)"),
        (2001, 2998, "图定普速旅游专列(120km/h)-管内"),
        (2999, 5000, "普速旅游专列"),
        (5001, 6998, "临时普速旅游专列(120km/h)-直通"),
        (6999, 7000, "临时普速旅游专列(120km/h)"),
        (7001, 8998, "临时普速旅游专列(120km/h)-管内"),
        (9001, 9498, "临时普速旅游专列(160km/h)-直通"),
        (9499, 9500, "临时普速旅游专列(160km/h)"),
        (9501, 9998, "临时普速旅游专列(160km/h)-管内"),
    )),
    "00": ("回送非图定客车底列车", (
        (1, 198, "有动力回送动车组车底列车-直通"),
        (199, 200, "有动力回送动车组车底列车"),
        (201, 498, "有动力回送动车组车底列车-管内"),
        (501, 598, "无动力回送动车组车底列车-直通"),
        (599, 600, "无动力回送动车组车底列车"),
        (601, 698, "无动力回送动车组车底列车-管内"),
        (701, 798, "回送普速客车底列车-直通"),
        (799, 800, "回送普速客车底列车"),
        (801, 998, "回送普速客车底列车-管内"),
    )),
    "短数字": ("普通旅客列车", (
        (1, 1000, "普通旅客快车"),
        (1001, 5998, "普通旅客快车"),
        (6001, 7598, "普通旅客慢车"),
        (7601, 8998, "通勤列车"),
    )),
    "长数字": ("货物列车", (
        (10001, 19998, "技术直达列车"),
        (20001, 29998, "直通货物列车"),
        (30001, 39998, "区段货物列车"),
        (40001, 44998, "摘挂列车"),
        (45001, 49998, "小运转列车"),
        (50001, 51998, "客车单机"),
        (52001, 54998, "货车单机"),
        (55001, 55098, "其他试运转列车-直通"),
        (55099, 55100, "其他试运转列车"),
        (55101, 55998, "其他试运转列车-管内"),
        (56001, 58800, "其他路用列车"),
        (58801, 58998, "路内通勤列车"),
        (59001, 59998, "救援列车"),
        (60001, 69998, "自备车列车"),
        (70001, 70998, "超限货物列车"),
        (71001, 77998, "重载货物列车"),
        (78001, 78998, "冷藏列车"),
        (80001, 84998, "煤炭直达列车"),
        (85001, 85998, "石油直达列车"),
        (86001, 86998, "始发直达列车"),
        (87001, 89998, "空车直达列车"),
        (90001, 91998, "军用列车"),
        (93001, 94998, "回送军用列车"),
        (95001, 95998, "抢险救灾列车"),
    )),
}

_SIMPLE_PREFIX_2026 = {
    "C": "城际旅客列车", "S": "市郊旅客列车", "L": "临时旅客列车",
    "A": "临时旅客列车", "F": "因故折返旅客列车",
}


def get_train_category(train_no, is_detailed):
    """按当前车次分类。详细报文补齐字头后重新分类。"""
    if not train_no or not train_no.strip() or train_no in ("等待信号...", "----"):
        return "等待信号..."
    tn = train_no.replace(" ", "").strip().upper()
    if tn.startswith("车次未知"):
        return "车次未知"
    if tn == "88888":
        return "不明车次"
    if tn == "99998":
        return "出入库检测"
    if re.match(r"0[A-Z]", tn):
        return "回送列车（0 字头）"
    if tn[:1] in _SIMPLE_PREFIX_2026:
        return _SIMPLE_PREFIX_2026[tn[0]]

    prefix = tn[:2] if tn.startswith(("DJ", "DH", "00")) else tn[:1]
    if prefix == "00":
        digits = "".join(c for c in tn if c.isdecimal())
    elif prefix in _TRAIN_2026:
        digits = tn[len(prefix):]
    elif tn.startswith("0"):
        return "回送图定客车底列车"
    else:
        if any(c.isalpha() for c in tn):
            return "未知列车"
        digits = "".join(c for c in tn if c.isdecimal())
        if not digits:
            return "货物列车"
        prefix = "短数字" if len(digits) <= 4 else "长数字"

    default, ranges = _TRAIN_2026[prefix]
    if not re.fullmatch(r"[+-]?\d+", digits):
        return default
    number = int(digits)
    for low, high, category in ranges:
        if low <= number <= high:
            return category
    return default


class ArrivalEstimator:
    def __init__(self, max_seconds=DEFAULT_ETA_MAX_SECONDS, route_km_map=None):
        self.down_increases = True
        self.max_seconds = float(max_seconds)
        self.route_km_map = {}
        self.known_routes = []
        if route_km_map:
            for route, km in route_km_map.items():
                self.set_route_km(route, km)
        self._update_route_display("----")
        DASHBOARD_DATA["eta_status"] = "等待信号"

    @staticmethod
    def _clean_route(route):
        if route is None:
            return ""
        r = str(route).replace("\x00", "").strip()
        if not r or r in ("----", "---", "未知", "等待信号..."):
            return ""
        return r

    @staticmethod
    def _format_km(km):
        try:
            return f"{float(km):06.1f}KM"
        except Exception:
            return "---"

    @staticmethod
    def _parse_km(v):
        if v is None:
            return None
        s = str(v).upper().replace("KM", "").strip()
        if not s or s in ("---", "---.-", "----"):
            return None
        try:
            km = float(s)
        except Exception:
            return None
        if km < 0 or km > 9999.9:
            return None
        return round(km, 1)

    @staticmethod
    def parse_route_km_items(items):
        result = {}
        if not items:
            return result
        if isinstance(items, str):
            items = [items]
        for item in items:
            for part in str(item).split(','):
                part = part.strip()
                if not part or '=' not in part:
                    continue
                route, val = part.split('=', 1)
                route = ArrivalEstimator._clean_route(route)
                km = ArrivalEstimator._parse_km(val)
                if route and km is not None:
                    result[route] = km
        return result

    @staticmethod
    def is_reliable_route_text(route):
        route = ArrivalEstimator._clean_route(route)
        if not route:
            return False
        if len(route) > 24:
            return False
        if re.search(r'[\*U\(\)<>\[\]{}\\/|;:,.，。！？?！@#$%^&_=+`~]', route):
            return False
        if not re.search(r'[\u4e00-\u9fa5A-Za-z0-9]', route):
            return False
        return bool(re.match(r'^[\u4e00-\u9fa5A-Za-z0-9\-\s]+$', route))

    def _remember_route(self, route):
        route = self._clean_route(route)
        if not self.is_reliable_route_text(route):
            return ""
        if route and route not in self.known_routes:
            self.known_routes.append(route)
            self.known_routes = self.known_routes[-20:]
        DASHBOARD_DATA["known_routes"] = list(self.known_routes)
        return route

    def _select_km_for_route(self, route):
        route = self._clean_route(route)
        if route and route in self.route_km_map:
            return self.route_km_map[route]
        # 已知线路只使用本线路的本站公里标。
        return None

    def _update_route_display(self, route):
        route = self._clean_route(route) or "----"
        km = self._select_km_for_route(route)
        DASHBOARD_DATA["current_route"] = route
        DASHBOARD_DATA["user_km"] = km
        DASHBOARD_DATA["current_route_km"] = km
        DASHBOARD_DATA["current_route_km_text"] = self._format_km(km) if km is not None else "---"
        DASHBOARD_DATA["route_km_map"] = dict(self.route_km_map)
        DASHBOARD_DATA["known_routes"] = list(self.known_routes)
        if km is None:
            self._clear_eta("缺少数据:本站" if route != "----" else "缺少数据:线路", train="----", route=route)

    def set_route_km(self, route, km):
        route = self._clean_route(route)
        km = self._parse_km(km)
        if not route or km is None:
            return False
        self.route_km_map[route] = km
        self._remember_route(route)
        self._update_route_display(DASHBOARD_DATA.get("route"))
        return True

    def clear_route_km(self, route):
        route = self._clean_route(route)
        if route and route in self.route_km_map:
            del self.route_km_map[route]
        self._update_route_display(DASHBOARD_DATA.get("route"))

    @staticmethod
    def _parse_float(v):
        if v is None:
            return None
        s = str(v).replace("KM", "").replace("km", "").strip()
        if not s or s in ("---", "---.-", "----"):
            return None
        try:
            return float(s)
        except Exception:
            return None

    @staticmethod
    def _format_eta_time(ts):
        return time.strftime("%H:%M:%S", time.localtime(ts))

    # 按公里标匹配线路时允许的最大距离，单位 km。
    ROUTE_MATCH_KM = 20.0

    def _clear_eta(self, status, train=None, route=None, distance_km=None):
        """清除到达时刻和倒计时，保留状态提示。"""
        DASHBOARD_DATA.update({
            "eta_seconds": None,
            "eta_time": "--:--:--",
            "eta_deadline": None,
            "eta_distance_km": distance_km,
            "eta_status": status,
            "eta_route_inferred": False,
        })
        if train is not None:
            DASHBOARD_DATA["eta_train"] = train
        if route is not None:
            DASHBOARD_DATA["eta_route"] = route

    def mark_stale(self, train):
        """没有新短报文时，仅保留同一车次正在进行的倒计时。"""
        same_train = DASHBOARD_DATA.get("eta_train") == train
        if same_train and DASHBOARD_DATA.get("eta_deadline") is not None:
            return
        self._clear_eta("等待短报文", train=train)

    def match_route_by_km(self, train_km):
        """在线路未知时，按公里标差值选择范围内最近的本站。

        距离相同按线路名排序。未找到候选时返回 (None, None)。
        """
        best_route = None
        best_diff = None
        for route in sorted(self.route_km_map.keys()):
            diff = abs(self.route_km_map[route] - train_km)
            if diff > self.ROUTE_MATCH_KM + 1e-9:
                continue
            if best_diff is None or diff < best_diff - 1e-9:
                best_route = route
                best_diff = diff
        if best_route is None:
            return None, None
        return best_route, self.route_km_map[best_route]

    def update_from_dashboard(self, good_data=True, route_valid=True, now=None):
        """根据当前车次、方向、速度和公里标更新到达时间。

        无效报文保留当前倒计时。已知线路使用该线路的本站公里标，
        仅在线路未知时按距离匹配。匹配结果只用于估算，不写回报文。
        """
        if not good_data:
            return False

        train = DASHBOARD_DATA.get("train", "----")
        direction = DASHBOARD_DATA.get("direction", "未知")
        speed = self._parse_float(DASHBOARD_DATA.get("speed"))
        train_km = self._parse_float(DASHBOARD_DATA.get("position"))

        if not train or train == "----":
            self._clear_eta("缺少数据:车次", train=train)
            return False
        if direction not in ("上行", "下行"):
            self._clear_eta("缺少数据:方向", train=train)
            return False
        if speed is None:
            self._clear_eta("缺少数据:速度", train=train)
            return False
        if speed <= 0:
            # 停车时保留速度，暂停估算到达时间。
            self._clear_eta("速度为0", train=train)
            return False
        if train_km is None:
            self._clear_eta("缺少数据:公里标", train=train)
            return False

        # 会话里保存的线路
        route = ""
        if route_valid:
            route = self._clean_route(DASHBOARD_DATA.get("route"))
            if not self.is_reliable_route_text(route):
                route = ""
        inferred = False
        if route:
            self._remember_route(route)
            self._update_route_display(route)
            user_km = self._select_km_for_route(route)
            if user_km is None:
                self._clear_eta("缺少数据:本站", train=train, route=route)
                return False
        else:
            # 没有线路：按公里标匹配已配置线路
            route, user_km = self.match_route_by_km(train_km)
            if route is None:
                DASHBOARD_DATA["current_route"] = "----"
                self._clear_eta("缺少数据:线路", train=train, route="----")
                return False
            inferred = True
            DASHBOARD_DATA["current_route"] = "----"
            DASHBOARD_DATA["current_route_km"] = user_km
            DASHBOARD_DATA["current_route_km_text"] = self._format_km(user_km)

        if self.down_increases:
            distance_km = user_km - train_km if direction == "下行" else train_km - user_km
        else:
            distance_km = train_km - user_km if direction == "下行" else user_km - train_km

        if distance_km < -0.02:
            self._clear_eta("远离/已过", train=train, route=route)
            return False

        distance_km = max(0.0, distance_km)
        eta_seconds = distance_km / speed * 3600.0
        if eta_seconds > self.max_seconds:
            self._clear_eta("ETA过大", train=train, route=route, distance_km=distance_km)
            return False

        if now is None:
            now = time.time()
        # 到达时刻使用系统时间，倒计时使用单调时钟。
        eta_time = self._format_eta_time(now + eta_seconds)
        DASHBOARD_DATA.update({
            "eta_seconds": eta_seconds,
            "eta_time": eta_time,
            "eta_deadline": time.monotonic() + eta_seconds,
            "eta_distance_km": distance_km,
            "eta_status": "即将到达" if eta_seconds <= 10 else "接近",
            "eta_train": train,
            "eta_route": route,
            "eta_route_inferred": inferred,
        })
        return True


# ═══════════════════════════════════════════════════════════
#  IQ 校正、数字下变频、抽取与鉴频
# ═══════════════════════════════════════════════════════════
class IQCorrector:
    """去除 I/Q 直流分量，补偿两路增益不平衡。"""
    def __init__(self):
        self._dc_i=self._dc_q=0.0; self._gr=1.0
    def process(self, iq):
        i,q=iq.real.astype(np.float64),iq.imag.astype(np.float64)
        self._dc_i+=0.001*(np.mean(i)-self._dc_i)
        self._dc_q+=0.001*(np.mean(q)-self._dc_q)
        i-=self._dc_i; q-=self._dc_q
        pi,pq=np.mean(i*i),np.mean(q*q)
        if pi>1e-20:
            self._gr+=0.0001*(np.sqrt(pq/pi)-self._gr)
            self._gr=max(0.9,min(1.1,self._gr))  # 限制增益校正系数
            q*=self._gr
        return (i+1j*q).astype(np.complex64)

class DDC:
    """数字下变频，补偿调谐偏置和 AFC 频率修正量。"""
    def __init__(self, sr, offset=0.0):
        self.sr = float(sr)
        self.offset = float(offset)
        self._ph = 0.0
        self._update_inc()

    def _update_inc(self):
        self._inc = -2.0 * np.pi * self.offset / self.sr

    def set_offset(self, offset_hz):
        """设置 DDC 总偏移，单位 Hz。保持相位连续，只更新相位步进。"""
        self.offset = float(offset_hz)
        self._update_inc()

    def add_offset(self, delta_hz):
        self.set_offset(self.offset + float(delta_hz))

    def process(self, iq):
        if abs(self.offset) < 0.1:
            return iq
        n = len(iq)
        # float64 累加相位，避免大块样本时 float32 精度丢失
        ph = self._ph + self._inc * np.arange(n, dtype=np.float64)
        self._ph = (ph[-1] + self._inc) % (2.0 * np.pi)
        lo = np.exp(1j * ph).astype(np.complex64)
        return iq * lo

class DelayLine:
    """按整数样点延迟实数或复数信号，用于宽窄带对齐。"""
    def __init__(self, d, dtype=np.float32):
        self.d = int(d)
        self.dtype = dtype
        self._buf = np.zeros(self.d, dtype=dtype)
    def process(self, y):
        if self.d <= 0:
            return y
        z = np.concatenate([self._buf, np.asarray(y, dtype=self.dtype)])
        n = len(y)
        self._buf = z[n:]
        return z[:n]

class ChannelFilter:
    """对复数 IQ 数据进行信道滤波，保留跨块滤波状态。"""
    def __init__(self, sr, bw=15000.0):
        cut=min(bw/2.0,sr*0.45); tw=max(bw*0.1,1000)
        nt=max(31,min(int(4*sr/tw),511))|1
        self.h=firwin(nt,cut,fs=sr,window="blackmanharris").astype(np.float32)
        self._z=np.zeros(nt-1,dtype=np.complex64)
    def process(self, iq):
        out,self._z=lfilter(self.h,1.0,iq,zi=self._z)
        return out

def _decimate_keep_phase(out, d, phase):
    """按 d 倍抽取，返回抽取结果和下一块的起始相位。

    phase 是块内首个保留样点的下标。下一块从 (phase - len(out)) % d 开始。
    """
    n = len(out)
    y = out[phase::d]
    return y, (phase - n) % d

class HalfbandDec:
    """半带滤波后按 2 倍抽取，保持跨块抽取相位。"""
    def __init__(self, nt=63):
        self.h=firwin(nt,0.25,window="blackmanharris").astype(np.float32)
        self._z=np.zeros(nt-1,dtype=np.complex64)
        self._phase=0
    def process(self, iq):
        out,self._z=lfilter(self.h,1.0,iq,zi=self._z)
        y,self._phase=_decimate_keep_phase(out,2,self._phase)
        return y

class FIRDec:
    """FIR 低通滤波后按整数倍抽取，保持跨块抽取相位。"""
    def __init__(self, sr_in, sr_out):
        self.d=sr_in//sr_out; cut=sr_out/2*0.9; tw=sr_out*0.1
        nt=max(31,min(int(4*sr_in/tw),255))|1
        self.h=firwin(nt,cut,fs=sr_in,window="blackmanharris").astype(np.float32)
        self._z=np.zeros(nt-1,dtype=np.complex64)
        self._phase=0
    def process(self, iq):
        out,self._z=lfilter(self.h,1.0,iq,zi=self._z)
        y,self._phase=_decimate_keep_phase(out,self.d,self._phase)
        return y

class FMDemod:
    """用相邻复样点的相位差鉴频，输出归一化到 [-1, 1]。"""
    def __init__(self): self._prev=np.complex64(0)
    def process(self, iq):
        buf=np.empty(len(iq)+1,dtype=np.complex64)
        buf[0]=self._prev; buf[1:]=iq; self._prev=iq[-1]
        return (np.angle(buf[1:]*np.conj(buf[:-1]))*(1.0/np.pi)).astype(np.float32)


class NoiseFloorTracker:
    """以滑动窗口内各块 RSSI 的低分位数估计底噪，门控开启时继续更新。"""
    def __init__(self, window_s=10.0, pct=20.0, min_blocks=8, block_s=BLOCK_SIZE / RTL_SAMPLE_RATE):
        n = max(min_blocks, int(round(window_s / block_s)))
        self.hist = deque(maxlen=n)
        self.pct = float(pct)
        self.min_blocks = int(min_blocks)
        self.floor_db = None

    def reset(self):
        self.hist.clear()
        self.floor_db = None

    def update(self, rssi_db):
        if rssi_db is None or not np.isfinite(rssi_db):
            return self.floor_db
        self.hist.append(float(rssi_db))
        if len(self.hist) >= self.min_blocks:
            self.floor_db = float(np.percentile(np.fromiter(self.hist, dtype=np.float64), self.pct))
        return self.floor_db


class RSSIGate:
    """按接收功率控制解调，并在信号短时下降时保持接收。

    自动模式取宽带和窄带相对各自底噪的较大增量。
    固定模式将输入 RSSI 与 on_db 比较。
    """
    def __init__(self, on_db=DEFAULT_RSSI_THRESHOLD_DB, hysteresis_db=DEFAULT_RSSI_HYST_DB,
                 hold_ms=DEFAULT_RSSI_HOLD_MS, confirm_blocks=1, enabled=True,
                 auto=False, margin_db=DEFAULT_RSSI_MARGIN_DB):
        self.on_db = float(on_db)
        self.hysteresis_db = float(hysteresis_db)
        self.off_db = self.on_db - self.hysteresis_db
        self.hold_ms = float(hold_ms)
        self.confirm_blocks = max(1, int(confirm_blocks))
        self.enabled = bool(enabled)
        self.auto = bool(auto)
        self.set_margin(margin_db)
        self.floor_w = NoiseFloorTracker()
        self.floor_n = NoiseFloorTracker()
        self.last_excess = None
        self.active = False
        self.hold_left_ms = 0.0
        self._on_count = 0
        self.just_activated = False
        self.just_deactivated = False
        self.state = "BYPASS" if not self.enabled else "OFF"

    def set_threshold(self, on_db):
        """设定绝对阈值并切换到固定模式。"""
        self.on_db = float(on_db)
        self.off_db = self.on_db - self.hysteresis_db
        self.auto = False

    def set_margin(self, margin_db):
        """设置自动门控余量。释放余量比开启余量低 1.5 dB，最小为 0.5 dB。"""
        self.margin_db = max(0.5, float(margin_db))
        self.off_margin_db = max(0.5, self.margin_db - 1.5)

    def set_auto(self, margin_db=None):
        if margin_db is not None:
            self.set_margin(margin_db)
        self.auto = True

    @property
    def floor_db(self):
        return self.floor_w.floor_db

    def reset_floor(self):
        self.floor_w.reset(); self.floor_n.reset(); self.last_excess = None

    def reset(self):
        self.active = False
        self.hold_left_ms = 0.0
        self._on_count = 0
        self.just_activated = False
        self.just_deactivated = False
        self.state = "BYPASS" if not self.enabled else "OFF"
        self.reset_floor()

    def _levels(self, rssi_db, rssi_n_db):
        """返回 (判决量, 打开门限, 释放门限)。"""
        fw = self.floor_w.update(rssi_db)
        fn = self.floor_n.update(rssi_n_db) if rssi_n_db is not None else None
        if not self.auto:
            self.last_excess = (rssi_db - fw) if fw is not None else None
            return rssi_db, self.on_db, self.off_db
        ex = []
        if fw is not None: ex.append(rssi_db - fw)
        if fn is not None and rssi_n_db is not None: ex.append(rssi_n_db - fn)
        if not ex:
            # 收集足够的底噪样本后再允许自动开门。
            self.last_excess = None
            return -1e9, self.margin_db, self.off_margin_db
        e = max(ex)
        self.last_excess = e
        return e, self.margin_db, self.off_margin_db

    def update(self, rssi_db, audio_len, fs_audio=BASEBAND_RATE, rssi_n_db=None):
        self.just_activated = False
        self.just_deactivated = False
        level, on_th, off_th = self._levels(rssi_db, rssi_n_db)
        if not self.enabled:
            self.active = True
            self.hold_left_ms = self.hold_ms
            self.state = "BYPASS"
            return True

        block_ms = 1000.0 * max(0, int(audio_len)) / float(fs_audio)
        was_active = self.active

        if not self.active:
            if level >= on_th:
                self._on_count += 1
                if self._on_count >= self.confirm_blocks:
                    self.active = True
                    self.hold_left_ms = self.hold_ms
            else:
                self._on_count = 0
        else:
            # 信号达到释放门限时重置保持时间。
            if level >= off_th:
                self.hold_left_ms = self.hold_ms
                self._on_count = self.confirm_blocks
            else:
                self.hold_left_ms -= block_ms
                if self.hold_left_ms <= 0.0:
                    self.active = False
                    self.hold_left_ms = 0.0
                    self._on_count = 0

        self.just_activated = (not was_active) and self.active
        self.just_deactivated = was_active and (not self.active)

        if self.active:
            self.state = "ON" if level >= off_th else "HOLD"
        else:
            self.state = "ARM" if self._on_count > 0 else "OFF"
        return self.active

class PreambleAFC:
    """根据交替前导估计残余频偏并校正鉴频输出的直流分量。

    归一化鉴频值 y 对应的频率为 y * fs / 2 Hz。
    当前块使用调整前的校正值，下一块按实际频率步进更新 dc_norm。
    """
    def __init__(self, fs, base_ddc_hz, max_afc_hz=1500.0, loop_gain=0.45,
                 max_step_hz=350.0, min_alt_score=0.25, acq_score=0.40,
                 fast_acquire=True):
        self.fs = float(fs)
        self.base_ddc_hz = float(base_ddc_hz)
        self.max_afc_hz = float(max_afc_hz)
        self.loop_gain = float(loop_gain)
        self.max_step_hz = float(max_step_hz)
        self.min_alt_score = float(min_alt_score)
        self.acq_score = max(float(acq_score), self.min_alt_score)
        self.fast_acquire = bool(fast_acquire)
        self.acquired = False
        self.afc_hz = 0.0
        self.dc_norm = 0.0
        self.last_err_hz = 0.0
        self.last_score = 0.0
        self.updated = False
        self.enabled = True
        # 最近一次前导估计后的残余频偏，单位 Hz
        self.resid_hz = None
        self.est_path = "-"
        self.blk_err_w_hz = None
        self.dc_used = 0.0

    def reset(self):
        self.acquired = False
        self.afc_hz = 0.0
        self.dc_norm = 0.0
        self.last_err_hz = 0.0
        self.last_score = 0.0
        self.updated = False
        self.resid_hz = None
        self.est_path = "-"
        self.blk_err_w_hz = None
        self.dc_used = 0.0

    @staticmethod
    def _trimmed_mean(x, trim=0.1):
        if len(x) == 0:
            return 0.0
        xs = np.sort(np.asarray(x, dtype=np.float32))
        k = int(len(xs) * trim)
        if k > 0 and len(xs) > 2 * k:
            xs = xs[k:-k]
        return float(np.mean(xs)) if len(xs) else 0.0

    def _analyze(self, yy):
        """返回 (dc_now, score)；样点不足返回 None。"""
        if yy is None or len(yy) < 160:
            return None
        finite = yy[np.isfinite(yy)]
        finite = finite[np.abs(finite) < 0.95]  # 防异常点
        if len(finite) < 160:
            return None
        # 交替前导的两种频移近似对称，用截尾均值估计残余频偏。
        dc_now = self._trimmed_mean(finite, trim=0.1)
        max_norm = 2.0 * self.max_afc_hz / self.fs
        dc_now = float(np.clip(dc_now, -max_norm, max_norm))
        yc = yy - dc_now
        spb = max(1, int(round(self.fs / BAUD_RATE)))  # 48k/1200 = 40
        if len(yc) > spb:
            pwr = float(np.mean(yc * yc)) + 1e-12
            # 交替前导间隔一个比特时呈负相关。
            score = -float(np.mean(yc[:-spb] * yc[spb:])) / pwr
        else:
            score = 0.0
        return dc_now, score

    def process(self, y, ddc: DDC, update_allowed=True):
        """单路径接口。"""
        return self.process_dual(y, None, ddc, update_allowed)[0]

    def process_dual(self, y_w, y_n, ddc: DDC, update_allowed=True, nco_update=True):
        """根据前导得分较高的一路估计频偏，对两路应用相同的直流校正。

        y_w 和 y_n 为样点对齐的宽带和窄带鉴频输出。未启用窄带时 y_n 为 None。
        """
        self.updated = False
        yw = np.asarray(y_w, dtype=np.float32)
        yn = None if y_n is None else np.asarray(y_n, dtype=np.float32)

        def _sub():
            self.dc_used = self.dc_norm
            ow = (yw - self.dc_norm).astype(np.float32)
            on = None if yn is None else (yn - self.dc_norm).astype(np.float32)
            return ow, on

        if not self.enabled:
            return yw, yn
        if not update_allowed:
            # 门控关闭或接收状态冻结时沿用上次校正值。
            self.last_score = 0.0
            self.last_err_hz = self.dc_norm * self.fs * 0.5
            self.blk_err_w_hz = None
            return _sub()

        aw = self._analyze(yw)
        an = self._analyze(yn) if yn is not None else None
        # 尚无前导估计时，用宽带均值判断是否可切换到窄带。
        self.blk_err_w_hz = None if aw is None else aw[0] * self.fs * 0.5
        if aw is None and an is None:
            return _sub()
        if an is not None and (aw is None or an[1] >= aw[1]):
            dc_now, score = an; path = "N"
        else:
            dc_now, score = aw; path = "W"
        self.last_score = score
        max_norm = 2.0 * self.max_afc_hz / self.fs

        # 前导期间快速更新直流分量，数据期间降低跟踪速率。
        alpha_dc = 1.0 if score >= self.min_alt_score else 0.01
        self.dc_norm += alpha_dc * (dc_now - self.dc_norm)
        self.dc_norm = float(np.clip(self.dc_norm, -max_norm, max_norm))

        # 当前块按更新前的本振频率解调。
        out = _sub()

        if score >= self.min_alt_score and not nco_update:
            # 比特级 AFC 模式下，块估计只用于宽窄带选择。
            self.last_err_hz = float(np.clip(dc_now * self.fs * 0.5, -self.max_afc_hz, self.max_afc_hz))
            self.resid_hz = self.last_err_hz
            self.est_path = path
        elif score >= self.min_alt_score:
            self.est_path = path
            # y_norm -> Hz: f_err = y * fs / 2
            f_err_hz = dc_now * self.fs * 0.5
            f_err_hz = float(np.clip(f_err_hz, -self.max_afc_hz, self.max_afc_hz))
            self.last_err_hz = f_err_hz

            if self.fast_acquire and (not self.acquired) and score >= self.acq_score:
                # 首次捕获时按估计频偏修正。
                step = f_err_hz
                self.acquired = True
            else:
                # 精跟踪
                step = self.loop_gain * f_err_hz
                step = float(np.clip(step, -self.max_step_hz, self.max_step_hz))

            old_afc = self.afc_hz
            new_afc = float(np.clip(old_afc + step, -self.max_afc_hz, self.max_afc_hz))
            delta = new_afc - old_afc
            if abs(delta) >= 5.0:
                self.afc_hz = new_afc
                ddc.set_offset(self.base_ddc_hz + self.afc_hz)
                # 本振调整 delta Hz 后，下一块的归一化直流分量相应减小 2 * delta / fs。
                self.dc_norm = float(np.clip(self.dc_norm - delta * 2.0 / self.fs,
                                             -max_norm, max_norm))
                self.updated = True
            else:
                delta = 0.0
            self.resid_hz = f_err_hz - delta
        else:
            self.last_err_hz = self.dc_norm * self.fs * 0.5

        return out


# ═══════════════════════════════════════════════════════════
#  连续相位 2FSK 联合判决与两级 AFC
# ═══════════════════════════════════════════════════════════
class JointFskSlicer:
    """用交替前导估计符号相位和频移，联合判决相邻符号。"""

    SPS = BASEBAND_RATE // BAUD_RATE
    PERIOD = 2 * SPS
    GROUP = 32                      # 一次判决 32 bit，额外前视 3 bit
    LENGTH = 7
    HALF = LENGTH // 2
    PATHS = (np.arange(1 << LENGTH)[:, None] >> np.arange(LENGTH)) & 1
    _bank = None

    @classmethod
    def prepare(cls):
        if cls._bank is None:
            # 交替前导的相位近似三角波。搜索高低两音的间距及符号起点。
            idx = np.arange(cls.PERIOD)
            dist = np.abs((idx[:, None] - idx[None, :] + cls.SPS) % cls.PERIOD - cls.SPS)
            ds = np.arange(2500, 6501, 100)[:, None, None]
            cls._bank = np.exp(-2j * np.pi * ds * dist / BASEBAND_RATE).astype(np.complex64)

    @classmethod
    def train(cls, iq, first, rho):
        if rho > 0.45 or len(iq) != 16 * cls.PERIOD:
            return None
        # 用前后 8 个周期之间的相位差，补偿相关精估后的小残差。
        cycles = iq.reshape(16, cls.PERIOD)
        tilt = np.angle(np.vdot(cycles[:8].sum(0), cycles[8:].sum(0)))
        residual = tilt * BASEBAND_RATE / (2 * np.pi * 8 * cls.PERIOD)
        reset = np.exp(-1j * tilt * np.arange(len(iq)) / (8 * cls.PERIOD))
        z = (iq * reset).reshape(16, cls.PERIOD).mean(0)
        energy = float(np.vdot(z, z).real)
        if energy <= 1e-12:
            return None
        cls.prepare()
        amp = np.abs(np.einsum("ijk,k->ij", cls._bank, z.astype(np.complex64)))
        i, t = np.unravel_index(amp.argmax(), amp.shape)
        fit = float(amp[i, t] ** 2 / (cls.PERIOD * energy))
        # 只接受拟合度达标且频移峰值位于搜索区间内部的候选。
        if fit < 0.50 or not 0 < i < len(amp) - 1:
            return None

        def interp(a, b, c):
            return float(np.clip(0.5 * (a - c) / min(-1e-12, float(a - 2*b + c)), -0.5, 0.5))

        phase = t + interp(amp[i, t-1], amp[i, t], amp[i, (t+1) % cls.PERIOD])
        deviation = 2500 + 100 * (i + interp(amp[i-1, t], amp[i, t], amp[i+1, t]))
        # 将训练窗的符号相位折算到回放首点，保留前导起始部分。
        return cls((first + phase) % cls.SPS, deviation, residual, fit, first + len(iq))

    def __init__(self, phase, deviation, residual, fit, training_end):
        self.phase = float(phase)
        self.dev = self.pilot_dev = float(deviation)
        self.residual = residual
        self.fit = fit
        self.training_left = training_end
        self.pending = np.empty(0, dtype=np.complex64)
        self.prev = np.zeros((self.HALF, 2), dtype=complex)
        self.history = deque(maxlen=6)

    def _detect(self, tones, count):
        # 按候选路径补偿累积相位，取复数和的模。每个窗口只输出中心位。
        bits = self.PATHS
        hz = self.residual + self.dev * (1 - 2*bits)
        angles = (2 * np.pi / BAUD_RATE) * hz
        rotation = np.exp(-1j * (angles.cumsum(axis=1) - angles))
        weights = np.stack((rotation * (1-bits), rotation * bits), axis=2)
        span = np.concatenate((self.prev, tones))
        windows = np.lib.stride_tricks.sliding_window_view(span.ravel(), 2*self.LENGTH)[::2]
        scores = np.abs(np.einsum("ik,jk->ij", windows, weights.reshape(-1, 2*self.LENGTH)))
        self.prev = span[count:count+self.HALF].copy()
        return bits[scores.argmax(axis=1), self.HALF]

    def _track(self, tones, hz):
        # 同号符号修正调制频移，异号符号修正位相。载波估计由两级 AFC 提供。
        choice = np.argmax(abs(tones), axis=1)
        v = tones[np.arange(len(tones)), choice]
        c = v[1:] * v[:-1].conj() * np.exp(-2j * np.pi * hz[choice[:-1]] / BAUD_RATE)
        pairs = 2 * choice[:-1] + choice[1:]
        mask = np.arange(4)[:, None] == pairs
        corr = mask @ c
        # 扣除候选路径的调制相位，利用正反跳变估计共同漂移。
        if min(mask[1].sum(), mask[2].sum()) >= 3:
            drift = np.angle(corr.sum()) * BAUD_RATE / (2 * np.pi)
            self.residual = float(np.clip(self.residual + np.clip(0.24 * drift, -10, 10), -250, 250))
        if mask[0].sum() + mask[3].sum() >= len(tones) * 0.22:
            phi = np.exp(2j * np.pi * (self.dev - self.pilot_dev) / BAUD_RATE)
            self.history.append((corr[0] + corr[3].conj()) * phi)
            error = np.angle(sum(self.history)) * BAUD_RATE / (2 * np.pi)
            if abs(error) <= 200:
                n = len(self.history)
                self.dev = self.pilot_dev + error * n / (n + 0.4)
        err = np.angle(corr[2] + corr[1].conj()) * BASEBAND_RATE / (4 * np.pi * self.dev)
        self.phase -= np.clip(0.55 * err, -0.6, 0.6)

    def process(self, iq, final=False):
        self.pending = np.concatenate((self.pending, iq))
        out = []
        while True:
            start = math.ceil(self.phase)
            available = (len(self.pending) - start) // self.SPS
            if available < self.GROUP + self.HALF and not final:
                break
            count = min(self.GROUP, available)
            if count <= 0:
                break
            take = min(available, count + self.HALF)
            use = self.pending[start:start + take*self.SPS].reshape(take, self.SPS)
            hz = np.array([self.residual + self.dev, self.residual - self.dev])
            times = np.arange(self.SPS) + start - self.phase
            tones = use @ np.exp(-2j * np.pi * times[:, None] * hz / BASEBAND_RATE)
            if take < count + self.HALF:
                # 文件结束时忽略缺失的前视项，不补位。
                tones = np.pad(tones, ((0, count+self.HALF-take), (0, 0)))
            if self.training_left < 0 and count == self.GROUP:
                self._track(tones[:count], hz)
            out.extend(self._detect(tones, count).tolist())
            self.training_left -= count * self.SPS
            advance = math.floor(self.phase) + count * self.SPS - 1
            self.pending = self.pending[advance:]
            self.phase += count * self.SPS - advance
        return out


class FC0013Receiver:
    """两级 AFC 接收前端。样点位置以 960 kS/s 原始复样点计，end 为区间右端，不含该点。

    搜索和精估只读取环形缓冲区。回放与后续数据共用抽取相位，
    仅由 _deliver 推进解码位置。
    """
    FS = RTL_SAMPLE_RATE
    HOP = 16_384
    WIN = 12_800                   # 16 bit，抽取后 6400 点
    BINS = np.arange(-2200, 2201)
    CAPACITY = 262_144             # 约 273 ms 的 complex64 样点
    PRE_ROLL = 2 * HOP             # 首个搜索窗之前保留约 41 bit
    HISTORY = 420                  # 滤波历史为 27 + 10 × 38 = 407 点，向上对齐到 20 的倍数
    DECIM = FS // BASEBAND_RATE
    SEARCH_DELAY = 15              # 搜索支路群延迟，不能加到解调支路
    RX_DELAY = (27 + 10 * 38) / 2  # 203.5 个原始点
    LAG = 80
    FINE_N = 32 * 40
    SCORE_MIN = 26.0
    RHO_MIN = 0.08

    def __init__(self, dc_offset, rssi_offset=0.0, fm_clip=DEFAULT_FM_CLIP, joint=True):
        self.joint = joint
        if joint:
            JointFskSlicer.prepare()
        self.dc_offset = float(dc_offset)
        self.rssi_offset = float(rssi_offset)
        self.fm_clip = float(fm_clip)
        self.half = ssig.remez(31, [0, 180, 300, 480], [1, 0], fs=960, grid_density=64)
        self.half[1::2] = 0
        self.half[15] = 0.5
        box = np.ones(10) / 10
        self.cic = np.convolve(np.convolve(box, box), box)
        self.channel = ssig.remez(39, [0, 8, 17, 48], [1, 0], fs=96, grid_density=64)
        self.ring = np.empty(self.CAPACITY, dtype=np.complex64)
        self.reset_pending = False
        self.searches = self.captures = self.confirmed = self.gaps = 0
        self.joint_captures = 0
        self.max_search_ms = self.max_probe_ms = self.max_replay_ms = 0.0
        self.hop_ms = deque(maxlen=4096)
        self.late_hops = 0
        self.max_queue = 0
        self._clear()

    def _clear(self):
        self.end = 0
        self.previous = None
        self.next_raw = None
        self.safe_start = 0
        self.coarse_hz = self.fine_hz = self.rho = self.score = 0.0
        self.last_pre = self.first_replay = self.fine_start = self.gate_cursor = None
        self.batch_seen = False
        self.verified = False
        self.fm = FMDemod()
        self.rssi = -140.0

    def reset_afc(self):
        # 前台只发出请求，DSP 线程在块边界一起清除两级状态。
        self.reset_pending = True

    def _read(self, start, stop):
        if not max(0, self.end - self.CAPACITY) <= start <= stop <= self.end:
            raise ValueError("所需 IQ 已不在连续缓存内")
        a = start % self.CAPACITY
        b = a + stop - start
        if b <= self.CAPACITY:
            return self.ring[a:b]
        return np.concatenate((self.ring[a:], self.ring[:b - self.CAPACITY]))

    @staticmethod
    def _rotate(x, hz, first, fs):
        # 只对起点取模。分块、重算滤波历史和回放使用同一个时间原点。
        cycles = ((first * hz) % fs) / fs + np.arange(len(x)) * (hz / fs)
        return x * np.exp(-2j * np.pi * cycles)

    def _spectrum_score(self):
        start = self.end - self.WIN - 30
        raw = self._read(start, self.end)
        if not np.all(np.isfinite(raw)) or not np.any(raw != raw[0]):
            return None
        if self.dc_offset == 240_000:
            phases = np.array([1, -1j, -1, 1j], dtype=np.complex64)
            x = raw * phases[(np.arange(len(raw)) + start) % 4]
        else:
            x = self._rotate(raw, self.dc_offset, start, self.FS)
        # 截取 [30, 30 + WIN) 对应的有效输出，排除尾部补零。
        y = ssig.upfirdn(self.half, x, down=2)[15:15 + self.WIN // 2]
        ps = np.abs(np.fft.fft(y)) ** 2
        k = self.BINS
        floor = max(1e-12, float(np.median(ps[k])))
        return sum(np.minimum(ps[k - m], ps[k + m]) for m in (40, 48, 56, 64)) / floor

    def _baseband(self, first, coarse_hz):
        """返回原始时标 first, first+20, ... < end 的有效输出，不使用未来补零。"""
        assert first % self.DECIM == 0 and first >= self.HISTORY
        if first >= self.end:
            return np.empty(0, dtype=np.complex128)
        a = first - self.HISTORY
        x = self._rotate(self._read(a, self.end), self.dc_offset + coarse_hz, a, self.FS)
        mid = ssig.upfirdn(self.cic, x, down=10)
        out = ssig.upfirdn(self.channel, mid, down=2)
        count = (self.end - first + self.DECIM - 1) // self.DECIM
        offset = self.HISTORY // self.DECIM
        return out[offset:offset + count]

    @classmethod
    def _fine(cls, y):
        """32 bit 连续前导，80 点相关主值与 600 Hz 整周消歧。"""
        a, b = y[:-cls.LAG], y[cls.LAG:]
        denom = math.sqrt(float(np.vdot(a, a).real * np.vdot(b, b).real))
        if denom < 1e-12 or not math.isfinite(denom):
            return None
        corr = np.vdot(a, b)
        rho = float(abs(corr) / denom)
        if rho < cls.RHO_MIN:
            return None
        # 前后两个半窗均需通过相关性检查，排除突发边缘的局部峰值。
        for part in np.split(y, 2):
            left, right = part[:-cls.LAG], part[cls.LAG:]
            energy = math.sqrt(float(np.vdot(left, left).real * np.vdot(right, right).real))
            if energy < 1e-12 or abs(np.vdot(left, right)) < 0.05 * energy:
                return None
        principal = float(np.angle(corr)) * BASEBAND_RATE / (2 * np.pi * cls.LAG)

        # 先在副本上消除主值，再把相隔一个前导周期的复数相干叠加。
        # 600 Hz 的整周歧义不影响叠加。先叠加后鉴频可减少弱信号加性噪声的偏置。
        cycles = y.reshape(-1, cls.LAG)
        rotation = np.exp(-1j * np.angle(corr) * np.arange(len(cycles)))
        pilot = (cycles * rotation[:, None]).mean(axis=0)
        pilot *= np.exp(-1j * np.angle(corr) * np.arange(cls.LAG) / cls.LAG)
        folded = pilot * np.roll(pilot.conj(), 1)
        hz = np.angle(folded) * (BASEBAND_RATE / (2 * np.pi))
        half_diff = (hz[:40] - hz[40:]) * 0.5
        peak = abs(np.mean(half_diff * np.exp(-2j * np.pi * np.arange(40) / 80)))
        if not 800 < peak < 4700:
            return None
        # 用频率的四分位数差检查调制频移。
        low, high = np.percentile(hz, (25, 75))
        if not 1600 < (high - low) / 2 < 7500:
            return None
        # 相隔 40 点的两个半周期调制相反。直接相乘（不取共轭），
        # 理想 FSK 的调制相位相消，剩余 600q Hz 在乘积中变成 1200q。
        # 比较 q=0、±1，额外两个旁瓣只用于排除超出消歧范围的错峰。
        product = pilot[:40] * pilot[40:]
        basis = np.exp(-2j * np.pi * np.arange(-2, 3)[:, None] * np.arange(40) / 40)
        strengths = np.abs(basis @ product)
        q = int(np.argmax(strengths)) - 2
        if abs(q) > 1 or strengths.max() < 0.45 * np.abs(product).sum():
            return None
        return principal + 600 * q, rho

    def _probe(self, scores):
        # 按两窗覆盖区间的中点定位连续 32 bit 的精估段，并补偿解调支路群延迟。
        start = self.end - self.HOP - self.WIN - self.SEARCH_DELAY
        middle = start + (self.HOP + self.WIN) // 2
        fine_first = round((middle + self.RX_DELAY) / self.DECIM) * self.DECIM \
                     - self.FINE_N // 2 * self.DECIM
        replay = max(self.HISTORY, self.safe_start, start - self.PRE_ROLL)
        first = (replay + self.DECIM - 1) // self.DECIM * self.DECIM
        if first > fine_first:
            return None
        i = (fine_first - first) // self.DECIM
        for _ in range(3):
            k = int(np.argmax(scores))
            score = float(scores[k])
            if score < self.SCORE_MIN:
                break
            scores[max(0, k-2):k+3] = 0
            coarse = float(self.BINS[k] * 75)
            bb = self._baseband(first, coarse)
            section = bb[i:i + self.FINE_N]
            if len(section) != self.FINE_N:
                continue
            result = self._fine(section)
            if result is not None:
                fine, rho = result
                return first, bb, coarse, fine, rho, score, fine_first
        return None

    def _deliver(self, bb, decoder, gate):
        if not len(bb):
            return
        # 按原始样点位置计算精校相位，精估段随完整前导一起送入解码器。
        t0 = (self.next_raw - self.RX_DELAY) / self.DECIM
        iq = self._rotate(bb, self.fine_hz, t0, BASEBAND_RATE).astype(np.complex64)
        initial = self.next_raw == self.first_replay
        if initial:
            train = (self.fine_start - self.first_replay) // self.DECIM
            region = slice(train, train + self.FINE_N)
        # 首次功率测量使用精估段。等待门限确认时只移动测量位置，
        # 通过后从缓存起点送入全部待解码样点。
        if self.gate_cursor is None:
            meter = iq[region] if initial else iq
        else:
            meter = iq[(self.gate_cursor - self.next_raw) // self.DECIM:]
        limit = self.next_raw + len(bb) * self.DECIM
        self.rssi = 10 * math.log10(float(np.vdot(meter, meter).real) / len(meter) + 1e-12) + self.rssi_offset
        if gate is not None and gate.enabled and not gate.auto:
            if not gate.update(self.rssi, len(meter), BASEBAND_RATE):
                if (initial and gate.state == "ARM" and
                        self.end + self.HOP - self.next_raw + self.HISTORY <= self.CAPACITY):
                    self.gate_cursor = limit
                else:
                    decoder.reset_receiver_state()
                    self.next_raw = self.gate_cursor = None
                return
        self.gate_cursor = None
        if initial:
            periods = iq[region].reshape(-1, self.LAG)
            if self.joint and decoder.detector == "tone" and UI_STATE["strict_filter"]:
                decoder.joint_slicer = JointFskSlicer.train(iq[region], train, self.rho)
                if decoder.joint_slicer is not None:
                    decoder.joint_probe = _JointFrameProbe(decoder)
                    self.joint_captures += 1
            # 16 周期均值在纯噪声下的期望功率约为总功率的 1/16。
            # 载波起跳或仍在漂移时不可冻结双音中心，继续用原检测器逐块跟踪。
            coherent = np.mean(abs(periods.mean(axis=0)) ** 2)
            if coherent * len(periods) >= 3 * np.mean(abs(periods) ** 2):
                decoder.fc_training = (region, self.rho)
        self.next_raw = limit
        pcm = self.fm.process(iq)
        if self.fm_clip > 0:
            np.clip(pcm, -self.fm_clip, self.fm_clip, out=pcm)
        seen = decoder.good_lbj
        batch = decoder.batch_no
        busy = decoder.state == 1 or decoder.in_message
        decoder.process_chunk(pcm, dc_used=0.0, iq=iq)
        if busy or decoder.batch_no != batch or decoder.state == 1 or decoder.in_message:
            # 从已交付位置扣除待判决及前视样点，保留下一次捕获所需的前导。
            consumed = self.next_raw
            if decoder.joint_selected:
                queued = len(decoder.joint_slicer.pending)
                if decoder.state == 0 and not decoder.in_message:
                    queued += min(decoder.idle_bits, JointFskSlicer.GROUP) * JointFskSlicer.SPS
                consumed -= queued * self.DECIM
            self.safe_start = max(self.safe_start, consumed)
            self.batch_seen = True
        if decoder.good_lbj > seen and not self.verified:
            self.verified = True
            self.confirmed += 1
        if decoder.unlock_event and not decoder.in_message and not decoder.joint_busy:
            decoder.reset_receiver_state()
            self.next_raw = None
            if gate is not None:
                gate.reset()

    def _step(self, decoder, gate, full):
        started = time.perf_counter()
        now = self._spectrum_score() if full else None
        scores = None
        if now is not None and self.previous is not None:
            scores = self.previous + now
            # 相邻两个窗口都达到最低分数才允许触发。
            scores[np.minimum(self.previous, now) < 7] = 0
        self.previous = now
        self.searches += int(full)
        self.max_search_ms = max(self.max_search_ms, (time.perf_counter() - started) * 1e3)
        probing = self.next_raw is None or (
            self.gate_cursor is None and decoder.state == 0 and not decoder.in_message and not decoder.joint_busy and
            (self.batch_seen or self.end - self.last_pre > 3 * self.HOP)
        )
        candidate = None
        if probing and scores is not None and scores.max() >= self.SCORE_MIN:
            started = time.perf_counter()
            candidate = self._probe(scores)
            self.max_probe_ms = max(self.max_probe_ms, (time.perf_counter() - started) * 1e3)
        if candidate is not None:
            first, bb, coarse, fine, rho, score, fine_first = candidate
            self.last_pre = self.end
            # 同一前导只初始化一次 DPLL，避免重复回放。
            if (self.next_raw is None or self.batch_seen
                    or abs((coarse + fine) - (self.coarse_hz + self.fine_hz)) > 1500):
                self.first_replay = self.next_raw = first
                self.fine_start = fine_first
                self.coarse_hz, self.fine_hz, self.rho, self.score = coarse, fine, rho, score
                self.captures += 1
                self.batch_seen = False
                self.verified = False
                self.fm = FMDemod()
                decoder.reset_receiver_state()
                decoder.locked = True
                started = time.perf_counter()
                self._deliver(bb, decoder, gate)
                self.max_replay_ms = max(self.max_replay_ms, (time.perf_counter() - started) * 1e3)
                return
        if self.next_raw is not None:
            self._deliver(self._baseband(self.next_raw, self.coarse_hz), decoder, gate)

    def feed(self, iq, decoder, gate=None, gap=False):
        """接收任意长度的连续输入，调度间隔与 TCP 分包、文件读取边界无关。"""
        valid = bool(np.isfinite(iq).all())
        if gap or self.reset_pending or not valid:
            self.reset_pending = False
            self._clear()
            self.gaps += 1
            decoder.reset_receiver_state()
            if gate is not None:
                gate.reset()
            if not valid:
                return
        pos = 0
        while pos < len(iq):
            n = min(len(iq) - pos, self.HOP - self.end % self.HOP)
            a = self.end % self.CAPACITY
            self.ring[a:a+n] = iq[pos:pos+n]
            self.end += n
            pos += n
            if self.end % self.HOP == 0:
                started = time.perf_counter()
                self._step(decoder, gate, True)
                ms = (time.perf_counter() - started) * 1e3
                self.hop_ms.append(ms)
                if ms > self.HOP * 1e3 / self.FS:
                    self.late_hops += 1

    def finish(self, decoder, gate=None):
        """处理文件末尾的剩余样点和待判决符号，不向搜索窗补零。"""
        if self.end % self.HOP and self.next_raw is not None:
            self._step(decoder, gate, False)
        if decoder.joint_slicer is not None:
            seen = decoder.good_lbj
            decoder._feed_joint(np.empty(0, dtype=np.complex64), final=True)
            if not self.verified and decoder.good_lbj > seen:
                self.verified = True
                self.confirmed += 1

    def dashboard(self, decoder, gate):
        active = self.next_raw is not None
        fixed = gate is not None and gate.enabled and not gate.auto
        state = ("已验证" if self.verified else "候选") if active else "宽搜"
        DASHBOARD_DATA.update(
            rssi=self.rssi if active else -140.0,
            rssi_gate=gate.state if fixed else state,
            rssi_hold_ms=gate.hold_left_ms if fixed else 0.0,
            afc_hz=self.coarse_hz + self.fine_hz, afc_err_hz=self.fine_hz,
            afc_coarse=self.coarse_hz, afc_score=self.score, fc_rho=self.rho,
            fc_state=state, afc_locked=active and self.verified,
            fc_gaps=self.gaps, fc_queue=self.max_queue, fc_late=self.late_hops,
            afc_frozen=decoder.afc_frozen,
            tone="联合" if decoder.joint_selected else "双音" if decoder.tone_active else "鉴频" if active else "",
        )


class SDRFrontendFSK:
    def __init__(self, sample_rate=RTL_SAMPLE_RATE, halfband_n=HALFBAND_STAGES, mid_rate=MID_RATE,
                 dc_offset=DEFAULT_DC_OFFSET_HZ, user_offset=0.0, bw=DEFAULT_BW_KHZ*1e3,
                 rssi_offset=0.0, afc_enable=True, afc_max_hz=DEFAULT_AFC_MAX_HZ,
                 afc_gain=0.45, afc_max_step=350.0, afc_fast_acquire=True,
                 bw_narrow=DEFAULT_BW_NARROW_KHZ*1e3, afc_mode="bit", fm_clip=DEFAULT_FM_CLIP):
        self.rssi_offset = rssi_offset
        self.afc_mode = "block" if str(afc_mode).lower() == "block" else "bit"
        self.fm_clip = float(fm_clip or 0.0)
        self.last_dc_used = 0.0
        self.base_ddc = float(dc_offset + user_offset)
        self.iq_corr = IQCorrector()
        self.ddc = DDC(sample_rate, self.base_ddc)
        self.hbs = [HalfbandDec(63) for _ in range(halfband_n)]
        self.ch_flt = ChannelFilter(mid_rate, bw)
        self.fir_dec = FIRDec(mid_rate, BASEBAND_RATE)
        self.fm = FMDemod()
        self.afc = PreambleAFC(BASEBAND_RATE, self.base_ddc, max_afc_hz=afc_max_hz,
                               loop_gain=afc_gain, max_step_hz=afc_max_step,
                               fast_acquire=afc_fast_acquire)
        self.afc.enabled = bool(afc_enable)
        self._acq_pool = []      # 比特级 AFC 第一次修正前的候选估计 (归一化鉴频均值)

        # 宽带用于捕获，窄带用于解码。宽带支路补偿窄带滤波器的群延迟。
        self.bw = float(bw)
        self.bw_narrow = float(bw_narrow or 0.0)
        self.nar_flt = None; self.fm_n = None; self.wide_delay = None
        # 双音检测和鉴频使用同一路、同一时刻的 IQ。
        self.last_iq = None
        self.wide_iq_delay = None
        if self.afc.enabled and 0.0 < self.bw_narrow < self.bw:
            self.nar_flt = ChannelFilter(BASEBAND_RATE, self.bw_narrow)
            self.fm_n = FMDemod()
            self.wide_delay = DelayLine((len(self.nar_flt.h) - 1) // 2)
            # 宽带 IQ 与鉴频信号使用相同的延迟。
            self.wide_iq_delay = DelayLine((len(self.nar_flt.h) - 1) // 2, dtype=np.complex64)
            # 窄带可容忍的残余频偏：±4.5k 频偏 + ~1.5k 余量 要落在 bw_narrow/2 内
            self.narrow_tol_hz = max(1000.0, self.bw_narrow / 2.0 - 6000.0)
        else:
            self.narrow_tol_hz = 0.0
        self.last_path = "W"
        self.last_rssi_n = None

        ch = f"{sample_rate/1e3:.0f}k→DDC({self.base_ddc/1e3:+.0f}k+AFC)"
        if halfband_n > 0:
            ch += f"→HB×{halfband_n}→{mid_rate/1e3:.0f}k"
        ch += f"→CH({bw/1e3:.1f}k)→FIR÷{mid_rate//BASEBAND_RATE}→{BASEBAND_RATE/1e3:.0f}k"
        if self.nar_flt is not None:
            ch += f"→[宽{bw/1e3:.0f}k捕获 | 窄{self.bw_narrow/1e3:.0f}k解码]→FM→AFC/DC"
        else:
            ch += "→FM→AFC/DC"
        self.chain_desc = ch

    def _use_narrow(self):
        """判断残余频偏是否在窄带容限内。

        优先使用前导估计。缺少前导估计时，宽带均值的判定门限为容限的 75%。
        """
        if self.nar_flt is None:
            return False
        r = self.afc.resid_hz
        if r is not None:
            return abs(r) <= self.narrow_tol_hz
        b = self.afc.blk_err_w_hz
        return b is None or abs(b) <= 0.75 * self.narrow_tol_hz

    def process(self, iq, rssi_gate=None, afc_frozen=False):
        """返回归一化基带、平均 RSSI（dB）及门控状态。

        冻结期间保持频偏估计和当前解码路径。
        """
        x = self.iq_corr.process(iq)
        x = self.ddc.process(x)
        for h in self.hbs:
            x = h.process(x)
        x = self.ch_flt.process(x)
        x = self.fir_dec.process(x)

        rssi = float(10.0 * np.log10(np.vdot(x, x).real / max(1, len(x)) + 1e-12) + self.rssi_offset)
        y = self.fm.process(x)
        y_n = None; rssi_n = None
        xn = None
        xw = x
        if self.nar_flt is not None:
            xn = self.nar_flt.process(x)
            rssi_n = float(10.0 * np.log10(np.vdot(xn, xn).real / max(1, len(xn)) + 1e-12) + self.rssi_offset)
            y_n = self.fm_n.process(xn)
            y = self.wide_delay.process(y)
            xw = self.wide_iq_delay.process(x)
        self.last_rssi_n = rssi_n
        rx_active = True
        if rssi_gate is not None:
            rx_active = rssi_gate.update(rssi, len(y), BASEBAND_RATE, rssi_n_db=rssi_n)
        y_w, y_n = self.afc.process_dual(y, y_n, self.ddc,
                                         update_allowed=(rx_active and not afc_frozen),
                                         nco_update=(self.afc_mode == "block"))
        self.last_dc_used = self.afc.dc_used
        if afc_frozen:
            use_n = (self.last_path == "N") and y_n is not None   # 包内不切换路径
        else:
            use_n = y_n is not None and self._use_narrow()
        self.last_path = "N" if use_n else "W"
        out = y_n if use_n else y_w
        # 与 out 同一路、同一时刻的 IQ，给双音判决用
        if use_n:
            self.last_iq = xn
        else:
            self.last_iq = xw
        if self.fm_clip > 0.0:
            # 限制鉴频尖峰对 DPLL 判决门限的影响。
            out = np.clip(out, -self.fm_clip, self.fm_clip)
        return out, rssi, rx_active

    # 比特级 AFC 参数
    AFC_AGREE_HZ = 500.0    # 第一次修正：相邻两次估计相差不超过此值才算可靠
    AFC_REACQ_HZ = 500.0    # 同步字之前残余超过此值：按估计值全量修正，不受单步限制

    def apply_bit_afc(self, raw_list):
        """使用本块的前导鉴频均值更新频偏，返回实际修正量（Hz）。

        首次捕获要求两次相邻估计一致。捕获后，残余频偏超过 AFC_REACQ_HZ 时
        按估计值修正，否则按环路增益和最大步长跟踪。
        """
        a = self.afc
        if not a.enabled:
            return 0.0
        if raw_list is None:
            return 0.0
        if not isinstance(raw_list, (list, tuple)):
            raw_list = [raw_list]
        if len(raw_list) == 0:
            return 0.0
        scale = a.fs * 0.5                       # 归一化鉴频值 → Hz
        max_norm = 2.0 * a.max_afc_hz / a.fs
        if not a.acquired:
            # 首次捕获前本振频率不变，可合并相邻块的估计。
            self._acq_pool.extend(float(v) for v in raw_list)
            self._acq_pool = self._acq_pool[-8:]
            pair = None
            for k in range(len(self._acq_pool) - 1, 0, -1):
                e_prev = self._acq_pool[k - 1] * scale
                e_this = self._acq_pool[k] * scale
                if abs(e_this - e_prev) <= self.AFC_AGREE_HZ:
                    pair = (self._acq_pool[k - 1], self._acq_pool[k])
                    break
            if pair is None:
                # 还没有两次一致的估计，暂不修正
                a.last_err_hz = float(np.clip(raw_list[-1] * scale, -a.max_afc_hz, a.max_afc_hz))
                return 0.0
            raw_mean = 0.5 * (pair[0] + pair[1])
            f_err = float(np.clip(raw_mean * scale, -a.max_afc_hz, a.max_afc_hz))
            step = f_err
            a.acquired = True
            self._acq_pool = []
        else:
            raw_mean = float(np.mean(raw_list))
            f_err = float(np.clip(raw_mean * scale, -a.max_afc_hz, a.max_afc_hz))
            if abs(f_err) > self.AFC_REACQ_HZ:
                step = f_err
            else:
                step = float(np.clip(a.loop_gain * f_err, -a.max_step_hz, a.max_step_hz))
        new = float(np.clip(a.afc_hz + step, -a.max_afc_hz, a.max_afc_hz))
        delta = new - a.afc_hz
        if abs(delta) >= 5.0:
            a.afc_hz = new
            self.ddc.set_offset(self.base_ddc + a.afc_hz)
        else:
            delta = 0.0
        # NCO 移动 delta 后原始鉴频 DC = raw_mean - delta·2/fs，直接设为新的 FM 域 DC
        a.dc_norm = float(np.clip(raw_mean - delta * 2.0 / a.fs, -max_norm, max_norm))
        a.resid_hz = f_err - delta
        a.last_err_hz = f_err
        a.est_path = "B"
        return delta

    def clear_acquire(self):
        """清除捕获状态并保持本振频率，下次捕获重新确认前导。"""
        self.afc.acquired = False
        self._acq_pool = []

    def reset_afc(self):
        """清除 AFC 补偿并恢复初始数字下变频偏置。"""
        self.afc.reset()
        self._acq_pool = []
        self.ddc.set_offset(self.base_ddc)

    def consume_afc_updated(self):
        updated = bool(self.afc.updated)
        self.afc.updated = False
        return updated

# ═══════════════════════════════════════════════════════════
#  rtl_tcp 数据源
# ═══════════════════════════════════════════════════════════
class RTLTcpSource:
    def __init__(self, host, port, freq_hz, sample_rate, block_size, dc_offset=0.0,
                 gain_db=None, tuner="AUTO"):
        self.host=host; self.port=port; self.freq_hz=freq_hz
        self.requested_gain = gain_db
        self.tuner_override = tuner
        self.gains = None
        self.dc_offset=dc_offset  # 目标频率与硬件调谐中心的差值，单位 Hz
        self.sample_rate=sample_rate; self.block_size=block_size
        self._q=queue.Queue(maxsize=15); self._running=False
        self._thread=None; self._sock=None; self._error=None
        self.dropped=0   # 接收队列写入超时丢弃的块数
        self._generation = 0
        self._last_block = None
        self.gap = False

    def set_freq(self, target_freq):
        """将目标频率减去 dc_offset 后写入调谐器，单位 Hz。"""
        hw_freq = target_freq - self.dc_offset
        self.freq_hz = hw_freq
        self._send_cmd(CMD_SET_FREQ, int(hw_freq))
        self._generation += 1
    def _write_gain(self, table, db):
        step = table.nearest(db)
        if not self._send_cmd(CMD_SET_GAINMODE, 1) or not self._send_cmd(CMD_SET_GAIN, step):
            raise ConnectionError("增益指令未发出，请检查 rtl_tcp 连接")
        return step / 10

    def set_gain(self, g):
        if self.gains is None:
            raise RuntimeError("等待 rtl_tcp 设备握手")
        selected = self._write_gain(self.gains, g)
        self.requested_gain = g
        DASHBOARD_DATA["gain"] = selected
        return selected

    def _configure(self, header):
        table = TunerGains(header, self.tuner_override)
        self._send_cmd(CMD_SET_SAMPLERATE, self.sample_rate)
        self._send_cmd(CMD_SET_FREQ, int(self.freq_hz))
        selected = self._write_gain(table, self.requested_gain) if table.steps else None
        self._send_cmd(CMD_SET_FREQCORR, int(DASHBOARD_DATA.get("ppm", PPM)))
        self._send_cmd(CMD_SET_AGC, 0)
        DASHBOARD_DATA.update(tuner_name=table.name, gain=selected, gain_note=table.note)
        self.gains = table

    def set_ppm(self, p):
        self._send_cmd(CMD_SET_FREQCORR,int(p))
        self._generation += 1

    def _start_android_driver(self):
        uri=f"iqsrc://-a 127.0.0.1 -p {self.port} -s {int(self.sample_rate)} -f {int(self.freq_hz)} -T 0"
        try: subprocess.run(["am","start","-a","android.intent.action.VIEW","-d",uri],
                stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL,timeout=2); time.sleep(3.0)
        except: pass

    def _reader_task(self):
        chunk_bytes=self.block_size*2
        try:
            self._sock=socket.socket(socket.AF_INET,socket.SOCK_STREAM)
            self._sock.settimeout(5.0); self._sock.connect((self.host,self.port))
            hdr=b''
            while len(hdr)<12:
                buf=self._sock.recv(12-len(hdr))
                if not buf: self._error="TCP连接断开"; return
                hdr+=buf
            self._configure(hdr)
            self._sock.settimeout(None)
            stream=self._sock.makefile('rb')
            seq = 0
            while self._running:
                epoch = self._generation
                data=stream.read(chunk_bytes)
                if not data:
                    if self._running: self._error="rtl_tcp 服务端已断开"; break
                seq += 1
                if len(data)<chunk_bytes or epoch != self._generation:
                    continue
                iq=np.frombuffer(data,dtype=np.uint8).astype(np.float32)
                iq_c=(iq[0::2]-127.5)/128.0+1j*(iq[1::2]-127.5)/128.0
                try: self._q.put((epoch, seq, iq_c.astype(np.complex64)), timeout=1.0)
                except queue.Full: self.dropped+=1
        except ConnectionRefusedError: self._error="连接被拒，请检查 rtl_tcp 和 USB 授权"
        except Exception as e:
            if self._running: self._error=f"网络异常: {e}"

    def _send_cmd(self, cmd_id, param):
        if not self._sock:
            return False
        try:
            self._sock.sendall(struct.pack(">BI", cmd_id, param & 0xFFFFFFFF))
            return True
        except OSError:
            return False
    def qdepth(self): return self._q.qsize()
    def open(self):
        self.gains = None
        DASHBOARD_DATA.update(tuner_name="等待握手", gain=None, gain_note="")
        self._running=True; self._start_android_driver()
        self._thread=threading.Thread(target=self._reader_task,daemon=True); self._thread.start()
    def read(self):
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline:
            if self._error and self._q.empty():
                raise RuntimeError(self._error)
            try:
                epoch, seq, iq = self._q.get(timeout=0.5)
            except queue.Empty:
                continue
            if epoch != self._generation:
                continue
            self.gap = self._last_block is not None and self._last_block != (epoch, seq - 1)
            self._last_block = (epoch, seq)
            return iq
        raise RuntimeError("等待数据流超时，请检查 USB 连接与授权")
    def close(self):
        self._running=False
        if self._sock:
            try: self._sock.close()
            except: pass
        if self._thread and self._thread.is_alive(): self._thread.join(timeout=2.0)

# ═══════════════════════════════════════════════════════════
#  DPLL + LBJ 解码
# ═══════════════════════════════════════════════════════════
def _popcount32(x):
    x=(x&0xFFFFFFFF); x=x-((x>>1)&0x55555555); x=(x&0x33333333)+((x>>2)&0x33333333)
    x=(x+(x>>4))&0x0F0F0F0F; return ((x*0x01010101)>>24)&0xFF
def _calc_syndrome(d31):
    r=0
    for i in range(30,-1,-1):
        fb=(r>>9)&1; r=((r<<1)|((d31>>i)&1))&0x3FF
        if fb: r^=0x369
    return r
def _build_syndrome_lut(): return {_calc_syndrome(1<<p):p for p in range(31)}
def _build_syndrome_lut2():
    """BCH(31,21) dmin=5：所有 1/2 bit 错误图样的伴随式互不相同且非零。
    返回 {syndrome: (31bit 错误掩码, 错误位数)}，共 31+465=496 项。"""
    lut={}
    for p in range(31):
        lut[_calc_syndrome(1<<p)]=(1<<p,1)
    for p in range(31):
        for q in range(p+1,31):
            m=(1<<p)|(1<<q); syn=_calc_syndrome(m)
            if syn in lut or syn==0:
                raise RuntimeError("BCH 2-bit 伴随式冲突，生成多项式不符")
            lut[syn]=(m,2)
    return lut

def _dpll_process_chunk(bb, n, nco_phase, nco_step, pll_int, pk_mx, pk_mn, lh, lc, hyst=0.03,
                        fixed_th=None):
    """按 DPLL 时钟判决比特，并返回各比特在块内的采样下标。

    fixed_th 为 None 时取跟踪峰值的中点。固定门限下仍跟踪峰值以计算迟滞量。
    """
    import array as _arr
    bits = _arr.array('b'); ba = bits.append
    idxs = _arr.array('i'); ia = idxs.append
    use_fixed = fixed_th is not None
    fth = float(fixed_th) if use_fixed else 0.0
    _ph = nco_phase; _int = pll_int; _mx, _mn = pk_mx, pk_mn; _lh, _lc = lh, lc
    MD = nco_step * 0.02; step = nco_step
    bbl = bb.tolist() if hasattr(bb, 'tolist') else list(bb)
    for i in range(n):
        val = bbl[i]
        ha = max(1e-6, (_mx - _mn) * 0.5)
        if val > _mx:
            _mx = val
        else:
            _mx -= ha * 0.0005
        if val < _mn:
            _mn = val
        else:
            _mn += ha * 0.0005

        th = fth if use_fixed else (_mx + _mn) * 0.5
        amp = max(1e-6, _mx - _mn)
        # 迟滞随 FM 摆幅自适应，并限制上下限。
        h = max(0.006, min(hyst, 0.15 * amp))
        if val > th + h:
            hb = 1
        elif val < th - h:
            hb = 0
        else:
            hb = _lh

        if hb != _lh:
            err = _ph
            if err > 0.5:
                err -= 1.0
            _int += 0.005 * err
            if _int > MD:
                _int = MD
            elif _int < -MD:
                _int = -MD
            _ph -= 0.1 * err + _int
        _lh = hb; _ph += step
        if _ph > 0.5:
            if _lc == 0:
                ba(1 - hb)
                ia(i)
            _lc = 1
        else:
            _lc = 0
        if _ph >= 1.0:
            _ph -= 1.0
    return (bits.tolist(), _ph, _int, _mx, _mn, _lh, _lc, idxs.tolist())

class ToneDetector:
    """根据前导估计两路单音频率，按能量差生成软判决值。

    update_estimate 从 Welch 功率谱提取两处峰值，用峰间距的一半估计频移，
    用峰值频率的平均值修正中心频率。估计无效时，解码器使用平滑后的鉴频输出。
    soft 在各单音附近按一个比特的时长积分，取两组峰值功率的归一化差，
    并按 dev / (fs / 2) 缩放到与鉴频输出相同的量纲。
    """
    def __init__(self, fs, baud_rate):
        self.fs = float(fs)
        self.nb = int(round(fs / baud_rate))                  # 每比特的样点数
        self.box = np.ones(self.nb, dtype=np.float64) / self.nb
        n_side = int(round(TONE_GRID_HZ / TONE_GRID_STEP_HZ))
        self.grid = np.arange(-n_side, n_side + 1) * TONE_GRID_STEP_HZ
        self.n_grid = len(self.grid)
        self.reset()

    def reset(self):
        """清除双音频率估计、本振相位和滤波器状态。"""
        self.psd = None
        self.grid_weights = None
        self.dev_hz = None
        self.center_hz = 0.0
        self.valid = False
        self.n_est = 0
        # 每个滤波器的本振相位 (前 n_grid 个为高端单音，后 n_grid 个为低端单音)
        self.phase = np.zeros(2 * self.n_grid)
        self.zi = np.zeros((2 * self.n_grid, self.nb - 1), dtype=np.complex128)
        self.warm = False

    def _peak(self, f, p, lo, hi):
        """在 [lo, hi] Hz 内找功率谱峰值，对数抛物线插值，返回 (频率, 峰值功率)。"""
        idx = np.where((f >= lo) & (f <= hi))[0]
        i = int(idx[int(np.argmax(p[idx]))])
        d = 0.0
        if 0 < i < len(p) - 1:
            a = np.log(p[i - 1] + 1e-30)
            b = np.log(p[i] + 1e-30)
            c = np.log(p[i + 1] + 1e-30)
            den = a - 2.0 * b + c
            if den < 0.0:
                d = 0.5 * (a - c) / den
                d = max(-0.5, min(0.5, d))
        return float(f[i] + d * (f[1] - f[0])), float(p[i])

    def update_estimate(self, iq, fc_hz):
        """从前导 IQ 更新双音估计。fc_hz 为前端残余频偏，单位 Hz。"""
        if iq is None or len(iq) < 4 * self.nb:
            return
        k = np.arange(len(iq))
        z = iq.astype(np.complex128) * np.exp(-2j * np.pi * fc_hz / self.fs * k)
        f, p = ssig.welch(z, fs=self.fs, window="boxcar", nperseg=self.nb, noverlap=self.nb // 2,
                          nfft=12 * self.nb, return_onesided=False, detrend=False, scaling="density")
        f = np.fft.fftshift(f)
        p = np.fft.fftshift(p)
        if self.psd is None:
            self.psd = p
        else:
            self.psd = 0.5 * self.psd + 0.5 * p
        self.n_est += 1
        f_hi, p_hi = self._peak(f, self.psd, 2500.0, 7000.0)
        f_lo, p_lo = self._peak(f, self.psd, -7000.0, -2500.0)
        dev = 0.5 * (f_hi - f_lo)
        center = 0.5 * (f_hi + f_lo)
        med = float(np.median(self.psd[np.abs(f) <= 10000.0])) + 1e-30
        ok = True
        if dev < TONE_DEV_MIN_HZ or dev > TONE_DEV_MAX_HZ:
            ok = False
        if abs(center) > TONE_CENTER_MAX_HZ:
            ok = False
        if p_hi < TONE_PEAK_RATIO * med or p_lo < TONE_PEAK_RATIO * med:
            ok = False
        if ok:
            self.dev_hz = dev
            self.center_hz = center
        self.valid = ok

    def soft(self, iq, fc_hz):
        """返回本块的判决量 (float32，和归一化鉴频输出同量纲)。fc_hz 为前端残余频偏。"""
        n = len(iq)
        dev = self.dev_hz
        c = fc_hz + self.center_hz
        freqs = np.concatenate([c + dev + self.grid, c - dev + self.grid])
        w = 2.0 * np.pi * freqs / self.fs
        k = np.arange(1, n + 1, dtype=np.float64)
        # 保留本振相位，使积分窗在块边界处连续。
        ph = self.phase[:, None] + w[:, None] * k[None, :]
        self.phase = np.mod(ph[:, -1], 2.0 * np.pi)
        mix = iq.astype(np.complex128)[None, :] * np.exp(-1j * ph)
        y, self.zi = ssig.lfilter(self.box, [1.0], mix, axis=1, zi=self.zi)
        e = y.real * y.real + y.imag * y.imag
        if self.grid_weights is not None:
            e *= self.grid_weights
        e_hi = e[:self.n_grid].max(axis=0)
        e_lo = e[self.n_grid:].max(axis=0)
        s = (e_hi - e_lo) / (e_hi + e_lo + 1e-30)
        self.warm = True
        return (s * (dev / (self.fs * 0.5))).astype(np.float32)


class LBJRealtimeDecoder:
    def __init__(self, fs=48000, baud_rate=1200, arrival_estimator=None, bch_t=2, bch_max_2bit=1,
                 preamble_afc=True, afc_freeze=True, slicer_zero=True, addr_compat=True,
                 smooth="box", detector="tone"):
        self.arrival_estimator = arrival_estimator
        self.fs = float(fs)
        self.good_lbj = 0
        self.syndrome_lut=_build_syndrome_lut()
        self.bch_t = 2 if int(bch_t) >= 2 else 1
        self.syndrome_lut2=_build_syndrome_lut2() if self.bch_t>=2 else None
        # 按报文累计发生双比特纠错的码字数，包括地址字和消息字。负值表示不限。
        self.bch_max_2bit = int(bch_max_2bit)
        self.bch_last_fix = 0
        self.current_msg_2bit = 0
        # 在判决比特中检测交替前导，用对应的原始鉴频样点估计频偏。
        self.preamble_afc = bool(preamble_afc)
        self.PRE_BITS = 24; self.PRE_TOL = 2
        self.PRE_MASK = (1 << self.PRE_BITS) - 1
        self.PRE_A = int("10" * (self.PRE_BITS // 2), 2); self.PRE_B = self.PRE_A ^ self.PRE_MASK
        self.spb = int(round(fs / baud_rate))
        self.RB_N = 16384                                  # 原始鉴频输出环形缓冲 (约 0.34 s)
        self.rb = np.zeros(self.RB_N, dtype=np.float32); self.rb_abs = 0
        # 同步后冻结频偏和直流估计，持续到批次结束后的 64 bit。
        self.afc_freeze_on = bool(afc_freeze)
        # 启用零门限时，锁定后将 DPLL 判决门限固定为 0。
        self.slicer_zero = bool(slicer_zero)
        self._reset_v163_state()
        # 第 2 帧的详细报文地址字可按 _lbj_addr_compat 的规则接受并标记为“非标”。
        self.addr_compat = bool(addr_compat)
        self.LBJ_ADDR18 = 1234000 >> 3
        self.LBJ_DETAIL_FRAME = 2
        self.batch_lbj_func = None       # 本批短报文 (第 0 帧) 地址字的功能码，用来核对详细报文地址字
        self.current_msg_nonstd = False  # 当前报文的地址字是否按"非标"规则接受
        self.nonstd_count = 0            # 按"非标"规则接受的地址字计数 (统计用)
        # 鉴频判决可选整比特滑动平均或高斯平滑。
        # 比特级 AFC 从环形缓冲区读取平滑前的鉴频样点。
        self.smooth_mode = "gauss" if str(smooth).lower() == "gauss" else "box"
        if self.smooth_mode == "box":
            n_box = int(round(fs / baud_rate))
            taps = np.ones(n_box, dtype=np.float64)
        else:
            taps = ssig.firwin(numtaps=31, cutoff=1200, fs=fs, window=('gaussian', 7.0))
        self.b_smooth = taps / np.sum(taps)
        self.zi_smooth = ssig.lfilter_zi(self.b_smooth, 1.0) * 0.0
        # tone 在锁定且双音估计有效时使用能量判决，box 使用平滑后的鉴频信号。
        self.detector = "box" if str(detector).lower() == "box" else "tone"
        self.tone = ToneDetector(fs, baud_rate)
        self.tone_was_locked = False
        self.tone_active = False          # 本块是否用了双音判决 (界面显示用)
        # 由判决位置反推原始鉴频样点位置时需扣除的滤波延迟。
        self.GDELAY = (len(self.b_smooth) - 1) // 2
        self.nco_phase,self.nco_step=0.0,baud_rate/fs
        self.pll_integrator=0.0; self.peak_max=self.peak_min=0.0
        self.last_hard_bit=self.last_bit_clk=0
        self.SYNC_STD,self.SYNC_INV,self.IDLE_WORD=0x7CD215D8,0x832DEA27,0x7A89C197
        self.state=self.shift_reg=self.cw_bit_count=0; self.pol=1
        self.word_count=self.frame_pos=0; self.in_message=False
        self.current_addr=self.current_func=0; self.current_msg_cws_int=[]
        self.hunt_timeout=0
        # 车次配对
        self.sessions = {}            # 车次会话：键为车次号；88888/99998 为"车次#机车号"；车次未知为"?#机车号"
        self.loco_table = {}          # 机车号表：8 位机车号 → {"key": 会话键, "direction": 方向, "timestamp": 时间}
        self.batch_no = 0             # 批次号：每检到一次同步字加 1
        self.current_msg_batch = -1   # 当前报文地址字所在的批次号
        self.last_short = None        # 最近一条短报文 (含批次号)，供同批次详细报文配对
        self.last_warn_time=0.0; self.current_msg_has_error=False
        self.locos={1:'解放',3:'前进',5:'建设',6:'KD7',55:'蓝箭控车',81:'东风21',101:'东风',102:'东风2',
            103:'东风3',104:'东风4',105:'东风4客',106:'东风4C',107:'东风5',108:'东风5宽',109:'东风6',110:'东风7',
            111:'东风8',112:'东风9',113:'东风10',114:'东方红1',115:'东方红2',116:'东方红3',117:'东方红5',118:'北京',
            119:'北京宽',120:'ND2',121:'ND3',122:'ND4',123:'ND5',124:'NY5',125:'NY6',126:'NY7',
            127:'轻油',128:'东方红21',129:'东风7B',130:'东风5S',131:'东风7C',132:'东风7S',133:'工矿1',134:'工矿1F',
            135:'东风4E',136:'东风7D',137:'工矿1A',138:'东风11',139:'天安',140:'东风10F',141:'东风4D',142:'东风8B',
            143:'东风12',144:'东风7E',145:'NYJ1',146:'NZJ1',147:'NZJ2',148:'东风4DJ',149:'新曙光',150:'神州',
            151:'NJ2',152:'东风7G',153:'NDJ3',156:'东风11Z',157:'FXN3D',158:'东风11G',160:'HXN3',161:'HXN5',162:'HXN3B',
            163:'HXN5B',167:'FXN3B',169:'FXN3C',170:'FXN5C',171:'FXN3-J',201:'8G',202:'8K',203:'6G',204:'6K',
            205:'韶山1',206:'韶山3',207:'韶山4',208:'韶山5',209:'韶山6',210:'韶山3B',211:'韶山7',212:'韶山8',
            213:'韶山7B',214:'韶山7C',215:'韶山6B',216:'韶山9',217:'韶山7D',218:'DJ熊猫',219:'DJ1',220:'DJ2',
            221:'DJF',222:'蓝箭动车',223:'先锋号',224:'韶山7E',225:'韶山4G',226:'韶山3C',228:'天梭',229:'DJ4和谐',
            230:'KTT',231:'HXD1',232:'HXD2',233:'HXD3',234:'HXD1B',235:'HXD2B',236:'HXD3B',237:'HXD1C',
            238:'HXD2C',239:'HXD3C',240:'HXD1D',241:'HXD2D',242:'HXD3D',243:'FXD1B',244:'FXD2B',245:'FXD1',
            246:'FXD3',247:'FXD1-J',248:'FXD3-J',249:'KZ25TA',251:'KZ25TB',252:'HXD1D-J',254:'FXD1H',300:'雪域神州',301:'CRH1',302:'CRH2',303:'CRH3',304:'CRH380AL',305:'CRH5',
            306:'CRH380A',307:'CRH380B',308:'CRH380C',309:'CRH380D',310:'CRH6A',311:'CR400AF',312:'CR400BF',
            313:'CR300AF',314:'CR300BF',315:'CRH2E',316:'CRH6F',330:'CJ1',331:'CJ2',332:'CJ3',333:'CJ4',
            334:'CJ5',335:'CJ6',400:'GCD-1000J',403:'GX-160'}

    def reset_dpll_soft(self):
        """复位 DPLL 判决状态，保留 POCSAG 帧和 LBJ 报文状态。"""
        self.nco_phase = 0.0
        self.pll_integrator = 0.0
        self.peak_max = 0.0
        self.peak_min = 0.0
        self.last_hard_bit = 0
        self.last_bit_clk = 0

    def _reset_v163_state(self):
        self.joint_slicer = None
        self.joint_probe = None
        self.fc_training = None
        self.fc_tones_fixed = False
        self.pre_reg = 0; self.pre_n = 0
        self.pre_idx = deque(maxlen=self.PRE_BITS)
        self.afc_requests = []       # 本块内各次导前码估计，交给前端统一处理
        self.locked = False
        self.idle_bits = 1 << 30
        self.preamble_hits = 0
        self.quiet_bits = 0          # 距最近一次导前码检出/同步态的比特数
        self.unlock_event = False    # 锁定超时解除 (无门控时用来复位 AFC)

    @property
    def afc_frozen(self):
        return self.afc_freeze_on and (self.state == 1 or self.idle_bits < 64)

    def pop_afc_request(self):
        """取出并清空本块的前导频偏估计。没有可用估计时返回 None。"""
        r = self.afc_requests
        self.afc_requests = []
        if not r:
            return None
        return r

    def _ring_mean(self, a0, a1):
        """原始鉴频输出 [a0, a1) (绝对样点号) 的截尾均值；超出缓冲范围返回 None。"""
        if a1 <= a0 or a0 < self.rb_abs - self.RB_N or a1 > self.rb_abs:
            return None
        idx = np.arange(a0, a1) % self.RB_N
        v = self.rb[idx]
        v = v[np.isfinite(v) & (np.abs(v) < 0.95)]
        if len(v) < self.spb * 4:
            return None
        v = np.sort(v); k = len(v) // 10
        if k > 0: v = v[k:-k]
        return float(np.mean(v))

    def _preamble_bit(self, bit, abs_idx):
        self.pre_reg = ((self.pre_reg << 1) | bit) & self.PRE_MASK
        self.pre_idx.append(abs_idx)
        self.pre_n += 1
        if self.pre_n < self.PRE_BITS:
            return
        e = min(_popcount32(self.pre_reg ^ self.PRE_A), _popcount32(self.pre_reg ^ self.PRE_B))
        if e <= self.PRE_TOL:
            h = self.spb // 2
            m = self._ring_mean(self.pre_idx[0] - h, self.pre_idx[-1] + h)
            if m is not None:
                self.afc_requests.append(m)
                self.preamble_hits += 1
                self.quiet_bits = 0
            self.pre_n = 0          # 不重叠：下一次检测至少再过 24 bit

    def reset_receiver_state(self):
        """重置解调、位同步和收字状态，保留车次会话和机车号表。"""
        self._reset_v163_state()
        self.batch_lbj_func = None
        self.current_msg_nonstd = False
        # 短报文只参与同批次配对。
        self.last_short = None
        self.reset_dpll_soft()
        self.zi_smooth = ssig.lfilter_zi(self.b_smooth, 1.0) * 0.0
        self.tone.reset()
        self.tone_was_locked = False
        self.tone_active = False
        self.state = 0
        self.shift_reg = 0
        self.cw_bit_count = 0
        self.pol = 1
        self.word_count = 0
        self.frame_pos = 0
        self.in_message = False
        self.current_msg_cws_int = []
        self.current_msg_has_error = False
        self.current_msg_2bit = 0
        self.hunt_timeout = 0

    @staticmethod
    def bcd_to_hex_char(c): return {'*':'A','U':'B',' ':'C','-':'D',')':'E','(':'F'}.get(c,c)
    def extract_bcd(self, cw_list):
        chars=[]
        for cw in cw_list:
            data20=(cw>>11)&0xFFFFF
            for n in range(5):
                val=(data20>>(16-n*4))&0xF
                rev=((val&1)<<3)|((val&2)<<1)|((val&4)>>1)|((val&8)>>3)
                chars.append('0123456789*U -)('[rev])
        return ''.join(chars)
    def _lbj_addr_compat(self, raw, corrected, is_valid):
        """检查第 2 帧详细报文地址字，返回码字、有效标志和非标标志。

        优先采用通过 BCH 校验的预期地址字。兼容路径要求原始码字为地址字，
        18 位地址为 154250，整字偶校验正确。若本批次已有短报文功能码，两者须一致。
        """
        frame = (self.frame_pos - 1) // 2
        if frame != self.LBJ_DETAIL_FRAME:
            return corrected, is_valid, False
        # 规范码字，无需兼容
        if is_valid and self.bch_last_fix == 0:
            return corrected, is_valid, False
        # BCH 修正后正好就是预期的 LBJ 地址字：按规范码字处理
        if is_valid and self._is_lbj_detail_addr(corrected):
            return corrected, is_valid, False
        # 检查原始码字的数据位与偶校验
        if not self._is_lbj_detail_addr(raw):
            return corrected, is_valid, False
        if (_popcount32(raw) & 1) != 0:
            return corrected, is_valid, False
        # 采用原始数据位，不计入双比特纠错次数。
        self.bch_last_fix = 0
        self.nonstd_count += 1
        return raw, True, True

    def _is_lbj_detail_addr(self, word):
        """码字的第 1~21 位是否等于预期的 LBJ 地址字 (地址 154250，功能码与本批短报文一致)。"""
        flag = (word >> 31) & 1
        addr18 = (word >> 13) & 0x3FFFF
        func = (word >> 11) & 0x3
        if flag != 0:
            return False
        if addr18 != self.LBJ_ADDR18:
            return False
        if self.batch_lbj_func is not None and func != self.batch_lbj_func:
            return False
        return True

    def bch_decode_fast(self, cw_val):
        """解码 BCH 码字，返回纠正后的码字及有效标志。

        单比特模式只校验高 31 位。双比特模式将最低位偶校验位计入总错误位数，
        总计最多修正两位。
        """
        data31=(cw_val>>1)&0x7FFFFFFF; syn=_calc_syndrome(data31)
        self.bch_last_fix=0
        if self.bch_t<2:
            if syn==0: return cw_val,True
            fp=self.syndrome_lut.get(syn)
            if fp is not None: return ((data31^(1<<fp))<<1)|(cw_val&1),True
            return cw_val,False
        if syn==0:
            mask,w=0,0
        else:
            ent=self.syndrome_lut2.get(syn)
            if ent is None: return cw_val,False
            mask,w=ent
        fixed=((data31^mask)<<1)|(cw_val&1)
        if (_popcount32(fixed)&1)==0:
            self.bch_last_fix=w
            return fixed,True
        if w+1<=2:
            self.bch_last_fix=w+1
            return fixed^1,True
        return cw_val,False

    def _note_bch_fix(self):
        """累计本报文 2 bit 修正码字数，超过预算则按错包处理。"""
        if self.bch_last_fix>=2:
            self.current_msg_2bit+=1
            if 0<=self.bch_max_2bit<self.current_msg_2bit:
                self.current_msg_has_error=True
    def emit_warning(self, func):
        """在终端显示错包提示。"""
        now=time.time()
        if now-self.last_warn_time<1.0: return
        self.last_warn_time=now
        d=self._direction_text(func)
        DASHBOARD_DATA["warning"]=f"\033[5m\033[41m\033[97m ⚠ 探测到{d}信号 干扰严重 \033[0m"
        DASHBOARD_DATA["warning_time"]=now

    def on_display(self):
        """列车信息显示回调。批处理模式用此回调打印解析结果。"""
        pass

    def _tone_select(self, bb, iq, dc_used):
        """锁定且双音估计有效时返回能量判决值，其余情况返回鉴频判决值。"""
        self.tone_active = False
        if self.detector != "tone":
            return bb
        if self.locked and not self.tone_was_locked:
            self.tone.reset()
        if not self.locked and self.tone_was_locked:
            self.tone.reset()
        self.tone_was_locked = self.locked
        if not self.locked:
            return bb
        if iq is None or len(iq) != len(bb):
            return bb
        # 前端残余频偏 (Hz)：dc_used 是归一化鉴频值，乘 fs/2 换算成 Hz
        fc_hz = float(dc_used) * self.fs * 0.5
        if self.fc_training is not None:
            # 只用已校正的前导片段估计双音。能量积分仍从回放首点开始。
            region, rho = self.fc_training
            self.fc_training = None
            self.tone.update_estimate(iq[region], fc_hz)
            self.fc_tones_fixed = self.tone.valid
            if self.tone.valid and rho < 0.4:
                # 低相干时优先使用相关精估的中心，降低外围频点噪峰的影响。
                self.tone.center_hz = 0.0
                weight = np.exp(-0.5 * (self.tone.grid / 320.0) ** 2)
                self.tone.grid_weights = np.tile(weight, 2)[:, None]
        elif not self.fc_tones_fixed and self.state == 0 and not self.afc_frozen:
            self.tone.update_estimate(iq, fc_hz)
        if not self.tone.valid:
            return bb
        self.tone_active = True
        return self.tone.soft(iq, fc_hz)

    @property
    def joint_selected(self):
        return self.joint_slicer is not None and self.joint_probe is None

    @property
    def joint_busy(self):
        probe = self.joint_probe
        return probe is not None and (probe.state == 1 or probe.in_message)

    def _feed_joint(self, iq, final=False):
        """联合候选通过同步、地址和报文校验后，切换到联合判决结果。"""
        probe = self.joint_probe
        if probe is not None and not UI_STATE["strict_filter"]:
            self.joint_probe = self.joint_slicer = None
            return
        for bit in self.joint_slicer.process(iq, final=final):
            if probe is None:
                self.process_bit_streaming(bit)
                continue
            probe.push(bit)
            if probe.valid:
                # 清除未完成的码字，按接收顺序重放候选比特。车次会话和 IQ 位置保持不变。
                active = self.joint_slicer
                self.reset_receiver_state()
                self.joint_slicer = active
                self.locked = True
                for saved_bit in probe.history_bits:
                    self.process_bit_streaming(saved_bit)
                probe = None

    def process_chunk(self, audio_chunk, dc_used=0.0, iq=None):
        """处理一块鉴频数据和逐样点对齐的 IQ。

        dc_used 为本块已扣除的归一化直流分量，用于恢复频偏估计所需的原始鉴频值。
        未提供 IQ 时使用鉴频判决。
        """
        if self.joint_slicer is not None:
            self._feed_joint(iq)
            if self.joint_selected:
                return
        seen = self.good_lbj
        n=len(audio_chunk); base=self.rb_abs
        if n:
            raw=np.asarray(audio_chunk,dtype=np.float32)+np.float32(dc_used)
            if n>=self.RB_N:
                pos=(np.arange(base+n-self.RB_N,base+n))%self.RB_N; self.rb[pos]=raw[-self.RB_N:]
            else:
                pos=(np.arange(base,base+n))%self.RB_N; self.rb[pos]=raw
            self.rb_abs=base+n
        bb,self.zi_smooth=ssig.lfilter(self.b_smooth,[1.0],audio_chunk,zi=self.zi_smooth)
        # 持续更新平滑滤波器状态，以便切换判决方式。
        bb = self._tone_select(bb, iq, dc_used)
        fth=0.0 if (self.slicer_zero and self.locked) else None
        res=_dpll_process_chunk(bb,len(bb),self.nco_phase,self.nco_step,
            self.pll_integrator,self.peak_max,self.peak_min,self.last_hard_bit,self.last_bit_clk,
            fixed_th=fth)
        bits,self.nco_phase,self.pll_integrator,self.peak_max,self.peak_min,self.last_hard_bit,self.last_bit_clk,idxs=res
        do_pre=self.preamble_afc
        for bit,ix in zip(bits,idxs):
            if do_pre and self.state==0 and not self.afc_frozen:
                self._preamble_bit(bit, base+ix-self.GDELAY)
            self.process_bit_streaming(bit)
        if self.joint_probe is not None and self.good_lbj != seen:
            # DPLL 先解出有效报文时，停止本次突发的联合判决。
            self.joint_probe = self.joint_slicer = None

    def process_bit_streaming(self, bit):
        self.shift_reg=((self.shift_reg<<1)|bit)&0xFFFFFFFF
        # 锁定后连续 1200 bit 未检测到新前导或同步时解除锁定。
        if self.state==1: self.quiet_bits=0
        else: self.quiet_bits+=1
        if self.locked and self.quiet_bits>1200:
            self.locked=False; self.unlock_event=True
        if self.state==0:
            self.idle_bits+=1
            if _popcount32(self.shift_reg^self.SYNC_STD)<=2:
                self.pol,self.state=1,1; self.word_count=self.frame_pos=self.cw_bit_count=self.hunt_timeout=0
                self.idle_bits=0
                self.batch_lbj_func = None
                # 新的一批开始，批次号加 1
                self.batch_no += 1
            elif _popcount32(self.shift_reg^self.SYNC_INV)<=2:
                self.pol,self.state=-1,1; self.word_count=self.frame_pos=self.cw_bit_count=self.hunt_timeout=0
                self.idle_bits=0
                self.batch_lbj_func = None
                # 新的一批开始，批次号加 1
                self.batch_no += 1
            if self.in_message:
                self.hunt_timeout+=1
                if self.hunt_timeout>64: self.trigger_lbj_parse()
        elif self.state==1:
            self.cw_bit_count+=1
            if self.cw_bit_count==32:
                self.cw_bit_count=0
                raw=self.shift_reg if self.pol==1 else (~self.shift_reg&0xFFFFFFFF)
                corrected,is_bch_valid=self.bch_decode_fast(raw)
                self.frame_pos+=1; self.word_count+=1
                # 第 2 帧地址字的非标准校验位兼容
                nonstd = False
                if self.addr_compat:
                    corrected, is_bch_valid, nonstd = self._lbj_addr_compat(raw, corrected, is_bch_valid)
                if _popcount32(corrected^self.SYNC_STD)<=2:
                    self.word_count = 0
                    self.frame_pos = 0
                    self.batch_lbj_func = None
                    # 批次中途直接接上的同步字，也算新的一批
                    self.batch_no += 1
                elif _popcount32(corrected^self.IDLE_WORD)<=2:
                    if self.in_message: self.trigger_lbj_parse()
                elif (corrected>>31)==0:
                    if self.in_message: self.trigger_lbj_parse()
                    self.current_func=(corrected>>11)&0x3
                    self.current_addr=((corrected>>13)&0x3FFFF)*8+(self.frame_pos-1)//2
                    self.current_msg_cws_int=[]; self.in_message=True; self.current_msg_has_error=not is_bch_valid
                    self.current_msg_2bit=0; self._note_bch_fix()
                    # 记录本报文地址字是否按"非标"规则接受
                    self.current_msg_nonstd = nonstd
                    # 记录本报文地址字所在的批次号，用于同批次配对
                    self.current_msg_batch = self.batch_no
                    # 记录本批短报文 (第 0 帧) 地址字的功能码，供核对详细报文地址字
                    addr_frame = (self.frame_pos - 1) // 2
                    addr18 = (corrected >> 13) & 0x3FFFF
                    if is_bch_valid and addr_frame == 0 and addr18 == self.LBJ_ADDR18:
                        self.batch_lbj_func = self.current_func
                elif (corrected>>31)==1:
                    if self.in_message:
                        self.current_msg_cws_int.append(corrected)
                        if not is_bch_valid: self.current_msg_has_error=True
                        else: self._note_bch_fix()
                if self.word_count>=16: self.state=0

    def trigger_lbj_parse(self):
        self.in_message=False
        if self.current_msg_cws_int:
            if self.current_msg_has_error:
                if UI_STATE["show_err_warn"]: self.emit_warning(self.current_func)
                if UI_STATE["strict_filter"]:
                    self.current_msg_cws_int=[]; self.current_msg_has_error=False; return
            valid_for_eta = not self.current_msg_has_error
            self.decode_lbj(self.extract_bcd(self.current_msg_cws_int), valid_for_eta=valid_for_eta)
            self.current_msg_cws_int=[]; self.current_msg_has_error=False

    def check_filter_and_update_ui(self):
        hit=False
        if UI_STATE["keywords"]:
            tu=LATEST_RAW_DATA["train"].replace(" ","").upper()
            lu=LATEST_RAW_DATA["loco"].replace(" ","").upper()
            for kw in UI_STATE["keywords"]:
                ku=kw.replace(" ","").upper()
                if ku and ku in lu: hit=True; break
                if ku and tu:
                    if ku==tu: hit=True; break
                    kw_n=re.search(r'\d+',ku); tr_n=re.search(r'\d+',tu)
                    if kw_n and tr_n and kw_n.group(0)==tr_n.group(0):
                        if ku.isdigit(): hit=True; break
                        elif not re.sub(r'\d+','',tu): hit=True; break
        if UI_STATE["keywords"] and UI_STATE["filter_mode"]=="strict" and not hit: return False
        DASHBOARD_DATA.update(LATEST_RAW_DATA)
        DASHBOARD_DATA["category"]=get_train_category(DASHBOARD_DATA["train"],DASHBOARD_DATA["is_detailed"])
        DASHBOARD_DATA["is_hit"]=hit
        valid=DASHBOARD_DATA["train"]!="----"
        want=(not UI_STATE["keywords"]) or DASHBOARD_DATA["is_hit"]
        if valid and want:
            self.on_display()
        return True

    # ═══════════════════════════════════════════════════════
    #  车次配对
    #  详细报文不含数字车次。优先匹配同批次的短报文，
    #  其次按 8 位机车号和方向查找未过期的会话。
    # ═══════════════════════════════════════════════════════
    SESSION_KEEP_S = 120.0                  # 车次会话、机车号表的保留时间 (s)
    SPECIAL_TRAINS = ("88888", "99998")     # 不明车次 / 出入库检测：多台机车可能同时使用同一车次号
    UNKNOWN_KEY_PREFIX = "?#"               # "车次未知"条目的会话键前缀，后接 8 位机车号

    @staticmethod
    def _direction_text(func, train=None):
        """功能码 1 表示下行，3 表示上行。其他功能码按车次末位奇下偶上推断。"""
        if func == 1:
            return '下行'
        if func == 3:
            return '上行'
        if train:
            last = str(train).strip()[-1:]
            if last.isdigit():
                if int(last) % 2 == 1:
                    return '下行'
                return '上行'
        return '未知'

    @staticmethod
    def _new_session(base_train, direction, unknown=False):
        """创建车次会话。unknown 表示尚未匹配到数字车次。"""
        return {
            "base_train": base_train,     # 车次号数字部分 (来自短报文)
            "prefix": "",                 # 车种前缀 (来自详细报文，如 D/K)
            "direction": direction,
            "speed": "---",
            "position": "---.-",
            "loco": "----",
            "loco_code": "---",
            "route": "----",
            "route_valid": False,
            "is_detailed": False,
            "addr_nonstd": False,
            "unknown": unknown,
            "loco8": None,                # 已登记到机车号表的 8 位机车号
            "short_batch": -1,            # 最近一次更新本会话的短报文所在批次号
            "timestamp": 0.0,
        }

    @staticmethod
    def _is_blank_field(s):
        """检查字段是否为空或仅含占位字符。"""
        for c in s:
            if c not in " -*?":
                return False
        return True

    def _parse_short(self, bcd, func):
        """解析短报文，返回车次、方向、速度和公里标。字段位置按零起始切片表示。

        [0:5] 为数字车次，[5:10] 为速度（km/h），[10:15] 为公里标（百米）。
        速度 888 和公里标 88888 表示缺失。车次无效时丢弃报文。
        速度或公里标非法时，严格模式丢弃报文，宽松模式将该字段标为缺失。
        """
        strict = UI_STATE["strict_filter"]
        raw_train = bcd[0:5].strip()
        if not re.fullmatch(r"[0-9]{1,5}", raw_train):
            return None
        direction = self._direction_text(func, raw_train)
        # 速度
        raw_speed = bcd[5:10].strip()
        if self._is_blank_field(raw_speed) or raw_speed == "888":
            speed = "---"
        elif re.fullmatch(r"[0-9]{1,3}", raw_speed) and int(raw_speed) <= 400:
            speed = str(int(raw_speed))
        else:
            if strict:
                return None
            speed = "---"
        # 公里标 (单位百米，可为负)
        raw_km = bcd[10:15].strip()
        if self._is_blank_field(raw_km) or raw_km == "88888":
            position = "---.-"
        elif re.fullmatch(r"-?[0-9]{1,5}", raw_km):
            position = f"{int(raw_km) / 10.0:.1f}"
        else:
            if strict:
                return None
            position = "---.-"
        return raw_train, direction, speed, position

    # 独立详细报文的最小字符数。标准长度为 50 个字符。
    DETAIL_MIN_LEN = 47
    # 4 位子型号：型号码第 4 位不为 0 的车型，按 4 位整体查表
    LOCO_SUBTYPES = {3073: "CRH380BL", 3075: "CRH380BG", 3111: "CR400AF-Z", 3112: "CR400AF-S", 3125: "CR400BF-G"}

    def _loco_model(self, code4):
        """优先查询四位子型号。末位为 0 时可回退到三位基础型号，未匹配时返回原码。"""
        name = self.LOCO_SUBTYPES.get(int(code4))
        if name is None and code4.endswith("0"):
            name = self.locos.get(int(code4[0:3]))
        if name is None:
            name = code4
        return name

    def _parse_detail(self, buf):
        """提取详细报文中的字头、机车型号、车号和线路名。

        [0:4] 为两个 ASCII 字符。首字符为数字时，第二个字符须为大写字母。
        [4:12] 为四位型号和四位车号，八位均为数字时可用于会话匹配。
        [14:30] 为八字节 GBK 线路名，去掉末尾的 0x00 和 0xFF 后解码。
        """
        ih = ''.join(self.bcd_to_hex_char(c) for c in buf)
        # 车种前缀
        lc = ''
        if len(ih) >= 4:
            try:
                c1 = int(ih[0:2], 16)
                c2 = int(ih[2:4], 16)
                c2_letter = 65 <= c2 <= 90
                if 65 <= c1 <= 90:
                    lc += chr(c1)
                elif 48 <= c1 <= 57 and c2_letter:
                    lc += chr(c1)
                if c2_letter:
                    lc += chr(c2)
            except ValueError:
                pass
        # 机车号：型号 4 位 + 车号 4 位
        lr = buf[4:12] if len(buf) >= 12 else ""
        lm = "----"
        lk = "---"
        if len(lr) == 8:
            code4 = lr[0:4]
            serial = lr[4:8]
            if code4.isdigit():
                lk = code4
                model = self._loco_model(code4)
                if serial.isdigit():
                    lm = f"{model}-{serial}"
                else:
                    lm = f"{model}-----"
        loco8 = lr if (len(lr) == 8 and lr.isdigit()) else None
        # 线路名
        ru = "----"
        if len(ih) >= 30:
            try:
                rb = bytes.fromhex(ih[14:30])
            except ValueError:
                rb = b""
            # 去掉尾部填充字节
            rb = rb.rstrip(b"\x00\xff")
            dec = ""
            if rb:
                try:
                    dec = rb.decode('gbk').strip()
                except UnicodeDecodeError:
                    dec = ""
            # 含控制字符 (包括中间的 0x00) 视为无效
            for ch in dec:
                if ord(ch) < 32 or ord(ch) == 127:
                    dec = ""
                    break
            if UI_STATE["strict_filter"]:
                if dec and re.match(r'^[一-龥A-Za-z0-9\-\s]+$', dec):
                    ru = dec
            else:
                if dec and re.search(r'[一-龥a-zA-Z0-9]', dec):
                    ru = dec
        return {"prefix": lc, "loco": lm, "loco_code": lk, "loco8": loco8, "route": ru}

    @staticmethod
    def _apply_short(sess, direction, speed, position, batch, ct):
        """用短报文更新会话。缺失的速度和公里标覆盖上一次读数。"""
        if not direction.startswith('未知'):
            sess["direction"] = direction
        sess["speed"] = speed
        sess["position"] = position
        sess["short_batch"] = batch
        sess["timestamp"] = ct

    def _apply_detail(self, sess, d, valid_for_eta, ct):
        """把详细报文内容写入会话。"""
        # 仅从通过校验的详细报文更新字头和机车信息。
        if valid_for_eta:
            # 空字头也覆盖会话中的原值。
            sess["prefix"] = d["prefix"]
            if d["loco"] != "----":
                sess["loco"] = d["loco"]
                sess["loco_code"] = d["loco_code"]
        if valid_for_eta and d["route"] != "----" and ArrivalEstimator.is_reliable_route_text(d["route"]):
            sess["route"] = d["route"]
            sess["route_valid"] = True
        sess["is_detailed"] = True
        # 详细报文的地址字是否按"非标"规则接受
        sess["addr_nonstd"] = bool(self.current_msg_nonstd)
        sess["timestamp"] = ct

    def _bind_loco(self, loco8, key, direction, ct):
        """建立机车号与车次会话的对应关系，解除冲突的绑定并清理同机车的临时会话。"""
        old = self.loco_table.get(loco8)
        if old is not None and old["key"] != key:
            old_sess = self.sessions.get(old["key"])
            if old_sess is not None and old_sess.get("loco8") == loco8:
                old_sess["loco8"] = None
        sess = self.sessions[key]
        prev = sess.get("loco8")
        if prev and prev != loco8:
            ent = self.loco_table.get(prev)
            if ent is not None and ent["key"] == key:
                del self.loco_table[prev]
        sess["loco8"] = loco8
        self.loco_table[loco8] = {"key": key, "direction": direction, "timestamp": ct}
        unknown_key = self.UNKNOWN_KEY_PREFIX + loco8
        if unknown_key in self.sessions:
            del self.sessions[unknown_key]

    def _special_key(self, base_train, loco8, ct):
        """用车次和机车号区分 88888、99998 对应的不同机车，迁移本批次的短报文。"""
        key = f"{base_train}#{loco8}"
        ls = self.last_short
        if key not in self.sessions:
            self.sessions[key] = self._new_session(base_train, ls["direction"])
        self._apply_short(self.sessions[key], ls["direction"], ls["speed"], ls["position"], ls["batch"], ct)
        # 迁移后移除本批次尚未绑定机车的临时会话。
        plain = self.sessions.get(base_train)
        if plain is not None and plain.get("short_batch") == ls["batch"] and plain.get("loco8") is None:
            del self.sessions[base_train]
        return key

    def _handle_detail(self, buf, func, valid_for_eta, ct):
        """匹配详细报文并返回会话键。返回 None 时跳过显示。"""
        d = self._parse_detail(buf)
        direction = self._direction_text(func)
        loco8 = d["loco8"]
        ls = self.last_short
        # 1) 同批次配对
        paired = (ls is not None
                  and ls["batch"] == self.current_msg_batch
                  and (direction == '未知' or ls["direction"] == direction)
                  and ls["key"] in self.sessions)
        if paired:
            key = ls["key"]
            if ls["train"] in self.SPECIAL_TRAINS and valid_for_eta and loco8 is not None:
                key = self._special_key(ls["train"], loco8, ct)
            self._apply_detail(self.sessions[key], d, valid_for_eta, ct)
            # 短报文和详细报文都没有错码字，才登记机车号表
            if valid_for_eta and ls["ok"] and loco8 is not None:
                # 方向取会话的 (来自短报文)，详细报文功能码不是 1/3 时自身方向未知
                self._bind_loco(loco8, key, self.sessions[key]["direction"], ct)
            return key
        # 缺少同批次短报文时，只有通过校验且机车号完整的详细报文可参与匹配。
        if not valid_for_eta or loco8 is None:
            return None
        # 按未过期的机车号记录匹配方向。
        ent = self.loco_table.get(loco8)
        if ent is not None and ent["key"] in self.sessions and ct - ent["timestamp"] <= self.SESSION_KEEP_S:
            sess = self.sessions[ent["key"]]
            # 详细报文方向未知时用机车号表里记录的方向，不比较
            if direction == '未知' or sess["direction"] == direction:
                self._apply_detail(sess, d, valid_for_eta, ct)
                ent["timestamp"] = ct
                return ent["key"]
        # 未匹配的详细报文按机车号暂存，显示“车次未知”。
        key = self.UNKNOWN_KEY_PREFIX + loco8
        if key not in self.sessions:
            self.sessions[key] = self._new_session("", direction, unknown=True)
        sess = self.sessions[key]
        sess["direction"] = direction
        self._apply_detail(sess, d, valid_for_eta, ct)
        return key

    def _display_session(self, key, valid_for_eta, ct):
        """把会话内容送到仪表盘，并更新到达时间估算。"""
        s = self.sessions[key]
        if s.get("unknown"):
            ft = "车次未知"
            if s["prefix"]:
                ft = f"车次未知({s['prefix']})"
        else:
            ft = f"{s['prefix']}{s['base_train']}".replace(" ", "").strip()
        LATEST_RAW_DATA.update({
            "train": ft,
            "direction": s["direction"],
            "speed": s["speed"],
            "position": s["position"],
            "loco": s["loco"],
            "loco_code": s["loco_code"],
            "route": s["route"],
            "route_valid": bool(s.get("route_valid", False)),
            "is_detailed": s["is_detailed"],
            "addr_nonstd": bool(s.get("addr_nonstd", False)),
        })
        if valid_for_eta and self.current_addr in LBJ_ADDRS:
            self.good_lbj += 1
        updated_ui = self.check_filter_and_update_ui()
        if updated_ui and self.arrival_estimator is not None:
            # 只有同批次短报文提供的速度和公里标可用于重新计算到达时间。
            fresh = (not s.get("unknown")) and s.get("short_batch") == self.current_msg_batch
            if fresh:
                self.arrival_estimator.update_from_dashboard(good_data=bool(valid_for_eta),
                                                             route_valid=bool(s.get("route_valid", False)),
                                                             now=ct)
            else:
                self.arrival_estimator.mark_stale(ft)

    def _expire_sessions(self, ct):
        """清理超过保留时间的车次会话和机车号表。"""
        old_keys = [k for k, v in self.sessions.items() if ct - v["timestamp"] > self.SESSION_KEEP_S]
        for k in old_keys:
            del self.sessions[k]
        old_locos = [k for k, v in self.loco_table.items()
                     if ct - v["timestamp"] > self.SESSION_KEEP_S or v["key"] not in self.sessions]
        for k in old_locos:
            del self.loco_table[k]

    def decode_lbj(self, bcd, valid_for_eta=True):
        addr = self.current_addr
        func = self.current_func
        ct = CLOCK()
        # 时钟校准报文：不处理
        if addr == 1234008:
            return
        if addr in (1233999, 1234000) and func == 0 and len(bcd) == 5 and bcd[0] in ('-', '*') and bcd[4] != '-':
            return
        is_short = addr in (1233999, 1234000) and len(bcd) >= 15
        is_merged = addr in (1233999, 1234000) and len(bcd) >= 65      # 短报文后面直接接着详细报文
        is_standalone = addr in (1234001, 1234002) and len(bcd) < 65
        show_key = None
        if is_short:
            parsed = self._parse_short(bcd, func)
            if parsed is None:
                # 车次不合格或有非法字段：不建会话、不显示，也不留给详细报文配对
                self.last_short = None
            else:
                base_train, direction, speed, position = parsed
                key = base_train
                if key not in self.sessions:
                    self.sessions[key] = self._new_session(base_train, direction)
                self._apply_short(self.sessions[key], direction, speed, position, self.current_msg_batch, ct)
                show_key = key
                # 记下本批次的短报文，供同批次的详细报文配对
                self.last_short = {
                    "batch": self.current_msg_batch,
                    "key": key,
                    "train": base_train,
                    "direction": direction,
                    "speed": speed,
                    "position": position,
                    "ok": bool(valid_for_eta),
                }
        if is_merged:
            # 合并报文从末尾取 50 个字符作为详细段。
            k = self._handle_detail(bcd[-50:], func, valid_for_eta, ct)
            if k is not None:
                show_key = k
        elif is_standalone:
            # 独立详细报文从起始位置解析，忽略尾部多出的字符。
            if len(bcd) >= self.DETAIL_MIN_LEN:
                show_key = self._handle_detail(bcd[:50], func, valid_for_eta, ct)
        if show_key is not None and show_key in self.sessions:
            self._display_session(show_key, valid_for_eta, ct)
        self._expire_sessions(ct)


class _JointFrameProbe(LBJRealtimeDecoder):
    """检查联合候选的同步字、码字与报文格式，不更新会话或触发显示。"""

    def __init__(self, primary):
        super().__init__(bch_t=primary.bch_t, bch_max_2bit=primary.bch_max_2bit,
                         preamble_afc=False, addr_compat=primary.addr_compat)
        self.history_bits = deque(maxlen=4096)
        self.valid = False

    def push(self, bit):
        self.history_bits.append(bit)
        batch = self.batch_no
        self.process_bit_streaming(bit)
        # 三个消息字可判定短报文是否合格。报文仍由后续地址字或空闲字等结束。
        if (self.cw_bit_count == 0 and self.current_addr in (1233999, 1234000)
                and len(self.current_msg_cws_int) == 3 and not self.current_msg_has_error):
            self.valid = self._parse_short(self.extract_bcd(self.current_msg_cws_int), self.current_func) is not None
        if self.batch_no != batch and not self.in_message:
            # 最后 32 bit 是实际收到的同步字，可能为反相或含有少量位错。
            self.history_bits = deque(list(self.history_bits)[-32:], maxlen=4096)

    def trigger_lbj_parse(self):
        self.in_message = False
        if self.current_msg_cws_int and not self.current_msg_has_error:
            raw = self.extract_bcd(self.current_msg_cws_int)
            if self.current_addr in (1233999, 1234000) and len(raw) >= 15:
                self.valid = self._parse_short(raw, self.current_func) is not None
            elif self.current_addr in (1234001, 1234002) and self.DETAIL_MIN_LEN <= len(raw) < 65:
                self.valid = raw[4:12].isdigit()
        self.current_msg_cws_int = []
        self.current_msg_has_error = False


class IQFileSource:
    """读取 960 kS/s、uint8 交织的原始 IQ 文件。

    录制中心由 --iq-center 指定。文件回放不执行硬件调谐、增益或时钟校正。
    """
    def __init__(self, path, freq_hz, sample_rate, block_size, dc_offset=0.0, realtime=False):
        self.path=path; self.freq_hz=freq_hz; self.dc_offset=dc_offset
        self.sample_rate=sample_rate; self.block_size=block_size
        self.realtime=bool(realtime); self.dropped=0; self.t=0.0
        self._f=None; self._t0=None
        self.total_s=os.path.getsize(path)/2.0/float(sample_rate)
    def set_freq(self, target_freq): pass
    def set_gain(self, g): return None  # IQ 文件不含实时调谐器
    def set_ppm(self, p): pass
    def qdepth(self): return 0
    def open(self):
        self._f=open(self.path,'rb'); self._t0=time.time(); self.t=0.0
    def read(self):
        if self._f is None: raise RuntimeError("IQ 文件未打开")
        data=self._f.read(self.block_size*2)
        if not data:
            raise RuntimeError(f"IQ 文件回放结束 ({self.t:.1f} s)")
        if len(data) % 2:
            raise ValueError("IQ 文件结尾缺少 Q 分量")
        iq=np.frombuffer(data,dtype=np.uint8).astype(np.float32)
        self.t+=len(data)/2/float(self.sample_rate)
        if self.realtime:
            lag=self._t0+self.t-time.time()
            if lag>0: time.sleep(lag)
        return ((iq[0::2]-127.5)/128.0+1j*(iq[1::2]-127.5)/128.0).astype(np.complex64)
    def close(self):
        try:
            if self._f: self._f.close()
        except Exception: pass

# ═══════════════════════════════════════════════════════════
#  频谱渲染
# ═══════════════════════════════════════════════════════════
def render_tall_spectrum(db_array, height=6):
    db_max=np.max(db_array); db_min=np.percentile(db_array,10)
    if db_max-db_min<20: db_max=db_min+20
    lines=[]; db_range=db_max-db_min
    cols_h=[int(max(0.0,min(1.0,(db-db_min)/db_range))*height*8) for db in db_array]
    chars=[' ','▂','▃','▄','▅','▆','▇','█']
    for r in range(height-1,-1,-1):
        row_db=db_min+(r+1)*(db_range/height)
        row_str=f"\033[90m{int(row_db):4d}│\033[0m"
        for c in range(SPECTRUM_WIDTH):
            sh=cols_h[c]-r*8
            if sh>=8: row_str+="\033[92m█\033[0m"
            elif sh<=0: row_str+=" "
            else: row_str+=f"\033[92m{chars[sh]}\033[0m"
        lines.append(row_str)
    lines.append("\033[90m     └"+"─"*15+"┴"+"─"*16+"┘\033[0m")
    fc_mhz=DASHBOARD_DATA.get("freq",0)/1e6; gain_v=DASHBOARD_DATA.get("gain")
    if not UI_STATE["details"]:
        tuner = DASHBOARD_DATA["tuner_name"]
        gain = f"  增益 {gain_v:.1f} dB" if gain_v is not None else ""
        lines.append(f"\033[96m{tuner}  {fc_mhz:.4f} MHz{gain}\033[0m")
        if DASHBOARD_DATA.get("gain_note"):
            lines.append("按 G 查看增益设置或设备提示")
        return lines
    ppm_v=DASHBOARD_DATA.get("ppm",0); sr_k=DASHBOARD_DATA.get("sample_rate_k",240)
    rssi_v=DASHBOARD_DATA.get("rssi",-140); cs_v=DASHBOARD_DATA.get("cs_threshold",-138)
    gain_text = "--" if gain_v is None else f"{gain_v:.1f}"
    lbl=f"▲ {fc_mhz:.4f}M G:{gain_text} P:{ppm_v} S:{sr_k}k"
    drop_v=DASHBOARD_DATA.get("dropped",0)
    lbl+=f" 丢:{drop_v}" if drop_v else ""
    afc_v=DASHBOARD_DATA.get("afc_hz",0.0)
    afc_err_v=DASHBOARD_DATA.get("afc_err_hz",0.0)
    afc_s=DASHBOARD_DATA.get("afc_score",0.0)
    gate_s=DASHBOARD_DATA.get("rssi_gate","OFF"); hold_ms=DASHBOARD_DATA.get("rssi_hold_ms",0.0)
    gate_auto=DASHBOARD_DATA.get("gate_auto",False)
    floor_v=DASHBOARD_DATA.get("rssi_floor"); ex_v=DASHBOARD_DATA.get("rssi_excess")
    mg_v=DASHBOARD_DATA.get("cs_margin",DEFAULT_RSSI_MARGIN_DB)
    if gate_auto:
        fl_s="---" if floor_v is None else f"{floor_v:.0f}"
        ex_s="--.-" if ex_v is None else f"{ex_v:+.1f}"
        rssi_lbl=f"RSSI:{rssi_v:.0f} 底:{fl_s} 高:{ex_s}/{mg_v:.1f} RX:{gate_s} H:{hold_ms:.0f}"
        rssi_hot = ex_v is not None and ex_v >= mg_v
    else:
        rssi_lbl=f"RSSI:{rssi_v:.0f} 阈:{cs_v:.0f} RX:{gate_s} H:{hold_ms:.0f}"
        rssi_hot = rssi_v > cs_v
    # FERR 为残余频偏估计，AFC 为当前频率补偿量，单位 Hz。
    bwp=DASHBOARD_DATA.get("bw_path","W")
    bw_s=f"N{DASHBOARD_DATA.get('bw_narrow_khz',0):.0f}" if bwp=="N" else f"W{DASHBOARD_DATA.get('bw_khz',35):.0f}"
    afc_lbl=f"FERR:{afc_err_v:+.0f} AFC:{afc_v:+.0f} S:{afc_s:.2f} BW:{bw_s}"
    if DASHBOARD_DATA.get("afc_locked"): afc_lbl+=" 锁"
    if DASHBOARD_DATA.get("afc_frozen"): afc_lbl+=" 冻"
    tone_s = DASHBOARD_DATA.get("tone", "")
    if tone_s:
        afc_lbl += " " + tone_s
    peak_freq_hz = DASHBOARD_DATA.get("target_peak_freq_hz")
    peak_delta_hz = DASHBOARD_DATA.get("target_peak_delta_hz")
    peak_db = DASHBOARD_DATA.get("target_peak_db")
    lines.append(f"\033[96m {lbl}\033[0m")
    tuner = DASHBOARD_DATA["tuner_name"]
    note = DASHBOARD_DATA["gain_note"]
    lines.append(f"{tuner}  {note}" if note else tuner)
    # RSSI 显示：超过阈值绿色，否则灰色
    if rssi_hot:
        lines.append(f"\033[92m {rssi_lbl}\033[0m")
    else:
        lines.append(f"\033[90m {rssi_lbl}\033[0m")
    if abs(afc_err_v) > 50 or abs(afc_v) > 50:
        lines.append(f"\033[96m {afc_lbl}\033[0m")
    else:
        lines.append(f"\033[90m {afc_lbl}\033[0m")

    if DASHBOARD_DATA.get("fc0013"):
        d = DASHBOARD_DATA
        if d.get("fc_state", "宽搜") == "宽搜":
            lines[-2:] = [f"两级 AFC  ±165 kHz  丢块 {drop_v}", "等待信号"]
        else:
            lines[-2:] = [
                f"两级AFC {d['fc_state']} {afc_v:+.1f}Hz {tone_s}",
                f"粗{d['afc_coarse']:+.0f} 精{afc_err_v:+.1f} 相关{d['fc_rho']:.2f} RSSI{rssi_v:.0f}",
            ]
        lines.append(f"队列峰值 {d.get('fc_queue',0)}  断流 {d.get('fc_gaps',0)}  超时步数 {d.get('fc_late',0)}")
    # 目标信号区域内最强频率显示。只用于观察，不参与解码链路。
    if peak_freq_hz is not None and peak_delta_hz is not None and peak_db is not None:
        peak_lbl = f"PK:{peak_freq_hz / 1e6:.6f}M Δ:{peak_delta_hz / 1e3:+.1f}k {peak_db:.0f}dB"
        lines.append(f"\033[95m {peak_lbl}\033[0m")
    else:
        lines.append("\033[90m PK:---.------M Δ:---.-k ---dB\033[0m")
    return lines

# ═══════════════════════════════════════════════════════════
#  ANSI 界面
# ═══════════════════════════════════════════════════════════
def _interactive_receiver(src, frontend, decoder, gate, reset_afc):
    """在接收线程结束时记录原因，独立于可清除的短时提示。"""
    try:
        dsp_decode_thread(src, frontend, decoder, gate, reset_afc)
    except Exception as exc:
        UI_STATE["stop_notice"] = ("接收已停止", str(exc), "请按 Q 退出后重新启动程序。")
        return
    if not UI_STATE["running"]:
        return
    reason = DASHBOARD_DATA.get("warning", "")
    if isinstance(src, IQFileSource):
        if reason.startswith("IQ 文件回放结束"):
            UI_STATE["file_done"] = True
        else:
            UI_STATE["stop_notice"] = ("文件读取失败", reason, "请检查文件，按 Q 退出后重试。")
        return

    title = "连接失败" if getattr(src, "_last_block", None) is None else "连接已断开"
    UI_STATE["stop_notice"] = (
        title, getattr(src, "_error", None) or reason,
        "检查接收棒和 USB 连接。",
        "手机上请允许驱动访问 USB。",
        "电脑上请确认 rtl_tcp 正在运行。",
        "按 Q 退出，处理后重新启动程序。",
    )


def _status_line(src):
    """收到首块采样后才显示连接成功。"""
    if isinstance(src, IQFileSource):
        return "文件读取完毕" if UI_STATE["file_done"] else "正在读取文件"
    if isinstance(src, RTLTcpSource) and src._last_block is None:
        return "正在连接接收棒"
    d = DASHBOARD_DATA
    if d.get("fc0013"):
        receiving = d.get("fc_state") in ("候选", "已验证")
    else:
        receiving = d.get("afc_locked") or d.get("rssi_gate") in ("ON", "HOLD")
    return "已连接  正在接收信号" if receiving else "已连接  等待信号"


def _stop_screen(notice):
    title, reason, *steps = notice
    lines = [f"\033[91m{title}\033[0m", "─"*38]
    if reason:
        lines.append(trim_text(str(reason).replace("\n", " "), 38))
    return lines + [""] + steps


def _train_lines():
    if not UI_STATE["details"] and DASHBOARD_DATA["train"] == "----":
        if UI_STATE["file_done"]:
            return ["暂无列车信息。"]
        if UI_STATE["keywords"] and UI_STATE["filter_mode"] == "strict":
            return ["仅显示关注的车次或机车。", "按 M 恢复显示全部车次。"]
        return ["收到列车信息后会自动显示。"]
    hit=DASHBOARD_DATA["is_hit"] and bool(UI_STATE["keywords"])
    vc="\033[91m" if hit else "\033[97m"
    dd=DASHBOARD_DATA['direction']
    ds=f"\033[44m {dd} \033[0m" if dd=='上行' else f"\033[42m {dd} \033[0m" if dd=='下行' else dd
    v_train=fit_text(DASHBOARD_DATA['train'],15)
    spd_val=DASHBOARD_DATA['speed']
    v_speed=fit_text(f"{spd_val}km/h" if spd_val!="---" else "---km/h",15)
    v_loco=fit_text(DASHBOARD_DATA['loco'],15)
    v_route=fit_text(DASHBOARD_DATA['route'],15)
    pos_val=DASHBOARD_DATA['position']
    v_pos=fit_text(f"{pos_val}KM" if pos_val!="---.-" else "---.-KM",10)
    v_code=fit_text(DASHBOARD_DATA['loco_code'],5)
    v_cat=DASHBOARD_DATA['category']
    lines=[]
    if UI_STATE["file_done"] or (not UI_STATE["details"] and DASHBOARD_DATA.get("fc_state") == "宽搜"):
        lines.append("最近收到的列车信息")
    lines.append(f"\033[92m车次:\033[0m {vc}{v_train}\033[0m \033[92m方向:\033[0m {vc}{ds}\033[0m")
    lines.append(f"\033[92m速度:\033[0m {vc}{v_speed}\033[0m \033[92m公里:\033[0m {vc}{v_pos}\033[0m")
    eta_sec = DASHBOARD_DATA.get("eta_seconds")
    eta_time = DASHBOARD_DATA.get("eta_time", "--:--:--")
    eta_dist = DASHBOARD_DATA.get("eta_distance_km")
    route_km_text = DASHBOARD_DATA.get("current_route_km_text", "---")
    eta_status_raw = DASHBOARD_DATA.get("eta_status", "未设置位置")
    eta_deadline = DASHBOARD_DATA.get("eta_deadline")
    if eta_sec is not None and eta_deadline is not None:
        # 实时倒计时：剩余 = 截止点 - 当前单调时钟；预计到达时刻和距离保持最后一次报文的结果
        eta_left = max(0.0, eta_deadline - time.monotonic())
        eta_sec_txt = format_countdown(eta_left)
        eta_time_txt = eta_time
        if eta_left <= 0.0:
            eta_status_raw = "预计已到达"
        elif eta_left <= 10.0:
            eta_status_raw = "即将到达"
        else:
            eta_status_raw = "接近"
    else:
        eta_sec_txt = "---"
        eta_time_txt = "--:--:--"
    eta_label = {
        "等待信号": "暂无数据", "等待短报文": "等待新数据",
        "缺少数据:本站": "按 K 设本站", "缺少数据:线路": "线路未知",
        "缺少数据:速度": "缺少速度", "缺少数据:公里标": "缺少位置",
        "缺少数据:方向": "方向未知", "缺少数据:车次": "车次未知",
        "ETA过大": "超出时间范围",
    }
    eta_status = trim_text(eta_label.get(eta_status_raw, eta_status_raw), 15)
    eta_dist_txt = "---" if eta_dist is None else f"{eta_dist:.1f}km"
    v_eta = fit_text(f"{eta_sec_txt} {eta_time_txt}", 15)
    v_mykm = fit_text(route_km_text, 10)
    lines.append(f"\033[92m到达:\033[0m {vc}{v_eta}\033[0m \033[92m本站:\033[0m {vc}{v_mykm}\033[0m")
    lines.append(f"\033[92m距离:\033[0m {vc}{fit_text(eta_dist_txt,15)}\033[0m \033[92m状态:\033[0m {vc}{eta_status}\033[0m")
    # 单独标注由公里标推断的线路。
    if DASHBOARD_DATA.get("eta_route_inferred"):
        lines.append(f"\033[93m按公里标匹配: {fit_text(DASHBOARD_DATA.get('eta_route', '----'), 24)}\033[0m")
    # 详细报文地址字按"非标"规则接受时，在代号后加标记
    nonstd_tag = " \033[93m非标\033[0m" if DASHBOARD_DATA.get("addr_nonstd", False) else ""
    lines.append(f"\033[92m机车:\033[0m {vc}{v_loco}\033[0m \033[92m代号:\033[0m {vc}{v_code}\033[0m{nonstd_tag}")
    lines.append(f"\033[92m线路:\033[0m {vc}{v_route}\033[0m")
    head = trim_text(v_cat, 32)
    lines.append(f"\033[92m类别:\033[0m {vc}{head}\033[0m")
    if len(head) < len(v_cat):
        lines.append(f"      {vc}{v_cat[len(head):]}\033[0m")
    return lines


def draw_ansi_ui(src, frontend=None, rssi_gate=None):
    sys.stdout.write('\033[2J\033[?25l'); sys.stdout.flush()
    while UI_STATE["running"]:
        if UI_STATE["input_mode"]: time.sleep(0.1); continue
        notice = UI_STATE["stop_notice"]
        if notice:
            lines = _stop_screen(notice)
        elif UI_STATE["show_help"]:
            b_s="\033[92m开启\033[0m" if UI_STATE["strict_filter"] else "\033[91m关闭\033[0m"
            w_s="\033[92m开启\033[0m" if UI_STATE["show_err_warn"] else "\033[91m关闭\033[0m"
            detail_s = "开启" if UI_STATE["details"] else "关闭"
            m_s="\033[92m只显示关注项\033[0m" if UI_STATE["filter_mode"]=="strict" else "\033[93m高亮关注项\033[0m"
            lines=["\033[96m"+"="*38+"\033[0m","\033[93m LBJ 接收菜单\033[0m","\033[96m"+"="*38+"\033[0m","",
                f"\033[97m [B] 过滤错误报文  {b_s}",f"\033[97m [W] 信号干扰提示  {w_s}",f"\033[97m [M] 过滤模式  {m_s}","",
                "\033[97m [F] 关注车次或机车\033[0m","\033[97m [T] 设置接收频率（MHz）\033[0m",
                "\033[97m [G] 查看或设置增益（dB）\033[0m","\033[97m [P] 校正接收频率（ppm）\033[0m",
                "\033[97m [R] 设置信号强度门限\033[0m",
                "\033[97m [K] 设置本站公里标\033[0m",
                f"\033[97m [D] 详细接收数据  {detail_s}\033[0m",
                "\033[97m [C] 清空当前显示\033[0m","\033[97m [H] 返回接收界面\033[0m",
                "\033[97m [Q] 退出程序\033[0m","","\033[90m"+"─"*38+"\033[0m"]
        elif isinstance(src, RTLTcpSource) and src._last_block is None:
            lines = [
                f"\033[93m{_status_line(src)}\033[0m", "─"*38,
                "请插好接收棒，允许 USB 访问。",
                "电脑上请先启动 rtl_tcp。",
                "", "[H] 菜单  [Q] 退出",
            ]
        else:
            ct=time.strftime('%H:%M:%S')
            kw_str=",".join(UI_STATE["keywords"]) if UI_STATE["keywords"] else "无"
            kw_disp=fit_text(kw_str,24)
            lines=[f"\033[96m{_status_line(src)}  {ct}\033[0m"]
            if UI_STATE["keywords"]:
                lines.append(f"\033[93m关注 {kw_disp}\033[0m")
            w=DASHBOARD_DATA.get("warning",""); wt=DASHBOARD_DATA.get("warning_time",0)
            if not UI_STATE["file_done"] and time.time()-wt<2 and w:
                lines.append(fit_text(w,38))
            lines.extend(_train_lines())
            lines.append("\033[90m"+"─"*38+"\033[0m")
            spec_lines=render_tall_spectrum(SPECTRUM_STATE["smoothed"],height=4)
            lines.extend(spec_lines)
            lines.append("\033[90m"+"─"*38+"\033[0m")
            lines.append("\033[93m[F]关注 [K]本站 [G]增益 [H]菜单\033[0m")
            detail_action = "简洁" if UI_STATE["details"] else "详情"
            lines.append(f"\033[93m[D]{detail_action} [C]清屏 [Q]退出\033[0m")
        out='\033[H'+'\n'.join(l+'\033[K' for l in lines)+'\033[0J'
        sys.stdout.write(out); sys.stdout.flush()
        key=get_keypress()
        if key=='q': UI_STATE["running"]=False; break
        elif UI_STATE["stop_notice"]:
            time.sleep(0.05)
            continue
        elif key=='d':
            UI_STATE["details"] = not UI_STATE["details"]
        elif key=='h':
            UI_STATE["show_help"]=not UI_STATE["show_help"]
            sys.stdout.write('\033[2J'); sys.stdout.flush()
        elif key=='b': UI_STATE["strict_filter"]=not UI_STATE["strict_filter"]
        elif key=='w': UI_STATE["show_err_warn"]=not UI_STATE["show_err_warn"]
        elif key=='m':
            UI_STATE["filter_mode"]="strict" if UI_STATE["filter_mode"]=="highlight" else "highlight"
            if UI_STATE["filter_mode"]=="strict" and not DASHBOARD_DATA["is_hit"]:
                DASHBOARD_DATA.update({"train":"----","direction":"未知","speed":"---","position":"---.-",
                    "loco":"----","loco_code":"---","route":"----","category":"等待命中..."})
        elif key=='t':
            UI_STATE["input_mode"]=True
            sys.stdout.write('\033[2J\033[H\033[?25h'); sys.stdout.flush()
            try:
                nk=input("\n\033[93m接收频率（MHz，如 433.0000） \033[0m")
                if nk.strip():
                    new_freq=float(nk.strip())*1e6; src.set_freq(new_freq); DASHBOARD_DATA["freq"]=new_freq
                    if frontend is not None: frontend.reset_afc()
                    if rssi_gate is not None: rssi_gate.reset()
            except: pass
            sys.stdout.write('\033[2J\033[?25l'); sys.stdout.flush(); UI_STATE["input_mode"]=False
        elif key=='g':
            table = getattr(src, "gains", None)
            if table is None or not table.steps:
                if isinstance(src, IQFileSource):
                    reason = "IQ 文件回放，无法调整硬件增益"
                elif table is None:
                    reason = "正在连接，请稍后再试"
                else:
                    reason = table.note or "没有可用增益表"
                DASHBOARD_DATA.update(warning=reason, warning_time=time.time())
                continue
            UI_STATE["input_mode"]=True
            sys.stdout.write('\033[2J\033[H\033[?25h'); sys.stdout.flush()
            try:
                gl=" ".join(f"{step/10:.1f}" for step in table.steps)
                print(f"\n\033[96m{table.name} 可用增益（{len(table.steps)} 档，dB）\033[0m\n\033[97m{gl}\033[0m")
                print(f"\033[90m当前设置 {DASHBOARD_DATA['gain']:.1f} dB\033[0m")
                nk=input(f"\033[93m增益（dB，留空保持当前值） \033[0m")
                if nk.strip():
                    src.set_gain(float(nk.strip()))
                    if rssi_gate is not None: rssi_gate.reset_floor()   # 增益变化后底噪重建
            except (ValueError, RuntimeError, OSError) as exc:
                DASHBOARD_DATA.update(warning=str(exc), warning_time=time.time())
            sys.stdout.write('\033[2J\033[?25l'); sys.stdout.flush(); UI_STATE["input_mode"]=False
        elif key=='p':
            UI_STATE["input_mode"]=True
            sys.stdout.write('\033[2J\033[H\033[?25h'); sys.stdout.flush()
            try:
                print(f"\n\033[90m当前 PPM: {DASHBOARD_DATA.get('ppm',PPM)}\033[0m")
                nk=input("\033[93m时钟校正值（整数 ppm） \033[0m")
                if nk.strip():
                    new_ppm=int(nk.strip()); src.set_ppm(new_ppm); DASHBOARD_DATA["ppm"]=new_ppm
                    if frontend is not None: frontend.reset_afc()
                    if rssi_gate is not None: rssi_gate.reset()
            except: pass
            sys.stdout.write('\033[2J\033[?25l'); sys.stdout.flush(); UI_STATE["input_mode"]=False
        elif key=='r':
            UI_STATE["input_mode"]=True
            sys.stdout.write('\033[2J\033[H\033[?25h'); sys.stdout.flush()
            try:
                cur=DASHBOARD_DATA.get("cs_threshold",-138)
                fc_gate = isinstance(frontend, FC0013Receiver)
                if fc_gate and rssi_gate is not None and not rssi_gate.enabled:
                    print("\n已关闭信号强度限制，本次输入无效。")
                elif fc_gate and DASHBOARD_DATA.get("gate_auto", False):
                    print("\n当前自动接收，未设强度门限。")
                elif DASHBOARD_DATA.get("gate_auto",False):
                    fl=DASHBOARD_DATA.get("rssi_floor")
                    fl_s="未建立" if fl is None else f"{fl:.1f} dB"
                    print(f"\n\033[90m当前: 自动模式, 底噪 {fl_s}, 余量 +{DASHBOARD_DATA.get('cs_margin',DEFAULT_RSSI_MARGIN_DB):.1f} dB\033[0m")
                else:
                    print(f"\n\033[90m当前: 固定门限 {cur:.0f} dB\033[0m")
                print(f"\033[90m数值越高越容易忽略弱信号。留空不变。\033[0m")
                if fc_gate:
                    print("输入门限（dB）或 a 恢复自动接收。")
                else:
                    print("\033[90m输入门限（dB）或 a 自动调节，a3.5 表示自动余量为 3.5 dB。\033[0m")
                nk=input("\033[93m输入: \033[0m").strip().lower()
                if fc_gate and not rssi_gate.enabled:
                    nk = ""
                if fc_gate and nk:
                    frontend.reset_afc()
                    rssi_gate.reset()
                if nk.startswith('a'):
                    mg=float(nk[1:]) if len(nk)>1 else None
                    if rssi_gate is not None:
                        rssi_gate.set_auto(mg)
                        DASHBOARD_DATA["cs_margin"]=rssi_gate.margin_db
                    DASHBOARD_DATA["gate_auto"]=True
                elif nk:
                    new_th=float(nk); DASHBOARD_DATA["cs_threshold"]=new_th
                    DASHBOARD_DATA["gate_auto"]=False
                    if rssi_gate is not None: rssi_gate.set_threshold(new_th)
            except: pass
            sys.stdout.write('\033[2J\033[?25l'); sys.stdout.flush(); UI_STATE["input_mode"]=False
        elif key=='k':
            UI_STATE["input_mode"]=True
            sys.stdout.write('\033[2J\033[H\033[?25h'); sys.stdout.flush()
            try:
                est = DASHBOARD_DATA.get("_arrival_estimator")
                cur_route = ArrivalEstimator._clean_route(DASHBOARD_DATA.get("route"))
                print("\n\033[96m本站公里标\033[0m")
                if est is not None:
                    if est.known_routes:
                        print("\033[90m已知线路\033[0m")
                        for r in est.known_routes[-10:]:
                            km = est.route_km_map.get(r)
                            km_txt = ArrivalEstimator._format_km(km) if km is not None else "未设置"
                            mark = "*" if r == cur_route else " "
                            print(f" {mark} {r}: {km_txt}")
                    else:
                        print("\033[90m暂无已知线路。\033[0m")
                    if cur_route:
                        cur_km = est.route_km_map.get(cur_route)
                        cur_txt = "未设置" if cur_km is None else ArrivalEstimator._format_km(cur_km)
                        print(f"\n\033[90m当前线路: {cur_route}  本站: {cur_txt}\033[0m")
                        prompt = "输入本站公里标或 线路=公里标，留空清除当前线路的设置 "
                    else:
                        prompt = "输入 线路=公里标，例如 京沪线=123.4KM "
                    nk=input(f"\033[93m{prompt}\033[0m")
                    text = nk.strip()
                    if text:
                        if '=' in text:
                            route, val = text.split('=', 1)
                            est.set_route_km(route, val)
                        elif cur_route:
                            est.set_route_km(cur_route, text)
                    elif cur_route:
                        est.clear_route_km(cur_route)
            except Exception:
                pass
            sys.stdout.write('\033[2J\033[?25l'); sys.stdout.flush(); UI_STATE["input_mode"]=False
        elif key=='c':
            DASHBOARD_DATA.update({"train":"----","direction":"未知","speed":"---","position":"---.-","loco":"----","loco_code":"---","route":"----","category":"等待信号...","warning":"","warning_time":0,
                "eta_seconds":None,"eta_deadline":None,"eta_route_inferred":False,"eta_time":"--:--:--","eta_distance_km":None,"eta_status":"等待信号","eta_train":"----","eta_route":"----"})
            LATEST_RAW_DATA.update({"train":"----","direction":"未知","speed":"---","position":"---.-","loco":"----","loco_code":"---","route":"----","route_valid":False,"is_detailed":False,"addr_nonstd":False})
            DASHBOARD_DATA["addr_nonstd"] = False
        elif key=='f':
            UI_STATE["input_mode"]=True
            sys.stdout.write('\033[2J\033[H\033[?25h'); sys.stdout.flush()
            try:
                nk=input("\n\033[93m车次或机车（英文逗号分隔，留空取消关注） \033[0m")
                UI_STATE["keywords"]=[k.strip().upper() for k in nk.split(',') if k.strip()] if nk.strip() else []
            except: pass
            sys.stdout.write('\033[2J\033[?25l'); sys.stdout.flush(); UI_STATE["input_mode"]=False
        time.sleep(0.05)
    sys.stdout.write('\033[2J\033[H\033[?25h\033[0m'); sys.stdout.flush()

# ═══════════════════════════════════════════════════════════
#  后台 DSP 线程
# ═══════════════════════════════════════════════════════════
def dsp_decode_thread(src, frontend, decoder, rssi_gate=None, reset_afc_on_release=True):
    while UI_STATE["running"]:
        try:
            iq = src.read()
        except RuntimeError as e:
            if isinstance(frontend, FC0013Receiver) and isinstance(src, IQFileSource):
                frontend.finish(decoder, rssi_gate)
            DASHBOARD_DATA["warning"] = str(e); DASHBOARD_DATA["warning_time"] = time.time(); break
        except queue.Empty:
            continue
        except Exception as e:
            DASHBOARD_DATA["warning"] = f"错误:{e}"; DASHBOARD_DATA["warning_time"] = time.time(); break

        # 从原始 IQ 生成终端频谱。
        if len(iq) >= 1024:
            n = 1024; win = np.hanning(n); seg = iq[:n] * win
            spec = np.fft.fftshift(np.fft.fft(seg))
            mag = np.abs(spec) / (n * np.mean(win))
            db = 20.0 * np.log10(np.maximum(mag, 1e-12))
            chunk_sz = 1024 // SPECTRUM_WIDTH
            pooled = np.array([np.max(db[i*chunk_sz:(i+1)*chunk_sz]) for i in range(SPECTRUM_WIDTH)])
            SPECTRUM_STATE["smoothed"] = 0.7 * SPECTRUM_STATE["smoothed"] + 0.3 * pooled

            # 频谱零点对应实际调谐中心。目标区域的最强频点仅用于显示。
            freq_axis = np.fft.fftshift(np.fft.fftfreq(n, d=1.0 / float(src.sample_rate)))
            hw_freq_hz = float(getattr(src, "freq_hz", DASHBOARD_DATA.get("freq", 0.0) - DASHBOARD_DATA.get("dc_offset_hz", 0.0)))
            target_freq_hz = float(DASHBOARD_DATA.get("freq", hw_freq_hz))
            target_offset_hz = target_freq_hz - hw_freq_hz
            target_bw_hz = max(1000.0, float(DASHBOARD_DATA.get("bw_khz", DEFAULT_BW_KHZ)) * 1000.0)
            if isinstance(frontend, FC0013Receiver):
                target_bw_hz = 2 * 180_000
            target_mask = (freq_axis >= target_offset_hz - target_bw_hz * 0.5) & (freq_axis <= target_offset_hz + target_bw_hz * 0.5)
            if np.any(target_mask):
                target_idx = np.where(target_mask)[0]
                peak_idx = target_idx[int(np.argmax(db[target_idx]))]
                peak_freq_hz = hw_freq_hz + float(freq_axis[peak_idx])
                DASHBOARD_DATA["target_peak_freq_hz"] = peak_freq_hz
                DASHBOARD_DATA["target_peak_delta_hz"] = peak_freq_hz - target_freq_hz
                DASHBOARD_DATA["target_peak_db"] = float(db[peak_idx])
            else:
                DASHBOARD_DATA["target_peak_freq_hz"] = None
                DASHBOARD_DATA["target_peak_delta_hz"] = None
                DASHBOARD_DATA["target_peak_db"] = None

        if isinstance(frontend, FC0013Receiver):
            frontend.max_queue = max(frontend.max_queue, src.qdepth())
            frontend.feed(iq, decoder, rssi_gate, gap=getattr(src, "gap", False))
            frontend.dashboard(decoder, rssi_gate)
            DASHBOARD_DATA["dropped"] = src.dropped
            continue

        frozen = decoder.afc_frozen
        pcm_float, avg_rssi, rx_active = frontend.process(iq, rssi_gate=rssi_gate, afc_frozen=frozen)
        DASHBOARD_DATA["rssi"] = avg_rssi
        DASHBOARD_DATA["afc_hz"] = frontend.afc.afc_hz
        DASHBOARD_DATA["afc_err_hz"] = frontend.afc.last_err_hz
        DASHBOARD_DATA["afc_score"] = frontend.afc.last_score
        DASHBOARD_DATA["bw_path"] = frontend.last_path
        DASHBOARD_DATA["dropped"] = getattr(src, "dropped", 0)
        DASHBOARD_DATA["afc_frozen"] = frozen
        DASHBOARD_DATA["afc_locked"] = decoder.locked
        if decoder.tone.dev_hz is not None and decoder.tone_active:
            DASHBOARD_DATA["tone"] = f"双音±{decoder.tone.dev_hz/1e3:.1f}k"
        elif decoder.detector == "tone":
            DASHBOARD_DATA["tone"] = "鉴频"
        else:
            DASHBOARD_DATA["tone"] = ""
        if rssi_gate is not None:
            DASHBOARD_DATA["rssi_gate"] = rssi_gate.state
            DASHBOARD_DATA["rssi_hold_ms"] = rssi_gate.hold_left_ms
            DASHBOARD_DATA["rssi_floor"] = rssi_gate.floor_db
            DASHBOARD_DATA["rssi_excess"] = rssi_gate.last_excess
            DASHBOARD_DATA["gate_auto"] = rssi_gate.auto
            DASHBOARD_DATA["cs_margin"] = rssi_gate.margin_db
        else:
            DASHBOARD_DATA["rssi_gate"] = "BYPASS"
            DASHBOARD_DATA["rssi_hold_ms"] = 0.0

        # 本振频率变化后重置 DPLL 判决状态。
        if frontend.consume_afc_updated():
            decoder.reset_dpll_soft()

        if rx_active:
            decoder.process_chunk(pcm_float, dc_used=frontend.last_dc_used, iq=frontend.last_iq)
            if decoder.unlock_event:
                decoder.unlock_event = False
                if reset_afc_on_release and frontend.afc.enabled:
                    frontend.reset_afc()
                else:
                    frontend.clear_acquire()
            req = decoder.pop_afc_request()
            if req is not None:
                DASHBOARD_DATA["pre_hits_total"] = DASHBOARD_DATA.get("pre_hits_total", 0) + 1
                # 仅在未冻结时提交比特级频偏修正。
                if frontend.afc_mode == "bit" and frontend.afc.enabled and not decoder.afc_frozen:
                    frontend.apply_bit_afc(req)
                    decoder.locked = frontend.afc.acquired
                    DASHBOARD_DATA["afc_hz"] = frontend.afc.afc_hz
                    DASHBOARD_DATA["afc_err_hz"] = frontend.afc.last_err_hz
        else:
            # 门控释放时清除当前接收状态，按配置决定是否保留频偏补偿。
            if rssi_gate is None or rssi_gate.just_deactivated:
                decoder.reset_receiver_state()
                if reset_afc_on_release and frontend.afc.enabled:
                    frontend.reset_afc()
                    DASHBOARD_DATA["afc_hz"] = 0.0
                    DASHBOARD_DATA["afc_err_hz"] = 0.0
                    DASHBOARD_DATA["afc_score"] = 0.0

# ═══════════════════════════════════════════════════════════
#  IQ 文件批处理
# ═══════════════════════════════════════════════════════════
LBJ_ADDRS = (1233999, 1234000, 1234001, 1234002, 1234008)

def run_batch(src, frontend, decoder, rssi_gate, reset_afc_on_release=True, *, details=False):
    """逐条输出文件中的 LBJ 报文、解析结果及接收统计。"""
    st = {"lbj_ok": 0, "lbj_err": 0, "other": 0, "shown": 0, "opens": 0}
    orig_trigger = decoder.trigger_lbj_parse
    def _trigger():
        if decoder.current_msg_cws_int:
            addr, func = decoder.current_addr, decoder.current_func
            err = decoder.current_msg_has_error
            if addr in LBJ_ADDRS:
                bcd = decoder.extract_bcd(decoder.current_msg_cws_int)
                st["lbj_err" if err else "lbj_ok"] += 1
                # 地址字按"非标"规则接受的报文加标记
                tag = " [非标]" if getattr(decoder, "current_msg_nonstd", False) else ""
                if details and isinstance(frontend, FC0013Receiver):
                    print(f"  AFC {frontend.coarse_hz + frontend.fine_hz:+.1f} Hz"
                          f"  粗 {frontend.coarse_hz:+.0f}  精 {frontend.fine_hz:+.1f}"
                          f"  ρ {frontend.rho:.3f}  双窗分 {frontend.score:.1f}"
                          f"  回放起点 {frontend.first_replay}  精估起点 {frontend.fine_start}")
                print(f"[{src.t:8.2f}s] {addr} F{func} {'ERR' if err else 'OK '} {bcd}{tag}")
            else:
                st["other"] += 1
        orig_trigger()
    decoder.trigger_lbj_parse = _trigger
    def _shown():
        st["shown"] += 1
        d = DASHBOARD_DATA
        print(f"            → {d['train']} {d['direction']} {d['speed']}km/h {d['position']}km 机车:{d['loco']} 线路:{d['route']} 类别:{d['category']}")
    decoder.on_display = _shown
    if rssi_gate is not None:
        orig_update = rssi_gate.update
        def _upd(*x, **k):
            r = orig_update(*x, **k)
            if rssi_gate.just_activated: st["opens"] += 1
            return r
        rssi_gate.update = _upd

    src.open(); t0 = time.time()
    dsp_decode_thread(src, frontend, decoder, rssi_gate, reset_afc_on_release)
    if decoder.in_message:
        decoder.trigger_lbj_parse()
    el = time.time() - t0
    src.close()
    print("="*42)
    print(f"  文件时长 {src.t:.1f} s，处理耗时 {el:.1f} s ({src.t/max(el,1e-6):.1f}× 实时)")
    print(f"  LBJ 报文: 正确 {st['lbj_ok']}  错包 {st['lbj_err']}   显示更新 {st['shown']} 次")
    if not details:
        return
    if isinstance(frontend, FC0013Receiver):
        print(f"  FC0013 宽搜 {frontend.searches} 窗  候选 {frontend.captures} 次"
              f"  联合候选 {frontend.joint_captures} 次  有效突发 {frontend.confirmed} 次  断流 {frontend.gaps} 次")
        if frontend.hop_ms:
            p99 = np.percentile(frontend.hop_ms, 99)
            print(f"  耗时峰值(ms)  一级 {frontend.max_search_ms:.2f}  二级含候选滤波 {frontend.max_probe_ms:.2f}"
                  f"  首次回放 {frontend.max_replay_ms:.2f}")
            print(f"  最近 {len(frontend.hop_ms)} 步 DSP P99 {p99:.2f} ms"
                  f"  累计超 17.07 ms {frontend.late_hops} 次")
    else:
        print(f"  门控打开 {st['opens']} 次   其他地址报文 {st['other']} 条   比特级导前码检出 {DASHBOARD_DATA.get('pre_hits_total',0)} 次")
    print(f"  非标地址字按兼容规则接受 {getattr(decoder, 'nonstd_count', 0)} 次")
    print("="*42)

# ═══════════════════════════════════════════════════════════
#  主程序
# ═══════════════════════════════════════════════════════════
class _QuickHelp(argparse.Action):
    """仅显示常用选项，参数定义与完整帮助共用。"""
    def __call__(self, parser, namespace, values, option_string=None):
        _make_parser(brief=True).print_help()
        parser.exit()


def _make_parser(brief=False):
    p = argparse.ArgumentParser(
        add_help=False, usage="%(prog)s [选项]",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        description="RTL-SDR LBJ 接收程序\n请先连接接收棒。电脑上请先启动 rtl_tcp。",
        epilog="启动示例\n  python %(prog)s\n  python %(prog)s --route-km 京沪线=123.4KM\n\n"
               "接收时按 H 查看菜单，按 D 切换详情，按 Q 退出。")
    common = p.add_argument_group("常用选项")
    common.add_argument("-h", "--help", action=_QuickHelp, nargs=0, default=argparse.SUPPRESS,
                        help="显示常用选项并退出")
    common.add_argument("--help-all", action="help", help="显示全部选项和高级设置并退出")
    common.add_argument("-f", "--freq", type=float, default=433.0000, help="接收频率（MHz），默认 433.0000")
    common.add_argument("-g", "--gain", type=float, default=None,
                        help="接收增益（dB），留空由程序选档")
    common.add_argument("--route-km", action="append", default=[],
                        help="本站公里标，可按 K 设置或重复指定")
    if brief:
        return p

    receiver = p.add_argument_group("高级设置 · 接收棒与显示")
    receiver.add_argument("--details", action="store_true", help="显示详细接收数据和处理统计")
    receiver.add_argument("--tuner", type=str.upper, choices=("AUTO", *TUNER_STEPS), default="AUTO",
                          help="增益表，默认自动识别。R820T2 选 R820T")
    receiver.add_argument("-p", "--ppm", type=int, default=PPM, help="时钟校正值（整数 ppm），默认 1")
    receiver.add_argument("--eta-max-min", type=float, default=DEFAULT_ETA_MAX_SECONDS/60.0,
                          help="到达时间估算的显示上限（分钟），默认 360")

    frequency = p.add_argument_group("高级设置 · 频率校正与带宽")
    afc_choice = frequency.add_mutually_exclusive_group()
    afc_choice.add_argument("--fc0013-afc", dest="fc0013", action="store_true",
                            help="启用两级 AFC（默认），搜索范围 ±165 kHz")
    afc_choice.add_argument("--no-fc0013-afc", dest="fc0013", action="store_false",
                            help="关闭两级 AFC，使用前导 AFC 和宽窄带切换")
    afc_choice.add_argument("--afc-off", action="store_true", help="关闭所有 AFC 和窄带切换")
    p.set_defaults(fc0013=True)
    frequency.add_argument("--no-fc0013-joint", action="store_true",
                           help="仅关闭两级 AFC 模式下的弱信号联合判决")
    frequency.add_argument("--dc-offset", type=float, default=None,
                           help="调谐偏置（kHz）。两级 AFC 默认 240，其他模式默认 50")
    frequency.add_argument("--no-dc-offset", action="store_true", help="关闭直流避让，调谐到目标频率")
    frequency.add_argument("--bw", type=float, default=DEFAULT_BW_KHZ,
                           help="宽带信道带宽（kHz），默认 35。两级 AFC 下无效")
    frequency.add_argument("--bw-narrow", type=float, default=DEFAULT_BW_NARROW_KHZ,
                           help="前导 AFC 的窄带带宽（kHz），默认 20，设为 0 关闭窄带")
    frequency.add_argument("--afc-max", type=float, default=DEFAULT_AFC_MAX_HZ,
                           help="前导 AFC 的修正上限（Hz），默认 8000")
    frequency.add_argument("--afc-gain", type=float, default=0.45,
                           help="前导 AFC 的环路增益，默认 0.45")
    frequency.add_argument("--afc-max-step", type=float, default=350.0,
                           help="前导 AFC 精跟踪时的单步上限（Hz），默认 350")
    frequency.add_argument("--afc-mode", choices=("bit", "block"), default="bit",
                           help="前导 AFC 检测方式。bit 按比特（默认），"
                                "block 按数据块")
    frequency.add_argument("--no-afc-freeze", action="store_true",
                           help="收到同步字后继续更新前导 AFC 和直流校正")
    frequency.add_argument("--afc-no-fast-acquire", action="store_true",
                           help="在 block 模式下关闭前导 AFC 的快速捕获")
    frequency.add_argument("--keep-afc-after-packet", action="store_true",
                           help="接收结束后保留前导 AFC 补偿，默认复位")

    gate = p.add_argument_group("高级设置 · 信号强度门限")
    gate.add_argument("--cs-threshold", type=float, default=None,
                      help="固定 RSSI 门限（dB）。两级 AFC 默认仅检测前导")
    gate.add_argument("--cs-margin", type=float, default=DEFAULT_RSSI_MARGIN_DB,
                      help="自动门控的开启余量（dB），默认高于底噪 3 dB")
    gate.add_argument("--no-rssi-gate", action="store_true",
                      help="关闭 RSSI 门控。两级 AFC 仍检测前导")
    gate.add_argument("--rssi-hyst", type=float, default=DEFAULT_RSSI_HYST_DB,
                      help="固定门限的释放迟滞（dB），默认 4")
    gate.add_argument("--rssi-hold-ms", type=float, default=DEFAULT_RSSI_HOLD_MS,
                      help="低于释放门限后的保持时间（ms），默认 700")
    gate.add_argument("--rssi-confirm-blocks", type=int, default=1,
                      help="开启接收前需连续达到门限的块数，默认 1")
    gate.add_argument("--rssi-offset", type=float, default=0.0, help="RSSI 校正量（dB），默认 0")

    decode = p.add_argument_group("高级设置 · 解码与纠错")
    decode.add_argument("--strict-addr", action="store_true",
                        help="严格校验详细报文地址字，关闭非标地址兼容")
    decode.add_argument("--slicer", choices=("zero", "peak"), default="zero",
                        help="zero 锁定后用零门限（默认），peak 跟踪峰值中点")
    decode.add_argument("--smooth", choices=("box", "gauss"), default="box",
                        help="box 整比特滑动平均（默认），gauss 高斯平滑")
    decode.add_argument("--detector", choices=("tone", "box"), default="tone",
                        help="tone 锁定后用双音判决（默认），box 用鉴频和平滑")
    decode.add_argument("--fm-clip", type=float, default=DEFAULT_FM_CLIP,
                        help="鉴频限幅，默认 0.45，设为 0 关闭")
    decode.add_argument("--bch-t", type=int, choices=(1, 2), default=2,
                        help="每个码字最多纠正的比特数。默认 2，含偶校验")
    decode.add_argument("--bch-max-2bit", type=int, default=1,
                        help="每条报文允许双比特纠错的码字数，默认 1，设为 -1 不限")

    files = p.add_argument_group("高级设置 · 文件输入")
    files.add_argument("--iq-file", default=None,
                       help="回放 960 kS/s 的原始 IQ 文件（交织 uint8）")
    files.add_argument("--iq-center", type=float, default=None,
                       help="文件录制中心频率（MHz），默认取目标频率减去调谐偏置")
    files.add_argument("--realtime", action="store_true", help="按实际时长回放 IQ 文件，默认尽快回放")
    files.add_argument("--batch", action="store_true",
                       help="配合 --iq-file，逐条打印报文和汇总统计，省略仪表盘")
    return p


def main():
    p = _make_parser()
    a = p.parse_args()
    if a.gain is not None and not math.isfinite(a.gain):
        p.error("增益必须为有限数值")
    if a.batch and not a.iq_file:
        p.error("--batch 需要配合 --iq-file 使用")

    sample_rate = RTL_SAMPLE_RATE
    halfband_n = HALFBAND_STAGES
    mid_rate = MID_RATE
    fc0013 = a.fc0013 and not a.afc_off
    block_size = FC0013Receiver.HOP if fc0013 else BLOCK_SIZE
    if a.dc_offset is None:
        a.dc_offset = 240.0 if fc0013 else DEFAULT_DC_OFFSET_HZ / 1e3
    if a.no_dc_offset:
        dc_hz = 0.0
    else:
        dc_hz = float(a.dc_offset) * 1e3
        mx = sample_rate / 2.0 - a.bw * 1e3 / 2.0 - 5_000
        if not fc0013 and dc_hz > mx:
            print(f"[警告] DC偏移限制到 {mx/1e3:.0f} kHz")
            dc_hz = max(0.0, mx)

    fc = a.freq * 1e6
    if a.iq_file and a.iq_center is not None:
        dc_hz = fc - a.iq_center * 1e6     # 回放文件：DDC 偏移 = 目标频率 - 录制中心频率
    if fc0013 and (not math.isfinite(dc_hz) or abs(dc_hz) + 180_000 > sample_rate / 2):
        p.error("IQ 频带无法完整覆盖 ±165 kHz 搜索范围和保护带，请检查 --iq-center 或 --dc-offset")
    hw_tune = fc - dc_hz
    DASHBOARD_DATA["fc0013"] = fc0013
    DASHBOARD_DATA["freq"] = fc
    DASHBOARD_DATA.update(gain=None, tuner_name="IQ 文件回放" if a.iq_file else "等待握手", gain_note="")
    DASHBOARD_DATA["ppm"] = a.ppm
    DASHBOARD_DATA["sample_rate_k"] = 960
    gate_auto = a.cs_threshold is None
    if gate_auto:
        a.cs_threshold = DEFAULT_RSSI_THRESHOLD_DB   # 仅在切换到固定模式时作为初值
    DASHBOARD_DATA["cs_threshold"] = a.cs_threshold
    DASHBOARD_DATA["gate_auto"] = gate_auto
    DASHBOARD_DATA["cs_margin"] = a.cs_margin
    DASHBOARD_DATA["dc_offset_hz"] = dc_hz
    DASHBOARD_DATA["bw_khz"] = a.bw
    DASHBOARD_DATA["bw_narrow_khz"] = a.bw_narrow

    if a.iq_file:
        src = IQFileSource(a.iq_file, hw_tune, sample_rate, block_size, dc_offset=dc_hz,
                           realtime=a.realtime)
        global CLOCK
        _t0 = time.time()
        CLOCK = lambda: _t0 + src.t
    else:
        src = RTLTcpSource(TCP_HOST, TCP_PORT, hw_tune, sample_rate, block_size,
                           dc_offset=dc_hz, gain_db=a.gain, tuner=a.tuner)
    if fc0013:
        frontend = FC0013Receiver(dc_hz, a.rssi_offset, a.fm_clip, joint=not a.no_fc0013_joint)
    else:
        frontend = SDRFrontendFSK(sample_rate, halfband_n, mid_rate,
                                  dc_offset=dc_hz, user_offset=0.0, bw=a.bw*1e3,
                                  rssi_offset=a.rssi_offset, afc_enable=(not a.afc_off),
                                  afc_max_hz=a.afc_max, afc_gain=a.afc_gain,
                                  afc_max_step=a.afc_max_step,
                                  afc_fast_acquire=(not a.afc_no_fast_acquire),
                                  bw_narrow=a.bw_narrow*1e3, afc_mode=a.afc_mode, fm_clip=a.fm_clip)
    route_km_map = ArrivalEstimator.parse_route_km_items(a.route_km)
    arrival_estimator = ArrivalEstimator(max_seconds=max(1.0, a.eta_max_min*60.0),
                                         route_km_map=route_km_map)
    DASHBOARD_DATA["_arrival_estimator"] = arrival_estimator
    decoder = LBJRealtimeDecoder(BASEBAND_RATE, BAUD_RATE, arrival_estimator=arrival_estimator,
                                 bch_t=a.bch_t, bch_max_2bit=a.bch_max_2bit,
                                 preamble_afc=(not fc0013 and a.afc_mode == "bit" and not a.afc_off),
                                 afc_freeze=(not a.no_afc_freeze),
                                 slicer_zero=(a.slicer == "zero"),
                                 addr_compat=(not a.strict_addr),
                                 smooth=a.smooth, detector=a.detector)
    rssi_gate = RSSIGate(on_db=a.cs_threshold, hysteresis_db=a.rssi_hyst,
                         hold_ms=a.rssi_hold_ms, confirm_blocks=a.rssi_confirm_blocks,
                         enabled=(not a.no_rssi_gate),
                         auto=gate_auto, margin_db=a.cs_margin)

    UI_STATE.update(details=a.details, stop_notice=None, file_done=False)
    if a.details:
        print("="*42)
        print("  RTL-SDR LBJ 接收程序")
        print("="*42)
        if a.iq_file:
            print(f"  数据源: IQ 文件 {a.iq_file} ({src.total_s:.1f} s, 录制中心 {hw_tune/1e6:.6f} MHz)"
                  + ("  实时回放" if a.realtime else "  尽快回放"))
        print(f"  频率: {a.freq:.4f} MHz  调谐: {hw_tune/1e6:.6f} MHz")
        print(f"  采样: 960 kS/s  块长: {block_size} IQ")
        print("  车次分类  2026 版")
        if fc0013:
            print("  FC0013 两级 AFC 已开启"
                  "，搜索范围 ±165 kHz")
            print(f"  调谐偏置 {dc_hz/1000:+.3f} kHz  判决方式 {a.detector}")
            if a.detector == "tone" and frontend.joint:
                print("  弱信号联合判决已启用，需保持错包拦截开启")
        else:
            print(f"  链路: {frontend.chain_desc}")
            if dc_hz != 0:
                print(f"  DC避让: {dc_hz/1e3:+.1f} kHz DDC")
            else:
                print("  DC避让: 关闭")
            if frontend.nar_flt is not None:
                print(f"  信道带宽: 宽 {a.bw:.1f} kHz 捕获 / 窄 {a.bw_narrow:.1f} kHz 解码 (残余频偏≤{frontend.narrow_tol_hz/1e3:.1f} kHz 时用窄带)")
            else:
                print(f"  信道带宽: {a.bw:.1f} kHz" + ("  (AFC 关闭，窄带切换不可用)" if a.afc_off and 0 < a.bw_narrow < a.bw else ""))
            print(f"  AFC: {'关闭' if a.afc_off else f'开启 ±{a.afc_max:.0f} Hz, gain={a.afc_gain:.2f}, step≤{a.afc_max_step:.0f}, release_reset={not a.keep_afc_after_packet}'}")
            print(f"  解码设置: 前导检测={'按比特' if a.afc_mode=='bit' else '按数据块'}  "
                  f"同步后冻结={'关' if a.no_afc_freeze else '开'}  判决门限={'锁定后固定0' if a.slicer=='zero' else '峰值跟踪'}  "
                  f"判决前滤波={'整比特积分' if a.smooth=='box' else '高斯平滑'}  "
                  f"FM限幅={'关' if a.fm_clip<=0 else f'±{a.fm_clip:.2f}'}")
            if a.detector == "tone":
                print("  位判决: 锁定且双音估计有效时使用双音能量，否则使用鉴频")
                if not a.no_rssi_gate:
                    print("  \033[93m门限过高时，可用 --no-rssi-gate 关闭 RSSI 门控\033[0m")
            else:
                print("  位判决: 鉴频和平滑")
        print(f"  BCH: {f'双比特纠错和偶校验，每条报文的双错码字上限 {a.bch_max_2bit}（负值不限）' if a.bch_t==2 else '单比特纠错'}")
        print("  地址字: " + ("严格校验" if a.strict_addr else "兼容非标地址字"))
        if fc0013 and (gate_auto or a.no_rssi_gate):
            print("  检测到前导后开始解调，未设置固定 RSSI 门限")
        elif a.no_rssi_gate:
            print("  RSSI门控: 关闭")
        elif gate_auto:
            print(f"  RSSI门控: 自动底噪跟踪 ON=底噪+{rssi_gate.margin_db:.1f} dB OFF=底噪+{rssi_gate.off_margin_db:.1f} dB hold={a.rssi_hold_ms:.0f} ms")
        else:
            print(f"  RSSI门控: 固定 ON={a.cs_threshold:.0f} dB OFF={a.cs_threshold-a.rssi_hyst:.0f} dB hold={a.rssi_hold_ms:.0f} ms")
        print(f"  RSSI偏移: {a.rssi_offset:.0f} dB")
        if route_km_map:
            route_desc = ", ".join(f"{r}={ArrivalEstimator._format_km(k)}" for r, k in route_km_map.items())
        else:
            route_desc = "请按 K 或用 --route-km 设置本站公里标"
        print(f"  到达估算: {route_desc}，下行公里标增大，上行公里标减小")
        print("="*42)

    elif a.batch:
        print(f"  数据源: IQ 文件 {a.iq_file} ({src.total_s:.1f} s, 录制中心 {hw_tune/1e6:.6f} MHz)")
        if fc0013:
            print("  FC0013 两级 AFC 已开启")
    elif a.iq_file:
        print("正在打开文件…", flush=True)
    else:
        print(f"正在连接接收棒  {a.freq:.4f} MHz", flush=True)
        print("手机上请允许驱动访问 USB。", flush=True)

    if a.batch:
        run_batch(src, frontend, decoder, rssi_gate, (not a.keep_afc_after_packet), details=a.details)
        return

    src.open()
    t = threading.Thread(target=_interactive_receiver,
                         args=(src, frontend, decoder, rssi_gate, (not a.keep_afc_after_packet)),
                         daemon=True)
    t.start()
    try:
        draw_ansi_ui(src, frontend=frontend, rssi_gate=rssi_gate)
    except KeyboardInterrupt:
        UI_STATE["running"] = False
    UI_STATE["running"] = False
    src.close()
    t.join(timeout=2.0)

if __name__ == "__main__":
    main()
