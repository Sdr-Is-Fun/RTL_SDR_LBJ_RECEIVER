#!/usr/bin/env python3
"""
SDR-LBJ — 基于 RTL-SDR / rtl_tcp 的 LBJ 列车接近预警信息接收程序
==========================================================================
821.2375 MHz，POCSAG 1200 bps 直接调频。固定 960 kS/s IQ 采样。

接收链路:
  RTL IQ → IQ 校正 → DDC (50 kHz DC 避让 + AFC) → 半带抽取 → 信道滤波 → FIR 抽取 → 48 kS/s
  → [宽带捕获 | 窄带解码] → FM 鉴频 → 导前码 AFC / DC 校正 → 高斯平滑 → DPLL 位同步
  → POCSAG 同步 / BCH 纠错 → LBJ 解析 (短报文与详细报文同批次配对) → 界面显示 / 到达时间估算

参数和用法见 README。
"""
from __future__ import annotations
import argparse, os, sys, time, socket, struct, threading, re, unicodedata, queue
import subprocess
from collections import deque
import numpy as np
from numpy.typing import NDArray
import scipy.signal as ssig
from scipy.signal import firwin, lfilter, lfilter_zi

if os.name == 'nt': os.system('')

# ═══════════════════════════════════════════════════════════
#  固定参数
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
BLOCK_SIZE           = 65_536
DEFAULT_DC_OFFSET_HZ = 50_000.0
DEFAULT_BW_KHZ       = 35.0
DEFAULT_AFC_MAX_HZ   = 8_000.0
DEFAULT_RSSI_THRESHOLD_DB = -55.0
DEFAULT_RSSI_HYST_DB      = 4.0
DEFAULT_RSSI_HOLD_MS      = 700.0
DEFAULT_RSSI_MARGIN_DB    = 3.0     # 自动门控：高出底噪多少 dB 打开
DEFAULT_BW_NARROW_KHZ     = 20.0    # 窄带解码带宽
DEFAULT_FM_CLIP           = 0.45    # 送 DPLL 前限幅 (≈10.8 kHz，大于 4.5k 频偏 + 6k 未修正频偏)
DEFAULT_ETA_MAX_SECONDS   = 6 * 3600

R820T_GAINS = [
    0.0, 0.9, 1.4, 2.7, 3.7, 7.7, 8.7, 12.5, 14.4, 15.7,
    16.6, 19.7, 20.7, 22.9, 25.4, 28.0, 29.7, 32.8, 33.8, 36.4,
    37.2, 38.6, 40.2, 42.1, 43.4, 43.9, 44.5, 48.0, 49.6
]
CMD_SET_FREQ=0x01; CMD_SET_SAMPLERATE=0x02; CMD_SET_GAINMODE=0x03
CMD_SET_GAIN=0x04; CMD_SET_FREQCORR=0x05; CMD_SET_AGC=0x08

# ═══════════════════════════════════════════════════════════
#  全局状态
# ═══════════════════════════════════════════════════════════
CLOCK = time.time   # IQ 文件回放时替换为文件时间，保证报文合并/会话超时按真实时间计算
UI_STATE = {"running":True,"keywords":[],"input_mode":False,
    "filter_mode":"highlight","strict_filter":True,"show_err_warn":True,"show_help":False}
LATEST_RAW_DATA = {"train":"----","direction":"未知","speed":"---",
    "position":"---.-","loco":"----","loco_code":"---","route":"----","route_valid":False,"is_detailed":False,"addr_nonstd":False}
DASHBOARD_DATA = {"freq":821.2375e6,"gain":HW_GAIN_DB,"ppm":PPM,
    "sample_rate_k":960,"rssi":-140.0,"cs_threshold":DEFAULT_RSSI_THRESHOLD_DB,
    "rssi_gate":"OFF","rssi_hold_ms":0.0,
    "afc_hz":0.0,"afc_err_hz":0.0,"afc_score":0.0,
    "user_km":None,"current_route":"----","current_route_km":None,"current_route_km_text":"---",
    "route_km_map":{},"known_routes":[],"eta_seconds":None,"eta_time":"--:--:--","eta_distance_km":None,
    "eta_status":"未设置线路位置","eta_train":"----","eta_route":"----",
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
    """Non-blocking single-key read.

    Termux/Linux uses select + tty/termios. Windows has no termios, so use
    msvcrt. Keeping this function non-blocking is important because the UI
    refresh loop calls it every 50 ms.
    """
    # Windows console path: tty/termios do not exist on Windows.
    if os.name == 'nt':
        try:
            import msvcrt
            if not msvcrt.kbhit():
                return None
            ch = msvcrt.getwch()
            # Arrow/function keys are returned as a prefix followed by another char.
            if ch in ('\x00', '\xe0'):
                if msvcrt.kbhit():
                    msvcrt.getwch()
                return None
            return ch.lower()
        except Exception:
            return None

    # Termux / Linux / macOS path. Import inside the try so Windows/limited
    # environments never crash before the exception handler is active.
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
def get_train_category(train_no, is_detailed):
    if not train_no or train_no in ("等待信号...","----"): return "等待信号..."
    # 只收到详细报文、配不上车次的条目
    if train_no.startswith("车次未知"):
        return "车次未知"
    tn=train_no.replace(" ","").strip().upper()
    # 规范 8.1.7 / 8.1.8 规定的特殊车次
    if tn == "88888":
        return "不明车次"
    if tn == "99998":
        return "出入库检测"
    for p,c in [('K',"快速旅客列车"),('Z',"直达特快列车"),('T',"特快旅客列车"),
        ('G',"高速动车组"),('D',"动车组列车"),('C',"城际动车组"),('X',"行包货物列车"),('Y',"旅游旅客列车")]:
        if tn.startswith(p): return c
    if tn.startswith('00'):
        d=''.join(filter(str.isdigit,tn))
        if d:
            n=int(d)
            if 1<=n<=100: return "动车组有火回送"
            if 101<=n<=198: return "动车组无火跨局回送"
            if 201<=n<=298: return "动车组无火管内回送"
            if 301<=n<=398: return "跨局回送客车"
            if 401<=n<=498: return "管内回送客车"
    d=''.join(filter(str.isdigit,tn))
    if d:
        n=int(d)
        ranges=[(10001,19998,"技术直达货运列车"),(20001,29998,"直通货运列车"),(30001,39998,"区段货运列车"),
            (40001,44998,"摘挂列车"),(45001,49998,"小运转列车"),(50001,50998,"客车单机"),
            (51001,51998,"货车单机"),(52001,52998,"小运转单机"),(53001,54998,"补机"),
            (55001,55998,"试运行列车"),(56001,56998,"轨道车、小型工程车"),(57001,57998,"路用列车"),
            (58101,58998,"救援列车"),(60001,69998,"工厂自备车"),(70001,70998,"超限货运列车"),
            (71001,72998,"万吨货物列车"),(73001,74998,"冷藏列车"),(75001,75998,"集装箱专列"),
            (80001,81748,"直达货运/五定班列"),(81751,81998,"快运货运列车"),(82001,84998,"煤炭直达列车"),
            (85001,85998,"石油直达列车"),(86001,86998,"始发直达列车"),(87001,87998,"空车直达列车"),
            (88001,88998,"汽运专列"),(90001,91998,"军用列车(满载)"),(93001,94998,"军用列车(空车)")]
        for lo,hi,cat in ranges:
            if lo<=n<=hi: return cat
        if 1<=n<=9998 and not tn.startswith('00'):
            return "普通旅客列车" if is_detailed else "等待详细报文确认..."

    return "未知类别"

class ArrivalEstimator:
    def __init__(self, user_km=None, max_seconds=DEFAULT_ETA_MAX_SECONDS, route_km_map=None):
        self.default_km = None if user_km is None else float(user_km)
        self.down_increases = True
        self.max_seconds = float(max_seconds)
        self.route_km_map = {}
        self.known_routes = []
        if route_km_map:
            for route, km in route_km_map.items():
                self.set_route_km(route, km)
        self._update_route_display("----")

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
        return self.default_km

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
            DASHBOARD_DATA.update({
                "eta_seconds": None,
                "eta_time": "--:--:--",
                "eta_distance_km": None,
                "eta_status": "未设置线路位置" if route != "----" else "线路未知",
                "eta_train": "----",
                "eta_route": route,
            })

    def set_user_km(self, user_km):
        km = self._parse_km(user_km)
        self.default_km = km
        self._update_route_display(DASHBOARD_DATA.get("route"))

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

    def update_from_dashboard(self, good_data=True, now=None):
        route = self._clean_route(DASHBOARD_DATA.get("route"))
        route_good = bool(good_data and self.is_reliable_route_text(route))
        if route_good:
            self._remember_route(route)
        self._update_route_display(route if route_good or route in self.route_km_map else route)

        if not good_data:
            DASHBOARD_DATA["eta_status"] = "错包忽略"
            return False

        if not route:
            DASHBOARD_DATA["eta_status"] = "线路未知"
            return False

        user_km = self._select_km_for_route(route)
        if user_km is None:
            DASHBOARD_DATA.update({
                "eta_seconds": None,
                "eta_time": "--:--:--",
                "eta_distance_km": None,
                "eta_status": "未设置线路位置",
                "eta_route": route,
            })
            return False

        train = DASHBOARD_DATA.get("train", "----")
        direction = DASHBOARD_DATA.get("direction", "未知")
        speed = self._parse_float(DASHBOARD_DATA.get("speed"))
        train_km = self._parse_float(DASHBOARD_DATA.get("position"))

        if not train or train == "----":
            DASHBOARD_DATA["eta_status"] = "等待车次"
            return False
        if direction not in ("上行", "下行"):
            DASHBOARD_DATA["eta_status"] = "方向未知"
            return False
        if speed is None or speed <= 0:
            DASHBOARD_DATA["eta_status"] = "速度无效"
            return False
        if train_km is None:
            DASHBOARD_DATA["eta_status"] = "公里标无效"
            return False

        if self.down_increases:
            distance_km = user_km - train_km if direction == "下行" else train_km - user_km
        else:
            distance_km = train_km - user_km if direction == "下行" else user_km - train_km

        if distance_km < -0.02:
            DASHBOARD_DATA.update({
                "eta_seconds": None,
                "eta_time": "--:--:--",
                "eta_distance_km": None,
                "eta_status": "远离/已过",
                "eta_train": train,
                "eta_route": route,
            })
            return False

        distance_km = max(0.0, distance_km)
        eta_seconds = distance_km / speed * 3600.0
        if eta_seconds > self.max_seconds:
            DASHBOARD_DATA.update({
                "eta_seconds": None,
                "eta_time": "--:--:--",
                "eta_distance_km": distance_km,
                "eta_status": "ETA过大",
                "eta_train": train,
                "eta_route": route,
            })
            return False

        if now is None:
            now = time.time()
        eta_time = self._format_eta_time(now + eta_seconds)
        DASHBOARD_DATA.update({
            "eta_seconds": eta_seconds,
            "eta_time": eta_time,
            "eta_distance_km": distance_km,
            "eta_status": "即将到达" if eta_seconds <= 10 else "接近",
            "eta_train": train,
            "eta_route": route,
        })
        return True


# ═══════════════════════════════════════════════════════════
#  DSP 前端组件: IQ校正→DDC→抽取→信道滤波→FM鉴频
# ═══════════════════════════════════════════════════════════
class IQCorrector:
    """RTL-SDR I/Q校正: DC泄漏去除 + 增益不平衡补偿"""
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
            self._gr=max(0.9,min(1.1,self._gr))  # clamp系数本身而非条件应用
            q*=self._gr
        return (i+1j*q).astype(np.complex64)

class DDC:
    """数字下变频 — 偏移调谐绕开 RTL-SDR DC spike，并支持 AFC 微调"""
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
    """整数样点延迟线 (用于宽/窄两路鉴频输出对齐)。"""
    def __init__(self, d):
        self.d = int(d)
        self._buf = np.zeros(self.d, dtype=np.float32)
    def process(self, y):
        if self.d <= 0:
            return y
        z = np.concatenate([self._buf, np.asarray(y, dtype=np.float32)])
        n = len(y)
        self._buf = z[n:]
        return z[:n]

class ChannelFilter:
    """信道滤波 — 复数lfilter, 单次调用处理I/Q"""
    def __init__(self, sr, bw=15000.0):
        cut=min(bw/2.0,sr*0.45); tw=max(bw*0.1,1000)
        nt=max(31,min(int(4*sr/tw),511))|1
        self.h=firwin(nt,cut,fs=sr,window="blackmanharris").astype(np.float32)
        self._z=np.zeros(nt-1,dtype=np.complex64)
    def process(self, iq):
        out,self._z=lfilter(self.h,1.0,iq,zi=self._z)
        return out

def _decimate_keep_phase(out, d, phase):
    """按 d 抽取并保持跨块抽取相位连续。

    phase 是本块中第一个要保留的样点下标 (0..d-1)。块长不是 d 的整数倍时，
    下一块的起始下标 = (phase - len(out)) mod d，保证全局采样间隔恒为 d。
    返回 (抽取结果, 下一块的 phase)。
    """
    n = len(out)
    y = out[phase::d]
    return y, (phase - n) % d

class HalfbandDec:
    """半带抽取 — 复数lfilter + 2倍下采样，抽取相位跨块连续"""
    def __init__(self, nt=63):
        self.h=firwin(nt,0.25,window="blackmanharris").astype(np.float32)
        self._z=np.zeros(nt-1,dtype=np.complex64)
        self._phase=0
    def process(self, iq):
        out,self._z=lfilter(self.h,1.0,iq,zi=self._z)
        y,self._phase=_decimate_keep_phase(out,2,self._phase)
        return y

class FIRDec:
    """FIR抽取 — 复数lfilter + N倍下采样，抽取相位跨块连续

    每块 16384 点进入 ÷5 不能整除，必须保存抽取相位，否则块边界处采样间隔会变成 4。
    """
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
    """FM鉴频 — 无硬限幅, 直接相位差, 输出归一化到[-1,1]
    原理: angle(x[n]·conj(x[n-1])) 只取决于瞬时频率，与幅度无关
    对照SX1276第⑩级: 瞬时频率偏移方向→0/1判决"""
    def __init__(self): self._prev=np.complex64(0)
    def process(self, iq):
        buf=np.empty(len(iq)+1,dtype=np.complex64)
        buf[0]=self._prev; buf[1:]=iq; self._prev=iq[-1]
        # 输出/π归一化到[-1,1], DPLL的hyst=0.03在此范围内有效
        return (np.angle(buf[1:]*np.conj(buf[:-1]))*(1.0/np.pi)).astype(np.float32)


class NoiseFloorTracker:
    """RSSI 底噪跟踪。

    最近 window_s 秒内所有块 RSSI 的低分位数 (默认 20%) 作为底噪。
    所有块都参与统计 (包括门控打开时)，因此门控不会因为底噪抬升而永远卡在打开状态；
    只要信号占空比 < 80%，20% 分位数仍然落在纯噪声块上。
    """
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
    """RSSI 接收门控。

    RSSI 只决定是否允许接收机工作，不直接参与 FSK 0/1 判决。
    有效后会保持 hold_ms，避免包中 RSSI 短时跌落导致 DPLL 被切碎。

    自动模式 (auto=True，默认)：
      分别跟踪宽带 RSSI 和窄带 RSSI 的底噪，判决量 = max(宽带高出底噪, 窄带高出底噪)。
      高出 ≥ margin_db 打开，低于 off_margin_db 开始计保持时间。
      窄带判决量对弱信号更灵敏 (噪声少 ~2.4 dB)，宽带判决量保证大频偏信号也能打开门控。
    固定模式 (auto=False)：宽带 RSSI 与绝对阈值 on_db 比较。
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
        """设定自动模式余量并切换到自动模式。释放余量 = 打开余量 - 1.5 dB (最少 0.5 dB)。"""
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
            # 底噪尚未建立 (启动后约 0.5 s)，保持关闭。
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
            # ACTIVE/HOLD 中，判决量只要高于释放门限就刷新保持时间。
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
    """导前码 AFC + FM 后 DC 校正。

    FMDemod 输出 y = angle(x[n] * conj(x[n-1])) / pi，满足:
        f_inst_hz = y * fs / 2

    1010 导前码中 mark/space 基本各占一半，FM 均值近似等于残余频偏。
    本模块只在检测到强交替特征时反馈 DDC/NCO；同时保留一个慢速 DC 校正，
    防止残余频偏直接推偏 DPLL 判决门限。

    - 捕获/跟踪两段式。每包 (reset 后) 首个 score >= acq_score 的导前码块，
        按估计值一次性修正 NCO (增益 1，仅受 ±max_afc_hz 限制)；之后回到
        loop_gain + max_step_hz 的精跟踪。
      - NCO 移动 delta Hz 后，下一块鉴频输出的 DC 会同步减少 delta*2/fs，
        因此 dc_norm 同步扣减，避免导前码结束后 (alpha=0.01) 数据段被反向推偏。
      - 本块输出使用 NCO 移动前的 dc_norm (本块样点是在旧 NCO 下产生的)。
      - afc_hz 始终等于已经写入 DDC 的补偿值；小于 5 Hz 的修正视为死区不累计。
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
        # 双带宽：最近一次导前码估计后的残余频偏 (None = 本包还没见到导前码)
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
        # 当前块的残余频偏归一化估计。对称 2FSK 导前码下，均值就是载波残余频偏。
        dc_now = self._trimmed_mean(finite, trim=0.1)
        max_norm = 2.0 * self.max_afc_hz / self.fs
        dc_now = float(np.clip(dc_now, -max_norm, max_norm))
        yc = yy - dc_now
        spb = max(1, int(round(self.fs / BAUD_RATE)))  # 48k/1200 = 40
        if len(yc) > spb:
            pwr = float(np.mean(yc * yc)) + 1e-12
            # 1010 导前码延迟 1bit 后应强负相关；随机数据/噪声得分低。
            score = -float(np.mean(yc[:-spb] * yc[spb:])) / pwr
        else:
            score = 0.0
        return dc_now, score

    def process(self, y, ddc: DDC, update_allowed=True):
        """单路径接口。"""
        return self.process_dual(y, None, ddc, update_allowed)[0]

    def process_dual(self, y_w, y_n, ddc: DDC, update_allowed=True, nco_update=True):
        """双带宽。y_w: 宽带鉴频输出；y_n: 窄带鉴频输出 (与 y_w 时间对齐，可为 None)。

        两路各自算导前码得分，用得分高的一路估计频偏：信号在窄带内时窄带噪声少、得分高；
        频偏大到窄带切掉一部分信号时窄带得分下降，自动改用宽带估计 (捕获)。
        两路同一载波，FM 均值相同，共用一个 dc_norm。返回 (y_w - dc, y_n - dc)。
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
            # RSSI gate 未打开时冻结 AFC/DC 估计，只应用已有校正，避免噪声训练 AFC。
            self.last_score = 0.0
            self.last_err_hz = self.dc_norm * self.fs * 0.5
            self.blk_err_w_hz = None
            return _sub()

        aw = self._analyze(yw)
        an = self._analyze(yn) if yn is not None else None
        # 宽带整块均值 (不论是否导前码)，用于本包还没见到导前码时粗判信号是否在窄带内。
        self.blk_err_w_hz = None if aw is None else aw[0] * self.fs * 0.5
        if aw is None and an is None:
            return _sub()
        if an is not None and (aw is None or an[1] >= aw[1]):
            dc_now, score = an; path = "N"
        else:
            dc_now, score = aw; path = "W"
        self.last_score = score
        max_norm = 2.0 * self.max_afc_hz / self.fs

        # 慢速 FM DC 校正：无论是否确认导前，都防止 DPLL 门限长期偏移。
        # 导前确认时加快；未确认时极慢，避免 payload 码型把均值拉偏。
        alpha_dc = 1.0 if score >= self.min_alt_score else 0.01
        self.dc_norm += alpha_dc * (dc_now - self.dc_norm)
        self.dc_norm = float(np.clip(self.dc_norm, -max_norm, max_norm))

        # 本块样点是在旧 NCO 下产生的，必须用 NCO 移动前的 dc_norm 输出。
        out = _sub()

        if score >= self.min_alt_score and not nco_update:
            # 比特级 AFC 模式：块统计量不直接改 NCO，只给出残余频偏
            # (取得分高的一路)，用于选择宽/窄解码路径。否则路径只能看宽带块均值，
            # 宽带内有强载波干扰时会被拉到宽带，鉴频器被干扰捕获，导前码均值变成干扰频率。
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
                # 捕获：整块 (~82 bit) 导前码均值估计足够准，一次性修正。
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
                # NCO 移动 delta 后，鉴频输出 DC 下降 delta*2/fs，dc_norm 同步扣减。
                # (滤波器群时延约 1.1 ms ≈ 53 样点@48k，下一块开头这一小段仍是旧频率，
                #  影响 <2% 块长，且 AFC 更新后 DPLL 会软复位。)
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
#  前端: IQ校正→DDC→HB抽取→信道滤波→FIR抽取→FM鉴频
# ═══════════════════════════════════════════════════════════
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

        # 双带宽：宽带 (bw) 负责捕获导前码/估计大频偏，窄带 (bw_narrow) 负责解码。
        # 窄带滤波器放在 48k 之后 (约 97 tap，算量很小)；宽带鉴频输出延迟同样的群时延，
        # 两路逐样点对齐，包中途切换路径不会错位。
        self.bw = float(bw)
        self.bw_narrow = float(bw_narrow or 0.0)
        self.nar_flt = None; self.fm_n = None; self.wide_delay = None
        if self.afc.enabled and 0.0 < self.bw_narrow < self.bw:
            self.nar_flt = ChannelFilter(BASEBAND_RATE, self.bw_narrow)
            self.fm_n = FMDemod()
            self.wide_delay = DelayLine((len(self.nar_flt.h) - 1) // 2)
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
        """解码走窄带的条件 (窄带已启用)：
          - 本包已见导前码：最近一次导前码估计后的残余频偏 ≤ 容限；
          - 本包还没见导前码 (弱信号/导前码漏检)：宽带本块均值 ≤ 0.75×容限。
            弱信号下噪声样点围绕 0 分布，会把均值往 0 拉 (5 kHz 频偏约读成 4.1 kHz)，
            所以这里取得保守一些；拿不准时走宽带。"""
        if self.nar_flt is None:
            return False
        r = self.afc.resid_hz
        if r is not None:
            return abs(r) <= self.narrow_tol_hz
        b = self.afc.blk_err_w_hz
        return b is None or abs(b) <= 0.75 * self.narrow_tol_hz

    def process(self, iq, rssi_gate=None, afc_frozen=False):
        """返回 (归一化浮点基带, 平均RSSI_dB, RSSI门控是否有效)。
        afc_frozen：解码器已收到同步字，本包内冻结 AFC/DC 估计并保持解码路径不变。"""
        x = self.iq_corr.process(iq)
        x = self.ddc.process(x)
        for h in self.hbs:
            x = h.process(x)
        x = self.ch_flt.process(x)
        x = self.fir_dec.process(x)

        rssi = float(10.0 * np.log10(np.vdot(x, x).real / max(1, len(x)) + 1e-12) + self.rssi_offset)
        y = self.fm.process(x)
        y_n = None; rssi_n = None
        if self.nar_flt is not None:
            xn = self.nar_flt.process(x)
            rssi_n = float(10.0 * np.log10(np.vdot(xn, xn).real / max(1, len(xn)) + 1e-12) + self.rssi_offset)
            y_n = self.fm_n.process(xn)
            y = self.wide_delay.process(y)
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
        if self.fm_clip > 0.0:
            # 限幅 FM 尖峰，减小单个"点击"对 DPLL 峰值跟踪门限的影响
            out = np.clip(out, -self.fm_clip, self.fm_clip)
        return out, rssi, rx_active

    def apply_bit_afc(self, raw_mean):
        """解码器在比特流上确认导前码后，用该段原始鉴频均值 (归一化) 修正 NCO。
        本包第一次：一次修正到位；之后：loop_gain 倍、单步 ≤ max_step。返回实际修正量 Hz。"""
        a = self.afc
        if not a.enabled:
            return 0.0
        max_norm = 2.0 * a.max_afc_hz / a.fs
        f_err = float(np.clip(raw_mean * a.fs * 0.5, -a.max_afc_hz, a.max_afc_hz))
        if not a.acquired:
            step = f_err; a.acquired = True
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

    def reset_afc(self):
        """复位 AFC/NCO 到基础 DDC。用于手动调频/PPM变化，或一次RSSI门控接收释放后。"""
        self.afc.reset()
        self.ddc.set_offset(self.base_ddc)

    def consume_afc_updated(self):
        updated = bool(self.afc.updated)
        self.afc.updated = False
        return updated

# ═══════════════════════════════════════════════════════════
#  rtl_tcp 数据源
# ═══════════════════════════════════════════════════════════
class RTLTcpSource:
    def __init__(self, host, port, freq_hz, sample_rate, block_size, dc_offset=0.0):
        self.host=host; self.port=port; self.freq_hz=freq_hz
        self.dc_offset=dc_offset  # 软件DC偏移量，set_freq时需要补偿
        self.sample_rate=sample_rate; self.block_size=block_size
        self._q=queue.Queue(maxsize=15); self._running=False
        self._thread=None; self._sock=None; self._error=None
        self.dropped=0   # DSP 跟不上实时时丢弃的块数

    def set_freq(self, target_freq):
        """设置目标频率，自动减去dc_offset发给硬件"""
        hw_freq = target_freq - self.dc_offset
        self.freq_hz = hw_freq
        self._send_cmd(CMD_SET_FREQ, int(hw_freq))
    def set_gain(self, g):
        nearest=min(R820T_GAINS,key=lambda x:abs(x-g))
        self._send_cmd(CMD_SET_GAINMODE,1); self._send_cmd(CMD_SET_GAIN,int(nearest*10))
        return nearest
    def set_ppm(self, p): self._send_cmd(CMD_SET_FREQCORR,int(p))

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
            self._sock.settimeout(None)
            self._send_cmd(CMD_SET_SAMPLERATE,self.sample_rate)
            self._send_cmd(CMD_SET_FREQ,int(self.freq_hz))
            self._send_cmd(CMD_SET_GAINMODE,1)
            self._send_cmd(CMD_SET_GAIN,int(DASHBOARD_DATA.get("gain",HW_GAIN_DB)*10))
            self._send_cmd(CMD_SET_FREQCORR,int(DASHBOARD_DATA.get("ppm",PPM)))
            self._send_cmd(CMD_SET_AGC,0)
            stream=self._sock.makefile('rb')
            while self._running:
                data=stream.read(chunk_bytes)
                if not data:
                    if self._running: self._error="rtl_tcp 服务端已断开"; break
                if len(data)<chunk_bytes: continue
                iq=np.frombuffer(data,dtype=np.uint8).astype(np.float32)
                iq_c=(iq[0::2]-127.5)/128.0+1j*(iq[1::2]-127.5)/128.0
                try: self._q.put(iq_c.astype(np.complex64),timeout=1.0)
                except queue.Full: self.dropped+=1
        except ConnectionRefusedError: self._error="【连接被拒】请确认是否已授权 USB"
        except Exception as e:
            if self._running: self._error=f"网络异常: {e}"

    def _send_cmd(self, cmd_id, param):
        if self._sock:
            try: self._sock.sendall(struct.pack(">BI",cmd_id,param&0xFFFFFFFF))
            except: pass
    def qdepth(self): return self._q.qsize()
    def open(self):
        self._running=True; self._start_android_driver()
        self._thread=threading.Thread(target=self._reader_task,daemon=True); self._thread.start()
    def read(self):
        for _ in range(20):
            if self._error: raise RuntimeError(self._error)
            try: return self._q.get(timeout=0.5)
            except queue.Empty: continue
        raise RuntimeError("等待数据流超时，硬件可能未授权。")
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
    """fixed_th=None：判决门限取峰值跟踪中点；给定数值：门限固定为该值 (AFC 锁定后用 0)。
    峰值跟踪始终运行，用于计算迟滞量。返回值末尾多一个列表：每个比特的采样点下标。"""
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

class LBJRealtimeDecoder:
    def __init__(self, fs=48000, baud_rate=1200, arrival_estimator=None, bch_t=2, bch_max_2bit=1,
                 preamble_afc=True, afc_freeze=True, slicer_zero=True, addr_compat=True):
        self.arrival_estimator = arrival_estimator
        self.syndrome_lut=_build_syndrome_lut()
        self.bch_t = 2 if int(bch_t) >= 2 else 1
        self.syndrome_lut2=_build_syndrome_lut2() if self.bch_t>=2 else None
        # 每条报文 (地址字+消息字) 允许出现 2 bit 修正的码字数；<0 表示不限。
        # 纠 2 bit 时随机字被接受的概率约 26% (纠 1 bit 时约 3%)，DPLL 失锁产生的
        # 乱码更容易混过 strict_filter，因此默认每条报文最多 1 个码字做 2 bit 修正。
        self.bch_max_2bit = int(bch_max_2bit)
        self.bch_last_fix = 0
        self.current_msg_2bit = 0
        # A. 比特级导前码检测：在 DPLL 输出的比特流上找 24 bit 的 1010 图样 (容错 2 bit)，
        #    找到后用这 24 bit 对应的原始鉴频输出求均值，作为频偏估计交给前端做 AFC。
        self.preamble_afc = bool(preamble_afc)
        self.PRE_BITS = 24; self.PRE_TOL = 2
        self.PRE_MASK = (1 << self.PRE_BITS) - 1
        self.PRE_A = int("10" * (self.PRE_BITS // 2), 2); self.PRE_B = self.PRE_A ^ self.PRE_MASK
        self.spb = int(round(fs / baud_rate))
        self.RB_N = 16384                                  # 原始鉴频输出环形缓冲 (约 0.34 s)
        self.rb = np.zeros(self.RB_N, dtype=np.float32); self.rb_abs = 0
        # B. 同步字之后冻结 AFC/DC，直到本批结束后 64 bit 内没有新的同步字
        self.afc_freeze_on = bool(afc_freeze)
        # C. 锁定 (比特级 AFC 已执行) 后，DPLL 判决门限固定为 0
        self.slicer_zero = bool(slicer_zero)
        self._reset_v163_state()
        # 兼容地址字校验位不规范的电台
        # 1234000~1234007 共用 18 位地址 154250，详细报文 1234002 的地址字必须在第 2 帧。
        # 部分电台发的这个地址字，第 1~21 位数据正确，但 BCH 校验位不符合规范。
        # 开启后：第 2 帧地址字 BCH 不通过时，若数据位与预期完全一致且偶校验正确，则接受，并打"非标"标记。
        self.addr_compat = bool(addr_compat)
        self.LBJ_ADDR18 = 1234000 >> 3
        self.LBJ_DETAIL_FRAME = 2
        self.batch_lbj_func = None       # 本批短报文 (第 0 帧) 地址字的功能码，用来核对详细报文地址字
        self.current_msg_nonstd = False  # 当前报文的地址字是否按"非标"规则接受
        self.nonstd_count = 0            # 按"非标"规则接受的地址字计数 (统计用)
        taps=ssig.firwin(numtaps=31,cutoff=1200,fs=fs,window=('gaussian',7.0))
        self.b_smooth=taps/np.sum(taps); self.zi_smooth=ssig.lfilter_zi(self.b_smooth,1.0)*0.0
        self.GDELAY=(len(self.b_smooth)-1)//2   # 高斯平滑群时延 (样点)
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
            151:'NJ2',152:'东风7G',153:'NDJ3',157:'FXN3D',158:'东风11G',160:'HXN3',161:'HXN5',162:'HXN3B',
            163:'HXN5B',167:'FXN3B',170:'FXN5C',171:'FXN3-J',201:'8G',202:'8K',203:'6G',204:'6K',
            205:'韶山1',206:'韶山3',207:'韶山4',208:'韶山5',209:'韶山6',210:'韶山3B',211:'韶山7',212:'韶山8',
            213:'韶山7B',214:'韶山7C',215:'韶山6B',216:'韶山9',217:'韶山7D',218:'DJ熊猫',219:'DJ1',220:'DJ2',
            221:'DJF',222:'蓝箭动车',223:'先锋号',224:'韶山7E',225:'韶山4G',226:'韶山3C',228:'天梭',229:'DJ4和谐',
            230:'KTT',231:'HXD1',232:'HXD2',233:'HXD3',234:'HXD1B',235:'HXD2B',236:'HXD3B',237:'HXD1C',
            238:'HXD2C',239:'HXD3C',240:'HXD1D',241:'HXD2D',242:'HXD3D',243:'FXD1B',244:'FXD2B',245:'FXD1',
            246:'FXD3',247:'FXD1-J',248:'FXD3-J',249:'KZ25TA',251:'KZ25TB',252:'HXD1D-J',254:'FXD1H',299:'雪域神州',
            300:'CRH1',301:'CRH2',302:'CRH3',304:'CRH5',305:'CRH380A',306:'CRH380B',307:'CRH380C',308:'CRH380D',
            309:'CRH6A',310:'CR400AF',311:'CR400BF',312:'CR300AF',313:'CR300BF',314:'CRH2E',315:'CRH6F',329:'CJ1',
            330:'CJ2',331:'CJ3',332:'CJ4',333:'CJ5',334:'CJ6'}

    def reset_dpll_soft(self):
        """AFC 微调 DDC 后，软复位 DPLL 判决状态；不清空 POCSAG/LBJ 帧状态。"""
        self.nco_phase = 0.0
        self.pll_integrator = 0.0
        self.peak_max = 0.0
        self.peak_min = 0.0
        self.last_hard_bit = 0
        self.last_bit_clk = 0

    def _reset_v163_state(self):
        self.pre_reg = 0; self.pre_n = 0
        self.pre_idx = deque(maxlen=self.PRE_BITS)
        self.afc_request = None
        self.locked = False
        self.idle_bits = 1 << 30
        self.preamble_hits = 0
        self.quiet_bits = 0          # 距最近一次导前码检出/同步态的比特数
        self.unlock_event = False    # 锁定超时解除 (无门控时用来复位 AFC)

    @property
    def afc_frozen(self):
        return self.afc_freeze_on and (self.state == 1 or self.idle_bits < 64)

    def pop_afc_request(self):
        r = self.afc_request; self.afc_request = None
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
                self.afc_request = m
                self.preamble_hits += 1
                self.quiet_bits = 0
            self.pre_n = 0          # 不重叠：下一次检测至少再过 24 bit

    def reset_receiver_state(self):
        """RSSI 门控释放后复位接收状态，防止噪声留下半包/半同步状态。"""
        self._reset_v163_state()
        self.batch_lbj_func = None
        self.current_msg_nonstd = False
        # 门控释放后不再与之前的短报文配对 (车次会话和机车号表保留)
        self.last_short = None
        self.reset_dpll_soft()
        self.zi_smooth = ssig.lfilter_zi(self.b_smooth, 1.0) * 0.0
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
        """
        兼容 1234002 地址字校验位不规范的电台。
        raw:       收到的原始 32 bit 码字 (已按极性翻转)
        corrected: BCH 解码后的码字
        is_valid:  BCH 是否通过
        返回 (码字, 是否有效, 是否按非标准规则接受)。

        只处理第 2 帧 (详细报文地址字所在帧) 的码字，其余直接原样返回。
        BCH 不经修正直接通过：说明是规范码字，原样返回。
        BCH 失败，或经过修正才通过：检查原始码字是否符合预期的 LBJ 地址字：
          1) 第 1 位为 0 (地址码字)
          2) 18 位地址等于 154250
          3) 功能码等于本批短报文地址字的功能码 (本批短报文没收到时不比对)
          4) 32 位整体偶校验正确
        全部满足则接受原始码字；BCH 校验位 (第 22~31 位) 不参与判断。
        数据位只要有一位不符就不接受，所以不会把错误数据当成正确地址。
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
        # 接受：数据位来自原始码字，不消耗 2 bit 修正预算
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
        """BCH 解码。bch_t=1: 单 bit 纠错，不看偶校验。
        bch_t=2: 扩展码 (32,21,6)，BCH 部分纠 ≤2 bit，再用 bit0 偶校验核对：
          BCH 纠正 w 位后整字校验通过 → 总错 w；不通过 → 校验位本身也错，总错 w+1。
          总错 ≤2 接受 (必要时一并修正校验位)，=3 判为不可纠，可检出全部 3 bit 错误。"""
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
        """错包预警：在屏幕上提示。"""
        now=time.time()
        if now-self.last_warn_time<1.0: return
        self.last_warn_time=now
        d="下行" if func==1 else "上行" if func==3 else "未知"
        DASHBOARD_DATA["warning"]=f"\033[5m\033[41m\033[97m ⚠ 探测到{d}信号 干扰严重 \033[0m"
        DASHBOARD_DATA["warning_time"]=now

    def on_display(self):
        """仪表盘显示一条新的列车信息后调用。默认什么也不做；--batch 回放时替换为打印。"""
        pass

    def process_chunk(self, audio_chunk, dc_used=0.0):
        """dc_used：前端本块减掉的 FM 域 DC，用来还原原始鉴频值 (比特级 AFC 估计频偏用)。"""
        n=len(audio_chunk); base=self.rb_abs
        if n:
            raw=np.asarray(audio_chunk,dtype=np.float32)+np.float32(dc_used)
            if n>=self.RB_N:
                pos=(np.arange(base+n-self.RB_N,base+n))%self.RB_N; self.rb[pos]=raw[-self.RB_N:]
            else:
                pos=(np.arange(base,base+n))%self.RB_N; self.rb[pos]=raw
            self.rb_abs=base+n
        bb,self.zi_smooth=ssig.lfilter(self.b_smooth,[1.0],audio_chunk,zi=self.zi_smooth)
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

    def process_bit_streaming(self, bit):
        self.shift_reg=((self.shift_reg<<1)|bit)&0xFFFFFFFF
        # 锁定后 1 s (1200 bit) 内既无同步也无新导前码 → 解除锁定 (噪声误检或包已结束)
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
    #  一次发送 = 一个导前码 + 一个批次：
    #    码字 0     地址 1234000 (第 0 帧)   码字 1~3   短报文 (车次/速度/公里标)
    #    码字 4     地址 1234002 (第 2 帧)   码字 5~14  详细报文 (车种/机车号/线路/经纬度)
    #  详细报文本身没有车次号，只能靠以下两种方式找到所属车次：
    #    1) 同批次配对：同一个同步字之后的短报文，方向一致、车次能正常解析；
    #    2) 机车号匹配：同批次没有可用短报文时，用 8 位机车号查机车号表。
    #  两种都找不到就显示"车次未知"。
    # ═══════════════════════════════════════════════════════
    SESSION_KEEP_S = 120.0                  # 车次会话、机车号表的保留时间 (s)
    SPECIAL_TRAINS = ("88888", "99998")     # 不明车次 / 出入库检测：多台机车可能同时使用同一车次号
    UNKNOWN_KEY_PREFIX = "?#"               # "车次未知"条目的会话键前缀，后接 8 位机车号

    @staticmethod
    def _direction_text(func):
        """功能码 → 方向文字：1 下行，3 上行。"""
        if func == 1:
            return '下行'
        if func == 3:
            return '上行'
        return f"未知({func})"

    @staticmethod
    def _new_session(base_train, direction, unknown=False):
        """新建一个车次会话。unknown=True 表示"车次未知"条目 (只有详细报文)。"""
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

    def _parse_short(self, bcd, func):
        """解析短报文：返回 (车次, 方向, 速度, 公里标)。车次无法解析时返回 "----"。"""
        raw = bcd[0:5].strip()
        if UI_STATE["strict_filter"]:
            if re.match(r'^[A-Za-z0-9]+$', raw):
                base_train = raw
            else:
                base_train = "----"
        else:
            if raw and '*' not in raw and '-' not in raw:
                base_train = raw
            else:
                base_train = "----"
        direction = self._direction_text(func)
        rs = bcd[6:9].replace(' ', '0').replace('U', '0').replace('*', '0')
        if rs.isdigit() and 0 <= int(rs) <= 400:
            speed = str(int(rs))
        else:
            speed = "---"
        pr = bcd[10:15]
        position = "---.-"
        if not any(c in pr for c in ['*', '-', 'X', 'U']):
            ps = pr.replace(' ', '0')
            if ps.isdigit():
                position = f"{ps[0:4]}.{ps[4]}"
        return base_train, direction, speed, position

    def _parse_detail(self, buf):
        """
        解析 50 字符的详细报文，返回字段字典：
          prefix     字符 0~3，2 个 ASCII 字符，车种前缀
          loco/loco_code  字符 4~11，型号 3 位 + 车号 5 位
          loco8      8 位全是数字时为机车号字符串，否则 None (不能用来匹配)
          route      字符 14~29，GBK 8 字节，线路名
        """
        ih = ''.join(self.bcd_to_hex_char(c) for c in buf)
        lc = ''
        if len(ih) >= 6:
            try:
                c1 = int(ih[0:2], 16)
                c2 = int(ih[2:4], 16)
                if UI_STATE["strict_filter"]:
                    if c1 in range(48, 58) or c1 in range(65, 91):
                        lc += chr(c1)
                    if c2 in range(48, 58) or c2 in range(65, 91):
                        lc += chr(c2)
                else:
                    if 31 < c1 < 127 and c1 not in (34, 44):
                        lc += chr(c1)
                    if 31 < c2 < 127 and c2 not in (34, 44):
                        lc += chr(c2)
            except ValueError:
                pass
        lc = lc.replace(" ", "").strip()
        lr = buf[4:12] if len(buf) >= 12 else ""
        lm = "----"
        lk = "---"
        if len(lr) >= 3:
            cp = lr[0:3]
            np_ = lr[3:].strip()
            if cp.isdigit():
                lk = cp
                ln = self.locos.get(int(cp), '未知型号')
                if UI_STATE["strict_filter"]:
                    if not np_.isdigit():
                        np_ = "----"
                else:
                    if any(c in np_ for c in ['*', '-', 'X', ' ']) or not np_:
                        np_ = "----"
                lm = f"{ln}-{np_}"
        loco8 = lr if (len(lr) == 8 and lr.isdigit()) else None
        ru = "----"
        if len(ih) >= 30:
            try:
                rb = bytes.fromhex(ih[14:30])
                dec = rb.decode('gbk', errors='ignore').replace('\x00', '').strip()
                if UI_STATE["strict_filter"]:
                    if dec and re.match(r'^[一-龥A-Za-z0-9\-\s]+$', dec):
                        ru = dec
                else:
                    if dec and re.search(r'[一-龥a-zA-Z0-9]', dec):
                        ru = dec
            except ValueError:
                pass
        return {"prefix": lc, "loco": lm, "loco_code": lk, "loco8": loco8, "route": ru}

    @staticmethod
    def _apply_short(sess, direction, speed, position, batch, ct):
        """把短报文内容写入会话；无效字段不覆盖旧值。"""
        if not direction.startswith('未知'):
            sess["direction"] = direction
        if speed != "---":
            sess["speed"] = speed
        if position != "---.-":
            sess["position"] = position
        sess["short_batch"] = batch
        sess["timestamp"] = ct

    def _apply_detail(self, sess, d, valid_for_eta, ct):
        """把详细报文内容写入会话。"""
        if d["prefix"]:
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
        """
        登记机车号表：loco8 → 车次会话 key。
        - 同一机车号原来对应别的车次 (如中途改车次)：以本次为准，从旧车次下移走；
        - 本车次原来登记的其他机车号作废；
        - 该机车号的"车次未知"条目并入本车次 (删除)。
        """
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
        """
        88888 / 99998 按"车次 + 机车号"区分。
        短报文先按车次号建会话；同批次详细报文给出机车号后，把本批次的短报文内容转到 "车次#机车号" 会话。
        """
        key = f"{base_train}#{loco8}"
        ls = self.last_short
        if key not in self.sessions:
            self.sessions[key] = self._new_session(base_train, ls["direction"])
        self._apply_short(self.sessions[key], ls["direction"], ls["speed"], ls["position"], ls["batch"], ct)
        # 按车次号建的会话如果只是本批次刚建/刚更新的，删掉，避免同一台机车显示两条
        plain = self.sessions.get(base_train)
        if plain is not None and plain.get("short_batch") == ls["batch"] and plain.get("loco8") is None:
            del self.sessions[base_train]
        return key

    def _handle_detail(self, buf, func, valid_for_eta, ct):
        """
        处理详细报文，返回要显示的会话 key；None 表示丢弃不显示。
        """
        d = self._parse_detail(buf)
        direction = self._direction_text(func)
        loco8 = d["loco8"]
        ls = self.last_short
        # 1) 同批次配对
        paired = (ls is not None
                  and ls["batch"] == self.current_msg_batch
                  and ls["direction"] == direction
                  and ls["key"] in self.sessions)
        if paired:
            key = ls["key"]
            if ls["train"] in self.SPECIAL_TRAINS and valid_for_eta and loco8 is not None:
                key = self._special_key(ls["train"], loco8, ct)
            self._apply_detail(self.sessions[key], d, valid_for_eta, ct)
            # 短报文和详细报文都没有错码字，才登记机车号表
            if valid_for_eta and ls["ok"] and loco8 is not None:
                self._bind_loco(loco8, key, direction, ct)
            return key
        # 以下为同批次没有可用短报文：有错码字或机车号不完整的详细报文不参与匹配，直接丢弃
        if not valid_for_eta or loco8 is None:
            return None
        # 2) 机车号匹配：8 位相同、方向相同、未过期
        ent = self.loco_table.get(loco8)
        if ent is not None and ent["key"] in self.sessions and ct - ent["timestamp"] <= self.SESSION_KEEP_S:
            sess = self.sessions[ent["key"]]
            if sess["direction"] == direction:
                self._apply_detail(sess, d, valid_for_eta, ct)
                ent["timestamp"] = ct
                return ent["key"]
        # 3) 匹配不到：显示为"车次未知"，以机车号为标识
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
        updated_ui = self.check_filter_and_update_ui()
        if updated_ui and self.arrival_estimator is not None:
            route_ok = bool(valid_for_eta and s.get("route_valid", False))
            self.arrival_estimator.update_from_dashboard(good_data=route_ok, now=ct)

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
            base_train, direction, speed, position = self._parse_short(bcd, func)
            key = base_train
            if key not in self.sessions:
                self.sessions[key] = self._new_session(base_train, direction)
            self._apply_short(self.sessions[key], direction, speed, position, self.current_msg_batch, ct)
            show_key = key
            # 记下本批次的短报文，供同批次的详细报文配对；车次无法解析的不参与配对
            if base_train != "----":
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
            # 合并格式：同一条报文里就是同一台电台的短报文 + 详细报文
            k = self._handle_detail(bcd[-50:], func, valid_for_eta, ct)
            if k is not None:
                show_key = k
        elif is_standalone:
            show_key = self._handle_detail(bcd[-50:], func, valid_for_eta, ct)
        if show_key is not None and show_key in self.sessions:
            self._display_session(show_key, valid_for_eta, ct)
        self._expire_sessions(ct)

class IQFileSource:
    """回放 rtl_sdr 录制的原始 IQ 文件 (交织 uint8 I/Q，960 kS/s)。

    录制示例 (中心频率 = 目标频率 - 50 kHz DC 避让)：
        rtl_sdr -f 821187500 -s 960000 -g 19.7 lbj.bin
    接口与 RTLTcpSource 相同；调频/增益/PPM 按键在回放时无效。
    """
    def __init__(self, path, freq_hz, sample_rate, block_size, dc_offset=0.0, realtime=False):
        self.path=path; self.freq_hz=freq_hz; self.dc_offset=dc_offset
        self.sample_rate=sample_rate; self.block_size=block_size
        self.realtime=bool(realtime); self.dropped=0; self.t=0.0
        self._f=None; self._t0=None
        self.total_s=os.path.getsize(path)/2.0/float(sample_rate)
    def set_freq(self, target_freq): pass
    def set_gain(self, g): return min(R820T_GAINS,key=lambda x:abs(x-g))
    def set_ppm(self, p): pass
    def qdepth(self): return 0
    def open(self):
        self._f=open(self.path,'rb'); self._t0=time.time(); self.t=0.0
    def read(self):
        if self._f is None: raise RuntimeError("IQ 文件未打开")
        data=self._f.read(self.block_size*2)
        if len(data)<self.block_size*2:
            raise RuntimeError(f"IQ 文件回放结束 ({self.t:.1f} s)")
        iq=np.frombuffer(data,dtype=np.uint8).astype(np.float32)
        self.t+=self.block_size/float(self.sample_rate)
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
    fc_mhz=DASHBOARD_DATA.get("freq",0)/1e6; gain_v=DASHBOARD_DATA.get("gain",0)
    ppm_v=DASHBOARD_DATA.get("ppm",0); sr_k=DASHBOARD_DATA.get("sample_rate_k",240)
    rssi_v=DASHBOARD_DATA.get("rssi",-140); cs_v=DASHBOARD_DATA.get("cs_threshold",-138)
    lbl=f"▲ {fc_mhz:.4f}M G:{gain_v:.1f} P:{ppm_v} S:{sr_k}k"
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
    # FERR 是本块估计到的残余频偏；AFC 是已经反馈到 DDC/NCO 的累计补偿值。
    # 实际 DDC 频率 = DEFAULT_DC_OFFSET_HZ + AFC。
    bwp=DASHBOARD_DATA.get("bw_path","W")
    bw_s=f"N{DASHBOARD_DATA.get('bw_narrow_khz',0):.0f}" if bwp=="N" else f"W{DASHBOARD_DATA.get('bw_khz',35):.0f}"
    afc_lbl=f"FERR:{afc_err_v:+.0f} AFC:{afc_v:+.0f} S:{afc_s:.2f} BW:{bw_s}"
    if DASHBOARD_DATA.get("afc_locked"): afc_lbl+=" 锁"
    if DASHBOARD_DATA.get("afc_frozen"): afc_lbl+=" 冻"
    peak_freq_hz = DASHBOARD_DATA.get("target_peak_freq_hz")
    peak_delta_hz = DASHBOARD_DATA.get("target_peak_delta_hz")
    peak_db = DASHBOARD_DATA.get("target_peak_db")
    lines.append(f"\033[96m {lbl}\033[0m")
    # RSSI 显示：超过阈值绿色，否则灰色
    if rssi_hot:
        lines.append(f"\033[92m {rssi_lbl}\033[0m")
    else:
        lines.append(f"\033[90m {rssi_lbl}\033[0m")
    # AFC 显示：方便观察估计频偏、补偿是否已经锁住。
    if abs(afc_err_v) > 50 or abs(afc_v) > 50:
        lines.append(f"\033[96m {afc_lbl}\033[0m")
    else:
        lines.append(f"\033[90m {afc_lbl}\033[0m")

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
def draw_ansi_ui(src, frontend=None, rssi_gate=None):
    sys.stdout.write('\033[2J\033[?25l'); sys.stdout.flush()
    while UI_STATE["running"]:
        if UI_STATE["input_mode"]: time.sleep(0.1); continue
        if UI_STATE["show_help"]:
            b_s="\033[92m开启\033[0m" if UI_STATE["strict_filter"] else "\033[91m关闭\033[0m"
            w_s="\033[92m开启\033[0m" if UI_STATE["show_err_warn"] else "\033[91m关闭\033[0m"
            m_s="\033[92m严格(仅显示命中)\033[0m" if UI_STATE["filter_mode"]=="strict" else "\033[93m高亮\033[0m"
            lines=["\033[96m"+"="*38+"\033[0m","\033[93m 解码器菜单与快捷键控制\033[0m","\033[96m"+"="*38+"\033[0m","",
                f"\033[97m [B] 错包拦截 : {b_s}",f"\033[97m [W] 干扰预警 : {w_s}",f"\033[97m [M] 过滤模式 : {m_s}","",
                "\033[97m [F] 设置关注的车次/机车\033[0m","\033[97m [T] 直接输入更改频率\033[0m",
                "\033[97m [G] 设置增益 (dB)\033[0m","\033[97m [P] 设置时钟PPM校正\033[0m",
                "\033[97m [R] 设置RSSI接收门控阈值\033[0m",
                "\033[97m [K] 设置当前线路公里标\033[0m",
                "\033[97m [C] 清空当前仪表盘数据\033[0m","\033[97m [H] 关闭菜单返回主界面\033[0m",
                "\033[97m [Q] 安全退出程序\033[0m","","\033[90m"+"─"*38+"\033[0m"]
        else:
            ct=time.strftime('%H:%M:%S')
            kw_str=",".join(UI_STATE["keywords"]) if UI_STATE["keywords"] else "无"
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
            v_cat=fit_text(DASHBOARD_DATA['category'],10)
            kw_disp=fit_text(kw_str,24)
            lines=[f"\033[93m{ct} 过滤:{kw_disp}\033[0m"]
            w=DASHBOARD_DATA.get("warning",""); wt=DASHBOARD_DATA.get("warning_time",0)
            if time.time()-wt<2 and w:
                lines.append(fit_text(w,38))
            lines.append(f"\033[92m车次:\033[0m {vc}{v_train}\033[0m \033[92m方向:\033[0m {vc}{ds}\033[0m")
            lines.append(f"\033[92m速度:\033[0m {vc}{v_speed}\033[0m \033[92m公里:\033[0m {vc}{v_pos}\033[0m")
            eta_sec = DASHBOARD_DATA.get("eta_seconds")
            eta_time = DASHBOARD_DATA.get("eta_time", "--:--:--")
            eta_dist = DASHBOARD_DATA.get("eta_distance_km")
            eta_status = fit_text(DASHBOARD_DATA.get("eta_status", "未设置位置"),10)
            route_km_text = DASHBOARD_DATA.get("current_route_km_text", "---")
            eta_sec_txt = "---" if eta_sec is None else f"{int(round(eta_sec))}s"
            eta_time_txt = eta_time if eta_sec is not None else "--:--:--"
            eta_dist_txt = "---" if eta_dist is None else f"{eta_dist:.1f}km"
            v_eta = fit_text(f"{eta_sec_txt} {eta_time_txt}", 15)
            v_mykm = fit_text(route_km_text, 10)
            lines.append(f"\033[92m到达:\033[0m {vc}{v_eta}\033[0m \033[92m本站:\033[0m {vc}{v_mykm}\033[0m")
            lines.append(f"\033[92m距离:\033[0m {vc}{fit_text(eta_dist_txt,15)}\033[0m \033[92m状态:\033[0m {vc}{eta_status}\033[0m")
            # 详细报文地址字按"非标"规则接受时，在代号后加标记
            nonstd_tag = " \033[93m非标\033[0m" if DASHBOARD_DATA.get("addr_nonstd", False) else ""
            lines.append(f"\033[92m机车:\033[0m {vc}{v_loco}\033[0m \033[92m代号:\033[0m {vc}{v_code}\033[0m{nonstd_tag}")
            lines.append(f"\033[92m线路:\033[0m {vc}{v_route}\033[0m \033[92m类别:\033[0m {vc}{v_cat}\033[0m")
            lines.append("\033[90m"+"─"*38+"\033[0m")
            spec_lines=render_tall_spectrum(SPECTRUM_STATE["smoothed"],height=4)
            lines.extend(spec_lines)
            lines.append("\033[90m"+"─"*38+"\033[0m")
            lines.append("\033[93m[T]调频 [G]增益 [P]PPM [H]菜单\033[0m")
            lines.append("\033[93m[R]阈值 [K]位置 [F]过滤\033[0m")
            lines.append("\033[93m[C]清屏 [Q]退出\033[0m")
        out='\033[H'+'\n'.join(l+'\033[K' for l in lines)+'\033[0J'
        sys.stdout.write(out); sys.stdout.flush()
        key=get_keypress()
        if key=='q': UI_STATE["running"]=False; break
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
                nk=input("\n\033[93m频率 (MHz, 如 821.2375): \033[0m")
                if nk.strip():
                    new_freq=float(nk.strip())*1e6; src.set_freq(new_freq); DASHBOARD_DATA["freq"]=new_freq
                    if frontend is not None: frontend.reset_afc()
                    if rssi_gate is not None: rssi_gate.reset()
            except: pass
            sys.stdout.write('\033[2J\033[?25l'); sys.stdout.flush(); UI_STATE["input_mode"]=False
        elif key=='g':
            UI_STATE["input_mode"]=True
            sys.stdout.write('\033[2J\033[H\033[?25h'); sys.stdout.flush()
            try:
                gl=" ".join(f"{g:.1f}" for g in R820T_GAINS)
                print(f"\n\033[96m可用增益档位 (dB):\033[0m\n\033[97m{gl}\033[0m")
                print(f"\033[90m当前: {DASHBOARD_DATA.get('gain',HW_GAIN_DB):.1f} dB\033[0m")
                nk=input(f"\033[93m输入增益 dB: \033[0m")
                if nk.strip():
                    actual=src.set_gain(float(nk.strip())); DASHBOARD_DATA["gain"]=actual
                    if rssi_gate is not None: rssi_gate.reset_floor()   # 增益变化后底噪重建
            except: pass
            sys.stdout.write('\033[2J\033[?25l'); sys.stdout.flush(); UI_STATE["input_mode"]=False
        elif key=='p':
            UI_STATE["input_mode"]=True
            sys.stdout.write('\033[2J\033[H\033[?25h'); sys.stdout.flush()
            try:
                print(f"\n\033[90m当前 PPM: {DASHBOARD_DATA.get('ppm',PPM)}\033[0m")
                nk=input("\033[93m输入 PPM 校正值: \033[0m")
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
                if DASHBOARD_DATA.get("gate_auto",False):
                    fl=DASHBOARD_DATA.get("rssi_floor")
                    fl_s="未建立" if fl is None else f"{fl:.1f} dB"
                    print(f"\n\033[90m当前: 自动模式, 底噪 {fl_s}, 余量 +{DASHBOARD_DATA.get('cs_margin',DEFAULT_RSSI_MARGIN_DB):.1f} dB\033[0m")
                else:
                    print(f"\n\033[90m当前: 固定阈值 {cur:.0f} dB\033[0m")
                print(f"\033[90m(用于RSSI接收门控，不直接参与FSK 0/1判决)\033[0m")
                print(f"\033[90m输入数字=固定阈值(如 -60)；输入 a=自动模式；a3.5=自动模式且余量3.5dB\033[0m")
                nk=input("\033[93m输入: \033[0m").strip().lower()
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
                print("\n\033[96m线路公里标设置\033[0m")
                if est is not None:
                    if est.known_routes:
                        print("\033[90m已从可靠报文提取的线路:\033[0m")
                        for r in est.known_routes[-10:]:
                            km = est.route_km_map.get(r)
                            km_txt = ArrivalEstimator._format_km(km) if km is not None else "未设置"
                            mark = "*" if r == cur_route else " "
                            print(f" {mark} {r}: {km_txt}")
                    else:
                        print("\033[90m尚未从可靠报文中提取到线路。\033[0m")
                    if cur_route:
                        cur_km = est.route_km_map.get(cur_route)
                        cur_txt = "未设置" if cur_km is None else ArrivalEstimator._format_km(cur_km)
                        print(f"\n\033[90m当前线路: {cur_route}  本站: {cur_txt}\033[0m")
                        prompt = "输入当前线路本站公里标 xxxx.xKM，留空=清除此线路，或输入 线路=xxxx.xKM: "
                    else:
                        prompt = "输入 线路=xxxx.xKM，例如 京沪线=0123.4KM: "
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
                "eta_seconds":None,"eta_time":"--:--:--","eta_distance_km":None,"eta_status":"等待信号","eta_train":"----","eta_route":"----"})
            LATEST_RAW_DATA.update({"train":"----","direction":"未知","speed":"---","position":"---.-","loco":"----","loco_code":"---","route":"----","route_valid":False,"is_detailed":False,"addr_nonstd":False})
            DASHBOARD_DATA["addr_nonstd"] = False
        elif key=='f':
            UI_STATE["input_mode"]=True
            sys.stdout.write('\033[2J\033[H\033[?25h'); sys.stdout.flush()
            try:
                nk=input("\n\033[93m关注车次 (逗号分隔,留空=全部): \033[0m")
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
            DASHBOARD_DATA["warning"] = str(e); DASHBOARD_DATA["warning_time"] = time.time(); break
        except queue.Empty:
            continue
        except Exception as e:
            DASHBOARD_DATA["warning"] = f"错误:{e}"; DASHBOARD_DATA["warning_time"] = time.time(); break

        # 频谱：显示原始 960k IQ 的粗略频谱，仅用于看信号位置/干扰。
        if len(iq) >= 1024:
            n = 1024; win = np.hanning(n); seg = iq[:n] * win
            spec = np.fft.fftshift(np.fft.fft(seg))
            mag = np.abs(spec) / (n * np.mean(win))
            db = 20.0 * np.log10(np.maximum(mag, 1e-12))
            chunk_sz = 1024 // SPECTRUM_WIDTH
            pooled = np.array([np.max(db[i*chunk_sz:(i+1)*chunk_sz]) for i in range(SPECTRUM_WIDTH)])
            SPECTRUM_STATE["smoothed"] = 0.7 * SPECTRUM_STATE["smoothed"] + 0.3 * pooled

            # 只在目标信号区域内查找最强频率，不影响后续解码链路。
            # 原始 IQ 频谱的 0 Hz 对应硬件实际调谐频率，目标频率通常在 +dc_offset_hz 附近。
            freq_axis = np.fft.fftshift(np.fft.fftfreq(n, d=1.0 / float(src.sample_rate)))
            hw_freq_hz = float(getattr(src, "freq_hz", DASHBOARD_DATA.get("freq", 0.0) - DASHBOARD_DATA.get("dc_offset_hz", 0.0)))
            target_freq_hz = float(DASHBOARD_DATA.get("freq", hw_freq_hz))
            target_offset_hz = target_freq_hz - hw_freq_hz
            target_bw_hz = max(1000.0, float(DASHBOARD_DATA.get("bw_khz", DEFAULT_BW_KHZ)) * 1000.0)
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

        # AFC 真的改了 DDC/NCO 后，软复位 DPLL 判决状态，避免旧 DC/门限状态污染。
        if frontend.consume_afc_updated():
            decoder.reset_dpll_soft()

        if rx_active:
            decoder.process_chunk(pcm_float, dc_used=frontend.last_dc_used)
            if decoder.unlock_event:
                decoder.unlock_event = False
                if reset_afc_on_release and frontend.afc.enabled:
                    frontend.reset_afc()
                else:
                    frontend.afc.acquired = False
            req = decoder.pop_afc_request()
            if req is not None:
                DASHBOARD_DATA["pre_hits_total"] = DASHBOARD_DATA.get("pre_hits_total", 0) + 1
                # 比特级导前码确认 → 一次性 AFC；同步字之后的请求丢弃 (整包冻结)
                if frontend.afc_mode == "bit" and frontend.afc.enabled and not decoder.afc_frozen:
                    frontend.apply_bit_afc(req)
                    decoder.locked = True
                    DASHBOARD_DATA["afc_hz"] = frontend.afc.afc_hz
                    DASHBOARD_DATA["afc_err_hz"] = frontend.afc.last_err_hz
        else:
            # 门控关闭时不喂 DPLL；在释放沿认为一次突发接收结束。
            # 默认同时复位 AFC/NCO 到基础 50 kHz DC 避让，避免错误AFC累积影响下一包。
            if rssi_gate is None or rssi_gate.just_deactivated:
                decoder.reset_receiver_state()
                if reset_afc_on_release and frontend.afc.enabled:
                    frontend.reset_afc()
                    DASHBOARD_DATA["afc_hz"] = 0.0
                    DASHBOARD_DATA["afc_err_hz"] = 0.0
                    DASHBOARD_DATA["afc_score"] = 0.0

# ═══════════════════════════════════════════════════════════
#  批处理回放 (A/B 对比用)
# ═══════════════════════════════════════════════════════════
LBJ_ADDRS = (1233999, 1234000, 1234001, 1234002, 1234008)

def run_batch(src, frontend, decoder, rssi_gate, reset_afc_on_release=True):
    """不启动界面，把 IQ 文件跑完，逐条打印 LBJ 报文和解析结果，最后输出统计。"""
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
                print(f"[{src.t:8.2f}s] {addr} F{func} {'ERR' if err else 'OK '} {bcd}{tag}")
            else:
                st["other"] += 1
        orig_trigger()
    decoder.trigger_lbj_parse = _trigger
    def _shown():
        st["shown"] += 1
        d = DASHBOARD_DATA
        print(f"            → {d['train']} {d['direction']} {d['speed']}km/h {d['position']}km 机车:{d['loco']} 线路:{d['route']}")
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
    print(f"  门控打开 {st['opens']} 次   其他地址报文 {st['other']} 条   比特级导前码检出 {DASHBOARD_DATA.get('pre_hits_total',0)} 次")
    print(f"  非标地址字按兼容规则接受 {getattr(decoder, 'nonstd_count', 0)} 次")
    print("="*42)

# ═══════════════════════════════════════════════════════════
#  主程序
# ═══════════════════════════════════════════════════════════
def main():
    p = argparse.ArgumentParser(description="SDR-LBJ V16.5 fixed 960 kS/s (SX1276 式导前码AFC/冻结/判决 + RSSI gate + route ETA)")
    p.add_argument("-f", "--freq", type=float, default=821.2375, help="频率 MHz")
    p.add_argument("-g", "--gain", type=float, default=HW_GAIN_DB, help="增益 dB")
    p.add_argument("-p", "--ppm", type=int, default=PPM, help="PPM 校正")
    p.add_argument("--dc-offset", type=float, default=DEFAULT_DC_OFFSET_HZ/1e3,
                   help="DC 避让偏移 kHz，固定 960k 下默认 50")
    p.add_argument("--no-dc-offset", action="store_true", help="关闭 DC 避让，不推荐")
    p.add_argument("--bw", type=float, default=DEFAULT_BW_KHZ,
                   help="宽带(捕获)信道带宽 kHz，默认 35.0")
    p.add_argument("--bw-narrow", type=float, default=DEFAULT_BW_NARROW_KHZ,
                   help="窄带解码带宽 kHz，默认 20；AFC 把频偏拉进窄带后用窄带解码。0=关闭(只用 --bw)")
    p.add_argument("--cs-threshold", type=float, default=None,
                   help="RSSI 门控固定阈值 dB。不给则使用自动底噪跟踪模式")
    p.add_argument("--cs-margin", type=float, default=DEFAULT_RSSI_MARGIN_DB,
                   help="自动门控：信号高出底噪多少 dB 打开接收，默认 3.0 (释放 = 该值-1.5)")
    p.add_argument("--no-rssi-gate", action="store_true",
                   help="关闭 RSSI 接收门控；关闭后持续解码，便于对比调试")
    p.add_argument("--rssi-hyst", type=float, default=DEFAULT_RSSI_HYST_DB,
                   help="RSSI 门控释放迟滞 dB，默认 4，即 OFF=threshold-4dB")
    p.add_argument("--rssi-hold-ms", type=float, default=DEFAULT_RSSI_HOLD_MS,
                   help="RSSI 低于释放门限后的接收保持时间 ms，默认 700")
    p.add_argument("--rssi-confirm-blocks", type=int, default=1,
                   help="RSSI 连续超过门限多少块后打开接收，默认 1")
    p.add_argument("--rssi-offset", type=float, default=0.0, help="RSSI 显示偏移 dB")
    p.add_argument("--afc-off", action="store_true", help="关闭导前码 AFC，仅保留基础 DDC")
    p.add_argument("--afc-max", type=float, default=DEFAULT_AFC_MAX_HZ,
                   help="AFC 最大修正范围 Hz，默认 ±8000")
    p.add_argument("--afc-gain", type=float, default=0.45,
                   help="AFC 环路增益，默认 0.45，建议 0.25~0.6")
    p.add_argument("--afc-max-step", type=float, default=350.0,
                   help="AFC 精跟踪单块最大步进 Hz，默认 350")
    p.add_argument("--afc-mode", choices=("bit", "block"), default="bit",
                   help="AFC 触发方式：bit=在比特流上确认导前码后一次性修正 (默认)；"
                        "block=按块统计量修正")
    p.add_argument("--strict-addr", action="store_true",
                   help="严格按规范：详细报文地址字 BCH 不通过即判错包，不兼容校验位不规范的电台 (默认兼容)")
    p.add_argument("--no-afc-freeze", action="store_true",
                   help="关闭同步字后的 AFC/DC 冻结 (默认冻结到本批结束)")
    p.add_argument("--slicer", choices=("zero", "peak"), default="zero",
                   help="DPLL 判决门限：zero=比特级 AFC 锁定后固定为 0 (默认)；peak=始终用峰值跟踪中点")
    p.add_argument("--fm-clip", type=float, default=DEFAULT_FM_CLIP,
                   help="送 DPLL 前的 FM 限幅，默认 0.45 (≈10.8 kHz)；0=不限幅")
    p.add_argument("--iq-file", default=None,
                   help="回放 rtl_sdr 录制的 uint8 IQ 文件 (960 kS/s) 代替 rtl_tcp")
    p.add_argument("--iq-center", type=float, default=None,
                   help="IQ 文件的录制中心频率 MHz；默认 = -f 减去 DC 避让 (即按 -f 821.1875 录制)")
    p.add_argument("--realtime", action="store_true", help="IQ 文件按实时速度回放 (默认尽快回放)")
    p.add_argument("--batch", action="store_true",
                   help="配合 --iq-file：不显示界面，逐条打印解出的报文并输出统计，便于 A/B 对比")
    p.add_argument("--afc-no-fast-acquire", action="store_true",
                   help="关闭一次性捕获，只用限幅步进 AFC")
    p.add_argument("--bch-t", type=int, choices=(1, 2), default=2,
                   help="BCH 纠错能力：2=纠2bit+偶校验(默认)，1=单bit纠错")
    p.add_argument("--bch-max-2bit", type=int, default=1,
                   help="bch-t=2 时每条报文最多允许几个码字做 2bit 修正，超出按错包处理；-1=不限，默认 1")
    p.add_argument("--keep-afc-after-packet", action="store_true",
                   help="RSSI门控释放后保留AFC补偿；默认每次接收完成后复位AFC，避免补偿累积带偏下一包")
    p.add_argument("--my-km", type=float, default=None,
                   help="全局默认当前位置公里标 km；多线路建议使用 --route-km 或运行时按 K 按线路设置")
    p.add_argument("--route-km", action="append", default=[],
                   help="按线路设置本站公里标，格式: 线路=xxxx.xKM；可重复或用逗号分隔，例如 --route-km 京沪线=0123.4KM")
    p.add_argument("--eta-max-min", type=float, default=DEFAULT_ETA_MAX_SECONDS/60.0,
                   help="最大显示到达时间分钟数，超过则显示 ETA过大，默认 360")
    a = p.parse_args()
    if a.batch and not a.iq_file:
        p.error("--batch 需要配合 --iq-file 使用")

    sample_rate = RTL_SAMPLE_RATE
    halfband_n = HALFBAND_STAGES
    mid_rate = MID_RATE
    block_size = BLOCK_SIZE

    if a.no_dc_offset:
        dc_hz = 0.0
    else:
        dc_hz = float(a.dc_offset) * 1e3
        mx = sample_rate / 2.0 - a.bw * 1e3 / 2.0 - 5_000
        if dc_hz > mx:
            print(f"[警告] DC偏移限制到 {mx/1e3:.0f} kHz")
            dc_hz = max(0.0, mx)

    fc = a.freq * 1e6
    if a.iq_file and a.iq_center is not None:
        dc_hz = fc - a.iq_center * 1e6     # 回放文件：DDC 偏移 = 目标频率 - 录制中心频率
    hw_tune = fc - dc_hz
    DASHBOARD_DATA["freq"] = fc
    DASHBOARD_DATA["gain"] = min(R820T_GAINS, key=lambda g: abs(g - a.gain))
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
        src = RTLTcpSource(TCP_HOST, TCP_PORT, hw_tune, sample_rate, block_size, dc_offset=dc_hz)
    frontend = SDRFrontendFSK(sample_rate, halfband_n, mid_rate,
                              dc_offset=dc_hz, user_offset=0.0, bw=a.bw*1e3,
                              rssi_offset=a.rssi_offset, afc_enable=(not a.afc_off),
                              afc_max_hz=a.afc_max, afc_gain=a.afc_gain,
                              afc_max_step=a.afc_max_step,
                              afc_fast_acquire=(not a.afc_no_fast_acquire),
                              bw_narrow=a.bw_narrow*1e3, afc_mode=a.afc_mode, fm_clip=a.fm_clip)
    route_km_map = ArrivalEstimator.parse_route_km_items(a.route_km)
    arrival_estimator = ArrivalEstimator(user_km=a.my_km,
                                         max_seconds=max(1.0, a.eta_max_min*60.0),
                                         route_km_map=route_km_map)
    DASHBOARD_DATA["_arrival_estimator"] = arrival_estimator
    decoder = LBJRealtimeDecoder(BASEBAND_RATE, BAUD_RATE, arrival_estimator=arrival_estimator,
                                 bch_t=a.bch_t, bch_max_2bit=a.bch_max_2bit,
                                 preamble_afc=(a.afc_mode == "bit" and not a.afc_off),
                                 afc_freeze=(not a.no_afc_freeze),
                                 slicer_zero=(a.slicer == "zero"),
                                 addr_compat=(not a.strict_addr))
    rssi_gate = RSSIGate(on_db=a.cs_threshold, hysteresis_db=a.rssi_hyst,
                         hold_ms=a.rssi_hold_ms, confirm_blocks=a.rssi_confirm_blocks,
                         enabled=(not a.no_rssi_gate),
                         auto=gate_auto, margin_db=a.cs_margin)

    print("="*42)
    print("  SDR-LBJ V16.5 fixed 960k + AFC/RSSI Gate + Route ETA + Peak Frequency")
    print("="*42)
    if a.iq_file:
        print(f"  数据源: IQ 文件 {a.iq_file} ({src.total_s:.1f} s, 录制中心 {hw_tune/1e6:.6f} MHz)"
              + ("  实时回放" if a.realtime else "  尽快回放"))
    print(f"  频率: {a.freq:.4f} MHz  调谐: {hw_tune/1e6:.6f} MHz")
    print(f"  采样: 960 kS/s  块长: {block_size} IQ")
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
    print(f"  V16.3: 导前码AFC={'比特级(24bit,容错2)' if a.afc_mode=='bit' else '块统计'}  "
          f"同步后冻结={'关' if a.no_afc_freeze else '开'}  判决门限={'锁定后固定0' if a.slicer=='zero' else '峰值跟踪'}  "
          f"FM限幅={'关' if a.fm_clip<=0 else f'±{a.fm_clip:.2f}'}")
    print(f"  BCH: {f'纠2bit+偶校验 (扩展码 32,21,6), 每报文2bit修正≤{a.bch_max_2bit}' if a.bch_t==2 else '纠1bit'}")
    print(f"  地址字: {'严格按规范' if a.strict_addr else '兼容校验位不规范的电台 (数据位完全一致时接受，显示"非标")'}")
    if a.no_rssi_gate:
        print("  RSSI门控: 关闭")
    elif gate_auto:
        print(f"  RSSI门控: 自动底噪跟踪 ON=底噪+{rssi_gate.margin_db:.1f} dB OFF=底噪+{rssi_gate.off_margin_db:.1f} dB hold={a.rssi_hold_ms:.0f} ms")
    else:
        print(f"  RSSI门控: 固定 ON={a.cs_threshold:.0f} dB OFF={a.cs_threshold-a.rssi_hyst:.0f} dB hold={a.rssi_hold_ms:.0f} ms")
    print(f"  RSSI偏移: {a.rssi_offset:.0f} dB")
    if route_km_map:
        route_desc = ", ".join(f"{r}={ArrivalEstimator._format_km(k)}" for r, k in route_km_map.items())
    else:
        route_desc = "未设置线路位置，可按K设置"
    print(f"  到达估算: {route_desc}，下行公里标增大，上行公里标减小")
    print("="*42)

    if a.batch:
        run_batch(src, frontend, decoder, rssi_gate, (not a.keep_afc_after_packet))
        return

    src.open()
    t = threading.Thread(target=dsp_decode_thread,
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
