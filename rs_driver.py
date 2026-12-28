"""RobStride RS 系列多关节 CAN 协议与 100 Hz 实时驱动层。

默认预置 6 轴拓扑（无夹爪）：
    ID 1 (J1): RS00
    ID 2 (J2): RS06
    ID 3 (J3): RS06
    ID 4 (J4): RS00
    ID 5 (J5): RS00
    ID 6 (J6): RS00

关键安全与实时设计：
  - Windows 下调用 timeBeginPeriod(1)，全程使用 time.perf_counter()
  - 独立 100 Hz 发送线程，不受 Tkinter UI 重绘阻塞
  - 按每关节独立型号（RS06 / RS00）使用官方手册量程编解码
  - MIT 位置下发前统一 wrap_pos() 折算至 ±4π，防止多圈截断狂转
  - 使能前预流 MIT 帧（120 ms）+ 0.9 s 瞬态判定（区分弹性下沉 vs 窜动/跑飞）
  - 绝不自动改写 limit_torque / limit_spd 等电机限幅参数
"""

from __future__ import annotations

import ctypes
import json
import math
import os
import pathlib
import struct
import sys
import threading
import time
from collections import deque
from dataclasses import dataclass, field
from typing import Any, Callable, Optional

# Windows 高精度时钟（1 ms），避免默认 15.6 ms 分辨率导致 100 Hz 退化为 64 Hz
if sys.platform == "win32":
    try:
        ctypes.windll.winmm.timeBeginPeriod(1)
    except Exception:
        pass

# ---------------------------------------------------------------------------
# 协议常量（严格按官方手册核对）
# ---------------------------------------------------------------------------

HOST_CAN_ID_DEFAULT = 0xAA
BROADCAST_ADDR = 0xFE

COMM_INFO = 0          # 获取设备 ID / UID
COMM_MIT = 1           # MIT 运控指令
COMM_FEEDBACK = 2      # 电机状态反馈
COMM_ENABLE = 3        # 电机使能
COMM_DISABLE = 4       # 电机停止/失能（data[0]=1 清故障）
COMM_SET_ZERO = 6      # 设置机械零位（data[0]=1）
COMM_SET_ID = 7        # 设置电机 CAN ID（立即生效）
COMM_READ_PARAM = 17   # 单参数读取
COMM_WRITE_PARAM = 18  # 单参数写入
COMM_FAULT = 21        # 故障帧（32 位 fault + 32 位 warning）
COMM_SAVE_FLASH = 22   # 保存参数到 Flash

# 常用参数索引
PARAM_RUN_MODE = 0x7005
PARAM_IQ_REF = 0x7006
PARAM_SPD_REF = 0x700A
PARAM_LIMIT_TORQUE = 0x700B
PARAM_CUR_KP = 0x7010
PARAM_CUR_KI = 0x7011
PARAM_CUR_FILT_GAIN = 0x7014
PARAM_LOC_REF = 0x7016
PARAM_LIMIT_SPD = 0x7017
PARAM_LIMIT_CUR = 0x7018
PARAM_MECHPOS = 0x7019
PARAM_IQF = 0x701A
PARAM_MECHVEL = 0x701B
PARAM_VBUS = 0x701C
PARAM_ROTATION = 0x701D
PARAM_LOC_KP = 0x701E
PARAM_SPD_KP = 0x701F
PARAM_SPD_KI = 0x7020
PARAM_SPD_FILT_GAIN = 0x7021
PARAM_VEL_MAX = 0x7024
PARAM_ACC_SET = 0x7025

# 参数表（索引, 英文名, 中文说明, 类型: 'u8' | 'i16' | 'f32', 是否可写）
KNOWN_PARAMS: list[tuple[int, str, str, str, bool]] = [
    (PARAM_RUN_MODE, "run_mode", "运行模式 (0=MIT 1=位置 2=速度 3=电流)", "u8", True),
    (PARAM_VBUS, "VBUS", "母线电压 (V)", "f32", False),
    (PARAM_MECHPOS, "mechPos", "多圈机械角度 (rad)", "f32", False),
    (PARAM_MECHVEL, "mechVel", "机械转速 (rad/s)", "f32", False),
    (PARAM_IQF, "iqf", "滤波相电流 Iq (A)", "f32", False),
    (PARAM_LOC_REF, "loc_ref", "位置模式目标角度 (rad)", "f32", True),
    (PARAM_SPD_REF, "spd_ref", "速度模式目标转速 (rad/s)", "f32", True),
    (PARAM_IQ_REF, "iq_ref", "电流模式目标电流 (A)", "f32", True),
    (PARAM_LIMIT_TORQUE, "limit_torque", "力矩上限 (N·m)", "f32", True),
    (PARAM_LIMIT_SPD, "limit_spd", "速度上限 (rad/s)", "f32", True),
    (PARAM_LIMIT_CUR, "limit_cur", "电流上限 (A)", "f32", True),
    (PARAM_LOC_KP, "loc_kp", "位置环 Kp", "f32", True),
    (PARAM_SPD_KP, "spd_kp", "速度环 Kp", "f32", True),
    (PARAM_SPD_KI, "spd_ki", "速度环 Ki", "f32", True),
    (PARAM_VEL_MAX, "vel_max", "位置模式最大速度 (rad/s)", "f32", True),
    (PARAM_ACC_SET, "acc_set", "加速度设定 (rad/s²)", "f32", True),
]

UINT8_PARAMS = {PARAM_RUN_MODE}

# 4π 量程与单次最大移动安全上限
FOUR_PI = 4.0 * math.pi
EIGHT_PI = 8.0 * math.pi
MAX_SINGLE_STEP_RAD = FOUR_PI - 0.5  # ≈ 12.066 rad，协议量程留安全余量

# 故障位映射（bit16~21 对应 fault_bits bit0~5，严格按手册）
FAULT_BIT_NAMES: dict[int, str] = {
    0: "欠压",
    1: "驱动故障",
    2: "过温",
    3: "磁编码故障",
    4: "堵转过载",
    5: "未标定",
}

MODE_NAMES: dict[int, str] = {
    0: "Reset(失能)",
    1: "Cali(标定)",
    2: "Motor(运行)",
}

RUN_MODE_NAMES: dict[int, str] = {
    0: "MIT运控",
    1: "位置模式",
    2: "速度模式",
    3: "电流模式",
}


@dataclass(frozen=True)
class ModelSpec:
    name: str
    pos_max: float   # ±rad
    vel_max: float   # ±rad/s
    tq_max: float    # ±N·m
    kp_max: float
    kd_max: float
    default_kp: float
    default_kd: float


# 官方手册核对量程（勿用官方 Python SDK 中错误的 table.py）
MODELS: dict[str, ModelSpec] = {
    "RS00": ModelSpec(
        name="RS00",
        pos_max=FOUR_PI,
        vel_max=33.0,
        tq_max=14.0,
        kp_max=500.0,
        kd_max=5.0,
        default_kp=25.0,
        default_kd=1.5,
    ),
    "RS06": ModelSpec(
        name="RS06",
        pos_max=FOUR_PI,
        vel_max=50.0,
        tq_max=36.0,
        kp_max=5000.0,
        kd_max=100.0,
        default_kp=40.0,
        default_kd=3.0,
    ),
}

# 用户本机 6 轴默认拓扑：仅 2、3 号为 RS06，其余为 RS00
DEFAULT_TOPOLOGY: dict[int, tuple[str, str]] = {
    1: ("J1", "RS00"),
    2: ("J2", "RS06"),
    3: ("J3", "RS06"),
    4: ("J4", "RS00"),
    5: ("J5", "RS00"),
    6: ("J6", "RS00"),
}


# ---------------------------------------------------------------------------
# 数学与编解码工具
# ---------------------------------------------------------------------------

def clamp(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else (hi if v > hi else v)


def wrap_pos(pos: float) -> float:
    """将多圈弧度折算到 [-4π, +4π) 区间，避免 MIT 16 位字段截断。"""
    return (pos + FOUR_PI) % EIGHT_PI - FOUR_PI


def wrap_delta(delta: float) -> float:
    """将角度差折算到 [-4π, +4π) 区间。"""
    return (delta + FOUR_PI) % EIGHT_PI - FOUR_PI


def float_to_u16_sym(val: float, vmax: float) -> int:
    """对称区间 [-vmax, +vmax] 量化为 u16（手册公式）。"""
    c = clamp(val, -vmax, vmax)
    raw = int(round((c / vmax + 1.0) * 0x7FFF))
    return max(0, min(0xFFFF, raw))


def u16_to_float_sym(raw: int, vmax: float) -> float:
    """u16 反量化为对称区间 [-vmax, +vmax]（手册公式）。"""
    return (float(raw) / 0x7FFF) * vmax - vmax


def float_to_u16_pos(val: float, vmax: float) -> int:
    """单边区间 [0, vmax] 量化为 u16（Kp / Kd）。"""
    c = clamp(val, 0.0, vmax)
    raw = int(round((c / vmax) * 0xFFFF))
    return max(0, min(0xFFFF, raw))


def build_ext_id(comm_type: int, data2: int, target_id: int) -> int:
    return ((comm_type & 0x1F) << 24) | ((data2 & 0xFFFF) << 8) | (target_id & 0xFF)


def fault_text(fault_bits: int) -> str:
    if fault_bits == 0:
        return "正常"
    items = [name for bit, name in FAULT_BIT_NAMES.items() if fault_bits & (1 << bit)]
    return " / ".join(items) if items else f"未知故障(0x{fault_bits:02X})"


def setup_pcan_dll(extra_dirs: Optional[list[pathlib.Path]] = None) -> Optional[pathlib.Path]:
    """将 PCANBasic.dll 所在目录加入 PATH 和 DLL 搜索路径。"""
    candidates: list[pathlib.Path] = []
    if getattr(sys, "frozen", False):
        exe_dir = pathlib.Path(sys.executable).resolve().parent
        meipass = pathlib.Path(getattr(sys, "_MEIPASS", exe_dir))
        candidates.extend([
            meipass / "lib" / "PCANBasic.dll",
            exe_dir / "lib" / "PCANBasic.dll",
            exe_dir / "PCANBasic.dll",
        ])
    here = pathlib.Path(__file__).resolve().parent
    candidates.extend([
        here / "lib" / "PCANBasic.dll",
        here.parent / ".venv" / "Scripts" / "PCANBasic.dll",
        here / "PCANBasic.dll",
    ])
    if extra_dirs:
        for d in extra_dirs:
            candidates.append(d / "PCANBasic.dll")
    sys_root = pathlib.Path(os.environ.get("SystemRoot", r"C:\Windows"))
    candidates.append(sys_root / "System32" / "PCANBasic.dll")

    for dll in candidates:
        if dll.is_file():
            dll_dir = str(dll.parent)
            if dll_dir not in os.environ.get("PATH", ""):
                os.environ["PATH"] = dll_dir + os.pathsep + os.environ.get("PATH", "")
            if hasattr(os, "add_dll_directory"):
                try:
                    os.add_dll_directory(dll_dir)
                except OSError:
                    pass
            return dll
    return None


# ---------------------------------------------------------------------------
# 数据结构
# ---------------------------------------------------------------------------

@dataclass
class JointState:
    motor_id: int
    name: str
    model: str
    uid: str = ""
    online: bool = False
    seen: bool = False        # 是否收到过至少一帧反馈
    mode: int = 0             # 0=Reset 1=Cali 2=Motor
    fault_bits: int = 0
    fault_detail: int = 0     # 类型 21 32 位故障码
    warn_detail: int = 0      # 类型 21 32 位警告码
    pos_fb: float = 0.0       # 单圈反馈角度 [-4π, 4π]
    pos_ref: float = 0.0      # 多圈参考基准（来自 mechPos）
    pos: float = 0.0          # 解缠绕后的多圈角度
    vel: float = 0.0
    torque: float = 0.0
    temp: float = 0.0
    vbus: float = 0.0
    run_mode: int = -1
    last_rx: float = 0.0
    rx_count: int = 0


@dataclass
class MitCommand:
    active: bool = False
    base: float = 0.0         # 使能时锁定的基准位置 (rad)
    off: float = 0.0          # 滑块/步进相对偏移 (rad)
    vel: float = 0.0
    kp: float = 25.0
    kd: float = 1.5
    torque: float = 0.0

    @property
    def target_pos(self) -> float:
        return self.base + self.off


@dataclass
class HoldReport:
    motor_id: int
    status: str               # "ok" | "sag" | "jerk" | "runaway" | "no_fb"
    max_disp: float           # 最大位移 (rad)
    final_disp: float         # 末尾位移 (rad)
    peak_vel: float           # 30ms 窗口峰值速度 (rad/s)
    end_vel: float            # 末尾速度 (rad/s)
    final_pos: float          # 结束时实际多圈位置 (rad)
    samples: int


def classify_hold(
    samples: list[tuple[float, float]],
    base_pos: float,
) -> tuple[str, float, float, float, float, float]:
    """根据使能后 0.9 s 轨迹判定瞬态类型。

    samples: [(t_sec, unwrapped_pos), ...]
    返回: (status, max_disp, final_disp, peak_vel, end_vel, final_pos)
    """
    if len(samples) < 2:
        return ("no_fb", 0.0, 0.0, 0.0, 0.0, base_pos)

    p0 = samples[0][1]
    disps = [p - p0 for _, p in samples]
    max_disp = max(abs(d) for d in disps)
    final_disp = disps[-1]
    final_pos = samples[-1][1]

    # 用约 30 ms 滑动窗口估算峰值速度，过滤单帧噪声
    peak_vel = 0.0
    n = len(samples)
    j = 0
    for i in range(n):
        ti, pi = samples[i]
        while j + 1 < i and (ti - samples[j + 1][0]) >= 0.025:
            j += 1
        dt = ti - samples[j][0]
        if dt >= 0.015:
            v = abs(pi - samples[j][1]) / dt
            if v > peak_vel:
                peak_vel = v

    # 末尾约 120 ms 平均速度
    t_end, p_end = samples[-1]
    k = n - 1
    while k > 0 and (t_end - samples[k][0]) < 0.12:
        k -= 1
    dt_end = t_end - samples[k][0]
    end_vel = abs(p_end - samples[k][1]) / dt_end if dt_end >= 0.03 else 0.0

    if max_disp < 0.04:
        status = "ok"
    elif peak_vel > 6.0 and max_disp > 0.12:
        status = "jerk"
    elif end_vel > 0.6:
        status = "runaway"
    else:
        status = "sag"

    return (status, max_disp, final_disp, peak_vel, end_vel, final_pos)


# ---------------------------------------------------------------------------
# 持久化配置（joints.json v2，支持按 UID 跟随型号）
# ---------------------------------------------------------------------------

class JointConfigStore:
    def __init__(self, path: pathlib.Path) -> None:
        self.path = path
        self.by_id: dict[int, dict[str, Any]] = {}
        self.by_uid: dict[str, str] = {}
        self.load()

    def load(self) -> None:
        self.by_id.clear()
        self.by_uid.clear()
        if not self.path.is_file():
            return
        try:
            raw = json.loads(self.path.read_text(encoding="utf-8"))
        except Exception:
            return
        if not isinstance(raw, dict):
            return
        for k, v in raw.items():
            try:
                mid = int(k)
            except ValueError:
                continue
            if isinstance(v, str) and v in MODELS:
                self.by_id[mid] = {"model": v, "uid": "", "name": f"J{mid}"}
            elif isinstance(v, dict):
                model = v.get("model", "")
                if model not in MODELS:
                    continue
                uid = str(v.get("uid", "") or "")
                name = str(v.get("name", f"J{mid}") or f"J{mid}")
                entry: dict[str, Any] = {"model": model, "uid": uid, "name": name}
                for pkey in ("kp", "kd", "vel", "torque"):
                    if pkey in v and v[pkey] is not None:
                        try:
                            entry[pkey] = float(v[pkey])
                        except (TypeError, ValueError):
                            pass
                self.by_id[mid] = entry
                if uid:
                    self.by_uid[uid] = model

    def save(self) -> None:
        data = {str(mid): info for mid, info in sorted(self.by_id.items())}
        self.path.write_text(
            json.dumps(data, ensure_ascii=False, indent=2),
            encoding="utf-8",
        )

    def resolve_model(self, mid: int, uid: str = "") -> str:
        if uid and uid in self.by_uid:
            return self.by_uid[uid]
        if mid in self.by_id:
            return str(self.by_id[mid]["model"])
        if mid in DEFAULT_TOPOLOGY:
            return DEFAULT_TOPOLOGY[mid][1]
        return "RS00"

    def resolve_name(self, mid: int) -> str:
        if mid in self.by_id and self.by_id[mid].get("name"):
            return str(self.by_id[mid]["name"])
        if mid in DEFAULT_TOPOLOGY:
            return DEFAULT_TOPOLOGY[mid][0]
        return f"M{mid}"

    def resolve_mit_params(self, mid: int, model: str) -> tuple[float, float, float, float]:
        spec = MODELS[model]
        entry = self.by_id.get(mid, {})
        kp = clamp(float(entry.get("kp", spec.default_kp)), 0.0, spec.kp_max)
        kd = clamp(float(entry.get("kd", spec.default_kd)), 0.0, spec.kd_max)
        vel = clamp(float(entry.get("vel", 0.0)), -spec.vel_max, spec.vel_max)
        tq = clamp(float(entry.get("torque", 0.0)), -spec.tq_max, spec.tq_max)
        return (kp, kd, vel, tq)

    def update(
        self,
        mid: int,
        model: str,
        uid: str = "",
        name: Optional[str] = None,
        kp: Optional[float] = None,
        kd: Optional[float] = None,
        vel: Optional[float] = None,
        torque: Optional[float] = None,
    ) -> None:
        if model not in MODELS:
            raise ValueError(f"不支持的型号: {model}")
        prev = self.by_id.get(mid, {})
        final_uid = uid or str(prev.get("uid", ""))
        final_name = name or str(prev.get("name") or "") or self.resolve_name(mid)
        entry: dict[str, Any] = {"model": model, "uid": final_uid, "name": final_name}
        for k, val in (("kp", kp), ("kd", kd), ("vel", vel), ("torque", torque)):
            if val is not None:
                entry[k] = round(float(val), 4)
            elif k in prev:
                entry[k] = prev[k]
        self.by_id[mid] = entry
        if final_uid:
            self.by_uid[final_uid] = model
        self.save()

    def move_id(self, old_id: int, new_id: int, uid: str = "") -> None:
        info = self.by_id.pop(old_id, None)
        model = (
            self.by_uid.get(uid)
            or (str(info["model"]) if info else None)
            or self.resolve_model(new_id, uid)
        )
        name = self.resolve_name(new_id)
        entry: dict[str, Any] = {
            "model": model,
            "uid": uid or (str(info.get("uid", "")) if info else ""),
            "name": name,
        }
        if info:
            for k in ("kp", "kd", "vel", "torque"):
                if k in info:
                    entry[k] = info[k]
        self.by_id[new_id] = entry
        if entry["uid"]:
            self.by_uid[entry["uid"]] = model
        self.save()


class AppSettingsStore:
    """持久化全局界面与调试参数（settings.json）。"""

    DEFAULTS: dict[str, Any] = {
        "language": "zh",
        "interface": "pcan" if sys.platform == "win32" else "socketcan",
        "channel": "PCAN_USBBUS1" if sys.platform == "win32" else "can0",
        "bitrate": "1000000",
        "slider_range_idx": 2,
        "home_vel": "0.35",
        "plot_window": "10",
        "pose_dwell": "0.5",
        "pose_vel": "0.40",
        "pose_loops": "1",
        "rep_n": "10",
        "rep_vel": "0.50",
        "rep_settle": "0.8",
        "rep_point_a": {},
        "rep_point_b": {},
        "gc_mode": "velocity_lock",
        "gc_kp": "8.0",
        "gc_kd": "1.0",
        "gc_scale": "1.0",
        "gc_payload": "0.0",
        "gc_payload_z": "0.08",
        "gc_trans": "0.6",
        "window_geometry": "1280x820",
    }

    def __init__(self, path: pathlib.Path) -> None:
        self.path = path
        self.data: dict[str, Any] = dict(self.DEFAULTS)
        self.load()

    def load(self) -> dict[str, Any]:
        self.data = dict(self.DEFAULTS)
        if not self.path.is_file():
            return self.data
        try:
            raw = json.loads(self.path.read_text(encoding="utf-8"))
            if isinstance(raw, dict):
                self.data.update(raw)
        except Exception:
            pass
        return self.data

    def get(self, key: str, default: Any = None) -> Any:
        return self.data.get(key, self.DEFAULTS.get(key, default))

    def set(self, key: str, value: Any, autosave: bool = True) -> None:
        self.data[key] = value
        if autosave:
            self.save()

    def update(self, mapping: dict[str, Any], autosave: bool = True) -> None:
        self.data.update(mapping)
        if autosave:
            self.save()

    def save(self) -> None:
        self.path.write_text(
            json.dumps(self.data, ensure_ascii=False, indent=2),
            encoding="utf-8",
        )


# ---------------------------------------------------------------------------
# 核心总线与 100 Hz 发送引擎
# ---------------------------------------------------------------------------

class RsBus:
    """RobStride CAN 总线管理器。

    - 支持真实 python-can Bus（默认 pcan / PCAN_USBBUS1 / 1 Mbps），也可注入假总线用于单元测试。
    - 独立后台线程按 100 Hz 持续发送所有 active 关节的 MIT 帧。
    - 主线程定期调用 pump() 排空接收帧并低频轮询母线电压/多圈位置/运行模式。
    """

    def __init__(
        self,
        host_id: int = HOST_CAN_ID_DEFAULT,
        tx_hz: float = 100.0,
        config_path: Optional[pathlib.Path] = None,
        log_cb: Optional[Callable[[str], None]] = None,
    ) -> None:
        self.host_id = host_id
        self.tx_hz = tx_hz
        self.log_cb = log_cb

        cfg_path = config_path or (pathlib.Path(__file__).resolve().parent / "joints.json")
        self.store = JointConfigStore(cfg_path)

        self._bus: Any = None
        self._bus_lock = threading.RLock()
        self._state_lock = threading.RLock()

        self.states: dict[int, JointState] = {}
        self.cmds: dict[int, MitCommand] = {}
        self.history: dict[int, deque[tuple[float, float, float, float, float]]] = {}
        # history tuple: (t_rel, target_pos, pos, vel, torque)
        self._t_origin = time.perf_counter()

        # 初始化默认 6 轴（ID 1~6）
        for mid in sorted(DEFAULT_TOPOLOGY):
            self.ensure_joint(mid)

        # 后台 100 Hz 发送线程
        self._tx_stop = threading.Event()
        self._tx_thread: Optional[threading.Thread] = None
        self._motion_cancel = threading.Event()
        self.actual_tx_hz: float = 0.0
        self._tx_frames_window = 0
        self._tx_rate_t0 = time.perf_counter()

        # 低频参数轮询状态
        self._poll_cursor = 0
        self._poll_param_idx = 0
        self._last_poll_t = 0.0
        self._poll_params = (PARAM_VBUS, PARAM_MECHPOS, PARAM_RUN_MODE)
        self._poll_paused = False

    def _log(self, msg: str) -> None:
        if self.log_cb:
            try:
                self.log_cb(msg)
            except Exception:
                pass

    @property
    def connected(self) -> bool:
        return self._bus is not None

    def ensure_joint(self, mid: int, uid: str = "") -> JointState:
        with self._state_lock:
            st = self.states.get(mid)
            if st is None:
                model = self.store.resolve_model(mid, uid)
                name = self.store.resolve_name(mid)
                st = JointState(motor_id=mid, name=name, model=model, uid=uid)
                self.states[mid] = st
                kp, kd, vel, tq = self.store.resolve_mit_params(mid, model)
                self.cmds[mid] = MitCommand(kp=kp, kd=kd, vel=vel, torque=tq)
                self.history[mid] = deque(maxlen=600)
            else:
                if uid and st.uid != uid:
                    st.uid = uid
                    mapped = self.store.by_uid.get(uid)
                    if mapped and mapped in MODELS:
                        st.model = mapped
            return st

    def state(self, mid: int) -> JointState:
        return self.ensure_joint(mid)

    def command(self, mid: int) -> MitCommand:
        self.ensure_joint(mid)
        return self.cmds[mid]

    def set_joint_model(self, mid: int, model: str) -> None:
        if model not in MODELS:
            raise ValueError(f"未知型号: {model}")
        with self._state_lock:
            st = self.ensure_joint(mid)
            st.model = model
            spec = MODELS[model]
            cmd = self.cmds[mid]
            cmd.kp = clamp(cmd.kp, 0.0, spec.kp_max)
            cmd.kd = clamp(cmd.kd, 0.0, spec.kd_max)
            cmd.torque = clamp(cmd.torque, -spec.tq_max, spec.tq_max)
            self.store.update(
                mid, model, st.uid, st.name,
                kp=cmd.kp, kd=cmd.kd, vel=cmd.vel, torque=cmd.torque,
            )

    def save_joint_mit_params(self, mid: int) -> None:
        with self._state_lock:
            st = self.ensure_joint(mid)
            cmd = self.cmds[mid]
            self.store.update(
                mid, st.model, st.uid, st.name,
                kp=cmd.kp, kd=cmd.kd, vel=cmd.vel, torque=cmd.torque,
            )

    # ------------------------------------------------------------------
    # 连接与断开
    # ------------------------------------------------------------------

    def connect(
        self,
        interface: str = "pcan",
        channel: str = "PCAN_USBBUS1",
        bitrate: int = 1_000_000,
        bus_override: Any = None,
    ) -> None:
        if self._bus is not None:
            self.disconnect()

        if bus_override is not None:
            self._bus = bus_override
        else:
            if interface == "pcan":
                setup_pcan_dll()
            import can

            if interface == "socketcan":
                self._bus = can.Bus(interface="socketcan", channel=channel)
            else:
                self._bus = can.Bus(interface=interface, channel=channel, bitrate=bitrate)

        self._t_origin = time.perf_counter()
        self._tx_stop.clear()
        self._tx_rate_t0 = time.perf_counter()
        self._tx_frames_window = 0
        self._tx_thread = threading.Thread(
            target=self._tx_loop,
            name="rs-mit-tx-100hz",
            daemon=True,
        )
        self._tx_thread.start()

    def disconnect(self) -> None:
        if self._bus is None:
            return
        try:
            self.stop_all()
        except Exception:
            pass
        self._tx_stop.set()
        if self._tx_thread and self._tx_thread.is_alive():
            self._tx_thread.join(timeout=1.5)
        self._tx_thread = None
        with self._bus_lock:
            try:
                self._bus.shutdown()
            except Exception:
                pass
            self._bus = None
        self.actual_tx_hz = 0.0

    # ------------------------------------------------------------------
    # 底层收发
    # ------------------------------------------------------------------

    def _send_raw(self, arb_id: int, data: bytes | list[int]) -> None:
        if self._bus is None:
            raise RuntimeError("CAN 总线未连接")
        import can

        msg = can.Message(arbitration_id=arb_id, data=data, is_extended_id=True)
        with self._bus_lock:
            self._bus.send(msg)

    def _recv_raw(self, timeout: float = 0.0) -> Any:
        if self._bus is None:
            return None
        if timeout <= 0.0:
            with self._bus_lock:
                if self._bus is None:
                    return None
                return self._bus.recv(timeout=0.0)
        # 严禁持 _bus_lock 阻塞等待，避免饿死后台 100 Hz MIT 发送线程
        deadline = time.perf_counter() + timeout
        while True:
            with self._bus_lock:
                if self._bus is None:
                    return None
                msg = self._bus.recv(timeout=0.0)
            if msg is not None:
                return msg
            rem = deadline - time.perf_counter()
            if rem <= 0.0:
                return None
            time.sleep(min(0.001, rem))

    def _drain_rx(self, max_frames: int = 64) -> int:
        cnt = 0
        for _ in range(max_frames):
            msg = self._recv_raw(timeout=0.0)
            if msg is None:
                break
            self._handle_rx_msg(msg)
            cnt += 1
        return cnt

    def _handle_rx_msg(self, msg: Any) -> None:
        if getattr(msg, "is_error_frame", False) or not getattr(msg, "is_extended_id", True):
            return
        if not getattr(msg, "is_rx", True):
            return
        aid = msg.arbitration_id
        comm_type = (aid >> 24) & 0x1F
        mid = (aid >> 8) & 0xFF
        dst = aid & 0xFF
        data = bytes(msg.data)
        if len(data) < 8 or mid == 0:
            return

        now = time.perf_counter()

        if comm_type == COMM_INFO:
            # 手册规定：类型 0 广播应答帧低 8 位固定为 0xFE
            if dst != BROADCAST_ADDR:
                return
            uid_hex = data.hex()
            st = self.ensure_joint(mid, uid=uid_hex)
            with self._state_lock:
                st.online = True
                st.last_rx = now
                st.rx_count += 1
            return

        # 其余应答帧（类型 2/17/21）低 8 位必须匹配本机 host_id，且不凭空新增未扫描到的幽灵行
        if dst != self.host_id:
            return
        if mid not in self.states:
            return

        if comm_type == COMM_FEEDBACK:
            mode = (aid >> 22) & 0x03
            fbits = (aid >> 16) & 0x3F
            st = self.states[mid]
            spec = MODELS[st.model]
            p_raw, v_raw, t_raw, temp_raw = struct.unpack(">HHHH", data)
            pos_fb = u16_to_float_sym(p_raw, spec.pos_max)
            vel = u16_to_float_sym(v_raw, spec.vel_max)
            tq = u16_to_float_sym(t_raw, spec.tq_max)
            temp = temp_raw / 10.0

            with self._state_lock:
                st.online = True
                st.mode = mode
                st.fault_bits = fbits
                st.vel = vel
                st.torque = tq
                st.temp = temp
                st.last_rx = now
                st.rx_count += 1
                if not st.seen:
                    st.pos_fb = pos_fb
                    # 如果尚未读过 mechPos，先以单圈反馈作为初值
                    if st.pos_ref == 0.0 and st.pos == 0.0:
                        st.pos_ref = pos_fb
                        st.pos = pos_fb
                    else:
                        st.pos = st.pos_ref + wrap_delta(pos_fb - st.pos_ref)
                    st.seen = True
                else:
                    delta = wrap_delta(pos_fb - st.pos_fb)
                    st.pos_fb = pos_fb
                    st.pos += delta
                cmd = self.cmds[mid]
                self.history[mid].append(
                    (now - self._t_origin, cmd.target_pos if cmd.active else st.pos, st.pos, vel, tq)
                )
            return

        if comm_type == COMM_FAULT:
            fault_u32, warn_u32 = struct.unpack("<II", data)
            st = self.states[mid]
            with self._state_lock:
                st.online = True
                st.fault_detail = fault_u32
                st.warn_detail = warn_u32
                st.last_rx = now
            return

        if comm_type == COMM_READ_PARAM:
            idx = struct.unpack("<H", data[:2])[0]
            st = self.states[mid]
            with self._state_lock:
                st.online = True
                st.last_rx = now
                if idx == PARAM_VBUS:
                    st.vbus = struct.unpack("<f", data[4:8])[0]
                elif idx == PARAM_MECHPOS:
                    mp = struct.unpack("<f", data[4:8])[0]
                    st.pos_ref = mp
                    if not st.seen:
                        st.pos = mp
                    else:
                        st.pos = mp + wrap_delta(st.pos_fb - wrap_pos(mp))
                elif idx == PARAM_RUN_MODE:
                    st.run_mode = data[4]
            return

    # ------------------------------------------------------------------
    # 独立 100 Hz MIT 发送线程
    # ------------------------------------------------------------------

    def send_mit_once(
        self,
        mid: int,
        pos: float,
        vel: float,
        kp: float,
        kd: float,
        torque: float,
    ) -> None:
        st = self.ensure_joint(mid)
        spec = MODELS[st.model]
        p_wrapped = wrap_pos(pos)
        p_u16 = float_to_u16_sym(p_wrapped, spec.pos_max)
        v_u16 = float_to_u16_sym(vel, spec.vel_max)
        t_u16 = float_to_u16_sym(torque, spec.tq_max)
        kp_u16 = float_to_u16_pos(kp, spec.kp_max)
        kd_u16 = float_to_u16_pos(kd, spec.kd_max)

        arb_id = build_ext_id(COMM_MIT, t_u16, mid)
        payload = struct.pack(">HHHH", p_u16, v_u16, kp_u16, kd_u16)
        self._send_raw(arb_id, payload)

    def _tx_loop(self) -> None:
        period = 1.0 / max(10.0, self.tx_hz)
        next_t = time.perf_counter()
        while not self._tx_stop.is_set():
            now = time.perf_counter()
            if now < next_t:
                rem = next_t - now
                time.sleep(min(0.0008, rem))
                continue

            # 收集当前所有 active 关节快照，避免长时间持锁
            with self._state_lock:
                active_items = [
                    (mid, cmd.target_pos, cmd.vel, cmd.kp, cmd.kd, cmd.torque)
                    for mid, cmd in self.cmds.items()
                    if cmd.active
                ]

            if active_items and self._bus is not None:
                for mid, pos, vel, kp, kd, tq in active_items:
                    try:
                        self.send_mit_once(mid, pos, vel, kp, kd, tq)
                    except Exception:
                        pass
                self._tx_frames_window += 1
            else:
                self._tx_frames_window += 1

            # 每 0.5 s 统计一次实际循环频率
            dt_win = now - self._tx_rate_t0
            if dt_win >= 0.5:
                self.actual_tx_hz = self._tx_frames_window / dt_win
                self._tx_frames_window = 0
                self._tx_rate_t0 = now

            next_t += period
            if next_t < now - period:
                next_t = now + period

    # ------------------------------------------------------------------
    # 主线程周期泵（接收排空 + 低频参数轮询）
    # ------------------------------------------------------------------

    def pump(self) -> int:
        if self._bus is None:
            return 0
        rx_cnt = self._drain_rx(max_frames=32)

        if self._poll_paused:
            return rx_cnt

        now = time.perf_counter()
        any_active = any(c.active for c in self.cmds.values())
        interval = 0.25 if any_active else 0.12
        if now - self._last_poll_t < interval:
            return rx_cnt
        self._last_poll_t = now

        with self._state_lock:
            online_ids = [mid for mid, st in sorted(self.states.items()) if st.online]
        if not online_ids:
            return rx_cnt

        mid = online_ids[self._poll_cursor % len(online_ids)]
        param_id = self._poll_params[self._poll_param_idx % len(self._poll_params)]
        self._poll_param_idx += 1
        if self._poll_param_idx % len(self._poll_params) == 0:
            self._poll_cursor += 1

        try:
            self.send_read_param_async(mid, param_id)
        except Exception:
            pass
        return rx_cnt

    # ------------------------------------------------------------------
    # 基础指令（扫描、使能、失能、参数读写、设零点、保存、改 ID）
    # ------------------------------------------------------------------

    def send_read_param_async(self, mid: int, param_id: int) -> None:
        data = struct.pack("<H6x", param_id & 0xFFFF)
        self._send_raw(build_ext_id(COMM_READ_PARAM, self.host_id, mid), data)

    def read_param(self, mid: int, param_id: int, timeout: float = 0.25) -> float | int:
        """同步读取单个参数（f32 或 u8）。"""
        self._poll_paused = True
        try:
            self._drain_rx(64)
            self.send_read_param_async(mid, param_id)
            deadline = time.perf_counter() + timeout
            while time.perf_counter() < deadline:
                rem = max(0.001, min(0.01, deadline - time.perf_counter()))
                msg = self._recv_raw(timeout=rem)
                if msg is None:
                    continue
                if getattr(msg, "is_error_frame", False) or not getattr(msg, "is_extended_id", True):
                    continue
                self._handle_rx_msg(msg)
                aid = msg.arbitration_id
                if ((aid >> 24) & 0x1F) == COMM_READ_PARAM and ((aid >> 8) & 0xFF) == mid:
                    data = bytes(msg.data)
                    if len(data) >= 8 and struct.unpack("<H", data[:2])[0] == (param_id & 0xFFFF):
                        if param_id in UINT8_PARAMS:
                            return int(data[4])
                        return float(struct.unpack("<f", data[4:8])[0])
            raise TimeoutError(f"读取 ID={mid} 参数 0x{param_id:04X} 超时")
        finally:
            self._poll_paused = False

    def write_param(self, mid: int, param_id: int, value: float | int, timeout: float = 0.25) -> bool:
        """同步写入单个参数，等待类型 2 反馈帧确认。"""
        self._poll_paused = True
        try:
            self._drain_rx(64)
            if param_id in UINT8_PARAMS:
                payload = struct.pack("<H2xB3x", param_id & 0xFFFF, int(value) & 0xFF)
            else:
                payload = struct.pack("<H2xf", param_id & 0xFFFF, float(value))
            self._send_raw(build_ext_id(COMM_WRITE_PARAM, self.host_id, mid), payload)
            deadline = time.perf_counter() + timeout
            while time.perf_counter() < deadline:
                rem = max(0.001, min(0.01, deadline - time.perf_counter()))
                msg = self._recv_raw(timeout=rem)
                if msg is None:
                    continue
                if getattr(msg, "is_error_frame", False):
                    continue
                self._handle_rx_msg(msg)
                aid = msg.arbitration_id
                if ((aid >> 24) & 0x1F) == COMM_FEEDBACK and ((aid >> 8) & 0xFF) == mid:
                    return True
            return False
        finally:
            self._poll_paused = False

    def enable_async(self, mid: int) -> None:
        self._send_raw(build_ext_id(COMM_ENABLE, self.host_id, mid), bytes(8))

    def disable_async(self, mid: int, clear_fault: bool = False) -> None:
        data = bytes([1 if clear_fault else 0, 0, 0, 0, 0, 0, 0, 0])
        self._send_raw(build_ext_id(COMM_DISABLE, self.host_id, mid), data)

    def stop_joint(self, mid: int, clear_fault: bool = False) -> None:
        """仅停止并失能单个关节，不影响其它关节。"""
        self._motion_cancel.set()
        with self._state_lock:
            if mid in self.cmds:
                self.cmds[mid].active = False
        if self._bus is not None:
            self.disable_async(mid, clear_fault=clear_fault)

    def stop_all(self, clear_fault: bool = False) -> None:
        """紧急停止并失能所有已知关节。"""
        self._motion_cancel.set()
        with self._state_lock:
            mids = list(self.states.keys())
            for cmd in self.cmds.values():
                cmd.active = False
        if self._bus is not None:
            for mid in mids:
                try:
                    self.disable_async(mid, clear_fault=clear_fault)
                except Exception:
                    pass

    def cancel_motion(self) -> None:
        """取消正在进行的平滑插值运动（关节保持在当前插值位置，不失能）。"""
        self._motion_cancel.set()

    def smooth_move_to(
        self,
        targets: dict[int, float],
        max_vel: float = 0.35,
        step_hz: float = 100.0,
    ) -> tuple[bool, str]:
        """以最小加加速度（五次多项式）轨迹缓慢同步移动指定已使能关节到目标位置。

        - 起点取各关节当前目标位置 cmd.target_pos，保证切换零跳变
        - 峰值速度严格受 max_vel 限制（Minimum-Jerk 峰值系数 1.875）
        - 随时响应 cancel_motion() / stop_joint() / stop_all()
        - 到位后自动将 cmd.base 设为目标值、cmd.off 归零并继续保持使能
        """
        if not targets:
            return (False, "没有需要移动的关节")
        max_vel = clamp(float(max_vel), 0.05, 1.5)

        starts: dict[int, float] = {}
        with self._state_lock:
            for mid, tgt in targets.items():
                cmd = self.cmds.get(mid)
                if cmd is None or not cmd.active:
                    continue
                starts[mid] = cmd.target_pos

        if not starts:
            return (False, "目标关节尚未启动 MIT，请先启动电机")

        max_dist = max(abs(targets[mid] - starts[mid]) for mid in starts)
        if max_dist < 1e-4:
            with self._state_lock:
                for mid in starts:
                    self.cmds[mid].base = targets[mid]
                    self.cmds[mid].off = 0.0
                    self.cmds[mid].vel = 0.0
            return (True, "已在目标零位附近，无需移动")

        # Minimum-Jerk: s(u) = 10u^3 - 15u^4 + 6u^5, s'(0.5) = 1.875
        duration = max(0.8, (1.875 * max_dist) / max_vel)
        period = 1.0 / max(20.0, step_hz)
        self._motion_cancel.clear()

        t0 = time.perf_counter()
        next_t = t0
        while True:
            if self._motion_cancel.is_set() or not self.connected:
                with self._state_lock:
                    for mid in starts:
                        if mid in self.cmds:
                            self.cmds[mid].vel = 0.0
                return (False, "回零已被中断（关节保持在当前位置或已失能）")

            now = time.perf_counter()
            u = min(1.0, (now - t0) / duration)
            s = u * u * u * (10.0 + u * (-15.0 + 6.0 * u))
            ds_dt = (30.0 * u * u * (1.0 - u) * (1.0 - u)) / duration

            with self._state_lock:
                for mid, p0 in starts.items():
                    cmd = self.cmds.get(mid)
                    if cmd is None or not cmd.active:
                        continue
                    delta = targets[mid] - p0
                    pos = p0 + delta * s
                    cmd.off = pos - cmd.base
                    cmd.vel = delta * ds_dt

            if u >= 1.0:
                break

            next_t += period
            rem = next_t - time.perf_counter()
            if rem > 0:
                time.sleep(min(0.005, rem))

        # 到位整理：base 对齐到目标位置，off 归 0，速度前馈归 0
        with self._state_lock:
            for mid in starts:
                cmd = self.cmds.get(mid)
                if cmd is not None and cmd.active:
                    cmd.base = targets[mid]
                    cmd.off = 0.0
                    cmd.vel = 0.0
        return (True, f"已完成缓慢移动（最大位移 {max_dist:.3f} rad，耗时 {duration:.2f} s）")

    def smooth_home(
        self,
        mids: Optional[list[int]] = None,
        max_vel: float = 0.35,
    ) -> tuple[bool, str]:
        """缓慢同步回到 0.0 rad 机械零位。"""
        with self._state_lock:
            if mids is None:
                active_mids = [mid for mid, c in sorted(self.cmds.items()) if c.active]
            else:
                active_mids = [mid for mid in mids if mid in self.cmds and self.cmds[mid].active]
        targets = {mid: 0.0 for mid in active_mids}
        return self.smooth_move_to(targets, max_vel=max_vel)

    def sample_positions(
        self,
        mids: list[int],
        duration: float = 0.12,
    ) -> dict[int, float]:
        """在到位稳定后短时多次采样反馈均值，降低单帧噪声。"""
        acc: dict[int, list[float]] = {mid: [] for mid in mids}
        deadline = time.perf_counter() + max(0.02, duration)
        while time.perf_counter() < deadline:
            self._drain_rx(32)
            with self._state_lock:
                for mid in mids:
                    if mid in self.states:
                        acc[mid].append(self.states[mid].pos)
            time.sleep(0.008)
        out: dict[int, float] = {}
        for mid in mids:
            vals = acc[mid]
            if vals:
                out[mid] = sum(vals) / len(vals)
            else:
                out[mid] = self.state(mid).pos
        return out

    def set_zero(self, mid: int) -> bool:
        """设置机械零位（CommType 6，必须在失能状态下操作）。"""
        self.stop_joint(mid)
        time.sleep(0.03)
        self._send_raw(build_ext_id(COMM_SET_ZERO, self.host_id, mid), bytes([1, 0, 0, 0, 0, 0, 0, 0]))
        deadline = time.perf_counter() + 0.3
        while time.perf_counter() < deadline:
            msg = self._recv_raw(timeout=0.01)
            if msg is None:
                continue
            self._handle_rx_msg(msg)
            aid = msg.arbitration_id
            if ((aid >> 24) & 0x1F) == COMM_FEEDBACK and ((aid >> 8) & 0xFF) == mid:
                return True
        return False

    def save_flash(self, mid: int) -> bool:
        """保存当前参数到电机 Flash（CommType 22）。"""
        payload = bytes([0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08])
        self._send_raw(build_ext_id(COMM_SAVE_FLASH, self.host_id, mid), payload)
        deadline = time.perf_counter() + 0.5
        while time.perf_counter() < deadline:
            msg = self._recv_raw(timeout=0.01)
            if msg is None:
                continue
            self._handle_rx_msg(msg)
            aid = msg.arbitration_id
            if ((aid >> 24) & 0x1F) == COMM_FEEDBACK and ((aid >> 8) & 0xFF) == mid:
                return True
        return False

    def scan(self, id_list: Optional[list[int]] = None, timeout: float = 0.025) -> list[int]:
        """扫描指定 ID 列表，严格校验类型 0 广播应答帧（低 8 位 0xFE），并清理离线幽灵 ID。"""
        ids = id_list if id_list is not None else (list(range(1, 17)) + [127])
        found: list[int] = []
        self._poll_paused = True
        try:
            with self._state_lock:
                for mid, st in self.states.items():
                    if not self.cmds[mid].active:
                        st.online = False

            self._drain_rx(128)
            for mid in ids:
                self._send_raw(build_ext_id(COMM_INFO, self.host_id, mid), bytes(8))
                deadline = time.perf_counter() + timeout
                while time.perf_counter() < deadline:
                    rem = max(0.001, min(0.008, deadline - time.perf_counter()))
                    msg = self._recv_raw(timeout=rem)
                    if msg is None:
                        continue
                    if getattr(msg, "is_error_frame", False) or not getattr(msg, "is_extended_id", True):
                        continue
                    if not getattr(msg, "is_rx", True):
                        continue
                    self._handle_rx_msg(msg)
                    aid = msg.arbitration_id
                    if ((aid >> 24) & 0x1F) == COMM_INFO and (aid & 0xFF) == BROADCAST_ADDR:
                        rmid = (aid >> 8) & 0xFF
                        if rmid not in found:
                            found.append(rmid)
                        if rmid == mid:
                            break

            # 清理不在默认 1~6 拓扑且本次未扫到的离线幽灵行（例如残留的 M127）
            with self._state_lock:
                stale = [
                    mid for mid in list(self.states.keys())
                    if mid not in DEFAULT_TOPOLOGY and mid not in found and not self.cmds[mid].active
                ]
                for mid in stale:
                    self.states.pop(mid, None)
                    self.cmds.pop(mid, None)
                    self.history.pop(mid, None)

            found.sort()
            # 为在线电机补读一次 VBUS / mechPos / run_mode
            for mid in found:
                for p in (PARAM_VBUS, PARAM_MECHPOS, PARAM_RUN_MODE):
                    try:
                        self.read_param(mid, p, timeout=0.15)
                    except Exception:
                        pass
            return found
        finally:
            self._poll_paused = False

    def probe_dupes(self, mid: int, attempts: int = 12, timeout: float = 0.025) -> tuple[set[str], int]:
        """连续 ping 同一个 ID 多次，统计不同 UID 数量与应答次数，用于排查同号冲突。"""
        uids: set[str] = set()
        replies = 0
        self._poll_paused = True
        try:
            self._drain_rx(128)
            for _ in range(attempts):
                self._send_raw(build_ext_id(COMM_INFO, self.host_id, mid), bytes(8))
                deadline = time.perf_counter() + timeout
                got_any = False
                while time.perf_counter() < deadline:
                    rem = max(0.001, min(0.005, deadline - time.perf_counter()))
                    msg = self._recv_raw(timeout=rem)
                    if msg is None:
                        continue
                    if getattr(msg, "is_error_frame", False) or not getattr(msg, "is_extended_id", True):
                        continue
                    self._handle_rx_msg(msg)
                    aid = msg.arbitration_id
                    if ((aid >> 24) & 0x1F) == COMM_INFO and ((aid >> 8) & 0xFF) == mid:
                        uids.add(bytes(msg.data).hex())
                        got_any = True
                if got_any:
                    replies += 1
            return (uids, replies)
        finally:
            self._poll_paused = False

    def set_can_id(self, old_id: int, new_id: int, timeout: float = 0.4) -> tuple[bool, str]:
        """修改电机 CAN ID（1~126，立即生效），等待类型 0 广播帧确认。"""
        if not (1 <= new_id <= 126):
            raise ValueError("新 CAN ID 必须在 1~126 之间（0 为广播，127 为出厂默认）")
        self.stop_joint(old_id)
        self._poll_paused = True
        try:
            self._drain_rx(64)
            data2 = ((new_id & 0xFF) << 8) | (self.host_id & 0xFF)
            self._send_raw(build_ext_id(COMM_SET_ID, data2, old_id), bytes(8))
            deadline = time.perf_counter() + timeout
            while time.perf_counter() < deadline:
                rem = max(0.001, min(0.01, deadline - time.perf_counter()))
                msg = self._recv_raw(timeout=rem)
                if msg is None:
                    continue
                if getattr(msg, "is_error_frame", False) or not getattr(msg, "is_extended_id", True):
                    continue
                self._handle_rx_msg(msg)
                aid = msg.arbitration_id
                if ((aid >> 24) & 0x1F) == COMM_INFO and ((aid >> 8) & 0xFF) == new_id:
                    uid_hex = bytes(msg.data).hex()
                    self.store.move_id(old_id, new_id, uid_hex)
                    self.ensure_joint(new_id, uid=uid_hex)
                    if old_id != new_id and old_id in self.states:
                        if old_id not in DEFAULT_TOPOLOGY:
                            with self._state_lock:
                                self.states.pop(old_id, None)
                                self.cmds.pop(old_id, None)
                                self.history.pop(old_id, None)
                        else:
                            self.states[old_id].online = False
                    return (True, uid_hex)
            return (False, "")
        finally:
            self._poll_paused = False

    # ------------------------------------------------------------------
    # 安全启动（防窜动预流帧 + 并发使能 + 0.9 s 瞬态判定）
    # ------------------------------------------------------------------

    def start_joints_mit(
        self,
        mids: list[int],
        prestream_sec: float = 0.12,
        watch_sec: float = 0.90,
    ) -> dict[int, HoldReport]:
        """安全启动一个或多个关节进入 MIT 保位模式。

        流程：
          1) 对目标关节失能并写 run_mode = 0（不碰其它已运行关节）
          2) 读各关节 mechPos 作为基准，预置 loc_ref = wrap_pos(base)
          3) 开启 MIT 发送流（目标 = 当前基准，off = 0），预流 120 ms
          4) 并发发送 enable_async()，实现多关节同时使能
          5) 0.9 s 内采集各关节反馈帧增量轨迹，执行 classify_hold()：
             - ok:      稳住，正常继续
             - sag:     弹性下沉后停住，自动将基准对齐到稳定位置并继续
             - jerk:    被甩出，立即失能该关节
             - runaway: 持续跑飞，立即失能该关节
        """
        if not mids:
            return {}

        self._poll_paused = True
        reports: dict[int, HoldReport] = {}
        bases: dict[int, float] = {}
        try:
            # 1) 失能 + 切 MIT 模式 + 读 mechPos + 预置 loc_ref
            for mid in mids:
                self.stop_joint(mid)
            time.sleep(0.03)

            for mid in mids:
                self.write_param(mid, PARAM_RUN_MODE, 0, timeout=0.2)
                try:
                    mp = float(self.read_param(mid, PARAM_MECHPOS, timeout=0.2))
                except Exception:
                    mp = self.state(mid).pos
                bases[mid] = mp
                # 某些固件使能瞬间会看 loc_ref，提前对齐
                try:
                    self.write_param(mid, PARAM_LOC_REF, wrap_pos(mp), timeout=0.15)
                except Exception:
                    pass

            # 2) 开启预流帧（此时电机尚未使能，只把目标刷新到驱动器缓存）
            with self._state_lock:
                for mid in mids:
                    st = self.ensure_joint(mid)
                    st.pos_ref = bases[mid]
                    st.pos = bases[mid]
                    st.seen = False  # 等待真实反馈帧重新建立增量起点
                    cmd = self.cmds[mid]
                    cmd.base = bases[mid]
                    cmd.off = 0.0
                    cmd.vel = 0.0
                    cmd.torque = 0.0
                    cmd.active = True

            t_pre = time.perf_counter() + prestream_sec
            while time.perf_counter() < t_pre:
                self._drain_rx(32)
                time.sleep(0.004)

            # 3) 并发使能（发完不等，避免 6 轴错开数秒）
            for mid in mids:
                self.enable_async(mid)

            # 4) 0.9 s 轨迹采样（纯反馈帧增量累加，避免 mechPos 刷新引入假跳变）
            samples: dict[int, list[tuple[float, float]]] = {mid: [] for mid in mids}
            last_fb: dict[int, float] = {}
            accum: dict[int, float] = {mid: bases[mid] for mid in mids}

            t0 = time.perf_counter()
            deadline = t0 + watch_sec
            while time.perf_counter() < deadline:
                msg = self._recv_raw(timeout=0.005)
                if msg is None:
                    continue
                if getattr(msg, "is_error_frame", False) or not getattr(msg, "is_extended_id", True):
                    continue
                self._handle_rx_msg(msg)
                aid = msg.arbitration_id
                if ((aid >> 24) & 0x1F) == COMM_FEEDBACK:
                    mid = (aid >> 8) & 0xFF
                    if mid in samples:
                        st = self.state(mid)
                        fb = st.pos_fb
                        if mid not in last_fb:
                            last_fb[mid] = fb
                        else:
                            accum[mid] += wrap_delta(fb - last_fb[mid])
                            last_fb[mid] = fb
                        samples[mid].append((time.perf_counter() - t0, accum[mid]))

            # 5) 逐关节瞬态判定
            for mid in mids:
                status, max_disp, final_disp, peak_vel, end_vel, final_pos = classify_hold(
                    samples[mid], bases[mid]
                )
                if status in ("jerk", "runaway"):
                    self.stop_joint(mid)
                elif status == "sag":
                    # 弹性下沉后已稳定：将基准对齐到实际稳定位置，防止后续拖动突跳
                    with self._state_lock:
                        self.cmds[mid].base = final_pos
                        self.cmds[mid].off = 0.0
                        self.states[mid].pos = final_pos
                        self.states[mid].pos_ref = final_pos

                reports[mid] = HoldReport(
                    motor_id=mid,
                    status=status,
                    max_disp=max_disp,
                    final_disp=final_disp,
                    peak_vel=peak_vel,
                    end_vel=end_vel,
                    final_pos=final_pos,
                    samples=len(samples[mid]),
                )
            return reports
        finally:
            self._poll_paused = False


# ---------------------------------------------------------------------------
# 动作记忆持久化（poses.json）与重复定位精度统计
# ---------------------------------------------------------------------------

@dataclass
class RecordedPose:
    name: str
    positions: dict[int, float]   # {motor_id: rad}
    dwell_sec: float = 0.5        # 到位停留时间 (s)
    max_vel: float = 0.40         # 移动到该点时的峰值速度 (rad/s)

    def to_dict(self) -> dict[str, Any]:
        return {
            "name": self.name,
            "positions": {str(k): round(float(v), 6) for k, v in sorted(self.positions.items())},
            "dwell_sec": float(self.dwell_sec),
            "max_vel": float(self.max_vel),
        }

    @classmethod
    def from_dict(cls, d: dict[str, Any]) -> "RecordedPose":
        pos_raw = d.get("positions", {}) or {}
        positions = {int(k): float(v) for k, v in pos_raw.items()}
        return cls(
            name=str(d.get("name", "未命名姿态")),
            positions=positions,
            dwell_sec=float(d.get("dwell_sec", 0.5)),
            max_vel=float(d.get("max_vel", 0.40)),
        )


class PoseStore:
    def __init__(self, path: pathlib.Path) -> None:
        self.path = path

    def load(self) -> list[RecordedPose]:
        if not self.path.is_file():
            return []
        try:
            raw = json.loads(self.path.read_text(encoding="utf-8"))
        except Exception:
            return []
        if not isinstance(raw, list):
            return []
        out: list[RecordedPose] = []
        for item in raw:
            if isinstance(item, dict):
                try:
                    out.append(RecordedPose.from_dict(item))
                except Exception:
                    pass
        return out

    def save(self, poses: list[RecordedPose]) -> None:
        self.path.write_text(
            json.dumps([p.to_dict() for p in poses], ensure_ascii=False, indent=2),
            encoding="utf-8",
        )


@dataclass
class JointRepeatability:
    motor_id: int
    target: float
    count: int
    mean: float
    bias_err: float     # 平均定位误差 = mean - target (rad)
    min_val: float
    max_val: float
    span: float         # 极差 max - min (rad)
    half_span: float    # ±半极差 (rad)
    std: float          # 样本标准差 (rad)
    three_sigma: float  # 3σ (rad)


def compute_repeatability_stats(
    targets: dict[int, float],
    rounds: list[dict[int, float]],
) -> dict[int, JointRepeatability]:
    """根据多轮往返到位采样数据计算各关节重复定位精度指标。"""
    results: dict[int, JointRepeatability] = {}
    for mid, tgt in sorted(targets.items()):
        vals = [r[mid] for r in rounds if mid in r]
        n = len(vals)
        if n == 0:
            continue
        mean = sum(vals) / n
        mn = min(vals)
        mx = max(vals)
        span = mx - mn
        if n > 1:
            var = sum((x - mean) ** 2 for x in vals) / (n - 1)
            std = math.sqrt(var)
        else:
            std = 0.0
        results[mid] = JointRepeatability(
            motor_id=mid,
            target=tgt,
            count=n,
            mean=mean,
            bias_err=mean - tgt,
            min_val=mn,
            max_val=mx,
            span=span,
            half_span=span / 2.0,
            std=std,
            three_sigma=3.0 * std,
        )
    return results


def build_diagnostic_report(
    bus: RsBus,
    *,
    user_note: str = "",
    interface: str = "",
    channel: str = "",
    bitrate: str = "",
    logs: list[str] | None = None,
    exceptions: list[str] | None = None,
    settings_snapshot: dict[str, Any] | None = None,
    markdown: bool = False,
) -> str:
    """生成用于排障与提交 GitHub Issue 的结构化诊断报告。"""
    import platform
    from datetime import datetime

    ts = datetime.now().strftime("%Y-%m-%d %H:%M:%S")
    lines: list[str] = []
    if markdown:
        lines.append("## RS Studio Error Report")
        lines.append("")
        lines.append("### Description / Steps to Reproduce")
        lines.append(user_note.strip() or "_(No description provided)_")
        lines.append("")
        lines.append("### Environment")
        lines.append(f"- **Time**: `{ts}`")
        lines.append(f"- **OS**: `{platform.platform()}` (`{sys.platform}`)")
        lines.append(f"- **Python**: `{sys.version.split()[0]}` (Frozen: `{getattr(sys, 'frozen', False)}`)")
        lines.append(
            f"- **CAN**: `{interface}` / `{channel}` @ `{bitrate}` bps "
            f"(Connected: `{bus.connected}`, TX: `{bus.actual_tx_hz:.1f} Hz`)"
        )
        lines.append("")
        lines.append("### Joint States Snapshot")
        lines.append("| ID | Name | Model | Online | Active | Mode | Pos (rad) | Vel | Torque | Temp | VBUS | Fault | Detail(T21) |")
        lines.append("| :-: | :-: | :-: | :-: | :-: | :-: | :-: | :-: | :-: | :-: | :-: | :-: | :-: |")
        with bus._state_lock:
            for mid in sorted(bus.states.keys()):
                st = bus.states[mid]
                cmd = bus.cmds[mid]
                lines.append(
                    f"| {mid} | {st.name} | {st.model} | {st.online} | {cmd.active} | {st.mode} | "
                    f"{st.pos:+.4f} | {st.vel:+.2f} | {st.torque:+.2f} | {st.temp:.1f}C | "
                    f"{st.vbus:.1f}V | {fault_text(st.fault_bits)} (0x{st.fault_bits:02X}) | "
                    f"F=0x{st.fault_detail:08X} W=0x{st.warn_detail:08X} |"
                )
        if exceptions:
            lines.append("")
            lines.append("### Captured Exceptions")
            lines.append("```text")
            lines.extend(exceptions[-10:])
            lines.append("```")
        if logs:
            lines.append("")
            lines.append("<details><summary>Recent Console Logs</summary>")
            lines.append("")
            lines.append("```text")
            lines.extend(logs[-120:])
            lines.append("```")
            lines.append("</details>")
        return "\n".join(lines) + "\n"

    lines.append("=" * 72)
    lines.append("RS Studio Diagnostic & Error Report")
    lines.append("=" * 72)
    lines.append(f"Time      : {ts}")
    lines.append(f"OS        : {platform.platform()} ({sys.platform})")
    lines.append(f"Python    : {sys.version.split()[0]} (Frozen={getattr(sys, 'frozen', False)})")
    lines.append(
        f"CAN       : {interface} / {channel} @ {bitrate} bps | "
        f"connected={bus.connected} | tx_hz={bus.actual_tx_hz:.1f}"
    )
    lines.append("")
    lines.append("--- User Description ---")
    lines.append(user_note.strip() or "(none)")
    lines.append("")
    lines.append("--- Joint States Snapshot ---")
    with bus._state_lock:
        for mid in sorted(bus.states.keys()):
            st = bus.states[mid]
            cmd = bus.cmds[mid]
            lines.append(
                f"ID={mid:<3} {st.name:<4} {st.model:<4} online={int(st.online)} active={int(cmd.active)} "
                f"mode={st.mode} pos={st.pos:+.4f} vel={st.vel:+.2f} tq={st.torque:+.2f} "
                f"kp={cmd.kp:.1f} kd={cmd.kd:.2f} temp={st.temp:.1f}C vbus={st.vbus:.1f}V "
                f"fault={fault_text(st.fault_bits)}(0x{st.fault_bits:02X}) "
                f"t21=0x{st.fault_detail:08X}/0x{st.warn_detail:08X} uid={st.uid or '-'}"
            )
    if settings_snapshot:
        lines.append("")
        lines.append("--- Settings Snapshot ---")
        lines.append(json.dumps(settings_snapshot, ensure_ascii=False, indent=2))
    if exceptions:
        lines.append("")
        lines.append("--- Captured Exceptions ---")
        for exc_txt in exceptions[-10:]:
            lines.append(exc_txt)
    if logs:
        lines.append("")
        lines.append("--- Recent Console Logs ---")
        lines.extend(logs[-200:])
    lines.append("=" * 72)
    return "\n".join(lines) + "\n"
