"""RobStride 6 轴电机调试上位机（RS Studio）。

面向 6 轴无夹爪配置（默认 J1/J4/J5/J6=RS00，J2/J3=RS06，ID 1~6）：
  - 独立 100 Hz MIT 发送线程 + 多关节并发安全使能
  - 切换操控关节时其余关节保持使能与原地不动
  - 五档滑块行程 + ±1 圈 + 绝对位置输入（单次跳变上限 4π-0.5 rad）
  - 纯 Canvas 实时位置/速度/力矩曲线
  - 参数读写、设机械零位、保存 Flash、清故障、同号检测与改 CAN ID
"""

from __future__ import annotations

import argparse
import csv
import math
import pathlib
import sys
import threading
import time
import tkinter as tk
import traceback
from collections import deque
from datetime import datetime
from tkinter import filedialog, messagebox, ttk
from typing import Optional

from gravity_model import RebotRSGravityModel
from i18n import I18n, LANG_CODE_BY_LABEL, LANG_LABEL_BY_CODE, LANGUAGES
from rs_driver import (
    DEFAULT_TOPOLOGY,
    KNOWN_PARAMS,
    MAX_SINGLE_STEP_RAD,
    MODE_NAMES,
    MODELS,
    RUN_MODE_NAMES,
    AppSettingsStore,
    HoldReport,
    JointRepeatability,
    PoseStore,
    RecordedPose,
    RsBus,
    build_diagnostic_report,
    clamp,
    compute_repeatability_stats,
    fault_text,
    setup_pcan_dll,
)

APP_TITLE = "RS Studio — 6 轴灵足电机调试上位机 (2×RS06 + 4×RS00)"

SLIDER_RANGES: list[tuple[str, float]] = [
    ("±0.5 rad (±29°)", 0.5),
    ("±1.0 rad (±57°)", 1.0),
    ("±π rad (±180°)", math.pi),
    ("±2π rad (±360°)", 2.0 * math.pi),
    ("±4π rad (±720°)", 4.0 * math.pi),
]


def _app_base_dir() -> pathlib.Path:
    if getattr(sys, "frozen", False):
        return pathlib.Path(sys.executable).resolve().parent
    return pathlib.Path(__file__).resolve().parent


class RsStudioApp:
    def __init__(self, root: tk.Tk, bus: Optional[RsBus] = None) -> None:
        self.root = root
        self._base_dir = _app_base_dir()
        self.settings = AppSettingsStore(self._base_dir / "settings.json")
        self.i18n = I18n(str(self.settings.get("language", "zh")))
        self._i18n_widgets: list[tuple[tk.Widget, str]] = []

        self.root.title(self.i18n.t("app_title"))
        try:
            self.root.geometry(str(self.settings.get("window_geometry", "1280x820")))
        except Exception:
            self.root.geometry("1280x820")
        self.root.minsize(1120, 720)

        self._alive = True
        self._after_id: Optional[str] = None
        self._syncing_ui = False
        self._dragging_slider = False
        self._busy = False
        self._homing = False
        self._seq_stop = threading.Event()
        self._selected_id: int = 1
        self._plot_paused = False
        try:
            self._plot_window_sec = float(self.settings.get("plot_window", "10"))
        except ValueError:
            self._plot_window_sec = 10.0
        self._last_ui_refresh = 0.0
        self._last_plot_refresh = 0.0

        cfg_path = self._base_dir / "joints.json"
        self.bus = bus or RsBus(config_path=cfg_path, log_cb=self.log)

        # 动作记忆与重复定位精度状态（从磁盘恢复）
        self.pose_store = PoseStore(self._base_dir / "poses.json")
        self.poses: list[RecordedPose] = self.pose_store.load()
        raw_a = self.settings.get("rep_point_a", {})
        raw_b = self.settings.get("rep_point_b", {})
        self._rep_point_a: dict[int, float] = (
            {int(k): float(v) for k, v in raw_a.items()}
            if isinstance(raw_a, dict) and raw_a
            else {mid: 0.0 for mid in sorted(DEFAULT_TOPOLOGY)}
        )
        self._rep_point_b: dict[int, float] = (
            {int(k): float(v) for k, v in raw_b.items()}
            if isinstance(raw_b, dict) and raw_b
            else {}
        )
        self._rep_rounds: list[dict[int, float]] = []
        self._rep_stats: dict[int, JointRepeatability] = {}
        self._rep_meta: dict[str, str] = {}

        # 重力补偿状态（纯标准库解析 ReBot_Arm_RS 动力学链）
        self._gc_model = RebotRSGravityModel(payload_mass=0.0, payload_com_link6=(0.0, 0.0, 0.08))
        self._gc_running = False
        self._gc_stop = threading.Event()
        self._gc_thread: Optional[threading.Thread] = None
        self._gc_last_tau: list[float] = [0.0] * 6
        self._gc_lock_state: str = "IDLE"
        self._gc_saved_gains: dict[int, tuple[float, float]] = {}
        self._gc_error_msg: Optional[str] = None
        self._gc_ui_reset_needed: bool = False
        self._gc_params: tuple[str, float, float, float, float, float, float] = (
            "velocity_lock", 8.0, 1.0, 1.0, 0.0, 0.08, 0.6
        )

        # 错误报告与日志/异常缓存
        self._log_buffer: deque[str] = deque(maxlen=400)
        self._recent_exceptions: deque[str] = deque(maxlen=20)
        self._install_exception_hooks()

        self._build_styles()
        self._build_layout()
        self._apply_language()
        self._refresh_joint_tree()
        self._select_joint(1)

        self.root.protocol("WM_DELETE_WINDOW", self.on_close)
        self.log("RS Studio ready. Settings & per-joint parameters loaded.")
        self._schedule_tick()

    def _reg(self, widget: tk.Widget, key: str) -> tk.Widget:
        """注册需要随语言实时刷新的控件。"""
        self._i18n_widgets.append((widget, key))
        return widget

    # ------------------------------------------------------------------
    # 样式与界面构建
    # ------------------------------------------------------------------

    def _build_styles(self) -> None:
        style = ttk.Style(self.root)
        try:
            style.theme_use("vista" if sys.platform == "win32" else "clam")
        except tk.TclError:
            pass
        style.configure("Treeview", rowheight=26, font=("Microsoft YaHei UI", 9))
        style.configure("Treeview.Heading", font=("Microsoft YaHei UI", 9, "bold"))
        style.configure("TLabelframe.Label", font=("Microsoft YaHei UI", 9, "bold"))

    def _build_layout(self) -> None:
        # 1) 顶部连接与全局控制栏
        top = tk.Frame(self.root, bg="#1e242b", padx=10, pady=8)
        top.pack(fill=tk.X)

        def _lbl(parent, key):
            w = tk.Label(parent, text=self.i18n.t(key), bg="#1e242b", fg="#dce3ea", font=("Microsoft YaHei UI", 9))
            return self._reg(w, key)

        _lbl(top, "iface").pack(side=tk.LEFT, padx=(0, 3))
        self.v_iface = tk.StringVar(value=str(self.settings.get("interface", "pcan" if sys.platform == "win32" else "socketcan")))
        ttk.Combobox(top, textvariable=self.v_iface, values=["socketcan", "pcan", "gs_usb"], width=9, state="readonly").pack(
            side=tk.LEFT, padx=(0, 6)
        )

        _lbl(top, "channel").pack(side=tk.LEFT, padx=(0, 3))
        self.v_chan = tk.StringVar(value=str(self.settings.get("channel", "PCAN_USBBUS1")))
        ttk.Entry(top, textvariable=self.v_chan, width=13).pack(side=tk.LEFT, padx=(0, 6))

        _lbl(top, "baud").pack(side=tk.LEFT, padx=(0, 3))
        self.v_baud = tk.StringVar(value=str(self.settings.get("bitrate", "1000000")))
        ttk.Combobox(top, textvariable=self.v_baud, values=["1000000", "500000"], width=8).pack(
            side=tk.LEFT, padx=(0, 8)
        )

        self.btn_conn = tk.Button(
            top, text=self.i18n.t("btn_connect"), command=self.on_toggle_connect,
            bg="#2b7de9", fg="white", relief=tk.FLAT, padx=10, pady=4,
            font=("Microsoft YaHei UI", 9, "bold"), cursor="hand2"
        )
        self.btn_conn.pack(side=tk.LEFT, padx=3)

        self.btn_scan = self._reg(tk.Button(
            top, text=self.i18n.t("btn_scan"), command=self.on_scan,
            bg="#3b444f", fg="white", relief=tk.FLAT, padx=9, pady=4,
            font=("Microsoft YaHei UI", 9), cursor="hand2"
        ), "btn_scan")
        self.btn_scan.pack(side=tk.LEFT, padx=3)

        tk.Frame(top, width=10, bg="#1e242b").pack(side=tk.LEFT)

        self.btn_start_all = self._reg(tk.Button(
            top, text=self.i18n.t("btn_start_all"), command=self.on_start_all,
            bg="#238636", fg="white", relief=tk.FLAT, padx=10, pady=4,
            font=("Microsoft YaHei UI", 9, "bold"), cursor="hand2"
        ), "btn_start_all")
        self.btn_start_all.pack(side=tk.LEFT, padx=3)

        self.btn_home_all = tk.Button(
            top, text=self.i18n.t("btn_home_all"), command=self.on_home_all_or_cancel,
            bg="#1f6feb", fg="white", relief=tk.FLAT, padx=10, pady=4,
            font=("Microsoft YaHei UI", 9, "bold"), cursor="hand2"
        )
        self.btn_home_all.pack(side=tk.LEFT, padx=3)

        self.btn_estop = self._reg(tk.Button(
            top, text=self.i18n.t("btn_estop"), command=self.on_stop_all,
            bg="#d93025", fg="white", relief=tk.FLAT, padx=12, pady=4,
            font=("Microsoft YaHei UI", 9, "bold"), cursor="hand2"
        ), "btn_estop")
        self.btn_estop.pack(side=tk.LEFT, padx=4)

        # 右侧：语言选择 + 状态
        self.v_lang = tk.StringVar(value=LANG_LABEL_BY_CODE.get(self.i18n.lang, "中文"))
        cb_lang = ttk.Combobox(
            top, textvariable=self.v_lang,
            values=[lbl for _, lbl in LANGUAGES], width=8, state="readonly",
        )
        cb_lang.pack(side=tk.RIGHT, padx=(4, 2))
        cb_lang.bind("<<ComboboxSelected>>", self.on_language_changed)
        _lbl(top, "lang").pack(side=tk.RIGHT, padx=(8, 2))

        self.lbl_status = tk.Label(
            top, text=self.i18n.t("status_disconnected"), bg="#1e242b", fg="#9aa7b4",
            font=("Consolas", 9)
        )
        self.lbl_status.pack(side=tk.RIGHT, padx=4)

        # 2) 中间主分割区（左：6 轴总览，右：功能 Tab）
        body = ttk.PanedWindow(self.root, orient=tk.HORIZONTAL)
        body.pack(fill=tk.BOTH, expand=True, padx=8, pady=(6, 4))

        left = self._reg(ttk.LabelFrame(body, text=self.i18n.t("frame_joints"), padding=6), "frame_joints")
        body.add(left, weight=42)
        self._build_joint_table(left)

        right = ttk.Frame(body)
        body.add(right, weight=58)
        self.nb = ttk.Notebook(right)
        self.nb.pack(fill=tk.BOTH, expand=True)

        tab_mit = ttk.Frame(self.nb, padding=8)
        tab_pose = ttk.Frame(self.nb, padding=8)
        tab_rep = ttk.Frame(self.nb, padding=8)
        tab_plot = ttk.Frame(self.nb, padding=8)
        tab_param = ttk.Frame(self.nb, padding=8)
        tab_id = ttk.Frame(self.nb, padding=8)
        tab_gravity = ttk.Frame(self.nb, padding=8)

        self.nb.add(tab_mit, text=self.i18n.t("tab_mit"))
        self.nb.add(tab_pose, text=self.i18n.t("tab_pose"))
        self.nb.add(tab_rep, text=self.i18n.t("tab_rep"))
        self.nb.add(tab_plot, text=self.i18n.t("tab_plot"))
        self.nb.add(tab_param, text=self.i18n.t("tab_param"))
        self.nb.add(tab_id, text=self.i18n.t("tab_id"))
        self.nb.add(tab_gravity, text=self.i18n.t("tab_gravity"))

        self._build_tab_mit(tab_mit)
        self._build_tab_pose(tab_pose)
        self._build_tab_repeatability(tab_rep)
        self._build_tab_plot(tab_plot)
        self._build_tab_param(tab_param)
        self._build_tab_id(tab_id)
        self._build_tab_gravity(tab_gravity)

        # 3) 底部运行日志区
        log_frame = self._reg(ttk.LabelFrame(self.root, text=self.i18n.t("frame_log"), padding=4), "frame_log")
        log_frame.pack(fill=tk.X, padx=8, pady=(0, 8))

        log_bar = ttk.Frame(log_frame)
        log_bar.pack(fill=tk.X)
        self._reg(ttk.Button(log_bar, text=self.i18n.t("btn_clear_log"), command=self.on_clear_log, width=10), "btn_clear_log").pack(side=tk.RIGHT)
        self._reg(tk.Button(
            log_bar, text=self.i18n.t("btn_report_bug"), command=self.on_report_error,
            bg="#9a6700", fg="white", relief=tk.FLAT, padx=10, pady=2,
            font=("Microsoft YaHei UI", 8, "bold"), cursor="hand2"
        ), "btn_report_bug").pack(side=tk.RIGHT, padx=(0, 6))

        self.txt_log = tk.Text(
            log_frame, height=7, state=tk.DISABLED, wrap=tk.WORD,
            font=("Consolas", 9), bg="#12161b", fg="#d7e0ea", insertbackground="white"
        )
        scroll = ttk.Scrollbar(log_frame, command=self.txt_log.yview)
        self.txt_log.configure(yscrollcommand=scroll.set)
        self.txt_log.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        scroll.pack(side=tk.RIGHT, fill=tk.Y)

    def _build_joint_table(self, parent: ttk.Frame) -> None:
        cols = ("id", "name", "model", "state", "pos", "vel", "tq", "temp", "vbus", "fault", "uid")
        self.tree = ttk.Treeview(parent, columns=cols, show="headings", selectmode="browse")
        headers = [
            ("id", "ID", 36),
            ("name", "关节", 44),
            ("model", "型号", 52),
            ("state", "状态", 74),
            ("pos", "角度(rad/°)", 112),
            ("vel", "速度", 58),
            ("tq", "力矩", 58),
            ("temp", "温度", 50),
            ("vbus", "电压", 54),
            ("fault", "故障", 66),
            ("uid", "UID", 118),
        ]
        for cid, text, w in headers:
            self.tree.heading(cid, text=text)
            self.tree.column(cid, width=w, anchor=tk.CENTER, stretch=(cid == "uid"))

        ysb = ttk.Scrollbar(parent, orient=tk.VERTICAL, command=self.tree.yview)
        xsb = ttk.Scrollbar(parent, orient=tk.HORIZONTAL, command=self.tree.xview)
        self.tree.configure(yscrollcommand=ysb.set, xscrollcommand=xsb.set)
        self.tree.pack(side=tk.TOP, fill=tk.BOTH, expand=True)
        xsb.pack(side=tk.BOTTOM, fill=tk.X)
        ysb.place(relx=1.0, rely=0.0, relheight=0.94, anchor="ne")

        self.tree.tag_configure("active", background="#e6f4ea")
        self.tree.tag_configure("fault", background="#fce8e6")
        self.tree.tag_configure("offline", foreground="#888888")

        self.tree.bind("<<TreeviewSelect>>", self.on_tree_select)

    def _build_tab_mit(self, parent: ttk.Frame) -> None:
        # 顶部：当前选中关节标题 + 型号 + 单轴启停
        hdr = ttk.Frame(parent)
        hdr.pack(fill=tk.X, pady=(0, 8))

        self.lbl_sel = ttk.Label(hdr, text="", font=("Microsoft YaHei UI", 11, "bold"))
        self.lbl_sel.pack(side=tk.LEFT)

        self._reg(ttk.Label(hdr, text=""), "model_label").pack(side=tk.LEFT, padx=(16, 4))
        self.v_model = tk.StringVar(value="RS00")
        cb_model = ttk.Combobox(hdr, textvariable=self.v_model, values=list(MODELS.keys()), width=7, state="readonly")
        cb_model.pack(side=tk.LEFT)
        cb_model.bind("<<ComboboxSelected>>", self.on_model_changed)

        self.btn_run_one = self._reg(tk.Button(
            hdr, text="", command=self.on_start_selected,
            bg="#238636", fg="white", relief=tk.FLAT, padx=10, pady=3,
            font=("Microsoft YaHei UI", 9, "bold"), cursor="hand2"
        ), "btn_start_one")
        self.btn_run_one.pack(side=tk.RIGHT, padx=4)

        self.btn_stop_one = self._reg(tk.Button(
            hdr, text="", command=self.on_stop_selected,
            bg="#b06000", fg="white", relief=tk.FLAT, padx=10, pady=3,
            font=("Microsoft YaHei UI", 9, "bold"), cursor="hand2"
        ), "btn_stop_one")
        self.btn_stop_one.pack(side=tk.RIGHT, padx=4)

        self._reg(ttk.Button(hdr, text="", command=self.on_clear_fault_selected, width=10), "btn_clear_fault").pack(side=tk.RIGHT, padx=4)

        # 位置实时读数条
        info = self._reg(ttk.LabelFrame(parent, text="", padding=8), "frame_pos_target")
        info.pack(fill=tk.X, pady=(0, 8))

        self.lbl_pos_read = ttk.Label(info, text="", font=("Consolas", 9))
        self.lbl_pos_read.pack(anchor=tk.W)

        # 滑块行程与滑块本体
        rng_row = ttk.Frame(info)
        rng_row.pack(fill=tk.X, pady=(8, 4))
        self._reg(ttk.Label(rng_row, text=""), "slider_range").pack(side=tk.LEFT)
        saved_rng = int(self.settings.get("slider_range_idx", 2))
        saved_rng = max(0, min(len(SLIDER_RANGES) - 1, saved_rng))
        self.v_range_idx = tk.IntVar(value=saved_rng)
        for idx, (label, _) in enumerate(SLIDER_RANGES):
            ttk.Radiobutton(
                rng_row, text=label, value=idx, variable=self.v_range_idx,
                command=self.on_range_changed,
            ).pack(side=tk.LEFT, padx=4)

        _, init_r = SLIDER_RANGES[saved_rng]
        self.v_off = tk.DoubleVar(value=0.0)
        self.scale_off = ttk.Scale(
            info, from_=-init_r, to=init_r, variable=self.v_off,
            command=self.on_slider_move,
        )
        self.scale_off.pack(fill=tk.X, pady=6)
        self.scale_off.bind("<ButtonPress-1>", self._on_slider_press)
        self.scale_off.bind("<B1-Motion>", self._on_slider_motion)
        self.scale_off.bind("<ButtonRelease-1>", self._on_slider_release)
        self.scale_off.bind("<ButtonPress-2>", lambda _e: "break")
        self.scale_off.bind("<ButtonPress-3>", lambda _e: "break")

        # 快捷步进按钮
        step_row = ttk.Frame(info)
        step_row.pack(fill=tk.X, pady=4)
        for text, delta, rkey in [
            ("-1 圈", -2.0 * math.pi, "btn_minus_turn"),
            ("-45°", -math.pi / 4.0, None),
            ("-15°", -math.pi / 12.0, None),
            ("-5°", -math.radians(5.0), None),
            ("归基准 (0)", None, "btn_reset_off"),
            ("+5°", math.radians(5.0), None),
            ("+15°", math.pi / 12.0, None),
            ("+45°", math.pi / 4.0, None),
            ("+1 圈", 2.0 * math.pi, "btn_plus_turn"),
        ]:
            if delta is None:
                b = ttk.Button(step_row, text=text, command=self.on_reset_offset, width=10)
            else:
                b = ttk.Button(step_row, text=text, width=7, command=lambda d=delta: self.on_step_delta(d))
            if rkey:
                self._reg(b, rkey)
            b.pack(side=tk.LEFT, padx=2)

        # 绝对位置输入
        abs_row = ttk.Frame(info)
        abs_row.pack(fill=tk.X, pady=(8, 0))
        self._reg(ttk.Label(abs_row, text=""), "abs_rad").pack(side=tk.LEFT)
        self.v_abs_rad = tk.StringVar(value="0.000")
        ttk.Entry(abs_row, textvariable=self.v_abs_rad, width=12).pack(side=tk.LEFT, padx=4)
        self._reg(ttk.Button(abs_row, text="", command=self.on_goto_abs_rad, width=10), "btn_goto_rad").pack(side=tk.LEFT, padx=4)

        self._reg(ttk.Label(abs_row, text=""), "abs_deg").pack(side=tk.LEFT, padx=(12, 0))
        self.v_abs_deg = tk.StringVar(value="0.0")
        ttk.Entry(abs_row, textvariable=self.v_abs_deg, width=10).pack(side=tk.LEFT, padx=4)
        self._reg(ttk.Button(abs_row, text="", command=self.on_goto_abs_deg, width=10), "btn_goto_deg").pack(side=tk.LEFT, padx=4)

        # 缓慢回零与机械零位标定行
        home_row = ttk.Frame(info)
        home_row.pack(fill=tk.X, pady=(8, 0))
        self._reg(ttk.Label(home_row, text=""), "home_vel").pack(side=tk.LEFT)
        self.v_home_vel = tk.StringVar(value=str(self.settings.get("home_vel", "0.35")))
        ttk.Entry(home_row, textvariable=self.v_home_vel, width=7).pack(side=tk.LEFT, padx=4)
        self._reg(ttk.Button(home_row, text="", command=self.on_home_selected, width=18), "btn_home_one").pack(
            side=tk.LEFT, padx=4
        )
        self._reg(ttk.Button(home_row, text="", command=self.on_set_zero, width=17), "btn_set_zero_one").pack(
            side=tk.LEFT, padx=4
        )
        self._reg(ttk.Button(home_row, text="", command=self.on_set_zero_all, width=15), "btn_set_zero_all").pack(
            side=tk.LEFT, padx=4
        )

        # MIT 阻抗参数（Kp / Kd / Vel / Torque）
        imp = self._reg(ttk.LabelFrame(parent, text="", padding=8), "frame_imp")
        imp.pack(fill=tk.X, pady=(0, 8))

        self.v_kp = tk.StringVar(value="25.0")
        self.v_kd = tk.StringVar(value="1.5")
        self.v_vel = tk.StringVar(value="0.0")
        self.v_tq = tk.StringVar(value="0.0")

        grid = ttk.Frame(imp)
        grid.pack(fill=tk.X)
        fields = [
            ("kp_lbl", self.v_kp, 0),
            ("kd_lbl", self.v_kd, 1),
            ("vel_ff_lbl", self.v_vel, 2),
            ("tq_ff_lbl", self.v_tq, 3),
        ]
        for key, var, col in fields:
            self._reg(ttk.Label(grid, text=""), key).grid(row=0, column=col * 2, sticky=tk.W, padx=(6 if col else 0, 3))
            ttk.Entry(grid, textvariable=var, width=9).grid(row=0, column=col * 2 + 1, sticky=tk.W, padx=(0, 8))

        self._reg(ttk.Button(grid, text="", command=self.on_apply_mit_params, width=12), "btn_apply_mit").grid(row=0, column=8, padx=4)

        self.lbl_limits = ttk.Label(imp, text="", foreground="#555555")
        self.lbl_limits.pack(anchor=tk.W, pady=(6, 0))

        # 安全提示
        tip = self._reg(ttk.Label(parent, text="", foreground="#445566", wraplength=680), "mit_tip")
        tip.pack(anchor=tk.W, pady=4)

    def _build_tab_pose(self, parent: ttk.Frame) -> None:
        # 1) 录入参数行
        rec = self._reg(ttk.LabelFrame(parent, text="", padding=8), "frame_pose_rec")
        rec.pack(fill=tk.X, pady=(0, 6))

        r1 = ttk.Frame(rec)
        r1.pack(fill=tk.X)
        self._reg(ttk.Label(r1, text=""), "pose_name").pack(side=tk.LEFT)
        self.v_pose_name = tk.StringVar(value=f"P{len(self.poses) + 1}")
        ttk.Entry(r1, textvariable=self.v_pose_name, width=12).pack(side=tk.LEFT, padx=(4, 10))

        self._reg(ttk.Label(r1, text=""), "pose_dwell").pack(side=tk.LEFT)
        self.v_pose_dwell = tk.StringVar(value=str(self.settings.get("pose_dwell", "0.5")))
        ttk.Entry(r1, textvariable=self.v_pose_dwell, width=6).pack(side=tk.LEFT, padx=(4, 10))

        self._reg(ttk.Label(r1, text=""), "pose_vel").pack(side=tk.LEFT)
        self.v_pose_vel = tk.StringVar(value=str(self.settings.get("pose_vel", "0.40")))
        ttk.Entry(r1, textvariable=self.v_pose_vel, width=6).pack(side=tk.LEFT, padx=(4, 10))

        self._reg(tk.Button(
            r1, text="", command=self.on_pose_record,
            bg="#238636", fg="white", relief=tk.FLAT, padx=10, pady=3,
            font=("Microsoft YaHei UI", 9, "bold"), cursor="hand2"
        ), "btn_pose_record").pack(side=tk.LEFT, padx=4)

        r2 = ttk.Frame(rec)
        r2.pack(fill=tk.X, pady=(6, 0))
        self._reg(ttk.Button(r2, text="", command=self.on_pose_update, width=16), "btn_pose_update").pack(side=tk.LEFT, padx=2)
        self._reg(ttk.Button(r2, text="", command=lambda: self.on_pose_move_order(-1), width=6), "btn_move_up").pack(side=tk.LEFT, padx=2)
        self._reg(ttk.Button(r2, text="", command=lambda: self.on_pose_move_order(1), width=6), "btn_move_down").pack(side=tk.LEFT, padx=2)
        self._reg(ttk.Button(r2, text="", command=self.on_pose_delete, width=9), "btn_delete").pack(side=tk.LEFT, padx=2)
        self._reg(ttk.Button(r2, text="", command=self.on_pose_clear, width=9), "btn_clear_all").pack(side=tk.LEFT, padx=2)
        self._reg(ttk.Button(r2, text="", command=self.on_pose_export, width=11), "btn_export_json").pack(side=tk.RIGHT, padx=2)
        self._reg(ttk.Button(r2, text="", command=self.on_pose_import, width=11), "btn_import_json").pack(side=tk.RIGHT, padx=2)

        # 2) 已记忆姿态列表
        cols = ("idx", "name", "dwell", "vel", "angles")
        self.pose_tree = ttk.Treeview(parent, columns=cols, show="headings", height=11, selectmode="browse")
        for cid, w in [("idx", 32), ("name", 92), ("dwell", 58), ("vel", 54), ("angles", 360)]:
            self.pose_tree.column(cid, width=w, anchor=tk.W if cid == "angles" else tk.CENTER, stretch=(cid == "angles"))
        self.pose_tree.pack(fill=tk.BOTH, expand=True, pady=(0, 6))
        self._refresh_pose_tree()

        # 3) 回放控制栏
        play = self._reg(ttk.LabelFrame(parent, text="", padding=8), "frame_pose_play")
        play.pack(fill=tk.X)

        self._reg(ttk.Label(play, text=""), "pose_loops").pack(side=tk.LEFT)
        self.v_pose_loops = tk.StringVar(value=str(self.settings.get("pose_loops", "1")))
        ttk.Entry(play, textvariable=self.v_pose_loops, width=6).pack(side=tk.LEFT, padx=(4, 10))

        self._reg(ttk.Button(play, text="", command=self.on_pose_goto_selected, width=16), "btn_pose_goto").pack(side=tk.LEFT, padx=4)

        self.btn_pose_play = self._reg(tk.Button(
            play, text="", command=self.on_pose_play_all,
            bg="#1f6feb", fg="white", relief=tk.FLAT, padx=12, pady=3,
            font=("Microsoft YaHei UI", 9, "bold"), cursor="hand2"
        ), "btn_pose_play")
        self.btn_pose_play.pack(side=tk.LEFT, padx=4)

        self._reg(tk.Button(
            play, text="", command=self.on_stop_sequence,
            bg="#b06000", fg="white", relief=tk.FLAT, padx=10, pady=3,
            font=("Microsoft YaHei UI", 9, "bold"), cursor="hand2"
        ), "btn_pose_stop").pack(side=tk.LEFT, padx=4)

        self.lbl_pose_status = ttk.Label(play, text=self.i18n.t("pose_ready"), foreground="#445566")
        self.lbl_pose_status.pack(side=tk.RIGHT, padx=4)

    def _build_tab_repeatability(self, parent: ttk.Frame) -> None:
        # 1) A/B 测试点设置
        pts = self._reg(ttk.LabelFrame(parent, text="", padding=8), "frame_rep_pts")
        pts.pack(fill=tk.X, pady=(0, 6))

        ra = ttk.Frame(pts)
        ra.pack(fill=tk.X, pady=2)
        self._reg(ttk.Label(ra, text="", font=("Microsoft YaHei UI", 9, "bold")), "rep_pt_a").pack(side=tk.LEFT)
        self.lbl_rep_a = ttk.Label(ra, text=self._format_pose_brief(self._rep_point_a), font=("Consolas", 8))
        self.lbl_rep_a.pack(side=tk.LEFT, padx=6)
        self._reg(ttk.Button(ra, text="", command=self.on_rep_set_a_zero, width=11), "btn_set_a_zero").pack(side=tk.RIGHT, padx=2)
        self._reg(ttk.Button(ra, text="", command=lambda: self.on_rep_from_pose("A"), width=15), "btn_from_pose").pack(side=tk.RIGHT, padx=2)
        self._reg(ttk.Button(ra, text="", command=lambda: self.on_rep_set_current("A"), width=12), "btn_cur_to_a").pack(side=tk.RIGHT, padx=2)

        rb = ttk.Frame(pts)
        rb.pack(fill=tk.X, pady=(4, 0))
        self._reg(ttk.Label(rb, text="", font=("Microsoft YaHei UI", 9, "bold")), "rep_pt_b").pack(side=tk.LEFT)
        b_text = self._format_pose_brief(self._rep_point_b) if self._rep_point_b else self.i18n.t("rep_b_unset")
        b_color = "#1e7e34" if self._rep_point_b else "#b06000"
        self.lbl_rep_b = ttk.Label(rb, text=b_text, font=("Consolas", 8), foreground=b_color)
        self.lbl_rep_b.pack(side=tk.LEFT, padx=6)
        self._reg(ttk.Button(rb, text="", command=lambda: self.on_rep_from_pose("B"), width=15), "btn_from_pose").pack(side=tk.RIGHT, padx=2)
        self._reg(ttk.Button(rb, text="", command=lambda: self.on_rep_set_current("B"), width=12), "btn_cur_to_b").pack(side=tk.RIGHT, padx=2)

        # 2) 测试参数与启动栏
        cfg = ttk.Frame(parent)
        cfg.pack(fill=tk.X, pady=(0, 6))

        self._reg(ttk.Label(cfg, text=""), "rep_n").pack(side=tk.LEFT)
        self.v_rep_n = tk.StringVar(value=str(self.settings.get("rep_n", "10")))
        ttk.Entry(cfg, textvariable=self.v_rep_n, width=5).pack(side=tk.LEFT, padx=(3, 8))

        self._reg(ttk.Label(cfg, text=""), "rep_vel").pack(side=tk.LEFT)
        self.v_rep_vel = tk.StringVar(value=str(self.settings.get("rep_vel", "0.50")))
        ttk.Entry(cfg, textvariable=self.v_rep_vel, width=6).pack(side=tk.LEFT, padx=(3, 8))

        self._reg(ttk.Label(cfg, text=""), "rep_settle").pack(side=tk.LEFT)
        self.v_rep_settle = tk.StringVar(value=str(self.settings.get("rep_settle", "0.8")))
        ttk.Entry(cfg, textvariable=self.v_rep_settle, width=5).pack(side=tk.LEFT, padx=(3, 10))

        self.btn_rep_start = self._reg(tk.Button(
            cfg, text="", command=self.on_rep_start,
            bg="#238636", fg="white", relief=tk.FLAT, padx=10, pady=3,
            font=("Microsoft YaHei UI", 9, "bold"), cursor="hand2"
        ), "btn_rep_start")
        self.btn_rep_start.pack(side=tk.LEFT, padx=3)

        self._reg(tk.Button(
            cfg, text="", command=self.on_stop_sequence,
            bg="#b06000", fg="white", relief=tk.FLAT, padx=10, pady=3,
            font=("Microsoft YaHei UI", 9, "bold"), cursor="hand2"
        ), "btn_rep_stop").pack(side=tk.LEFT, padx=3)

        self._reg(ttk.Button(cfg, text="", command=self.on_rep_export_csv, width=15), "btn_rep_csv").pack(side=tk.RIGHT, padx=2)

        self.lbl_rep_prog = ttk.Label(parent, text=self.i18n.t("rep_prog_idle"), font=("Microsoft YaHei UI", 9, "bold"), foreground="#1f6feb")
        self.lbl_rep_prog.pack(anchor=tk.W, pady=(0, 4))

        # 3) 重复定位精度实时统计表
        cols = ("joint", "tgt", "mean", "bias", "span_deg", "rep_pm", "std_deg", "s3_deg", "span_rad")
        self.rep_tree = ttk.Treeview(parent, columns=cols, show="headings", height=10)
        for cid, w in [
            ("joint", 56), ("tgt", 70), ("mean", 82), ("bias", 88),
            ("span_deg", 68), ("rep_pm", 90), ("std_deg", 76), ("s3_deg", 68), ("span_rad", 76),
        ]:
            self.rep_tree.column(cid, width=w, anchor=tk.CENTER)
        self.rep_tree.pack(fill=tk.BOTH, expand=True)

        self._reg(ttk.Label(parent, text="", foreground="#445566", wraplength=680), "rep_tip").pack(anchor=tk.W, pady=(4, 0))

    def _build_tab_plot(self, parent: ttk.Frame) -> None:
        bar = ttk.Frame(parent)
        bar.pack(fill=tk.X, pady=(0, 6))
        self.lbl_plot_title = ttk.Label(bar, text="", font=("Microsoft YaHei UI", 10, "bold"))
        self.lbl_plot_title.pack(side=tk.LEFT)

        self.btn_pause_plot = ttk.Button(bar, text="", command=self.on_toggle_plot_pause, width=10)
        self.btn_pause_plot.pack(side=tk.RIGHT, padx=4)
        self._reg(ttk.Button(bar, text="", command=self.on_clear_plot, width=10), "btn_plot_clear").pack(side=tk.RIGHT, padx=4)

        self._reg(ttk.Label(bar, text=""), "plot_win").pack(side=tk.RIGHT, padx=(8, 2))
        self.v_plot_win = tk.StringVar(value=str(self.settings.get("plot_window", "10")))
        cb_w = ttk.Combobox(bar, textvariable=self.v_plot_win, values=["5", "10", "20", "30"], width=5, state="readonly")
        cb_w.pack(side=tk.RIGHT)
        cb_w.bind("<<ComboboxSelected>>", lambda _e: self._update_plot_window())

        self.canvas_plot = tk.Canvas(parent, bg="#0f141a", highlightthickness=1, highlightbackground="#303841")
        self.canvas_plot.pack(fill=tk.BOTH, expand=True)

    def _build_tab_param(self, parent: ttk.Frame) -> None:
        bar = ttk.Frame(parent)
        bar.pack(fill=tk.X, pady=(0, 6))
        self._reg(ttk.Button(bar, text="", command=self.on_refresh_params), "btn_param_refresh").pack(side=tk.LEFT, padx=(0, 8))
        self._reg(ttk.Button(bar, text="", command=self.on_set_zero), "btn_set_zero_one").pack(side=tk.LEFT, padx=4)
        self._reg(ttk.Button(bar, text="", command=self.on_save_flash), "btn_save_flash").pack(side=tk.LEFT, padx=4)

        cols = ("idx", "name", "desc", "val", "rw")
        self.param_tree = ttk.Treeview(parent, columns=cols, show="headings", height=13)
        for cid, w in [("idx", 72), ("name", 110), ("desc", 230), ("val", 105), ("rw", 58)]:
            self.param_tree.column(cid, width=w, anchor=tk.W if cid == "desc" else tk.CENTER)
        self.param_tree.pack(fill=tk.BOTH, expand=True, pady=(0, 8))
        for idx, name, desc, _ptype, writable in KNOWN_PARAMS:
            self.param_tree.insert("", tk.END, iid=f"0x{idx:04X}", values=(f"0x{idx:04X}", name, desc, "-", "R/W" if writable else "RO"))
        self.param_tree.bind("<<TreeviewSelect>>", self.on_param_tree_select)

        edit = self._reg(ttk.LabelFrame(parent, text="", padding=8), "frame_param_rw")
        edit.pack(fill=tk.X)
        self._reg(ttk.Label(edit, text=""), "p_idx").pack(side=tk.LEFT)
        self.v_pidx = tk.StringVar(value="0x7019")
        ttk.Entry(edit, textvariable=self.v_pidx, width=10).pack(side=tk.LEFT, padx=4)
        self._reg(ttk.Label(edit, text=""), "p_val").pack(side=tk.LEFT, padx=(8, 0))
        self.v_pval = tk.StringVar(value="")
        ttk.Entry(edit, textvariable=self.v_pval, width=14).pack(side=tk.LEFT, padx=4)
        self._reg(ttk.Button(edit, text="", command=self.on_read_one_param, width=8), "btn_read").pack(side=tk.LEFT, padx=4)
        self._reg(ttk.Button(edit, text="", command=self.on_write_one_param, width=8), "btn_write").pack(side=tk.LEFT, padx=4)

    def _build_tab_id(self, parent: ttk.Frame) -> None:
        warn = self._reg(tk.Label(
            parent, text="", bg="#fff3cd", fg="#664d03", padx=10, pady=8, wraplength=640, justify=tk.LEFT,
            font=("Microsoft YaHei UI", 9, "bold"),
        ), "id_warn")
        warn.pack(fill=tk.X, pady=(0, 10))

        box = self._reg(ttk.LabelFrame(parent, text="", padding=12), "frame_id_box")
        box.pack(fill=tk.X)

        r1 = ttk.Frame(box)
        r1.pack(fill=tk.X, pady=4)
        self._reg(ttk.Label(r1, text=""), "id_cur").pack(side=tk.LEFT)
        self.v_id_old = tk.StringVar(value="1")
        ttk.Entry(r1, textvariable=self.v_id_old, width=8).pack(side=tk.LEFT, padx=6)
        self._reg(ttk.Button(r1, text="", command=self.on_probe_dupes), "btn_probe_uid").pack(side=tk.LEFT, padx=6)

        self.lbl_uid_res = ttk.Label(box, text=self.i18n.t("uid_init"), font=("Consolas", 9))
        self.lbl_uid_res.pack(anchor=tk.W, pady=6)

        r2 = ttk.Frame(box)
        r2.pack(fill=tk.X, pady=4)
        self._reg(ttk.Label(r2, text=""), "id_new").pack(side=tk.LEFT)
        self.v_id_new = tk.StringVar(value="1")
        ttk.Entry(r2, textvariable=self.v_id_new, width=8).pack(side=tk.LEFT, padx=6)

        self.v_id_confirm = tk.BooleanVar(value=False)
        self._reg(ttk.Checkbutton(box, text="", variable=self.v_id_confirm), "id_confirm").pack(anchor=tk.W, pady=8)

        self._reg(tk.Button(
            box, text="", command=self.on_write_new_id,
            bg="#d93025", fg="white", relief=tk.FLAT, padx=14, pady=5,
            font=("Microsoft YaHei UI", 9, "bold"), cursor="hand2"
        ), "btn_write_id").pack(anchor=tk.W)

    # ------------------------------------------------------------------
    # 日志与主定时器
    # ------------------------------------------------------------------

    @staticmethod
    def _sanitize_tk_text(text: str) -> str:
        """Strip/replace color-emoji codepoints that crash Linux Tk 8.6 / libXft."""
        repl = {
            "⛔": "[ESTOP]",
            "⏹": "[STOP]",
            "▶": "[RUN]",
            "⚠": "[WARN]",
            "✔": "[OK]",
            "✓": "[OK]",
            "✕": "[ERR]",
            "✖": "[ERR]",
            "❌": "[ERR]",
        }
        for k, v in repl.items():
            if k in text:
                text = text.replace(k, v)
        out = []
        for ch in text:
            cp = ord(ch)
            if cp > 0xFFFF or (0x2300 <= cp <= 0x27BF) or (0xFE00 <= cp <= 0xFE0F):
                continue
            out.append(ch)
        return "".join(out)

    def log(self, text: str) -> None:
        ts = datetime.now().strftime("%H:%M:%S")
        safe_text = self._sanitize_tk_text(str(text))
        clean = f"[{ts}] {safe_text}"
        self._log_buffer.append(clean)
        line = clean + "\n"

        def _append():
            if not self._alive:
                return
            self.txt_log.configure(state=tk.NORMAL)
            self.txt_log.insert(tk.END, line)
            self.txt_log.see(tk.END)
            self.txt_log.configure(state=tk.DISABLED)

        if threading.current_thread() is threading.main_thread():
            _append()
        else:
            try:
                self.root.after(0, _append)
            except Exception:
                pass

    def on_clear_log(self) -> None:
        self.txt_log.configure(state=tk.NORMAL)
        self.txt_log.delete("1.0", tk.END)
        self.txt_log.configure(state=tk.DISABLED)

    def _schedule_tick(self) -> None:
        if not self._alive:
            return
        self._after_id = self.root.after(5, self._tick)

    def _tick(self) -> None:
        if not self._alive:
            return
        try:
            if self.bus.connected and not self._busy:
                self.bus.pump()
            now = time.perf_counter()
            if now - self._last_ui_refresh >= 0.08:
                self._last_ui_refresh = now
                self._refresh_joint_tree()
                self._refresh_selected_readout()
                self._refresh_status_bar()
                self._refresh_gravity_readout()
            if not self._plot_paused and now - self._last_plot_refresh >= 0.12:
                self._last_plot_refresh = now
                if self.nb.index(self.nb.select()) == 3:
                    self._redraw_plot()
        except Exception as exc:
            self.log(f"定时刷新异常: {exc}")
        finally:
            self._schedule_tick()

    def _refresh_status_bar(self) -> None:
        if self.bus.connected:
            active_cnt = sum(1 for c in self.bus.cmds.values() if c.active)
            self.lbl_status.configure(
                text=self.i18n.t("status_connected", chan=self.v_chan.get(), active=active_cnt, hz=self.bus.actual_tx_hz),
                fg="#7ee787",
            )
        else:
            self.lbl_status.configure(text=self.i18n.t("status_disconnected"), fg="#9aa7b4")

    def on_language_changed(self, _event=None) -> None:
        code = LANG_CODE_BY_LABEL.get(self.v_lang.get(), "zh")
        self.i18n.set_lang(code)
        self.settings.set("language", code)
        self._apply_language()

    def _apply_language(self) -> None:
        t = self.i18n.t
        self.root.title(t("app_title"))
        for w, key in self._i18n_widgets:
            try:
                w.configure(text=t(key))
            except Exception:
                pass

        # 动态按钮文案
        self.btn_conn.configure(text=t("btn_disconnect") if self.bus.connected else t("btn_connect"))
        self.btn_home_all.configure(text=t("btn_cancel_home") if self._homing else t("btn_home_all"))
        self.btn_pause_plot.configure(text=t("btn_plot_resume") if self._plot_paused else t("btn_plot_pause"))

        # Notebook 标签页
        for idx, key in enumerate(["tab_mit", "tab_pose", "tab_rep", "tab_plot", "tab_param", "tab_id", "tab_gravity"]):
            self.nb.tab(idx, text=t(key))

        # Treeview 列头
        for cid, key in [
            ("id", "col_id"), ("name", "col_name"), ("model", "col_model"), ("state", "col_state"),
            ("pos", "col_pos"), ("vel", "col_vel"), ("tq", "col_tq"), ("temp", "col_temp"),
            ("vbus", "col_vbus"), ("fault", "col_fault"), ("uid", "col_uid"),
        ]:
            self.tree.heading(cid, text=t(key))

        for cid, key in [
            ("idx", "col_pose_idx"), ("name", "col_pose_name"),
            ("dwell", "col_pose_dwell"), ("vel", "col_pose_vel"), ("angles", "col_pose_angles"),
        ]:
            self.pose_tree.heading(cid, text=t(key))

        for cid, key in [
            ("joint", "col_rep_joint"), ("tgt", "col_rep_tgt"), ("mean", "col_rep_mean"),
            ("bias", "col_rep_bias"), ("span_deg", "col_rep_span"), ("rep_pm", "col_rep_pm"),
            ("std_deg", "col_rep_std"), ("s3_deg", "col_rep_3s"), ("span_rad", "col_rep_rad"),
        ]:
            self.rep_tree.heading(cid, text=t(key))

        for cid, key in [
            ("idx", "col_p_idx"), ("name", "col_p_name"),
            ("desc", "col_p_desc"), ("val", "col_p_val"), ("rw", "col_p_rw"),
        ]:
            self.param_tree.heading(cid, text=t(key))

        if not self._rep_point_b:
            self.lbl_rep_b.configure(text=t("rep_b_unset"))
        if not self._homing:
            self.lbl_pose_status.configure(text=t("pose_ready"))
            if not self._rep_stats:
                self.lbl_rep_prog.configure(text=t("rep_prog_idle"))
        if not self._gc_running and hasattr(self, "lbl_gc_state"):
            self.lbl_gc_state.configure(text=t("gc_state_idle"))

        self._refresh_status_bar()
        self._refresh_joint_tree()
        self._select_joint(self._selected_id)

    def _save_all_settings(self) -> None:
        """将当前所有界面参数、A/B 测试点及各关节 MIT 参数持久化到磁盘。"""
        try:
            geom = self.root.geometry()
        except Exception:
            geom = "1280x820"
        self.settings.update(
            {
                "language": self.i18n.lang,
                "interface": self.v_iface.get(),
                "channel": self.v_chan.get().strip(),
                "bitrate": self.v_baud.get().strip(),
                "slider_range_idx": int(self.v_range_idx.get()),
                "home_vel": self.v_home_vel.get().strip(),
                "plot_window": self.v_plot_win.get().strip(),
                "pose_dwell": self.v_pose_dwell.get().strip(),
                "pose_vel": self.v_pose_vel.get().strip(),
                "pose_loops": self.v_pose_loops.get().strip(),
                "rep_n": self.v_rep_n.get().strip(),
                "rep_vel": self.v_rep_vel.get().strip(),
                "rep_settle": self.v_rep_settle.get().strip(),
                "rep_point_a": {str(k): round(float(v), 6) for k, v in sorted(self._rep_point_a.items())},
                "rep_point_b": {str(k): round(float(v), 6) for k, v in sorted(self._rep_point_b.items())},
                "gc_mode": self.v_gc_mode.get().strip() if hasattr(self, "v_gc_mode") else "velocity_lock",
                "gc_kp": self.v_gc_kp.get().strip() if hasattr(self, "v_gc_kp") else "8.0",
                "gc_kd": self.v_gc_kd.get().strip() if hasattr(self, "v_gc_kd") else "1.0",
                "gc_scale": self.v_gc_scale.get().strip() if hasattr(self, "v_gc_scale") else "1.0",
                "gc_payload": self.v_gc_payload.get().strip() if hasattr(self, "v_gc_payload") else "0.0",
                "gc_payload_z": self.v_gc_payload_z.get().strip() if hasattr(self, "v_gc_payload_z") else "0.08",
                "gc_trans": self.v_gc_trans.get().strip() if hasattr(self, "v_gc_trans") else "0.6",
                "window_geometry": geom,
            },
            autosave=True,
        )
        # 同步保存全部关节的 MIT 参数到 joints.json
        for mid in list(self.bus.states.keys()):
            try:
                self.bus.save_joint_mit_params(mid)
            except Exception:
                pass

    # ------------------------------------------------------------------
    # 关节表格与切换（切换不失能）
    # ------------------------------------------------------------------

    def _refresh_joint_tree(self) -> None:
        mids = sorted(self.bus.states.keys())
        mid_strs = {str(m) for m in mids}
        existing = set(self.tree.get_children())
        for stale_iid in existing - mid_strs:
            self.tree.delete(stale_iid)
        existing &= mid_strs
        for mid in mids:
            st = self.bus.state(mid)
            cmd = self.bus.command(mid)
            iid = str(mid)

            if cmd.active:
                state_str = self.i18n.t("state_mit")
                tag = "active"
            elif st.online:
                state_str = MODE_NAMES.get(st.mode, self.i18n.t("state_online"))
                tag = ""
            else:
                state_str = self.i18n.t("state_offline")
                tag = "offline"

            if st.fault_bits != 0:
                tag = "fault"

            pos_str = f"{st.pos:+.3f} / {math.degrees(st.pos):+.1f}°"
            vals = (
                mid,
                st.name,
                st.model,
                state_str,
                pos_str,
                f"{st.vel:+.2f}",
                f"{st.torque:+.2f}",
                f"{st.temp:.1f}℃" if st.seen else "-",
                f"{st.vbus:.1f}V" if st.vbus > 0.1 else "-",
                self.i18n.fault_text(st.fault_bits) if st.online else "-",
                st.uid or "-",
            )
            tags = (tag,) if tag else ()
            if iid in existing:
                self.tree.item(iid, values=vals, tags=tags)
            else:
                self.tree.insert("", tk.END, iid=iid, values=vals, tags=tags)

    def on_tree_select(self, _event=None) -> None:
        sel = self.tree.selection()
        if not sel:
            return
        try:
            mid = int(sel[0])
        except ValueError:
            return
        if mid != self._selected_id:
            self._select_joint(mid)

    def _select_joint(self, mid: int) -> None:
        self._selected_id = mid
        st = self.bus.state(mid)
        cmd = self.bus.command(mid)
        spec = MODELS[st.model]

        self._syncing_ui = True
        try:
            self.lbl_sel.configure(text=self.i18n.t("cur_joint", name=st.name, mid=mid))
            self.lbl_plot_title.configure(text=self.i18n.t("plot_title", name=st.name, mid=mid, model=st.model))
            self.v_model.set(st.model)
            self.v_kp.set(f"{cmd.kp:.2f}")
            self.v_kd.set(f"{cmd.kd:.2f}")
            self.v_vel.set(f"{cmd.vel:.2f}")
            self.v_tq.set(f"{cmd.torque:.2f}")
            self.v_id_old.set(str(mid))
            self.lbl_limits.configure(
                text=self.i18n.t(
                    "limits_fmt",
                    name=spec.name, pos=spec.pos_max, vel=spec.vel_max,
                    tq=spec.tq_max, kp=spec.kp_max, kd=spec.kd_max,
                )
            )
            # 如果该关节偏移超出当前滑块范围，自动扩档以完整显示
            _, cur_rng = SLIDER_RANGES[self.v_range_idx.get()]
            if abs(cmd.off) > cur_rng:
                for i, (_, r) in enumerate(SLIDER_RANGES):
                    if abs(cmd.off) <= r or i == len(SLIDER_RANGES) - 1:
                        self.v_range_idx.set(i)
                        self.scale_off.configure(from_=-r, to=r)
                        break
            # 必须通过 scale.set() 更新滑块位置
            self.scale_off.set(cmd.off)
            if str(mid) in self.tree.get_children():
                self.tree.selection_set(str(mid))
            self._refresh_selected_readout()
        finally:
            self._syncing_ui = False

    def _refresh_selected_readout(self) -> None:
        st = self.bus.state(self._selected_id)
        cmd = self.bus.command(self._selected_id)
        tgt = cmd.target_pos
        self.lbl_pos_read.configure(
            text=self.i18n.t(
                "pos_readout",
                base=cmd.base, off=cmd.off, tgt=tgt, tgt_deg=math.degrees(tgt),
                act=st.pos, act_deg=math.degrees(st.pos),
            )
        )
        # 缓慢回零期间同步刷新滑块视觉位置
        if self._homing and not self._dragging_slider:
            _, rng = SLIDER_RANGES[self.v_range_idx.get()]
            self._syncing_ui = True
            try:
                self.scale_off.set(clamp(cmd.off, -rng, rng))
            finally:
                self._syncing_ui = False

    # ------------------------------------------------------------------
    # 连接、扫描、启停
    # ------------------------------------------------------------------

    def on_toggle_connect(self) -> None:
        if self.bus.connected:
            self._stop_gravity_comp(restore_hold=False)
            self.bus.disconnect()
            self.btn_conn.configure(text=self.i18n.t("btn_connect"), bg="#2b7de9")
            self.log("CAN disconnected (all joints disabled).")
            return

        iface = self.v_iface.get()
        chan = self.v_chan.get().strip()
        try:
            baud = int(self.v_baud.get().strip())
        except ValueError:
            messagebox.showerror("Error", "Bitrate must be an integer, e.g. 1000000.")
            return

        try:
            self.bus.connect(interface=iface, channel=chan, bitrate=baud)
            self.settings.update({"interface": iface, "channel": chan, "bitrate": str(baud)})
            self.btn_conn.configure(text=self.i18n.t("btn_disconnect"), bg="#6e7681")
            self.log(f"CAN connected: {iface} / {chan} @ {baud} bps (100 Hz TX ready).")
        except Exception as exc:
            messagebox.showerror("Connection Failed", f"Failed to open CAN:\n{exc}")
            self.log(f"Connection failed: {exc}")

    def _run_bg(self, label: str, fn) -> None:
        if self._busy:
            self.log(f"当前正在执行其它总线操作，请稍后再试（{label}）。")
            return
        self._busy = True

        def _worker():
            try:
                fn()
            except Exception as exc:
                self.log(f"{label}异常：{exc}")
            finally:
                self._busy = False

        threading.Thread(target=_worker, name=f"bg-{label}", daemon=True).start()

    def on_scan(self) -> None:
        if not self.bus.connected:
            messagebox.showwarning("未连接", "请先点击「连接 CAN」。")
            return

        def _do():
            self.log("正在扫描总线（ID 1~16 及 127）...")
            found = self.bus.scan()
            if not found:
                self.log("未扫描到任何电机！请检查 48V 电源、CAN_H/CAN_L 接线与 120 Ω 终端电阻。")
            else:
                desc = ", ".join(f"{self.bus.state(m).name}(ID{m}/{self.bus.state(m).model})" for m in found)
                self.log(f"扫描完成，共发现 {len(found)} 颗电机：{desc}")
                self.root.after(0, lambda: self._select_joint(found[0]))

        self._run_bg("扫描总线", _do)

    def _format_hold_reports(self, reports: dict[int, HoldReport]) -> None:
        for mid, rep in sorted(reports.items()):
            st = self.bus.state(mid)
            if rep.status == "ok":
                self.log(
                    f"[✔ {st.name}/ID{mid}] 启动稳住（最大位移 {rep.max_disp:.3f} rad，峰值速度 {rep.peak_vel:.2f} rad/s）"
                )
            elif rep.status == "sag":
                self.log(
                    f"[⚠ {st.name}/ID{mid}] 检测到负载静态下沉 {rep.final_disp:+.3f} rad（峰值速度 {rep.peak_vel:.2f} rad/s），"
                    f"已自动对齐基准至 {rep.final_pos:+.3f} rad 并继续保持。"
                )
            elif rep.status == "jerk":
                self.log(
                    f"[⛔ {st.name}/ID{mid}] 检测到异常窜动/甩出（位移 {rep.max_disp:.3f} rad，峰值速度 {rep.peak_vel:.2f} rad/s），已立即失能！"
                )
            elif rep.status == "runaway":
                self.log(
                    f"[⛔ {st.name}/ID{mid}] 检测到持续跑飞（末尾速度 {rep.end_vel:.2f} rad/s），已立即失能！"
                )
            else:
                self.log(f"[⚠ {st.name}/ID{mid}] 使能期间未收到反馈帧（samples={rep.samples}），请检查接线。")

    def on_start_selected(self) -> None:
        if not self.bus.connected:
            messagebox.showwarning("未连接", "请先连接 CAN 总线。")
            return
        mid = self._selected_id
        self._apply_mit_params_silent()

        def _do():
            self.log(f"正在安全启动 {self.bus.state(mid).name} (ID {mid})：预流 120 ms → 使能 → 0.9 s 瞬态监测...")
            reps = self.bus.start_joints_mit([mid])
            self._format_hold_reports(reps)
            self.root.after(0, lambda: self._select_joint(mid))

        self._run_bg("启动单轴", _do)

    def on_start_all(self) -> None:
        if not self.bus.connected:
            messagebox.showwarning("未连接", "请先连接 CAN 总线。")
            return
        online_ids = [mid for mid, st in sorted(self.bus.states.items()) if st.online]
        if not online_ids:
            messagebox.showwarning("无在线电机", "当前没有在线电机，请先点击「扫描总线」。")
            return
        self._apply_mit_params_silent()

        def _do():
            self.log(f"正在并发安全启动 {len(online_ids)} 颗关节 {online_ids}（预流 120 ms → 同时使能 → 0.9 s 监测）...")
            reps = self.bus.start_joints_mit(online_ids)
            self._format_hold_reports(reps)
            self.root.after(0, lambda: self._select_joint(self._selected_id))

        self._run_bg("全部启动", _do)

    def on_stop_selected(self) -> None:
        mid = self._selected_id
        if self._gc_running and mid in (1, 2, 3, 4, 5, 6):
            self._stop_gravity_comp(restore_hold=True)
        self.bus.stop_joint(mid)
        self.log(f"已停止并失能 {self.bus.state(mid).name} (ID {mid})，其它关节不受影响。")

    def on_stop_all(self) -> None:
        self._stop_gravity_comp(restore_hold=False)
        self._seq_stop.set()
        self.bus.stop_all()
        self.log("⛔ 已向全部关节下发急停失能指令！")

    def _parse_home_vel(self) -> Optional[float]:
        try:
            v = float(self.v_home_vel.get().strip())
        except ValueError:
            messagebox.showerror("参数错误", "回零速度必须是数字（建议 0.2 ~ 0.5 rad/s）。")
            return None
        if not (0.05 <= v <= 1.5):
            messagebox.showwarning("速度超限", "为保证安全，回零速度限制在 0.05 ~ 1.5 rad/s 之间。")
            return None
        return v

    def _start_homing_thread(self, mids: list[int], max_vel: float, label: str) -> None:
        if self._homing:
            self.log("正在执行缓慢回零，请先等待完成或点击「取消回零」。")
            return
        self._homing = True
        self.btn_home_all.configure(text=self.i18n.t("btn_cancel_home"), bg="#b06000")

        def _worker():
            try:
                self.log(f"开始{label}（关节 {mids}，峰值限速 {max_vel:.2f} rad/s ≈ {math.degrees(max_vel):.1f}°/s）...")
                ok, msg = self.bus.smooth_home(mids=mids, max_vel=max_vel)
                prefix = "✔" if ok else "⚠"
                self.log(f"[{prefix} {label}] {msg}")
            except Exception as exc:
                self.log(f"{label}异常：{exc}")
            finally:
                self._homing = False
                self.root.after(0, lambda: self.btn_home_all.configure(text=self.i18n.t("btn_home_all"), bg="#1f6feb"))
                self.root.after(0, lambda: self._select_joint(self._selected_id))

        threading.Thread(target=_worker, name="rs-smooth-home", daemon=True).start()

    def on_home_all_or_cancel(self) -> None:
        if self._gc_running:
            messagebox.showwarning("重力补偿运行中", "请先停止「重力补偿」后再执行缓慢回零。")
            return
        if self._homing:
            self.bus.cancel_motion()
            self.log("已请求取消缓慢回零（关节将保持在当前位置）。")
            return
        if not self.bus.connected:
            messagebox.showwarning("未连接", "请先连接 CAN 总线。")
            return
        active_mids = [mid for mid, c in sorted(self.bus.cmds.items()) if c.active]
        if not active_mids:
            messagebox.showwarning("未启动电机", "当前没有处于 MIT 运行状态的关节。\n请先点击「▶▶ 全部启动（保持当前位置）」。")
            return
        max_vel = self._parse_home_vel()
        if max_vel is None:
            return
        max_dist = max(abs(self.bus.command(m).target_pos) for m in active_mids)
        est_sec = max(0.8, (1.875 * max_dist) / max_vel) if max_dist >= 1e-4 else 0.0
        names = ", ".join(f"{self.bus.state(m).name}(ID{m})" for m in active_mids)
        if not messagebox.askyesno(
            "确认全部缓慢回零",
            f"将同步缓慢移动以下关节回到 0.000 rad 零位：\n  {names}\n\n"
            f"最大单轴位移：{max_dist:.3f} rad ({math.degrees(max_dist):.1f}°)\n"
            f"峰值速度上限：{max_vel:.2f} rad/s ({math.degrees(max_vel):.1f}°/s)\n"
            f"预计耗时：约 {est_sec:.1f} 秒\n\n"
            f"请确认机械臂运动路径无障碍，是否开始？",
        ):
            return
        self._start_homing_thread(active_mids, max_vel, "全臂缓慢回零")

    def on_home_selected(self) -> None:
        if self._gc_running:
            messagebox.showwarning("重力补偿运行中", "请先停止「重力补偿」后再执行单轴回零。")
            return
        if self._homing:
            messagebox.showinfo("正在回零", "当前已有缓慢回零任务在进行中。")
            return
        if not self.bus.connected:
            messagebox.showwarning("未连接", "请先连接 CAN 总线。")
            return
        mid = self._selected_id
        if not self.bus.command(mid).active:
            messagebox.showwarning("未启动", f"{self.bus.state(mid).name} (ID {mid}) 尚未启动 MIT，请先启动。")
            return
        max_vel = self._parse_home_vel()
        if max_vel is None:
            return
        dist = abs(self.bus.command(mid).target_pos)
        est_sec = max(0.8, (1.875 * dist) / max_vel) if dist >= 1e-4 else 0.0
        if not messagebox.askyesno(
            "确认单轴缓慢回零",
            f"将缓慢移动 {self.bus.state(mid).name} (ID {mid}) 回到 0.000 rad 零位：\n"
            f"位移：{dist:.3f} rad ({math.degrees(dist):.1f}°) | 预计耗时：{est_sec:.1f} s\n\n是否开始？",
        ):
            return
        self._start_homing_thread([mid], max_vel, f"{self.bus.state(mid).name}(ID{mid})缓慢回零")

    def on_clear_fault_selected(self) -> None:
        if not self.bus.connected:
            return
        mid = self._selected_id
        self.bus.stop_joint(mid, clear_fault=True)
        self.log(f"已向 ID {mid} 发送清故障指令（注：过压/欠压等锁存故障需断电重启）。")

    # ------------------------------------------------------------------
    # 滑块、步进、绝对位置、型号与阻抗参数
    # ------------------------------------------------------------------

    def on_model_changed(self, _event=None) -> None:
        if self._syncing_ui:
            return
        mid = self._selected_id
        new_model = self.v_model.get()
        self.bus.set_joint_model(mid, new_model)
        self.log(f"已将 ID {mid} 型号切换为 {new_model} 并保存到 joints.json。")
        self._select_joint(mid)

    def on_range_changed(self) -> None:
        idx = self.v_range_idx.get()
        _, rng = SLIDER_RANGES[idx]
        self.settings.set("slider_range_idx", int(idx))
        cmd = self.bus.command(self._selected_id)
        self._syncing_ui = True
        try:
            self.scale_off.configure(from_=-rng, to=rng)
            clamped = clamp(cmd.off, -rng, rng)
            self.scale_off.set(clamped)
            cmd.off = clamped
        finally:
            self._syncing_ui = False

    def _try_set_offset(self, new_off: float) -> bool:
        if self._gc_running:
            messagebox.showwarning("重力补偿运行中", "请先停止「重力补偿」后再手动调节目标位置。")
            return False
        cmd = self.bus.command(self._selected_id)
        delta = abs(new_off - cmd.off)
        if delta > MAX_SINGLE_STEP_RAD:
            messagebox.showwarning(
                "单次位移超限",
                f"本次目标跳变 {delta:.2f} rad 超过安全上限 {MAX_SINGLE_STEP_RAD:.2f} rad（4π - 0.5）。\n"
                f"为防止协议量程折返导致电机反转，请分步移动。",
            )
            return False
        # 如果超出当前滑块行程，自动扩档
        _, cur_rng = SLIDER_RANGES[self.v_range_idx.get()]
        if abs(new_off) > cur_rng:
            for i, (_, r) in enumerate(SLIDER_RANGES):
                if abs(new_off) <= r or i == len(SLIDER_RANGES) - 1:
                    self.v_range_idx.set(i)
                    self.scale_off.configure(from_=-r, to=r)
                    break
        # 若仍在最大滑块 ±4π 之外，直接重设基准
        max_r = SLIDER_RANGES[-1][1]
        self._syncing_ui = True
        try:
            if abs(new_off) > max_r:
                cmd.base = cmd.base + new_off
                cmd.off = 0.0
                self.scale_off.set(0.0)
            else:
                cmd.off = new_off
                self.scale_off.set(new_off)
        finally:
            self._syncing_ui = False
        self._refresh_selected_readout()
        return True

    def _on_slider_press(self, event: tk.Event) -> Optional[str]:
        elem = str(self.scale_off.identify(event.x, event.y) or "").lower()
        if "slider" in elem or "thumb" in elem:
            self._dragging_slider = True
            return None
        self._dragging_slider = False
        return "break"

    def _on_slider_motion(self, _event: tk.Event) -> Optional[str]:
        if not self._dragging_slider:
            return "break"
        return None

    def _on_slider_release(self, _event: tk.Event) -> None:
        self._dragging_slider = False

    def on_slider_move(self, val_str: str) -> None:
        if self._syncing_ui:
            return
        cmd = self.bus.command(self._selected_id)
        if self._gc_running or not self._dragging_slider:
            self._syncing_ui = True
            try:
                self.scale_off.set(cmd.off)
            finally:
                self._syncing_ui = False
            return
        try:
            val = float(val_str)
        except ValueError:
            return
        if abs(val - cmd.off) > MAX_SINGLE_STEP_RAD:
            # 防止单次跳变超限
            self._syncing_ui = True
            try:
                self.scale_off.set(cmd.off)
            finally:
                self._syncing_ui = False
            self.log(f"已拦截单次跳变 {abs(val - cmd.off):.2f} rad（上限 {MAX_SINGLE_STEP_RAD:.2f} rad），请分段拖动。")
            return
        cmd.off = val
        self._refresh_selected_readout()

    def on_step_delta(self, delta_rad: float) -> None:
        cmd = self.bus.command(self._selected_id)
        self._try_set_offset(cmd.off + delta_rad)

    def on_reset_offset(self) -> None:
        self._try_set_offset(0.0)

    def on_goto_abs_rad(self) -> None:
        try:
            tgt = float(self.v_abs_rad.get().strip())
        except ValueError:
            messagebox.showerror("输入错误", "请输入有效的弧度数值。")
            return
        cmd = self.bus.command(self._selected_id)
        self._try_set_offset(tgt - cmd.base)

    def on_goto_abs_deg(self) -> None:
        try:
            deg = float(self.v_abs_deg.get().strip())
        except ValueError:
            messagebox.showerror("输入错误", "请输入有效的角度数值。")
            return
        cmd = self.bus.command(self._selected_id)
        self._try_set_offset(math.radians(deg) - cmd.base)

    def _apply_mit_params_silent(self) -> bool:
        st = self.bus.state(self._selected_id)
        spec = MODELS[st.model]
        cmd = self.bus.command(self._selected_id)
        try:
            kp = float(self.v_kp.get().strip())
            kd = float(self.v_kd.get().strip())
            vel = float(self.v_vel.get().strip())
            tq = float(self.v_tq.get().strip())
        except ValueError:
            return False
        cmd.kp = clamp(kp, 0.0, spec.kp_max)
        cmd.kd = clamp(kd, 0.0, spec.kd_max)
        cmd.vel = clamp(vel, -spec.vel_max, spec.vel_max)
        cmd.torque = clamp(tq, -spec.tq_max, spec.tq_max)
        self.v_kp.set(f"{cmd.kp:.2f}")
        self.v_kd.set(f"{cmd.kd:.2f}")
        self.v_vel.set(f"{cmd.vel:.2f}")
        self.v_tq.set(f"{cmd.torque:.2f}")
        return True

    def on_apply_mit_params(self) -> None:
        if not self._apply_mit_params_silent():
            messagebox.showerror("Input Error", "Kp / Kd / Vel / Torque must be numbers.")
            return
        self.bus.save_joint_mit_params(self._selected_id)
        cmd = self.bus.command(self._selected_id)
        self.log(
            f"Saved ID {self._selected_id} MIT params: Kp={cmd.kp:.2f}, Kd={cmd.kd:.2f}, "
            f"vel={cmd.vel:+.2f}, tau={cmd.torque:+.2f}"
        )

    # ------------------------------------------------------------------
    # 实时曲线（纯 Tkinter Canvas）
    # ------------------------------------------------------------------

    def on_toggle_plot_pause(self) -> None:
        self._plot_paused = not self._plot_paused
        self.btn_pause_plot.configure(
            text=self.i18n.t("btn_plot_resume") if self._plot_paused else self.i18n.t("btn_plot_pause")
        )

    def on_clear_plot(self) -> None:
        self.bus.history[self._selected_id].clear()
        self._redraw_plot()

    def _update_plot_window(self) -> None:
        try:
            self._plot_window_sec = float(self.v_plot_win.get())
            self.settings.set("plot_window", self.v_plot_win.get())
        except ValueError:
            self._plot_window_sec = 10.0

    def _redraw_plot(self) -> None:
        c = self.canvas_plot
        w = max(200, c.winfo_width())
        h = max(200, c.winfo_height())
        c.delete("all")

        hist = list(self.bus.history.get(self._selected_id, []))
        panels = [
            (self.i18n.t("plot_pos_lbl"), 0),
            (self.i18n.t("plot_vel_lbl"), 1),
            (self.i18n.t("plot_tq_lbl"), 2),
        ]
        pad_l, pad_r, pad_t, pad_b = 54, 14, 18, 12
        panel_h = h / 3.0

        t_max = hist[-1][0] if hist else 10.0
        t_min = t_max - self._plot_window_sec
        pts_win = [p for p in hist if p[0] >= t_min]

        for title, idx in panels:
            y0 = idx * panel_h + pad_t
            y1 = (idx + 1) * panel_h - pad_b
            c.create_rectangle(pad_l, y0, w - pad_r, y1, outline="#2b333d")
            c.create_text(pad_l + 6, y0 - 9, text=title, anchor=tk.W, fill="#b7c4d1", font=("Microsoft YaHei UI", 8))

            if len(pts_win) < 2:
                continue

            if idx == 0:
                ys = [p[2] for p in pts_win] + [p[1] for p in pts_win]
            elif idx == 1:
                ys = [p[3] for p in pts_win]
            else:
                ys = [p[4] for p in pts_win]

            ymin, ymax = min(ys), max(ys)
            span = max(0.2, ymax - ymin)
            ymin -= span * 0.15
            ymax += span * 0.15

            c.create_text(pad_l - 4, y0, text=f"{ymax:+.2f}", anchor=tk.NE, fill="#8b98a5", font=("Consolas", 8))
            c.create_text(pad_l - 4, y1, text=f"{ymin:+.2f}", anchor=tk.SE, fill="#8b98a5", font=("Consolas", 8))

            def _map_xy(t_val: float, y_val: float) -> tuple[float, float]:
                x = pad_l + (t_val - t_min) / max(0.01, self._plot_window_sec) * (w - pad_l - pad_r)
                y = y1 - (y_val - ymin) / max(1e-6, ymax - ymin) * (y1 - y0)
                return (x, y)

            if idx == 0:
                coords_tgt = []
                for p in pts_win:
                    coords_tgt.extend(_map_xy(p[0], p[1]))
                c.create_line(*coords_tgt, fill="#f2cc60", width=1.5, dash=(4, 3))

                coords_act = []
                for p in pts_win:
                    coords_act.extend(_map_xy(p[0], p[2]))
                c.create_line(*coords_act, fill="#56d364", width=2)
            elif idx == 1:
                coords = []
                for p in pts_win:
                    coords.extend(_map_xy(p[0], p[3]))
                c.create_line(*coords, fill="#58a6ff", width=1.8)
            else:
                coords = []
                for p in pts_win:
                    coords.extend(_map_xy(p[0], p[4]))
                c.create_line(*coords, fill="#ff7b72", width=1.8)

    # ------------------------------------------------------------------
    # 参数读写与标定
    # ------------------------------------------------------------------

    def on_param_tree_select(self, _event=None) -> None:
        sel = self.param_tree.selection()
        if not sel:
            return
        self.v_pidx.set(sel[0])
        vals = self.param_tree.item(sel[0], "values")
        if len(vals) >= 4 and vals[3] != "-":
            self.v_pval.set(str(vals[3]).split()[0])

    def on_refresh_params(self) -> None:
        if not self.bus.connected:
            messagebox.showwarning("未连接", "请先连接 CAN 总线。")
            return
        mid = self._selected_id

        def _do():
            self.log(f"正在读取 ID {mid} 常用参数...")
            for idx, name, _desc, ptype, _rw in KNOWN_PARAMS:
                try:
                    val = self.bus.read_param(mid, idx, timeout=0.2)
                    if idx == 0x7005:
                        disp = f"{val} ({RUN_MODE_NAMES.get(int(val), '?')})"
                    elif ptype == "u8":
                        disp = str(int(val))
                    else:
                        disp = f"{float(val):.4f}"
                except Exception:
                    disp = "超时"
                iid = f"0x{idx:04X}"
                self.root.after(0, lambda i=iid, d=disp: self.param_tree.set(i, "val", d))
            self.log(f"ID {mid} 参数读取完成。")

        self._run_bg("刷新参数", _do)

    def _parse_param_idx(self) -> Optional[int]:
        raw = self.v_pidx.get().strip()
        try:
            return int(raw, 16) if raw.lower().startswith("0x") else int(raw)
        except ValueError:
            messagebox.showerror("索引错误", f"无效的参数索引：{raw}")
            return None

    def on_read_one_param(self) -> None:
        if not self.bus.connected:
            messagebox.showwarning("未连接", "请先连接 CAN 总线。")
            return
        idx = self._parse_param_idx()
        if idx is None:
            return
        mid = self._selected_id

        def _do():
            val = self.bus.read_param(mid, idx, timeout=0.3)
            self.log(f"读取 ID {mid} 参数 0x{idx:04X} = {val}")
            self.root.after(0, lambda: self.v_pval.set(str(val)))

        self._run_bg("读取参数", _do)

    def on_write_one_param(self) -> None:
        if not self.bus.connected:
            messagebox.showwarning("未连接", "请先连接 CAN 总线。")
            return
        idx = self._parse_param_idx()
        if idx is None:
            return
        raw_val = self.v_pval.get().strip()
        try:
            val: float | int = int(raw_val) if idx == 0x7005 else float(raw_val)
        except ValueError:
            messagebox.showerror("数值错误", f"无效的写入值：{raw_val}")
            return
        mid = self._selected_id

        def _do():
            ok = self.bus.write_param(mid, idx, val, timeout=0.3)
            self.log(f"写入 ID {mid} 参数 0x{idx:04X} = {val} -> {'成功' if ok else '未收到反馈'}")

        self._run_bg("写入参数", _do)

    def on_set_zero(self) -> None:
        if not self.bus.connected:
            messagebox.showwarning("未连接", "请先连接 CAN 总线。")
            return
        mid = self._selected_id
        if not messagebox.askyesno(
            "确认设零位",
            f"确定将 {self.bus.state(mid).name} (ID {mid}) 当前机械位置设为零位吗？\n操作前会自动失能该关节。",
        ):
            return

        def _do():
            ok = self.bus.set_zero(mid)
            if ok:
                try:
                    mp = float(self.bus.read_param(mid, 0x7019, timeout=0.2))
                except Exception:
                    mp = 0.0
                st = self.bus.state(mid)
                cmd = self.bus.command(mid)
                st.pos_ref = mp
                st.pos = mp
                st.seen = False
                cmd.base = mp
                cmd.off = 0.0
                self.root.after(0, lambda: self._select_joint(mid))
            self.log(f"ID {mid} 设机械零位 -> {'成功（当前角度已归零）' if ok else '未收到反馈'}")

        self._run_bg("设零位", _do)

    def on_set_zero_all(self) -> None:
        if not self.bus.connected:
            messagebox.showwarning("未连接", "请先连接 CAN 总线。")
            return
        online_ids = [mid for mid, st in sorted(self.bus.states.items()) if st.online]
        if not online_ids:
            messagebox.showwarning("无在线电机", "当前没有在线电机，请先点击「扫描总线」。")
            return
        names = ", ".join(f"{self.bus.state(m).name}(ID{m})" for m in online_ids)
        if not messagebox.askyesno(
            "确认全部设机械零位",
            f"确定将以下 {len(online_ids)} 颗关节的当前位置全部设为 0.000 rad 机械零位吗？\n  {names}\n\n"
            f"操作前会先全部失能，请扶好机械臂以防下坠！",
        ):
            return

        def _do():
            self.bus.stop_all()
            time.sleep(0.05)
            ok_list, fail_list = [], []
            for mid in online_ids:
                ok = self.bus.set_zero(mid)
                if ok:
                    ok_list.append(mid)
                    try:
                        mp = float(self.bus.read_param(mid, 0x7019, timeout=0.2))
                    except Exception:
                        mp = 0.0
                    st = self.bus.state(mid)
                    cmd = self.bus.command(mid)
                    st.pos_ref = mp
                    st.pos = mp
                    st.seen = False
                    cmd.base = mp
                    cmd.off = 0.0
                else:
                    fail_list.append(mid)
            self.root.after(0, lambda: self._select_joint(self._selected_id))
            self.log(f"全部设机械零位完成：成功 {ok_list}，未响应 {fail_list}。")

        self._run_bg("全部设零位", _do)

    def on_save_flash(self) -> None:
        if not self.bus.connected:
            messagebox.showwarning("未连接", "请先连接 CAN 总线。")
            return
        mid = self._selected_id
        if not messagebox.askyesno("确认保存到 Flash", f"确定将 ID {mid} 当前参数持久化到电机 Flash 吗？"):
            return

        def _do():
            ok = self.bus.save_flash(mid)
            self.log(f"ID {mid} 保存参数到 Flash -> {'成功' if ok else '未收到反馈'}")

        self._run_bg("保存Flash", _do)

    # ------------------------------------------------------------------
    # 编号 / 改 ID
    # ------------------------------------------------------------------

    def on_probe_dupes(self) -> None:
        if not self.bus.connected:
            messagebox.showwarning("未连接", "请先连接 CAN 总线。")
            return
        try:
            mid = int(self.v_id_old.get().strip())
        except ValueError:
            messagebox.showerror("输入错误", "当前 CAN ID 必须是整数。")
            return

        def _do():
            uids, replies = self.bus.probe_dupes(mid, attempts=12)
            if len(uids) == 0:
                msg = f"ID {mid} 无应答（0/12）"
                self.log(msg)
                self.root.after(0, lambda: self.lbl_uid_res.configure(text=msg, foreground="#b06000"))
            elif len(uids) == 1:
                uid = next(iter(uids))
                msg = f"✔ 仅检测到 1 颗电机：ID={mid} | UID={uid}（应答 {replies}/12）"
                self.log(msg)
                self.root.after(0, lambda: self.lbl_uid_res.configure(text=msg, foreground="#1e7e34"))
            else:
                msg = f"⚠ 警告：ID {mid} 上检测到 {len(uids)} 个不同 UID：{', '.join(sorted(uids))}！禁止直接改号！"
                self.log(msg)
                self.root.after(0, lambda: self.lbl_uid_res.configure(text=msg, foreground="#d93025"))
                self.root.after(
                    0,
                    lambda: messagebox.showwarning(
                        "检测到同号多电机冲突",
                        f"ID {mid} 上同时应答了 {len(uids)} 颗不同 UID 的电机！\n请先断开其它电机，只留一颗再改 ID。",
                    ),
                )

        self._run_bg("UID检测", _do)

    def on_write_new_id(self) -> None:
        if not self.bus.connected:
            messagebox.showwarning("未连接", "请先连接 CAN 总线。")
            return
        if not self.v_id_confirm.get():
            messagebox.showwarning("需要安全确认", "请先勾选「我已确认总线上目前只接了这一颗电机」。")
            return
        try:
            old_id = int(self.v_id_old.get().strip())
            new_id = int(self.v_id_new.get().strip())
        except ValueError:
            messagebox.showerror("输入错误", "旧 ID 和新 ID 必须是整数。")
            return
        if not (1 <= new_id <= 126):
            messagebox.showerror("范围错误", "新 ID 必须在 1~126 之间。")
            return

        def _do():
            uids, _ = self.bus.probe_dupes(old_id, attempts=6)
            if len(uids) > 1:
                self.log(f"⛔ 安全拦截：ID {old_id} 检测到多颗电机，已取消改号！")
                return
            ok, uid = self.bus.set_can_id(old_id, new_id)
            if ok:
                self.log(f"✔ 改号成功：ID {old_id} → {new_id} | UID={uid}（立即生效，无需断电）")
                self.root.after(0, lambda: self.v_id_confirm.set(False))
                self.root.after(0, lambda: self._select_joint(new_id))
            else:
                self.log(f"⚠ 未收到 ID {new_id} 的广播确认帧，请重新扫描总线确认。")

        self._run_bg("修改ID", _do)

    # ------------------------------------------------------------------
    # 动作记忆（多点示教与序列回放）
    # ------------------------------------------------------------------

    def _format_pose_brief(self, positions: dict[int, float]) -> str:
        if not positions:
            return "未设置"
        parts = []
        for mid in sorted(positions):
            name = self.bus.state(mid).name
            parts.append(f"{name}:{math.degrees(positions[mid]):+.1f}°")
        return "  ".join(parts)

    def _capture_current_positions(self) -> dict[int, float]:
        """采集当前 6 轴（或所有在线轴）实际角度用于示教记录。"""
        mids = sorted(self.bus.states.keys())
        return {mid: float(self.bus.state(mid).pos) for mid in mids}

    def _refresh_pose_tree(self) -> None:
        if not hasattr(self, "pose_tree"):
            return
        for iid in self.pose_tree.get_children():
            self.pose_tree.delete(iid)
        for i, p in enumerate(self.poses):
            self.pose_tree.insert(
                "", tk.END, iid=str(i),
                values=(i + 1, p.name, f"{p.dwell_sec:.2f}", f"{p.max_vel:.2f}", self._format_pose_brief(p.positions)),
            )

    def _selected_pose_index(self) -> Optional[int]:
        sel = self.pose_tree.selection()
        if not sel:
            return None
        try:
            idx = int(sel[0])
            return idx if 0 <= idx < len(self.poses) else None
        except ValueError:
            return None

    def on_pose_record(self) -> None:
        name = self.v_pose_name.get().strip() or f"姿态{len(self.poses) + 1}"
        try:
            dwell = max(0.0, float(self.v_pose_dwell.get().strip()))
            vel = clamp(float(self.v_pose_vel.get().strip()), 0.05, 1.5)
        except ValueError:
            messagebox.showerror("参数错误", "停留时间和速度必须是数字。")
            return
        positions = self._capture_current_positions()
        self.poses.append(RecordedPose(name=name, positions=positions, dwell_sec=dwell, max_vel=vel))
        self.pose_store.save(self.poses)
        self._refresh_pose_tree()
        self.pose_tree.selection_set(str(len(self.poses) - 1))
        self.v_pose_name.set(f"姿态{len(self.poses) + 1}")
        self.log(f"已记录动作点「{name}」：{self._format_pose_brief(positions)}")

    def on_pose_update(self) -> None:
        idx = self._selected_pose_index()
        if idx is None:
            messagebox.showinfo("提示", "请先在列表中选中一个点位。")
            return
        try:
            dwell = max(0.0, float(self.v_pose_dwell.get().strip()))
            vel = clamp(float(self.v_pose_vel.get().strip()), 0.05, 1.5)
        except ValueError:
            messagebox.showerror("参数错误", "停留时间和速度必须是数字。")
            return
        name = self.v_pose_name.get().strip() or self.poses[idx].name
        self.poses[idx] = RecordedPose(
            name=name, positions=self._capture_current_positions(), dwell_sec=dwell, max_vel=vel
        )
        self.pose_store.save(self.poses)
        self._refresh_pose_tree()
        self.pose_tree.selection_set(str(idx))
        self.log(f"已更新动作点 #{idx + 1}「{name}」。")

    def on_pose_move_order(self, delta: int) -> None:
        idx = self._selected_pose_index()
        if idx is None:
            return
        new_idx = idx + delta
        if not (0 <= new_idx < len(self.poses)):
            return
        self.poses[idx], self.poses[new_idx] = self.poses[new_idx], self.poses[idx]
        self.pose_store.save(self.poses)
        self._refresh_pose_tree()
        self.pose_tree.selection_set(str(new_idx))

    def on_pose_delete(self) -> None:
        idx = self._selected_pose_index()
        if idx is None:
            return
        removed = self.poses.pop(idx)
        self.pose_store.save(self.poses)
        self._refresh_pose_tree()
        self.log(f"已删除动作点「{removed.name}」。")

    def on_pose_clear(self) -> None:
        if not self.poses:
            return
        if not messagebox.askyesno("确认清空", f"确定清空全部 {len(self.poses)} 个记忆点位吗？"):
            return
        self.poses.clear()
        self.pose_store.save(self.poses)
        self._refresh_pose_tree()
        self.v_pose_name.set("姿态1")
        self.log("已清空全部动作记忆点位。")

    def on_pose_export(self) -> None:
        path = filedialog.asksaveasfilename(
            title="导出动作序列 JSON",
            initialdir=str(_app_base_dir()),
            defaultextension=".json",
            filetypes=[("JSON 文件", "*.json")],
        )
        if not path:
            return
        PoseStore(pathlib.Path(path)).save(self.poses)
        self.log(f"已导出 {len(self.poses)} 个点位到 {path}")

    def on_pose_import(self) -> None:
        path = filedialog.askopenfilename(
            title="导入动作序列 JSON",
            initialdir=str(_app_base_dir()),
            filetypes=[("JSON 文件", "*.json")],
        )
        if not path:
            return
        loaded = PoseStore(pathlib.Path(path)).load()
        if not loaded:
            messagebox.showwarning("导入失败", "文件中未找到有效的动作点位数据。")
            return
        self.poses = loaded
        self.pose_store.save(self.poses)
        self._refresh_pose_tree()
        self.log(f"已导入 {len(loaded)} 个动作点位（来自 {path}）。")

    def on_stop_sequence(self) -> None:
        self._seq_stop.set()
        self.bus.cancel_motion()
        self.log("已请求停止当前动作回放 / 精度测试（关节保持在当前位置不失能）。")

    def _sleep_interruptible(self, sec: float) -> bool:
        """可中断等待，返回 True 表示正常等完，False 表示被中断。"""
        deadline = time.perf_counter() + max(0.0, sec)
        while time.perf_counter() < deadline:
            if self._seq_stop.is_set() or not self.bus.connected:
                return False
            time.sleep(0.02)
        return True

    def on_pose_goto_selected(self) -> None:
        if self._gc_running:
            messagebox.showwarning("重力补偿运行中", "请先停止「重力补偿」后再执行动作回放。")
            return
        idx = self._selected_pose_index()
        if idx is None:
            messagebox.showinfo("提示", "请先选中一个动作点位。")
            return
        if not self.bus.connected:
            messagebox.showwarning("未连接", "请先连接 CAN 总线。")
            return
        if self._homing:
            messagebox.showinfo("运动中", "当前已有平滑运动任务在进行中，请先停止。")
            return
        active_mids = {mid for mid, c in self.bus.cmds.items() if c.active}
        if not active_mids:
            messagebox.showwarning("未启动电机", "请先点击「▶▶ 全部启动（保持当前位置）」。")
            return
        pose = self.poses[idx]
        targets = {mid: pos for mid, pos in pose.positions.items() if mid in active_mids}
        if not targets:
            messagebox.showwarning("无匹配关节", "当前已启动的关节与该点位没有重叠。")
            return
        if not messagebox.askyesno(
            "确认移动到点位",
            f"将平滑移动到「{pose.name}」（速度上限 {pose.max_vel:.2f} rad/s），是否继续？",
        ):
            return

        self._homing = True
        self._seq_stop.clear()
        self.lbl_pose_status.configure(text=f"正在移动到：{pose.name} ...")

        def _worker():
            try:
                ok, msg = self.bus.smooth_move_to(targets, max_vel=pose.max_vel)
                self.log(f"[{'✔' if ok else '⚠'} 移到 {pose.name}] {msg}")
            finally:
                self._homing = False
                self.root.after(0, lambda: self.lbl_pose_status.configure(text="就绪（自动保存至 poses.json）"))
                self.root.after(0, lambda: self._select_joint(self._selected_id))

        threading.Thread(target=_worker, name="rs-pose-goto", daemon=True).start()

    def on_pose_play_all(self) -> None:
        if self._gc_running:
            messagebox.showwarning("重力补偿运行中", "请先停止「重力补偿」后再播放动作序列。")
            return
        if not self.poses:
            messagebox.showinfo("无点位", "请先至少记录 1 个动作点位。")
            return
        if not self.bus.connected:
            messagebox.showwarning("未连接", "请先连接 CAN 总线。")
            return
        if self._homing:
            messagebox.showinfo("运动中", "当前已有平滑运动任务在进行中，请先停止。")
            return
        active_mids = {mid for mid, c in self.bus.cmds.items() if c.active}
        if not active_mids:
            messagebox.showwarning("未启动电机", "请先点击「▶▶ 全部启动（保持当前位置）」。")
            return
        try:
            loops = int(self.v_pose_loops.get().strip())
            if not (1 <= loops <= 999):
                raise ValueError
        except ValueError:
            messagebox.showerror("参数错误", "循环次数必须是 1~999 的整数。")
            return

        snapshot = list(self.poses)
        if not messagebox.askyesno(
            "确认播放动作序列",
            f"将按顺序播放 {len(snapshot)} 个姿态点，共循环 {loops} 次。\n请确认运动范围无障碍，是否开始？",
        ):
            return

        self._homing = True
        self._seq_stop.clear()

        def _worker():
            try:
                self.log(f"开始播放动作序列：{len(snapshot)} 个点位 × {loops} 轮...")
                for lp in range(1, loops + 1):
                    for pi, pose in enumerate(snapshot, start=1):
                        if self._seq_stop.is_set():
                            return
                        status = f"播放中：第 {lp}/{loops} 轮 - 点 {pi}/{len(snapshot)}「{pose.name}」"
                        self.root.after(0, lambda s=status: self.lbl_pose_status.configure(text=s))
                        targets = {mid: pos for mid, pos in pose.positions.items() if mid in active_mids}
                        ok, msg = self.bus.smooth_move_to(targets, max_vel=pose.max_vel)
                        if not ok:
                            self.log(f"[⚠ 播放中断] {msg}")
                            return
                        if pose.dwell_sec > 0 and not self._sleep_interruptible(pose.dwell_sec):
                            self.log("[⚠ 播放中断] 停留期间被手动停止。")
                            return
                self.log(f"✔ 动作序列播放完成（共 {loops} 轮）。")
            finally:
                self._homing = False
                self.root.after(0, lambda: self.lbl_pose_status.configure(text="就绪（自动保存至 poses.json）"))
                self.root.after(0, lambda: self._select_joint(self._selected_id))

        threading.Thread(target=_worker, name="rs-pose-play", daemon=True).start()

    # ------------------------------------------------------------------
    # 重复定位精度测试（A → B 往返采样 + 实时统计 + CSV 导出）
    # ------------------------------------------------------------------

    def on_rep_set_a_zero(self) -> None:
        self._rep_point_a = {mid: 0.0 for mid in sorted(self.bus.states.keys())}
        self.lbl_rep_a.configure(text=self._format_pose_brief(self._rep_point_a), foreground="#1e7e34")
        self._save_all_settings()
        self.log("Repeatability Point A set to all zeros.")

    def on_rep_set_current(self, which: str) -> None:
        pos = self._capture_current_positions()
        if which == "A":
            self._rep_point_a = pos
            self.lbl_rep_a.configure(text=self._format_pose_brief(pos), foreground="#1e7e34")
        else:
            self._rep_point_b = pos
            self.lbl_rep_b.configure(text=self._format_pose_brief(pos), foreground="#1e7e34")
        self._save_all_settings()
        self.log(f"Repeatability Point {which} set: {self._format_pose_brief(pos)}")

    def on_rep_from_pose(self, which: str) -> None:
        idx = self._selected_pose_index()
        if idx is None:
            messagebox.showinfo("Tip", "Please select a recorded pose in Action Memory tab first.")
            return
        pose = self.poses[idx]
        pos = dict(pose.positions)
        if which == "A":
            self._rep_point_a = pos
            self.lbl_rep_a.configure(text=f"[{pose.name}] {self._format_pose_brief(pos)}", foreground="#1e7e34")
        else:
            self._rep_point_b = pos
            self.lbl_rep_b.configure(text=f"[{pose.name}] {self._format_pose_brief(pos)}", foreground="#1e7e34")
        self._save_all_settings()
        self.log(f"Imported '{pose.name}' as Repeatability Point {which}.")

    def _refresh_rep_tree(self) -> None:
        for iid in self.rep_tree.get_children():
            self.rep_tree.delete(iid)
        for mid, st in sorted(self._rep_stats.items()):
            jname = f"{self.bus.state(mid).name}(ID{mid})"
            self.rep_tree.insert(
                "", tk.END, iid=str(mid),
                values=(
                    jname,
                    f"{math.degrees(st.target):+.2f}",
                    f"{math.degrees(st.mean):+.3f}",
                    f"{math.degrees(st.bias_err):+.3f}",
                    f"{math.degrees(st.span):.3f}",
                    f"±{math.degrees(st.half_span):.3f}",
                    f"{math.degrees(st.std):.4f}",
                    f"{math.degrees(st.three_sigma):.3f}",
                    f"{st.span:.4f}",
                ),
            )

    def on_rep_start(self) -> None:
        if self._gc_running:
            messagebox.showwarning("重力补偿运行中", "请先停止「重力补偿」后再执行重复定位精度测试。")
            return
        if not self.bus.connected:
            messagebox.showwarning("未连接", "请先连接 CAN 总线。")
            return
        if self._homing:
            messagebox.showinfo("运动中", "当前已有平滑运动任务在进行中，请先停止。")
            return
        active_mids = [mid for mid, c in sorted(self.bus.cmds.items()) if c.active]
        if not active_mids:
            messagebox.showwarning("未启动电机", "请先点击「▶▶ 全部启动（保持当前位置）」。")
            return
        if not self._rep_point_b:
            messagebox.showwarning("未设置目标点 B", "请先设置「目标点 B」（可点击「当前姿态设B」或从动作记忆导入）。")
            return
        try:
            n_rounds = int(self.v_rep_n.get().strip())
            max_vel = float(self.v_rep_vel.get().strip())
            settle = float(self.v_rep_settle.get().strip())
            if not (1 <= n_rounds <= 100):
                raise ValueError("循环次数需在 1~100")
            if not (0.05 <= max_vel <= 1.5):
                raise ValueError("速度需在 0.05~1.5 rad/s")
            if not (0.1 <= settle <= 10.0):
                raise ValueError("稳定等待需在 0.1~10.0 s")
        except ValueError as exc:
            messagebox.showerror("参数错误", str(exc))
            return

        pt_a = {mid: self._rep_point_a.get(mid, 0.0) for mid in active_mids}
        pt_b = {mid: self._rep_point_b.get(mid, 0.0) for mid in active_mids}
        max_trip = max(abs(pt_b[m] - pt_a[m]) for m in active_mids)
        if max_trip < 0.02:
            messagebox.showwarning("点位过近", "基准点 A 与目标点 B 几乎重合（最大差值 < 0.02 rad），请先设置不同点位。")
            return

        if not messagebox.askyesno(
            "确认开始重复定位精度测试",
            f"将对 {len(active_mids)} 颗已启动关节执行 {n_rounds} 轮 A ↔ B 往返测试：\n"
            f"  最大单程位移：{max_trip:.3f} rad ({math.degrees(max_trip):.1f}°)\n"
            f"  峰值速度：{max_vel:.2f} rad/s | 到位稳定等待：{settle:.2f} s\n\n"
            f"请确认机械臂运动路径无障碍，是否开始？",
        ):
            return

        self._homing = True
        self._seq_stop.clear()
        self._rep_rounds = []
        self._rep_stats = {}
        self._rep_meta = {
            "time": datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
            "n_rounds": str(n_rounds),
            "max_vel": f"{max_vel:.2f}",
            "settle_sec": f"{settle:.2f}",
        }
        self._refresh_rep_tree()

        def _worker():
            try:
                self.log(f"开始重复定位精度测试：{n_rounds} 轮 A→B→A（速度 {max_vel:.2f} rad/s，稳定 {settle:.2f} s）...")
                for k in range(1, n_rounds + 1):
                    if self._seq_stop.is_set():
                        break
                    self.root.after(0, lambda r=k: self.lbl_rep_prog.configure(text=f"进度：第 {r}/{n_rounds} 轮 — 移动至基准点 A..."))
                    ok, msg = self.bus.smooth_move_to(pt_a, max_vel=max_vel)
                    if not ok:
                        self.log(f"[⚠ 测试中止] {msg}")
                        return
                    if not self._sleep_interruptible(0.25):
                        return

                    self.root.after(0, lambda r=k: self.lbl_rep_prog.configure(text=f"进度：第 {r}/{n_rounds} 轮 — 移动至目标点 B..."))
                    ok, msg = self.bus.smooth_move_to(pt_b, max_vel=max_vel)
                    if not ok:
                        self.log(f"[⚠ 测试中止] {msg}")
                        return

                    self.root.after(0, lambda r=k: self.lbl_rep_prog.configure(text=f"进度：第 {r}/{n_rounds} 轮 — 稳定等待 {settle:.1f}s 并采样 B 点..."))
                    if not self._sleep_interruptible(settle):
                        return

                    sample = self.bus.sample_positions(active_mids, duration=0.12)
                    self._rep_rounds.append(sample)
                    self._rep_stats = compute_repeatability_stats(pt_b, self._rep_rounds)
                    self.root.after(0, self._refresh_rep_tree)
                    self.log(f"  第 {k}/{n_rounds} 轮采样完成：" + self._format_pose_brief(sample))

                if not self._seq_stop.is_set():
                    self.root.after(0, lambda: self.lbl_rep_prog.configure(text=f"进度：全部 {n_rounds} 轮完成，正在回到基准点 A..."))
                    self.bus.smooth_move_to(pt_a, max_vel=max_vel)
                    worst_deg = max((math.degrees(s.half_span) for s in self._rep_stats.values()), default=0.0)
                    self.log(f"✔ 重复定位精度测试完成（{len(self._rep_rounds)} 轮），各轴最差 ±半极差 = ±{worst_deg:.3f}°。可点击「导出 CSV 报告」。")
                    self.root.after(0, lambda w=worst_deg: self.lbl_rep_prog.configure(text=f"✔ 完成 {len(self._rep_rounds)} 轮 | 最差 ±重复精度：±{w:.3f}°"))
                else:
                    self.root.after(0, lambda: self.lbl_rep_prog.configure(text=f"已中止（已完成 {len(self._rep_rounds)}/{n_rounds} 轮）"))
            finally:
                self._homing = False
                self.root.after(0, lambda: self._select_joint(self._selected_id))

        threading.Thread(target=_worker, name="rs-repeatability", daemon=True).start()

    def on_rep_export_csv(self) -> None:
        if not self._rep_stats:
            messagebox.showinfo("无数据", "请先运行至少 1 轮重复定位精度测试。")
            return
        rep_dir = _app_base_dir() / "precision_reports"
        rep_dir.mkdir(parents=True, exist_ok=True)
        default_name = f"repeatability_{datetime.now().strftime('%Y%m%d_%H%M%S')}.csv"
        path = filedialog.asksaveasfilename(
            title="导出重复定位精度 CSV 报告",
            initialdir=str(rep_dir),
            initialfile=default_name,
            defaultextension=".csv",
            filetypes=[("CSV 表格", "*.csv")],
        )
        if not path:
            return

        mids = sorted(self._rep_stats.keys())
        with open(path, "w", newline="", encoding="utf-8-sig") as f:
            w = csv.writer(f)
            w.writerow(["测试时间", self._rep_meta.get("time", ""), "轮数", len(self._rep_rounds),
                        "速度(rad/s)", self._rep_meta.get("max_vel", ""), "稳定等待(s)", self._rep_meta.get("settle_sec", "")])
            w.writerow([])
            w.writerow(["=== 汇总统计 ==="])
            w.writerow(["关节", "目标(rad)", "目标(°)", "均值(°)", "准确度偏差(°)", "极差(°)", "±重复精度(°)", "标准差σ(°)", "3σ(°)", "极差(rad)"])
            for mid in mids:
                st = self._rep_stats[mid]
                w.writerow([
                    f"{self.bus.state(mid).name}(ID{mid})",
                    f"{st.target:.6f}", f"{math.degrees(st.target):.3f}", f"{math.degrees(st.mean):.4f}",
                    f"{math.degrees(st.bias_err):+.4f}", f"{math.degrees(st.span):.4f}",
                    f"{math.degrees(st.half_span):.4f}", f"{math.degrees(st.std):.5f}",
                    f"{math.degrees(st.three_sigma):.4f}", f"{st.span:.6f}",
                ])
            w.writerow([])
            w.writerow(["=== 每轮原始采样 (rad) ==="])
            w.writerow(["轮次"] + [f"{self.bus.state(m).name}(ID{m})" for m in mids])
            for idx, r in enumerate(self._rep_rounds, start=1):
                w.writerow([idx] + [f"{r.get(m, 0.0):.6f}" for m in mids])
        self.log(f"✔ 已导出重复定位精度报告：{path}")

    # ------------------------------------------------------------------
    # 重力补偿标签页与 100 Hz 闭环控制（无夹爪 B601-RS + 可调末端负载）
    # ------------------------------------------------------------------

    def _build_tab_gravity(self, parent: ttk.Frame) -> None:
        tip = self._reg(tk.Label(
            parent,
            text=self.i18n.t("gc_tip"),
            justify=tk.LEFT,
            fg="#333333",
            font=("Microsoft YaHei UI", 9),
        ), "gc_tip")
        tip.pack(fill=tk.X, pady=(0, 8))

        # 模式与参数区
        cfg_box = self._reg(ttk.LabelFrame(parent, text=self.i18n.t("gc_frame_cfg"), padding=8), "gc_frame_cfg")
        cfg_box.pack(fill=tk.X, pady=(0, 8))

        row1 = ttk.Frame(cfg_box)
        row1.pack(fill=tk.X, pady=3)
        self._reg(ttk.Label(row1, text=""), "gc_mode").pack(side=tk.LEFT)
        self.v_gc_mode = tk.StringVar(value=str(self.settings.get("gc_mode", "velocity_lock")))
        cb_mode = ttk.Combobox(
            row1,
            textvariable=self.v_gc_mode,
            values=["velocity_lock", "basic"],
            width=14,
            state="readonly",
        )
        cb_mode.pack(side=tk.LEFT, padx=(4, 14))
        cb_mode.bind("<<ComboboxSelected>>", self._on_gc_mode_changed)

        self._reg(ttk.Label(row1, text=""), "gc_kp").pack(side=tk.LEFT)
        self.v_gc_kp = tk.StringVar(value=str(self.settings.get("gc_kp", "8.0")))
        ttk.Entry(row1, textvariable=self.v_gc_kp, width=7).pack(side=tk.LEFT, padx=(4, 10))

        self._reg(ttk.Label(row1, text=""), "gc_kd").pack(side=tk.LEFT)
        self.v_gc_kd = tk.StringVar(value=str(self.settings.get("gc_kd", "1.0")))
        ttk.Entry(row1, textvariable=self.v_gc_kd, width=7).pack(side=tk.LEFT, padx=(4, 10))

        self._reg(ttk.Label(row1, text=""), "gc_scale").pack(side=tk.LEFT)
        self.v_gc_scale = tk.StringVar(value=str(self.settings.get("gc_scale", "1.0")))
        ttk.Entry(row1, textvariable=self.v_gc_scale, width=7).pack(side=tk.LEFT, padx=(4, 0))

        row2 = ttk.Frame(cfg_box)
        row2.pack(fill=tk.X, pady=3)
        self._reg(ttk.Label(row2, text=""), "gc_payload").pack(side=tk.LEFT)
        self.v_gc_payload = tk.StringVar(value=str(self.settings.get("gc_payload", "0.0")))
        ttk.Entry(row2, textvariable=self.v_gc_payload, width=7).pack(side=tk.LEFT, padx=(4, 12))

        self._reg(ttk.Label(row2, text=""), "gc_payload_z").pack(side=tk.LEFT)
        self.v_gc_payload_z = tk.StringVar(value=str(self.settings.get("gc_payload_z", "0.08")))
        ttk.Entry(row2, textvariable=self.v_gc_payload_z, width=7).pack(side=tk.LEFT, padx=(4, 12))

        self._reg(ttk.Label(row2, text=""), "gc_trans").pack(side=tk.LEFT)
        self.v_gc_trans = tk.StringVar(value=str(self.settings.get("gc_trans", "0.6")))
        ttk.Entry(row2, textvariable=self.v_gc_trans, width=7).pack(side=tk.LEFT, padx=(4, 0))

        mode_hint = self._reg(tk.Label(
            cfg_box,
            text=self.i18n.t("gc_mode_hint"),
            fg="#555555",
            font=("Microsoft YaHei UI", 8),
        ), "gc_mode_hint")
        mode_hint.pack(anchor=tk.W, pady=(4, 0))

        # 控制按钮区
        btn_row = ttk.Frame(parent)
        btn_row.pack(fill=tk.X, pady=(2, 8))

        self.btn_gc_start = self._reg(tk.Button(
            btn_row,
            text=self.i18n.t("gc_btn_start"),
            command=self.on_start_gravity_comp,
            bg="#238636",
            fg="white",
            relief=tk.FLAT,
            padx=16,
            pady=7,
            font=("Microsoft YaHei UI", 10, "bold"),
            cursor="hand2",
        ), "gc_btn_start")
        self.btn_gc_start.pack(side=tk.LEFT, padx=(0, 8))

        self.btn_gc_stop = self._reg(tk.Button(
            btn_row,
            text=self.i18n.t("gc_btn_stop"),
            command=self.on_stop_gravity_comp,
            bg="#b06000",
            fg="white",
            relief=tk.FLAT,
            padx=16,
            pady=7,
            font=("Microsoft YaHei UI", 10, "bold"),
            cursor="hand2",
            state=tk.DISABLED,
        ), "gc_btn_stop")
        self.btn_gc_stop.pack(side=tk.LEFT, padx=(0, 12))

        self.lbl_gc_state = tk.Label(
            btn_row,
            text=self.i18n.t("gc_state_idle"),
            font=("Consolas", 10, "bold"),
            fg="#555555",
        )
        self.lbl_gc_state.pack(side=tk.LEFT)

        # 实时 6 轴重力前馈力矩读数区
        read_box = self._reg(ttk.LabelFrame(parent, text=self.i18n.t("gc_frame_read"), padding=8), "gc_frame_read")
        read_box.pack(fill=tk.X)

        self._gc_tau_labels: list[tk.Label] = []
        grid = ttk.Frame(read_box)
        grid.pack(fill=tk.X)
        for i in range(6):
            cell = ttk.Frame(grid, padding=(4, 2))
            cell.pack(side=tk.LEFT, expand=True, fill=tk.X)
            ttk.Label(cell, text=f"J{i + 1}", font=("Consolas", 9, "bold")).pack()
            lbl = tk.Label(cell, text="+0.000", font=("Consolas", 11), fg="#1f6feb")
            lbl.pack()
            self._gc_tau_labels.append(lbl)

    def _on_gc_mode_changed(self, _event=None) -> None:
        if self.v_gc_mode.get() == "basic":
            self.v_gc_kp.set("2.0")
            self.v_gc_kd.set("1.0")
        else:
            self.v_gc_kp.set("8.0")
            self.v_gc_kd.set("1.0")

    def _read_gc_params(self) -> tuple[str, float, float, float, float, float, float]:
        mode = self.v_gc_mode.get().strip() or "velocity_lock"
        kp = clamp(float(self.v_gc_kp.get().strip()), 0.0, 40.0)
        kd = clamp(float(self.v_gc_kd.get().strip()), 0.1, 8.0)
        scale = clamp(float(self.v_gc_scale.get().strip()), 0.0, 1.8)
        payload = clamp(float(self.v_gc_payload.get().strip()), 0.0, 2.0)
        payload_z = clamp(float(self.v_gc_payload_z.get().strip()), -0.1, 0.35)
        trans = clamp(float(self.v_gc_trans.get().strip()), 0.1, 3.0)
        return mode, kp, kd, scale, payload, payload_z, trans

    def on_start_gravity_comp(self) -> None:
        if self._gc_running:
            return
        if not self.bus.connected:
            messagebox.showwarning("未连接", "请先连接 CAN 总线。")
            return
        mids = [1, 2, 3, 4, 5, 6]
        with self.bus._state_lock:
            inactive = [m for m in mids if m not in self.bus.cmds or not self.bus.cmds[m].active]
        if inactive:
            messagebox.showwarning(
                "关节未启动",
                f"关节 {inactive} 尚未处于 MIT 运行状态。\n请先点击顶部「▶▶ 全部启动（保持当前位置）」使能全部 6 轴后再开启重力补偿。",
            )
            return
        try:
            mode, kp, kd, scale, payload, payload_z, trans = self._read_gc_params()
        except ValueError:
            messagebox.showerror("参数错误", "重力补偿参数必须为有效数字。")
            return

        self.settings.update({
            "gc_mode": mode,
            "gc_kp": str(kp),
            "gc_kd": str(kd),
            "gc_scale": str(scale),
            "gc_payload": str(payload),
            "gc_payload_z": str(payload_z),
            "gc_trans": str(trans),
        })

        # 停止其他序列/回零任务，保存原始刚性保持增益
        self._seq_stop.set()
        if self._homing:
            self.bus.cancel_motion()
        with self.bus._state_lock:
            self._gc_saved_gains = {
                m: (float(self.bus.cmds[m].kp), float(self.bus.cmds[m].kd))
                for m in mids
            }

        self._gc_params = (mode, kp, kd, scale, payload, payload_z, trans)
        self._gc_error_msg = None
        self._gc_ui_reset_needed = False
        self._gc_stop.clear()
        self._gc_running = True
        self._gc_lock_state = "STARTUP"
        self.btn_gc_start.configure(state=tk.DISABLED)
        self.btn_gc_stop.configure(state=tk.NORMAL)
        self.log(
            f"✔ 已开启重力补偿 (mode={mode}, kp={kp}, kd={kd}, scale={scale}, payload={payload} kg @ z={payload_z} m)"
        )
        self._gc_thread = threading.Thread(
            target=self._gravity_comp_worker,
            name="rs-gravity-comp",
            daemon=True,
        )
        self._gc_thread.start()

    def on_stop_gravity_comp(self) -> None:
        self._stop_gravity_comp(restore_hold=True)

    def _stop_gravity_comp(self, restore_hold: bool = True) -> None:
        if not self._gc_running and not self._gc_saved_gains:
            return
        was_running = self._gc_running
        self._gc_stop.set()
        self._gc_running = False
        self._gc_lock_state = "IDLE"

        t = self._gc_thread
        if t is not None and t.is_alive() and t is not threading.current_thread():
            t.join(timeout=0.35)

        # 无论正常停止、急停还是关闭窗口，都必须还原刚性 Kp/Kd 并清零前馈力矩，
        # 防止柔顺低 Kp 或残留重力前馈被持久化到 joints.json
        mids = [1, 2, 3, 4, 5, 6]
        with self.bus._state_lock:
            for m in mids:
                if m not in self.bus.cmds:
                    continue
                cmd = self.bus.cmds[m]
                if m in self._gc_saved_gains:
                    h_kp, h_kd = self._gc_saved_gains[m]
                    cmd.kp = h_kp
                    cmd.kd = h_kd
                cmd.vel = 0.0
                cmd.torque = 0.0
                if restore_hold and self.bus.connected and cmd.active:
                    cmd.base = float(self.bus.states[m].pos)
                    cmd.off = 0.0
        self._gc_saved_gains.clear()

        if restore_hold and was_running and self.bus.connected:
            self.log("⏹ 已停止重力补偿，恢复刚性保持当前姿态（前馈力矩已清零）。")

        if self._alive and threading.current_thread() is threading.main_thread():
            self.btn_gc_start.configure(state=tk.NORMAL)
            self.btn_gc_stop.configure(state=tk.DISABLED)
            self.lbl_gc_state.configure(text=self.i18n.t("gc_state_idle"), fg="#555555")
            self._select_joint(self._selected_id)
        else:
            self._gc_ui_reset_needed = True

    def _gravity_comp_worker(self) -> None:
        mids = [1, 2, 3, 4, 5, 6]
        try:
            with self.bus._state_lock:
                q_hold = [float(self.bus.states[m].pos) for m in mids]
            q_target = list(q_hold)
            q_prev = list(q_hold)
            qd_filt = [0.0] * 6
            integral = [0.0] * 6
            following = False
            quiet_since: Optional[float] = None
            t_start = time.perf_counter()
            t_prev = t_start

            # Velocity-lock thresholds aligned with 10_gravity_compensation_lock.py
            lin_rel, ang_rel = 0.04, 0.08
            lin_lock, ang_lock = 0.02, 0.04
            lock_settle = 0.15
            vel_tau = 0.03
            ki_val, int_lim = 1.0, 0.3

            while not self._gc_stop.is_set() and self.bus.connected:
                now = time.perf_counter()
                dt = max(1e-4, now - t_prev)
                t_prev = now

                mode, c_kp, c_kd, scale, payload, payload_z, trans = self._gc_params

                with self.bus._state_lock:
                    if any(m not in self.bus.cmds or not self.bus.cmds[m].active for m in mids):
                        break
                    q = [float(self.bus.states[m].pos) for m in mids]

                # Low-pass filtered finite-difference joint velocity
                if dt <= 0.1:
                    alpha = 1.0 - math.exp(-dt / vel_tau)
                    for i in range(6):
                        qd_raw = (q[i] - q_prev[i]) / dt
                        qd_filt[i] += alpha * (qd_raw - qd_filt[i])
                q_prev = list(q)

                tau_g = self._gc_model.compute_gravity(
                    q,
                    tau_scale=scale,
                    payload_mass=payload,
                    payload_com_link6=(0.0, 0.0, payload_z),
                )
                self._gc_last_tau = list(tau_g)

                # Smoothstep fade from hold gains to compliant gains
                ratio = clamp((now - t_start) / max(trans, 1e-4), 0.0, 1.0)
                blend = ratio * ratio * (3.0 - 2.0 * ratio)

                if blend < 1.0:
                    self._gc_lock_state = "STARTUP"
                    q_cmd = [q_hold[i] + blend * (q[i] - q_hold[i]) for i in range(6)]
                    tau_cmd = list(tau_g)
                    q_target = list(q)
                    integral = [0.0] * 6
                elif mode == "basic":
                    self._gc_lock_state = "COMPLIANT"
                    q_cmd = list(q)
                    tau_cmd = list(tau_g)
                else:
                    v_lin, v_ang = self._gc_model.compute_ee_speeds(q, qd_filt)
                    if not following:
                        if v_lin > lin_rel or v_ang > ang_rel:
                            following = True
                            quiet_since = None
                            integral = [0.0] * 6
                    else:
                        if v_lin < lin_lock and v_ang < ang_lock:
                            if quiet_since is None:
                                quiet_since = now
                            elif now - quiet_since >= lock_settle:
                                following = False
                                q_target = list(q)
                                integral = [0.0] * 6
                        else:
                            quiet_since = None

                    if following:
                        self._gc_lock_state = "FOLLOW"
                        q_target = list(q)
                        q_cmd = list(q)
                        tau_cmd = list(tau_g)
                    else:
                        self._gc_lock_state = "LOCKED"
                        q_cmd = list(q_target)
                        tau_cmd = [0.0] * 6
                        for i in range(6):
                            integral[i] = clamp(integral[i] + ki_val * (q_target[i] - q[i]) * dt, -int_lim, int_lim)
                            tau_cmd[i] = tau_g[i] + integral[i]

                with self.bus._state_lock:
                    for i, m in enumerate(mids):
                        if m not in self.bus.cmds or not self.bus.cmds[m].active:
                            continue
                        h_kp, h_kd = self._gc_saved_gains.get(m, (25.0, 3.0))
                        kp_i = h_kp + blend * (c_kp - h_kp)
                        kd_i = h_kd + blend * (c_kd - h_kd)
                        spec = MODELS[self.bus.states[m].model]
                        cmd = self.bus.cmds[m]
                        cmd.base = q_cmd[i]
                        cmd.off = 0.0
                        cmd.vel = 0.0
                        cmd.kp = kp_i
                        cmd.kd = kd_i
                        cmd.torque = clamp(tau_cmd[i], -spec.tq_max * 0.75, spec.tq_max * 0.75)

                time.sleep(0.01)
        except Exception as exc:
            self._gc_error_msg = f"⚠ 重力补偿线程异常：{exc}"
        finally:
            if not self._gc_stop.is_set():
                self._gc_running = False
                self._gc_lock_state = "IDLE"
                self._gc_ui_reset_needed = True

    def _refresh_gravity_readout(self) -> None:
        if not hasattr(self, "_gc_tau_labels"):
            return
        if self._gc_error_msg is not None:
            msg = self._gc_error_msg
            self._gc_error_msg = None
            self.log(msg)
        if self._gc_ui_reset_needed:
            self._gc_ui_reset_needed = False
            self.btn_gc_start.configure(state=tk.NORMAL)
            self.btn_gc_stop.configure(state=tk.DISABLED)
            self.lbl_gc_state.configure(text=self.i18n.t("gc_state_idle"), fg="#555555")
        try:
            self._gc_params = self._read_gc_params()
        except ValueError:
            pass
        if self._gc_running:
            tau = self._gc_last_tau
            state_colors = {
                "STARTUP": "#b06000",
                "COMPLIANT": "#238636",
                "LOCKED": "#1f6feb",
                "FOLLOW": "#238636",
            }
            self.lbl_gc_state.configure(
                text=f"状态：{self._gc_lock_state}",
                fg=state_colors.get(self._gc_lock_state, "#333333"),
            )
        elif self.bus.connected:
            try:
                with self.bus._state_lock:
                    q = [float(self.bus.states[m].pos) for m in (1, 2, 3, 4, 5, 6)]
                _, _, _, scale, payload, payload_z, _ = self._read_gc_params()
                tau = self._gc_model.compute_gravity(
                    q, tau_scale=scale, payload_mass=payload, payload_com_link6=(0.0, 0.0, payload_z)
                )
            except Exception:
                tau = [0.0] * 6
        else:
            tau = [0.0] * 6
        for i, lbl in enumerate(self._gc_tau_labels):
            lbl.configure(text=f"{tau[i]:+.3f}")

    # ------------------------------------------------------------------
    # 全局异常捕获与「报告错误 / 导出诊断包」功能
    # ------------------------------------------------------------------

    def _install_exception_hooks(self) -> None:
        def _record_exc(source: str, exc_type, exc_val, exc_tb) -> None:
            ts = datetime.now().strftime("%Y-%m-%d %H:%M:%S")
            tb_txt = "".join(traceback.format_exception(exc_type, exc_val, exc_tb))
            entry = f"[{ts}] ({source})\n{tb_txt.rstrip()}"
            self._recent_exceptions.append(entry)
            self.log(f"捕获未处理异常 ({source}): {exc_type.__name__}: {exc_val} — 可点击「报告错误」导出诊断。")

        self.root.report_callback_exception = lambda et, ev, tb: _record_exc("TkCallback", et, ev, tb)

        orig_thread_hook = getattr(threading, "excepthook", None)

        def _thread_hook(args) -> None:
            _record_exc(f"Thread:{getattr(args.thread, 'name', '?')}", args.exc_type, args.exc_value, args.exc_traceback)
            if orig_thread_hook is not None:
                try:
                    orig_thread_hook(args)
                except Exception:
                    pass

        threading.excepthook = _thread_hook

    def _build_report_text(self, user_note: str = "", markdown: bool = False) -> str:
        return build_diagnostic_report(
            self.bus,
            user_note=user_note,
            interface=self.v_iface.get(),
            channel=self.v_chan.get().strip(),
            bitrate=self.v_baud.get().strip(),
            logs=list(self._log_buffer),
            exceptions=list(self._recent_exceptions),
            settings_snapshot=dict(self.settings.data),
            markdown=markdown,
        )

    def on_report_error(self) -> None:
        t = self.i18n.t
        dlg = tk.Toplevel(self.root)
        dlg.title(t("bug_title"))
        dlg.geometry("760x560")
        dlg.transient(self.root)

        wrap = ttk.Frame(dlg, padding=10)
        wrap.pack(fill=tk.BOTH, expand=True)

        ttk.Label(wrap, text=t("bug_desc_lbl"), font=("Microsoft YaHei UI", 9, "bold")).pack(anchor=tk.W)
        txt_desc = tk.Text(wrap, height=4, wrap=tk.WORD, font=("Microsoft YaHei UI", 9))
        txt_desc.pack(fill=tk.X, pady=(4, 8))

        ttk.Label(wrap, text=t("bug_preview_lbl"), font=("Microsoft YaHei UI", 9, "bold")).pack(anchor=tk.W)
        txt_prev = tk.Text(
            wrap, height=18, wrap=tk.NONE, font=("Consolas", 8),
            bg="#12161b", fg="#d7e0ea",
        )
        sb_y = ttk.Scrollbar(wrap, command=txt_prev.yview)
        txt_prev.configure(yscrollcommand=sb_y.set)
        prev_frame = ttk.Frame(wrap)
        prev_frame.pack(fill=tk.BOTH, expand=True, pady=(4, 8))
        txt_prev.pack(in_=prev_frame, side=tk.LEFT, fill=tk.BOTH, expand=True)
        sb_y.pack(in_=prev_frame, side=tk.RIGHT, fill=tk.Y)

        preview_text = self._build_report_text(user_note="", markdown=False)
        txt_prev.insert("1.0", self._sanitize_tk_text(preview_text))
        txt_prev.configure(state=tk.DISABLED)

        def _do_export() -> None:
            note = txt_desc.get("1.0", tk.END).strip()
            content = self._build_report_text(user_note=note, markdown=False)
            rep_dir = self._base_dir / "bug_reports"
            rep_dir.mkdir(parents=True, exist_ok=True)
            default_name = f"RSStudio_bug_{datetime.now().strftime('%Y%m%d_%H%M%S')}.txt"
            path = filedialog.asksaveasfilename(
                parent=dlg,
                title=t("bug_btn_save"),
                initialdir=str(rep_dir),
                initialfile=default_name,
                defaultextension=".txt",
                filetypes=[("Text Report", "*.txt"), ("Markdown", "*.md")],
            )
            if not path:
                return
            is_md = path.lower().endswith(".md")
            out_txt = self._build_report_text(user_note=note, markdown=is_md)
            pathlib.Path(path).write_text(out_txt, encoding="utf-8")
            self.log(f"✔ 已导出错误诊断报告：{path}")
            messagebox.showinfo(t("bug_title"), f"Saved:\n{path}", parent=dlg)

        def _do_copy_md() -> None:
            note = txt_desc.get("1.0", tk.END).strip()
            md = self._build_report_text(user_note=note, markdown=True)
            self.root.clipboard_clear()
            self.root.clipboard_append(md)
            self.root.update()
            self.log("✔ 已复制 GitHub Issue Markdown 诊断报告到剪贴板。")
            messagebox.showinfo(t("bug_title"), "Copied to clipboard!", parent=dlg)

        btn_bar = ttk.Frame(wrap)
        btn_bar.pack(fill=tk.X)
        tk.Button(
            btn_bar, text=t("bug_btn_save"), command=_do_export,
            bg="#238636", fg="white", relief=tk.FLAT, padx=12, pady=5,
            font=("Microsoft YaHei UI", 9, "bold"), cursor="hand2"
        ).pack(side=tk.LEFT, padx=(0, 8))
        tk.Button(
            btn_bar, text=t("bug_btn_copy"), command=_do_copy_md,
            bg="#1f6feb", fg="white", relief=tk.FLAT, padx=12, pady=5,
            font=("Microsoft YaHei UI", 9, "bold"), cursor="hand2"
        ).pack(side=tk.LEFT, padx=(0, 8))
        ttk.Button(btn_bar, text=t("bug_btn_close"), command=dlg.destroy, width=10).pack(side=tk.RIGHT)

    # ------------------------------------------------------------------
    # 关闭清理
    # ------------------------------------------------------------------

    def on_close(self) -> None:
        self._alive = False
        self._stop_gravity_comp(restore_hold=False)
        self._seq_stop.set()
        try:
            self._save_all_settings()
        except Exception:
            pass
        if self._after_id is not None:
            try:
                self.root.after_cancel(self._after_id)
            except Exception:
                pass
            self._after_id = None
        try:
            self.bus.disconnect()
        except Exception:
            pass
        self.root.destroy()


# ---------------------------------------------------------------------------
# 命令行入口 & --selftest 自检
# ---------------------------------------------------------------------------

def run_selftest(
    interface: Optional[str] = None,
    channel: Optional[str] = None,
    bitrate: int = 1_000_000,
) -> int:
    iface = interface or ("pcan" if sys.platform == "win32" else "socketcan")
    chan = channel or ("PCAN_USBBUS1" if sys.platform == "win32" else "can0")
    out_path = _app_base_dir() / "selftest_result.txt"
    lines: list[str] = [
        f"Time: {datetime.now().isoformat(timespec='seconds')}",
        f"Python: {sys.version.split()[0]}",
        f"Platform: {sys.platform}",
        f"Frozen: {getattr(sys, 'frozen', False)}",
    ]
    if sys.platform == "win32":
        dll = setup_pcan_dll()
        lines.append(f"PCANBasic.dll: {dll or 'NOT FOUND'}")

    ok = True
    try:
        bus = RsBus(config_path=_app_base_dir() / "joints.json")
        # 校验默认拓扑
        topo = {m: bus.state(m).model for m in sorted(DEFAULT_TOPOLOGY)}
        lines.append(f"DefaultTopology: {topo}")
        try:
            bus.connect(interface=iface, channel=chan, bitrate=bitrate)
            found = bus.scan(id_list=[1, 2, 3, 4, 5, 6, 127], timeout=0.02)
            lines.append(f"CAN_OPEN: OK ({iface} / {chan} @ {bitrate})")
            lines.append(f"SCAN_FOUND: {found}")
            bus.disconnect()
        except Exception as exc:
            lines.append(f"CAN_OPEN: NO_HARDWARE_OR_ERROR ({exc})")
    except Exception as exc:
        ok = False
        lines.append(f"DRIVER_ERROR: {exc}")

    lines.append(f"RESULT={'OK' if ok else 'FAIL'}")
    out_path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return 0 if ok else 1


def main() -> int:
    parser = argparse.ArgumentParser(description="RS Studio 6 轴灵足电机调试上位机")
    parser.add_argument("--selftest", action="store_true", help="运行无界面自检并写出 selftest_result.txt")
    parser.add_argument("--interface", default=None, help="CAN 接口 (pcan / socketcan / gs_usb)")
    parser.add_argument("--channel", default=None, help="CAN 通道 (PCAN_USBBUS1 / can0)")
    parser.add_argument("--bitrate", type=int, default=1_000_000, help="CAN 波特率")
    args = parser.parse_args()

    if args.selftest:
        return run_selftest(interface=args.interface, channel=args.channel, bitrate=args.bitrate)

    setup_pcan_dll()
    root = tk.Tk()
    RsStudioApp(root)
    root.mainloop()
    return 0


if __name__ == "__main__":
    sys.exit(main())
