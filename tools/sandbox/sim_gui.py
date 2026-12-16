#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""mybot_sim 沙盒窗口。

窗口只是遥控器：所有配置都是 ~/mybot_sim 下的普通文件，
外部改了这里 2 秒后会自己重载；核心逻辑全在 simcore.py，
这个文件即使删掉也不影响命令行使用。
"""
import collections
import json
import os
import queue
import subprocess
import sys
import threading
import time
import tkinter as tk
from tkinter import messagebox

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import bench                                       # noqa: E402
import simcore                                     # noqa: E402

BG = "#171a1f"
PANEL = "#1e232a"
LINE = "#2b3138"
INK = "#e6edf3"
DIM = "#8b95a1"
GRIP = "#4b8bff"
GREEN = "#2ea043"
RED = "#d1453b"
GREY_BTN = "#2b3138"

FONT = ("Microsoft YaHei UI", 10)
FONT_S = ("Microsoft YaHei UI", 9)
FONT_T = ("Microsoft YaHei UI", 14, "bold")
MONO = ("DejaVu Sans Mono", 9)

SOURCES = ("全部", "探索", "导航", "打滑", "注入", "其它")
LOG_LIMIT = 5000


def classify_log_line(line):
    """把一行沙盒日志归类到 SOURCES 之一（无 UI 依赖，方便单测）。"""
    low = line.lower()
    if any(k in line for k in ("[fault]", "故障桥", "故障 ", "注入")) or "fault_bridge" in low:
        return "注入"
    if (any(k in line for k in ("[slip]", "打滑", "冻结", "解冻", "重锚", "重配准"))
            or any(k in low for k in ("slip_node", "slip_executor", "cmd_mux", "odom_guard"))):
        return "打滑"
    if "explore" in low:
        return "探索"
    if any(k in low for k in (
            "nav2", "amcl", "slam_toolbox", "ekf", "planner",
            "controller", "behavior_server", "bt_navigator", "lifecycle")):
        return "导航"
    return "其它"


def line_level_tag(line):
    low = line.lower()
    if "error" in low or "traceback" in low or "异常" in line or "失败" in line:
        return "err"
    if "warn" in low or "告警" in line:
        return "warn"
    if "收工" in line or "已保存" in line or "ready" in low or "编译完成" in line:
        return "ok"
    return ""


def world_to_canvas(x, y, w, h, pad=18, x_range=(0.0, 10.0), y_range=(0.0, 10.0)):
    """把世界坐标 (x, y)（Y 向上）映射到 Canvas 像素坐标（Y 向下）。"""
    x0, x1 = float(x_range[0]), float(x_range[1])
    y0, y1 = float(y_range[0]), float(y_range[1])
    span_x = max(x1 - x0, 1e-6)
    span_y = max(y1 - y0, 1e-6)
    usable_w = max(float(w) - 2.0 * pad, 1.0)
    usable_h = max(float(h) - 2.0 * pad, 1.0)
    scale = min(usable_w / span_x, usable_h / span_y)
    ox = (float(w) - span_x * scale) * 0.5
    oy = (float(h) - span_y * scale) * 0.5
    cx = ox + (float(x) - x0) * scale
    cy = float(h) - (oy + (float(y) - y0) * scale)
    return cx, cy


def series_to_canvas(points, w, h, pad=28, x_max=1.0, y_max=1.0):
    """把 [[t, val], ...] 映射到折线图 Canvas 像素坐标列表。"""
    if not points:
        return []
    xm = max(float(x_max), 1e-6)
    ym = max(float(y_max), 1e-6)
    usable_w = max(float(w) - 2.0 * pad, 1.0)
    usable_h = max(float(h) - 2.0 * pad, 1.0)
    out = []
    for t, val in points:
        cx = pad + (min(max(float(t), 0.0), xm) / xm) * usable_w
        cy = float(h) - pad - (min(max(float(val), 0.0), ym) / ym) * usable_h
        out.append((cx, cy))
    return out


class SandboxApp(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("mybot_sim · 沙盒")
        self.geometry("1400x880+40+40")
        self.minsize(1200, 760)
        self.configure(bg=BG)

        self._ensure_sandbox_ready()
        self.state_data = simcore.load_state()
        self.fault_vars = {}          # name -> (BooleanVar, {arg: (StringVar, default_val)})
        self.param_rows = []          # (file, path, kind, var)
        self.param_mtime = {}
        self.scenarios = []
        self._scenarios_snap = []
        self._faults_snap = {}
        self.log_path = None
        self.log_pos = 0
        self._log_lines = collections.deque(maxlen=LOG_LIMIT)
        self.log_filter = tk.StringVar(value="全部")
        self.log_search = tk.StringVar()
        self.only_err = tk.BooleanVar(value=False)
        self.auto_rviz = tk.BooleanVar(value=bool(self.state_data.get("auto_rviz", True)))
        self._rviz_proc = None
        self._auto_rviz_after_id = None
        self._telemetry_proc = None
        self._live_report_path = None
        self._live_report_mtime = 0.0
        self._live_poll_at = 0.0
        self._live_report = None
        self._compare_base = None
        self._compare_fault = None
        self._right_tab = "log"
        self._curve_mode = tk.StringVar(value="ate")
        self._ab_duration = tk.StringVar(value="120")
        self.running = False
        self._busy_task = False
        self._close_after_busy = False
        self._ui_queue = queue.Queue()

        self._build_top()
        self._build_status()      # 先占住底部，避免被 body 挤出去
        self._build_body()

        self.reload_scenarios()
        self.reload_params()
        self.reload_faults()
        self._load_saved_compare()
        self._redraw_compare()
        self._update_diag_badge()
        self._sync_initial_run_state()
        self.protocol("WM_DELETE_WINDOW", self.on_close)
        self.after(80, self._drain_ui_queue)
        self.after(300, self._poll)
        self.after(2000, self._watch_files)

    def _ensure_sandbox_ready(self):
        simcore.ensure_dirs()
        state = simcore.load_state()
        changed = "domain" not in state or "http_port" not in state
        simcore.alloc(state)
        if changed or not os.path.exists(simcore._state_path()):
            simcore.save_state(state)
        simcore.write_templates(force=False)
        simcore.seed_configs()

    def _sync_initial_run_state(self):
        pid = simcore.read_pid()
        if simcore.alive(pid):
            self.running = True
            scn = self.state_data.get("last_scenario") or "-"
            self.pill_state.configure(text="运行中", fg="white", bg=GREEN)
            self.status_left.configure(text="运行中 · %s（pid=%s）" % (scn, pid))
            self.log_path = self._latest_log()

    # ------------------------------------------------------------ 顶栏
    def _build_top(self):
        bar = tk.Frame(self, bg=BG)
        bar.pack(side="top", fill="x", padx=14, pady=10)

        tk.Label(bar, text="mybot_sim · 沙盒", bg=BG, fg=INK,
                 font=FONT_T).pack(side="left")

        self.pill_domain = self._pill(bar, "domain %s" % self.state_data.get("domain", 42))
        self.pill_port = self._pill(bar, "端口 %s" % self.state_data.get("http_port", 8180))
        self.pill_state = self._pill(bar, "未运行")

        for text, cmd, color in (
                ("重置", self.on_reset, GREY_BTN),
                ("清理", self.on_cleanup, GREY_BTN),
                ("同步源码", self.on_sync_src, GREY_BTN),
                ("重建", self.on_build, GREY_BTN),
                ("停止", self.on_stop, RED),
                ("启动", self.on_start, GREEN),
                ("RViz", self.on_rviz, GREY_BTN),
                ("源码", self.on_open_src, GREY_BTN),
                ("终端", self.on_open_terminal, GREY_BTN)):
            tk.Button(bar, text=text, command=cmd, bg=color, fg="white",
                      relief="flat", font=FONT_S, padx=12, pady=6,
                      activebackground=color, cursor="hand2").pack(side="right", padx=3)

        tk.Checkbutton(
            bar, text="自动开RViz", variable=self.auto_rviz,
            command=self._on_toggle_auto_rviz, bg=BG, fg=DIM,
            selectcolor=BG, activebackground=BG, activeforeground=INK,
            font=FONT_S, borderwidth=0, highlightthickness=0,
            cursor="hand2").pack(side="right", padx=(0, 6))

    def _pill(self, parent, text):
        lbl = tk.Label(parent, text=text, bg=GREY_BTN, fg=DIM, font=FONT_S,
                       padx=12, pady=5)
        lbl.pack(side="left", padx=6)
        return lbl

    # ------------------------------------------------------------ 主体
    def _build_body(self):
        body = tk.Frame(self, bg=BG)
        body.pack(side="top", fill="both", expand=True, padx=14, pady=(0, 8))
        body.columnconfigure(0, weight=0, minsize=540)
        body.columnconfigure(1, weight=1)
        body.rowconfigure(0, weight=1)

        left = tk.Frame(body, bg=BG)
        left.grid(row=0, column=0, sticky="nsew", padx=(0, 10))
        left.rowconfigure(3, weight=1)
        left.columnconfigure(0, weight=1)
        self._build_scenarios(left)
        self._build_faults(left)
        self._build_params(left)
        self._build_log(body)

    def _card(self, parent, title, hint="", row=None):
        outer = tk.Frame(parent, bg=PANEL, highlightbackground=LINE,
                         highlightthickness=1)
        if row is None:
            outer.pack(side="top", fill="x", pady=(0, 10))
        else:
            outer.grid(row=row, column=0, sticky="nsew", pady=(0, 10))
        head = tk.Frame(outer, bg=PANEL)
        head.pack(side="top", fill="x", padx=12, pady=(10, 4))
        tk.Label(head, text=title, bg=PANEL, fg=INK,
                 font=("Microsoft YaHei UI", 11, "bold")).pack(side="left")
        if hint:
            tk.Label(head, text=hint, bg=PANEL, fg=DIM, font=FONT_S).pack(side="right")
        return outer

    # 场景
    def _build_scenarios(self, parent):
        card = self._card(parent, "场景", "扫 scenarios/", row=1)
        self.scn_list = tk.Listbox(card, bg=PANEL, fg=INK, font=FONT_S,
                                   selectbackground=GRIP, selectforeground="white",
                                   highlightthickness=0, borderwidth=0, height=5,
                                   exportselection=False)
        self.scn_list.pack(side="top", fill="x", padx=12)

        cmd_row = tk.Frame(card, bg=PANEL)
        cmd_row.pack(side="top", fill="x", padx=12, pady=(8, 4))
        tk.Label(cmd_row, text="自由命令", bg=PANEL, fg=DIM, font=FONT_S).pack(side="left")
        self.cmd_var = tk.StringVar(value="ros2 node list")
        entry = tk.Entry(cmd_row, textvariable=self.cmd_var, bg="#141821", fg=INK,
                         insertbackground=INK, relief="flat", font=MONO)
        entry.pack(side="left", fill="x", expand=True, padx=8, ipady=3)
        entry.bind("<Return>", lambda e: self.on_command())
        tk.Button(cmd_row, text="执行", command=self.on_command, bg=GRIP, fg="white",
                  relief="flat", font=FONT_S, padx=14, cursor="hand2").pack(side="right")
        tk.Label(card, text="此框拥有 shell 权限（cwd=%s）" % simcore.ROOT,
                 bg=PANEL, fg="#c9635a", font=FONT_S, anchor="w").pack(
                     side="top", fill="x", padx=12, pady=(0, 10))

    # 参数
    def _build_params(self, parent):
        card = tk.Frame(parent, bg=PANEL, highlightbackground=LINE, highlightthickness=1)
        card.grid(row=3, column=0, sticky="nsew", pady=(0, 10))
        head = tk.Frame(card, bg=PANEL)
        head.pack(side="top", fill="x", padx=12, pady=(10, 4))
        tk.Label(head, text="参数", bg=PANEL, fg=INK,
                 font=("Microsoft YaHei UI", 11, "bold")).pack(side="left")
        tk.Label(head, text="扫 config/*.yaml（标量）", bg=PANEL, fg=DIM,
                 font=FONT_S).pack(side="right")
        wrap = tk.Frame(card, bg=PANEL)
        wrap.pack(side="top", fill="both", expand=True, padx=12, pady=(0, 4))
        self.param_canvas = tk.Canvas(wrap, bg=PANEL, highlightthickness=0, height=200)
        scroll = tk.Scrollbar(wrap, orient="vertical", command=self.param_canvas.yview)
        self.param_canvas.configure(yscrollcommand=scroll.set)
        self.param_canvas.pack(side="left", fill="both", expand=True)
        scroll.pack(side="right", fill="y")
        self.param_inner = tk.Frame(self.param_canvas, bg=PANEL)
        self._param_win = self.param_canvas.create_window(
            (0, 0), window=self.param_inner, anchor="nw")
        self.param_inner.bind(
            "<Configure>",
            lambda e: self.param_canvas.configure(scrollregion=self.param_canvas.bbox("all")))
        self.param_canvas.bind(
            "<Configure>",
            lambda e: self.param_canvas.itemconfigure(self._param_win, width=e.width))
        self._bind_mousewheel(self.param_canvas)
        self._bind_mousewheel(self.param_inner)

        row = tk.Frame(card, bg=PANEL)
        row.pack(side="bottom", fill="x", padx=12, pady=(6, 12))
        tk.Button(row, text="应用", command=self.on_apply_params, bg=GRIP, fg="white",
                  relief="flat", font=FONT_S, padx=14, cursor="hand2").pack(side="right", padx=(6, 0))
        tk.Button(row, text="恢复默认", command=self.on_reset_params, bg=GREY_BTN, fg=INK,
                  relief="flat", font=FONT_S, padx=10, cursor="hand2").pack(side="right")
        self.param_hint = tk.Label(row, text="改完点应用，或直接点「一键A/B自动对照」", bg=PANEL,
                                   fg=DIM, font=FONT_S)
        self.param_hint.pack(side="left")

    def _bind_mousewheel(self, widget):
        widget.bind("<MouseWheel>", self._on_param_wheel)
        widget.bind("<Button-4>", lambda e: self.param_canvas.yview_scroll(-1, "units"))
        widget.bind("<Button-5>", lambda e: self.param_canvas.yview_scroll(1, "units"))

    def _on_param_wheel(self, event):
        if event.delta:
            self.param_canvas.yview_scroll(-1 if event.delta > 0 else 1, "units")

    # 故障
    def _build_faults(self, parent):
        card = tk.Frame(parent, bg=PANEL, highlightbackground=LINE, highlightthickness=1)
        card.grid(row=2, column=0, sticky="nsew", pady=(0, 10))
        head = tk.Frame(card, bg=PANEL)
        head.pack(side="top", fill="x", padx=12, pady=(10, 4))
        tk.Label(head, text="故障注入", bg=PANEL, fg=INK,
                 font=("Microsoft YaHei UI", 11, "bold")).pack(side="left")
        tk.Button(head, text="无故障重跑", command=self.on_rerun_baseline,
                  bg=GRIP, fg="white", relief="flat", font=FONT_S,
                  padx=8, pady=2, cursor="hand2").pack(side="right", padx=(4, 0))
        tk.Button(head, text="清空故障", command=self.on_clear_faults,
                  bg=GREY_BTN, fg=INK, relief="flat", font=FONT_S,
                  padx=8, pady=2, cursor="hand2").pack(side="right")
        self.fault_wrap = tk.Frame(card, bg=PANEL)
        self.fault_wrap.pack(side="top", fill="both", expand=True, padx=12, pady=(0, 6))
        self.fault_canvas = tk.Canvas(self.fault_wrap, bg=PANEL, highlightthickness=0, height=165)
        f_scroll = tk.Scrollbar(self.fault_wrap, orient="vertical", command=self.fault_canvas.yview)
        self.fault_canvas.configure(yscrollcommand=f_scroll.set)
        self.fault_canvas.pack(side="left", fill="both", expand=True)
        f_scroll.pack(side="right", fill="y")
        self.fault_box = tk.Frame(self.fault_canvas, bg=PANEL)
        self._fault_win = self.fault_canvas.create_window((0, 0), window=self.fault_box, anchor="nw")
        self.fault_box.bind(
            "<Configure>",
            lambda e: self.fault_canvas.configure(scrollregion=self.fault_canvas.bbox("all")))
        self.fault_canvas.bind(
            "<Configure>",
            lambda e: self.fault_canvas.itemconfigure(self._fault_win, width=e.width))
        for w in (self.fault_canvas, self.fault_box):
            w.bind("<MouseWheel>", lambda e: self.fault_canvas.yview_scroll(-1 if e.delta > 0 else 1, "units"))
            w.bind("<Button-4>", lambda e: self.fault_canvas.yview_scroll(-1, "units"))
            w.bind("<Button-5>", lambda e: self.fault_canvas.yview_scroll(1, "units"))
        tk.Label(card, text="勾选即时生效（滚轮翻页）；「无故障重跑」可一键清空故障重跑对照",
                 bg=PANEL, fg=DIM, font=FONT_S, anchor="w").pack(
                     side="top", fill="x", padx=12, pady=(0, 10))

    # 日志与监控对照
    def _build_log(self, parent):
        card = tk.Frame(parent, bg=PANEL, highlightbackground=LINE, highlightthickness=1)
        card.grid(row=0, column=1, sticky="nsew")

        tabs = tk.Frame(card, bg=PANEL)
        tabs.pack(side="top", fill="x", padx=12, pady=(10, 6))
        self.btn_tab_log = tk.Button(
            tabs, text="实时日志", command=lambda: self._switch_right_tab("log"),
            bg=GRIP, fg="white", relief="flat", font=FONT_S, padx=14, pady=4,
            cursor="hand2")
        self.btn_tab_log.pack(side="left", padx=(0, 6))
        self.btn_tab_diag = tk.Button(
            tabs, text="链路诊断", command=lambda: self._switch_right_tab("diag"),
            bg=GREY_BTN, fg=DIM, relief="flat", font=FONT_S, padx=14, pady=4,
            cursor="hand2")
        self.btn_tab_diag.pack(side="left", padx=(0, 6))
        self.btn_tab_cmp = tk.Button(
            tabs, text="监控与对照", command=lambda: self._switch_right_tab("compare"),
            bg=GREY_BTN, fg=DIM, relief="flat", font=FONT_S, padx=14, pady=4,
            cursor="hand2")
        self.btn_tab_cmp.pack(side="left")

        self.right_stack = tk.Frame(card, bg=PANEL)
        self.right_stack.pack(side="top", fill="both", expand=True)

        # ---- Tab 1: 日志 ----
        self.log_pane = tk.Frame(self.right_stack, bg=PANEL)
        self.log_pane.pack(fill="both", expand=True)

        head = tk.Frame(self.log_pane, bg=PANEL)
        head.pack(side="top", fill="x", padx=12, pady=(2, 6))
        for name in SOURCES:
            tk.Radiobutton(head, text=name, value=name, variable=self.log_filter,
                           command=self._redraw_log, bg=PANEL, fg=DIM,
                           selectcolor=PANEL, activebackground=PANEL,
                           font=FONT_S, borderwidth=0,
                           highlightthickness=0).pack(side="left", padx=2)

        tk.Button(head, text="清空", command=self.on_clear_log, bg=GREY_BTN, fg=DIM,
                  relief="flat", font=FONT_S, padx=8, cursor="hand2").pack(side="right", padx=(6, 0))
        tk.Checkbutton(head, text="仅告警/错误", variable=self.only_err,
                       command=self._redraw_log, bg=PANEL, fg=DIM,
                       selectcolor=PANEL, activebackground=PANEL,
                       font=FONT_S, borderwidth=0,
                       highlightthickness=0).pack(side="right", padx=6)

        search = tk.Entry(head, textvariable=self.log_search, bg="#141821", fg=INK,
                          insertbackground=INK, relief="flat", width=16, font=FONT_S)
        search.pack(side="right", ipady=3)
        search.bind("<KeyRelease>", lambda e: self._redraw_log())
        tk.Label(head, text="关键字", bg=PANEL, fg=DIM, font=FONT_S).pack(side="right", padx=6)

        self.log_text = tk.Text(self.log_pane, bg="#0f1216", fg="#cfd8e3", font=MONO,
                                relief="flat", wrap="none", insertbackground=INK)
        self.log_text.pack(side="left", fill="both", expand=True, padx=(12, 0), pady=(0, 12))
        sb = tk.Scrollbar(self.log_pane, orient="vertical", command=self.log_text.yview)
        sb.pack(side="right", fill="y", pady=(0, 12), padx=(0, 4))
        self.log_text.configure(yscrollcommand=sb.set)
        self.log_text.tag_configure("err", foreground="#ff7b72")
        self.log_text.tag_configure("warn", foreground="#e3b341")
        self.log_text.tag_configure("ok", foreground="#7ee787")
        self.log_text.tag_configure("dim", foreground="#5c6672")
        self.log_text.insert("end", "还没有日志：点「启动」跑一个场景，这里会实时滚动。\n", "dim")
        self._placeholder = True

        # ---- Tab 2: 链路诊断（通信 / TF / 底层事件）----
        self.diag_pane = tk.Frame(self.right_stack, bg=PANEL)
        self._build_diag_pane(self.diag_pane)

        # ---- Tab 3: 监控与对照 ----
        self.compare_pane = tk.Frame(self.right_stack, bg=PANEL)
        self._build_compare_pane(self.compare_pane)

    def _build_compare_pane(self, parent):
        ctrl = tk.Frame(parent, bg=PANEL)
        ctrl.pack(side="top", fill="x", padx=12, pady=(2, 6))
        for text, cmd, color in (
                ("记为基线(A)", self.on_mark_baseline, GREY_BTN),
                ("记为故障组(B)", self.on_mark_fault, GREY_BTN),
                ("一键A/B自动对照", self.on_run_ab_compare, GREEN),
                ("清对照", self.on_clear_compare, GREY_BTN)):
            tk.Button(ctrl, text=text, command=cmd, bg=color, fg="white",
                      relief="flat", font=FONT_S, padx=10, pady=3,
                      cursor="hand2").pack(side="left", padx=(0, 5))

        tk.Label(ctrl, text="时长(s)", bg=PANEL, fg=DIM, font=FONT_S).pack(side="left", padx=(6, 2))
        dur_spin = tk.Spinbox(
            ctrl, from_=30, to=900, increment=30, textvariable=self._ab_duration,
            width=5, bg=GREY_BTN, fg=INK, buttonbackground=PANEL,
            insertbackground=INK, relief="flat", highlightthickness=0, font=FONT_S)
        dur_spin.pack(side="left", padx=(0, 8))

        tk.Radiobutton(ctrl, text="ATE(t)", value="ate", variable=self._curve_mode,
                       command=self._redraw_compare, bg=PANEL, fg=DIM,
                       selectcolor=PANEL, activebackground=PANEL,
                       font=FONT_S, borderwidth=0, highlightthickness=0).pack(side="right", padx=2)
        tk.Radiobutton(ctrl, text="覆盖率(t)", value="map", variable=self._curve_mode,
                       command=self._redraw_compare, bg=PANEL, fg=DIM,
                       selectcolor=PANEL, activebackground=PANEL,
                       font=FONT_S, borderwidth=0, highlightthickness=0).pack(side="right", padx=2)

        self.compare_info = tk.Label(
            parent, text="点「记为基线(A)」或「一键A/B自动对照」对比差异",
            bg=PANEL, fg=DIM, font=FONT_S, anchor="w")
        self.compare_info.pack(side="top", fill="x", padx=12, pady=(0, 4))

        # 指标差异表
        self.compare_table = tk.Frame(parent, bg="#141821", highlightbackground=LINE,
                                      highlightthickness=1)
        self.compare_table.pack(side="top", fill="x", padx=12, pady=(0, 8))

        # 三张可视化画布
        charts = tk.Frame(parent, bg=PANEL)
        charts.pack(side="top", fill="both", expand=True, padx=12, pady=(0, 12))
        charts.columnconfigure(0, weight=1)
        charts.columnconfigure(1, weight=1)
        charts.rowconfigure(0, weight=3)
        charts.rowconfigure(1, weight=2)

        self.canvas_traj = tk.Canvas(charts, bg="#0f1216", highlightbackground=LINE,
                                     highlightthickness=1, height=210)
        self.canvas_traj.grid(row=0, column=0, sticky="nsew", padx=(0, 6), pady=(0, 6))
        self.canvas_curve = tk.Canvas(charts, bg="#0f1216", highlightbackground=LINE,
                                      highlightthickness=1, height=210)
        self.canvas_curve.grid(row=0, column=1, sticky="nsew", pady=(0, 6))
        self.canvas_bars = tk.Canvas(charts, bg="#0f1216", highlightbackground=LINE,
                                     highlightthickness=1, height=150)
        self.canvas_bars.grid(row=1, column=0, columnspan=2, sticky="nsew")

        for cv in (self.canvas_traj, self.canvas_curve, self.canvas_bars):
            cv.bind("<Configure>", lambda e: self._redraw_compare())

    def _build_diag_pane(self, parent):
        self.diag_summary = tk.Label(
            parent, text="尚未采集：启动场景后自动监控核心话题频率/延迟、TF 坐标树与异常事件",
            bg=PANEL, fg=DIM, font=FONT_S, anchor="w")
        self.diag_summary.pack(side="top", fill="x", padx=12, pady=(2, 6))

        tk.Label(parent, text="底层话题通信状态（实时频率 / 时间戳延迟 / 断流检测）",
                 bg=PANEL, fg=DIM, font=("Microsoft YaHei UI", 9, "bold"),
                 anchor="w").pack(side="top", fill="x", padx=12, pady=(0, 2))
        self.diag_topics_frame = tk.Frame(
            parent, bg="#141821", highlightbackground=LINE, highlightthickness=1)
        self.diag_topics_frame.pack(side="top", fill="x", padx=12, pady=(0, 8))

        tk.Label(parent, text="TF 坐标树状态（发布频率 / 停更 / 里程计偏移与跳变）",
                 bg=PANEL, fg=DIM, font=("Microsoft YaHei UI", 9, "bold"),
                 anchor="w").pack(side="top", fill="x", padx=12, pady=(0, 2))
        self.diag_tfs_frame = tk.Frame(
            parent, bg="#141821", highlightbackground=LINE, highlightthickness=1)
        self.diag_tfs_frame.pack(side="top", fill="x", padx=12, pady=(0, 8))

        tk.Label(parent, text="底层异常诊断事件流（自动定位断流 / 延迟 / 尖刺 / TF 跳变 / 打滑切换）",
                 bg=PANEL, fg=DIM, font=("Microsoft YaHei UI", 9, "bold"),
                 anchor="w").pack(side="top", fill="x", padx=12, pady=(0, 2))
        ev_wrap = tk.Frame(parent, bg=PANEL)
        ev_wrap.pack(side="top", fill="both", expand=True, padx=12, pady=(0, 6))
        self.diag_events_text = tk.Text(
            ev_wrap, bg="#0f1216", fg="#cfd8e3", font=MONO,
            relief="flat", wrap="word", height=8)
        self.diag_events_text.pack(side="left", fill="both", expand=True)
        ev_sb = tk.Scrollbar(ev_wrap, orient="vertical", command=self.diag_events_text.yview)
        ev_sb.pack(side="right", fill="y")
        self.diag_events_text.configure(yscrollcommand=ev_sb.set)
        self.diag_events_text.tag_configure("err", foreground="#ff7b72")
        self.diag_events_text.tag_configure("warn", foreground="#e3b341")
        self.diag_events_text.tag_configure("ok", foreground="#7ee787")
        self.diag_events_text.tag_configure("info", foreground=DIM)

        tk.Label(
            parent,
            text="终端核验命令（点顶部「终端」）：ros2 topic hz /scan ｜ ros2 topic info -v /map ｜ ros2 run tf2_ros tf2_echo map base_link",
            bg=PANEL, fg=DIM, font=FONT_S, anchor="w"
        ).pack(side="bottom", fill="x", padx=12, pady=(0, 10))

    def _switch_right_tab(self, tab):
        self._right_tab = tab
        for pane in (self.log_pane, self.diag_pane, self.compare_pane):
            pane.pack_forget()
        for btn in (self.btn_tab_log, self.btn_tab_diag, self.btn_tab_cmp):
            btn.configure(bg=GREY_BTN, fg=DIM)
        if tab == "log":
            self.log_pane.pack(fill="both", expand=True)
            self.btn_tab_log.configure(bg=GRIP, fg="white")
        elif tab == "diag":
            self.diag_pane.pack(fill="both", expand=True)
            self.btn_tab_diag.configure(bg=GRIP, fg="white")
            self._redraw_diag()
        else:
            self.compare_pane.pack(fill="both", expand=True)
            self.btn_tab_cmp.configure(bg=GRIP, fg="white")
            self._redraw_compare()

    def _build_status(self):
        bar = tk.Frame(self, bg=BG)
        bar.pack(side="bottom", fill="x", padx=14, pady=(0, 10))
        self.status_left = tk.Label(bar, text="", bg=BG, fg=DIM, font=FONT_S, anchor="w")
        self.status_left.pack(side="left")
        self.status_right = tk.Label(
            bar, text="domain %s · cwd %s" % (self.state_data.get("domain", 42), simcore.ROOT),
            bg=BG, fg=DIM, font=FONT_S, anchor="e")
        self.status_right.pack(side="right")

    # ------------------------------------------------------------ 数据装载
    def reload_scenarios(self, keep_name=None):
        if keep_name is None:
            sel = self.scn_list.curselection()
            if sel and sel[0] < len(self.scenarios):
                keep_name = self.scenarios[sel[0]]["name"]
        self.scn_list.delete(0, "end")
        self.scenarios = simcore.list_scenarios()
        self._scenarios_snap = [item["name"] for item in self.scenarios]
        idx = 0
        for i, item in enumerate(self.scenarios):
            self.scn_list.insert("end", "  " + item["name"])
            if keep_name and item["name"] == keep_name:
                idx = i
        if self.scenarios:
            self.scn_list.selection_set(idx)

    def _refresh_param_mtimes(self):
        cfg_dir = os.path.join(simcore.ROOT, "config")
        mtimes = {}
        if os.path.isdir(cfg_dir):
            for name in os.listdir(cfg_dir):
                if name.endswith((".yaml", ".yml")):
                    try:
                        mtimes[name] = os.path.getmtime(os.path.join(cfg_dir, name))
                    except OSError:
                        pass
        self.param_mtime = mtimes

    def reload_params(self):
        for child in self.param_inner.winfo_children():
            child.destroy()
        self.param_rows = []
        current_file = None
        for row in simcore.list_params():
            if row["file"] != current_file:
                current_file = row["file"]
                lbl = tk.Label(self.param_inner, text=row["file"], bg=PANEL, fg=DIM,
                               font=("Microsoft YaHei UI", 9, "bold"), anchor="w")
                lbl.pack(side="top", fill="x", pady=(6, 2))
                self._bind_mousewheel(lbl)
            line = tk.Frame(self.param_inner, bg=PANEL)
            line.pack(side="top", fill="x", pady=1)
            self._bind_mousewheel(line)
            key_lbl = tk.Label(line, text="   " + str(row["key"]), bg=PANEL, fg=INK,
                               font=FONT_S, width=22, anchor="w")
            key_lbl.pack(side="left")
            self._bind_mousewheel(key_lbl)
            if row["kind"] in ("complex", "error"):
                val_lbl = tk.Label(line, text=str(row["value"]), bg=PANEL, fg="#c9635a",
                                   font=FONT_S, anchor="w")
                val_lbl.pack(side="left")
                self._bind_mousewheel(val_lbl)
                continue
            if row["kind"] == "bool":
                var = tk.BooleanVar(value=bool(row["value"]))
                chk = tk.Checkbutton(line, variable=var, bg=PANEL, fg=INK,
                                     selectcolor=PANEL, activebackground=PANEL,
                                     borderwidth=0, highlightthickness=0)
                chk.pack(side="left")
                self._bind_mousewheel(chk)
            else:
                var = tk.StringVar(value=str(row["value"]))
                entry = tk.Entry(line, textvariable=var, bg="#141821", fg=INK,
                                 insertbackground=INK, relief="flat", font=MONO, width=20)
                entry.pack(side="left", ipady=2)
                self._bind_mousewheel(entry)
            self.param_rows.append((row["file"], row["path"], row["kind"], var))
        self._refresh_param_mtimes()
        if not self.param_rows:
            tk.Label(self.param_inner, text="config/ 里还没有 yaml",
                     bg=PANEL, fg=DIM, font=FONT_S).pack(side="top", anchor="w", pady=6)

    def _read_faults_json(self):
        path = os.path.join(simcore.ROOT, "faults.json")
        try:
            with open(path, encoding="utf-8") as fh:
                data = json.load(fh)
            return data if isinstance(data, dict) else {}
        except Exception:
            return {}

    def _faults_dir_snapshot(self):
        snap = {}
        base = os.path.join(simcore.ROOT, "faults")
        if not os.path.isdir(base):
            return snap
        for name in sorted(os.listdir(base)):
            if not name.endswith(".py") or name.startswith("_"):
                continue
            try:
                snap[name] = os.path.getmtime(os.path.join(base, name))
            except OSError:
                pass
        return snap

    def reload_faults(self):
        for child in self.fault_box.winfo_children():
            child.destroy()
        self.fault_vars = {}
        saved = self._read_faults_json()
        self._faults_snap = self._faults_dir_snapshot()
        for item in simcore.list_faults():
            name = item["name"]
            active_args = saved.get(name) if isinstance(saved.get(name), dict) else None
            line = tk.Frame(self.fault_box, bg=PANEL)
            line.pack(side="top", fill="x", pady=1)
            var = tk.BooleanVar(value=(name in saved))
            tk.Checkbutton(line, variable=var, bg=PANEL, fg=INK, selectcolor=PANEL,
                           activebackground=PANEL, borderwidth=0,
                           highlightthickness=0,
                           command=self.on_fault_toggle).pack(side="left")
            label = item["label"] if item["label"] != name else name
            tk.Label(line, text=label, bg=PANEL, fg=INK, font=FONT_S,
                     width=12, anchor="w").pack(side="left")
            if item["error"]:
                tk.Label(line, text="载入失败：" + item["error"], bg=PANEL,
                         fg="#c9635a", font=FONT_S, anchor="w").pack(side="left")
            args = {}
            for arg, default in (item["args"] or {}).items():
                tk.Label(line, text=arg, bg=PANEL, fg=DIM, font=FONT_S).pack(side="left", padx=(6, 2))
                init_val = active_args.get(arg, default) if active_args is not None else default
                arg_var = tk.StringVar(value=str(init_val))
                entry = tk.Entry(line, textvariable=arg_var, bg="#141821", fg=INK,
                                 insertbackground=INK, relief="flat", font=MONO,
                                 width=8)
                entry.pack(side="left", ipady=1)
                entry.bind("<Return>", lambda e: self.on_fault_toggle())
                entry.bind("<FocusOut>", lambda e: self.on_fault_toggle())
                args[arg] = (arg_var, default)
            tk.Label(line, text=item["topic"] or "", bg=PANEL, fg=DIM,
                     font=FONT_S).pack(side="right", padx=6)
            self.fault_vars[name] = (var, args)

    # ------------------------------------------------------------ 后台线程工具
    def _drain_ui_queue(self):
        try:
            while True:
                try:
                    fn = self._ui_queue.get_nowait()
                except queue.Empty:
                    break
                try:
                    fn()
                except tk.TclError:
                    return
                except Exception as exc:                # noqa: BLE001
                    try:
                        self._append_line("[ui] 回调异常：%s" % exc)
                    except tk.TclError:
                        return
        finally:
            try:
                if self.winfo_exists():
                    self.after(80, self._drain_ui_queue)
            except tk.TclError:
                pass

    def _run_bg(self, label, fn, on_done=None):
        if self._busy_task:
            messagebox.showinfo("沙盒", "正在执行后台操作，请稍候")
            return False
        self._busy_task = True
        self.status_left.configure(text="%s…" % label)

        def _worker():
            err = None
            res = None
            try:
                res = fn()
            except BaseException as exc:                # noqa: BLE001
                err = exc if isinstance(exc, Exception) else RuntimeError(str(exc))
            finally:
                def _finish():
                    self._busy_task = False
                    if on_done:
                        on_done(res, err)
                    if self._close_after_busy:
                        self._close_after_busy = False
                        self.on_close()

                self._ui_queue.put(_finish)

        threading.Thread(target=_worker, daemon=True).start()
        return True

    def _log_async(self, text):
        self._ui_queue.put(lambda t=text: self._append_line(t))

    # ------------------------------------------------------------ 动作
    def _selected_scenario_name(self):
        sel = self.scn_list.curselection()
        if not sel or sel[0] >= len(self.scenarios):
            return None
        return self.scenarios[sel[0]]["name"]

    def _on_toggle_auto_rviz(self):
        state = simcore.load_state()
        state["auto_rviz"] = bool(self.auto_rviz.get())
        simcore.save_state(state)
        self.state_data = state

    def _rviz_running(self):
        return self._rviz_proc is not None and self._rviz_proc.poll() is None

    def _maybe_auto_rviz(self):
        self._auto_rviz_after_id = None
        if self.running:
            self.on_rviz(silent_if_running=True)

    def _start_scenario(self, name):
        self._stop_telemetry()
        try:
            simcore.do_run(type("A", (), {"scenario": name})())
        except SystemExit as error:
            messagebox.showerror("沙盒", str(error))
            return False
        self.state_data = simcore.load_state()
        self.log_path = self._latest_log()
        self.log_pos = 0
        self._log_lines.clear()
        self.log_text.delete("1.0", "end")
        self._placeholder = False
        self.running = True
        self.pill_state.configure(text="运行中", fg="white", bg=GREEN)
        self.status_left.configure(text="运行中 · %s" % name)
        self.write_faults_snapshot()
        if self.log_path:
            self._start_telemetry(os.path.dirname(self.log_path), name)
        if self.auto_rviz.get():
            if self._auto_rviz_after_id is not None:
                try:
                    self.after_cancel(self._auto_rviz_after_id)
                except tk.TclError:
                    pass
            self._auto_rviz_after_id = self.after(800, self._maybe_auto_rviz)
        return True

    def _start_telemetry(self, log_dir, scenario):
        live_path = os.path.join(log_dir, "live_report.json")
        try:
            if os.path.exists(live_path):
                os.remove(live_path)
        except OSError:
            pass
        self._live_report_path = live_path
        self._live_report_mtime = 0.0
        self._live_report = None
        domain = self.state_data.get("domain", 42)
        port = self.state_data.get("http_port", 8180)
        env = simcore.child_env(domain, port)
        bench_py = os.path.join(simcore.SANDBOX_DIR, "bench.py")
        cmd = [
            sys.executable, bench_py,
            "--no-run", "--seconds", "3600", "--warmup", "1",
            "--scenario", scenario, "--label", "当前运行",
            "--live-out", live_path,
        ]
        try:
            self._telemetry_proc = subprocess.Popen(
                cmd, env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                start_new_session=True)
        except Exception:                               # noqa: BLE001
            self._telemetry_proc = None

    def _stop_telemetry(self):
        proc = self._telemetry_proc
        self._telemetry_proc = None
        if proc is None or proc.poll() is not None:
            return
        try:
            proc.terminate()
            proc.wait(timeout=2.0)
        except Exception:                               # noqa: BLE001
            try:
                proc.kill()
            except Exception:                           # noqa: BLE001
                pass

    def on_start(self):
        if self.running:
            messagebox.showinfo("沙盒", "已经在跑了，先停止")
            return
        name = self._selected_scenario_name()
        if not name:
            messagebox.showwarning("沙盒", "先选一个场景")
            return
        self._start_scenario(name)

    def on_stop(self, on_stopped=None):
        if self._auto_rviz_after_id is not None:
            try:
                self.after_cancel(self._auto_rviz_after_id)
            except tk.TclError:
                pass
            self._auto_rviz_after_id = None
        self._stop_telemetry()

        def _done(_res, err):
            if err:
                still_up = simcore.alive(simcore.read_pid())
                self.running = still_up
                if still_up:
                    self.pill_state.configure(text="运行中", fg="white", bg=GREEN)
                else:
                    self.pill_state.configure(text="未运行", fg=DIM, bg=GREY_BTN)
                self.status_left.configure(text="停止失败：%s" % err)
                self._append_line("[stop] 停止异常：%s" % err)
            else:
                self.running = False
                self.pill_state.configure(text="未运行", fg=DIM, bg=GREY_BTN)
                self.status_left.configure(text="已停止")
                self._append_line("[stop] 场景已停止")
            if on_stopped and not self.running:
                on_stopped()

        return self._run_bg("正在停止场景", lambda: simcore.do_stop(type("A", (), {})()), _done)

    def on_cleanup(self):
        state = simcore.load_state()
        self.state_data = state
        domain = state.get("domain", 42)

        def _work():
            return simcore.cleanup_domain(domain)

        def _done(res, err):
            if err:
                self._append_line("[cleanup] 失败：%s" % err)
                self.status_left.configure(text="清理失败")
                return
            stopped, left = res
            if not simcore.alive(simcore.read_pid()):
                self.running = False
                self.pill_state.configure(text="未运行", fg=DIM, bg=GREY_BTN)
            msg = "清理 domain=%s：已停 %d 个残留，剩余 %d 个" % (domain, len(stopped), len(left))
            self._append_line("[cleanup] " + msg)
            self.status_left.configure(text=msg)

        self._run_bg("清理本沙盒残留", _work, _done)

    def on_build(self):
        def _work():
            return simcore.build_workspace(on_line=lambda ln: self._log_async("[build] " + ln))

        def _done(res, err):
            if err:
                self.status_left.configure(text="编译失败")
                messagebox.showerror("重建", str(err))
                return
            rc, _ = res
            if rc != 0:
                self.status_left.configure(text="编译失败（退出码 %d）" % rc)
                messagebox.showerror("重建", "colcon build 失败，退出码 %d（看日志）" % rc)
            else:
                self.status_left.configure(text="编译完成")
                self._append_line("[build] 编译完成")

        self._append_line("[build] 开始编译沙盒工作区…")
        self._run_bg("正在编译沙盒工作区", _work, _done)

    def on_sync_src(self):
        if not messagebox.askyesno(
                "同步源码",
                "会先自动把 ws/src 备份到 backup/，再用仓库源码覆盖 ws/src。继续？"):
            return

        def _work():
            return simcore.copy_src(simcore.SRC_DEFAULT)

        def _done(count, err):
            if err:
                self.status_left.configure(text="同步源码失败")
                messagebox.showerror("同步源码", str(err))
                return
            self._append_line("[sync] 源码已同步（%d 个文件），如需生效请点「重建」" % count)
            self.status_left.configure(text="源码已同步（%d 个文件）" % count)

        self._run_bg("正在同步源码", _work, _done)

    def on_reset(self):
        prompt = ("当前场景仍在运行，重置会先停止场景并清空编译产物与 data/（源码和场景保留）。继续？"
                  if self.running else "清空编译产物与 data/，源码和场景保留。继续？")
        if not messagebox.askyesno("重置", prompt):
            return

        def _done(_res, err):
            self.running = False
            self.pill_state.configure(text="未运行", fg=DIM, bg=GREY_BTN)
            if err:
                self.status_left.configure(text="重置失败")
                messagebox.showerror("重置", str(err))
                return
            self.status_left.configure(text="已清空编译产物、数据与故障配置")
            self.reload_faults()
            self._load_saved_compare()
            self._redraw_compare()
            messagebox.showinfo("重置", "已清空")

        self._stop_telemetry()
        self._run_bg("正在重置沙盒", lambda: simcore.do_reset(type("A", (), {})()), _done)

    def on_rviz(self, silent_if_running=False):
        if self._rviz_running():
            if not silent_if_running:
                self._append_line("[rviz] RViz 已在运行")
            return
        if not (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")):
            msg = "未检测到图形界面 DISPLAY/WAYLAND_DISPLAY，请在虚拟机桌面里打开"
            self._append_line("[rviz] " + msg)
            if not silent_if_running:
                messagebox.showwarning("RViz", msg)
            return
        state = simcore.load_state()
        self.state_data = state
        domain = state.get("domain", 42)
        env = simcore.child_env(domain, state.get("http_port", 8180))
        cmd = simcore.build_rviz_command(domain)
        try:
            proc = subprocess.Popen(
                cmd, env=env, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE,
                text=True, errors="replace", start_new_session=True)
            self._rviz_proc = proc
            self._append_line("[rviz] 已启动 RViz（ROS_DOMAIN_ID=%s，pid=%s）" % (domain, proc.pid))
            threading.Thread(
                target=self._watch_rviz_stderr, args=(proc,), daemon=True).start()
        except Exception as error:                    # noqa: BLE001
            self._append_line("[rviz] 启动 RViz 失败：%s" % error)
            if not silent_if_running:
                messagebox.showwarning("RViz", "启动 RViz 失败：%s" % error)

    def _watch_rviz_stderr(self, proc):
        tail = collections.deque(maxlen=15)
        try:
            if proc.stderr is not None:
                for raw in proc.stderr:
                    line = raw.rstrip("\r\n")
                    if not line:
                        continue
                    tail.append(line)
                    low = line.lower()
                    if any(k in low for k in (
                            "error", "warn", "fatal", "fail", "cannot",
                            "could not", "no display", "segmentation")):
                        self._log_async("[rviz] " + line)
            rc = proc.wait()
            if rc not in (0, -15, -2):
                for ln in tail:
                    if not any(k in ln.lower() for k in ("error", "warn", "fatal")):
                        self._log_async("[rviz] " + ln)
                self._log_async("[rviz] RViz 异常退出（退出码 %d）" % rc)
        except Exception:                           # noqa: BLE001
            pass

    def on_command(self):
        text = self.cmd_var.get().strip()
        if not text:
            return
        state = simcore.load_state()
        self.state_data = state
        domain = state.get("domain", 42)
        env = simcore.child_env(domain, state.get("http_port", 8180))
        script = simcore.ros_env_prefix(domain) + "\n" + text

        def _work():
            try:
                out = subprocess.run(["bash", "-c", script], env=env, cwd=simcore.ROOT,
                                     capture_output=True, text=True, timeout=20)
                return (out.stdout or "") + (out.stderr or "")
            except subprocess.TimeoutExpired:
                return "（超时 20 秒，命令可能还在跑）"

        def _done(body, err):
            stamp = time.strftime("%H:%M:%S")
            if err:
                body = "执行失败：%s" % err
            self._append_line("%s [command] %s\n%s" % (stamp, text, (body or "").strip()[:4000]))
            self.status_left.configure(text="命令已执行")

        self._run_bg("执行自由命令", _work, _done)

    def on_apply_params(self):
        changed = []
        for filename, path, kind, var in self.param_rows:
            try:
                old, new = simcore.set_param(filename, path, var.get())
                if str(old) != str(new):
                    changed.append("%s %s: %s → %s" % (filename, path, old, new))
            except Exception as error:            # noqa: BLE001
                messagebox.showerror("参数", "写 %s 失败：%s" % (path, error))
                return
        self._refresh_param_mtimes()
        self.write_faults_snapshot()
        self.param_hint.configure(
            text=("已应用 %d 项，重启场景后生效" % len(changed)) if changed else "没有改动")
        for line in changed:
            self._append_line("[params] " + line)
        if changed and self.running:
            scn = self.state_data.get("last_scenario") or self._selected_scenario_name()
            if scn and messagebox.askyesno("参数已更新", "是否立即重启场景「%s」使参数生效？" % scn):
                self.on_stop(on_stopped=lambda s=scn: self._start_scenario(s))

    def on_reset_params(self):
        restored = simcore.restore_default_configs()
        self.reload_params()
        self._refresh_param_mtimes()
        if restored:
            self.param_hint.configure(text="已恢复默认参数（%s）" % ", ".join(restored))
            self._append_line("[params] 已恢复出厂默认参数：%s" % ", ".join(restored))
        else:
            self.param_hint.configure(text="未找到默认配置源")

    def on_fault_toggle(self):
        """勾选/改参数即时写 faults.json —— 故障桥 1 秒内自己重载，不用重启。"""
        active = self.write_faults_snapshot()
        if active:
            self._append_line("[fault] 已启用：%s" % json.dumps(active, ensure_ascii=False))
        else:
            self._append_line("[fault] 已全部关闭")

    def on_clear_faults(self):
        """一键取消全部故障勾选并恢复默认参数，立即写空 faults.json。"""
        for _name, (var, args) in self.fault_vars.items():
            var.set(False)
            for _k, (str_var, default) in args.items():
                str_var.set(str(default))
        self.write_faults_snapshot()
        self._append_line("[fault] 已清空所有故障并恢复默认参数")
        self.status_left.configure(text="已清空所有故障")

    def on_rerun_baseline(self):
        """恢复到未注入故障前的干净初始状态（清故障 + 重启场景）。"""
        scn = self.state_data.get("last_scenario") or self._selected_scenario_name()
        if not scn:
            messagebox.showwarning("无故障重跑", "请先选择一个场景")
            return
        self.on_clear_faults()
        if self.running:
            self._append_line("[baseline] 正在停止当前场景并以无故障状态重跑：%s" % scn)
            self.on_stop(on_stopped=lambda s=scn: self._start_scenario(s))
        else:
            self._append_line("[baseline] 以无故障状态启动：%s" % scn)
            self._start_scenario(scn)

    # ------------------------------------------------------------ 对照与图表
    def _compare_path(self, kind):
        return os.path.join(simcore.ROOT, "data", "compare_%s.json" % kind)

    def _load_saved_compare(self):
        for attr, kind in (("_compare_base", "baseline"), ("_compare_fault", "fault")):
            path = self._compare_path(kind)
            try:
                with open(path, encoding="utf-8") as fh:
                    setattr(self, attr, json.load(fh))
            except Exception:                           # noqa: BLE001
                setattr(self, attr, None)

    def on_mark_baseline(self):
        rep = self._live_report
        if not rep:
            messagebox.showinfo("基线", "还没有实时采集数据：请先启动场景运行几秒后再记为基线(A)")
            return
        snap = json.loads(json.dumps(rep))
        snap.setdefault("meta", {})["label"] = "基线(A)"
        bench._write_json_atomic(self._compare_path("baseline"), snap)
        self._compare_base = snap
        self._append_line("[compare] 已记录当前运行为基线(A)")
        self._redraw_compare()

    def on_mark_fault(self):
        rep = self._live_report
        if not rep:
            messagebox.showinfo("故障组", "还没有实时采集数据：请先启动场景运行几秒后再记为故障组(B)")
            return
        snap = json.loads(json.dumps(rep))
        snap.setdefault("meta", {})["label"] = "故障组(B)"
        bench._write_json_atomic(self._compare_path("fault"), snap)
        self._compare_fault = snap
        self._append_line("[compare] 已记录当前运行为故障组(B)")
        self._redraw_compare()

    def on_clear_compare(self):
        for kind in ("baseline", "fault"):
            path = self._compare_path(kind)
            if os.path.exists(path):
                try:
                    os.remove(path)
                except OSError:
                    pass
        self._compare_base = None
        self._compare_fault = None
        self._redraw_compare()

    def on_run_ab_compare(self):
        if self.running:
            messagebox.showwarning("一键A/B对照", "当前场景正在运行，请先点「停止」再启动自动对照")
            return
        scn = self._selected_scenario_name()
        if not scn:
            messagebox.showwarning("一键A/B对照", "请先选择一个场景")
            return
        # 自动同步左侧参数框里尚未点「应用」的改动，避免用户忘了点应用
        for filename, path, _kind, var in self.param_rows:
            try:
                simcore.set_param(filename, path, var.get())
            except Exception:                           # noqa: BLE001
                pass
        self._refresh_param_mtimes()

        user_faults = self.write_faults_snapshot()
        param_diffs = simcore.diff_params_from_default()
        if not user_faults and not param_diffs:
            hint = (
                "请先执行以下任一操作，再点「一键A/B自动对照」：\n"
                "  1) 在左侧「故障注入」勾选至少一项故障（对照：无故障基线 A vs 故障组 B）；\n"
                "  2) 在左侧「参数」修改任意参数（对照：出厂默认参数 A vs 修改后参数 B）。"
            )
            if scn.endswith("_slip.sh"):
                hint += "\n\n提示：*_slip.sh 场景自带底盘打滑，两轮都会触发内置打滑；如需纯无故障基线，建议改选不含 _slip 的对应场景。"
            messagebox.showinfo("一键A/B对照", hint)
            return

        param_mode = (not user_faults) and bool(param_diffs)
        try:
            seconds = max(15, min(900, int(float(self._ab_duration.get().strip()))))
        except ValueError:
            seconds = 120
        self._ab_duration.set(str(seconds))
        base_out = self._compare_path("baseline")
        fault_out = self._compare_path("fault")
        state = simcore.load_state()
        env = simcore.child_env(state.get("domain", 42), state.get("http_port", 8180))
        bench_py = os.path.join(simcore.SANDBOX_DIR, "bench.py")
        user_cfg_snap = simcore.snapshot_configs() if param_mode else None
        diff_desc = ", ".join("%s:%s→%s" % (k, dv, cv) for _, k, dv, cv in param_diffs[:3])
        if len(param_diffs) > 3:
            diff_desc += " 等%d项" % len(param_diffs)

        def _work():
            try:
                if param_mode:
                    self._log_async("[A/B参数] 1/2 正在跑默认参数基线(A)：%s（%d s）…" % (scn, seconds))
                    simcore.clear_faults()
                    simcore.restore_default_configs()
                    r1 = subprocess.run(
                        [sys.executable, bench_py, "--scenario", scn,
                         "--seconds", str(seconds), "--warmup", "4",
                         "--label", "默认参数(A)", "--series-out", base_out],
                        env=env, capture_output=True, text=True, timeout=seconds + 90)
                    if r1.returncode != 0:
                        raise RuntimeError("默认参数(A)运行失败：%s" % (r1.stderr or r1.stdout)[-400:])

                    self._log_async("[A/B参数] 2/2 正在跑新参数组(B)：%s（%s，%d s）…"
                                    % (scn, diff_desc, seconds))
                    simcore.restore_configs(user_cfg_snap)
                    r2 = subprocess.run(
                        [sys.executable, bench_py, "--scenario", scn,
                         "--seconds", str(seconds), "--warmup", "4",
                         "--label", "新参数(B: %s)" % diff_desc, "--series-out", fault_out],
                        env=env, capture_output=True, text=True, timeout=seconds + 90)
                    if r2.returncode != 0:
                        raise RuntimeError("新参数(B)运行失败：%s" % (r2.stderr or r2.stdout)[-400:])
                else:
                    self._log_async("[A/B] 1/2 正在跑无故障基线(A)：%s（%d s）…" % (scn, seconds))
                    simcore.clear_faults()
                    r1 = subprocess.run(
                        [sys.executable, bench_py, "--scenario", scn,
                         "--seconds", str(seconds), "--warmup", "4",
                         "--label", "无故障基线(A)", "--series-out", base_out],
                        env=env, capture_output=True, text=True, timeout=seconds + 90)
                    if r1.returncode != 0:
                        raise RuntimeError("基线(A)运行失败：%s" % (r1.stderr or r1.stdout)[-400:])

                    self._log_async("[A/B] 2/2 正在跑故障组(B)：%s（故障=%s，%d s）…"
                                    % (scn, list(user_faults.keys()) or "场景内置打滑", seconds))
                    fpath = os.path.join(simcore.ROOT, "faults.json")
                    with open(fpath + ".tmp", "w", encoding="utf-8") as fh:
                        json.dump(user_faults, fh, ensure_ascii=False, indent=2)
                    os.replace(fpath + ".tmp", fpath)
                    r2 = subprocess.run(
                        [sys.executable, bench_py, "--scenario", scn,
                         "--seconds", str(seconds), "--warmup", "4",
                         "--label", "故障组(B)", "--series-out", fault_out],
                        env=env, capture_output=True, text=True, timeout=seconds + 90)
                    if r2.returncode != 0:
                        raise RuntimeError("故障组(B)运行失败：%s" % (r2.stderr or r2.stdout)[-400:])
            finally:
                if param_mode and user_cfg_snap is not None:
                    try:
                        simcore.restore_configs(user_cfg_snap)
                    except OSError:
                        pass
                fpath = os.path.join(simcore.ROOT, "faults.json")
                try:
                    with open(fpath + ".tmp", "w", encoding="utf-8") as fh:
                        json.dump(user_faults, fh, ensure_ascii=False, indent=2)
                    os.replace(fpath + ".tmp", fpath)
                except OSError:
                    pass

        def _done(_res, err):
            if err:
                self.status_left.configure(text="A/B 对照失败")
                self._append_line("[A/B] 失败：%s" % err)
                messagebox.showerror("一键A/B对照", str(err))
                return
            self._load_saved_compare()
            self._update_diag_badge()
            self._switch_right_tab("compare")
            self.status_left.configure(text="A/B 对照完成（已生成差异表与图表）")
            self._append_line("[A/B] 对照完成，已切换到「监控与对照」查看差异")

        self._run_bg("正在执行一键A/B自动对照（共约 %d 秒）" % (seconds * 2 + 12), _work, _done)

    def _redraw_compare(self):
        if not hasattr(self, "compare_table"):
            return
        base = self._compare_base
        fault = self._compare_fault or self._live_report
        if base and fault:
            bm = base.get("meta") or {}
            fm = fault.get("meta") or {}
            fnames = "+".join(sorted((fm.get("faults") or {}).keys())) or "无/场景内置"
            self.compare_info.configure(
                text="对照：%s（%s） vs %s（故障：%s）"
                % (bm.get("label", "A"), bm.get("scenario", "-"),
                   fm.get("label", "B"), fnames))
        elif fault:
            fm = fault.get("meta") or {}
            fnames = "+".join(sorted((fm.get("faults") or {}).keys())) or "无"
            self.compare_info.configure(
                text="实时监控：%s（故障：%s，已采 %.0f s）｜点「记为基线(A)」或「一键A/B自动对照」对比差异"
                % (fm.get("scenario", "-"), fnames, float(fm.get("elapsed_s", 0.0))))
        else:
            self.compare_info.configure(
                text="暂无数据：启动场景即可实时监控，或点「一键A/B自动对照」自动生成基线与故障差异")

        for child in self.compare_table.winfo_children():
            child.destroy()
        rows = bench.compare_reports(base, fault) if (base or fault) else []
        headers = ("指标", "无故障基线 (A)", "故障/当前 (B)", "差异 (B - A)")
        for col, title in enumerate(headers):
            tk.Label(self.compare_table, text=title, bg="#141821", fg=DIM,
                     font=("Microsoft YaHei UI", 9, "bold"), anchor="w" if col == 0 else "e",
                     padx=8, pady=3).grid(row=0, column=col, sticky="ew")
        self.compare_table.columnconfigure(0, weight=2)
        for c in (1, 2, 3):
            self.compare_table.columnconfigure(c, weight=1)

        color_map = {"worse": "#ff7b72", "better": "#7ee787", "same": DIM, "info": DIM}
        shown_rows = [r for r in rows if r["base"] is not None or r["fault"] is not None][:12]
        for idx, r in enumerate(shown_rows, start=1):
            d = r["digits"]
            fmt = "%%.%df%%s" % d
            btxt = (fmt % (r["base"], r["unit"])) if r["base"] is not None else "-"
            ftxt = (fmt % (r["fault"], r["unit"])) if r["fault"] is not None else "-"
            if r["delta"] is None:
                dtxt = "-"
            else:
                dtxt = ("%%+.%df%%s" % d) % (r["delta"], r["unit"])
                if r["delta_pct"] is not None:
                    dtxt += " (%+.0f%%)" % r["delta_pct"]
            tk.Label(self.compare_table, text=r["label"], bg="#141821", fg=INK,
                     font=FONT_S, anchor="w", padx=8, pady=1).grid(row=idx, column=0, sticky="ew")
            tk.Label(self.compare_table, text=btxt, bg="#141821", fg="#7ee787",
                     font=MONO, anchor="e", padx=8, pady=1).grid(row=idx, column=1, sticky="ew")
            tk.Label(self.compare_table, text=ftxt, bg="#141821", fg="#f0883e",
                     font=MONO, anchor="e", padx=8, pady=1).grid(row=idx, column=2, sticky="ew")
            tk.Label(self.compare_table, text=dtxt, bg="#141821",
                     fg=color_map.get(r["status"], DIM), font=MONO,
                     anchor="e", padx=8, pady=1).grid(row=idx, column=3, sticky="ew")

        self._draw_traj_canvas(base, fault)
        self._draw_curve_canvas(base, fault)
        self._draw_bars_canvas(rows)

    def _update_diag_badge(self):
        rep = self._live_report or self._compare_fault
        diag = (rep or {}).get("diagnostics") or {}
        bad = sum(
            1 for r in (diag.get("topics") or []) + (diag.get("tfs") or [])
            if r.get("status") in ("err", "warn")
        )
        if hasattr(self, "btn_tab_diag"):
            self.btn_tab_diag.configure(
                text=("链路诊断 (⚠%d)" % bad) if bad else "链路诊断")

    def _redraw_diag(self):
        if not hasattr(self, "diag_topics_frame"):
            return
        rep = self._live_report or self._compare_fault
        diag = (rep or {}).get("diagnostics") or {}
        topics = diag.get("topics") or []
        tfs = diag.get("tfs") or []
        events = diag.get("events") or []
        summary = diag.get("summary") or "尚未采集：启动场景后自动监控核心话题频率/延迟、TF 坐标树与异常事件"
        has_err = any(r.get("status") == "err" for r in topics + tfs)
        has_warn = any(r.get("status") == "warn" for r in topics + tfs)
        sum_fg = "#ff7b72" if has_err else ("#e3b341" if has_warn else ("#7ee787" if topics else DIM))
        self.diag_summary.configure(text=summary, fg=sum_fg)

        status_style = {
            "ok": ("● 正常", "#7ee787"),
            "warn": ("▲ 降级", "#e3b341"),
            "err": ("✖ 异常", "#ff7b72"),
            "idle": ("○ 待机", DIM),
        }

        for child in self.diag_topics_frame.winfo_children():
            child.destroy()
        t_headers = ("状态", "话题", "作用", "频率", "延迟", "停滞", "说明")
        for c, h in enumerate(t_headers):
            tk.Label(
                self.diag_topics_frame, text=h, bg="#141821", fg=DIM,
                font=("Microsoft YaHei UI", 9, "bold"),
                anchor="w" if c in (0, 1, 2, 6) else "e", padx=6, pady=2
            ).grid(row=0, column=c, sticky="ew")
        self.diag_topics_frame.columnconfigure(1, weight=2)
        self.diag_topics_frame.columnconfigure(6, weight=3)
        for idx, r in enumerate(topics, start=1):
            st_txt, st_fg = status_style.get(r.get("status"), ("-", DIM))
            hz_txt = ("%.1f Hz" % r["hz"]) if r.get("count") else "-"
            lag_txt = ("%.0f ms" % r["lag_ms"]) if r.get("lag_ms") is not None else "-"
            stale_txt = ("%.1f s" % r["stale_s"]) if r.get("stale_s") is not None else "-"
            vals = (st_txt, r.get("topic", ""), r.get("label", ""), hz_txt, lag_txt, stale_txt, r.get("note", ""))
            for c, val in enumerate(vals):
                fg = st_fg if c in (0, 6) else (INK if c in (1, 2) else "#cfd8e3")
                tk.Label(
                    self.diag_topics_frame, text=val, bg="#141821", fg=fg,
                    font=MONO if c in (1, 3, 4, 5) else FONT_S,
                    anchor="w" if c in (0, 1, 2, 6) else "e", padx=6, pady=1
                ).grid(row=idx, column=c, sticky="ew")

        for child in self.diag_tfs_frame.winfo_children():
            child.destroy()
        tf_headers = ("状态", "TF 变换", "频率", "停滞", "累计偏移", "最近跳变", "说明")
        for c, h in enumerate(tf_headers):
            tk.Label(
                self.diag_tfs_frame, text=h, bg="#141821", fg=DIM,
                font=("Microsoft YaHei UI", 9, "bold"),
                anchor="w" if c in (0, 1, 6) else "e", padx=6, pady=2
            ).grid(row=0, column=c, sticky="ew")
        self.diag_tfs_frame.columnconfigure(1, weight=2)
        self.diag_tfs_frame.columnconfigure(6, weight=3)
        for idx, r in enumerate(tfs, start=1):
            st_txt, st_fg = status_style.get(r.get("status"), ("-", DIM))
            hz_txt = "static" if r.get("static") else (("%.1f Hz" % r["hz"]) if r.get("stale_s") is not None else "-")
            stale_txt = "0.0 s" if r.get("static") else (("%.1f s" % r["stale_s"]) if r.get("stale_s") is not None else "-")
            norm_txt = ("%.2f m" % r["norm_m"]) if r.get("norm_m") is not None else "-"
            jump_txt = ("%.2f m" % r["jump_m"]) if r.get("jump_m") is not None else "-"
            vals = (st_txt, r.get("edge", ""), hz_txt, stale_txt, norm_txt, jump_txt, r.get("note", ""))
            for c, val in enumerate(vals):
                fg = st_fg if c in (0, 6) else (INK if c == 1 else "#cfd8e3")
                tk.Label(
                    self.diag_tfs_frame, text=val, bg="#141821", fg=fg,
                    font=MONO if c in (1, 2, 3, 4, 5) else FONT_S,
                    anchor="w" if c in (0, 1, 6) else "e", padx=6, pady=1
                ).grid(row=idx, column=c, sticky="ew")

        self.diag_events_text.delete("1.0", "end")
        if not events:
            self.diag_events_text.insert("end", "暂无异常事件（注入故障或发生 TF 漂移/断流时会自动记录在此）\n", "info")
        else:
            for ev in events:
                line = "[+%5.1fs] [%s] %s\n" % (
                    float(ev.get("t_rel", 0.0)), ev.get("category", "系统"), ev.get("msg", ""))
                self.diag_events_text.insert("end", line, ev.get("level", "info"))
            self.diag_events_text.see("end")

    def _draw_traj_canvas(self, base, fault):
        cv = self.canvas_traj
        cv.delete("all")
        w = max(cv.winfo_width(), 260)
        h = max(cv.winfo_height(), 180)
        cv.create_text(10, 10, text="2D 轨迹对比（蓝=真值 绿=基线 橙=故障/当前）",
                       fill=DIM, font=FONT_S, anchor="nw")
        pad = 24
        # 10m x 10m 沙盒房间轮廓（外墙 + 中间带门洞隔断 + 两个障碍块）
        x0, y0 = world_to_canvas(0.0, 10.0, w, h, pad)
        x1, y1 = world_to_canvas(10.0, 0.0, w, h, pad)
        cv.create_rectangle(x0, y0, x1, y1, outline="#3a424d", width=2)
        for rx0, ry0, rx1, ry1 in (
                (5.0, 0.1, 5.1, 4.0), (5.0, 5.2, 5.1, 9.9),
                (2.6, 2.4, 3.4, 3.2), (7.0, 6.0, 7.8, 7.6)):
            ax, ay = world_to_canvas(rx0, ry1, w, h, pad)
            bx, by = world_to_canvas(rx1, ry0, w, h, pad)
            cv.create_rectangle(ax, ay, bx, by, fill="#262c36", outline="#3a424d")

        def _plot_xy(pts, color, width=2, dash=None):
            if len(pts) < 2:
                return
            flat = []
            for px, py in pts:
                cx, cy = world_to_canvas(px, py, w, h, pad)
                flat.extend((cx, cy))
            kw = {"fill": color, "width": width}
            if dash:
                kw["dash"] = dash
            cv.create_line(*flat, **kw)

        src_truth = (fault or base or {}).get("series") or {}
        _plot_xy(src_truth.get("truth_xy") or [], "#4b8bff", width=2)
        if base:
            _plot_xy((base.get("series") or {}).get("est_xy") or [], "#3fb950", width=2)
        if fault:
            _plot_xy((fault.get("series") or {}).get("est_xy") or [], "#f0883e", width=2, dash=(4, 2))

    def _draw_curve_canvas(self, base, fault):
        cv = self.canvas_curve
        cv.delete("all")
        w = max(cv.winfo_width(), 260)
        h = max(cv.winfo_height(), 180)
        mode = self._curve_mode.get()
        title = "定位误差 ATE(t) (m)｜绿=基线 橙=故障/当前 红区=故障开启" if mode == "ate" \
            else "地图已知覆盖率 Map(t) (%)｜绿=基线 橙=故障/当前 红区=故障开启"
        cv.create_text(10, 10, text=title, fill=DIM, font=FONT_S, anchor="nw")
        pad = 30
        cv.create_line(pad, h - pad, w - pad, h - pad, fill="#3a424d")
        cv.create_line(pad, pad, pad, h - pad, fill="#3a424d")

        def _extract(rep):
            if not rep:
                return []
            s = rep.get("series") or {}
            if mode == "ate":
                return [[p[0], p[1]] for p in (s.get("t_ate") or [])]
            return [[p[0], p[1]] for p in (s.get("t_map") or [])]

        b_pts = _extract(base)
        f_pts = _extract(fault)
        all_pts = b_pts + f_pts
        if not all_pts:
            cv.create_text(w / 2, h / 2, text="等待采样数据…", fill=DIM, font=FONT_S)
            return
        x_max = max(max(p[0] for p in all_pts), 5.0)
        y_max = 100.0 if mode == "map" else max(max(p[1] for p in all_pts) * 1.15, 0.1)

        # 故障开启红区
        spans = ((fault or {}).get("series") or {}).get("fault_spans") or []
        usable_w = max(w - 2 * pad, 1)
        for t0, t1, lbl in spans:
            sx0 = pad + (min(max(t0, 0.0), x_max) / x_max) * usable_w
            sx1 = pad + (min(max(t1, 0.0), x_max) / x_max) * usable_w
            cv.create_rectangle(sx0, pad, max(sx1, sx0 + 2), h - pad,
                                fill="#3b1d22", outline="")
            if lbl:
                cv.create_text(sx0 + 3, pad + 14, text=lbl, fill="#ff7b72",
                               font=FONT_S, anchor="nw")

        for pts, color in ((b_pts, "#3fb950"), (f_pts, "#f0883e")):
            mapped = series_to_canvas(pts, w, h, pad, x_max, y_max)
            if len(mapped) >= 2:
                flat = [coord for xy in mapped for coord in xy]
                cv.create_line(*flat, fill=color, width=2)
        cv.create_text(pad + 4, pad + 2, text="%.2f" % y_max, fill=DIM, font=MONO, anchor="nw")
        cv.create_text(w - pad, h - pad + 4, text="%.0fs" % x_max, fill=DIM, font=MONO, anchor="ne")

    def _draw_bars_canvas(self, rows):
        cv = self.canvas_bars
        cv.delete("all")
        w = max(cv.winfo_width(), 520)
        h = max(cv.winfo_height(), 130)
        cv.create_text(10, 8, text="核心指标柱状对照（绿=无故障基线 A ｜ 橙=故障/当前 B）",
                       fill=DIM, font=FONT_S, anchor="nw")
        wanted = ("ate_rmse_m", "ate_max_m", "slip_s", "map_known", "map_isolated")
        by_key = {r["key"]: r for r in rows}
        items = [by_key[k] for k in wanted if k in by_key]
        if not items:
            return
        pad_x, pad_top, pad_bot = 26, 44, 26
        slot_w = max((w - 2 * pad_x) / float(len(items)), 60.0)
        bar_h_max = max(h - pad_top - pad_bot, 20.0)
        short_names = {
            "ate_rmse_m": "ATE RMSE",
            "ate_max_m": "ATE Max",
            "slip_s": "异常时长(s)",
            "map_known": "覆盖率(%)",
            "map_isolated": "孤立噪点(%)",
        }
        for i, r in enumerate(items):
            cx = pad_x + i * slot_w + slot_w * 0.5
            bv = r["base"] if r["base"] is not None else 0.0
            fv = r["fault"] if r["fault"] is not None else 0.0
            vmax = max(abs(bv), abs(fv), 1e-6)
            bw = min(slot_w * 0.28, 34.0)
            y_base = h - pad_bot
            bh = (abs(bv) / vmax) * bar_h_max
            fh = (abs(fv) / vmax) * bar_h_max
            cv.create_rectangle(cx - bw - 3, y_base - bh, cx - 3, y_base,
                                fill="#2ea043", outline="")
            cv.create_rectangle(cx + 3, y_base - fh, cx + bw + 3, y_base,
                                fill="#f0883e", outline="")
            d = r["digits"]
            fmt = "%%.%df" % d
            if r["base"] is not None:
                cv.create_text(cx - bw * 0.5 - 3, y_base - bh - 3, text=fmt % bv,
                               fill="#7ee787", font=MONO, anchor="s")
            if r["fault"] is not None:
                cv.create_text(cx + bw * 0.5 + 3, y_base - fh - 3, text=fmt % fv,
                               fill="#f0883e", font=MONO, anchor="s")
            cv.create_text(cx, y_base + 5, text=short_names.get(r["key"], r["key"]),
                           fill=DIM, font=FONT_S, anchor="n")

    def on_open_terminal(self):
        state = simcore.load_state()
        self.state_data = state
        domain = state.get("domain", 42)
        env = simcore.child_env(domain, state.get("http_port", 8180))
        rc_path = os.path.join(simcore.ROOT, ".bashrc_sim")
        with open(rc_path, "w", encoding="utf-8", newline="\n") as fh:
            fh.write('[ -f "$HOME/.bashrc" ] && source "$HOME/.bashrc"\n')
            fh.write(simcore.ros_env_prefix(domain) + "\n")
            fh.write('export PS1="[sim:%s] $PS1"\n' % domain)
            fh.write('echo "沙盒终端：ROS_DOMAIN_ID=$ROS_DOMAIN_ID"\n')
        bash_cmd = ["bash", "--rcfile", rc_path, "-i"]
        for term_cmd in (
                ["x-terminal-emulator", "-e"] + bash_cmd,
                ["gnome-terminal", "--"] + bash_cmd,
                ["xterm", "-e"] + bash_cmd):
            try:
                subprocess.Popen(term_cmd, env=env, cwd=simcore.ROOT)
                return
            except FileNotFoundError:
                continue
        messagebox.showwarning("终端", "没找到终端程序，手动开一个吧")

    def on_open_src(self):
        path = os.path.join(simcore._ws_dir(), "src")
        for cmd in (["xdg-open", path], ["nautilus", path], ["thunar", path]):
            try:
                subprocess.Popen(cmd)
                return
            except FileNotFoundError:
                continue
        messagebox.showinfo("源码", "源码在：%s" % path)

    def write_faults_snapshot(self):
        active = {}
        invalid = []
        for name, (var, args) in self.fault_vars.items():
            if not var.get():
                continue
            parsed = {}
            for k, (str_var, default) in args.items():
                raw = str_var.get().strip()
                if isinstance(default, bool):
                    parsed[k] = raw.lower() in ("1", "true", "yes", "on")
                elif isinstance(default, (int, float)):
                    try:
                        val = float(raw)
                        parsed[k] = int(val) if isinstance(default, int) and val.is_integer() else val
                    except ValueError:
                        invalid.append("%s.%s=%r" % (name, k, raw))
                        parsed[k] = default
                else:
                    parsed[k] = raw
            active[name] = parsed
        if invalid:
            self._append_line("[fault] 参数格式未生效（沿用默认值）：%s" % ", ".join(invalid))
        path = os.path.join(simcore.ROOT, "faults.json")
        tmp = path + ".tmp"
        with open(tmp, "w", encoding="utf-8") as fh:
            json.dump(active, fh, ensure_ascii=False, indent=2)
        os.replace(tmp, path)
        return active

    def _stop_rviz(self):
        if self._rviz_running():
            try:
                self._rviz_proc.terminate()
            except Exception:                       # noqa: BLE001
                pass

    def on_close(self):
        if self._busy_task:
            if messagebox.askyesno("退出沙盒", "后台操作正在收尾，完成后是否自动退出？"):
                self._close_after_busy = True
            return
        if self.running:
            ans = messagebox.askyesnocancel("退出沙盒", "当前场景仍在运行，退出前是否先停止？")
            if ans is None:
                return
            if ans:
                self._stop_telemetry()
                self._stop_rviz()
                self.on_stop(on_stopped=self.destroy)
                return
        self._stop_telemetry()
        self.destroy()

    # ------------------------------------------------------------ 轮询
    def _latest_log(self):
        base = os.path.join(simcore.ROOT, "logs")
        if not os.path.isdir(base):
            return None
        runs = sorted(d for d in os.listdir(base) if
                      os.path.isdir(os.path.join(base, d)))
        if not runs:
            return None
        return os.path.join(base, runs[-1], "console.log")

    def _poll(self):
        if self.log_path is None:
            self.log_path = self._latest_log()
        if self.log_path and os.path.exists(self.log_path):
            try:
                with open(self.log_path, encoding="utf-8", errors="replace") as fh:
                    fh.seek(self.log_pos)
                    chunk = fh.read()
                    self.log_pos = fh.tell()
            except OSError:
                chunk = ""
            if chunk:
                self._append_line(chunk)
        pid = simcore.read_pid()
        if self.running and not simcore.alive(pid):
            self.running = False
            self._stop_telemetry()
            self.pill_state.configure(text="已退出", fg="white", bg=RED)
            self.status_left.configure(text="场景已退出（看日志尾部）")
        if self._live_report_path and time.monotonic() - self._live_poll_at >= 1.5:
            self._live_poll_at = time.monotonic()
            try:
                mtime = os.path.getmtime(self._live_report_path)
                if mtime != self._live_report_mtime:
                    self._live_report_mtime = mtime
                    with open(self._live_report_path, encoding="utf-8") as fh:
                        self._live_report = json.load(fh)
                    self._update_diag_badge()
                    if self._right_tab == "compare":
                        self._redraw_compare()
                    elif self._right_tab == "diag":
                        self._redraw_diag()
            except Exception:                           # noqa: BLE001
                pass
        self.after(400, self._poll)

    def _watch_files(self):
        """外部改了 yaml / scenarios / faults 就重载，避免两头改打架。"""
        try:
            scns = [item["name"] for item in simcore.list_scenarios()]
            if scns != self._scenarios_snap:
                self.reload_scenarios()
                self._append_line("[scenarios] 检测到场景目录变化，已刷新")
        except OSError:
            pass

        try:
            fsnap = self._faults_dir_snapshot()
            if fsnap != self._faults_snap:
                self.reload_faults()
                self._append_line("[fault] 检测到故障脚本变化，已刷新")
        except OSError:
            pass

        if not self.running:
            try:
                changed = []
                cfg_dir = os.path.join(simcore.ROOT, "config")
                if os.path.isdir(cfg_dir):
                    for name in os.listdir(cfg_dir):
                        if not name.endswith((".yaml", ".yml")):
                            continue
                        path = os.path.join(cfg_dir, name)
                        mtime = os.path.getmtime(path)
                        if self.param_mtime.get(name) not in (None, mtime):
                            changed.append(name)
                        self.param_mtime[name] = mtime
                if changed:
                    self.reload_params()
                    self._append_line(
                        "[params] 检测到外部修改，已重新加载：%s" % ", ".join(changed))
            except OSError:
                pass
        self.after(2000, self._watch_files)

    # ------------------------------------------------------------ 日志渲染
    def _matches_filter(self, line):
        want = self.log_filter.get()
        if want != "全部" and self._source_of(line) != want:
            return False
        key = self.log_search.get().strip().lower()
        if key and key not in line.lower():
            return False
        if self.only_err.get() and line_level_tag(line) not in ("err", "warn"):
            return False
        return True

    def _insert_widget_line(self, line):
        if getattr(self, "_placeholder", False):
            self.log_text.delete("1.0", "end")
            self._placeholder = False
        self.log_text.insert("end", line + "\n", line_level_tag(line))
        lines_now = int(self.log_text.index("end-1c").split(".")[0])
        if lines_now > LOG_LIMIT + 200:
            self.log_text.delete("1.0", "%d.0" % (lines_now - LOG_LIMIT))

    def _append_line(self, text):
        inserted = False
        for line in text.splitlines():
            self._log_lines.append(line)
            if self._matches_filter(line):
                self._insert_widget_line(line)
                inserted = True
        if inserted:
            self.log_text.see("end")

    def on_clear_log(self):
        self._log_lines.clear()
        self.log_text.delete("1.0", "end")

    def _redraw_log(self):
        """按来源/关键字/级别重画当前缓冲。"""
        self.log_text.delete("1.0", "end")
        self._placeholder = False
        for line in self._log_lines:
            if self._matches_filter(line):
                self._insert_widget_line(line)
        self.log_text.see("end")

    @staticmethod
    def _source_of(line):
        return classify_log_line(line)


def main():
    app = SandboxApp()
    app.mainloop()


if __name__ == "__main__":
    main()
