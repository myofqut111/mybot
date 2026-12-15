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
                  relief="flat", font=FONT_S, padx=14, cursor="hand2").pack(side="right")
        self.param_hint = tk.Label(row, text="改完点应用，重启场景后生效", bg=PANEL,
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
        card = self._card(parent, "故障注入", "扫 faults/", row=2)
        self.fault_box = tk.Frame(card, bg=PANEL)
        self.fault_box.pack(side="top", fill="x", padx=12, pady=(0, 8))
        tk.Label(card, text="faults/ 里的脚本会被动态执行，别放来路不明的代码",
                 bg=PANEL, fg="#c9635a", font=FONT_S, anchor="w").pack(
                     side="top", fill="x", padx=12, pady=(0, 10))

    # 日志
    def _build_log(self, parent):
        card = tk.Frame(parent, bg=PANEL, highlightbackground=LINE, highlightthickness=1)
        card.grid(row=0, column=1, sticky="nsew")
        head = tk.Frame(card, bg=PANEL)
        head.pack(side="top", fill="x", padx=12, pady=(10, 6))
        tk.Label(head, text="日志", bg=PANEL, fg=INK,
                 font=("Microsoft YaHei UI", 11, "bold")).pack(side="left")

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

        self.log_text = tk.Text(card, bg="#0f1216", fg="#cfd8e3", font=MONO,
                                relief="flat", wrap="none", insertbackground=INK)
        self.log_text.pack(side="left", fill="both", expand=True, padx=(12, 0), pady=(0, 12))
        sb = tk.Scrollbar(card, orient="vertical", command=self.log_text.yview)
        sb.pack(side="right", fill="y", pady=(0, 12), padx=(0, 4))
        self.log_text.configure(yscrollcommand=sb.set)
        self.log_text.tag_configure("err", foreground="#ff7b72")
        self.log_text.tag_configure("warn", foreground="#e3b341")
        self.log_text.tag_configure("ok", foreground="#7ee787")
        self.log_text.tag_configure("dim", foreground="#5c6672")
        self.log_text.insert("end", "还没有日志：点「启动」跑一个场景，这里会实时滚动。\n", "dim")
        self._placeholder = True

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
        if self.auto_rviz.get():
            if self._auto_rviz_after_id is not None:
                try:
                    self.after_cancel(self._auto_rviz_after_id)
                except tk.TclError:
                    pass
            self._auto_rviz_after_id = self.after(800, self._maybe_auto_rviz)
        return True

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
            self.status_left.configure(text="已清空编译产物与 data/")
            messagebox.showinfo("重置", "已清空")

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

    def on_fault_toggle(self):
        """勾选/改参数即时写 faults.json —— 故障桥 1 秒内自己重载，不用重启。"""
        active = self.write_faults_snapshot()
        if active:
            self._append_line("[fault] 已启用：%s" % json.dumps(active, ensure_ascii=False))
        else:
            self._append_line("[fault] 已全部关闭")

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
                self._stop_rviz()
                self.on_stop(on_stopped=self.destroy)
                return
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
            self.pill_state.configure(text="已退出", fg="white", bg=RED)
            self.status_left.configure(text="场景已退出（看日志尾部）")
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
