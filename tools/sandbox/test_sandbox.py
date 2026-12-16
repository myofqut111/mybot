#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""沙盒回归单测（不依赖 ROS，Windows / Linux 均可直接跑）。"""
import glob
import importlib
import json
import math
import os
import shutil
import sys
import tempfile
import types
import unittest

SANDBOX_DIR = os.path.dirname(os.path.abspath(__file__))
if SANDBOX_DIR not in sys.path:
    sys.path.insert(0, SANDBOX_DIR)

import bench
import fault_bridge
import sim_gui
import simcore


class SandboxTempMixin:
    def _mk_root(self):
        root = tempfile.mkdtemp(prefix="mybot_sim_test_")
        self.addCleanup(lambda: shutil.rmtree(root, ignore_errors=True))
        return root

    def _patch_simcore_root(self, root):
        orig_root = simcore.ROOT
        orig_ws = simcore.WS
        orig_state = simcore.STATE
        simcore.ROOT = root
        simcore.WS = os.path.join(root, "ws")
        simcore.STATE = os.path.join(root, "sim.json")

        def _restore():
            simcore.ROOT = orig_root
            simcore.WS = orig_ws
            simcore.STATE = orig_state

        self.addCleanup(_restore)
        return root


class SimcoreTest(SandboxTempMixin, unittest.TestCase):
    def test_env_root_resolution_prefers_mybot_sim_root(self):
        orig_env = dict(os.environ)
        try:
            os.environ["MYBOT_SIM_ROOT"] = "/tmp/root_a"
            os.environ["MYBOT_SIM_HOME"] = "/tmp/home_b"
            reloaded = importlib.reload(simcore)
            self.assertEqual(reloaded.ROOT, "/tmp/root_a")
        finally:
            os.environ.clear()
            os.environ.update(orig_env)
            importlib.reload(simcore)

    def test_write_templates_and_list_scenarios(self):
        root = self._patch_simcore_root(self._mk_root())
        simcore.ensure_dirs()
        simcore.write_templates()
        names = [s["name"] for s in simcore.list_scenarios()]
        for expected in (
            "sim_explore.sh",
            "sim_explore_slip.sh",
            "sim_mapping.sh",
            "sim_mapping_slip.sh",
            "sim_slip.sh",
        ):
            self.assertIn(expected, names)

    def test_templates_wire_overlay_config_and_isolation(self):
        t = simcore.TEMPLATES
        for name in (
            "scenarios/sim_explore.sh",
            "scenarios/sim_explore_slip.sh",
            "scenarios/sim_mapping.sh",
            "scenarios/sim_mapping_slip.sh",
            "scenarios/sim_slip.sh",
        ):
            script = t[name]
            self.assertIn('fishbot_full_ws/install/setup.bash', script)
            self.assertIn('$MYBOT_SIM_ROOT/ws/install/local_setup.bash', script)

        self.assertIn('--params-file "$MYBOT_SIM_ROOT/config/explore.yaml"',
                      t["scenarios/sim_explore.sh"])
        self.assertIn('-p slip_ratio:=0.8', t["scenarios/sim_explore_slip.sh"])
        self.assertIn('-p slip_enabled:=true', t["scenarios/sim_explore_slip.sh"])

        for mapping_scn in ("scenarios/sim_mapping.sh", "scenarios/sim_mapping_slip.sh"):
            script = t[mapping_scn]
            for flag in (
                "publish_map_tf:=false",
                "publish_odom_tf:=false",
                "enable_fake_nav:=false",
                "publish_costmaps:=false",
                "publish_amcl:=false",
                'explore_params_file:="$MYBOT_SIM_ROOT/config/explore.yaml"',
            ):
                self.assertIn(flag, script, "%s missing %s" % (mapping_scn, flag))

        self.assertIn("-r /scan:=/scan_raw", t["scenarios/sim_slip.sh"])
        self.assertIn("fault_bridge.py", t["scenarios/sim_slip.sh"])
        self.assertIn("urdf2tf.launch.py", t["scenarios/sim_slip.sh"])
        for scn in ("scenarios/sim_explore.sh", "scenarios/sim_explore_slip.sh"):
            self.assertIn("blocked_file:=", t[scn])
            self.assertIn("publish_map_topic:=/map", t[scn])
            self.assertIn("-r /map:=/mock/map", t[scn])

    def test_list_faults_uses_ast_without_executing_side_effects(self):
        root = self._patch_simcore_root(self._mk_root())
        simcore.ensure_dirs()
        marker = os.path.join(root, "executed.txt")
        fault_path = os.path.join(root, "faults", "evil.py")
        with open(fault_path, "w", encoding="utf-8") as fh:
            fh.write(
                'LABEL = "安全测试"\n'
                'TOPIC = "/scan_raw"\n'
                'ARGS = {"rate": 0.5}\n'
                'open(%r, "w").write("boom")\n'
                'def inject(msg, args, ctx):\n'
                '    return msg\n' % marker
            )
        bad_path = os.path.join(root, "faults", "broken.py")
        with open(bad_path, "w", encoding="utf-8") as fh:
            fh.write("def inject(:\n")

        items = {item["name"]: item for item in simcore.list_faults()}
        self.assertFalse(os.path.exists(marker), "list_faults 不应执行模块顶层代码")
        self.assertEqual(items["evil"]["label"], "安全测试")
        self.assertEqual(items["evil"]["args"], {"rate": 0.5})
        self.assertIn("SyntaxError", items["broken"]["error"])

    def test_list_params_and_set_param_types_and_atomic(self):
        root = self._patch_simcore_root(self._mk_root())
        simcore.ensure_dirs()
        cfg = os.path.join(root, "config", "test.yaml")
        with open(cfg, "w", encoding="utf-8") as fh:
            fh.write(
                "explore_node:\n"
                "  ros__parameters:\n"
                "    flag: true\n"
                "    count: 10\n"
                "    gain: 0.5\n"
                "    name: demo\n"
                "    items: [1, 2]\n"
            )
        rows = simcore.list_params()
        kinds = {r["path"]: r["kind"] for r in rows}
        self.assertEqual(kinds["explore_node.ros__parameters.flag"], "bool")
        self.assertEqual(kinds["explore_node.ros__parameters.count"], "number")
        self.assertEqual(kinds["explore_node.ros__parameters.gain"], "number")
        self.assertEqual(kinds["explore_node.ros__parameters.name"], "text")
        self.assertEqual(kinds["explore_node.ros__parameters.items"], "complex")

        self.assertEqual(simcore.set_param("test.yaml", "explore_node.ros__parameters.flag", "false"), (True, False))
        self.assertEqual(simcore.set_param("test.yaml", "explore_node.ros__parameters.count", "25"), (10, 25))
        self.assertEqual(simcore.set_param("test.yaml", "explore_node.ros__parameters.gain", "1.25"), (0.5, 1.25))
        self.assertEqual(simcore.set_param("test.yaml", "explore_node.ros__parameters.name", "next"), ("demo", "next"))
        with self.assertRaises(ValueError):
            simcore.set_param("test.yaml", "explore_node.ros__parameters.count", "3.5")
        with self.assertRaises(ValueError):
            simcore.set_param("test.yaml", "explore_node.ros__parameters.flag", "maybe")
        with self.assertRaises(ValueError):
            simcore.set_param("test.yaml", "explore_node.ros__parameters.gain", "nan")
        with self.assertRaises(ValueError):
            simcore.set_param("test.yaml", "explore_node.ros__parameters.gain", "inf")

    def test_snapshot_writes_effective_params_run_and_faults(self):
        root = self._patch_simcore_root(self._mk_root())
        simcore.ensure_dirs()
        with open(os.path.join(root, "config", "a.yaml"), "w", encoding="utf-8") as fh:
            fh.write("k: 1\n")
        with open(os.path.join(root, "faults.json"), "w", encoding="utf-8") as fh:
            json.dump({"drop": {"rate": 0.2}}, fh)
        log_dir = os.path.join(root, "logs", "run1")
        os.makedirs(log_dir)
        simcore._snapshot({"domain": 42, "http_port": 8180}, log_dir, "sim_explore.sh")

        self.assertTrue(os.path.exists(os.path.join(log_dir, "effective_params.yaml")))
        self.assertTrue(os.path.exists(os.path.join(log_dir, "run.json")))
        with open(os.path.join(log_dir, "faults.json"), encoding="utf-8") as fh:
            self.assertEqual(json.load(fh), {"drop": {"rate": 0.2}})

    def test_build_scenario_command_and_no_symlink_install(self):
        self.assertEqual(simcore.build_scenario_command("/tmp/a.sh", 42), ["bash", "/tmp/a.sh"])
        launch_cmd = simcore.build_scenario_command("/tmp/x.launch.py", 44)
        self.assertEqual(launch_cmd[:2], ["bash", "-c"])
        self.assertIn("ROS_DOMAIN_ID=44", launch_cmd[2])
        self.assertIn("ros2 launch", launch_cmd[2])
        self.assertEqual(launch_cmd[4], "/tmp/x.launch.py")
        py_cmd = simcore.build_scenario_command("/tmp/y.py", 42)
        self.assertEqual(py_cmd, [sys.executable, "/tmp/y.py"])

        build_str = simcore.build_command_string("/tmp/ws", 43, ["fishbot_explore"])
        self.assertNotIn("--symlink-install", build_str)
        self.assertIn("--packages-select fishbot_explore", build_str)
        self.assertIn("ROS_DOMAIN_ID=43", build_str)

    def test_ros_env_prefix_has_valid_shell_syntax(self):
        prefix = simcore.ros_env_prefix(42)
        self.assertNotIn("then;", prefix)
        self.assertNotIn("fi;", prefix)
        self.assertIn("\nexport ROS_DOMAIN_ID=42", prefix)
        bash = shutil.which("bash")
        if bash:
            import subprocess
            res = subprocess.run([bash, "-n", "-c", prefix + "\nexec rviz2"],
                                 capture_output=True, text=True)
            self.assertEqual(res.returncode, 0, res.stderr)

    def test_build_rviz_command_uses_sandbox_config_and_domain(self):
        cmd = simcore.build_rviz_command(47)
        self.assertEqual(cmd[:2], ["bash", "-c"])
        self.assertIn("ROS_DOMAIN_ID=47", cmd[2])
        self.assertIn("sandbox.rviz", cmd[2])
        self.assertIn("exec rviz2", cmd[2])

    def test_do_run_rejects_path_traversal(self):
        self._patch_simcore_root(self._mk_root())
        simcore.ensure_dirs()
        with self.assertRaises(SystemExit):
            simcore.do_run(types.SimpleNamespace(scenario="../evil.sh"))

    def test_explore_templates_remap_node_and_disable_look_around(self):
        for name in ("scenarios/sim_explore.sh", "scenarios/sim_explore_slip.sh"):
            tpl = simcore.TEMPLATES[name]
            self.assertIn("-r __node:=explore_node", tpl)
            self.assertIn("look_around:=false", tpl)
            # ROS 2 Humble 中 --params-file 必须位于所有 -p 之前，否则 yaml 里 drive:false 会覆盖后续 -p drive:=true
            self.assertLess(tpl.index("--params-file"), tpl.index("-p blocked_file:="))
            self.assertLess(tpl.index("--params-file"), tpl.index("-p drive:=true"))

    def test_clear_faults_and_domain_zero_guard(self):
        root = self._patch_simcore_root(self._mk_root())
        simcore.ensure_dirs()
        simcore.write_templates()
        faults_file = os.path.join(root, "faults.json")
        with open(faults_file, "w", encoding="utf-8") as fh:
            json.dump({"drop": {"rate": 0.5}}, fh)
        simcore.clear_faults()
        with open(faults_file, encoding="utf-8") as fh:
            self.assertEqual(json.load(fh), {})

        # 绝不触碰真实车默认域 0 或空域
        self.assertEqual(simcore.find_domain_pids(0), [])
        self.assertEqual(simcore.find_domain_pids("0"), [])
        self.assertEqual(simcore.find_domain_pids(""), [])

        # _is_legacy_ros_cmdline 精确识别遗留 ROS 节点，不误杀 shell/GUI/只读诊断/普通脚本
        self.assertFalse(simcore._is_legacy_ros_cmdline(["bash", "-c", "sleep 1"]))
        self.assertFalse(simcore._is_legacy_ros_cmdline(["python3", "/home/my/sim_gui.py"]))
        self.assertFalse(simcore._is_legacy_ros_cmdline(["vim", "notes.txt"]))
        self.assertFalse(simcore._is_legacy_ros_cmdline(["python3", "my_node.py"]))
        self.assertFalse(simcore._is_legacy_ros_cmdline(["ros2", "topic", "echo", "/scan"]))
        self.assertFalse(simcore._is_legacy_ros_cmdline(["rviz2", "-d", "sandbox.rviz"]))
        self.assertTrue(simcore._is_legacy_ros_cmdline(
            ["python3", "/opt/ros/humble/bin/ros2", "run", "fishbot_explore", "explore_node"]))
        self.assertTrue(simcore._is_legacy_ros_cmdline(
            ["python3", "/opt/ros/humble/bin/ros2", "topic", "pub", "-r", "20", "/cmd_vel_nav"]))
        self.assertTrue(simcore._is_legacy_ros_cmdline(
            ["/home/my/fishbot_full_ws/install/fishbot_slip/lib/fishbot_slip/slip_executor"]))

    def test_param_diff_snapshot_and_restore_default(self):
        root = self._patch_simcore_root(self._mk_root())
        simcore.ensure_dirs()
        ws_install = os.path.join(root, "fake_install")
        src_cfg = os.path.join(ws_install, "fishbot_explore", "share", "fishbot_explore", "config")
        os.makedirs(src_cfg, exist_ok=True)
        with open(os.path.join(src_cfg, "explore.yaml"), "w", encoding="utf-8") as fh:
            fh.write(
                "explore_node:\n"
                "  ros__parameters:\n"
                "    carve_max_range_m: 4.0\n"
                "    w_distance: 0.6\n"
                "    blocked_file: \"~/.ros/mybot_blocked.json\"\n"
            )
        copied = simcore.seed_configs(ws_install=ws_install)
        self.assertEqual(copied, ["explore.yaml"])
        self.assertEqual(simcore.diff_params_from_default(ws_install=ws_install), [])

        simcore.set_param("explore.yaml", "explore_node.ros__parameters.carve_max_range_m", "2.0")
        diffs = simcore.diff_params_from_default(ws_install=ws_install)
        self.assertEqual(diffs, [("explore.yaml", "carve_max_range_m", 4.0, 2.0)])

        snap = simcore.snapshot_configs()
        simcore.restore_default_configs(ws_install=ws_install)
        self.assertEqual(simcore.diff_params_from_default(ws_install=ws_install), [])
        simcore.restore_configs(snap)
        self.assertEqual(simcore.diff_params_from_default(ws_install=ws_install),
                         [("explore.yaml", "carve_max_range_m", 4.0, 2.0)])


class FaultBridgeTest(SandboxTempMixin, unittest.TestCase):
    def _load_template_module(self, root, rel):
        path = os.path.join(root, rel)
        with open(path, encoding="utf-8") as fh:
            code = compile(fh.read(), path, "exec")
        ns = {}
        exec(code, ns)
        return types.SimpleNamespace(**ns)

    def test_load_fault_modules_and_ctx_bounds(self):
        root = self._patch_simcore_root(self._mk_root())
        simcore.ensure_dirs()
        simcore.write_templates()
        mods, errs = fault_bridge.load_fault_modules(os.path.join(root, "faults"))
        self.assertEqual(errs, {})
        self.assertEqual(
            sorted(mods.keys()),
            [
                "blind_sector", "delay", "drop", "ghost_obstacle",
                "link_cmd_delay", "link_odom_delay",
                "mcu_cmd_timeout", "mcu_deadzone", "mcu_steer_bias",
                "noise", "odom_drift", "odom_drop", "odom_freeze",
                "scan_stamp_drift", "spike",
            ],
        )

        ctx = fault_bridge.Ctx(max_pending=3)
        ctx.current_key = "odom_raw"
        self.assertIsNone(ctx.delay("keep_odom", 0.01))
        ctx.current_key = "scan_raw"
        for i in range(3):
            self.assertIsNone(ctx.delay(i, 0.01))
        self.assertEqual(len(ctx.pending), 3)
        self.assertEqual([item[2] for item in ctx.pending], ["keep_odom", 1, 2])
        ctx.clear_key("scan_raw")
        self.assertEqual([item[2] for item in ctx.pending], ["keep_odom"])

    def test_drop_cut_s_and_noise_clamping(self):
        root = self._patch_simcore_root(self._mk_root())
        simcore.ensure_dirs()
        simcore.write_templates()
        drop_mod = self._load_template_module(root, "faults/drop.py")
        noise_mod = self._load_template_module(root, "faults/noise.py")
        ctx = fault_bridge.Ctx()

        # cut_s > 0 with rate == 0 triggers sustained blackout window
        self.assertIsNone(drop_mod.inject("scan", {"rate": 0.0, "cut_s": 0.5}, ctx))
        self.assertIsNone(drop_mod.inject("scan", {"rate": 0.0, "cut_s": 0.5}, ctx))

        msg = types.SimpleNamespace(
            range_min=0.12,
            range_max=8.0,
            ranges=[0.12, 8.0, float("inf"), float("nan"), 1.5],
        )
        out = noise_mod.inject(msg, {"sigma": 100.0}, ctx)
        self.assertTrue(math.isinf(out.ranges[2]))
        self.assertTrue(math.isnan(out.ranges[3]))
        for idx in (0, 1, 4):
            self.assertGreaterEqual(out.ranges[idx], 0.12)
            self.assertLessEqual(out.ranges[idx], 8.0)

    def test_missing_raw_warning_has_no_double_raw(self):
        msg = fault_bridge.format_missing_raw_warning("/scan_raw")
        self.assertIn("/scan_raw", msg)
        self.assertNotIn("_raw_raw", msg)

    def test_format_fault_stats_json(self):
        parsed = fault_bridge.format_fault_stats(
            {"drop": {"rate": 0.3}}, {"/scan": [10, 7, 3, 2]}, ts=12.5)
        self.assertEqual(parsed["ts"], 12.5)
        self.assertEqual(parsed["active"], {"drop": {"rate": 0.3}})
        self.assertEqual(parsed["counts"]["/scan"], {"recv": 10, "sent": 7, "dropped": 3, "delayed": 2})

        # 纯延迟不应计入 dropped，仅在队列满溢出时才计入 overflow_dropped
        ctx = fault_bridge.Ctx(max_pending=2)
        ctx.current_key = "scan_raw"
        ctx.reset_call_flags()
        self.assertIsNone(ctx.delay("m1", 0.05))
        self.assertTrue(ctx.last_delayed)
        self.assertEqual(ctx.overflow_dropped, 0)
        ctx.reset_call_flags()
        self.assertIsNone(ctx.delay("m2", 0.05))
        self.assertEqual(ctx.overflow_dropped, 0)
        ctx.reset_call_flags()
        self.assertIsNone(ctx.delay("m3", 0.05))
        self.assertTrue(ctx.last_delayed)
        self.assertEqual(ctx.overflow_dropped, 1)

    def test_new_field_fault_modules(self):
        root = self._patch_simcore_root(self._mk_root())
        simcore.ensure_dirs()
        simcore.write_templates()
        ctx = fault_bridge.Ctx()

        # 1. blind_sector: 前方扇区被置 inf
        blind = self._load_template_module(root, "faults/blind_sector.py")
        scan = types.SimpleNamespace(
            angle_min=-math.pi, angle_increment=math.radians(10.0),
            ranges=[3.0] * 36,
        )
        out = blind.inject(scan, {"start_deg": -20.0, "width_deg": 40.0}, ctx)
        self.assertTrue(any(math.isinf(r) for r in out.ranges))
        self.assertTrue(any(math.isfinite(r) for r in out.ranges))

        # 2. ghost_obstacle: 车前凭空出现近距假墙
        ghost = self._load_template_module(root, "faults/ghost_obstacle.py")
        scan2 = types.SimpleNamespace(
            angle_min=-math.pi, angle_increment=math.radians(10.0),
            ranges=[5.0] * 36,
        )
        out2 = ghost.inject(scan2, {"dist_m": 0.8, "center_deg": 0.0, "width_deg": 20.0}, ctx)
        self.assertIn(0.8, out2.ranges)

        # 3. scan_stamp_drift: 时间戳回拨 offset_s
        drift_t = self._load_template_module(root, "faults/scan_stamp_drift.py")
        stamp = types.SimpleNamespace(sec=100, nanosec=500000000)
        smsg = types.SimpleNamespace(header=types.SimpleNamespace(stamp=stamp))
        drift_t.inject(smsg, {"offset_s": 1.25}, ctx)
        self.assertEqual(stamp.sec, 99)
        self.assertEqual(stamp.nanosec, 250000000)

        # 4. odom_drift: 放大量程并叠加漂移
        odrift = self._load_template_module(root, "faults/odom_drift.py")

        def _odom(x, y, vx=0.2):
            return types.SimpleNamespace(
                pose=types.SimpleNamespace(pose=types.SimpleNamespace(
                    position=types.SimpleNamespace(x=x, y=y),
                    orientation=types.SimpleNamespace(z=0.0, w=1.0),
                )),
                twist=types.SimpleNamespace(twist=types.SimpleNamespace(
                    linear=types.SimpleNamespace(x=vx),
                    angular=types.SimpleNamespace(z=0.0),
                )),
            )

        odrift.inject(_odom(0.0, 0.0), {"scale": 1.5, "yaw_bias": 0.0}, ctx)
        om2 = odrift.inject(_odom(1.0, 0.0), {"scale": 1.5, "yaw_bias": 0.0}, ctx)
        self.assertAlmostEqual(om2.pose.pose.position.x, 1.5, places=3)

        # 5. odom_freeze: 冻结期内位姿定格、速度清零
        ofreeze = self._load_template_module(root, "faults/odom_freeze.py")
        m_a = ofreeze.inject(_odom(1.0, 2.0, vx=0.3), {"freeze_s": 5.0, "period_s": 10.0}, ctx)
        m_b = ofreeze.inject(_odom(2.0, 3.0, vx=0.3), {"freeze_s": 5.0, "period_s": 10.0}, ctx)
        self.assertAlmostEqual(m_b.pose.pose.position.x, 1.0, places=3)
        self.assertAlmostEqual(m_b.twist.twist.linear.x, 0.0, places=3)

        # 6. odom_drop: rate=1.0 必丢帧
        odrop = self._load_template_module(root, "faults/odom_drop.py")
        self.assertIsNone(odrop.inject(_odom(0.0, 0.0), {"rate": 1.0, "cut_s": 0.0}, ctx))

        # 7~11. MCU 控制与通信链路类故障
        def _twist(vx=0.2, wz=0.3):
            return types.SimpleNamespace(
                linear=types.SimpleNamespace(x=vx),
                angular=types.SimpleNamespace(z=wz),
            )

        dz = self._load_template_module(root, "faults/mcu_deadzone.py")
        t_small = dz.inject(_twist(0.05, 0.05), {"scale": 0.5, "deadzone": 0.08}, ctx)
        self.assertEqual(t_small.linear.x, 0.0)
        self.assertEqual(t_small.angular.z, 0.0)
        t_big = dz.inject(_twist(0.4, 0.2), {"scale": 0.5, "deadzone": 0.08}, ctx)
        self.assertAlmostEqual(t_big.linear.x, 0.2, places=3)

        bias = self._load_template_module(root, "faults/mcu_steer_bias.py")
        t_inv = bias.inject(_twist(0.2, 0.5), {"wz_bias": 0.1, "invert_w": True}, ctx)
        self.assertAlmostEqual(t_inv.angular.z, -0.4, places=3)

        wdt = self._load_template_module(root, "faults/mcu_cmd_timeout.py")
        t_cut = wdt.inject(_twist(0.3, 0.2), {"cut_s": 5.0, "period_s": 10.0}, ctx)
        self.assertEqual(t_cut.linear.x, 0.0)
        self.assertEqual(t_cut.angular.z, 0.0)

        cdelay = self._load_template_module(root, "faults/link_cmd_delay.py")
        ctx.current_key = "cmd_vel"
        self.assertIsNone(cdelay.inject(_twist(), {"delay_s": 0.5}, ctx))
        self.assertTrue(any(k == "cmd_vel" for _, k, _ in ctx.pending))

        odelay = self._load_template_module(root, "faults/link_odom_delay.py")
        ctx.current_key = "odom_raw"
        self.assertIsNone(odelay.inject(_odom(0.0, 0.0), {"delay_s": 0.5, "jitter_s": 0.1}, ctx))
        self.assertTrue(any(k == "odom_raw" for _, k, _ in ctx.pending))


class BenchTest(unittest.TestCase):
    def test_sim_root_env_and_est_priority(self):
        orig = dict(os.environ)
        try:
            os.environ["MYBOT_SIM_ROOT"] = "/tmp/sim_root"
            os.environ["MYBOT_SIM_HOME"] = "/tmp/sim_home"
            self.assertEqual(bench._sim_root_env(), "/tmp/sim_root")
        finally:
            os.environ.clear()
            os.environ.update(orig)

        src, _ = bench.select_est_series({
            "truth": [(1.0, 0.0, 0.0)],
            "filtered": [],
            "guarded": [(1.0, 0.1, 0.0)],
            "odom": [(1.0, 0.5, 0.0)],
        })
        self.assertEqual(src, "odom_guarded")

    def test_summarize_trailing_slip_and_selftest(self):
        bench.selftest()
        row = bench.summarize(
            "sim_slip.sh",
            10,
            "odom_guarded",
            {
                "truth": [(0.0, 0.0, 0.0), (10.0, 1.0, 0.0)],
                "est": [(0.0, 0.0, 0.0), (10.0, 1.0, 0.0)],
                "cmd": [],
                "states": [(0.0, "normal"), (2.5, "S2")],
            },
            None,
        )
        self.assertEqual(row["slip_events"], "1")
        self.assertEqual(row["slip_s"], "7.5")

    def test_extract_fault_spans_and_compare_reports(self):
        spans = bench.extract_fault_spans([
            (0.0, []), (2.0, ["drop"]), (5.0, ["drop"]), (6.0, []), (8.0, ["noise", "drop"]),
        ], t0=0.0, end_ts=10.0)
        self.assertEqual(spans, [[2.0, 6.0, "drop"], [8.0, 10.0, "drop+noise"]])

        def _fake_map(known_cells, total=100):
            info = types.SimpleNamespace(
                resolution=0.05, width=10,
                origin=types.SimpleNamespace(position=types.SimpleNamespace(x=0.0, y=0.0)),
            )
            data = [0] * known_cells + [-1] * (total - known_cells)
            return types.SimpleNamespace(info=info, data=data)

        base = bench.build_report(
            "sim_explore.sh", 30, "odom_guarded",
            {
                "truth": [(0.0, 0.0, 0.0), (15.0, 2.0, 0.0), (30.0, 4.0, 0.0)],
                "est": [(0.0, 0.0, 0.0), (15.0, 2.02, 0.0), (30.0, 4.02, 0.0)],
                "cmd": [(0.0, 0.2, 0.0), (15.0, 0.2, 0.0)],
                "states": [(0.0, "normal")],
            },
            _fake_map(80),
            label="baseline",
            fault_events=[(0.0, [], 100, 100, 0)],
            map_timeline=[(0.0, 0.1, 0.0), (15.0, 0.5, 0.0), (30.0, 0.8, 0.0)],
            end_ts=30.0,
        )
        fault = bench.build_report(
            "sim_explore.sh", 30, "odom_guarded",
            {
                "truth": [(0.0, 0.0, 0.0), (15.0, 1.0, 0.0), (30.0, 2.0, 0.0)],
                "est": [(0.0, 0.0, 0.0), (15.0, 1.5, 0.0), (30.0, 2.8, 0.0)],
                "cmd": [(0.0, 0.2, 0.0), (15.0, 0.2, 0.0)],
                "states": [(0.0, "normal"), (5.0, "S2"), (15.0, "normal")],
            },
            _fake_map(45),
            label="fault",
            fault_events=[(0.0, [], 10, 10, 0), (4.0, ["drop"], 50, 30, 20), (20.0, [], 100, 70, 30)],
            map_timeline=[(0.0, 0.1, 0.0), (15.0, 0.3, 0.0), (30.0, 0.45, 0.0)],
            end_ts=30.0,
        )
        self.assertEqual(fault["series"]["fault_spans"], [[4.0, 20.0, "drop"]])
        diff = bench.compare_reports(base, fault)
        by_key = {m["key"]: m for m in diff}
        self.assertEqual(by_key["ate_rmse_m"]["status"], "worse")
        self.assertEqual(by_key["map_known"]["status"], "worse")
        self.assertEqual(by_key["slip_events"]["status"], "worse")
        self.assertEqual(by_key["scan_dropped"]["status"], "worse")
        md = bench.format_compare_markdown(diff, base, fault)
        self.assertIn("baseline", md)
        self.assertIn("fault", md)
        self.assertIn("ATE", md)

        # _map_ratios 对含孤立障碍与连续障碍的地图能区分孤立率
        info = types.SimpleNamespace(
            resolution=0.05, width=10,
            origin=types.SimpleNamespace(position=types.SimpleNamespace(x=0.0, y=0.0)),
        )
        grid_iso = [0] * 100
        grid_iso[11] = 100  # 孤立噪点
        grid_iso[55] = 100  # 孤立噪点
        k_ratio, iso_ratio = bench._map_ratios(types.SimpleNamespace(info=info, data=grid_iso))
        self.assertAlmostEqual(k_ratio, 1.0)
        self.assertGreater(iso_ratio, 0.5)

    def test_link_monitor_detects_delay_drop_spike_and_tf_drift(self):
        mon = bench.LinkMonitor(start_ts=100.0)
        # 正常帧
        for i in range(10):
            t = 100.5 + i * 0.1
            mon.record_topic("/scan", t, stamp_ts=t - 0.02)
            mon.record_topic("/odom", t, stamp_ts=t - 0.01)
            mon.record_tf("map", "odom", t, 0.01, 0.0)
            mon.record_tf("odom", "base_link", t, 0.2 * i, 0.0)
        mon.record_tf("base_link", "laser_frame", 100.5, 0.0, 0.0, is_static=True)
        mon.record_topic("/map", 101.0)
        snap_ok = mon.snapshot(now=101.5)
        topics_ok = {r["topic"]: r for r in snap_ok["topics"]}
        tfs_ok = {r["edge"]: r for r in snap_ok["tfs"]}
        self.assertEqual(topics_ok["/scan"]["status"], "ok")
        self.assertEqual(tfs_ok["map → odom"]["status"], "ok")
        self.assertEqual(tfs_ok["base_link → laser_frame"]["status"], "ok")

        # 注入延迟 + 尖刺 + TF 跳变 + 故障统计 + 打滑状态
        mon.record_fault_stats(105.0, ["delay", "spike"], dropped_total=15)
        mon.record_topic("/scan", 105.0, stamp_ts=103.0, detail="越界/尖刺 5 束", extra={"bad_beams": 5})
        mon.record_tf("map", "odom", 105.0, 0.45, 0.0)
        mon.record_slip_state(105.0, "S2")
        snap_bad = mon.snapshot(now=105.2)
        topics_bad = {r["topic"]: r for r in snap_bad["topics"]}
        tfs_bad = {r["edge"]: r for r in snap_bad["tfs"]}
        self.assertEqual(topics_bad["/scan"]["status"], "err")
        self.assertGreaterEqual(topics_bad["/scan"]["lag_ms"], 1900)
        self.assertEqual(tfs_bad["map → odom"]["status"], "warn")
        self.assertGreaterEqual(tfs_bad["map → odom"]["norm_m"], 0.44)
        ev_msgs = " | ".join(e["msg"] for e in snap_bad["events"])
        self.assertIn("delay+spike", ev_msgs)
        self.assertIn("尖刺", ev_msgs)
        self.assertIn("map → odom", ev_msgs)
        self.assertIn("S2", ev_msgs)


class SimGuiStaticTest(unittest.TestCase):
    def test_sources_and_log_classification(self):
        self.assertEqual(sim_gui.SOURCES[0], "全部")
        self.assertEqual(sim_gui.classify_log_line("[fault_bridge] 管线 /scan_raw -> /scan"), "注入")
        self.assertEqual(sim_gui.classify_log_line("[slip_node] confirmed S2"), "打滑")
        self.assertEqual(sim_gui.classify_log_line("[explore_node] frontier 5"), "探索")
        self.assertEqual(sim_gui.classify_log_line("[slam_toolbox] registering scan"), "导航")

    def test_no_bash_lc_or_hardcoded_17_hour(self):
        for fname in ("sim_gui.py", "simcore.py"):
            with open(os.path.join(SANDBOX_DIR, fname), encoding="utf-8") as fh:
                src = fh.read()
            self.assertNotIn("bash -lc", src)
            self.assertNotIn('"-lc"', src)
            self.assertNotIn("17:%s", src)
        with open(os.path.join(SANDBOX_DIR, "sim_gui.py"), encoding="utf-8") as fh:
            gui_src = fh.read()
        self.assertIn("_ui_queue", gui_src)
        self.assertIn("_drain_ui_queue", gui_src)
        self.assertIn("auto_rviz", gui_src)
        self.assertIn("_rviz_proc", gui_src)
        self.assertIn("_watch_rviz_stderr", gui_src)
        for token in ("on_clear_faults", "on_rerun_baseline", "_telemetry_proc",
                      "on_run_ab_compare", "_build_diag_pane", "_redraw_diag", "on_reset_params"):
            self.assertIn(token, gui_src)

    def test_gui_canvas_projection_helpers(self):
        cx, cy = sim_gui.world_to_canvas(5.0, 5.0, 200, 200, pad=10, x_range=(0.0, 10.0), y_range=(0.0, 10.0))
        self.assertAlmostEqual(cx, 100.0, places=3)
        self.assertAlmostEqual(cy, 100.0, places=3)
        pts = sim_gui.series_to_canvas([(0.0, 0.0), (10.0, 1.0)], 220, 120, pad=10, x_max=10.0, y_max=1.0)
        self.assertEqual(len(pts), 2)
        self.assertAlmostEqual(pts[0][0], 10.0, places=3)
        self.assertAlmostEqual(pts[1][0], 210.0, places=3)
        self.assertGreater(pts[0][1], pts[1][1])

    def test_all_sandbox_py_files_compile(self):
        files = sorted(glob.glob(os.path.join(SANDBOX_DIR, "*.py")))
        self.assertGreaterEqual(len(files), 6)
        for path in files:
            with open(path, encoding="utf-8") as fh:
                compile(fh.read(), path, "exec")


class SandboxRvizTest(unittest.TestCase):
    def test_sandbox_rviz_yaml_qos_camera_and_displays(self):
        import yaml
        rviz_path = os.path.join(SANDBOX_DIR, "sandbox.rviz")
        with open(rviz_path, encoding="utf-8") as fh:
            cfg = yaml.safe_load(fh)
        vm = cfg["Visualization Manager"]
        self.assertEqual(vm["Global Options"]["Fixed Frame"], "map")
        view = vm["Views"]["Current"]
        self.assertEqual(view["X"], 5.0)
        self.assertEqual(view["Y"], 5.0)

        displays = {d["Name"]: d for d in vm["Displays"]}
        self.assertEqual(displays["Map"]["Topic"]["Value"], "/map")
        self.assertEqual(displays["Map"]["Topic"]["Durability Policy"], "Volatile")
        expected_topics = {
            "Local Costmap": "/local_costmap/costmap",
            "LaserScan": "/scan",
            "Robot Heading": "/sim/ground_truth",
            "Planned Path": "/plan",
            "Truth Trajectory": "/sim/truth_path",
            "Wheel Odom Trajectory": "/sim/odom_path",
            "Explore Frontiers": "/explore/frontiers",
            "Explore Blacklist": "/explore/blacklist",
            "Sim Status & Slip": "/sim/markers",
        }
        for name, topic in expected_topics.items():
            self.assertIn(name, displays)
            self.assertEqual(displays[name]["Topic"]["Value"], topic)
            self.assertTrue(displays[name]["Enabled"])
        self.assertEqual(displays["RobotModel"]["Description Topic"]["Value"], "/robot_description")


if __name__ == "__main__":
    unittest.main()
