#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""沙盒自动裁判：跑一个场景 → 采一段数据 → 算指标 → 输出 CSV / markdown 行。

用法（在能跑 ROS 的那一侧，先 source /opt/ros/humble/setup.bash）：
    python3 tools/sandbox/bench.py --scenario sim_slip.sh --seconds 30
    python3 tools/sandbox/bench.py --scenario sim_mapping_slip.sh --seconds 60
    python3 tools/sandbox/bench.py --scenario sim_mapping.sh --seconds 60 --csv bench.csv
    python3 tools/sandbox/bench.py --selftest          # 不起 ROS，只测算指标

指标（每行一个场景）：
    ate_rmse_m / ate_max_m   位姿误差（/odometry/filtered，没有就 /odom）对 /sim/ground_truth
    slip_events / slip_s     进非 normal 状态的次数 / 累计时长
    min_clearance_m          真值位姿到地图占用格的最近距离（越小越贴墙）
    jerk_rms                 线速度抖动的 RMS（/cmd_vel 的二阶差分）
    map_known / map_isolated 末帧地图已知率 / 孤立障碍率
"""
from __future__ import print_function

import argparse
import csv
import json
import math
import os
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
SIMCORE = os.path.join(HERE, 'simcore.py')
COLUMNS = ['scenario', 'seconds', 'est', 'ate_rmse_m', 'ate_max_m', 'slip_events',
           'slip_s', 'min_clearance_m', 'jerk_rms', 'map_known', 'map_isolated']


# ------------------------------------------------------------------ 纯计算
def _sorted(series):
    return sorted(series, key=lambda row: row[0])


def _lerp(series, t):
    """series=[(t,x,y)] 已排序；取 t 时刻的 (x, y)，两端外推用最邻近。"""
    if not series:
        return None
    if t <= series[0][0]:
        return series[0][1], series[0][2]
    if t >= series[-1][0]:
        return series[-1][1], series[-1][2]
    lo, hi = 0, len(series) - 1
    while hi - lo > 1:
        mid = (lo + hi) // 2
        if series[mid][0] <= t:
            lo = mid
        else:
            hi = mid
    t0, x0, y0 = series[lo]
    t1, x1, y1 = series[hi]
    span = t1 - t0
    if span <= 1e-9:
        return x1, y1
    a = (t - t0) / span
    return x0 + (x1 - x0) * a, y0 + (y1 - y0) * a


def pose_errors(est, truth):
    """est / truth 都是 [(t, x, y)] → 每个 est 样本对真值的误差（米）。"""
    if not est or not truth:
        return []
    truth = _sorted(truth)
    errors = []
    for t, x, y in est:
        ref = _lerp(truth, t)
        if ref is None:
            continue
        errors.append(math.hypot(x - ref[0], y - ref[1]))
    return errors


def rmse(values):
    if not values:
        return 0.0
    return math.sqrt(sum(v * v for v in values) / len(values))


def jerk_rms(cmds):
    """cmds=[(t, vx, wz)] → 线速度加加速度 RMS（跳过停着的样本）。"""
    cmds = _sorted(cmds)
    accel = []
    for i in range(1, len(cmds)):
        dt = cmds[i][0] - cmds[i - 1][0]
        # 20 Hz 指令里偶尔夹一条乱序/重复时间戳，dt 极小会把差分放大成天文数字
        if dt < 0.02 or dt > 0.2:
            continue
        a = (cmds[i][1] - cmds[i - 1][1]) / dt
        accel.append((cmds[i][0], a, cmds[i][1]))
    jerks = []
    for i in range(1, len(accel)):
        dt = accel[i][0] - accel[i - 1][0]
        if dt < 0.02 or dt > 0.2:
            continue
        if abs(accel[i][2]) < 0.02 and abs(accel[i - 1][2]) < 0.02:
            continue
        jerks.append(abs(accel[i][1] - accel[i - 1][1]) / dt)
    return rmse(jerks), len(jerks)


def map_metrics(cells, res=0.05):
    """cells = [(wx, wy)] 占用格世界坐标；返回 (孤立数, 总数)。

    先按分辨率落到整数格子上，再数 8 邻域里有没有别的占用格。
    """
    step = max(res, 1e-6)
    grid = {}
    for x, y in cells:
        grid[(int(round(x / step)), int(round(y / step)))] = True
    iso = 0
    for (gx, gy) in grid:
        near = 0
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                if dx == 0 and dy == 0:
                    continue
                if (gx + dx, gy + dy) in grid:
                    near += 1
        if near < 2:
            iso += 1
    return iso, len(grid)


def clearance(truth, cells):
    """真值位姿到占用格的最小距离（米）；样本多时抽稀。"""
    if not truth or not cells:
        return None
    truth = _sorted(truth)
    step = max(1, len(truth) // 120)
    poses = truth[::step]
    best = None
    for _, x, y in poses:
        for cx, cy in cells:
            d = math.hypot(x - cx, y - cy)
            if best is None or d < best:
                best = d
                if best < 0.05:
                    return best
    return best


def summarize(scenario, seconds, est_src, series, map_msg, end_ts=None):
    """把采集到的序列算成一行（dict）。series = {truth, est, cmd, states}。"""
    truth = _sorted(series.get('truth') or [])
    est = _sorted(series.get('est') or [])
    errors = pose_errors(est, truth)
    states = _sorted(series.get('states') or [])
    if end_ts is None:
        end_ts = series.get('_end_ts')
    if end_ts is None:
        tail = [seq[-1][0] for seq in (truth, est, series.get('cmd') or [], states) if seq]
        end_ts = max(tail) if tail else None
    slip_events, slip_s, last_state, prev_t = 0, 0.0, 'normal', None
    for t, name in states:
        if name != 'normal' and last_state == 'normal':
            slip_events += 1
        if prev_t is not None and last_state != 'normal':
            slip_s += max(0.0, t - prev_t)
        last_state, prev_t = name, t
    if prev_t is not None and last_state != 'normal' and end_ts is not None and end_ts > prev_t:
        slip_s += end_ts - prev_t
    jrms, jn = jerk_rms(series.get('cmd') or [])
    cells, known, total, iso = [], 0, 0, 0
    if map_msg is not None:
        info = map_msg.info
        data = map_msg.data
        res = info.resolution
        ox, oy = info.origin.position.x, info.origin.position.y
        total = len(data)
        for idx, value in enumerate(data):
            if value >= 0:
                known += 1
            if value >= 65:
                cells.append((ox + (idx % info.width + 0.5) * res,
                              oy + (idx // info.width + 0.5) * res))
        iso, _ = map_metrics(cells, res)
    nearest = clearance(truth, cells)
    return {
        'scenario': scenario,
        'seconds': '%d' % seconds,
        'est': est_src,
        'ate_rmse_m': '%.3f' % rmse(errors),
        'ate_max_m': '%.3f' % (max(errors) if errors else 0.0),
        'slip_events': '%d' % slip_events,
        'slip_s': '%.1f' % slip_s,
        'min_clearance_m': '%.2f' % nearest if nearest is not None else '',
        'jerk_rms': '%.2f' % jrms,
        'map_known': '%.3f' % (float(known) / total) if total else '',
        'map_isolated': '%.3f' % (float(iso) / len(cells)) if cells else '',
        '_jerk_n': jn,
    }


def _downsample(points, max_n=180):
    """均匀抽稀时序/轨迹点，始终保留首尾点。"""
    if not points or len(points) <= max_n or max_n < 2:
        return list(points or [])
    last = len(points) - 1
    out = []
    for i in range(max_n):
        idx = int(round(i * last / float(max_n - 1)))
        out.append(points[idx])
    return out


def extract_fault_spans(fault_events, t0, end_ts=None):
    """从 /sim/fault_stats 时序中提取故障开启区间 [[t0_rel, t1_rel, label], ...]。"""
    events = sorted((fault_events or []), key=lambda row: row[0])
    if not events:
        return []
    spans = []
    cur_label = ""
    cur_start = None
    for row in events:
        t = float(row[0])
        names = row[1] or []
        label = "+".join(sorted(str(n) for n in names))
        if label != cur_label:
            if cur_label and cur_start is not None:
                spans.append([round(max(0.0, cur_start - t0), 2),
                              round(max(0.0, t - t0), 2), cur_label])
            cur_label = label
            cur_start = t if label else None
    tail = float(end_ts) if end_ts is not None else float(events[-1][0])
    if cur_label and cur_start is not None:
        spans.append([round(max(0.0, cur_start - t0), 2),
                      round(max(0.0, max(tail, cur_start) - t0), 2), cur_label])
    return spans


def _map_ratios(map_msg):
    """返回 (known_ratio, isolated_ratio)。"""
    if map_msg is None:
        return None, None
    info = map_msg.info
    data = map_msg.data
    total = len(data)
    if total == 0:
        return None, None
    res = info.resolution
    ox, oy = info.origin.position.x, info.origin.position.y
    known = 0
    cells = []
    for idx, value in enumerate(data):
        if value >= 0:
            known += 1
        if value >= 65:
            cells.append((ox + (idx % info.width + 0.5) * res,
                          oy + (idx // info.width + 0.5) * res))
    iso, _ = map_metrics(cells, res)
    known_ratio = float(known) / float(total)
    iso_ratio = (float(iso) / float(len(cells))) if cells else 0.0
    return known_ratio, iso_ratio


def build_report(scenario, seconds, est_src, series, map_msg, label='',
                 faults=None, explore_snap=None, fault_events=None,
                 map_timeline=None, end_ts=None, diagnostics=None):
    """生成可供 CLI 对比与 GUI 绘图的完整 JSON 报告 {meta, metrics, series}。"""
    row = summarize(scenario, seconds, est_src, series, map_msg, end_ts=end_ts)
    truth = _sorted(series.get('truth') or [])
    est = _sorted(series.get('est') or [])
    cmds = _sorted(series.get('cmd') or [])
    states = _sorted(series.get('states') or [])
    fevents = sorted((fault_events or []), key=lambda item: item[0])
    mtline = sorted((map_timeline or []), key=lambda item: item[0])

    starts = [seq[0][0] for seq in (truth, est, cmds, states, fevents, mtline) if seq]
    t0 = min(starts) if starts else 0.0
    if end_ts is None:
        end_ts = series.get('_end_ts')
    if end_ts is None:
        tails = [seq[-1][0] for seq in (truth, est, cmds, states, fevents, mtline) if seq]
        end_ts = max(tails) if tails else t0

    t_ate = []
    if truth and est:
        for t, x, y in est:
            ref = _lerp(truth, t)
            if ref is None:
                continue
            t_ate.append([round(max(0.0, t - t0), 2),
                          round(math.hypot(x - ref[0], y - ref[1]), 4)])

    t_map = [[round(max(0.0, t - t0), 2), round(k * 100.0, 2), round(iso * 100.0, 2)]
             for t, k, iso in mtline]

    scan_recv, scan_dropped = 0, 0
    if fevents:
        scan_recv = int(fevents[-1][2])
        scan_dropped = int(fevents[-1][4])

    exp = dict(explore_snap or {})
    metrics = {
        'ate_rmse_m': float(row['ate_rmse_m']),
        'ate_max_m': float(row['ate_max_m']),
        'slip_events': int(row['slip_events']),
        'slip_s': float(row['slip_s']),
        'min_clearance_m': float(row['min_clearance_m']) if row.get('min_clearance_m') not in (None, '') else None,
        'jerk_rms': float(row['jerk_rms']),
        'map_known': float(row['map_known']) if row.get('map_known') not in (None, '') else None,
        'map_isolated': float(row['map_isolated']) if row.get('map_isolated') not in (None, '') else None,
        'scan_recv': scan_recv,
        'scan_dropped': scan_dropped,
        'explore_goals': int(exp.get('goals', 0)) if exp else None,
        'explore_succeeded': int(exp.get('succeeded', 0)) if exp else None,
        'explore_failed': int(exp.get('failed', 0)) if exp else None,
        'explore_distance_m': float(exp.get('distance_m', 0.0)) if exp else None,
    }
    return {
        'meta': {
            'scenario': scenario,
            'label': label or scenario,
            'seconds': float(seconds),
            'elapsed_s': round(max(0.0, end_ts - t0), 1),
            'est': est_src,
            'faults': dict(faults or {}),
            'time': time.strftime('%Y-%m-%dT%H:%M:%S'),
        },
        'metrics': metrics,
        'series': {
            'truth_xy': _downsample([[round(x, 3), round(y, 3)] for _, x, y in truth], 180),
            'est_xy': _downsample([[round(x, 3), round(y, 3)] for _, x, y in est], 180),
            't_ate': _downsample(t_ate, 180),
            't_map': _downsample(t_map, 180),
            'fault_spans': extract_fault_spans(fevents, t0, end_ts),
        },
        'diagnostics': diagnostics or series.get('_diagnostics') or {
            'topics': [], 'tfs': [], 'events': [], 'summary': '',
        },
    }


COMPARE_SPEC = (
    ('ate_rmse_m', '定位平均误差 (ATE RMSE)', 'm', 1.0, 'lower', 3),
    ('ate_max_m', '最大定位误差 (ATE Max)', 'm', 1.0, 'lower', 3),
    ('slip_events', '打滑/异常次数', '次', 1.0, 'lower', 0),
    ('slip_s', '异常累计时长', 's', 1.0, 'lower', 1),
    ('map_known', '地图已知覆盖率', '%', 100.0, 'higher', 1),
    ('map_isolated', '孤立障碍噪点率', '%', 100.0, 'lower', 1),
    ('min_clearance_m', '最近障碍净距', 'm', 1.0, 'higher', 2),
    ('jerk_rms', '速度加加速度 (Jerk)', 'm/s²', 1.0, 'lower', 2),
    ('scan_dropped', '故障桥丢帧数', '帧', 1.0, 'lower', 0),
    ('explore_succeeded', '探索完成目标数', '个', 1.0, 'higher', 0),
    ('explore_failed', '探索失败目标数', '个', 1.0, 'lower', 0),
    ('explore_distance_m', '探索行驶里程', 'm', 1.0, 'neutral', 1),
)


def compare_reports(baseline, fault):
    """对比基线(A)与故障组(B)，返回带增减与退化/改善标注的明细列表。"""
    bm = (baseline or {}).get('metrics') or {}
    fm = (fault or {}).get('metrics') or {}
    rows = []
    for key, label, unit, scale, direction, digits in COMPARE_SPEC:
        bv_raw = bm.get(key)
        fv_raw = fm.get(key)
        bv = (float(bv_raw) * scale) if bv_raw is not None else None
        fv = (float(fv_raw) * scale) if fv_raw is not None else None
        delta = (fv - bv) if (bv is not None and fv is not None) else None
        delta_pct = None
        if delta is not None and bv is not None and abs(bv) > 1e-9:
            delta_pct = (delta / abs(bv)) * 100.0
        status = 'info'
        if delta is not None:
            tol = 0.5 * (10 ** (-digits)) if digits > 0 else 0.0
            if abs(delta) <= max(tol, 1e-9):
                status = 'same'
            elif direction == 'lower':
                status = 'worse' if delta > 0 else 'better'
            elif direction == 'higher':
                status = 'worse' if delta < 0 else 'better'
            else:
                status = 'info'
        rows.append({
            'key': key,
            'label': label,
            'unit': unit,
            'digits': digits,
            'direction': direction,
            'base': bv,
            'fault': fv,
            'delta': delta,
            'delta_pct': delta_pct,
            'status': status,
        })
    return rows


def format_compare_markdown(rows, baseline=None, fault=None):
    bname = ((baseline or {}).get('meta') or {}).get('label') or '基线(A)'
    fname = ((fault or {}).get('meta') or {}).get('label') or '故障(B)'
    lines = [
        '| 指标 | %s | %s | 差异 (B - A) | 评价 |' % (bname, fname),
        '|---|---:|---:|---:|---|',
    ]
    tag_map = {'worse': '退化', 'better': '改善', 'same': '持平', 'info': '-'}
    for r in rows:
        d = r['digits']
        fmt = '%%.%df%%s' % d
        btxt = (fmt % (r['base'], r['unit'])) if r['base'] is not None else '-'
        ftxt = (fmt % (r['fault'], r['unit'])) if r['fault'] is not None else '-'
        if r['delta'] is None:
            dtxt = '-'
        else:
            dtxt = ('%%+.%df%%s' % d) % (r['delta'], r['unit'])
            if r['delta_pct'] is not None:
                dtxt += ' (%+.0f%%)' % r['delta_pct']
        lines.append('| %s | %s | %s | %s | %s |'
                     % (r['label'], btxt, ftxt, dtxt, tag_map.get(r['status'], '-')))
    return '\n'.join(lines)


TOPIC_SPECS = (
    ('/scan', '雷达输入', 5.0, 1.5, 0.35, 1.0, False),
    ('/odom', '轮式里程计', 8.0, 1.5, 0.35, 1.0, False),
    ('/odom_guarded', '守门里程计', 5.0, 2.0, 0.40, 1.2, True),
    ('/odometry/filtered', 'EKF 融合定位', 5.0, 2.0, 0.40, 1.2, True),
    ('/map', '栅格地图', 0.15, 8.0, None, None, False),
    ('/cmd_vel', '速度指令', 0.0, 5.0, None, None, True),
    ('/slip/state', '打滑状态机', 0.0, 5.0, None, None, True),
    ('/explore/status', '探索状态机', 0.2, 5.0, None, None, True),
)

TF_CORE_EDGES = (
    ('map', 'odom', 2.5, 0.25, 0.10, False),
    ('odom', 'base_link', 1.5, None, 0.25, False),
    ('base_link', 'laser_frame', None, None, None, True),
)


def _msg_stamp_s(msg):
    """提取 ROS 消息 header.stamp 秒数（无时间戳返回 None）。"""
    stamp = getattr(getattr(msg, 'header', None), 'stamp', None)
    if stamp is None:
        return None
    sec = float(getattr(stamp, 'sec', 0))
    nsec = float(getattr(stamp, 'nanosec', 0))
    val = sec + nsec * 1e-9
    return val if val > 1.0 else None


class LinkMonitor:
    """底层通信与 TF 链路实时诊断器（纯 Python，无 ROS 依赖，便于单测）。"""

    def __init__(self, start_ts=None):
        self.start_ts = float(time.time() if start_ts is None else start_ts)
        self.topics = {}
        self.tfs = {}
        self.events = []
        self._topic_status = {}
        self._tf_status = {}
        self._last_faults = []
        self._last_dropped = 0
        self._last_slip = 'normal'
        self._last_spike_event_ts = 0.0
        self._last_jump_event_ts = {}

    def _push_event(self, now, level, category, msg):
        self.events.append({
            'ts': round(float(now), 2),
            't_rel': round(max(0.0, float(now) - self.start_ts), 1),
            'level': level,
            'category': category,
            'msg': msg,
        })
        if len(self.events) > 120:
            self.events = self.events[-120:]

    def record_topic(self, topic, recv_ts, stamp_ts=None, detail='', extra=None):
        now = float(recv_ts)
        rec = self.topics.get(topic)
        if rec is None:
            rec = {
                'times': [],
                'count': 0,
                'last_ts': None,
                'lag_s': None,
                'max_lag_s': 0.0,
                'detail': '',
                'extra': {},
            }
            self.topics[topic] = rec
        rec['count'] += 1
        rec['last_ts'] = now
        rec['times'].append(now)
        cutoff = now - 3.0
        if len(rec['times']) > 120 or (rec['times'] and rec['times'][0] < cutoff):
            rec['times'] = [t for t in rec['times'] if t >= cutoff]
        if stamp_ts is not None:
            lag = now - float(stamp_ts)
            if -5.0 <= lag <= 3600.0:
                rec['lag_s'] = max(0.0, lag)
                if rec['lag_s'] > rec['max_lag_s']:
                    rec['max_lag_s'] = rec['lag_s']
        if detail:
            rec['detail'] = detail
        if extra:
            rec['extra'].update(extra)
            if topic == '/scan' and int(extra.get('bad_beams', 0)) >= 3:
                if now - self._last_spike_event_ts >= 3.0:
                    self._last_spike_event_ts = now
                    self._push_event(
                        now, 'warn', '雷达',
                        '/scan 检测到 %d 束异常尖刺/越界测距（可能存在反光或 spike 注入）'
                        % int(extra['bad_beams']))

    def record_tf(self, parent, child, recv_ts, x, y, stamp_ts=None, is_static=False):
        now = float(recv_ts)
        p = str(parent or '').lstrip('/')
        c = str(child or '').lstrip('/')
        if not p or not c:
            return
        key = (p, c)
        rec = self.tfs.get(key)
        norm = math.hypot(float(x), float(y))
        if rec is None:
            rec = {
                'times': [],
                'count': 0,
                'last_ts': now,
                'x': float(x),
                'y': float(y),
                'norm_m': norm,
                'jump_m': 0.0,
                'max_jump_m': 0.0,
                'lag_s': None,
                'is_static': bool(is_static),
            }
            self.tfs[key] = rec
        else:
            jump = math.hypot(float(x) - rec['x'], float(y) - rec['y'])
            rec['x'] = float(x)
            rec['y'] = float(y)
            rec['norm_m'] = norm
            rec['jump_m'] = jump
            if jump > rec['max_jump_m']:
                rec['max_jump_m'] = jump
            rec['last_ts'] = now
            if is_static:
                rec['is_static'] = True
            if key == ('map', 'odom') and jump >= 0.10:
                last_ev = self._last_jump_event_ts.get(key, 0.0)
                if now - last_ev >= 2.0:
                    self._last_jump_event_ts[key] = now
                    self._push_event(
                        now, 'warn', 'TF',
                        'TF map → odom 发生 %.2f m 跳变（累计偏移 %.2f m，里程计与 SLAM 校正分叉）'
                        % (jump, norm))
        rec['count'] += 1
        if not is_static:
            rec['times'].append(now)
            cutoff = now - 3.0
            if len(rec['times']) > 120 or (rec['times'] and rec['times'][0] < cutoff):
                rec['times'] = [t for t in rec['times'] if t >= cutoff]
        if stamp_ts is not None and not is_static:
            lag = now - float(stamp_ts)
            if -5.0 <= lag <= 3600.0:
                rec['lag_s'] = max(0.0, lag)

    def record_fault_stats(self, recv_ts, active_names, dropped_total):
        now = float(recv_ts)
        names = sorted(str(x) for x in (active_names or []))
        if names != self._last_faults:
            if names:
                self._push_event(
                    now, 'warn', '故障',
                    'fault_bridge 激活故障：%s' % '+'.join(names))
            elif self._last_faults:
                self._push_event(
                    now, 'ok', '故障',
                    'fault_bridge 已清空全部故障（此前：%s）' % '+'.join(self._last_faults))
            self._last_faults = names
        self._last_dropped = int(dropped_total or 0)

    def record_slip_state(self, recv_ts, state_name):
        now = float(recv_ts)
        st = str(state_name or 'normal')
        if st != self._last_slip:
            if st != 'normal':
                self._push_event(
                    now, 'err' if st in ('S2', 'S3', 'S4', 'failed') else 'warn', '状态',
                    '/slip/state 切入 %s（%s）' % (
                        st, '触发打滑保护/冻结里程计' if st in ('S2', 'S3', 'S4') else '疑似异常观察'))
            else:
                self._push_event(now, 'ok', '状态', '/slip/state 恢复正常（S0/normal）')
            self._last_slip = st

    @staticmethod
    def _calc_hz(times, now):
        valid = [t for t in times if now - t <= 3.0]
        if len(valid) < 2:
            return float(len(valid)) / 3.0 if valid else 0.0
        span = max(valid[-1] - valid[0], 0.1)
        if now - valid[-1] > 1.5:
            span = max(now - valid[0], span)
        return (len(valid) - 1) / span

    def snapshot(self, now=None):
        now = float(time.time() if now is None else now)
        elapsed = max(0.0, now - self.start_ts)
        topic_rows = []
        err_cnt, warn_cnt = 0, 0

        for topic, label, exp_hz, stale_lim, lag_w, lag_e, optional in TOPIC_SPECS:
            rec = self.topics.get(topic)
            if rec is None or rec['last_ts'] is None:
                status = 'idle' if (optional or elapsed < 4.0) else 'err'
                note = '未启用/待发' if optional else ('等待首帧…' if elapsed < 4.0 else '未收到任何消息')
                hz, stale, lag = 0.0, None, None
                count = 0
            else:
                hz = self._calc_hz(rec['times'], now)
                stale = max(0.0, now - rec['last_ts'])
                lag = rec['lag_s']
                count = rec['count']
                status = 'ok'
                reasons = []
                if stale_lim is not None and stale > stale_lim:
                    if optional and exp_hz == 0.0:
                        status = 'idle'
                        reasons.append('空闲 %.1fs' % stale)
                    else:
                        status = 'err'
                        reasons.append('断流 %.1fs' % stale)
                if lag is not None and lag_e is not None and lag >= lag_e:
                    status = 'err'
                    reasons.append('时间戳滞后 %.2fs' % lag)
                elif lag is not None and lag_w is not None and lag >= lag_w:
                    if status == 'ok':
                        status = 'warn'
                    reasons.append('延迟 %.2fs' % lag)
                if exp_hz > 0.0 and status != 'err' and hz < exp_hz * 0.65 and elapsed >= 3.0:
                    status = 'warn'
                    reasons.append('降频 %.1fHz' % hz)
                if topic == '/scan' and self._last_dropped > 0:
                    reasons.append('累计丢帧 %d' % self._last_dropped)
                if rec.get('detail'):
                    reasons.append(rec['detail'])
                note = '；'.join(reasons) if reasons else '正常'

            prev = self._topic_status.get(topic)
            if prev != status:
                if status == 'err' and not (optional and rec is None):
                    self._push_event(now, 'err', '通信', '%s（%s）异常：%s' % (topic, label, note))
                elif status == 'warn':
                    self._push_event(now, 'warn', '通信', '%s（%s）降级：%s' % (topic, label, note))
                elif status == 'ok' and prev in ('err', 'warn'):
                    self._push_event(now, 'ok', '通信', '%s（%s）恢复正常（%.1f Hz）' % (topic, label, hz))
                self._topic_status[topic] = status

            if status == 'err':
                err_cnt += 1
            elif status == 'warn':
                warn_cnt += 1

            topic_rows.append({
                'topic': topic,
                'label': label,
                'status': status,
                'hz': round(hz, 1),
                'lag_ms': round(lag * 1000.0, 0) if lag is not None else None,
                'stale_s': round(stale, 1) if stale is not None else None,
                'count': count,
                'note': note,
            })

        tf_rows = []
        for parent, child, stale_lim, drift_w, jump_w, expect_static in TF_CORE_EDGES:
            edge = (parent, child)
            rec = self.tfs.get(edge)
            name = '%s → %s' % (parent, child)
            if rec is None:
                status = 'idle' if elapsed < 4.0 else 'err'
                note = '等待 TF…' if elapsed < 4.0 else '缺失变换（检查发布节点）'
                hz, stale, norm, jump, is_static = 0.0, None, None, None, expect_static
            else:
                is_static = bool(rec['is_static'])
                stale = 0.0 if is_static else max(0.0, now - rec['last_ts'])
                hz = 0.0 if is_static else self._calc_hz(rec['times'], now)
                norm = rec['norm_m']
                jump = rec['jump_m']
                status = 'ok'
                reasons = []
                if is_static:
                    reasons.append('静态 TF 就绪')
                else:
                    if stale_lim is not None and stale > stale_lim:
                        status = 'err'
                        reasons.append('停更 %.1fs' % stale)
                    if drift_w is not None and norm >= drift_w:
                        if status == 'ok':
                            status = 'warn'
                        reasons.append('偏移 %.2fm' % norm)
                    if jump_w is not None and jump >= jump_w:
                        if status == 'ok':
                            status = 'warn'
                        reasons.append('跳变 %.2fm' % jump)
                note = '；'.join(reasons) if reasons else '正常'

            prev = self._tf_status.get(edge)
            if prev != status:
                if status == 'err':
                    self._push_event(now, 'err', 'TF', 'TF %s 异常：%s' % (name, note))
                elif status == 'warn':
                    self._push_event(now, 'warn', 'TF', 'TF %s 告警：%s' % (name, note))
                elif status == 'ok' and prev in ('err', 'warn'):
                    self._push_event(now, 'ok', 'TF', 'TF %s 恢复正常' % name)
                self._tf_status[edge] = status

            if status == 'err':
                err_cnt += 1
            elif status == 'warn':
                warn_cnt += 1

            tf_rows.append({
                'edge': name,
                'status': status,
                'hz': round(hz, 1),
                'stale_s': round(stale, 1) if stale is not None else None,
                'norm_m': round(norm, 2) if norm is not None else None,
                'jump_m': round(jump, 2) if jump is not None else None,
                'static': is_static,
                'note': note,
            })

        if err_cnt:
            summary = '发现 %d 项严重异常、%d 项降级告警（见下方红/黄项与诊断事件）' % (err_cnt, warn_cnt)
        elif warn_cnt:
            summary = '存在 %d 项降级/漂移告警，链路仍可运行' % warn_cnt
        else:
            summary = '核心话题与 TF 链路正常'

        return {
            'topics': topic_rows,
            'tfs': tf_rows,
            'events': list(self.events[-60:]),
            'summary': summary,
        }


# ------------------------------------------------------------------ 采集
class Collector(object):
    """按话题收时间序列；rclpy 只在真正采集时才导入，--selftest 不依赖 ROS。"""

    def __init__(self):
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
        from geometry_msgs.msg import PoseStamped, Twist
        from nav_msgs.msg import OccupancyGrid, Odometry
        from sensor_msgs.msg import LaserScan
        from std_msgs.msg import String
        from tf2_msgs.msg import TFMessage

        rclpy.init()
        self._node = Node('sandbox_bench')
        self._rclpy = rclpy
        self.series = {'truth': [], 'filtered': [], 'guarded': [], 'odom': [],
                       'cmd': [], 'states': []}
        self.map_msg = None
        self._last_map_sig = None
        self._end_ts = None
        self._final_map = None
        self.fault_events = []
        self.map_timeline = []
        self._last_map_sample_ts = 0.0
        self.explore_snap = {}
        self.link_mon = LinkMonitor()
        node = self._node
        node.create_subscription(PoseStamped, '/sim/ground_truth',
                                 self._on_truth, 10)
        node.create_subscription(Odometry, '/odometry/filtered',
                                 self._on_filtered, 10)
        # 使用 qos_profile_sensor_data 同时兼容 RELIABLE 与 BEST_EFFORT 发布者
        from rclpy.qos import qos_profile_sensor_data
        node.create_subscription(LaserScan, '/scan', self._on_scan,
                                 qos_profile_sensor_data)
        node.create_subscription(Odometry, '/odom_guarded', self._on_guarded,
                                 qos_profile_sensor_data)
        node.create_subscription(Odometry, '/odom', self._on_odom,
                                 qos_profile_sensor_data)
        node.create_subscription(Twist, '/cmd_vel', self._on_cmd, 10)
        node.create_subscription(String, '/slip/state', self._on_state, 20)
        node.create_subscription(String, '/sim/fault_stats', self._on_fault_stats, 10)
        node.create_subscription(String, '/explore/status', self._on_explore_status, 10)
        node.create_subscription(TFMessage, '/tf', self._on_tf, 50)
        latched = False
        try:
            latched = (DurabilityPolicy.TRANSIENT_LOCAL,
                       ReliabilityPolicy.RELIABLE)
        except Exception:                                  # noqa: BLE001
            latched = False
        if latched:
            qos = QoSProfile(depth=1)
            qos.durability = latched[0]
            qos.reliability = latched[1]
            node.create_subscription(OccupancyGrid, '/map', self._on_map, qos)
            tf_qos = QoSProfile(depth=50)
            tf_qos.durability = latched[0]
            tf_qos.reliability = latched[1]
            node.create_subscription(TFMessage, '/tf_static', self._on_tf_static, tf_qos)
        node.create_subscription(OccupancyGrid, '/map', self._on_map, 1)

    # ---- 回调
    def _on_scan(self, msg):
        now = time.time()
        rmin = float(getattr(msg, 'range_min', 0.0) or 0.0)
        rmax = float(getattr(msg, 'range_max', 0.0) or 0.0)
        ranges = getattr(msg, 'ranges', ()) or ()
        bad = 0
        if rmax > rmin and ranges:
            for r in ranges:
                if math.isfinite(r) and (r < rmin * 0.9 or r > rmax * 1.05):
                    bad += 1
        detail = ('越界/尖刺 %d 束' % bad) if bad else ''
        self.link_mon.record_topic(
            '/scan', now, stamp_ts=_msg_stamp_s(msg), detail=detail,
            extra={'bad_beams': bad, 'beams': len(ranges)})

    def _on_tf_common(self, msg, is_static):
        now = time.time()
        for tf in (getattr(msg, 'transforms', ()) or ()):
            tr = tf.transform.translation
            self.link_mon.record_tf(
                getattr(tf.header, 'frame_id', ''),
                getattr(tf, 'child_frame_id', ''),
                now, tr.x, tr.y,
                stamp_ts=_msg_stamp_s(tf), is_static=is_static)

    def _on_tf(self, msg):
        self._on_tf_common(msg, False)

    def _on_tf_static(self, msg):
        self._on_tf_common(msg, True)

    def _on_truth(self, msg):
        p = msg.pose.position
        self.series['truth'].append((time.time(), p.x, p.y))

    def _on_filtered(self, msg):
        now = time.time()
        p = msg.pose.pose.position
        self.series['filtered'].append((now, p.x, p.y))
        self.link_mon.record_topic('/odometry/filtered', now, stamp_ts=_msg_stamp_s(msg))

    def _on_guarded(self, msg):
        now = time.time()
        p = msg.pose.pose.position
        self.series['guarded'].append((now, p.x, p.y))
        self.link_mon.record_topic('/odom_guarded', now, stamp_ts=_msg_stamp_s(msg))

    def _on_odom(self, msg):
        now = time.time()
        p = msg.pose.pose.position
        self.series['odom'].append((now, p.x, p.y))
        self.link_mon.record_topic('/odom', now, stamp_ts=_msg_stamp_s(msg))

    def _on_cmd(self, msg):
        now = time.time()
        self.series['cmd'].append(
            (now, msg.linear.x, msg.angular.z))
        self.link_mon.record_topic(
            '/cmd_vel', now, detail='v=%.2f w=%.2f' % (msg.linear.x, msg.angular.z))

    def _on_state(self, msg):
        now = time.time()
        try:
            data = json.loads(msg.data)
        except Exception:                                  # noqa: BLE001
            return
        name = (data.get('trusted_state') or data.get('state') or 'S0')
        name = str(name)
        # S0 是正常态（可信状态机）；其它（S1~S4 / slip / recovery / failed）都算异常段
        if name.upper() == 'S0' or name.lower() == 'normal':
            name = 'normal'
        self.series['states'].append((now, name))
        self.link_mon.record_topic('/slip/state', now, detail=name)
        self.link_mon.record_slip_state(now, name)

    def _on_map(self, msg):
        stamp = getattr(getattr(msg, 'header', None), 'stamp', None)
        sig = (
            getattr(stamp, 'sec', None),
            getattr(stamp, 'nanosec', None),
            len(getattr(msg, 'data', ()) or ()),
        )
        if sig[0] is not None and sig == self._last_map_sig:
            return
        self._last_map_sig = sig
        self.map_msg = msg
        now = time.time()
        self.link_mon.record_topic('/map', now, stamp_ts=_msg_stamp_s(msg))
        if now - self._last_map_sample_ts >= 1.0:
            self._last_map_sample_ts = now
            known_r, iso_r = _map_ratios(msg)
            if known_r is not None:
                self.map_timeline.append((now, known_r, iso_r or 0.0))

    def _on_fault_stats(self, msg):
        now = time.time()
        try:
            data = json.loads(msg.data or '{}')
        except Exception:                                  # noqa: BLE001
            return
        active = sorted((data.get('active') or {}).keys())
        counts = data.get('counts') or {}
        recv_tot = sum(int((v or {}).get('recv', 0)) for v in counts.values())
        sent_tot = sum(int((v or {}).get('sent', 0)) for v in counts.values())
        drop_tot = sum(int((v or {}).get('dropped', 0)) for v in counts.values())
        self.fault_events.append((now, active, recv_tot, sent_tot, drop_tot))
        self.link_mon.record_fault_stats(now, active, drop_tot)

    def _on_explore_status(self, msg):
        now = time.time()
        try:
            data = json.loads(msg.data or '{}')
        except Exception:                                  # noqa: BLE001
            return
        if isinstance(data, dict):
            self.explore_snap = data
            st = str(data.get('state') or '')
            self.link_mon.record_topic('/explore/status', now, detail=st)

    # ---- 运行
    def spin(self, seconds, live_out='', scenario='', label='', faults=None,
             live_interval_s=1.5):
        from rclpy.executors import SingleThreadedExecutor
        executor = SingleThreadedExecutor()
        executor.add_node(self._node)
        deadline = time.time() + seconds
        last_flush = 0.0
        try:
            while time.time() < deadline:
                executor.spin_once(timeout_sec=0.1)
                if live_out and time.time() - last_flush >= live_interval_s:
                    last_flush = time.time()
                    est_src, s_copy, m_msg = self.result()
                    rep = build_report(
                        scenario or 'live', seconds, est_src, s_copy, m_msg,
                        label=label or '当前运行', faults=faults,
                        explore_snap=self.explore_snap,
                        fault_events=self.fault_events,
                        map_timeline=self.map_timeline, end_ts=last_flush)
                    _write_json_atomic(live_out, rep)
        finally:
            self._end_ts = time.time()
            if live_out:
                est_src, s_copy, m_msg = self.result()
                rep = build_report(
                    scenario or 'live', seconds, est_src, s_copy, m_msg,
                    label=label or '当前运行', faults=faults,
                    explore_snap=self.explore_snap,
                    fault_events=self.fault_events,
                    map_timeline=self.map_timeline, end_ts=self._end_ts)
                _write_json_atomic(live_out, rep)
            executor.shutdown()
            self._node.destroy_node()
            self._rclpy.try_shutdown()

    def result(self):
        src, series = select_est_series(self.series)
        series['_end_ts'] = self._end_ts
        series['_diagnostics'] = self.link_mon.snapshot(self._end_ts)
        return src, series, self.map_msg


def select_est_series(series):
    """按优先级挑选估计位姿：filtered > guarded > odom（避免单条杂讯压过完整序列）。"""
    filtered = series.get('filtered') or []
    guarded = series.get('guarded') or []
    odom = series.get('odom') or []
    if len(filtered) >= 2:
        src, est = 'filtered', filtered
    elif len(guarded) >= 2:
        src, est = 'odom_guarded', guarded
    elif len(odom) >= 2:
        src, est = 'odom', odom
    elif filtered:
        src, est = 'filtered', filtered
    elif guarded:
        src, est = 'odom_guarded', guarded
    else:
        src, est = 'odom', odom
    out = {'truth': series.get('truth') or [], 'est': est,
           'cmd': series.get('cmd') or [], 'states': series.get('states') or []}
    return src, out


# ------------------------------------------------------------------ 跑场景
def _sim_root_env():
    return (os.environ.get('MYBOT_SIM_ROOT')
            or os.environ.get('MYBOT_SIM_HOME')
            or os.path.join(os.path.expanduser('~'), 'mybot_sim'))


def _sim_domain():
    try:
        with open(os.path.join(_sim_root_env(), 'sim.json'),
                  encoding='utf-8') as fh:
            return json.load(fh).get('domain')
    except Exception:                                      # noqa: BLE001
        return None


def _env():
    env = dict(os.environ)
    domain = _sim_domain()
    if domain is not None:
        env['ROS_DOMAIN_ID'] = str(domain)
    return env


def _simcore(*args):
    cmd = [sys.executable, SIMCORE] + list(args)
    return subprocess.run(cmd, env=_env()).returncode


def _write_json_atomic(path, payload):
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    tmp = path + '.tmp'
    with open(tmp, 'w', encoding='utf-8') as fh:
        json.dump(payload, fh, ensure_ascii=False, indent=2)
    os.replace(tmp, path)


def _read_faults_file():
    path = os.path.join(_sim_root_env(), 'faults.json')
    try:
        with open(path, encoding='utf-8') as fh:
            data = json.load(fh)
        return data if isinstance(data, dict) else {}
    except Exception:                                      # noqa: BLE001
        return {}


def run_once(scenario, seconds, warmup, no_run=False, live_out='', label=''):
    # 采集节点必须和场景在同一个 ROS_DOMAIN_ID 下，否则收不到任何话题
    domain = _sim_domain()
    if domain is not None:
        os.environ['ROS_DOMAIN_ID'] = str(domain)
    if not no_run:
        rc = _simcore('run', scenario)
        if rc != 0:
            raise SystemExit('场景启动失败（rc=%s）' % rc)
    try:
        time.sleep(warmup)
        collector = Collector()
        faults = _read_faults_file()
        collector.spin(seconds, live_out=live_out, scenario=scenario,
                       label=label, faults=faults)
        est_src, series, map_msg = collector.result()
        return (est_src, series, map_msg,
                collector.explore_snap, collector.fault_events,
                collector.map_timeline, faults)
    finally:
        if not no_run:
            _simcore('stop')


def selftest():
    truth = [(0.0, 0.0, 0.0), (1.0, 1.0, 0.0), (2.0, 2.0, 0.0)]
    est = [(0.0, 0.0, 0.0), (1.0, 1.1, 0.0), (2.0, 2.0, 0.0)]
    errs = pose_errors(est, truth)
    assert len(errs) == 3 and abs(errs[1] - 0.1) < 1e-6, errs
    assert abs(rmse([0.0, 0.3, 0.4]) - math.sqrt((0.09 + 0.16) / 3)) < 1e-9
    jrms, n = jerk_rms([(0.0, 0.0, 0.0), (0.1, 0.1, 0.0), (0.2, 0.2, 0.0),
                        (0.3, 0.3, 0.0)])
    assert n == 2 and jrms == 0.0, (jrms, n)
    assert map_metrics([(0.0, 0.0), (0.0, 0.0)])[0] == 1
    assert map_metrics([(0.0, 0.0), (0.05, 0.0), (0.0, 0.05)])[0] == 0
    assert abs(clearance([(0.0, 0.0, 0.0)], [(0.3, 0.4)]) - 0.5) < 1e-6
    row = summarize('s', 3, 'filtered',
                    {'truth': truth, 'est': est,
                     'cmd': [(0.0, 0.0, 0.0), (0.1, 0.1, 0.0)],
                     'states': [(0.0, 'normal'), (1.0, 'slip'),
                                (2.0, 'normal'), (3.0, 'slip')]},
                    None)
    assert row['slip_events'] == '2' and row['slip_s'] == '1.0', row
    row_tail = summarize('s', 5, 'odom_guarded',
                         {'truth': [(0.0, 0.0, 0.0), (5.0, 1.0, 0.0)],
                          'est': [(0.0, 0.0, 0.0), (5.0, 1.0, 0.0)],
                          'cmd': [],
                          'states': [(0.0, 'normal'), (1.0, 'slip')]},
                         None)
    assert row_tail['slip_events'] == '1' and row_tail['slip_s'] == '4.0', row_tail
    src_g, _ = select_est_series({'filtered': [], 'guarded': [(1.0, 0.0, 0.0)], 'odom': [(1.0, 1.0, 1.0)]})
    assert src_g == 'odom_guarded', src_g
    print('selftest ok')


def main():
    parser = argparse.ArgumentParser(prog='bench')
    parser.add_argument('--scenario', default='sim_slip.sh')
    parser.add_argument('--seconds', type=int, default=30)
    parser.add_argument('--warmup', type=float, default=6.0)
    parser.add_argument('--csv', default='')
    parser.add_argument('--no-run', action='store_true',
                        help='场景已经在跑，只采集不再启停')
    parser.add_argument('--series-out', default='',
                        help='输出完整时序与统计 JSON（供 GUI/对照绘图）')
    parser.add_argument('--live-out', default='',
                        help='采集过程中周期刷新实时快照 JSON')
    parser.add_argument('--label', default='',
                        help='报告标签（如 无故障基线 / 故障注入）')
    parser.add_argument('--compare', nargs=2, metavar=('BASE_JSON', 'FAULT_JSON'),
                        default=None, help='直接对比两份报告 JSON 并打印差异表')
    parser.add_argument('--selftest', action='store_true')
    args = parser.parse_args()
    if args.selftest:
        selftest()
        return 0
    if args.compare:
        with open(args.compare[0], encoding='utf-8') as fh:
            base_rep = json.load(fh)
        with open(args.compare[1], encoding='utf-8') as fh:
            fault_rep = json.load(fh)
        diff_rows = compare_reports(base_rep, fault_rep)
        print(format_compare_markdown(diff_rows, base_rep, fault_rep))
        return 0
    est_src, series, map_msg, explore_snap, fault_events, map_timeline, faults = run_once(
        args.scenario, args.seconds, args.warmup, args.no_run,
        live_out=args.live_out, label=args.label)
    row = summarize(args.scenario, args.seconds, est_src, series, map_msg)
    print(' | '.join(COLUMNS))
    print(' | '.join(str(row.get(k, '')) for k in COLUMNS))
    if args.series_out:
        rep = build_report(
            args.scenario, args.seconds, est_src, series, map_msg,
            label=args.label, faults=faults, explore_snap=explore_snap,
            fault_events=fault_events, map_timeline=map_timeline,
            end_ts=series.get('_end_ts'))
        _write_json_atomic(args.series_out, rep)
        print('完整报告已写入 %s' % args.series_out)
    if args.csv:
        exists = os.path.exists(args.csv)
        with open(args.csv, 'a', newline='', encoding='utf-8') as fh:
            writer = csv.DictWriter(fh, fieldnames=COLUMNS, extrasaction='ignore')
            if not exists:
                writer.writeheader()
            writer.writerow(row)
        print('已追加到 %s' % args.csv)
    return 0


if __name__ == '__main__':
    sys.exit(main())
