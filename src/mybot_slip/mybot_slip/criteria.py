"""判据层：一个 0.3 s 窗口 -> 一个「有没有打滑 / 哪一类」的结论。

对应方案 v1.1 的 P1~P5。这里的实现刻意保持「纯函数」：
输入是 windows.py 产出的窗口字典，输出是结论字典，不碰 ROS、不碰时间。

为什么不再用「扫描变化百分比」那种粗糙代理：
它会同时被转向、动态障碍、回波噪声触发；而下面每条判据都要求
「某个量按运动学应该怎么变，实际没怎么变」——有方向、有符号、有量纲。
"""
import math

from . import ranges as ranges_mod


DEFAULTS = {
    # ---- 窗口与使能 ----
    'v_floor': 0.10,          # 归一化滑移率的分母下限 m/s
    'omega_min': 0.30,        # 旋转判据的使能死区 rad/s
    'd_floor_m': 0.03,        # 方案 §12：绝对位移死区 0.03 m
    # ---- 阈值 ----
    'r_high': 0.60,           # 确认用滑移率
    'r_low': 0.36,            # 解除用（= 0.6 * r_high）
    'r_omega': 0.60,
    'r_wheel': 0.60,
    'thresh_abs_m': 0.05,     # 绝对下限上限（会按运动量缩放）
    'thresh_scale': 0.5,      # 自适应系数：thresh_eff = min(abs, scale*denc)
    'thresh_lat_m': 0.03,     # 横向滑移
    'thresh_over_m': 0.05,    # 过位移（下坡滑行）
    # P1/P2 的绝对差下限。方案 §12 只有 thresh_dist + α 的自适应门槛
    # （effective_threshold = min(0.05, 0.5*denc)），没有额外的固定下限。
    # 原来写 0.03 是配合"点对点 ICP 噪声 1.5 cm"的经验值；换成点对线后
    # dx 误差已到毫米级（真包 1031 窗 dx 中位 0.7 mm），再卡 3 cm 会让
    # "限速到 0.10 m/s 时一个窗只有 4 cm"的候选窗永远不成立 → 候选长不到
    # 两个窗 → S1 无限震荡。默认跟方案走，留参数供需要时收紧。
    'min_shortfall_m': 0.0,
    'stall_eps_m': 0.005,     # 堵转：几乎没有位移
    'max_scan_motion_m': 0.045,  # 两帧扫描「没动」的上限（真打滑应 ≈0；ICP 失败会≈真实位移）
    'stall_eps_omega': 0.05,  # 堵转：几乎没有转角 rad/s
    'stall_cmd_linear': 0.05,
    'stall_cmd_angular': 0.15,
    'wheel_base_m': 0.175,    # 轮距，用于左右轮反解
    'scan_valid_ratio': 0.60,  # 激光置信度门槛（内点比例 ≥0.60）
    'score_min': 0.65,        # 激光匹配分下限（方案 12 章）
    # 不依赖配准的"世界没动"旁路：两帧扫描最近点位移中位数 <= 它就采信。
    # 0 = 关闭（只看 score_min，与方案 12 章字面一致）。
    'static_trust_m': 0.0,
    # P1-b：视野变化量 / 编码器位移 的上限（0=关闭）。几何退化（大平面正对、
    # 配准无平移信息）时，这条不依赖配准，靠"轮子走得多、视野变得少"判滑移。
    'motion_ratio_max': 0.0,   # P1-b 默认关：实测走廊直行时 motion 也才 0.02~0.05，分不开
    'min_beams': 30,          # 有效束数下限（方案 12 章）
    'turn_limit_rad': 0.30,   # 窗内转角超过它时 P1 只作参考（按 rad/s 判）
    'omega_turn': 0.30,       # 方案 §12：转速超过它算"在转向"
    'k_turn': 1.5,            # 方案 §12：转向时阈值放大的倍数
    'max_tilt_deg': 10.0,     # 方案 §12：IMU 倾斜超过 10° 就不判（2D 假设不成立）
    'imu_timeout_s': 0.10,    # 方案 §12：IMU 超过 100 ms 没数据视为不可用
    'angular_require_same_sign': True,  # P4 要求编码器与陀螺同向，反向视为传感器问题
    # P1-b 的前提：车体自己得是静止的。实测顶着箱子时 |a| 去均值 RMS 1.0~2.3、
    # 正常行驶 4.4~6.0 m/s²；不设这一条，长走廊直行会被判成滑移（孔径问题）。
    'p1b_max_acc_rms': 3.0,   # 0 = 关闭这条前提
}

TYPES = (
    'STALL', 'WHEEL_L', 'WHEEL_R', 'ANGULAR_SLIP',
    'LINEAR_SLIP', 'LATERAL_SLIP', 'OVERRUN', 'SENSOR_CONFLICT',
)

# 出现多个候选时的优先次序：越靠前越具体、越紧急。
# SENSOR_CONFLICT 提到最前面——《补充说明》§3 里它是"两路观测量级冲突、
# 定位不可判定"的证据，宁可进保守模式（S3/S4）也不能当成一次普通打滑去恢复；
# 否则"让转不转 + 编码器还有 2 cm 位移"会被 P1 抢走，判成 LINEAR_SLIP。
TYPES = (
    'SENSOR_CONFLICT', 'STALL', 'WHEEL_L', 'WHEEL_R', 'ANGULAR_SLIP',
    'LINEAR_SLIP', 'LATERAL_SLIP', 'OVERRUN',
)

# 出现多个候选时的优先次序：越靠前越具体、越紧急
PRIORITY = {t: i for i, t in enumerate(TYPES)}


def effective_threshold(denc, p):
    """随窗口运动量缩放的绝对下限。

    文档 5.2 的要点：低速时 denc 只有几厘米，固定 0.05 m 门槛会让
    「完全卡死」在数学上永远判不出来。这里按 denc 的一半缩放。
    """
    denc = abs(denc or 0.0)
    return min(p['thresh_abs_m'], p['thresh_scale'] * denc)


def _slip_ratio(expected, measured, floor):
    """归一化滑移率：1 = 完全没动，0 = 完全一致，负数 = 动得比预期多。"""
    denom = max(abs(expected), floor)
    if denom <= 1e-9:
        return 0.0
    return (expected - measured) / denom


def evaluate(win, params=None, fit=None):
    """返回 {'type', 'slip', 'ratios', 'reasons', 'detail'}。

    - `slip=True` 表示**本窗口**有异常候选，连续确认由状态机负责；
    - `type=None` 表示正常；
    - `fit` 可传入已算好的平移估计，省一次计算。
    """
    p = dict(DEFAULTS)
    if params:
        p.update(params)

    out = {
        'slip': False, 'type': None, 'ratios': {}, 'reasons': [],
        'detail': {}, 'usable': True,
    }

    if not win.get('valid'):
        out['usable'] = False
        out['reasons'].append(win.get('reason') or '窗口无效')
        return out
    if win.get('warmup'):
        out['usable'] = False
        out['reasons'].append('warmup')
        return out

    denc = win.get('denc') or 0.0
    # 这个窗车体自己走了多少（编码器口径）：状态机用它区分"明显在往前走的干净窗"
    # 和"停着/抖了一下"的空白窗——只有后者才允许在确认期被容忍。
    out['move_m'] = abs(denc)
    dtheta_enc = win.get('dtheta_enc') or 0.0
    dtheta_imu = win.get('dtheta_imu')
    dt = win.get('dt') or p.get('window_s', 0.3)
    cmd_v = win.get('cmd_linear') or 0.0
    cmd_w = win.get('cmd_angular') or 0.0
    v_floor = max(p['v_floor'] * dt, p['d_floor_m'])

    # ---------- 方案 §12：IMU 超时 / 车身倾斜 -> 这一窗不判 ----------
    out['detail']['tilt_deg'] = win.get('tilt_deg')
    if win.get('imu_stale'):
        out['usable'] = False
        out['reasons'].append('IMU 超过 %.0f ms 没数据' % (p['imu_timeout_s'] * 1000))
        return out
    tilt = win.get('tilt_deg')
    if tilt is not None and abs(tilt) > p['max_tilt_deg']:
        out['usable'] = False
        out['reasons'].append('车身倾斜 %.1f°（>%.0f°，2D 假设不成立）'
                              % (tilt, p['max_tilt_deg']))
        return out

    # ---------- 激光平移估计 ----------
    if fit is None:
        if win.get('scan_ok'):
            fit = ranges_mod.fit_translation(win['scan_prev'], win['scan_cur'])
        else:
            fit = {'ok': False, 'reason': '无扫描', 'quality': 0.0, 'dx': None, 'dy': None,
                   'beams': 0, 'coverage': 0.0, 'residual': None}
    detail = out['detail']
    detail['fit'] = fit
    scan_ok = bool(fit.get('ok')) and fit.get('coverage', 0.0) >= 0.0
    covered = (fit.get('coverage', 1.0) >= p['scan_valid_ratio']) and \
        (fit.get('beams', 0) >= p['min_beams'])
    # 方案 §12 的 score_min 是"配准可信"的门。但顶着箱子/贴墙时视野里全是近处大目标，
    # 内点比天然低（实测 0.24~0.58），配准分不可信；此时若两帧扫描的最近点位移本身就很
    # 小（<= static_trust_m），"世界没动"这个事实是**不依赖配准**直接量出来的，可以采信。
    # static_trust_m = 0 表示关闭该旁路，行为与只看 score_min 完全一致。
    motion = fit.get('motion')
    strong = (fit.get('quality', 0.0) >= p['score_min']) or \
        (p['static_trust_m'] > 0.0 and motion is not None
         and motion <= p['static_trust_m'])
    scan_trusted = scan_ok and covered and strong

    # turning 不依赖车轮：单轮打滑会在编码器差速上造出假转角，再用它判
    # "是否在转弯"去屏蔽 P1/P3 是循环论证。有 IMU 就用陀螺判。
    _wz_ref = dtheta_imu if dtheta_imu is not None else dtheta_enc
    turning = abs(_wz_ref) / dt > p['turn_limit_rad'] if dt else False
    # 方案 §12：转速 > ω_turn 时，阈值按 k_turn 放大（转向时 ICP 误差本来就大）
    k = p['k_turn'] if dt and abs(_wz_ref) / dt > p['omega_turn'] else 1.0
    detail['threshold_scale'] = k

    ratios = out['ratios']
    cands = []

    # ---------- P5 堵转：有指令、但轮子和车都没动 ----------
    cmd_active = abs(cmd_v) >= p['stall_cmd_linear'] or abs(cmd_w) >= p['stall_cmd_angular']
    if cmd_active and win.get('odom_ok'):
        no_travel = abs(denc) < p['stall_eps_m']
        ang_seen = max(abs(dtheta_enc), abs(dtheta_imu or 0.0))
        no_turn = (ang_seen / dt) < p['stall_eps_omega'] if dt else True
        if no_travel and no_turn:
            ratios['stall'] = 1.0
            cands.append(('STALL', 1.0, '有指令（v=%.2f w=%.2f）但 odom 位移 %.3fm、转角 %.3frad'
                          % (cmd_v, cmd_w, denc, dtheta_enc)))

    # ---------- P4 旋转滑移：编码器说转了，陀螺说不转 ----------
    if dtheta_imu is not None and abs(dtheta_enc) >= p['omega_min'] * dt:
        ang_sign = 1.0 if dtheta_enc >= 0.0 else -1.0
        s_w = _slip_ratio(abs(dtheta_enc), ang_sign * dtheta_imu, floor=p['omega_min'] * dt)
        ratios['omega'] = s_w
        # 真滑移是「转得比说的少」，两者方向一致；方向相反多半是左右轮接线
        # 或者陀螺符号反了，那不是滑移，报出来会把人带偏（真机上见过 0.69 vs -0.30）。
        same_sign = (dtheta_enc * dtheta_imu) >= 0.0
        detail['angular_same_sign'] = same_sign
        if s_w >= p['r_omega'] and (same_sign or not p.get('angular_require_same_sign', True)):
            cands.append(('ANGULAR_SLIP', s_w,
                          '编码器转速 %.2frad/s，陀螺只有 %.2frad/s（滑移率 %.2f）'
                          % (dtheta_enc / dt, dtheta_imu / dt, s_w)))
        elif s_w >= p['r_omega'] and not same_sign:
            detail['angular_sign_mismatch'] = (round(dtheta_enc / dt, 2),
                                               round(dtheta_imu / dt, 2))

    # ---------- P3 左右轮独立滑移 ----------
    # 前置条件：车体确实往前走了，「单轮期望位移」才有意义。
    # dx≈0 时 exp_l = dx - half ≈ 0，而 d_left > 0，会算出 -1.0 这种假滑移率；
    # 那其实是「整体没动」，归 P1 管，这里不该参与（否则真机上满屏 -1.0）。
    dx = fit.get('dx') or 0.0
    p3_allowed = abs(dx) >= p['d_floor_m']
    if win.get('wheel_ok') and dtheta_imu is not None and scan_trusted \
            and not turning and p3_allowed:
        half = 0.5 * p['wheel_base_m'] * dtheta_imu
        exp_l = dx - half
        exp_r = dx + half
        s_l = abs(win['d_left'] - exp_l) / max(abs(win['d_left']), abs(exp_l), v_floor)
        s_r = abs(win['d_right'] - exp_r) / max(abs(win['d_right']), abs(exp_r), v_floor)
        ratios['wheel_l'] = s_l
        ratios['wheel_r'] = s_r
        if s_l >= p['r_wheel'] and s_l > s_r + 0.1:
            cands.append(('WHEEL_L', s_l, '左轮走了 %.3fm，期望 %.3fm' % (win['d_left'], exp_l)))
        elif s_r >= p['r_wheel'] and s_r > s_l + 0.1:
            cands.append(('WHEEL_R', s_r, '右轮走了 %.3fm，期望 %.3fm' % (win['d_right'], exp_r)))

    # ---------- P1 直行滑移：轮子说走了，激光说没走 ----------
    # 但 ICP 在长走廊会陷局部极小（车走了 6.6 cm 却算出 dx≈0），单看 dx 会把
    # 正常行驶判成打滑。区分办法：真打滑时两帧扫描来自同一视角（motion≈0），
    # ICP 失败时扫描其实变了（motion≈真实位移）。motion 明显不为 0 就不判。
    motion = fit.get('motion')
    scan_static = (motion is None) or (motion <= p['max_scan_motion_m'])
    # 配准质量差时（顶着箱子那种退化场景，quality 常只有 0.24~0.58），
    # 只要"两种初值都收敛到 dx≈0"，这个 0 仍然是可信的——真走了的话，
    # 从里程计初值出发的 ICP 会跟着走（实测走廊直行：dx=0.067 ≈ 编码器 0.066）。
    static_fit = (abs(fit['dx'] or 0.0) <= p.get('d_floor_m', 0.03)
                  and (fit['quality'] or 0.0) >= p.get('static_quality_min', 0.30)
                  and (fit['coverage'] or 0.0) >= p['scan_valid_ratio'])
    if (scan_trusted or static_fit) and not turning \
            and abs(denc) > effective_threshold(denc, p):
        lin_sign = 1.0 if denc >= 0.0 else -1.0
        s = _slip_ratio(abs(denc), lin_sign * (fit['dx'] or 0.0), floor=v_floor)
        ratios['linear'] = s
        shortfall = abs(denc) - lin_sign * (fit['dx'] or 0.0)
        # 低速度下 ICP 的绝对误差和位移同量级，差得不够多就不判
        if s >= p['r_high'] and shortfall >= p['min_shortfall_m'] * k and scan_static:
            cands.append(('LINEAR_SLIP', s,
                          '编码器 %.3fm，激光只有 %.3fm（滑移率 %.2f，激光可信度 %.2f）'
                          % (denc, fit['dx'], s, fit['quality'])))
        # ---------- P2 过位移 / 侧滑 ----------
        if (s <= -p['r_high'] and -shortfall >= max(p['min_shortfall_m'], p['thresh_over_m']) * k
                and scan_static):
            cands.append(('OVERRUN', -s, '车体走了 %.3fm，轮子只记了 %.3fm（下坡/被推）'
                          % (fit['dx'], denc)))
        # 纯横向滑移：纵向走得没毛病（|s| 小），但车体偏偏横着挪了。
        # 不加 |s| 门的话，任何一次纵向突变（打滑开始那一帧）都会被它抢走。
        if (scan_trusted and abs(cmd_w) < 0.10 and abs(s) <= p['r_low']
                and abs(fit.get('dy') or 0.0) > p['thresh_lat_m'] * k):
            cands.append(('LATERAL_SLIP', abs(fit['dy']), '横向漂了 %.3fm' % fit['dy']))

    # ---------- P1-b 几何退化处的直行滑移：视野变化量远小于编码器位移 ----------
    # 顶着箱子/大平面正对时，ICP 的残差对平移不敏感（实测把上一帧平移 0→7 cm，
    # 平均最近点残差 0.061→0.063，几乎不变），配准既给不出位移、也给不出"没动"。
    # 能用的证据是不做配准、直接量的两帧最近点位移：轮子走 12 cm 而视野只变 4 cm。
    # motion_ratio_max = 0 关闭这条（回到只认 score_min 的行为）。
    # 注意这里**故意不要求 scan_trusted**：正是因为配准分低（几何退化）才需要这条路，
    # 只要求"扫描存在且覆盖够"——motion 本身不做配准，不依赖内点比。
    if (p['motion_ratio_max'] > 0.0 and motion is not None and covered
            and not turning
            and abs(denc) > effective_threshold(denc, p)):
        # 车体自己得是"真的没在动"——否则长走廊直行时也是"视野几乎不变"
        # （车走了 12 cm，扫描最近点只变 3 cm，孔径问题），会把正常行驶判成滑移。
        # 用 IMU 加速度去均值的 RMS 区分：顶着箱子时 1.0~2.3，正常行驶 4.4~6.0 m/s²。
        acc_limit = p.get('p1b_max_acc_rms', 0.0)
        acc_rms = win.get('acc_rms')
        if acc_limit > 0.0 and acc_rms is not None and acc_rms > acc_limit:
            quiet = False
        else:
            quiet = True
        ratio = motion / abs(denc)
        s_b = 1.0 - ratio
        if quiet and ratio <= p['motion_ratio_max'] and s_b >= p['r_high']:
            ratios['motion_ratio'] = ratio
            if acc_rms is not None:
                ratios['acc_rms'] = round(float(acc_rms), 2)
            if 'LINEAR_SLIP' not in [c[0] for c in cands]:
                cands.append(('LINEAR_SLIP', s_b,
                              '编码器 %.3fm，视野只变化 %.3fm（比值 %.2f；'
                              '车体加速度 RMS %.1f 说明车没在晃）'
                              % (denc, motion, ratio,
                                 float(acc_rms) if acc_rms is not None else -1.0)))

    # ---------- 传感器互相矛盾 ----------
    # 必须是"我们要它转、编码器说没转、陀螺说转了"才算矛盾。
    # 真机日志里这一条每 1~2 秒就亮一次（编码器 0、陀螺 0.3+ rad/s）：
    # 直行时陀螺有零偏、原地不动时编码器本来就不转，不加指令门等于天天误报。
    if (dtheta_imu is not None and scan_trusted
            and abs(cmd_w) >= p['omega_min']
            and abs(dtheta_enc) < 0.02
            and abs(dtheta_imu) > max(p['omega_min'] * dt, 0.05)):
        cands.append(('SENSOR_CONFLICT', 1.0, '指令转 %.2frad/s，编码器说没转，陀螺说转了 %.3frad'
                      % (cmd_w, dtheta_imu)))

    if not cands:
        return out

    cands.sort(key=lambda c: PRIORITY.get(c[0], 99))
    out['slip'] = True
    out['type'] = cands[0][0]
    out['ratios']['primary'] = cands[0][1]
    for t, r, why in cands:
        out['reasons'].append('%s: %s' % (t, why))
    return out


def is_released(win, params=None, fit=None):
    """滞回：滑移率回到 r_low 以下才算「真的好了」。

    注意这里不能只看 evaluate 的 slip 布尔——r_high 与 r_low 之间有一段
    「还在滑、但不够确认」的缓冲区，状态机在这段里应当继续保持恢复状态，
    否则会出现「滑移率 0.5 反复跨线 -> 状态抖动」。
    """
    p = dict(DEFAULTS)
    if params:
        p.update(params)
    res = evaluate(win, p, fit)
    if res['type'] in ('STALL', 'SENSOR_CONFLICT'):
        return False, res
    r = res['ratios']
    worst = max(
        r.get('omega', 0.0),
        r.get('linear', 0.0),
        r.get('wheel_l', 0.0),
        r.get('wheel_r', 0.0),
    )
    if worst >= p['r_low']:
        return False, res
    return True, res
