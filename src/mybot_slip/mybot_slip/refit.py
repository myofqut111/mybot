"""解冻重配准：多初值择优。

单次 ICP 在"大角度转向 + 长距离后退"之后容易落进局部极小（走廊、对称房间
更明显）。陀螺积分给的初值本身也有漂移，所以这里沿初值附近撒几个候选，
取可信度最高的那个——比只信一个初值稳得多，代价只是多算两遍（几十毫秒）。
"""
from __future__ import annotations

from . import ranges as ranges_mod

# 陀螺积分的漂移量级：正常 1 s 内 <0.1 rad，退化时更大，取 0.15 覆盖
DEFAULT_SPREAD = 0.15


def _score(fit):
    if not fit or not fit.get('ok'):
        return (-1.0, -1)
    return (float(fit.get('quality') or 0.0), int(fit.get('beams') or 0))


def best_fit(ref_scan, cur_scan, yaw0=0.0, params=None, spread=None):
    """在 yaw0 附近试几个初值，返回 (fit, used_yaw0)。

    `fit` 为 ranges.fit_translation 的返回值；全部失败时返回最后一个结果
    （调用方照旧判 ok）。
    """
    p = dict(params or {})
    s = DEFAULT_SPREAD if spread is None else float(spread)
    cands = [float(yaw0)]
    if s > 0.0:
        cands += [float(yaw0) + s, float(yaw0) - s]
    best = None
    best_yaw = cands[0]
    for cand in cands:
        try:
            fit = ranges_mod.fit_translation(
                ref_scan, cur_scan, params=p, init=(0.0, 0.0, cand))
        except Exception:                        # noqa: BLE001
            continue
        if best is None or _score(fit) > _score(best):
            best, best_yaw = fit, cand
    return best, best_yaw
