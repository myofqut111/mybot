# 沙盒（/sim）使用说明

沙盒是虚拟机上的隔离环境：`~/mybot_sim`（数据、场景、日志、参数）＋
本目录的脚本。它在自己的 `ROS_DOMAIN_ID`（默认 42）下跑，不影响真车与
`~/fishbot_full_ws` 的日常使用。

## 目录

| 文件 | 作用 |
|---|---|
| `simcore.py` | 引擎：`init` / `run <场景>` / `stop` / `build` / `reset` / `params` / `list` / `status` |
| `sim_gui.py` | tkinter 图形界面（启动、参数、日志） |
| `fault_bridge.py` | 故障注入桥：把 mock 的 `/scan_raw` 改写成 `/scan` 再发出去 |
| `bench.py` | 跑一个场景并输出定量指标（ATE、打滑事件、地图质量等） |

## 常用命令（在虚拟机里，先 source）

```bash
source /opt/ros/humble/setup.bash
source ~/fishbot_full_ws/install/setup.bash
export ROS_DOMAIN_ID=42 MYBOT_SIM_ROOT=/home/my/mybot_sim
cd ~/fishbot_full_ws/tools/sandbox

python3 simcore.py run sim_mapping_slip.sh   # 启动场景（后台）
python3 simcore.py stop                      # 停止当前场景
python3 bench.py --scenario sim_mapping_slip.sh --seconds 90 --warmup 6 --csv /tmp/bench.csv
python3 bench.py --selftest                  # 指标算法自检
```

改过 `simcore.py` 的场景模板后，要重新生成（`write_templates` 只补缺，不覆盖）：

```bash
rm -f ~/mybot_sim/scenarios/sim_mapping*.sh
python3 -c "import simcore; simcore.write_templates()"
```

## 场景

| 场景 | 内容 |
|---|---|
| `sim_mapping.sh` | 自主建图（slam + 探索 + 打滑保护），控制台/RViz 关闭 |
| `sim_mapping_slip.sh` | 同上，15~45 s 打滑（轮子比车多走 80%），之后恢复正常 |
| `sim_slip.sh` | 只验打滑检测与恢复（8 s 后完全打滑：轮子转、车不动） |
| `sim_explore.sh` | 静态图 + 覆盖层探索 |
| `sim_explore_slip.sh` | 探索 + 打滑底盘 |

## mock_robot 打滑参数

| 参数 | 默认 | 含义 |
|---|---|---|
| `slip_ratio` | `0.0` | 轮子相对真车的多走比例：0 正常，0.8 = 轮子多走 80%，1.0 = 轮子转车不动 |
| `slip_after_s` | `0.0` | 启动后多少秒开始打滑 |
| `slip_until_s` | `0.0` | 多少秒后结束打滑（0 = 一直滑） |
| `slip_zone` | `''` | 区域打滑：`x1,y1,x2,y2`，进矩形就滑，出来恢复 |
| `slip_zone_ratio` | `0.0` | 区域内的打滑比例 |

注意：判据 `r_high = 0.60`、`r_low = 0.36`。`slip_ratio` 0.35 对应滑移率
0.35，低于确认门槛，判据**不会**触发；沙盒场景用 0.8。

## bench.py 输出的列

`scenario | seconds | est | ate_rmse_m | ate_max_m | slip_events | slip_s | min_clearance_m | jerk_rms | map_known | map_isolated`

- `est`：位姿来源（`/odometry/filtered` 优先，其次 `/odom_guarded`，最后 `/odom`）
- `ate_rmse_m` / `ate_max_m`：相对 `/sim/ground_truth` 的绝对轨迹误差
- `slip_events` / `slip_s`：`/slip/state` 里进入非 normal/非 S0 的次数与累计时长
- `min_clearance_m`：轨迹离已知障碍的最近距离
- `map_known` / `map_isolated`：`/mock/map` 的已知栅格率与孤立障碍率

## 隔离要点

- 沙盒有自己的 `ROS_DOMAIN_ID` 和 `~/mybot_sim/ws`，`rm -rf ~/mybot_sim` 即重置。
- 场景脚本优先 `source ~/fishbot_full_ws/install/setup.bash`（sync_vm 更新的是那边），
  只有它不存在时才退回沙盒自己的 ws——否则会跑到旧 mock（没有 IMU/真值）。
- 场景必须用 `simcore.py stop` 停；**手工 `ros2 run` 起的节点不会被它收掉**，
  残留的第二个 mock/slip 会让 `/odom`、`/odom_guarded` 出现两个发布者，
  沙盒指标全部失真（曾导致守卫位姿跳到 (-8, 4.8)、ATE 虚高 25 m）。
