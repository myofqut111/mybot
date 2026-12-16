# 沙盒（/sim）使用说明

沙盒是虚拟机上的隔离环境：`~/mybot_sim`（数据、场景、日志、参数）＋
本目录的脚本。它在自己的 `ROS_DOMAIN_ID`（默认 42）下跑，不影响真车与
`~/fishbot_full_ws` 的日常使用。

## 目录

| 文件 | 作用 |
|---|---|
| `simcore.py` | 引擎：`init` / `run` / `stop` / `rviz` / `cleanup` / `build` / `sync-src` / `refresh-templates` / `reset` / `list` / `status` |
| `sim_gui.py` | tkinter 图形界面（启动、重建、同步源码、清理、参数、故障注入、清空故障/无故障重跑、实时日志与「监控与对照」图表/一键A/B自动对照） |
| `fault_bridge.py` | 故障注入桥：把 `<topic>_raw` 改写成正式话题再发出去（支持脚本热重载，并 2 Hz 发布 `/sim/fault_stats`） |
| `bench.py` | 跑一个场景并输出定量指标、时间序列 JSON、实时遥测快照以及 A/B 对照报告（ATE、覆盖率、打滑事件、地图质量等） |
| `test_sandbox.py` | 沙盒纯逻辑与模板回归单测（无需 ROS，Windows/Linux 均可跑） |

## 常用命令（在虚拟机里，先 source）

```bash
source /opt/ros/humble/setup.bash
source ~/fishbot_full_ws/install/setup.bash
export ROS_DOMAIN_ID=42 MYBOT_SIM_ROOT=/home/my/mybot_sim
cd ~/fishbot_full_ws/tools/sandbox

python3 simcore.py run sim_mapping_slip.sh   # 启动场景（后台）
python3 simcore.py rviz                      # 在沙盒 domain 下打开 RViz（加载 sandbox.rviz）
python3 simcore.py stop                      # 停止当前场景并清理本 domain 残留
python3 simcore.py cleanup                   # 仅清理本沙盒 domain 残留进程与 daemon
python3 simcore.py build fishbot_explore     # 编译沙盒 ws（不用 --symlink-install）
python3 simcore.py sync-src                  # 备份并从 ~/fishbot_full_ws/src 同步源码
python3 simcore.py refresh-templates         # 覆盖更新内置场景与故障模板
python3 bench.py --scenario sim_mapping_slip.sh --seconds 90 --warmup 6 --csv /tmp/bench.csv
python3 bench.py --scenario sim_explore.sh --seconds 35 --label baseline --series-out /tmp/base.json
python3 bench.py --compare /tmp/base.json /tmp/fault.json   # 输出 A/B 差异 Markdown 表
python3 bench.py --selftest                  # 指标算法自检
python3 -m unittest discover -s . -v         # 跑沙盒单元测试
```

## 场景

| 场景 | 内容 |
|---|---|
| `sim_mapping.sh` | 自主建图（slam + 探索 + 打滑保护），`mock_robot` 已关闭自有 TF/FakeNav/Costmap/AMCL 避免冲突 |
| `sim_mapping_slip.sh` | 同上，15~45 s 打滑（轮子比车多走 80%），之后恢复正常 |
| `sim_slip.sh` | 只验打滑检测与恢复（8 s 后完全打滑，带 `fault_bridge` 与 URDF 模型） |
| `sim_explore.sh` | 静态图 + 覆盖层探索（已读取 `~/mybot_sim/config/explore.yaml`） |
| `sim_explore_slip.sh` | 探索 + 底盘 10~35 s 打滑（已开启 `slip_enabled:=true`） |

## mock_robot 参数（含沙盒隔离开关）

| 参数 | 默认 | 含义 |
|---|---|---|
| `slip_ratio` | `0.0` | 轮子相对真车的多走比例：0 正常，0.8 = 轮子多走 80%，1.0 = 轮子转车不动 |
| `slip_after_s` | `0.0` | 启动后多少秒开始打滑 |
| `slip_until_s` | `0.0` | 多少秒后结束打滑（0 = 一直滑） |
| `slip_zone` | `''` | 区域打滑：`x1,y1,x2,y2`，进矩形就滑，出来恢复 |
| `slip_zone_ratio` | `0.0` | 区域内的打滑比例 |
| `publish_map_tf` | `true` | 是否广播 `map→odom`（接 `slam_toolbox` 时置 `false`） |
| `publish_odom_tf` | `true` | 是否广播 `odom→base_link`（接 EKF / `slip_node` 守门时置 `false`） |
| `enable_fake_nav` | `true` | 是否启用假 `navigate_to_pose`（接真 Nav2 时置 `false`） |
| `publish_costmaps` | `true` | 是否发假代价地图（接真 Nav2 时置 `false`） |
| `publish_amcl` | `true` | 是否发假 `/amcl_pose`（建图/纯仿真需隔离时置 `false`） |
| `scan_noise_sigma` | `0.015` | 激光测距基础高斯底噪（m，贴近 RPLIDAR；置 `0.0` 为理想无噪） |
| `odom_v_noise_sigma` | `0.01` | 运动时轮式里程计线速度底噪（m/s） |
| `odom_w_noise_sigma` | `0.015` | 运动时轮式里程计角速度底噪（rad/s） |
| `imu_w_noise_sigma` | `0.008` | IMU 陀螺仪角速度底噪（rad/s） |
| `noise_seed` | `0` | 随机种子（`0` 每次随机，非 0 可复现） |

注意：判据 `r_high = 0.60`、`r_low = 0.36`。`slip_ratio` 0.35 对应滑移率
0.35，低于确认门槛，判据**不会**触发；沙盒场景用 0.8。

## 故障模板（`faults/*.py`，共 15 类）

- **雷达 `/scan_raw` 类（7 种）**：
  - `drop.py`（丢帧/断流）：支持概率丢帧 `rate` 与持续切断 `cut_s`（`rate <= 0` 时按 `cut_s` 周期切断）。
  - `noise.py`（加噪）：给 `LaserScan.ranges`（跳过 `inf/nan` 并钳位到 `[range_min, range_max]`）加高斯噪声。
  - `spike.py`（尖刺）：按概率把单束激光打到离谱值 `spike`。
  - `delay.py`（延迟）：延迟 `delay_s` 秒后再放行（有界队列防爆内存）。
  - `blind_sector.py`（雷达盲区）：把 `[start_deg, start_deg + width_deg]` 扇区置 `inf`，模拟遮挡/污渍/玻璃透射。
  - `ghost_obstacle.py`（鬼影障碍）：在车前 `center_deg ± width_deg/2` 凭空造出 `dist_m` 近距假墙，模拟反光/误检。
  - `scan_stamp_drift.py`（雷达时钟偏）：把 `/scan` 时间戳回拨 `offset_s` 秒，模拟未同步 NTP 触发 TF 外推/时间戳滞后告警。
- **里程计与上行链路 `/odom_raw` 类（4 种，全场景已接入 `/odom_raw -> /odom`）**：
  - `odom_drift.py`（里程计偏漂）：放大位移比例 `scale` 并叠加偏航偏差 `yaw_bias`，模拟轮径误差/单侧打滑。
  - `odom_freeze.py`（编码器卡死）：每 `period_s` 秒冻结 `freeze_s` 秒位姿并把速度清零，模拟编码器掉线/MCU 卡顿。
  - `odom_drop.py`（里程计丢帧）：按概率或持续切断丢弃 `/odom`，模拟串口/CAN 通信抖动。
  - `link_odom_delay.py`（反馈链路抖动）：把 `/odom` 随机延迟 `delay_s ± jitter_s` 秒，模拟串口/Wi-Fi 上行抖动。
- **MCU 底盘执行与下行控制 `/cmd_vel -> /cmd_vel/out` 类（4 种，`sim_mapping*.sh` / `sim_slip.sh` 生效）**：
  - `mcu_deadzone.py`（MCU死区衰减）：低于 `deadzone` 的微调速度归零、高于的按 `scale` 衰减，模拟欠压/电机阻力/PWM 死区。
  - `mcu_steer_bias.py`（MCU跑偏反相）：持续叠加偏航 `wz_bias`，或设 `invert_w=true` 模拟左右电机接线接反。
  - `mcu_cmd_timeout.py`（MCU看门狗停）：每 `period_s` 秒把底盘速度清零 `cut_s` 秒，模拟串口断连或 ESP32 看门狗复位急停。
  - `link_cmd_delay.py`（控制链路延迟）：延迟 `/cmd_vel` 下行送达 `delay_s` 秒，模拟 Wi-Fi/DDS 拥塞引发控制画龙/过冲。

## 故障复位与 A/B 对照（GUI）

- **清空故障**：故障注入区右上角点「清空故障」，立即把 `faults.json` 清为空 `{}`，`fault_bridge` 热重载停止注入。
- **无故障重跑**：点「无故障重跑」，一键执行「停场景 → 清空故障 → 清理当前沙盒 domain 残留 → 重新启动当前场景」，方便回到干净基线。
- **恢复默认**：`simcore.py reset` / GUI「恢复默认」现在也会同步清空 `faults.json`。
- **链路诊断页签（实时排查通信与 TF）**：右侧新增「链路诊断」页签（异常时标签自动显示 `⚠N` 徽标）：
  - **底层话题通信表**：实时监控 `/scan`、`/odom`、`/odom_guarded`、`/odometry/filtered`、`/map`、`/cmd_vel`、`/slip/state`、`/explore/status` 的频率（Hz）、时间戳延迟（ms）、断流停滞（s）与越界尖刺数。
  - **TF 坐标树表**：实时订阅 `/tf` 与 `/tf_static`，监控 `map → odom`、`odom → base_link`、`base_link → laser_frame` 的频率、停更时长、累计偏移与单帧跳变。
  - **底层异常诊断事件流**：自动记录故障激活、断流/降频、时间戳滞后、雷达尖刺、TF 跳变与打滑状态机切换，精准定位注入故障后最先出问题的底层环节。
- **监控与对照页签**：右侧面板可在「实时日志」「链路诊断」与「监控与对照」之间切换：
  - 场景运行时自动在后台挂接 `bench.py --no-run --live-out <log_dir>/live_report.json` 实时采集真值轨迹、估计轨迹、ATE 曲线、地图覆盖率、打滑状态与 `/sim/fault_stats` 故障时段。
  - 可手工点「记为基线(A)」「记为故障组(B)」保存当前运行快照，或设好时长（30~900 s，可手输）后点 **「一键A/B自动对照」**：
    - **勾选了故障**：自动跑「无故障基线(A)」vs「故障组(B)」，结束后自动还原故障配置；
    - **未勾故障但改了参数**：自动进入**参数对照模式**（先切回出厂默认参数跑 A，再切回你的新参数跑 B，结束后自动还原你的参数；参数区也支持一键「恢复默认」）。
  - 下方同时展示 **A/B 指标差异表**（按好转/恶化/持平着色）与 3 张原生 `tk.Canvas` 图表：**2D 轨迹对比图（10×10 m）**、**ATE(t) / 覆盖率(t) 时间曲线（含红色故障阴影区间）**、**核心指标分组柱状图**。

## bench.py 输出的列

`scenario | seconds | est | ate_rmse_m | ate_max_m | slip_events | slip_s | min_clearance_m | jerk_rms | map_known | map_isolated`

- `est`：位姿来源（`/odometry/filtered` 优先，其次 `/odom_guarded`，最后 `/odom`）
- `ate_rmse_m` / `ate_max_m`：相对 `/sim/ground_truth` 的绝对轨迹误差
- `slip_events` / `slip_s`：`/slip/state` 里进入非 normal/非 S0 的次数与累计时长（含窗口末尾未恢复的尾段时长）
- `min_clearance_m`：轨迹离已知障碍的最近距离
- `map_known` / `map_isolated`：`/map` 的已知栅格率与孤立障碍率
- 扩展参数：`--series-out <json>`（写出完整指标+时间序列报告）、`--live-out <json>`（实时滚动刷新快照，配合 `--no-run` 供 GUI 消费）、`--label <name>`、`--compare <base.json> <fault.json>`（离线输出 A/B 差异对照表）。

## 在 RViz 里看车

- **必须用沙盒的 domain（默认 42）**：GUI 默认勾选「自动开RViz」，点「启动」后会自动拉起并加载 `sandbox.rviz`；也可随时点右上角「RViz」或在终端跑 `python3 simcore.py rviz`。
  不要从桌面终端直接敲 `rviz2`：桌面交互 shell 会读 `~/.bashrc` 里的 `ROS_DOMAIN_ID=0`，跑到 domain 0 上就只剩网格，地图显示 “No tf data”，也收不到车。
- `sandbox.rviz` 已预置 10m×10m 居正俯视视角（`X=5.0, Y=5.0, Scale=55`）及以下可视化图层：
  - **Map (`/map`)**：`Volatile` 持久性，同时兼容 `slam_toolbox` 与 `explore_node`（`publish_map_topic:=/map` 实时输出擦图后的部分已知图）和 `mock_robot` 周期地图。
  - **Local Costmap (`/local_costmap/costmap`)**：局部代价地图膨胀层。
  - **LaserScan (`/scan`)** + **RobotModel (`/robot_description`)** + **TF** + **Robot Heading (`/sim/ground_truth`)**。
  - **Planned Path (`/plan`)**（绿线）、**Truth Trajectory (`/sim/truth_path`)**（蓝线）、**Wheel Odom Trajectory (`/sim/odom_path`)**（橙线，打滑时与真值明显分叉）。
  - **Explore Frontiers (`/explore/frontiers`)**、**Explore Blacklist (`/explore/blacklist`)**（沙盒探索已隔离到 `~/mybot_sim/data/blocked.json`，不读真车禁试区）、**Sim Status & Slip (`/sim/markers`)**（头顶 `NORMAL`/`SLIP` 汉字、打滑轮速虚影与 `slip_zone` 矩形）。
- 车壳来自 URDF：`sim_explore*.sh` 与 `sim_slip.sh` 会自动起
  `fishbot_bringup urdf2tf.launch.py`（robot_state_publisher 提供
  `/robot_description` 和 `base_link→laser_frame` 静态 TF）；建图类场景
  （`sim_mapping*.sh`）经由 `mapping.launch.py` 本来就带。
- mock 自己发的 `base_link→laser_frame` 与 URDF 对齐为 `(0, 0, 0.075)`，
  两边数值一致，不会再出现“谁后发谁生效”的雷达位置漂移。

## 隔离要点

- 沙盒有自己的 `ROS_DOMAIN_ID` 和 `~/mybot_sim/ws`，`rm -rf ~/mybot_sim` 即重置。
- 场景脚本先 source `~/fishbot_full_ws/install/setup.bash`，再叠加 `$MYBOT_SIM_ROOT/ws/install/local_setup.bash`（如有沙盒本地编译产物会优先覆盖生效）。
- 停止场景请用 `simcore.py stop`（或 GUI「停止」/「清理」）；会清理本沙盒非 0 domain 下带 `MYBOT_SIM=1` 的进程以及同 domain 遗留 ROS 节点（不误杀 shell/GUI，且显式跳过 domain 0，绝不触碰真机栈）。
