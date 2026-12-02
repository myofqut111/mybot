# 项目一 · 自主建图（Autonomous Mapping）

> 进一个没建过图的房间，一条命令让它自己跑完、边跑边建图、收工自动存图。
> 不需要人遥控，也不需要事先有地图。

```bash
ros2 launch mybot_mapping mapping.launch.py
```

## 它解决什么问题

巡检小车换一个场地就要重新建图。人工遥控建图的问题是：走不全、走重复、边角漏掉，
而且**建图过程中一旦打滑，错误位姿会被直接写进地图**，墙变成两层、走廊长出"毛刺"。

这个入口把三件事捆在一起，一条命令搞定：

1. **自主探索**：从当前位置出发，按"未探索边界"选目标，跑完为止；
2. **建图**：slam_toolbox 实时建图，收工自动存 `~/maps/explore_*.pgm`；
3. **打滑保护**：打滑时冻结位姿、不把错误扫描写进图（见 [打滑检测](../slip-detection/)）。

## 怎么跑

```bash
# 默认：建图 + 导航 + 打滑保护 + 自主探索（纯命令行，不起控制台）
ros2 launch mybot_mapping mapping.launch.py

# 要网页看画面和状态
ros2 launch mybot_mapping mapping.launch.py with_console:=true

# 只建图不探索：自己遥控走，或在 RViz 里发导航点
ros2 launch mybot_mapping mapping.launch.py explore:=false

# 不想让它自己开跑，进 RViz 手动点「开始」
ros2 launch mybot_mapping mapping.launch.py autostart:=false
```

| 参数 | 默认 | 说明 |
|---|---|---|
| `localization` | `slam` | 入口内固定为 slam（建图模式） |
| `explore` | `true` | `false` = 只建图，不自动探索 |
| `autostart` | `true` | `false` = 起来后等 `/explore/start` |
| `with_console` | `false` | `true` = 一并起控制台网页 |
| `rviz` | `true` | `false` = 不开 RViz（省内存） |

## 一次探索的执行顺序

```mermaid
flowchart LR
    A[等 /map 和定位就绪] --> B[算前沿 frontier]
    B --> C[按代价与距离打分选目标]
    C --> D[Nav2 导航过去]
    D --> E[扫到新区域，地图变大]
    E --> B
    E --> F{前沿没了 / 超时 / 目标数够}
    F -->|收工| G[停车 · 存图 explore_*.pgm · 打一行原因]
```

收工原因会打在日志里：`探索收工：原因 …`，紧接着 `已保存 ~/maps/explore_YYYYMMDD_HHMM.pgm`。

## 实测指标

同一场地多次跑出来的地图质量（`tools/map_report.py` 统计）：

| 轮次 | 已知率 | 孤立障碍占比 | 备注 |
|---|---|---|---|
| 早期（未加打滑保护） | 40.7% | 40.1% | 打滑后墙面成片重影 |
| 加了冻结 + 门控 | 52.0% | 5.9% | 重影明显减少 |
| 加了解冻扣除与回拉 | 65.6% | 3.4% | 当前最好 |

孤立障碍 = 只和 0~1 个邻居相邻的障碍格占比，最能反映"墙上长毛刺"。健康地图一般 < 5%。

## 怎么验证它跑对了

看三行日志就够：

1. `探索已启动：开车模式：等待 /map` —— 起来且拿到地图；
2. `去 (frontier) (x, y) 分数 0.xx` —— 在选点、在动；
3. `探索收工：原因 …` + `已保存 ~/maps/explore_*.pgm` —— 正常收工并存图。

跑完用 `python3 tools/map_report.py <bag目录>` 出报告；地图本身用 RViz 打开 pgm 看。

## 已知边界

- **不能上台阶、不能过窄门**：底盘是差速轮，`traversable_clearance_m` 以下的空间不计入可通行；
- **玻璃/镜面**：激光会穿过去，玻璃后面的区域会被当成"可探索"，表现为反复去同一个点；
- **超时收工**：默认跑 `timeout` 秒就停，场地大时会提前结束（看日志原因是不是 `timeout`）；
- **打滑保护只保位姿**：它不让错误位姿进图，但不会让车从物理上脱困（顶死了还是会"退不动"并上报）。

## 想搞懂原理

从零讲原理、判据推导、参数直觉、排障表、自测题：[docs/学习_自主建图.md](../../docs/学习_自主建图.md)
