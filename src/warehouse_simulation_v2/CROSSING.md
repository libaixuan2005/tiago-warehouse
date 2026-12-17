# 三车路口通行实验

打开 [离线同步回放](../../examples/v2/intersection/index.html)，点「路口相遇」观察 2 号车的放行时机，再切换到「前车延误」，点「二次停车」和「播放」。页面下方可查看每轮指标，另有 [原始统计 JSON](../../examples/v2/intersection/results.json)。

## 三组对照

在 20 × 16 米的九货架 Gazebo 仓库里，三台 TIAGo 分别去 6、2、3 号货架。固定布货种子 42，固定起点、目标和 1 号车先预约的条件。1、2 号车路径相交，3 号车可独立到站。每轮路线均由 A* 根据定位、障碍物和其他车辆的位置生成。两组共用相同的底盘反馈控制器。

| 轮次 | 几何预约总用时 | 时间窗总用时 | 几何预约 2 号等待 | 时间窗 2 号等待 | 两种策略的最小中心距 |
| --- | ---: | ---: | ---: | ---: | ---: |
| 1 | 91.6 s | 69.9 s | 19.4 s | 11.6 s | 4.00 / 1.78 m |
| 2 | 91.9 s | 70.2 s | 19.3 s | 11.7 s | 4.00 / 1.76 m |
| 3 | 91.9 s | 70.1 s | 19.3 s | 11.6 s | 4.00 / 1.78 m |
| 平均 | 91.8 s | 70.1 s | 19.3 s | 11.6 s | — |

三车总用时平均缩短 **23.7%**，2 号车受调度限制的等待时间减少 **39.8%**，百分比从未舍入的均值计算。六轮均三车到站，车辆间和车辆与静态障碍物的碰撞事件均为零。时间窗让车辆更接近，三轮中最小中心距降至 1.763 米，高于 1.08 米的设定阈值。

几何预约在路径冲突时等待并重新求路，2 号车获准时选择了一条约 11.34 米的折线。时间窗让它提前预约约 10.55 米的直线路径。节省的总时间包括少等待、少绕路和少转弯。本实验只测这一种路口任务，未计入盘点、抓取或放置。三次重复能反映这个场景的波动，不能推算所有订单的吞吐量。

## 车辆怎样决定何时通行

1. [路径规划](../warehouse_planning/warehouse_planning/routes.py) 根据膨胀障碍物建立可视图，在图上进行 A* 搜索。固定的是 [实验起终点](warehouse_simulation_v2/scene.py)。规划器得到的折线和底盘实际轨迹可在回放中分别查看。
2. [时间窗计算](../warehouse_planning/warehouse_planning/windows.py) 求一条路径落入另一条路径 1.08 米缓冲区的弧长范围。重复相交时保守地合并首次进入到最后离开之间的区段。估时采用 0.23 m/s、0.65 rad/s 和中间航点 1.4 秒减速余量。后车出发时间至少为前车预计离开时间加 0.6 秒，再减去后车行至入口的时间。多个约束取最迟的下界。遇到终点占用或静止车辆挡路时，等待重新规划。
3. [通行管理](warehouse_simulation_v2/traffic.py) 保留前车预约时的路线，用实时定位检查前车剩余路径。若距原冲突区入口不足 0.45 米且前车尚未清空，暂停后车。即使预测有误，后车也会再次停车。1 号车正常通行时，第 1 组中 2 号车先等待 10.1 秒，接近路口后再等 1.5 秒。
4. [任务节点](warehouse_simulation_v2/mission.py) 每 0.10 仿真秒更新一次通行许可。[导航节点](warehouse_simulation_v2/navigation.py) 核对路线摘要与许可时间，超出 0.40 秒或不匹配就发送零速度。封路后撤回原预约，新路线重新计算时间窗。优先级由预约次序决定，未做全局最优搜索，也没有任意交通密度下的无死锁保证。

## 前车延误 12 秒

在第 4 秒临时暂停 1 号车，时间窗预测器没有提前获得延误信息。2 号车在第 25.7 秒再次停车，第 39.3 秒恢复通行，额外等待 13.6 秒。实测 1 号车在第 39.1 秒离开冲突区，2 号车在第 41.2 秒进入，间隔 **2.1 秒**。三车用时 82.1 秒，最小中心距 1.398 米，碰撞事件为零。此轮单列。

最初的实现会随着前车驶出而移动后车停车边界，导致两车占用时间重叠 1.1 秒。虽然碰撞计数为零，这轮依然判为失败。固定边界后，重新采集了全部三轮时间窗数据和一次延误测试。早期 68.5 秒和 68.6 秒的试跑未计入均值。

## 九货架封路回归测试

另跑了一轮 [三车盘点回放](../../examples/v2/audit_4xv6tmgg/run/replay.html)，[验收数据](../../examples/v2/audit_4xv6tmgg/run/evaluation/metrics.json) 单列。1 号车前往 7 号架途中遇到临时路障，12 帧激光观测确认封路。确认后 0.1 仿真秒下发新预约，从请求投放路障算起共 1.0 秒。旧路线与障碍相交，新路线绕开障碍，1 号车到站。三车在 161.2 仿真秒内完成 9 个货架的盘点，正确识别 1、2、5 号架有货，另 6 架为空，零碰撞。此前一次盘点中途收到终止信号，以上数据来自完整重跑。

这轮验证了重新预约与视觉盘点的兼容性。新策略下的机械臂抓放和带货配送还需另行复测。

```bash
source /opt/ros/humble/setup.bash
source ~/tiago-warehouse/install/setup.bash
cd ~/tiago-warehouse/src/warehouse_simulation_v2
python3 -Bs tools/trial.py audit --seed 42 --traffic timed --roadblock audit
```

## 路口实验验收与复现

[只读观察节点](scripts/v2_observer) 同帧记录 Gazebo 模型位置，仅供离线评分。导航使用激光和里程计。计时从 `CROSS_START` 到 `MISSION_DONE`，排除模型加载和初始定位。等待时间累计调度器阻止出发或要求停车的区间。以两车中心分别进入对方获批路径 1.08 米范围的时段衡量占用，间隔为 2 号车首次进入时刻减去 1 号车最后占用时刻。三车最小中心距取同一帧内两两距离的最小值。采样最大时间间隔 0.1 秒，离散采样有误差。

[验收程序](tools/crossing.py) 要求路径实际相交、三车到站、停靠误差小于 9 厘米、占用时间无重叠、最小中心距达标、无碰撞且没有明显缺帧。12 秒延误组还要记录到 2 号车因路口占用再次停车。[汇总程序](tools/compare_crossings.py) 检查地图文件哈希、布货、起点、目标和独立日志目录。

用以下命令打开 Gazebo 演示延误。常规时间窗实验把延误改成 0.0，几何预约再把 `traffic` 改成 `geometric`。

```bash
source /opt/ros/humble/setup.bash
source ~/tiago-warehouse/install/setup.bash
export PYTHONNOUSERSITE=1
ros2 launch warehouse_simulation_v2 warehouse.launch.py mission:=crossing box_seed:=42 traffic:=timed leader_delay:=12.0
```

关闭上一个场景后，在已加载环境的终端运行无界面实验。前两条试验命令各重复三次即可得到三组数据。

```bash
cd ~/tiago-warehouse/src/warehouse_simulation_v2
python3 -Bs tools/trial.py crossing --seed 42 --traffic geometric
python3 -Bs tools/trial.py crossing --seed 42 --traffic timed
python3 -Bs tools/trial.py crossing --seed 42 --traffic timed --leader-delay 12
```

每次试验最后打印包含 `mission` 和 `evaluation` 的运行目录。用这些目录作为参数，每对增加一次 `--pair`。以下命令可直接用已有的七份日志生成另一份回放。

```bash
cd ~/tiago-warehouse/src/warehouse_simulation_v2
runs=~/warehouse_ws/evidence/v2
python3 -Bs tools/compare_crossings.py "$runs/intersection_review" \
  --pair "$runs"/crossing_v5iae9kd/2026-* "$runs"/crossing_ps6383zk/2026-* \
  --pair "$runs"/crossing_ir58qwjg/2026-* "$runs"/crossing_7uz2rr_h/2026-* \
  --pair "$runs"/crossing_vwbpkxry/2026-* "$runs"/crossing__i34u0fh/2026-* \
  --delay "$runs"/crossing_yxa6zf_d/2026-*
```

两轮中断的启动或任务日志 `crossing_e9_62tly`、`crossing_875h2_xf` 未计入。旧版两次试跑和失败的延误轮 `crossing_hhb8w47e` 仍保留在证据目录。首轮几何预约在任务完成并写入统计后，Gazebo 服务端退出超时，由 ROS 强制关闭。该轮具备完整轨迹和验收数据。
