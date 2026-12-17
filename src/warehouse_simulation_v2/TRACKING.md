# 轨迹跟踪控制器对照

加入强化学习后的 [规则、MPC、PPO 三组对照及训练记录](PPO.md) 沿用下文的时间窗基线和路径误差口径。

打开 [同步回放](../../examples/v2/tracking/index.html) 或查看 [每轮统计](../../examples/v2/tracking/results.json)。两边都采用时间窗调度、相同的三车起点和目标、同一张地图和种子 42。以下数据单独衡量跟踪控制器，不能与 [调度实验](CROSSING.md) 中的百分比直接相加。

## 实测结果

| 轮次 | 规则跟踪用时 | 预测跟踪用时 | 规则路径误差 | 预测路径误差 |
| --- | ---: | ---: | ---: | ---: |
| 1 | 69.9 秒 | 69.0 秒 | 5.47 mm | 3.83 mm |
| 2 | 70.2 秒 | 68.9 秒 | 5.49 mm | 3.70 mm |
| 3 | 70.1 秒 | 68.9 秒 | 5.32 mm | 3.73 mm |
| 平均 | 70.1 秒 | 68.9 秒 | 5.43 mm | 3.75 mm |

三次重复中，预测控制的平均路径误差降低约 31%，总用时缩短约 1.6%。两组 2 号车平均等待时间分别为 11.63 秒和 11.67 秒。六轮全部到站，零碰撞。预测控制的三轮常规实验最小车间中心距为 1.764 米。另一次前车延误 12 秒的测试用时 79.7 秒，触发二次停车，冲突区占用间隔 2.1 秒，最小中心距约 1.40 米。

[离线评分](tools/crossing.py) 对每辆车单独采样。保留起始点，从上一个保留点起位移至少 5 厘米才再次采样。计算 Gazebo 底盘中心到本车获批折线各有限线段的最短距离，逐车取均方根，再对三车等权平均，避免长时间等待造成重复计数。这是几何路径偏差，不能表示带时间戳的跟踪误差、停靠误差或纸箱放置误差。测试只涵盖该路口，没有用 MPC 复测机械臂全程配送。

## 控制方法

[SegmentMPC](../warehouse_planning/warehouse_planning/mpc.py) 是采样式模型预测控制。以当前定位、当前路径段起止点和航向为输入，采样 8 种前进速度、11 种角速度、3 种后段速度比例和 3 种后段角速度比例，共 792 种组合。每个组合由 0.3 秒和 0.5 秒两段恒定控制组成，差速运动模型每 0.1 秒预测一次。代价包含纵向误差、横向误差、角速度和角速度变化惩罚。求解后仅执行当前控制周期的第一条命令，下一周期用反馈重新计算。

[导航节点](warehouse_simulation_v2/navigation.py) 仅在前进阶段调用该控制器。原地转向、航点切换、停靠对正、激光停车和通行许可仍由原控制逻辑负责。底盘命令上限为 0.30 m/s，预测模型用 `0.90 × max(0, v − 0.04)` 粗略描述当前仿真底盘的低速摩擦和滑移。此式是经验近似，不宜直接迁移到实车。首版未补偿时普通轮和延误轮分别用时 77.1、88.7 秒，低速接近航点的时间偏长。表中只统计调整后重新采集的三轮。

## 复现

终端中先加载环境。默认 `tracking:=rule`，新增选项为 `tracking:=mpc`。

```bash
source /opt/ros/humble/setup.bash
source ~/tiago-warehouse/install/setup.bash
export PYTHONNOUSERSITE=1
ros2 launch warehouse_simulation_v2 warehouse.launch.py mission:=crossing box_seed:=42 traffic:=timed tracking:=mpc
```

关闭上轮后运行无界面实验，每种常规条件重复三次。最后一条是独立的延误实验。

```bash
cd ~/tiago-warehouse/src/warehouse_simulation_v2
python3 -Bs tools/trial.py crossing --seed 42 --traffic timed --tracking rule
python3 -Bs tools/trial.py crossing --seed 42 --traffic timed --tracking mpc
python3 -Bs tools/trial.py crossing --seed 42 --traffic timed --tracking mpc --leader-delay 12
```

使用下列命令从现有七份日志生成新的同步回放。每对参数依次为规则跟踪和预测跟踪。

```bash
cd ~/tiago-warehouse/src/warehouse_simulation_v2
runs=~/warehouse_ws/evidence/v2
python3 -Bs tools/compare_crossings.py "$runs/tracking_review" --compare tracking \
  --pair "$runs"/crossing_ps6383zk/2026-* "$runs"/crossing_u669q2lc/2026-* \
  --pair "$runs"/crossing_7uz2rr_h/2026-* "$runs"/crossing_ky9mla7p/2026-* \
  --pair "$runs"/crossing__i34u0fh/2026-* "$runs"/crossing_mjcf8npu/2026-* \
  --delay "$runs"/crossing_sx2negk7/2026-*
```
