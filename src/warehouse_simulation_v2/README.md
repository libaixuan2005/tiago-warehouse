# 三台 TIAGo 自主盘点与按需配送

**先打开 [V2 启动与验收指南](RUNBOOK.md)**。可直接运行中文派单、循环配送、退出移交、巡逻上报、位姿中断、返航和单车对照。以下保留早期实验入口。

查看 [规则、MPC 与 PPO 同步回放](../../examples/v2/ppo/index.html)，点「首组到站」对比同一时刻的进度。[PPO 训练和三组实验](PPO.md) 包含指标、训练记录和复现命令。另有 [在线插单与改派指南](ONLINE.md) 和 [MPC 实验](TRACKING.md)。原有命令继续使用批量派单和规则跟踪。

先看 [三车路口同步回放](../../examples/v2/intersection/index.html)。点「前车延误」可对照正常通行和临时停车。[时间窗实验记录](CROSSING.md) 包含原理、复现命令和三组数据。

新增 [临时封路与带货绕行实验](ROADBLOCK.md)。建议先看带货回放，点「查看封路」后播放，再点「查看绕行」对比新旧路线。

直接查看 [两轮实验与调度对照](EXPERIMENTS.md)，或打开 [三箱回放](../../examples/v2/delivery42/replay.html) 和 [五箱回放](../../examples/v2/deliver_t65p6o1z/run/replay.html)。

V2 在原工作空间增加了四个 ROS 2 包。V1 启动文件保留在 `warehouse_simulation`。新实验单独存放在 `~/warehouse_ws/evidence/v2`。

## 先跑一次

在这台机器的新终端里运行以下命令。请先关闭占用同一 Gazebo 端口的旧场景。

```bash
source /opt/ros/humble/setup.bash
source ~/tiago-warehouse/install/setup.bash
export PYTHONNOUSERSITE=1
ros2 launch warehouse_simulation_v2 warehouse.launch.py mission:=deliver box_seed:=7 zones:=A,B,C
```

默认打开 Gazebo Classic，启动和加载三个 MoveIt 节点需要一些时间。控制台显示 `TOURS` 后三台车开始盘点。等到 `AUDIT_DONE` 再看 `ASSIGNED`。出现 `MISSION_DONE` 时查看 `success`、每单 `DELIVERED` 以及碰撞统计。场景保留供观察，按 Ctrl+C 关闭本轮，然后再启动下一轮。两次完整实验均采用无界面模式。

| 参数 | 用法 |
| --- | --- |
| `mission:=scene` | 只开静态仓库及本轮货物，不生成车 |
| `mission:=audit` | 默认模式，三车只盘点，结束后不抓取 |
| `mission:=deliver` | 盘点后按目的地分配车辆与货架，再抓取、运输、放置 |
| `mission:=crossing` | 三车分别去 6、2、3 号货架，单独测试路口通行，不盘点或抓取 |
| `traffic:=timed` | V2 默认按时间窗放行，途中用实时位置复核。改为 `geometric` 可复现旧版几何预约 |
| `online:=true` | 启用配送插单。示例为 `mission:=deliver zones:=B online:=true`，首批派单后可向 `/warehouse/v2/orders` 追加目的地 |
| `tracking:=mpc` | 在前进阶段使用采样式模型预测控制。默认 `tracking:=rule` |
| `tracking:=ppo` | 从 warehouse_planning 加载训练好的策略，用 NumPy 推理前进速度与转向。可搭配路口、盘点、巡逻或配送任务复测 |
| `leader_delay:=12.0` | 仅用于时间窗路口实验。任务开始 4 秒后暂停 1 号车 12 秒，默认不暂停 |
| `box_seed:=random` | 默认每轮换种子，控制台和评估目录会记录实际种子。改成整数可复现布货 |
| `box_count:=random` | 默认 3 至 7 箱，也可指定 0 至 9，每架最多一箱 |
| `zones:=A,B,C` | 每个指定分拣台一箱，可用 `zones:=B` 或 `zones:=A,C`，重复台位自动分批，详见启动指南 |
| `gui:=false` | 不弹出 Gazebo 客户端，图像传感器仍需本机图形环境 |
| `overhead:=true` | 额外发布俯视相机 `/warehouse/v2/overview`，不参与控制 |
| `roadblock:=off` | 默认不投放测试障碍。激光避障和重新预约仍会工作 |
| `roadblock:=brief` | 盘点首段短暂放置一个障碍，观察车辆先停车再恢复 |
| `roadblock:=audit` | 盘点首段放置持续障碍，观察 1 号车绕行 |
| `roadblock:=carry` | 送往 B 区途中放置持续障碍。需要 `mission:=deliver` 且目的地包含 B |

第二个终端可以观察库存。事件流从订阅时开始，库存话题保留最近一份快照，命令一次运行一个。

```bash
source /opt/ros/humble/setup.bash
source ~/tiago-warehouse/install/setup.bash
ros2 topic echo /warehouse/v2/events std_msgs/msg/String --field data
```

```bash
ros2 topic echo /warehouse/v2/inventory std_msgs/msg/String --qos-durability transient_local --field data
```

任务节点写完结果即退出，事后请看日志中的 `mission/inventory.json`。坐标系为 `course_map`。各车另有 `/warehouse/robot1/pose`、`/warehouse/robot1/path`、`/warehouse/robot1/navigation` 等话题，车名可替换为 robot2 或 robot3。

## 无界面复测与回放

下面的脚本每轮使用新目录。默认采用独立 ROS 域 85 与 Gazebo 端口 11685，如已在终端设置这两个环境变量则沿用已有值。只结束自己启动的仿真进程，默认超时 900 墙钟秒。

```bash
source /opt/ros/humble/setup.bash
source ~/tiago-warehouse/install/setup.bash
cd ~/tiago-warehouse/src/warehouse_simulation_v2
python3 -Bs tools/trial.py deliver --seed 42
python3 -Bs tools/trial.py deliver --seed 7
```

盘点和配送脚本最后输出核对结果和 `replay.html` 的位置，直接双击 HTML 即可离线回放。播放时实线表示估计位姿轨迹，虚线表示调度器预约的路线。选中货架可以跳到该货架的盘点时刻，查看相机原图或检测框。右侧始终展示盘点时的结果，地图根据取送进度更新。时间轴从完成初始定位后起算。

路口实验单轮输出运行目录和 `evaluation/crossing.json`，多轮用 [对照工具](tools/compare_crossings.py) 生成同步回放。早期配送和带货绕行实验使用几何预约，复现实验时加 `--traffic geometric`。

如需处理自己通过 `ros2 launch` 获得的日志，把控制台「本轮种子」后显示的日志目录填到以下命令的 `RUN`。目录内应直接包含 `layout`、`mission` 及 `evaluation` 三个子目录。

```bash
cd ~/tiago-warehouse/src/warehouse_simulation_v2
RUN=/替换为本轮日志绝对路径
python3 -Bs tools/evaluate.py "$RUN"
python3 -Bs tools/replay.py "$RUN"
```

| 记录 | 含义 |
| --- | --- |
| `layout/worlds/warehouse_cross.world` | 无货物的导航地图 |
| `warehouse_v2.world` | 本轮 Gazebo 场景，含纸箱和仿真插件 |
| `mission/poses.jsonl` | 每行依次为仿真秒、车辆名、x、y、航向弧度，来自激光与里程计融合定位 |
| `mission/events.jsonl` | 货架分工、预约与等待、观测、分配、抓放和验收事件 |
| `mission/robot*/shelf*_*/` | 各站观测图片和原始检测框 |
| `mission/audit.json` | 配送前冻结的盘点结果，后续取货不改写此文件 |
| `mission/inventory.json` | 最近库存，先看 state。robot 表示盘点车辆，carrier 表示取货车辆 |
| `mission/deliveries/robot*/` | 每次正式抓取前的二次视觉定位 |
| `mission/summary.json` | 逐单结果、放置误差、抬升量、碰撞计数和仿真用时 |
| `evaluation/spawn.json` | 随机场景生成记录，供离线核对 |
| `evaluation/metrics.json` | 逐架核对及平面位置与初始生成位置之差 |
| `evaluation/roadblock.json` | 仅在封路实验中生成，记录测试物体的投放位置及时间，供离线验收和回放使用 |

## 代码怎么串起来

1. [场景生成](warehouse_simulation_v2/scene.py) 扩展到 20 × 16 米，建立 3 × 3 货架、多个路口和 A/B/C 分拣台。先写空地图，再单独生成 Gazebo 场景。种子控制数量、选中的货架、箱体中心和偏航角。货架、台面高度、停靠方向及允许摆放范围已知，纸箱在中层可达区内随机出现。
2. [盘点任务](warehouse_simulation_v2/mission.py) 等待三台车的实时定位。从各车起点和各停靠点求两两行驶代价。路程、转向和中途停车进入估算，每次盘点另计 6 秒。代价只是排序依据，未计临时等待和机械臂的执行时间。
3. [分区与调度](../warehouse_scheduler/warehouse_scheduler/assignment.py) 先用 Held–Karp 动态规划计算每台车访问任意货架子集的最小开路线代价，再通过子集划分最小化最晚盘点完成时间。每个货架分给一台车。相同起点和地图下，初始盘点分工通常相同，此时机器人还不知道库存。
4. [路径搜索](../warehouse_planning/warehouse_planning/routes.py) 使用按底盘半径膨胀的障碍物建立可视图，A* 找出到预停靠点的折线，再直行 35 厘米进站。已在位时直接对正。[时间窗计算](../warehouse_planning/warehouse_planning/windows.py) 预测各车进出冲突区的时间。[通行预约](warehouse_simulation_v2/traffic.py) 复核车辆位置，前车延误时在冲突区外暂停后车。底盘继承 V1 的激光匹配、里程计、速度反馈和失联停车。
5. [视觉盘点](../warehouse_perception/warehouse_perception/inventory.py) 每架采 4 帧同步 RGB-D 图像。至少 3 帧检测到唯一且尺寸合理的纸箱，中心距中位数不超过 1 厘米，才记为有货。所有帧无框且至少 3 帧能确认层板可见才判空。有疑问则重拍一次，仍未确认就停止派单。相机丢失、遮挡或漏检时不会单凭「没有框」判空。
6. [配送](warehouse_simulation_v2/fulfillment.py) 只从确认有货的货架中选择。联合枚举车辆、货架、目的地的互异组合，优先降低最慢一台车两段路的预计行驶时间，同分再比较总行驶时间。库存不足会拒绝整批任务。每辆车到取货点后再次视觉定位，交给 MoveIt 规划抓放。Gazebo 使用有限距离附着插件模拟夹持。模型名和仿真状态用于核对抓取对象、实际抬升和落点，抓取目标坐标由相机计算。
7. [验收](tools/evaluate.py) 在控制流程之外读生成记录，核对所有货架。搬运环节沿用 V1 的抬升至少 5 厘米、落点水平误差小于 8 厘米、高度误差小于 3.5 厘米的门槛。还要确认机器人之间和机器人与静态障碍的碰撞事件计数均为零。

## 修改后重新构建

本机已有 ROS 2 Humble、Gazebo Classic、TIAGo、MoveIt、仿真插件、V1 和 YOLO 权重。四个新增包通过 ament 索引复用原包，请保留 V1 和 src/course_base。推理继续使用本机训练的 `~/tiago-warehouse/warehouse/training/warehouse_v1/weights/best.pt`。

```bash
cd ~/tiago-warehouse
source /opt/ros/humble/setup.bash
export PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1
colcon build --symlink-install --packages-up-to warehouse_simulation_v2
source install/setup.bash
colcon test --packages-select warehouse_planning warehouse_scheduler warehouse_perception warehouse_simulation_v2 --return-code-on-test-failure
python3 -Bs src/warehouse_simulation_v2/tools/benchmark.py --out evidence/v2/benchmark.json
```

## 当前范围

已知静态地图，在线识别未知纸箱库存。每个货架最多一箱，每个分拣台一次只接收一箱。多批任务以本轮实际库存为限，只有完成落点验收后才允许台面输送。机器人仅在取货出发前允许更换，取货后保留原车和订单。临时障碍支持停车和重规划，若没有安全路线则超时停车。时间窗按局部优先级放行，仍可能出现相互等待。PPO 带货首轮曾发生静态接触，加入进站限速后两轮种子 42 及一轮种子 7 通过，尚不能保证任意布局零碰撞。V1 的中文指令、巡逻、模仿学习仍可从旧入口使用。
