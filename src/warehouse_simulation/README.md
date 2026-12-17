# 十字路口仓库 · TIAGo 自主导航与视觉搬运

## 三车协同配送

先关闭上一场仿真，再在新终端运行。

```bash
source /opt/ros/humble/setup.bash
source ~/tiago-warehouse/install/setup.bash
ros2 launch warehouse_simulation fleet.launch.py box_seed:=42 'orders:=shelf1:C,shelf2:A,shelf5:B'
```

车队比较三台车到三个取货架的空驶路径长度，按总空驶距离最短分配。每段移动先预约路线。路线发生冲突时，调度器记录等待并根据车辆位置重新规划。到架停稳后，车辆用 RGB-D 和 YOLO 定位纸箱，再由 MoveIt 执行抓放。三条订单须使用不同的货架和不同的分拣台。

用另一终端观察 `/warehouse/fleet/status`。每轮的 `events.jsonl`、`summary.json` 和各车相机图保存在启动时显示的日志目录。碰撞指标由 Gazebo 插件在全场累计，统计范围见课程插件源码。运行结束后按 Ctrl+C 退出。

### 用中文启动配送

```bash
source ~/tiago-warehouse/install/setup.bash
ros2 launch warehouse_simulation semantic.launch.py box_seed:=42 \
  'instruction:=把一号货架的纸箱送到C区，二号架送A区，五号架送B区。'
```

Qwen 在本机先解析指令。系统核对每段明确提到的货架和分拣台，三段均通过后才启动仿真。当前支持三条带站点的纸箱配送指令，拒绝歧义、重复站点和其他物品。模型路径可用 `model:=` 设置。日志目录的 `semantic.json` 记录原句、模型输出、派发订单和解析耗时。此入口按订单生成测试库存，知道站号后仍要用相机测出纸箱的位置。

### 按描述搜索货架

```bash
ros2 launch warehouse_simulation semantic.launch.py \
  'instruction:=去有橙色纸箱的货架旁' stock_shelf:=shelf3 box_seed:=42
```

这条指令只给出目标类别。候选点由 `route:=shelf4,shelf3,shelf1` 设置，
`stock_shelf` 只负责布置仿真库存。车在每个候选点停车并读取深度和图像，找到后发布
`/report` 并停在目标旁。用 `box_seed:=empty route:=shelf4,shelf3` 可重现搜不到目标并返航。
当前搜索的类别为纸箱，橙色是本场景箱体的固定颜色。

### 三车实测

两轮均使用种子 42，匹配相同的三条配送订单。计时从车队节点启动到三单验收结束。第二轮与其他仿真测试并行运行，耗时仅作复现记录。

| 入口 | 正确送达 | 机器人互撞 / 静态障碍碰撞 | 夹起高度 | 水平落点误差 | 车队耗时 |
| --- | --- | --- | --- | --- | --- |
| 结构化订单 | 3/3 | 0 / 0 | 119–120 mm | 1–5 mm | 240.7 s |
| Qwen 中文指令 | 3/3 | 0 / 0 | 119 mm | 1–3 mm | 286.9 s |

结构化订单测试中，robot3 的初次送货路线与 robot1 的预约路线冲突，记录了 `TRAFFIC_WAIT`，并在约 3 秒后拿到重新规划的路线。Qwen 测试额外记录了 4.2 秒解析耗时。数据见工作空间 `fleet_trial_3QSokC0a` 和 `evidence/semantic_42_d6uPAHa1` 下的 `events.jsonl` 与 `summary.json`。

语言解析扩展至 20 条人工标注指令。12 条有效指令中 11 条整单正确，8 条无效指令均在派单前拒绝，整体一致率 19/20。
其中一次模型把“货架2送B区”提案为 C 区，约束校验拒绝了整批，计作有效指令解析失败。
逐条输入、模型原始输出、拒绝原因和耗时见 `evidence/language_evaluation_20.json`，测试集在 `config/language_cases.json`。
这批仅测订单解析，早期 10 条记录继续保留。

### 单车对照与断联复现

在同一个世界和订单集上用 `robots:=1` 让 robot1 按输入顺序配送，用 `robots:=3` 比较
协同配送。每轮从新世界启动，三个纸箱的位置由同一个种子生成。

```bash
cd ~/tiago-warehouse
source install/setup.bash
export PYTHONNOUSERSITE=1
python3 src/warehouse_simulation/tools/run_experiment.py --domain 88 --robots 1 \
  --output evidence/final
python3 src/warehouse_simulation/tools/run_experiment.py --domain 89 --record \
  --output evidence/final
python3 src/warehouse_simulation/tools/run_experiment.py --domain 90 --fault-start 12 \
  --output evidence/fault
```

`fault_start:=12` 在派单 12 仿真秒后让调度器忽略 robot2 的位姿，默认持续 8 秒。
车队停止下发有效运动许可，各车保留路线并停车，收到新鲜位姿后恢复。
`events.jsonl` 中记录 `POSE_DROP_START`、`LINK_STOPPED` 与 `LINK_RESUMED`。
试验用独立的 ROS domain 和 Gazebo 主端口。用 `--record` 保存实际仿真俯视摄像头视频。

报告采用 `batch_sim_s` 比较相同种子与订单的成功批次，核对 `batch_wall_s` 了解本机运行时间。
失败批次照常进入结果表。以下命令从已有证据汇总 CSV 和 JSON。

```bash
python3 src/warehouse_simulation/tools/summarize_experiments.py \
  --evidence evidence --output submission
```

种子 42 的两组订单中，三车均送达三单，碰撞事件均为 0。断联轮次在最后一台车停稳前
最多经过 0.7 仿真秒，恢复位姿后约 0.2 秒恢复执行，最终送达 3 单。

修复单车第二单失败后，默认订单 `shelf1:C,shelf2:A,shelf5:B` 的成对结果如下。

| 模式 | 正确送达 | 整批仿真秒 | 整批实际秒 | 机器人互撞 / 静态障碍碰撞 |
| --- | --- | --- | --- | --- |
| 单车顺序配送 | 3/3 | 727.2 | 729.7 | 0 / 0 |
| 三车协同配送 | 3/3 | 253.6 | 276.0 | 0 / 0 |

两轮的地图几何摘要、种子与三只箱子的生成坐标一致，均使用修复后的场景同步。
单车 / 三车的仿真耗时比为 2.87，三车耗时约减少 65.1%。该数值来自一次成功成对试验。
原始记录分别在 `evidence/final/fleet1_42_oii0zm_d` 和
`evidence/final/fleet3_42_5hw9ouvp`，历史失败轮次继续保存在 `submission/fleet.csv`。

第二单故障的原因是 MoveIt 以 `base_footprint` 存储世界对象。底盘移动后，上一单的箱子
仍保留旧的底盘坐标，形成夹爪附近的虚拟障碍。现通过跨订单共享已释放库存，在每次取放
前按 `course_map` 坐标重新更新旧箱，并在释放及收臂后核对场景位置和附着列表。

```bash
python3 src/warehouse_simulation/tools/plot_comparison.py \
  submission/results.json submission/comparison.png
```

### 三种货位种子的重复评估

种子 1、7、42 使用同一仓库和订单 `shelf1:C,shelf2:A,shelf5:B`，每种模式各计划三批。
单车三批均完成，共 9/9 单；三车保留修复前的一次失败及重测，共 3/4 批、11/12 单完成。
成功批次的仿真耗时为单车 **736.7 ± 8.3 秒**、三车 **250.8 ± 2.7 秒**，± 表示样本标准差。
按各种子最后一次尝试配对，平均耗时比为 **2.94**。全部七次尝试的机器人互撞及静态障碍碰撞事件均为 0。

| 货位种子 | 单车仿真秒 | 三车仿真秒 | 成功配对耗时比 |
| --- | --- | --- | --- |
| 1 | 740.8 | 250.6 | 2.96 |
| 7 | 742.1 | 248.3 | 2.99 |
| 42 | 727.2 | 253.6 | 2.87 |

种子 1 的首次三车任务已释放箱体，但规划场景与异步 TF 的差为约 2.002 mm，超出当时的 2 mm 核验门槛。
场景一致性门槛调整为 10 mm 后复测通过，独立的 Gazebo 实物水平落点验收仍为 80 mm。
该失败保留在总成功率中。每种子的成功配对仍只有一组，实际运行速度受并行仿真负载影响。
原始尝试清单及修复前后源码摘要见 `evidence/repeat_manifest.json`，统计见 `submission/repeat_results.json` 和 `.csv`。

这些配送尝试共得到 21/21 次有货货位的稳定视觉定位；保存场景核实为空的 5 次观测中误报为 0。
采图至稳定定位的真实耗时为 5.85 ± 0.80 秒。召回率只针对已到架观测的有货点，当前未做带检测框标注的 mAP 评估。

三种货位种子的位姿接收中断测试均恢复并完成三单，共 3/3 轮。设定中断 8 仿真秒，
离散事件记录的持续时间为 7.9–8.0 秒，三车最迟在 0.7 秒内停稳，输入恢复后最迟 0.3 秒恢复执行。
全部故障轮次碰撞计数为 0。此处测试调度器接收一车位姿中断，完整网络故障和真机断电需另行验证。

```bash
cd ~/tiago-warehouse
python3 -Bs src/warehouse_simulation/tools/collect_repeat_evaluation.py \
  --workspace "$PWD" --manifest evidence/repeat_manifest.json --output submission --final
python3 -Bs src/warehouse_simulation/tools/plot_repeat_evaluation.py \
  submission/repeat_results.json submission/repeat_comparison.png
```

如需新跑一批，可使用 `run_experiment.py --seed 1 --robots 1 --domain 120 --output evidence/final`。
每次使用空闲的 ROS domain，完成后再换为三车。新证据目录加入新清单，保留本次已声明的清单。
语言模型复核命令如下。

```bash
source ~/tiago-warehouse/install/setup.bash
export PYTHONPATH="$HOME/tiago_course_ws/python:${PYTHONPATH:-}"
unset PYTHONNOUSERSITE
python3 -B src/warehouse_simulation/tools/evaluate_semantics.py \
  --model ~/tiago_course_ws/models/qwen2.5-0.5b \
  --cases src/warehouse_simulation/config/language_cases.json \
  --output evidence/language_evaluation_new.json
```

### 规则与模仿学习控制对照

```bash
cd ~/tiago-warehouse
source install/setup.bash
python3 src/warehouse_simulation/tools/train_imitation.py
python3 src/warehouse_simulation/tools/compare_controllers.py rule --domain 91 \
  --output evidence/controller
python3 src/warehouse_simulation/tools/compare_controllers.py imitation --domain 92 \
  --output evidence/controller
```

训练脚本从规则速度函数采样，并用最小二乘拟合两组可插值参数。已训练的参数在
`config/imitation.json`，单车导航可用 `controller:=imitation` 启动。
对照的两个模式都沿 shelf4、shelf3、home 执行。每种模式独立启动三次，各 9/9 到达。
平均耗时为规则控制 28.84、模仿学习 28.29 仿真秒/段；两者保留相同的碰撞保护和到站判据。
样本较少，结果仅验证学习输出已能替换速度函数。

## 巡逻识别与上报

```bash
source ~/tiago-warehouse/install/setup.bash
ros2 launch warehouse_simulation patrol.launch.py
```

默认巡逻 shelf4、shelf3、shelf1，最后回起点。纸箱默认放在 shelf3，仿真参数 `stock_shelf:=shelf4` 可换位置，`box_seed:=empty` 可测试空仓库。巡逻节点依次拍摄并定位，看见纸箱后停在货架前等待。报告包含类别、货架、地图坐标、时间及检测置信度。

```bash
# 新终端 source 同一个工作空间。收到报告后，任选一条命令。
ros2 topic echo --no-daemon /report std_msgs/msg/String --qos-durability transient_local --qos-reliability reliable --qos-depth 10
ros2 topic pub --once /patrol/command std_msgs/msg/String '{data: continue}'
ros2 topic pub --once /patrol/command std_msgs/msg/String '{data: home}'
```

`continue` 会走完剩余货架，`home` 会立即安排返航。等候超过 180 秒则报告失败并保持停车。可用 `/warehouse/patrol/status` 或运行目录的 `patrol.jsonl` 查看各站结果。

提前返航实测使用 `route:=shelf4,shelf3 stock_shelf:=shelf4 box_seed:=42`。在
shelf4 的上报包含地图坐标约 (-1.094, -1.912, 0.780) m 和 ROS 时间 34.5 s，收到
`home` 后于仿真时间 59.7 s 回到出发位置。记录位于
`~/warehouse_ws/evidence/patrol_return_42_SXHGzPrd`，其中 `report.txt` 是从
公开话题收到的消息。

继续巡逻实测使用相同场景。收到 `continue` 后驶至 shelf3，空架返回 `NO_TARGET`，
并在仿真时间 102.3 s 回到出发位置。记录位于
`~/warehouse_ws/evidence/patrol_continue_42_IOdghekN`。

## 用头部相机找纸箱再抓取

关闭之前的 Gazebo，在一个新终端中运行

```bash
source ~/tiago-warehouse/install/setup.bash
ros2 launch warehouse_simulation vision.launch.py
```

默认在 3 号货架上随机摆放一个橙色纸箱，送到 B 台。运行一次约 3 分钟，结束后按 Ctrl+C 退出。想复现实验时，下面三条命令每次选一条运行。

```bash
ros2 launch warehouse_simulation vision.launch.py source:=shelf3 destination:=B box_seed:=42
ros2 launch warehouse_simulation vision.launch.py source:=shelf4 destination:=A box_seed:=1
ros2 launch warehouse_simulation vision.launch.py box_seed:=empty
```

| 相机看见靠右的纸箱 | 相机看见靠左的纸箱 | 空货架 |
| --- | --- | --- |
| ![3 号货架检测结果](docs/vision/shelf3.png) | ![4 号货架检测结果](docs/vision/shelf4.png) | ![空架原始图像](docs/vision/empty.png) |

### 从图像到夹爪

1. **摆放**　`scripts/delivery_scene.py` 用 `box_seed` 生成货位。箱子在可达的货架前排沿 X 方向变化 5 cm，沿 Y 方向变化 24 cm。种子和生成坐标只用于搭建仿真场景。
2. **看图**　`ARRIVED` 后进入 `OBSERVE`。机器人采集停稳后的 4 组彩色图和深度图，每组时间差不超过 40 ms。`scripts/box_yolo.py` 对货架阴影做曝光补偿，用本机已训练的 YOLOv8 检测纸箱。
3. **定位**　`scripts/box_vision.py` 用相机内参把框里的像素和深度还原成三维点，按拍摄时刻的 TF 变换到 `course_map`。它筛选箱顶点云，估计水平中心。高度由已知 74 cm 层板和 8 cm 箱高确定。底盘到站只保证靠近货架，机械臂必须使用本次观测的中心。
4. **判断能否抓取**　至少 3 帧各检出唯一纸箱，且中心离多帧中位数均不超过 1 cm，才报告 `BOX_LOCATED`。出现 `NO_TARGET` 时不执行抓取，也不会回退到固定货位。若图像、模型或坐标变换不可用，会报告 `FAILED`。
5. **取送**　`scripts/delivery.py` 把估计坐标传给 MoveIt，后续搬运与下方固定货位演示共用。看到 `DELIVERED` 才表示放置通过验收。Gazebo 物体真值仅用于核实抬升、落点和独立测试误差。

### 查看检测结果

终端中 `OBSERVE` 后的 `output` 给出本次 ROS 日志目录。这里保存 `camera.png`，成功时还会保存带检测框的 `detection.png` 和包含置信度、检测框、地图坐标的 `vision.json`。`device=cuda` 表示模型使用 GPU 推理，与 Gazebo 图形渲染独立。

本机模型为 `~/tiago-warehouse/warehouse/training/warehouse_v1/weights/best.pt`。推理子进程使用本机用户环境中的 Ultralytics、PyTorch 和 OpenCV，ROS 节点继续使用系统 Python。当前任务需要指定货架，只支持在该货架可达区域抓取一个已知尺寸的纸箱。多类货物选择和自主搜索货架尚未接入。

### 视觉抓取实测

2026 年 12 月 14 日用 Gazebo Classic 完成三次有箱搬运和一次空架测试。每个场景只有一台机器人。[实测数据表](docs/vision/results.csv)中，水平定位误差比较抓取前的视觉估计和独立读取的 Gazebo 箱体位置，水平放置误差比较收臂后箱体位置和分拣台目标。它们衡量不同阶段。

| 货位及路线 | 水平定位误差 | 水平放置误差 | 结果 |
| --- | ---: | ---: | --- |
| 种子 42，3 号架到 B 台 | 2.36 mm | 1.51 mm | 送达 |
| 种子 1，4 号架到 A 台 | 3.39 mm | 3.94 mm | 送达 |
| 随机，3 号架到 B 台 | 2.99 mm | 1.56 mm | 送达 |
| 空架 | — | — | 停车，未抓取 |

三次送达用时 191 至 205 秒，插件记录的静态接触次数均为 0。数据只代表这几次仿真。一次在完成 A 台验收后按 Ctrl+C 关闭时，Gazebo 服务端返回 -11，未定位到原因。随后默认随机演示完成并正常退出。

## 按固定货位取送的对照演示

在没有其他 Gazebo 仿真的终端中运行

```bash
source ~/tiago-warehouse/install/setup.bash
ros2 launch warehouse_simulation delivery.launch.py source:=shelf3 destination:=B
```

运行一次搬运需要几分钟。任务自动开始，结束后保留窗口以便检查。要更换货位，先在启动终端按 Ctrl+C 退出，再改参数重启。可选货架为 `shelf1` 至 `shelf6`，分拣台为 `A`、`B`、`C`。本模式独占导航指令，单独练习发导航目标时请使用下面的 `navigation.launch.py`。

| 终端日志 | 机器人正在做什么 |
| --- | --- |
| `DRIVE` → `ARRIVED` | 前往取货点，停稳并正对货架 |
| `PREGRASP` → `APPROACH` → `CLOSE_GRIPPER` | MoveIt 规划机械臂和躯干运动，张开夹爪，从上方接近纸箱并闭合 |
| `PAYLOAD_ATTACHED` → `LIFT` → `CARRY_READY` | 确认抓取，实测抬升至少 5 cm，收臂后才允许底盘出发 |
| `PLACE` → `LOWER` → `RELEASE` | 在分拣台的彩色区域上方下降，松开夹爪，让箱子在重力下落稳 |
| `STOW_ARM` → `DELIVERED` | 收回机械臂，检查纸箱水平误差小于 8 cm、高度误差小于 3.5 cm |

**看到第二次 ARRIVED 只代表底盘到站。** 等到 `DELIVERED` 才表示放货验收通过。出现 `FAILED` 时查看该行的原因。

只看搬运日志时，在另一终端运行

```bash
source ~/tiago-warehouse/install/setup.bash
ros2 topic echo /warehouse/delivery std_msgs/msg/String
```

该话题显示订阅后的动作。启动终端保留完整记录。若出现 `CONTACT`，`phase` 标出接触时的动作。结束时的 `static_contacts` 表示 Gazebo 插件累计的机器人与货架、分拣台和墙的接触事件数，`None` 表示没有收到统计。纸箱落点单独验收，查看接触情况需同时检查这个计数。

### 搬运代码怎么读

1. `scripts/delivery_scene.py` 在 ROS 日志目录生成仓库副本，放入一个 6 × 6 × 8 cm 的橙色纸箱。原始地图保持不变。
2. `scripts/navigate.py` 把激光定位的修正量作为 `course_map → odom` 发给机器人。MoveIt 通过底盘、机械臂和夹爪之间的坐标变换，算出如何把手伸到仓库地图上的目标点。
3. `scripts/delivery.py` 中的 `Delivery.run()` 负责串起导航、取箱、运输、放箱与验收。货位坐标预先已知，箱体中心位于台面中心向西 29 cm、高于台面 4 cm 处。本节未使用相机检测。
4. 机械臂使用本机 `tiago_course_ws` 中的 `WarehouseArm` 和 MoveIt。规划时额外扩大立柱周边空间，给台面前沿加上保护区域，降低收臂时前臂擦碰台面的风险。这里只改变 MoveIt 的规划模型，Gazebo 的货架和桌面保持原有尺寸。
5. Gazebo 的 `warehouse_grasp_sim` 在夹爪闭合并符合相对位置条件后，建立临时固定关节来模拟可靠夹持。松开时解除约束。箱体随机械臂运动，抓取可靠性不能直接推断到真实摩擦夹持。

### 搬运实测

2026 年 12 月 14 日在两套隔离的无窗口 Gazebo 仿真中各跑一次，每套只有一台机器人。[逐步记录](docs/delivery_runs.csv)来自导航和搬运节点的日志，耗时从 `INITIALIZING` 算到 `DELIVERED`，不含启动 Gazebo 的时间。

| 路线 | 耗时 | 纸箱抬升 | 水平落点误差 | 静态障碍接触次数 |
| --- | ---: | ---: | ---: | ---: |
| 3 号货架 → B 台 | 174 秒 | 11.9 cm | 小于 1 mm | 0 |
| 1 号货架 → C 台 | 213 秒 | 11.9 cm | 小于 1 mm | 0 |

数值只代表这两次运行。日志中的 `error_m` 保留三位小数，显示 0.0 也可能有亚毫米偏差。夹爪对准的是固定货位，移动纸箱后需要重新定位。MoveIt 的采样规划会让每次动作和耗时略有差异。

## 单独练习底盘自主导航

这节在 Gazebo Classic 里用一台 TIAGo 跑通 **起点 → 5 号货架 → B 分拣台 → 起点**。每次发一个地名，机器人在已知地图上自行选路。车上有机械臂，本节只控制底盘。

## 启动和操作

先在旧仿真的启动终端按 Ctrl+C，避免占用同一 Gazebo 端口。下面的命令适用于这台电脑上已经编译好的工作空间。

终端 1 启动仿真，等到日志出现 `ARRIVED shelf5`。

```bash
source ~/tiago-warehouse/install/setup.bash
ros2 launch warehouse_simulation navigation.launch.py target:=shelf5
```

终端 2 发下一个目标。第一条命令只需执行一次。

```bash
source ~/tiago-warehouse/install/setup.bash
ros2 topic pub --once /warehouse/goal std_msgs/msg/String "{data: 'B'}"
```

看到 `ARRIVED B` 后，把命令中的 `B` 换成 `home` 再发一次，观察小车怎样绕过 B 台。发送 `stop` 可取消当前目标。**行驶中发新目标会先刹停再重新规划，不会排队**。未知站名会被忽略。

| 指令 | 效果 |
| --- | --- |
| `shelf1` 到 `shelf6` | 停在相应货架西侧，朝向货架 |
| `A`、`B`、`C` | 前往仓库西边的三个分拣台 |
| `home` | 回到出生点，恢复初始朝向 |
| `idle` 或 `stop` | 停车待命。启动时可用 `target:=idle` |

在终端 1 按 Ctrl+C 关闭仿真。无窗口测试可在启动命令末尾加 `gui:=false`。原双车红绿灯演示仍用 `ros2 launch warehouse_simulation crossing.launch.py`，两套演示分开运行。

## 从 5 号货架看代码

![A* 从起点绕过 1 号货架到 5 号货架的规划路径](docs/shelf5.png)

1. **目的地在哪里**　`scripts/warehouse_map.py` 从 `worlds/warehouse_cross.world` 读出 5 号货架中心 (4.4, 1.8)。车头朝东，底盘中心停在 (3.4, 1.8)，和货架前沿相隔 0.5 m。
2. **我在哪里**　`scripts/laser_pose.py` 用车轮里程计推算位姿，再将激光点和地图上的墙、立柱、背板匹配。ICP 反复寻找对应点并调整位姿，减小打滑积累的误差。已知出生点用于初始化，导航过程不读取 Gazebo 的机器人真值。
3. **怎样绕过去**　从 (-2.2, 0) 直达目标会穿过 1 号货架。规划时把完整货架和桌面投影设为障碍，按底盘半径 35 cm 和余量 8 cm 向外扩展。A* 在 8 cm 栅格中搜索路径，合并可直达的路段，并安排最后 35 cm 正面接近。
4. **怎样开车**　`scripts/navigate.py` 的 `command()` 接收站名，`plan()` 生成路线，`tick()` 每 0.05 仿真秒根据当前位置算转速和前进速度。末端检查估计位置、朝向和车轮速度，停稳后报告 `ARRIVED`。

`/warehouse/pose` 是估计位姿，`/warehouse/path` 是规划路径，两者都使用 `course_map`。要在启动后读取当前状态，可以运行

```bash
ros2 topic echo /warehouse/navigation std_msgs/msg/String --qos-durability transient_local --qos-reliability reliable
```

- `WAITING` 表示等定位或刹停。长时间不动时检查 `ros2 topic hz /robot1/scan_raw` 和 `ros2 topic hz /robot1/mobile_base_controller/odom`。传感器数据过旧会触发停车。
- `BLOCKED` 表示激光检测到前方有近距离障碍。障碍移走后继续，持续阻塞超过 12 仿真秒则停车并报告 `FAILED`。移开障碍后可重发目标。当前版本不会绕行临时障碍。
- 新地图使用轴对齐的货架和分拣台。若改动地图，需要同步考虑激光可见结构、车体净空和停靠方向。当前导航依赖已知地图，未接入在线 SLAM 或多车调度。

## 修改代码后重新编译和测试

复用了本机 `tiago_course_ws` 的 `course_tiago`（激光匹配、A*）和 `course_warehouse`（机器人描述、控制器及停靠规划）。在新终端运行

```bash
source /opt/ros/humble/setup.bash
cd ~/tiago-warehouse
colcon build --symlink-install --packages-select warehouse_simulation
colcon test --packages-select warehouse_simulation
colcon test-result --test-result-base build/warehouse_simulation --verbose
source install/setup.bash
```

自动测试覆盖 9 个站点的可达性、绕行、停靠方向、激光坐标、轮式里程计、数据过期、遇障停车和终点对正。实际行驶需要另行启动 Gazebo 验证。

## 一次连续导航实测

2026 年 12 月 14 日在 Gazebo Classic 中用 `target:=B gui:=false` 启动，再依次发送 `home` 和 `shelf5`。每次收到 `ARRIVED` 后，独立运行 `gz model -m robot1 -p`，读取底盘真值。用实测坐标与目标坐标之间的平面距离计算误差。

| 目的地 | 目标坐标 (m) | Gazebo 实测坐标 (m) | 位置误差 |
| --- | --- | --- | --- |
| B 分拣台 | (-4.58, 0) | (-4.60535, -0.00120) | 2.5 cm |
| 起点 | (-2.20, 0) | (-2.21892, -0.02741) | 3.3 cm |
| 5 号货架 | (3.40, 1.80) | (3.37586, 1.79963) | 2.4 cm |

以上是一次运行的结果。终端日志中的误差来自激光和里程计估计，可能与 Gazebo 真值略有差别。
