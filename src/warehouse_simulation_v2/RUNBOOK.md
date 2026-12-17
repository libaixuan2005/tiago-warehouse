# V2 仓储协同 · 启动与验收

在 Ubuntu 22.04、ROS 2 Humble、Gazebo Classic 11 和课程 TIAGo 工作空间上运行。默认使用规划地图，盘点时不提供库存真值。演示的纸箱抓取使用夹爪闭合和几何条件触发的理想约束。抓取、运输、放置由 Gazebo 和 MoveIt 实际执行。

## 首次构建

本仓库已包含五个底层包。请先参照[根目录说明](../../README.md)准备依赖，在仓库根目录运行以下命令。

```bash
source /opt/ros/humble/setup.bash
source /opt/ros/humble/setup.bash
export PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1
colcon build --symlink-install --packages-up-to warehouse_simulation_v2
source install/setup.bash
colcon test --packages-select warehouse_planning warehouse_scheduler warehouse_perception warehouse_simulation_v2 --return-code-on-test-failure
colcon test-result --verbose
```

YOLO 子进程使用用户环境的 torch、ultralytics 和 OpenCV，权重位于 `~/tiago-warehouse/warehouse/training/warehouse_v1/weights/best.pt`。中文命令使用本地 `~/tiago_course_ws/models/qwen2.5-0.5b` 与 `~/tiago_course_ws/python` 中的 Transformers。可传入 `model:=绝对路径`。不启用中文入口时不加载 Qwen。无界面模式也需要可用的图形渲染环境。

## 每个新终端

```bash
cd ~/tiago-warehouse
source /opt/ros/humble/setup.bash
source install/setup.bash
export PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1
export ROS_DOMAIN_ID=85 GAZEBO_MASTER_URI=http://127.0.0.1:11685
cd src/warehouse_simulation_v2
```

## 中文订单与自动派车

```bash
ros2 launch warehouse_simulation_v2 warehouse.launch.py mission:=deliver box_seed:=42 \
  'instruction:=检查仓库中的所有货架，找到三个纸箱，分别送往A、B、C区'
```

Qwen 生成任务类型和目标序列。校验器核对动作、物品、区域和数量。多动作句有歧义时重新解析配送部分，必要时逐个台位核对。结果仍冲突则在启动车辆前中止。运行目录的 `semantic.json` 保留原句和各次提议。自然语言入口按观测库存选货架。指定货源时，改用结构化参数 `sources:=shelf5,shelf2,shelf1 zones:=A,B,C`。只有视觉确认库存后才允许执行。

终端出现 `TOURS` 表示开始盘点，`ASSIGNED` 表示派车，`DELIVERED` 表示单箱验收通过，`MISSION_DONE` 表示结束。图形演示完成后用 Ctrl+C 关掉这一轮。下列无界面命令会在结束后关闭仿真并生成回放。一次运行一条。

```bash
python3 -Bs tools/trial.py deliver --seed 42 --tracking ppo
python3 -Bs tools/trial.py deliver --seed 42 --tracking mpc
python3 -Bs tools/trial.py deliver --seed 42 --tracking rule
python3 -Bs tools/trial.py deliver --seed 42 --robots 1 --sources shelf5,shelf2,shelf1
python3 -Bs tools/trial.py deliver --seed 7 --tracking ppo
python3 -Bs tools/trial.py deliver --seed 42 --roadblock carry
```

种子 42 生成 3 箱，种子 7 生成 5 箱。默认每次抽取 3 至 7 个不同货架，也可设 `--count 0` 至 `--count 9`。单车对照只生成一辆实体车，在同一张地图盘点并完成同样的三项取送。比较时间从首次盘点分工到最后一单验收，包含盘点，不含模型加载、Gazebo 启动和视频制作。

## 复用车辆、复用台位与任务移交

```bash
python3 -Bs tools/trial.py deliver --seed 42 --zones A,A --width 1 \
  --sources shelf5,shelf1 --withdraw auto --return-home true
```

第一单分配后、出发前模拟拒单，保留货架和台位，重新选择接替车辆。第一箱完成放置、收臂和落点核验后，台面输送插件用速度控制把箱子移到后排，连续三次确认停稳才开放下一单。原始落点和后排位置分别写入 `DELIVERED` 和 `OUTBOUND`。台面最多容纳八个后排货位和一个接收位。投放后不再补货，每轮最多使用九个不同来源。车队按批次派发，批内并行，批间等待上一批验收完毕。

要人工测试，删去 `--withdraw auto`，加入 `--offer-seconds 15`。看到 `DISPATCH_OFFER` 后，在窗口内向另一终端输入拟退出的实际车辆名。每批接受一次退出请求。已开始取货或已带货时不转单，避免重复抓取。退出调度的车仍保留定位、停车占位和任务结束后的返航能力。

```bash
ros2 topic pub --once /warehouse/v2/unavailable std_msgs/msg/String "{data: 'robot2'}"
```

## 三车追加第四单

终端一运行下列命令。

```bash
python3 -Bs tools/trial.py deliver --seed 7 --online --width 3 --tracking ppo --return-home true
```

在盘点结束前启动终端二。脚本监听首次派单，然后发送两次同编号订单。第二次应被拒绝。

```bash
python3 -Bs tools/add_order.py rush-4 A --after-assignment --duplicate
```

也可以在首批任务执行期间直接运行 `python3 -Bs tools/add_order.py rush-4 A`。多批模式在批次之间校验排队的请求，库存耗尽、未知台位和重复编号会被拒绝。没有待办且接收队列为空时结束本轮。未指定批宽且只有一个或两个初始目的地时，原来的在线滚动调度仍按 [在线插单说明](ONLINE.md) 工作。

## 巡逻、故障与返航

```bash
python3 -Bs tools/trial.py patrol --seed 42 --fault-start 8 --fault-duration 6 --patrol-action wait
```

在同一 ROS 域的另一个终端操作。

```bash
ros2 topic echo /report std_msgs/msg/String --qos-durability transient_local
ros2 topic pub --once /warehouse/v2/control std_msgs/msg/String "{data: '继续'}"
ros2 topic pub --once /warehouse/v2/control std_msgs/msg/String "{data: '返航'}"
```

监听命令会持续输出，先用 Ctrl+C 退出监听，或者另开一个终端发布。自动响应测试可改用 `python3 -Bs tools/respond.py 继续`。每个发现纸箱的机器人停在原位上报，报告包含类别、地图坐标、仿真时刻和置信度。继续指令释放当前等待中的车辆。返航指令让各车在当前检查结束后放弃剩余巡逻路段，经过预约返回各自出发点。等待超过 150 墙钟秒自动返航。未检查的货架保留未知状态。无人值守模式可选择 `--patrol-action continue` 或 `--patrol-action return`。配送结束自动返航加 `--return-home true`。

位姿中断测试只丢弃调度器收到的 2 号车位姿。数据过期会撤销车队通行许可，三辆底盘停稳后保留原路径，恢复新鲜位姿才重新放行。此实验不覆盖机械臂控制器失效或整机断电。持续封路另见 [改道说明](ROADBLOCK.md)。

## 复查

`tools/trial.py` 每轮新建独立目录。主要文件包括 `mission/events.jsonl`、`mission/poses.jsonl`、`mission/summary.json`、`evaluation/contacts.tsv`、`evaluation/metrics.json` 和 `replay.html`。用浏览器打开回放。检查 `passed`、两种碰撞计数和每单抓取、抬升、释放及落点记录。巡逻提前返航时 `partial` 为真，仅验证实际检查过的货架。若 ROS 启动提示端口占用，先停止旧场景，或换未使用的 ROS 域和 Gazebo 端口。

```bash
env -u PYTHONNOUSERSITE PYTHONPATH="$HOME/tiago_course_ws/python:$PYTHONPATH" \
  python3 -B tools/check_language.py /tmp/warehouse_language.json
```

中文测试包括用于开发校验的句型，不能当作任意自然语言上的泛化准确率。规则、MPC 和 PPO 使用相同的上层流程，PPO 只计算前进阶段的速度和转向，送货进站时受限速保护。训练脚本、权重和路口复现步骤见 [PPO 说明](PPO.md)。
