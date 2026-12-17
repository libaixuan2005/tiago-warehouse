# 在线插单、机械臂配送和轨迹跟踪

## 先看演示

- [在线订单回放](../../examples/v2/deliver_di332lia/run/replay.html) 打开后点「A 区插单」，再点「C 区插单与改派」和「确认派单」。蓝色面板记录暂定方案，车辆进度显示已经派出的订单。点击「查看结果」核对最终落点。
- [带货绕行回放](../../examples/v2/deliver_moahbzod/run/replay.html) 依次点「查看封路」「查看绕行」，对照 2 号车前往 B 区的原路径和新路径。
- [控制器同步回放](../../examples/v2/tracking/index.html) 左右两侧都用时间窗预约。三组实验只改变前进阶段的轨迹跟踪控制器，延误轮单列。

## 在线订单如何进入系统

[订单接收模块](warehouse_simulation_v2/online.py) 监听 `/warehouse/v2/orders`，类型为 `std_msgs/msg/String`。载荷是 JSON，例如 `{"id":"extra-01","zone":"A"}`。编号限 1 至 48 个英文字母、数字、下划线或连字符。调用方只提交编号和分拣台，货架来自 YOLO 盘点，选车和行驶路线由系统决定。

首批任务在盘点结束后直接派出。在线模式从首次派单到已接任务全部处理完毕期间接受追加订单。提前发送会被拒绝或在订阅建立前丢失。系统拒绝重复编号、重复目的地、未知目的地、库存不足或无可行路线的订单。分拣台没有自动清空机构，已占用的台位和已出车的机器人在本轮内不复用。整轮最多三单，每个目的地一箱。

[滚动调度器](../warehouse_scheduler/warehouse_scheduler/rolling.py) 保持已派任务不变。新订单进入后，对所有待发订单同时搜索空闲机器人和已确认有货的不同货架。代价为当前位置到货架再到分拣台的预计行驶时间，包含直行、转向和航点减速。先最小化各单中最长的一趟，再用总行驶时间打破平局。最多三台车，采用穷举可求得当前代价矩阵下的最优分配。它不保证含抓取时间、交通等待和未来插单的全程最优。

第一张追加单获得暂定方案后开启 **6 仿真秒** 的合并窗口。此后新订单触发重算，截止时间保持不变。到期时根据最新定位和已知封路情况再算一次，随后锁定库存并派车。窗口能让多张相近订单一起决策，单张追加订单也要承担这段等待。期间首批任务正常执行。任务线程负责估价，ROS 回调仍能处理定位和通行许可。

## 种子 42 的在线实验

[任务事件](../../examples/v2/deliver_di332lia/run/mission/events.jsonl) 与 [离线核对](../../examples/v2/deliver_di332lia/run/evaluation/metrics.json) 使用同一轮日志。以下时间以盘点任务开始为零点，与回放进度条一致。

| 时间 | 事件 | 结果 |
| --- | --- | --- |
| 121.3 秒 | 首批派单 | 2 号车取 2 号架，送往 B 区 |
| 126.2 秒 | 2 号车开始抓取后追加 A 单 | 暂定 1 号车取 5 号架 |
| 126.2 秒 | 再发同编号 A 单 | 拒绝重复请求，无新库存占用 |
| 128.3 秒 | 追加 C 单，重新分配 | 3 号车接 A 单，1 号车从 1 号架送往 C 区 |
| 132.3 秒 | 第二批确认，车辆出发 | 原 B 单继续执行 |
| 309.7 秒 | 2 号车完成 B 单 | 落点水平误差 8 毫米 |
| 353.7 秒 | 1 号车完成 C 单 | 落点水平误差 8 毫米 |
| 380.2 秒 | 3 号车完成 A 单 | 落点水平误差 2 毫米 |

完整重跑通过。盘点用时 121.3 秒，三单含盘点共 380.2 仿真秒。共派出两批，发生一次待发改派、一次重复请求拒绝。三箱实测抬升分别为 11.8、11.8、11.9 厘米，未记录车间或静态障碍碰撞。在线插单与带货封路是独立实验，不能直接用两轮总用时推算改派收益。

在收到 C 单的同一时刻，若锁定 A 单的原提案，剩余两单中较长的一趟预计行驶 89.17 秒。联合重算后预计 81.32 秒。两者均为同一代价矩阵上的估值，未实测一轮锁定原提案的配送，不能据此声称实际提速。

## 放箱与收臂验证

[带货封路实测](../../examples/v2/deliver_moahbzod/run/evaluation/metrics.json) 采用时间窗调度和规则跟踪，盘点 119.6 秒，含三单搬运共 344.1 仿真秒。2 号车抬箱后遇到路障，确认后 0.1 秒获新路线，旧路线穿过路障，新路线避开路障。A、B、C 三台放箱水平误差分别为 2、1、8 毫米。车间和静态碰撞计数均为零。

[首次在线试验](../../examples/v2/deliver_4vwznufd/run/evaluation/metrics.json) 明确记为失败。3 号车在释放纸箱后首次通过 MoveIt 场景检查，收臂后同一纸箱换算到地图坐标时偏差约 2.5 厘米，超过 1 厘米阈值。当时只有两单通过完整验收。

[场景复核](warehouse_simulation_v2/fulfillment.py) 记录首次验收通过的位置。收臂后若对象唯一、已经脱离夹爪、仍在底盘参考系且底盘系中的几何和位姿完全未变，才允许对 5 至 50 毫米的小幅坐标漂移重新投影。重新投影后仍执行原 1 厘米场景检查。Gazebo 实际箱体的水平落点和高度独立验收。缺失、重复、仍附着、几何位姿变化和过大偏差的情况均有测试覆盖。

完整重跑中没有再次出现超过 5 毫米的场景坐标漂移，未触发重新投影。约 2.5 厘米漂移的修正分支由 [模拟规划场景测试](test/test_shipment.py) 验证，尚未在 Gazebo 复现同样的漂移来验证该分支。

## 操作方法

在已完成构建的工作空间里，终端一运行以下命令。默认 `online:=false` 仍按整批派单，在线演示应给后续订单留出台位。

```bash
source /opt/ros/humble/setup.bash
source ~/tiago-warehouse/install/setup.bash
export PYTHONNOUSERSITE=1
ros2 launch warehouse_simulation_v2 warehouse.launch.py mission:=deliver box_seed:=42 zones:=B online:=true traffic:=timed
```

终端二在盘点完成前启动演示脚本。两终端需要相同的 ROS 域。脚本等到首次抓取才从外部发送 A 单，重发一次相同编号，收到拒绝事件后约两秒再发 C 单。机器人、货架、路径和规划结果不由脚本指定。

```bash
source /opt/ros/humble/setup.bash
source ~/tiago-warehouse/install/setup.bash
cd ~/tiago-warehouse/src/warehouse_simulation_v2
python3 -Bs tools/insert_demo.py --retry
```

也可自行下单。另开一轮，等首次 `ASSIGNED` 后在加载环境的终端执行下面的命令。若想观察联合重算，两次提交应落在同一个合并窗口里。

```bash
ros2 topic pub --once /warehouse/v2/orders std_msgs/msg/String "{data: '{\"id\":\"order-01\",\"zone\":\"A\"}'}"
ros2 topic pub --once /warehouse/v2/orders std_msgs/msg/String "{data: '{\"id\":\"order-02\",\"zone\":\"C\"}'}"
```

无界面复测时，终端一改用下列命令，终端二在运行演示脚本前同样设置 `export ROS_DOMAIN_ID=87`。可在每轮结束后查看 `mission/events.jsonl`、`evaluation/metrics.json` 和 `replay.html`。

```bash
cd ~/tiago-warehouse/src/warehouse_simulation_v2
export ROS_DOMAIN_ID=87 GAZEBO_MASTER_URI=http://127.0.0.1:11687
python3 -Bs tools/trial.py deliver --seed 42 --zones B --online --traffic timed
```
