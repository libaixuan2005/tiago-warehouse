# 仓库 V2 临时封路实验

## 怎么演示

先开 [带货回放](../../examples/v2/deliver_1btxlhsf/run/replay.html)。点「查看封路」，再点「播放」。2 号车在纸箱已抬起并开始前往 B 台后遇到一只突然出现的红色路障。点「查看绕行」暂停在新预约生效时。红色虚线表示被截断的旧路线，浅色矩形是激光估算的禁行区，青色虚线是重算的路径。继续播放，实线会沿车辆实际定位轨迹延伸。最后查看三台车的落点误差和碰撞计数。

| 本轮任务 | 现场反应 | 含盘点的总仿真秒 | 车间 / 静态碰撞 |
| --- | --- | ---: | ---: |
| [短时挡路](../../examples/v2/audit_hj1abdr8/run/replay.html) | 1 号车发出停车指令，0.3 秒后恢复原路线 | 121.5 | 0 / 0 |
| [盘点途中封路](../../examples/v2/audit_flwrzi7j/run/replay.html) | 1 号车确认 12 帧后改道，抵达 7 号架。前往 4 号架时沿用封锁信息 | 163.2 | 0 / 0 |
| [带货途中封路](../../examples/v2/deliver_1btxlhsf/run/replay.html) | 2 号车确认 13 帧后改道，B 台验收水平误差 1 毫米 | 361.9 | 0 / 0 |

三轮均使用种子 42、同一张仓库地图、同一批纸箱，各轮独立启动。带货实验的三单全部送达，另外两轮仅盘点。计时从车队定位就绪、开始分配盘点路线算起。短时挡路的 0.3 秒是任务日志中停车指令与恢复指令的间隔，不能等同于车辆完全静止的时长。

两次持续封路实验中，调度器从接到确认信息到下发新预约分别用时 0.1、0.2 仿真秒。包含驶入感知范围和停车复核，从请求生成障碍开始分别经过 1.0、5.6 秒。以上是 ROS 仿真时钟差，分辨率约为 0.1 秒。离线逐段检查确认原路线穿过实体障碍，新路线同时绕开障碍和估算的禁行区。定位采样点中，受阻车辆中心至箱体边界的最小距离分别为 0.620 米和 1.156 米。它是离散的底盘中心距离，未扣除车体半径。

另取两轮中 1 号车去 7 号架的首段作对照。带货实验的障碍在后续阶段才出现，因此这一段畅通。按首个 RESERVED 到 AT_SHELF 的仿真时间计，畅通用时 35.5 秒，盘点中途封路用时 53.6 秒。每种情况只有一次实测，只能说明这次绕行付出了时间成本。

## 在本机复现

```bash
source /opt/ros/humble/setup.bash
source ~/tiago-warehouse/install/setup.bash
export PYTHONNOUSERSITE=1
ros2 launch warehouse_simulation_v2 warehouse.launch.py mission:=deliver box_seed:=42 zones:=A,B,C roadblock:=carry traffic:=geometric
```

无界面复测可从以下命令中任选一条。默认不注入障碍，`roadblock` 参数仅控制试验装置。由于初始定位噪声和规划代价接近，同一布货种子下也可能选择不同的盘点顺序。

```bash
cd ~/tiago-warehouse/src/warehouse_simulation_v2
python3 -Bs tools/trial.py audit --seed 42 --roadblock brief --traffic geometric
python3 -Bs tools/trial.py audit --seed 42 --roadblock audit --traffic geometric
python3 -Bs tools/trial.py deliver --seed 42 --roadblock carry --traffic geometric
```

## 导航为何会变化

1. [独立试验节点](warehouse_simulation_v2/challenge.py) 从已发布路径选一段直道，等底盘驶离起点至少 35 厘米才在前方放置 54 厘米见方、有碰撞体的静止障碍。生成位置只写入评估文件，试验节点不发布新目标或避障坐标。
2. [激光检测](../warehouse_perception/warehouse_perception/blockage.py) 将当前扫描映射到仓库坐标，去掉已知几何和其他车辆附近的回波，再按距离聚类并检查是否占用当前行驶段。发现疑似阻挡立即发零速度。连续观测至少 0.7 秒且底盘停稳才报告持久障碍。
3. [通行管理](warehouse_simulation_v2/traffic.py) 保留停车点占用，撤回旧预约，根据激光可见面、遮挡余量和底盘半径建立共享禁行区。[路径规划](../warehouse_planning/warehouse_planning/routes.py) 加入禁行区角点，以当前定位为起点重新执行 A*。只有新路线通过其他车辆的占用检查才发给原车。
4. [导航节点](warehouse_simulation_v2/navigation.py) 按请求序号和目标站核对回复，沿新路继续原订单。无安全路线时保持停车，等待超过 35 仿真秒报告失败。确认封锁后该区域保留到本轮结束。
5. [离线评估](tools/evaluate.py) 核对生成记录、旧路线、替代路线、定位轨迹和原订单的完成情况。详见 [短时挡路](../../examples/v2/audit_hj1abdr8/run/evaluation/metrics.json)、[盘点绕行](../../examples/v2/audit_flwrzi7j/run/evaluation/metrics.json)、[带货绕行](../../examples/v2/deliver_1btxlhsf/run/evaluation/metrics.json)。

## 验证边界

以上验证覆盖突然出现的静止路障和很快撤走的路障。尚未测试行人连续运动预测、长时间封锁后的自动解封或多车同时重规划。车间仍采用几何路径预约，没有实现完整的时空联合规划。新增自动化测试覆盖已知物体过滤、扫描去重、短暂遮挡、跨车共享封锁、绕行路线冲突和目标被堵等情形。四个包合计 26 项通过。

带货运行期间外层脚本收到终止信号，独立运行的 ROS 2 和 Gazebo 进程继续执行。恢复监测后使用同一轮日志完成验收，没有拼接两轮轨迹。后续为脚本补充了终止信号清理，并使用替代进程验证清理流程。
