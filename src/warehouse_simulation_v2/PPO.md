# PPO、MPC 和规则控制器的三车对照

[同步回放](../../examples/v2/ppo/index.html) 支持拖动时间轴。点「首组到站」查看最早完成任务时另外两组的进度，切到「前车延误」查看停车和放行。页面底部可展开逐轮数据和训练曲线。所有数值来自 [汇总记录](../../examples/v2/ppo/results.json)。

## 路口实验

三种控制器共用种子 42、九货架仓库、三台 TIAGo 的起止位姿、A* 路线规划、时间窗预约和停靠规则。三车分别去 6、2、3 号架。规则和 MPC 复用前两次实验原始日志，PPO 在本次新跑。每种控制器有三次常规运行和一次独立延误测试。汇总时重新读取所有日志，检查地图哈希、布货、起点、目标、调度类型、延误条件和 PPO 权重，再统一评分。

| 控制器 | 三次常规用时，秒 | 平均用时 ± 样本标准差，秒 | 路径误差均值 ± 样本标准差，毫米 | 2 号平均等待，秒 | 12 秒延误轮总用时，秒 |
| --- | --- | ---: | ---: | ---: | ---: |
| 规则 | 69.9 / 70.2 / 70.1 | 70.07 ± 0.15 | 5.43 ± 0.09 | 11.63 | 82.1 |
| MPC | 69.0 / 68.9 / 68.9 | 68.93 ± 0.06 | 3.75 ± 0.06 | 11.67 | 79.7 |
| PPO | 64.4 / 64.2 / 64.4 | 64.33 ± 0.12 | 1.08 ± 0.05 | 11.70 | 76.5 |

在该路口，PPO 平均用时比规则控制缩短 8.2%，比 MPC 缩短 6.7%。平均路径误差分别降低 80.1% 和 71.2%。三组等待时间接近，改善主要来自行驶与接近航点阶段。12 轮均三车到站，未记录车间和静态障碍物碰撞。三轮延误测试都在第 4 秒让 1 号车暂停 12 秒，2 号车再次停车，占用冲突区的实测间隔均为 2.1 秒。PPO 常规轮最小中心距为 1.767 米，延误轮为 1.397 米。

[评分脚本](tools/crossing.py) 从派发任务到三车完成停靠计时，不含加载和初始定位。沿 Gazebo 实际底盘轨迹，每距前一保留点至少 5 厘米时采样，计算点到本车获批路径各有限线段的最短距离。逐车取均方根，再对三车等权平均。PPO 三轮最大最终停靠误差为 6 毫米。路径误差与停靠误差是不同指标。三次重复只刻画这一种场景下的波动，不能推算全部仓库订单的吞吐量。

## 九货架封路盘点

[PPO 盘点回放](../../examples/v2/audit_t7ovwm64/run/replay.html) 与 [验收结果](../../examples/v2/audit_t7ovwm64/run/evaluation/metrics.json) 单独记录。1 号车前往 1 号货架时遇到临时封路，13 帧扫描确认后 0.1 仿真秒获得新路线。原路线穿过路障，重新规划的路线成功绕开。三车共用 132.2 仿真秒盘点 9 架，识别 1、2、5 号架有货，其余 6 架为空，零碰撞。该轮只检查 PPO 与其他模块的配合，不参与路口对照均值。

## PPO 带货配送首轮记录

[逐单动作回放](../../examples/v2/deliver_uwujhgnr/run/review.html) 提供每台车的抓取前检测图和动作时间点。[验收数据](../../examples/v2/deliver_uwujhgnr/run/evaluation/metrics.json) 判定本轮未通过。

在种子 42 和时间窗调度下，三车使用同一份 PPO 权重前进，MoveIt 负责抓放。盘点 9 架用时 103.3 仿真秒，三箱全部送达，含盘点共 331.0 仿真秒。1、2、3 号车分别从 1、2、5 号架送到 C、B、A 区，抬升 118、118、119 毫米，落点水平误差 7、1、3 毫米。车间碰撞为零，静态接触一次。根据相邻任务事件插值，首次接触告警约在第 281.4 秒，当时 3 号车在驶入 A 区，1、2 号车在收臂。全队累计计数无法确定发生接触的具体对象。本轮不纳入无碰撞通过样本。

## 强化学习如何参与

- [训练脚本](tools/train_ppo.py) 在向量化差速运动模型中随机生成起始距离、横向偏移和方向，随机化摩擦、速度增益、角速度增益和响应滞后。训练不读取路口测试日志，不需要人工控制标签。
- 观察包括三档归一化航点距离、目标方位误差、相对路径的横向偏移与航向偏差。线速度网络按距离调节，角速度网络左右对称。每个分支有 24 个隐藏单元。训练时从高斯策略采样，经 tanh 映射到 0.06 至 0.30 m/s 和 ±0.45 rad/s 范围内。
- 奖励鼓励接近航点和成功到达，惩罚耗时、偏离路线、角度偏差、转向幅度、到达时残余速度和跟踪失败。PPO 使用裁剪区间 0.8 至 1.2，GAE 参数 0.95，折扣 0.98。每次采集 512 个并行环境各 48 步，分成 2,048 条样本的小批次优化 4 遍。
- [训练记录](../../examples/v2/ppo/training/training.json) 包含固定种子 2026 的 150 次更新，共 3,686,400 步。按每 10 次更新的验证集平均回报选用第 120 次更新的 [策略权重](../warehouse_planning/models/segment_ppo.npz)。选中时累计训练 2,949,120 步，平均回报从 −3.63528 升至 8.06398。1,024 个验证路段全部到达。该验证集参与了选模，独立 Gazebo 测试结果见上表。
- [部署端](../warehouse_planning/warehouse_planning/ppo.py) 用 NumPy 对策略均值做确定性推理。[导出核验](../../examples/v2/ppo/inference.json) 逐个对照 4,096 个随机姿态下的 Torch 和部署输出，两个分量的最大绝对差均小于 0.000001。
- [导航节点](warehouse_simulation_v2/navigation.py) 只在前进跟踪阶段调用策略。转角过大时原地转向、最终对正、通行许可、激光停车和封路重规划沿用既有模块。PPO 不负责选车、调度或机械臂。PPO 带货配送首轮有一次静态接触，默认仍为规则跟踪。

## 运行与复现

在已有工作空间中直接启动图形演示。换成 `tracking:=mpc` 或 `tracking:=rule` 即可切换对照组。

```bash
source /opt/ros/humble/setup.bash
source ~/tiago-warehouse/install/setup.bash
export PYTHONNOUSERSITE=1
ros2 launch warehouse_simulation_v2 warehouse.launch.py mission:=crossing box_seed:=42 traffic:=timed tracking:=ppo
```

关闭上轮仿真后在同一终端运行无界面测试。脚本输出独立日志目录，三种控制器可依次测试。

```bash
cd ~/tiago-warehouse/src/warehouse_simulation_v2
python3 -Bs tools/trial.py crossing --seed 42 --tracking ppo
python3 -Bs tools/trial.py crossing --seed 42 --tracking ppo --leader-delay 12
python3 -Bs tools/trial.py audit --seed 42 --tracking ppo --roadblock audit
```

下列命令可直接用本机十二份原始记录生成另一份结果，不会覆盖原实验。每行依次给出规则、MPC、PPO 目录。

```bash
cd ~/tiago-warehouse/src/warehouse_simulation_v2
runs=~/warehouse_ws/evidence/v2
python3 -Bs tools/compare_ppo.py "$runs/ppo_review" \
  --training "$runs/ppo/training/training.json" \
  --group "$runs"/crossing_ps6383zk/2026-* "$runs"/crossing_u669q2lc/2026-* "$runs"/crossing_iq6rcgkm/2026-* \
  --group "$runs"/crossing_7uz2rr_h/2026-* "$runs"/crossing_ky9mla7p/2026-* "$runs"/crossing_qjegaiij/2026-* \
  --group "$runs"/crossing__i34u0fh/2026-* "$runs"/crossing_mjcf8npu/2026-* "$runs"/crossing_wjpnlc1g/2026-* \
  --delay "$runs"/crossing_yxa6zf_d/2026-* "$runs"/crossing_sx2negk7/2026-* "$runs"/crossing_bqij1i_n/2026-*
```

训练使用本机用户环境里的 PyTorch，ROS 运行时只需 NumPy。下列命令把重训结果放在新目录，保持已验证权重不变。校验器会核对新权重与部署版本的哈希，使用不同种子或库版本时可能不同。

```bash
cd ~/tiago-warehouse/src/warehouse_simulation_v2
out=$(mktemp -d ~/warehouse_ws/evidence/v2/retrain_XXXXXX)
env -u PYTHONNOUSERSITE python3 -B tools/train_ppo.py "$out" --seed 2026 --updates 150
env -u PYTHONNOUSERSITE python3 -B tools/verify_ppo.py "$out"
```
