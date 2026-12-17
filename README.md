# TIAGo 多机器人智能仓储协同作业

三台 TIAGo 在 Gazebo 中盘点九个货架，按订单将纸箱送到 A、B、C 配送台。货物位置由随机种子决定，车队根据视觉盘点结果分配任务。系统用时间窗协调路口通行，支持规则、MPC 和 PPO 三种运动控制方式。

[观看演示，3 分 32 秒](docs/demo.mp4) · [运行与验收](src/warehouse_simulation_v2/RUNBOOK.md) · [路口预约实验](src/warehouse_simulation_v2/CROSSING.md) · [PPO 训练与评估](src/warehouse_simulation_v2/PPO.md)

![Gazebo 中的九货架仓库和三台机器人](docs/preview.jpg)

## 对照实验

种子 42 在 1、2、5 号架生成三箱。两组均按 5 号架到 A、2 号架到 B、1 号架到 C 配送，使用规则控制器。计时从盘点分工到最后一单验收，单位为仿真秒。下表是一次配对运行，速度比仅代表这一组条件。

| 方案 | 盘点 | 盘点后配送 | 总计 | 完成订单 |
| --- | ---: | ---: | ---: | ---: |
| [单车串行](examples/paired/single/metrics.json) | 400.1 | 704.1 | 1104.2 | 3/3 |
| [三车并行](examples/paired/fleet/metrics.json) | 123.3 | 241.6 | 364.9 | 3/3 |

三车用时减少 66.95%。夹爪闭合且满足几何条件后，仿真插件建立约束来模拟抓持，结果仅反映仿真表现。离线调度评估另见 [456 组库存组合](examples/v2/benchmark.json)，只估计行程时间。

## 环境与构建

测试环境为 Ubuntu 22.04、Python 3.10、ROS 2 Humble、Gazebo Classic 11、TIAGo 描述和仿真包、MoveIt 2。需要可用的图形渲染环境。使用新终端，在仓库根目录执行。首次配置系统时可用已初始化的 rosdep 安装声明的依赖。

```bash
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
# YOLO 视觉子进程使用用户环境。已安装时可以跳过。
python3 -m pip install --user torch ultralytics opencv-python
export PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1
MAKEFLAGS=-j2 colcon build --symlink-install --packages-up-to warehouse_simulation_v2 --parallel-workers 2
source install/setup.bash
colcon test --packages-select warehouse_planning warehouse_scheduler warehouse_perception warehouse_simulation_v2 --return-code-on-test-failure
colcon test-result --verbose
```

本仓库把两套工作空间的源码放在一起。使用默认的独立安装布局，避免使用 `--merge-install`。YOLO 检测器通过 course_warehouse 安装前缀定位 [纸箱检测权重](warehouse/training/warehouse_v1/weights/best.pt)。[PPO 策略](src/warehouse_planning/models/segment_ppo.npz) 使用 NumPy 推理。运行结构化订单无需下载语言模型。

## 启动和复现

在同一终端运行以下命令。若新开终端，请在仓库根目录重新加载 ROS 与 install/setup.bash，设置上面的环境变量。

```bash
# 只跑离线调度评估
python3 -Bs src/warehouse_simulation_v2/tools/benchmark.py

# 打开三车仿真。看到 MISSION_DONE 后检查 success 和交付记录，按 Ctrl+C 关闭
ros2 launch warehouse_simulation_v2 warehouse.launch.py mission:=deliver box_seed:=42 zones:=A,B,C tracking:=rule
```

关闭上一个场景后，依次运行下面两条命令。每次试验会在 evidence 中新建一个结果目录。无界面运行仍需可用的渲染环境。

```bash
python3 -Bs src/warehouse_simulation_v2/tools/trial.py deliver --seed 42 --robots 1 --sources shelf5,shelf2,shelf1 --tracking rule --out ./evidence
python3 -Bs src/warehouse_simulation_v2/tools/trial.py deliver --seed 42 --tracking rule --out ./evidence
```

中文派单可选。另行准备兼容 Qwen2.5-0.5B 的本地模型与分词器，在用户 Python 环境安装 Transformers（实验使用 4.46.3）与 PyTorch。默认模型目录为 `~/tiago_course_ws/models/qwen2.5-0.5b`，可用 `model:=绝对路径` 指定。中文入口与动态封路、任务移交、巡逻的命令见[运行指南](src/warehouse_simulation_v2/RUNBOOK.md)。历史指南中以 ~/warehouse_ws 开头的实验输出路径对应 trial.py 的默认输出位置，本文用 --out 单独指定。

## 源码和实验资料

- [任务执行与仿真](src/warehouse_simulation_v2) 组合 [视觉感知](src/warehouse_perception)、[调度](src/warehouse_scheduler) 和 [路径规划与控制](src/warehouse_planning)，复用 [第一版](src/warehouse_simulation) 的地图和操作接口。
- [底层包](src/course_base) 包含课程基础包 course_ugv 及 TIAGo、仓库和两个抓取插件。课程框架来自 [AI Unmanned Systems Course](https://gitee.com/kuangyucong/ai-unmanned-systems-course)，本地基础版本为 a5c3a9d，含后续项目改动。[课程许可](src/course_base/LICENSE) 随附。
- [实验样例](examples) 保留主要指标和文档链接到的离线回放，已缩短含机器名的路径。查看 HTML 回放时请在本地浏览器打开。早期试验包含失败样本，单车和三车最终对照见 examples/paired。
