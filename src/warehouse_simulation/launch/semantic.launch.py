"""Validate a Chinese instruction before starting the fleet simulation."""
import json
import os
from pathlib import Path
import subprocess
import sys

from ament_index_python.packages import get_package_prefix
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.logging import launch_config
from launch.substitutions import LaunchConfiguration


def prepare(context):
    instruction = LaunchConfiguration("instruction").perform(context)
    model = LaunchConfiguration("model").perform(context)
    course = Path(get_package_prefix("course_warehouse")).parents[1]
    prefix = Path(get_package_prefix("warehouse_simulation"))
    executable = prefix / "lib/warehouse_simulation/semantic_orders.py"
    # 语言模型依赖只在解析子进程加载，Gazebo 启动后释放推理显存。
    environment = os.environ.copy()
    environment.pop("PYTHONNOUSERSITE", None)
    paths = [str(course / "python"), environment.get("PYTHONPATH", "")]
    environment["PYTHONPATH"] = os.pathsep.join(path for path in paths if path)
    try:
        result = subprocess.run(
            [sys.executable, str(executable), "--model", model, "--", instruction],
            env=environment, capture_output=True, text=True, timeout=90)
    except subprocess.TimeoutExpired as exc:
        raise RuntimeError("Qwen 解析超过 90 秒，未启动车队") from exc
    if result.returncode:
        raise RuntimeError(result.stderr.strip() or "Qwen 指令解析失败")
    receipt = json.loads(result.stdout)
    receipt.update(instruction=instruction, backend="qwen")
    output = Path(launch_config.log_dir) / "semantic.json"
    output.write_text(json.dumps(receipt, indent=2, ensure_ascii=False), encoding="utf-8")
    finding = receipt["intent"] == "search"
    scenario = Path(__file__).with_name("patrol.launch.py" if finding else "fleet.launch.py")
    arguments = {"search": "true"} if finding else {"orders": receipt["orders"]}
    task = "视觉查找纸箱" if finding else receipt["orders"]
    return [
        LogInfo(msg=f"Qwen 已确认任务 {task}。解析记录 {output}"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(scenario)), launch_arguments=arguments.items()),
    ]


def generate_launch_description():
    course = Path(get_package_prefix("course_warehouse")).parents[1]
    return LaunchDescription([
        DeclareLaunchArgument("instruction", description="三条中文配送指令或一句纸箱查找指令"),
        DeclareLaunchArgument("model", default_value=str(course / "models/qwen2.5-0.5b")),
        DeclareLaunchArgument("box_seed", default_value="42"),
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("stock_shelf", default_value="shelf3",
                              description="视觉搜索实验中独立设置的货位"),
        DeclareLaunchArgument("route", default_value="shelf4,shelf3,shelf1",
                              description="视觉搜索候选货架顺序"),
        OpaqueFunction(function=prepare),
    ])
