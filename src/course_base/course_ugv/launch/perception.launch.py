"""Lab 10：可选仿真 + YOLOv8 检测节点。
另开终端用 rqt_image_view 看 /detections_image 验证检测效果。
"""
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable
from launch.substitutions import PathJoinSubstitution, LaunchConfiguration
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch_ros.parameter_descriptions import ParameterValue
import sys
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    model_arg = DeclareLaunchArgument(
        'model', default_value='yolov8n.pt',
        description='YOLOv8 模型权重，如 yolov8n.pt / yolov8s.pt')
    return LaunchDescription([
        model_arg,
        DeclareLaunchArgument('conf', default_value='0.5'),
        DeclareLaunchArgument('image_topic', default_value='/camera/image_raw'),
        DeclareLaunchArgument('use_sim', default_value='True'),
        DeclareLaunchArgument('use_sim_time', default_value='False'),
        DeclareLaunchArgument('device', default_value='cpu'),
        DeclareLaunchArgument('python_executable', default_value=sys.executable),
        SetEnvironmentVariable('TURTLEBOT3_MODEL', 'waffle_pi'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                [FindPackageShare('turtlebot3_gazebo'),
                 '/launch/turtlebot3_world.launch.py']),
            condition=IfCondition(LaunchConfiguration('use_sim'))),
        Node(
            package='course_ugv', executable='perception', name='perception',
            prefix=[LaunchConfiguration('python_executable')],
            parameters=[{'model': LaunchConfiguration('model'),
                          'image_topic': LaunchConfiguration('image_topic'),
                          'conf': ParameterValue(LaunchConfiguration('conf'), value_type=float),
                          'device': LaunchConfiguration('device'),
                          'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}],
            output='screen'),
    ])
