from launch import LaunchDescription
from launch_ros.actions import Node
# 封装终端指令相关类--------------
# from launch.actions import ExecuteProcess
# from launch.substitutions import FindExecutable
# 参数声明与获取-----------------
# from launch.actions import DeclareLaunchArgument
# from launch.substitutions import LaunchConfiguration
# 文件包含相关-------------------
# from launch.actions import IncludeLaunchDescription
# from launch.launch_description_sources import PythonLaunchDescriptionSource
# 分组相关----------------------
# from launch_ros.actions import PushRosNamespace
# from launch.actions import GroupAction
# 事件相关----------------------
# from launch.event_handlers import OnProcessStart, OnProcessExit
# from launch.actions import ExecuteProcess, RegisterEventHandler,LogInfo
# 获取功能包下share目录路径-------
from ament_index_python.packages import get_package_share_directory

import os

def generate_launch_description():
    
    current_pkg = get_package_share_directory("tank_bringup")
    return LaunchDescription([
        Node(
            package="tank_control",
            executable="tank_control",
            parameters=[
                os.path.join(current_pkg,"params","tank_control.yaml")
            ]
        ),
        Node(
            package="video_stream_publisher",
            executable="video_stream_publisher",
            parameters=[
                os.path.join(current_pkg,"params","video_stream_publisher.yaml")
            ]
        ),
        Node(
            package="computer_vision",
            executable="computer_vision",
            parameters=[
                os.path.join(current_pkg,"params","computer_vision.yaml")
            ]
        ),
        Node(
            package="control_logic",
            executable="control_logic",
            parameters=[
                os.path.join(current_pkg,"params","control_logic.yaml")

            ]
        )
    ])