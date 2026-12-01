from pathlib import Path
import sys

from launch import LaunchDescription
from launch.actions import ExecuteProcess, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # A-LOAM 노드 세 개를 실행한다.
    slam_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare("3d_lidar_slam"),
                "launch",
                "mapping.launch.py",
            ])
        )
    )

    # 이 파일과 같은 custom 폴더의 위치 추정 노드를 실행한다.
    localization_path = Path(__file__).resolve().parent / "localization_node.py"

    localization_node = ExecuteProcess(
        cmd=[
            sys.executable,
            str(localization_path),
            "--ros-args",
            "-p",
            "use_sim_time:=true",
        ],
        output="screen",
    )

    return LaunchDescription([
        slam_launch,
        localization_node,
    ])