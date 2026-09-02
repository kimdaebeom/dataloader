"""ROS 2 MCAP player with folder selection inside its dashboard."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    share = Path(get_package_share_directory("dataloader"))
    return LaunchDescription(
        [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(share / "launch" / "player.launch.py")),
                launch_arguments={
                    "config": str(share / "config" / "ros2_mcap.yaml")
                }.items(),
            )
        ]
    )
