"""Compatibility wrapper retaining the provided gazebo.launch entry name."""
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
from pathlib import Path

def generate_launch_description():
    path=Path(get_package_share_directory("pi12_biped_control"))/"launch/gazebo.launch.py"
    return LaunchDescription([IncludeLaunchDescription(PythonLaunchDescriptionSource(str(path)))])

