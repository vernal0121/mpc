"""Gazebo Classic + effort ros2_control + shared PI12 controller + CSV logger."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,IncludeLaunchDescription,RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from pi12_biped_control.gazebo_description import build

def generate_launch_description():
    description=Path(get_package_share_directory("pi_12dof_release_v1"));control=Path(get_package_share_directory("pi12_biped_control"));gazebo=Path(get_package_share_directory("gazebo_ros"));nominal=[-.25,0.,0.,.65,-.4,0.,-.25,0.,0.,.65,-.4,0.]
    robot=build(description/"urdf/pi_12dof_release_v1.urdf",control/"config/ros2_controllers.yaml",nominal)
    simulator=IncludeLaunchDescription(PythonLaunchDescriptionSource(str(gazebo/"launch/gazebo.launch.py")),launch_arguments={"world":str(description/"worlds/flat.world"),"gui":LaunchConfiguration("gui")}.items());rsp=Node(package="robot_state_publisher",executable="robot_state_publisher",parameters=[{"robot_description":robot,"use_sim_time":True}],output="screen");spawn=Node(package="gazebo_ros",executable="spawn_entity.py",arguments=["-topic","robot_description","-entity","pi12","-z",LaunchConfiguration("spawn_height")],output="screen")
    jsb=Node(package="controller_manager",executable="spawner",arguments=["joint_state_broadcaster","--controller-manager","/controller_manager"],output="screen");effort=Node(package="controller_manager",executable="spawner",arguments=["effort_controller","--controller-manager","/controller_manager"],output="screen");node=Node(package="pi12_biped_control",executable="controller",parameters=[str(control/"config/control.yaml")],output="screen");logger=Node(package="pi12_biped_control",executable="csv_logger",parameters=[{"use_sim_time":True,"output_dir":LaunchConfiguration("output_dir")}],output="screen")
    start_jsb=RegisterEventHandler(OnProcessExit(target_action=spawn,on_exit=[jsb]));start_effort=RegisterEventHandler(OnProcessExit(target_action=jsb,on_exit=[effort]));start_control=RegisterEventHandler(OnProcessExit(target_action=effort,on_exit=[node,logger]))
    return LaunchDescription([DeclareLaunchArgument("gui",default_value="true",description="Start the Gazebo client"),DeclareLaunchArgument("spawn_height",default_value="0.305",description="Initial base height in metres"),DeclareLaunchArgument("output_dir",default_value="results/gazebo",description="CSV output directory"),simulator,rsp,spawn,start_jsb,start_effort,start_control])
