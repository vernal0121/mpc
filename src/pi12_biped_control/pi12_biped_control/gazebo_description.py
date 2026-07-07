"""Create a Gazebo-only robot_description without changing the clean URDF."""
from pathlib import Path
import xml.etree.ElementTree as ET

def text(parent,name,value,attributes=None):
    node=ET.SubElement(parent,name,attributes or {});node.text=str(value);return node
def build(urdf,controllers,nominal):
    root=ET.parse(urdf).getroot();joints=[j for j in root.findall("joint") if j.get("type") in ("revolute","continuous","prismatic")];control=ET.SubElement(root,"ros2_control",{"name":"PI12Gazebo","type":"system"});hardware=ET.SubElement(control,"hardware");text(hardware,"plugin","gazebo_ros2_control/GazeboSystem")
    for source,initial in zip(joints,nominal):
        joint=ET.SubElement(control,"joint",{"name":source.get("name")});command=ET.SubElement(joint,"command_interface",{"name":"effort"});text(command,"param",source.find("limit").get("effort"),{"name":"min"}).text="-"+source.find("limit").get("effort");text(command,"param",source.find("limit").get("effort"),{"name":"max"});position=ET.SubElement(joint,"state_interface",{"name":"position"});text(position,"param",initial,{"name":"initial_value"});ET.SubElement(joint,"state_interface",{"name":"velocity"});ET.SubElement(joint,"state_interface",{"name":"effort"})
    gazebo=ET.SubElement(root,"gazebo");plugin=ET.SubElement(gazebo,"plugin",{"name":"gazebo_ros2_control","filename":"libgazebo_ros2_control.so"});text(plugin,"parameters",Path(controllers).as_posix());text(plugin,"robot_param","robot_description");text(plugin,"robot_param_node","robot_state_publisher")
    base=ET.SubElement(root,"gazebo",{"reference":"base_link"});p3d=ET.SubElement(base,"plugin",{"name":"base_odometry","filename":"libgazebo_ros_p3d.so"});ros=ET.SubElement(p3d,"ros");text(ros,"remapping","odom:=/pi12/base_odom");text(p3d,"body_name","base_link");text(p3d,"frame_name","world");text(p3d,"update_rate","500")
    return ET.tostring(root,encoding="unicode")

