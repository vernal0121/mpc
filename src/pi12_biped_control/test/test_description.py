from pathlib import Path
import xml.etree.ElementTree as ET
from pi12_biped_control.gazebo_description import build
def test_source_description_has_twelve_joints_and_gazebo_injection():
    root=Path(__file__).resolve().parents[3];path=root/"src/pi_12dof_release_v1/urdf/pi_12dof_release_v1.urdf";robot=ET.parse(path).getroot();joints=[j for j in robot.findall("joint") if j.get("type")=="revolute"];assert len(joints)==12
    generated=ET.fromstring(build(path,root/"src/pi12_biped_control/config/ros2_controllers.yaml",[-.25,0,0,.65,-.4,0]*2));assert len(generated.findall("ros2_control/joint"))==12
    soles={joint.get("name"):joint.find("origin").get("xyz") for joint in robot.findall("joint") if joint.get("name") in ("r_sole_fixed_joint","l_sole_fixed_joint")};assert set(soles.values())=={"-0.05145 0 -0.048"}
