#!/usr/bin/env python3
"""Compile the PI12 URDF with MuJoCo and inject control actuators/sites.

The checked-in MJCF remains the reproducible model used by tests. This helper
is intended for regenerating a baseline after the source URDF changes.
"""
import argparse
from pathlib import Path
import tempfile
import xml.etree.ElementTree as ET


JOINT_TYPES = {"revolute", "continuous", "prismatic"}


def resolve_package_meshes(tree, urdf):
    package_root = urdf.resolve().parents[1]
    prefix = "package://pi_12dof_release_v1/"
    for mesh in tree.getroot().iter("mesh"):
        filename = mesh.get("filename", "")
        if filename.startswith(prefix):
            mesh.set("filename", str(package_root / filename[len(prefix):]))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--urdf", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    try:
        import mujoco
    except ImportError as error:
        raise SystemExit("install the MuJoCo Python bindings: python -m pip install mujoco") from error

    urdf_tree = ET.parse(args.urdf)
    resolve_package_meshes(urdf_tree, args.urdf)
    source_joints = [joint for joint in urdf_tree.getroot().findall("joint") if joint.get("type") in JOINT_TYPES]
    with tempfile.TemporaryDirectory() as directory:
        resolved = Path(directory) / "resolved.urdf"
        urdf_tree.write(resolved, encoding="utf-8", xml_declaration=True)
        model = mujoco.MjModel.from_xml_path(str(resolved))
        baseline = Path(directory) / "baseline.xml"
        mujoco.mj_saveLastXML(str(baseline), model)
        tree = ET.parse(baseline)

    root = tree.getroot()
    actuator = root.find("actuator")
    if actuator is None:
        actuator = ET.SubElement(root, "actuator")
    for joint in source_joints:
        limit = joint.find("limit")
        effort = float(limit.get("effort", "21"))
        ET.SubElement(actuator, "motor", name=joint.get("name"), joint=joint.get("name"),
                      gear="1", ctrllimited="true", ctrlrange=f"{-effort:g} {effort:g}")
    base = root.find(".//body[@name='base_link']")
    if base is not None:
        ET.SubElement(base, "site", name="imu", size="0.01")
    for side in ("r", "l"):
        foot = root.find(f".//body[@name='{side}_ankle_roll_link']")
        if foot is not None:
            ET.SubElement(foot, "site", name=f"{side}_sole", type="box", pos="-0.05145 0 -0.048",
                          size="0.08475 0.036 0.002")
    sensor = root.find("sensor")
    if sensor is None:
        sensor = ET.SubElement(root, "sensor")
    ET.SubElement(sensor, "framequat", name="orientation", objtype="site", objname="imu")
    ET.SubElement(sensor, "gyro", name="angular-velocity", site="imu")
    ET.SubElement(sensor, "accelerometer", name="linear-acceleration", site="imu")
    for side, label in (("r", "right"), ("l", "left")):
        ET.SubElement(sensor, "touch", name=f"{label}-foot-contact", site=f"{side}_sole")
    args.output.parent.mkdir(parents=True, exist_ok=True)
    tree.write(args.output, encoding="utf-8", xml_declaration=True)
    print(args.output)


if __name__ == "__main__":
    main()
