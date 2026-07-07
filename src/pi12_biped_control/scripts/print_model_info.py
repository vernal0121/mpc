#!/usr/bin/env python3
"""Print every parameter automatically extracted from a PI12 URDF."""
import argparse,json
import numpy as np
from pi12_biped_control.urdf_model import UrdfRobotModel
parser=argparse.ArgumentParser();parser.add_argument("--urdf",required=True);args=parser.parse_args();model=UrdfRobotModel(args.urdf);p=model.parameters
print(json.dumps({"mass":p.mass,"nominal_com":p.nominal_com.tolist(),"centroidal_inertia":p.centroidal_inertia.tolist(),"joint_names":p.joint_names,"joint_lower":p.joint_lower.tolist(),"joint_upper":p.joint_upper.tolist(),"effort_limits":p.effort_limits.tolist(),"foot_size":[2*p.foot_half_length,2*p.foot_half_width]},indent=2))

