"""Automatic physical/kinematic parameter extraction from the provided URDF."""
from __future__ import annotations
from dataclasses import dataclass
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
import pinocchio as pin
import trimesh
from .math_utils import quat_to_rot
from .types import RobotState

@dataclass(frozen=True)
class RobotParameters:
    mass:float
    nominal_com:np.ndarray
    centroidal_inertia:np.ndarray
    joint_names:tuple[str,...]
    joint_lower:np.ndarray
    joint_upper:np.ndarray
    effort_limits:np.ndarray
    foot_half_length:float
    foot_half_width:float

class UrdfRobotModel:
    """Loads one free-flyer Pinocchio model and exposes simulator-neutral data."""
    def __init__(self,urdf_path:str|Path,nominal_q:np.ndarray|None=None):
        self.urdf_path=Path(urdf_path).resolve();self.package_root=self.urdf_path.parents[1]
        xml=ET.parse(self.urdf_path).getroot();joints=[j for j in xml.findall("joint") if j.get("type") in ("revolute","continuous","prismatic")]
        self.joint_names=tuple(j.get("name") for j in joints)
        if len(self.joint_names)!=12:raise ValueError(f"expected 12 actuated joints, got {len(self.joint_names)}")
        self.model=pin.buildModelFromUrdf(str(self.urdf_path),pin.JointModelFreeFlyer());self.data=self.model.createData();self.q_idx=[];self.v_idx=[]
        for name in self.joint_names:
            jid=self.model.getJointId(name);self.q_idx.append(self.model.joints[jid].idx_q);self.v_idx.append(self.model.joints[jid].idx_v)
        self.selection=np.zeros((12,self.model.nv))
        for row,index in enumerate(self.v_idx):self.selection[row,index]=1.
        self.foot_names=("r_sole","l_sole") if all(self.model.existFrame(n) for n in ("r_sole","l_sole")) else ("r_ankle_roll_link","l_ankle_roll_link")
        self.foot_ids=[self.model.getFrameId(n) for n in self.foot_names]
        q=pin.neutral(self.model)
        if nominal_q is not None:
            for i,index in enumerate(self.q_idx):q[index]=nominal_q[i]
        pin.centerOfMass(self.model,self.data,q);nominal_com=np.asarray(self.data.com[0]).copy();mass=float(pin.computeTotalMass(self.model))
        pin.ccrba(self.model,self.data,q,np.zeros(self.model.nv));inertia=np.asarray(self.data.Ig.inertia).copy()
        efforts=np.array([float(j.find("limit").get("effort","inf")) for j in joints])
        half_l,half_w=self._foot_dimensions(xml,"r_ankle_roll_link")
        self.parameters=RobotParameters(mass,nominal_com,inertia,self.joint_names,np.array([self.model.lowerPositionLimit[i] for i in self.q_idx]),np.array([self.model.upperPositionLimit[i] for i in self.q_idx]),efforts,half_l,half_w)

    def _resolve_mesh(self,filename:str)->Path:
        prefix="package://pi_12dof_release_v1/"
        if filename.startswith(prefix):return self.package_root/filename[len(prefix):]
        return (self.urdf_path.parent/filename).resolve()

    def _foot_dimensions(self,root,link_name):
        link=next(x for x in root.findall("link") if x.get("name")==link_name);geometry=link.find("collision/geometry") or link.find("visual/geometry")
        mesh=geometry.find("mesh") if geometry is not None else None
        if mesh is not None:
            model=trimesh.load_mesh(self._resolve_mesh(mesh.get("filename")),process=False);extent=np.asarray(model.bounds[1]-model.bounds[0]);scale=np.fromstring(mesh.get("scale","1 1 1"),sep=" ");extent*=scale
            return float(extent[0]/2),float(extent[1]/2)
        box=geometry.find("box") if geometry is not None else None
        if box is None:raise ValueError("cannot extract foot dimensions: no collision mesh/box")
        size=np.fromstring(box.get("size"),sep=" ");return float(size[0]/2),float(size[1]/2)

    def generalized(self,state:RobotState):
        q=pin.neutral(self.model);q[:3]=state.position;quat=np.asarray(state.quaternion_xyzw,dtype=float);quat/=max(np.linalg.norm(quat),1e-12);q[3:7]=quat
        for i,index in enumerate(self.q_idx):q[index]=state.joint_position[i]
        rotation=quat_to_rot(quat);v=np.zeros(self.model.nv);v[:3]=rotation.T@state.linear_velocity;v[3:6]=rotation.T@state.angular_velocity
        for i,index in enumerate(self.v_idx):v[index]=state.joint_velocity[i]
        return q,v

    def update(self,state:RobotState):
        q,v=self.generalized(state);pin.forwardKinematics(self.model,self.data,q,v,np.zeros(self.model.nv));pin.computeJointJacobians(self.model,self.data,q);pin.updateFramePlacements(self.model,self.data);pin.centerOfMass(self.model,self.data,q,v,np.zeros(self.model.nv));state.com_position=np.asarray(self.data.com[0]).copy();state.com_velocity=np.asarray(self.data.vcom[0]).copy()
        for foot,fid in enumerate(self.foot_ids):
            state.foot_position[foot]=np.asarray(self.data.oMf[fid].translation);state.foot_rotation[foot]=np.asarray(self.data.oMf[fid].rotation);j=pin.getFrameJacobian(self.model,self.data,fid,pin.ReferenceFrame.LOCAL_WORLD_ALIGNED);state.foot_velocity[foot]=j[:3]@v
        return q,v

    def dynamics(self,q,v):
        pin.computeAllTerms(self.model,self.data,q,v);upper=np.triu(np.asarray(self.data.M));return upper+np.triu(upper,1).T,np.asarray(self.data.nle).copy()

    def foot_jacobian_bias(self,foot):
        fid=self.foot_ids[foot];j=pin.getFrameJacobian(self.model,self.data,fid,pin.ReferenceFrame.LOCAL_WORLD_ALIGNED);a=pin.getFrameClassicalAcceleration(self.model,self.data,fid,pin.ReferenceFrame.LOCAL_WORLD_ALIGNED).vector;return np.asarray(j),np.asarray(a)

    def com_jacobian_bias(self,q,v):
        j=pin.jacobianCenterOfMass(self.model,self.data,q);pin.centerOfMass(self.model,self.data,q,v,np.zeros(self.model.nv));return np.asarray(j),np.asarray(self.data.acom[0]).copy()
