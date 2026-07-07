"""Shared typed records; no ROS or simulator dependency is allowed here."""
from dataclasses import dataclass,field
import numpy as np

def z3():return np.zeros(3,dtype=float)

@dataclass
class RobotState:
    position:np.ndarray=field(default_factory=z3)
    quaternion_xyzw:np.ndarray=field(default_factory=lambda:np.array([0.,0.,0.,1.]))
    rpy:np.ndarray=field(default_factory=z3)
    linear_velocity:np.ndarray=field(default_factory=z3)
    angular_velocity:np.ndarray=field(default_factory=z3)
    joint_position:np.ndarray=field(default_factory=lambda:np.zeros(12))
    joint_velocity:np.ndarray=field(default_factory=lambda:np.zeros(12))
    com_position:np.ndarray=field(default_factory=z3)
    com_velocity:np.ndarray=field(default_factory=z3)
    foot_position:np.ndarray=field(default_factory=lambda:np.zeros((2,3)))
    foot_velocity:np.ndarray=field(default_factory=lambda:np.zeros((2,3)))
    foot_rotation:np.ndarray=field(default_factory=lambda:np.repeat(np.eye(3)[None,:,:],2,axis=0))
    contacts:np.ndarray=field(default_factory=lambda:np.ones(2,dtype=bool))
    contacts_measured:bool=False

@dataclass
class MpcResult:
    wrenches:np.ndarray
    desired_com_acceleration:np.ndarray
    desired_angular_acceleration:np.ndarray
    states:np.ndarray
    target_states:np.ndarray
    zmp:np.ndarray
    solve_ms:float
    status:str

@dataclass
class ControlCommand:
    velocity:np.ndarray=field(default_factory=z3)
    yaw_rate:float=0.0
    walk:bool=False
