"""Simulator-independent Python controller core used by ROS/Gazebo."""
import numpy as np
from .gait import GaitPlanner
from .math_utils import yaw_rotation
from .srbd_mpc import SrbdMpc
from .wbc import WholeBodyController

class BipedController:
    def __init__(self,robot,config):
        self.robot=robot;self.control_dt=float(config.get("control_dt",.004));self.mpc_stride=max(1,round(SrbdMpc.DT/self.control_dt));self.gait=GaitPlanner(float(config.get("swing_time",.38)),float(config.get("double_support",.12)),float(config.get("swing_height",.04)));self.mpc=SrbdMpc(robot.parameters,config);self.wbc=WholeBodyController(robot,config,np.asarray(config["nominal_joint_positions"]));self.tick=0;self.last_mpc=None;self.com_target=None;self.yaw_target=None
    def step(self,state,command):
        self.robot.update(state)
        if self.com_target is None:self.com_target=state.com_position.copy();self.yaw_target=float(state.rpy[2])
        velocity=yaw_rotation(state.rpy[2])@command.velocity;self.gait.advance(self.control_dt,command.walk,state,velocity);planned_contacts=self.gait.contacts()
        if not state.contacts_measured:state.contacts=planned_contacts
        if command.walk:self.com_target[:2]+=velocity[:2]*self.control_dt;self.yaw_target+=command.yaw_rate*self.control_dt
        if self.last_mpc is None or self.tick%self.mpc_stride==0:self.last_mpc=self.mpc.solve(state,self.com_target,velocity,self.yaw_target,command.yaw_rate,self.gait.contact_plan(SrbdMpc.N,SrbdMpc.DT))
        attitude=np.array([0.,0.,self.yaw_target]);angular_velocity=np.array([0.,0.,command.yaw_rate]);
        try:wbc=self.wbc.solve(state,self.last_mpc,self.com_target,velocity,attitude,angular_velocity,self.gait.swing_target())
        except Exception as error:wbc=self.wbc.safe_result(state,f"exception:{type(error).__name__}")
        self.tick+=1
        active=np.flatnonzero(state.contacts);hl=self.robot.parameters.foot_half_length;hw=self.robot.parameters.foot_half_width;corners=[]
        for foot in active:
            local=np.array([[x,y,0.] for x in (-hl,hl) for y in (-hw,hw)]);corners.extend(state.foot_position[foot]+local@state.foot_rotation[foot].T)
        corners=np.asarray(corners);bounds=np.array([corners[:,0].min(),corners[:,0].max(),corners[:,1].min(),corners[:,1].max()]) if len(corners) else np.full(4,np.nan)
        force=wbc.contact_wrenches[:,:3].sum(0);origin=sum((np.cross(state.foot_position[i],wbc.contact_wrenches[i,:3])+wbc.contact_wrenches[i,3:] for i in range(2)),np.zeros(3));zmp=np.array([-origin[1]/force[2],origin[0]/force[2]]) if force[2]>1e-6 else np.full(2,np.nan)
        diagnostics={"zmp":zmp,"mpc_zmp":self.last_mpc.zmp,"support":bounds,"com":state.com_position.copy(),"com_target":self.com_target.copy(),"contacts":state.contacts.copy(),"planned_contacts":planned_contacts,"wrenches":wbc.contact_wrenches.copy(),"mpc_ms":self.last_mpc.solve_ms,"wbc_ms":wbc.solve_ms,"mpc_ok":not self.last_mpc.status.startswith("fallback"),"wbc_ok":not wbc.status.startswith("fallback"),"steps":self.gait.steps}
        return wbc.torques,self.last_mpc,diagnostics
