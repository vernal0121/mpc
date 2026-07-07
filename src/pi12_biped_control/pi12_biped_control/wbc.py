"""Weighted hierarchical floating-base whole-body inverse-dynamics QP.

Priority is encoded by separated quadratic scales: contact wrench tracking
above CoM tracking, base attitude, swing foot, then joint-limit/posture terms.
Rigid contact acceleration and full floating-base dynamics remain hard equalities.
"""
from dataclasses import dataclass
from time import perf_counter
import numpy as np
import osqp
from scipy import sparse
from .math_utils import quat_to_rot

@dataclass
class WbcResult:
    torques:np.ndarray
    contact_wrenches:np.ndarray
    qdd:np.ndarray
    solve_ms:float
    status:str

class WholeBodyController:
    def __init__(self,robot,config,nominal_q):
        self.robot=robot;self.nv=robot.model.nv;self.n=self.nv+12+12;self.nominal=np.asarray(nominal_q);self.mu=float(config.get("friction",.65));self.fz_max=float(config.get("fz_max",100.));self.limit_dt=float(config.get("joint_limit_horizon",.05));self.last=np.zeros(self.n)
        self.safe_kp=float(config.get("safe_kp",6.));self.safe_kd=float(config.get("safe_kd",1.5))
        self.weights={"force":float(config.get("priority_force",1e4)),"com":float(config.get("priority_com",1e3)),"attitude":float(config.get("priority_attitude",2e2)),"swing":float(config.get("priority_swing",1e2)),"posture":float(config.get("priority_posture",2.))}
    @staticmethod
    def add_task(h,g,a,b,weight):
        h+=weight*(a.T@a);g-=weight*(a.T@b)
    def safe_result(self,state,status):
        torque=self.safe_kp*(self.nominal-state.joint_position)-self.safe_kd*state.joint_velocity
        torque=np.clip(torque,-self.robot.parameters.effort_limits,self.robot.parameters.effort_limits)
        return WbcResult(torque,np.zeros((2,6)),np.zeros(self.nv),0.,f"fallback:{status}")
    def solve(self,state,mpc,com_target,velocity_target,attitude_target,angular_velocity_target,swing_targets):
        begin=perf_counter();q,v=self.robot.update(state);mass,bias=self.robot.dynamics(q,v);h=np.eye(self.n)*1e-7;g=np.zeros(self.n)
        # P1: MPC foot-wrench tracking. Contact kinematics is also a hard constraint below.
        selector=np.zeros((12,self.n));selector[:,self.nv:self.nv+12]=np.eye(12);self.add_task(h,g,selector,mpc.wrenches.reshape(-1),self.weights["force"])
        # P2: CoM acceleration tracking with position/velocity feedback.
        jcom,acom_bias=self.robot.com_jacobian_bias(q,v);task=np.zeros((3,self.n));task[:,:self.nv]=jcom;desired=mpc.desired_com_acceleration+80*(com_target-state.com_position)+16*(velocity_target-state.com_velocity)-acom_bias;self.add_task(h,g,task,desired,self.weights["com"])
        # P3: roll/pitch/yaw stabilization plus MPC angular acceleration.
        task=np.zeros((3,self.n));task[:,3:6]=np.eye(3);rotation=quat_to_rot(state.quaternion_xyzw);error=np.asarray(attitude_target)-state.rpy;error[2]=(error[2]+np.pi)%(2*np.pi)-np.pi;desired_world=mpc.desired_angular_acceleration+100*error+14*(np.asarray(angular_velocity_target)-state.angular_velocity);self.add_task(h,g,task,rotation.T@desired_world,self.weights["attitude"])
        # Swing-foot tracking is kept below body attitude but above posture.
        for foot,(position,velocity,acceleration) in swing_targets.items():
            jac,bias_acc=self.robot.foot_jacobian_bias(foot);task=np.zeros((3,self.n));task[:,:self.nv]=jac[:3];desired=acceleration+180*(position-state.foot_position[foot])+24*(velocity-state.foot_velocity[foot])-bias_acc[:3];self.add_task(h,g,task,desired,self.weights["swing"])
        # P4: posture regularization; joint limits are hard variable bounds.
        task=np.zeros((12,self.n));task[:,:self.nv]=self.robot.selection;desired=35*(self.nominal-state.joint_position)-3*state.joint_velocity;self.add_task(h,g,task,desired,self.weights["posture"]);h[-12:,-12:]+=np.eye(12)*1e-3
        rows=[];lower=[];upper=[]
        # Full floating-base dynamics M qdd + h = S' tau + Jc' wrench.
        dynamics=np.zeros((self.nv,self.n));dynamics[:,:self.nv]=mass;dynamics[:,-12:]=-self.robot.selection.T
        for foot in range(2):jac,_=self.robot.foot_jacobian_bias(foot);dynamics[:,self.nv+6*foot:self.nv+6*(foot+1)]=-jac.T
        rows.extend(dynamics);lower.extend(-bias);upper.extend(-bias)
        # Six-dimensional no-slip acceleration for every planned support foot.
        for foot in range(2):
            jac,acc_bias=self.robot.foot_jacobian_bias(foot);row=np.zeros((6,self.n));row[:,:self.nv]=jac
            if state.contacts[foot]:rows.extend(row);rhs=-acc_bias-25*(jac@v);lower.extend(rhs);upper.extend(rhs)
        # Friction pyramid and extracted foot support rectangle.
        hl=self.robot.parameters.foot_half_length;hw=self.robot.parameters.foot_half_width
        for foot in range(2):
            base=self.nv+6*foot;rotation=state.foot_rotation[foot]
            specs=[]
            for axis in (0,1):
                for sign in (-1.,1.):force=np.zeros(3);force[axis]=sign;force[2]=-self.mu;specs.append((force,np.zeros(3)))
            for axis,limit in ((0,hw),(1,hl),(2,.025)):
                for sign in (-1.,1.):force=np.zeros(3);force[2]=-limit;moment=np.zeros(3);moment[axis]=sign;specs.append((force,moment))
            for force,moment in specs:
                row=np.zeros(self.n);row[base:base+3]=rotation@force;row[base+3:base+6]=rotation@moment;rows.append(row);lower.append(-np.inf);upper.append(0.)
            row=np.zeros(self.n);row[base:base+3]=rotation@np.array([0.,0.,1.]);rows.append(row);lower.append(2. if state.contacts[foot] else 0.);upper.append(self.fz_max if state.contacts[foot] else 0.)
        A=sparse.csc_matrix(np.asarray(rows));lo=np.asarray(lower);hi=np.asarray(upper)
        # Bounds include one-step-ahead joint limits and URDF effort limits.
        lb=np.full(self.n,-np.inf);ub=np.full(self.n,np.inf);dt=self.limit_dt;lb[self.robot.v_idx]=np.clip(2*(self.robot.parameters.joint_lower-state.joint_position-dt*state.joint_velocity)/dt**2,-250,250);ub[self.robot.v_idx]=np.clip(2*(self.robot.parameters.joint_upper-state.joint_position-dt*state.joint_velocity)/dt**2,-250,250);lb[-12:]=-self.robot.parameters.effort_limits;ub[-12:]=self.robot.parameters.effort_limits
        for foot in range(2):
            if not state.contacts[foot]:lb[self.nv+6*foot:self.nv+6*(foot+1)]=ub[self.nv+6*foot:self.nv+6*(foot+1)]=0.
        A=sparse.vstack([A,sparse.eye(self.n)],format="csc");lo=np.r_[lo,lb];hi=np.r_[hi,ub];solver=osqp.OSQP();solver.setup(P=sparse.csc_matrix(np.triu(h)),q=g,A=A,l=lo,u=hi,verbose=False,eps_abs=1e-5,eps_rel=1e-5,max_iter=1200,polishing=False,warm_starting=True)
        if np.any(self.last):solver.warm_start(x=self.last)
        answer=solver.solve(raise_error=False)
        if answer.x is None or answer.info.status_val not in (1,2):return self.safe_result(state,answer.info.status)
        self.last=np.asarray(answer.x);return WbcResult(self.last[-12:].copy(),self.last[self.nv:self.nv+12].reshape(2,6).copy(),self.last[:self.nv].copy(),(perf_counter()-begin)*1000,answer.info.status)
