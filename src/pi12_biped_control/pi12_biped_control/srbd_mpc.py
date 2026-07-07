"""N=10, dt=0.02 s SRBD MPC with friction and foot-CoP/ZMP constraints."""
from time import perf_counter
import numpy as np
import osqp
from scipy import sparse
from .math_utils import quat_to_rot,skew
from .types import MpcResult,RobotState

class SrbdMpc:
    N=10;DT=.02
    def __init__(self,parameters,weights):
        self.p=parameters;self.mass=parameters.mass;self.inertia_body=np.asarray(parameters.centroidal_inertia);self.mu=float(weights.get("friction",.65));self.fz_max=float(weights.get("fz_max",100.));self.q=np.asarray(weights.get("Q",[80,80,250,100,100,30,8,8,25,4,4,2]),float);self.r=float(weights.get("R",2e-4));self.last=np.zeros(12*self.N);self.gravity=np.array([0.,0.,-9.81])
    def world_inertia_inv(self,state):
        rotation=quat_to_rot(state.quaternion_xyzw);return np.linalg.inv(rotation@self.inertia_body@rotation.T)
    def model(self,state):
        dt=self.DT;inertia_inv=self.world_inertia_inv(state);a=np.eye(12);a[:3,6:9]=np.eye(3)*dt;a[3:6,9:12]=np.eye(3)*dt;b=np.zeros((12,12))
        for foot in range(2):
            c=slice(6*foot,6*foot+6);moment=np.c_[skew(state.foot_position[foot]-state.com_position),np.eye(3)];b[:3,c.start:c.start+3]=np.eye(3)*.5*dt*dt/self.mass;b[6:9,c.start:c.start+3]=np.eye(3)*dt/self.mass;b[3:6,c]=.5*dt*dt*inertia_inv@moment;b[9:12,c]=dt*inertia_inv@moment
        affine=np.zeros(12);affine[:3]=.5*dt*dt*self.gravity;affine[6:9]=dt*self.gravity;return a,b,affine
    def prediction(self,a,b,c,x0):
        influence=np.zeros((12,12*self.N));offset=x0.copy();maps=[];offsets=[]
        for k in range(self.N):influence=a@influence;influence[:,12*k:12*(k+1)]+=b;offset=a@offset+c;maps.append(influence.copy());offsets.append(offset.copy())
        return np.concatenate(offsets),np.vstack(maps)
    def reference(self,state,target_position,target_velocity,yaw,yaw_rate):
        rows=[]
        for k in range(1,self.N+1):
            pos=np.asarray(target_position).copy();pos[:2]+=target_velocity[:2]*k*self.DT;rows.append(np.r_[pos,0.,0.,yaw+yaw_rate*k*self.DT,target_velocity,0.,0.,yaw_rate])
        return np.asarray(rows)
    def constraints(self,plan,foot_rotations=None):
        rows=[];lo=[];hi=[];size=12*self.N;hl=self.p.foot_half_length;hw=self.p.foot_half_width
        rotations=np.repeat(np.eye(3)[None,:,:],2,axis=0) if foot_rotations is None else np.asarray(foot_rotations)
        for k in range(self.N):
            for foot in range(2):
                base=12*k+6*foot
                rotation=rotations[foot]
                def add(local_force=None,local_moment=None,lower=-np.inf,upper=0.):
                    row=np.zeros(size)
                    if local_force is not None:row[base:base+3]=rotation@np.asarray(local_force)
                    if local_moment is not None:row[base+3:base+6]=rotation@np.asarray(local_moment)
                    rows.append(row);lo.append(lower);hi.append(upper)
                for axis in (0,1):
                    direction=np.zeros(3);direction[axis]=1.;direction[2]=-self.mu;add(local_force=direction)
                    direction=np.zeros(3);direction[axis]=-1.;direction[2]=-self.mu;add(local_force=direction)
                for axis,limit in ((0,hw),(1,hl),(2,.025)):
                    for sign in (-1.,1.):
                        moment=np.zeros(3);moment[axis]=sign;force=np.zeros(3);force[2]=-limit;add(force,moment)
                add(local_force=[0.,0.,1.],lower=2. if plan[k,foot] else 0.,upper=self.fz_max if plan[k,foot] else 0.)
        return sparse.csc_matrix(np.asarray(rows)),np.asarray(lo),np.asarray(hi)
    def solve(self,state,target_position,target_velocity,yaw,yaw_rate,contact_plan):
        begin=perf_counter();x0=np.r_[state.com_position,state.rpy,state.com_velocity,state.angular_velocity];a,b,c=self.model(state);offset,g=self.prediction(a,b,c,x0);targets=self.reference(state,target_position,target_velocity,yaw,yaw_rate);target=targets.reshape(-1);qbar=sparse.block_diag([sparse.diags(self.q)]*self.N,format="csc");G=sparse.csc_matrix(g);P=sparse.triu(2*(G.T@qbar@G+sparse.eye(12*self.N)*self.r)+sparse.eye(12*self.N)*1e-8,format="csc");q=2*np.asarray(G.T@qbar@(offset-target)).ravel();A,l,u=self.constraints(contact_plan,state.foot_rotation)
        try:
            solver=osqp.OSQP();solver.setup(P=P,q=q,A=A,l=l,u=u,verbose=False,eps_abs=2e-4,eps_rel=2e-4,max_iter=1500,polishing=False,warm_starting=True)
            if np.any(self.last):solver.warm_start(x=self.last)
            answer=solver.solve(raise_error=False);valid=answer.x is not None and answer.info.status_val in (1,2);solver_status=answer.info.status
        except Exception as error:valid=False;solver_status=f"exception:{type(error).__name__}"
        if valid:sequence=np.asarray(answer.x);status=solver_status
        else:
            sequence=np.zeros(12*self.N);status=f"fallback:{solver_status}"
            for k in range(self.N):
                active=np.flatnonzero(contact_plan[k])
                for foot in active:sequence[12*k+6*foot+2]=self.mass*9.81/max(len(active),1)
        self.last=sequence;w=sequence[:12].reshape(2,6);force=w[:,:3].sum(0);moment=sum((np.cross(state.foot_position[i]-state.com_position,w[i,:3])+w[i,3:] for i in range(2)),np.zeros(3));com_acc=force/self.mass+self.gravity;ang_acc=self.world_inertia_inv(state)@moment;origin=sum((np.cross(state.foot_position[i],w[i,:3])+w[i,3:] for i in range(2)),np.zeros(3));zmp=np.array([-origin[1]/max(force[2],1e-6),origin[0]/max(force[2],1e-6)]);states=(offset+g@sequence).reshape(self.N,12)
        return MpcResult(w,com_acc,ang_acc,states,targets,zmp,(perf_counter()-begin)*1000,status)
