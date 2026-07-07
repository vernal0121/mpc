"""Small alternating gait schedule used to exercise MPC/WBC in both simulators."""
import numpy as np

class GaitPlanner:
    def __init__(self,swing_time=.38,double_support=.12,swing_height=.04):
        self.swing_time=swing_time;self.ds=double_support;self.height=swing_height;self.phase=0;self.elapsed=0.;self.steps=0;self.start=np.zeros((2,3));self.goal=np.zeros((2,3))
    def contacts(self,phase=None):
        phase=self.phase if phase is None else phase
        return np.array([phase!=1,phase!=3],dtype=bool)
    def advance(self,dt,walk,state,velocity_world):
        if not walk and self.phase in (0,2):self.elapsed=0.;return
        self.elapsed+=dt;duration=self.swing_time if self.phase in (1,3) else self.ds
        if self.elapsed>=duration:
            previous=self.phase;self.elapsed-=duration;self.phase=(self.phase+1)%4
            if previous in (1,3):self.steps+=1
            if self.phase in (1,3):
                foot=0 if self.phase==1 else 1;self.start[foot]=state.foot_position[foot];self.goal[foot]=state.foot_position[foot]+np.clip(velocity_world*self.swing_time,-.09,.09);self.goal[foot,2]=0.
    def contact_plan(self,n,dt):
        phase=self.phase;elapsed=self.elapsed;plan=[]
        for _ in range(n):
            remaining=dt
            while remaining>1e-12:
                duration=self.swing_time if phase in (1,3) else self.ds;chunk=min(remaining,duration-elapsed);remaining-=chunk;elapsed+=chunk
                if elapsed>=duration-1e-12:elapsed=0.;phase=(phase+1)%4
            plan.append(self.contacts(phase))
        return np.asarray(plan)
    def swing_target(self):
        if self.phase not in (1,3):return {}
        foot=0 if self.phase==1 else 1;s=np.clip(self.elapsed/self.swing_time,0.,1.);d=self.goal[foot]-self.start[foot]
        blend=10*s**3-15*s**4+6*s**5;bd=(30*s**2-60*s**3+30*s**4)/self.swing_time;bdd=(60*s-180*s**2+120*s**3)/self.swing_time**2
        p=self.start[foot]+blend*d;v=bd*d;a=bdd*d;p[2]+=4*self.height*s*(1-s);v[2]+=4*self.height*(1-2*s)/self.swing_time;a[2]-=8*self.height/self.swing_time**2
        return {foot:(p,v,a)}

