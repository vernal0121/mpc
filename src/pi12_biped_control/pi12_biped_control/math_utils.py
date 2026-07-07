"""Minimal SO(3) operations used by the simulator-independent controller."""
import numpy as np
def skew(v):
    x,y,z=v;return np.array([[0.,-z,y],[z,0.,-x],[-y,x,0.]])
def quat_to_rot(q):
    x,y,z,w=np.asarray(q,dtype=float);q=np.array([x,y,z,w])/max(np.linalg.norm(q),1e-12);x,y,z,w=q
    return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],[2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],[2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])
def quat_to_rpy(q):
    r=quat_to_rot(q);return np.array([np.arctan2(r[2,1],r[2,2]),np.arctan2(-r[2,0],np.hypot(r[2,1],r[2,2])),np.arctan2(r[1,0],r[0,0])])
def yaw_rotation(yaw):
    c,s=np.cos(yaw),np.sin(yaw);return np.array([[c,-s,0.],[s,c,0.],[0.,0.,1.]])
