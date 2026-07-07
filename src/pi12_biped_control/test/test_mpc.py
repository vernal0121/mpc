import numpy as np,pytest
from types import SimpleNamespace
from pi12_biped_control.types import RobotState
def test_static_mpc_obeys_friction_and_zmp():
    pytest.importorskip("osqp");pytest.importorskip("scipy")
    from pi12_biped_control.srbd_mpc import SrbdMpc
    p=SimpleNamespace(mass=6.94,centroidal_inertia=np.diag([.035,.028,.018]),foot_half_length=.055,foot_half_width=.035);m=SrbdMpc(p,{});s=RobotState();s.com_position[:]=[0,0,.25];s.foot_position[:]=[[0,-.1,0],[0,.1,0]];r=m.solve(s,s.com_position.copy(),np.zeros(3),0,0,np.ones((10,2),bool));assert np.isfinite(r.wrenches).all();assert np.all(np.abs(r.wrenches[:,:2])<=m.mu*r.wrenches[:,2:3]+1e-5)


def test_friction_constraints_follow_foot_yaw():
    pytest.importorskip("osqp");pytest.importorskip("scipy")
    from pi12_biped_control.math_utils import yaw_rotation
    from pi12_biped_control.srbd_mpc import SrbdMpc
    p=SimpleNamespace(mass=6.94,centroidal_inertia=np.eye(3),foot_half_length=.055,foot_half_width=.035)
    m=SrbdMpc(p,{})
    rotations=np.array([yaw_rotation(np.pi/2),np.eye(3)])
    matrix,_,_=m.constraints(np.ones((10,2),bool),rotations)
    assert np.allclose(matrix.toarray()[0,:3],[0.,1.,-m.mu],atol=1e-12)
