from pathlib import Path

import numpy as np
import pytest


def test_nominal_wbc_satisfies_floating_base_dynamics():
    pytest.importorskip("pinocchio");pytest.importorskip("osqp")
    from pi12_biped_control.srbd_mpc import SrbdMpc
    from pi12_biped_control.types import RobotState
    from pi12_biped_control.urdf_model import UrdfRobotModel
    from pi12_biped_control.wbc import WholeBodyController

    root=Path(__file__).resolve().parents[3]
    nominal=np.array([-.25,0.,0.,.65,-.4,0.]*2)
    robot=UrdfRobotModel(root/"src/pi_12dof_release_v1/urdf/pi_12dof_release_v1.urdf",nominal)
    state=RobotState(position=np.array([0.,0.,.305]),joint_position=nominal.copy())
    robot.update(state)
    assert np.max(np.abs(state.foot_position[:,2]-.004))<.002
    mpc=SrbdMpc(robot.parameters,{}).solve(state,state.com_position.copy(),np.zeros(3),0.,0.,np.ones((10,2),bool))
    result=WholeBodyController(robot,{},nominal).solve(state,mpc,state.com_position.copy(),np.zeros(3),np.zeros(3),np.zeros(3),{})
    q,v=robot.generalized(state);mass,bias=robot.dynamics(q,v)
    contact=sum((robot.foot_jacobian_bias(i)[0].T@result.contact_wrenches[i] for i in range(2)),np.zeros(robot.model.nv))
    residual=mass@result.qdd+bias-robot.selection.T@result.torques-contact
    assert result.status in ("solved","solved inaccurate")
    assert np.max(np.abs(residual))<1e-4
    assert np.all(np.abs(result.torques)<=robot.parameters.effort_limits+1e-8)
