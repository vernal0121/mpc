import numpy as np
from pi12_biped_control.gait import GaitPlanner
from pi12_biped_control.types import RobotState
def test_contact_plan_alternates_without_flight():
    gait=GaitPlanner(.38,.12,.04);state=RobotState();state.foot_position[:]=[[0,-.1,0],[0,.1,0]]
    for _ in range(1300):gait.advance(.002,True,state,np.array([.04,0,0]))
    plan=gait.contact_plan(10,.02);assert np.all(plan.sum(axis=1)>=1);assert gait.steps>=4

