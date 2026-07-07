"""ROS 2 adapter: state topics in, effort/MPC/WBC diagnostic topics out."""
from pathlib import Path
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from .controller_core import BipedController
from .diagnostics import diagnostic_values
from .math_utils import quat_to_rpy
from .types import ControlCommand,RobotState
from .urdf_model import UrdfRobotModel

class ControllerNode(Node):
    def __init__(self):
        super().__init__("pi12_controller");defaults={"control_rate":250.,"state_timeout":.1,"swing_time":.38,"double_support":.12,"swing_height":.04,"friction":.65,"fz_max":100.,"Q":[80.,80.,250.,100.,100.,30.,8.,8.,25.,4.,4.,2.],"R":.0002,"priority_force":10000.,"priority_com":1000.,"priority_attitude":200.,"priority_swing":100.,"priority_posture":2.,"joint_limit_horizon":.05,"safe_kp":6.,"safe_kd":1.5,"nominal_joint_positions":[-.25,0.,0.,.65,-.4,0.,-.25,0.,0.,.65,-.4,0.]}
        for key,value in defaults.items():self.declare_parameter(key,value)
        config={key:self.get_parameter(key).value for key in defaults};config["control_dt"]=1./config["control_rate"]
        share=Path(get_package_share_directory("pi_12dof_release_v1"));self.robot=UrdfRobotModel(share/"urdf/pi_12dof_release_v1.urdf",np.asarray(config["nominal_joint_positions"]));self.control=BipedController(self.robot,config);self.state=RobotState();self.command=ControlCommand();self.odom_ready=False;self.joints_ready=False;self.state_timeout=float(config["state_timeout"]);self.last_odom_time=None;self.last_joint_time=None
        self.create_subscription(Odometry,"/pi12/base_odom",self.odom,qos_profile_sensor_data);self.create_subscription(JointState,"/joint_states",self.joints,qos_profile_sensor_data);self.create_subscription(Twist,"/cmd_vel",self.cmd,10)
        self.effort=self.create_publisher(Float64MultiArray,"/effort_controller/commands",10);self.torques=self.create_publisher(Float64MultiArray,"/wbc_torques",10);self.targets=self.create_publisher(Float64MultiArray,"/mpc_targets",10);self.diagnostics=self.create_publisher(Float64MultiArray,"/pi12/diagnostics",10);self.create_timer(config["control_dt"],self.update)
        p=self.robot.parameters;self.get_logger().info(f"URDF extracted mass={p.mass:.4f}kg foot={2*p.foot_half_length:.3f}x{2*p.foot_half_width:.3f}m joints={p.joint_names}")
    def odom(self,msg):
        p=msg.pose.pose.position;q=msg.pose.pose.orientation;t=msg.twist.twist;self.state.position=np.array([p.x,p.y,p.z]);self.state.quaternion_xyzw=np.array([q.x,q.y,q.z,q.w]);self.state.rpy=quat_to_rpy(self.state.quaternion_xyzw);self.state.linear_velocity=np.array([t.linear.x,t.linear.y,t.linear.z]);self.state.angular_velocity=np.array([t.angular.x,t.angular.y,t.angular.z]);self.odom_ready=True;self.last_odom_time=self.get_clock().now()
    def joints(self,msg):
        positions=dict(zip(msg.name,msg.position));velocities=dict(zip(msg.name,msg.velocity))
        if not all(name in positions for name in self.robot.joint_names):return
        self.state.joint_position=np.array([positions[name] for name in self.robot.joint_names]);self.state.joint_velocity=np.array([velocities.get(name,0.) for name in self.robot.joint_names]);self.joints_ready=True;self.last_joint_time=self.get_clock().now()
    def cmd(self,msg):
        self.command.velocity=np.array([msg.linear.x,msg.linear.y,0.]);self.command.yaw_rate=msg.angular.z;self.command.walk=np.hypot(msg.linear.x,msg.linear.y)>0.005 or abs(msg.angular.z)>0.01
    def update(self):
        if not(self.odom_ready and self.joints_ready):return
        now=self.get_clock().now();stale=max((now-self.last_odom_time).nanoseconds,(now-self.last_joint_time).nanoseconds)*1e-9
        if stale>self.state_timeout:
            safe=self.control.wbc.safe_result(self.state,"stale_state").torques;self.effort.publish(Float64MultiArray(data=safe.tolist()));self.get_logger().error(f"state is stale by {stale:.3f}s; publishing safe damping torque",throttle_duration_sec=1.);return
        try:torque,mpc,d=self.control.step(self.state,self.command)
        except Exception as error:
            safe=self.control.wbc.safe_result(self.state,f"controller_exception:{type(error).__name__}").torques;message=Float64MultiArray(data=safe.tolist());self.effort.publish(message);self.torques.publish(message);self.get_logger().error(f"{error}; publishing safe damping torque",throttle_duration_sec=1.);return
        message=Float64MultiArray(data=torque.tolist());self.effort.publish(message);self.torques.publish(message);self.targets.publish(Float64MultiArray(data=mpc.target_states[0].tolist()))
        self.diagnostics.publish(Float64MultiArray(data=[float(x) for x in diagnostic_values(d)]))

def main(args=None):
    rclpy.init(args=args);node=ControllerNode()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:node.destroy_node();rclpy.shutdown()
