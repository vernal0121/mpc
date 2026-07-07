"""Record the three required topics and controller diagnostics into CSV files."""
from pathlib import Path
import csv
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from .diagnostics import DIAGNOSTIC_FIELDS

class CsvLogger(Node):
    def __init__(self):
        super().__init__("pi12_csv_logger");self.declare_parameter("output_dir","results/gazebo");root=Path(self.get_parameter("output_dir").value);root.mkdir(parents=True,exist_ok=True);self.files=[]
        names=["r_hip_pitch_joint","r_hip_roll_joint","r_thigh_joint","r_calf_joint","r_ankle_pitch_joint","r_ankle_roll_joint","l_hip_pitch_joint","l_hip_roll_joint","l_thigh_joint","l_calf_joint","l_ankle_pitch_joint","l_ankle_roll_joint"]
        self.names=names
        self.joint_writer=self.writer(root/"joint_states.csv",["time",*["q_"+n for n in names],*["dq_"+n for n in names]]);self.target_writer=self.writer(root/"mpc_targets.csv",["time","x","y","z","roll","pitch","yaw","vx","vy","vz","wx","wy","wz"]);self.torque_writer=self.writer(root/"wbc_torques.csv",["time",*names]);self.diag_writer=self.writer(root/"diagnostics.csv",["time",*DIAGNOSTIC_FIELDS])
        self.create_subscription(JointState,"/joint_states",self.on_joint,10);self.create_subscription(Float64MultiArray,"/mpc_targets",lambda m:self.write(self.target_writer,m.data),10);self.create_subscription(Float64MultiArray,"/wbc_torques",lambda m:self.write(self.torque_writer,m.data),10);self.create_subscription(Float64MultiArray,"/pi12/diagnostics",lambda m:self.write(self.diag_writer,m.data),10)
    def writer(self,path,header):
        stream=path.open("w",newline="",buffering=1);self.files.append(stream);writer=csv.writer(stream);writer.writerow(header);return writer
    def stamp(self):return self.get_clock().now().nanoseconds*1e-9
    def write(self,writer,data):writer.writerow([self.stamp(),*data])
    def on_joint(self,msg):
        p=dict(zip(msg.name,msg.position));v=dict(zip(msg.name,msg.velocity));names=self.names
        if all(n in p for n in names):self.joint_writer.writerow([self.stamp(),*[p[n] for n in names],*[v.get(n,0.) for n in names]])
    def destroy_node(self):
        for stream in self.files:stream.close()
        return super().destroy_node()
def main(args=None):
    rclpy.init(args=args);node=CsvLogger()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:node.destroy_node();rclpy.shutdown()
