#!/usr/bin/env python3
"""Turns ONE gripper value into the 8 coupled joint targets of the parallelogram gripper.

  ros2 topic pub --once /gripper/command std_msgs/msg/Float64 "{data: 1.0}"   # open
  ros2 topic pub --once /gripper/command std_msgs/msg/Float64 "{data: 0.0}"   # closed

Multipliers (relative to gear1 angle theta) come from the gripper geometry:
  gear1 +1, gear2 -1, jaw1 -1, jaw2 +1, jaw1 bars +1, jaw2 bars -1
"""
import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from std_msgs.msg import Float64
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

MULT = {
    'gear1_joint': +1.0,
    'gear2_joint': -1.0,
    'jaw1_joint': -1.0,
    'jaw2_joint': +1.0,
    'jaw1link1_joint': +1.0,
    'jaw1link2_joint': +1.0,
    'jaw2link1_joint': -1.0,
    'jaw2link2_joint': -1.0,
}


class GripperCommand(Node):
    def __init__(self):
        super().__init__('gripper_command')
        # Must match g_open / g_closed in manipulator.urdf.xacro
        self.declare_parameter('open_angle', -0.52)
        self.declare_parameter('closed_angle', 0.98)
        self.declare_parameter('duration', 1.0)
        self.pub = self.create_publisher(
            JointTrajectory, '/gripper_controller/joint_trajectory', 10)
        self.create_subscription(Float64, '/gripper/command', self.cb, 10)
        self.get_logger().info('Send 0.0 (closed) .. 1.0 (open) to /gripper/command')

    def cb(self, msg):
        v = min(max(msg.data, 0.0), 1.0)
        o = self.get_parameter('open_angle').value
        c = self.get_parameter('closed_angle').value
        theta = c + (o - c) * v
        names = list(MULT.keys())
        pt = JointTrajectoryPoint()
        pt.positions = [MULT[n] * theta for n in names]
        pt.time_from_start = Duration(
            seconds=float(self.get_parameter('duration').value)).to_msg()
        traj = JointTrajectory()
        traj.joint_names = names
        traj.points = [pt]
        self.pub.publish(traj)


def main():
    rclpy.init()
    rclpy.spin(GripperCommand())
    rclpy.shutdown()


if __name__ == '__main__':
    main()
