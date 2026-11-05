#!/usr/bin/env python3

import time

import yaml
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration


class Op3WebotsBridge(Node):
    """Bridges op3_manager simulation topics <-> webots_ros2 ros2_control.

    op3_manager (simulation mode) publishes:
      /robotis_op3/<dxl>_position/command   (std_msgs/Float64)
    and subscribes:
      /robotis_op3/joint_states             (sensor_msgs/JointState, dxl names)

    webots_ros2 ros2_control provides:
      /position_controller/joint_trajectory (trajectory_msgs/JointTrajectory, webots names)
      /joint_states                         (sensor_msgs/JointState, webots names)
    """

    def __init__(self):
        super().__init__('op3_webots_bridge')

        self.declare_parameter('mapping_file', '')
        self.declare_parameter('robot_ns', '/robotis_op3')
        self.declare_parameter('command_topic', '/position_controller/joint_trajectory')
        self.declare_parameter('feedback_topic', '/joint_states')
        self.declare_parameter('rate', 62.0)

        mapping_file = self.get_parameter('mapping_file').value
        if mapping_file == '':
            raise RuntimeError('parameter "mapping_file" is required')

        with open(mapping_file, 'r') as f:
            data = yaml.safe_load(f)

        joint_mapping = data['joint_mapping']
        self.dxl_order = list(joint_mapping.keys())
        self.webots_of = {}   # dxl -> webots motor
        self.offset_of = {}   # dxl -> offset
        self.dxl_of = {}      # webots motor -> dxl
        for dxl, info in joint_mapping.items():
            webots = info['webots']
            self.webots_of[dxl] = webots
            self.offset_of[dxl] = float(info.get('offset', 0.0))
            self.dxl_of[webots] = dxl
        self.webots_order = [self.webots_of[d] for d in self.dxl_order]

        ns = self.get_parameter('robot_ns').value.rstrip('/')
        command_topic = self.get_parameter('command_topic').value
        feedback_topic = self.get_parameter('feedback_topic').value
        rate = float(self.get_parameter('rate').value)

        # last commanded position per dxl joint
        self.cmd = {dxl: 0.0 for dxl in self.dxl_order}
        self.cmd_seen = {dxl: False for dxl in self.dxl_order}
        self.dirty = False

        for dxl in self.dxl_order:
            self.create_subscription(
                Float64, f'{ns}/{dxl}_position/command',
                lambda msg, d=dxl: self.on_command(d, msg), 10)

        self.traj_pub = self.create_publisher(JointTrajectory, command_topic, 10)
        self.fb_pub = self.create_publisher(JointState, f'{ns}/joint_states', 10)
        self.create_subscription(JointState, feedback_topic, self.on_feedback, 10)

        # finite-difference velocity state
        self.prev_pos = {}
        self.prev_t = {}

        self.timer = self.create_timer(1.0 / rate, self.publish_trajectory)

        self.get_logger().info(
            f'bridge ready: {len(self.dxl_order)} joints, '
            f'cmd -> {command_topic}, fb <- {feedback_topic}')

    def on_command(self, dxl, msg):
        self.cmd[dxl] = msg.data + self.offset_of[dxl]
        self.cmd_seen[dxl] = True
        self.dirty = True

    def publish_trajectory(self):
        if not self.dirty:
            return
        self.dirty = False

        traj = JointTrajectory()
        traj.joint_names = list(self.webots_order)
        point = JointTrajectoryPoint()
        point.positions = [self.cmd[d] for d in self.dxl_order]
        point.time_from_start = Duration(sec=0, nanosec=16_000_000)
        traj.points = [point]
        # stamp 0 -> controller uses receive time (avoids wall/sim clock mismatch)
        self.traj_pub.publish(traj)

    def on_feedback(self, msg):
        now = time.monotonic()
        positions = {}
        velocities = {}
        for i, name in enumerate(msg.name):
            dxl = self.dxl_of.get(name)
            if dxl is None or i >= len(msg.position):
                continue
            pos = msg.position[i] - self.offset_of[dxl]
            positions[dxl] = pos

            vel = 0.0
            if dxl in self.prev_pos:
                dt = now - self.prev_t[dxl]
                if dt > 1e-6:
                    vel = (pos - self.prev_pos[dxl]) / dt
            velocities[dxl] = vel
            self.prev_pos[dxl] = pos
            self.prev_t[dxl] = now

        if not positions:
            return

        out = JointState()
        out.header.stamp = self.get_clock().now().to_msg()
        for dxl in self.dxl_order:
            if dxl not in positions:
                continue
            out.name.append(dxl)
            out.position.append(positions[dxl])
            out.velocity.append(velocities.get(dxl, 0.0))
            out.effort.append(0.0)
        self.fb_pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = Op3WebotsBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
