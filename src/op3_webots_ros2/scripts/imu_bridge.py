#!/usr/bin/env python3

import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_msgs.msg import Float64


class ImuBridge(Node):
    """Bridges Webots IMU (Ros2IMU plugin) -> OpenCR-compatible topics.

    Webots publishes:
      /webots/imu  (sensor_msgs/Imu, from Gyro + Accelerometer)

    Real OP3 bringup publishes (open_cr_module):
      /robotis/open_cr/imu   (sensor_msgs/Imu, frame_id body_link)
      /robotis/open_cr/yaw   (std_msgs/Float64, degrees 0..360)

    This node republishes the IMU and integrates gyro.z for yaw.
    """

    def __init__(self):
        super().__init__('op3_imu_bridge')

        self.declare_parameter('webots_imu_topic', '/webots/imu')
        self.declare_parameter('imu_topic', '/robotis/open_cr/imu')
        self.declare_parameter('yaw_topic', '/robotis/open_cr/yaw')
        self.declare_parameter('frame_id', 'body_link')

        webots_imu_topic = self.get_parameter('webots_imu_topic').value
        imu_topic = self.get_parameter('imu_topic').value
        yaw_topic = self.get_parameter('yaw_topic').value
        self.frame_id = self.get_parameter('frame_id').value

        self.yaw = 0.0
        self.last_stamp = None

        self.imu_pub = self.create_publisher(Imu, imu_topic, 10)
        self.yaw_pub = self.create_publisher(Float64, yaw_topic, 10)

        self.create_subscription(Imu, webots_imu_topic, self.on_imu, 10)

        self.get_logger().info(
            f'imu bridge: {webots_imu_topic} -> {imu_topic} + {yaw_topic}')

    def on_imu(self, msg):
        out = Imu()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = self.frame_id
        out.orientation = msg.orientation
        out.orientation_covariance = msg.orientation_covariance
        out.angular_velocity = msg.angular_velocity
        out.angular_velocity_covariance = msg.angular_velocity_covariance
        out.linear_acceleration = msg.linear_acceleration
        out.linear_acceleration_covariance = msg.linear_acceleration_covariance
        self.imu_pub.publish(out)

        # Integrate gyro.z for yaw (rad -> deg, wrap 0..360)
        if self.last_stamp is not None:
            dt = (msg.header.stamp.sec - self.last_stamp.sec) + \
                (msg.header.stamp.nanosec - self.last_stamp.nanosec) * 1e-9
            if 0.0 < dt < 1.0:
                self.yaw += math.degrees(msg.angular_velocity.z * dt)
        self.last_stamp = msg.header.stamp

        yaw_deg = math.fmod(self.yaw, 360.0)
        if yaw_deg < 0.0:
            yaw_deg += 360.0
        yaw_msg = Float64()
        yaw_msg.data = yaw_deg
        self.yaw_pub.publish(yaw_msg)


def main(args=None):
    rclpy.init(args=args)
    node = ImuBridge()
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
