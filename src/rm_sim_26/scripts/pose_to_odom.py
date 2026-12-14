#!/usr/bin/env python3
"""把 Gazebo 的仿真位姿桥接成 ROS 里程计.

订阅 /model/<robot>/pose (Gazebo 世界系真实位姿), 发布:
  - /odom            (nav_msgs/Odometry)
  - TF: odom -> base_link

仿真本身不发布 odom, SLAM/Nav2 需要 odom->base_link 的连续变换才能工作。
用仿真真值位姿做里程计是仿真里验证导航算法的标准做法。
"""

import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist, TwistWithCovariance
from nav_msgs.msg import Odometry
from rclpy.node import Node
from tf2_ros import TransformBroadcaster


class PoseToOdom(Node):
    def __init__(self):
        super().__init__("pose_to_odom")
        self.declare_parameter("robot_name", "sentry_bot")
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("base_frame", "base_link")
        robot = self.get_parameter("robot_name").value
        self.odom_frame = self.get_parameter("odom_frame").value
        self.base_frame = self.get_parameter("base_frame").value

        self.pose_topic = f"/model/{robot}/pose"
        self.sub = self.create_subscription(
            PoseStamped, self.pose_topic, self.on_pose, 10
        )
        self.odom_pub = self.create_publisher(Odometry, "/odom", 10)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.get_logger().info(f"订阅 {self.pose_topic} -> /odom + TF {self.odom_frame}->{self.base_frame}")

    def on_pose(self, msg):
        p = msg.pose.position
        q = msg.pose.orientation
        stamp = msg.header.stamp if msg.header.stamp else self.get_clock().now().to_msg()

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x = p.x
        odom.pose.pose.position.y = p.y
        odom.pose.pose.position.z = p.z
        odom.pose.pose.orientation = q
        odom.pose.covariance[0] = 0.01
        odom.pose.covariance[7] = 0.01
        odom.pose.covariance[35] = 0.01
        odom.twist = TwistWithCovariance(twist=Twist())
        self.odom_pub.publish(odom)

        tf = TransformStamped()
        tf.header.stamp = stamp
        tf.header.frame_id = self.odom_frame
        tf.child_frame_id = self.base_frame
        tf.transform.translation.x = p.x
        tf.transform.translation.y = p.y
        tf.transform.translation.z = p.z
        tf.transform.rotation = q
        self.tf_broadcaster.sendTransform(tf)


def main():
    rclpy.init()
    node = PoseToOdom()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
