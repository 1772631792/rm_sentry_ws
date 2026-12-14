#!/usr/bin/env python3
"""自适应探索巡航: 基于 /scan 选开阔方向 + /odom 卡住检测脱困.

相比固定蛇形巡航, 本节点:
  1. 每 0.1s 读取 /scan, 把 360° 分成 16 个扇区, 选可通行距离最大的扇区前进;
  2. 全向轮直接朝目标方向平移 (vx, vy), 同时缓慢旋转帮助 SLAM 覆盖视角;
  3. 通过 /odom 真值检测"有速度但没位移"的卡墙情况, 自动倒车+转向脱困;
  4. 目标方向带滞后, 避免左右反复横跳.

参数:
    linear_speed     巡航线速度 m/s      (默认 0.22)
    angular_speed    巡航角速度 rad/s    (默认 0.15)
    obstacle_dist    避障阈值 m          (默认 0.9)
    stuck_time       判定卡住时长 s      (默认 3.0)
    escape_time      脱困动作时长 s      (默认 2.5)
    swap_interval    旋转换向周期 s      (默认 12.0)
"""

import math
import signal

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from sensor_msgs.msg import LaserScan

SECTORS = 16
CLIP_RANGE = 3.0


class AdaptiveExplore(Node):
    def __init__(self):
        super().__init__("auto_explore")
        self.declare_parameter("linear_speed", 0.22)
        self.declare_parameter("angular_speed", 0.15)
        self.declare_parameter("obstacle_dist", 0.9)
        self.declare_parameter("stuck_time", 3.0)
        self.declare_parameter("escape_time", 2.5)
        self.declare_parameter("swap_interval", 12.0)

        self.v = float(self.get_parameter("linear_speed").value)
        self.w = float(self.get_parameter("angular_speed").value)
        self.obstacle_dist = float(self.get_parameter("obstacle_dist").value)
        self.stuck_time = float(self.get_parameter("stuck_time").value)
        self.escape_time = float(self.get_parameter("escape_time").value)
        self.swap_interval = float(self.get_parameter("swap_interval").value)

        self.pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.create_subscription(LaserScan, "/scan", self.on_scan, 10)
        self.create_subscription(Odometry, "/odom", self.on_odom, 10)

        self.scan = None
        self.pose = None
        self.target_angle = 0.0
        self.rotation_dir = 1.0
        self.last_swap = self.get_clock().now()
        self.state = "EXPLORE"
        self.escape_until = self.get_clock().now()
        self.last_check = None
        self.last_pos = None
        self.stuck_since = None
        self.moving = False

        self.create_timer(0.1, self.tick)
        self.get_logger().info(
            f"自适应巡航启动: v={self.v}, w={self.w}, 避障阈值={self.obstacle_dist}m"
        )

    def on_scan(self, msg):
        self.scan = msg

    def on_odom(self, msg):
        p = msg.pose.pose.position
        self.pose = (p.x, p.y)

    def _sector_scores(self, scan):
        """每个扇区取最保守的可通行距离, 避免选中有近障碍的方向."""
        scores = [CLIP_RANGE] * SECTORS
        rmin = scan.range_min if scan.range_min > 0 else 0.15
        for i, r in enumerate(scan.ranges):
            if r != r or r == float("inf") or r < rmin:
                continue
            angle = scan.angle_min + i * scan.angle_increment
            angle = math.atan2(math.sin(angle), math.cos(angle))
            idx = int((angle + math.pi) / (2 * math.pi) * SECTORS) % SECTORS
            scores[idx] = min(scores[idx], min(r, CLIP_RANGE))
        return scores

    def _stuck_check(self, now):
        if self.pose is None:
            return
        if self.last_check is None:
            self.last_check = now
            self.last_pos = self.pose
            return
        dt = (now - self.last_check).nanoseconds / 1e9
        if dt < 0.5:
            return
        moved = math.hypot(
            self.pose[0] - self.last_pos[0],
            self.pose[1] - self.last_pos[1],
        )
        self.last_check = now
        self.last_pos = self.pose
        if self.moving and moved < 0.04:
            if self.stuck_since is None:
                self.stuck_since = now
            elif (now - self.stuck_since).nanoseconds / 1e9 >= self.stuck_time:
                self.state = "ESCAPE"
                self.escape_until = now + Duration(seconds=self.escape_time)
                self.stuck_since = None
                self.get_logger().warn("检测到卡住 (有速度但无位移), 执行倒车+转向脱困")
        else:
            self.stuck_since = None

    def _explore_cmd(self, now):
        msg = Twist()
        clearance = CLIP_RANGE
        if self.scan is not None and self.scan.ranges:
            scores = self._sector_scores(self.scan)
            best_idx = max(range(SECTORS), key=lambda i: scores[i])
            cur_idx = int(
                (self.target_angle + math.pi) / (2 * math.pi) * SECTORS
            ) % SECTORS
            if min(scores) >= CLIP_RANGE * 0.99:
                # 所有方向都开阔时保持当前朝向, 避免跳到正后方
                best_idx = cur_idx
            elif scores[cur_idx] > max(self.obstacle_dist, scores[best_idx] * 0.75):
                # 滞后: 当前方向仍可走就不轻易换, 避免左右横跳
                best_idx = cur_idx
            self.target_angle = -math.pi + (best_idx + 0.5) * 2 * math.pi / SECTORS
            clearance = scores[best_idx]

        if (now - self.last_swap).nanoseconds / 1e9 >= self.swap_interval:
            self.rotation_dir *= -1
            self.last_swap = now

        speed = self.v
        if clearance < self.obstacle_dist * 1.5:
            speed *= 0.55
        msg.linear.x = speed * math.cos(self.target_angle)
        msg.linear.y = speed * math.sin(self.target_angle)
        msg.angular.z = self.w * self.rotation_dir
        self.moving = True
        return msg

    def tick(self):
        now = self.get_clock().now()
        if self.state == "ESCAPE":
            if now < self.escape_until:
                msg = Twist()
                msg.linear.x = -self.v * 0.9
                msg.angular.z = 1.0 * self.rotation_dir
                self.moving = False
                self.pub.publish(msg)
                return
            self.state = "EXPLORE"
            self.last_pos = self.pose
            self.last_check = now
            self.get_logger().info("脱困完成, 恢复探索")
        self._stuck_check(now)
        self.pub.publish(self._explore_cmd(now))

    def stop(self):
        self.pub.publish(Twist())
        self.get_logger().info("已发布零速度, 哨兵停车")


def main():
    rclpy.init()
    node = AdaptiveExplore()

    def on_signal(signum, frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
