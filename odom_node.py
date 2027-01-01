import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Int32MultiArray
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster


class OdomNode(Node):
    def __init__(self):
        super().__init__('odom_node')
        self.declare_parameter('ticks_per_rev', 3840.0)
        self.declare_parameter('wheel_radius', 0.0325)
        self.declare_parameter('wheel_separation', 0.159)
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_footprint')

        self.tpr = self.get_parameter('ticks_per_rev').value
        self.r = self.get_parameter('wheel_radius').value
        self.sep = self.get_parameter('wheel_separation').value
        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.m_per_tick = 2.0 * math.pi * self.r / self.tpr

        self.x = 0.0
        self.y = 0.0
        self.th = 0.0
        self.prev = None
        self.prev_time = None
        self.offset_l = 0
        self.offset_r = 0

        self.sub = self.create_subscription(Int32MultiArray, 'wheel_ticks', self.on_ticks, qos_profile_sensor_data)
        self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self.joint_pub = self.create_publisher(JointState, 'joint_states', 10)
        self.tf_pub = TransformBroadcaster(self)
        self.get_logger().info(f'Odometria: {self.tpr:.0f} imp/obr, r = {self.r} m, rozstaw = {self.sep} m')

    def on_ticks(self, msg):
        if len(msg.data) < 2:
            return
        l = msg.data[0]
        r = msg.data[1]
        now = self.get_clock().now()

        if self.prev is None:
            self.prev = (l, r)
            self.prev_time = now
            self.offset_l = l
            self.offset_r = r
            return

        dl = (l - self.prev[0]) * self.m_per_tick
        dr = (r - self.prev[1]) * self.m_per_tick
        dt = (now - self.prev_time).nanoseconds * 1e-9
        self.prev = (l, r)
        self.prev_time = now

        if abs(dl) > 0.3 or abs(dr) > 0.3:
            self.get_logger().warn('Skok licznikow (restart ESP32?) - pomijam')
            self.offset_l = l
            self.offset_r = r
            return
        if dt <= 0.0:
            return

        ds = (dl + dr) / 2.0
        dth = (dr - dl) / self.sep
        self.x += ds * math.cos(self.th + dth / 2.0)
        self.y += ds * math.sin(self.th + dth / 2.0)
        self.th = math.atan2(math.sin(self.th + dth), math.cos(self.th + dth))

        stamp = now.to_msg()
        qz = math.sin(self.th / 2.0)
        qw = math.cos(self.th / 2.0)

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x = ds / dt
        odom.twist.twist.angular.z = dth / dt
        for i, v in zip((0, 7, 14, 21, 28, 35), (0.01, 0.01, 1e6, 1e6, 1e6, 0.05)):
            odom.pose.covariance[i] = v
            odom.twist.covariance[i] = v
        self.odom_pub.publish(odom)

        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = self.odom_frame
        t.child_frame_id = self.base_frame
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.rotation.z = qz
        t.transform.rotation.w = qw
        self.tf_pub.sendTransform(t)

        js = JointState()
        js.header.stamp = stamp
        js.name = ['left_wheel_joint', 'right_wheel_joint']
        js.position = [
            (l - self.offset_l) / self.tpr * 2.0 * math.pi,
            (r - self.offset_r) / self.tpr * 2.0 * math.pi,
        ]
        self.joint_pub.publish(js)


def main(args=None):
    rclpy.init(args=args)
    node = OdomNode()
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
