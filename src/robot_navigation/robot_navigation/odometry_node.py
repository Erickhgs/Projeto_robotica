import math
import random

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from tf2_ros import TransformBroadcaster

from robot_control.control import Pose, wrap
from robot_control.ros_common import parameter, pose_message, run_node, to_pose


def integrate(pose, v, w, dt):
    angle = w*dt
    distance = v*dt if abs(angle) < 1e-9 else 2.0*v*math.sin(angle/2.0)/w
    return Pose(pose.x + distance*math.cos(pose.yaw+angle/2.0),
                pose.y + distance*math.sin(pose.yaw+angle/2.0), wrap(pose.yaw+angle))


class SlamOdometry(Node):
    def __init__(self):
        super().__init__('slam_odometry')
        self.noisy = parameter(self, 'noisy', False)
        seed = parameter(self, 'seed', 42)
        if seed < 0:
            raise ValueError('seed deve ser >= 0.')
        self.random = random.Random(seed)
        self.pose = Pose(0.0, 0.0, 0.0)
        self.origin, self.last_time = None, None
        self.pub = self.create_publisher(Odometry, '/slam/odom', 10)
        self.tf = TransformBroadcaster(self)
        topic = '/odom' if self.noisy else '/ground_truth/odom'
        self.create_subscription(Odometry, topic, self.on_odom, qos_profile_sensor_data)
        self.get_logger().info(f'Odometria para SLAM: {topic}; ruido={self.noisy}')

    def on_odom(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9
        if msg.child_frame_id != 'chassis':
            self.get_logger().error('Odometria deve usar chassis.', throttle_duration_sec=3.0)
            return
        try:
            if self.noisy:
                v, w = msg.twist.twist.linear.x, msg.twist.twist.angular.z
                if not all(math.isfinite(x) for x in (v, w)):
                    raise ValueError('Velocidade nao finita.')
                if self.last_time is not None:
                    dt = t-self.last_time
                    if dt <= 0.0 or dt > 0.5:
                        self.last_time = t
                        return
                    # Erro de escala e ruido nas rodas; parado nao acumula movimento ficticio.
                    v = 1.03*v + self.random.gauss(0.0, 0.03*abs(v))
                    w = 0.97*w + 0.01*v + self.random.gauss(0.0, 0.02*abs(w))
                    self.pose = integrate(self.pose, v, w, dt)
            else:
                actual = to_pose(msg.pose.pose)
                if self.origin is None:
                    self.origin = actual
                dx, dy = actual.x-self.origin.x, actual.y-self.origin.y
                c, s = math.cos(self.origin.yaw), math.sin(self.origin.yaw)
                self.pose = Pose(c*dx+s*dy, -s*dx+c*dy, wrap(actual.yaw-self.origin.yaw))
        except ValueError as exc:
            self.get_logger().error(str(exc), throttle_duration_sec=3.0)
            return
        self.last_time = t
        odom = Odometry()
        odom.header.stamp, odom.header.frame_id = msg.header.stamp, 'odom'
        odom.child_frame_id = 'chassis'
        odom.pose.pose = pose_message(self.pose, msg.header.stamp, 'odom').pose
        odom.twist = msg.twist
        self.pub.publish(odom)
        transform = TransformStamped()
        transform.header, transform.child_frame_id = odom.header, odom.child_frame_id
        transform.transform.translation.x, transform.transform.translation.y = self.pose.x, self.pose.y
        transform.transform.rotation = odom.pose.pose.orientation
        self.tf.sendTransform(transform)


def main(args=None):
    run_node(SlamOdometry, args)
