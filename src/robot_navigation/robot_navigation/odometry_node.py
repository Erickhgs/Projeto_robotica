# Odometria das rodas da pratica 05.2, publicada em /slam/odom.
# noisy:=false repassa o ground truth (caso ideal do roteiro).
# noisy:=true parte da odometria do diff_drive_controller e coloca erro de
# escala + ruido gaussiano, para o SLAM, o EKF e o AMCL trabalharem com
# movimento ruidoso de verdade.
import math
import random

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from tf2_ros import TransformBroadcaster

from robot_control.control import Pose, wrap
from robot_control.ros_common import parameter, pose_message, run_node, to_pose


# Um passo do modelo de movimento do diferencial, usando o angulo medio do passo.
def integrate(pose, v, w, dt):
    angle = w*dt
    distance = v*dt if abs(angle) < 1e-9 else 2.0*v*math.sin(angle/2.0)/w
    return Pose(pose.x + distance*math.cos(pose.yaw+angle/2.0),
                pose.y + distance*math.sin(pose.yaw+angle/2.0), wrap(pose.yaw+angle))


class SlamOdometry(Node):
    def __init__(self):
        super().__init__('slam_odometry')
        self.noisy = parameter(self, 'noisy', False)
        publish_tf = parameter(self, 'publish_tf', True)
        seed = parameter(self, 'seed', 42)
        if seed < 0:
            raise ValueError('seed deve ser >= 0.')
        self.random = random.Random(seed)
        self.pose = Pose(0.0, 0.0, 0.0)
        self.origin, self.last_time = None, None
        self.pub = self.create_publisher(Odometry, '/slam/odom', 10)
        # Quando o EKF (robot_localization) esta ativo, ele assume a TF odom -> chassis.
        self.tf = TransformBroadcaster(self) if publish_tf else None
        topic = '/odom' if self.noisy else '/ground_truth/odom'
        self.create_subscription(Odometry, topic, self.on_odom, qos_profile_sensor_data)
        self.get_logger().info(
            f'Odometria para SLAM/Nav2: {topic}; ruido={self.noisy}; publish_tf={publish_tf}')

    def on_odom(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9
        if msg.child_frame_id != 'chassis':
            self.get_logger().error('Odometria deve usar chassis.', throttle_duration_sec=3.0)
            return
        v_out = msg.twist.twist.linear.x
        w_out = msg.twist.twist.angular.z
        try:
            if self.noisy:
                v, w = v_out, w_out
                if not all(math.isfinite(x) for x in (v, w)):
                    raise ValueError('Velocidade nao finita.')
                if self.last_time is not None:
                    dt = t-self.last_time
                    # Pula amostras com tempo voltando ou buraco grande (reset/pausa do Gazebo).
                    if dt <= 0.0 or dt > 0.5:
                        self.last_time = t
                        return
                    # Erro de escala e ruido nas rodas; parado nao acumula movimento ficticio.
                    # v sai 3% maior e w 3% menor, com um pouco de v vazando para o giro
                    # (como roda com raio diferente). O ruido e proporcional a velocidade.
                    v = 1.03*v + self.random.gauss(0.0, 0.03*abs(v))
                    w = 0.97*w + 0.01*v + self.random.gauss(0.0, 0.02*abs(w))
                    self.pose = integrate(self.pose, v, w, dt)
                    v_out, w_out = v, w
            else:
                # Ground truth deslocado para comecar em (0, 0, 0), como uma odometria.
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
        if self.noisy:
            # Publica as velocidades ruidosas e covariancias finitas para fusao no EKF.
            # A covariancia de vyaw (0,04) e bem maior que a da IMU, entao no EKF o
            # giro vem mais da IMU do que das rodas.
            odom.twist.twist.linear.x = float(v_out)
            odom.twist.twist.linear.y = 0.0
            odom.twist.twist.angular.z = float(w_out)
            odom.pose.covariance[0] = odom.pose.covariance[7] = 0.05
            odom.pose.covariance[35] = 0.05
            odom.twist.covariance[0] = 0.02
            odom.twist.covariance[7] = 0.01
            odom.twist.covariance[35] = 0.04
        self.pub.publish(odom)
        if self.tf is not None:
            transform = TransformStamped()
            transform.header, transform.child_frame_id = odom.header, odom.child_frame_id
            transform.transform.translation.x, transform.transform.translation.y = self.pose.x, self.pose.y
            transform.transform.rotation = odom.pose.pose.orientation
            self.tf.sendTransform(transform)


def main(args=None):
    run_node(SlamOdometry, args)
