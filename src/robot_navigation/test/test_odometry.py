import math
import random
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from nav_msgs.msg import Odometry

from robot_control.control import Pose
from robot_navigation.odometry_node import SlamOdometry, integrate


def state(noisy):
    return SimpleNamespace(noisy=noisy, random=random.Random(42),
                           pose=Pose(0.0, 0.0, 0.0), origin=None, last_time=None,
                           pub=Mock(), tf=Mock(), get_logger=Mock())


def sample(second, x=0.0, v=0.0, w=0.0):
    msg = Odometry()
    msg.header.stamp.sec = second
    msg.header.frame_id, msg.child_frame_id = 'world', 'chassis'
    msg.pose.pose.orientation.w = 1.0
    msg.pose.pose.position.x = x
    msg.twist.twist.linear.x, msg.twist.twist.angular.z = v, w
    return msg


def test_integrate_straight_and_arc():
    assert integrate(Pose(0.0, 0.0, 0.0), 1.0, 0.0, 2.0) == Pose(2.0, 0.0, 0.0)
    pose = integrate(Pose(0.0, 0.0, 0.0), 1.0, 1.0, math.pi/2)
    assert (pose.x, pose.y, pose.yaw) == pytest.approx((1.0, 1.0, math.pi/2))


def test_ground_truth_uses_initial_local_origin_and_heading():
    node = state(False)
    first = sample(1, x=10.0)
    first.pose.pose.orientation.z = math.sin(math.pi/4)
    first.pose.pose.orientation.w = math.cos(math.pi/4)
    SlamOdometry.on_odom(node, first)
    assert node.pose == Pose(0.0, 0.0, 0.0)
    first.header.stamp.sec = 2
    first.pose.pose.position.y = 2.0
    SlamOdometry.on_odom(node, first)
    assert (node.pose.x, node.pose.y, node.pose.yaw) == pytest.approx((2.0, 0.0, 0.0))


def test_noisy_odometry_ignores_teleport_and_stays_still_without_wheel_motion():
    node = state(True)
    SlamOdometry.on_odom(node, sample(1))
    moved = sample(1, x=50.0)
    moved.header.stamp.nanosec = 100000000
    SlamOdometry.on_odom(node, moved)
    assert node.pose == Pose(0.0, 0.0, 0.0)
    assert node.pub.publish.call_count == 2


def test_noisy_odometry_integrates_wheels_and_rejects_bad_velocity_and_time_gap():
    node = state(True)
    SlamOdometry.on_odom(node, sample(1))
    msg = sample(1, v=1.0)
    msg.header.stamp.nanosec = 100000000
    SlamOdometry.on_odom(node, msg)
    assert node.pose.x > 0.1
    pose = node.pose
    SlamOdometry.on_odom(node, sample(2, v=1.0))
    SlamOdometry.on_odom(node, sample(2, v=float('nan')))
    assert node.pose == pose
    assert node.pub.publish.call_count == 2
