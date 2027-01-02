# Copyright 2026 Hariharan Chandrasekaran
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Play one synthetic scene as ego odometry and actor states."""

from dataclasses import fields
import math
import sys

from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.duration import Duration
from rclpy.exceptions import ParameterException, ParameterUninitializedException
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.task import Future
from rclpy.time import Time
from sts_interfaces.msg import ActorState, ActorStateArray
from sts_synthetic_source.endpoints import find_problems
from sts_synthetic_source.receivers import parse_receivers, StartRule
from sts_synthetic_source.scene import ACTOR_SIZE_M, PERIOD_NS, Scene, SECOND_NS

# Seeing a receiver does not mean that the receiver already sees us.
SETTLE_S = 1.
ACKNOWLEDGE_S = 2.


class SyntheticSource(Node):
    """Send both streams of one scene with shared, exact stamps."""

    def __init__(self):
        """Read the scene and wait for a consumer of the odometry."""
        super().__init__('synthetic_source')
        self.finished = Future()
        self._scene = Scene(**{field.name: self._setting(field.name) for field in fields(Scene)})
        self._wanted = self._receivers()
        self._timeout_s = self.declare_parameter(
            'wait_timeout_s', 30., ParameterDescriptor(read_only=True)).value
        if not (math.isfinite(self._timeout_s) and self._timeout_s > 0):
            raise ValueError('wait_timeout_s must be finite and positive')
        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST, depth=10,
            reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)
        self._odometry = self.create_publisher(Odometry, '/vehicle/odometry', qos)
        self._actors = self.create_publisher(ActorStateArray, '/sts/actors/tracked', qos)
        self._index = 0
        self._start_ns = 0
        # Pacing must not jump when the system time is corrected.
        self._steady = Clock(clock_type=ClockType.STEADY_TIME)
        self._rule = StartRule(SETTLE_S, self._timeout_s)
        if self._wanted:
            self._timer = self.create_timer(0.05, self._wait_for_receivers, clock=self._steady)
        else:
            self._timer = self.create_timer(0.05, self._wait_for_consumer, clock=self._steady)
            self.get_logger().info('Waiting for a subscriber on /vehicle/odometry')

    def _setting(self, name):
        """Read one required setting that cannot change while the node runs."""
        self.declare_parameter(name, Parameter.Type.DOUBLE, ParameterDescriptor(read_only=True))
        # Unlike the declaration, this raises an error that names a missing setting.
        return self.get_parameter(name).value

    def _receivers(self):
        """Read the optional list of receivers that must be there before the scene starts."""
        name = 'wait_for_subscribers'
        self.declare_parameter(
            name, Parameter.Type.STRING_ARRAY, ParameterDescriptor(read_only=True))
        try:
            return parse_receivers(self.get_parameter(name).value)
        except ParameterUninitializedException:
            return []

    def _next_timer(self, seconds, callback):
        """Replace the running timer."""
        self.destroy_timer(self._timer)
        self._timer = self.create_timer(seconds, callback, clock=self._steady)

    def _wait_for_consumer(self):
        """Start soon after somebody listens to the odometry."""
        if self._odometry.get_subscription_count() > 0:
            self._next_timer(SETTLE_S, self._start)

    def _wait_for_receivers(self):
        """Start once all wanted receivers have been ready for the whole settling time."""
        problems = find_problems(self, self._wanted)
        start = self._rule.update(self._steady.now().nanoseconds / SECOND_NS, problems)
        names = ', '.join(problems)
        if problems and self._rule.changed:
            self.get_logger().info(f'Waiting for {names}')
        if start:
            self._start()
        elif start is False:
            self.get_logger().error(
                f'Synthetic source failed: not ready after {self._timeout_s} s: {names}')
            self.destroy_timer(self._timer)
            self.finished.set_result(False)

    def _start(self):
        """Fix the source time of the whole scene once."""
        self._start_ns = self.get_clock().now().nanoseconds
        self.get_logger().info(f'Started scene start_ns={self._start_ns}')
        self._next_timer(PERIOD_NS / SECOND_NS, self._send)
        self._send()

    def _send(self):
        """Send the next sample. A late call delays samples but never skips one."""
        offset_ns = self._index * PERIOD_NS
        stamp = Time(nanoseconds=self._start_ns + offset_ns).to_msg()
        t = offset_ns / SECOND_NS
        self._odometry.publish(self._odometry_message(stamp, t))
        self._actors.publish(self._actor_message(stamp, t))
        self._index += 1
        if self._index == self._scene.sample_count:
            self.destroy_timer(self._timer)
            self._finish()

    def _finish(self):
        """Give reliable receivers a bounded time to confirm."""
        timeout = Duration(seconds=ACKNOWLEDGE_S)
        for publisher in (self._odometry, self._actors):
            if not publisher.wait_for_all_acked(timeout):
                self.get_logger().warning(f'No confirmation from all receivers of '
                                          f'{publisher.topic_name}')
        self.get_logger().info(f'Finished scene samples={self._index}')
        self.finished.set_result(True)

    def _odometry_message(self, stamp, t):
        """Describe our own car in the road frame."""
        ego = self._scene.ego(t)
        message = Odometry(child_frame_id='base_link')
        message.header.stamp = stamp
        message.header.frame_id = 'odom'
        message.pose.pose.position.x = ego.x_m
        message.twist.twist.linear.x = ego.speed_mps
        return message

    def _actor_message(self, stamp, t):
        """Describe the other car from our own car."""
        motion = self._scene.actor(t)
        actor = ActorState(
            track_id=1, classification=ActorState.CLASS_VEHICLE, yaw_rad=motion.yaw_rad,
            yaw_valid=True, velocity_valid=True, size_valid=True)
        length, width, height = ACTOR_SIZE_M
        actor.position.x = motion.x_m
        actor.position.y = motion.y_m
        actor.position.z = height / 2
        actor.velocity.x = motion.vx_mps
        actor.velocity.y = motion.vy_mps
        actor.size.x, actor.size.y, actor.size.z = length, width, height
        message = ActorStateArray(actors=[actor])
        message.header.stamp = stamp
        message.header.frame_id = 'base_link'
        return message


def main(args=None):
    """Play the scene once. Return 0 only when all of it was sent."""
    rclpy.init(args=args)
    node = None
    try:
        node = SyntheticSource()
        rclpy.spin_until_future_complete(node, node.finished)
    except (ParameterException, ValueError) as error:
        rclpy.logging.get_logger('synthetic_source').error(f'Synthetic source failed: {error}')
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finished = node is not None and node.finished.done() and node.finished.result()
    if node is not None:
        node.destroy_node()
    rclpy.try_shutdown()
    return 0 if finished else 1


if __name__ == '__main__':
    sys.exit(main())
