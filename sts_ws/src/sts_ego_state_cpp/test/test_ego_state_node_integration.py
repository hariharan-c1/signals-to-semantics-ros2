# Copyright 2026 Hariharan Chandrasekaran
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Verify the installed ego_state node at its ROS boundary (M2.2D)."""

from dataclasses import dataclass
import math
import os
from pathlib import Path
import random
import sys
import time
from typing import Callable, List, Optional

from ament_index_python.packages import get_package_prefix
from launch import LaunchDescription
import launch_pytest
from launch_ros.actions import Node
from nav_msgs.msg import Odometry
import pytest
from rcl_interfaces.msg import Log
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy
from rclpy.qos import HistoryPolicy
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from sts_interfaces.msg import EgoState


NS_PER_S = 1_000_000_000
STEP_NS = 100_000_000
TOLERANCE = 1e-9
ACK_TIMEOUT_S = 5.0
DISCOVERY_TIMEOUT_S = 15.0
EXIT_TIMEOUT_S = 15.0
SETTLE_S = 0.5

# Diagnostics emitted by src/ego_state_node.cpp; each rejection is observable on /rosout.
FRAME_REJECTION = 'Rejected odometry: child_frame_id must be base_link'
STAMP_REJECTION = 'Rejected odometry: malformed source timestamp'
ORDER_REJECTION = 'Rejected odometry: source timestamp did not increase'
VELOCITY_REJECTION = 'Rejected odometry: non-finite longitudinal velocity'
GAP_RESET = 'Reset ego derivative history: source sample gap'
PARAMETER_FAILURE = 'max_sample_gap_s must be finite and positive'


@dataclass(frozen=True)
class Step:
    """One Odometry input and the node response required by the M2.1 contract."""

    sec: int
    nanosec: int
    velocity: float
    child_frame_id: str = 'base_link'
    published: bool = True
    acceleration: Optional[float] = None
    jerk: Optional[float] = None
    warning: Optional[str] = None


def accepted(t_ns, velocity, acceleration=None, jerk=None, warning=None):
    """Return an input that must publish one EgoState; None marks an invalid derivative."""
    sec, nanosec = divmod(t_ns, NS_PER_S)
    return Step(sec, nanosec, velocity, acceleration=acceleration, jerk=jerk,
                warning=warning)


def rejected(t_ns, velocity, warning, child_frame_id='base_link'):
    """Return an input that must publish nothing and emit one rejection warning."""
    sec, nanosec = divmod(t_ns, NS_PER_S)
    return Step(sec, nanosec, velocity, child_frame_id=child_frame_id, published=False,
                warning=warning)


def malformed(velocity):
    """Return an input with an out-of-range nanosec component."""
    return Step(0, NS_PER_S, velocity, published=False, warning=STAMP_REJECTION)


# Approved M2.0 deterministic reference sequence.
REFERENCE = [
    accepted(0, 10.0),
    accepted(1 * STEP_NS, 10.0, 0.0),
    accepted(2 * STEP_NS, 9.8, -2.0, -20.0),
    accepted(3 * STEP_NS, 9.6, -2.0, 0.0),
    accepted(4 * STEP_NS, 9.4, -2.0, 0.0),
]


def rejection_from_empty_and_mid_sequence(velocity, warning, child_frame_id='base_link'):
    """Reject in EMPTY and after (0,10),(.1,10); later output must match accepted history."""
    return [
        rejected(0, velocity, warning, child_frame_id),
        accepted(0, 10.0),
        accepted(STEP_NS, 10.0, 0.0),
        rejected(150_000_000, velocity, warning, child_frame_id),
        accepted(2 * STEP_NS, 9.8, -2.0, -20.0),
    ]


EPOCH_NS = 2_000_000_000 * NS_PER_S

SCENARIOS = {
    'reference': REFERENCE,
    'duplicate_timestamp': [
        accepted(0, 10.0),
        accepted(STEP_NS, 10.0, 0.0),
        rejected(STEP_NS, 99.0, ORDER_REJECTION),
        accepted(2 * STEP_NS, 9.8, -2.0, -20.0),
    ],
    'decreasing_timestamp': [
        accepted(0, 10.0),
        accepted(STEP_NS, 10.0, 0.0),
        rejected(50_000_000, 99.0, ORDER_REJECTION),
        accepted(2 * STEP_NS, 9.8, -2.0, -20.0),
    ],
    'nan_velocity': rejection_from_empty_and_mid_sequence(math.nan, VELOCITY_REJECTION),
    'pos_inf_velocity': rejection_from_empty_and_mid_sequence(math.inf, VELOCITY_REJECTION),
    'neg_inf_velocity': rejection_from_empty_and_mid_sequence(-math.inf, VELOCITY_REJECTION),
    'frame_odom': rejection_from_empty_and_mid_sequence(99.0, FRAME_REJECTION, 'odom'),
    'frame_missing': rejection_from_empty_and_mid_sequence(99.0, FRAME_REJECTION, ''),
    'malformed_stamp': [
        malformed(10.0),
        accepted(0, 10.0),
        accepted(STEP_NS, 10.0, 0.0),
        malformed(99.0),
        accepted(2 * STEP_NS, 9.8, -2.0, -20.0),
    ],
    # Same accepted samples as 'reference', so both runs share one expected output.
    'rejections_in_each_state': [
        rejected(0, 99.0, FRAME_REJECTION, 'odom'),
        REFERENCE[0],
        rejected(0, 99.0, ORDER_REJECTION),
        REFERENCE[1],
        REFERENCE[2],
        rejected(250_000_000, math.nan, VELOCITY_REJECTION),
        malformed(99.0),
        REFERENCE[3],
        REFERENCE[4],
    ],
    'nanosecond_ordering': [
        accepted(EPOCH_NS, 0.0),
        accepted(EPOCH_NS + 1, 0.0, 0.0),
        rejected(EPOCH_NS + 1, 0.0, ORDER_REJECTION),
        rejected(EPOCH_NS, 0.0, ORDER_REJECTION),
        accepted(EPOCH_NS + 2, 0.0, 0.0, 0.0),
    ],
    'gap_reset': [
        accepted(0, 10.0),
        accepted(STEP_NS, 10.0, 0.0),
        accepted(350_000_001, 20.0, warning=GAP_RESET),
        accepted(450_000_001, 20.0, 0.0),
        accepted(550_000_001, 20.0, 0.0, 0.0),
    ],
    'gap_boundary': [
        accepted(0, 0.0),
        accepted(250_000_000, 0.5, 2.0),
        accepted(500_000_000, 1.0, 2.0, 0.0),
    ],
}


def node_environment(domain_id, log_dir):
    """Return child-process environment for an isolated test-only ROS domain."""
    environment = {
        'ROS_DOMAIN_ID': str(domain_id),
        'ROS_LOG_DIR': str(log_dir),
        # ROS logs go to stderr; capture the node's output explicitly.
        'RCUTILS_LOGGING_USE_STDOUT': '0',
    }
    if sys.platform == 'darwin':
        # macOS system shells can strip DYLD_* during colcon test activation.
        # Restore the installed interface library path for the child process.
        interface_lib = str(Path(get_package_prefix('sts_interfaces')) / 'lib')
        library_paths = [interface_lib]
        if os.environ.get('DYLD_LIBRARY_PATH'):
            library_paths.append(os.environ['DYLD_LIBRARY_PATH'])
        environment['DYLD_LIBRARY_PATH'] = os.pathsep.join(library_paths)
    return environment


@launch_pytest.fixture
def ego_state_launch(request, tmp_path):
    """Launch a fresh installed ego_state node; an indirect param sets the gap limit."""
    domain_id = random.SystemRandom().randrange(1, 100)
    ros_arguments = []
    gap_parameter = getattr(request, 'param', None)
    if gap_parameter is not None:
        ros_arguments = ['-p', f'max_sample_gap_s:={gap_parameter}']
    node = Node(
        package='sts_ego_state_cpp',
        executable='ego_state_node',
        output='screen',
        cached_output=True,
        ros_arguments=ros_arguments,
        additional_env=node_environment(domain_id, tmp_path),
        sigterm_timeout='2',
        sigkill_timeout='2',
    )
    return LaunchDescription([node]), node, domain_id


class Probe:
    """Test-side ROS endpoints that drive and observe the ego_state node."""

    def __init__(self, domain_id, reliability=ReliabilityPolicy.RELIABLE):
        """Create endpoints on a dedicated context in the node's ROS domain."""
        self._context = rclpy.Context()
        rclpy.init(context=self._context, domain_id=domain_id,
                   signal_handler_options=SignalHandlerOptions.NO)
        # Without its own rosout publisher, the only matched /rosout writer is ego_state.
        self.node = rclpy.create_node('ego_state_probe', context=self._context,
                                      enable_rosout=False)
        self._executor = SingleThreadedExecutor(context=self._context)
        self._executor.add_node(self.node)
        self.outputs: List[EgoState] = []
        self.warnings: List[str] = []
        self.publisher = self.node.create_publisher(
            Odometry, '/vehicle/odometry',
            QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=5, reliability=reliability,
                       durability=DurabilityPolicy.VOLATILE))
        self._output_subscription = self.node.create_subscription(
            EgoState, '/sts/ego/state', self.outputs.append,
            QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10,
                       reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.VOLATILE))
        self._rosout_subscription = self.node.create_subscription(
            Log, '/rosout', self._on_log,
            QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1000,
                       reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def __enter__(self):
        """Return the probe for use in a with-statement."""
        return self

    def __exit__(self, *exc_info):
        """Destroy the probe endpoints and its context."""
        self._executor.shutdown()
        self.node.destroy_node()
        rclpy.shutdown(context=self._context)

    def _on_log(self, record: Log) -> None:
        if record.name == 'ego_state' and record.level == Log.WARN:
            self.warnings.append(record.msg)

    def spin_until(self, condition: Callable[[], bool], timeout_s: float) -> bool:
        """Process callbacks until the condition holds or the timeout expires."""
        deadline = time.monotonic() + timeout_s
        while not condition():
            remaining = deadline - time.monotonic()
            if remaining <= 0.0:
                return False
            self._executor.spin_once(timeout_sec=min(0.02, remaining))
        return True

    def pause(self, duration_s: float) -> None:
        """Keep processing callbacks for a fixed wall-clock interval."""
        self.spin_until(lambda: False, duration_s)

    def wait_for_discovery(self) -> None:
        """Require matched Odometry, EgoState, and /rosout endpoints with the node."""
        matched = self.spin_until(
            lambda: (self.publisher.get_subscription_count() >= 1 and
                     self._output_subscription.get_publisher_count() >= 1 and
                     self._rosout_subscription.get_publisher_count() >= 1),
            DISCOVERY_TIMEOUT_S)
        assert matched, f'ego_state endpoints not matched within {DISCOVERY_TIMEOUT_S} s'
        self.pause(SETTLE_S)

    def publish(self, step: Step) -> None:
        """Publish one Odometry sample built from a step."""
        message = Odometry()
        message.header.stamp.sec = step.sec
        message.header.stamp.nanosec = step.nanosec
        message.header.frame_id = 'odom'
        message.child_frame_id = step.child_frame_id
        message.twist.twist.linear.x = step.velocity
        self.publisher.publish(message)

    def send(self, step: Step) -> None:
        """Publish one sample and require its acknowledgement; never resend."""
        outputs_before = len(self.outputs)
        warnings_before = len(self.warnings)
        self.publish(step)

        def acknowledged():
            output_seen = (not step.published) or len(self.outputs) > outputs_before
            warning_seen = (step.warning is None or
                            step.warning in self.warnings[warnings_before:])
            return output_seen and warning_seen

        assert self.spin_until(acknowledged, ACK_TIMEOUT_S), (
            f'No acknowledgement within {ACK_TIMEOUT_S} s for {step}; '
            f'outputs={len(self.outputs)}, warnings={self.warnings!r}')

    def run(self, steps: List[Step], spacing_s: float = 0.0) -> None:
        """Drive steps in lockstep, then check every output and warning exactly."""
        self.wait_for_discovery()
        for step in steps:
            if spacing_s > 0.0:
                self.pause(spacing_s)
            self.send(step)
        self.pause(SETTLE_S)

        expected_outputs = [step for step in steps if step.published]
        assert len(self.outputs) == len(expected_outputs)
        for step, output in zip(expected_outputs, self.outputs):
            assert_output(output, step)
        assert self.warnings == [step.warning for step in steps if step.warning]


def assert_quantity(valid, value, expected, name):
    """Check one optional derivative and its EgoState v1 validity flag."""
    if expected is None:
        assert valid is False, f'{name} must be invalid'
        assert value == 0.0, f'invalid {name} must use the 0.0 placeholder'
    else:
        assert valid is True, f'{name} must be valid'
        assert abs(value - expected) <= TOLERANCE, f'{name}: {value} != {expected}'


def assert_output(output: EgoState, step: Step) -> None:
    """Check one EgoState against the accepted input that produced it."""
    stamp = (output.header.stamp.sec, output.header.stamp.nanosec)
    assert stamp == (step.sec, step.nanosec), 'source stamp must be preserved exactly'
    assert output.header.frame_id == 'base_link'
    assert output.velocity_valid is True
    assert output.longitudinal_velocity_mps == step.velocity
    assert_quantity(output.acceleration_valid, output.longitudinal_acceleration_mps2,
                    step.acceleration, 'acceleration')
    assert_quantity(output.jerk_valid, output.longitudinal_jerk_mps3, step.jerk, 'jerk')


@pytest.mark.launch(fixture=ego_state_launch)
@pytest.mark.parametrize('scenario', list(SCENARIOS))
def test_scenario(ego_state_launch, scenario):
    """Check publication, rejection, and history behavior for one M2.1 matrix row."""
    with Probe(ego_state_launch[2]) as probe:
        probe.run(SCENARIOS[scenario])


@pytest.mark.launch(fixture=ego_state_launch)
@pytest.mark.parametrize('spacing_s', [0.0, 0.05, 0.40])
def test_callback_delay_invariance(ego_state_launch, spacing_s):
    """Derivatives follow source stamps, even when arrival spacing exceeds the gap limit."""
    with Probe(ego_state_launch[2]) as probe:
        probe.run(REFERENCE, spacing_s)


@pytest.mark.launch(fixture=ego_state_launch)
@pytest.mark.parametrize(
    'reliability', [ReliabilityPolicy.BEST_EFFORT, ReliabilityPolicy.RELIABLE],
    ids=['best_effort', 'reliable'])
def test_publisher_reliability(ego_state_launch, reliability):
    """Both publisher reliabilities connect; received samples give correct EgoState."""
    with Probe(ego_state_launch[2], reliability) as probe:
        probe.wait_for_discovery()

        subscriptions = [info for info in
                         probe.node.get_subscriptions_info_by_topic('/vehicle/odometry')
                         if info.node_name == 'ego_state']
        publishers = [info for info in
                      probe.node.get_publishers_info_by_topic('/sts/ego/state')
                      if info.node_name == 'ego_state']
        assert len(subscriptions) == 1 and len(publishers) == 1
        # Discovery reports reliability and durability; history depth is not propagated.
        assert subscriptions[0].qos_profile.reliability == ReliabilityPolicy.BEST_EFFORT
        assert subscriptions[0].qos_profile.durability == DurabilityPolicy.VOLATILE
        assert publishers[0].qos_profile.reliability == ReliabilityPolicy.RELIABLE
        assert publishers[0].qos_profile.durability == DurabilityPolicy.VOLATILE
        assert probe.publisher.get_subscription_count() == 1

        # Constant acceleration of 2 m/s^2: any delivered subsequence keeps A = 2, J = 0.
        sent = {}
        for index in range(10):
            step = accepted(index * STEP_NS, 1.0 + 0.2 * index)
            sent[(step.sec, step.nanosec)] = step.velocity
            probe.publish(step)
            probe.pause(0.05)
        probe.spin_until(lambda: len(probe.outputs) == len(sent), ACK_TIMEOUT_S)
        probe.pause(SETTLE_S)

        delivered = f'{len(probe.outputs)} of {len(sent)} samples delivered'
        stamps = [(o.header.stamp.sec, o.header.stamp.nanosec) for o in probe.outputs]
        assert stamps == sorted(set(stamps)), delivered
        assert probe.outputs, delivered
        assert not probe.outputs[0].acceleration_valid, delivered
        assert any(output.jerk_valid for output in probe.outputs), delivered
        for stamp, output in zip(stamps, probe.outputs):
            assert stamp in sent, delivered
            assert output.header.frame_id == 'base_link'
            assert output.velocity_valid is True
            assert output.longitudinal_velocity_mps == sent[stamp]
            if output.acceleration_valid:
                assert abs(output.longitudinal_acceleration_mps2 - 2.0) <= TOLERANCE
            if output.jerk_valid:
                assert abs(output.longitudinal_jerk_mps3) <= TOLERANCE
        assert set(probe.warnings) <= {GAP_RESET}, delivered


@pytest.mark.launch(fixture=ego_state_launch)
@pytest.mark.parametrize('ego_state_launch', ['0.5'], indirect=True)
def test_configured_gap_parameter(ego_state_launch):
    """A finite positive limit is accepted; 0.30 s is continuous under 0.5 s."""
    with Probe(ego_state_launch[2]) as probe:
        probe.run([
            accepted(0, 1.0),
            accepted(300_000_000, 1.6, 2.0),
            accepted(600_000_000, 2.2, 2.0, 0.0),
        ])


@pytest.mark.launch(fixture=ego_state_launch)
@pytest.mark.parametrize(
    'ego_state_launch', ['0.0', '-1.0', '.nan', '.inf', '-.inf'], indirect=True)
def test_invalid_gap_parameter(ego_state_launch):
    """Invalid limits stop the node before any EgoState publisher exists."""
    node = ego_state_launch[1]
    deadline = time.monotonic() + EXIT_TIMEOUT_S
    while node.return_code is None and time.monotonic() < deadline:
        time.sleep(0.05)
    assert node.return_code is not None, f'node still running after {EXIT_TIMEOUT_S} s'
    assert node.return_code != 0
    assert PARAMETER_FAILURE in node.get_stderr(), node.get_stderr()
