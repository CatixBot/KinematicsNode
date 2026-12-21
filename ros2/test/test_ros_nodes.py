"""Exercise the two ROS nodes with a controlled ROS clock and an isolated DDS domain."""

import math
import os
import signal
import subprocess
import time
from itertools import count
from pathlib import Path

import pytest
import rclpy
import yaml
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from catix_messages.msg import FootTargets, TwoDofLegState
from catix_messages.srv import CheckTrajectory, SetSpeed
from geometry_msgs.msg import Twist
from rclpy.executors import SingleThreadedExecutor
from rosgraph_msgs.msg import Clock
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectory


JOINTS = [f'{leg}_{joint}_joint'
          for leg in ('front_left', 'front_right', 'rear_right', 'rear_left')
          for joint in ('hip', 'knee')]
STAND = [math.radians(angle) for angle in (-60, -75, 60, 75, -60, -75, 60, 75)]
STAND_RADIUS = 0.1002138369
STAND_PHI = 0.0446856840
DOMAINS = count(120 + os.getpid() % 60)


def write_config(directory):
    servo = directory / 'servos.yaml'
    limits = directory / 'joint_limits.yaml'
    servo.write_text(yaml.safe_dump({'servo_node': {'ros__parameters': {
        'joints': JOINTS, 'standing_pose': STAND,
        'max_velocity': 0.1, 'backend': 'simulation'}}}))
    bounds = {}
    for index, name in enumerate(JOINTS):
        opposite = 0.05 if index % 2 == 0 else 0.27
        lower, upper = (-math.pi / 2, opposite) if STAND[index] < 0 else (-opposite, math.pi / 2)
        bounds[name] = {'lower': lower, 'upper': upper}
    limits.write_text(yaml.safe_dump(bounds))
    return servo, limits


class Session:
    def __init__(self, directory, with_servo, interval_ns=100_000_000, velocity=0.1):
        self.directory = directory
        self.with_servo = with_servo
        self.interval_ns = interval_ns
        self.velocity = velocity
        self.processes = []
        self.logs = []
        self.foot_messages = []
        self.trajectories = []
        self.forwarded = []
        self.previous_angles = STAND
        self.max_joint_delta = 0.0
        self.clock_ns = 0
        self.domain = next(DOMAINS)
        os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
        self.environment = dict(os.environ, ROS_DOMAIN_ID=str(self.domain),
                                ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
        self.context = rclpy.context.Context()
        rclpy.init(context=self.context, domain_id=self.domain)
        self.node = rclpy.create_node('locomotion_test', context=self.context)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.clock = self.node.create_publisher(Clock, '/clock', 10)
        self.input = self.node.create_publisher(FootTargets, '/kinematics/foot_targets', 1)
        self.node.create_subscription(FootTargets, '/kinematics/foot_targets', self.foot_messages.append, 10)
        self.node.create_subscription(JointTrajectory, '/servo_control/joint_trajectory', self.trajectories.append, 10)
        if with_servo:
            self.node.create_subscription(JointTrajectory, '/simulation_joint_controller/joint_trajectory',
                                          self.forwarded.append, 10)
        self.linear = self.node.create_client(SetSpeed, '/locomotion/set_linear_speed')
        self.angular = self.node.create_client(SetSpeed, '/locomotion/set_angular_speed')
        self.stand = self.node.create_client(Trigger, '/servo_node/stand') if with_servo else None
        self.timing_client = self.node.create_client(CheckTrajectory, '/servo_node/check_trajectory')
        if not with_servo:
            self.timing_service = self.node.create_service(CheckTrajectory, '/servo_node/check_trajectory', self.check_timing)

    def check_timing(self, request, response):
        scale = 0.0
        for previous, point in zip(request.trajectory.points, request.trajectory.points[1:]):
            previous_time = previous.time_from_start.sec + previous.time_from_start.nanosec * 1e-9
            time = point.time_from_start.sec + point.time_from_start.nanosec * 1e-9
            required = max(0.02, max(abs(b - a) for a, b in zip(previous.positions, point.positions)) / self.velocity)
            scale = max(scale, required / (time - previous_time))
        response.success = True
        response.minimum_time_scale = scale
        return response

    def start_process(self, name, arguments):
        path = self.directory / f'{name}.log'
        self.logs.append(path)
        with path.open('w') as log:
            process = subprocess.Popen(arguments, env=self.environment, stdout=log,
                                       stderr=subprocess.STDOUT, start_new_session=True)
        self.processes.append(process)

    def diagnostic(self, description):
        return description + '\n' + '\n'.join(path.read_text()[-5000:] for path in self.logs)

    def wait(self, predicate, description, timeout=5.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if predicate():
                return
            assert all(p.poll() is None for p in self.processes), self.diagnostic('node exited')
            self.executor.spin_once(timeout_sec=0.01)
        pytest.fail(self.diagnostic(description))

    def quiet(self, duration=0.035):
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            self.executor.spin_once(timeout_sec=0.005)

    def send_clock(self, nanoseconds):
        self.clock_ns += nanoseconds
        message = Clock()
        message.clock.sec, message.clock.nanosec = divmod(self.clock_ns, 1_000_000_000)
        self.clock.publish(message)

    def call(self, client, request):
        future = client.call_async(request)
        self.wait(future.done, 'service call timed out')
        return future.result()

    def speed(self, client, value, accepted=True):
        response = self.call(client, SetSpeed.Request(speed=value))
        assert response.success == accepted, response.message
        assert response.message
        return response.message

    def start(self, enable_cmd_vel=False):
        servo, limits = write_config(self.directory)
        launch_args = [
            'ros2', 'launch', 'catix_kinematics', 'locomotion.launch.py',
            'use_sim_time:=true']
        if self.interval_ns != 20_000_000:
            launch_args.append(f'command_interval:={self.interval_ns / 1e9}')
        if enable_cmd_vel:
            launch_args.append('enable_cmd_vel:=true')
        if self.with_servo:
            servo = Path(get_package_share_directory('servo_node')) / 'config' / 'servos.yaml'
            try:
                get_package_share_directory('catixbot_description')
            except PackageNotFoundError:
                launch_args.extend([f'servo_config:={servo}', f'joint_limits:={limits}'])
        else:
            launch_args.extend([f'servo_config:={servo}', f'joint_limits:={limits}'])
        self.start_process('locomotion', launch_args)
        if self.with_servo:
            self.start_process('servo', ['ros2', 'run', 'servo_node', 'ServoNode', '--ros-args',
                                        '--params-file', str(servo), '-p', 'use_sim_time:=true',
                                        '-p', f'max_velocity:={self.velocity}'])
        self.wait(lambda: self.linear.service_is_ready() and self.angular.service_is_ready()
                  and self.timing_client.service_is_ready()
                  and self.input.get_subscription_count() >= 2
                  and self.clock.get_subscription_count() >= (3 if self.with_servo else 2)
                  and self.node.count_publishers('/kinematics/foot_targets') == 2
                  and self.node.count_publishers('/servo_control/joint_trajectory') == 1
                  and {('kinematics', '/'), ('locomotion', '/')}.issubset(self.node.get_node_names_and_namespaces()),
                  'ROS nodes or DDS endpoints unavailable', timeout=15.0)
        if enable_cmd_vel:
            self.wait(lambda: ('cmd_vel_adapter', '/') in self.node.get_node_names_and_namespaces()
                      and self.clock.get_subscription_count() == 3, 'cmd_vel adapter unavailable')
        else:
            assert ('cmd_vel_adapter', '/') not in self.node.get_node_names_and_namespaces()
        if self.with_servo:
            self.wait(lambda: self.stand.service_is_ready()
                      and self.node.count_publishers('/simulation_joint_controller/joint_trajectory') == 1
                      and self.node.count_subscribers('/servo_control/joint_trajectory') == 2,
                      'servo endpoints unavailable')
        self.send_clock(1_000_000_000)
        self.quiet(0.1)
        assert not self.trajectories
        if self.with_servo:
            response = self.call(self.stand, Trigger.Request())
            assert response.success, response.message
            self.wait(lambda: len(self.forwarded) == 1, 'standing trajectory missing')
            # Complete the planned standing trajectory before starting locomotion.
            duration = self.forwarded[-1].points[-1].time_from_start
            duration_ns = duration.sec * 1_000_000_000 + duration.nanosec
            # Start the controlled-clock gait on the next timer boundary.
            self.send_clock((duration_ns // self.interval_ns + 1) * self.interval_ns)
            self.quiet(0.1)
        assert not self.foot_messages
        for name in ('kinematics', 'locomotion'):
            assert '/joint_states' not in dict(self.node.get_subscriber_names_and_types_by_node(name, '/'))

    def frame(self, advance_ns=None, required=True):
        if advance_ns is None:
            advance_ns = self.interval_ns
        before = len(self.trajectories)
        foot_before = len(self.foot_messages)
        forwarded_before = len(self.forwarded)
        if self.with_servo and advance_ns >= 0.9 * self.interval_ns:
            # Gazebo updates /clock between trajectory commands. Give the
            # servo node a recent clock sample even if the command arrives
            # before its callback for the final tick.
            intermediate = int(0.89 * self.interval_ns)
            self.send_clock(intermediate)
            self.quiet(0.01)
            advance_ns -= intermediate
        self.send_clock(advance_ns)
        if not required:
            deadline = time.monotonic() + 0.035
            while len(self.trajectories) == before and time.monotonic() < deadline:
                self.executor.spin_once(timeout_sec=0.005)
            if len(self.trajectories) == before:
                return None
        self.wait(lambda: len(self.trajectories) > before and len(self.foot_messages) > foot_before,
                  'foot or joint target missing')
        assert len(self.trajectories) == before + 1
        assert len(self.foot_messages) == foot_before + 1
        trajectory = self.trajectories[-1]
        assert trajectory.joint_names == JOINTS
        assert trajectory.header.stamp.sec == trajectory.header.stamp.nanosec == 0
        assert len(trajectory.points) == 1
        point = trajectory.points[0]
        assert len(point.positions) == 8
        assert point.time_from_start.sec == 0
        assert point.time_from_start.nanosec == self.interval_ns
        angles = list(point.positions)
        self.max_joint_delta = max(self.max_joint_delta,
                                   max(abs(a - b) for a, b in zip(angles, self.previous_angles)))
        self.previous_angles = angles
        assert self.max_joint_delta <= self.velocity * self.interval_ns / 1e9 + 1e-9
        if self.with_servo:
            self.wait(lambda: len(self.forwarded) > forwarded_before,
                      f'servo node did not forward target {len(self.trajectories)} at {self.clock_ns / 1e9}s: {angles}')
            assert len(self.forwarded) == forwarded_before + 1
            assert list(self.forwarded[-1].points[-1].positions) == list(point.positions)
        return angles

    def close(self):
        for process in reversed(self.processes):
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
                try:
                    process.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGTERM)
                    process.wait(timeout=5)
        self.executor.shutdown()
        self.node.destroy_node()
        self.context.shutdown()


def foot_message():
    message = FootTargets()
    message.legs = [TwoDofLegState(leg_index=leg, radial_coordinate=STAND_RADIUS,
                                  angular_coordinate=STAND_PHI if leg < 2 else -STAND_PHI)
                    for leg in range(4)]
    message.duration.nanosec = 100_000_000
    return message


def test_kinematics_and_locomotion(tmp_path):
    session = Session(tmp_path, False)
    try:
        session.start()
        session.speed(session.linear, 0.0)
        assert session.frame(required=False) is None
        session.input.publish(foot_message())
        session.wait(lambda: len(session.trajectories) == 1, 'valid foot target not converted')
        assert list(session.trajectories[-1].points[0].positions) == pytest.approx(STAND, abs=0.001)

        invalid = [foot_message() for _ in range(5)]
        invalid[0].legs[2].leg_index = 1
        invalid[1].legs[3].leg_index = 4
        invalid[2].duration.nanosec = 0
        invalid[3].legs[0].radial_coordinate = 1.0
        invalid[4].legs[1].angular_coordinate = float('nan')
        for message in invalid:
            session.input.publish(message)
            session.quiet(0.05)
            assert len(session.trajectories) == 1
        session.speed(session.linear, float('nan'), False)
        session.speed(session.angular, 1.0, False)
        session.speed(session.linear, 0.001, False)  # exceeds joint speed
        assert session.frame(required=False) is None

        session.speed(session.linear, 0.0004)
        first = session.frame()
        session.quiet(0.15)
        count = len(session.trajectories)
        session.quiet(0.15)
        assert len(session.trajectories) == count  # paused ROS clock
        for _ in range(70):
            last = session.frame()
        assert max(abs(a - b) for a, b in zip(first, last)) > 0.001
        session.speed(session.linear, 0.0004)
        for _ in range(20):
            session.frame()
        session.speed(session.linear, -0.0004)
        for _ in range(460):
            session.frame()
        session.speed(session.angular, 0.008)
        for _ in range(460):
            session.frame()
        stop_and_check(session)
    finally:
        session.close()


def stop_and_check(session, max_samples=245):
    session.speed(session.linear, 0.0)
    last = None
    for _ in range(max_samples):
        frame = session.frame(required=False)
        if frame is None:
            break
        last = frame
    else:
        pytest.fail('locomotion did not stop')
    assert last == pytest.approx(STAND, abs=0.001)
    for _ in range(5):
        assert session.frame(required=False) is None
    print(f'{len(session.trajectories)} joint trajectories, maximum delta {session.max_joint_delta:.8f} rad')


def test_servo_stream(tmp_path):
    try:
        get_package_share_directory('servo_node')
    except PackageNotFoundError:
        pytest.skip('servo_node is tested in the simulation integration workspace')

    session = Session(tmp_path, True)
    try:
        session.start()
        for client, speed in ((session.linear, 0.0004), (session.linear, -0.0004),
                              (session.angular, 0.008), (session.angular, -0.008)):
            session.speed(client, speed)
            for index in range(450):
                # Exercise a 10 ms variation in the arrival interval of successive commands.
                session.frame(90_000_000 if index % 2 else 110_000_000)
            # A delayed tick followed by an early tick must not shorten a move.
            session.frame(150_000_000)
            assert session.frame(50_000_000, required=False) is None
            session.frame()
        stop_and_check(session)
        # A speed near the gait limit must still allow a complete stop.
        session.speed(session.linear, 0.000438)
        for _ in range(450):
            session.frame()
        stop_and_check(session)
        assert 'Rejected command:' not in (tmp_path / 'servo.log').read_text()
    finally:
        session.close()


def test_default_interval(tmp_path):
    try:
        get_package_share_directory('servo_node')
    except PackageNotFoundError:
        pytest.skip('servo_node is tested in the simulation integration workspace')

    session = Session(tmp_path, True, interval_ns=20_000_000, velocity=10.0)
    try:
        session.start()
        for client, speed, frames, stop_samples in (
                (session.linear, 0.01, 100, 66),
                (session.linear, -0.01, 100, 66),
                (session.linear, 0.08, 100, 32),
                (session.linear, -0.08, 100, 32),
                (session.angular, 0.08, 250, 180),
                (session.angular, -0.08, 250, 180)):
            session.speed(client, speed)
            for _ in range(frames):
                session.frame()
            stop_and_check(session, max_samples=stop_samples)
        assert 'Rejected command:' not in (tmp_path / 'servo.log').read_text()
    finally:
        session.close()


def test_cmd_vel_launch(tmp_path):
    session = Session(tmp_path, False)
    try:
        session.start(enable_cmd_vel=True)
        publisher = session.node.create_publisher(Twist, '/cmd_vel', 1)
        session.wait(lambda: publisher.get_subscription_count() == 1, 'cmd_vel subscription unavailable')
        # Ensure the adapter has received the nonzero ROS clock before its first command.
        for _ in range(3):
            assert session.frame(required=False) is None
        message = Twist()
        message.linear.x = 0.0004
        publisher.publish(message)
        session.quiet(0.15)
        for _ in range(12):
            session.frame()
            publisher.publish(message)
            session.quiet(0.01)
        last = None
        for index in range(250):
            frame = session.frame(required=index < 190)
            if frame is None:
                break
            last = frame
        else:
            pytest.fail('cmd_vel timeout did not stop locomotion')
        assert last == pytest.approx(STAND, abs=0.001)
        assert session.frame(required=False) is None
    finally:
        session.close()


@pytest.mark.parametrize('bad_config', ['joint_names', 'missing_limit', 'standing_pose'])
def test_invalid_configuration(tmp_path, bad_config):
    servo, limits = write_config(tmp_path)
    data = yaml.safe_load(servo.read_text())
    if bad_config == 'joint_names':
        data['servo_node']['ros__parameters']['joints'][0] = 'unknown_joint'
        expected = 'unknown_joint'
    elif bad_config == 'missing_limit':
        bounds = yaml.safe_load(limits.read_text())
        del bounds[JOINTS[3]]
        limits.write_text(yaml.safe_dump(bounds))
        expected = JOINTS[3]
    else:
        data['servo_node']['ros__parameters']['standing_pose'][0] = 2.0
        expected = 'invalid standing pose: leg 0'
    servo.write_text(yaml.safe_dump(data))

    environment = dict(os.environ, ROS_DOMAIN_ID=str(200 + os.getpid() % 20),
                       ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    process = subprocess.Popen(['ros2', 'launch', 'catix_kinematics', 'locomotion.launch.py',
                                f'servo_config:={servo}', f'joint_limits:={limits}'],
                               env=environment, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                               text=True, start_new_session=True)
    try:
        output, _ = process.communicate(timeout=10)
        assert expected in output, output
    finally:
        if process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
            process.wait(timeout=5)
