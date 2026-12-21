import os
import signal
import subprocess
import time

import rclpy
from catix_messages.srv import SetSpeed
from geometry_msgs.msg import Twist
from rclpy.executors import SingleThreadedExecutor
from rclpy.task import Future
from rosgraph_msgs.msg import Clock


class Session:
    def __init__(self, path):
        os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
        domain = 80 + os.getpid() % 30
        self.context = rclpy.context.Context()
        rclpy.init(context=self.context, domain_id=domain)
        self.node = rclpy.create_node('cmd_vel_test', context=self.context)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.calls = []
        self.delay = None
        self.reject = False
        self.services = [self.service(False), self.service(True)]
        self.publisher = self.node.create_publisher(Twist, '/cmd_vel', 1)
        self.clock = self.node.create_publisher(Clock, '/clock', 10)
        self.time_ns = 0
        self.path = path
        with path.open('w') as log:
            self.process = subprocess.Popen(
                ['ros2', 'run', 'catix_kinematics', 'cmd_vel_adapter', '--ros-args', '-p', 'use_sim_time:=true'],
                env=dict(os.environ, ROS_DOMAIN_ID=str(domain)), stdout=log, stderr=subprocess.STDOUT,
                start_new_session=True)

    def service(self, angular):
        async def callback(request, response):
            self.calls.append((angular, request.speed))
            if self.delay is not None:
                gate = self.delay
                self.delay = None
                await gate
            response.success = not self.reject
            self.reject = False
            response.message = 'test response'
            return response

        name = '/locomotion/set_angular_speed' if angular else '/locomotion/set_linear_speed'
        return self.node.create_service(SetSpeed, name, callback)

    def spin(self, duration=0.1):
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            assert self.process.poll() is None, self.path.read_text()
            self.executor.spin_once(timeout_sec=0.01)

    def wait(self, predicate):
        deadline = time.monotonic() + 5.0
        while not predicate() and time.monotonic() < deadline:
            self.spin(0.01)
        assert predicate(), (self.calls, self.path.read_text())

    def tick(self, milliseconds):
        self.time_ns += milliseconds * 1_000_000
        message = Clock()
        message.clock.sec, message.clock.nanosec = divmod(self.time_ns, 1_000_000_000)
        self.clock.publish(message)
        self.spin()

    def twist(self, linear=0.0, angular=0.0, lateral=0.0):
        message = Twist()
        message.linear.x = linear
        message.linear.y = lateral
        message.angular.z = angular
        self.publisher.publish(message)
        self.spin()

    def expect(self, calls):
        self.wait(lambda: len(self.calls) >= len(calls))
        self.spin()
        assert self.calls == calls

    def close(self):
        if self.process.poll() is None:
            os.killpg(self.process.pid, signal.SIGINT)
            self.process.wait(timeout=10)
        self.executor.shutdown()
        self.node.destroy_node()
        self.context.shutdown()


def test_cmd_vel_adapter(tmp_path):
    session = Session(tmp_path / 'adapter.log')
    try:
        session.wait(lambda: session.publisher.get_subscription_count() == 1
                     and session.clock.get_subscription_count() == 1)
        session.tick(1000)
        session.tick(100)
        session.tick(100)
        session.expect([])

        expected = []
        for linear, angular in ((0.0004, 0.0), (-0.0004, 0.0), (0.0, 0.008), (0.0, -0.008)):
            session.twist(linear, angular)
            expected.append((angular != 0.0, angular or linear))
            session.expect(expected)
        session.tick(400)
        session.expect(expected)
        session.twist(angular=-0.008)
        session.tick(400)
        session.expect(expected)
        session.tick(100)
        expected.append((False, 0.0))
        session.expect(expected)
        session.tick(1000)
        session.twist()
        session.expect(expected)

        gate = Future(executor=session.executor)
        session.delay = gate
        session.twist(linear=0.0004)
        expected.append((False, 0.0004))
        session.expect(expected)
        session.twist(angular=0.008)
        session.twist(linear=-0.0004)
        session.expect(expected)
        gate.set_result(None)
        expected.append((False, -0.0004))
        session.expect(expected)
        session.spin(0.6)  # paused ROS clock: wall time is not the timeout
        session.expect(expected)
        session.twist()
        expected.append((False, 0.0))
        session.expect(expected)

        for invalid in ((0.0004, 0.008, 0.0), (0.0, 0.0, 1.0), (float('nan'), 0.0, 0.0),
                        (0.0, float('inf'), 0.0)):
            session.twist(linear=0.0004)
            expected.append((False, 0.0004))
            session.expect(expected)
            session.twist(*invalid)
            expected.append((False, 0.0))
            session.expect(expected)

        # While the first request is held, only the newest target may survive.
        gate = Future(executor=session.executor)
        session.delay = gate
        session.twist(linear=0.0004)
        expected.append((False, 0.0004))
        session.expect(expected)
        session.twist(angular=0.008)
        session.twist(linear=-0.0004)
        session.expect(expected)
        session.tick(500)
        gate.set_result(None)
        expected.append((False, 0.0))
        session.expect(expected)

        # An application-level rejection requires a stop, never a repeated move.
        session.reject = True
        session.twist(angular=0.008)
        expected.append((True, 0.008))
        session.tick(100)
        expected.append((False, 0.0))
        session.expect(expected)
        for _ in range(5):
            session.twist(angular=0.008)
            session.tick(100)
        session.expect(expected)
        session.twist()
        session.twist(angular=0.008)
        expected.append((True, 0.008))
        session.expect(expected)
        session.twist()
        expected.append((False, 0.0))
        session.expect(expected)

        # After loss of the service, an outdated move must not run on reconnect.
        session.node.destroy_service(session.services[1])
        session.spin(0.5)
        session.twist(angular=-0.008)
        session.tick(100)
        expected.append((False, 0.0))
        session.expect(expected)
        session.services[1] = session.service(True)
        session.tick(1000)
        session.expect(expected)
        session.twist(angular=-0.008)
        expected.append((True, -0.008))
        session.expect(expected)
        session.node.destroy_service(session.services[1])
        session.spin(0.5)
        session.tick(100)
        expected.append((False, 0.0))
        session.expect(expected)
        session.services[1] = session.service(True)
        session.tick(1000)
        session.expect(expected)
    finally:
        session.close()
