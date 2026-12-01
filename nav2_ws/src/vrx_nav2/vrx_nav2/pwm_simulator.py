"""Gazebo-only actuator driver consuming PWM pulse-width commands."""
import time
from functools import partial

from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from std_msgs.msg import Float64

from .core import PwmMapping


class PwmSimulator(Node):
    def __init__(self):
        super().__init__('pwm_simulator')
        self.declare_parameter('pwm_min_us', 1100.)
        self.declare_parameter('pwm_neutral_us', 1500.)
        self.declare_parameter('pwm_max_us', 1900.)
        self.mapping = PwmMapping(self.get_parameter('pwm_min_us').value,
                                  self.get_parameter('pwm_neutral_us').value,
                                  self.get_parameter('pwm_max_us').value)
        self.commands = {}
        self.force = {}
        self.steering = {}
        for side in ('left', 'right'):
            self.force[side] = self.create_publisher(Float64, f'/wamv/thrusters/{side}/thrust', 10)
            self.steering[side] = self.create_publisher(Float64, f'/wamv/thrusters/{side}/pos', 10)
            self.create_subscription(Float64, f'/wamv/thrusters/{side}/pwm',
                                     partial(self.on_pwm, side), 10)
        self.create_timer(.05, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def on_pwm(self, side, msg):
        self.commands[side] = (msg.data, time.monotonic())

    def neutral(self):
        for publisher in self.force.values():
            publisher.publish(Float64(data=0.))

    def tick(self):
        now = time.monotonic()
        fresh = len(self.commands) == 2 and all(now-stamp < 1. for _, stamp in self.commands.values())
        for side in self.force:
            force = self.mapping.to_force(self.commands[side][0]) if fresh else 0.
            self.force[side].publish(Float64(data=force))
            self.steering[side].publish(Float64(data=0.))


def main():
    from .runtime import spin
    spin(PwmSimulator)
