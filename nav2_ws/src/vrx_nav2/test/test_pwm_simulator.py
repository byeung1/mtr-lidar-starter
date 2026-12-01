import time
from unittest.mock import Mock

import pytest

rclpy = pytest.importorskip('rclpy')
from std_msgs.msg import Float64
from vrx_nav2.pwm_simulator import PwmSimulator


def test_pwm_simulation_driver_and_command_loss():
    rclpy.init(domain_id=88)
    node = PwmSimulator()
    try:
        node.force = {side: Mock() for side in ('left', 'right')}
        node.steering = {side: Mock() for side in ('left', 'right')}
        node.tick()
        assert all(pub.publish.call_args.args[0].data == 0. for pub in node.force.values())
        node.on_pwm('left', Float64(data=1900.))
        node.on_pwm('right', Float64(data=1100.))
        node.tick()
        assert node.force['left'].publish.call_args.args[0].data == 180.
        assert node.force['right'].publish.call_args.args[0].data == -100.
        node.commands['left'] = (1900., time.monotonic()-2.)
        node.tick()
        assert all(pub.publish.call_args.args[0].data == 0. for pub in node.force.values())
        node.on_pwm('left', Float64(data=1500.))
        node.on_pwm('right', Float64(data=1500.))
        node.tick()
        assert all(pub.publish.call_args.args[0].data == 0. for pub in node.force.values())
    finally:
        node.destroy_node()
        rclpy.shutdown()
