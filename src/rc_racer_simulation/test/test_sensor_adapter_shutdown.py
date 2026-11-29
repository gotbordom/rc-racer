# SPDX-FileCopyrightText: 2025 Anthony Tracy
# SPDX-License-Identifier: MIT

"""Unit tests for the sensor adapter's shutdown path (#12).

The adapter segfaulted (-11) at shutdown: main() destroyed the node and
shut rclpy down after SIGINT had already torn the context down, tearing
down the TF listener's subscriptions and the tf2 buffer against a dead
context. The fix is to exit without destroying anything once shutdown has
started, and on an orderly exit to stop the executor before destroying
the node so no callback can still be running in the C extension.

These tests stub rclpy / tf2_ros / the message packages (the node itself
is the only ROS-dependent code under test) so they run without ROS, like
test_sensor_noise.py. They drive main() through a fake executor whose
spin() raises what a real shutdown would raise.
"""

import importlib.util
import os
import sys
import types

import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

CALLS = []  # ordered record of teardown-relevant calls
SPIN_BEHAVIOUR = None  # exception instance spin() raises, or None to return
ROS_OK = True


class _Param:
    """Stand-in for a declared parameter; only .value is used."""

    def __init__(self, value):
        self.value = value


class _Logger:
    def info(self, *args, **kwargs):
        pass


class _FakeNode:
    """Stand-in for rclpy.node.Node; records teardown calls."""

    def __init__(self, name):
        self._name = name

    def declare_parameter(self, name, default):
        return _Param(default)

    def create_publisher(self, *args, **kwargs):
        return object()

    def create_subscription(self, *args, **kwargs):
        return object()

    def get_logger(self):
        return _Logger()

    def destroy_node(self):
        CALLS.append('destroy_node')


class _FakeExecutor:
    """Stand-in for rclpy SingleThreadedExecutor."""

    def __init__(self):
        CALLS.append('executor_created')

    def add_node(self, node):
        CALLS.append('add_node')

    def spin(self):
        CALLS.append('spin')
        if SPIN_BEHAVIOUR is not None:
            raise SPIN_BEHAVIOUR

    def shutdown(self):
        CALLS.append('executor.shutdown')


class _ExternalShutdownException(Exception):
    pass


class _TransformException(Exception):
    pass


class _Buffer:
    pass


class _TransformListener:
    def __init__(self, buffer, node):
        self._buffer = buffer
        self._node = node


def _install_stubs():
    """Install stub modules for everything sensor_adapter_node imports from ROS."""
    rclpy = types.ModuleType('rclpy')
    rclpy.init = lambda *a, **k: CALLS.append('rclpy.init')
    rclpy.ok = lambda: ROS_OK
    rclpy.try_shutdown = lambda *a, **k: CALLS.append('rclpy.try_shutdown')
    rclpy.spin = lambda node: _FakeExecutor().spin()

    executors = types.ModuleType('rclpy.executors')
    executors.ExternalShutdownException = _ExternalShutdownException
    executors.SingleThreadedExecutor = _FakeExecutor

    node_mod = types.ModuleType('rclpy.node')
    node_mod.Node = _FakeNode

    qos_mod = types.ModuleType('rclpy.qos')
    qos_mod.qos_profile_sensor_data = object()

    time_mod = types.ModuleType('rclpy.time')
    time_mod.Time = object

    tf2_ros = types.ModuleType('tf2_ros')
    tf2_ros.Buffer = _Buffer
    tf2_ros.TransformException = _TransformException
    tf2_ros.TransformListener = _TransformListener

    nav_msgs = types.ModuleType('nav_msgs')
    nav_msgs_msg = types.ModuleType('nav_msgs.msg')
    nav_msgs_msg.Odometry = object
    nav_msgs.msg = nav_msgs_msg

    sensor_msgs = types.ModuleType('sensor_msgs')
    sensor_msgs_msg = types.ModuleType('sensor_msgs.msg')
    sensor_msgs_msg.Imu = object
    sensor_msgs_msg.NavSatFix = object
    sensor_msgs_msg.NavSatStatus = type(
        'NavSatStatus', (), {'STATUS_NO_FIX': -1})
    sensor_msgs.msg = sensor_msgs_msg

    for name, mod in [
        ('rclpy', rclpy),
        ('rclpy.executors', executors),
        ('rclpy.node', node_mod),
        ('rclpy.qos', qos_mod),
        ('rclpy.time', time_mod),
        ('tf2_ros', tf2_ros),
        ('nav_msgs', nav_msgs),
        ('nav_msgs.msg', nav_msgs_msg),
        ('sensor_msgs', sensor_msgs),
        ('sensor_msgs.msg', sensor_msgs_msg),
    ]:
        sys.modules[name] = mod


_install_stubs()

_NODE_PATH = os.path.join(
    os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
    'scripts', 'sensor_adapter_node.py')


def _load_node_module():
    spec = importlib.util.spec_from_file_location(
        'sensor_adapter_node_under_test', _NODE_PATH)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


node_module = _load_node_module()


@pytest.fixture(autouse=True)
def _reset():
    global SPIN_BEHAVIOUR, ROS_OK
    CALLS.clear()
    SPIN_BEHAVIOUR = None
    ROS_OK = True
    yield
    CALLS.clear()


def _run_main_with_spin(behaviour, ros_ok=True):
    global SPIN_BEHAVIOUR, ROS_OK
    SPIN_BEHAVIOUR = behaviour
    ROS_OK = ros_ok
    node_module.main()


class TestShutdownSkipsTeardown:
    """Once shutdown has started, main() exits without destroying anything."""

    def test_sigint_skips_teardown(self):
        _run_main_with_spin(_ExternalShutdownException())
        assert 'destroy_node' not in CALLS
        assert 'rclpy.try_shutdown' not in CALLS
        assert 'executor.shutdown' not in CALLS

    def test_keyboard_interrupt_skips_teardown(self):
        _run_main_with_spin(KeyboardInterrupt())
        assert 'destroy_node' not in CALLS
        assert 'rclpy.try_shutdown' not in CALLS
        assert 'executor.shutdown' not in CALLS

    def test_take_racing_shutdown_skips_teardown(self):
        # The RuntimeError from a message take racing shutdown (b229724):
        # ROS is already down, so there is nothing safe left to destroy.
        _run_main_with_spin(RuntimeError('take failed'), ros_ok=False)
        assert 'destroy_node' not in CALLS
        assert 'rclpy.try_shutdown' not in CALLS
        assert 'executor.shutdown' not in CALLS


class TestOrderlyExit:
    """A spin() that returns normally still tears down, executor first."""

    def test_runtime_error_while_running_reraises(self):
        with pytest.raises(RuntimeError):
            _run_main_with_spin(RuntimeError('boom'), ros_ok=True)

    def test_clean_exit_shuts_executor_down_before_destroying_node(self):
        _run_main_with_spin(None)
        assert CALLS.index('executor.shutdown') < CALLS.index('destroy_node')
        assert CALLS.index('destroy_node') < CALLS.index('rclpy.try_shutdown')
