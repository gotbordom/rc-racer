#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2025 Anthony Tracy
# SPDX-License-Identifier: MIT

"""
Simulated sensor adapter: the simulator's stand-in for the sensor drivers.

Gazebo's sensors are noise-free. This node takes their output on /sim/truth/*,
adds realistic noise, sets covariances from the same noise config, and
publishes the ICD-SNS-GNC topics (/imu, /navsat, /wheel/odom) - the way real
drivers set covariances from the sensor datasheet.

The IMU is the exception: Gazebo's samples acceleration at single instants
and misses contact impulses (ICD-VEH-TST DEV-07). Its raw output comes in on
/sim/gazebo/imu, and this node publishes the IMU truth on /sim/truth/imu:
Gazebo's gyro and orientation, with the acceleration an ideal (continuously
sensing) accelerometer would read, derived from the body's true motion
(/sim/truth/body_odom). Until that is available, Gazebo's own is used.

Noise is added here rather than in Gazebo because Fortress' NavSat sensor
applies its horizontal noise in degrees, and the Ackermann odometry has no
noise model at all. Logic lives in rc_racer_simulation.sensor_noise.
"""

import copy

import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Imu, NavSatFix, NavSatStatus
from tf2_ros import Buffer, TransformException, TransformListener

from rc_racer_simulation.sensor_noise import (
    GaussMarkov,
    ImuNoise,
    NavSatNoise,
    TruthAccelerometer,
    WheelOdomNoise,
    imu_covariances,
    make_rng,
    navsat_covariance,
    offset_geodetic,
    perturb_orientation,
    validate,
    wheel_odom_covariances,
)


def _stamp_seconds(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


class SensorAdapterNode(Node):
    """Adds noise and covariance to simulated sensor data."""

    def __init__(self):
        super().__init__('sensor_adapter')
        seed = self.declare_parameter('seed', 0).value
        self._rng = make_rng(seed)

        self._imu = validate(ImuNoise(
            self._param('imu.angular_velocity_stddev', 0.005),
            self._param('imu.linear_acceleration_stddev', 0.05),
            self._param('imu.orientation_roll_pitch_stddev', 0.02),
            self._param('imu.orientation_yaw_stddev', 0.05),
        ))
        self._navsat = validate(NavSatNoise(
            self._param('navsat.horizontal_stddev', 2.0),
            self._param('navsat.vertical_stddev', 4.0),
            self._param('navsat.correlation_time', 30.0),
        ))
        self._wheel = validate(WheelOdomNoise(
            self._param('wheel_odom.linear_x_stddev', 0.02),
            self._param('wheel_odom.unprovided_variance', 1.0e6),
        ))

        self._imu_cov = imu_covariances(self._imu)
        self._navsat_cov = navsat_covariance(self._navsat)
        self._wheel_pose_cov, self._wheel_twist_cov = wheel_odom_covariances(self._wheel)

        gm = self._navsat
        self._gps_error = [GaussMarkov(gm.horizontal_stddev, gm.correlation_time, self._rng),
                           GaussMarkov(gm.horizontal_stddev, gm.correlation_time, self._rng),
                           GaussMarkov(gm.vertical_stddev, gm.correlation_time, self._rng)]
        self._last_gps_stamp = None

        # Ideal accelerometer from the body's true motion (DEV-07). Built once
        # the IMU mount is known from TF.
        self._accel_from_truth = self.declare_parameter('imu.acceleration_from_truth', True).value
        self._gravity = self._param('imu.gravity', 9.8)  # Gazebo's default world gravity
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._truth_accel = None
        self._warned_no_truth_accel = False

        qos = qos_profile_sensor_data
        self._imu_pub = self.create_publisher(Imu, '/imu', qos)
        self._imu_truth_pub = self.create_publisher(Imu, '/sim/truth/imu', qos)
        self._navsat_pub = self.create_publisher(NavSatFix, '/navsat', qos)
        self._wheel_pub = self.create_publisher(Odometry, '/wheel/odom', qos)
        self.create_subscription(Imu, '/sim/gazebo/imu', self._on_imu, qos)
        self.create_subscription(Odometry, '/sim/truth/body_odom', self._on_body_odom, qos)
        self.create_subscription(NavSatFix, '/sim/truth/navsat', self._on_navsat, qos)
        self.create_subscription(Odometry, '/sim/truth/wheel_odom', self._on_wheel_odom, qos)
        self.get_logger().info(
            f'Sensor noise: {self._imu}, {self._navsat}, {self._wheel} (seed {seed})')

    def _param(self, name, default):
        return float(self.declare_parameter(name, default).value)

    def _gauss(self, stddev):
        return self._rng.gauss(0.0, stddev) if stddev > 0 else 0.0

    def _on_body_odom(self, msg):
        if not self._accel_from_truth:
            return
        if self._truth_accel is None:
            try:
                mount = self._tf_buffer.lookup_transform(
                    msg.child_frame_id, 'imu_link', Time()).transform.translation
            except TransformException:
                return  # robot_state_publisher not up yet
            self._truth_accel = TruthAccelerometer((mount.x, mount.y, mount.z), self._gravity)
            self.get_logger().info(
                f'IMU acceleration from true motion; mount ({mount.x:.3f}, {mount.y:.3f}, '
                f'{mount.z:.3f}) m from {msg.child_frame_id}')
        q = msg.pose.pose.orientation
        lin, ang = msg.twist.twist.linear, msg.twist.twist.angular
        self._truth_accel.add_motion(
            _stamp_seconds(msg), (q.x, q.y, q.z, q.w), (lin.x, lin.y, lin.z), (ang.x, ang.y, ang.z))

    def _on_imu(self, msg):
        if self._accel_from_truth:
            # The average over the time since the last IMU sample, so every
            # change in the true velocity is counted exactly once.
            force = self._truth_accel.read() if self._truth_accel else None
            if force is not None:
                a = msg.linear_acceleration
                a.x, a.y, a.z = force
            elif not self._warned_no_truth_accel:
                self._warned_no_truth_accel = True
                self.get_logger().info('No true body motion yet: using Gazebo\'s IMU acceleration')
        self._imu_truth_pub.publish(copy.deepcopy(msg))
        n = self._imu
        g, a = n.angular_velocity_stddev, n.linear_acceleration_stddev
        msg.angular_velocity.x += self._gauss(g)
        msg.angular_velocity.y += self._gauss(g)
        msg.angular_velocity.z += self._gauss(g)
        msg.linear_acceleration.x += self._gauss(a)
        msg.linear_acceleration.y += self._gauss(a)
        msg.linear_acceleration.z += self._gauss(a)
        q = msg.orientation
        q.x, q.y, q.z, q.w = perturb_orientation(
            (q.x, q.y, q.z, q.w),
            self._gauss(n.orientation_roll_pitch_stddev),
            self._gauss(n.orientation_roll_pitch_stddev),
            self._gauss(n.orientation_yaw_stddev))
        (msg.orientation_covariance, msg.angular_velocity_covariance,
         msg.linear_acceleration_covariance) = self._imu_cov
        self._imu_pub.publish(msg)

    def _on_navsat(self, msg):
        stamp = _stamp_seconds(msg)
        dt = 0.0 if self._last_gps_stamp is None else stamp - self._last_gps_stamp
        self._last_gps_stamp = stamp
        north, east, up = (e.step(dt) for e in self._gps_error)

        if msg.status.status != NavSatStatus.STATUS_NO_FIX:
            msg.latitude, msg.longitude = offset_geodetic(msg.latitude, msg.longitude, north, east)
            msg.altitude += up
        msg.position_covariance = self._navsat_cov
        msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
        self._navsat_pub.publish(msg)

    def _on_wheel_odom(self, msg):
        msg.twist.twist.linear.x += self._gauss(self._wheel.linear_x_stddev)
        msg.pose.covariance = self._wheel_pose_cov
        msg.twist.covariance = self._wheel_twist_cov
        self._wheel_pub.publish(msg)


def main():
    """Run the sensor adapter node."""
    rclpy.init()
    node = SensorAdapterNode()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        # Shutdown was requested (SIGINT/SIGTERM): the context is already
        # going away. Do not destroy the node or shut rclpy down again:
        # tearing down entities (notably the TF listener's subscriptions
        # and the tf2 buffer) against a dead context segfaults in the C
        # extension (#12). The process is exiting; the OS reclaims it.
        return
    except RuntimeError:
        # A message take that races the shutdown raises here; only a
        # failure while ROS is still running is a real error.
        if rclpy.ok():
            raise
        # Shutdown raced the take: same as above, just exit.
        return
    # Orderly exit (spin returned without a shutdown request): stop the
    # executor first so no subscription callback can still be running
    # inside the C extension while the node is torn down, then destroy
    # the node and shut rclpy down.
    executor.shutdown()
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
