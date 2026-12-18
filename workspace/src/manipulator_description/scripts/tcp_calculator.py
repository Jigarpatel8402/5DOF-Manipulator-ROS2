#!/usr/bin/env python3
"""Dynamic Tool Centre Point (TCP) calculator for the 5+1 DOF manipulator.

The TCP is defined geometrically as the intersection of

    * the extended Y axis of the reference frame ``end1``  (fixed to the last arm link), and
    * the extended X axis of the reference frame ``end2``  (fixed to a moving gripper jaw).

Because ``end2`` moves with the gripper, the intersection point moves relative to ``end1``.
Everything is computed from the TF tree, which is driven by the *measured* joint states
(``/joint_states`` -> robot_state_publisher -> TF), never from commanded gripper values.

Published interfaces
--------------------
  /tcp/position      geometry_msgs/PointStamped   TCP position in ``base_link``
  /tcp/pose          geometry_msgs/PoseStamped    TCP pose in ``base_link`` (orientation = end1)
  /tcp/offset        geometry_msgs/PointStamped   TCP position in ``end1`` (the dynamic offset)
  /tcp/status        diagnostic_msgs/DiagnosticStatus   OK / ERROR + numerical details
  TF                 end1 -> tcp_dynamic          (dynamic transform, identity rotation)

MoveIt 2 helper (optional, topic based)
---------------------------------------
  /tcp/target_pose       (sub) geometry_msgs/PoseStamped   desired TCP pose
  /tcp/end1_target_pose  (pub) geometry_msgs/PoseStamped   pose ``end1`` must have to put the TCP there
                                                           (valid for the gripper opening at that moment)

If the two axes are parallel / nearly parallel, skew (do not meet), or the TF data is missing or
stale, NOTHING is published on /tcp/position, /tcp/pose, /tcp/offset or TF. /tcp/status reports the
reason and the node logs a throttled warning.

Parameters (all can be overridden with ``--ros-args -p name:=value``)
  base_frame, ref_frame, axis_frame, tcp_frame, end1_axis, end2_axis, publish_rate,
  parallel_sin_tolerance, skew_tolerance, max_distance, max_age, tf_timeout
"""
from dataclasses import dataclass
from typing import Optional, Tuple

import numpy as np
import rclpy
from diagnostic_msgs.msg import DiagnosticStatus, KeyValue
from geometry_msgs.msg import PointStamped, PoseStamped, TransformStamped
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import (Buffer, ConnectivityException, ExtrapolationException, LookupException,
                     TransformBroadcaster, TransformListener)

# --------------------------------------------------------------------------------------------
# Pure math (no ROS): easy to unit-test
# --------------------------------------------------------------------------------------------
_AXES = {'x': (1.0, 0.0, 0.0), 'y': (0.0, 1.0, 0.0), 'z': (0.0, 0.0, 1.0)}


def axis_vector(name: str) -> np.ndarray:
    """'x', 'y', 'z' or with a sign ('-x', '+y') -> unit vector."""
    s = name.strip().lower()
    sign = -1.0 if s.startswith('-') else 1.0
    s = s.lstrip('+-')
    if s not in _AXES:
        raise ValueError(f"axis must be one of x, y, z (optionally signed), got '{name}'")
    return sign * np.array(_AXES[s])


def quat_to_matrix(x: float, y: float, z: float, w: float) -> np.ndarray:
    n = x * x + y * y + z * z + w * w
    if n < 1e-12:
        raise ValueError('zero-length quaternion')
    s = 2.0 / n
    xx, yy, zz = x * x * s, y * y * s, z * z * s
    xy, xz, yz = x * y * s, x * z * s, y * z * s
    wx, wy, wz = w * x * s, w * y * s, w * z * s
    return np.array([[1 - yy - zz, xy - wz, xz + wy],
                     [xy + wz, 1 - xx - zz, yz - wx],
                     [xz - wy, yz + wx, 1 - xx - yy]])


def matrix_to_quat(R: np.ndarray) -> Tuple[float, float, float, float]:
    """Rotation matrix -> quaternion (x, y, z, w), numerically stable (Shepperd)."""
    t = np.trace(R)
    if t > 0.0:
        s = 2.0 * np.sqrt(t + 1.0)
        w, x, y, z = 0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = 2.0 * np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2])
        w, x, y, z = (R[2, 1] - R[1, 2]) / s, 0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = 2.0 * np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2])
        w, x, y, z = (R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s
    else:
        s = 2.0 * np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1])
        w, x, y, z = (R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s
    q = np.array([x, y, z, w])
    q /= np.linalg.norm(q)
    return float(q[0]), float(q[1]), float(q[2]), float(q[3])


def transform_to_matrix(tf: TransformStamped) -> np.ndarray:
    t, q = tf.transform.translation, tf.transform.rotation
    M = np.eye(4)
    M[:3, :3] = quat_to_matrix(q.x, q.y, q.z, q.w)
    M[:3, 3] = (t.x, t.y, t.z)
    return M


@dataclass
class Intersection:
    valid: bool
    reason: str = 'ok'
    point: Optional[np.ndarray] = None   # TCP in the common frame (mid-point of the closest points)
    s: float = float('nan')              # signed distance along axis 1 from its origin
    t: float = float('nan')              # signed distance along axis 2 from its origin
    gap: float = float('nan')            # distance between the two closest points (0 = real intersection)
    sin_angle: float = float('nan')      # |sin| of the angle between the axes


def intersect_axes(p1, d1, p2, d2, sin_tol: float, skew_tol: float, max_dist: float) -> Intersection:
    """Intersection of the lines ``p1 + s*d1`` and ``p2 + t*d2`` (both in the same frame).

    Invalid (never a guess) if the lines are parallel / nearly parallel (|sin angle| < sin_tol),
    skew (closest points further apart than skew_tol), the data is not finite, or the
    intersection lies further than max_dist from either origin.
    """
    p1, d1, p2, d2 = (np.asarray(v, float) for v in (p1, d1, p2, d2))
    if not all(np.all(np.isfinite(v)) for v in (p1, d1, p2, d2)):
        return Intersection(False, 'non-finite values in transform')
    n1, n2 = np.linalg.norm(d1), np.linalg.norm(d2)
    if n1 < 1e-9 or n2 < 1e-9:
        return Intersection(False, 'zero-length axis direction')
    d1, d2 = d1 / n1, d2 / n2

    cross = np.cross(d1, d2)
    sin = float(np.linalg.norm(cross))
    if sin < sin_tol:
        return Intersection(False, f'axes parallel or nearly parallel (|sin|={sin:.2e} < {sin_tol:.2e})',
                            sin_angle=sin)
    w = p2 - p1
    s = float(np.dot(np.cross(w, d2), cross) / (sin * sin))
    t = float(np.dot(np.cross(w, d1), cross) / (sin * sin))
    c1, c2 = p1 + s * d1, p2 + t * d2
    gap = float(np.linalg.norm(c1 - c2))
    if gap > skew_tol:
        return Intersection(False, f'axes are skew: closest-point gap {gap * 1e3:.3f} mm > {skew_tol * 1e3:.3f} mm',
                            s=s, t=t, gap=gap, sin_angle=sin)
    if abs(s) > max_dist or abs(t) > max_dist:
        return Intersection(False, f'intersection implausibly far (|s|={abs(s):.3f} m, |t|={abs(t):.3f} m '
                            f'> {max_dist:.3f} m)', s=s, t=t, gap=gap, sin_angle=sin)
    return Intersection(True, 'ok', 0.5 * (c1 + c2), s, t, gap, sin)


def tcp_target_to_end1_target(T_base_tcp: np.ndarray, offset_end1: np.ndarray) -> np.ndarray:
    """Pose end1 must take so that the TCP reaches T_base_tcp.

    The TCP frame has the SAME orientation as end1 and sits at ``offset_end1`` (in end1 coordinates), so
    T_end1_tcp = [I | offset] and T_base_end1 = T_base_tcp * inverse(T_end1_tcp).
    """
    T_end1_tcp = np.eye(4)
    T_end1_tcp[:3, 3] = offset_end1
    return T_base_tcp @ np.linalg.inv(T_end1_tcp)


# --------------------------------------------------------------------------------------------
# ROS 2 node
# --------------------------------------------------------------------------------------------
class TcpCalculator(Node):
    def __init__(self):
        super().__init__('tcp_calculator')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('ref_frame', 'end1')
        self.declare_parameter('axis_frame', 'end2')
        self.declare_parameter('tcp_frame', 'tcp_dynamic')
        self.declare_parameter('end1_axis', 'y')       # axis of ref_frame used for the intersection
        self.declare_parameter('end2_axis', 'x')       # axis of axis_frame used for the intersection
        self.declare_parameter('publish_rate', 50.0)   # Hz (max rate; one output per new TF stamp)
        self.declare_parameter('parallel_sin_tolerance', 0.01)  # reject if |sin(angle between axes)| < this
        self.declare_parameter('skew_tolerance', 5e-4)          # m, max closest-point gap accepted as "intersecting"
        self.declare_parameter('max_distance', 0.5)             # m, sanity limit on |s| and |t|
        self.declare_parameter('max_age', 1.0)                  # s, reject TF older than this (0 = disable)
        self.declare_parameter('tf_timeout', 0.05)              # s, wait for a transform

        p = self.get_parameter
        self.base, self.ref, self.axf, self.tcp = (p('base_frame').value, p('ref_frame').value,
                                                   p('axis_frame').value, p('tcp_frame').value)
        self.d1 = axis_vector(p('end1_axis').value)
        self.d2_local = axis_vector(p('end2_axis').value)
        self.sin_tol = float(p('parallel_sin_tolerance').value)
        self.skew_tol = float(p('skew_tolerance').value)
        self.max_dist = float(p('max_distance').value)
        self.max_age = float(p('max_age').value)
        self.tf_timeout = float(p('tf_timeout').value)
        rate = float(p('publish_rate').value)
        if rate <= 0.0:
            raise ValueError('publish_rate must be > 0')

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.pub_pos = self.create_publisher(PointStamped, '/tcp/position', 10)
        self.pub_pose = self.create_publisher(PoseStamped, '/tcp/pose', 10)
        self.pub_off = self.create_publisher(PointStamped, '/tcp/offset', 10)
        self.pub_status = self.create_publisher(DiagnosticStatus, '/tcp/status', 10)
        self.pub_end1_target = self.create_publisher(PoseStamped, '/tcp/end1_target_pose', 10)
        self.create_subscription(PoseStamped, '/tcp/target_pose', self._on_target, 10)

        self._last_stamp = None          # (sec, nanosec) of the last published TCP
        self._last_ok: Optional[bool] = None
        self._last_msg: Optional[str] = None
        self._offset_end1: Optional[np.ndarray] = None
        self._last_result: Optional[Intersection] = None
        self._last_status_ns = 0

        self.create_timer(1.0 / rate, self._update)
        self.get_logger().info(
            f"TCP = intersection of {self.ref}:{p('end1_axis').value} and {self.axf}:{p('end2_axis').value} "
            f"-> TF {self.ref} -> {self.tcp}; sim time: {self.get_parameter('use_sim_time').value}")

    # -- helpers ------------------------------------------------------------------------------
    def _lookup(self, target: str, source: str, time: Time) -> TransformStamped:
        return self.tf_buffer.lookup_transform(target, source, time,
                                               timeout=Duration(seconds=self.tf_timeout))

    def _set_status(self, ok: bool, message: str, res: Optional[Intersection] = None, force: bool = False):
        now_ns = self.get_clock().now().nanoseconds
        changed = (ok != self._last_ok)
        reason_changed = (message != self._last_msg)
        if not (changed or reason_changed or force or now_ns - self._last_status_ns > 1_000_000_000):
            return
        self._last_ok, self._last_msg, self._last_status_ns = ok, message, now_ns
        st = DiagnosticStatus()
        st.level = DiagnosticStatus.OK if ok else DiagnosticStatus.ERROR
        st.name, st.hardware_id, st.message = 'tcp_calculator', 'manipulator', message
        if res is not None:
            st.values = [KeyValue(key='gap_mm', value=f'{res.gap * 1e3:.6f}'),
                         KeyValue(key='sin_angle', value=f'{res.sin_angle:.6f}'),
                         KeyValue(key='s_end1_m', value=f'{res.s:.6f}'),
                         KeyValue(key='t_end2_m', value=f'{res.t:.6f}')]
        self.pub_status.publish(st)
        if changed:
            if ok:
                self.get_logger().info(f'TCP status: {message}')
            else:
                self.get_logger().warning(f'TCP status: {message}')

    def _invalid(self, message: str, res: Optional[Intersection] = None):
        self._offset_end1 = None
        self._set_status(False, message, res)
        self.get_logger().warning(f'TCP not published: {message}', throttle_duration_sec=2.0)

    # -- main loop ----------------------------------------------------------------------------
    def _update(self):
        try:
            T_ref_ax = self._lookup(self.ref, self.axf, Time())          # latest common time (measured joints)
        except (LookupException, ConnectivityException, ExtrapolationException) as e:
            self._invalid(f'TF {self.ref}<-{self.axf} unavailable: {e}')
            return

        stamp = T_ref_ax.header.stamp
        key = (stamp.sec, stamp.nanosec)
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        if key == (0, 0):                      # purely static chain: no timestamp -> use node clock
            stamp = self.get_clock().now().to_msg()
            key = None
        elif self.max_age > 0.0:
            age = (self.get_clock().now().nanoseconds - stamp_ns) * 1e-9
            if age > self.max_age:
                self._invalid(f'TF is stale: newest joint-state transform is {age:.2f} s old '
                              f'(max_age {self.max_age:.2f} s)')
                return
        if key is not None and key == self._last_stamp:
            return                              # nothing new since last publication

        try:
            T_base_ref = self._lookup(self.base, self.ref, Time.from_msg(stamp) if key else Time())
        except (LookupException, ConnectivityException, ExtrapolationException) as e:
            self._invalid(f'TF {self.base}<-{self.ref} unavailable at the same time: {e}')
            return

        M = transform_to_matrix(T_ref_ax)       # pose of end2 expressed in end1
        res = intersect_axes(np.zeros(3), self.d1, M[:3, 3], M[:3, :3] @ self.d2_local,
                             self.sin_tol, self.skew_tol, self.max_dist)
        self._last_result = res
        if not res.valid:
            self._invalid(res.reason, res)
            return

        offset = res.point                      # TCP in the end1 frame
        B = transform_to_matrix(T_base_ref)     # end1 expressed in base_link
        p_base = B[:3, :3] @ offset + B[:3, 3]
        qx, qy, qz, qw = matrix_to_quat(B[:3, :3])   # TCP orientation == end1 orientation

        tf = TransformStamped()
        tf.header.stamp, tf.header.frame_id, tf.child_frame_id = stamp, self.ref, self.tcp
        tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = map(float, offset)
        tf.transform.rotation.w = 1.0
        self.tf_broadcaster.sendTransform(tf)

        pos = PointStamped()
        pos.header.stamp, pos.header.frame_id = stamp, self.base
        pos.point.x, pos.point.y, pos.point.z = map(float, p_base)
        self.pub_pos.publish(pos)

        pose = PoseStamped()
        pose.header = pos.header
        pose.pose.position = pos.point
        pose.pose.orientation.x, pose.pose.orientation.y = qx, qy
        pose.pose.orientation.z, pose.pose.orientation.w = qz, qw
        self.pub_pose.publish(pose)

        off = PointStamped()
        off.header.stamp, off.header.frame_id = stamp, self.ref
        off.point.x, off.point.y, off.point.z = map(float, offset)
        self.pub_off.publish(off)

        self._offset_end1 = offset
        self._last_stamp = key
        self._set_status(True, 'TCP valid', res)

    # -- MoveIt helper: desired TCP pose -> pose for end1 -------------------------------------
    def _on_target(self, msg: PoseStamped):
        if self._offset_end1 is None:
            self.get_logger().error('Cannot convert target pose: no valid TCP offset right now '
                                    f'({self._last_result.reason if self._last_result else "no data"})')
            return
        try:
            frame = msg.header.frame_id or self.base
            T_base_frame = np.eye(4) if frame == self.base else transform_to_matrix(
                self._lookup(self.base, frame, Time()))
            q, t = msg.pose.orientation, msg.pose.position
            T = np.eye(4)
            T[:3, :3] = quat_to_matrix(q.x, q.y, q.z, q.w)
            T[:3, 3] = (t.x, t.y, t.z)
            T_base_end1 = tcp_target_to_end1_target(T_base_frame @ T, self._offset_end1)
        except (LookupException, ConnectivityException, ExtrapolationException, ValueError) as e:
            self.get_logger().error(f'Cannot convert target pose: {e}')
            return
        out = PoseStamped()
        out.header.stamp, out.header.frame_id = msg.header.stamp, self.base
        out.pose.position.x, out.pose.position.y, out.pose.position.z = map(float, T_base_end1[:3, 3])
        (out.pose.orientation.x, out.pose.orientation.y,
         out.pose.orientation.z, out.pose.orientation.w) = matrix_to_quat(T_base_end1[:3, :3])
        self.pub_end1_target.publish(out)


def main():
    rclpy.init()
    node = TcpCalculator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
