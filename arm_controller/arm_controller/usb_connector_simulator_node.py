#!/usr/bin/env python3
from __future__ import annotations

import math
from typing import Optional, Sequence, Tuple

try:
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import Bool, Float32, String
    from geometry_msgs.msg import Pose
    from tf2_msgs.msg import TFMessage
    from tf2_ros import Buffer, TransformException, TransformListener

    _ROS_AVAILABLE = True
except ImportError:  # pragma: no cover - allows standalone connector tests without ROS 2
    rclpy = None
    Node = object
    Bool = Float32 = String = Pose = TFMessage = object
    Buffer = TransformListener = object
    TransformException = Exception
    _ROS_AVAILABLE = False

from arm_controller.hall_sensor_simulator_node import (
    Quat,
    Vec3,
    normalize_quaternion,
    rotate_vector_by_quaternion,
    rotate_vector_by_quaternion_inv,
)


# ---------------------------------------------------------------------------
# Physical USB-C & Compact Shrouded 2-Pin 12V DC (XT30/Blade) Geometry Constants
# Matching rover.urdf.xacro & payload URDF reference links
# ---------------------------------------------------------------------------
USB_FEMALE_CAVITY_DEPTH_M = 0.0070   # 7.0 mm cavity depth below dock deck (Z = 0.009 in center_cylinder)
USB_MALE_PLUG_LENGTH_M = 0.00665     # 6.65 mm male plug below payload base_link
USB_SEATED_TIP_CLEARANCE_M = USB_FEMALE_CAVITY_DEPTH_M - USB_MALE_PLUG_LENGTH_M  # +0.35 mm flush clearance
USB_TIP_AXIAL_MIN_M = USB_SEATED_TIP_CLEARANCE_M - 0.0010  # -0.65 mm
USB_TIP_AXIAL_MAX_M = USB_SEATED_TIP_CLEARANCE_M + 0.0025  # +2.85 mm (<= 2.5 mm deck air gap)
USB_RADIAL_MAX_M = 0.0015
USB_MAX_ANGLE_RAD = math.radians(5.0)
USB_COS_MAX_ANGLE = math.cos(USB_MAX_ANGLE_RAD)

DC_POWER_OFFSET_Y_M = 0.0125
DC_FEMALE_CAVITY_DEPTH_M = 0.0068    # 6.8 mm cavity depth below dock deck (Z = 0.0092 in center_cylinder)
DC_MALE_PLUG_LENGTH_M = 0.00645      # 6.45 mm male blade tip below payload base_link
DC_SEATED_TIP_CLEARANCE_M = DC_FEMALE_CAVITY_DEPTH_M - DC_MALE_PLUG_LENGTH_M  # +0.35 mm flush clearance
DC_TIP_AXIAL_MIN_M = DC_SEATED_TIP_CLEARANCE_M - 0.0010  # -0.65 mm
DC_TIP_AXIAL_MAX_M = DC_SEATED_TIP_CLEARANCE_M + 0.0025  # +2.85 mm (<= 2.5 mm deck air gap)
DC_RADIAL_MAX_M = 0.0015
DC_COS_MAX_ANGLE = math.cos(math.radians(5.0))

# Default kinematic locations in world when TF is momentarily unavailable
# Rover base_footprint (0.60, 0.00, 0.45) + center_cylinder (0.25) + link Z
DEFAULT_FEMALE_BOTTOM_POS: Vec3 = (0.60, 0.00, 0.709)
DEFAULT_DC_FEMALE_BOTTOM_POS: Vec3 = (0.60, 0.0125, 0.7092)


def _dot(a: Sequence[float], b: Sequence[float]) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def compute_usb_tip_distance_m(
    female_bottom_pos: Vec3,
    male_tip_pos: Vec3,
) -> float:
    """Euclidean distance (m) between usb_c_male_tip_link and usb_c_female_bottom_link."""
    return math.sqrt(
        (male_tip_pos[0] - female_bottom_pos[0]) ** 2
        + (male_tip_pos[1] - female_bottom_pos[1]) ** 2
        + (male_tip_pos[2] - female_bottom_pos[2]) ** 2
    )


def compute_usb_connection(
    female_bottom_pos: Vec3,
    rover_quat: Quat,
    payload_pos: Optional[Vec3],
    payload_quat: Optional[Quat],
    male_tip_pos: Optional[Vec3] = None,
) -> Tuple[bool, float]:
    """
    Evaluate physical USB-C mating between usb_c_male_tip_link and usb_c_female_bottom_link.

    Returns (usb_connected, tip_distance_m).
    """
    if payload_pos is None or payload_quat is None:
        return False, -1.0

    r_quat = normalize_quaternion(rover_quat)
    p_quat = normalize_quaternion(payload_quat)

    f_pos = (
        float(female_bottom_pos[0]),
        float(female_bottom_pos[1]),
        float(female_bottom_pos[2]),
    )

    if male_tip_pos is None:
        mx_off, my_off, mz_off = rotate_vector_by_quaternion(
            (0.0, 0.0, -USB_MALE_PLUG_LENGTH_M), p_quat
        )
        m_pos = (
            float(payload_pos[0]) + mx_off,
            float(payload_pos[1]) + my_off,
            float(payload_pos[2]) + mz_off,
        )
    else:
        m_pos = (
            float(male_tip_pos[0]),
            float(male_tip_pos[1]),
            float(male_tip_pos[2]),
        )

    tip_rel_world = (m_pos[0] - f_pos[0], m_pos[1] - f_pos[1], m_pos[2] - f_pos[2])
    tip_distance_m = compute_usb_tip_distance_m(f_pos, m_pos)
    rel_dx, rel_dy, rel_dz = rotate_vector_by_quaternion_inv(tip_rel_world, r_quat)
    radial_err = math.hypot(rel_dx, rel_dy)

    r_axis_z = rotate_vector_by_quaternion((0.0, 0.0, 1.0), r_quat)
    r_axis_x = rotate_vector_by_quaternion((1.0, 0.0, 0.0), r_quat)
    p_axis_z = rotate_vector_by_quaternion((0.0, 0.0, 1.0), p_quat)
    p_axis_x = rotate_vector_by_quaternion((1.0, 0.0, 0.0), p_quat)

    tilt_cos = _dot(p_axis_z, r_axis_z)
    yaw_cos = _dot(p_axis_x, r_axis_x)

    usb_connected = (
        USB_TIP_AXIAL_MIN_M <= rel_dz <= USB_TIP_AXIAL_MAX_M
        and radial_err <= USB_RADIAL_MAX_M
        and tilt_cos >= USB_COS_MAX_ANGLE
        and yaw_cos >= USB_COS_MAX_ANGLE
    )
    return usb_connected, tip_distance_m


def compute_dc_power_connection(
    dc_female_bottom_pos: Vec3,
    rover_quat: Quat,
    payload_pos: Optional[Vec3],
    payload_quat: Optional[Quat],
    dc_male_tip_pos: Optional[Vec3] = None,
) -> Tuple[bool, float]:
    """
    Evaluate physical 2-pin 12V DC (XT30/Blade) contact between dc_power_male_tip_link
    and dc_power_female_bottom_link.

    Returns (dc_power_connected, dc_tip_distance_m).
    """
    if payload_pos is None or payload_quat is None:
        return False, -1.0

    r_quat = normalize_quaternion(rover_quat)
    p_quat = normalize_quaternion(payload_quat)

    f_pos = (
        float(dc_female_bottom_pos[0]),
        float(dc_female_bottom_pos[1]),
        float(dc_female_bottom_pos[2]),
    )

    if dc_male_tip_pos is None:
        mx_off, my_off, mz_off = rotate_vector_by_quaternion(
            (0.0, DC_POWER_OFFSET_Y_M, -DC_MALE_PLUG_LENGTH_M), p_quat
        )
        m_pos = (
            float(payload_pos[0]) + mx_off,
            float(payload_pos[1]) + my_off,
            float(payload_pos[2]) + mz_off,
        )
    else:
        m_pos = (
            float(dc_male_tip_pos[0]),
            float(dc_male_tip_pos[1]),
            float(dc_male_tip_pos[2]),
        )

    tip_rel_world = (m_pos[0] - f_pos[0], m_pos[1] - f_pos[1], m_pos[2] - f_pos[2])
    tip_distance_m = compute_usb_tip_distance_m(f_pos, m_pos)
    rel_dx, rel_dy, rel_dz = rotate_vector_by_quaternion_inv(tip_rel_world, r_quat)
    radial_err = math.hypot(rel_dx, rel_dy)

    r_axis_z = rotate_vector_by_quaternion((0.0, 0.0, 1.0), r_quat)
    r_axis_x = rotate_vector_by_quaternion((1.0, 0.0, 0.0), r_quat)
    p_axis_z = rotate_vector_by_quaternion((0.0, 0.0, 1.0), p_quat)
    p_axis_x = rotate_vector_by_quaternion((1.0, 0.0, 0.0), p_quat)

    tilt_cos = _dot(p_axis_z, r_axis_z)
    yaw_cos = _dot(p_axis_x, r_axis_x)

    dc_connected = (
        DC_TIP_AXIAL_MIN_M <= rel_dz <= DC_TIP_AXIAL_MAX_M
        and radial_err <= DC_RADIAL_MAX_M
        and tilt_cos >= DC_COS_MAX_ANGLE
        and yaw_cos >= DC_COS_MAX_ANGLE
    )
    return dc_connected, tip_distance_m


def _quat_from_ros(q) -> Quat:
    return (float(q.x), float(q.y), float(q.z), float(q.w))


class UsbConnectorSimulatorNode(Node):
    def __init__(self):
        super().__init__('usb_connector_simulator_node')

        self.declare_parameter(
            'tracked_payloads',
            ['test_payload_usb_c', 'payload_sensor_cam'],
        )
        self.tracked_payloads: list[str] = list(
            self.get_parameter('tracked_payloads').value
        )

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # USB-C & 2-Pin 12V DC Connector Interface Publishers
        self.pub_usb = self.create_publisher(
            Bool, '/rover/sensors/usb_connected', 10
        )
        self.pub_usb_tip_dist = self.create_publisher(
            Float32, '/rover/sensors/usb_c_tip_distance_m', 10
        )
        self.pub_dc = self.create_publisher(
            Bool, '/rover/sensors/dc_power_connected', 10
        )
        self.pub_dc_tip_dist = self.create_publisher(
            Float32, '/rover/sensors/dc_power_tip_distance_m', 10
        )
        self.pub_active_payload = self.create_publisher(
            String, '/rover/sensors/active_payload', 10
        )

        self.payload_poses: dict[str, Pose] = {}
        self.rover_pose: Optional[Pose] = None
        self.sub_world_poses = self.create_subscription(
            TFMessage,
            '/world/landing_platform_world/pose/info',
            self._world_poses_cb,
            10,
        )

        # Timer at 20 Hz (0.05 s)
        self.timer = self.create_timer(0.05, self.update_usb_state)
        self.get_logger().info(
            f'USB-C Connector Simulator active (tracking {self.tracked_payloads}).'
        )

    def _world_poses_cb(self, msg: TFMessage):
        tracked_set = set(self.tracked_payloads)
        for tf in msg.transforms:
            name = tf.child_frame_id
            if name == 'rover':
                rpose = Pose()
                rpose.position.x = tf.transform.translation.x
                rpose.position.y = tf.transform.translation.y
                rpose.position.z = tf.transform.translation.z
                rpose.orientation.x = tf.transform.rotation.x
                rpose.orientation.y = tf.transform.rotation.y
                rpose.orientation.z = tf.transform.rotation.z
                rpose.orientation.w = tf.transform.rotation.w
                self.rover_pose = rpose
                continue
            matched = name if name in tracked_set else name.split('/')[0]
            if matched in tracked_set:
                pose = Pose()
                pose.position.x = tf.transform.translation.x
                pose.position.y = tf.transform.translation.y
                pose.position.z = tf.transform.translation.z
                pose.orientation.x = tf.transform.rotation.x
                pose.orientation.y = tf.transform.rotation.y
                pose.orientation.z = tf.transform.rotation.z
                pose.orientation.w = tf.transform.rotation.w
                self.payload_poses[matched] = pose

    def _rover_local_point_world(self, local_xyz: Vec3) -> Optional[Tuple[Vec3, Quat]]:
        if self.rover_pose is None:
            return None
        r_pos = self.rover_pose.position
        r_quat = normalize_quaternion(_quat_from_ros(self.rover_pose.orientation))
        dx, dy, dz = rotate_vector_by_quaternion(local_xyz, r_quat)
        return (float(r_pos.x) + dx, float(r_pos.y) + dy, float(r_pos.z) + dz), r_quat

    def _lookup_female_bottom_pose(self) -> Tuple[Vec3, Quat]:
        live = self._rover_local_point_world((0.0, 0.0, 0.259))
        if live is not None:
            return live
        for frame in ('rover/usb_c_female_bottom_link', 'usb_c_female_bottom_link'):
            if self.tf_buffer.can_transform('world', frame, rclpy.time.Time()):
                try:
                    tf_f = self.tf_buffer.lookup_transform(
                        'world', frame, rclpy.time.Time()
                    )
                    t = tf_f.transform.translation
                    q = tf_f.transform.rotation
                    return (float(t.x), float(t.y), float(t.z)), normalize_quaternion(_quat_from_ros(q))
                except TransformException:
                    pass
        return DEFAULT_FEMALE_BOTTOM_POS, (0.0, 0.0, 0.0, 1.0)

    def _lookup_male_tip_pos(self, model_name: Optional[str]) -> Optional[Vec3]:
        if not model_name:
            return None
        for frame in (f'{model_name}/usb_c_male_tip_link', 'usb_c_male_tip_link'):
            if self.tf_buffer.can_transform('world', frame, rclpy.time.Time()):
                try:
                    tf_m = self.tf_buffer.lookup_transform(
                        'world', frame, rclpy.time.Time()
                    )
                    t = tf_m.transform.translation
                    return (float(t.x), float(t.y), float(t.z))
                except TransformException:
                    pass
        return None

    def _lookup_dc_female_bottom_pose(self) -> Tuple[Vec3, Quat]:
        live = self._rover_local_point_world((0.0, DC_POWER_OFFSET_Y_M, 0.2592))
        if live is not None:
            return live
        for frame in ('rover/dc_power_female_bottom_link', 'dc_power_female_bottom_link'):
            if self.tf_buffer.can_transform('world', frame, rclpy.time.Time()):
                try:
                    tf_f = self.tf_buffer.lookup_transform(
                        'world', frame, rclpy.time.Time()
                    )
                    t = tf_f.transform.translation
                    q = tf_f.transform.rotation
                    return (float(t.x), float(t.y), float(t.z)), normalize_quaternion(_quat_from_ros(q))
                except TransformException:
                    pass
        return DEFAULT_DC_FEMALE_BOTTOM_POS, (0.0, 0.0, 0.0, 1.0)

    def _lookup_dc_male_tip_pos(self, model_name: Optional[str]) -> Optional[Vec3]:
        if not model_name:
            return None
        for frame in (f'{model_name}/dc_power_male_tip_link', 'dc_power_male_tip_link'):
            if self.tf_buffer.can_transform('world', frame, rclpy.time.Time()):
                try:
                    tf_m = self.tf_buffer.lookup_transform(
                        'world', frame, rclpy.time.Time()
                    )
                    t = tf_m.transform.translation
                    return (float(t.x), float(t.y), float(t.z))
                except TransformException:
                    pass
        return None

    def _select_closest_payload(
        self, female_bottom_pos: Vec3
    ) -> Tuple[Optional[str], Optional[Vec3], Optional[Quat]]:
        candidates: list[Tuple[float, str, Vec3, Quat]] = []

        for model_name in self.tracked_payloads:
            pose_pos: Optional[Vec3] = None
            pose_quat: Optional[Quat] = None

            for pf in (f'{model_name}/base_link', model_name):
                if self.tf_buffer.can_transform('world', pf, rclpy.time.Time()):
                    try:
                        tf_p = self.tf_buffer.lookup_transform(
                            'world', pf, rclpy.time.Time()
                        )
                        pose_pos = (
                            float(tf_p.transform.translation.x),
                            float(tf_p.transform.translation.y),
                            float(tf_p.transform.translation.z),
                        )
                        pose_quat = _quat_from_ros(tf_p.transform.rotation)
                        break
                    except TransformException:
                        pass

            if pose_pos is None and model_name in self.payload_poses:
                p = self.payload_poses[model_name]
                pose_pos = (float(p.position.x), float(p.position.y), float(p.position.z))
                pose_quat = _quat_from_ros(p.orientation)

            if pose_pos is not None and pose_quat is not None:
                dx = pose_pos[0] - female_bottom_pos[0]
                dy = pose_pos[1] - female_bottom_pos[1]
                dz = pose_pos[2] - female_bottom_pos[2]
                dist2 = dx * dx + dy * dy + dz * dz
                candidates.append((dist2, model_name, pose_pos, pose_quat))

        if not candidates:
            return None, None, None

        candidates.sort(key=lambda item: item[0])
        _, best_name, best_pos, best_quat = candidates[0]
        return best_name, best_pos, best_quat

    def update_usb_state(self):
        female_bottom_pos, rover_quat = self._lookup_female_bottom_pose()
        dc_female_bottom_pos, dc_rover_quat = self._lookup_dc_female_bottom_pose()
        best_name, payload_pos, payload_quat = self._select_closest_payload(female_bottom_pos)
        male_tip_pos = self._lookup_male_tip_pos(best_name)
        dc_male_tip_pos = self._lookup_dc_male_tip_pos(best_name)

        usb_connected, tip_distance_m = compute_usb_connection(
            female_bottom_pos=female_bottom_pos,
            rover_quat=rover_quat,
            payload_pos=payload_pos,
            payload_quat=payload_quat,
            male_tip_pos=male_tip_pos,
        )
        dc_connected, dc_tip_distance_m = compute_dc_power_connection(
            dc_female_bottom_pos=dc_female_bottom_pos,
            rover_quat=dc_rover_quat,
            payload_pos=payload_pos,
            payload_quat=payload_quat,
            dc_male_tip_pos=dc_male_tip_pos,
        )

        msg_usb = Bool()
        msg_usb.data = bool(usb_connected)
        self.pub_usb.publish(msg_usb)

        msg_tip = Float32()
        msg_tip.data = float(tip_distance_m)
        self.pub_usb_tip_dist.publish(msg_tip)

        msg_dc = Bool()
        msg_dc.data = bool(dc_connected)
        self.pub_dc.publish(msg_dc)

        msg_dc_tip = Float32()
        msg_dc_tip.data = float(dc_tip_distance_m)
        self.pub_dc_tip_dist.publish(msg_dc_tip)

        msg_mod = String()
        msg_mod.data = best_name if (usb_connected and best_name) else ''
        self.pub_active_payload.publish(msg_mod)


def main(args=None):
    rclpy.init(args=args)
    node = UsbConnectorSimulatorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

