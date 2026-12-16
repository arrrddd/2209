#!/usr/bin/env python3
from __future__ import annotations

import math
import random
from typing import Optional, Sequence, Tuple

try:
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import Float32MultiArray
    from geometry_msgs.msg import Pose
    from tf2_msgs.msg import TFMessage
    from tf2_ros import Buffer, TransformException, TransformListener

    _ROS_AVAILABLE = True
except ImportError:  # pragma: no cover - allows standalone physics tests without ROS 2
    rclpy = None
    Node = object
    Float32MultiArray = Pose = TFMessage = object
    Buffer = TransformListener = object
    TransformException = Exception
    _ROS_AVAILABLE = False


# ---------------------------------------------------------------------------
# Physical Magnetostatic & Option B Corner Magnet Geometry Constants
# ---------------------------------------------------------------------------
# Option B corner magnets: Ø5.0 × 3.0 mm N52 NdFeB disc magnets
MAGNET_BR_T = 1.44
MAGNET_RADIUS_M = 0.0025
MAGNET_LENGTH_M = 0.0030
MU0_OVER_4PI = 1e-7  # T·m/A
DIPOLE_MOMENT_AM2 = (
    (MAGNET_BR_T / (4.0 * math.pi * MU0_OVER_4PI))
    * (math.pi * (MAGNET_RADIUS_M ** 2) * MAGNET_LENGTH_M)
)
# Regularization radius calibrated so 3D dipole matches cylindrical Biot-Savart
# at seated center-to-center distance z = 3.5 mm (~194.2 mT) and 3.5–20 mm span.
DIPOLE_REG_R0_M = 0.00145

# Linear 1-axis Hall IC (±150 mT full-scale linear saturation, e.g. TMAG5170/DRV5055A4)
HALL_SATURATION_MT = 150.0
HALL_NOISE_STD_MT = 0.35

# Option B mechanical offsets matching rover.urdf.xacro and payload CAD
MAGNET_Z_OFFSET_M = 0.0015      # Center of 3 mm magnet embedded at payload z = 0..+3 mm
DOCK_DECK_Z_OFFSET_M = 0.0020   # Dock deck Z (0.266 m) is 2.0 mm above sensor plane (0.264 m)
CORNER_OFFSETS: Tuple[Tuple[float, float], ...] = (
    (0.026, 0.020),   # FL
    (0.026, -0.020),  # FR
    (-0.026, 0.020),  # RL
    (-0.026, -0.020), # RR
)
_IGNORED_WORLD_MODELS = frozenset({'arm', 'rover', 'landing_platform', 'ground_plane', 'sun'})


Vec3 = Tuple[float, float, float]
Quat = Tuple[float, float, float, float]  # (x, y, z, w)


def normalize_quaternion(q: Sequence[float]) -> Quat:
    """Return a unit quaternion (x, y, z, w); falls back to identity on zero norm."""
    qx, qy, qz, qw = float(q[0]), float(q[1]), float(q[2]), float(q[3])
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if norm <= 1e-12:
        return (0.0, 0.0, 0.0, 1.0)
    inv = 1.0 / norm
    return (qx * inv, qy * inv, qz * inv, qw * inv)


def rotate_vector_by_quaternion(v: Sequence[float], q: Sequence[float]) -> Vec3:
    """Rotate 3D vector (vx, vy, vz) by quaternion (qx, qy, qz, qw)."""
    vx, vy, vz = float(v[0]), float(v[1]), float(v[2])
    qx, qy, qz, qw = normalize_quaternion(q)

    tx = 2.0 * (qy * vz - qz * vy)
    ty = 2.0 * (qz * vx - qx * vz)
    tz = 2.0 * (qx * vy - qy * vx)

    rx = vx + qw * tx + (qy * tz - qz * ty)
    ry = vy + qw * ty + (qz * tx - qx * tz)
    rz = vz + qw * tz + (qx * ty - qy * tx)
    return (rx, ry, rz)


def rotate_vector_by_quaternion_inv(v: Sequence[float], q: Sequence[float]) -> Vec3:
    """Rotate 3D vector by the inverse (conjugate) of unit quaternion (qx, qy, qz, qw)."""
    qx, qy, qz, qw = normalize_quaternion(q)
    return rotate_vector_by_quaternion(v, (-qx, -qy, -qz, qw))


def exact_biot_savart_axial_mt(
    z_m: float,
    br_t: float = MAGNET_BR_T,
    radius_m: float = MAGNET_RADIUS_M,
    length_m: float = MAGNET_LENGTH_M,
) -> float:
    """Exact on-axis magnetic flux density (mT) of an axially magnetized cylinder."""
    half_l = 0.5 * length_m
    z_plus = z_m + half_l
    z_minus = z_m - half_l
    term1 = z_plus / math.sqrt(z_plus * z_plus + radius_m * radius_m)
    term2 = z_minus / math.sqrt(z_minus * z_minus + radius_m * radius_m)
    return 0.5 * br_t * (term1 - term2) * 1000.0


def dipole_field_mt(
    r_vec: Sequence[float],
    m_vec: Sequence[float],
    r0_m: float = DIPOLE_REG_R0_M,
) -> Vec3:
    """Regularized 3D magnetic dipole flux density vector (mT) at displacement r_vec."""
    rx, ry, rz = float(r_vec[0]), float(r_vec[1]), float(r_vec[2])
    mx, my, mz = float(m_vec[0]), float(m_vec[1]), float(m_vec[2])

    r2_eff = rx * rx + ry * ry + rz * rz + r0_m * r0_m
    inv_r = 1.0 / math.sqrt(r2_eff)
    inv_r3 = inv_r * inv_r * inv_r
    inv_r5 = inv_r3 / r2_eff

    m_dot_r = mx * rx + my * ry + mz * rz
    scale = MU0_OVER_4PI * 1000.0  # convert T -> mT

    bx = scale * (3.0 * m_dot_r * rx * inv_r5 - mx * inv_r3)
    by = scale * (3.0 * m_dot_r * ry * inv_r5 - my * inv_r3)
    bz = scale * (3.0 * m_dot_r * rz * inv_r5 - mz * inv_r3)
    return (bx, by, bz)


def compute_hall_signals(
    sensor_positions: Sequence[Vec3],
    payload_pos: Optional[Vec3],
    payload_quat: Optional[Quat],
    rover_quat: Quat = (0.0, 0.0, 0.0, 1.0),
    saturation_mt: float = HALL_SATURATION_MT,
    noise_std_mt: float = 0.0,
    rng: Optional[random.Random] = None,
    corner_offsets: Sequence[Tuple[float, float]] = CORNER_OFFSETS,
) -> Tuple[list[float], list[float]]:
    """
    Compute 4-corner normalized Hall signals [0..1] and axial magnetic flux (mT).

    Uses 3D regularized N52 magnetic dipole superposition across all four corner
    magnets projected onto the rover-frame +Z Hall sensing normal.
    """
    if payload_pos is None or payload_quat is None or len(sensor_positions) != 4:
        return [0.0, 0.0, 0.0, 0.0], [0.0, 0.0, 0.0, 0.0]

    r_quat = normalize_quaternion(rover_quat)
    p_quat = normalize_quaternion(payload_quat)

    n_sensor = rotate_vector_by_quaternion((0.0, 0.0, 1.0), r_quat)
    m_vec = rotate_vector_by_quaternion((0.0, 0.0, DIPOLE_MOMENT_AM2), p_quat)
    px0, py0, pz0 = float(payload_pos[0]), float(payload_pos[1]), float(payload_pos[2])

    magnet_positions: list[Vec3] = []
    for ox, oy in corner_offsets:
        dx, dy, dz = rotate_vector_by_quaternion((ox, oy, MAGNET_Z_OFFSET_M), p_quat)
        magnet_positions.append((px0 + dx, py0 + dy, pz0 + dz))

    if noise_std_mt > 0.0 and rng is None:
        rng = random.Random()

    signals: list[float] = []
    flux_mt: list[float] = []
    for sx, sy, sz in sensor_positions:
        bx_sum = 0.0
        by_sum = 0.0
        bz_sum = 0.0
        for mx_pos, my_pos, mz_pos in magnet_positions:
            bx, by, bz = dipole_field_mt(
                (sx - mx_pos, sy - my_pos, sz - mz_pos),
                m_vec,
            )
            bx_sum += bx
            by_sum += by
            bz_sum += bz

        b_n_mt = bx_sum * n_sensor[0] + by_sum * n_sensor[1] + bz_sum * n_sensor[2]
        if noise_std_mt > 0.0 and rng is not None:
            b_n_mt += rng.gauss(0.0, noise_std_mt)

        # Unipolar normalized output [0.0, 1.0]; negative/inverted polarity clamps to 0.0
        norm_sig = min(1.0, max(0.0, b_n_mt / saturation_mt))
        signals.append(round(norm_sig, 4))
        flux_mt.append(round(b_n_mt, 2))

    return signals, flux_mt


def _quat_from_ros(q) -> Quat:
    return (float(q.x), float(q.y), float(q.z), float(q.w))


class HallSensorSimulatorNode(Node):
    def __init__(self):
        super().__init__('hall_sensor_simulator_node')

        self.declare_parameter('hall_saturation_mt', HALL_SATURATION_MT)
        self.declare_parameter('hall_noise_std_mt', HALL_NOISE_STD_MT)
        self.declare_parameter('tracked_payloads', [''])

        self.saturation_mt = float(self.get_parameter('hall_saturation_mt').value)
        self.noise_std_mt = float(self.get_parameter('hall_noise_std_mt').value)
        raw_tracked = list(self.get_parameter('tracked_payloads').value)
        self.tracked_payloads: list[str] = [p for p in raw_tracked if p]
        self.rng = random.Random()

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # Hall-Effect Signal Publishers
        self.pub_hall = self.create_publisher(
            Float32MultiArray, '/rover/sensors/hall_signals', 10
        )
        self.pub_flux = self.create_publisher(
            Float32MultiArray, '/rover/sensors/hall_flux_mt', 10
        )

        # Model poses keyed by model name from Gazebo pose stream
        self.payload_poses: dict[str, Pose] = {}
        self.rover_pose: Optional[Pose] = None

        self.sub_world_poses = self.create_subscription(
            TFMessage,
            '/world/landing_platform_world/pose/info',
            self._world_poses_cb,
            10,
        )

        self.corner_offsets = CORNER_OFFSETS
        self.sensor_frames = [
            'rover/hall_sensor_front_left',
            'rover/hall_sensor_front_right',
            'rover/hall_sensor_rear_left',
            'rover/hall_sensor_rear_right',
        ]
        self.fallback_sensor_frames = [
            'hall_sensor_front_left',
            'hall_sensor_front_right',
            'hall_sensor_rear_left',
            'hall_sensor_rear_right',
        ]
        self.rover_frames = [
            'rover/hall_sensor_front_left',
            'rover/base_footprint',
            'base_footprint',
        ]

        # Timer at 20 Hz (0.05 s)
        self.timer = self.create_timer(0.05, self.update_signals)
        self.get_logger().info(
            f'Hall Sensor Simulator active (3D N52 dipole model, '
            f'B_sat={self.saturation_mt:.1f} mT, noise={self.noise_std_mt:.2f} mT).'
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
            matched = name if '/' not in name else name.split('/')[0]
            if tracked_set:
                if matched not in tracked_set:
                    continue
            elif matched in _IGNORED_WORLD_MODELS or not matched:
                continue

            pose = Pose()
            pose.position.x = tf.transform.translation.x
            pose.position.y = tf.transform.translation.y
            pose.position.z = tf.transform.translation.z
            pose.orientation.x = tf.transform.rotation.x
            pose.orientation.y = tf.transform.rotation.y
            pose.orientation.z = tf.transform.rotation.z
            pose.orientation.w = tf.transform.rotation.w
            self.payload_poses[matched] = pose

    def _lookup_sensor_positions_and_rover_quat(
        self,
    ) -> Tuple[list[Vec3], Quat]:
        if self.rover_pose is not None:
            r_pos = self.rover_pose.position
            rover_quat = normalize_quaternion(_quat_from_ros(self.rover_pose.orientation))
            sensor_positions: list[Vec3] = []
            for ox, oy in self.corner_offsets:
                dx, dy, dz = rotate_vector_by_quaternion((ox, oy, 0.264), rover_quat)
                sensor_positions.append((float(r_pos.x) + dx, float(r_pos.y) + dy, float(r_pos.z) + dz))
            return sensor_positions, rover_quat

        sensor_positions: list[Vec3] = []
        rover_quat: Optional[Quat] = None

        for i in range(4):
            sensor_frame = self.sensor_frames[i]
            if not self.tf_buffer.can_transform('world', sensor_frame, rclpy.time.Time()):
                sensor_frame = self.fallback_sensor_frames[i]

            try:
                tf_sensor = self.tf_buffer.lookup_transform(
                    'world', sensor_frame, rclpy.time.Time()
                )
                t = tf_sensor.transform.translation
                sensor_positions.append((float(t.x), float(t.y), float(t.z)))
                if rover_quat is None:
                    rover_quat = normalize_quaternion(
                        _quat_from_ros(tf_sensor.transform.rotation)
                    )
            except TransformException:
                # Kinematic fallback: Rover base_footprint at (0.60, 0.00, 0.45)
                ox, oy = self.corner_offsets[i]
                sensor_positions.append((0.60 + ox, 0.00 + oy, 0.45 + 0.264))

        if rover_quat is None:
            for rf in self.rover_frames:
                if self.tf_buffer.can_transform('world', rf, rclpy.time.Time()):
                    try:
                        tf_r = self.tf_buffer.lookup_transform(
                            'world', rf, rclpy.time.Time()
                        )
                        rover_quat = normalize_quaternion(
                            _quat_from_ros(tf_r.transform.rotation)
                        )
                        break
                    except TransformException:
                        pass

        if rover_quat is None:
            rover_quat = (0.0, 0.0, 0.0, 1.0)

        return sensor_positions, rover_quat

    def _select_closest_payload(
        self, dock_center: Vec3
    ) -> Tuple[Optional[Vec3], Optional[Quat]]:
        candidate_names = (
            self.tracked_payloads if self.tracked_payloads else sorted(self.payload_poses.keys())
        )
        candidates: list[Tuple[float, Vec3, Quat]] = []

        for model_name in candidate_names:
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
                dx = pose_pos[0] - dock_center[0]
                dy = pose_pos[1] - dock_center[1]
                dz = pose_pos[2] - dock_center[2]
                dist2 = dx * dx + dy * dy + dz * dz
                candidates.append((dist2, pose_pos, pose_quat))

        if not candidates:
            return None, None

        candidates.sort(key=lambda item: item[0])
        _, best_pos, best_quat = candidates[0]
        return best_pos, best_quat

    def update_signals(self):
        sensor_positions, rover_quat = self._lookup_sensor_positions_and_rover_quat()

        cx = sum(p[0] for p in sensor_positions) * 0.25
        cy = sum(p[1] for p in sensor_positions) * 0.25
        cz = sum(p[2] for p in sensor_positions) * 0.25
        off_x, off_y, off_z = rotate_vector_by_quaternion(
            (0.0, 0.0, DOCK_DECK_Z_OFFSET_M), rover_quat
        )
        dock_deck_pos = (cx + off_x, cy + off_y, cz + off_z)

        payload_pos, payload_quat = self._select_closest_payload(dock_deck_pos)

        signals, flux_mt = compute_hall_signals(
            sensor_positions=sensor_positions,
            payload_pos=payload_pos,
            payload_quat=payload_quat,
            rover_quat=rover_quat,
            saturation_mt=self.saturation_mt,
            noise_std_mt=self.noise_std_mt,
            rng=self.rng,
            corner_offsets=self.corner_offsets,
        )

        msg_hall = Float32MultiArray()
        msg_hall.data = [float(s) for s in signals]
        self.pub_hall.publish(msg_hall)

        msg_flux = Float32MultiArray()
        msg_flux.data = [float(f) for f in flux_mt]
        self.pub_flux.publish(msg_flux)


def main(args=None):
    rclpy.init(args=args)
    node = HallSensorSimulatorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
