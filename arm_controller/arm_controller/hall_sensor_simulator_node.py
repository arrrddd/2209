#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray, Bool
from geometry_msgs.msg import Pose
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformListener, TransformException

class HallSensorSimulatorNode(Node):
    def __init__(self):
        super().__init__('hall_sensor_simulator_node')

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # Signal Publishers
        self.pub_hall = self.create_publisher(Float32MultiArray, '/rover/sensors/hall_signals', 10)
        self.pub_usb = self.create_publisher(Bool, '/rover/sensors/usb_connected', 10)

        # Topic Subscribers for Model Poses
        self.payload_pose = None

        # Continuous Pose Stream from Gazebo Sim world info bridge
        self.sub_world_poses = self.create_subscription(
            TFMessage,
            '/world/landing_platform_world/pose/info',
            self._world_poses_cb,
            10
        )

        # Sensing parameters
        self.max_sensing_range = 0.10  # 10 cm sensing envelope
        self.usb_connect_threshold = 0.012  # 12 mm for USB contact

        # Corner offsets relative to center (FL, FR, RL, RR) matching rover.urdf.xacro (±0.023, ±0.023)
        self.corner_offsets = [
            (0.023, 0.023),   # FL
            (0.023, -0.023),  # FR
            (-0.023, 0.023),  # RL
            (-0.023, -0.023)  # RR
        ]

        # Sensor frame names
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
        self.payload_frames = [
            'test_payload_usb_c/base_link',
            'test_payload_usb_c',
        ]

        # Timer at 20 Hz (0.05 s)
        self.timer = self.create_timer(0.05, self.update_signals)
        self.get_logger().info('Hall Sensor Simulator Node active (listening to TF and pose topics).')

    def _world_poses_cb(self, msg: TFMessage):
        for tf in msg.transforms:
            if tf.child_frame_id == 'test_payload_usb_c':
                pose = Pose()
                pose.position.x = tf.transform.translation.x
                pose.position.y = tf.transform.translation.y
                pose.position.z = tf.transform.translation.z
                pose.orientation.x = tf.transform.rotation.x
                pose.orientation.y = tf.transform.rotation.y
                pose.orientation.z = tf.transform.rotation.z
                pose.orientation.w = tf.transform.rotation.w
                self.payload_pose = pose
                break

    def _yaw_from_quaternion(self, q):
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)

    def update_signals(self):
        signals = [0.0, 0.0, 0.0, 0.0]
        usb_connected = False

        # 1. Obtain sensor positions (FL, FR, RL, RR) via TF (world -> rover/hall_sensor_*)
        # or static kinematic fallback
        sensor_positions = []
        for i in range(4):
            sensor_frame = self.sensor_frames[i]
            if not self.tf_buffer.can_transform('world', sensor_frame, rclpy.time.Time()):
                sensor_frame = self.fallback_sensor_frames[i]

            try:
                tf_sensor = self.tf_buffer.lookup_transform('world', sensor_frame, rclpy.time.Time())
                sx = tf_sensor.transform.translation.x
                sy = tf_sensor.transform.translation.y
                sz = tf_sensor.transform.translation.z
                sensor_positions.append((sx, sy, sz))
            except TransformException:
                # Kinematic fallback: Rover base_footprint at (0.60, 0.00, 0.45)
                r_x = 0.60
                r_y = 0.00
                r_z = 0.45
                r_yaw = 0.0

                ox, oy = self.corner_offsets[i]
                sx = r_x + (ox * math.cos(r_yaw) - oy * math.sin(r_yaw))
                sy = r_y + (ox * math.sin(r_yaw) + oy * math.cos(r_yaw))
                sz = r_z + 0.2625
                sensor_positions.append((sx, sy, sz))

        # 2. Obtain payload position and orientation (via TF or bridged /model/test_payload_usb_c/pose)
        payload_trans = None
        payload_yaw = 0.0

        for pf in self.payload_frames:
            if self.tf_buffer.can_transform('world', pf, rclpy.time.Time()):
                try:
                    tf_p = self.tf_buffer.lookup_transform('world', pf, rclpy.time.Time())
                    payload_trans = (
                        tf_p.transform.translation.x,
                        tf_p.transform.translation.y,
                        tf_p.transform.translation.z
                    )
                    payload_yaw = self._yaw_from_quaternion(tf_p.transform.rotation)
                    break
                except TransformException:
                    pass

        if payload_trans is None and self.payload_pose is not None:
            payload_trans = (
                self.payload_pose.position.x,
                self.payload_pose.position.y,
                self.payload_pose.position.z
            )
            payload_yaw = self._yaw_from_quaternion(self.payload_pose.orientation)

        # 3. Calculate distance and signal strength
        if payload_trans is not None and len(sensor_positions) == 4:
            p_x, p_y, p_z = payload_trans
            for i in range(4):
                sx, sy, sz = sensor_positions[i]
                ox, oy = self.corner_offsets[i]

                # Payload corner magnet world position
                px = p_x + (ox * math.cos(payload_yaw) - oy * math.sin(payload_yaw))
                py = p_y + (ox * math.sin(payload_yaw) + oy * math.cos(payload_yaw))
                pz = p_z

                dist = math.sqrt((sx - px)**2 + (sy - py)**2 + (sz - pz)**2)

                if dist <= self.max_sensing_range:
                    norm_val = max(0.0, 1.0 - (dist / self.max_sensing_range))
                    signals[i] = round(float(norm_val ** 2), 4)

        # USB connection check
        if min(signals) >= 0.75:
            usb_connected = True

        msg_hall = Float32MultiArray()
        msg_hall.data = signals
        self.pub_hall.publish(msg_hall)

        msg_usb = Bool()
        msg_usb.data = usb_connected
        self.pub_usb.publish(msg_usb)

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
