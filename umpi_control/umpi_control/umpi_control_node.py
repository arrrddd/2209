#!/usr/bin/env python3
from __future__ import annotations

import json
import threading
import time
from typing import Optional

try:
    import rclpy
    from rclpy.node import Node
    from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.executors import MultiThreadedExecutor

    from std_msgs.msg import Bool, Float32MultiArray, Float64, Float64MultiArray, String
    from std_srvs.srv import Trigger
    from sensor_msgs.msg import Image, JointState
    # pyrefly: ignore [missing-import]
    from umpi_control.action import UmpiDock

    _ROS_AVAILABLE = True
except ImportError:  # pragma: no cover - allows standalone gating tests without ROS 2
    rclpy = None
    Node = object
    ActionClient = ActionServer = CancelResponse = GoalResponse = object
    ReentrantCallbackGroup = MultiThreadedExecutor = object
    Bool = Float32MultiArray = Float64 = Float64MultiArray = String = object
    Trigger = object
    Image = JointState = UmpiDock = object
    _ROS_AVAILABLE = False


def format_trigger_result(
    success: bool, message: str, error_code: int = 0
) -> tuple[bool, str]:
    """Format an action result into a ROS 2 Trigger (success, message) tuple."""
    if error_code == 0:
        return (bool(success), str(message))
    return (bool(success), f'[ERR {int(error_code)}] {message}')


class PayloadPowerDataGate:
    """Pure-Python plug-and-play power & high-speed data router for locked USB-C + 2-pin 12V DC payloads."""

    def __init__(self, power_bus_v: float = 12.0):
        self.power_bus_v = float(power_bus_v)
        self.is_locked = False
        self.usb_connected = False
        self.dc_power_connected = False
        self.active_module = ''
        self.camera_frames_forwarded = 0
        self.camera_frames_blocked = 0

    def is_powered(self) -> bool:
        """True only when latches are locked AND both USB-C data/control and 2-pin 12V DC contacts are mated."""
        return bool(self.is_locked and self.usb_connected and self.dc_power_connected)

    def effective_module(self) -> str:
        """Return active payload module name when powered, else empty string."""
        if not self.is_powered():
            return ''
        return self.active_module

    def should_forward_camera(self) -> bool:
        """Forward payload camera feed only when powered and module is camera-equipped."""
        if not self.is_powered():
            return False
        return self.active_module in ('', 'payload_sensor_cam')

    def record_camera_frame(self) -> bool:
        """Update frame forwarding counters and return True if the frame should publish."""
        if self.should_forward_camera():
            self.camera_frames_forwarded += 1
            return True
        self.camera_frames_blocked += 1
        return False

    def cut_power(self) -> None:
        """Immediately disable power/data gating (used on undock or fault abort)."""
        self.is_locked = False

    def telemetry_payload_json(self) -> str:
        """Serialize active payload power & link status telemetry for /rover/payload/data."""
        return json.dumps({
            'module': self.effective_module() or 'unknown_usb_c_payload',
            'power_bus_v': self.power_bus_v,
            'usb_link': True,
            'dc_power_link': bool(self.dc_power_connected),
            'locked': True,
            'camera_frames_forwarded': self.camera_frames_forwarded,
        }, sort_keys=True)


class UMPIControlNode(Node):
    def __init__(self):
        super().__init__('umpi_control_node')

        # Kinematic Constants (in meters)
        self.PIN_LOCKED_POS = 0.008
        self.PIN_UNLOCKED_POS = 0.0
        self.PIN_TRAVEL_TOLERANCE = 0.0005

        # Reentrant group so action execution loops don't block topic callbacks
        self.cb_group = ReentrantCallbackGroup()

        # Telemetry & Plug-and-Play Gating State
        self.sensor_strengths = [0.0, 0.0, 0.0, 0.0]  # [FL, FR, RL, RR] (0.0 to 1.0)
        self.current_pin_pos = 0.0
        self.usb_connected = False
        self.dc_power_connected = False
        self.is_locked = False
        self.gate = PayloadPowerDataGate(power_bus_v=12.0)

        # ----------------------------------------------------------------------
        # SUBSCRIBERS
        # ----------------------------------------------------------------------
        # 1. Analog Hall Sensor Array (Normalized signal strength 0.0 to 1.0)
        self.sub_hall = self.create_subscription(
            Float32MultiArray,
            '/rover/sensors/hall_signals',
            self._hall_cb,
            10,
            callback_group=self.cb_group,
        )

        # 2. USB Interface Physical/Electrical Link
        self.sub_usb = self.create_subscription(
            Bool,
            '/rover/sensors/usb_connected',
            self._usb_cb,
            10,
            callback_group=self.cb_group,
        )

        # 2b. Compact 2-Pin 12V DC Power Connector Link (XT30/Blade)
        self.sub_dc_power = self.create_subscription(
            Bool,
            '/rover/sensors/dc_power_connected',
            self._dc_power_cb,
            10,
            callback_group=self.cb_group,
        )

        # 3. Active Docked Module Identity (from Hall/Connector Monitor)
        self.sub_active_payload = self.create_subscription(
            String,
            '/rover/sensors/active_payload',
            self._active_payload_cb,
            10,
            callback_group=self.cb_group,
        )

        # 4. Raw Payload Camera Stream (gated onto /rover/payload/image only when powered)
        self.sub_payload_cam = self.create_subscription(
            Image,
            '/payload_sensor_cam/image',
            self._payload_cam_cb,
            10,
            callback_group=self.cb_group,
        )

        # 5. Joint States (Real-time feedback of latch pin travel)
        self.declare_parameter('joint_states_topic', '/rover/joint_states')
        self.declare_parameter('latch_command_topic', '/rover/latch_controller/commands')
        self.declare_parameter('latch_left_command_topic', '/rover/latch_left_cmd')
        self.declare_parameter('latch_right_command_topic', '/rover/latch_right_cmd')

        joint_states_topic = self.get_parameter('joint_states_topic').get_parameter_value().string_value
        latch_command_topic = self.get_parameter('latch_command_topic').get_parameter_value().string_value
        latch_left_command_topic = self.get_parameter('latch_left_command_topic').get_parameter_value().string_value
        latch_right_command_topic = self.get_parameter('latch_right_command_topic').get_parameter_value().string_value

        self.sub_joints = self.create_subscription(
            JointState,
            joint_states_topic,
            self._joint_state_cb,
            10,
            callback_group=self.cb_group,
        )
        if joint_states_topic != '/joint_states':
            self.sub_joints_fallback = self.create_subscription(
                JointState,
                '/joint_states',
                self._joint_state_cb,
                10,
                callback_group=self.cb_group,
            )

        # ----------------------------------------------------------------------
        # PUBLISHERS
        # ----------------------------------------------------------------------
        self.latch_pub = self.create_publisher(
            Float64MultiArray,
            latch_command_topic,
            10,
        )
        self.latch_left_pub = self.create_publisher(
            Float64,
            latch_left_command_topic,
            10,
        )
        self.latch_right_pub = self.create_publisher(
            Float64,
            latch_right_command_topic,
            10,
        )

        # Plug-and-Play Payload Power & Data Flow Publishers (TODO 2.2)
        self.payload_power_pub = self.create_publisher(
            Bool,
            '/rover/payload/power_status',
            10,
        )
        self.payload_module_pub = self.create_publisher(
            String,
            '/rover/payload/active_module',
            10,
        )
        self.payload_data_pub = self.create_publisher(
            String,
            '/rover/payload/data',
            10,
        )
        self.payload_image_pub = self.create_publisher(
            Image,
            '/rover/payload/image',
            10,
        )

        # 5 Hz interface status & telemetry stream timer
        self.interface_timer = self.create_timer(
            0.20,
            self._publish_payload_interface_status,
            callback_group=self.cb_group,
        )

        # ----------------------------------------------------------------------
        # ACTION SERVER & TRIGGER SERVICE WRAPPERS (Proposal §2.2)
        # ----------------------------------------------------------------------
        self.action_server = ActionServer(
            self,
            UmpiDock,
            '/umpi/dock_action',
            execute_callback=self.execute_callback,
            goal_callback=self.goal_callback,
            cancel_callback=self.cancel_callback,
            callback_group=self.cb_group,
        )
        self.action_client = ActionClient(
            self,
            UmpiDock,
            '/umpi/dock_action',
            callback_group=self.cb_group,
        )
        self.srv_dock = self.create_service(
            Trigger,
            '/umpi/dock',
            self._dock_srv_cb,
            callback_group=self.cb_group,
        )
        self.srv_undock = self.create_service(
            Trigger,
            '/umpi/undock',
            self._undock_srv_cb,
            callback_group=self.cb_group,
        )

        self.get_logger().info(
            'UMPI Action Server, Plug-and-Play Data Gate, and /umpi/{dock,undock} services initialized.'
        )

    # ==========================================================================
    # TOPIC & PLUG-AND-PLAY GATING CALLBACKS
    # ==========================================================================
    def _sync_gate_and_publish(self):
        self.gate.is_locked = bool(self.is_locked)
        self.gate.usb_connected = bool(self.usb_connected)
        self.gate.dc_power_connected = bool(self.dc_power_connected)
        self._publish_payload_interface_status()

    def _publish_payload_interface_status(self):
        self.gate.is_locked = bool(self.is_locked)
        self.gate.usb_connected = bool(self.usb_connected)
        self.gate.dc_power_connected = bool(self.dc_power_connected)
        powered = self.gate.is_powered()

        msg_power = Bool()
        msg_power.data = powered
        self.payload_power_pub.publish(msg_power)

        msg_mod = String()
        msg_mod.data = self.gate.effective_module()
        self.payload_module_pub.publish(msg_mod)

        if powered:
            msg_data = String()
            msg_data.data = self.gate.telemetry_payload_json()
            self.payload_data_pub.publish(msg_data)

    def _hall_cb(self, msg: Float32MultiArray):
        if len(msg.data) >= 4:
            self.sensor_strengths = list(msg.data[:4])

    def _usb_cb(self, msg: Bool):
        new_state = bool(msg.data)
        changed = new_state != self.usb_connected
        self.usb_connected = new_state
        self.gate.usb_connected = new_state
        if changed and not new_state:
            self._sync_gate_and_publish()

    def _dc_power_cb(self, msg: Bool):
        new_state = bool(msg.data)
        changed = new_state != self.dc_power_connected
        self.dc_power_connected = new_state
        self.gate.dc_power_connected = new_state
        if changed and not new_state:
            self._sync_gate_and_publish()

    def _active_payload_cb(self, msg: String):
        self.gate.active_module = str(msg.data)

    def _payload_cam_cb(self, msg: Image):
        if self.gate.record_camera_frame():
            self.payload_image_pub.publish(msg)

    def _joint_state_cb(self, msg: JointState):
        if 'latch_pin_left_joint' in msg.name:
            idx = msg.name.index('latch_pin_left_joint')
            if 'latch_pin_right_joint' in msg.name:
                ridx = msg.name.index('latch_pin_right_joint')
                self.current_pin_pos = 0.5 * (msg.position[idx] + msg.position[ridx])
            else:
                self.current_pin_pos = msg.position[idx]

    def _command_pins(self, target_pos: float):
        cmd_left_arr = Float64MultiArray()
        cmd_left_arr.data = [float(target_pos)]
        self.latch_pub.publish(cmd_left_arr)

        if hasattr(self, 'latch_left_pub') and self.latch_left_pub is not None:
            cmd_left = Float64()
            cmd_left.data = float(target_pos)
            self.latch_left_pub.publish(cmd_left)

        cmd_right = Float64()
        cmd_right.data = float(target_pos)
        self.latch_right_pub.publish(cmd_right)

    # ==========================================================================
    # ROS 2 SERVICE WRAPPERS (/umpi/dock & /umpi/undock)
    # ==========================================================================
    def _trigger_dock_action(
        self, command: int, timeout_sec: float = 20.0
    ) -> tuple[bool, str]:
        if not self.action_client.wait_for_server(timeout_sec=2.0):
            return (False, 'UMPI dock action server unavailable.')

        goal = UmpiDock.Goal()
        goal.command = int(command)

        start_t = time.time()
        goal_done = threading.Event()
        send_future = self.action_client.send_goal_async(goal)
        send_future.add_done_callback(lambda _fut: goal_done.set())

        if not goal_done.wait(timeout=min(2.0, timeout_sec)):
            return (False, 'Timed out waiting for UMPI dock goal acceptance.')

        goal_handle = send_future.result()
        if goal_handle is None or not goal_handle.accepted:
            return (False, 'UMPI dock action goal rejected.')

        result_done = threading.Event()
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(lambda _fut: result_done.set())

        remaining = max(0.5, timeout_sec - (time.time() - start_t))
        if not result_done.wait(timeout=remaining):
            return (False, f'UMPI dock action timed out after {timeout_sec:.1f}s.')

        wrapped = result_future.result()
        if wrapped is None or wrapped.result is None:
            return (False, 'UMPI dock action returned empty result.')

        res = wrapped.result
        return format_trigger_result(res.success, res.message, res.error_code)

    def _dock_srv_cb(self, _request, response):
        ok, msg = self._trigger_dock_action(UmpiDock.Goal.CMD_DOCK, timeout_sec=20.0)
        response.success = ok
        response.message = msg
        return response

    def _undock_srv_cb(self, _request, response):
        ok, msg = self._trigger_dock_action(UmpiDock.Goal.CMD_UNDOCK, timeout_sec=10.0)
        response.success = ok
        response.message = msg
        return response

    # ==========================================================================
    # ACTION SERVER GOAL & CANCEL HANDLERS
    # ==========================================================================
    def goal_callback(self, goal_request):
        self.get_logger().info(f'Received docking goal with command: {goal_request.command}')
        return GoalResponse.ACCEPT

    def cancel_callback(self, goal_handle):
        self.get_logger().warn('Received cancel request. Initiating emergency pin retraction...')
        self.is_locked = False
        self.gate.cut_power()
        self._sync_gate_and_publish()
        self._command_pins(self.PIN_UNLOCKED_POS)
        return CancelResponse.ACCEPT

    # ==========================================================================
    # ACTION EXECUTION PIPELINE
    # ==========================================================================
    async def execute_callback(self, goal_handle):
        goal = goal_handle.request
        feedback = UmpiDock.Feedback()
        result = UmpiDock.Result()
        start_time = time.time()

        # Extract goals and apply fallback defaults
        timeout_alignment = goal.timeout_alignment_sec if goal.timeout_alignment_sec > 0.0 else 10.0
        timeout_latch = goal.timeout_latch_travel_sec if goal.timeout_latch_travel_sec > 0.0 else 5.0
        timeout_usb = goal.timeout_usb_handshake_sec if goal.timeout_usb_handshake_sec > 0.0 else 2.0
        min_signal = goal.min_signal_threshold if goal.min_signal_threshold > 0.0 else 0.85
        max_tilt = goal.max_tilt_disparity if goal.max_tilt_disparity > 0.0 else 0.15

        # ----------------------------------------------------------------------
        # COMMAND: UNDOCK / RETRACT
        # ----------------------------------------------------------------------
        if goal.command in [UmpiDock.Goal.CMD_UNDOCK, UmpiDock.Goal.CMD_ABORT_AND_RETRACT]:
            # Cut plug-and-play payload power/data immediately before unlatching
            self.is_locked = False
            self.gate.cut_power()
            self._sync_gate_and_publish()

            feedback.current_state = UmpiDock.Feedback.STATE_RETRACTING_LATCH
            goal_handle.publish_feedback(feedback)
            self._command_pins(self.PIN_UNLOCKED_POS)

            retract_start = time.time()
            while (time.time() - retract_start) < timeout_latch:
                self._command_pins(self.PIN_UNLOCKED_POS)
                time.sleep(0.05)
                if abs(self.current_pin_pos - self.PIN_UNLOCKED_POS) <= self.PIN_TRAVEL_TOLERANCE:
                    break

            self.is_locked = False
            self._sync_gate_and_publish()
            result.success = True
            result.error_code = UmpiDock.Result.ERR_NONE
            result.message = 'Latch pins fully retracted; payload power & data isolated.'
            result.total_duration_sec = float(time.time() - start_time)
            goal_handle.succeed()
            return result

        # ----------------------------------------------------------------------
        # PHASE 1: AWAITING DOCK ALIGNMENT
        # ----------------------------------------------------------------------
        feedback.current_state = UmpiDock.Feedback.STATE_WAITING_FOR_ALIGNMENT
        phase1_start = time.time()

        while True:
            # Check for preempt/cancel
            if goal_handle.is_cancel_requested:
                return self._abort_goal(
                    goal_handle,
                    result,
                    UmpiDock.Result.ERR_ABORT_REQUESTED,
                    'Goal canceled during alignment.',
                    start_time,
                )

            elapsed_align = time.time() - phase1_start
            if elapsed_align > timeout_alignment and goal.command != UmpiDock.Goal.CMD_FORCE_LOCK:
                return self._abort_goal(
                    goal_handle,
                    result,
                    UmpiDock.Result.ERR_TIMEOUT_ALIGNMENT,
                    f'Alignment timed out after {timeout_alignment:.1f}s.',
                    start_time,
                )

            # Telemetry evaluation
            min_s = min(self.sensor_strengths)
            max_s = max(self.sensor_strengths)
            tilt_disparity = max_s - min_s
            avg_signal = sum(self.sensor_strengths) / 4.0

            # Stream feedback
            feedback.sensor_strengths = self.sensor_strengths
            feedback.sensor_contact_flags = [s >= min_signal for s in self.sensor_strengths]
            feedback.pin_stroke_m = self.current_pin_pos
            feedback.usb_link_detected = self.usb_connected
            feedback.state_elapsed_time_sec = float(elapsed_align)
            feedback.progress_percentage = float(min(30.0, (avg_signal / min_signal) * 30.0))
            goal_handle.publish_feedback(feedback)

            # Alignment criteria: All 4 sensors past threshold & planar disparity within limits
            if (min_s >= min_signal and tilt_disparity <= max_tilt) or goal.command == UmpiDock.Goal.CMD_FORCE_LOCK:
                self.get_logger().info('4-point planar contact verified. Engaging latch pins...')
                break

            time.sleep(0.05)

        # ----------------------------------------------------------------------
        # PHASE 2: ENGAGING LATCH PINS
        # ----------------------------------------------------------------------
        feedback.current_state = UmpiDock.Feedback.STATE_ENGAGING_LATCH
        self._command_pins(self.PIN_LOCKED_POS)
        phase2_start = time.time()

        while True:
            if goal_handle.is_cancel_requested:
                return self._abort_goal(
                    goal_handle,
                    result,
                    UmpiDock.Result.ERR_ABORT_REQUESTED,
                    'Goal canceled during latching.',
                    start_time,
                )

            self._command_pins(self.PIN_LOCKED_POS)
            elapsed_latch = time.time() - phase2_start

            # Guarded interlock: auto-abort if alignment slips mid-stroke
            if any(s < (min_signal * 0.7) for s in self.sensor_strengths) and goal.command != UmpiDock.Goal.CMD_FORCE_LOCK:
                return self._abort_goal(
                    goal_handle,
                    result,
                    UmpiDock.Result.ERR_ALIGNMENT_LOST_MID_LATCH,
                    'Alignment slipped during pin stroke. Auto-retracting.',
                    start_time,
                )

            if elapsed_latch > timeout_latch:
                return self._abort_goal(
                    goal_handle,
                    result,
                    UmpiDock.Result.ERR_MECHANICAL_STALL,
                    'Latch mechanism stalled or exceeded travel time.',
                    start_time,
                )

            # Calculate progress (30% to 85%)
            stroke_ratio = min(1.0, max(0.0, self.current_pin_pos / self.PIN_LOCKED_POS))
            feedback.pin_stroke_m = self.current_pin_pos
            feedback.state_elapsed_time_sec = float(elapsed_latch)
            feedback.progress_percentage = float(30.0 + (stroke_ratio * 55.0))
            goal_handle.publish_feedback(feedback)

            # Check if pin reached target stroke
            if abs(self.current_pin_pos - self.PIN_LOCKED_POS) <= self.PIN_TRAVEL_TOLERANCE:
                self.get_logger().info('Pins locked. Verifying USB handshake...')
                break

            time.sleep(0.05)

        # ----------------------------------------------------------------------
        # PHASE 3: VERIFYING USB-C & 2-PIN 12V DC POWER INTERFACE
        # ----------------------------------------------------------------------
        feedback.current_state = UmpiDock.Feedback.STATE_VERIFYING_USB
        phase3_start = time.time()

        while not (self.usb_connected and self.dc_power_connected):
            elapsed_usb = time.time() - phase3_start
            if elapsed_usb > timeout_usb:
                self.get_logger().warn('USB-C / 12V DC electrical connection timed out, but mechanical latch is secure.')
                result.error_code = UmpiDock.Result.ERR_TIMEOUT_USB_HANDSHAKE
                break

            feedback.state_elapsed_time_sec = float(elapsed_usb)
            feedback.progress_percentage = 90.0
            goal_handle.publish_feedback(feedback)
            time.sleep(0.05)

        # ----------------------------------------------------------------------
        # PHASE 4: COMPLETION
        # ----------------------------------------------------------------------
        self.is_locked = True
        self._sync_gate_and_publish()

        feedback.current_state = UmpiDock.Feedback.STATE_COMPLETED
        feedback.progress_percentage = 100.0
        feedback.usb_link_detected = bool(self.usb_connected and self.dc_power_connected)
        goal_handle.publish_feedback(feedback)

        result.success = True
        if result.error_code == UmpiDock.Result.ERR_NONE:
            result.message = 'Payload fully seated, latched, and USB-C + 2-pin 12V DC verified (power & data active).'
        else:
            result.message = 'Payload mechanically locked (USB-C / DC power handshake warning).'

        result.total_duration_sec = float(time.time() - start_time)
        goal_handle.succeed()
        return result

    def _abort_goal(self, goal_handle, result, error_code, message, start_time):
        self.get_logger().error(message)
        self.is_locked = False
        self.gate.cut_power()
        self._sync_gate_and_publish()

        # Emergency retraction
        self._command_pins(self.PIN_UNLOCKED_POS)

        result.success = False
        result.error_code = error_code
        result.message = message
        result.total_duration_sec = float(time.time() - start_time)
        goal_handle.abort()
        return result


def main(args=None):
    rclpy.init(args=args)
    node = UMPIControlNode()
    executor = MultiThreadedExecutor()
    try:
        rclpy.spin(node, executor=executor)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
