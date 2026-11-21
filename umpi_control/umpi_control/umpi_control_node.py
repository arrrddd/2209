#!/usr/bin/env python3
import time
import math
import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor

from std_msgs.msg import Bool, Float32MultiArray, Float64, Float64MultiArray
from sensor_msgs.msg import JointState
# pyrefly: ignore [missing-import]
from umpi_control.action import UmpiDock


class UMPIControlNode(Node):
    def __init__(self):
        super().__init__('umpi_control_node')

        # Kinematic Constants (in meters)
        self.PIN_LOCKED_POS = 0.008
        self.PIN_UNLOCKED_POS = 0.0
        self.PIN_TRAVEL_TOLERANCE = 0.0005

        # Reentrant group so action execution loops don't block topic callbacks
        self.cb_group = ReentrantCallbackGroup()

        # Telemetry State Variables
        self.sensor_strengths = [0.0, 0.0, 0.0, 0.0]  # [FL, FR, RL, RR] (0.0 to 1.0)
        self.current_pin_pos = 0.0
        self.usb_connected = False
        self.is_locked = False

        # ----------------------------------------------------------------------
        # SUBSCRIBERS
        # ----------------------------------------------------------------------
        # 1. Analog Hall Sensor Array (Normalized signal strength 0.0 to 1.0)
        self.sub_hall = self.create_subscription(
            Float32MultiArray,
            '/rover/sensors/hall_signals',
            self._hall_cb,
            10,
            callback_group=self.cb_group
        )

        # 2. USB Interface Physical/Electrical Link
        self.sub_usb = self.create_subscription(
            Bool,
            '/rover/sensors/usb_connected',
            self._usb_cb,
            10,
            callback_group=self.cb_group
        )

        # 3. Joint States (Real-time feedback of latch pin travel)
        self.declare_parameter('joint_states_topic', '/rover/joint_states')
        self.declare_parameter('latch_command_topic', '/rover/latch_controller/commands')
        self.declare_parameter('latch_right_command_topic', '/rover/latch_right_cmd')

        joint_states_topic = self.get_parameter('joint_states_topic').get_parameter_value().string_value
        latch_command_topic = self.get_parameter('latch_command_topic').get_parameter_value().string_value
        latch_right_command_topic = self.get_parameter('latch_right_command_topic').get_parameter_value().string_value

        self.sub_joints = self.create_subscription(
            JointState,
            joint_states_topic,
            self._joint_state_cb,
            10,
            callback_group=self.cb_group
        )
        if joint_states_topic != '/joint_states':
            self.sub_joints_fallback = self.create_subscription(
                JointState,
                '/joint_states',
                self._joint_state_cb,
                10,
                callback_group=self.cb_group
            )

        # ----------------------------------------------------------------------
        # PUBLISHERS
        # ----------------------------------------------------------------------
        self.latch_pub = self.create_publisher(
            Float64MultiArray,
            latch_command_topic,
            10
        )
        self.latch_right_pub = self.create_publisher(
            Float64,
            latch_right_command_topic,
            10
        )

        # ----------------------------------------------------------------------
        # ACTION SERVER
        # ----------------------------------------------------------------------
        self.action_server = ActionServer(
            self,
            UmpiDock,
            '/umpi/dock_action',
            execute_callback=self.execute_callback,
            goal_callback=self.goal_callback,
            cancel_callback=self.cancel_callback,
            callback_group=self.cb_group
        )

        self.get_logger().info('UMPI Action Server initialized and ready.')

    # ==========================================================================
    # TOPIC CALLBACKS
    # ==========================================================================
    def _hall_cb(self, msg: Float32MultiArray):
        if len(msg.data) >= 4:
            self.sensor_strengths = list(msg.data[:4])

    def _usb_cb(self, msg: Bool):
        self.usb_connected = msg.data

    def _joint_state_cb(self, msg: JointState):
        if 'latch_pin_left_joint' in msg.name:
            idx = msg.name.index('latch_pin_left_joint')
            if 'latch_pin_right_joint' in msg.name:
                ridx = msg.name.index('latch_pin_right_joint')
                self.current_pin_pos = 0.5 * (msg.position[idx] + msg.position[ridx])
            else:
                self.current_pin_pos = msg.position[idx]

    def _command_pins(self, target_pos: float):
        cmd_left = Float64MultiArray()
        cmd_left.data = [float(target_pos)]
        self.latch_pub.publish(cmd_left)

        cmd_right = Float64()
        cmd_right.data = float(target_pos)
        self.latch_right_pub.publish(cmd_right)

    # ==========================================================================
    # ACTION SERVER GOAL & CANCEL HANDLERS
    # ==========================================================================
    def goal_callback(self, goal_request):
        self.get_logger().info(f'Received docking goal with command: {goal_request.command}')
        return GoalResponse.ACCEPT

    def cancel_callback(self, goal_handle):
        self.get_logger().warn('Received cancel request. Initiating emergency pin retraction...')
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
        timeout_latch = goal.timeout_latch_travel_sec if goal.timeout_latch_travel_sec > 0.0 else 3.0
        timeout_usb = goal.timeout_usb_handshake_sec if goal.timeout_usb_handshake_sec > 0.0 else 2.0
        min_signal = goal.min_signal_threshold if goal.min_signal_threshold > 0.0 else 0.85
        max_tilt = goal.max_tilt_disparity if goal.max_tilt_disparity > 0.0 else 0.15

        # ----------------------------------------------------------------------
        # COMMAND: UNDOCK / RETRACT
        # ----------------------------------------------------------------------
        if goal.command in [UmpiDock.Goal.CMD_UNDOCK, UmpiDock.Goal.CMD_ABORT_AND_RETRACT]:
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
            result.success = True
            result.error_code = UmpiDock.Result.ERR_NONE
            result.message = 'Latch pins fully retracted.'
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
                return self._abort_goal(goal_handle, result, UmpiDock.Result.ERR_ABORT_REQUESTED,
                                         'Goal canceled during alignment.', start_time)

            elapsed_align = time.time() - phase1_start
            if elapsed_align > timeout_alignment and goal.command != UmpiDock.Goal.CMD_FORCE_LOCK:
                return self._abort_goal(goal_handle, result, UmpiDock.Result.ERR_TIMEOUT_ALIGNMENT,
                                         f'Alignment timed out after {timeout_alignment:.1f}s.', start_time)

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
                return self._abort_goal(goal_handle, result, UmpiDock.Result.ERR_ABORT_REQUESTED,
                                         'Goal canceled during latching.', start_time)

            self._command_pins(self.PIN_LOCKED_POS)
            elapsed_latch = time.time() - phase2_start

            # Guarded interlock: auto-abort if alignment slips mid-stroke
            if any(s < (min_signal * 0.7) for s in self.sensor_strengths) and goal.command != UmpiDock.Goal.CMD_FORCE_LOCK:
                return self._abort_goal(goal_handle, result, UmpiDock.Result.ERR_ALIGNMENT_LOST_MID_LATCH,
                                         'Alignment slipped during pin stroke. Auto-retracting.', start_time)

            if elapsed_latch > timeout_latch:
                return self._abort_goal(goal_handle, result, UmpiDock.Result.ERR_MECHANICAL_STALL,
                                         'Latch mechanism stalled or exceeded travel time.', start_time)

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
        # PHASE 3: VERIFYING USB INTERFACE
        # ----------------------------------------------------------------------
        feedback.current_state = UmpiDock.Feedback.STATE_VERIFYING_USB
        phase3_start = time.time()

        while not self.usb_connected:
            elapsed_usb = time.time() - phase3_start
            if elapsed_usb > timeout_usb:
                self.get_logger().warn('USB electrical connection timed out, but mechanical latch is secure.')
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
        feedback.current_state = UmpiDock.Feedback.STATE_COMPLETED
        feedback.progress_percentage = 100.0
        feedback.usb_link_detected = self.usb_connected
        goal_handle.publish_feedback(feedback)

        result.success = True
        if result.error_code == UmpiDock.Result.ERR_NONE:
            result.message = 'Payload fully seated, latched, and USB verified.'
        else:
            result.message = 'Payload mechanically locked (USB handshake warning).'

        result.total_duration_sec = float(time.time() - start_time)
        goal_handle.succeed()
        return result

    def _abort_goal(self, goal_handle, result, error_code, message, start_time):
        self.get_logger().error(message)
        # Emergency retraction
        self._command_pins(self.PIN_UNLOCKED_POS)
        self.is_locked = False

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