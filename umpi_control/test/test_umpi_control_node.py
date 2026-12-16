#!/usr/bin/env python3
"""Deterministic pytest suite for UMPIControlNode & PayloadPowerDataGate."""
from __future__ import annotations

import asyncio
import importlib.util
import json
from pathlib import Path
import sys
from typing import Any, Callable, Optional

import pytest


def _load_umpi_module():
    module_path = (
        Path(__file__).resolve().parents[1]
        / 'umpi_control'
        / 'umpi_control_node.py'
    )
    spec = importlib.util.spec_from_file_location('umpi_control_node_under_test', module_path)
    assert spec is not None and spec.loader is not None
    mod = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = mod
    spec.loader.exec_module(mod)
    return mod


class _FakeLogger:
    def __init__(self):
        self.infos: list[str] = []
        self.warnings: list[str] = []
        self.errors: list[str] = []

    def info(self, msg: str) -> None:
        self.infos.append(str(msg))

    def warn(self, msg: str) -> None:
        self.warnings.append(str(msg))

    def warning(self, msg: str) -> None:
        self.warnings.append(str(msg))

    def error(self, msg: str) -> None:
        self.errors.append(str(msg))


class _FakePublisher:
    def __init__(self, on_publish: Optional[Callable[[Any], None]] = None):
        self.published: list[Any] = []
        self.on_publish = on_publish

    def publish(self, msg: Any) -> None:
        self.published.append(msg)
        if self.on_publish is not None:
            self.on_publish(msg)


class _FakeGoalHandle:
    def __init__(self, request: Any):
        self.request = request
        self.is_cancel_requested = False
        self.feedbacks: list[Any] = []
        self.status: Optional[str] = None

    def publish_feedback(self, feedback: Any) -> None:
        snapshot = (
            int(feedback.current_state),
            float(feedback.progress_percentage),
            float(feedback.pin_stroke_m),
            bool(feedback.usb_link_detected),
        )
        self.feedbacks.append(snapshot)

    def succeed(self) -> None:
        self.status = 'SUCCEEDED'

    def abort(self) -> None:
        self.status = 'ABORTED'


def _ensure_fallback_ros_types(mod: Any) -> None:
    """Install lightweight message stubs matching UmpiDock.action if ROS 2 is absent."""
    if getattr(mod, '_ROS_AVAILABLE', False):
        return

    class _Bool:
        def __init__(self, data: bool = False):
            self.data = bool(data)

    class _Float64:
        def __init__(self, data: float = 0.0):
            self.data = float(data)

    class _Float64MultiArray:
        def __init__(self, data=None):
            self.data = list(data) if data is not None else []

    class _String:
        def __init__(self, data: str = ''):
            self.data = str(data)

    class _UmpiDockGoal:
        CMD_DOCK = 0
        CMD_UNDOCK = 1
        CMD_ABORT_AND_RETRACT = 2
        CMD_FORCE_LOCK = 3

        def __init__(self):
            self.command = 0
            self.payload_id = ''
            self.timeout_alignment_sec = 0.0
            self.timeout_latch_travel_sec = 0.0
            self.timeout_usb_handshake_sec = 0.0
            self.min_signal_threshold = 0.0
            self.max_tilt_disparity = 0.0

    class _UmpiDockResult:
        ERR_NONE = 0
        ERR_TIMEOUT_ALIGNMENT = 1
        ERR_TIMEOUT_LATCH_TRAVEL = 2
        ERR_TIMEOUT_USB_HANDSHAKE = 3
        ERR_ALIGNMENT_LOST_MID_LATCH = 4
        ERR_MECHANICAL_STALL = 5
        ERR_ABORT_REQUESTED = 6

        def __init__(self):
            self.success = False
            self.error_code = 0
            self.message = ''
            self.total_duration_sec = 0.0

    class _UmpiDockFeedback:
        STATE_IDLE = 0
        STATE_WAITING_FOR_ALIGNMENT = 1
        STATE_ENGAGING_LATCH = 2
        STATE_VERIFYING_USB = 3
        STATE_RETRACTING_LATCH = 4
        STATE_COMPLETED = 5
        STATE_FAULT_RECOVERY = 6

        def __init__(self):
            self.current_state = 0
            self.progress_percentage = 0.0
            self.sensor_strengths = [0.0, 0.0, 0.0, 0.0]
            self.sensor_contact_flags = [False, False, False, False]
            self.pin_stroke_m = 0.0
            self.usb_link_detected = False
            self.state_elapsed_time_sec = 0.0

    class _UmpiDock:
        Goal = _UmpiDockGoal
        Result = _UmpiDockResult
        Feedback = _UmpiDockFeedback

    mod.Bool = _Bool
    mod.Float64 = _Float64
    mod.Float64MultiArray = _Float64MultiArray
    mod.String = _String
    mod.UmpiDock = _UmpiDock


@pytest.fixture
def umpi_mod():
    mod = _load_umpi_module()
    _ensure_fallback_ros_types(mod)
    return mod


def _make_node(mod: Any):
    cls = mod.UMPIControlNode
    node = cls.__new__(cls)
    node.PIN_LOCKED_POS = 0.008
    node.PIN_UNLOCKED_POS = 0.0
    node.PIN_TRAVEL_TOLERANCE = 0.0005

    node.sensor_strengths = [0.0, 0.0, 0.0, 0.0]
    node.current_pin_pos = 0.0
    node.usb_connected = False
    node.dc_power_connected = False
    node.is_locked = False
    node.gate = mod.PayloadPowerDataGate(power_bus_v=12.0)

    node._logger = _FakeLogger()
    node.get_logger = lambda: node._logger

    node.latch_pub = _FakePublisher()
    node.latch_left_pub = _FakePublisher()
    node.latch_right_pub = _FakePublisher()
    node.payload_power_pub = _FakePublisher()
    node.payload_module_pub = _FakePublisher()
    node.payload_data_pub = _FakePublisher()
    node.payload_image_pub = _FakePublisher()
    return node


def _make_goal(mod: Any, command: int = 0, **kwargs):
    goal = mod.UmpiDock.Goal()
    goal.command = int(command)
    goal.timeout_alignment_sec = float(kwargs.get('timeout_alignment_sec', 0.25))
    goal.timeout_latch_travel_sec = float(kwargs.get('timeout_latch_travel_sec', 0.25))
    goal.timeout_usb_handshake_sec = float(kwargs.get('timeout_usb_handshake_sec', 0.25))
    goal.min_signal_threshold = float(kwargs.get('min_signal_threshold', 0.85))
    goal.max_tilt_disparity = float(kwargs.get('max_tilt_disparity', 0.15))
    return goal


def test_nominal_dock_succeeds_and_activates_power_data(umpi_mod):
    node = _make_node(umpi_mod)
    node.sensor_strengths = [0.95, 0.96, 0.94, 0.95]
    node.usb_connected = True
    node.dc_power_connected = True
    node.gate.active_module = 'payload_sensor_cam'

    def advance_pin(msg):
        if msg.data and abs(msg.data[0] - 0.008) < 1e-6:
            node.current_pin_pos = 0.008

    node.latch_pub.on_publish = advance_pin
    gh = _FakeGoalHandle(_make_goal(umpi_mod, umpi_mod.UmpiDock.Goal.CMD_DOCK))

    res = asyncio.run(node.execute_callback(gh))

    assert gh.status == 'SUCCEEDED'
    assert res.success is True
    assert res.error_code == umpi_mod.UmpiDock.Result.ERR_NONE
    assert node.is_locked is True
    assert node.gate.is_powered() is True
    assert node.gate.effective_module() == 'payload_sensor_cam'
    assert node.payload_power_pub.published[-1].data is True
    assert node.payload_module_pub.published[-1].data == 'payload_sensor_cam'

    states = [s[0] for s in gh.feedbacks]
    assert umpi_mod.UmpiDock.Feedback.STATE_WAITING_FOR_ALIGNMENT in states
    assert umpi_mod.UmpiDock.Feedback.STATE_ENGAGING_LATCH in states
    assert umpi_mod.UmpiDock.Feedback.STATE_COMPLETED in states


def test_alignment_timeout_aborts(umpi_mod):
    node = _make_node(umpi_mod)
    node.sensor_strengths = [0.40, 0.42, 0.39, 0.41]
    gh = _FakeGoalHandle(
        _make_goal(
            umpi_mod,
            umpi_mod.UmpiDock.Goal.CMD_DOCK,
            timeout_alignment_sec=0.15,
        )
    )

    res = asyncio.run(node.execute_callback(gh))

    assert gh.status == 'ABORTED'
    assert res.success is False
    assert res.error_code == umpi_mod.UmpiDock.Result.ERR_TIMEOUT_ALIGNMENT
    assert node.is_locked is False
    assert node.gate.is_powered() is False
    assert list(node.latch_pub.published[-1].data) == [0.0]
    assert node.latch_right_pub.published[-1].data == 0.0


def test_tilt_disparity_rejects_alignment(umpi_mod):
    node = _make_node(umpi_mod)
    # min >= 0.80 satisfied, but disparity 1.0 - 0.81 = 0.19 > 0.15 must fail alignment
    node.sensor_strengths = [1.0, 1.0, 0.81, 0.81]
    gh = _FakeGoalHandle(
        _make_goal(
            umpi_mod,
            umpi_mod.UmpiDock.Goal.CMD_DOCK,
            timeout_alignment_sec=0.15,
            min_signal_threshold=0.80,
            max_tilt_disparity=0.15,
        )
    )

    res = asyncio.run(node.execute_callback(gh))

    assert gh.status == 'ABORTED'
    assert res.success is False
    assert res.error_code == umpi_mod.UmpiDock.Result.ERR_TIMEOUT_ALIGNMENT
    assert node.is_locked is False


def test_mid_stroke_alignment_slip_interlock(umpi_mod):
    node = _make_node(umpi_mod)
    node.sensor_strengths = [0.95, 0.95, 0.95, 0.95]

    def slip_on_latch(msg):
        if msg.data and abs(msg.data[0] - 0.008) < 1e-6:
            # Drop below 0.85 * 0.7 = 0.595 during Phase 2 stroke
            node.sensor_strengths = [0.50, 0.95, 0.95, 0.95]

    node.latch_pub.on_publish = slip_on_latch
    gh = _FakeGoalHandle(_make_goal(umpi_mod, umpi_mod.UmpiDock.Goal.CMD_DOCK))

    res = asyncio.run(node.execute_callback(gh))

    assert gh.status == 'ABORTED'
    assert res.success is False
    assert res.error_code == umpi_mod.UmpiDock.Result.ERR_ALIGNMENT_LOST_MID_LATCH
    assert node.is_locked is False
    assert node.gate.is_powered() is False
    assert list(node.latch_pub.published[-1].data) == [0.0]
    assert node.latch_right_pub.published[-1].data == 0.0


def test_mechanical_stall_aborts_and_retracts(umpi_mod):
    node = _make_node(umpi_mod)
    node.sensor_strengths = [0.95, 0.95, 0.95, 0.95]
    # Simulate jammed latch stuck at 2.0 mm despite commands
    node.current_pin_pos = 0.002

    gh = _FakeGoalHandle(
        _make_goal(
            umpi_mod,
            umpi_mod.UmpiDock.Goal.CMD_DOCK,
            timeout_latch_travel_sec=0.15,
        )
    )

    res = asyncio.run(node.execute_callback(gh))

    assert gh.status == 'ABORTED'
    assert res.success is False
    assert res.error_code == umpi_mod.UmpiDock.Result.ERR_MECHANICAL_STALL
    assert node.is_locked is False
    assert list(node.latch_pub.published[-1].data) == [0.0]
    assert node.latch_right_pub.published[-1].data == 0.0


def test_goal_cancel_during_alignment_and_latching(umpi_mod):
    # Case A: Cancel during alignment wait
    node_a = _make_node(umpi_mod)
    gh_a = _FakeGoalHandle(_make_goal(umpi_mod, umpi_mod.UmpiDock.Goal.CMD_DOCK))
    gh_a.is_cancel_requested = True

    res_a = asyncio.run(node_a.execute_callback(gh_a))
    assert gh_a.status == 'ABORTED'
    assert res_a.success is False
    assert res_a.error_code == umpi_mod.UmpiDock.Result.ERR_ABORT_REQUESTED
    assert list(node_a.latch_pub.published[-1].data) == [0.0]

    # Case B: Cancel mid-stroke during latching
    node_b = _make_node(umpi_mod)
    node_b.sensor_strengths = [0.95, 0.95, 0.95, 0.95]
    gh_b = _FakeGoalHandle(_make_goal(umpi_mod, umpi_mod.UmpiDock.Goal.CMD_DOCK))

    def cancel_on_latch(msg):
        if msg.data and abs(msg.data[0] - 0.008) < 1e-6:
            gh_b.is_cancel_requested = True

    node_b.latch_pub.on_publish = cancel_on_latch
    res_b = asyncio.run(node_b.execute_callback(gh_b))

    assert gh_b.status == 'ABORTED'
    assert res_b.success is False
    assert res_b.error_code == umpi_mod.UmpiDock.Result.ERR_ABORT_REQUESTED
    assert node_b.is_locked is False
    assert list(node_b.latch_pub.published[-1].data) == [0.0]


def test_usb_handshake_timeout_locks_with_warning_and_keeps_power_off(umpi_mod):
    node = _make_node(umpi_mod)
    node.sensor_strengths = [0.95, 0.95, 0.95, 0.95]
    node.usb_connected = False

    def advance_pin(msg):
        if msg.data and abs(msg.data[0] - 0.008) < 1e-6:
            node.current_pin_pos = 0.008

    node.latch_pub.on_publish = advance_pin
    gh = _FakeGoalHandle(
        _make_goal(
            umpi_mod,
            umpi_mod.UmpiDock.Goal.CMD_DOCK,
            timeout_usb_handshake_sec=0.15,
        )
    )

    res = asyncio.run(node.execute_callback(gh))

    assert gh.status == 'SUCCEEDED'
    assert res.success is True
    assert res.error_code == umpi_mod.UmpiDock.Result.ERR_TIMEOUT_USB_HANDSHAKE
    assert node.is_locked is True
    # Latch holds mechanically, but 12V USB power/data stays OFF without electrical link
    assert node.gate.is_powered() is False
    assert node.payload_power_pub.published[-1].data is False


def test_undock_retracts_pins_and_isolates_power_immediately(umpi_mod):
    node = _make_node(umpi_mod)
    node.is_locked = True
    node.usb_connected = True
    node.dc_power_connected = True
    node.current_pin_pos = 0.008
    node.gate.is_locked = True
    node.gate.usb_connected = True
    node.gate.dc_power_connected = True
    node.gate.active_module = 'payload_sensor_cam'
    assert node.gate.is_powered() is True

    power_states_seen: list[bool] = []

    def retract_pin(msg):
        power_states_seen.append(node.gate.is_powered())
        if msg.data and abs(msg.data[0]) < 1e-6:
            node.current_pin_pos = 0.0

    node.latch_pub.on_publish = retract_pin
    gh = _FakeGoalHandle(_make_goal(umpi_mod, umpi_mod.UmpiDock.Goal.CMD_UNDOCK))

    res = asyncio.run(node.execute_callback(gh))

    assert gh.status == 'SUCCEEDED'
    assert res.success is True
    assert res.error_code == umpi_mod.UmpiDock.Result.ERR_NONE
    # Power must already be False before retraction pin command fires
    assert power_states_seen and power_states_seen[0] is False
    assert node.is_locked is False
    assert node.gate.is_powered() is False
    assert node.gate.should_forward_camera() is False
    assert list(node.latch_pub.published[-1].data) == [0.0]
    assert node.latch_right_pub.published[-1].data == 0.0


def test_plug_and_play_gate_and_trigger_result_formatting(umpi_mod):
    gate = umpi_mod.PayloadPowerDataGate(power_bus_v=12.0)
    assert gate.is_powered() is False
    assert gate.record_camera_frame() is False
    assert gate.camera_frames_blocked == 1

    gate.is_locked = True
    gate.usb_connected = True
    gate.dc_power_connected = True
    gate.active_module = 'payload_sensor_cam'
    assert gate.is_powered() is True
    assert gate.record_camera_frame() is True
    assert gate.camera_frames_forwarded == 1

    parsed = json.loads(gate.telemetry_payload_json())
    assert parsed['module'] == 'payload_sensor_cam'
    assert parsed['power_bus_v'] == 12.0
    assert parsed['usb_link'] is True
    assert parsed['dc_power_link'] is True

    gate.dc_power_connected = False
    assert gate.is_powered() is False
    assert gate.record_camera_frame() is False
    gate.dc_power_connected = True

    gate.active_module = 'test_payload_usb_c'
    assert gate.is_powered() is True
    assert gate.record_camera_frame() is False

    gate.cut_power()
    assert gate.is_powered() is False
    assert gate.effective_module() == ''

    assert umpi_mod.format_trigger_result(True, 'done', 0) == (True, 'done')
    assert umpi_mod.format_trigger_result(False, 'stall', 5) == (False, '[ERR 5] stall')


def test_dc_power_disconnected_blocks_12v_power_even_when_usb_and_latch_ok(umpi_mod):
    node = _make_node(umpi_mod)
    node.sensor_strengths = [0.96, 0.96, 0.96, 0.96]
    node.usb_connected = True
    node.dc_power_connected = False
    node.gate.active_module = 'payload_sensor_cam'

    def advance_pin(msg):
        if msg.data and abs(msg.data[0] - 0.008) < 1e-6:
            node.current_pin_pos = 0.008

    node.latch_pub.on_publish = advance_pin
    gh = _FakeGoalHandle(
        _make_goal(
            umpi_mod,
            umpi_mod.UmpiDock.Goal.CMD_DOCK,
            timeout_usb_handshake_sec=0.15,
        )
    )

    res = asyncio.run(node.execute_callback(gh))

    assert gh.status == 'SUCCEEDED'
    assert res.success is True
    assert res.error_code == umpi_mod.UmpiDock.Result.ERR_TIMEOUT_USB_HANDSHAKE
    assert node.is_locked is True
    assert node.gate.is_powered() is False
    assert node.payload_power_pub.published[-1].data is False


def test_dc_power_contact_distance_computation():
    import math
    usb_sim_path = (
        Path(__file__).resolve().parents[2]
        / 'arm_controller'
        / 'arm_controller'
        / 'usb_connector_simulator_node.py'
    )
    hall_sim_path = (
        Path(__file__).resolve().parents[2]
        / 'arm_controller'
        / 'arm_controller'
        / 'hall_sensor_simulator_node.py'
    )
    # Minimal package stub so `from arm_controller.hall_sensor_simulator_node import ...` works standalone
    pkg_name = 'arm_controller'
    if pkg_name not in sys.modules:
        import types
        sys.modules[pkg_name] = types.ModuleType(pkg_name)
    h_spec = importlib.util.spec_from_file_location('arm_controller.hall_sensor_simulator_node', hall_sim_path)
    h_mod = importlib.util.module_from_spec(h_spec)
    sys.modules[h_spec.name] = h_mod
    h_spec.loader.exec_module(h_mod)

    u_spec = importlib.util.spec_from_file_location('arm_controller.usb_connector_simulator_node', usb_sim_path)
    u_mod = importlib.util.module_from_spec(u_spec)
    sys.modules[u_spec.name] = u_mod
    u_spec.loader.exec_module(u_mod)

    f_pos = (0.60, 0.0125, 0.7092)
    r_quat = (0.0, 0.0, 0.0, 1.0)

    # Flush seated payload at (0.60, 0.00, 0.7160) -> DC tip at (0.60, 0.0125, 0.70955), clearance 0.35 mm
    ok, dist = u_mod.compute_dc_power_connection(f_pos, r_quat, (0.60, 0.00, 0.7160), r_quat)
    assert ok is True
    assert abs(dist - 0.00035) < 1e-6

    # +4 mm vertical gap -> disconnected
    ok_gap, dist_gap = u_mod.compute_dc_power_connection(f_pos, r_quat, (0.60, 0.00, 0.7200), r_quat)
    assert ok_gap is False
    assert dist_gap > 0.003

    # +3 mm radial X offset -> disconnected
    ok_rad, _ = u_mod.compute_dc_power_connection(f_pos, r_quat, (0.603, 0.00, 0.7160), r_quat)
    assert ok_rad is False

    # 180 deg yaw reversal -> polarized shroud blocks connection
    rev_quat = (0.0, 0.0, 1.0, 0.0)
    ok_rev, _ = u_mod.compute_dc_power_connection(f_pos, r_quat, (0.60, 0.00, 0.7160), rev_quat)
    assert ok_rev is False
