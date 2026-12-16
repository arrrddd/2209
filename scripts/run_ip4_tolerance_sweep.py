#!/usr/bin/env python3
"""
Automated IP-4 Alignment Tolerance Sweep Runner (Proposal §2.3 & Table 3.1).

Launches Ignition Gazebo 6 + MoveIt 2 + UMPI nodes once, then executes physical
arm-delivered payload docking trials across positional (ΔX, ΔY, 2D diagonal) and
angular (Δroll, Δpitch, Δyaw) independent variables, logging Boolean docking success,
docking duration (s), and full sensor/pose telemetry to CSV under reports/data/.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import os
import signal
import subprocess
import sys
import threading
import time
from datetime import datetime, timezone
from pathlib import Path
from typing import Optional

from PIL import Image
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image as RosImage, JointState
from std_msgs.msg import Bool, Float32, Float32MultiArray, String
from tf2_msgs.msg import TFMessage


DATA_DIR = Path("/home/arda/source/2209/reports/data")
FIG_DIR = Path("/home/arda/source/2209/reports/figures")
DATA_DIR.mkdir(parents=True, exist_ok=True)
FIG_DIR.mkdir(parents=True, exist_ok=True)

SMOKE_TRIALS = [
    ("baseline", 0.0, 0.0, 0.0, 0.0, 0.0),
    ("dx_pos", 4.0, 0.0, 0.0, 0.0, 0.0),
    ("dx_pos", 10.0, 0.0, 0.0, 0.0, 0.0),
]

R2_VERIFY_TRIALS = [
    ("baseline", 0.0, 0.0, 0.0, 0.0, 0.0),
    ("baseline", 0.0, 0.0, 0.0, 0.0, 0.0),
    ("baseline", 0.0, 0.0, 0.0, 0.0, 0.0),
    ("baseline", 0.0, 0.0, 0.0, 0.0, 0.0),
    ("baseline", 0.0, 0.0, 0.0, 0.0, 0.0),
    ("droll_sweep", 0.0, 0.0, -15.0, 0.0, 0.0),
    ("droll_sweep", 0.0, 0.0, -8.0, 0.0, 0.0),
    ("droll_sweep", 0.0, 0.0, 8.0, 0.0, 0.0),
    ("droll_sweep", 0.0, 0.0, 15.0, 0.0, 0.0),
    ("dpitch_sweep", 0.0, 0.0, 0.0, -15.0, 0.0),
    ("dpitch_sweep", 0.0, 0.0, 0.0, 15.0, 0.0),
]

PITCH_CHECK_TRIALS = [
    ("baseline", 0.0, 0.0, 0.0, 0.0, 0.0),
    ("dpitch_sweep", 0.0, 0.0, 0.0, -15.0, 0.0),
    ("dpitch_sweep", 0.0, 0.0, 0.0, 15.0, 0.0),
    ("dpitch_sweep", 0.0, 0.0, 0.0, -8.0, 0.0),
    ("dpitch_sweep", 0.0, 0.0, 0.0, 8.0, 0.0),
]

SYM_CHECK_TRIALS = [
    ("baseline", 0.0, 0.0, 0.0, 0.0, 0.0),
    ("dx_sweep", -10.0, 0.0, 0.0, 0.0, 0.0),
    ("dx_sweep", 10.0, 0.0, 0.0, 0.0, 0.0),
    ("dy_sweep", 0.0, -10.0, 0.0, 0.0, 0.0),
    ("dy_sweep", 0.0, 10.0, 0.0, 0.0, 0.0),
    ("diag_2d", 3.0, 3.0, 0.0, 0.0, 0.0),
    ("diag_2d", -5.0, 5.0, 0.0, 0.0, 0.0),
    ("diag_2d", 10.0, 10.0, 0.0, 0.0, 0.0),
]

PLANNING_METHOD_DESC = (
    "Unified MoveIt 2 MoveGroupInterface OMPL joint-space planning (with unified "
    "analytical 6-DOF spherical-wrist IK targets, continuous no-flip branch) and "
    "MoveIt 2 computeCartesianPath vertical lift/descent over ros2_control "
    "JointTrajectoryController"
)

FULL_TRIALS = [
    # Baseline repeatability (5 required -> 100% hard gate before sweeps)
    ("baseline", 0.0, 0.0, 0.0, 0.0, 0.0),
    ("baseline", 0.0, 0.0, 0.0, 0.0, 0.0),
    ("baseline", 0.0, 0.0, 0.0, 0.0, 0.0),
    ("baseline", 0.0, 0.0, 0.0, 0.0, 0.0),
    ("baseline", 0.0, 0.0, 0.0, 0.0, 0.0),
    # ΔX sweep (8)
    ("dx_sweep", -10.0, 0.0, 0.0, 0.0, 0.0),
    ("dx_sweep", -7.0, 0.0, 0.0, 0.0, 0.0),
    ("dx_sweep", -5.0, 0.0, 0.0, 0.0, 0.0),
    ("dx_sweep", -3.0, 0.0, 0.0, 0.0, 0.0),
    ("dx_sweep", 3.0, 0.0, 0.0, 0.0, 0.0),
    ("dx_sweep", 5.0, 0.0, 0.0, 0.0, 0.0),
    ("dx_sweep", 7.0, 0.0, 0.0, 0.0, 0.0),
    ("dx_sweep", 10.0, 0.0, 0.0, 0.0, 0.0),
    # ΔY sweep (8)
    ("dy_sweep", 0.0, -10.0, 0.0, 0.0, 0.0),
    ("dy_sweep", 0.0, -7.0, 0.0, 0.0, 0.0),
    ("dy_sweep", 0.0, -5.0, 0.0, 0.0, 0.0),
    ("dy_sweep", 0.0, -3.0, 0.0, 0.0, 0.0),
    ("dy_sweep", 0.0, 3.0, 0.0, 0.0, 0.0),
    ("dy_sweep", 0.0, 5.0, 0.0, 0.0, 0.0),
    ("dy_sweep", 0.0, 7.0, 0.0, 0.0, 0.0),
    ("dy_sweep", 0.0, 10.0, 0.0, 0.0, 0.0),
    # 2D diagonal (ΔX, ΔY) symmetric sweep (6)
    ("diag_2d", 3.0, 3.0, 0.0, 0.0, 0.0),
    ("diag_2d", -3.0, -3.0, 0.0, 0.0, 0.0),
    ("diag_2d", 5.0, -5.0, 0.0, 0.0, 0.0),
    ("diag_2d", -5.0, 5.0, 0.0, 0.0, 0.0),
    ("diag_2d", 10.0, 10.0, 0.0, 0.0, 0.0),
    ("diag_2d", -10.0, -10.0, 0.0, 0.0, 0.0),
    # ΔRoll sweep (4)
    ("droll_sweep", 0.0, 0.0, -15.0, 0.0, 0.0),
    ("droll_sweep", 0.0, 0.0, -8.0, 0.0, 0.0),
    ("droll_sweep", 0.0, 0.0, 8.0, 0.0, 0.0),
    ("droll_sweep", 0.0, 0.0, 15.0, 0.0, 0.0),
    # ΔPitch sweep (4)
    ("dpitch_sweep", 0.0, 0.0, 0.0, -15.0, 0.0),
    ("dpitch_sweep", 0.0, 0.0, 0.0, -8.0, 0.0),
    ("dpitch_sweep", 0.0, 0.0, 0.0, 8.0, 0.0),
    ("dpitch_sweep", 0.0, 0.0, 0.0, 15.0, 0.0),
    # ΔYaw sweep (4)
    ("dyaw_sweep", 0.0, 0.0, 0.0, 0.0, -18.0),
    ("dyaw_sweep", 0.0, 0.0, 0.0, 0.0, -10.0),
    ("dyaw_sweep", 0.0, 0.0, 0.0, 0.0, 10.0),
    ("dyaw_sweep", 0.0, 0.0, 0.0, 0.0, 18.0),
]

CSV_FIELDS = [
    "trial_id",
    "group",
    "err_x_mm",
    "err_y_mm",
    "err_roll_deg",
    "err_pitch_deg",
    "err_yaw_deg",
    "pre_release_x_m",
    "pre_release_y_m",
    "pre_release_z_m",
    "settled_x_m",
    "settled_y_m",
    "settled_z_m",
    "settled_dx_mm",
    "settled_dy_mm",
    "settled_radial_mm",
    "settled_tilt_deg",
    "settled_yaw_deg",
    "hall_min",
    "hall_max",
    "hall_disparity",
    "usb_connected",
    "usb_tip_dist_mm",
    "dc_power_connected",
    "dc_power_tip_dist_mm",
    "latch_left_mm",
    "latch_right_mm",
    "dock_success",
    "dock_duration_s",
    "release_to_lock_s",
    "power_status",
    "active_module",
    "error_message",
]


def quat_to_tilt_and_yaw_deg(qx: float, qy: float, qz: float, qw: float) -> tuple[float, float]:
    n = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw) or 1.0
    x, y, z, w = qx / n, qy / n, qz / n, qw / n
    # +Z body axis in world: (2*(xz + wy), 2*(yz - wx), 1 - 2*(xx + yy))
    zz = max(-1.0, min(1.0, 1.0 - 2.0 * (x * x + y * y)))
    tilt_deg = math.degrees(math.acos(zz))
    # yaw about world Z from +X body axis projected onto XY
    xx = 1.0 - 2.0 * (y * y + z * z)
    xy = 2.0 * (x * y + z * w)
    yaw_deg = math.degrees(math.atan2(xy, xx))
    return tilt_deg, yaw_deg


class SweepObserver(Node):
    def __init__(self):
        super().__init__("ip4_tolerance_sweep_observer")
        self.lock = threading.Lock()
        self.cam_pose: Optional[tuple[float, float, float, float, float, float, float]] = None
        self.latch_left = 0.0
        self.latch_right = 0.0
        self.hall = [0.0, 0.0, 0.0, 0.0]
        self.usb_connected = False
        self.tip_dist_m = -1.0
        self.dc_power_connected = False
        self.dc_tip_dist_m = -1.0
        self.power_status = False
        self.active_module = ""
        self.last_insp_img: Optional[RosImage] = None
        self.arm_joints_seen = False
        self._required_arm_joints = {
            "j1", "j2", "j3", "j4", "j5", "j6",
            "left_gripper_joint", "right_gripper_joint",
        }

        self.create_subscription(TFMessage, "/world/landing_platform_world/pose/info", self._cb_pose, 10)
        self.create_subscription(JointState, "/joint_states", self._cb_arm_js, 10)
        self.create_subscription(JointState, "/rover/joint_states", self._cb_rover_js, 10)
        self.create_subscription(Float32MultiArray, "/rover/sensors/hall_signals", self._cb_hall, 10)
        self.create_subscription(Bool, "/rover/sensors/usb_connected", self._cb_usb, 10)
        self.create_subscription(Float32, "/rover/sensors/usb_c_tip_distance_m", self._cb_tip, 10)
        self.create_subscription(Bool, "/rover/sensors/dc_power_connected", self._cb_dc, 10)
        self.create_subscription(Float32, "/rover/sensors/dc_power_tip_distance_m", self._cb_dc_tip, 10)
        self.create_subscription(Bool, "/rover/payload/power_status", self._cb_power, 10)
        self.create_subscription(String, "/rover/payload/active_module", self._cb_module, 10)
        self.create_subscription(RosImage, "/inspection_camera/image", self._cb_insp, 10)

    def _cb_arm_js(self, msg: JointState):
        with self.lock:
            if not self.arm_joints_seen and self._required_arm_joints.issubset(msg.name):
                self.arm_joints_seen = True

    def _cb_pose(self, msg: TFMessage):
        with self.lock:
            for tf in msg.transforms:
                if tf.child_frame_id == "payload_sensor_cam":
                    t = tf.transform.translation
                    r = tf.transform.rotation
                    self.cam_pose = (t.x, t.y, t.z, r.x, r.y, r.z, r.w)

    def _cb_rover_js(self, msg: JointState):
        with self.lock:
            for n, p in zip(msg.name, msg.position):
                if n == "latch_pin_left_joint":
                    self.latch_left = float(p)
                elif n == "latch_pin_right_joint":
                    self.latch_right = float(p)

    def _cb_hall(self, msg: Float32MultiArray):
        with self.lock:
            if len(msg.data) == 4:
                self.hall = [float(v) for v in msg.data]

    def _cb_usb(self, msg: Bool):
        with self.lock:
            self.usb_connected = bool(msg.data)

    def _cb_tip(self, msg: Float32):
        with self.lock:
            self.tip_dist_m = float(msg.data)

    def _cb_dc(self, msg: Bool):
        with self.lock:
            self.dc_power_connected = bool(msg.data)

    def _cb_dc_tip(self, msg: Float32):
        with self.lock:
            self.dc_tip_dist_m = float(msg.data)

    def _cb_power(self, msg: Bool):
        with self.lock:
            self.power_status = bool(msg.data)

    def _cb_module(self, msg: String):
        with self.lock:
            self.active_module = msg.data

    def _cb_insp(self, msg: RosImage):
        with self.lock:
            self.last_insp_img = msg

    def snapshot(self) -> dict:
        with self.lock:
            return {
                "cam_pose": self.cam_pose,
                "latch_left": self.latch_left,
                "latch_right": self.latch_right,
                "hall": list(self.hall),
                "usb_connected": self.usb_connected,
                "tip_dist_m": self.tip_dist_m,
                "dc_power_connected": self.dc_power_connected,
                "dc_tip_dist_m": self.dc_tip_dist_m,
                "power_status": self.power_status,
                "active_module": self.active_module,
                "last_insp_img": self.last_insp_img,
                "arm_joints_seen": self.arm_joints_seen,
            }

    def save_insp_png(self, path: Path) -> bool:
        snap = self.snapshot()
        msg = snap["last_insp_img"]
        if msg is None:
            return False
        mode = "RGB" if msg.encoding in ("rgb8", "bgr8") else "L"
        img = Image.frombytes(mode, (msg.width, msg.height), bytes(msg.data))
        if msg.encoding == "bgr8":
            b, g, r = img.split()
            img = Image.merge("RGB", (r, g, b))
        img.save(path)
        return True


def reset_payload_and_undock(env: dict) -> None:
    subprocess.run(
        ["ros2", "service", "call", "/umpi/undock", "std_srvs/srv/Trigger", "{}"],
        env=env,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
        timeout=15,
        check=False,
    )
    for model_pose in (
        'name: "arm" position {x: 0.16 y: 1.03 z: 0.45} orientation {x: 0.0 y: 0.0 z: 0.0 w: 1.0}',
        'name: "rover" position {x: 0.60 y: 0.00 z: 0.45} orientation {x: 0.0 y: 0.0 z: 0.0 w: 1.0}',
        'name: "payload_sensor_cam" position {x: -0.04 y: 0.42 z: 0.455} orientation {x: 0.0 y: 0.0 z: 0.0 w: 1.0}',
    ):
        subprocess.run(
            [
                "ign", "service", "-s", "/world/landing_platform_world/set_pose",
                "--reqtype", "ignition.msgs.Pose",
                "--reptype", "ignition.msgs.Boolean",
                "--timeout", "3000",
                "--req", model_pose,
            ],
            env=env,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            timeout=5,
            check=False,
        )
    time.sleep(0.8)


def write_json_summary(
    out_json: Path,
    mode: str,
    rows: list[dict],
    baseline_ok_count: int,
    planned_total: int,
    gate_passed: bool,
) -> None:
    groups: dict[str, dict] = {}
    for row in rows:
        grp = row["group"]
        bucket = groups.setdefault(grp, {"rows": []})
        bucket["rows"].append(row)

    group_summary: dict[str, dict] = {}
    for grp, bucket in groups.items():
        grows = bucket["rows"]
        passed = sum(1 for r in grows if r["dock_success"])
        total = len(grows)
        ok_rows = [r for r in grows if r["dock_success"]]
        mean_rad = round(sum(r["settled_radial_mm"] for r in ok_rows) / len(ok_rows), 3) if ok_rows else None
        mean_dur = round(sum(r["dock_duration_s"] for r in ok_rows) / len(ok_rows), 3) if ok_rows else None
        group_summary[grp] = {
            "total": total,
            "passed": passed,
            "failed": total - passed,
            "pass_rate_pct": round(100.0 * passed / total, 1) if total else 0.0,
            "mean_settled_radial_mm": mean_rad,
            "mean_dock_duration_s": mean_dur,
        }

    baseline_total = sum(1 for r in rows if r["group"] == "baseline")
    passed_trials = sum(1 for r in rows if r["dock_success"])
    payload = {
        "metadata": {
            "mode": mode,
            "generated_at_utc": datetime.now(timezone.utc).isoformat(),
            "planning_method": PLANNING_METHOD_DESC,
            "dock_center_world_m": [0.60, 0.00, 0.716],
            "funnel_capture_half_width_mm": 7.75,
            "planned_trials": planned_total,
            "executed_trials": len(rows),
            "baseline_passed": baseline_ok_count,
            "baseline_total": baseline_total,
            "baseline_gate_passed": gate_passed,
            "passed_trials": passed_trials,
            "failed_trials": len(rows) - passed_trials,
            "pass_rate_pct": round(100.0 * passed_trials / len(rows), 1) if rows else 0.0,
        },
        "group_summary": group_summary,
        "trials": rows,
    }
    out_json.parent.mkdir(parents=True, exist_ok=True)
    with open(out_json, "w") as jf:
        json.dump(payload, jf, indent=2)


def cleanup_stale_gazebo() -> None:
    """Terminate any orphaned ign gazebo server/gui processes via /proc."""
    my_pid = os.getpid()
    targets: list[int] = []
    for entry in Path("/proc").iterdir():
        if not entry.name.isdigit():
            continue
        pid = int(entry.name)
        if pid == my_pid:
            continue
        try:
            cmdline = (entry / "cmdline").read_bytes().replace(b"\x00", b" ").decode("utf-8", errors="ignore").strip()
        except OSError:
            continue
        if cmdline.startswith("ign gazebo") or "ruby /usr/bin/ign gazebo" in cmdline:
            targets.append(pid)
    for pid in targets:
        try:
            os.kill(pid, signal.SIGTERM)
        except OSError:
            pass
    if targets:
        time.sleep(0.5)
        for pid in targets:
            try:
                os.kill(pid, signal.SIGKILL)
            except OSError:
                pass


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--mode", choices=("smoke", "pitch_check", "sym_check", "r2_verify", "full"), default="smoke")
    parser.add_argument("--out", default="")
    parser.add_argument("--json-out", default="")
    args = parser.parse_args()

    cleanup_stale_gazebo()

    if args.mode == "smoke":
        trials = SMOKE_TRIALS
        default_name = "ip4_smoke_test.csv"
    elif args.mode == "pitch_check":
        trials = PITCH_CHECK_TRIALS
        default_name = "ip4_pitch_check.csv"
    elif args.mode == "sym_check":
        trials = SYM_CHECK_TRIALS
        default_name = "ip4_sym_check.csv"
    elif args.mode == "r2_verify":
        trials = R2_VERIFY_TRIALS
        default_name = "ip4_r2_verify.csv"
    else:
        trials = FULL_TRIALS
        default_name = "ip4_tolerance_sweep.csv"
    out_csv = Path(args.out) if args.out else (DATA_DIR / default_name)
    out_json = Path(args.json_out) if args.json_out else out_csv.with_suffix(".json")

    env = os.environ.copy()
    env["LC_NUMERIC"] = "en_US.UTF-8"
    env["LC_ALL"] = "en_US.UTF-8"

    sim_cmd = [
        "ros2", "launch", "arm_controller", "gazebo.launch.py",
        "headless:=true", "gui:=false", "use_moveit:=true", "use_rviz:=false",
        "payload_x:=-0.22", "payload_y:=0.37", "payload_z:=0.46",
        "cam_payload_x:=-0.04", "cam_payload_y:=0.42", "cam_payload_z:=0.46",
    ]
    print(f"[SWEEP] Launching simulation ({args.mode}, {len(trials)} trials) -> {out_csv}")
    sim_proc = subprocess.Popen(
        sim_cmd,
        env=env,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        start_new_session=True,
    )
    def _drain_sim():
        for _ in sim_proc.stdout:
            pass

    def _spin_loop():
        while not spin_stop.is_set() and rclpy.ok():
            rclpy.spin_once(obs, timeout_sec=0.05)

    threading.Thread(target=_drain_sim, daemon=True).start()

    rclpy.init()
    obs = SweepObserver()
    spin_stop = threading.Event()
    spin_thread = threading.Thread(target=_spin_loop, daemon=True)
    spin_thread.start()

    saved_pass_shot = False
    saved_fail_shot = False

    try:
        t0 = time.time()
        ready = False
        while time.time() - t0 < 45.0:
            snap = obs.snapshot()
            nodes = subprocess.check_output(["ros2", "node", "list"], env=env, text=True)
            if (
                snap["cam_pose"] is not None
                and snap["last_insp_img"] is not None
                and snap["arm_joints_seen"]
                and "/move_group" in nodes
                and "/umpi_control_node" in nodes
                and "/controller_manager" in nodes
            ):
                ready = True
                break
            time.sleep(0.5)

        if not ready:
            print("[ERROR] Simulation / MoveIt 2 failed to initialize within 45s.")
            return 2

        time.sleep(2.0)

        # Close-up inspection camera framing the rover UMPI dock + funnel + approaching payload
        subprocess.run(
            [
                "ign", "service", "-s", "/world/landing_platform_world/set_pose",
                "--reqtype", "ignition.msgs.Pose",
                "--reptype", "ignition.msgs.Boolean",
                "--timeout", "3000",
                "--req", 'name: "inspection_camera" position {x: 1.05 y: -0.55 z: 1.15} orientation {x: -0.2338 y: 0.1108 z: 0.8729 w: 0.4137}',
            ],
            env=env,
            check=False,
        )
        time.sleep(1.0)

        all_rows: list[dict] = []
        with open(out_csv, "w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=CSV_FIELDS)
            writer.writeheader()
            f.flush()

            baseline_ok_count = 0
            for idx, (grp, ex, ey, er, ep, eyaw) in enumerate(trials, 1):
                reset_payload_and_undock(env)
                print(
                    f"\n[TRIAL {idx:02d}/{len(trials):02d}] group={grp} "
                    f"err=({ex:+.1f}mm, {ey:+.1f}mm, R={er:+.1f}°, P={ep:+.1f}°, Y={eyaw:+.1f}°)"
                )

                cmd = [
                    "ros2", "run", "arm_moveit", "arm_motion_executor",
                    "--ros-args",
                    "-p", "use_sim_time:=true",
                    "-p", "mode:=tolerance_trial",
                    "-p", f"err_x_mm:={ex}",
                    "-p", f"err_y_mm:={ey}",
                    "-p", f"err_roll_deg:={er}",
                    "-p", f"err_pitch_deg:={ep}",
                    "-p", f"err_yaw_deg:={eyaw}",
                ]
                proc = subprocess.Popen(
                    cmd,
                    env=env,
                    stdout=subprocess.PIPE,
                    stderr=subprocess.STDOUT,
                    text=True,
                )

                pre_release_pose = None
                trial_json = {}
                tail_lines: list[str] = []
                for line in proc.stdout:
                    stripped = line.rstrip()
                    tail_lines.append(stripped)
                    if len(tail_lines) > 15:
                        tail_lines.pop(0)
                    if "[PRE_RELEASE]" in line:
                        pre_release_pose = obs.snapshot()["cam_pose"]
                    elif "[TRIAL_JSON]" in line:
                        try:
                            trial_json = json.loads(line.split("[TRIAL_JSON]", 1)[1].strip())
                        except Exception as exc:
                            print(f"[WARN] JSON parse failed: {exc} | {line.strip()}")
                    elif "[ERROR]" in line or "finished:" in line:
                        print(f"  {line.strip()}")

                rc = proc.wait(timeout=90)
                if not trial_json.get("prep_ok", False):
                    print("  [TAIL_ON_PREP_FAIL]")
                    for tl in tail_lines:
                        print(f"    {tl}")
                time.sleep(0.3)
                snap = obs.snapshot()
                cp = snap["cam_pose"] or (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0)
                pr = pre_release_pose or cp
                tilt_deg, yaw_deg = quat_to_tilt_and_yaw_deg(cp[3], cp[4], cp[5], cp[6])
                dx_mm = (cp[0] - 0.60) * 1000.0
                dy_mm = (cp[1] - 0.00) * 1000.0
                rad_mm = math.hypot(dx_mm, dy_mm)
                h = snap["hall"]
                dock_ok = bool(trial_json.get("dock_success", False))

                row = {
                    "trial_id": idx,
                    "group": grp,
                    "err_x_mm": ex,
                    "err_y_mm": ey,
                    "err_roll_deg": er,
                    "err_pitch_deg": ep,
                    "err_yaw_deg": eyaw,
                    "pre_release_x_m": round(pr[0], 5),
                    "pre_release_y_m": round(pr[1], 5),
                    "pre_release_z_m": round(pr[2], 5),
                    "settled_x_m": round(cp[0], 5),
                    "settled_y_m": round(cp[1], 5),
                    "settled_z_m": round(cp[2], 5),
                    "settled_dx_mm": round(dx_mm, 3),
                    "settled_dy_mm": round(dy_mm, 3),
                    "settled_radial_mm": round(rad_mm, 3),
                    "settled_tilt_deg": round(tilt_deg, 3),
                    "settled_yaw_deg": round(yaw_deg, 3),
                    "hall_min": round(min(h), 4),
                    "hall_max": round(max(h), 4),
                    "hall_disparity": round(max(h) - min(h), 4),
                    "usb_connected": snap["usb_connected"],
                    "usb_tip_dist_mm": round(snap["tip_dist_m"] * 1000.0, 3),
                    "dc_power_connected": snap["dc_power_connected"],
                    "dc_power_tip_dist_mm": round(snap["dc_tip_dist_m"] * 1000.0, 3),
                    "latch_left_mm": round(snap["latch_left"] * 1000.0, 3),
                    "latch_right_mm": round(snap["latch_right"] * 1000.0, 3),
                    "dock_success": dock_ok,
                    "dock_duration_s": round(float(trial_json.get("umpi_duration_s", -1.0)), 3),
                    "release_to_lock_s": round(float(trial_json.get("release_to_lock_s", -1.0)), 3),
                    "power_status": snap["power_status"],
                    "active_module": snap["active_module"],
                    "error_message": trial_json.get("message", f"rc={rc}"),
                }
                writer.writerow(row)
                f.flush()
                all_rows.append(row)

                print(
                    f"  -> dock_success={dock_ok} | pre=({pr[0]:.4f},{pr[1]:.4f},{pr[2]:.4f}) "
                    f"-> settled=({dx_mm:+.2f}mm, {dy_mm:+.2f}mm, Z={cp[2]:.4f}m, tilt={tilt_deg:.2f}°) "
                    f"| hall_min={min(h):.3f} usb={snap['usb_connected']} dc={snap['dc_power_connected']} dur={row['dock_duration_s']:.2f}s"
                )

                if grp == "baseline":
                    baseline_ok_count += int(dock_ok)

                if args.mode in ("r2_verify", "full") and idx == 5 and baseline_ok_count < 5:
                    write_json_summary(out_json, args.mode, all_rows, baseline_ok_count, len(trials), False)
                    print(
                        f"\n[GATE_FAILED] Baseline (0 mm, 0 deg) passed only {baseline_ok_count}/5 (< 100%). "
                        "Aborting sweep per R2 requirement."
                    )
                    return 3

                if dock_ok and not saved_pass_shot and (abs(ex) >= 3.0 or abs(ey) >= 3.0):
                    obs.save_insp_png(FIG_DIR / "ip4_sweep_pass_offset.png")
                    saved_pass_shot = True
                if (not dock_ok) and not saved_fail_shot:
                    obs.save_insp_png(FIG_DIR / "ip4_sweep_fail_rejected.png")
                    saved_fail_shot = True

        baseline_total = sum(1 for r in all_rows if r["group"] == "baseline")
        write_json_summary(
            out_json,
            args.mode,
            all_rows,
            baseline_ok_count,
            len(trials),
            baseline_total == 0 or baseline_ok_count == baseline_total,
        )
        print(f"\n[SWEEP] Completed {len(trials)} trials -> {out_csv} & {out_json}")
        return 0

    finally:
        spin_stop.set()
        spin_thread.join(timeout=1.0)
        obs.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        try:
            os.killpg(sim_proc.pid, signal.SIGTERM)
            sim_proc.wait(timeout=5)
        except Exception:
            try:
                os.killpg(sim_proc.pid, signal.SIGKILL)
            except Exception:
                pass
        cleanup_stale_gazebo()


if __name__ == "__main__":
    sys.exit(main())
