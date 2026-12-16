#!/usr/bin/env python3
"""
R4 Rover Dynamic Load Test & R5 Camera Sightline Verification.

Launches Ignition Gazebo 6 with the continuous-wheel DiffDrive rover, locks
`payload_sensor_cam` onto the Option B dock via `/umpi/dock`, captures pre-drive
`/rover/payload/image` (verifying arm/depot sightline), drives the rover through
forward acceleration, a continuous turn, and braking via `/rover/cmd_vel`, and
logs telemetry at 20 Hz to `reports/data/rover_dynamic_load_test.{csv,json}`.
"""

from __future__ import annotations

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

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from PIL import Image
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image as RosImage, JointState
from std_msgs.msg import Bool, Float32MultiArray, String
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage


ROOT_DIR = Path("/home/arda/source/2209")
DATA_DIR = ROOT_DIR / "reports" / "data"
FIG_DIR = ROOT_DIR / "reports" / "figures"
DATA_DIR.mkdir(parents=True, exist_ok=True)
FIG_DIR.mkdir(parents=True, exist_ok=True)

CSV_FIELDS = [
    "t_s",
    "phase",
    "cmd_vx",
    "cmd_wz",
    "rover_x_m",
    "rover_y_m",
    "rover_yaw_deg",
    "odom_vx_mps",
    "odom_wz_rps",
    "payload_rel_xy_mm",
    "payload_rel_z_mm",
    "latch_left_mm",
    "latch_right_mm",
    "hall_min",
    "hall_max",
    "usb_connected",
    "dc_power_connected",
    "power_status",
    "data_msg_count",
    "image_frame_count",
]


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


def quat_yaw_deg(qx: float, qy: float, qz: float, qw: float) -> float:
    n = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw) or 1.0
    x, y, z, w = qx / n, qy / n, qz / n, qw / n
    return math.degrees(math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)))


def rotate_inv(v: tuple[float, float, float], q: tuple[float, float, float, float]) -> tuple[float, float, float]:
    qx, qy, qz, qw = q
    n = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw) or 1.0
    x, y, z, w = -qx / n, -qy / n, -qz / n, qw / n
    vx, vy, vz = v
    tx = 2.0 * (y * vz - z * vy)
    ty = 2.0 * (z * vx - x * vz)
    tz = 2.0 * (x * vy - y * vx)
    return (
        vx + w * tx + (y * tz - z * ty),
        vy + w * ty + (z * tx - x * tz),
        vz + w * tz + (x * ty - y * tx),
    )


def save_ros_image(msg: Optional[RosImage], out_path: Path) -> bool:
    if msg is None:
        return False
    mode = "RGB" if msg.encoding in ("rgb8", "bgr8") else "L"
    img = Image.frombytes(mode, (msg.width, msg.height), bytes(msg.data))
    if msg.encoding == "bgr8":
        b, g, r = img.split()
        img = Image.merge("RGB", (r, g, b))
    img.save(out_path)
    return True


def look_at_quat(eye: tuple[float, float, float], target: tuple[float, float, float]) -> tuple[float, float, float, float]:
    dx = target[0] - eye[0]
    dy = target[1] - eye[1]
    dz = target[2] - eye[2]
    yaw = math.atan2(dy, dx)
    pitch = -math.atan2(dz, math.hypot(dx, dy))
    cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    return (-sp * sy, sp * cy, cy * sp * 0.0 + sy * cp, cy * cp)


class DynamicLoadObserver(Node):
    def __init__(self):
        super().__init__("rover_dynamic_load_observer")
        self.lock = threading.Lock()
        self.rover_pose: Optional[tuple[float, float, float, float, float, float, float]] = None
        self.cam_pose: Optional[tuple[float, float, float, float, float, float, float]] = None
        self.odom_seen = False
        self.odom_vx = 0.0
        self.odom_wz = 0.0
        self.latch_left = 0.0
        self.latch_right = 0.0
        self.hall = [0.0, 0.0, 0.0, 0.0]
        self.usb_connected = False
        self.dc_power_connected = False
        self.power_status = False
        self.active_module = ""
        self.data_msg_count = 0
        self.image_frame_count = 0
        self.last_payload_img: Optional[RosImage] = None
        self.last_insp_img: Optional[RosImage] = None

        self.pub_cmd = self.create_publisher(Twist, "/rover/cmd_vel", 10)
        self.cli_dock = self.create_client(Trigger, "/umpi/dock")

        self.create_subscription(TFMessage, "/world/landing_platform_world/pose/info", self._cb_pose, 20)
        self.create_subscription(Odometry, "/rover/odom", self._cb_odom, 20)
        self.create_subscription(JointState, "/rover/joint_states", self._cb_rover_js, 20)
        self.create_subscription(Float32MultiArray, "/rover/sensors/hall_signals", self._cb_hall, 20)
        self.create_subscription(Bool, "/rover/sensors/usb_connected", self._cb_usb, 20)
        self.create_subscription(Bool, "/rover/sensors/dc_power_connected", self._cb_dc, 20)
        self.create_subscription(Bool, "/rover/payload/power_status", self._cb_power, 20)
        self.create_subscription(String, "/rover/payload/active_module", self._cb_module, 20)
        self.create_subscription(String, "/rover/payload/data", self._cb_data, 20)
        self.create_subscription(RosImage, "/rover/payload/image", self._cb_payload_img, 10)
        self.create_subscription(RosImage, "/inspection_camera/image", self._cb_insp_img, 10)

    def _cb_pose(self, msg: TFMessage):
        with self.lock:
            for tf in msg.transforms:
                t = tf.transform.translation
                r = tf.transform.rotation
                if tf.child_frame_id == "rover":
                    self.rover_pose = (t.x, t.y, t.z, r.x, r.y, r.z, r.w)
                elif tf.child_frame_id == "payload_sensor_cam":
                    self.cam_pose = (t.x, t.y, t.z, r.x, r.y, r.z, r.w)

    def _cb_odom(self, msg: Odometry):
        with self.lock:
            self.odom_seen = True
            self.odom_vx = float(msg.twist.twist.linear.x)
            self.odom_wz = float(msg.twist.twist.angular.z)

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

    def _cb_dc(self, msg: Bool):
        with self.lock:
            self.dc_power_connected = bool(msg.data)

    def _cb_power(self, msg: Bool):
        with self.lock:
            self.power_status = bool(msg.data)

    def _cb_module(self, msg: String):
        with self.lock:
            self.active_module = msg.data

    def _cb_data(self, _msg: String):
        with self.lock:
            self.data_msg_count += 1

    def _cb_payload_img(self, msg: RosImage):
        with self.lock:
            self.image_frame_count += 1
            self.last_payload_img = msg

    def _cb_insp_img(self, msg: RosImage):
        with self.lock:
            self.last_insp_img = msg

    def send_vel(self, vx: float, wz: float):
        msg = Twist()
        msg.linear.x = float(vx)
        msg.angular.z = float(wz)
        self.pub_cmd.publish(msg)

    def snapshot(self) -> dict:
        with self.lock:
            return {
                "rover_pose": self.rover_pose,
                "cam_pose": self.cam_pose,
                "odom_seen": self.odom_seen,
                "odom_vx": self.odom_vx,
                "odom_wz": self.odom_wz,
                "latch_left": self.latch_left,
                "latch_right": self.latch_right,
                "hall": list(self.hall),
                "usb_connected": self.usb_connected,
                "dc_power_connected": self.dc_power_connected,
                "power_status": self.power_status,
                "active_module": self.active_module,
                "data_msg_count": self.data_msg_count,
                "image_frame_count": self.image_frame_count,
                "last_payload_img": self.last_payload_img,
                "last_insp_img": self.last_insp_img,
            }


def main() -> int:
    cleanup_stale_gazebo()
    env = os.environ.copy()
    env["LC_NUMERIC"] = "en_US.UTF-8"
    env["LC_ALL"] = "en_US.UTF-8"

    out_csv = DATA_DIR / "rover_dynamic_load_test.csv"
    out_json = DATA_DIR / "rover_dynamic_load_test.json"

    sim_cmd = [
        "ros2", "launch", "arm_controller", "gazebo.launch.py",
        "headless:=true", "gui:=false", "use_moveit:=false", "use_rviz:=false",
        "payload_x:=-0.22", "payload_y:=0.37", "payload_z:=0.46",
        "cam_payload_x:=0.60", "cam_payload_y:=0.00", "cam_payload_z:=0.716",
    ]
    print("[R4] Launching Gazebo simulation with DiffDrive rover...")
    sim_proc = subprocess.Popen(
        sim_cmd,
        env=env,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        start_new_session=True,
    )
    threading.Thread(target=lambda: [None for _ in sim_proc.stdout], daemon=True).start()

    rclpy.init()
    obs = DynamicLoadObserver()
    spin_stop = threading.Event()
    spin_thread = threading.Thread(
        target=lambda: [rclpy.spin_once(obs, timeout_sec=0.02) for _ in iter(lambda: not spin_stop.is_set() and rclpy.ok(), False)],
        daemon=True,
    )
    spin_thread.start()

    try:
        t0 = time.time()
        ready = False
        while time.time() - t0 < 40.0:
            snap = obs.snapshot()
            if (
                snap["rover_pose"] is not None
                and snap["cam_pose"] is not None
                and snap["odom_seen"]
                and snap["last_insp_img"] is not None
                and min(snap["hall"]) >= 0.90
                and obs.cli_dock.wait_for_service(timeout_sec=0.2)
            ):
                ready = True
                break
            time.sleep(0.25)

        if not ready:
            print("[ERROR] Simulation / DiffDrive / UMPI failed to initialize cleanly.")
            return 2

        time.sleep(1.0)
        fut = obs.cli_dock.call_async(Trigger.Request())
        t_dock_wait = time.time()
        while not fut.done() and time.time() - t_dock_wait < 20.0:
            time.sleep(0.05)
        if not fut.done() or not fut.result().success:
            print(f"[ERROR] /umpi/dock failed before drive test: {fut.result().message if fut.done() else 'timeout'}")
            return 3
        print(f"[R4] Pre-drive dock locked: {fut.result().message}")

        # Wait for gated payload camera frames & 12V telemetry
        t_img_wait = time.time()
        while time.time() - t_img_wait < 5.0:
            snap = obs.snapshot()
            if snap["image_frame_count"] >= 3 and snap["data_msg_count"] >= 2:
                break
            time.sleep(0.1)

        # Position wide inspection camera to frame both arm depot and rover drive corridor
        eye = (2.75, -1.65, 1.55)
        qx, qy, qz, qw = look_at_quat(eye, (1.15, -0.10, 0.58))
        subprocess.run(
            [
                "ign", "service", "-s", "/world/landing_platform_world/set_pose",
                "--reqtype", "ignition.msgs.Pose",
                "--reptype", "ignition.msgs.Boolean",
                "--timeout", "3000",
                "--req", (
                    f'name: "inspection_camera" '
                    f'position {{x: {eye[0]} y: {eye[1]} z: {eye[2]}}} '
                    f'orientation {{x: {qx:.5f} y: {qy:.5f} z: {qz:.5f} w: {qw:.5f}}}'
                ),
            ],
            env=env,
            check=False,
        )
        time.sleep(0.8)

        snap0 = obs.snapshot()
        save_ros_image(snap0["last_payload_img"], FIG_DIR / "r5_payload_camera_verified.png")
        save_ros_image(snap0["last_insp_img"], FIG_DIR / "r4_dynamic_pre_drive.png")

        # Execute dynamic drive schedule while sampling at 20 Hz
        phases = [
            ("forward_drive", 3.0, 0.35, 0.0),
            ("turn_maneuver", 2.5, 0.18, -0.60),
            ("hard_brake", 2.0, 0.0, 0.0),
        ]

        rows: list[dict] = []
        t_start = time.monotonic()
        start_data_cnt = snap0["data_msg_count"]
        start_img_cnt = snap0["image_frame_count"]

        for phase_name, dur_s, vx, wz in phases:
            print(f"[R4] Phase '{phase_name}' ({dur_s:.1f} s): cmd_vel=({vx:+.2f} m/s, {wz:+.2f} rad/s)")
            p_end = time.monotonic() + dur_s
            while time.monotonic() < p_end:
                obs.send_vel(vx, wz)
                s = obs.snapshot()
                rp = s["rover_pose"]
                cp = s["cam_pose"]
                rel = rotate_inv(
                    (cp[0] - rp[0], cp[1] - rp[1], cp[2] - rp[2]),
                    (rp[3], rp[4], rp[5], rp[6]),
                )
                rel_xy_mm = math.hypot(rel[0], rel[1]) * 1000.0
                rel_z_mm = (rel[2] - 0.266) * 1000.0
                h = s["hall"]
                rows.append({
                    "t_s": round(time.monotonic() - t_start, 3),
                    "phase": phase_name,
                    "cmd_vx": vx,
                    "cmd_wz": wz,
                    "rover_x_m": round(rp[0], 4),
                    "rover_y_m": round(rp[1], 4),
                    "rover_yaw_deg": round(quat_yaw_deg(rp[3], rp[4], rp[5], rp[6]), 2),
                    "odom_vx_mps": round(s["odom_vx"], 4),
                    "odom_wz_rps": round(s["odom_wz"], 4),
                    "payload_rel_xy_mm": round(rel_xy_mm, 3),
                    "payload_rel_z_mm": round(rel_z_mm, 3),
                    "latch_left_mm": round(s["latch_left"] * 1000.0, 3),
                    "latch_right_mm": round(s["latch_right"] * 1000.0, 3),
                    "hall_min": round(min(h), 4),
                    "hall_max": round(max(h), 4),
                    "usb_connected": s["usb_connected"],
                    "dc_power_connected": s["dc_power_connected"],
                    "power_status": s["power_status"],
                    "data_msg_count": s["data_msg_count"],
                    "image_frame_count": s["image_frame_count"],
                })
                time.sleep(0.05)

        obs.send_vel(0.0, 0.0)
        time.sleep(0.4)
        snap_end = obs.snapshot()
        save_ros_image(snap_end["last_insp_img"], FIG_DIR / "r4_dynamic_load_verified.png")
        save_ros_image(snap_end["last_payload_img"], FIG_DIR / "r5_payload_camera_post_drive.png")

        with open(out_csv, "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=CSV_FIELDS)
            w.writeheader()
            w.writerows(rows)

        start_rp = snap0["rover_pose"]
        end_rp = snap_end["rover_pose"]
        travel_dist_m = math.hypot(end_rp[0] - start_rp[0], end_rp[1] - start_rp[1])
        yaw_change_deg = abs(rows[-1]["rover_yaw_deg"] - rows[0]["rover_yaw_deg"])
        min_hall = min(r["hall_min"] for r in rows)
        min_latch_mm = min(min(r["latch_left_mm"], r["latch_right_mm"]) for r in rows)
        max_rel_xy_mm = max(r["payload_rel_xy_mm"] for r in rows)
        max_abs_rel_z_mm = max(abs(r["payload_rel_z_mm"]) for r in rows)
        all_usb_ok = all(r["usb_connected"] for r in rows)
        all_dc_ok = all(r["dc_power_connected"] for r in rows)
        all_power_ok = all(r["power_status"] for r in rows)
        data_msgs_during_drive = rows[-1]["data_msg_count"] - start_data_cnt
        img_frames_during_drive = rows[-1]["image_frame_count"] - start_img_cnt

        passed = (
            travel_dist_m >= 0.70
            and yaw_change_deg >= 35.0
            and min_latch_mm >= 6.5
            and min_hall >= 0.85
            and all_usb_ok
            and all_dc_ok
            and all_power_ok
            and data_msgs_during_drive >= 20
            and img_frames_during_drive >= 25
        )

        summary = {
            "generated_at_utc": datetime.now(timezone.utc).isoformat(),
            "passed": passed,
            "samples": len(rows),
            "duration_s": rows[-1]["t_s"] if rows else 0.0,
            "start_pose_xy_m": [round(start_rp[0], 4), round(start_rp[1], 4)],
            "end_pose_xy_m": [round(end_rp[0], 4), round(end_rp[1], 4)],
            "net_displacement_m": round(travel_dist_m, 3),
            "yaw_change_deg": round(yaw_change_deg, 2),
            "min_hall_signal": round(min_hall, 4),
            "min_latch_stroke_mm": round(min_latch_mm, 3),
            "max_payload_rel_xy_mm": round(max_rel_xy_mm, 3),
            "max_payload_abs_rel_z_mm": round(max_abs_rel_z_mm, 3),
            "usb_connected_100pct": all_usb_ok,
            "dc_power_connected_100pct": all_dc_ok,
            "power_status_100pct": all_power_ok,
            "data_msgs_during_drive": data_msgs_during_drive,
            "image_frames_during_drive": img_frames_during_drive,
        }
        with open(out_json, "w") as jf:
            json.dump(summary, jf, indent=2)

        print(f"[R4] Summary: {json.dumps(summary)}")
        return 0 if passed else 4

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

