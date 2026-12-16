#!/usr/bin/env python3
"""
Terminal Benchmark Runner Terstandarisasi (2D RPLIDAR_A2M8 & 4D UNITREE_L1)
Selaras penuh dengan metodologi eksperimen 2D (S1-S5, n=5, S3 terpisah per segmen,
16 kolom metrik standar + min_clearance_m, serta perekaman rosbag2 otomatis).
"""
import csv
import json
import math
import os
import subprocess
import sys
import threading
import time
from datetime import datetime

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan, PointCloud2
import tf2_ros
import yaml

WAYPOINT_DIR = os.path.expanduser("~/ramabot_waypoints")
STATE_FILE = os.path.join(WAYPOINT_DIR, "dashboard_state.json")
BENCHMARK_DIR = os.path.join(WAYPOINT_DIR, "benchmark_logs")
BAGS_DIR = os.path.join(BENCHMARK_DIR, "bags")

CSV_HEADERS = [
    "timestamp",
    "sensor_config",
    "scenario",
    "trial",
    "target_room",
    "status",
    "travel_time_s",
    "path_length_m",
    "avg_linear_vel_mps",
    "rms_jerk_odom_mps3",
    "rms_jerk_cmd_mps3",
    "pos_error_m",
    "yaw_error_deg",
    "amcl_cov_start_m2",
    "amcl_cov_end_m2",
    "min_clearance_m",
    "bag_folder",
    "notes",
]

# Rute identik dengan eksperimen RPLIDAR A2M8:
# Format: key -> (label, start_wp, [(segment_code, target_wp), ...], description)
SCENARIOS = {
    "S1": ("S1", "Home", [("S1", "R_MST_3_03")], "Home -> R_MST_3_03"),
    "S2": ("S2", "Home", [("S2", "R_MST_3_04")], "Home -> R_MST_3_04"),
    "S3": (
        "S3",
        "Home",
        [
            ("S3_SEG1", "R_MST_3_03"),
            ("S3_SEG2", "R_MST_3_05"),
            ("S3_SEG3", "R_MST_3_06"),
        ],
        "Home -> R_MST_3_03 -> R_MST_3_05 -> R_MST_3_06 (3 segmen)",
    ),
    "S4": ("S4", "Home", [("S4", "R_MST_3_06")], "Home -> R_MST_3_06 (rintangan statis)"),
    "S5": ("S5", "Home", [("S5", "R_MST_3_04")], "Home -> R_MST_3_04 (rintangan dinamis)"),
}


def sensor_label(mode: str) -> str:
    return "UNITREE_L1" if mode.lower() == "4d" else "RPLIDAR_A2M8"


def yaw_from_quat(qz: float, qw: float) -> float:
    return math.atan2(2.0 * qw * qz, 1.0 - 2.0 * qz * qz)


def angle_diff_deg(a_rad: float, b_rad: float) -> float:
    diff = (a_rad - b_rad + math.pi) % (2.0 * math.pi) - math.pi
    return abs(math.degrees(diff))


def compute_rms_jerk(samples, dt_bin: float = 0.1) -> float:
    """Hitung RMS jerk dari deret (t, v) dengan resampling seragam dt_bin=0.1s (10 Hz)."""
    if len(samples) < 4:
        return 0.0
    t0 = samples[0][0]
    t_end = samples[-1][0]
    if t_end - t0 < 3 * dt_bin:
        return 0.0

    n_bins = int((t_end - t0) / dt_bin) + 1
    bins = [[] for _ in range(n_bins)]
    for t, v in samples:
        idx = min(max(0, int((t - t0) / dt_bin)), n_bins - 1)
        bins[idx].append(v)

    v_grid = []
    last_v = samples[0][1]
    for b in bins:
        if b:
            last_v = sum(b) / len(b)
        v_grid.append(last_v)

    acc = [(v_grid[i + 1] - v_grid[i]) / dt_bin for i in range(len(v_grid) - 1)]
    jerk = [(acc[i + 1] - acc[i]) / dt_bin for i in range(len(acc) - 1)]
    if not jerk:
        return 0.0
    return math.sqrt(sum(j * j for j in jerk) / len(jerk))


def detect_active_mode() -> str:
    try:
        if os.path.exists(STATE_FILE):
            with open(STATE_FILE, "r", encoding="utf-8") as f:
                m = str(json.load(f).get("active_mode", "4d")).lower()
                if m in ("4d", "2d"):
                    return m
    except Exception:
        pass
    return "4d"


def load_waypoints(mode: str) -> dict:
    wp_file = os.path.join(WAYPOINT_DIR, f"waypoints_{mode.lower()}.yaml")
    with open(wp_file, "r", encoding="utf-8") as f:
        data = yaml.safe_load(f) or {}
    return data.get("rooms", {})


class TerminalBenchmarkNode(Node):
    def __init__(self, mode: str):
        super().__init__("ramabot_benchmark_cli")
        self.mode = mode.lower()
        self.lock = threading.RLock()
        self.recording = False
        self.last_odom_xy = None
        self.odom_dist_m = 0.0
        self.odom_vel_samples = []
        self.cmd_vel_samples = []
        self.min_clearance_m = None
        self.amcl_cov = None
        self.amcl_cov_samples = []
        self.active_goal_handle = None

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.nav_client = ActionClient(self, NavigateToPose, "navigate_to_pose")

        amcl_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        sensor_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)

        self.create_subscription(PoseWithCovarianceStamped, "amcl_pose", self._amcl_cb, amcl_qos)
        self.create_subscription(Odometry, "odom", self._odom_cb, 20)
        self.create_subscription(Twist, "cmd_vel", self._cmd_cb, 20)
        self.create_subscription(LaserScan, "scan", self._scan_cb, sensor_qos)
        self.create_subscription(PointCloud2, "/unilidar/cloud_filtered", self._cloud_cb, sensor_qos)

    def _amcl_cb(self, msg: PoseWithCovarianceStamped):
        c = msg.pose.covariance
        cov = float(c[0] + c[7])
        with self.lock:
            self.amcl_cov = cov
            if self.recording:
                self.amcl_cov_samples.append(cov)

    def _odom_cb(self, msg: Odometry):
        x = float(msg.pose.pose.position.x)
        y = float(msg.pose.pose.position.y)
        vx = float(msg.twist.twist.linear.x)
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        with self.lock:
            if self.recording:
                if self.last_odom_xy is not None:
                    step = math.hypot(x - self.last_odom_xy[0], y - self.last_odom_xy[1])
                    if 0.0002 < step < 0.5:
                        self.odom_dist_m += step
                self.odom_vel_samples.append((t, vx))
            self.last_odom_xy = (x, y)

    def _cmd_cb(self, msg: Twist):
        with self.lock:
            if self.recording:
                self.cmd_vel_samples.append((time.monotonic(), float(msg.linear.x)))

    def _update_clearance(self, d_m: float):
        if math.isfinite(d_m) and 0.02 <= d_m <= 5.0:
            if self.min_clearance_m is None or d_m < self.min_clearance_m:
                self.min_clearance_m = d_m

    def _scan_cb(self, msg: LaserScan):
        if self.mode != "2d":
            return
        with self.lock:
            if not self.recording:
                return
        min_d = None
        ang = msg.angle_min
        for r in msg.ranges:
            if math.isfinite(r) and msg.range_min < r < msg.range_max:
                x = r * math.cos(ang)
                y = r * math.sin(ang)
                if abs(x) > 0.30 or abs(y) > 0.26:
                    d = math.hypot(max(0.0, abs(x) - 0.30), max(0.0, abs(y) - 0.26))
                    if min_d is None or d < min_d:
                        min_d = d
            ang += msg.angle_increment
        if min_d is not None:
            with self.lock:
                self._update_clearance(min_d)

    def _cloud_cb(self, msg: PointCloud2):
        if self.mode != "4d":
            return
        with self.lock:
            if not self.recording:
                return
        n_pts = msg.width * msg.height
        if n_pts == 0:
            return
        off = {f.name: f.offset for f in msg.fields}
        if not {"x", "y", "z"}.issubset(off):
            return
        raw = np.frombuffer(msg.data, dtype=np.uint8).reshape(n_pts, msg.point_step)
        x = np.frombuffer(raw[:, off["x"]:off["x"] + 4].tobytes(), dtype="<f4")
        y = np.frombuffer(raw[:, off["y"]:off["y"] + 4].tobytes(), dtype="<f4")
        z = np.frombuffer(raw[:, off["z"]:off["z"] + 4].tobytes(), dtype="<f4")
        valid = np.isfinite(x) & np.isfinite(y) & np.isfinite(z) & (z >= 0.08) & (z <= 1.65)
        outside = valid & ((np.abs(x) > 0.30) | (np.abs(y) > 0.26))
        if not np.any(outside):
            return
        dx = np.maximum(0.0, np.abs(x[outside]) - 0.30)
        dy = np.maximum(0.0, np.abs(y[outside]) - 0.26)
        min_d = float(np.min(np.hypot(dx, dy)))
        with self.lock:
            self._update_clearance(min_d)

    def get_map_pose(self, timeout_sec: float = 1.5) -> dict:
        for child_frame in ("base_footprint", "base_link"):
            try:
                tf = self.tf_buffer.lookup_transform(
                    "map", child_frame, rclpy.time.Time(), timeout=Duration(seconds=timeout_sec)
                )
                t = tf.transform.translation
                r = tf.transform.rotation
                yaw_rad = yaw_from_quat(r.z, r.w)
                return {
                    "valid": True,
                    "x": float(t.x),
                    "y": float(t.y),
                    "qz": float(r.z),
                    "qw": float(r.w),
                    "yaw_rad": yaw_rad,
                    "yaw_deg": math.degrees(yaw_rad),
                }
            except Exception:
                continue
        return {"valid": False, "error": "TF map -> base_footprint/base_link tidak tersedia"}

    def cancel_active_goal(self):
        with self.lock:
            gh = self.active_goal_handle
        if gh is not None:
            print("\n[!] Membatalkan goal Nav2 aktif...")
            gh.cancel_goal_async()

    def navigate_single_waypoint(self, wp_data: dict) -> str:
        if not self.nav_client.wait_for_server(timeout_sec=10.0):
            return "NO_SERVER"

        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(wp_data["x"])
        goal.pose.pose.position.y = float(wp_data["y"])
        goal.pose.pose.orientation.z = float(wp_data["qz"])
        goal.pose.pose.orientation.w = float(wp_data["qw"])

        send_future = self.nav_client.send_goal_async(goal)
        while rclpy.ok() and not send_future.done():
            time.sleep(0.05)

        goal_handle = send_future.result()
        if not goal_handle or not goal_handle.accepted:
            return "REJECTED"

        with self.lock:
            self.active_goal_handle = goal_handle

        result_future = goal_handle.get_result_async()
        while rclpy.ok() and not result_future.done():
            time.sleep(0.05)

        with self.lock:
            self.active_goal_handle = None

        status_code = result_future.result().status
        status_map = {
            GoalStatus.STATUS_SUCCEEDED: "SUCCEEDED",
            GoalStatus.STATUS_ABORTED: "ABORTED",
            GoalStatus.STATUS_CANCELED: "CANCELED",
        }
        return status_map.get(status_code, f"STATUS_{status_code}")

    def ensure_at_waypoint(self, wp_name: str, wp_data: dict, tol_xy_m: float = 0.25, tol_yaw_deg: float = 12.0) -> bool:
        """Pastikan robot berada di titik awal tanpa merekam ke dataset utama."""
        with self.lock:
            self.recording = False
        pose = self.get_map_pose()
        if pose["valid"]:
            dist = math.hypot(pose["x"] - float(wp_data["x"]), pose["y"] - float(wp_data["y"]))
            tgt_yaw = yaw_from_quat(float(wp_data["qz"]), float(wp_data["qw"]))
            dyaw = angle_diff_deg(pose["yaw_rad"], tgt_yaw)
            if dist <= tol_xy_m and dyaw <= tol_yaw_deg:
                return True
            print(f"    [Reposition] Menuju {wp_name} (dx={dist:.2f} m, dyaw={dyaw:.1f}°)...")
        else:
            print(f"    [Reposition] Menuju {wp_name}...")

        st = self.navigate_single_waypoint(wp_data)
        if st == "SUCCEEDED":
            time.sleep(2.5)
            return True
        print(f"    [!] Gagal menuju {wp_name} (status: {st}).")
        return False


def start_rosbag_record(mode: str, bag_folder_name: str):
    os.makedirs(BAGS_DIR, exist_ok=True)
    bag_path = os.path.join(BAGS_DIR, bag_folder_name)
    if mode.lower() == "4d":
        topics = [
            "/unilidar/cloud_filtered",
            "/unilidar/imu",
            "/odom",
            "/cmd_vel",
            "/tf",
            "/tf_static",
            "/plan",
            "/local_plan",
            "/global_costmap/costmap",
            "/local_costmap/costmap",
            "/diagnostics",
        ]
    else:
        topics = [
            "/scan",
            "/amcl_pose",
            "/odom",
            "/cmd_vel",
            "/tf",
            "/tf_static",
            "/plan",
            "/local_plan",
            "/global_costmap/costmap",
            "/local_costmap/costmap",
            "/diagnostics",
        ]
    proc = subprocess.Popen(
        ["ros2", "bag", "record", "-o", bag_path] + topics,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )
    time.sleep(1.0)
    return proc


def stop_rosbag_record(proc):
    if proc is not None:
        time.sleep(0.4)
        proc.terminate()
        try:
            proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            proc.kill()


def append_csv_rows(sensor_cfg: str, scen_group: str, row: dict):
    os.makedirs(BENCHMARK_DIR, exist_ok=True)
    files = [
        os.path.join(BENCHMARK_DIR, f"hasil_navigasi_{sensor_cfg}_{scen_group}.csv"),
        os.path.join(BENCHMARK_DIR, f"hasil_navigasi_{sensor_cfg}_ALL.csv"),
    ]
    for csv_file in files:
        exists = os.path.exists(csv_file) and os.path.getsize(csv_file) > 0
        with open(csv_file, "a", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, fieldnames=CSV_HEADERS)
            if not exists:
                writer.writeheader()
            writer.writerow({k: row.get(k, "") for k in CSV_HEADERS})
            f.flush()
            os.fsync(f.fileno())


def count_completed_trials(sensor_cfg: str, scen_key: str) -> int:
    csv_file = os.path.join(BENCHMARK_DIR, f"hasil_navigasi_{sensor_cfg}_{scen_key}.csv")
    if not os.path.exists(csv_file):
        return 0
    target_code = "S3_SEG3" if scen_key == "S3" else scen_key
    cnt = 0
    with open(csv_file, "r", newline="", encoding="utf-8") as f:
        for r in csv.DictReader(f):
            if r.get("scenario") == target_code and r.get("status") == "SUCCEEDED":
                cnt += 1
    return cnt


def run_scenario_batch(node: TerminalBenchmarkNode, mode: str, waypoints: dict, scen_key: str, n_reps: int = 5, record_bag: bool = True) -> bool:
    scen_group, start_wp, segments, desc = SCENARIOS[scen_key]
    sensor_cfg = sensor_label(mode)

    required_wps = [start_wp, "Home"] + [t_wp for _, t_wp in segments]
    for rid in required_wps:
        if rid not in waypoints or not waypoints[rid].get("calibrated"):
            print(f"[!] Waypoint '{rid}' belum dikalibrasi pada waypoints_{mode}.yaml!")
            return False

    print("\n" + "=" * 76)
    print(f" MULAI BATCH [{scen_group}] ({desc})")
    print(f" Sensor: {sensor_cfg} | Repetisi: {n_reps} | rosbag2: {'AKTIF' if record_bag else 'NONAKTIF'}")
    print("=" * 76)

    for rep in range(1, n_reps + 1):
        print(f"\n--- [{scen_group}] TRIAL {rep}/{n_reps} ---")
        try:
            if not node.ensure_at_waypoint(start_wp, waypoints[start_wp]):
                print(f"[!] Melewati Trial {rep} karena gagal memastikan posisi awal di {start_wp}.")
                continue

            if mode == "2d":
                with node.lock:
                    c0 = node.amcl_cov
                if c0 is not None and c0 > 0.08:
                    print(f"    [PERINGATAN] Kovariansi AMCL awal ({c0:.5f} m²) > 0.08 m²!")

            for seg_code, target_wp_name in segments:
                wp_target = waypoints[target_wp_name]
                ts_tag = datetime.now().strftime("%Y%m%d_%H%M%S")
                bag_name = f"{sensor_cfg}_{seg_code}_T{rep:02d}_{target_wp_name}_{ts_tag}"

                with node.lock:
                    cov_start = round(node.amcl_cov, 5) if (mode == "2d" and node.amcl_cov is not None) else "NaN"
                    node.odom_dist_m = 0.0
                    node.last_odom_xy = None
                    node.odom_vel_samples.clear()
                    node.cmd_vel_samples.clear()
                    node.amcl_cov_samples.clear()
                    node.min_clearance_m = None
                    node.recording = True

                bag_proc = start_rosbag_record(mode, bag_name) if record_bag else None
                print(f"    [MULAI] {seg_code} | Trial {rep} -> {target_wp_name} ...")

                t_start = time.monotonic()
                status_str = node.navigate_single_waypoint(wp_target)
                elapsed = round(time.monotonic() - t_start, 3)

                with node.lock:
                    node.recording = False
                    path_len = round(node.odom_dist_m, 4)
                    rms_jerk_odom = round(compute_rms_jerk(list(node.odom_vel_samples), dt_bin=0.1), 4)
                    rms_jerk_cmd = round(compute_rms_jerk(list(node.cmd_vel_samples), dt_bin=0.1), 4)
                    min_clear = round(node.min_clearance_m, 3) if node.min_clearance_m is not None else "NaN"
                    if mode == "2d":
                        if cov_start == "NaN" and node.amcl_cov_samples:
                            cov_start = round(node.amcl_cov_samples[0], 5)
                        cov_end = round(node.amcl_cov, 5) if node.amcl_cov is not None else "NaN"
                    else:
                        cov_end = "NaN"

                stop_rosbag_record(bag_proc)

                avg_vel = round(path_len / elapsed, 4) if elapsed > 0 else 0.0
                end_pose = node.get_map_pose()
                if end_pose["valid"]:
                    pos_err = round(
                        math.hypot(float(wp_target["x"]) - end_pose["x"], float(wp_target["y"]) - end_pose["y"]),
                        4,
                    )
                    tgt_yaw = yaw_from_quat(float(wp_target["qz"]), float(wp_target["qw"]))
                    yaw_err = round(angle_diff_deg(tgt_yaw, end_pose["yaw_rad"]), 2)
                else:
                    pos_err, yaw_err = "NaN", "NaN"

                row = {
                    "timestamp": datetime.now().isoformat(timespec="seconds"),
                    "sensor_config": sensor_cfg,
                    "scenario": seg_code,
                    "trial": rep,
                    "target_room": target_wp_name,
                    "status": status_str,
                    "travel_time_s": elapsed,
                    "path_length_m": path_len,
                    "avg_linear_vel_mps": avg_vel,
                    "rms_jerk_odom_mps3": rms_jerk_odom,
                    "rms_jerk_cmd_mps3": rms_jerk_cmd,
                    "pos_error_m": pos_err,
                    "yaw_error_deg": yaw_err,
                    "amcl_cov_start_m2": cov_start,
                    "amcl_cov_end_m2": cov_end,
                    "min_clearance_m": min_clear,
                    "bag_folder": bag_name if record_bag else "-",
                    "notes": f"ceteris_paribus_20Hz_T{rep:02d}",
                }
                append_csv_rows(sensor_cfg, scen_group, row)

                print(
                    f"    [SELESAI] {seg_code} | {status_str} | t={elapsed}s | d={path_len}m | "
                    f"v={avg_vel}m/s | ErrPos={pos_err}m | ErrYaw={yaw_err}° | "
                    f"JerkOdom={rms_jerk_odom} | JerkCmd={rms_jerk_cmd} m/s³ | Clear={min_clear}m"
                )

                if status_str != "SUCCEEDED":
                    print(f"    [!] Segmen {seg_code} tidak SUCCEEDED ({status_str}), menghentikan sisa segmen trial ini.")
                    break

        except KeyboardInterrupt:
            node.cancel_active_goal()
            with node.lock:
                node.recording = False
            print(f"\n[!] Batch {scen_group} dihentikan pengguna pada Trial {rep}/{n_reps}.")
            return False

        # Kembalikan robot ke Home setelah setiap trial selesai (tanpa rosbag2)
        try:
            print(f"    [Return Home] Mengembalikan robot ke Home (tanpa rosbag2)...")
            node.ensure_at_waypoint("Home", waypoints["Home"])
        except KeyboardInterrupt:
            node.cancel_active_goal()
            return False

    return True


def main():
    mode = sys.argv[1].lower() if len(sys.argv) > 1 and sys.argv[1].lower() in ("4d", "2d") else detect_active_mode()
    waypoints = load_waypoints(mode)

    rclpy.init()
    node = TerminalBenchmarkNode(mode)
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    for _ in range(15):
        if node.get_map_pose(timeout_sec=0.3)["valid"]:
            break
        time.sleep(0.2)

    print("\n" + "=" * 76)
    print(f" RAMABOT V3 — TERSTANDARISASI BENCHMARK RUNNER [{sensor_label(mode)} | {mode.upper()}]")
    print(f" Direktori Output : {BENCHMARK_DIR}")
    print("=" * 76)

    try:
        while rclpy.ok():
            sensor_cfg = sensor_label(mode)
            pose = node.get_map_pose()
            tf_status = (
                f"TF OK (x={pose['x']:.3f}, y={pose['y']:.3f}, yaw={pose['yaw_deg']:.1f}°)"
                if pose["valid"] else f"TF BELUM SIAP ({pose.get('error', '')})"
            )
            counts = " | ".join(f"{k}:{count_completed_trials(sensor_cfg, k)}/5" for k in ("S1", "S2", "S3", "S4", "S5"))
            print(f"\n[Status] {sensor_cfg} | {tf_status} | Selesai: [{counts}]")
            print("Pilih Skenario Pengujian (n=5 repetisi, auto-return Home):")
            for k, (_, st_wp, _, desc) in SCENARIOS.items():
                print(f"  [{k:<4}] Start={st_wp:<6} : {desc}")
            print("  [ALL ] Jalankan S1 s.d. S5 berurutan (25 trial misi)")
            print("  [HOME] Kembalikan robot ke Home sekarang")
            print("  [MODE] Ganti mode sensor (4d = UNITREE_L1 / 2d = RPLIDAR_A2M8)")
            print("  [Q]    Keluar")

            choice = input("\nMasukkan pilihan [S1/S2/S3/S4/S5/ALL/HOME/MODE/Q]: ").strip().upper()
            if choice == "Q":
                break
            if choice == "MODE":
                new_m = input("Masukkan mode aktif saat ini (4d / 2d): ").strip().lower()
                if new_m in ("4d", "2d"):
                    mode = new_m
                    node.mode = new_m
                    waypoints = load_waypoints(mode)
                    print(f"[OK] Mode beralih ke {sensor_label(mode)} ({mode.upper()}).")
                continue
            if choice == "HOME":
                if pose["valid"] and "Home" in waypoints:
                    try:
                        node.ensure_at_waypoint("Home", waypoints["Home"], tol_xy_m=0.15, tol_yaw_deg=8.0)
                    except KeyboardInterrupt:
                        node.cancel_active_goal()
                continue
            if choice not in SCENARIOS and choice != "ALL":
                print("[!] Pilihan tidak dikenal.")
                continue
            if not pose["valid"]:
                print("[!] TF map -> base_footprint belum aktif. Jalankan stack bringup + Nav2 terlebih dahulu.")
                continue

            rep_raw = input("Jumlah repetisi per skenario [Enter = 5]: ").strip()
            n_reps = int(rep_raw) if rep_raw.isdigit() and int(rep_raw) > 0 else 5

            bag_raw = input("Rekam rosbag2 per trial? [Y/n, Enter = Y]: ").strip().lower()
            record_bag = (bag_raw != "n")

            targets = ["S1", "S2", "S3", "S4", "S5"] if choice == "ALL" else [choice]
            for sc in targets:
                ok = run_scenario_batch(node, mode, waypoints, sc, n_reps=n_reps, record_bag=record_bag)
                if not ok:
                    break
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
