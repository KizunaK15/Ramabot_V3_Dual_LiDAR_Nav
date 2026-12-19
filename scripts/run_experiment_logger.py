#!/usr/bin/env python3
import argparse
import csv
import json
import math
import os
import subprocess
import time
from datetime import datetime

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
import tf2_ros
import yaml

WAYPOINT_FILE = os.path.expanduser("~/ramabot_waypoints/classrooms_waypoints.yaml")
BASE_EXP_DIR = os.path.expanduser("~/ramabot_experiments")


def compute_rms_jerk(samples, dt_bin=0.1):
    """Hitung RMS jerk dari deret (t, v) dengan resampling seragam dt_bin=0.1s (10 Hz)."""
    if len(samples) < 4:
        return 0.0
    t0 = samples[0][0]
    t_end = samples[-1][0]
    if t_end - t0 < 3 * dt_bin:
        return 0.0

    # Rata-rata kecepatan per bin 0.1 detik untuk meredam kuantisasi tick
    n_bins = int((t_end - t0) / dt_bin) + 1
    bins = [[] for _ in range(n_bins)]
    for t, v in samples:
        idx = min(int((t - t0) / dt_bin), n_bins - 1)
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


class ExperimentLoggerNode(Node):
    def __init__(self):
        super().__init__("experiment_logger_node")
        self.nav_client = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.amcl_cov = None
        self.amcl_cov_samples = []
        self.odom_dist = 0.0
        self.last_odom_xy = None
        self.recording = False
        self.odom_vel_samples = []
        self.cmd_vel_samples = []

        amcl_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.create_subscription(PoseWithCovarianceStamped, "amcl_pose", self._amcl_cb, amcl_qos)
        self.create_subscription(Odometry, "odom", self._odom_cb, 20)
        self.create_subscription(Twist, "cmd_vel", self._cmd_cb, 20)

    def _amcl_cb(self, msg: PoseWithCovarianceStamped):
        c = msg.pose.covariance
        cov = float(c[0] + c[7])
        self.amcl_cov = cov
        if self.recording:
            self.amcl_cov_samples.append(cov)

    def _odom_cb(self, msg: Odometry):
        if not self.recording:
            return
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        if self.last_odom_xy is not None:
            dx = x - self.last_odom_xy[0]
            dy = y - self.last_odom_xy[1]
            self.odom_dist += math.hypot(dx, dy)
        self.last_odom_xy = (x, y)

        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.odom_vel_samples.append((t, float(msg.twist.twist.linear.x)))

    def _cmd_cb(self, msg: Twist):
        if not self.recording:
            return
        self.cmd_vel_samples.append((time.monotonic(), float(msg.linear.x)))

    def get_map_pose(self):
        tf = self.tf_buffer.lookup_transform(
            "map", "base_footprint", rclpy.time.Time(), timeout=rclpy.duration.Duration(seconds=1.0)
        )
        t = tf.transform.translation
        q = tf.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return float(t.x), float(t.y), yaw

    def run_trial(self, sensor_cfg: str, scenario: str, trial_num: int, target_room: str, record_bag: bool,
                  out_dir: str = BASE_EXP_DIR, waypoint_file: str = WAYPOINT_FILE):
        os.makedirs(os.path.join(out_dir, "results"), exist_ok=True)
        os.makedirs(os.path.join(out_dir, "bags"), exist_ok=True)
        with open(waypoint_file, "r", encoding="utf-8") as f:
            data = yaml.safe_load(f)
        rooms = data.get("rooms", data)
        if target_room not in rooms:
            raise RuntimeError(f"Waypoint '{target_room}' tidak ditemukan di {waypoint_file}")
        wp = rooms[target_room]

        if not self.nav_client.wait_for_server(timeout_sec=20.0):
            raise RuntimeError("Action server /navigate_to_pose tidak aktif.")

        for _ in range(15):
            rclpy.spin_once(self, timeout_sec=0.05)

        cov_start = round(self.amcl_cov, 5) if self.amcl_cov is not None else -1.0
        if cov_start > 0.08:
            self.get_logger().warn(
                f"PERINGATAN: Kovariansi AMCL awal ({cov_start} m²) > 0.08 m². Pastikan lokalisasi stabil!"
            )

        bag_proc = None
        bag_name = f"{sensor_cfg}_{scenario}_T{trial_num:02d}_{target_room}_{datetime.now().strftime('%Y%m%d_%H%M%S')}"
        bag_path = os.path.join(out_dir, "bags", bag_name)

        if record_bag:
            topics = [
                "/scan", "/odom", "/cmd_vel", "/amcl_pose", "/tf", "/tf_static",
                "/plan", "/local_plan", "/global_costmap/costmap", "/local_costmap/costmap",
                "/diagnostics"
            ]
            bag_proc = subprocess.Popen(
                ["ros2", "bag", "record", "-o", bag_path] + topics,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
            )
            time.sleep(1.0)

        self.odom_dist = 0.0
        self.last_odom_xy = None
        self.odom_vel_samples.clear()
        self.cmd_vel_samples.clear()
        self.amcl_cov_samples.clear()
        self.recording = True

        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(wp["x"])
        goal.pose.pose.position.y = float(wp["y"])
        goal.pose.pose.orientation.z = float(wp["qz"])
        goal.pose.pose.orientation.w = float(wp["qw"])

        self.get_logger().info(
            f"[MULAI] {sensor_cfg} | {scenario} | Trial {trial_num} -> {target_room} ({wp['x']}, {wp['y']})"
        )
        t_start = time.monotonic()
        send_future = self.nav_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_future)
        goal_handle = send_future.result()

        if not goal_handle or not goal_handle.accepted:
            self.recording = False
            if bag_proc:
                bag_proc.terminate()
            raise RuntimeError("Goal ditolak oleh Nav2 (REJECTED).")

        res_future = goal_handle.get_result_async()
        while rclpy.ok() and not res_future.done():
            rclpy.spin_once(self, timeout_sec=0.05)

        t_end = time.monotonic()
        self.recording = False
        elapsed = round(t_end - t_start, 3)

        if bag_proc:
            time.sleep(0.5)
            bag_proc.terminate()
            bag_proc.wait(timeout=5)

        status_code = res_future.result().status
        status_map = {
            GoalStatus.STATUS_SUCCEEDED: "SUCCEEDED",
            GoalStatus.STATUS_ABORTED: "ABORTED",
            GoalStatus.STATUS_CANCELED: "CANCELED",
        }
        status_str = status_map.get(status_code, f"STATUS_{status_code}")

        end_x, end_y, end_yaw = self.get_map_pose()
        target_yaw = math.atan2(
            2.0 * float(wp["qw"]) * float(wp["qz"]),
            1.0 - 2.0 * float(wp["qz"]) * float(wp["qz"]),
        )
        pos_err = round(math.hypot(float(wp["x"]) - end_x, float(wp["y"]) - end_y), 4)
        yaw_err_deg = round(
            abs(math.degrees(math.atan2(math.sin(target_yaw - end_yaw), math.cos(target_yaw - end_yaw)))), 2
        )
        path_len = round(self.odom_dist, 4)
        avg_vel = round(path_len / elapsed, 4) if elapsed > 0 else 0.0
        rms_jerk_odom = round(compute_rms_jerk(self.odom_vel_samples, dt_bin=0.1), 4)
        rms_jerk_cmd = round(compute_rms_jerk(self.cmd_vel_samples, dt_bin=0.1), 4)

        if cov_start < 0 and self.amcl_cov_samples:
            cov_start = round(self.amcl_cov_samples[0], 5)
        cov_end = round(self.amcl_cov, 5) if self.amcl_cov is not None else -1.0

        scen_group = "S3" if scenario.startswith("S3") else scenario
        target_files = [
            os.path.join(out_dir, "results", f"hasil_navigasi_{sensor_cfg}_{scen_group}.csv"),
            os.path.join(out_dir, "results", f"hasil_navigasi_{sensor_cfg}_ALL.csv"),
        ]
        header = [
            "timestamp", "sensor_config", "scenario", "trial", "target_room",
            "status", "travel_time_s", "path_length_m", "avg_linear_vel_mps",
            "rms_jerk_odom_mps3", "rms_jerk_cmd_mps3", "pos_error_m", "yaw_err_deg",
            "amcl_cov_start_m2", "amcl_cov_end_m2", "bag_folder"
        ]
        row_data = [
            datetime.now().isoformat(timespec="seconds"),
            sensor_cfg, scenario, trial_num, target_room,
            status_str, elapsed, path_len, avg_vel,
            rms_jerk_odom, rms_jerk_cmd, pos_err, yaw_err_deg,
            cov_start, cov_end, bag_name if record_bag else "-"
        ]
        for csv_file in target_files:
            file_exists = os.path.isfile(csv_file)
            with open(csv_file, "a", newline="", encoding="utf-8") as f:
                writer = csv.writer(f)
                if not file_exists:
                    writer.writerow(header)
                writer.writerow(row_data)
                f.flush()
                os.fsync(f.fileno())

        self.get_logger().info(
            f"[SELESAI] Status={status_str} | Waktu={elapsed}s | Jarak={path_len}m | "
            f"ErrPos={pos_err}m | ErrYaw={yaw_err_deg}° | JerkOdom={rms_jerk_odom} | JerkCmd={rms_jerk_cmd} m/s³"
        )
        # Baris ringkas yang dapat dibaca mesin (dipakai panel skenario Web Dashboard)
        print("RESULT_JSON " + json.dumps(dict(zip(header, row_data)), ensure_ascii=False), flush=True)
        return status_str


def main():
    parser = argparse.ArgumentParser(description="Logger Eksperimen Navigasi Otonom RAMABOT V3")
    parser.add_argument("--sensor", required=True, help="Label LiDAR (RPLIDAR_A2M8 / UNITREE_L1)")
    parser.add_argument("--scenario", required=True, help="Kode skenario S1..S5")
    parser.add_argument("--trial", type=int, required=True, help="Nomor replikasi 1..5")
    parser.add_argument("--target", required=True, help="ID waypoint tujuan (R_MST_3_03..R_MST_3_06 / Home)")
    parser.add_argument("--no-bag", action="store_true", help="Nonaktifkan perekaman rosbag2")
    parser.add_argument("--out-dir", default=BASE_EXP_DIR,
                        help="Folder sesi keluaran (results/ & bags/). Default: ~/ramabot_experiments")
    parser.add_argument("--waypoints", default=WAYPOINT_FILE,
                        help="Berkas YAML waypoint (waypoints_2d.yaml / waypoints_4d.yaml)")
    args = parser.parse_args()

    rclpy.init()
    node = ExperimentLoggerNode()
    try:
        node.run_trial(args.sensor, args.scenario, args.trial, args.target, not args.no_bag,
                       out_dir=os.path.expanduser(args.out_dir),
                       waypoint_file=os.path.expanduser(args.waypoints))
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
