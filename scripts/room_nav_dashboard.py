#!/usr/bin/env python3
"""Authenticated dual-role, dual-LiDAR (2D/4D) local dashboard for RAMABOT 3.0.

This dashboard is an operational interface, not a medical device or safety system.
"""
import argparse
import atexit
import getpass
import hashlib
import hmac
import base64
import json
import math
import os
import re
import secrets
import shutil
import signal
import socket
import ssl
import subprocess
import tempfile
import threading
import time
from http.cookies import SimpleCookie
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlsplit

import rclpy
from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, LaserScan, PointCloud2
from std_msgs.msg import String
from std_srvs.srv import Empty, SetBool, Trigger
import tf2_ros
import yaml

from rama_vision_follow.vision_eval_control import build_vision_eval_command

WAYPOINT_DIR = os.path.expanduser("~/ramabot_waypoints")
STATE_FILE = os.path.join(WAYPOINT_DIR, "dashboard_state.json")
VISION_OVERRIDE_FILE = os.path.join(WAYPOINT_DIR, "vision_runtime_override.yaml")

DEFAULT_VISION_TUNING = {
    "standoff_distance": 1.35,
    "emergency_stop_dist": 0.95,
    "obs_stop_dist": 0.78,
    "obs_slow_dist": 1.40,
    "max_linear_vel": 0.48,
    "idle_release_timeout": 8.0,
}
AUTH_FILE = os.path.join(WAYPOINT_DIR, "dashboard_auth.json")
CERT_DIR = os.path.join(WAYPOINT_DIR, "certs")
SESSION_COOKIE_NAME = "rama_session"
SESSION_TTL_SEC = 8 * 60 * 60
MAX_REQUEST_BYTES = 16 * 1024
ROOM_ID_RE = re.compile(r"^[A-Za-z0-9_-]{1,48}$")
PASSWORD_ITERATIONS = 310_000

MODE_CONFIGS = {
    "4d": {
        "label": "4D LiDAR (Unitree L1 + 3D ICP)",
        "short": "4D LiDAR",
        "map_reference": "ramabot_fastlio_3d.pcd",
        "waypoint_file": os.path.join(WAYPOINT_DIR, "waypoints_4d.yaml"),
        "bringup_launch": "robot_bringup_l1_launch.py",
        "nav2_launch": "nav2_3d_launch.py",
    },
    "2d": {
        "label": "2D LiDAR (RPLidar A2M8 + AMCL)",
        "short": "2D LiDAR",
        "map_reference": "ramabot_map.yaml",
        "waypoint_file": os.path.join(WAYPOINT_DIR, "waypoints_2d.yaml"),
        "bringup_launch": "robot_bringup_launch.py",
        "nav2_launch": "nav2_launch.py",
    },
    "vision": {
        "label": "Vision D435 (Human Following)",
        "short": "Vision D435",
        "map_reference": "d435_crowd_follow",
        "waypoint_file": os.path.join(WAYPOINT_DIR, "waypoints_2d.yaml"),
        "vision_pkg": "rama_vision_follow",
        "vision_launch": "d435_crowd_follow_launch.py",
    },
}

DEFAULT_ROOMS = {
    "Home": {"label": "Homing Position (Base)", "x": 0.0, "y": 0.0, "qz": 0.0, "qw": 1.0, "calibrated": False},
    "R_MST_3_03": {"label": "R MST 3.03", "x": 0.0, "y": 0.0, "qz": 0.0, "qw": 1.0, "calibrated": False},
    "R_MST_3_04": {"label": "R MST 3.04", "x": 0.0, "y": 0.0, "qz": 0.0, "qw": 1.0, "calibrated": False},
    "R_MST_3_05": {"label": "R MST 3.05", "x": 0.0, "y": 0.0, "qz": 0.0, "qw": 1.0, "calibrated": False},
    "R_MST_3_06": {"label": "R MST 3.06", "x": 0.0, "y": 0.0, "qz": 0.0, "qw": 1.0, "calibrated": False},
}

EXTENSION_GET_HANDLERS = {}
EXTENSION_POST_HANDLERS = {}

# Skenario uji navigasi S1-S5 (identik dengan protokol Bab 3 / skrip CLI `uji`).
# S5 berangkat dari R_MST_3_06 pada KEDUA mode agar rute dinamis setara (ceteris paribus).
EXPERIMENT_ROOT = os.path.expanduser("~/ramabot_experiments")
SENSOR_TAGS = {"2d": "RPLIDAR_A2M8", "4d": "UNITREE_L1"}
SCENARIO_DEFS = {
    "S1": {"label": "S1 · Home → R MST 3.03", "start": "Home", "legs": [("S1", "R_MST_3_03")]},
    "S2": {"label": "S2 · Home → R MST 3.04", "start": "Home", "legs": [("S2", "R_MST_3_04")]},
    "S3": {
        "label": "S3 · Home → 3.03 → 3.05 → 3.06",
        "start": "Home",
        "legs": [("S3_1", "R_MST_3_03"), ("S3_2", "R_MST_3_05"), ("S3_3", "R_MST_3_06")],
    },
    "S4": {"label": "S4 · Home → R MST 3.06", "start": "Home", "legs": [("S4", "R_MST_3_06")]},
    "S5": {"label": "S5 · 3.06 → 3.04 (pejalan kaki)", "start": "R_MST_3_06", "legs": [("S5", "R_MST_3_04")]},
}
SCENARIO_START_TOL_M = 0.60


def _detect_local_ipv4s():
    ips = {"127.0.0.1", "192.168.137.8"}
    try:
        out = subprocess.check_output(["hostname", "-I"], text=True, timeout=2.0)
        for token in out.split():
            if re.fullmatch(r"\d{1,3}(?:\.\d{1,3}){3}", token):
                ips.add(token)
    except Exception:
        pass
    return sorted(ips)


def ensure_dynamic_tls_cert(certfile, keyfile):
    """Ensure self-signed TLS certificate includes all current DHCP IPv4 addresses in SAN."""
    os.makedirs(os.path.dirname(certfile), exist_ok=True)
    hostname = socket.gethostname()
    ips = _detect_local_ipv4s()
    san_entries = [f"DNS:{hostname}.local", f"DNS:{hostname}", "DNS:localhost"] + [f"IP:{ip}" for ip in ips]
    san_str = ",".join(san_entries)
    san_stamp_file = certfile + ".san"

    if os.path.exists(certfile) and os.path.exists(keyfile) and os.path.exists(san_stamp_file):
        try:
            with open(san_stamp_file, "r", encoding="utf-8") as f:
                if f.read().strip() == san_str:
                    return ips
        except OSError:
            pass

    subprocess.run(
        [
            "openssl", "req", "-x509", "-newkey", "rsa:2048", "-nodes", "-days", "365",
            "-keyout", keyfile, "-out", certfile,
            "-subj", f"/CN={hostname}.local",
            "-addext", f"subjectAltName={san_str}",
        ],
        check=True,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )
    os.chmod(keyfile, 0o600)
    with open(san_stamp_file, "w", encoding="utf-8") as f:
        f.write(san_str)
    return ips


def _password_record(password):
    salt = os.urandom(16)
    digest = hashlib.pbkdf2_hmac("sha256", password.encode("utf-8"), salt, PASSWORD_ITERATIONS)
    return {"salt": salt.hex(), "password_hash": digest.hex()}


def _atomic_json_write(path, payload, mode=0o600):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    fd, temp_path = tempfile.mkstemp(prefix=".dashboard-", dir=os.path.dirname(path))
    try:
        os.fchmod(fd, mode)
        with os.fdopen(fd, "w", encoding="utf-8") as stream:
            json.dump(payload, stream, indent=2)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temp_path, path)
    except Exception:
        try:
            os.unlink(temp_path)
        except FileNotFoundError:
            pass
        raise


def save_auth_credentials(username, password, role):
    username = username.strip()
    if role not in ("admin", "operator"):
        raise ValueError("Role harus admin atau operator.")
    if not username or len(username) > 64:
        raise ValueError("Username wajib diisi dan maksimal 64 karakter.")
    if len(password) < 12:
        raise ValueError("Gunakan password minimal 12 karakter.")
    users = {}
    if os.path.exists(AUTH_FILE):
        with open(AUTH_FILE, "r", encoding="utf-8") as stream:
            current = json.load(stream)
            users = current.get("users", {})
    users[username] = {"role": role, **_password_record(password)}
    _atomic_json_write(AUTH_FILE, {"users": users})


class AuthManager:
    def __init__(self):
        self.lock = threading.Lock()
        self.sessions = {}
        self.failed_attempts = {}
        if not os.path.exists(AUTH_FILE):
            raise RuntimeError(
                f"Kredensial belum dibuat. Jalankan --set-auth admin dan --set-auth operator. File: {AUTH_FILE}"
            )
        with open(AUTH_FILE, "r", encoding="utf-8") as stream:
            self.users = json.load(stream).get("users", {})
        roles = {record.get("role") for record in self.users.values()}
        if not {"admin", "operator"}.issubset(roles):
            raise RuntimeError(
                f"Harus ada akun admin dan operator di {AUTH_FILE}; jalankan --set-auth untuk masing-masing role."
            )

    def authenticate(self, username, password, client_ip):
        now = time.time()
        with self.lock:
            count, locked_until = self.failed_attempts.get(client_ip, (0, 0.0))
            if now < locked_until:
                return False, None, "Terlalu banyak percobaan. Coba lagi setelah 30 detik."

        record = self.users.get(username.strip())
        salt_hex = record.get("salt") if record else "00" * 16
        try:
            salt = bytes.fromhex(salt_hex)
        except ValueError:
            salt = b"\0" * 16
        candidate = hashlib.pbkdf2_hmac(
            "sha256", password.encode("utf-8"), salt, PASSWORD_ITERATIONS
        ).hex()
        valid = bool(
            record
            and hmac.compare_digest(candidate, record.get("password_hash", ""))
        )

        with self.lock:
            if valid:
                self.failed_attempts.pop(client_ip, None)
                token = secrets.token_urlsafe(32)
                self.sessions[token] = (
                    now + SESSION_TTL_SEC,
                    username.strip(),
                    record["role"],
                )
                return True, (token, record["role"]), "Login berhasil."
            count += 1
            locked_until = now + 30.0 if count >= 5 else 0.0
            self.failed_attempts[client_ip] = (0 if locked_until else count, locked_until)
        return False, None, "Username atau password salah."

    def session(self, cookie_header):
        cookie = SimpleCookie()
        try:
            cookie.load(cookie_header or "")
            token = cookie[SESSION_COOKIE_NAME].value
        except Exception:
            return None
        with self.lock:
            item = self.sessions.get(token)
            if item is None:
                return None
            if time.time() >= item[0]:
                self.sessions.pop(token, None)
                return None
            return {"username": item[1], "role": item[2]}

    def revoke(self, cookie_header):
        cookie = SimpleCookie()
        try:
            cookie.load(cookie_header or "")
            token = cookie[SESSION_COOKIE_NAME].value
        except Exception:
            return
        with self.lock:
            self.sessions.pop(token, None)


class RoomNavNode(Node):
    def __init__(self, initial_mode=None, autostart_stack=True):
        super().__init__("room_nav_dashboard")
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.nav_client = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.nav_cancel_all_cli = self.create_client(CancelGoal, "navigate_to_pose/_action/cancel_goal")
        self.global_loc_client = self.create_client(Empty, "reinitialize_global_localization")
        self.cmd_vel_pub = self.create_publisher(Twist, "cmd_vel", 10)
        self.initialpose_pub = self.create_publisher(PoseWithCovarianceStamped, "initialpose", 10)
        self.amcl_sub = self.create_subscription(
            PoseWithCovarianceStamped, "amcl_pose", self._amcl_cb, 10
        )
        self.vision_stats_sub = self.create_subscription(
            String, "/human_detection/stats", self._vision_stats_cb, 10
        )
        self.vision_img_sub = self.create_subscription(
            CompressedImage, "/human_detection/debug_image/compressed", self._vision_img_cb, 1
        )
        self.vision_lock_cli = self.create_client(Trigger, "/human_detection/lock_target")
        self.vision_reset_cli = self.create_client(Trigger, "/human_detection/reset_lock")
        self.vision_release_cli = self.create_client(Trigger, "/human_detection/release_target")
        self.vision_enable_cli = self.create_client(SetBool, "/follower/set_enabled")
        self.follower_param_cli = self.create_client(SetParameters, "/safe_follower/set_parameters")
        self.detector_param_cli = self.create_client(SetParameters, "/crowd_detector/set_parameters")
        self.lock = threading.RLock()
        self.vision_cv = threading.Condition(self.lock)
        self._vision_eval_proc = None
        self._vision_eval_test = None
        self._vision_eval_trial = None
        self._vision_eval_started_at = None
        self._vision_eval_finished_at = None
        self._vision_eval_out_dir = "-"
        self._vision_eval_last_line = ""
        self._vision_eval_last_exit_code = None
        self._vision_eval_last_error = ""
        self.vision_stats = {}
        self._vision_jpeg = None
        self._vision_jpeg_ts = 0.0
        self.vision_tuning = self._load_vision_tuning()
        self.active_mode = initial_mode if initial_mode in MODE_CONFIGS else self._load_saved_mode()
        self.waypoints = self._load_waypoints_for_mode(self.active_mode)
        self.active_goal_handle = None
        self.goal_pending = False
        self.amcl_xy_cov = 999.0
        self.localizing_active = False
        self.client_locked = False
        self.switching_mode = False
        self.scenario_active = False
        self._scenario_cancel = threading.Event()
        self._scenario_proc = None
        self._scenario_goal_handle = None
        self.scenario_status = {
            "active": False, "code": "-", "rep": 0, "reps": 0, "leg": "-",
            "phase": "Siap", "session_dir": "-", "results": [],
        }
        self._stack_generation = 0
        self._bringup_proc = None
        self._nav2_proc = None
        self._sensor_seen = {"2d": 0.0, "4d": 0.0}
        self._sensor_subs = [
            self.create_subscription(
                msg_type, topic, lambda _msg, m=mode: self._sensor_seen.__setitem__(m, time.monotonic()),
                qos_profile_sensor_data, raw=True,
            )
            for mode, msg_type, topic in (
                ("2d", LaserScan, "/scan"), ("4d", PointCloud2, "/unilidar/cloud_filtered"),
            )
        ]
        self._health_cache = (0.0, {"ram": "-", "temp": "-", "ips": _detect_local_ipv4s()})
        self.nav_status = {
            "state": "IDLE",
            "target_room": "-",
            "distance_remaining": 0.0,
            "message": f"Mode aktif: {MODE_CONFIGS[self.active_mode]['label']}.",
        }
        self.get_logger().info(
            f"Dashboard aktif [mode={self.active_mode}]. Waypoint: {MODE_CONFIGS[self.active_mode]['waypoint_file']}"
        )
        if autostart_stack:
            threading.Thread(
                target=self._launch_stack_for_mode,
                args=(self.active_mode, True),
                daemon=True,
            ).start()

    @staticmethod
    def _load_saved_mode():
        try:
            if os.path.exists(STATE_FILE):
                with open(STATE_FILE, "r", encoding="utf-8") as f:
                    data = json.load(f)
                mode = data.get("active_mode")
                if mode in MODE_CONFIGS:
                    return mode
        except Exception:
            pass
        return "4d"

    @staticmethod
    def _save_active_mode(mode):
        try:
            _atomic_json_write(STATE_FILE, {"active_mode": mode, "updated_at": time.time()})
        except Exception:
            pass

    def _amcl_cb(self, msg):
        covariance = msg.pose.covariance
        with self.lock:
            self.amcl_xy_cov = round(float(covariance[0] + covariance[7]), 4)

    @staticmethod
    def _load_vision_tuning():
        cfg = dict(DEFAULT_VISION_TUNING)
        try:
            if os.path.exists(VISION_OVERRIDE_FILE):
                with open(VISION_OVERRIDE_FILE, "r", encoding="utf-8") as f:
                    raw = yaml.safe_load(f) or {}
                sf = (raw.get("safe_follower") or {}).get("ros__parameters") or {}
                cd = (raw.get("crowd_detector") or {}).get("ros__parameters") or {}
                for k in ("standoff_distance", "emergency_stop_dist", "obs_stop_dist", "obs_slow_dist", "max_linear_vel"):
                    if k in sf:
                        cfg[k] = float(sf[k])
                if "idle_release_timeout" in cd:
                    cfg["idle_release_timeout"] = float(cd["idle_release_timeout"])
        except Exception:
            pass
        return cfg

    def _save_vision_tuning(self, cfg):
        os.makedirs(WAYPOINT_DIR, exist_ok=True)
        payload = {
            "safe_follower": {
                "ros__parameters": {
                    "standoff_distance": round(float(cfg["standoff_distance"]), 3),
                    "emergency_stop_dist": round(float(cfg["emergency_stop_dist"]), 3),
                    "obs_stop_dist": round(float(cfg["obs_stop_dist"]), 3),
                    "obs_slow_dist": round(float(cfg["obs_slow_dist"]), 3),
                    "max_linear_vel": round(float(cfg["max_linear_vel"]), 3),
                }
            },
            "crowd_detector": {
                "ros__parameters": {
                    "idle_release_timeout": round(float(cfg["idle_release_timeout"]), 2),
                }
            },
        }
        fd, temp_path = tempfile.mkstemp(prefix=".vision-override-", dir=WAYPOINT_DIR)
        try:
            os.fchmod(fd, 0o600)
            with os.fdopen(fd, "w", encoding="utf-8") as stream:
                yaml.safe_dump(payload, stream, sort_keys=False)
                stream.flush()
                os.fsync(stream.fileno())
            os.replace(temp_path, VISION_OVERRIDE_FILE)
        except Exception:
            try:
                os.unlink(temp_path)
            except FileNotFoundError:
                pass
            raise

    def _vision_stats_cb(self, msg):
        try:
            data = json.loads(msg.data)
        except Exception:
            return
        with self.lock:
            self.vision_stats = data
            if self.active_mode == "vision" and not self.switching_mode:
                st = str(data.get("state", "UNLOCKED"))
                mot = str(data.get("motion", "IDLE"))
                tid = int(data.get("target_id", 0))
                crowd = int(data.get("crowd", 0))
                fps = data.get("fps", 0.0)
                dist = float(data.get("dist", 0.0)) if "dist" in data else 0.0
                lc = data.get("lidar_c", data.get("clr_c", "-"))
                lc_label = "LiDAR Depan" if "lidar_c" in data else "Jarak Depan"
                self.nav_status.update({
                    "state": f"{st} / {mot}",
                    "target_room": f"ID #{tid} (Crowd: {crowd})" if tid > 0 else f"Standby (Crowd: {crowd})",
                    "distance_remaining": round(dist, 2),
                    "message": f"Vision D435 {fps} FPS · Target={st} (ID #{tid}) · Gerak={mot} · {lc_label}={lc} m",
                })

    def _vision_img_cb(self, msg):
        with self.vision_cv:
            self._vision_jpeg = bytes(msg.data)
            self._vision_jpeg_ts = time.monotonic()
            self.vision_cv.notify_all()

    def get_vision_jpeg(self):
        with self.lock:
            if self._vision_jpeg and (time.monotonic() - self._vision_jpeg_ts) < 5.0:
                return self._vision_jpeg
        return None

    def wait_for_vision_jpeg(self, after_ts, timeout_sec=1.0):
        deadline = time.monotonic() + timeout_sec
        with self.vision_cv:
            while self._vision_jpeg_ts <= after_ts:
                remaining = deadline - time.monotonic()
                if remaining <= 0.0:
                    return None, self._vision_jpeg_ts
                self.vision_cv.wait(timeout=remaining)
            if self._vision_jpeg and (time.monotonic() - self._vision_jpeg_ts) < 5.0:
                return self._vision_jpeg, self._vision_jpeg_ts
            return None, self._vision_jpeg_ts

    @staticmethod
    def _call_client_sync(client, request, timeout_sec=1.5):
        if not client.wait_for_service(timeout_sec=0.6):
            return None
        done = threading.Event()
        future = client.call_async(request)
        future.add_done_callback(lambda _: done.set())
        if not done.wait(timeout=timeout_sec):
            return None
        try:
            return future.result()
        except Exception:
            return None

    def execute_vision_action(self, action, source="ADMIN"):
        with self.lock:
            if source == "CLIENT" and self.client_locked:
                return False, "Panel operator sedang dikunci oleh Administrator."
            if self.active_mode != "vision":
                return False, "Aktifkan mode Vision D435 terlebih dahulu."
            if self.switching_mode:
                return False, "Sistem sedang menyalakan stack Vision D435, mohon tunggu."

        if action == "lock_target":
            res = self._call_client_sync(self.vision_lock_cli, Trigger.Request())
        elif action == "reset_lock":
            res = self._call_client_sync(self.vision_reset_cli, Trigger.Request())
        elif action == "release_target":
            res = self._call_client_sync(self.vision_release_cli, Trigger.Request())
        elif action in ("enable_follow", "pause_follow"):
            req = SetBool.Request()
            req.data = (action == "enable_follow")
            if not req.data:
                self._publish_zero_vel()
            res = self._call_client_sync(self.vision_enable_cli, req)
        else:
            return False, "Aksi Vision tidak dikenal."

        if res is None:
            return False, "Node Vision D435 belum siap merespons layanan."
        return bool(res.success), str(res.message)

    def update_vision_safety_params(self, body):
        try:
            standoff = max(0.80, min(2.50, float(body.get("standoff_distance", self.vision_tuning["standoff_distance"]))))
            estop = max(0.55, min(standoff - 0.15, float(body.get("emergency_stop_dist", self.vision_tuning["emergency_stop_dist"]))))
            obs_stop = max(0.45, min(1.50, float(body.get("obs_stop_dist", self.vision_tuning["obs_stop_dist"]))))
            obs_slow = max(obs_stop + 0.20, min(2.40, float(body.get("obs_slow_dist", self.vision_tuning["obs_slow_dist"]))))
            vmax = max(0.15, min(0.65, float(body.get("max_linear_vel", self.vision_tuning["max_linear_vel"]))))
            idle_t = max(0.0, min(60.0, float(body.get("idle_release_timeout", self.vision_tuning["idle_release_timeout"]))))
        except (TypeError, ValueError):
            return False, "Nilai parameter jarak aman harus berupa angka valid."

        new_cfg = {
            "standoff_distance": round(standoff, 2),
            "emergency_stop_dist": round(estop, 2),
            "obs_stop_dist": round(obs_stop, 2),
            "obs_slow_dist": round(obs_slow, 2),
            "max_linear_vel": round(vmax, 2),
            "idle_release_timeout": round(idle_t, 1),
        }
        with self.lock:
            self.vision_tuning = new_cfg
            self._save_vision_tuning(new_cfg)
            is_vis = (self.active_mode == "vision" and not self.switching_mode)

        def _mk_double_param(name, val):
            p = Parameter()
            p.name = name
            p.value = ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=float(val))
            return p

        applied_live = False
        if is_vis:
            req_f = SetParameters.Request()
            req_f.parameters = [
                _mk_double_param("standoff_distance", new_cfg["standoff_distance"]),
                _mk_double_param("emergency_stop_dist", new_cfg["emergency_stop_dist"]),
                _mk_double_param("obs_stop_dist", new_cfg["obs_stop_dist"]),
                _mk_double_param("obs_slow_dist", new_cfg["obs_slow_dist"]),
                _mk_double_param("max_linear_vel", new_cfg["max_linear_vel"]),
            ]
            res_f = self._call_client_sync(self.follower_param_cli, req_f)
            req_d = SetParameters.Request()
            req_d.parameters = [_mk_double_param("idle_release_timeout", new_cfg["idle_release_timeout"])]
            self._call_client_sync(self.detector_param_cli, req_d)
            applied_live = (res_f is not None)

        suffix = "dan langsung diterapkan real-time!" if applied_live else "(tersimpan permanen untuk saat mode Vision aktif)."
        return True, (
            f"Jarak aman disimpan (Kamera={new_cfg['standoff_distance']}m, "
            f"Stop Rintangan={new_cfg['obs_stop_dist']}m, Slow={new_cfg['obs_slow_dist']}m) {suffix}"
        )

    def _load_waypoints_for_mode(self, mode):
        os.makedirs(WAYPOINT_DIR, exist_ok=True)
        cfg = MODE_CONFIGS[mode]
        wp_file = cfg["waypoint_file"]
        if os.path.exists(wp_file):
            with open(wp_file, "r", encoding="utf-8") as stream:
                data = yaml.safe_load(stream) or {}
            rooms = data.get("rooms")
            if not isinstance(rooms, dict):
                raise ValueError(f"Format waypoint tidak valid: {wp_file}")
            rooms = dict(rooms)
            rooms.setdefault("Home", dict(DEFAULT_ROOMS["Home"]))
            self._validate_rooms(rooms)
            return rooms
        rooms = json.loads(json.dumps(DEFAULT_ROOMS))
        self._save_waypoints_to_disk(rooms, mode=mode)
        return rooms

    @staticmethod
    def _validate_rooms(rooms):
        for room_id, room in rooms.items():
            if not isinstance(room_id, str) or not ROOM_ID_RE.fullmatch(room_id):
                raise ValueError(f"ID waypoint tidak valid: {room_id!r}")
            if not isinstance(room, dict) or not isinstance(room.get("label", room_id), str):
                raise ValueError(f"Data waypoint tidak valid: {room_id}")
            if room.get("calibrated", False):
                coords = [room.get(key) for key in ("x", "y", "qz", "qw")]
                if not all(isinstance(value, (int, float)) and math.isfinite(value) for value in coords):
                    raise ValueError(f"Koordinat waypoint tidak valid: {room_id}")

    def _save_waypoints_to_disk(self, rooms, mode=None):
        target_mode = mode or self.active_mode
        cfg = MODE_CONFIGS[target_mode]
        wp_file = cfg["waypoint_file"]
        self._validate_rooms(rooms)
        fd, temp_path = tempfile.mkstemp(prefix=".waypoints-", dir=WAYPOINT_DIR)
        try:
            os.fchmod(fd, 0o600)
            with os.fdopen(fd, "w", encoding="utf-8") as stream:
                yaml.safe_dump(
                    {"map_reference": cfg["map_reference"], "rooms": rooms},
                    stream,
                    sort_keys=False,
                )
                stream.flush()
                os.fsync(stream.fileno())
            os.replace(temp_path, wp_file)
        except Exception:
            try:
                os.unlink(temp_path)
            except FileNotFoundError:
                pass
            raise

    @staticmethod
    def _terminate_proc_group(proc, name, logger):
        if proc is None:
            return

        # Popen memakai start_new_session, jadi pgid == pid. Yang diperiksa seluruh grup:
        # node anak bisa tetap memegang port serial walau induk ros2 launch sudah mati.
        def group_alive():
            proc.poll()
            try:
                os.killpg(proc.pid, 0)
                return True
            except ProcessLookupError:
                return False

        for sig, wait_sec in ((signal.SIGINT, 6.0), (signal.SIGTERM, 2.5), (signal.SIGKILL, 1.0)):
            if not group_alive():
                break
            try:
                os.killpg(proc.pid, sig)
            except ProcessLookupError:
                break
            deadline = time.monotonic() + wait_sec
            while group_alive() and time.monotonic() < deadline:
                time.sleep(0.15)
        logger.info(f"Proses {name} (PID {proc.pid}) dihentikan.")

    def stop_navigation_stack(self):
        with self.lock:
            self._stack_generation += 1
            nav2_proc = self._nav2_proc
            bringup_proc = self._bringup_proc
            self._nav2_proc = None
            self._bringup_proc = None
        self._publish_zero_vel()
        self._terminate_proc_group(nav2_proc, "nav2_stack", self.get_logger())
        self._terminate_proc_group(bringup_proc, "robot_bringup", self.get_logger())

    def _wait_bringup_ready(self, proc, mode, gen, timeout_sec=20.0):
        """Kembalikan None bila sensor dan odometri mengalir, selain itu alasan gagal."""
        started = time.monotonic()
        while time.monotonic() - started < timeout_sec:
            with self.lock:
                if self._stack_generation != gen:
                    return "dibatalkan"
            if proc.poll() is not None:
                return f"program sensor berhenti (kode {proc.returncode})"
            has_sensor = self._sensor_seen[mode] > started
            has_odom = self.tf_buffer.can_transform("odom", "base_footprint", rclpy.time.Time())
            if has_sensor and has_odom:
                return None
            time.sleep(0.25)
        missing = [n for n, ok in (("LiDAR", has_sensor), ("odometri M5Stack", has_odom)) if not ok]
        return f"data {' dan '.join(missing)} tidak masuk dalam {timeout_sec:.0f} dtk"

    def _stack_problem(self):
        with self.lock:
            mode, bringup, nav2 = self.active_mode, self._bringup_proc, self._nav2_proc
        if mode not in self._sensor_seen:
            return None
        if bringup is None or bringup.poll() is not None:
            return f"Program sensor {mode.upper()} tidak berjalan. Pindah ke mode lain, lalu kembali."
        if nav2 is None or nav2.poll() is not None:
            return "Nav2 tidak berjalan. Pindah ke mode lain, lalu kembali."
        if time.monotonic() - self._sensor_seen[mode] > 3.0:
            return f"Data LiDAR {mode.upper()} terhenti. Periksa kabel, lalu pindah ke mode lain dan kembali."
        return None

    def switch_navigation_mode(self, new_mode):
        if new_mode not in MODE_CONFIGS:
            return False, "Mode sensor tidak dikenal (pilih 2d, 4d, atau vision)."
        with self.lock:
            if self.switching_mode:
                return False, "Proses pergantian mode sedang berjalan, mohon tunggu."
            if self._vision_eval_running_locked():
                return False, "Hentikan logger evaluasi Vision sebelum mengganti mode sensor."
            if self.localizing_active or self.goal_pending or self.active_goal_handle or self.scenario_active:
                return False, "Hentikan navigasi aktif terlebih dahulu sebelum mengganti mode sensor."
            self.switching_mode = True
            self.active_mode = new_mode
            self.waypoints = self._load_waypoints_for_mode(new_mode)
            self.amcl_xy_cov = 999.0
            self._save_active_mode(new_mode)
            self.nav_status.update({
                "state": "SWITCHING",
                "target_room": "-",
                "distance_remaining": 0.0,
                "message": f"Mengaktifkan {MODE_CONFIGS[new_mode]['label']}...",
            })
        threading.Thread(
            target=self._launch_stack_for_mode,
            args=(new_mode, True),
            daemon=True,
        ).start()
        return True, f"Memulai pergantian ke {MODE_CONFIGS[new_mode]['label']}..."

    def _launch_stack_for_mode(self, mode, auto_home_pose=True):
        cfg = MODE_CONFIGS[mode]
        try:
            self.stop_navigation_stack()
            time.sleep(1.0)  # Jeda agar port serial USB dilepas kernel sepenuhnya
            self.tf_buffer.clear()  # TF mode lama jangan dianggap odometri mode baru
            with self.lock:
                self._stack_generation += 1
                gen = self._stack_generation

            if mode == "vision":
                vis_cmd = [
                    "bash",
                    "-c",
                    "source /home/jetson/ros2_ws/install/setup.bash && "
                    f"exec ros2 launch {cfg['vision_pkg']} {cfg['vision_launch']}",
                ]
                self.get_logger().info(f"Menjalankan Mode 3 Vision: {' '.join(vis_cmd)}")
                v_proc = subprocess.Popen(vis_cmd, start_new_session=True)
                time.sleep(2.5)
                with self.lock:
                    if self._stack_generation != gen:
                        self._terminate_proc_group(v_proc, "vision_follow", self.get_logger())
                        return
                    self._bringup_proc = v_proc
                    self._nav2_proc = None
                    self.switching_mode = False
                    self.vision_stats = {}
                    self.nav_status.update({
                        "state": "VISION_READY",
                        "target_room": "Crowd Follow",
                        "distance_remaining": 0.0,
                        "message": f"{cfg['label']} aktif — berdiri di depan D435 untuk mengunci target.",
                    })
                return

            bringup_cmd = ["ros2", "launch", "rama_navigation", cfg["bringup_launch"]]
            nav2_cmd = ["ros2", "launch", "rama_navigation", cfg["nav2_launch"]]

            for attempt in (1, 2):
                self.get_logger().info(f"Menjalankan bringup ({attempt}/2): {' '.join(bringup_cmd)}")
                b_proc = subprocess.Popen(bringup_cmd, start_new_session=True)
                with self.lock:
                    if self._stack_generation != gen:
                        self._terminate_proc_group(b_proc, "robot_bringup", self.get_logger())
                        return
                    self._bringup_proc = b_proc

                problem = self._wait_bringup_ready(b_proc, mode, gen)
                with self.lock:
                    if self._stack_generation != gen:
                        return
                if problem is None:
                    break
                self.get_logger().error(f"Bringup {mode.upper()} gagal ({attempt}/2): {problem}")
                self._terminate_proc_group(b_proc, "robot_bringup", self.get_logger())
                time.sleep(1.0)
            else:
                raise RuntimeError(problem)

            self.get_logger().info(f"Menjalankan Nav2: {' '.join(nav2_cmd)}")
            n_proc = subprocess.Popen(nav2_cmd, start_new_session=True)
            with self.lock:
                if self._stack_generation != gen:
                    self._terminate_proc_group(n_proc, "nav2_stack", self.get_logger())
                    return
                self._nav2_proc = n_proc
                self.switching_mode = False
                self.nav_status.update({
                    "state": "IDLE",
                    "target_room": "-",
                    "distance_remaining": 0.0,
                    "message": f"{cfg['label']} aktif. Menyelaraskan initial pose Home...",
                })

            if auto_home_pose:
                self._auto_set_home_pose_worker(gen, mode)
        except Exception as exc:
            self.get_logger().error(f"Gagal meluncurkan stack mode {mode}: {exc}")
            with self.lock:
                self.switching_mode = False
                self.nav_status.update({
                    "state": "ABORTED",
                    "message": f"Gagal menjalankan {cfg['label']}: {exc}",
                })

    def publish_home_initial_pose(self):
        with self.lock:
            mode = self.active_mode
            home = dict(self.waypoints.get("Home", {}))
        if not home.get("calibrated", False):
            return False, f"Waypoint Home pada mode {mode.upper()} belum dikalibrasi."
        if self.initialpose_pub.get_subscription_count() == 0:
            return False, "Node lokalisasi belum siap menerima topik /initialpose."

        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = float(home["x"])
        msg.pose.pose.position.y = float(home["y"])
        msg.pose.pose.position.z = 0.0
        msg.pose.pose.orientation.z = float(home["qz"])
        msg.pose.pose.orientation.w = float(home["qw"])
        cov = [0.0] * 36
        cov[0] = 0.04
        cov[7] = 0.04
        cov[35] = 0.03
        msg.pose.covariance = cov
        self.initialpose_pub.publish(msg)
        self.get_logger().info(
            f"Initial pose Home dipublikasikan [{mode.upper()}]: x={home['x']}, y={home['y']}"
        )
        return True, f"Initial pose Home diterapkan ({home['x']}, {home['y']}) [{mode.upper()}]."

    def _auto_set_home_pose_worker(self, generation, mode):
        deadline = time.monotonic() + 25.0
        while rclpy.ok() and time.monotonic() < deadline:
            with self.lock:
                if self._stack_generation != generation or self.active_mode != mode:
                    return
            has_sub = self.initialpose_pub.get_subscription_count() > 0
            has_odom = self.tf_buffer.can_transform("odom", "base_footprint", rclpy.time.Time())
            if has_sub and has_odom:
                time.sleep(1.2)
                ok, msg = self.publish_home_initial_pose()
                if ok:
                    time.sleep(0.5)
                    self.publish_home_initial_pose()
                    with self.lock:
                        if self.nav_status["state"] == "IDLE":
                            self.nav_status["message"] = f"{MODE_CONFIGS[mode]['label']} siap — {msg}"
                return
            time.sleep(0.5)
        with self.lock:
            if self._stack_generation == generation and self.nav_status["state"] == "IDLE":
                self.nav_status["message"] = "Pose Home belum terpasang. Tekan Set Initial Pose (Home)."

    def get_jetson_health(self):
        now = time.monotonic()
        with self.lock:
            if now - self._health_cache[0] < 5.0:
                return dict(self._health_cache[1])
        values = {"ram": "-", "temp": "-", "ips": [ip for ip in _detect_local_ipv4s() if ip != "127.0.0.1"]}
        try:
            with open("/proc/meminfo", "r", encoding="utf-8") as stream:
                mem = {
                    line.split(":")[0]: int(line.split(":")[1].strip().split()[0])
                    for line in stream
                    if ":" in line
                }
            total = mem.get("MemTotal", 0) / 1024.0
            available = mem.get("MemAvailable", 0) / 1024.0
            values["ram"] = f"{total - available:.0f} / {total:.0f} MB"
        except (OSError, ValueError, IndexError):
            pass
        try:
            with open("/sys/devices/virtual/thermal/thermal_zone0/temp", "r", encoding="utf-8") as stream:
                values["temp"] = f"{int(stream.read().strip()) / 1000.0:.1f} °C"
        except (OSError, ValueError):
            pass
        with self.lock:
            self._health_cache = (now, values)
        return dict(values)

    def get_current_pose(self):
        ref_frame = "odom" if self.active_mode == "vision" else "map"
        child_frame = "base_footprint" if self.active_mode == "vision" else "base_link"
        try:
            transform = self.tf_buffer.lookup_transform(ref_frame, child_frame, rclpy.time.Time())
            t = transform.transform.translation
            r = transform.transform.rotation
            yaw = math.degrees(math.atan2(2 * (r.w * r.z + r.x * r.y),
                                          1 - 2 * (r.y * r.y + r.z * r.z)))
            with self.lock:
                covariance = self.amcl_xy_cov
            return {
                "valid": True, "x": round(t.x, 3), "y": round(t.y, 3),
                "qz": round(r.z, 5), "qw": round(r.w, 5),
                "yaw_deg": round(yaw, 1), "cov": covariance,
            }
        except Exception as exc:
            return {"valid": False, "error": str(exc)}

    def get_client_snapshot(self, username="operator"):
        with self.lock:
            rooms = {
                room_id: {
                    "label": info.get("label", room_id),
                    "calibrated": bool(info.get("calibrated", False)),
                }
                for room_id, info in self.waypoints.items()
            }
            return {
                "user": username,
                "mode": self.active_mode,
                "mode_label": MODE_CONFIGS[self.active_mode]["label"],
                "switching_mode": self.switching_mode,
                "rooms": rooms,
                "status": dict(self.nav_status),
                "client_locked": self.client_locked,
                "vision": dict(self.vision_stats),
            }

    def get_admin_snapshot(self, username="admin"):
        with self.lock:
            rooms = json.loads(json.dumps(self.waypoints))
            status = dict(self.nav_status)
            locked = self.client_locked
            mode = self.active_mode
            switching = self.switching_mode
            scenario = json.loads(json.dumps(self.scenario_status))
            vision_eval = self._vision_eval_snapshot_locked()
        return {
            "user": username,
            "hostname": f"{socket.gethostname()}.local",
            "mode": mode,
            "mode_label": MODE_CONFIGS[mode]["label"],
            "available_modes": {k: v["label"] for k, v in MODE_CONFIGS.items()},
            "switching_mode": switching,
            "pose": self.get_current_pose(),
            "health": self.get_jetson_health(),
            "rooms": rooms,
            "status": status,
            "client_locked": locked,
            "vision": dict(self.vision_stats),
            "vision_tuning": dict(self.vision_tuning),
            "scenario": scenario,
            "scenario_defs": {k: v["label"] for k, v in SCENARIO_DEFS.items()},
            "vision_eval": vision_eval,
        }

    def _vision_eval_running_locked(self):
        return (
            self._vision_eval_proc is not None
            and self._vision_eval_proc.poll() is None
        )

    def _vision_eval_snapshot_locked(self):
        proc = self._vision_eval_proc
        active = self._vision_eval_running_locked()
        now = time.monotonic()
        if proc is not None and not active and self._vision_eval_last_exit_code is None:
            self._vision_eval_last_exit_code = proc.poll()
            self._vision_eval_finished_at = now
            if self._vision_eval_last_exit_code:
                self._vision_eval_last_error = (
                    "vision_eval_logger keluar dengan kode {}.".format(
                        self._vision_eval_last_exit_code
                    )
                )
        elapsed = 0.0
        if self._vision_eval_started_at is not None:
            end = now if active else (self._vision_eval_finished_at or now)
            elapsed = max(0.0, end - self._vision_eval_started_at)
        return {
            "active": active,
            "test": self._vision_eval_test or "-",
            "trial": self._vision_eval_trial or "-",
            "pid": proc.pid if proc is not None else None,
            "elapsed_s": round(elapsed, 1),
            "out_dir": self._vision_eval_out_dir,
            "last_line": self._vision_eval_last_line,
            "last_exit_code": self._vision_eval_last_exit_code,
            "last_error": self._vision_eval_last_error,
        }

    def _read_vision_eval_output(self, proc):
        if proc.stdout is None:
            return
        try:
            for raw_line in proc.stdout:
                line = raw_line.rstrip()
                if not line:
                    continue
                with self.lock:
                    if self._vision_eval_proc is not proc:
                        continue
                    self._vision_eval_last_line = line[-500:]
                    if line.startswith("Output:"):
                        self._vision_eval_out_dir = line.partition(":")[2].strip()
        except OSError as exc:
            with self.lock:
                if self._vision_eval_proc is proc:
                    self._vision_eval_last_error = (
                        "Gagal membaca output logger: {}".format(exc)
                    )
        finally:
            for stream in (proc.stdin, proc.stdout):
                if stream is not None and not stream.closed:
                    try:
                        stream.close()
                    except OSError:
                        pass
            with self.lock:
                if self._vision_eval_proc is proc:
                    self._vision_eval_snapshot_locked()

    def start_vision_eval_logger(self, payload):
        try:
            command = build_vision_eval_command(payload)
        except ValueError as exc:
            return False, str(exc)

        with self.lock:
            if self.active_mode != "vision":
                return False, "Logger evaluasi hanya dapat dijalankan pada Mode Vision."
            if self.switching_mode:
                return False, "Tunggu sampai proses pergantian mode selesai."
            if self.scenario_active:
                return False, "Hentikan skenario S1-S5 sebelum memulai logger."
            if self._vision_eval_running_locked():
                return False, "Logger evaluasi Vision sudah berjalan."

            self._vision_eval_test = payload["test"]
            self._vision_eval_trial = payload["trial"]
            self._vision_eval_started_at = None
            self._vision_eval_finished_at = None
            self._vision_eval_out_dir = os.path.join(
                os.path.expanduser("~"),
                "ramabot_experiments",
                "sesi_{}".format(time.strftime("%Y%m%d")),
                "vision_eval",
            )
            self._vision_eval_last_line = ""
            self._vision_eval_last_exit_code = None
            self._vision_eval_last_error = ""
            popen_options = {
                "stdin": subprocess.PIPE,
                "stdout": subprocess.PIPE,
                "stderr": subprocess.STDOUT,
                "text": True,
                "bufsize": 1,
                "env": os.environ.copy(),
            }
            popen_options["env"]["PYTHONUNBUFFERED"] = "1"
            if os.name == "nt":
                popen_options["creationflags"] = subprocess.CREATE_NEW_PROCESS_GROUP
            else:
                popen_options["start_new_session"] = True
            try:
                proc = subprocess.Popen(command, **popen_options)
            except OSError as exc:
                self._vision_eval_last_exit_code = None
                self._vision_eval_last_error = str(exc)
                return False, "Gagal menjalankan vision_eval_logger: {}".format(exc)

            self._vision_eval_proc = proc
            self._vision_eval_started_at = time.monotonic()
            threading.Thread(
                target=self._read_vision_eval_output,
                args=(proc,),
                name="vision-eval-output",
                daemon=True,
            ).start()
        return True, "Perekaman {} dimulai.".format(payload["test"].upper())

    def send_vision_eval_event(self, key):
        if not isinstance(key, str) or key.lower() not in {"o", "e", "s", "r"}:
            return False, "Event harus o, e, s, atau r."
        with self.lock:
            proc = self._vision_eval_proc
            if not self._vision_eval_running_locked():
                return False, "Tidak ada logger evaluasi yang berjalan."
            if self._vision_eval_test != "uji2":
                return False, "Penanda event hanya tersedia saat Uji 2 aktif."
            if proc.stdin is None or proc.stdin.closed:
                return False, "Saluran event logger sudah ditutup."
            try:
                proc.stdin.write(key.lower())
                proc.stdin.flush()
            except (OSError, ValueError) as exc:
                self._vision_eval_last_error = (
                    "Gagal mengirim event Uji 2: {}".format(exc)
                )
                return False, self._vision_eval_last_error
        return True, "Penanda {} dikirim.".format(key.upper())

    def stop_vision_eval_logger(self):
        with self.lock:
            proc = self._vision_eval_proc
            if proc is None or proc.poll() is not None:
                self._vision_eval_snapshot_locked()
                return False, "Tidak ada logger evaluasi yang berjalan."
            if proc.stdin is not None and not proc.stdin.closed:
                try:
                    proc.stdin.close()
                except OSError:
                    pass

        try:
            if os.name == "posix":
                os.killpg(proc.pid, signal.SIGINT)
            else:
                proc.send_signal(signal.SIGINT)
        except ProcessLookupError:
            pass
        except OSError as exc:
            with self.lock:
                self._vision_eval_last_error = (
                    "Gagal mengirim SIGINT ke logger: {}".format(exc)
                )
        try:
            proc.wait(timeout=10.0)
        except subprocess.TimeoutExpired:
            try:
                if os.name == "posix":
                    os.killpg(proc.pid, signal.SIGTERM)
                else:
                    proc.send_signal(signal.SIGTERM)
            except ProcessLookupError:
                pass
            except OSError as exc:
                with self.lock:
                    self._vision_eval_last_error = (
                        "Gagal mengirim SIGTERM ke logger: {}".format(exc)
                    )
                return False, self._vision_eval_last_error
            try:
                proc.wait(timeout=3.0)
            except subprocess.TimeoutExpired as exc:
                with self.lock:
                    self._vision_eval_last_error = (
                        "Logger tidak berhenti setelah SIGINT/SIGTERM: {}".format(exc)
                    )
                return False, self._vision_eval_last_error

        with self.lock:
            self._vision_eval_snapshot_locked()
        return True, "Logger dihentikan; data dan ringkasan sudah disimpan."

    def set_client_lock(self, locked):
        with self.lock:
            self.client_locked = bool(locked)
        self.get_logger().warning(f"Panel operator {'dikunci' if locked else 'dibuka'}.")
        return True, f"Akses operator {'dikunci (Mode Pengujian)' if locked else 'dibuka (Operasional Normal)'}."

    def record_room_waypoint(self, room_id, label):
        if not isinstance(room_id, str) or not ROOM_ID_RE.fullmatch(room_id):
            return False, "ID waypoint tidak valid."
        label = (label or room_id).strip()
        if not label or len(label) > 80:
            return False, "Label wajib diisi dan maksimal 80 karakter."
        pose = self.get_current_pose()
        if not pose["valid"]:
            return False, f"TF map->base_link belum tersedia: {pose['error']}"
        with self.lock:
            updated = json.loads(json.dumps(self.waypoints))
            updated.setdefault(room_id, {"label": label})
            updated[room_id].update({
                "label": label, "x": pose["x"], "y": pose["y"],
                "qz": pose["qz"], "qw": pose["qw"], "calibrated": True,
            })
            self._save_waypoints_to_disk(updated)
            self.waypoints = updated
            mode_tag = self.active_mode.upper()
        self.get_logger().info(f"Waypoint {room_id} dikalibrasi [{mode_tag}].")
        return True, f"Waypoint {label} ({mode_tag}) disimpan ({pose['x']}, {pose['y']})."

    def start_auto_localize(self, go_home=True):
        with self.lock:
            if self.active_mode != "2d":
                return False, "Reinitialize AMCL hanya tersedia pada Mode 2D LiDAR."
            if self.switching_mode or self.localizing_active or self.goal_pending or self.active_goal_handle \
                    or self.scenario_active:
                return False, "Hentikan proses navigasi aktif sebelum lokalisasi."
            if go_home and not self.waypoints.get("Home", {}).get("calibrated", False):
                return False, "Waypoint Home belum dikalibrasi."
        if not self.global_loc_client.wait_for_service(timeout_sec=2.0):
            return False, "Layanan AMCL /reinitialize_global_localization belum aktif."
        self.global_loc_client.call_async(Empty.Request())
        with self.lock:
            self.localizing_active = True
            self.amcl_xy_cov = 999.0
            self.nav_status.update({
                "state": "LOCALIZING",
                "target_room": "Home" if go_home else "Self-Pose",
                "distance_remaining": 0.0,
                "message": "AMCL sedang menyebar ulang partikel; pantau konvergensi kovariansi.",
            })
        threading.Thread(target=self._monitor_localization, args=(go_home,), daemon=True).start()
        return True, "Permintaan lokalisasi AMCL dikirim. Pastikan robot dalam pengawasan."

    def _publish_zero_vel(self):
        stop_msg = Twist()
        for _ in range(4):
            self.cmd_vel_pub.publish(stop_msg)
            time.sleep(0.05)

    def _monitor_localization(self, go_home):
        deadline = time.monotonic() + 35.0
        stable_ticks = 0
        rot_msg = Twist()
        rot_msg.angular.z = 0.35
        try:
            time.sleep(0.6)
            while rclpy.ok() and time.monotonic() < deadline:
                with self.lock:
                    if not self.localizing_active:
                        return
                    covariance = self.amcl_xy_cov
                if covariance < 0.08:
                    stable_ticks += 1
                    self.cmd_vel_pub.publish(Twist())
                else:
                    stable_ticks = 0
                    self.cmd_vel_pub.publish(rot_msg)
                if stable_ticks >= 15:
                    break
                time.sleep(0.1)
        finally:
            self._publish_zero_vel()

        with self.lock:
            was_active = self.localizing_active
            self.localizing_active = False
            covariance = self.amcl_xy_cov

        if not was_active:
            return

        if stable_ticks >= 15:
            if go_home:
                ok, msg = self.navigate_to_room("Home", source="ADMIN")
                if not ok:
                    with self.lock:
                        self.nav_status.update({"state": "IDLE", "message": msg})
            else:
                with self.lock:
                    self.nav_status.update({
                        "state": "IDLE",
                        "target_room": "-",
                        "message": f"Lokalisasi konvergen (kovariansi = {covariance} m²).",
                    })
        else:
            with self.lock:
                self.nav_status.update({
                    "state": "ABORTED",
                    "target_room": "-",
                    "message": f"Lokalisasi belum konvergen dalam 35 dtk (kovariansi = {covariance} m²).",
                })

    def navigate_to_room(self, room_id, source="ADMIN"):
        if not isinstance(room_id, str) or not ROOM_ID_RE.fullmatch(room_id):
            return False, "ID tujuan tidak valid."
        problem = None if self.switching_mode else self._stack_problem()
        if problem:
            return False, problem
        with self.lock:
            if self.switching_mode:
                return False, "Sistem sedang beralih mode sensor, tunggu beberapa detik."
            if source == "CLIENT" and self.client_locked:
                return False, "Panel operator sedang dikunci oleh Administrator."
            if self.localizing_active or self.goal_pending or self.active_goal_handle or self.scenario_active:
                return False, "Robot sedang menjalankan tugas aktif."
            room = self.waypoints.get(room_id)
            if not room:
                return False, "Tujuan tidak ditemukan."
            if not room.get("calibrated", False):
                return False, f"{room.get('label', room_id)} ({self.active_mode.upper()}) belum dikalibrasi."
            room = dict(room)
            self.goal_pending = True
        if not self.nav_client.wait_for_server(timeout_sec=2.0):
            with self.lock:
                self.goal_pending = False
            return False, "Sistem navigasi Nav2 belum aktif."
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(room["x"])
        goal.pose.pose.position.y = float(room["y"])
        goal.pose.pose.orientation.z = float(room["qz"])
        goal.pose.pose.orientation.w = float(room["qw"])
        with self.lock:
            self.nav_status.update({
                "state": "SENDING", "target_room": room.get("label", room_id),
                "distance_remaining": 0.0,
                "message": f"Mengirim tujuan {room.get('label', room_id)} ke Nav2...",
            })
        future = self.nav_client.send_goal_async(goal, feedback_callback=self._feedback_cb)
        future.add_done_callback(lambda result: self._goal_response_cb(result, room.get("label", room_id)))
        return True, f"Perintah navigasi menuju {room.get('label', room_id)} dikirim."

    def _goal_response_cb(self, future, label):
        try:
            handle = future.result()
        except Exception as exc:
            with self.lock:
                self.goal_pending = False
                self.nav_status.update({"state": "ABORTED", "message": f"Gagal mengirim goal: {exc}"})
            self.get_logger().error(f"Nav2 goal response error: {exc}")
            return
        with self.lock:
            self.goal_pending = False
            if not handle.accepted:
                self.nav_status.update({"state": "REJECTED", "message": f"Nav2 menolak tujuan {label}."})
                return
            self.active_goal_handle = handle
            self.nav_status.update({"state": "NAVIGATING", "message": f"Robot sedang bergerak menuju {label}."})
        handle.get_result_async().add_done_callback(lambda result: self._result_cb(result, label))

    def _feedback_cb(self, message):
        with self.lock:
            self.nav_status["distance_remaining"] = round(
                float(message.feedback.distance_remaining), 2
            )

    def _result_cb(self, future, label):
        try:
            status = future.result().status
        except Exception as exc:
            self.get_logger().error(f"Nav2 result error: {exc}")
            status = GoalStatus.STATUS_ABORTED
        with self.lock:
            self.active_goal_handle = None
            if status == GoalStatus.STATUS_SUCCEEDED:
                state, message = "ARRIVED", f"Robot telah tiba di {label}."
            elif status == GoalStatus.STATUS_CANCELED:
                state, message = "CANCELED", f"Perjalanan ke {label} dibatalkan."
            else:
                state, message = "ABORTED", f"Perjalanan ke {label} terhenti."
            self.nav_status.update({"state": state, "message": message, "distance_remaining": 0.0})

    def cancel_navigation(self, source="ADMIN"):
        with self.lock:
            if source == "CLIENT" and self.client_locked:
                return False, "Panel operator sedang dikunci oleh Administrator."
            scenario_running = self.scenario_active
        if scenario_running:
            return self.stop_scenario()
        with self.lock:
            is_vision = (self.active_mode == "vision")
            was_localizing = self.localizing_active
            self.localizing_active = False
            handle = self.active_goal_handle
        if is_vision:
            ok, msg = self.execute_vision_action("pause_follow", source=source)
            self._publish_zero_vel()
            return True, (msg if ok else "Perintah berhenti darurat dikirim ke roda.")
        if handle:
            handle.cancel_goal_async()
            return True, "Perintah berhenti dikirim ke Nav2."
        if was_localizing:
            with self.lock:
                self.nav_status.update({"state": "CANCELED", "message": "Lokalisasi dihentikan."})
            return True, "Lokalisasi dihentikan."
        return False, "Tidak ada pergerakan aktif."

    # ------------------------------------------------------------------
    # Skenario uji otomatis S1-S5 (tombol demonstrasi / rerun eksperimen)
    # ------------------------------------------------------------------
    def _set_scenario(self, **kw):
        with self.lock:
            self.scenario_status.update(kw)

    def start_scenario(self, code, reps=1, record_bag=False):
        code = str(code).upper().strip()
        if code not in SCENARIO_DEFS:
            return False, "Kode skenario harus S1, S2, S3, S4, atau S5."
        try:
            reps = int(reps)
        except (TypeError, ValueError):
            return False, "Jumlah replikasi tidak valid."
        if not 1 <= reps <= 10:
            return False, "Jumlah replikasi harus 1-10."
        problem = None if self.switching_mode else self._stack_problem()
        if problem:
            return False, problem
        spec = SCENARIO_DEFS[code]
        with self.lock:
            mode = self.active_mode
            if mode not in SENSOR_TAGS:
                return False, "Skenario S1-S5 hanya untuk Mode 2D atau Mode 4D LiDAR."
            if self.switching_mode:
                return False, "Sistem sedang beralih mode sensor, tunggu beberapa detik."
            if self.scenario_active or self.localizing_active or self.goal_pending or self.active_goal_handle:
                return False, "Robot sedang menjalankan tugas aktif."
            if self._vision_eval_running_locked():
                return False, "Hentikan logger evaluasi Vision sebelum menjalankan skenario."
            needed = [spec["start"]] + [target for _, target in spec["legs"]]
            for room_id in needed:
                if not self.waypoints.get(room_id, {}).get("calibrated", False):
                    return False, f"Waypoint {room_id} ({mode.upper()}) belum dikalibrasi."
            self.scenario_active = True
            self._scenario_cancel.clear()
            session_dir = os.path.join(EXPERIMENT_ROOT, f"sesi_{time.strftime('%Y%m%d')}")
            self.scenario_status = {
                "active": True, "code": code, "rep": 0, "reps": reps, "leg": "-",
                "phase": "Menyiapkan sesi...", "session_dir": session_dir,
                "results": list(self.scenario_status.get("results", []))[-15:],
            }
        threading.Thread(
            target=self._scenario_worker,
            args=(code, reps, bool(record_bag), mode, session_dir),
            daemon=True,
        ).start()
        return True, f"Skenario {code} ({mode.upper()}, {reps}x) dimulai. Data: {session_dir}"

    def _snapshot_session_config(self, session_dir, mode):
        snap_dir = os.path.join(session_dir, "config_snapshot")
        try:
            os.makedirs(snap_dir, exist_ok=True)
            from ament_index_python.packages import get_package_share_directory
            cfg_dir = os.path.join(get_package_share_directory("rama_navigation"), "config")
            for name in ("nav2_params.yaml", "nav2_params_3d.yaml"):
                src = os.path.join(cfg_dir, name)
                if os.path.isfile(src):
                    shutil.copy2(src, os.path.join(snap_dir, name))
            wp_src = MODE_CONFIGS[mode]["waypoint_file"]
            if os.path.isfile(wp_src):
                shutil.copy2(wp_src, os.path.join(snap_dir, os.path.basename(wp_src)))
            commit = "-"
            try:
                commit = subprocess.check_output(
                    ["git", "-C", os.path.expanduser("~/rama_nav_ws/src/rama_navigation"),
                     "rev-parse", "--short", "HEAD"], text=True, timeout=3.0,
                ).strip()
            except Exception:
                pass
            with open(os.path.join(snap_dir, "git_commit.txt"), "w", encoding="utf-8") as f:
                f.write(f"{commit}\n{time.strftime('%Y-%m-%d %H:%M:%S')}\n")
        except Exception as exc:
            self.get_logger().warning(f"Snapshot konfigurasi sesi gagal: {exc}")

    def _distance_to_room(self, room_id):
        pose = self.get_current_pose()
        with self.lock:
            room = self.waypoints.get(room_id, {})
        if not pose.get("valid") or "x" not in room:
            return 999.0
        return math.hypot(float(room["x"]) - pose["x"], float(room["y"]) - pose["y"])

    def _nav_goal_blocking(self, room_id):
        """Kirim goal Nav2 (tidak dicatat sebagai trial) dan tunggu hasilnya."""
        with self.lock:
            room = dict(self.waypoints.get(room_id) or {})
        if not room.get("calibrated", False):
            return "INVALID"
        if not self.nav_client.wait_for_server(timeout_sec=5.0):
            return "NO_SERVER"
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(room["x"])
        goal.pose.pose.position.y = float(room["y"])
        goal.pose.pose.orientation.z = float(room["qz"])
        goal.pose.pose.orientation.w = float(room["qw"])
        done = threading.Event()
        box = {"status": "CANCELED"}
        names = {
            GoalStatus.STATUS_SUCCEEDED: "SUCCEEDED",
            GoalStatus.STATUS_ABORTED: "ABORTED",
            GoalStatus.STATUS_CANCELED: "CANCELED",
        }

        def on_result(res_future):
            try:
                box["status"] = names.get(res_future.result().status, "ABORTED")
            except Exception:
                box["status"] = "ABORTED"
            done.set()

        def on_response(fut):
            try:
                handle = fut.result()
            except Exception:
                box["status"] = "ERROR"
                done.set()
                return
            if not handle.accepted:
                box["status"] = "REJECTED"
                done.set()
                return
            with self.lock:
                self._scenario_goal_handle = handle
            handle.get_result_async().add_done_callback(on_result)

        self.nav_client.send_goal_async(goal, feedback_callback=self._feedback_cb).add_done_callback(on_response)
        while not done.wait(0.2):
            if self._scenario_cancel.is_set():
                with self.lock:
                    handle = self._scenario_goal_handle
                if handle:
                    handle.cancel_goal_async()
                done.wait(5.0)
                break
        with self.lock:
            self._scenario_goal_handle = None
        return box["status"]

    def _run_logger_leg(self, sensor, leg_code, trial, target, record_bag, session_dir, waypoint_file):
        cmd = [
            "ros2", "run", "rama_navigation", "run_experiment_logger.py",
            "--sensor", sensor, "--scenario", leg_code, "--trial", str(trial),
            "--target", target, "--out-dir", session_dir, "--waypoints", waypoint_file,
        ]
        if not record_bag:
            cmd.append("--no-bag")
        env = dict(os.environ, PYTHONUNBUFFERED="1")
        proc = subprocess.Popen(
            cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
            bufsize=1, start_new_session=True, env=env,
        )
        with self.lock:
            self._scenario_proc = proc
        result = None
        try:
            for line in proc.stdout:
                line = line.strip()
                if line.startswith("RESULT_JSON "):
                    try:
                        result = json.loads(line[len("RESULT_JSON "):])
                    except json.JSONDecodeError:
                        pass
                elif "[MULAI]" in line or "PERINGATAN" in line:
                    self.get_logger().info(f"[SKENARIO] {line[-160:]}")
            proc.wait(timeout=10.0)
        except Exception as exc:
            self.get_logger().warning(f"Logger skenario berhenti: {exc}")
        finally:
            with self.lock:
                self._scenario_proc = None
        return result

    def _scenario_worker(self, code, reps, record_bag, mode, session_dir):
        spec = SCENARIO_DEFS[code]
        sensor = SENSOR_TAGS[mode]
        waypoint_file = MODE_CONFIGS[mode]["waypoint_file"]
        final_state, final_msg = "ARRIVED", f"Skenario {code} selesai ({reps}x)."
        try:
            self._snapshot_session_config(session_dir, mode)
            for rep in range(1, reps + 1):
                if self._scenario_cancel.is_set():
                    break
                # 1. Pastikan robot berada di titik awal skenario (tidak dicatat sebagai trial)
                if self._distance_to_room(spec["start"]) > SCENARIO_START_TOL_M:
                    self._set_scenario(rep=rep, leg="-", phase=f"Menuju titik awal {spec['start']}...")
                    with self.lock:
                        self.nav_status.update({
                            "state": "NAVIGATING", "target_room": spec["start"],
                            "message": f"[{code}] Menuju titik awal {spec['start']} (tidak direkam).",
                        })
                    status = self._nav_goal_blocking(spec["start"])
                    if status != "SUCCEEDED":
                        final_state, final_msg = "ABORTED", f"[{code}] Gagal mencapai titik awal ({status})."
                        break
                self._set_scenario(rep=rep, phase="Stabilisasi lokalisasi 3 detik...")
                if self._scenario_cancel.wait(3.0):
                    break
                # 2. Jalankan seluruh segmen skenario dengan logger eksperimen resmi
                for idx, (leg_code, target) in enumerate(spec["legs"], start=1):
                    if self._scenario_cancel.is_set():
                        break
                    leg_txt = f"{leg_code} → {target} ({idx}/{len(spec['legs'])})"
                    self._set_scenario(rep=rep, leg=leg_txt, phase=f"Replikasi {rep}/{reps}: {leg_txt}")
                    with self.lock:
                        self.nav_status.update({
                            "state": "NAVIGATING", "target_room": target, "distance_remaining": 0.0,
                            "message": f"[{code} {rep}/{reps}] Segmen {leg_txt} sedang direkam.",
                        })
                    res = self._run_logger_leg(sensor, leg_code, rep, target, record_bag, session_dir, waypoint_file)
                    if res is None:
                        if not self._scenario_cancel.is_set():
                            final_state, final_msg = "ABORTED", f"[{code}] Logger segmen {leg_code} gagal (cek log)."
                        break
                    with self.lock:
                        self.scenario_status["results"] = (self.scenario_status["results"] + [res])[-15:]
                    if res.get("status") != "SUCCEEDED":
                        final_state, final_msg = "ABORTED", f"[{code} {rep}/{reps}] Segmen {leg_code} {res.get('status')}."
                        break
                    if idx < len(spec["legs"]) and self._scenario_cancel.wait(2.0):
                        break
                if final_state != "ARRIVED" or self._scenario_cancel.is_set():
                    break
            if self._scenario_cancel.is_set():
                final_state, final_msg = "CANCELED", f"Skenario {code} dihentikan operator."
        except Exception as exc:
            final_state, final_msg = "ABORTED", f"Skenario {code} error: {exc}"
            self.get_logger().error(final_msg)
        finally:
            self._publish_zero_vel()
            with self.lock:
                self.scenario_active = False
                self.scenario_status.update({"active": False, "phase": final_msg, "leg": "-"})
                self.nav_status.update({"state": final_state, "message": final_msg, "distance_remaining": 0.0})

    def stop_scenario(self):
        with self.lock:
            if not self.scenario_active:
                return False, "Tidak ada skenario yang berjalan."
            proc = self._scenario_proc
            handle = self._scenario_goal_handle
        self._scenario_cancel.set()
        if proc and proc.poll() is None:
            try:
                os.killpg(proc.pid, signal.SIGINT)
            except Exception:
                pass
        if handle:
            handle.cancel_goal_async()
        if self.nav_cancel_all_cli.wait_for_service(timeout_sec=1.0):
            self.nav_cancel_all_cli.call_async(CancelGoal.Request())
        self._publish_zero_vel()

        def force_kill(p):
            time.sleep(4.0)
            if p and p.poll() is None:
                try:
                    os.killpg(p.pid, signal.SIGTERM)
                except Exception:
                    pass

        threading.Thread(target=force_kill, args=(proc,), daemon=True).start()
        return True, "Perintah henti skenario dikirim (goal Nav2 dibatalkan, roda dihentikan)."

    def shutdown_jetson(self):
        self.stop_vision_eval_logger()
        self.cancel_navigation(source="ADMIN")
        self.stop_navigation_stack()
        with self.lock:
            self.nav_status.update({
                "state": "SHUTTING_DOWN",
                "message": "Mematikan NVIDIA Jetson Xavier NX...",
            })

        def poweroff():
            time.sleep(1.0)
            subprocess.Popen(["sudo", "/bin/systemctl", "poweroff"], close_fds=True)

        threading.Thread(target=poweroff, daemon=True).start()
        return True, "Shutdown dimulai. Tunggu LED board mati total sebelum memutus daya."


POLINES_LOGO_PNG = base64.b64decode(
    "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"
)

LOGIN_HTML = """<!doctype html>
<html lang="id">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<link rel="icon" type="image/png" href="/assets/polines-logo.png">
<title>RAMABOT 3.0 — Autentikasi Sistem</title>
<style>
  :root{--bg:#0b1120;--card:#111827;--border:#1f2937;--accent:#0284c7;--accent-hover:#0369a1;--text:#f8fafc;--muted:#94a3b8;--danger:#f87171}
  *{box-sizing:border-box}
  body{font-family:system-ui,-apple-system,Segoe UI,Roboto,sans-serif;background:radial-gradient(circle at top,#172554 0%,var(--bg) 55%);color:var(--text);margin:0;min-height:100vh;display:grid;place-items:center;padding:20px}
  main{width:100%;max-width:410px;background:var(--card);border:1px solid var(--border);border-radius:16px;padding:28px;box-shadow:0 20px 45px rgba(0,0,0,.45)}
  .brand{display:flex;align-items:center;gap:12px;margin-bottom:18px}
  .logo-img{width:52px;height:52px;object-fit:contain;flex-shrink:0;filter:drop-shadow(0 2px 6px rgba(0,0,0,.35))}
  h1{font-size:1.25rem;margin:0}
  .subtitle{font-size:.82rem;color:var(--muted);margin:2px 0 0}
  label{display:block;font-size:.82rem;font-weight:600;color:#cbd5e1;margin:14px 0 6px}
  .pw-wrap{position:relative}
  input{width:100%;padding:12px 14px;border-radius:10px;border:1px solid #334155;background:#0f172a;color:#fff;font-size:.95rem;outline:none;transition:border-color .15s}
  input:focus{border-color:#38bdf8}
  .toggle-pw{position:absolute;right:10px;top:50%;transform:translateY(-50%);background:none;border:0;color:var(--muted);font-size:.78rem;font-weight:600;cursor:pointer;padding:4px 6px}
  button[type=submit]{width:100%;margin-top:20px;padding:13px;border:0;border-radius:10px;background:var(--accent);color:#fff;font-weight:700;font-size:.95rem;cursor:pointer;transition:background .15s}
  button[type=submit]:hover{background:var(--accent-hover)}
  #error{color:var(--danger);font-size:.84rem;min-height:1.3em;margin:12px 0 0;text-align:center}
  .foot{margin-top:18px;padding-top:14px;border-top:1px solid var(--border);font-size:.76rem;color:var(--muted);text-align:center;line-height:1.4}
</style>
</head>
<body>
<main>
  <div class="brand">
    <img class="logo-img" src="/assets/polines-logo.png" alt="Politeknik Negeri Semarang">
    <div>
      <h1>RAMABOT 3.0</h1>
      <p class="subtitle">Autonomous Medical Assistant Navigation</p>
    </div>
  </div>
  <form id="login">
    <label for="username">Nama Pengguna (Operator / Admin)</label>
    <input id="username" autocomplete="username" placeholder="Masukkan username" required>
    <label for="password">Kata Sandi</label>
    <div class="pw-wrap">
      <input id="password" type="password" autocomplete="current-password" placeholder="Minimal 12 karakter" required>
      <button type="button" class="toggle-pw" id="togglePw">Tampil</button>
    </div>
    <button type="submit">Masuk ke Sistem</button>
  </form>
  <p id="error" role="status"></p>
  <div class="foot">Lantai 3 Gedung Magister Terapan Polines<br>Antarmuka kendali operasional lokal terenkripsi.</div>
</main>
<script>
const pwInput=document.getElementById('password'),toggleBtn=document.getElementById('togglePw');
toggleBtn.addEventListener('click',()=>{const show=pwInput.type==='password';pwInput.type=show?'text':'password';toggleBtn.textContent=show?'Sembunyi':'Tampil';});
document.getElementById('login').addEventListener('submit',async e=>{
  e.preventDefault();const error=document.getElementById('error');error.textContent='';
  try{
    const r=await fetch('/api/login',{method:'POST',headers:{'Content-Type':'application/json'},
      body:JSON.stringify({username:document.getElementById('username').value,password:pwInput.value})});
    const d=await r.json();if(!r.ok)throw Error(d.message||'Login gagal');
    location.href=d.role==='admin'?'/admin':'/';
  }catch(x){error.textContent=x.message;}
});
</script>
</body>
</html>"""

CLIENT_HTML = """<!doctype html>
<html lang="id">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<link rel="icon" type="image/png" href="/assets/polines-logo.png">
<title>RAMABOT 3.0 — Panel Layanan Ruangan</title>
<style>
  :root{--bg:#f8fafc;--card:#ffffff;--border:#e2e8f0;--primary:#0284c7;--primary-dark:#0369a1;--amber:#d97706;--danger:#dc2626;--ok:#059669;--text:#0f172a;--muted:#64748b}
  *{box-sizing:border-box}
  body{font-family:system-ui,-apple-system,Segoe UI,Roboto,sans-serif;background:var(--bg);color:var(--text);margin:0;padding:16px}
  main{max-width:820px;margin:auto}
  header{display:flex;justify-content:space-between;align-items:center;gap:12px;flex-wrap:wrap;background:var(--card);border:1px solid var(--border);border-radius:14px;padding:14px 18px;margin-bottom:14px;box-shadow:0 1px 3px rgba(15,23,42,.04)}
  .brand-wrap{display:flex;align-items:center;gap:12px;min-width:0;flex:1 1 240px}
  .logo-img{width:44px;height:44px;object-fit:contain;flex-shrink:0}
  .title-group{min-width:0}
  .title-group h1{font-size:1.12rem;margin:0;color:var(--primary-dark);line-height:1.25}
  .title-group small{color:var(--muted);font-size:.8rem}
  .mode-tag{display:inline-block;background:#e0f2fe;color:#0369a1;font-weight:700;font-size:.75rem;padding:2px 8px;border-radius:6px;margin-left:6px}
  .btn-out{background:#f1f5f9;color:#334155;border:1px solid #cbd5e1;padding:9px 14px;border-radius:9px;font-weight:600;cursor:pointer}
  .lock-alert{display:none;background:#fef3c7;border:1px solid #f59e0b;color:#92400e;padding:12px 16px;border-radius:12px;margin-bottom:14px;font-size:.88rem;font-weight:600}
  .status-card{background:var(--card);border:1px solid var(--border);border-radius:14px;padding:18px;margin-bottom:18px;display:flex;justify-content:space-between;align-items:center;gap:16px;flex-wrap:wrap;box-shadow:0 2px 6px rgba(15,23,42,.04)}
  .pill{display:inline-flex;align-items:center;gap:6px;padding:4px 10px;border-radius:999px;font-size:.76rem;font-weight:700;background:#e0f2fe;color:#0369a1;margin-bottom:6px}
  .pill.nav{background:#fef3c7;color:#b45309}
  .pill.arr{background:#d1fae5;color:#047857}
  .pill.err{background:#fee2e2;color:#b91c1c}
  .dot{width:8px;height:8px;border-radius:50%;background:currentColor}
  #message{margin:4px 0 8px;font-size:1rem;font-weight:600}
  .meta{font-size:.84rem;color:var(--muted)}
  .btn-stop{background:var(--danger);color:#fff;border:0;border-radius:10px;padding:13px 18px;font-weight:700;font-size:.9rem;cursor:pointer;min-width:130px}
  .btn-stop:disabled{opacity:.45;cursor:not-allowed}
  h2{font-size:.95rem;color:#334155;margin:0 0 10px 2px}
  .grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(230px,1fr));gap:12px}
  .room{background:var(--card);border:1px solid var(--border);border-radius:14px;padding:16px;display:flex;flex-direction:column;justify-content:space-between;gap:12px;box-shadow:0 1px 3px rgba(15,23,42,.03);transition:border-color .15s}
  .room:hover{border-color:#7dd3fc}
  .room.home{border-left:4px solid var(--amber)}
  .room h3{margin:0;font-size:1.05rem}
  .room p{margin:4px 0 0;font-size:.8rem;color:var(--muted)}
  .btn-go{width:100%;padding:12px;border:0;border-radius:9px;background:var(--primary);color:#fff;font-weight:700;font-size:.88rem;cursor:pointer}
  .room.home .btn-go{background:var(--amber)}
  .btn-go:disabled{background:#94a3b8;cursor:not-allowed}
  #notice{font-size:.85rem;color:var(--primary-dark);min-height:1.3em;margin-top:12px;font-weight:600}
</style>
</head>
<body>
<main>
  <header>
    <div class="brand-wrap">
      <img class="logo-img" src="/assets/polines-logo.png" alt="Politeknik Negeri Semarang">
      <div class="title-group">
        <h1>RAMABOT 3.0 — Panel Layanan Ruangan <span class="mode-tag" id="modeBadge">4D LiDAR</span></h1>
        <small>Politeknik Negeri Semarang · Antarmuka operasional pengantaran</small>
      </div>
    </div>
    <button class="btn-out" onclick="logout()">Keluar</button>
  </header>

  <div class="lock-alert" id="lockAlert">Panel Operator sedang dikunci sementara oleh Administrator untuk pengujian/pemeliharaan.</div>

  <section class="status-card">
    <div>
      <div class="pill" id="pill"><span class="dot"></span><span id="state">MEMUAT</span></div>
      <div id="message">Menghubungkan ke sistem navigasi...</div>
      <div class="meta">Tujuan Aktif: <strong id="target">-</strong> · Estimasi Sisa Jarak: <strong id="distance">0.0</strong> m</div>
    </div>
    <button class="btn-stop" id="stop" onclick="cancelMove()">Hentikan Robot</button>
  </section>

  <section id="visionClientBox" style="display:none;background:var(--card);border:1px solid var(--border);border-radius:14px;padding:16px;margin-bottom:16px">
    <h2 style="margin-bottom:10px">Pengikut Manusia (D435 Human Following)</h2>
    <div style="display:grid;grid-template-columns:repeat(auto-fit,minmax(260px,1fr));gap:14px;align-items:start">
      <div style="background:#0f172a;border-radius:10px;overflow:hidden;text-align:center;min-height:180px;display:grid;place-items:center">
        <img id="visImgClient" alt="Menunggu stream kamera D435..." style="width:100%;max-width:460px;display:block;color:#94a3b8;font-size:.82rem">
      </div>
      <div style="display:flex;flex-direction:column;gap:10px">
        <div style="font-size:.86rem;color:var(--muted);line-height:1.6" id="visClientMeta">Menunggu telemetri kamera...</div>
        <div style="display:grid;grid-template-columns:1fr 1fr;gap:8px">
          <button class="btn-go" style="background:#059669" onclick="visAct('enable_follow')">Aktifkan Ikuti</button>
          <button class="btn-go" style="background:#d97706" onclick="visAct('pause_follow')">Jeda Gerak</button>
          <button class="btn-go" onclick="visAct('lock_target')">Kunci / Ganti Target</button>
          <button class="btn-go" style="background:#475569" onclick="visAct('release_target')">Lepas Target</button>
        </div>
      </div>
    </div>
  </section>

  <h2 id="roomsHeading">Pilih Tujuan Pengantaran</h2>
  <section class="grid" id="rooms"></section>
  <p id="notice" role="status"></p>
</main>
<script>
const roomsEl=document.getElementById('rooms'),pillEl=document.getElementById('pill'),stateEl=document.getElementById('state');
const msgEl=document.getElementById('message'),targetEl=document.getElementById('target'),distEl=document.getElementById('distance');
const stopEl=document.getElementById('stop'),noticeEl=document.getElementById('notice'),lockEl=document.getElementById('lockAlert');

async function request(url,options={}){
  const r=await fetch(url,options);
  if(r.status===401){location.href='/login';throw Error('Sesi berakhir');}
  return r.json();
}

function setVisionStream(imgId, enabled){
  const img=document.getElementById(imgId);
  if(!img)return;
  if(!enabled){
    img.onerror=null;
    img.dataset.streaming='0';
    img.removeAttribute('src');
    return;
  }
  if(img.dataset.streaming==='1')return;
  img.dataset.streaming='1';
  img.onerror=()=>{
    img.dataset.streaming='0';
    if(img.offsetParent!==null)setTimeout(()=>setVisionStream(imgId,true),1000);
  };
  img.src='/api/vision/stream.mjpg';
}

async function refresh(){
  try{
    const d=await request('/api/client/state');
    const st=d.status.state;
    document.getElementById('modeBadge').textContent=d.mode_label||d.mode.toUpperCase();
    stateEl.textContent=st;
    pillEl.className='pill '+(st==='ARRIVED'?'arr':(st==='NAVIGATING'||st==='SENDING'||st==='LOCALIZING'||st==='SWITCHING')?'nav':(st==='ABORTED'||st==='REJECTED')?'err':'');
    msgEl.textContent=d.status.message;
    targetEl.textContent=d.status.target_room;
    distEl.textContent=d.status.distance_remaining;
    lockEl.style.display=d.client_locked?'block':'none';
    stopEl.disabled=d.client_locked||d.switching_mode;
    const isVis=d.mode==='vision';
    document.getElementById('visionClientBox').style.display=isVis?'block':'none';
    document.getElementById('roomsHeading').style.display=isVis?'none':'block';
    roomsEl.style.display=isVis?'none':'grid';
    setVisionStream('visImgClient',isVis);
    if(isVis){
      const v=d.vision||{};
      document.getElementById('visClientMeta').innerHTML=
        `Status Lock: <strong>${v.state||'-'}</strong> (ID #${v.target_id||0})<br>`+
        `Kerumunan: <strong>${v.crowd||0}</strong> orang · FPS: <strong>${v.fps||0}</strong><br>`+
        `Jarak Target: <strong>${v.dist!==undefined?v.dist+' m':'-'}</strong>`+
        (v.lidar_c!==undefined?`<br>2D LiDAR [m]: L <strong>${v.lidar_l??'-'}</strong> · C <strong>${v.lidar_c}</strong> · R <strong>${v.lidar_r??'-'}</strong>`:'');
    }

    if(roomsEl.children.length===0){
      for(const [id,room] of Object.entries(d.rooms)){
        const isHome=id==='Home';
        const card=document.createElement('article');
        card.className=isHome?'room home':'room';
        card.innerHTML=`<div><h3></h3><p>${isHome?'Kembalikan robot ke pangkalan awal':'Kirim robot ke depan pintu ruangan'}</p></div><button class="btn-go">${isHome?'Kembali ke Base':'Kirim ke Ruangan'}</button>`;
        card.querySelector('h3').textContent=room.label;
        const btn=card.querySelector('button');
        btn.disabled=!room.calibrated||d.client_locked||d.switching_mode;
        btn.addEventListener('click',()=>navigate(id));
        roomsEl.append(card);
      }
    }else{
      let i=0;
      for(const room of Object.values(d.rooms)){
        const c=roomsEl.children[i++];
        c.querySelector('h3').textContent=room.label;
        c.querySelector('button').disabled=!room.calibrated||d.client_locked||d.switching_mode;
      }
    }
  }catch(e){noticeEl.textContent=e.message;}
}

async function navigate(room_id){
  const d=await request('/api/client/navigate',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({room_id})});
  noticeEl.textContent=d.message;refresh();
}
async function visAct(action){
  const d=await request('/api/client/vision_action',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({action})});
  noticeEl.textContent=d.message;refresh();
}
async function cancelMove(){
  const d=await request('/api/client/cancel',{method:'POST',headers:{'Content-Type':'application/json'},body:'{}'});
  noticeEl.textContent=d.message;refresh();
}
async function logout(){
  await request('/api/logout',{method:'POST',headers:{'Content-Type':'application/json'},body:'{}'});
  location.href='/login';
}
refresh();setInterval(refresh,2000);
</script>
</body>
</html>"""

ADMIN_HTML = """<!doctype html>
<html lang="id">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<link rel="icon" type="image/png" href="/assets/polines-logo.png">
<title>RAMABOT 3.0 — Admin &amp; Telemetry Console</title>
<style>
  :root{--bg:#090d16;--panel:#111827;--card:#161f33;--border:#243049;--sky:#38bdf8;--blue:#0284c7;--green:#10b981;--amber:#f59e0b;--red:#ef4444;--text:#f8fafc;--muted:#94a3b8}
  *{box-sizing:border-box}
  body{font-family:system-ui,-apple-system,Segoe UI,Roboto,sans-serif;background:var(--bg);color:var(--text);margin:0;padding:16px;overflow-x:hidden}
  main{max-width:980px;width:100%;margin:auto;min-width:0}
  header{display:flex;justify-content:space-between;align-items:center;gap:12px;flex-wrap:wrap;background:var(--panel);border:1px solid var(--border);border-radius:14px;padding:14px 18px;margin-bottom:14px}
  .brand-wrap{display:flex;align-items:center;gap:12px;min-width:0;flex:1 1 260px}
  .logo-img{width:46px;height:46px;object-fit:contain;flex-shrink:0;filter:drop-shadow(0 2px 5px rgba(0,0,0,.35))}
  .brand-text{min-width:0}
  header h1{font-size:1.16rem;margin:0;color:var(--sky);line-height:1.25}
  header small{color:var(--muted);font-size:.78rem;display:block;overflow-wrap:anywhere}
  .mode-bar{display:flex;align-items:center;gap:8px;flex-wrap:wrap;min-width:0;max-width:100%}
  select{padding:8px 12px;border-radius:8px;border:1px solid #38bdf8;background:#0f172a;color:#f8fafc;font-weight:700;font-size:.84rem;cursor:pointer;max-width:100%;min-width:0}
  select:disabled{opacity:.5;cursor:not-allowed}
  .btn-out{background:#1e293b;color:#e2e8f0;border:1px solid #334155;padding:8px 14px;border-radius:8px;font-weight:600;cursor:pointer}
  .hud{display:grid;grid-template-columns:repeat(auto-fit,minmax(200px,1fr));gap:10px;margin-bottom:14px}
  .metric{background:var(--panel);border:1px solid var(--border);border-radius:12px;padding:12px 14px}
  .metric .k{font-size:.74rem;text-transform:uppercase;letter-spacing:.5px;color:var(--muted);margin-bottom:4px}
  .metric .v{font-family:ui-monospace,SFMono-Regular,Menlo,monospace;font-size:.95rem;font-weight:700;color:#fff}
  .panel{background:var(--panel);border:1px solid var(--border);border-radius:14px;padding:16px;margin-bottom:16px}
  .status-line{font-size:.98rem;font-weight:700;margin-bottom:6px}
  .pose-line{font-family:ui-monospace,SFMono-Regular,Menlo,monospace;font-size:.82rem;color:#cbd5e1;margin-bottom:14px}
  .actions{display:flex;gap:8px;flex-wrap:wrap}
  button{padding:9px 14px;border-radius:8px;border:0;font-weight:700;font-size:.84rem;cursor:pointer}
  button:disabled{opacity:.45;cursor:not-allowed}
  .btn-blue{background:var(--blue);color:#fff}
  .btn-teal{background:#0d9488;color:#fff}
  .btn-amber{background:var(--amber);color:#451a03}
  .btn-purple{background:#7c3aed;color:#fff}
  .btn-red{background:var(--red);color:#fff}
  .btn-dark-red{background:#7f1d1d;border:1px solid var(--red);color:#fecaca}
  .grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(270px,1fr));gap:12px}
  .card{background:var(--card);border:1px solid var(--border);border-radius:12px;padding:14px}
  .card.home{border-color:var(--amber)}
  .card h3{margin:0 0 6px;font-size:1rem}
  .coords{font-family:ui-monospace,SFMono-Regular,Menlo,monospace;font-size:.78rem;color:var(--muted);margin-bottom:10px}
  input{width:100%;padding:8px 10px;margin-bottom:8px;border-radius:7px;border:1px solid #334155;background:#0b1120;color:#fff;font-size:.86rem}
  .card-btns{display:grid;grid-template-columns:1fr 1fr;gap:8px}
  .btn-go{background:var(--green);color:#052e16}
  .btn-go:disabled{background:#334155;color:#64748b;cursor:not-allowed}
  #notice{font-size:.85rem;color:var(--sky);min-height:1.3em;margin-top:12px;font-weight:600}
  .scen-grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(148px,1fr));gap:8px;margin:10px 0}
  .btn-scen{background:#1e3a8a;color:#e0e7ff;border:1px solid #3b82f6;text-align:left;line-height:1.3}
  .btn-scen b{display:block;font-size:1rem;color:#fff}
  .scen-opts{display:flex;gap:12px;align-items:center;flex-wrap:wrap;font-size:.8rem;color:#cbd5e1}
  .scen-opts select{padding:6px 10px;font-size:.8rem}
  .scen-opts input[type=checkbox]{width:auto;margin:0 4px 0 0}
  #scenStatus{font-family:ui-monospace,SFMono-Regular,Menlo,monospace;font-size:.8rem;color:#fde68a;margin-top:10px;line-height:1.5}
  .table-wrap{width:100%;overflow-x:auto;-webkit-overflow-scrolling:touch;margin-top:10px;border:1px solid var(--border);border-radius:8px}
  .scen-table{width:100%;min-width:640px;border-collapse:collapse;font-family:ui-monospace,SFMono-Regular,Menlo,monospace;font-size:.74rem;white-space:nowrap}
  .scen-table th,.scen-table td{border-bottom:1px solid var(--border);padding:6px 8px;text-align:right}
  .scen-table th:first-child,.scen-table td:first-child{text-align:left}
  .scen-table thead th{background:#0f172a;position:sticky;top:0}
  .ok{color:#34d399}.bad{color:#f87171}
  .ve-layout{display:grid;grid-template-columns:repeat(auto-fit,minmax(280px,1fr));gap:12px}
  .ve-fields{display:grid;grid-template-columns:repeat(auto-fit,minmax(150px,1fr));gap:8px;margin:10px 0}
  .ve-fields label,.ve-label{font-size:.78rem;color:#cbd5e1}
  .ve-inline{display:flex;align-items:center;gap:8px;margin:8px 0;color:#cbd5e1;font-size:.82rem}
  .ve-inline input[type=checkbox]{width:auto;margin:0}
  .ve-status{font-family:ui-monospace,SFMono-Regular,Menlo,monospace;font-variant-numeric:tabular-nums;font-size:.8rem;line-height:1.55;color:#cbd5e1;overflow-wrap:anywhere}
  .ve-status strong{color:var(--sky)}
  .ve-actions{display:flex;gap:8px;flex-wrap:wrap;margin-top:8px}
  .ve-event-btn{background:#172554;border:1px solid #2563eb;color:#dbeafe}
  .ve-feedback{min-height:1.3em;margin-top:8px;color:var(--sky);font-size:.8rem}
  @media(max-width:640px){
    body{padding:10px}
    header{padding:12px}
    .mode-bar{width:100%}
    .mode-bar label{width:100%}
    .mode-bar select{flex:1 1 100%;width:100%}
    .hud{grid-template-columns:1fr 1fr;gap:8px}
    .metric{padding:10px}
    .metric .v{font-size:.86rem}
    .panel{padding:12px}
    .scen-grid{grid-template-columns:repeat(2,minmax(0,1fr))}
    .grid{grid-template-columns:1fr}
    .ve-layout{grid-template-columns:1fr}
  }
</style>
</head>
<body>
<main>
  <header>
    <div class="brand-wrap">
      <img class="logo-img" src="/assets/polines-logo.png" alt="Politeknik Negeri Semarang">
      <div class="brand-text">
        <h1>RAMABOT 3.0 — Admin &amp; Telemetry Console</h1>
        <small id="netInfo">Memuat informasi jaringan Jetson Xavier NX...</small>
      </div>
    </div>
    <div class="mode-bar">
      <label for="modeSelect" style="font-size:.78rem;color:#94a3b8;font-weight:700">MODE SENSOR:</label>
      <select id="modeSelect">
        <option value="4d">4D LiDAR (Unitree L1 + 3D ICP)</option>
        <option value="2d">2D LiDAR (RPLidar A2M8 + AMCL)</option>
        <option value="vision">Vision D435 (Human Following)</option>
      </select>
      <button class="btn-out" onclick="logout()">Keluar</button>
    </div>
  </header>

  <section class="hud">
    <div class="metric"><div class="k" id="hudStateLabel">Status Nav2</div><div class="v" id="hudState">IDLE</div></div>
    <div class="metric"><div class="k" id="hudLocLabel">Lokalisasi</div><div class="v" id="hudCov">-</div></div>
    <div class="metric"><div class="k">Memori Jetson</div><div class="v" id="hudRam">-</div></div>
    <div class="metric"><div class="k">Suhu Board</div><div class="v" id="hudTemp">-</div></div>
  </section>

  <section class="panel">
    <div class="status-line" id="statusMsg">Memuat status sistem...</div>
    <div class="pose-line" id="poseLine">Pose TF (map &rarr; base_link): menunggu data...</div>
    <div class="actions">
      <button class="btn-teal" id="homePoseBtn" onclick="setHomePose()">Set Initial Pose (Home)</button>
      <button class="btn-blue" id="lockBtn" onclick="toggleLock()">Kunci Panel Operator</button>
      <button class="btn-purple" id="amclBtn" onclick="localize()">Reinitialize AMCL</button>
      <button class="btn-red" onclick="cancelMove()">Hentikan Robot</button>
      <button class="btn-dark-red" onclick="shutdown()">Shutdown Jetson</button>
    </div>
  </section>

  <section class="panel" id="scenarioPanel">
    <div class="status-line" style="color:var(--amber)">Skenario Uji Otomatis S1&ndash;S5 (Mode 2D / 4D)</div>
    <div style="font-size:.78rem;color:var(--muted)">Robot otomatis menuju titik awal, lalu tiap segmen direkam oleh <code>run_experiment_logger.py</code> (metrik identik Bab 3). Data tersimpan terpisah di <code>~/ramabot_experiments/sesi_YYYYMMDD/</code> sehingga data skripsi lama tidak tertimpa. Tombol <b>Hentikan Robot</b> juga menghentikan skenario.</div>
    <div class="scen-grid" id="scenGrid"></div>
    <div class="scen-opts">
      <label>Replikasi
        <select id="scenReps">
          <option value="1">1x (Demonstrasi)</option>
          <option value="3">3x</option>
          <option value="5">5x (Protokol Skripsi)</option>
        </select>
      </label>
      <label><input type="checkbox" id="scenBag">Rekam rosbag2</label>
      <button class="btn-red" id="scenStopBtn" onclick="stopScenario()">Hentikan Skenario</button>
    </div>
    <div id="scenStatus">Siap.</div>
    <div class="table-wrap">
    <table class="scen-table">
      <thead><tr><th>Segmen</th><th>Trial</th><th>Status</th><th>Waktu (s)</th><th>Jarak (m)</th><th>v (m/s)</th><th>Jerk</th><th>e_pos (cm)</th><th>e_yaw (&deg;)</th></tr></thead>
      <tbody id="scenRows"><tr><td colspan="9" style="text-align:center;color:#64748b">Belum ada hasil pada sesi ini.</td></tr></tbody>
    </table>
    </div>
  </section>

  <section class="panel" id="visionAdminPanel" style="display:none">
    <div style="display:grid;grid-template-columns:repeat(auto-fit,minmax(300px,1fr));gap:16px;align-items:start">
      <div>
        <div class="status-line" style="color:var(--sky);margin-bottom:8px">Live HUD — D435 Crowd Tracking</div>
        <div style="background:#050811;border:1px solid var(--border);border-radius:10px;overflow:hidden;min-height:210px;display:grid;place-items:center">
          <img id="visImgAdmin" alt="Menunggu stream /human_detection/debug_image/compressed..." style="width:100%;max-width:480px;display:block;color:var(--muted);font-size:.8rem">
        </div>
        <div class="actions" style="margin-top:10px">
          <button class="btn-go" onclick="visAdminAct('enable_follow')">Aktifkan Gerak</button>
          <button class="btn-amber" onclick="visAdminAct('pause_follow')">Jeda Gerak</button>
          <button class="btn-blue" onclick="visAdminAct('lock_target')">Kunci / Ganti Target</button>
          <button class="btn-teal" onclick="visAdminAct('reset_lock')">Reset &amp; Cari Baru</button>
          <button class="btn-purple" onclick="visAdminAct('release_target')">Lepas (Standby)</button>
        </div>
      </div>
      <div>
        <div class="status-line" style="color:var(--green);margin-bottom:8px">Kalibrasi Jarak Aman (Real-Time)</div>
        <div style="font-size:.78rem;color:var(--muted);margin-bottom:10px">Diukur dari pusat <code>base_footprint</code> (bumper depan fisik berada di <code>+0.285 m</code>).</div>
        <div style="display:grid;grid-template-columns:1fr 1fr;gap:8px">
          <label style="font-size:.76rem;color:#cbd5e1">Jarak Aman Kamera (m)<input id="vpStandoff" type="number" step="0.05" min="0.80" max="2.50"></label>
          <label style="font-size:.76rem;color:#cbd5e1">Rem Darurat Manusia (m)<input id="vpEstop" type="number" step="0.05" min="0.55" max="1.80"></label>
          <label style="font-size:.76rem;color:#cbd5e1">Stop Rintangan (m)<input id="vpObsStop" type="number" step="0.05" min="0.45" max="1.50"></label>
          <label style="font-size:.76rem;color:#cbd5e1">Mulai Hindar (m)<input id="vpObsSlow" type="number" step="0.05" min="0.70" max="2.40"></label>
          <label style="font-size:.76rem;color:#cbd5e1">Kecepatan Maks (m/s)<input id="vpVmax" type="number" step="0.02" min="0.15" max="0.65"></label>
          <label style="font-size:.76rem;color:#cbd5e1">Auto-Lepas Diam (dtk)<input id="vpIdle" type="number" step="0.5" min="0" max="60"></label>
        </div>
        <button class="btn-go" style="width:100%;margin-top:6px;padding:10px" onclick="saveVisionParams()">Terapkan &amp; Simpan Jarak Aman</button>
        <div id="visAdminMeta" style="font-family:ui-monospace,monospace;font-size:.78rem;color:#cbd5e1;margin-top:10px;line-height:1.55"></div>
      </div>
    </div>
  </section>

  <section class="panel" id="visionEvalPanel">
    <div class="status-line" style="color:var(--sky)">Evaluasi Vision (Uji 1–4)</div>
    <div id="visionEvalModeHint" style="font-size:.82rem;color:var(--muted);margin:8px 0">
      Beralih ke Mode Vision untuk mengaktifkan logger evaluasi.
    </div>
    <div id="visionEvalControls" class="ve-layout" style="display:none">
      <div class="card">
        <label class="ve-label" for="visionEvalTest">Skenario uji
          <select id="visionEvalTest">
            <option value="uji1">Uji 1 — Deteksi &amp; Jarak</option>
            <option value="uji2">Uji 2 — Penguncian Target</option>
            <option value="uji3">Uji 3 — Penalaan Kendali</option>
            <option value="uji4">Uji 4 — Respons Motor/Odom</option>
          </select>
        </label>
        <div class="ve-fields">
          <label for="visionEvalTrial">ID trial
            <input id="visionEvalTrial" type="text" maxlength="64" value="uji1-01" autocomplete="off">
          </label>
        </div>
        <label class="ve-inline"><input id="visionEvalResources" type="checkbox">Catat CPU/RAM/suhu (1 Hz)</label>
        <div id="visionEvalTestFields">
          <div class="ve-fields" data-test="uji1">
            <label for="visionEvalDistance">Jarak ground truth (m)
              <input id="visionEvalDistance" type="number" min="0.01" step="0.01" value="1">
            </label>
            <label for="visionEvalPeople">Jumlah orang
              <input id="visionEvalPeople" type="number" min="1" step="1" value="1">
            </label>
            <label for="visionEvalFrames">Inferensi YOLO
              <input id="visionEvalFrames" type="number" min="1" step="1" value="100">
            </label>
          </div>
          <div class="ve-fields" data-test="uji2" hidden>
            <label for="visionEvalClothing">Kondisi pakaian
              <select id="visionEvalClothing">
                <option value="similar">Warna mirip</option>
                <option value="different">Warna berbeda</option>
              </select>
            </label>
          </div>
          <div class="ve-fields" data-test="uji3" hidden>
            <label for="visionEvalParameterSet">Set parameter
              <select id="visionEvalParameterSet">
                <option value="optimal">Optimal</option>
                <option value="conservative">Konservatif</option>
                <option value="aggressive">Agresif</option>
              </select>
            </label>
            <label for="visionEvalDref">d_ref (m), opsional
              <input id="visionEvalDref" type="number" min="0.01" step="0.01" placeholder="Gunakan parameter aktual">
            </label>
          </div>
          <div class="ve-fields" data-test="uji4" hidden>
            <label class="ve-inline"><input id="visionEvalBag" type="checkbox">Rekam rosbag2</label>
          </div>
        </div>
        <div class="ve-actions">
          <button class="btn-blue" id="visionEvalStart" onclick="startVisionEval()">Mulai Rekam</button>
          <button class="btn-red" id="visionEvalStop" onclick="stopVisionEval()" disabled>Hentikan &amp; Simpan</button>
        </div>
        <div id="visionEvalEventActions" class="ve-actions" style="display:none">
          <button class="ve-event-btn" data-event-key="o" onclick="sendVisionEvalEvent('o')">Oklusi Mulai (O)</button>
          <button class="ve-event-btn" data-event-key="e" onclick="sendVisionEvalEvent('e')">Oklusi Selesai (E)</button>
          <button class="ve-event-btn" data-event-key="s" onclick="sendVisionEvalEvent('s')">ID Switch (S)</button>
          <button class="ve-event-btn" data-event-key="r" onclick="sendVisionEvalEvent('r')">Lock Pulih (R)</button>
        </div>
        <div id="visionEvalFeedback" class="ve-feedback" role="status"></div>
      </div>
      <div class="card">
        <h3>Status Logger</h3>
        <div class="ve-status">
          Status: <strong id="visionEvalState">SIAGA</strong><br>
          Uji / Trial: <span id="visionEvalRun">- / -</span><br>
          PID: <span id="visionEvalPid">-</span> · Durasi: <span id="visionEvalElapsed">00:00</span><br>
          Folder output: <span id="visionEvalOutDir">-</span><br>
          Exit code: <span id="visionEvalExitCode">-</span>
        </div>
        <div id="visionEvalLastLine" class="ve-status" style="margin-top:8px"></div>
        <div id="visionEvalLastError" class="ve-status" style="margin-top:4px;color:#fca5a5"></div>
      </div>
    </div>
  </section>

  <section class="grid" id="rooms"></section>
  <p id="notice" role="status"></p>
</main>
<script>
const roomsEl=document.getElementById('rooms');
const modeSel=document.getElementById('modeSelect');
let locked=false,currentMode='4d';

modeSel.addEventListener('change',async ()=>{
  const target=modeSel.value;
  if(target===currentMode)return;
  if(!confirm(`Beralih ke mode ${modeSel.options[modeSel.selectedIndex].text}? Stack sensor dan Nav2 akan dimulai ulang.`)){
    modeSel.value=currentMode;return;
  }
  await post('/api/admin/switch_mode',{mode:target});
});

async function request(url,options={}){
  const r=await fetch(url,options);
  if(r.status===401){location.href='/login';throw Error('Sesi berakhir');}
  return r.json();
}
function setVisionStream(imgId, enabled){
  const img=document.getElementById(imgId);
  if(!img)return;
  if(!enabled){
    img.onerror=null;
    img.dataset.streaming='0';
    img.removeAttribute('src');
    return;
  }
  if(img.dataset.streaming==='1')return;
  img.dataset.streaming='1';
  img.onerror=()=>{
    img.dataset.streaming='0';
    if(img.offsetParent!==null)setTimeout(()=>setVisionStream(imgId,true),1000);
  };
  img.src='/api/vision/stream.mjpg';
}
async function refresh(){
  try{
    const d=await request('/api/admin/state');
    currentMode=d.mode||'4d';
    if(document.activeElement!==modeSel)modeSel.value=currentMode;
    modeSel.disabled=Boolean(d.switching_mode);

    document.getElementById('netInfo').textContent=`Host: ${d.hostname} · IP Aktif: ${(d.health.ips||[]).join(', ')||'-'}`;
    document.getElementById('hudState').textContent=`${d.status.state} (${d.status.distance_remaining} m)`;

    const amclBtn=document.getElementById('amclBtn');
    const homeBtn=document.getElementById('homePoseBtn');
    const isVis=currentMode==='vision';
    document.getElementById('hudStateLabel').textContent=isVis?'Status / Jarak Target':'Status Nav2';
    document.getElementById('visionAdminPanel').style.display=isVis?'block':'none';
    roomsEl.style.display=isVis?'none':'grid';
    setVisionStream('visImgAdmin',isVis);
    renderScenario(d,isVis);
    renderVisionEval(d);
    homeBtn.disabled=isVis||Boolean(d.switching_mode);
    if(isVis){
      const v=d.vision||{};
      document.getElementById('hudLocLabel').textContent='Persepsi D435';
      document.getElementById('hudCov').textContent=v.fps?`${v.fps} FPS (${v.infer_ms||0}ms)`:'MENUNGGU D435';
      amclBtn.disabled=true;
      document.getElementById('visAdminMeta').textContent=
        `Event: ${v.event||'-'} | Idle: ${v.idle_s||0}s | Crowd: ${v.crowd||0} | `+
        (v.lidar_c!==undefined?`LiDAR L:${v.lidar_l??'-'} C:${v.lidar_c} R:${v.lidar_r??'-'} m | `:'')+`D435 C:${v.clr_c??'-'} m`;
      const vt=d.vision_tuning||{};
      const mapInputs=[['vpStandoff','standoff_distance'],['vpEstop','emergency_stop_dist'],['vpObsStop','obs_stop_dist'],['vpObsSlow','obs_slow_dist'],['vpVmax','max_linear_vel'],['vpIdle','idle_release_timeout']];
      for(const [elId,key] of mapInputs){
        const el=document.getElementById(elId);
        if(document.activeElement!==el&&vt[key]!==undefined&&el.dataset.loaded!=='1'){
          el.value=vt[key];
          el.dataset.loaded='1';
        }
      }
    }else if(currentMode==='4d'){
      document.getElementById('hudLocLabel').textContent='Lokalisasi 4D';
      document.getElementById('hudCov').textContent=d.pose.valid?'3D ICP AKTIF':'MENUNGGU TF';
      amclBtn.disabled=true;
    }else{
      document.getElementById('hudLocLabel').textContent='Kovariansi AMCL';
      document.getElementById('hudCov').textContent=d.pose.valid?`${d.pose.cov} m² ${d.pose.cov<0.08?'(OK)':'(TINGGI)'}`:'-';
      amclBtn.disabled=Boolean(d.switching_mode);
    }

    document.getElementById('hudRam').textContent=d.health.ram;
    document.getElementById('hudTemp').textContent=d.health.temp;
    document.getElementById('statusMsg').textContent=d.status.message;
    document.getElementById('poseLine').textContent=d.pose.valid
      ?`Pose TF [${currentMode.toUpperCase()}]: x=${d.pose.x} m, y=${d.pose.y} m, yaw=${d.pose.yaw_deg}°, qz=${d.pose.qz}, qw=${d.pose.qw}`
      :'Pose TF (map -> base_link) belum tersedia.';

    locked=Boolean(d.client_locked);
    const lockBtn=document.getElementById('lockBtn');
    lockBtn.textContent=locked?'Buka Kunci Operator (Terkunci)':'Kunci Panel Operator';
    lockBtn.className=locked?'btn-amber':'btn-blue';

    if(roomsEl.children.length===0){
      for(const [id,r] of Object.entries(d.rooms)){
        const card=document.createElement('article');
        card.className=id==='Home'?'card home':'card';
        card.innerHTML=`<h3></h3><div class="coords"></div><input type="text" placeholder="Label ruangan"><div class="card-btns"><button class="btn-go">Uji Navigasi</button><button class="btn-blue">Simpan Pose</button></div>`;
        card.querySelector('h3').textContent=r.label;
        card.querySelector('.coords').textContent=r.calibrated?`x=${r.x}, y=${r.y} (qz=${r.qz}, qw=${r.qw})`:'Belum dikalibrasi';
        const inp=card.querySelector('input');inp.value=r.label;
        const [goBtn,saveBtn]=card.querySelectorAll('button');
        goBtn.disabled=!r.calibrated||Boolean(d.switching_mode);
        goBtn.addEventListener('click',()=>navigate(id));
        saveBtn.addEventListener('click',()=>saveWaypoint(id,inp.value));
        roomsEl.append(card);
      }
    }else{
      let i=0;
      for(const r of Object.values(d.rooms)){
        const c=roomsEl.children[i++];
        const inp=c.querySelector('input');
        if(document.activeElement!==inp)inp.value=r.label;
        c.querySelector('h3').textContent=r.label;
        c.querySelector('.coords').textContent=r.calibrated?`x=${r.x}, y=${r.y} (qz=${r.qz}, qw=${r.qw})`:'Belum dikalibrasi';
        c.querySelector('.btn-go').disabled=!r.calibrated||Boolean(d.switching_mode);
      }
    }
  }catch(e){document.getElementById('notice').textContent=e.message;}
}
async function post(path,body={}){
  const d=await request(path,{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body)});
  document.getElementById('notice').textContent=d.message||'';refresh();
}
function visAdminAct(action){post('/api/admin/vision_action',{action});}
function saveVisionParams(){
  for(const id of ['vpStandoff','vpEstop','vpObsStop','vpObsSlow','vpVmax','vpIdle']){document.getElementById(id).dataset.loaded='0';}
  post('/api/admin/vision_params',{
    standoff_distance:parseFloat(document.getElementById('vpStandoff').value),
    emergency_stop_dist:parseFloat(document.getElementById('vpEstop').value),
    obs_stop_dist:parseFloat(document.getElementById('vpObsStop').value),
    obs_slow_dist:parseFloat(document.getElementById('vpObsSlow').value),
    max_linear_vel:parseFloat(document.getElementById('vpVmax').value),
    idle_release_timeout:parseFloat(document.getElementById('vpIdle').value),
  });
}
function setHomePose(){post('/api/admin/set_home_pose');}
function toggleLock(){post('/api/admin/toggle_lock',{locked:!locked});}
function localize(){if(confirm('AMCL akan menyebar ulang partikel estimasi posisi. Lanjutkan?'))post('/api/admin/auto_localize',{go_home:false});}
function navigate(room_id){post('/api/admin/navigate',{room_id});}
function saveWaypoint(room_id,label){post('/api/admin/save_waypoint',{room_id,label});}
function cancelMove(){post('/api/admin/cancel');}
function renderScenario(d,isVis){
  const panel=document.getElementById('scenarioPanel');
  panel.style.display=isVis?'none':'block';
  if(isVis)return;
  const s=d.scenario||{},defs=d.scenario_defs||{};
  const grid=document.getElementById('scenGrid');
  if(grid.children.length===0){
    for(const [code,label] of Object.entries(defs)){
      const b=document.createElement('button');
      b.className='btn-scen';b.dataset.code=code;
      const parts=label.split(' \u00b7 ');
      b.innerHTML='<b></b><span></span>';
      b.querySelector('b').textContent=parts[0]||code;
      b.querySelector('span').textContent=parts[1]||'';
      b.addEventListener('click',()=>runScenario(code,label));
      grid.append(b);
    }
  }
  const busy=Boolean(s.active)||Boolean(d.switching_mode);
  for(const b of grid.children){b.disabled=busy;}
  document.getElementById('scenStopBtn').disabled=!s.active;
  document.getElementById('scenStatus').textContent=s.active
    ?`[${s.code}] ${s.phase||(`Replikasi ${s.rep}/${s.reps}`)}`
    :`${s.phase||'Siap.'}  |  Folder sesi: ${s.session_dir||'-'}`;
  const rows=document.getElementById('scenRows');
  const res=(s.results||[]).slice().reverse();
  if(res.length){
    rows.innerHTML='';
    for(const r of res){
      const tr=document.createElement('tr');
      const ok=r.status==='SUCCEEDED';
      const cells=[r.scenario,r.trial,r.status,r.travel_time_s,r.path_length_m,r.avg_linear_vel_mps,r.rms_jerk_odom_mps3,
        (Number(r.pos_error_m)*100).toFixed(1),r.yaw_err_deg];
      cells.forEach((v,i)=>{const td=document.createElement('td');td.textContent=(v===undefined?'-':v);if(i===2)td.className=ok?'ok':'bad';tr.append(td);});
      rows.append(tr);
    }
  }
}
const visionEvalTest=document.getElementById('visionEvalTest');
visionEvalTest.addEventListener('change',renderVisionEvalFields);
function renderVisionEvalFields(){
  const selected=visionEvalTest.value;
  for(const field of document.querySelectorAll('#visionEvalTestFields [data-test]')){
    field.hidden=field.dataset.test!==selected;
  }
}
function renderVisionEval(d){
  const state=d.vision_eval||{};
  const isVis=d.mode==='vision';
  const active=Boolean(state.active);
  const canEdit=isVis&&!active&&!Boolean(d.switching_mode)&&!Boolean((d.scenario||{}).active);
  document.getElementById('visionEvalModeHint').style.display=isVis?'none':'block';
  document.getElementById('visionEvalControls').style.display=isVis?'grid':'none';
  if(active&&state.test&&document.activeElement!==visionEvalTest)visionEvalTest.value=state.test;
  renderVisionEvalFields();
  for(const input of document.querySelectorAll('#visionEvalControls input,#visionEvalControls select')){
    if(input!==visionEvalTest)input.disabled=!canEdit;
  }
  visionEvalTest.disabled=!canEdit;
  document.getElementById('visionEvalStart').disabled=!canEdit;
  document.getElementById('visionEvalStop').disabled=!active;
  const eventActive=isVis&&active&&state.test==='uji2';
  document.getElementById('visionEvalEventActions').style.display=eventActive?'flex':'none';
  for(const button of document.querySelectorAll('[data-event-key]'))button.disabled=!eventActive;
  document.getElementById('visionEvalState').textContent=active?'MEREKAM':(
    state.last_exit_code===0?'SELESAI':state.last_exit_code!==null&&state.last_exit_code!==undefined?'GAGAL':'SIAGA'
  );
  document.getElementById('visionEvalRun').textContent=`${state.test||'-'} / ${state.trial||'-'}`;
  document.getElementById('visionEvalPid').textContent=state.pid??'-';
  const elapsed=Math.max(0,Number(state.elapsed_s)||0);
  document.getElementById('visionEvalElapsed').textContent=
    `${String(Math.floor(elapsed/60)).padStart(2,'0')}:${String(Math.floor(elapsed%60)).padStart(2,'0')}`;
  document.getElementById('visionEvalOutDir').textContent=state.out_dir||'-';
  document.getElementById('visionEvalExitCode').textContent=state.last_exit_code??'-';
  document.getElementById('visionEvalLastLine').textContent=state.last_line?`Log: ${state.last_line}`:'';
  document.getElementById('visionEvalLastError').textContent=state.last_error?`Error: ${state.last_error}`:'';
}
function visionEvalPayload(){
  const test=visionEvalTest.value;
  const payload={
    test,
    trial:document.getElementById('visionEvalTrial').value.trim(),
    resources:document.getElementById('visionEvalResources').checked
  };
  if(test==='uji1'){
    payload.distance=Number(document.getElementById('visionEvalDistance').value);
    payload.people=Number(document.getElementById('visionEvalPeople').value);
    payload.frames=Number(document.getElementById('visionEvalFrames').value);
  }else if(test==='uji2'){
    payload.clothing=document.getElementById('visionEvalClothing').value;
  }else if(test==='uji3'){
    payload.parameter_set=document.getElementById('visionEvalParameterSet').value;
    const dRef=document.getElementById('visionEvalDref').value.trim();
    if(dRef)payload.d_ref=Number(dRef);
  }else if(test==='uji4'){
    payload.bag=document.getElementById('visionEvalBag').checked;
  }
  return payload;
}
async function visionEvalPost(path,body){
  try{
    const d=await request(path,{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body)});
    document.getElementById('visionEvalFeedback').textContent=d.message||'';
    await refresh();
  }catch(e){
    document.getElementById('visionEvalFeedback').textContent=e.message;
  }
}
function startVisionEval(){visionEvalPost('/api/admin/vision_eval/start',visionEvalPayload());}
function stopVisionEval(){visionEvalPost('/api/admin/vision_eval/stop',{});}
function sendVisionEvalEvent(key){visionEvalPost('/api/admin/vision_eval/event',{key});}
function runScenario(code,label){
  const reps=parseInt(document.getElementById('scenReps').value,10);
  const bag=document.getElementById('scenBag').checked;
  const modeTxt=modeSel.options[modeSel.selectedIndex].text;
  if(!confirm(`Jalankan ${label} sebanyak ${reps}x pada ${modeTxt}?\nPastikan jalur aman dan E-STOP siaga.`))return;
  post('/api/admin/run_scenario',{scenario:code,reps,record_bag:bag});
}
function stopScenario(){post('/api/admin/stop_scenario');}
function shutdown(){if(confirm('Matikan daya NVIDIA Jetson Xavier NX sekarang?'))post('/api/admin/shutdown');}
async function logout(){await request('/api/logout',{method:'POST',headers:{'Content-Type':'application/json'},body:'{}'});location.href='/login';}
refresh();setInterval(refresh,2000);
</script>
</body>
</html>"""


def make_handler(ros_node, auth_mgr, secure_cookie):
    class DashboardHandler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def setup(self):
            super().setup()
            self.connection.settimeout(10.0)

        def log_message(self, fmt, *args):
            self.server.logger.info(f"{self.client_address[0]} - {fmt % args}")

        def _send(self, payload, content_type, status=200, headers=None):
            raw = payload.encode("utf-8") if isinstance(payload, str) else payload
            self.send_response(status)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(raw)))
            self.send_header("Connection", "close")
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.send_header("X-Frame-Options", "DENY")
            self.send_header("Referrer-Policy", "same-origin")
            self.send_header(
                "Content-Security-Policy",
                "default-src 'self'; script-src 'unsafe-inline'; style-src 'unsafe-inline'; "
                "img-src 'self' data: blob:; connect-src 'self'; object-src 'none'; base-uri 'none'; frame-ancestors 'none'",
            )
            if headers:
                for key, value in headers.items():
                    self.send_header(key, value)
            self.end_headers()
            self.wfile.write(raw)
            self.close_connection = True

        def _json(self, data, status=200, headers=None):
            self._send(json.dumps(data, ensure_ascii=False), "application/json; charset=utf-8", status, headers)

        def _session(self):
            return auth_mgr.session(self.headers.get("Cookie", ""))

        def _require_role(self, roles):
            session = self._session()
            if not session or session["role"] not in roles:
                self._json({"ok": False, "message": "Sesi tidak valid atau hak akses tidak mencukupi."}, 401)
                return None
            return session

        def _read_json(self):
            if self.headers.get("Content-Type", "").split(";", 1)[0].strip().lower() != "application/json":
                raise ValueError("Content-Type harus application/json.")
            length = int(self.headers.get("Content-Length", "0"))
            if length < 1 or length > MAX_REQUEST_BYTES:
                raise ValueError("Ukuran permintaan tidak valid.")
            data = json.loads(self.rfile.read(length).decode("utf-8"))
            if not isinstance(data, dict):
                raise ValueError("Body JSON harus berupa object.")
            return data

        def _check_origin(self):
            origin = self.headers.get("Origin")
            if not origin:
                return False
            parsed = urlsplit(origin)
            return parsed.scheme in ("http", "https") and parsed.netloc == self.headers.get("Host")

        def _stream_vision(self):
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.end_headers()

            last_frame_ts = 0.0
            while not self.close_connection:
                session = self._session()
                if not session or session["role"] not in {"operator", "admin"}:
                    return

                jpg, frame_ts = ros_node.wait_for_vision_jpeg(last_frame_ts)
                last_frame_ts = max(last_frame_ts, frame_ts)
                if jpg is None:
                    continue

                part = (
                    b"--frame\r\n"
                    b"Content-Type: image/jpeg\r\n"
                    + f"Content-Length: {len(jpg)}\r\n\r\n".encode("ascii")
                    + jpg
                    + b"\r\n"
                )
                try:
                    self.wfile.write(part)
                    self.wfile.flush()
                except OSError:
                    return

        def do_GET(self):
            path = urlsplit(self.path).path
            session = self._session()
            if path == "/assets/polines-logo.png":
                self._send(POLINES_LOGO_PNG, "image/png", status=200,
                           headers={"Cache-Control": "public, max-age=86400"})
            elif path == "/login":
                self._send(LOGIN_HTML, "text/html; charset=utf-8")
            elif path == "/":
                if not session:
                    self._send(LOGIN_HTML, "text/html; charset=utf-8")
                elif session["role"] == "admin":
                    self._send("", "text/plain", status=302, headers={"Location": "/admin"})
                else:
                    self._send(CLIENT_HTML, "text/html; charset=utf-8")
            elif path == "/admin":
                if not session or session["role"] != "admin":
                    self._send("", "text/plain", status=302, headers={"Location": "/login"})
                else:
                    self._send(ADMIN_HTML, "text/html; charset=utf-8")
            elif path == "/api/client/state":
                ses = self._require_role({"operator", "admin"})
                if not ses:
                    return
                self._json(ros_node.get_client_snapshot(ses["username"]))
            elif path == "/api/admin/state":
                ses = self._require_role({"admin"})
                if not ses:
                    return
                self._json(ros_node.get_admin_snapshot(ses["username"]))
            elif path == "/api/vision/frame.jpg":
                ses = self._require_role({"operator", "admin"})
                if not ses:
                    return
                jpg = ros_node.get_vision_jpeg()
                if jpg:
                    self._send(jpg, "image/jpeg", status=200)
                else:
                    self._send(b"", "text/plain", status=204)
            elif path == "/api/vision/stream.mjpg":
                ses = self._require_role({"operator", "admin"})
                if not ses:
                    return
                self._stream_vision()
            elif path in EXTENSION_GET_HANDLERS:
                if not self._require_role({"admin"}):
                    return
                code, payload = EXTENSION_GET_HANDLERS[path](ros_node, None)
                self._json(payload, code)
            else:
                self._json({"ok": False, "message": "Rute tidak ditemukan."}, 404)

        def do_POST(self):
            path = urlsplit(self.path).path
            if not self._check_origin():
                self._json({"ok": False, "message": "Origin tidak valid."}, 403)
                return
            try:
                body = self._read_json()
            except (ValueError, UnicodeDecodeError, json.JSONDecodeError) as exc:
                self._json({"ok": False, "message": str(exc)}, 400)
                return

            if path == "/api/login":
                username = str(body.get("username", ""))[:64]
                password = str(body.get("password", ""))[:256]
                ok, session, message = auth_mgr.authenticate(username, password, self.client_address[0])
                if not ok:
                    self._json({"ok": False, "message": message}, 401)
                    return
                token, role = session
                cookie = (
                    f"{SESSION_COOKIE_NAME}={token}; Path=/; HttpOnly; SameSite=Strict; "
                    f"Max-Age={SESSION_TTL_SEC}" + ("; Secure" if secure_cookie else "")
                )
                self._json({"ok": True, "role": role}, headers={"Set-Cookie": cookie})
                return

            if path == "/api/logout":
                if not self._session():
                    self._json({"ok": False, "message": "Sesi tidak valid."}, 401)
                    return
                auth_mgr.revoke(self.headers.get("Cookie", ""))
                cookie = f"{SESSION_COOKIE_NAME}=deleted; Path=/; HttpOnly; SameSite=Strict; Max-Age=0"
                if secure_cookie:
                    cookie += "; Secure"
                self._json({"ok": True}, headers={"Set-Cookie": cookie})
                return

            if path.startswith("/api/admin/"):
                if not self._require_role({"admin"}):
                    return
            elif path.startswith("/api/client/"):
                if not self._require_role({"operator", "admin"}):
                    return
            elif path in EXTENSION_POST_HANDLERS:
                if not self._require_role({"admin"}):
                    return
                code, payload = EXTENSION_POST_HANDLERS[path](ros_node, body)
                self._json(payload, code)
                return
            else:
                self._json({"ok": False, "message": "Rute tidak ditemukan."}, 404)
                return

            try:
                if path == "/api/client/navigate":
                    ok, message = ros_node.navigate_to_room(body.get("room_id", ""), source="CLIENT")
                elif path == "/api/client/cancel":
                    ok, message = ros_node.cancel_navigation(source="CLIENT")
                elif path == "/api/client/vision_action":
                    ok, message = ros_node.execute_vision_action(str(body.get("action", "")), source="CLIENT")
                elif path == "/api/admin/vision_action":
                    ok, message = ros_node.execute_vision_action(str(body.get("action", "")), source="ADMIN")
                elif path == "/api/admin/vision_params":
                    ok, message = ros_node.update_vision_safety_params(body)
                elif path == "/api/admin/vision_eval/start":
                    ok, message = ros_node.start_vision_eval_logger(body)
                elif path == "/api/admin/vision_eval/stop":
                    ok, message = ros_node.stop_vision_eval_logger()
                elif path == "/api/admin/vision_eval/event":
                    ok, message = ros_node.send_vision_eval_event(body.get("key"))
                elif path == "/api/admin/switch_mode":
                    ok, message = ros_node.switch_navigation_mode(str(body.get("mode", "")).strip().lower())
                elif path == "/api/admin/set_home_pose":
                    ok, message = ros_node.publish_home_initial_pose()
                elif path == "/api/admin/save_waypoint":
                    ok, message = ros_node.record_room_waypoint(body.get("room_id", ""), body.get("label", ""))
                elif path == "/api/admin/navigate":
                    ok, message = ros_node.navigate_to_room(body.get("room_id", ""), source="ADMIN")
                elif path == "/api/admin/auto_localize":
                    ok, message = ros_node.start_auto_localize(bool(body.get("go_home", False)))
                elif path == "/api/admin/toggle_lock":
                    ok, message = ros_node.set_client_lock(bool(body.get("locked", False)))
                elif path == "/api/admin/cancel":
                    ok, message = ros_node.cancel_navigation(source="ADMIN")
                elif path == "/api/admin/shutdown":
                    ok, message = ros_node.shutdown_jetson()
                elif path == "/api/admin/run_scenario":
                    ok, message = ros_node.start_scenario(
                        body.get("scenario", ""), body.get("reps", 1), bool(body.get("record_bag", False))
                    )
                elif path == "/api/admin/stop_scenario":
                    ok, message = ros_node.stop_scenario()
                else:
                    self._json({"ok": False, "message": "Rute tidak ditemukan."}, 404)
                    return
                self._json({"ok": ok, "message": message}, 200 if ok else 409)
            except Exception:
                self.server.logger.error(f"Permintaan dashboard gagal: {path}")
                self._json({"ok": False, "message": "Permintaan gagal diproses."}, 500)

    return DashboardHandler


def main():
    parser = argparse.ArgumentParser(description="RAMA dual-LiDAR authenticated local navigation dashboard")
    parser.add_argument("--set-auth", choices=("admin", "operator"), help="Buat/perbarui akun role")
    parser.add_argument("--username", help="Username untuk --set-auth")
    parser.add_argument("--host", default="127.0.0.1", help="Default loopback; LAN gunakan 0.0.0.0 dengan TLS")
    parser.add_argument("--port", type=int, default=8080)
    parser.add_argument("--certfile", default=os.path.join(CERT_DIR, "cert.pem"), help="Sertifikat TLS")
    parser.add_argument("--keyfile", default=os.path.join(CERT_DIR, "key.pem"), help="Private key TLS")
    parser.add_argument("--auto-cert", action="store_true", help="Otomatis sinkronkan SAN sertifikat dengan IP DHCP aktif")
    parser.add_argument("--mode", choices=("2d", "4d", "vision"), default=None, help="Override mode sensor awal (2d, 4d, atau vision)")
    parser.add_argument("--no-autostart-stack", action="store_true", help="Jalankan UI saja tanpa meluncurkan ROS bringup/Nav2")
    args, _ = parser.parse_known_args()

    if args.set_auth:
        username = args.username or input("Username: ").strip()
        password = getpass.getpass("Password (minimal 12 karakter): ")
        repeated = getpass.getpass("Ulangi password: ")
        if password != repeated:
            parser.error("Password tidak cocok.")
        try:
            save_auth_credentials(username, password, args.set_auth)
        except (ValueError, OSError, json.JSONDecodeError) as exc:
            parser.error(str(exc))
        print(f"Akun {args.set_auth} disimpan di {AUTH_FILE}.")
        return

    if args.auto_cert:
        active_ips = ensure_dynamic_tls_cert(args.certfile, args.keyfile)
        print(f"Sertifikat TLS disinkronkan untuk IP aktif: {active_ips}")

    is_loopback = args.host in ("127.0.0.1", "localhost", "::1")
    if not is_loopback and not (os.path.exists(args.certfile) and os.path.exists(args.keyfile)):
        parser.error("Akses LAN memerlukan sertifikat TLS (--auto-cert atau --certfile/--keyfile).")
    if not 1 <= args.port <= 65535:
        parser.error("Port harus antara 1 dan 65535.")

    auth_mgr = AuthManager()
    rclpy.init()
    node = None
    server = None
    executor = None
    ros_thread = None

    def _cleanup():
        if node is not None:
            try:
                node.stop_navigation_stack()
            except Exception:
                pass

    atexit.register(_cleanup)

    def _handle_sigterm(signum, frame):
        raise KeyboardInterrupt()

    signal.signal(signal.SIGTERM, _handle_sigterm)

    try:
        node = RoomNavNode(
            initial_mode=args.mode,
            autostart_stack=not args.no_autostart_stack,
        )
        executor = MultiThreadedExecutor(num_threads=2)
        executor.add_node(node)
        ros_thread = threading.Thread(target=executor.spin, name="ros-executor", daemon=True)
        ros_thread.start()
        use_tls = os.path.exists(args.certfile) and os.path.exists(args.keyfile)
        handler = make_handler(node, auth_mgr, secure_cookie=use_tls)
        server = ThreadingHTTPServer((args.host, args.port), handler)
        server.daemon_threads = True
        server.request_queue_size = 16
        server.logger = node.get_logger()
        if use_tls:
            context = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
            context.minimum_version = ssl.TLSVersion.TLSv1_2
            context.load_cert_chain(args.certfile, args.keyfile)
            server.socket = context.wrap_socket(server.socket, server_side=True)
        node.get_logger().info(f"Dashboard HTTPS berjalan di {args.host}:{args.port} (IP: {_detect_local_ipv4s()})")
        server.serve_forever(poll_interval=0.5)
    except KeyboardInterrupt:
        pass
    finally:
        if server:
            server.shutdown()
            server.server_close()
        if node:
            node.stop_navigation_stack()
        if executor:
            executor.shutdown()
        if node:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        if ros_thread and ros_thread.is_alive():
            ros_thread.join(timeout=2.0)


if __name__ == "__main__":
    main()
