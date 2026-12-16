import csv
import glob
import os
import threading
import time
from datetime import datetime

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan, PointCloud2
from tf2_msgs.msg import TFMessage

CLK_TCK = os.sysconf("SC_CLK_TCK")
TARGET_PROCS = (
    "amcl",
    "pcl_3d_localizer",
    "mapping_odom_bridge",
    "controller_server",
    "scan_body_filter",
    "room_nav_dashboard",
)


class FastProcMonitor:
    def __init__(self):
        self.pid_map = {}
        self._refresh_pid_map()

    def _refresh_pid_map(self):
        new_map = {}
        for pid in os.listdir("/proc"):
            if not pid.isdigit():
                continue
            try:
                with open(f"/proc/{pid}/cmdline", "rb") as f:
                    cmd = f.read().decode("utf-8", "ignore").replace("\x00", " ")
                for k in TARGET_PROCS:
                    if k in cmd:
                        new_map[pid] = k
                        break
            except Exception:
                continue
        self.pid_map = new_map

    def read(self):
        total_ticks = 0
        procs = {k: 0 for k in TARGET_PROCS}
        need_refresh = False

        try:
            with open("/proc/stat", "r") as f:
                fields = f.readline().split()[1:8]
                total_ticks = sum(int(x) for x in fields)
        except Exception:
            pass

        for pid, key in list(self.pid_map.items()):
            try:
                with open(f"/proc/{pid}/stat", "r") as f:
                    st = f.read().rsplit(")", 1)[1].split()
                    procs[key] += int(st[11]) + int(st[12])
            except Exception:
                need_refresh = True

        if need_refresh:
            self._refresh_pid_map()

        return total_ticks, procs


def read_ram_mb():
    mem = {}
    with open("/proc/meminfo", "r") as f:
        for line in f:
            p = line.split()
            if len(p) >= 2:
                mem[p[0].rstrip(":")] = int(p[1])
    return round((mem.get("MemTotal", 0) - mem.get("MemAvailable", 0)) / 1024.0, 1)


def read_soc_temp_c():
    try:
        with open("/sys/devices/virtual/thermal/thermal_zone0/temp", "r") as f:
            return round(int(f.read().strip()) / 1000.0, 1)
    except Exception:
        return 0.0


def find_ina3221_rails():
    rails = {}
    for hw in sorted(glob.glob("/sys/class/hwmon/hwmon*")):
        try:
            with open(os.path.join(hw, "name")) as f:
                if "ina3221" not in f.read().lower():
                    continue
            for i in (1, 2, 3):
                lbl_path = os.path.join(hw, f"in{i}_label")
                if os.path.exists(lbl_path):
                    with open(lbl_path) as f:
                        lbl = f.read().strip()
                    if lbl in ("VDD_IN", "VDD_CPU_GPU_CV", "VDD_SOC"):
                        rails[lbl] = (
                            os.path.join(hw, f"in{i}_input"),
                            os.path.join(hw, f"curr{i}_input"),
                        )
        except Exception:
            continue
    return rails


class EdgeBenchNode(Node):
    def __init__(self):
        super().__init__("edge_resource_bench")
        self.phase = os.environ.get("BENCH_PHASE", "UNKNOWN")
        self.max_samples = int(os.environ.get("BENCH_SAMPLES", "60"))
        self.interval = float(os.environ.get("BENCH_INTERVAL", "1.0"))
        self.running = True

        self._lock = threading.Lock()
        self.cnt = {"scan": 0, "l1": 0, "tf": 0}

        qos_sensor = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        self.create_subscription(
            LaserScan, "/scan", lambda m: self._inc("scan"), qos_sensor, raw=True
        )
        self.create_subscription(
            PointCloud2,
            "/unilidar/cloud_filtered",
            lambda m: self._inc("l1"),
            qos_sensor,
            raw=True,
        )
        self.create_subscription(
            TFMessage, "/tf", lambda m: self._inc("tf"), 50, raw=True
        )

        out_dir = os.path.expanduser("~/ramabot_waypoints/benchmark_logs")
        os.makedirs(out_dir, exist_ok=True)
        self.csv_path = os.path.join(out_dir, "bagian_e_edge_resources.csv")
        need_header = (
            not os.path.exists(self.csv_path) or os.path.getsize(self.csv_path) == 0
        )
        self.fp = open(self.csv_path, "a", newline="", encoding="utf-8")
        self.writer = csv.writer(self.fp)
        if need_header:
            self.writer.writerow([
                "timestamp",
                "elapsed_s",
                "phase_label",
                "total_cpu_pct",
                "amcl_cpu_pct",
                "pcl_3d_localizer_cpu_pct",
                "odom_bridge_cpu_pct",
                "controller_cpu_pct",
                "scan_body_filter_cpu_pct",
                "dashboard_cpu_pct",
                "ram_used_mb",
                "soc_temp_c",
                "vdd_in_mw",
                "vdd_cpu_gpu_cv_mw",
                "vdd_soc_mw",
                "hz_scan",
                "hz_unilidar_cloud",
                "hz_tf",
            ])
            self.fp.flush()

        self.proc_mon = FastProcMonitor()
        self.rails = find_ina3221_rails()
        self.get_logger().info(
            f"INA3221 rails aktif: {list(self.rails.keys())} | Merekam 1Hz -> {self.csv_path} [phase={self.phase}, target={self.max_samples}]"
        )
        self.worker = threading.Thread(target=self._sample_loop, daemon=True)
        self.worker.start()

    def _inc(self, k):
        with self._lock:
            self.cnt[k] += 1

    def _read_power_mw(self):
        res = {"VDD_IN": 0.0, "VDD_CPU_GPU_CV": 0.0, "VDD_SOC": 0.0}
        for name, (vp, cp) in self.rails.items():
            try:
                with open(vp) as fv, open(cp) as fc:
                    res[name] = round((int(fv.read().strip()) * int(fc.read().strip())) / 1000.0, 1)
            except Exception:
                res[name] = 0.0
        return res

    def _sample_loop(self):
        prev_total, prev_procs = self.proc_mon.read()
        with self._lock:
            self.cnt = {"scan": 0, "l1": 0, "tf": 0}

        t_start = time.monotonic()
        prev_t = t_start

        for step in range(1, self.max_samples + 1):
            if not self.running:
                break

            target_t = t_start + step * self.interval
            sleep_for = target_t - time.monotonic()
            if sleep_for > 0:
                time.sleep(sleep_for)

            now_m = time.monotonic()
            dt = max(0.001, now_m - prev_t)
            elapsed_s = round(now_m - t_start, 3)

            total_now, procs_now = self.proc_mon.read()
            with self._lock:
                c_snap = self.cnt.copy()
                self.cnt = {"scan": 0, "l1": 0, "tf": 0}

            total_pct = round((max(0, total_now - prev_total) / CLK_TCK / dt) * 100.0, 1)
            p = {
                k: round((max(0, procs_now[k] - prev_procs[k]) / CLK_TCK / dt) * 100.0, 1)
                for k in procs_now
            }
            prev_total, prev_procs, prev_t = total_now, procs_now, now_m

            ram_mb = read_ram_mb()
            temp_c = read_soc_temp_c()
            pwr = self._read_power_mw()
            hz_scan = round(c_snap["scan"] / dt, 2)
            hz_l1 = round(c_snap["l1"] / dt, 2)
            hz_tf = round(c_snap["tf"] / dt, 2)

            ts = datetime.now().strftime("%Y-%m-%d %H:%M:%S.%f")[:-3]
            self.writer.writerow([
                ts,
                elapsed_s,
                self.phase,
                total_pct,
                p["amcl"],
                p["pcl_3d_localizer"],
                p["mapping_odom_bridge"],
                p["controller_server"],
                p["scan_body_filter"],
                p["room_nav_dashboard"],
                ram_mb,
                temp_c,
                pwr["VDD_IN"],
                pwr["VDD_CPU_GPU_CV"],
                pwr["VDD_SOC"],
                hz_scan,
                hz_l1,
                hz_tf,
            ])
            self.fp.flush()

            print(
                f"[{self.phase} ({step}/{self.max_samples}) | t={elapsed_s:6.3f}s] "
                f"CPU={total_pct}% (AMCL={p['amcl']}%, ICP={p['pcl_3d_localizer']}%) | "
                f"RAM={ram_mb}MB | Temp={temp_c}C | "
                f"Pwr(IN={pwr['VDD_IN']}mW, CPU_GPU={pwr['VDD_CPU_GPU_CV']}mW, SOC={pwr['VDD_SOC']}mW) | "
                f"Hz(scan={hz_scan}, L1={hz_l1}, tf={hz_tf})",
                flush=True,
            )

        self.fp.flush()
        os.fsync(self.fp.fileno())
        self.fp.close()
        self.get_logger().info(
            f"Selesai merekam {self.max_samples} sampel (1 Hz) untuk {self.phase}."
        )
        os._exit(0)


def main():
    rclpy.init()
    node = EdgeBenchNode()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, SystemExit):
        node.running = False
    finally:
        try:
            node.fp.flush()
            node.fp.close()
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
