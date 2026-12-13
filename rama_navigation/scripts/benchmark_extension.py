#!/usr/bin/env python3
"""Benchmark & Bab 4 Data Acquisition Page Extension (/benchmark) for room_nav_dashboard.py."""
import csv
import io
import json
import math
import os
import threading
import time
from nav_msgs.msg import Odometry

BENCHMARK_DIR = os.path.expanduser("~/ramabot_waypoints/benchmark_logs")
BENCHMARK_CSV = os.path.join(BENCHMARK_DIR, "ramabot_benchmark_bab4.csv")

CSV_HEADERS = [
    "timestamp_iso",
    "trial_id",
    "mode",
    "scenario_code",
    "target_room",
    "status",
    "duration_s",
    "odom_distance_m",
    "tf_error_xy_cm",
    "tf_error_yaw_deg",
    "phys_dx_cm",
    "phys_dy_cm",
    "phys_error_xy_cm",
    "phys_error_yaw_deg",
    "min_clearance_cm",
    "amcl_cov_end",
    "ram_peak",
    "temp_peak",
    "notes",
]


def _yaw_from_quat(qz, qw):
    return math.atan2(2.0 * qw * qz, 1.0 - 2.0 * qz * qz)


def _angle_diff_deg(a_rad, b_rad):
    diff = (a_rad - b_rad + math.pi) % (2.0 * math.pi) - math.pi
    return math.degrees(diff)


class BenchmarkRecorder:
    def __init__(self, ros_node):
        self.node = ros_node
        self.lock = threading.RLock()
        self.recording = False
        self.armed = False
        self.scenario_code = "Rute_A"
        self.start_time = 0.0
        self.last_odom_xy = None
        self.odom_dist_m = 0.0
        self.ram_peak_str = "-"
        self.temp_peak_c = 0.0
        self.last_completed = None
        self.records = self._load_existing_records()

        self.odom_sub = self.node.create_subscription(
            Odometry, "odom", self._odom_cb, 20
        )
        self.timer = self.node.create_timer(0.1, self._tick_cb)

    def _load_existing_records(self):
        os.makedirs(BENCHMARK_DIR, exist_ok=True)
        if not os.path.exists(BENCHMARK_CSV):
            with open(BENCHMARK_CSV, "w", newline="", encoding="utf-8") as f:
                writer = csv.DictWriter(f, fieldnames=CSV_HEADERS)
                writer.writeheader()
                f.flush()
                os.fsync(f.fileno())
            return []
        with open(BENCHMARK_CSV, "r", newline="", encoding="utf-8") as f:
            return list(csv.DictReader(f))

    def _append_csv_atomic(self, row_dict):
        os.makedirs(BENCHMARK_DIR, exist_ok=True)
        file_exists = os.path.exists(BENCHMARK_CSV) and os.path.getsize(BENCHMARK_CSV) > 0
        with open(BENCHMARK_CSV, "a", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, fieldnames=CSV_HEADERS)
            if not file_exists:
                writer.writeheader()
            writer.writerow(row_dict)
            f.flush()
            os.fsync(f.fileno())

    def _odom_cb(self, msg):
        x = float(msg.pose.pose.position.x)
        y = float(msg.pose.pose.position.y)
        with self.lock:
            if not self.recording:
                self.last_odom_xy = (x, y)
                return
            if self.last_odom_xy is not None:
                step = math.hypot(x - self.last_odom_xy[0], y - self.last_odom_xy[1])
                if 0.0005 < step < 0.5:
                    self.odom_dist_m += step
            self.last_odom_xy = (x, y)

    def _tick_cb(self):
        with self.node.lock:
            nav_state = self.node.nav_status.get("state", "IDLE")
            target_room = self.node.nav_status.get("target_room", "-")

        with self.lock:
            if self.armed and not self.recording and nav_state in ("SENDING", "NAVIGATING"):
                self._begin_trial_locked(self.scenario_code)

            if self.recording:
                health = self.node.get_jetson_health()
                self.ram_peak_str = health.get("ram", "-")
                try:
                    t_val = float(str(health.get("temp", "0")).split()[0])
                    if t_val > self.temp_peak_c:
                        self.temp_peak_c = t_val
                except ValueError:
                    pass

                if nav_state in ("ARRIVED", "ABORTED", "CANCELED", "REJECTED"):
                    self._finalize_trial_locked(nav_state, target_room)

    def _begin_trial_locked(self, scenario_code):
        self.armed = False
        self.recording = True
        self.scenario_code = scenario_code or "Rute_A"
        self.start_time = time.monotonic()
        self.odom_dist_m = 0.0
        self.last_odom_xy = None
        self.temp_peak_c = 0.0
        self.ram_peak_str = "-"

    def arm_or_start(self, scenario_code, immediate=False):
        with self.lock:
            self.scenario_code = (scenario_code or "Rute_A").strip()[:32]
            if immediate:
                self._begin_trial_locked(self.scenario_code)
                return True, f"Perekaman benchmark dimulai langsung ({self.scenario_code})."
            self.armed = True
            self.recording = False
            return True, f"Logger SIAGA ({self.scenario_code}): otomatis merekam saat perintah navigasi dikirim."

    def stop_manual(self):
        with self.lock:
            if self.recording:
                with self.node.lock:
                    st = self.node.nav_status.get("state", "MANUAL_STOP")
                    tgt = self.node.nav_status.get("target_room", "-")
                self._finalize_trial_locked(st, tgt)
                return True, "Perekaman trial dihentikan dan metrik otomatis dikunci."
            if self.armed:
                self.armed = False
                return True, "Status siaga logger dibatalkan."
            return False, "Tidak ada perekaman aktif."

    def _finalize_trial_locked(self, status, target_label):
        duration = round(time.monotonic() - self.start_time, 2)
        dist = round(self.odom_dist_m, 3)
        self.recording = False

        pose = self.node.get_current_pose()
        with self.node.lock:
            mode = self.node.active_mode.upper()
            cov = self.node.amcl_xy_cov if self.node.active_mode == "2d" else 0.0
            matched_wp = None
            for rid, rinfo in self.node.waypoints.items():
                if rid == target_label or rinfo.get("label") == target_label:
                    matched_wp = rinfo
                    break

        tf_err_xy_cm = ""
        tf_err_yaw_deg = ""
        if pose.get("valid") and matched_wp and matched_wp.get("calibrated"):
            dx = float(pose["x"]) - float(matched_wp["x"])
            dy = float(pose["y"]) - float(matched_wp["y"])
            tf_err_xy_cm = round(math.hypot(dx, dy) * 100.0, 2)
            cur_yaw = _yaw_from_quat(float(pose["qz"]), float(pose["qw"]))
            tgt_yaw = _yaw_from_quat(float(matched_wp["qz"]), float(matched_wp["qw"]))
            tf_err_yaw_deg = round(_angle_diff_deg(cur_yaw, tgt_yaw), 2)

        self.last_completed = {
            "timestamp_iso": time.strftime("%Y-%m-%dT%H:%M:%S"),
            "trial_id": len(self.records) + 1,
            "mode": mode,
            "scenario_code": self.scenario_code,
            "target_room": target_label,
            "status": status,
            "duration_s": duration,
            "odom_distance_m": dist,
            "tf_error_xy_cm": tf_err_xy_cm,
            "tf_error_yaw_deg": tf_err_yaw_deg,
            "phys_dx_cm": "",
            "phys_dy_cm": "",
            "phys_error_xy_cm": "",
            "phys_error_yaw_deg": "",
            "min_clearance_cm": "",
            "amcl_cov_end": cov,
            "ram_peak": self.ram_peak_str,
            "temp_peak": f"{self.temp_peak_c:.1f} C" if self.temp_peak_c > 0 else "-",
            "notes": "",
        }

    def commit_trial_row(self, payload):
        with self.lock:
            base = dict(self.last_completed) if self.last_completed else {
                "timestamp_iso": time.strftime("%Y-%m-%dT%H:%M:%S"),
                "trial_id": len(self.records) + 1,
                "mode": self.node.active_mode.upper(),
                "scenario_code": str(payload.get("scenario_code", "Manual"))[:32],
                "target_room": str(payload.get("target_room", "-"))[:48],
                "status": str(payload.get("status", "MANUAL"))[:24],
                "duration_s": payload.get("duration_s", ""),
                "odom_distance_m": payload.get("odom_distance_m", ""),
                "tf_error_xy_cm": "",
                "tf_error_yaw_deg": "",
                "amcl_cov_end": "",
                "ram_peak": self.node.get_jetson_health().get("ram", "-"),
                "temp_peak": self.node.get_jetson_health().get("temp", "-"),
            }

            def _opt_float(key):
                raw = str(payload.get(key, "")).strip()
                if raw == "":
                    return ""
                return round(float(raw), 2)

            dx = _opt_float("phys_dx_cm")
            dy = _opt_float("phys_dy_cm")
            eyaw = _opt_float("phys_error_yaw_deg")
            clear = _opt_float("min_clearance_cm")
            exy = round(math.hypot(dx, dy), 2) if (dx != "" and dy != "") else ""

            base.update({
                "trial_id": len(self.records) + 1,
                "phys_dx_cm": dx,
                "phys_dy_cm": dy,
                "phys_error_xy_cm": exy,
                "phys_error_yaw_deg": eyaw,
                "min_clearance_cm": clear,
                "notes": str(payload.get("notes", "")).strip()[:200],
            })
            self._append_csv_atomic(base)
            self.records.append(base)
            self.last_completed = None
            return True, f"Trial #{base['trial_id']} ({base['mode']} | {base['scenario_code']}) tersimpan ke CSV."

    def snapshot(self):
        with self.node.lock:
            mode = self.node.active_mode
            mode_label = "4D LiDAR (Unitree L1 + 3D ICP)" if mode == "4d" else "2D LiDAR (RPLidar A2M8 + AMCL)"
            nav_status = dict(self.node.nav_status)
            rooms = {k: v.get("label", k) for k, v in self.node.waypoints.items()}
        with self.lock:
            elapsed = round(time.monotonic() - self.start_time, 2) if self.recording else 0.0
            return {
                "mode": mode,
                "mode_label": mode_label,
                "armed": self.armed,
                "recording": self.recording,
                "scenario_code": self.scenario_code,
                "live_duration_s": elapsed,
                "live_distance_m": round(self.odom_dist_m, 3),
                "nav_status": nav_status,
                "pose": self.node.get_current_pose(),
                "health": self.node.get_jetson_health(),
                "rooms": rooms,
                "last_completed": self.last_completed,
                "recent_records": list(reversed(self.records[-15:])),
                "total_records": len(self.records),
            }

    def export_csv_bytes(self):
        with self.lock:
            buf = io.StringIO()
            writer = csv.DictWriter(buf, fieldnames=CSV_HEADERS)
            writer.writeheader()
            for r in self.records:
                writer.writerow(r)
            return buf.getvalue().encode("utf-8")


BENCHMARK_HTML = """<!doctype html>
<html lang="id">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>RAMABOT V3 — Bab 4 Benchmark & Data Acquisition</title>
<style>
  :root{--bg:#090d16;--panel:#111827;--card:#161f33;--border:#243049;--sky:#38bdf8;--blue:#0284c7;--green:#10b981;--amber:#f59e0b;--red:#ef4444;--text:#f8fafc;--muted:#94a3b8}
  *{box-sizing:border-box}
  body{font-family:system-ui,-apple-system,Segoe UI,Roboto,sans-serif;background:var(--bg);color:var(--text);margin:0;padding:16px}
  main{max-width:1100px;margin:auto}
  header{display:flex;justify-content:space-between;align-items:center;gap:12px;flex-wrap:wrap;background:var(--panel);border:1px solid var(--border);border-radius:14px;padding:14px 18px;margin-bottom:14px}
  header h1{font-size:1.15rem;margin:0;color:var(--sky)}
  header small{color:var(--muted);font-size:.8rem}
  .nav-links{display:flex;gap:8px;align-items:center;flex-wrap:wrap}
  a.btn-link,button{padding:8px 14px;border-radius:8px;border:0;font-weight:700;font-size:.83rem;cursor:pointer;text-decoration:none}
  .btn-sec{background:#1e293b;color:#e2e8f0;border:1px solid #334155}
  .btn-blue{background:var(--blue);color:#fff}
  .btn-green{background:var(--green);color:#052e16}
  .btn-amber{background:var(--amber);color:#451a03}
  .btn-red{background:var(--red);color:#fff}
  .hud{display:grid;grid-template-columns:repeat(auto-fit,minmax(180px,1fr));gap:10px;margin-bottom:14px}
  .metric{background:var(--panel);border:1px solid var(--border);border-radius:12px;padding:12px 14px}
  .metric .k{font-size:.72rem;text-transform:uppercase;color:var(--muted);margin-bottom:4px}
  .metric .v{font-family:ui-monospace,SFMono-Regular,Menlo,monospace;font-size:.95rem;font-weight:700}
  .grid-2{display:grid;grid-template-columns:1fr 1fr;gap:14px;margin-bottom:14px}
  @media(max-width:820px){.grid-2{grid-template-columns:1fr}}
  .panel{background:var(--panel);border:1px solid var(--border);border-radius:14px;padding:16px}
  .panel h2{margin:0 0 12px;font-size:.98rem;color:#e0f2fe}
  .form-row{display:grid;grid-template-columns:1fr 1fr;gap:10px;margin-bottom:10px}
  label{display:block;font-size:.76rem;color:var(--muted);margin-bottom:4px;font-weight:600}
  select,input{width:100%;padding:8px 10px;border-radius:8px;border:1px solid #334155;background:#0b1120;color:#fff;font-size:.86rem}
  .btn-group{display:flex;gap:8px;flex-wrap:wrap;margin-top:10px}
  .auto-box{background:#0b1120;border:1px solid #1e293b;border-radius:10px;padding:10px 12px;font-family:ui-monospace,Menlo,monospace;font-size:.8rem;color:#cbd5e1;margin-bottom:10px;line-height:1.5}
  table{width:100%;border-collapse:collapse;font-size:.8rem}
  th,td{padding:8px 10px;border-bottom:1px solid #1e293b;text-align:left}
  th{color:var(--muted);font-size:.74rem;text-transform:uppercase}
  .badge{padding:2px 7px;border-radius:6px;font-weight:700;font-size:.73rem}
  .b-4d{background:#0c4a6e;color:#7dd3fc}
  .b-2d{background:#3f2e00;color:#fcd34d}
  #notice{font-size:.85rem;color:var(--sky);font-weight:600;min-height:1.3em;margin:8px 0}
</style>
</head>
<body>
<main>
  <header>
    <div>
      <h1>RAMABOT V3 — Akuisisi Data Komparatif (Bab 4)</h1>
      <small id="modeBanner">Memuat mode sensor aktif...</small>
    </div>
    <div class="nav-links">
      <a class="btn-link btn-sec" href="/admin">&larr; Konsol Admin</a>
      <a class="btn-link btn-green" href="/api/admin/benchmark/export.csv">Download CSV</a>
    </div>
  </header>

  <section class="hud">
    <div class="metric"><div class="k">Status Logger</div><div class="v" id="hudLogger">IDLE</div></div>
    <div class="metric"><div class="k">Durasi Trial</div><div class="v" id="hudDur">0.00 s</div></div>
    <div class="metric"><div class="k">Jarak Odometri</div><div class="v" id="hudDist">0.000 m</div></div>
    <div class="metric"><div class="k">Jetson RAM / Temp</div><div class="v" id="hudSys">-</div></div>
  </section>

  <p id="notice" role="status"></p>

  <section class="grid-2">
    <div class="panel">
      <h2>1. Kendali Skenario &amp; Trigger Otomatis</h2>
      <div class="form-row">
        <div>
          <label for="scenSel">Kode Skenario Pengujian</label>
          <select id="scenSel">
            <option value="S1_R303">S1: Home &rarr; R_MST_3_03</option>
            <option value="S2_R304">S2: Home &rarr; R_MST_3_04</option>
            <option value="S3_Multi">S3: Home &rarr; R3.03 &rarr; R3.05 &rarr; R3.06</option>
            <option value="S4_R306">S4: Home &rarr; R_MST_3_06</option>
            <option value="S5_R306_R304">S5: R_MST_3_06 &rarr; R_MST_3_04</option>
            <option value="S6_ReturnHome">S6: Return Home (R_MST_3_04 &rarr; Home)</option>
            <option value="O1_Overhanging">O1: Rintangan Menggantung (0.75m)</option>
            <option value="O2_LowProfile">O2: Rintangan Rendah (0.28m)</option>
            <option value="O3_PartisiKaca">O3: Koridor Partisi Kaca</option>
            <option value="O4_Dinamis">O4: Pejalan Kaki Dinamis</option>
          </select>
        </div>
        <div>
          <label for="roomSel">Target Waypoint Cepat</label>
          <select id="roomSel"></select>
        </div>
      </div>
      <div class="btn-group">
        <button class="btn-amber" onclick="armLogger(false)">1. Siagakan Logger (Auto-Start)</button>
        <button class="btn-green" onclick="runAndRecord()">2. Kirim Robot &amp; Rekam</button>
        <button class="btn-red" onclick="stopLogger()">Hentikan Rekam</button>
      </div>
      <p style="font-size:.78rem;color:#94a3b8;margin-top:10px;line-height:1.45">
        <strong>Alur Uji:</strong> Klik <em>Siagakan Logger</em> lalu jalankan robot (dari sini atau dari panel Admin), atau langsung klik <em>Kirim Robot &amp; Rekam</em>. Saat robot tiba (<code>ARRIVED</code>), metrik waktu, jarak odometri, dan galat TF otomatis terisi di panel kanan.
      </p>
    </div>

    <div class="panel">
      <h2>2. Validasi Ground Truth Fisik &amp; Simpan CSV</h2>
      <div class="auto-box" id="autoSummary">Menunggu penyelesaian trial navigasi untuk metrik otomatis...</div>
      <div class="form-row">
        <div>
          <label for="dxIn">Error Fisik &Delta;X [cm]</label>
          <input id="dxIn" type="number" step="0.1" placeholder="misal: 3.5">
        </div>
        <div>
          <label for="dyIn">Error Fisik &Delta;Y [cm]</label>
          <input id="dyIn" type="number" step="0.1" placeholder="misal: -2.0">
        </div>
      </div>
      <div class="form-row">
        <div>
          <label for="yawIn">Error Sudut &Delta;&theta; [&deg;]</label>
          <input id="yawIn" type="number" step="0.5" placeholder="misal: 2.0">
        </div>
        <div>
          <label for="clrIn">Min Clearance Rintangan [cm]</label>
          <input id="clrIn" type="number" step="0.5" placeholder="opsional (uji O1-O4)">
        </div>
      </div>
      <div>
        <label for="noteIn">Catatan Anomali (Ray Leakage / Recovery / Replan)</label>
        <input id="noteIn" type="text" placeholder="misal: 0 recovery, lintasan halus">
      </div>
      <div class="btn-group">
        <button class="btn-blue" onclick="commitTrial()">Simpan Baris Data ke CSV</button>
      </div>
    </div>
  </section>

  <section class="panel">
    <h2>Riwayat Rekaman Pengujian Terbaru (<span id="totRec">0</span> Total Trial)</h2>
    <div style="overflow-x:auto">
      <table>
        <thead>
          <tr>
            <th>#</th><th>Mode</th><th>Skenario</th><th>Target</th><th>Status</th>
            <th>Waktu [s]</th><th>Jarak [m]</th><th>TF Err [cm]</th><th>Fisik Err [cm]</th><th>&Delta;&theta; [&deg;]</th><th>Catatan</th>
          </tr>
        </thead>
        <tbody id="histBody"></tbody>
      </table>
    </div>
  </section>
</main>
<script>
let lastSnapshotId='';
async function req(url,opt={}){
  const r=await fetch(url,opt);
  if(r.status===401){location.href='/login';throw Error('Sesi berakhir');}
  return r.json();
}
async function post(url,body={}){
  const d=await req(url,{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body)});
  document.getElementById('notice').textContent=d.message||'';
  refresh();
  return d;
}
async function armLogger(immediate){
  await post('/api/admin/benchmark/arm',{scenario_code:document.getElementById('scenSel').value,immediate});
}
async function runAndRecord(){
  const sc=document.getElementById('scenSel').value;
  const rm=document.getElementById('roomSel').value;
  await post('/api/admin/benchmark/arm',{scenario_code:sc,immediate:false});
  await post('/api/admin/navigate',{room_id:rm});
}
async function stopLogger(){
  await post('/api/admin/benchmark/stop',{});
}
async function commitTrial(){
  await post('/api/admin/benchmark/commit',{
    scenario_code:document.getElementById('scenSel').value,
    target_room:document.getElementById('roomSel').value,
    phys_dx_cm:document.getElementById('dxIn').value,
    phys_dy_cm:document.getElementById('dyIn').value,
    phys_error_yaw_deg:document.getElementById('yawIn').value,
    min_clearance_cm:document.getElementById('clrIn').value,
    notes:document.getElementById('noteIn').value
  });
  ['dxIn','dyIn','yawIn','clrIn','noteIn'].forEach(id=>document.getElementById(id).value='');
}
async function refresh(){
  try{
    const d=await req('/api/admin/benchmark/state');
    document.getElementById('modeBanner').textContent=`Mode Aktif: ${d.mode_label} · Nav2: ${d.nav_status.state}`;
    document.getElementById('hudLogger').textContent=d.recording?'MEREKAM':d.armed?'SIAGA (ARMED)':'IDLE';
    document.getElementById('hudDur').textContent=`${d.live_duration_s} s`;
    document.getElementById('hudDist').textContent=`${d.live_distance_m} m`;
    document.getElementById('hudSys').textContent=`${d.health.ram} | ${d.health.temp}`;
    document.getElementById('totRec').textContent=d.total_records;

    const rSel=document.getElementById('roomSel');
    if(rSel.options.length===0){
      for(const [id,lbl] of Object.entries(d.rooms)){
        const o=document.createElement('option');o.value=id;o.textContent=`${id} (${lbl})`;rSel.append(o);
      }
    }

    const lc=d.last_completed;
    const box=document.getElementById('autoSummary');
    if(lc){
      box.innerHTML=`<strong>Trial Siap Disimpan [${lc.mode} | ${lc.scenario_code}]</strong><br>`+
        `Target: ${lc.target_room} · Status: ${lc.status}<br>`+
        `Durasi: ${lc.duration_s} s · Jarak Odom: ${lc.odom_distance_m} m · TF Err: ${lc.tf_error_xy_cm||'-'} cm (${lc.tf_error_yaw_deg||'-'}°)`;
    }else{
      box.textContent='Belum ada trial selesai yang menunggu input ground truth.';
    }

    const tb=document.getElementById('histBody');
    tb.innerHTML='';
    for(const r of d.recent_records){
      const tr=document.createElement('tr');
      const bCls=r.mode==='4D'?'b-4d':'b-2d';
      tr.innerHTML=`<td>${r.trial_id}</td><td><span class="badge ${bCls}">${r.mode}</span></td>`+
        `<td>${r.scenario_code}</td><td>${r.target_room}</td><td>${r.status}</td>`+
        `<td>${r.duration_s}</td><td>${r.odom_distance_m}</td><td>${r.tf_error_xy_cm||'-'}</td>`+
        `<td>${r.phys_error_xy_cm||'-'}</td><td>${r.phys_error_yaw_deg||'-'}</td><td>${r.notes||'-'}</td>`;
      tb.append(tr);
    }
  }catch(e){}
}
refresh();setInterval(refresh,1500);
</script>
</body>
</html>"""


def register_benchmark_extension(ros_node, get_handlers, post_handlers):
    recorder = BenchmarkRecorder(ros_node)

    get_handlers["/api/admin/benchmark/state"] = lambda node, _: (200, recorder.snapshot())
    post_handlers["/api/admin/benchmark/arm"] = lambda node, body: (
        200,
        dict(zip(("ok", "message"), recorder.arm_or_start(body.get("scenario_code", ""), bool(body.get("immediate", False))))),
    )
    post_handlers["/api/admin/benchmark/stop"] = lambda node, _: (
        200,
        dict(zip(("ok", "message"), recorder.stop_manual())),
    )
    post_handlers["/api/admin/benchmark/commit"] = lambda node, body: (
        200,
        dict(zip(("ok", "message"), recorder.commit_trial_row(body))),
    )
    return recorder
