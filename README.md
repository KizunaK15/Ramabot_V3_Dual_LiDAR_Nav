# RAMABOT V3 — Dual-LiDAR (2D / 4D) Autonomous Indoor Navigation Stack

[![ROS 2 Humble](https://img.shields.io/badge/ROS%202-Humble%20Hawksbill-22314E?logo=ros&logoColor=white)](https://docs.ros.org/en/humble/)
[![Platform](https://img.shields.io/badge/Platform-NVIDIA%20Jetson%20Xavier%20NX-76B900?logo=nvidia&logoColor=white)](https://developer.nvidia.com/embedded/jetson-xavier-nx)
[![Ubuntu 22.04](https://img.shields.io/badge/OS-Ubuntu%2022.04%20LTS-E95420?logo=ubuntu&logoColor=white)](https://ubuntu.com/)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](LICENSE)

[English](#english) | [Bahasa Indonesia](#bahasa-indonesia)

---

## English

### Overview

**RAMABOT V3** is an autonomous differential-drive medical assistant and hospital/campus receptionist robot built on an **NVIDIA Jetson Xavier NX** (Ubuntu 22.04 LTS, ROS 2 Humble). This repository contains the navigation stack (`rama_navigation`) that supports runtime switching between **2D Planar LiDAR (Slamtec RPLIDAR A2M8 + AMCL)** and **4D Volumetric LiDAR (Unitree Unilidar L1 + FAST-LIO + 3D PCL ICP localization)** for comparative benchmarking and real-world waypoint delivery.

### Key Capabilities

- **Dual-mode sensor switching (`2D` / `4D`):** Switch modes from the authenticated web dashboard. Child processes are stopped per process group (`SIGINT`, then `SIGKILL` if needed) to avoid serial port (`/dev/ttyUSB*`) contention between sensor drivers.
- **3D point cloud localization (`pcl_3d_localizer`):** Real-time ICP scan-to-map matching against a pre-built FAST-LIO `.pcd` map (obstacle slice `Z = 0.22–1.40 m`), publishing the `map -> odom` transform and feeding 3D voxel costmap layers.
- **Automatic boot and initial pose:** A `systemd` service (`rama-navigation.service`) starts the stack on boot and publishes the calibrated `Home` pose to `/initialpose`, without needing an external GUI tool.
- **Role-based HTTPS web dashboard (`room_nav_dashboard.py`):** Local interface with two roles (`admin`, `operator`), self-signed TLS certificate regeneration to match the current IP address, mode-specific waypoint files (`waypoints_2d.yaml`, `waypoints_4d.yaml`), live TF pose telemetry, and emergency-stop / shutdown controls.

### Hardware & Software Architecture

| Subsystem | Specification |
| :--- | :--- |
| **Compute unit** | NVIDIA Jetson Xavier NX (Ubuntu 22.04 LTS, ROS 2 Humble, `rmw_fastrtps_cpp`) |
| **4D volumetric LiDAR** | Unitree Unilidar L1 (360° × 90° FOV, built-in 6-axis IMU, FAST-LIO + 3D ICP) |
| **2D planar LiDAR** | Slamtec RPLIDAR A2M8 (360° 2D laser scan + AMCL particle filter) |
| **Low-level controller** | M5Stack Core Grey (ESP32 @ 240 MHz), dual-loop PID, BTS7960 drivers, PG-45 DC motors |
| **Navigation & planning** | Nav2 (`SmacPlanner2D` global planner, `DWBLocalPlanner` local controller, `VoxelLayer`) |

### 2D vs. 4D Map Comparison

Qualitative comparison on the 3rd floor of the Postgraduate Building (Gedung Magister Terapan), Politeknik Negeri Semarang (`Home`, `R_MST_3_03` – `R_MST_3_06`). The two maps come from different representations (a 2D occupancy grid and a FAST-LIO 3D point cloud), so their bounding boxes are listed separately and are not expected to be identical.

- **2D occupancy grid (`ramabot_map.yaml`):** bounding box `X = [-7.20, 24.85] m`, `Y = [-12.30, 10.50] m` at `0.05 m/px`. Laser rays occasionally leak through glass partitions.
- **4D point cloud map (`ramabot_fastlio_3d.pcd`):** `181,718` filtered points within `Z = [0.32, 1.35] m`, bounding box `X = [-3.07, 14.52] m`, `Y = [-22.71, 8.51] m`. It preserves doorway geometry, and in this qualitative comparison the glass partitions do not show the ray leakage seen in the 2D grid.

![2D vs 3D map comparison](Maps_Comparison/perbandingan_peta_2d_vs_3d.png)

### Repository Structure

```text
Ramabot_V3_Dual_LiDAR_Nav/
├── rama_navigation/     # ROS 2 package: launch files, Nav2 configuration, web dashboard, maps
├── Maps_Comparison/     # 2D vs 3D map comparison figure and analysis scripts
├── LICENSE
└── README.md
```

### Dependencies

The following are **not bundled** in this repository. Install them following their upstream instructions:

- ROS 2 Humble and Nav2
- Slamtec RPLIDAR ROS 2 driver (RPLIDAR A2M8)
- Unitree Unilidar L1 SDK / ROS 2 driver
- FAST-LIO (ROS 2 port) for the 3D map and odometry
- PCL (Point Cloud Library) with ROS 2 conversions

### Quick Start

```bash
# 1. Clone into the workspace and build
mkdir -p ~/rama_nav_ws/src && cd ~/rama_nav_ws/src
git clone https://github.com/KizunaK15/Ramabot_V3_Dual_LiDAR_Nav.git
cd ~/rama_nav_ws
colcon build --packages-select rama_navigation
source install/setup.bash

# 2. Create admin and operator dashboard credentials (first-time setup)
ros2 run rama_navigation room_nav_dashboard.py --set-auth admin --username admin
ros2 run rama_navigation room_nav_dashboard.py --set-auth operator --username operator

# 3. Launch the autonomous stack and HTTPS dashboard (port 8080)
ros2 launch rama_navigation autostart_rama_launch.py
```

### Autostart on Boot (systemd)

```bash
sudo systemctl enable --now rama-navigation.service
systemctl status rama-navigation.service
journalctl -u rama-navigation.service -f
```

### Security Notes

Dashboard credentials, TLS private keys and certificates are generated locally on the robot and are intentionally excluded from version control (see `.gitignore`). Do not commit them.

---

## Bahasa Indonesia

### Ringkasan

**RAMABOT V3** adalah robot asisten medis dan resepsionis otonom berpenggerak diferensial (*differential-drive*) yang dibangun di atas **NVIDIA Jetson Xavier NX** (Ubuntu 22.04 LTS, ROS 2 Humble). Repository ini berisi paket navigasi (`rama_navigation`) yang mendukung perpindahan mode sensor saat runtime antara **2D Planar LiDAR (Slamtec RPLIDAR A2M8 + AMCL)** dan **4D Volumetric LiDAR (Unitree Unilidar L1 + FAST-LIO + lokalisasi ICP 3D berbasis PCL)** untuk pengujian komparatif (*benchmarking*) dan pengantaran antar-ruangan.

### Fitur Utama

- **Pengalih mode sensor ganda (`2D` / `4D`):** Ganti mode lewat *dashboard* web terautentikasi. Proses anak dihentikan per *process group* (`SIGINT`, lalu `SIGKILL` bila perlu) agar port serial (`/dev/ttyUSB*`) tidak saling berebut antar-driver sensor.
- **Lokalisasi point cloud 3D (`pcl_3d_localizer`):** Pencocokan *scan-to-map* berbasis ICP secara *real-time* terhadap peta `.pcd` FAST-LIO (irisan rintangan `Z = 0,22–1,40 m`), memublikasikan transformasi `map -> odom` dan menyuplai lapisan *costmap* voxel 3D.
- **Boot otomatis dan pose awal:** Layanan `systemd` (`rama-navigation.service`) menjalankan sistem saat Jetson menyala dan memublikasikan pose `Home` terkalibrasi ke `/initialpose`, tanpa perlu membuka aplikasi GUI eksternal.
- **Dashboard web HTTPS berbasis peran (`room_nav_dashboard.py`):** Antarmuka lokal dengan dua peran (`admin`, `operator`), pembaruan sertifikat TLS *self-signed* sesuai IP saat ini, berkas waypoint terpisah per mode (`waypoints_2d.yaml`, `waypoints_4d.yaml`), telemetri pose TF langsung, serta tombol henti darurat dan *shutdown*.

### Arsitektur Perangkat Keras & Lunak

| Subsistem | Spesifikasi |
| :--- | :--- |
| **Komputasi utama** | NVIDIA Jetson Xavier NX (Ubuntu 22.04 LTS, ROS 2 Humble, `rmw_fastrtps_cpp`) |
| **LiDAR 4D** | Unitree Unilidar L1 (FOV 360° × 90°, IMU 6-sumbu internal, FAST-LIO + ICP 3D) |
| **LiDAR 2D** | Slamtec RPLIDAR A2M8 (pemindaian laser planar 360° + filter partikel AMCL) |
| **Kendali tingkat rendah** | M5Stack Core Grey (ESP32 @ 240 MHz), PID *dual-loop*, driver BTS7960, motor DC PG-45 |
| **Navigasi & perencanaan** | Nav2 (*global planner* `SmacPlanner2D`, *local controller* `DWBLocalPlanner`, `VoxelLayer`) |

### Perbandingan Peta 2D vs. 4D

Perbandingan kualitatif di Lantai 3 Gedung Magister Terapan, Politeknik Negeri Semarang (`Home`, `R_MST_3_03` – `R_MST_3_06`). Kedua peta berasal dari representasi yang berbeda (*occupancy grid* 2D dan *point cloud* 3D FAST-LIO), sehingga dimensi batasnya dicantumkan terpisah dan tidak diharapkan identik.

- **Occupancy grid 2D (`ramabot_map.yaml`):** dimensi `X = [-7,20; 24,85] m`, `Y = [-12,30; 10,50] m` pada `0,05 m/piksel`. Sinar laser sesekali bocor menembus partisi kaca.
- **Peta point cloud 4D (`ramabot_fastlio_3d.pcd`):** `181.718` titik terfilter pada `Z = [0,32; 1,35] m`, dimensi `X = [-3,07; 14,52] m`, `Y = [-22,71; 8,51] m`. Geometri kusen pintu terekam, dan pada perbandingan kualitatif ini partisi kaca tidak menunjukkan kebocoran sinar seperti pada grid 2D.

![Perbandingan peta 2D vs 3D](Maps_Comparison/perbandingan_peta_2d_vs_3d.png)

### Struktur Repository

```text
Ramabot_V3_Dual_LiDAR_Nav/
├── rama_navigation/     # Paket ROS 2: launch file, konfigurasi Nav2, dashboard web, peta
├── Maps_Comparison/     # Gambar perbandingan peta 2D vs 3D dan skrip analisis
├── LICENSE
└── README.md
```

### Dependensi

Komponen berikut **tidak disertakan** dalam repository ini. Pasang sesuai petunjuk masing-masing proyek asal:

- ROS 2 Humble dan Nav2
- Driver ROS 2 Slamtec RPLIDAR (RPLIDAR A2M8)
- SDK / driver ROS 2 Unitree Unilidar L1
- FAST-LIO (port ROS 2) untuk peta 3D dan odometri
- PCL (Point Cloud Library) beserta konversi ROS 2

### Panduan Menjalankan Sistem

```bash
# 1. Clone ke workspace lalu kompilasi
mkdir -p ~/rama_nav_ws/src && cd ~/rama_nav_ws/src
git clone https://github.com/KizunaK15/Ramabot_V3_Dual_LiDAR_Nav.git
cd ~/rama_nav_ws
colcon build --packages-select rama_navigation
source install/setup.bash

# 2. Buat akun admin dan operator dashboard (khusus instalasi awal)
ros2 run rama_navigation room_nav_dashboard.py --set-auth admin --username admin
ros2 run rama_navigation room_nav_dashboard.py --set-auth operator --username operator

# 3. Jalankan stack navigasi dan dashboard HTTPS (port 8080)
ros2 launch rama_navigation autostart_rama_launch.py
```

### Autostart Saat Boot (systemd)

```bash
sudo systemctl enable --now rama-navigation.service
systemctl status rama-navigation.service
journalctl -u rama-navigation.service -f
```

### Catatan Keamanan

Kredensial dashboard, kunci privat TLS, dan sertifikat dibuat secara lokal di robot dan sengaja dikecualikan dari version control (lihat `.gitignore`). Jangan di-commit.

---

### Author / Peneliti

- **Prima Aji Setyawan** — D4 Teknologi Rekayasa Elektronika, Politeknik Negeri Semarang ([@KizunaK15](https://github.com/KizunaK15))

### License / Lisensi

Released under the [MIT License](LICENSE).
