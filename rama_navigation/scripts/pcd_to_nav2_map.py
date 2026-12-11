#!/usr/bin/env python3
import os
import numpy as np


def load_binary_pcd(path: str) -> np.ndarray:
    with open(path, 'rb') as f:
        while True:
            line = f.readline().decode('ascii', errors='ignore').strip()
            if line.startswith('DATA'):
                break
        raw = f.read()
    pts = np.frombuffer(raw, dtype='<f4').reshape(-1, 4)
    return pts[:, :3]


def main():
    maps_dir = os.path.expanduser('~/rama_nav_ws/src/rama_navigation/maps')
    pcd_path = os.path.join(maps_dir, 'ramabot_fastlio_3d.pcd')
    pgm_path = os.path.join(maps_dir, 'ramabot_fastlio_2d.pgm')
    yaml_path = os.path.join(maps_dir, 'ramabot_fastlio_2d.yaml')

    pts = load_binary_pcd(pcd_path)
    print(f"Total titik dimuat: {len(pts)}")

    # 1. Deteksi elevasi lantai dominan di sekitar -1.44 m (rentang -2.20 s.d. -0.80 m)
    floor_band = pts[(pts[:, 2] >= -2.20) & (pts[:, 2] <= -0.80), 2]
    hist, edges = np.histogram(floor_band, bins=28, range=(-2.20, -0.80))
    peak_idx = int(np.argmax(hist))
    z_floor = 0.5 * (edges[peak_idx] + edges[peak_idx + 1])
    print(f"Elevasi lantai terdeteksi (Z_floor): {z_floor:.3f} m (kepadatan puncak: {hist[peak_idx]} titik)")

    # 2. Definisikan pita ruang bebas lantai dan pita rintangan setinggi robot (0.15 - 1.55 m)
    z_obs_min = z_floor + 0.15
    z_obs_max = z_floor + 1.55
    free_pts = pts[(pts[:, 2] >= z_floor - 0.12) & (pts[:, 2] < z_obs_min)]
    obs_pts = pts[(pts[:, 2] >= z_obs_min) & (pts[:, 2] <= z_obs_max)]
    print(f"Pita rintangan Z: [{z_obs_min:.2f}, {z_obs_max:.2f}] m -> {len(obs_pts)} titik")

    # 3. Bangun grid 2D dengan resolusi 0.05 m/piksel
    res = 0.05
    pad = 0.50
    all_xy = np.vstack([free_pts[:, :2], obs_pts[:, :2]])
    x_min, y_min = np.min(all_xy, axis=0) - pad
    x_max, y_max = np.max(all_xy, axis=0) + pad

    width = int(np.ceil((x_max - x_min) / res))
    height = int(np.ceil((y_max - y_min) / res))

    # Inisialisasi kanvas: 205 = Unknown (abu-abu), 254 = Free (putih), 0 = Occupied (hitam)
    grid = np.full((height, width), 205, dtype=np.uint8)

    def to_rc(xy: np.ndarray):
        col = np.floor((xy[:, 0] - x_min) / res).astype(np.int32)
        row = (height - 1) - np.floor((xy[:, 1] - y_min) / res).astype(np.int32)
        valid = (col >= 0) & (col < width) & (row >= 0) & (row < height)
        return row[valid], col[valid]

    # Tandai sel lantai sebagai Free (254) dan isi celah antar-cincin scan (dilasi 1 sel = 5 cm)
    fr, fc = to_rc(free_pts[:, :2])
    free_mask = np.zeros((height, width), dtype=bool)
    free_mask[fr, fc] = True
    free_dilated = free_mask.copy()
    for dr in (-1, 0, 1):
        for dc in (-1, 0, 1):
            r0, r1 = max(0, dr), height + min(0, dr)
            c0, c1 = max(0, dc), width + min(0, dc)
            free_dilated[r0:r1, c0:c1] |= free_mask[r0 - dr:r1 - dr, c0 - dc:c1 - dc]
    grid[free_dilated] = 254

    # Tandai sel rintangan (minimal 2 titik/sel untuk menolak noise acak tunggal)
    orr, occ = to_rc(obs_pts[:, :2])
    counts = np.zeros((height, width), dtype=np.int32)
    np.add.at(counts, (orr, occ), 1)
    grid[counts >= 2] = 0

    # 4. Simpan berkas PGM (P5 binary) dan YAML konfigurasi Nav2
    with open(pgm_path, 'wb') as f:
        header = f"P5\n{width} {height}\n255\n".encode('ascii')
        f.write(header)
        f.write(grid.tobytes())

    with open(yaml_path, 'w') as f:
        f.write(
            "image: ramabot_fastlio_2d.pgm\n"
            "mode: trinary\n"
            f"resolution: {res:.2f}\n"
            f"origin: [{x_min:.3f}, {y_min:.3f}, 0.0]\n"
            "negate: 0\n"
            "occupied_thresh: 0.65\n"
            "free_thresh: 0.25\n"
        )

    occ_cells = int(np.sum(grid == 0))
    free_cells = int(np.sum(grid == 254))
    print(f"Berhasil membuat peta 2D Nav2: {width} x {height} piksel ({width*res:.2f} x {height*res:.2f} m)")
    print(f"  Origin: [{x_min:.3f}, {y_min:.3f}, 0.0] | Occupied: {occ_cells} sel | Free: {free_cells} sel")
    print(f"  Output: {pgm_path} & {yaml_path}")


if __name__ == '__main__':
    main()
