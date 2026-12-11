#!/usr/bin/env python3
import math
import os
import shutil
import numpy as np
from scipy.spatial import cKDTree
from scipy.ndimage import label


def load_binary_pcd(path: str) -> np.ndarray:
    with open(path, 'rb') as f:
        while True:
            line = f.readline()
            if not line:
                raise RuntimeError("Header PCD tidak valid")
            if line.decode('ascii', errors='ignore').strip().startswith('DATA binary'):
                break
        raw = f.read()
    return np.frombuffer(raw, dtype='<f4').reshape(-1, 4).copy()


def save_binary_pcd(path: str, pts: np.ndarray):
    pts_f4 = np.ascontiguousarray(pts, dtype='<f4')
    hdr = (
        "# .PCD v0.7 - Point Cloud Data file format\nVERSION 0.7\n"
        "FIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\n"
        f"WIDTH {len(pts_f4)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n"
        f"POINTS {len(pts_f4)}\nDATA binary\n"
    ).encode('ascii')
    with open(path, 'wb') as f:
        f.write(hdr)
        f.write(pts_f4.tobytes())


def level_floor_tilt(pts: np.ndarray) -> np.ndarray:
    low = pts[pts[:, 2] < 0.25, :3]
    if len(low) < 500:
        return pts

    A = np.column_stack((low[:, 0], low[:, 1], np.ones(len(low))))
    coef, _, _, _ = np.linalg.lstsq(A, low[:, 2], rcond=None)
    inliers = np.abs(low[:, 2] - (A @ coef)) < 0.04
    if np.sum(inliers) >= 300:
        coef, _, _, _ = np.linalg.lstsq(A[inliers], low[inliers, 2], rcond=None)

    a, b, c = coef
    tilt_deg = math.degrees(math.atan(math.hypot(a, b)))
    if tilt_deg > 3.0:
        return pts

    n = np.array([-a, -b, 1.0], dtype=np.float64)
    n /= np.linalg.norm(n)
    z_axis = np.array([0.0, 0.0, 1.0], dtype=np.float64)
    v = np.cross(n, z_axis)
    s = np.linalg.norm(v)
    cos_t = np.dot(n, z_axis)
    if s > 1e-7:
        vx = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
        R = np.eye(3) + vx + (vx @ vx) * ((1.0 - cos_t) / (s * s))
        pts[:, :3] = (pts[:, :3] @ R.T).astype(np.float32)

    pts[:, 2] -= float(c)
    print(f"[1/4 Leveling] Koreksi tilt lantai={tilt_deg:.2f} deg, offset Z={-c:+.3f} m")
    return pts


def filter_vertical_structures(pts: np.ndarray, cell_size: float = 0.15) -> np.ndarray:
    ix = np.floor((pts[:, 0] - pts[:, 0].min()) / cell_size).astype(np.int32)
    iy = np.floor((pts[:, 1] - pts[:, 1].min()) / cell_size).astype(np.int32)
    nx = int(ix.max()) + 1
    ny = int(iy.max()) + 1

    z_min_grid = np.full((nx, ny), np.inf, dtype=np.float32)
    z_max_grid = np.full((nx, ny), -np.inf, dtype=np.float32)
    np.minimum.at(z_min_grid, (ix, iy), pts[:, 2])
    np.maximum.at(z_max_grid, (ix, iy), pts[:, 2])

    z_span = z_max_grid[ix, iy] - z_min_grid[ix, iy]
    z_top = z_max_grid[ix, iy]
    return pts[(z_span >= 0.25) | (z_top >= 0.65)]


def prune_small_clusters(pts: np.ndarray, cell_size: float = 0.10, min_cluster_pts: int = 85) -> np.ndarray:
    # Grid halus 0.10 m dengan 4-connectivity agar objek berjarak >=10 cm dari dinding tidak menempel ke dinding
    ix = np.floor((pts[:, 0] - pts[:, 0].min()) / cell_size).astype(np.int32)
    iy = np.floor((pts[:, 1] - pts[:, 1].min()) / cell_size).astype(np.int32)
    occ = np.zeros((int(ix.max()) + 1, int(iy.max()) + 1), dtype=bool)
    occ[ix, iy] = True

    conn4 = np.array([[0, 1, 0], [1, 1, 1], [0, 1, 0]], dtype=int)
    comp_grid, n_comp = label(occ, structure=conn4)
    pt_comp = comp_grid[ix, iy]
    counts = np.bincount(pt_comp, minlength=n_comp + 1)
    valid_comp = counts >= min_cluster_pts
    valid_comp[0] = False
    return pts[valid_comp[pt_comp]]


def main():
    maps_dir = os.path.expanduser('~/rama_nav_ws/src/rama_navigation/maps')
    raw_backup = os.path.join(maps_dir, 'floor3_final/ramabot_fastlio_3d_pass2_raw.pcd')
    out_src = os.path.join(maps_dir, 'ramabot_fastlio_3d.pcd')
    out_clean_backup = os.path.join(maps_dir, 'floor3_final/ramabot_fastlio_3d_pass2_clean.pcd')
    out_install = os.path.expanduser(
        '~/rama_nav_ws/install/rama_navigation/share/rama_navigation/maps/ramabot_fastlio_3d.pcd'
    )

    src_path = raw_backup if os.path.exists(raw_backup) else out_src
    pts = load_binary_pcd(src_path)
    n0 = len(pts)

    pts = level_floor_tilt(pts)
    pts = pts[(pts[:, 2] >= 0.32) & (pts[:, 2] <= 1.35)]
    n1 = len(pts)

    pts = filter_vertical_structures(pts, cell_size=0.15)
    n2 = len(pts)

    tree = cKDTree(pts[:, :3])
    ror_counts = tree.query_ball_point(pts[:, :3], r=0.20, return_length=True)
    pts = pts[ror_counts >= 14]
    n3 = len(pts)

    pts = prune_small_clusters(pts, cell_size=0.10, min_cluster_pts=85)
    n4 = len(pts)

    save_binary_pcd(out_src, pts)
    shutil.copy2(out_src, out_clean_backup)
    if os.path.exists(os.path.dirname(out_install)):
        shutil.copy2(out_src, out_install)

    print(
        f"[2/4 Pita Z 0.32-1.35m] {n0} -> {n1} titik\n"
        f"[3/4 Filter Vertikal]   {n1} -> {n2} titik\n"
        f"[4/4 ROR + Klaster]     {n2} -> {n3} -> {n4} titik akhir"
    )


if __name__ == '__main__':
    main()
