import os
import yaml
import numpy as np
import matplotlib.pyplot as plt
import matplotlib.image as mpimg

BASE_DIR = r"C:\Primus\RAMABOT V3\Maps_Comparison"
PCD_PATH = os.path.join(BASE_DIR, "ramabot_fastlio_3d.pcd")
MAP_YAML = os.path.join(BASE_DIR, "ramabot_map.yaml")
WP_2D = os.path.join(BASE_DIR, "waypoints_2d.yaml")
WP_4D = os.path.join(BASE_DIR, "waypoints_4d.yaml")


def load_pcd_xyz(path):
    with open(path, "rb") as f:
        header = {}
        while True:
            line = f.readline().decode("utf-8", errors="ignore").strip()
            if not line or line.startswith("#"):
                continue
            parts = line.split()
            key = parts[0].upper()
            header[key] = parts[1:]
            if key == "DATA":
                data_type = parts[1].lower()
                break

        fields = header["FIELDS"]
        sizes = [int(s) for s in header["SIZE"]]
        types = header["TYPE"]
        counts = [int(c) for c in header.get("COUNT", ["1"] * len(fields))]
        n_points = int(header["POINTS"][0])

        type_map = {
            ("F", 4): "f4", ("F", 8): "f8",
            ("I", 1): "i1", ("I", 2): "i2", ("I", 4): "i4",
            ("U", 1): "u1", ("U", 2): "u2", ("U", 4): "u4",
        }
        dtype_list = []
        for name, sz, tp, cnt in zip(fields, sizes, types, counts):
            fmt = type_map[(tp.upper(), sz)]
            dtype_list.append((name, fmt) if cnt == 1 else (name, fmt, (cnt,)))
        dt = np.dtype(dtype_list)

        if data_type == "binary":
            raw = f.read(n_points * dt.itemsize)
            arr = np.frombuffer(raw, dtype=dt)
            xyz = np.column_stack([arr["x"], arr["y"], arr["z"]]).astype(np.float64)
        elif data_type == "ascii":
            data = np.loadtxt(f, dtype=np.float64)
            ix, iy, iz = fields.index("x"), fields.index("y"), fields.index("z")
            xyz = data[:, [ix, iy, iz]]
        else:
            raise ValueError(f"Format PCD tidak didukung: {data_type}")
    return xyz[np.isfinite(xyz).all(axis=1)]


def load_2d_map(yaml_path):
    with open(yaml_path, "r", encoding="utf-8") as f:
        meta = yaml.safe_load(f)
    pgm_path = os.path.join(os.path.dirname(yaml_path), meta["image"])
    img = mpimg.imread(pgm_path)
    res = float(meta["resolution"])
    ox, oy = float(meta["origin"][0]), float(meta["origin"][1])
    h, w = img.shape[:2]
    extent = [ox, ox + w * res, oy, oy + h * res]
    return img, extent, res


def load_waypoints(path):
    with open(path, "r", encoding="utf-8") as f:
        return (yaml.safe_load(f) or {}).get("rooms", {})


xyz = load_pcd_xyz(PCD_PATH)
obs_3d = xyz[(xyz[:, 2] >= 0.22) & (xyz[:, 2] <= 1.40)]
img_2d, ext_2d, res_2d = load_2d_map(MAP_YAML)
rooms_2d = load_waypoints(WP_2D)
rooms_4d = load_waypoints(WP_4D)

print("=== RINGKASAN METRIK PETA 2D VS 3D ===")
print(f"Total titik 3D mentah        : {len(xyz):,}")
print(f"Titik rintangan Z[0.22-1.40m]: {len(obs_3d):,}")
print(f"Dimensi bounding box 3D (m)  : X=[{xyz[:,0].min():.2f}, {xyz[:,0].max():.2f}], "
      f"Y=[{xyz[:,1].min():.2f}, {xyz[:,1].max():.2f}], Z=[{xyz[:,2].min():.2f}, {xyz[:,2].max():.2f}]")
print(f"Dimensi peta 2D (m)          : X=[{ext_2d[0]:.2f}, {ext_2d[1]:.2f}], "
      f"Y=[{ext_2d[2]:.2f}, {ext_2d[3]:.2f}] (resolusi {res_2d} m/piksel)")

fig, axes = plt.subplots(1, 2, figsize=(14, 6), dpi=300)

# Panel Kiri: Peta 2D (RPLidar A2M8)
axes[0].imshow(img_2d, cmap="gray", origin="upper", extent=ext_2d)
for rid, r in rooms_2d.items():
    if r.get("calibrated"):
        axes[0].scatter(r["x"], r["y"], c="#ef4444", s=45, zorder=5)
        axes[0].annotate(rid, (r["x"], r["y"]), textcoords="offset points", xytext=(5, 5), fontsize=8, color="#b91c1c", fontweight="bold")
axes[0].set_title("Peta 2D Occupancy Grid (RPLidar A2M8)")
axes[0].set_xlabel("X [m]")
axes[0].set_ylabel("Y [m]")
axes[0].grid(True, linestyle="--", alpha=0.35)
axes[0].set_aspect("equal")

# Panel Kanan: Proyeksi Irisan Rintangan 3D (Unitree Unilidar L1)
sc = axes[1].scatter(obs_3d[::2, 0], obs_3d[::2, 1], c=obs_3d[::2, 2], cmap="viridis", s=0.6, alpha=0.8)
for rid, r in rooms_4d.items():
    if r.get("calibrated"):
        axes[1].scatter(r["x"], r["y"], c="#ef4444", s=45, zorder=5)
        axes[1].annotate(rid, (r["x"], r["y"]), textcoords="offset points", xytext=(5, 5), fontsize=8, color="#b91c1c", fontweight="bold")
plt.colorbar(sc, ax=axes[1], fraction=0.046, pad=0.04, label="Ketinggian Z [m]")
axes[1].set_title("Proyeksi Peta 3D FAST-LIO (Z: 0.22–1.40 m)")
axes[1].set_xlabel("X [m]")
axes[1].set_ylabel("Y [m]")
axes[1].grid(True, linestyle="--", alpha=0.35)
axes[1].set_aspect("equal")

plt.tight_layout()
out_fig = os.path.join(BASE_DIR, "perbandingan_peta_2d_vs_3d.png")
plt.savefig(out_fig, dpi=300)
print(f"Grafik perbandingan disimpan ke: {out_fig}")