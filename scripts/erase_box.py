#!/usr/bin/env python3
import argparse, os, shutil
import numpy as np
from clean_pcd_map import load_binary_pcd, save_binary_pcd

p = argparse.ArgumentParser()
p.add_argument('--xmin', type=float, required=True)
p.add_argument('--xmax', type=float, required=True)
p.add_argument('--ymin', type=float, required=True)
p.add_argument('--ymax', type=float, required=True)
args = p.parse_args()

maps_dir = os.path.expanduser('~/rama_nav_ws/src/rama_navigation/maps')
out_src = os.path.join(maps_dir, 'ramabot_fastlio_3d.pcd')
out_clean = os.path.join(maps_dir, 'floor3_final/ramabot_fastlio_3d_pass2_clean.pcd')
out_inst = os.path.expanduser('~/rama_nav_ws/install/rama_navigation/share/rama_navigation/maps/ramabot_fastlio_3d.pcd')

pts = load_binary_pcd(out_src)
in_box = (
    (pts[:, 0] >= min(args.xmin, args.xmax)) & (pts[:, 0] <= max(args.xmin, args.xmax)) &
    (pts[:, 1] >= min(args.ymin, args.ymax)) & (pts[:, 1] <= max(args.ymin, args.ymax))
)
pts_new = pts[~in_box]
save_binary_pcd(out_src, pts_new)
shutil.copy2(out_src, out_clean)
if os.path.exists(os.path.dirname(out_inst)):
    shutil.copy2(out_src, out_inst)
print(f"Dihapus {int(np.sum(in_box))} titik dalam kotak -> sisa {len(pts_new)} titik.")
