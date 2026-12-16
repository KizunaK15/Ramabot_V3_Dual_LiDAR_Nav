#!/usr/bin/env python3
import math
import os
import struct
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2


class LaserMapSaver(Node):
    def __init__(self, out_nav: str, out_raw: str):
        super().__init__('laser_map_saver')
        self.out_nav = out_nav
        self.out_raw = out_raw
        self.done = False
        self.sub = self.create_subscription(PointCloud2, '/Laser_map', self.cb, 10)
        self.get_logger().info('Menunggu topik /Laser_map dari FAST_LIO...')

    def _write_pcd(self, path: str, data_f4: np.ndarray):
        os.makedirs(os.path.dirname(path), exist_ok=True)
        hdr = (
            "# .PCD v0.7 - Point Cloud Data file format\nVERSION 0.7\n"
            "FIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\n"
            f"WIDTH {len(data_f4)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n"
            f"POINTS {len(data_f4)}\nDATA binary\n"
        ).encode('ascii')
        with open(path, 'wb') as f:
            f.write(hdr)
            f.write(data_f4.tobytes())

    def cb(self, msg: PointCloud2):
        if self.done:
            return
        n_pts = msg.width * msg.height
        if n_pts == 0:
            return

        off = {f.name: f.offset for f in msg.fields}
        if not {'x', 'y', 'z'}.issubset(off):
            return

        raw = np.frombuffer(msg.data, dtype=np.uint8).reshape(n_pts, msg.point_step)
        x = np.frombuffer(raw[:, off['x']:off['x'] + 4].tobytes(), dtype='<f4')
        y = np.frombuffer(raw[:, off['y']:off['y'] + 4].tobytes(), dtype='<f4')
        z = np.frombuffer(raw[:, off['z']:off['z'] + 4].tobytes(), dtype='<f4')
        inten = (
            np.frombuffer(raw[:, off['intensity']:off['intensity'] + 4].tobytes(), dtype='<f4')
            if 'intensity' in off else np.zeros_like(x)
        )

        finite = np.isfinite(x) & np.isfinite(y) & np.isfinite(z)
        if not np.any(finite):
            return

        all_pts = np.column_stack((x[finite], y[finite], z[finite], inten[finite])).astype('<f4')
        self._write_pcd(self.out_raw, all_pts)

        # Pertahankan 100% titik struktur ruangan & dinding pada pita Z in [0.08, 1.65] m
        nav_mask = (all_pts[:, 2] >= 0.08) & (all_pts[:, 2] <= 1.65)
        nav_pts = all_pts[nav_mask]
        if len(nav_pts) == 0:
            self.get_logger().warn('Tidak ada titik valid pada rentang Z=[0.08, 1.65] m.')
            return

        self._write_pcd(self.out_nav, nav_pts)
        self.done = True
        self.get_logger().info(
            f"Peta 3D tersimpan: {len(nav_pts)} titik (mentah: {len(all_pts)}) -> {self.out_nav}\n"
            f"  X: [{nav_pts[:,0].min():.2f}, {nav_pts[:,0].max():.2f}] m | "
            f"Y: [{nav_pts[:,1].min():.2f}, {nav_pts[:,1].max():.2f}] m | "
            f"Z: [{nav_pts[:,2].min():.2f}, {nav_pts[:,2].max():.2f}] m"
        )
        rclpy.shutdown()


def main():
    rclpy.init()
    maps_dir = os.path.expanduser('~/rama_nav_ws/src/rama_navigation/maps')
    out_nav = os.path.join(maps_dir, 'ramabot_fastlio_3d.pcd')
    out_raw = os.path.join(maps_dir, 'ramabot_lab_3d_raw.pcd')
    node = LaserMapSaver(out_nav, out_raw)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
