#!/usr/bin/env python3
import math
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, LaserScan, PointCloud2
import tf2_ros


class ScanBodyFilter(Node):
    def __init__(self):
        super().__init__('scan_body_filter')
        self.declare_parameter('body_min_x', -0.38)
        self.declare_parameter('body_max_x', 0.46)
        self.declare_parameter('body_half_y', 0.28)
        self.declare_parameter('body_max_z', 1.66)
        self.declare_parameter('ground_z_min', 0.18)
        self.declare_parameter('ceiling_z_max', 1.65)
        self.declare_parameter('min_range', 0.45)
        self.declare_parameter('max_range', 12.0)
        self.declare_parameter('odom_yaw_blend', 0.0)
        self.declare_parameter('calib_samples', 250)

        self.body_min_x = float(self.get_parameter('body_min_x').value)
        self.body_max_x = float(self.get_parameter('body_max_x').value)
        self.body_half_y = float(self.get_parameter('body_half_y').value)
        self.body_max_z = float(self.get_parameter('body_max_z').value)
        self.ground_z_min = float(self.get_parameter('ground_z_min').value)
        self.ceiling_z_max = float(self.get_parameter('ceiling_z_max').value)
        self.min_range_sq = float(self.get_parameter('min_range').value) ** 2
        self.max_range_sq = float(self.get_parameter('max_range').value) ** 2
        self.odom_yaw_blend = float(self.get_parameter('odom_yaw_blend').value)
        self.calib_target = int(self.get_parameter('calib_samples').value)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self._tf_cache = {}
        self._cached_offsets = None
        self._cached_step = None

        # State kalibrasi stasioner & penyelarasan odometri
        self.R_level = np.eye(3, dtype=np.float32)
        self.gyro_bias = np.zeros(3, dtype=np.float32)
        self.calib_acc = []
        self.calib_gyr = []
        self.calibrated = False

        self.odom_vx = 0.0
        self.odom_wz = 0.0
        self.odom_received = False
        self.last_diag_t = self.get_clock().now()

        self.odom_sub = self.create_subscription(
            Odometry, '/odom', self.odom_cb, 20
        )
        self.imu_sub = self.create_subscription(
            Imu, '/unilidar/imu', self.imu_cb, qos_profile_sensor_data
        )
        self.imu_pub = self.create_publisher(
            Imu, '/unilidar/imu_aligned', 200
        )
        self.cloud_sub = self.create_subscription(
            PointCloud2, '/unilidar/cloud', self.cloud_cb, qos_profile_sensor_data
        )
        self.cloud_pub = self.create_publisher(
            PointCloud2, '/unilidar/cloud_filtered', qos_profile_sensor_data
        )
        self.scan_sub = self.create_subscription(
            LaserScan, '/scan_raw', self.scan_cb, qos_profile_sensor_data
        )
        self.scan_pub = self.create_publisher(
            LaserScan, '/scan', qos_profile_sensor_data
        )

        self.get_logger().info(
            'Penyelaras 3D LiDAR + IMU + Odometri aktif (target frame: base_footprint). '
            'Tahan robot diam ~2 detik untuk kalibrasi gravitasi & bias giroskop...'
        )

    def odom_cb(self, msg: Odometry):
        self.odom_vx = float(msg.twist.twist.linear.x)
        self.odom_wz = float(msg.twist.twist.angular.z)
        self.odom_received = True

    def _is_stationary(self) -> bool:
        if not self.odom_received:
            return True
        return abs(self.odom_vx) < 0.004 and abs(self.odom_wz) < 0.004

    def _get_tf_matrix(self, source_frame: str):
        if source_frame in self._tf_cache:
            return self._tf_cache[source_frame]
        try:
            tf_msg = self.tf_buffer.lookup_transform(
                'base_footprint', source_frame, rclpy.time.Time()
            )
            tr = tf_msg.transform.translation
            q = tf_msg.transform.rotation
            qx, qy, qz, qw = q.x, q.y, q.z, q.w
            xx, yy, zz = qx * qx, qy * qy, qz * qz
            xy, xz, yz = qx * qy, qx * qz, qy * qz
            wx, wy, wz = qw * qx, qw * qy, qw * qz
            R = np.array([
                [1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz),       2.0 * (xz + wy)],
                [2.0 * (xy + wz),       1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx)],
                [2.0 * (xz - wy),       2.0 * (yz + wx),       1.0 - 2.0 * (xx + yy)]
            ], dtype=np.float32)
            t = np.array([tr.x, tr.y, tr.z], dtype=np.float32)
            self._tf_cache[source_frame] = (R, t)
            return self._tf_cache[source_frame]
        except Exception:
            return None

    def _compute_level_rotation(self, g_vec: np.ndarray) -> np.ndarray:
        norm = float(np.linalg.norm(g_vec))
        if norm < 1e-3:
            return np.eye(3, dtype=np.float32)
        g_hat = g_vec / norm
        z_axis = np.array([0.0, 0.0, 1.0], dtype=np.float32)
        v = np.cross(g_hat, z_axis)
        s = float(np.linalg.norm(v))
        c = float(np.dot(g_hat, z_axis))
        tilt_deg = math.degrees(math.acos(np.clip(c, -1.0, 1.0)))
        if tilt_deg > 15.0 or s < 1e-6:
            return np.eye(3, dtype=np.float32)
        vx = np.array([
            [0.0, -v[2], v[1]],
            [v[2], 0.0, -v[0]],
            [-v[1], v[0], 0.0]
        ], dtype=np.float32)
        R = np.eye(3, dtype=np.float32) + vx + (vx @ vx) * ((1.0 - c) / (s * s))
        return R

    def imu_cb(self, msg: Imu):
        tf_mat = self._get_tf_matrix(msg.header.frame_id or 'unilidar_imu')
        if tf_mat is None:
            return
        R_bi, t_bi = tf_mat

        acc_raw = np.array([
            msg.linear_acceleration.x,
            msg.linear_acceleration.y,
            msg.linear_acceleration.z
        ], dtype=np.float32)
        gyr_raw = np.array([
            msg.angular_velocity.x,
            msg.angular_velocity.y,
            msg.angular_velocity.z
        ], dtype=np.float32)

        acc_base = R_bi @ acc_raw
        gyr_base = R_bi @ gyr_raw

        if not self.calibrated:
            if self._is_stationary():
                self.calib_acc.append(acc_base)
                self.calib_gyr.append(gyr_base)
                if len(self.calib_acc) >= self.calib_target:
                    mean_acc = np.mean(self.calib_acc, axis=0)
                    self.gyro_bias = np.mean(self.calib_gyr, axis=0)
                    self.R_level = self._compute_level_rotation(mean_acc)
                    self.gyro_bias = self.R_level @ self.gyro_bias
                    tilt = math.degrees(math.acos(np.clip(
                        float(mean_acc[2] / max(np.linalg.norm(mean_acc), 1e-6)), -1.0, 1.0
                    )))
                    self.calibrated = True
                    self.get_logger().info(
                        f'Kalibrasi IMU-Base selesai: koreksi tilt={tilt:.2f} deg | '
                        f'gyro_bias=[{self.gyro_bias[0]:.4f}, {self.gyro_bias[1]:.4f}, {self.gyro_bias[2]:.4f}] rad/s'
                    )
            return

        acc_lvl = self.R_level @ acc_base
        gyr_lvl = (self.R_level @ gyr_base) - self.gyro_bias

        # Kompensasi percepatan sentripetal akibat lever-arm sensor (x=0.40 m)
        centripetal = np.cross(gyr_lvl, np.cross(gyr_lvl, t_bi))
        acc_corr = acc_lvl - centripetal

        # Zero-Velocity Update (ZUPT) & Penyelarasan Yaw dengan /odom M5Stack
        if self._is_stationary():
            self.gyro_bias = 0.995 * self.gyro_bias + 0.005 * (self.R_level @ gyr_base)
            gyr_lvl[:] = 0.0
        elif self.odom_received:
            wz_imu = float(gyr_lvl[2])
            if abs(self.odom_wz) > 0.03 and abs(wz_imu) > 0.03 and (self.odom_wz * wz_imu) < 0.0:
                self.get_logger().warn(
                    f'Arah yaw berlawanan! wz_imu={wz_imu:.3f} vs wz_odom={self.odom_wz:.3f} (cek invert_yaw)',
                    throttle_duration_sec=3.0
                )
            else:
                b = self.odom_yaw_blend
                gyr_lvl[2] = (1.0 - b) * wz_imu + b * self.odom_wz

        now = self.get_clock().now()
        if (now - self.last_diag_t).nanoseconds > 2_500_000_000 and not self._is_stationary():
            self.last_diag_t = now
            self.get_logger().info(
                f'Align Check -> wz_imu_aligned={gyr_lvl[2]:.3f} rad/s | wz_odom={self.odom_wz:.3f} rad/s'
            )

        out = Imu()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = 'base_footprint'
        out.orientation = msg.orientation
        out.orientation_covariance = msg.orientation_covariance
        out.angular_velocity.x = float(gyr_lvl[0])
        out.angular_velocity.y = float(gyr_lvl[1])
        out.angular_velocity.z = float(gyr_lvl[2])
        out.angular_velocity_covariance = msg.angular_velocity_covariance
        out.linear_acceleration.x = float(acc_corr[0])
        out.linear_acceleration.y = float(acc_corr[1])
        out.linear_acceleration.z = float(acc_corr[2])
        out.linear_acceleration_covariance = msg.linear_acceleration_covariance
        self.imu_pub.publish(out)

    def _get_xyz_offsets(self, msg: PointCloud2):
        if self._cached_offsets is not None and self._cached_step == msg.point_step:
            return self._cached_offsets
        offsets = {f.name: f.offset for f in msg.fields}
        if not {'x', 'y', 'z'}.issubset(offsets):
            return None
        self._cached_offsets = (offsets['x'], offsets['y'], offsets['z'])
        self._cached_step = msg.point_step
        return self._cached_offsets

    def cloud_cb(self, msg: PointCloud2):
        if not self.calibrated:
            return
        n_pts = msg.width * msg.height
        if n_pts == 0:
            return

        tf_mat = self._get_tf_matrix(msg.header.frame_id)
        xyz_off = self._get_xyz_offsets(msg)
        if tf_mat is None or xyz_off is None:
            return

        R_bl, t_bl = tf_mat
        R_total = self.R_level @ R_bl
        t_total = self.R_level @ t_bl
        ox, oy, oz = xyz_off

        raw = np.frombuffer(msg.data, dtype=np.uint8).reshape(n_pts, msg.point_step)
        pts = np.column_stack((
            np.ndarray((n_pts,), dtype='<f4', buffer=msg.data, offset=ox, strides=(msg.point_step,)),
            np.ndarray((n_pts,), dtype='<f4', buffer=msg.data, offset=oy, strides=(msg.point_step,)),
            np.ndarray((n_pts,), dtype='<f4', buffer=msg.data, offset=oz, strides=(msg.point_step,)),
        ))

        finite_mask = np.isfinite(pts).all(axis=1)
        pts_base = np.ascontiguousarray(pts @ R_total.T + t_total, dtype='<f4')

        in_body = (
            (pts_base[:, 0] >= self.body_min_x) & (pts_base[:, 0] <= self.body_max_x) &
            (np.abs(pts_base[:, 1]) <= self.body_half_y) &
            (pts_base[:, 2] >= 0.0) & (pts_base[:, 2] <= self.body_max_z)
        )
        in_height = (pts_base[:, 2] >= self.ground_z_min) & (pts_base[:, 2] <= self.ceiling_z_max)
        r_sq = pts_base[:, 0] ** 2 + pts_base[:, 1] ** 2
        in_range = (r_sq >= self.min_range_sq) & (r_sq <= self.max_range_sq)

        keep_mask = finite_mask & (~in_body) & in_height & in_range

        # Tulis koordinat base_footprint ke buffer biner dengan menjaga field ring & time
        kept = raw[keep_mask].copy()
        pts_kept = np.ascontiguousarray(pts_base[keep_mask], dtype='<f4')
        kept[:, ox:ox + 4] = pts_kept[:, 0:1].view(np.uint8)
        kept[:, oy:oy + 4] = pts_kept[:, 1:2].view(np.uint8)
        kept[:, oz:oz + 4] = pts_kept[:, 2:3].view(np.uint8)

        out = PointCloud2()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = 'base_footprint'
        out.height = 1
        out.width = int(kept.shape[0])
        out.fields = msg.fields
        out.is_bigendian = msg.is_bigendian
        out.point_step = msg.point_step
        out.row_step = out.width * msg.point_step
        out.is_dense = True
        out.data = kept.tobytes()
        self.cloud_pub.publish(out)

    def scan_cb(self, msg: LaserScan):
        filtered = list(msg.ranges)
        angle = msg.angle_min
        for i, r in enumerate(filtered):
            if math.isfinite(r) and msg.range_min <= r <= msg.range_max:
                x = r * math.cos(angle)
                y = r * math.sin(angle)
                if (self.body_min_x <= x <= self.body_max_x) and (abs(y) <= self.body_half_y):
                    filtered[i] = float('inf')
            angle += msg.angle_increment
        msg.ranges = filtered
        self.scan_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = ScanBodyFilter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
