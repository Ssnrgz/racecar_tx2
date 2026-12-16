#!/usr/bin/env python3
"""A/B EKF Comparison Analyzer (with wheel odom vs without wheel odom).

Run alongside `ros2 launch racecar_bringup ekf_ab_replay.launch.py` and
`ros2 bag play <bag> --clock`. Automatically prints a detailed metrics table
when playback ends (3s idle timeout) or on Ctrl+C, and saves CSV to
/home/jetson/ekf_ab_results.csv.
"""
import csv
import math
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data


def quat_to_yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap_angle(a):
    return math.atan2(math.sin(a), math.cos(a))


class EkfABAnalyzer(Node):
    def __init__(self):
        super().__init__('ekf_ab_analyzer')
        self.declare_parameter('idle_timeout_sec', 3.0)
        self.idle_timeout = float(self.get_parameter('idle_timeout_sec').value)

        self.series = {
            'ekf_with_wheel': [],
            'ekf_no_wheel': [],
            'wheel_raw': [],
            'rf2o_raw': [],
            'amcl_ref': [],
        }
        self.last_wall_rx = None

        topics = [
            ('/odometry/ekf_with_wheel', 'ekf_with_wheel'),
            ('/odometry/ekf_no_wheel', 'ekf_no_wheel'),
            ('/wheel/odometry', 'wheel_raw'),
            ('/odom_rf2o', 'rf2o_raw'),
        ]
        for topic, key in topics:
            self.create_subscription(Odometry, topic, self._make_odom_cb(key), qos_profile_sensor_data)

        self.create_subscription(
            PoseWithCovarianceStamped, '/amcl_pose', self._amcl_cb, qos_profile_sensor_data
        )
        print('Listening for bag replay... Play your bag with `--clock` (Ctrl+C to finish early).', flush=True)

    def _make_odom_cb(self, key):
        def cb(msg: Odometry):
            t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            p = msg.pose.pose.position
            yaw = quat_to_yaw(msg.pose.pose.orientation)
            vx = msg.twist.twist.linear.x
            vyaw = msg.twist.twist.angular.z
            self.series[key].append((t, p.x, p.y, yaw, vx, vyaw))
            self.last_wall_rx = time.monotonic()
        return cb

    def _amcl_cb(self, msg: PoseWithCovarianceStamped):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        p = msg.pose.pose.position
        yaw = quat_to_yaw(msg.pose.pose.orientation)
        self.series['amcl_ref'].append((t, p.x, p.y, yaw, 0.0, 0.0))
        self.last_wall_rx = time.monotonic()


def summarize(samples):
    if len(samples) < 2:
        return None
    t0, x0, y0, yaw0, _, _ = samples[0]
    t1, x1, y1, yaw1, _, _ = samples[-1]
    dur = max(t1 - t0, 1e-6)
    hz = (len(samples) - 1) / dur

    path_len = 0.0
    max_vx = 0.0
    dvx_sq = []
    for i in range(1, len(samples)):
        _, px, py, _, pvx, _ = samples[i - 1]
        ti, cx, cy, _, cvx, _ = samples[i]
        dt = ti - samples[i - 1][0]
        path_len += math.hypot(cx - px, cy - py)
        max_vx = max(max_vx, abs(cvx))
        if dt > 1e-4:
            dvx_sq.append(((cvx - pvx) / dt) ** 2)

    loop_err_m = math.hypot(x1 - x0, y1 - y0)
    loop_yaw_deg = math.degrees(abs(wrap_angle(yaw1 - yaw0)))
    accel_rms = math.sqrt(sum(dvx_sq) / len(dvx_sq)) if dvx_sq else 0.0
    return dict(
        count=len(samples),
        hz=hz,
        dur=dur,
        path_len=path_len,
        loop_err_cm=loop_err_m * 100.0,
        loop_yaw_deg=loop_yaw_deg,
        max_vx=max_vx,
        accel_rms=accel_rms,
    )


def pairwise_diff(a, b):
    if len(a) < 2 or len(b) < 2:
        return None
    j = 0
    pos_errs = []
    yaw_errs = []
    vx_errs = []
    for ta, xa, ya, yawa, vxa, _ in a:
        while j + 1 < len(b) and abs(b[j + 1][0] - ta) <= abs(b[j][0] - ta):
            j += 1
        tb, xb, yb, yawb, vxb, _ = b[j]
        if abs(tb - ta) <= 0.05:
            pos_errs.append(math.hypot(xa - xb, ya - yb))
            yaw_errs.append(abs(math.degrees(wrap_angle(yawa - yawb))))
            vx_errs.append(abs(vxa - vxb))
    if not pos_errs:
        return None
    rmse_pos = math.sqrt(sum(e * e for e in pos_errs) / len(pos_errs))
    rmse_yaw = math.sqrt(sum(e * e for e in yaw_errs) / len(yaw_errs))
    rmse_vx = math.sqrt(sum(e * e for e in vx_errs) / len(vx_errs))
    return dict(
        matched=len(pos_errs),
        rmse_pos_cm=rmse_pos * 100.0,
        max_pos_cm=max(pos_errs) * 100.0,
        rmse_yaw_deg=rmse_yaw,
        max_yaw_deg=max(yaw_errs),
        rmse_vx=rmse_vx,
    )


def save_csv(series, out_path='/home/jetson/ekf_ab_results.csv'):
    with open(out_path, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['source', 't', 'x', 'y', 'yaw_rad', 'vx', 'vyaw'])
        for name, rows in series.items():
            for row in rows:
                w.writerow([name, *row])
    return out_path


def main():
    rclpy.init()
    node = EkfABAnalyzer()
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            if node.last_wall_rx is not None:
                if time.monotonic() - node.last_wall_rx >= node.idle_timeout:
                    print('\nBag playback finished (idle timeout). Computing report...', flush=True)
                    break
    except KeyboardInterrupt:
        print('\nInterrupted. Computing report...', flush=True)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    print('\n==================== EKF A/B COMPARISON REPORT ====================')
    header = f"{'Source':16s} | {'Msgs':>5s} | {'Hz':>5s} | {'Path(m)':>7s} | {'LoopErr(cm)':>11s} | {'LoopYaw(deg)':>12s} | {'MaxVx':>5s} | {'AccelRMS':>8s}"
    print(header)
    print('-' * len(header))
    for key in ('ekf_with_wheel', 'ekf_no_wheel', 'wheel_raw', 'rf2o_raw', 'amcl_ref'):
        s = summarize(node.series[key])
        if not s:
            print(f'{key:16s} | NO DATA')
            continue
        print(
            f"{key:16s} | {s['count']:5d} | {s['hz']:5.1f} | {s['path_len']:7.2f} | "
            f"{s['loop_err_cm']:11.1f} | {s['loop_yaw_deg']:12.2f} | {s['max_vx']:5.2f} | {s['accel_rms']:8.2f}"
        )

    diff = pairwise_diff(node.series['ekf_with_wheel'], node.series['ekf_no_wheel'])
    if diff:
        print('\n--- Pairwise Difference (ekf_with_wheel vs ekf_no_wheel) ---')
        print(
            f"Matched samples: {diff['matched']} | "
            f"Pos RMSE: {diff['rmse_pos_cm']:.1f} cm (Max: {diff['max_pos_cm']:.1f} cm) | "
            f"Yaw RMSE: {diff['rmse_yaw_deg']:.2f} deg (Max: {diff['max_yaw_deg']:.2f} deg) | "
            f"Vx RMSE: {diff['rmse_vx']:.3f} m/s"
        )

    out_csv = save_csv(node.series)
    print(f'\nSaved raw trajectories to: {out_csv}')
    print('===================================================================')


if __name__ == '__main__':
    main()
