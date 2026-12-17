#!/usr/bin/env python3
"""NOVA 视觉节点：蓝方能量机关灯效识别、PnP 位姿解算、云台转角解算与开火控制。

数据流：
    /camera/image_raw + /camera/camera_info + /gimbal_to_vision
       -> HSV 灯效检测（4 条灯条 = PENDING，2 条 = ACTIVE）
       -> solvePnP 得到靶板位姿（tvec/rvec）+ 靶平面交点得到世界坐标
       -> 用图像时间戳对齐云台角、估计机关短时运动并外推到"弹丸到达时刻"
       -> 弹道解算（含重力补偿）-> /vision_to_gimbal（mode=1 瞄准 / 2 瞄准并开火）

输出（默认写在 --output 目录）：
    vision.csv   每次产出可执行指令时的位姿/转角/开火记录（旧版字段保持不变）
    frames.csv   每一帧的诊断记录（sim_s, age, 靶数, 待激活数, 是否有位姿/解, 是否开火）
                 用来区分"仿真没出图"还是"出图了但没算出解"，排查卡顿必备
"""
import argparse
import os
import csv
import math
from collections import deque
from pathlib import Path
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from cv_bridge import CvBridge
from sensor_msgs.msg import Image, CameraInfo
from robomini_interfaces.msg import GimbalToVision, VisionToGimbal
from vision_core import detect, pnp_pose, plane_position, aim, Motion, camera_pose

# 图像年龄门限（仿真时间，秒）。软件渲染/虚拟机出图很慢时，0.2 s 会整帧丢弃导致跟踪停摆；
# 跟踪放宽到 0.6 s，开火单独收紧到 0.25 s（宁可不打，也不打不准）。
STALE_PROCESS = 0.6
STALE_FIRE = 0.25


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class Vision(Node):
    def __init__(self, cfg):
        super().__init__('nova_vision')
        self.cfg = cfg
        self.bridge = CvBridge()
        self.k = self.d = self.gimbal = self.image = None
        self.feedback = deque(maxlen=400)
        self.motion = Motion()
        self.last_frame = -1.
        self.last_fire = -1e9
        self.last_seen = -1e9
        self.target_pos = None
        self.target_stamp = None
        self.target_valid = False
        self.pub = self.create_publisher(VisionToGimbal, '/vision_to_gimbal', 10)
        self.create_subscription(CameraInfo, '/camera/camera_info', self.on_info, qos_profile_sensor_data)
        self.create_subscription(Image, '/camera/image_raw', self.on_image, qos_profile_sensor_data)
        self.create_subscription(GimbalToVision, '/gimbal_to_vision', self.on_gimbal, 10)
        self.create_timer(0.02, self.tick)
        self.outdir = Path(cfg.output)
        self.outdir.mkdir(parents=True, exist_ok=True)
        self.log = open(self.outdir / 'vision.csv', 'w', newline='')
        self.writer = csv.writer(self.log)
        self.writer.writerow(['sim_s', 'tx_m', 'ty_m', 'tz_m', 'rx_rad', 'ry_rad', 'rz_rad',
                              'reproj_px', 'world_x', 'world_y', 'world_z', 'yaw_abs_rad',
                              'pitch_abs_rad', 'delta_yaw_rad', 'delta_pitch_rad', 'fire'])
        self.flog = open(self.outdir / 'frames.csv', 'w', newline='')
        self.fwriter = csv.writer(self.flog)
        self.fwriter.writerow(['sim_s', 'age_s', 'n_groups', 'n_pending', 'pose_ok',
                               'solution_ok', 'fire', 'note'])
        self.n_frames = 0
        self.debug_control = os.getenv('NOVA_CONTROL_LOG') == '1'
        self.control_log = None
        self.control_writer = None
        if self.debug_control:
            self.control_log = open(self.outdir / 'control.csv', 'w', newline='')
            self.control_writer = csv.writer(self.control_log)
            self.control_writer.writerow(['sim_s', 'image_sim_s', 'mode', 'yaw', 'pitch',
                                          'yaw_vel', 'pitch_vel', 'target_valid', 'target_sim_s'])
        self.frame_sink = cfg.frame_sink
        self.gui = self.frame_sink is None and bool(os.getenv('DISPLAY') or os.getenv('WAYLAND_DISPLAY'))
        if self.gui:
            cv2.namedWindow('vision', cv2.WINDOW_NORMAL)
            cv2.namedWindow('mask', cv2.WINDOW_NORMAL)
            cv2.resizeWindow('vision', 1100, 620)
        self.get_logger().info(f'BLUE side only; fire={cfg.fire}; press S to save image, Q to stop.')
        self.get_logger().info(f'stale limits: process {cfg.stale_process:.2f}s, fire {cfg.stale_fire:.2f}s')
        self.get_logger().info('Waiting for /clock, Image, CameraInfo and GimbalToVision...')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_info(self, m):
        self.k = np.array(m.k, np.float64).reshape(3, 3)
        self.d = np.array(m.d, np.float64) if len(m.d) else np.zeros(5)

    def on_image(self, m):
        self.image = m  # keep newest frame only; do not build an image backlog

    def on_gimbal(self, m):
        self.gimbal = m
        self.feedback.append((self.now(), m.yaw, m.pitch))

    def at_time(self, t):
        if not self.feedback:
            return None
        a = list(self.feedback)
        nearest = min(a, key=lambda x: abs(x[0] - t))
        if abs(nearest[0] - t) > 0.10:
            return None
        # Feedback has no header; receipt sim time is an approximation.
        for left, right in zip(a, a[1:]):
            if left[0] <= t <= right[0] and right[0] > left[0]:
                w = (t - left[0]) / (right[0] - left[0])
                return left[1] * (1-w) + right[1] * w, left[2] * (1-w) + right[2] * w
        return nearest[1], nearest[2]

    def command(self, yaw=None, pitch=None, fire=False,
                yaw_vel=0., pitch_vel=0., yaw_acc=0., pitch_acc=0.):
        m = VisionToGimbal()
        if self.gimbal is None:
            return
        m.mode = 2 if fire else 1
        m.yaw = float(self.gimbal.yaw if yaw is None else yaw)
        m.pitch = float(self.gimbal.pitch if pitch is None else pitch)
        # The simulator launcher accepts velocity/acceleration feedforward.  Use
        # the target-trajectory derivative so a tracking gimbal does not have to
        # build a steady-state position error while the rune is moving.
        m.yaw_vel = float(yaw_vel)
        m.pitch_vel = float(pitch_vel)
        m.yaw_acc = float(yaw_acc)
        m.pitch_acc = float(pitch_acc)
        self.pub.publish(m)
        if self.debug_control:
            now = self.now()
            self.control_writer.writerow([now, self.last_frame, m.mode, m.yaw, m.pitch,
                                          m.yaw_vel, m.pitch_vel, int(self.target_valid),
                                          self.target_stamp if self.target_stamp is not None else -1.])
            self.control_log.flush()

    def solve_target(self, stamp, pos, age, initial):
        """Return (aim solution, predicted target, horizon, speed) for one pose."""
        speed = max(1., float(self.gimbal.bullet_speed))
        first = aim(pos, speed, initial)
        if first is None:
            return None
        horizon = first[2] + max(age, 0.) + self.cfg.delay
        future = self.motion.predict(stamp, horizon)
        if future is None:
            return None
        solution = aim(future, speed, initial)
        if solution is None:
            return None
        return solution, future, horizon, speed

    def feedforward(self, stamp, horizon, initial, speed, solution):
        """Finite-difference the aim setpoint to obtain gimbal velocity feedforward."""
        dt = 0.02
        future = self.motion.predict(stamp, horizon + dt)
        if future is None:
            return 0., 0.
        later = aim(future, speed, initial)
        if later is None:
            return 0., 0.
        yaw_vel = (later[0] - solution[0] + math.pi) % (2. * math.pi) - math.pi
        yaw_vel /= dt
        pitch_vel = (later[1] - solution[1]) / dt
        if not (math.isfinite(yaw_vel) and math.isfinite(pitch_vel)):
            return 0., 0.
        if abs(yaw_vel) > 3. or abs(pitch_vel) > 3.:
            return 0., 0.
        return yaw_vel, pitch_vel

    def aim_continuously(self, now, age, feedback_age):
        """Keep aiming between camera frames using the latest target prediction."""
        if (not self.target_valid or self.target_pos is None or
                self.target_stamp is None or
                age > self.cfg.stale_process or feedback_age > self.cfg.stale_process):
            if now - self.last_seen > .15:
                self.command(0., .22)
            else:
                self.command()
            return
        initial = (self.gimbal.yaw, self.gimbal.pitch)
        solved = self.solve_target(self.target_stamp, self.target_pos, age, initial)
        if solved is None:
            return
        solution, _, horizon, speed = solved
        yaw_vel, pitch_vel = self.feedforward(
            self.target_stamp, horizon, initial, speed, solution)
        self.command(solution[0], solution[1], False, yaw_vel, pitch_vel)

    def frame_row(self, stamp, age, n_groups, n_pending, pose_ok, solution_ok, fire, note=''):
        """逐帧诊断记录：卡顿时靠它区分"没出图"还是"没算出解"。"""
        self.fwriter.writerow([stamp, round(age, 4), n_groups, n_pending,
                               pose_ok, solution_ok, fire, note])
        self.flog.flush()

    def tick(self):
        now = self.now()
        if self.image is None or self.k is None or self.gimbal is None:
            self.command()
            return
        stamp = seconds(self.image.header.stamp)
        age = now - stamp
        feedback_age = now - self.feedback[-1][0]
        if stamp == self.last_frame:
            # A stale/no-new image must never keep sending fire commands.
            if age > self.cfg.stale_process or feedback_age > self.cfg.stale_process:
                self.command()
                self.motion.reset()
                self.target_valid = False
            else:
                # Low frame rate is the main limitation of the software-rendered
                # VM.  Keep the gimbal tracking the target between frames.
                self.aim_continuously(now, age, feedback_age)
            return
        self.last_frame = stamp
        actual = self.at_time(stamp)
        if age < -.05 or age > self.cfg.stale_process or actual is None or feedback_age > self.cfg.stale_process:
            self.command()
            self.motion.reset()
            self.target_valid = False
            self.frame_row(stamp, age, -1, -1, 0, 0, 0, 'stale')
            return
        frame = self.bridge.imgmsg_to_cv2(self.image, desired_encoding='bgr8')
        mask, groups = detect(frame, self.k, self.cfg.vmin, self.cfg.smin,
                              self.cfg.blue_min, self.cfg.blue_max)
        pending = [g for g in groups if g['state'] == 'PENDING']
        self.n_frames += 1
        n_groups, n_pending = len(groups), len(pending)
        pose_ok = solution_ok = fired = 0
        note = ''
        for g in groups:
            p = g['centre'].astype(int)
            colour = (0, 255, 255) if g['state'] == 'PENDING' else (0, 255, 0)
            cv2.circle(frame, tuple(p), 36, colour, 2)
            cv2.putText(frame, g['state'], tuple(p + [25, 0]), cv2.FONT_HERSHEY_SIMPLEX, .6, colour, 2)
            for b in g['points'].astype(int):
                cv2.circle(frame, tuple(b), 4, (255, 255, 255), -1)
        lines = [f'BLUE side | fire enabled: {self.cfg.fire} | frame age: {age:.3f}s']
        solution = None
        if len(pending) == 1:
            g = pending[0]
            pose = pnp_pose(g['points'], self.k, self.d)
            pos = plane_position(g['centre'], self.k, self.d, *actual)
            if pose is not None and pos is not None and abs(math.hypot(pos[0], pos[2] - .928) - .35) < .10:
                pose_ok = 1
                self.last_seen = now
                self.target_pos = np.array(pos, float)
                self.target_stamp = stamp
                self.target_valid = True
                rv, tv, error = pose
                lines += [f'PnP t(m): {tv[0]:.3f}, {tv[1]:.3f}, {tv[2]:.3f} | reproj {error:.2f}px',
                          f'PnP r(rad): {rv[0]:.3f}, {rv[1]:.3f}, {rv[2]:.3f} (90deg symmetry)']
                self.motion.update(stamp, pos)
                initial = (self.gimbal.yaw, self.gimbal.pitch)
                solved = self.solve_target(stamp, pos, age, initial)
                if solved is not None:
                    solution, future, horizon, speed = solved
                if solution is not None:
                    solution_ok = 1
                    yaw, pitch, _ = solution
                    dy, dp = yaw - self.gimbal.yaw, pitch - self.gimbal.pitch
                    # 开火额外要求图像足够新：跟踪可以用旧帧，开火不行
                    fire = (self.cfg.fire and abs(dy) < .025 and abs(dp) < .025
                            and now - self.last_fire >= .36 and age < self.cfg.stale_fire)
                    yaw_vel, pitch_vel = self.feedforward(
                        stamp, horizon, initial, speed, solution)
                    self.command(yaw, pitch, fire, yaw_vel, pitch_vel)
                    if fire:
                        self.last_fire = now
                        fired = 1
                    lines += [f'ABS yaw/pitch: {math.degrees(yaw):.2f}, {math.degrees(pitch):.2f} deg',
                              f'TURN delta: {math.degrees(dy):.2f}, {math.degrees(dp):.2f} deg | FIRE {fire}']
                    self.writer.writerow([stamp, *tv, *rv, error, *pos, yaw, pitch, dy, dp, int(fire)])
                    self.log.flush()
                    # projected future hit point is distinct from current target
                    c, rcw = camera_pose(*actual)
                    optical = rcw.T @ (future - c)
                    if optical[2] > 0:
                        point, _ = cv2.projectPoints(optical.reshape(1, 3), np.zeros(3), np.zeros(3), self.k, self.d)
                        cv2.drawMarker(frame, tuple(point.reshape(2).astype(int)), (0, 0, 255), cv2.MARKER_CROSS, 20, 2)
                else:
                    note = 'no_solution'
            else:
                note = 'rejected'
                self.motion.reset()
                self.target_valid = False
                lines += ['Rejected: pose or world circle check failed; NO FIRE']
        else:
            note = 'pending_count'
            self.motion.reset()
            self.target_valid = False
            lines += [f'Expected ONE pending, found {len(pending)}; NO FIRE']
        if solution is None:
            # Hold last view when target disappears. Home upward quickly: 3 s 换靶窗口里
            # 0.5 s 太贵，0.15 s 就开始回"看全场"的位姿。
            if now - self.last_seen > .15:
                self.command(0., .22)
            else:
                self.command()
        for i, line in enumerate(lines):
            cv2.putText(frame, line, (15, 28 + i * 28), cv2.FONT_HERSHEY_SIMPLEX, .6, (0, 0, 0), 4)
            cv2.putText(frame, line, (15, 28 + i * 28), cv2.FONT_HERSHEY_SIMPLEX, .6, (255, 255, 255), 1)
        self.frame_row(stamp, age, n_groups, n_pending, pose_ok, solution_ok, fired, note)
        if self.frame_sink is not None:
            self.frame_sink(stamp, frame)
        if self.gui:
            cv2.imshow('vision', frame)
            cv2.imshow('mask', mask)
            key = cv2.waitKey(1) & 0xff
            if key in (ord('s'), ord('S')):
                cv2.imwrite(str(self.outdir / f'vision_{stamp:.3f}.png'), frame)
                cv2.imwrite(str(self.outdir / f'mask_{stamp:.3f}.png'), mask)
            if key in (ord('q'), ord('Q')):
                raise KeyboardInterrupt

    def close(self):
        if rclpy.ok():
            self.command()
        self.log.close()
        self.flog.close()
        if self.debug_control:
            self.control_log.close()
        if self.gui:
            cv2.destroyAllWindows()
        print(f'processed {self.n_frames} frames; logs in {self.outdir}', flush=True)


def main(*, frame_sink=None):
    parser = argparse.ArgumentParser()
    parser.add_argument('--fire', action='store_true', help='enable simulated firing')
    parser.add_argument('--vmin', type=int, default=100)
    parser.add_argument('--smin', type=int, default=110)
    parser.add_argument('--blue-min', type=int, default=90)
    parser.add_argument('--blue-max', type=int, default=135)
    parser.add_argument('--delay', type=float, default=.06, help='extra control delay, sim seconds')
    parser.add_argument('--stale-process', type=float, default=STALE_PROCESS,
                        help='max image age still used for tracking (s)')
    parser.add_argument('--stale-fire', type=float, default=STALE_FIRE,
                        help='max image age still allowed to fire (s)')
    parser.add_argument('--output', default='evidence/vision')
    parser.set_defaults(frame_sink=frame_sink)
    cfg, ros_args = parser.parse_known_args()
    rclpy.init(args=ros_args)
    node = Vision(cfg)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
