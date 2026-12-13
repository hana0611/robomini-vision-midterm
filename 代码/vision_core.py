"""Pure vision / geometry; no ROS, no referee truth inputs. SI units throughout."""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'build'))
try:
    import nova_cv
except ImportError as exc:
    raise ImportError('请先在项目根目录运行 bash scripts/build_cpp.sh，使用系统 Python。') from exc
import cv2
import numpy as np

BAR_RADIUS = 0.0475  # bar centre to target centre, metres, from supplied sim SDF
AXIS = np.array([0.0, -0.123, 0.928])  # visible LED plane (blue)


def rotation(yaw, pitch):
    cy, sy, cp, sp = math.cos(yaw), math.sin(yaw), math.cos(pitch), math.sin(pitch)
    return np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1.]]) @ np.array(
        [[1., 0, 0], [0, cp, -sp], [0, sp, cp]])


def camera_pose(yaw, pitch):
    r = rotation(yaw, pitch)
    pivot = np.array([0., -2.07, 0.495])
    c = pivot + r @ np.array([0., 0.036, 0.075])
    # OpenCV optical: right, down, forward -> model: +X, -Z, +Y
    rcw = r @ np.array([[1., 0, 0], [0, 0, 1.], [0, -1., 0]])
    return c, rcw


def plane_position(uv, k, d, yaw, pitch):
    c, rcw = camera_pose(yaw, pitch)
    xy = cv2.undistortPoints(np.array(uv, np.float64).reshape(1, 1, 2), k, d)[0, 0]
    ray = rcw @ np.array([xy[0], xy[1], 1.])
    if abs(ray[1]) < 1e-5:
        return None
    scale = (AXIS[1] - c[1]) / ray[1]
    return c + scale * ray if scale > 0 else None


def detect(image, k, vmin=100, smin=110, blue_min=90, blue_max=135):
    """Return the binary mask and classified light groups from the C++ extension."""
    return nova_cv.detect(np.ascontiguousarray(image), float(k[0, 0]),
                          vmin, smin, blue_min, blue_max)


def pnp_pose(points, k, d):
    """Rotation is defined modulo 90 degrees because the four lights are symmetric."""
    return nova_cv.pose(points, k, np.zeros(5) if d is None else d, BAR_RADIUS)


def aim(target, speed=12., initial=(0., 0.)):
    """Iterate muzzle position and the low-arc gravity-compensated solution."""
    y, p = initial
    target = np.asarray(target, float)
    for _ in range(5):
        r = rotation(y, p)
        muzzle = np.array([0., -2.07, 0.495]) + r @ np.array([0., 0.120, 0.])
        dx, dy, dz = target - muzzle
        dist = math.hypot(dx, dy)
        disc = speed ** 4 - 9.81 * (9.81 * dist * dist + 2 * dz * speed * speed)
        if disc < 0 or dist < 0.01:
            return None
        y = math.atan2(-dx, dy)
        p = math.atan((speed * speed - math.sqrt(disc)) / (9.81 * dist))
    if not (-math.pi / 2 < y < math.pi / 2 and math.radians(-10) < p < math.pi / 4):
        return None
    return y, p, dist / (speed * math.cos(p))


class Motion:
    """Estimate phase speed/acceleration from IMAGE positions, never /rune/state."""
    def __init__(self):
        self.samples = []

    def reset(self):
        self.samples.clear()

    def update(self, t, position):
        angle = math.atan2(position[2] - AXIS[2], position[0] - AXIS[0])
        if self.samples:
            dt = t - self.samples[-1][0]
            diff = math.atan2(math.sin(angle - self.samples[-1][1]), math.cos(angle - self.samples[-1][1]))
            # 帧间隔门限放宽到 1.2 s：软件渲染/卡顿下 0.25 s 会不断清空样本，
            # 换靶由角度跳变判据（0.20 + 3*dt）负责，不必依赖帧间隔。
            if dt <= 0 or dt > 1.2 or abs(diff) > 0.20 + 3 * dt:
                self.reset()
            else:
                angle = self.samples[-1][1] + diff
        self.samples.append((t, angle))
        # 0.45 s 滑动窗口；但至少保留最近 4 个样本，保证低帧率/丢帧后还能给出预测
        recent = [(s, a) for s, a in self.samples if t - s < 0.45]
        if len(recent) < 4:
            recent = self.samples[-4:]
        self.samples = recent

    def predict(self, t, horizon):
        # 3 个样本 / 0.06 s 即可给出一次外推（原来是 5 个 / 0.12 s，低帧率下太慢）
        if len(self.samples) < 3 or self.samples[-1][0] - self.samples[0][0] < 0.06:
            return None
        ts, aa = np.array(self.samples).T
        degree = 2 if ts[-1] - ts[0] >= 0.25 and len(ts) >= 8 else 1
        coeff = np.polyfit(ts - t, aa, degree)
        velocity = float(np.polyval(np.polyder(coeff), 0))
        if abs(velocity) > 3.5:
            return None
        phase = float(np.polyval(coeff, horizon))
        radius = 0.35
        return AXIS + np.array([radius * math.cos(phase), 0., radius * math.sin(phase)])
