"""区間ごとの指令方向、速度ベクトル、固定した計画経路に対する誤差を集計する。"""

import math

import numpy as np


def segment_distance(x, y, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    u, v = x - a[0], y - a[1]
    square = dx * dx + dy * dy
    t = max(0, min(1, (u * dx + v * dy) / square)) if square else 0
    return math.hypot(u - t * dx, v - t * dy)


class Accuracy:
    def __init__(self, stages, stage, circular=False):
        start = stages[stage - 2][0][-1] if stage > 1 else (0.0, 0.0)
        self.points = [start, *stages[stage - 1][0]]
        self.circular = circular
        self.path = []
        self.angles = []
        self.vector = []

    def distance(self, x, y):
        if self.circular:
            # 中心(0, R)、始点(0, 0)から反時計回り270度。残りの象限は端点まで測る。
            radius = -self.points[-1][0]
            if x < 0 and y < radius:
                return min(math.hypot(x, y), math.hypot(x + radius, y - radius))
            return abs(math.hypot(x, y - radius) - radius)
        return min(
            segment_distance(x, y, a, b) for a, b in zip(self.points, self.points[1:])
        )

    def sample(self, x, y, vx, vy, speed, direction):
        distance = self.distance(x, y) * 1000
        self.path.append(distance)
        # Mainの加速度制限前に受けた極座標指令を比較基準とする。
        direction = round(direction * 1000) * 0.001
        speed = round(speed * 1000) * 0.001
        c, s = math.cos(direction), math.sin(direction)
        along, cross = vx * c + vy * s, vy * c - vx * s
        error = math.hypot(along - speed, cross)
        self.vector.append(error)
        angle = None
        if speed >= 0.1 and math.hypot(vx, vy) >= 0.1:
            angle = abs(math.degrees(math.atan2(cross, along)))
            self.angles.append(angle)
        return distance, angle, error

    def summary(self):
        return {
            "direction_mae_deg": float(np.mean(self.angles)) if self.angles else None,
            "direction_p95_deg": float(np.percentile(self.angles, 95))
            if self.angles
            else None,
            "direction_coverage": len(self.angles) / len(self.path),
            "path_rms_mm": math.sqrt(np.mean(np.square(self.path))),
            "path_p95_mm": float(np.percentile(self.path, 95)),
            "path_max_mm": max(self.path),
            "vector_rms_mps": math.sqrt(np.mean(np.square(self.vector))),
        }
