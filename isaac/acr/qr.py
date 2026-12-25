"""바닥 QR: 맵에 놓인 위치를 찾고, 그 위를 지나는 로봇의 위치를 읽는다."""
import random

import numpy as np

QR = "/World/Zone/Qr"
READ_R = 0.10       # 로봇 중심이 이 거리 안에 오면 읽을 수 있다 (바닥을 보는 카메라의 시야)


def find_qr(stage):
    """맵에 있는 QR 위치 [(x, y)]"""
    from pxr import UsdGeom
    return [(p[0], p[1]) for p in UsdGeom.PointInstancer.Get(stage, QR).GetPositionsAttr().Get()]


class Reader:
    """바닥을 보는 카메라. QR 위를 지날 때 읽은 위치에 오차를 섞어 돌려준다. 영상은 만들지 않는다"""

    def __init__(self, points, pos_sd, yaw_sd, seed):
        self.points, self.pos_sd, self.yaw_sd = np.array(points), pos_sd, yaw_sd
        self.rng = random.Random(seed)

    def read(self, pose):
        """실제 위치 pose 에서 QR 이 보이면 거기서 계산한 로봇의 (x, y, 방향), 안 보이면 None"""
        x, y, yaw = pose
        if np.min(np.sum((self.points - (x, y)) ** 2, axis=1)) > READ_R ** 2:
            return None
        g = self.rng.gauss
        return x + g(0, self.pos_sd), y + g(0, self.pos_sd), yaw + g(0, self.yaw_sd)
