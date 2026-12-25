"""바닥 QR: 어디에 놓을지 정하고, 맵에 놓인 위치를 읽는다."""
import math
import random

QR = "/World/Zone/Qr"
READ_R = 0.10       # 로봇 중심이 이 거리 안에 오면 읽을 수 있다 (바닥을 보는 카메라의 시야)


def lay(stops, lines, spacing=1.0):
    """멈추거나 도는 자리 stops 와 길 lines [(시작, 끝)] 위에 spacing 보다 멀지 않게 QR 을 놓을 위치.
    가까운 두 자리는 QR 하나를 같이 쓴다"""
    points = []

    def put(p):
        if all(math.dist(p, q) > READ_R for q in points):
            points.append(p)
    for p in stops:
        put(p)
    for (x0, y0), (x1, y1) in lines:
        n = math.dist((x0, y0), (x1, y1))
        ux, uy = (x1 - x0) / n, (y1 - y0) / n
        # 이 길에서 이미 읽을 수 있는 QR 사이를 같은 간격으로 채운다
        on = [(x - x0) * ux + (y - y0) * uy for x, y in points if abs((y - y0) * ux - (x - x0) * uy) <= READ_R]
        on = sorted([0.0, n] + [a for a in on if 0 < a < n])
        for a, b in zip(on, on[1:]):
            parts = math.ceil((b - a) / spacing - 0.01)
            for i in range(1, parts):
                d = a + (b - a) * i / parts
                put((x0 + ux * d, y0 + uy * d))
    return points


def find_qr(stage):
    """맵에 있는 QR 위치 [(x, y)]"""
    from pxr import UsdGeom
    return [(p[0], p[1]) for p in UsdGeom.PointInstancer.Get(stage, QR).GetPositionsAttr().Get()]


class Reader:
    """바닥을 보는 카메라. QR 위를 지날 때 읽은 위치에 오차를 섞어 돌려준다. 영상은 만들지 않는다"""

    def __init__(self, points, pos_sd, yaw_sd, seed):
        self.points, self.pos_sd, self.yaw_sd = points, pos_sd, yaw_sd
        self.rng = random.Random(seed)

    def read(self, pose):
        """실제 위치 pose 에서 QR 이 보이면 거기서 계산한 로봇의 (x, y, 방향), 안 보이면 None"""
        x, y, yaw = pose
        if not any(math.hypot(x - px, y - py) <= READ_R for px, py in self.points):
            return None
        g = self.rng.gauss
        return x + g(0, self.pos_sd), y + g(0, self.pos_sd), yaw + g(0, self.yaw_sd)
