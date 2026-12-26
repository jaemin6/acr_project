"""작업대의 프랑카 암: 토트 안의 상자를 집어 옆의 포장 상자에 넣는다."""
import math

import numpy as np
from pxr import Gf

from .axes import TaskError
from .panda import CLOSED, OPEN, READY, SPEED, down, solve

HAND = 0.1034          # 손(panda_hand)에서 손가락 끝까지
CLEAR = 0.10           # 토트나 상자 테두리에서 이만큼 위로 지나간다 (손끝 기준)
DESCEND = 0.35         # 위아래로 움직이는 속도 (m/s)
HELD = 0.03            # 들어 올린 뒤 물건이 손끝에서 이보다 멀면 놓친 것
TRIES = 2
NEAR = 0.44            # 암 바닥에서 이보다 가까운 물건은 집지 않는다. 손목이 토트 가장자리에 걸린다


class Arm:
    def __init__(self, env, root, base):
        self.env, self.root, self.base = env, root, np.array(base, float)
        self.home()

    def home(self):
        self.q, self.finger = READY.copy(), OPEN
        self.t = self.dt = 0.0
        self.why = ""          # 마지막으로 집지 못한 까닭
        self.write()

    def write(self):
        for i, a in enumerate(self.q, 1):
            self.env.set_target(f"{self.root}/joints/panda_joint{i}", "angular", math.degrees(a))
        for i in (1, 2):
            self.env.set_target(f"{self.root}/joints/panda_finger_joint{i}", "linear", self.finger)

    def step(self, dt):
        self.t, self.dt = self.t + dt, dt
        self.write()

    def tip(self):
        """실제 손끝 위치 (월드)"""
        return np.array(self.env.pose(self.root + "/panda_hand").Transform(Gf.Vec3d(0, 0, HAND)))

    def width(self):
        """두 손가락 사이의 실제 거리"""
        a, b = (self.env.pose(f"{self.root}/panda_{k}finger").ExtractTranslation() for k in ("left", "right"))
        return (a - b).GetLength()

    def wait(self, sec):
        t0 = self.t
        while self.t - t0 < sec:
            yield

    def aim(self, p, yaws, near=None):
        """월드 위치 p 를 위에서 내려다보는 관절 각도와 손 방향. 지금 자세에서 가장 덜 움직이는 것을 고른다"""
        d = np.asarray(p, float) - self.base
        best = None
        for yaw in yaws:
            start = READY.copy() if near is None else near
            if near is None:
                start[0] = math.atan2(d[1], d[0])
            q = solve(d, down(yaw), start)
            if q is not None and (best is None or np.abs(q - self.q).max() < np.abs(best[0] - self.q).max()):
                best = q, yaw
        if best is None:
            raise TaskError(f"암이 닿지 않는 위치입니다 {np.round(p, 3)}")
        return best

    def move(self, q):
        """모든 관절이 함께 출발해 함께 도착한다"""
        q0, t0 = self.q.copy(), self.t
        sec = max(0.3, float((np.abs(q - q0) / SPEED).max()) * 1.875)
        while (u := min(1.0, (self.t - t0) / sec)) < 1.0:
            self.q = q0 + (q - q0) * u ** 3 * (10 - 15 * u + 6 * u * u)
            yield
        self.q = q.copy()

    def line(self, a, b, yaw):
        """손끝을 a 에서 b 까지 곧게 옮긴다"""
        a, b, t0 = np.asarray(a, float), np.asarray(b, float), self.t
        sec = max(0.2, float(np.linalg.norm(b - a)) / DESCEND * 1.5)
        while True:
            u = min(1.0, (self.t - t0) / sec)
            q = solve(a + (b - a) * u * u * (3 - 2 * u) - self.base, down(yaw), self.q)
            if q is None:
                raise TaskError(f"암이 곧게 내려갈 수 없습니다 {np.round(b, 3)}")
            self.q = q
            if u >= 1.0:
                return
            yield

    def grip(self, width):
        self.finger = width
        yield from self.wait(0.5)

    def choose(self, loose, rim):
        """토트 안에서 집을 상자. 가까운 것부터 고르되 손목이 토트에 걸리거나 암이 닿지 않는 것은 뺀다. 없으면 None"""
        spots = {p: self.env.pose(p).ExtractTranslation() for p, i in loose.items() if i.shape == "box"}
        for p, c in sorted(spots.items(), key=lambda i: i[1][0]):
            if c[0] - self.base[0] > NEAR:
                try:
                    self.aim((c[0], c[1], rim + CLEAR), (0.0, math.pi))
                    return p
                except TaskError:
                    continue
        return None

    def pick(self, item, size, rim):
        """item 을 집어 테두리 높이 rim 위로 든다. 놓치면 다시 해 보고, 그래도 안 되면 False"""
        for _ in range(TRIES):
            m = self.env.pose(item)
            c, d = m.ExtractTranslation(), m.TransformDir(Gf.Vec3d(0, 1, 0))
            yaw = math.atan2(d[1], d[0])                 # 상자의 y 방향(좁은 쪽)으로 집는다
            low = np.array((c[0], c[1], c[2] + size[2] / 2 - min(0.03, size[2] / 2)))
            top = np.array((c[0], c[1], rim + CLEAR))
            q, yaw = self.aim(top, (yaw, yaw + math.pi))
            yield from self.move(q)
            yield from self.line(top, low, yaw)
            yield from self.wait(0.15)
            miss = self.tip() - low                       # 손이 어딘가에 걸리면 목표까지 못 내려간다
            yield from self.grip(CLOSED)
            gap = self.width()
            yield from self.line(low, top, yaw)
            if np.linalg.norm(self.tip() - np.array(self.env.pose(item).ExtractTranslation())) < HELD + size[2] / 2:
                return True
            self.why = (f"손끝이 목표에서 ({miss[0] * 1000:+.0f}, {miss[1] * 1000:+.0f}, {miss[2] * 1000:+.0f}) mm, "
                        f"손가락 사이 {gap * 1000:.0f} mm, 상자 폭 {size[1] * 1000:.0f} mm, 방향 {math.degrees(yaw):.0f}도")
            yield from self.grip(OPEN)
        return False

    def place(self, p, rim):
        """들고 있는 물건을 p 위에 내려놓는다"""
        top = np.array((p[0], p[1], rim + CLEAR + 0.05))
        q, yaw = self.aim(top, (0.0, math.pi))
        yield from self.move(q)
        yield from self.line(top, p, yaw)
        yield from self.grip(OPEN)
        yield from self.line(p, top, yaw)

    def rest(self):
        yield from self.move(READY.copy())
