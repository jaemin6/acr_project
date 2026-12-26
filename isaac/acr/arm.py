"""작업대의 프랑카 암: 토트 안의 물건을 흡착컵으로 집어 옆의 포장 상자에 넣는다."""
import math

import numpy as np
from pxr import Gf, Sdf, UsdPhysics

from .axes import TaskError
from .panda import READY, SPEED, TOOL, down, solve

CLEAR = 0.03           # 들고 있는 물건의 바닥이 테두리 위로 이만큼 떠서 지나간다
DESCEND = 0.35         # 위아래로 움직이는 속도 (m/s)
TOUCH = 0.001          # 컵을 윗면에서 이만큼 위에 댄다
DROP = 0.005           # 바닥에서 이만큼 위에서 놓는다
SIDE_TOL, GAP_TOL, TILT_TOL = 0.010, 0.006, 4.0      # 붙을 수 있는 어긋남 (m, m, 도)
SLIP_TOL = 0.012       # 든 뒤에 이보다 밀려 있으면 놓친 것
TRIES = 2
SWING = 0.6            # 이보다 크게 돌아설 때는 팔을 접고 돈다 (rad)


class Arm:
    def __init__(self, env, root, base):
        self.env, self.root, self.base = env, root, np.array(base, float)
        self.joint = root + "/suction"
        self.home()

    def home(self):
        self.q = READY.copy()
        self.release()
        self.t = self.dt = 0.0
        self.why = ""          # 마지막으로 집지 못한 까닭
        self.write()

    def write(self):
        for i, a in enumerate(self.q, 1):
            self.env.set_target(f"{self.root}/joints/panda_joint{i}", "angular", math.degrees(a))

    def step(self, dt):
        self.t, self.dt = self.t + dt, dt
        self.write()

    def tip(self):
        """실제 흡착컵 끝의 위치 (월드)"""
        return np.array(self.env.pose(self.root + "/panda_hand").Transform(Gf.Vec3d(0, 0, TOOL)))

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

    def swing(self, p):
        """팔을 접은 채 p 쪽으로 돌아선다. 뻗은 채 돌면 PPS 의 틀에 걸린다"""
        d = np.asarray(p, float) - self.base
        to = math.atan2(d[1], d[0])
        if abs(to - self.q[0]) > SWING:
            q = READY.copy()
            q[0] = self.q[0]
            yield from self.move(q)
            q[0] = to
            yield from self.move(q)

    def line(self, a, b, yaw):
        """컵 끝을 a 에서 b 까지 곧게 옮긴다"""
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

    # --- 흡착
    def touch(self, item, size):
        """흡착컵 끝에서 물건 윗면 가운데까지의 (옆으로, 위아래로) 거리와 기운 각도"""
        m = self.env.pose(item)
        d = np.array(m.Transform(Gf.Vec3d(0, 0, size[2] / 2))) - self.tip()
        up = m.TransformDir(Gf.Vec3d(0, 0, 1)).GetNormalized()
        return float(np.hypot(d[0], d[1])), float(d[2]), math.degrees(math.acos(min(1.0, up[2])))

    def grab(self, item, size):
        """컵이 윗면에 맞게 닿았을 때만 붙는다. 진공 압력은 계산하지 않는다"""
        side, gap, tilt = self.touch(item, size)
        if side > SIDE_TOL or abs(gap) > GAP_TOL or tilt > TILT_TOL:
            self.why = f"컵이 윗면에서 옆으로 {side * 1000:.0f} mm, 위아래로 {gap * 1000:+.0f} mm, 기울기 {tilt:.0f}도"
            return False
        hand = self.root + "/panda_hand"
        m = self.env.pose(item) * self.env.pose(hand).GetInverse()
        j = UsdPhysics.FixedJoint.Define(self.env.stage, self.joint)
        j.CreateBody0Rel().SetTargets([Sdf.Path(hand)])
        j.CreateBody1Rel().SetTargets([Sdf.Path(item)])
        j.CreateLocalPos0Attr(Gf.Vec3f(m.ExtractTranslation()))
        j.CreateLocalRot0Attr(Gf.Quatf(m.ExtractRotationQuat()))
        j.CreateLocalPos1Attr(Gf.Vec3f(0))
        j.CreateLocalRot1Attr(Gf.Quatf(1))
        j.CreateExcludeFromArticulationAttr(True)
        self.held = item
        return True

    def release(self):
        if self.env.stage.GetPrimAtPath(self.joint):
            self.env.stage.RemovePrim(self.joint)
        self.held = None

    # --- 동작
    def spot(self, item, size, rim):
        """물건 윗면에 컵을 대는 위치, 토트 테두리 위로 들어 올린 위치, 물건의 방향"""
        m = self.env.pose(item)
        c, d = m.Transform(Gf.Vec3d(0, 0, size[2] / 2)), m.TransformDir(Gf.Vec3d(0, 1, 0))
        return np.array((c[0], c[1], c[2] + TOUCH)), np.array((c[0], c[1], rim + size[2] + CLEAR)), math.atan2(d[1], d[0])

    def choose(self, loose, rim):
        """토트에서 집을 물건. 암에서 가까운 것부터 보고, 암이 닿지 않는 것은 뺀다. 없으면 None"""
        for p in sorted(loose, key=lambda p: self.env.pose(p).ExtractTranslation()[0]):
            low, top, yaw = self.spot(p, loose[p].size, rim)
            try:
                self.aim(low, (yaw, yaw + math.pi))
                self.aim(top, (yaw, yaw + math.pi))
                return p
            except TaskError:
                continue
        return None

    def pick(self, item, size, rim):
        """item 의 윗면에 붙여 테두리 높이 rim 위로 든다. 붙지 않으면 다시 해 보고, 그래도 안 되면 False"""
        for _ in range(TRIES):
            low, top, yaw = self.spot(item, size, rim)
            yield from self.swing(top)
            q, yaw = self.aim(top, (yaw, yaw + math.pi))
            yield from self.move(q)
            yield from self.line(top, low, yaw)
            yield from self.wait(0.25)
            stuck = self.grab(item, size)
            yield from self.wait(0.15)
            yield from self.line(low, top, yaw)
            if stuck:
                side, gap, _ = self.touch(item, size)
                if max(side, abs(gap)) < SLIP_TOL:
                    return True
                self.why = f"들어 올리는 동안 물건이 컵에서 옆으로 {side * 1000:.0f} mm, 위아래로 {gap * 1000:+.0f} mm 밀림"
                self.release()
        return False

    def place(self, p, size, rim):
        """들고 있는 물건의 바닥이 p 에 오게 내려놓는다"""
        low = np.array((p[0], p[1], p[2] + size[2] + DROP))
        top = np.array((p[0], p[1], rim + size[2] + CLEAR))
        yield from self.swing(top)
        q, yaw = self.aim(top, (0.0, math.pi))
        yield from self.move(q)
        yield from self.line(top, low, yaw)
        yield from self.wait(0.15)
        self.release()
        yield from self.wait(0.15)
        yield from self.line(low, top, yaw)

    def rest(self):
        yield from self.swing(self.base + (1.0, 0.0, 0.0))
        yield from self.move(READY.copy())
