"""RS6 리프트와 포크: 높이를 맞추고 토트를 옆에서 흡착해 넣고 뺀다.

take(), put() 은 제너레이터다. 매 프레임 next() 로 이어 가고 step(dt) 을 부른다.
"""
import math

from pxr import Gf, Sdf, UsdPhysics

from .axes import Axes, TaskError

LIFT_GAP = 0.010      # 옮길 때 토트를 선반에서 띄우는 높이
TRAY_GAP = 0.005      # 받침을 토트 바닥보다 낮게 넣는 높이. 끌리지 않게 한다
GRIP_RELAX = 0.004    # 좁힌 팔을 다시 푸는 거리. 고정된 토트를 계속 조이면 물리가 불안정해져 로봇이 튕긴다
ALIGN_TOL = 0.015     # 흡착할 수 있는 팔과 토트의 어긋남 (m)
YAW_TOL = math.radians(2.0)
LATERAL_TOL = 0.015   # 포크 축과 목표의 옆 방향 어긋남 허용값 (m). 넘으면 내려놓지 않고 멈춘다
SIDES = (("왼쪽", 0.0), ("적재 선반", math.pi / 2), ("오른쪽", math.pi))


class Fork(Axes):
    AXES = {"lift": (0.5, 0.8), "rotate": (1.0, 1.5), "extend": (0.5, 0.8), "grip": (0.05, 0.5)}
    TOL = {"lift": 0.004, "rotate": math.radians(0.3), "extend": 0.004}
    HOME = {"lift": 0.05, "rotate": 0.0, "extend": 0.0, "grip": 0.0}

    def __init__(self, env, root):
        robot = env.stage.GetPrimAtPath(root)
        self.tray_z0 = robot.GetAttribute("acr:trayZ0").Get()
        self.grip_close = robot.GetAttribute("acr:gripClose").Get()
        self.storage = [tuple(p) for p in robot.GetAttribute("acr:storage").Get()]
        self.lift_max = UsdPhysics.PrismaticJoint(
            env.stage.GetPrimAtPath(root + "/joints/gantry_lift")).GetUpperLimitAttr().Get()
        self.extend_max = UsdPhysics.PrismaticJoint(
            env.stage.GetPrimAtPath(root + "/joints/fork_length")).GetUpperLimitAttr().Get()
        self.grip_joint = f"/World/Grips/{root.split('/')[-1]}"
        self.tote = None
        self.pose2d = None      # 로봇이 추정한 위치를 돌려주는 함수. 없으면 실제 위치를 쓴다
        super().__init__(env, root)

    def home(self):
        self.release()
        super().home()

    def write(self):
        c = self.cmd
        for joint, kind, value in (("gantry_lift", "linear", c["lift"]),
                                   ("fork_rotate", "angular", math.degrees(c["rotate"])),
                                   ("fork_mid", "linear", c["extend"] / 2),
                                   ("fork_length", "linear", c["extend"]),
                                   ("fork_width_left", "linear", c["grip"]),
                                   ("fork_width_right", "linear", -c["grip"])):
            self.env.set_target(f"{self.root}/joints/{joint}", kind, value)

    def actual(self):
        rot = self.rel(self.root + "/fork_rotate", self.base)
        d = rot.TransformDir(Gf.Vec3d(1, 0, 0))
        ext = self.rel(self.root + "/fork_length", self.root + "/fork_rotate")
        return {"lift": rot.ExtractTranslation()[2] - self.tray_z0,
                "rotate": math.atan2(d[1], d[0]), "extend": ext.ExtractTranslation()[1]}

    def local(self, pos):
        """월드 좌표를 차체 기준으로 바꾼다. 로봇이 추정한 위치를 쓰면 그만큼 어긋날 수 있다"""
        if self.pose2d is None:
            return self.env.pose(self.base).GetInverse().Transform(Gf.Vec3d(*pos))
        x, y, yaw = self.pose2d()
        dx, dy = pos[0] - x, pos[1] - y
        return Gf.Vec3d(math.cos(yaw) * dx + math.sin(yaw) * dy, -math.sin(yaw) * dx + math.cos(yaw) * dy, pos[2])

    def see(self, tote):
        """포크에 달린 카메라로 본 토트의 위치 (차체 기준). 로봇이 자기 위치를 몰라도 알 수 있다"""
        return self.rel(tote, self.base).ExtractTranslation()

    def tip(self):
        """토트를 들고 있으면 토트, 아니면 포크 회전축의 앞뒤 위치 (차체 기준)"""
        return self.rel(self.tote or self.root + "/fork_rotate", self.base).ExtractTranslation()[0]

    def aim(self, p):
        """차체 기준 위치 p(토트 바닥 중심)에 맞는 (리프트, 회전, 신축) 값"""
        axis = self.rel(self.root + "/fork_rotate", self.base).ExtractTranslation()
        dx, dy = p[0] - axis[0], p[1] - axis[1]
        best = None
        for name, a in SIDES:
            along, across = -math.sin(a) * dx + math.cos(a) * dy, math.cos(a) * dx + math.sin(a) * dy
            if along > 0 and (best is None or abs(across) < abs(best[3])):
                best = (name, a, along, across)
        if best is None or abs(best[3]) > LATERAL_TOL:
            raise TaskError(f"목표가 포크 정면에 없습니다 (옆으로 {best[3] if best else float('nan'):+.3f} m)")
        lift = p[2] - self.tray_z0 - TRAY_GAP
        if not -1e-3 <= lift <= self.lift_max - LIFT_GAP or best[2] > self.extend_max:
            raise TaskError(f"닿지 않는 위치입니다 (리프트 {lift:.3f} m, 신축 {best[2]:.3f} m)")
        return max(lift, 0.0), best[1], best[2]

    # --- 흡착
    def grab(self, tote):
        """팔이 토트 옆면에 닿을 만큼 가까울 때만 흡착된다"""
        arm = self.root + "/fork_length"
        m = self.rel(tote, arm)
        p, d = m.ExtractTranslation(), m.TransformDir(Gf.Vec3d(1, 0, 0))
        yaw = math.remainder(math.atan2(d[1], d[0]), math.pi)   # 토트는 180도 돌아도 같은 모양
        if max(abs(p[0]), abs(p[1]), abs(p[2])) > ALIGN_TOL or abs(yaw) > YAW_TOL:
            raise TaskError(f"흡착 실패: 어긋남 ({p[0]:+.3f}, {p[1]:+.3f}, {p[2]:+.3f}) m, "
                            f"{math.degrees(yaw):+.1f}도")
        # 토트와 팔 받침을 지금 자세 그대로 고정한다
        j = UsdPhysics.FixedJoint.Define(self.env.stage, self.grip_joint)
        j.CreateBody0Rel().SetTargets([Sdf.Path(arm)])
        j.CreateBody1Rel().SetTargets([Sdf.Path(tote)])
        j.CreateLocalPos0Attr(Gf.Vec3f(p))
        j.CreateLocalRot0Attr(Gf.Quatf(m.ExtractRotationQuat()))
        j.CreateLocalPos1Attr(Gf.Vec3f(0))
        j.CreateLocalRot1Attr(Gf.Quatf(1))
        j.CreateExcludeFromArticulationAttr(True)
        self.tote = tote

    def release(self):
        if self.env.stage.GetPrimAtPath(self.grip_joint):
            self.env.stage.RemovePrim(self.grip_joint)
        self.tote = None

    # --- 작업
    def ready(self, pos):
        """팔을 접은 채 높이와 방향만 미리 맞춘다"""
        lift, rotate, _ = self.aim(self.local(pos))
        yield from self.move(extend=0.0)
        yield from self.move(lift=lift + (LIFT_GAP if self.tote else 0.0), rotate=rotate)

    def take(self, tote):
        """토트를 꺼내 포크 위에 싣는다"""
        if self.tote:
            raise TaskError("이미 토트를 들고 있습니다")
        lift, rotate, extend = self.aim(self.see(tote))
        yield from self.move(extend=0.0, grip=0.0)
        yield from self.move(lift=lift, rotate=rotate)
        yield from self.move(extend=extend)
        yield from self.move(grip=self.grip_close)
        yield from self.wait(0.3)
        yield from self.move(grip=self.grip_close - GRIP_RELAX)   # 반드시 고정하기 전에 푼다
        yield from self.wait(0.1)
        self.grab(tote)
        yield from self.wait(0.2)
        yield from self.move(lift=lift + LIFT_GAP)
        yield from self.move(extend=0.0)

    def put(self, pos):
        """들고 있는 토트를 월드 좌표 pos(바닥 중심)에 내려놓는다"""
        if not self.tote:
            raise TaskError("들고 있는 토트가 없습니다")
        lift, rotate, extend = self.aim(self.local(pos))
        yield from self.move(lift=lift + LIFT_GAP, rotate=rotate)
        yield from self.move(extend=extend)
        yield from self.move(lift=lift)
        self.release()
        yield from self.wait(0.2)
        yield from self.move(grip=0.0)
        yield from self.move(extend=0.0)

    def store(self, k):
        """적재 선반 k 단(0부터)의 월드 좌표"""
        return tuple(self.env.pose(self.base).Transform(Gf.Vec3d(*self.storage[k])))
