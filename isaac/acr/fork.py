"""RS6 리프트와 포크: 높이를 맞추고 토트를 옆에서 흡착해 넣고 뺀다.

take(), put() 은 여러 프레임에 걸친 동작이라 제너레이터로 만들었다.
step(dt) 을 매 프레임 부르면 run() 으로 넘긴 동작이 조금씩 진행된다.
"""
import math

from pxr import Gf, Sdf, UsdPhysics

LIFT_GAP = 0.010      # 옮길 때 토트를 선반에서 띄우는 높이
TOL = {"lift": 0.004, "rotate": math.radians(0.3), "extend": 0.004}
ALIGN_TOL = 0.015     # 흡착할 수 있는 팔과 토트의 어긋남 (m)
YAW_TOL = math.radians(2.0)
LATERAL_TOL = 0.015   # 포크 축과 목표의 옆 방향 어긋남 허용값 (m). 넘으면 내려놓지 않고 멈춘다
TIMEOUT = 25.0        # 한 동작의 제한 시간 (초)
SIDES = (("왼쪽", 0.0), ("적재 선반", math.pi / 2), ("오른쪽", math.pi))


class ForkError(RuntimeError):
    pass


class Fork:
    # 이름: (최대 속도, 가속도). 단위는 m, rad, 초
    AXES = {"lift": (0.5, 0.8), "rotate": (1.0, 1.5), "extend": (0.5, 0.8), "grip": (0.05, 0.5)}

    def __init__(self, env, root):
        self.env, self.root = env, root
        self.base = root + "/base_link"
        robot = env.stage.GetPrimAtPath(root)
        self.tray_z0 = robot.GetAttribute("acr:trayZ0").Get()
        self.grip_close = robot.GetAttribute("acr:gripClose").Get()
        self.storage = [tuple(p) for p in robot.GetAttribute("acr:storage").Get()]
        self.lift_max = UsdPhysics.PrismaticJoint(
            env.stage.GetPrimAtPath(root + "/joints/gantry_lift")).GetUpperLimitAttr().Get()
        self.extend_max = UsdPhysics.PrismaticJoint(
            env.stage.GetPrimAtPath(root + "/joints/fork_length")).GetUpperLimitAttr().Get()
        self.grip_joint = f"/World/Grips/{root.split('/')[-1]}"
        self.reset()

    def reset(self):
        self.cmd = {"lift": 0.05, "rotate": 0.0, "extend": 0.0, "grip": 0.0}
        self.goal = dict(self.cmd)
        self.vel = dict.fromkeys(self.cmd, 0.0)
        self.tote, self.task, self.error, self.t = None, None, None, 0.0
        self.release()
        self.write()

    # --- 매 프레임
    def run(self, task):
        if self.busy:
            raise ForkError("이전 동작이 끝나지 않았습니다")
        self.task, self.error = task, None

    @property
    def busy(self):
        return self.task is not None

    def step(self, dt):
        self.t += dt
        if self.task:
            try:
                next(self.task)
            except StopIteration:
                self.task = None
            except ForkError as ex:
                self.task, self.error, self.goal = None, str(ex), dict(self.cmd)   # 그 자리에 멈춤
                print(f"[{self.root.split('/')[-1]}] 포크 정지: {ex}")
        for k, (vmax, acc) in self.AXES.items():
            self.ramp(k, vmax, acc, dt)
        self.write()

    def ramp(self, k, vmax, acc, dt):
        """부드럽게 가속하고 목표 앞에서 감속한다. 급하게 움직이면 반동으로 차체가 틀어진다"""
        d = self.goal[k] - self.cmd[k]
        want = math.copysign(min(vmax, math.sqrt(2 * acc * abs(d))), d)
        v = self.vel[k] + max(-acc * dt, min(acc * dt, want - self.vel[k]))
        if abs(d) <= max(abs(v) * dt, 1e-6) and abs(v) <= 2 * acc * dt:
            self.cmd[k], self.vel[k] = self.goal[k], 0.0
        else:
            self.cmd[k], self.vel[k] = self.cmd[k] + v * dt, v

    def write(self):
        c = self.cmd
        for joint, kind, value in (("gantry_lift", "linear", c["lift"]),
                                   ("fork_rotate", "angular", math.degrees(c["rotate"])),
                                   ("fork_mid", "linear", c["extend"] / 2),
                                   ("fork_length", "linear", c["extend"]),
                                   ("fork_width_left", "linear", c["grip"]),
                                   ("fork_width_right", "linear", -c["grip"])):
            self.env.set_target(f"{self.root}/joints/{joint}", kind, value)

    # --- 실제 상태
    def rel(self, path, ref):
        return self.env.pose(path) * self.env.pose(ref).GetInverse()

    def actual(self):
        rot = self.rel(self.root + "/fork_rotate", self.base)
        d = rot.TransformDir(Gf.Vec3d(1, 0, 0))
        ext = self.rel(self.root + "/fork_length", self.root + "/fork_rotate")
        return {"lift": rot.ExtractTranslation()[2] - self.tray_z0,
                "rotate": math.atan2(d[1], d[0]), "extend": ext.ExtractTranslation()[1]}

    # --- 기본 동작
    def move(self, **goal):
        """목표까지 움직이고 실제로 도착할 때까지 기다린다"""
        self.goal.update(goal)
        t0 = self.t
        while True:
            yield
            if all(abs(self.cmd[k] - self.goal[k]) < 1e-9 for k in goal):
                now = self.actual()
                off = {k: abs(math.remainder(now[k] - self.goal[k], 2 * math.pi) if k == "rotate"
                              else now[k] - self.goal[k]) for k in goal if k in now}
                if all(v < TOL[k] for k, v in off.items()):
                    return
            if self.t - t0 > TIMEOUT:
                raise ForkError(f"{goal} 에 도착하지 못했습니다 (실제 {self.actual()})")

    def wait(self, sec):
        t0 = self.t
        while self.t - t0 < sec:
            yield

    def aim(self, pos):
        """월드 좌표 pos(토트 바닥 중심)에 맞는 (리프트, 회전, 신축) 값"""
        p = self.env.pose(self.base).GetInverse().Transform(Gf.Vec3d(*pos))
        axis = self.rel(self.root + "/fork_rotate", self.base).ExtractTranslation()
        dx, dy = p[0] - axis[0], p[1] - axis[1]
        best = None
        for name, a in SIDES:
            along, across = -math.sin(a) * dx + math.cos(a) * dy, math.cos(a) * dx + math.sin(a) * dy
            if along > 0 and (best is None or abs(across) < abs(best[3])):
                best = (name, a, along, across)
        if best is None or abs(best[3]) > LATERAL_TOL:
            raise ForkError(f"목표가 포크 정면에 없습니다 (옆으로 {best[3] if best else float('nan'):+.3f} m)")
        lift = p[2] - self.tray_z0
        if not -1e-3 <= lift <= self.lift_max - LIFT_GAP or best[2] > self.extend_max:
            raise ForkError(f"닿지 않는 위치입니다 (리프트 {lift:.3f} m, 신축 {best[2]:.3f} m)")
        return max(lift, 0.0), best[1], best[2]

    # --- 흡착
    def grab(self, tote):
        """팔이 토트 옆면에 닿을 만큼 가까울 때만 흡착된다"""
        arm = self.root + "/fork_length"
        m = self.rel(tote, arm)
        p, d = m.ExtractTranslation(), m.TransformDir(Gf.Vec3d(1, 0, 0))
        yaw = math.remainder(math.atan2(d[1], d[0]), math.pi)   # 토트는 180도 돌아도 같은 모양
        if max(abs(p[0]), abs(p[1]), abs(p[2])) > ALIGN_TOL or abs(yaw) > YAW_TOL:
            raise ForkError(f"흡착 실패: 어긋남 ({p[0]:+.3f}, {p[1]:+.3f}, {p[2]:+.3f}) m, "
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
    def take(self, tote):
        """토트를 꺼내 포크 위에 싣는다"""
        if self.tote:
            raise ForkError("이미 토트를 들고 있습니다")
        lift, rotate, extend = self.aim(self.env.pose(tote).ExtractTranslation())
        yield from self.move(extend=0.0, grip=0.0)
        yield from self.move(lift=lift, rotate=rotate)
        yield from self.move(extend=extend)
        yield from self.move(grip=self.grip_close)
        yield from self.wait(0.3)
        self.grab(tote)
        yield from self.wait(0.2)
        yield from self.move(lift=lift + LIFT_GAP)
        yield from self.move(extend=0.0)

    def put(self, pos):
        """들고 있는 토트를 월드 좌표 pos(바닥 중심)에 내려놓는다"""
        if not self.tote:
            raise ForkError("들고 있는 토트가 없습니다")
        lift, rotate, extend = self.aim(pos)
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
