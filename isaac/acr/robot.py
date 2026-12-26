"""로봇 한 대의 주행: 경로 추종, 정밀 이동, 수동 조작, 라이다 안전 정지."""
import math
import random

from pxr import Gf

from .axes import TaskError
from .localizer import Localizer
from .qr import Reader, find_qr

SIDE_MARGIN = 0.05
ROAD_MARGIN = 0.02    # 점유한 길을 따라갈 때. 도면 맵의 랙 다리는 차체 옆 40 mm 에 있다
WP_TOL = 0.15          # 목표에 도착했다고 보는 거리
TURN_ONLY_ERR = 0.15   # 방향 오차가 이보다 크면 제자리 회전
INF = float("inf")


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


class Robot:
    def __init__(self, env, name, rtype, route, settings):
        self.env, self.name, self.cfg = env, name, rtype
        self.scan_dt = 1.0 / settings["scan_hz"]
        self.manual_acc = settings["manual_acc"]
        self.estimated = settings["pose"] == "estimated"
        self.qr_dt, self.qr_sd = 1.0 / settings["qr_hz"], (settings["qr_pos_sd"], math.radians(settings["qr_yaw_sd"]))
        self.qr = Reader(find_qr(env.stage), *self.qr_sd, seed=name)
        rng = random.Random(name + " 바퀴")
        self.wheel_scale = [1 + rng.gauss(0, settings["wheel_sd"]) for _ in range(2)]     # 바퀴가 조금 크거나 작아서 생기는 엔코더 오차
        self.root = "/World/" + name
        self.base = self.root + "/base_link"
        self.lidars = env.lidars(self.base)
        if not self.lidars:
            print(f"[{name}] 경고: 라이다(scan_*)가 없어 장애물을 감지하지 못합니다.")
        self.route = list(route)
        self.mode = "auto"
        self.keys = set()
        self.reset()

    def reset(self):
        self.v = self.w = 0.0
        self.near = {m: [(INF, ""), (INF, "")] for m in (SIDE_MARGIN, ROAD_MARGIN)}   # 옆 여유 -> 앞뒤의 (여유 거리, 물체 경로)
        self.next_scan = self.next_qr = 0.0
        self.hits = []
        self.blocked_t = self.stuck_t = 0.0
        self.stuck_warned = False
        self.last_pos = None
        self.pose_err = [0.0, 0.0]              # 채점용: 추정 위치의 가장 큰 오차 (m, rad)
        self.loc, self.wheels = None, None     # 엔코더와 QR 로 계산한 위치, 지난번 바퀴 각도
        self.keys.clear()
        self.task, self.error = None, None
        self.loaded = False                     # 토트를 들었는지. 임무가 매 프레임 알려 준다
        self.cmd, self.safe, self.limit = (0.0, 0.0), True, None
        self.restart()

    def restart(self):
        self.wp, self.cancelled, self.msgs = 0, False, {}
        self.blocked_t = 0.0

    def goto(self, points):
        self.route, self.mode = list(points), "auto"
        self.restart()

    def set_mode(self, mode):
        self.mode = "task" if mode == "auto" and self.task else mode   # 하던 임무가 있으면 이어서 한다
        self.keys.clear()
        print(f"[{self.name}] {'자동' if mode == 'auto' else '수동'} 모드")

    def say(self, channel, state, text):
        """같은 상태 메시지는 한 번만 출력"""
        if self.msgs.get(channel) != state:
            self.msgs[channel] = state
            print(f"[{self.name}] {text}")

    # --- 라이다
    def cast(self, o, d, rng):
        """자기 몸은 건너뛰고 다음 물체까지의 (거리, 경로)"""
        start = 0.0
        for _ in range(12):
            h = self.env.raycast(o + d * start, d, rng - start)
            if h is None:
                return None
            if not h[1].startswith(self.root + "/"):
                return start + h[0], h[1]
            start += h[0] + 0.05
            if start >= rng:
                return None
        return None

    @property
    def front(self):
        return self.near[SIDE_MARGIN if self.limit is None else ROAD_MARGIN][0]

    @property
    def back(self):
        return self.near[SIDE_MARGIN if self.limit is None else ROAD_MARGIN][1]

    def scan(self):
        c = self.cfg
        inv = self.env.pose(self.base).GetInverse()
        # 길 여유는 움직이기 시작할 때 정해지므로 두 여유를 모두 재 둔다
        near, pts = {m: [(INF, ""), (INF, "")] for m in (SIDE_MARGIN, ROAD_MARGIN)}, []
        for L in self.lidars:
            m = self.env.pose(L["path"])
            o = m.ExtractTranslation()
            bx = m.TransformDir(Gf.Vec3d(1, 0, 0)).GetNormalized()
            by = m.TransformDir(Gf.Vec3d(0, 1, 0)).GetNormalized()
            for i in range(int(L["fov"] / L["res"]) + 1):
                a = math.radians(-L["fov"] / 2 + i * L["res"])
                d = bx * math.cos(a) + by * math.sin(a)
                h = self.cast(o, d, L["range"])
                if h is None:
                    continue
                p = o + d * h[0]
                pts.append(p)
                r = inv.Transform(p)
                for margin, ends in near.items():
                    if abs(r[1]) <= c["half_w"] + margin:
                        if r[0] > c["front"]:
                            ends[0] = min(ends[0], (r[0] - c["front"], h[1]))
                        elif r[0] < -c["back"]:
                            ends[1] = min(ends[1], (-r[0] - c["back"], h[1]))
        self.near, self.hits = near, pts

    # --- 속도 명령
    def pose2d(self):
        """로봇이 알고 있는 자기 위치. 움직일 때는 이것만 쓴다"""
        if self.estimated and self.loc:
            return self.loc.x, self.loc.y, self.loc.yaw
        return self.true_pose()

    def true_pose(self):
        """시뮬레이터의 실제 위치. 센서를 흉내 내거나 채점할 때만 쓴다"""
        m = self.env.pose(self.base)
        p = m.ExtractTranslation()
        x = m.TransformDir(Gf.Vec3d(1, 0, 0))
        return p[0], p[1], math.atan2(x[1], x[0])

    def read_encoder(self):
        """바퀴가 돈 만큼 추정 위치를 옮긴다. 출발 위치만 시뮬레이터에서 받는다"""
        now = [self.env.wheel_angle(self.root, side) for side in ("left", "right")]
        if self.loc is None:
            self.loc = Localizer(self.cfg["track"], self.cfg["wheel_r"], self.true_pose())
        else:
            self.loc.step(*(wrap(a - b) * k for a, b, k in zip(now, self.wheels, self.wheel_scale)))
        self.wheels = now

    def auto_cmd(self):
        c = self.cfg
        if self.wp >= len(self.route):
            if not self.cancelled:
                self.say("nav", "done", "경로 완료 (정지)" if self.route else "대기 (경로 없음)")
            return 0.0, 0.0
        x, y, yaw = self.pose2d()
        gx, gy = self.route[self.wp]
        dx, dy = gx - x, gy - y
        dist = math.hypot(dx, dy)
        if dist < WP_TOL:
            self.wp += 1
            return 0.0, 0.0
        self.say("nav", ("go", self.wp), f"목표 ({gx:.2f}, {gy:.2f}) 로 이동")
        err = wrap(math.atan2(dy, dx) - yaw)
        w = clamp(2.0 * err, -c["wmax"], c["wmax"])
        if abs(err) > 0.03 and abs(w) < 0.12:
            w = math.copysign(0.12, err)
        if abs(err) > TURN_ONLY_ERR:
            return 0.0, w
        return min(c["vmax"], 0.8 * dist + 0.1) * math.cos(err), w

    # --- 작업 모드: face(), line(), go() 를 이어 붙인 제너레이터를 실행
    def run(self, task):
        self.task, self.error, self.mode = task, None, "task"

    def task_cmd(self):
        self.cmd, self.safe, self.limit = (0.0, 0.0), True, None
        if self.task:
            try:
                next(self.task)
            except StopIteration:
                self.task = None
            except TaskError as ex:
                self.task, self.error, self.cmd = None, str(ex), (0.0, 0.0)
                print(f"[{self.name}] 작업 중단: {ex}")
        return self.cmd

    def face(self, yaw, tol=0.003):
        """제자리에서 yaw(rad) 방향으로 돈다"""
        while True:
            err = wrap(yaw - self.pose2d()[2])
            if abs(err) < tol and abs(self.w) < 0.02:
                return
            lim = min(self.cfg["wmax"], math.sqrt(1.5 * abs(err)))
            self.cmd = (0.0, clamp(3.0 * err, -lim, lim))
            yield

    def line(self, x, y, yaw, vmax=None, safe=True, tol=0.004, within=False):
        """yaw 방향을 유지하며 (x, y) 까지 직선으로 간다. 목표가 뒤에 있으면 후진한다.
        within 이면 라이다로 (x, y) 까지만 본다. 그 뒤에 선 로봇은 길을 점유할 때 이미 피했다"""
        top = self.cfg.get("vload", self.cfg["vmax"]) if self.loaded else self.cfg["vmax"]
        vmax = min(vmax or top, top)
        ux, uy = math.cos(yaw), math.sin(yaw)
        while True:
            px, py, a = self.pose2d()
            along = (x - px) * ux + (y - py) * uy
            left = -(px - x) * uy + (py - y) * ux        # 직선에서 왼쪽으로 벗어난 거리
            if abs(along) < tol and abs(self.v) < 0.02:
                return
            lim = min(vmax, math.sqrt(self.cfg["acc"] * abs(along)))
            v = clamp(2.5 * along, -lim, lim)
            # 직선으로 되돌아가는 방향으로 조금 틀고, 목표 가까이에서는 방향만 맞춘다
            turn = -clamp(1.5 * left, -0.3, 0.3) * math.copysign(min(1.0, abs(along) / 0.3), v)
            self.cmd = (v, clamp(2.5 * wrap(yaw + turn - a), -self.cfg["wmax"], self.cfg["wmax"]))
            self.safe, self.limit = safe, abs(along) if within else None
            yield

    def go(self, x, y, vmax=None):
        """(x, y) 를 바라보고 직선으로 간다"""
        px, py, _ = self.pose2d()
        if math.hypot(x - px, y - py) < 0.03:
            return
        yaw = math.atan2(y - py, x - px)
        yield from self.face(yaw)
        yield from self.line(x, y, yaw, vmax)

    def manual_cmd(self):
        c, k = self.cfg, self.keys
        return ((("UP" in k) - ("DOWN" in k)) * c["vmax"],
                (("LEFT" in k) - ("RIGHT" in k)) * c["wmax"])

    def safe_speed(self, v, dt):
        """진행 방향 장애물에 따라 감속하거나 정지"""
        c = self.cfg
        clear, obj = self.front if v > 0 else self.back
        if self.limit is not None and clear > self.limit + 0.02:
            return v                             # 이번에 멈출 자리보다 뒤에 있는 물체. 충전기는 멈출 자리에서 3 cm 뒤에 있다
        if v == 0 or clear > c["stop"]:
            self.blocked_t = 0.0
            self.msgs.pop("safety", None)
            if v == 0 or clear >= c["slow"]:
                return v
            ratio = (clear - c["stop"]) / (c["slow"] - c["stop"])
            return math.copysign(max(abs(v) * ratio, min(abs(v), 0.1)), v)
        self.blocked_t += dt
        self.say("safety", "blocked", f"정지: {'앞' if v > 0 else '뒤'} {clear:.2f} m 에 {obj or '장애물'}")
        if self.mode == "auto" and self.blocked_t > 1.0 and not self.cancelled:
            x, y, yaw = self.pose2d()
            print(f"[{self.name}] 자동 경로를 중단합니다. 현재 위치 ({x:.2f}, {y:.2f}), "
                  f"방향 {math.degrees(yaw):.0f}도 (R 로 재시작)")
            self.wp, self.cancelled = len(self.route), True
        return 0.0

    # --- 매 프레임
    def step(self, dt, t):
        c = self.cfg
        self.read_encoder()
        if t >= self.next_qr:
            self.next_qr = t + self.qr_dt
            seen = self.qr.read(self.true_pose())
            if seen:
                self.loc.correct(seen, *self.qr_sd)
        x, y, yaw = self.true_pose()
        self.pose_err = [max(self.pose_err[0], math.hypot(self.loc.x - x, self.loc.y - y)),
                         max(self.pose_err[1], abs(wrap(self.loc.yaw - yaw)))]
        v, w = {"auto": self.auto_cmd, "task": self.task_cmd, "manual": self.manual_cmd}[self.mode]()
        if t >= self.next_scan and (v or self.v):        # 앞뒤로 움직일 때만 잰다. 서 있다가 출발할 때는 먼저 재고 나서 움직인다
            self.scan()
            self.next_scan = t + self.scan_dt
        if self.mode != "task" or self.safe:
            v = self.safe_speed(v, dt)

        def ramp(cur, tgt, up, down):
            step = (up if abs(tgt) > abs(cur) else down) * dt
            return cur + clamp(tgt - cur, -step, step)
        acc = c["acc"] * (self.manual_acc if self.mode == "manual" else 1.0)
        self.v = ramp(self.v, v, acc, c["dec"])
        self.w = ramp(self.w, w, 3.0, 6.0)
        half = self.w * c["track"] / 2
        self.env.set_wheels(self.root, math.degrees((self.v - half) / c["wheel_r"]),
                            math.degrees((self.v + half) / c["wheel_r"]))
        self.check_stuck(dt)

    def check_stuck(self, dt):
        """속도를 줬는데 3초 동안 2 cm 도 못 움직이면 경고"""
        x, y, _ = self.true_pose()
        if (abs(self.v) <= 0.2 or self.last_pos is None
                or math.hypot(x - self.last_pos[0], y - self.last_pos[1]) >= 0.02):
            self.stuck_t, self.last_pos = 0.0, (x, y)
            return
        self.stuck_t += dt
        if self.stuck_t > 3.0 and not self.stuck_warned:
            self.stuck_warned = True
            print(f"[{self.name}] 경고: 속도를 줬는데 위치가 안 변합니다 ({x:.2f}, {y:.2f}).")
