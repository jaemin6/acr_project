"""로봇 한 대의 주행: 경로 추종, 수동 조작, 라이다 안전 정지."""
import math

from pxr import Gf

SIDE_MARGIN = 0.05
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
        self.front, self.back = (INF, ""), (INF, "")   # (여유 거리, 물체 경로)
        self.next_scan = 0.0
        self.hits = []
        self.blocked_t = self.stuck_t = 0.0
        self.stuck_warned = False
        self.last_pos = None
        self.keys.clear()
        self.restart()

    def restart(self):
        self.wp, self.cancelled, self.msgs = 0, False, {}
        self.blocked_t = 0.0

    def goto(self, points):
        self.route, self.mode = list(points), "auto"
        self.restart()

    def set_mode(self, mode):
        self.mode = mode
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

    def scan(self):
        c = self.cfg
        inv = self.env.pose(self.base).GetInverse()
        front, back, pts = (INF, ""), (INF, ""), []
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
                if abs(r[1]) <= c["half_w"] + SIDE_MARGIN:
                    if r[0] > c["front"]:
                        front = min(front, (r[0] - c["front"], h[1]))
                    elif r[0] < -c["back"]:
                        back = min(back, (-r[0] - c["back"], h[1]))
        self.front, self.back, self.hits = front, back, pts

    # --- 속도 명령
    def pose2d(self):
        m = self.env.pose(self.base)
        p = m.ExtractTranslation()
        x = m.TransformDir(Gf.Vec3d(1, 0, 0))
        return p[0], p[1], math.atan2(x[1], x[0])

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

    def manual_cmd(self):
        c, k = self.cfg, self.keys
        return ((("UP" in k) - ("DOWN" in k)) * c["vmax"],
                (("LEFT" in k) - ("RIGHT" in k)) * c["wmax"])

    def safe_speed(self, v, dt):
        """진행 방향 장애물에 따라 감속하거나 정지"""
        c = self.cfg
        clear, obj = self.front if v > 0 else self.back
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
        if t >= self.next_scan:
            self.scan()
            self.next_scan = t + self.scan_dt
        v, w = self.auto_cmd() if self.mode == "auto" else self.manual_cmd()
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
        x, y, _ = self.pose2d()
        if (abs(self.v) <= 0.2 or self.last_pos is None
                or math.hypot(x - self.last_pos[0], y - self.last_pos[1]) >= 0.02):
            self.stuck_t, self.last_pos = 0.0, (x, y)
            return
        self.stuck_t += dt
        if self.stuck_t > 3.0 and not self.stuck_warned:
            self.stuck_warned = True
            print(f"[{self.name}] 경고: 속도를 줬는데 위치가 안 변합니다 ({x:.2f}, {y:.2f}).")
