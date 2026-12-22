# P40 / RS6 주행 제어: 자동 경로 + 키보드 수동 + 라이다 벽/장애물 정지
# 사용법: scenes/main.usd 를 연 상태에서 Script Editor 로 실행 -> Play
import math
import time
import builtins
from pxr import Usd, UsdGeom, UsdPhysics, Gf

# ===== 로봇 종류별 설정 (이름이 P40_, RS6_ 로 시작하는 로봇을 자동으로 찾음) =====
TYPES = {
    "P40_": dict(track=0.62, wheel_r=0.0825, half_w=0.35, front=0.32, back=0.32,
                   vmax=0.8, wmax=1.2, acc=1.0, dec=3.0, stop=0.5, slow=1.3),
    "RS6_": dict(track=0.62, wheel_r=0.0825, half_w=0.50, front=0.90, back=0.90,
                   vmax=0.5, wmax=0.6, acc=0.5, dec=2.0, stop=0.6, slow=1.5),
}
# 로봇별 경로. 여기에 없는 로봇은 제자리에서 대기
ROUTES = {
    "P40_01": [(-2.0, 40.0)],
    "RS6_01": [(-40.0, -3.0)],
}
SCAN_HZ = 10.0
SIDE_MARGIN = 0.05
WP_TOL = 0.15
TURN_ONLY_ERR = 0.35
SHOW_HITS = True
STUCK_WARN = True

INF = float("inf")


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


# ------------------------------------------------------------------ 로봇 한 대
class Robot:
    def __init__(self, env, name, cfg, route):
        self.env, self.name, self.cfg = env, name, cfg
        self.root = "/World/" + name
        self.base = self.root + "/base_link"
        self.lidars = env.lidars(self.base)
        self.route, self.wp = list(route), 0
        self.mode = "auto"
        self.keys = set()
        self.reset()

    def reset(self):
        self.v = self.w = 0.0
        self.clear_f = self.clear_b = INF
        self.next_scan = 0.0
        self.hits = []
        self.blocked_t = 0.0
        self.stuck_t = 0.0
        self.stuck_warned = False
        self.last_pos = None
        self.wp = 0
        self.msgs = {}
        self.cancelled = False

    def say(self, channel, state, text):
        """같은 상태 메시지를 반복 출력하지 않는다 (이동 안내와 안전 정지 안내는 따로 관리)"""
        if self.msgs.get(channel) != state:
            self.msgs[channel] = state
            print(f"[{self.name}] {text}")

    # --- 라이다
    def cast(self, o, d, rng):
        """자기 몸에 맞은 건 건너뛰고 다음 물체까지 쏜다"""
        start = 0.0
        for _ in range(12):
            h = self.env.raycast(o + d * start, d, rng - start)
            if h is None:
                return None
            dist, path = h
            if path.startswith(self.root + "/"):
                start += dist + 0.05
                if start >= rng:
                    return None
                continue
            return start + dist
        return None

    def scan(self):
        c = self.cfg
        inv = self.env.pose(self.base).GetInverse()
        f = b = INF
        pts = []
        for L in self.lidars:
            lm = self.env.pose(L["path"])
            o = lm.ExtractTranslation()
            bx = lm.TransformDir(Gf.Vec3d(1, 0, 0)).GetNormalized()
            by = lm.TransformDir(Gf.Vec3d(0, 1, 0)).GetNormalized()
            n = int(L["fov"] / L["res"]) + 1
            for i in range(n):
                a = math.radians(-L["fov"] / 2 + i * L["res"])
                d = bx * math.cos(a) + by * math.sin(a)
                dist = self.cast(o, d, L["range"])
                if dist is None:
                    continue
                p = o + d * dist
                pts.append(p)
                r = inv.Transform(p)
                if abs(r[1]) <= c["half_w"] + SIDE_MARGIN:
                    if r[0] > c["front"]:
                        f = min(f, r[0] - c["front"])
                    elif r[0] < -c["back"]:
                        b = min(b, -r[0] - c["back"])
        self.clear_f, self.clear_b, self.hits = f, b, pts

    # --- 명령 만들기
    def pose2d(self):
        m = self.env.pose(self.base)
        p = m.ExtractTranslation()
        x = m.TransformDir(Gf.Vec3d(1, 0, 0))
        return p[0], p[1], math.atan2(x[1], x[0])

    def auto_cmd(self):
        c = self.cfg
        if self.wp >= len(self.route):
            if not self.cancelled:
                self.say("nav", "done", "경로 완료 (정지)")
            return 0.0, 0.0
        x, y, yaw = self.pose2d()
        gx, gy = self.route[self.wp]
        dx, dy = gx - x, gy - y
        dist = math.hypot(dx, dy)
        if dist < WP_TOL:
            self.wp += 1
            return 0.0, 0.0
        self.say("nav", ("go", self.wp), f"목표 ({gx:.1f}, {gy:.1f}) 로 이동")
        err = wrap(math.atan2(dy, dx) - yaw)
        w = clamp(2.0 * err, -c["wmax"], c["wmax"])
        if abs(err) > 0.03 and abs(w) < 0.12:
            w = math.copysign(0.12, err)
        if abs(err) > TURN_ONLY_ERR:
            return 0.0, w
        v = min(c["vmax"], 0.8 * dist + 0.1) * max(0.0, math.cos(err))
        return v, w

    def manual_cmd(self):
        c, k = self.cfg, self.keys
        v = (("UP" in k) - ("DOWN" in k)) * c["vmax"]
        w = (("LEFT" in k) - ("RIGHT" in k)) * c["wmax"]
        return v, w

    # --- 매 프레임
    def step(self, dt, t):
        c = self.cfg
        if t >= self.next_scan:
            self.scan()
            self.next_scan = t + 1.0 / SCAN_HZ
        v_des, w_des = self.auto_cmd() if self.mode == "auto" else self.manual_cmd()

        # 안전: 진행 방향 장애물
        clear = self.clear_f if v_des > 0 else (self.clear_b if v_des < 0 else INF)
        going_fwd = v_des > 0
        blocked = False
        if v_des != 0:
            if clear <= c["stop"]:
                v_des, blocked = 0.0, True
            elif clear < c["slow"]:
                ratio = (clear - c["stop"]) / (c["slow"] - c["stop"])
                v_des = math.copysign(max(abs(v_des) * ratio, 0.1), v_des)
        if blocked:
            self.blocked_t += dt
            side = "앞" if going_fwd else "뒤"
            self.say("safety", "blocked", f"정지: {side} {clear:.2f} m 에 장애물/벽 감지")
            if self.mode == "auto" and self.blocked_t > 1.0 and self.wp < len(self.route):
                print(f"[{self.name}] 장애물 때문에 자동 경로를 중단합니다. (R 키 또는 ctl.restart 로 재시작)")
                self.wp, self.cancelled = len(self.route), True
        else:
            self.blocked_t = 0.0
            self.msgs.pop("safety", None)

        # 가감속 제한
        def ramp(cur, tgt, a_up, a_dn):
            step = (a_up if abs(tgt) > abs(cur) else a_dn) * dt
            return cur + clamp(tgt - cur, -step, step)
        self.v = ramp(self.v, v_des, c["acc"], c["dec"])
        self.w = ramp(self.w, w_des, 3.0, 6.0)

        # 바퀴 속도
        wl = (self.v - self.w * c["track"] / 2) / c["wheel_r"]
        wr = (self.v + self.w * c["track"] / 2) / c["wheel_r"]
        self.env.set_wheels(self.root, math.degrees(wl), math.degrees(wr))

        # 위치가 안 바뀌는지 점검
        if STUCK_WARN:
            x, y, _ = self.pose2d()
            if abs(self.v) > 0.2 and self.last_pos is not None:
                if math.hypot(x - self.last_pos[0], y - self.last_pos[1]) < 1e-3:
                    self.stuck_t += dt
                    if self.stuck_t > 3.0 and not self.stuck_warned:
                        self.stuck_warned = True
                        print(f"[{self.name}] 경고: 속도를 줬는데 위치가 안 변합니다. "
                              "바닥/벽에 걸렸거나 USD 위치 갱신(Fabric)이 꺼져 있을 수 있습니다.")
                else:
                    self.stuck_t = 0.0
            self.last_pos = (x, y)


# ------------------------------------------------------------------ Isaac Sim 연결
class IsaacEnv:
    def __init__(self):
        import omni.usd
        import carb
        from omni.physx import get_physx_scene_query_interface
        self.carb = carb
        self.stage = omni.usd.get_context().get_stage()
        self.sq = get_physx_scene_query_interface()
        self._dd = None
        if SHOW_HITS:
            try:
                try:
                    from isaacsim.util.debug_draw import _debug_draw
                except ImportError:
                    from omni.isaac.debug_draw import _debug_draw
                self._dd = _debug_draw.acquire_debug_draw_interface()
            except Exception:
                self._dd = None

    def find_robots(self):
        """/World 아래에서 {이름: 종류별 설정} 을 이름순으로 찾는다"""
        world = self.stage.GetPrimAtPath("/World")
        names = sorted(p.GetName() for p in world.GetChildren()) if world else []
        return {n: cfg for n in names for k, cfg in TYPES.items() if n.startswith(k)}

    def pose(self, path):
        prim = self.stage.GetPrimAtPath(path)
        return UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())

    def lidars(self, base):
        out = []
        for ch in self.stage.GetPrimAtPath(base).GetChildren():
            if not ch.GetName().startswith("scan_"):
                continue

            def g(n, dflt):
                a = ch.GetAttribute(n)
                v = a.Get() if a else None
                return float(v) if v is not None else dflt
            out.append(dict(path=str(ch.GetPath()), fov=g("lidar:fovDeg", 270.0),
                            range=g("lidar:rangeM", 10.0), res=max(g("lidar:resDeg", 2.0), 0.5)))
        return out

    def raycast(self, o, d, dist):
        c = self.carb
        h = self.sq.raycast_closest(c.Float3(o[0], o[1], o[2]), c.Float3(d[0], d[1], d[2]), float(dist))
        if not h or not h.get("hit", True):
            return None
        return float(h["distance"]), str(h.get("collision", ""))

    def set_wheels(self, root, left, right):
        # 세션 레이어에 기록하므로 저장되는 USD 파일은 바뀌지 않습니다
        with Usd.EditContext(self.stage, self.stage.GetSessionLayer()):
            for side, val in (("left", left), ("right", right)):
                prim = self.stage.GetPrimAtPath(f"{root}/joints/{side}_wheel_joint")
                attr = UsdPhysics.DriveAPI.Get(prim, "angular").GetTargetVelocityAttr()
                cur = attr.Get()
                if cur is None or abs(cur - val) > 1e-3:
                    attr.Set(float(val))

    def draw(self, pts):
        pass


# ------------------------------------------------------------------ 전체 제어기
class Controller:
    def __init__(self, env):
        self.env = env
        self.robots = {n: Robot(env, n, cfg, ROUTES.get(n, [])) for n, cfg in env.find_robots().items()}
        self.order = list(self.robots)
        self.selected = self.order[0] if self.order else None
        self.t = 0.0
        self.playing = False
        self._sub = self._kb_sub = None

    # --- 명령 API
    def goto(self, name, points):
        r = self.robots[name]
        r.route, r.wp, r.mode, r.cancelled = list(points), 0, "auto", False
        r.msgs.clear()

    def restart(self, name=None):
        for n, r in self.robots.items():
            if name in (None, n):
                r.wp, r.mode, r.cancelled = 0, "auto", False
                r.msgs.clear()
                r.blocked_t = 0.0

    def set_mode(self, name, mode):
        self.robots[name].mode = mode
        print(f"[{name}] {'자동' if mode == 'auto' else '수동'} 모드")

    # --- 프레임 처리
    def tick(self, dt, playing):
        if not playing:
            if self.playing:                      # Stop 이 눌린 순간
                for r in self.robots.values():
                    r.reset()
                    self.env.set_wheels(r.root, 0.0, 0.0)
                self.env.draw([])
            self.playing = False
            return
        self.playing = True
        dt = clamp(dt, 1e-4, 0.1)
        self.t += dt
        pts = []
        for r in self.robots.values():
            r.step(dt, self.t)
            pts += r.hits
        if SHOW_HITS and (int(self.t * SCAN_HZ) != int((self.t - dt) * SCAN_HZ)):
            self.env.draw(pts)

    # --- Isaac Sim 이벤트 연결
    def start(self):
        import omni.kit.app
        import omni.timeline
        import carb.input
        import omni.appwindow
        tl = omni.timeline.get_timeline_interface()
        last = [time.time()]

        def on_update(e):
            now = time.time()
            try:
                dt = float(e.payload["dt"])
            except Exception:
                dt = now - last[0]
            last[0] = now
            self.tick(dt, tl.is_playing())
        self._sub = omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(
            on_update, name="acr_robot_control")

        K = carb.input.KeyboardInput
        KT = carb.input.KeyboardEventType
        nums = {getattr(K, f"KEY_{i + 1}"): i for i in range(9)}
        names = {K.UP: "UP", K.DOWN: "DOWN", K.LEFT: "LEFT", K.RIGHT: "RIGHT"}

        def on_key(event, *args):
            sel = self.robots.get(self.selected)
            if event.type == KT.KEY_PRESS:
                if event.input in names and sel:
                    sel.keys.add(names[event.input])
                elif event.input == K.SPACE and sel:
                    sel.keys.clear()
                elif event.input == K.M and sel:
                    self.set_mode(self.selected, "manual" if sel.mode == "auto" else "auto")
                elif event.input == K.R and sel:
                    self.restart(self.selected)
                    print(f"[{self.selected}] 자동 경로를 처음부터 다시 시작")
                elif event.input in nums:
                    i = nums[event.input]
                    if i < len(self.order):
                        self.selected = self.order[i]
                        print(f"조종 로봇: {self.selected}")
            elif event.type == KT.KEY_RELEASE and event.input in names:
                for r in self.robots.values():
                    r.keys.discard(names[event.input])
            return True
        self._kb = omni.appwindow.get_default_app_window().get_keyboard()
        self._iface = carb.input.acquire_input_interface()
        self._kb_sub = self._iface.subscribe_to_keyboard_events(self._kb, on_key)

        for r in self.robots.values():           # 저장된 USD 의 기본 속도를 0 으로 덮어씀
            self.env.set_wheels(r.root, 0.0, 0.0)

    def stop(self):
        if self._sub is not None:
            self._sub.unsubscribe() if hasattr(self._sub, "unsubscribe") else None
            self._sub = None
        if self._kb_sub is not None:
            self._iface.unsubscribe_to_keyboard_events(self._kb, self._kb_sub)
            self._kb_sub = None


def start():
    old = getattr(builtins, "_acr_ctl", None)
    if old is not None:
        try:
            old.stop()
        except Exception as ex:
            print("이전 제어기 정리 중 오류(무시 가능):", ex)
    env = IsaacEnv()
    ctl = Controller(env)
    if not ctl.robots:
        print("로봇(/World/P40_*, /World/RS6_*)을 찾지 못했습니다. scenes/main.usd 를 열었는지 확인하세요.")
        return None
    ctl.start()
    builtins._acr_ctl = ctl
    print("로봇 제어 시작:", ", ".join(ctl.robots), "| Play 를 누르면 자동 경로로 움직입니다.")
    print("번호:", ", ".join(f"{i + 1}={n}" for i, n in enumerate(ctl.order[:9])))
    print("키: 1~9 로봇선택, M 자동/수동, 방향키 주행, SPACE 정지, R 경로 재시작 (뷰포트 클릭 후)")
    return ctl


if not globals().get("ACR_NO_START"):
    start()