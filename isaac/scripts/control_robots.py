# P40 / RS6 주행 제어: 자동 경로 + 키보드 수동 + 라이다 벽/장애물 정지
# 사용법: zone_test.usd 를 연 상태에서 Script Editor 로 실행 -> Play
import math
import time
import builtins
from pxr import Usd, UsdGeom, UsdPhysics, Gf

# ===== 로봇별 설정 =====
ROBOTS = {
    "P40_01": dict(track=0.62, wheel_r=0.0825, half_w=0.35, front=0.32, back=0.32,
                   vmax=0.8, wmax=1.2, acc=1.0, dec=3.0, stop=0.5, slow=1.3),
    "RS6_01": dict(track=0.62, wheel_r=0.0825, half_w=0.50, front=0.90, back=0.90,
                   vmax=0.5, wmax=0.6, acc=0.5, dec=2.0, stop=0.6, slow=1.5),
}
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
        pass

    def reset(self):
        pass

    def say(self, channel, state, text):
        pass

    # --- 라이다
    def cast(self, o, d, rng):
        """자기 몸에 맞은 건 건너뛰고 다음 물체까지 쏜다"""
        start = 0.0
        for _ in range(12):
            h = self.env.raycast(o + d * start, d, rng - start)
            if h is None:
                return None
            dist, path = h
            if path.startswith(self.root):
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
        pass

    def auto_cmd(self):
        pass

    def manual_cmd(self):
        pass

    # --- 매 프레임
    def step(self, dt, t):
        pass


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

    def exists(self, path):
        return self.stage.GetPrimAtPath(path).IsValid()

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
        pass

    # --- 명령 API
    def goto(self, name, points):
        pass

    def restart(self, name=None):
        pass

    def set_mode(self, name, mode):
        pass

    # --- 프레임 처리
    def tick(self, dt, playing):
        pass

    # --- Isaac Sim 이벤트 연결
    def start(self):
        pass

    def stop(self):
        pass


def start():
    pass


if not globals().get("ACR_NO_START"):
    start()