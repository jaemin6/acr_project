"""Isaac Sim 과 직접 통신하는 부분 (위치 읽기, 레이캐스트, 바퀴 구동, 재생 상태)."""
import math

import carb
import carb.settings
import omni.kit.app
import omni.timeline
from omni.physx import get_physx_scene_query_interface, get_physx_simulation_interface
from pxr import Gf, PhysicsSchemaTools, Usd, UsdGeom, UsdPhysics, UsdUtils


class IsaacEnv:
    def __init__(self, stage, show_lidar=True):
        self.stage = stage
        self.query = get_physx_scene_query_interface()
        self.timeline = omni.timeline.get_timeline_interface()
        # 물리 결과를 USD 에 써야 pose() 로 현재 위치를 읽을 수 있다
        carb.settings.get_settings().set("/physics/updateToUsd", True)
        # 프레임마다 정확히 1/60초씩 진행한다. 끄면 30 FPS 아래에서 시계만 앞서가
        # 물리와 어긋나고, 로봇이 명령보다 느리게 움직인 것처럼 된다
        carb.settings.get_settings().set("/app/player/useFixedTimeStepping", True)
        self._fast = False
        self._draw = None
        if show_lidar:
            try:
                from isaacsim.core.utils.extensions import enable_extension
                enable_extension("isaacsim.util.debug_draw")
                from isaacsim.util.debug_draw import _debug_draw
                self._draw = _debug_draw.acquire_debug_draw_interface()
            except Exception as ex:
                print("라이다 표시를 끕니다:", ex)

    def run_fast(self, render=False):
        """테스트용: 실제 시간에 맞추지 않고 가능한 한 빠르게 돌린다. 물리 간격은 그대로 1/60초"""
        self._fast = True
        if not render:
            from omni.kit.viewport.utility import get_active_viewport
            viewport = get_active_viewport()
            if viewport:
                viewport.updates_enabled = False

    # --- 재생 상태
    def play(self):
        self.timeline.play()
        if self._fast:   # 재생이 시작되면서 60 FPS 제한이 다시 켜지므로 그 뒤에 푼다
            omni.kit.app.get_app().update()
            carb.settings.get_settings().set("/app/runLoops/main/rateLimitEnabled", False)

    def is_playing(self):
        return self.timeline.is_playing()

    def is_stopped(self):
        return self.timeline.is_stopped()

    def time(self):
        return self.timeline.get_current_time()

    # --- 로봇
    def pose(self, path):
        prim = self.stage.GetPrimAtPath(path)
        return UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())

    def wake(self, path):
        """멈춰서 잠든 물체를 깨운다. 잠든 물체는 밑의 컨베이어가 움직여도 반응하지 않는다"""
        stage_id = UsdUtils.StageCache.Get().GetId(self.stage).ToLongInt()
        get_physx_simulation_interface().wake_up(stage_id, PhysicsSchemaTools.sdfPathToInt(path))

    def wheel_angle(self, root, side):
        """차체에 대해 바퀴가 돌아간 각도 (rad, -pi ~ pi). 엔코더 값으로 쓴다"""
        z = self.pose(f"{root}/{side}_wheel").TransformDir(Gf.Vec3d(0, 0, 1))
        r = self.pose(root + "/base_link").GetInverse().TransformDir(z)
        return math.atan2(r[0], r[2])

    def set_wheels(self, root, left, right):
        """바퀴 목표 속도 (도/초)"""
        for side, val in (("left", left), ("right", right)):
            prim = self.stage.GetPrimAtPath(f"{root}/joints/{side}_wheel_joint")
            attr = UsdPhysics.DriveAPI.Get(prim, "angular").GetTargetVelocityAttr()
            cur = attr.Get()
            if cur is None or abs(cur - val) > 1e-3:
                attr.Set(float(val))

    def set_target(self, joint, kind, value):
        """조인트 목표 위치 (m 또는 도)"""
        attr = UsdPhysics.DriveAPI.Get(self.stage.GetPrimAtPath(joint), kind).GetTargetPositionAttr()
        cur = attr.Get()
        if cur is None or abs(cur - value) > 1e-6:
            attr.Set(float(value))

    # --- 라이다
    def lidars(self, base):
        out = []
        for ch in self.stage.GetPrimAtPath(base).GetChildren():
            if not ch.GetName().startswith("scan_"):
                continue

            def get(name, default):
                a = ch.GetAttribute(name)
                v = a.Get() if a else None
                return float(v) if v is not None else default
            out.append(dict(path=str(ch.GetPath()), fov=get("lidar:fovDeg", 270.0),
                            range=get("lidar:rangeM", 10.0), res=max(get("lidar:resDeg", 2.0), 0.5)))
        return out

    def raycast(self, o, d, dist):
        """(거리, 맞은 물체 경로) 또는 None"""
        h = self.query.raycast_closest(carb.Float3(o[0], o[1], o[2]),
                                       carb.Float3(d[0], d[1], d[2]), float(dist))
        if not h or not h.get("hit", True):
            return None
        return float(h["distance"]), str(h.get("collision", ""))

    def draw(self, pts):
        if self._draw is None:
            return
        try:
            self._draw.clear_points()
            if pts:
                self._draw.draw_points([(p[0], p[1], p[2]) for p in pts],
                                       [(1.0, 0.1, 0.1, 1.0)] * len(pts), [6] * len(pts))
        except Exception as ex:
            print("라이다 표시를 끕니다:", ex)
            self._draw = None
