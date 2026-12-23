"""ACR 시뮬레이션 실행 파일.

실행:  <Isaac Sim 폴더>/python.sh main.py     (pip 설치라면 python main.py)
설정:  configs/robots.yaml
"""
from isaacsim import SimulationApp

app = SimulationApp({"headless": False, "width": 1280, "height": 720})

# 아래 모듈은 Isaac Sim 이 켜진 뒤에만 불러올 수 있다
import sys
import time
import traceback
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))

from acr.config import load_config
from acr.controller import Controller
from acr.scene import build_scene
from acr.sim import IsaacEnv

# ===== 설정 =====
RS6_PATH = "/World/RS6_01"   # 접지력을 수정하고 진단할 로봇 경로
P40_PATH = "/World/P40_01"   # 비교할 정상 로봇 경로
CASTER_LIFT = 0.005          # 캐스터를 올릴 높이(m). 많이 흔들리면 0.003
DEBUG = True                 # 진단 출력. 문제가 해결되면 False
DEBUG_EVERY = 60             # 몇 프레임마다 출력할지


# ===== RS6 바퀴 접지력 수정 =====
def fix_traction(stage, root_path, lift):
    """캐스터를 살짝 올려 바퀴에 무게를 싣고, 마찰을 다시 설정한다."""
    from pxr import PhysxSchema, UsdGeom, UsdPhysics, UsdShade

    def make_material(path, friction, combine):
        mat = UsdShade.Material.Define(stage, path)
        api = UsdPhysics.MaterialAPI.Apply(mat.GetPrim())
        api.CreateStaticFrictionAttr(friction)
        api.CreateDynamicFrictionAttr(friction)
        physx = PhysxSchema.PhysxMaterialAPI.Apply(mat.GetPrim())
        physx.CreateFrictionCombineModeAttr(combine)
        return mat

    def bind(prim, mat):
        UsdShade.MaterialBindingAPI.Apply(prim).Bind(
            mat, UsdShade.Tokens.strongerThanDescendants, "physics"
        )

    tire_mat = make_material("/World/TireMaterial", 1.0, "max")
    caster_mat = make_material("/World/CasterMaterial", 0.0, "min")

    # 바퀴: 마찰을 높인다
    for side in ("left", "right"):
        bind(stage.GetPrimAtPath(f"{root_path}/{side}_wheel/tire"), tire_mat)

    # 캐스터: 위로 올리고 마찰을 없앤다
    for prim in stage.GetPrimAtPath(f"{root_path}/base_link").GetChildren():
        if not prim.GetName().startswith("caster"):
            continue
        bind(prim, caster_mat)
        for op in UsdGeom.Xformable(prim).GetOrderedXformOps():
            if op.GetOpType() == UsdGeom.XformOp.TypeTranslate:
                v = op.Get()
                op.Set(type(v)(v[0], v[1], v[2] + lift))
                print(f"[접지] {prim.GetName()} z: {v[2]:.4f} -> {v[2] + lift:.4f}")
                break
        else:
            print(f"[접지] {prim.GetName()}: 위치 값이 없어 못 올렸습니다")


# ===== 진단: 바퀴 회전축 방향 =====
def check_axes(stage, root_path):
    """차체 기준으로 바퀴 조인트의 축과 타이어 모양의 축을 출력한다."""
    from pxr import Gf, Usd, UsdGeom, UsdPhysics

    root = stage.GetPrimAtPath(root_path)
    if not root.IsValid():
        print("[축] 경로 없음:", root_path)
        return

    unit = {"X": Gf.Vec3d(1, 0, 0), "Y": Gf.Vec3d(0, 1, 0), "Z": Gf.Vec3d(0, 0, 1)}
    xf = UsdGeom.XformCache()
    bounds = UsdGeom.BBoxCache(
        Usd.TimeCode.Default(), ["default", "render", "proxy", "guide"]
    )

    def text(v):
        v = v.GetNormalized()
        return f"({v[0]:+.2f}, {v[1]:+.2f}, {v[2]:+.2f})"

    for p in Usd.PrimRange(root):
        if not p.IsA(UsdPhysics.RevoluteJoint) or "wheel" not in p.GetName():
            continue
        j = UsdPhysics.RevoluteJoint(p)
        base = stage.GetPrimAtPath(j.GetBody0Rel().GetTargets()[0])
        wheel = stage.GetPrimAtPath(j.GetBody1Rel().GetTargets()[0])

        rot = Gf.Rotation(Gf.Quatd(j.GetLocalRot0Attr().Get()))
        axis = rot.TransformDir(unit[j.GetAxisAttr().Get()])
        print(f"[축] {p.GetPath()} 조인트 축 = {text(axis)} "
              f"위치 = {j.GetLocalPos0Attr().Get()}")

        to_base = xf.GetLocalToWorldTransform(base).GetInverse()
        for g in Usd.PrimRange(wheel, Usd.TraverseInstanceProxies()):
            if not g.HasAPI(UsdPhysics.CollisionAPI):
                continue
            if g.IsA(UsdGeom.Cylinder):
                name = UsdGeom.Cylinder(g).GetAxisAttr().Get()
            else:   # 메시라면 가장 얇은 방향을 바퀴 축으로 본다
                size = bounds.ComputeUntransformedBound(g).GetRange().GetSize()
                name = "XYZ"[min(range(3), key=lambda k: size[k])]
            m = xf.GetLocalToWorldTransform(g) * to_base
            print(f"[축]    {g.GetName()} ({g.GetTypeName()}) "
                  f"모양 축 = {text(m.TransformDir(unit[name]))}")


# ===== 진단: 바퀴 상태와 실제 이동 방향 =====
class WheelMonitor:
    """바퀴의 목표속도와 실제속도, 로봇의 전진/옆 속도를 읽는다."""

    def __init__(self, root_path):
        self.root_path = root_path
        self.art = None
        self.frame = 0
        self.failed = False

    def reset(self):
        self.art = None
        self.frame = 0

    def update(self):
        if self.failed:
            return
        self.frame += 1
        if self.frame % DEBUG_EVERY:
            return
        try:
            self._print()
        except Exception:
            # 진단이 실패해도 시뮬레이션은 계속 돌린다
            self.failed = True
            print("[진단] 로봇 상태를 읽지 못했습니다:")
            traceback.print_exc()

    def _print(self):
        if self.art is None:
            from isaacsim.core.prims import Articulation

            self.art = Articulation(
                self.root_path, name="debug_view", reset_xform_properties=False
            )
            self.art.initialize()

        # 바퀴
        target = self.art.get_applied_actions().joint_velocities
        vel = np.asarray(self.art.get_joint_velocities())[0]
        eff = np.asarray(self.art.get_measured_joint_efforts())[0]
        if target is not None:
            target = np.asarray(target)[0]
        for i, name in enumerate(self.art.dof_names):
            if "wheel" in name:
                t = "없음" if target is None else f"{target[i]:+.3f}"
                print(f"[DOF] {name}: 목표속도={t} "
                      f"실제속도={vel[i]:+.3f} 힘={eff[i]:+.1f}")

        # 차체: 월드 속도를 로봇 기준 전진/옆 속도로 바꾼다
        lin = np.asarray(self.art.get_linear_velocities())[0]
        _, quat = self.art.get_world_poses()
        w, x, y, z = np.asarray(quat)[0]
        yaw = np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
        fwd = np.cos(yaw) * lin[0] + np.sin(yaw) * lin[1]
        side = -np.sin(yaw) * lin[0] + np.cos(yaw) * lin[1]
        print(f"[이동] 전진={fwd:+.3f} 옆={side:+.3f} m/s "
              f"방향={np.degrees(yaw):+.1f}도")


def run():
    cfg = load_config(ROOT / "configs" / "robots.yaml", ROOT)
    stage = build_scene(app, cfg)

    # 물리가 시작되기 전(env.play() 전)에 접지력을 수정한다
    fix_traction(stage, RS6_PATH, CASTER_LIFT)
    if DEBUG:
        check_axes(stage, RS6_PATH)
        check_axes(stage, P40_PATH)

    env = IsaacEnv(stage, cfg["settings"]["show_lidar"])
    ctl = Controller(env, cfg)
    ctl.connect_keyboard()
    env.play()

    monitor = WheelMonitor(RS6_PATH) if DEBUG else None

    wall0, sim0 = time.time(), env.time()
    while app.is_running():
        app.update()
        ctl.update()

        if monitor:
            if env.is_playing():
                monitor.update()
            else:
                monitor.reset()

        # 시뮬레이션이 실제 시간보다 앞서면 기다리고, 많이 어긋나면 기준을 다시 잡는다
        ahead = (env.time() - sim0) - (time.time() - wall0)
        if abs(ahead) > 0.5 or not env.is_playing():
            wall0, sim0 = time.time(), env.time()
        elif ahead > 0:
            time.sleep(ahead)


if __name__ == "__main__":
    try:
        run()
    except KeyboardInterrupt:
        print("종료합니다.")
    except Exception:
        traceback.print_exc()   # close() 가 프로세스를 끝내므로 먼저 출력
    finally:
        sys.stdout.flush()
        app.close()