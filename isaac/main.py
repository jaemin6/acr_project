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

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))

from acr.config import load_config
from acr.controller import Controller
from acr.scene import build_scene
from acr.sim import IsaacEnv


def diagnose(root_path: str) -> None:
    import omni.usd
    from pxr import Usd, UsdPhysics

    stage = omni.usd.get_context().get_stage()
    root = stage.GetPrimAtPath(root_path)
    if not root.IsValid():
        print("[진단] 경로 없음:", root_path)
        return
    for p in Usd.PrimRange(root, Usd.TraverseInstanceProxies()):
        path = p.GetPath()
        if p.HasAPI(UsdPhysics.ArticulationRootAPI):
            print("[ART ROOT]", path)
        if p.HasAPI(UsdPhysics.RigidBodyAPI):
            rb = UsdPhysics.RigidBodyAPI(p)
            print(
                "[BODY]",
                path,
                "enabled=",
                rb.GetRigidBodyEnabledAttr().Get(),
                "kinematic=",
                rb.GetKinematicEnabledAttr().Get(),
            )
        if p.IsA(UsdPhysics.Joint):
            j = UsdPhysics.Joint(p)
            print(
                "[JOINT]",
                p.GetTypeName(),
                path,
                "body0=",
                j.GetBody0Rel().GetTargets(),
                "body1=",
                j.GetBody1Rel().GetTargets(),
            )
            d = UsdPhysics.DriveAPI.Get(p, "angular")
            if d:
                print(
                    "   drive: stiffness=",
                    d.GetStiffnessAttr().Get(),
                    "damping=",
                    d.GetDampingAttr().Get(),
                    "maxForce=",
                    d.GetMaxForceAttr().Get(),
                )


def run():
    cfg = load_config(ROOT / "configs" / "robots.yaml", ROOT)
    stage = build_scene(app, cfg)
    diagnose("/World/RS6_01")   # 실제 prim 경로로 변경 (또는 cfg 기반으로 동적 전달)
    env = IsaacEnv(stage, cfg["settings"]["show_lidar"])
    ctl = Controller(env, cfg)
    ctl.connect_keyboard()
    env.play()

    wall0, sim0 = time.time(), env.time()
    while app.is_running():
        app.update()
        ctl.update()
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