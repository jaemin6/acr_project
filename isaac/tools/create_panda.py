"""프랑카 판다 USD 를 만든다: Isaac Sim 에 들어 있는 URDF 를 변환하고 관절 힘과 손가락 마찰을 정한다.

실행:  <Isaac Sim 폴더>/python.sh tools/create_panda.py      결과: assets/robots/panda.usd
"""
import os
import shutil
import sys

from isaacsim import SimulationApp

app = SimulationApp({"headless": True})

import traceback
from pathlib import Path

import omni.kit.commands
from isaacsim.core.utils.extensions import get_extension_path_from_name
from pxr import Usd, UsdPhysics, UsdShade

OUT = Path(__file__).resolve().parent.parent / "assets" / "robots" / "panda.usd"
# 관절 각도 1도당 힘. 팔을 뻗고도 처지지 않게 하면서 떨리지 않을 만큼
ARM, FINGER = (400.0, 40.0, 87.0), (2000.0, 100.0, 40.0)      # 강성, 감쇠, 최대 힘


def main():
    _, cfg = omni.kit.commands.execute("URDFCreateImportConfig")
    cfg.merge_fixed_joints = False
    cfg.fix_base = True
    cfg.import_inertia_tensor = True
    cfg.self_collision = False
    cfg.make_default_prim = True
    cfg.create_physics_scene = False
    urdf = get_extension_path_from_name("isaacsim.asset.importer.urdf") + "/data/urdf/robots/franka_description/robots/panda_arm_hand.urdf"
    ok, path = omni.kit.commands.execute("URDFParseAndImportFile", urdf_path=urdf, import_config=cfg, dest_path=str(OUT))
    print("[변환]", ok, path)
    stage = Usd.Stage.Open(str(OUT))
    root = stage.GetDefaultPrim()
    grip = UsdShade.Material.Define(stage, f"{root.GetPath()}/finger_material")
    api = UsdPhysics.MaterialAPI.Apply(grip.GetPrim())
    api.CreateStaticFrictionAttr(1.2)
    api.CreateDynamicFrictionAttr(1.0)
    n = 0
    for p in stage.Traverse():
        for joint, kind, (k, d, f) in ((UsdPhysics.RevoluteJoint, "angular", ARM), (UsdPhysics.PrismaticJoint, "linear", FINGER)):
            if p.IsA(joint):
                drive = UsdPhysics.DriveAPI.Apply(p, kind)
                drive.CreateTypeAttr("force")
                drive.CreateStiffnessAttr(k)
                drive.CreateDampingAttr(d)
                drive.CreateMaxForceAttr(f)
                n += 1
                print("[관절]", p.GetPath())
        if "finger" in p.GetName() and p.HasAPI(UsdPhysics.RigidBodyAPI):
            UsdShade.MaterialBindingAPI.Apply(p).Bind(grip, materialPurpose="physics")
    # 변환기가 나눠 놓은 파일을 하나로 합친다
    stage.Flatten().Export(str(OUT) + ".tmp.usd")
    del stage
    shutil.rmtree(OUT.parent / "configuration")
    os.replace(str(OUT) + ".tmp.usd", OUT)
    stage = Usd.Stage.Open(str(OUT))
    for p in stage.Traverse():
        if p.HasAPI(UsdPhysics.RigidBodyAPI) or p.HasAPI(UsdPhysics.ArticulationRootAPI):
            print("[몸체]", p.GetPath(), p.HasAPI(UsdPhysics.ArticulationRootAPI))
    print("[외부 파일]", [r for r in stage.GetRootLayer().GetExternalReferences()])
    print(f"[테스트] 관절 {n}개, {OUT.stat().st_size / 1e6:.1f} MB | {'통과' if n == 9 else '실패'}")
    return 0 if n == 9 else 1


if __name__ == "__main__":
    code = 1
    try:
        code = main()
    except Exception:
        traceback.print_exc()
    sys.stdout.flush()
    sys.stderr.flush()
    os._exit(code)
