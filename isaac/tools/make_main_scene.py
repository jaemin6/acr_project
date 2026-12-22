# -*- coding: utf-8 -*-
"""
build_warehouse_zone.usd 를 [맵] + [로봇 참조] 로 분리해 scenes/main.usd 를 만든다.
Isaac Sim 4.5.0: Window > Script Editor 에서 실행.

- 처음 실행: assets/env/warehouse_map.usd(로봇 없는 맵)와 scenes/main.usd 생성
- 다시 실행: ADD 에 새로 적은 로봇만 main.usd 에 추가 (기존 내용은 유지)
- 원본 build_warehouse_zone.usd, p40.usd, rs6.usd 는 수정하지 않는다.
"""
import os
import shutil

from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics

ROOT = "/home/jemini/acr_project/isaac"

# ===== 추가할 로봇: 이름, x[m], y[m], 방향[도] =====
# 이름은 반드시 P40_ 또는 RS6_ 로 시작 (제어 스크립트가 이 이름으로 종류를 구분)
ADD = [
    # ("P40_02", -2.0, 4.208, 0.0),   # 두 번째 통로 입구
    # ("RS6_02", 8.0, -3.0, 0.0),     # RS6_01 의 동쪽 4 m
]

# 종류: (main.usd 기준 로봇 USD 경로, 그 안의 로봇 Prim)
TYPES = {
    "P40_": ("../assets/robots/p40.usd", "/World/P40"),
    "RS6_": ("../assets/robots/rs6.usd", "/World/RS6"),
}
SRC = ROOT + "/scenes/build_warehouse_zone.usd"
MAP = ROOT + "/assets/env/warehouse_map.usd"
MAIN = ROOT + "/scenes/main.usd"


def type_of(name):
    return next((v for k, v in TYPES.items() if name.startswith(k)), None)


def robots_in(stage):
    return [p.GetName() for p in stage.GetPrimAtPath("/World").GetChildren() if type_of(p.GetName())]


def split():
    """맵에서 로봇을 빼고 main.usd 를 새로 만든다."""
    src = Usd.Stage.Open(SRC)
    names = robots_in(src)
    print("맵 안의 로봇:", names)

    os.makedirs(os.path.dirname(MAP), exist_ok=True)
    shutil.copy2(SRC, MAP)
    wmap = Usd.Stage.Open(MAP)
    for n in names:
        wmap.RemovePrim("/World/" + n)
    wmap.Save()

    stage = Usd.Stage.CreateNew(MAIN)
    layer = stage.GetRootLayer()
    # 서브레이어로 불러오면 /World/Zone 같은 기존 경로가 그대로 유지된다
    layer.subLayerPaths.append("../assets/env/warehouse_map.usd")
    layer.defaultPrim = "World"
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdPhysics.SetStageKilogramsPerUnit(stage, 1.0)
    Sdf.CreatePrimInLayer(layer, "/World")
    for n in names:  # 위치와 씬에서 바꾼 값까지 그대로 옮기고, 참조만 상대 경로로 교체
        path = "/World/" + n
        Sdf.CopySpec(src.GetRootLayer(), path, layer, path)
        stage.GetPrimAtPath(path).GetReferences().SetReferences([Sdf.Reference(*type_of(n))])
    return stage


def main():
    need = [ROOT + "/scenes/" + usd for usd, _ in TYPES.values()]
    if not os.path.exists(MAIN):
        need.append(SRC)
    missing = [os.path.normpath(f) for f in need if not os.path.isfile(f)]
    bad = [a[0] for a in ADD if not type_of(a[0])]
    if missing or bad:
        print("[중단] 없는 파일:", missing, "/ 잘못된 로봇 이름:", bad)
        return
    for usd, prim in TYPES.values():
        robot = Usd.Stage.Open(ROOT + "/scenes/" + usd)
        if not robot.GetPrimAtPath(prim):
            print(f"[중단] {usd} 안에 {prim} 이 없습니다")
            return

    if os.path.exists(MAIN):
        print("main.usd 가 이미 있음: 새 로봇만 추가")
        stage = Usd.Stage.Open(MAIN)
    elif os.path.exists(MAP):
        print("[중단] main.usd 는 없는데 warehouse_map.usd 가 있습니다. 확인 후 이름을 바꾸고 다시 실행하세요:", MAP)
        return
    else:
        stage = split()

    stage.SetEditTarget(stage.GetRootLayer())
    for name, x, y, yaw in ADD:
        if stage.GetPrimAtPath("/World/" + name):
            print("이미 있음:", name)
            continue
        xf = UsdGeom.Xform.Define(stage, "/World/" + name)
        xf.GetPrim().GetReferences().AddReference(*type_of(name))
        xf.AddTranslateOp().Set(Gf.Vec3d(x, y, 0.0))
        xf.AddRotateZOp().Set(yaw)
        print("추가:", name, (x, y), yaw)
    stage.Save()

    scenes = [str(p.GetPath()) for p in stage.Traverse() if p.IsA(UsdPhysics.Scene)]
    print("완료:", MAIN)
    print("로봇:", robots_in(stage), "| PhysicsScene:", scenes)


main()