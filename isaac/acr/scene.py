"""맵과 로봇을 불러와 씬을 만든다. 메모리에서만 만들므로 USD 원본은 바뀌지 않는다."""
from pathlib import Path

import omni.usd
from pxr import Gf, Usd, UsdGeom, UsdLux, UsdPhysics

from .panda import TOOL
from .totes import add_totes

PANDA = str(Path(__file__).resolve().parent.parent / "assets" / "robots" / "panda.usd")


def build_scene(app, cfg):
    ctx = omni.usd.get_context()
    ctx.new_stage()
    app.update()
    stage = ctx.get_stage()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdPhysics.SetStageKilogramsPerUnit(stage, 1.0)
    stage.SetTimeCodesPerSecond(60)
    stage.SetStartTimeCode(0)
    stage.SetEndTimeCode(1_000_000)   # 재생 시간이 처음으로 되돌아가지 않게 길게 잡음
    stage.GetRootLayer().subLayerPaths.append(cfg["settings"]["map"])

    for name, r in cfg["robots"].items():
        add_robot(stage, name, cfg["types"][r["type"]], r["start"])
    add_totes(stage, cfg["totes"])

    if not any(p.HasAPI(UsdLux.LightAPI) for p in stage.Traverse()):
        UsdLux.DomeLight.Define(stage, "/World/DomeLight").CreateIntensityAttr(1000.0)

    for _ in range(5):
        app.update()
    while ctx.get_stage_loading_status()[2] > 0:
        app.update()
    set_camera()
    return stage


def add_robot(stage, name, rtype, start):
    # src 변수를 유지해야 Prim 을 검사하는 동안 스테이지가 닫히지 않는다
    src = Usd.Stage.Open(rtype["usd"])
    if not src.GetPrimAtPath(rtype["prim"]):
        raise ValueError(f"{rtype['usd']} 안에 {rtype['prim']} 이 없습니다")
    x, y, yaw = start
    xf = UsdGeom.Xform.Define(stage, f"/World/{name}")
    xf.GetPrim().GetReferences().AddReference(rtype["usd"], rtype["prim"])
    keep_awake(stage, str(xf.GetPath()))
    xf.AddTranslateOp().Set(Gf.Vec3d(x, y, 0.0))
    xf.AddRotateZOp().Set(float(yaw))


def keep_awake(stage, root):
    """가만히 서 있어도 물리 계산에서 빠지지 않게 한다. 잠든 P40 의 토트를 암이 건드리면 리프트가 힘을 잃고 내려앉았다"""
    from pxr import PhysxSchema, Usd, UsdPhysics
    for p in Usd.PrimRange(stage.GetPrimAtPath(root)):
        if p.HasAPI(UsdPhysics.ArticulationRootAPI):
            a = PhysxSchema.PhysxArticulationAPI.Apply(p)
            a.CreateSleepThresholdAttr(0.0)
            a.CreateStabilizationThresholdAttr(0.0)


def set_camera():
    try:
        from isaacsim.core.utils.viewports import set_camera_view
        set_camera_view(eye=[-11.0, -7.0, 8.0], target=[2.0, 3.5, 0.0])
    except Exception as ex:
        print("카메라 위치 설정을 건너뜁니다:", ex)


def add_suction(stage, arm):
    """집게를 떼고 그 자리에 흡착봉을 단다. 손(panda_hand)의 +z 가 물건 쪽이다"""
    for n in ("panda_leftfinger", "panda_rightfinger", "joints/panda_finger_joint1", "joints/panda_finger_joint2", "panda_hand/visuals", "panda_hand/collisions"):
        stage.GetPrimAtPath(f"{arm}/{n}").SetActive(False)
    # 이름, 반지름, 시작과 끝 (손목에서 잰 거리), 색, 부딪히는지. 고무컵은 물건에 눌리므로 부딪히지 않게 한다
    parts = (("mount", 0.040, 0.0, 0.025, (0.25, 0.26, 0.28), True), ("ejector", 0.026, 0.025, 0.085, (0.95, 0.55, 0.05), True),
             ("stem", 0.011, 0.085, TOOL - 0.03, (0.75, 0.76, 0.78), True), ("cup", 0.018, TOOL - 0.03, TOOL, (0.08, 0.08, 0.09), False))
    for name, r, a, b, color, solid in parts:
        c = UsdGeom.Cylinder.Define(stage, f"{arm}/panda_hand/{name}")
        c.CreateRadiusAttr(r)
        c.CreateHeightAttr(b - a)
        c.AddTranslateOp().Set(Gf.Vec3d(0, 0, (a + b) / 2))
        c.CreateDisplayColorAttr([Gf.Vec3f(*color)])
        if solid:
            UsdPhysics.CollisionAPI.Apply(c.GetPrim())


def add_arms(stage):
    """맵에 acr:arm 이 있는 작업대마다 프랑카 암을 놓는다. {작업대 이름: 암 경로}"""
    out = {}
    for p in stage.GetPrimAtPath("/World/Zone/Stations").GetChildren():
        if p.GetAttribute("acr:arm"):
            path = f"/World/Arms/{p.GetName()}"
            xf = UsdGeom.Xform.Define(stage, path)
            xf.GetPrim().GetReferences().AddReference(PANDA)
            keep_awake(stage, str(xf.GetPath()))
            add_suction(stage, path)
            xf.ClearXformOpOrder()
            xf.AddTranslateOp().Set(Gf.Vec3d(*p.GetAttribute("acr:arm").Get()))
            # 바닥 고정 관절은 월드 좌표를 쓰므로 받침대 위치로 옮긴다
            fix = UsdPhysics.Joint(stage.GetPrimAtPath(path + "/root_joint"))
            fix.CreateLocalPos0Attr().Set(Gf.Vec3f(*p.GetAttribute("acr:arm").Get()))
            out[p.GetName()] = path
    return out
