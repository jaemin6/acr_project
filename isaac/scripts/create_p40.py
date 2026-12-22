from pxr import Usd, UsdGeom, UsdPhysics, Gf, Sdf

# ===== 스테이지 및 물리 씬 기본 설정 =====
stage = Usd.Stage.CreateInMemory()  # 또는 omni.usd.get_context().get_stage()
UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
UsdGeom.SetStageMetersPerUnit(stage, 1.0)
UsdPhysics.SetStageKilogramsPerUnit(stage, 1.0)
stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, "/World").GetPrim())
UsdPhysics.Scene.Define(stage, "/World/PhysicsScene")

# ===== 헬퍼 함수 (최소 구조) =====
def link(name, pos):
    x = UsdGeom.Xform.Define(stage, "/World/P40/" + name)
    x.AddTranslateOp().Set(Gf.Vec3d(*pos))
    UsdPhysics.RigidBodyAPI.Apply(x.GetPrim())
    return str(x.GetPath())

def joint(cls, name, parent, child, pos0, axis):
    j = cls.Define(stage, "/World/P40/joints/" + name)
    j.CreateBody0Rel().SetTargets([Sdf.Path(parent)])
    j.CreateBody1Rel().SetTargets([Sdf.Path(child)])
    j.CreateLocalPos0Attr(Gf.Vec3f(*pos0))
    j.CreateLocalPos1Attr(Gf.Vec3f(0, 0, 0))
    j.CreateAxisAttr(axis)
    return j

# ===== 아티큘레이션 루트 =====
robot = UsdGeom.Xform.Define(stage, "/World/P40")
UsdPhysics.ArticulationRootAPI.Apply(robot.GetPrim())

# ===== 1. 본체 (Base) =====
base = link("base_link", (0, 0, 0))

# ===== 2. 구동 바퀴 (Wheels) =====
for name, sy in (("left_wheel", 1), ("right_wheel", -1)):
    pos = (0, sy * 0.31, 0.0825)  # (0, ±TRACK/2, r)
    w = link(name, pos)
    joint(UsdPhysics.RevoluteJoint, name + "_joint", base, w, pos, "Y")

# ===== 3. 리프트 (Lift) =====
lift = link("lift_plate", (0, 0, 0.26))  # LIFT_MIN
joint(UsdPhysics.PrismaticJoint, "linear_motor", base, lift, (0, 0, 0.26), "Z")

# ===== 4. 회전판 (Turn Plate) =====
turn = link("turn_plate", (0, 0, 0.273))  # LIFT_MIN + 0.013
joint(UsdPhysics.RevoluteJoint, "turn_plate_rotational_motor", lift, turn, (0, 0, 0.013), "Z")