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
    x = UsdGeom.Xform.Define(stage, "/World/RS6/" + name)
    x.AddTranslateOp().Set(Gf.Vec3d(*pos))
    UsdPhysics.RigidBodyAPI.Apply(x.GetPrim())
    return str(x.GetPath())

def joint(cls, name, parent, child, pos0, axis):
    j = cls.Define(stage, "/World/RS6/joints/" + name)
    j.CreateBody0Rel().SetTargets([Sdf.Path(parent)])
    j.CreateBody1Rel().SetTargets([Sdf.Path(child)])
    j.CreateLocalPos0Attr(Gf.Vec3f(*pos0))
    j.CreateLocalPos1Attr(Gf.Vec3f(0, 0, 0))
    j.CreateAxisAttr(axis)
    return j

# ===== 아티큘레이션 루트 =====
robot = UsdGeom.Xform.Define(stage, "/World/RS6")
UsdPhysics.ArticulationRootAPI.Apply(robot.GetPrim())

# ===== 1. 본체 (Base) =====
base = link("base_link", (0, 0, 0))

# ===== 2. 구동 바퀴 (Wheels) =====
for name, sy in (("left_wheel", 1), ("right_wheel", -1)):
    pos = (0, sy * 0.31, 0.0825)  # (0, ±TRACK/2, WHEEL_D/2)
    w = link(name, pos)
    joint(UsdPhysics.RevoluteJoint, name + "_joint", base, w, pos, "Y")

# ===== 3. 좌우 지지대 (Supports) =====
for name, sy in (("left_support", 1), ("right_support", -1)):
    pos = (0.0, sy * 0.45, 0.14)  # (MAST_X, ±0.45, 0.14)
    s = link(name, pos)
    joint(UsdPhysics.PrismaticJoint, name + "_joint", base, s, pos, "Y")

# ===== 4. 갠트리 승강대 (Gantry Lift) =====
car = link("gantry_carriage", (0.0, 0, 0.4))  # (MAST_X, 0, GANTRY[0])
joint(UsdPhysics.PrismaticJoint, "gantry_lift", base, car, (0.0, 0, 0.4), "Z")

# ===== 5. 포크 회전 (Fork Rotate) =====
rot = link("fork_rotate", (0.0, 0, 0.48))  # (MAST_X, 0, GANTRY[0] + 0.08)
joint(UsdPhysics.RevoluteJoint, "fork_rotate", car, rot, (0, 0, 0.08), "Z")

# ===== 6. 포크 신축 (Fork Length) =====
fk = link("fork_length", (0.0, 0, 0.52))  # (MAST_X, 0, GANTRY[0] + 0.12)
joint(UsdPhysics.PrismaticJoint, "fork_length", rot, fk, (0, 0, 0.04), "X")