# RS6-DX 근사 모델 - 3단계: 물리 재질, 질량, 무게중심, 충돌체 추가 (드라이브/리미트 제외)
# Isaac Sim: 새 빈 스테이지(File > New)에서 실행 후 Play를 눌러 안정성 확인
import math
from pxr import Usd, UsdGeom, UsdPhysics, UsdShade, Gf, Sdf, Vt

# ===== 로봇 설정값 및 치수 =====
FOOTPRINT = [(0.9, 0.0), (0.886, 0.156), (0.846, 0.308), (0.779, 0.45), (0.748, 0.47),
             (0.0, 0.47), (-0.748, 0.47), (-0.779, 0.45), (-0.846, 0.308),
             (-0.886, 0.156), (-0.9, 0.0), (-0.886, -0.156), (-0.846, -0.308),
             (-0.779, -0.45), (-0.748, -0.47), (0.0, -0.47), (0.748, -0.47),
             (0.779, -0.45), (0.846, -0.308), (0.886, -0.156)]
TRACK = 0.62
GANTRY_MIN = 0.4
LIDARS = [((0.703, -0.428), -0.576), ((-0.703, 0.428), 2.565)]
WHEEL_D, WHEEL_W = 0.165, 0.04
BODY_TOP, CLEARANCE = 0.25, 0.03
CASTER_R = 0.03
MAST_X, MAST_DEPTH, MAST_WIDTH, MAST_H = 0.0, 0.15, 0.50, 6.3
FORK_GAP = 0.40
MASS_BASE, COM_Z = 250.0, 0.30

try:
    import omni.usd
    stage = omni.usd.get_context().get_stage()
except ImportError:
    stage = Usd.Stage.CreateInMemory()

UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
UsdGeom.SetStageMetersPerUnit(stage, 1.0)
UsdPhysics.SetStageKilogramsPerUnit(stage, 1.0)
stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, "/World").GetPrim())
scene = UsdPhysics.Scene.Define(stage, "/World/PhysicsScene")
scene.CreateGravityDirectionAttr(Gf.Vec3f(0, 0, -1))
scene.CreateGravityMagnitudeAttr(9.81)


def material(name, friction):
    m = UsdShade.Material.Define(stage, "/World/Materials/" + name)
    api = UsdPhysics.MaterialAPI.Apply(m.GetPrim())
    api.CreateStaticFrictionAttr(friction)
    api.CreateDynamicFrictionAttr(friction)
    try:
        from pxr import PhysxSchema
        if friction == 0:
            PhysxSchema.PhysxMaterialAPI.Apply(m.GetPrim()).CreateFrictionCombineModeAttr("min")
    except ImportError:
        pass
    return m


grip, slip = material("grip", 0.9), material("slip", 0.0)


def finish(geom, pos, color, mat, collide):
    geom.AddTranslateOp().Set(Gf.Vec3d(*pos))
    geom.CreateDisplayColorAttr([Gf.Vec3f(*color)])
    if collide:
        UsdPhysics.CollisionAPI.Apply(geom.GetPrim())
        UsdShade.MaterialBindingAPI.Apply(geom.GetPrim()).Bind(
            mat, materialPurpose="physics")


def box(path, size, pos, color, collide=False, mat=grip):
    c = UsdGeom.Cube.Define(stage, path)
    c.CreateSizeAttr(1.0)
    finish(c, pos, color, mat, collide)
    c.AddScaleOp().Set(Gf.Vec3f(*size))


def cylinder(path, r, h, axis, pos, color, collide=False):
    c = UsdGeom.Cylinder.Define(stage, path)
    c.CreateRadiusAttr(r)
    c.CreateHeightAttr(h)
    c.CreateAxisAttr(axis)
    e = [r, r, r]
    e["XYZ".index(axis)] = h / 2
    c.CreateExtentAttr([Gf.Vec3f(*[-v for v in e]), Gf.Vec3f(*e)])
    finish(c, pos, color, grip, collide)


def prism(path, poly, z0, z1, color):
    n = len(poly)
    pts = [Gf.Vec3f(x, y, z0) for x, y in poly] + [Gf.Vec3f(x, y, z1) for x, y in poly]
    counts = [n, n] + [4] * n
    idx = list(range(n, 2 * n)) + list(range(n - 1, -1, -1))
    for i in range(n):
        j = (i + 1) % n
        idx += [i, j, n + j, n + i]
    m = UsdGeom.Mesh.Define(stage, path)
    m.CreatePointsAttr(Vt.Vec3fArray(pts))
    m.CreateFaceVertexCountsAttr(counts)
    m.CreateFaceVertexIndicesAttr(idx)
    m.CreateSubdivisionSchemeAttr("none")
    m.CreateDisplayColorAttr([Gf.Vec3f(*color)])
    UsdPhysics.CollisionAPI.Apply(m.GetPrim())
    UsdPhysics.MeshCollisionAPI.Apply(m.GetPrim()).CreateApproximationAttr("convexHull")
    UsdShade.MaterialBindingAPI.Apply(m.GetPrim()).Bind(grip, materialPurpose="physics")


def link(name, pos, mass):
    x = UsdGeom.Xform.Define(stage, "/World/RS6/" + name)
    x.AddTranslateOp().Set(Gf.Vec3d(*pos))
    UsdPhysics.RigidBodyAPI.Apply(x.GetPrim())
    UsdPhysics.MassAPI.Apply(x.GetPrim()).CreateMassAttr(mass)
    return str(x.GetPath())


def joint(cls, name, parent, child, pos0, axis):
    j = cls.Define(stage, "/World/RS6/joints/" + name)
    j.CreateBody0Rel().SetTargets([Sdf.Path(parent)])
    j.CreateBody1Rel().SetTargets([Sdf.Path(child)])
    j.CreateLocalPos0Attr(Gf.Vec3f(*pos0))
    j.CreateLocalPos1Attr(Gf.Vec3f(0, 0, 0))
    j.CreateAxisAttr(axis)
    return j


# ===== 바닥 =====
box("/World/Ground", (30, 30, 0.1), (0, 0, -0.05), (0.6, 0.6, 0.6), collide=True)

# ===== 아티큘레이션 루트 =====
robot = UsdGeom.Xform.Define(stage, "/World/RS6")
UsdPhysics.ArticulationRootAPI.Apply(robot.GetPrim())

# ===== 1. 본체 (Base) =====
base = link("base_link", (0, 0, 0), MASS_BASE)
UsdPhysics.MassAPI(stage.GetPrimAtPath(base)).CreateCenterOfMassAttr(Gf.Vec3f(0, 0, COM_Z))
prism(base + "/body", FOOTPRINT, CLEARANCE, BODY_TOP, (0.85, 0.85, 0.85))
for i, (sx, sy) in enumerate([(1, 1), (1, -1), (-1, 1), (-1, -1)]):
    s = UsdGeom.Sphere.Define(stage, f"{base}/caster_{i}")
    s.CreateRadiusAttr(CASTER_R)
    s.CreateExtentAttr([Gf.Vec3f(-CASTER_R), Gf.Vec3f(CASTER_R)])
    finish(s, (sx * 0.6, sy * 0.3, CASTER_R), (0.1, 0.1, 0.1), slip, True)
box(base + "/mast", (MAST_DEPTH, MAST_WIDTH, MAST_H), (MAST_X, 0, BODY_TOP + MAST_H / 2),
    (0.3, 0.3, 0.35))
for i, ((lx, ly), yaw) in enumerate(LIDARS):
    cyl = UsdGeom.Cylinder.Define(stage, f"{base}/scan_{'front' if i == 0 else 'back'}")
    cyl.CreateRadiusAttr(0.04)
    cyl.CreateHeightAttr(0.06)
    cyl.CreateAxisAttr("Z")
    cyl.CreateExtentAttr([Gf.Vec3f(-0.04, -0.04, -0.03), Gf.Vec3f(0.04, 0.04, 0.03)])
    cyl.AddTranslateOp().Set(Gf.Vec3d(lx, ly, 0.2))
    cyl.AddRotateZOp().Set(math.degrees(yaw))
    cyl.CreateDisplayColorAttr([Gf.Vec3f(1, 0.5, 0)])

# ===== 2. 구동 바퀴 (Wheels) =====
r = WHEEL_D / 2
for name, sy in (("left_wheel", 1), ("right_wheel", -1)):
    pos = (0, sy * TRACK / 2, r)
    w = link(name, pos, 4.0)
    cylinder(w + "/tire", r, WHEEL_W, "Y", (0, 0, 0), (0.05, 0.05, 0.05), collide=True)
    joint(UsdPhysics.RevoluteJoint, name + "_joint", base, w, pos, "Y")

# ===== 3. 좌우 지지대 (Supports) =====
for name, sy in (("left_support", 1), ("right_support", -1)):
    pos = (MAST_X, sy * 0.45, 0.14)
    s = link(name, pos, 3.0)
    box(s + "/arm", (0.12, 0.30, 0.06), (0, sy * 0.15, 0), (0.9, 0.3, 0.1))
    joint(UsdPhysics.PrismaticJoint, name + "_joint", base, s, pos, "Y")

# ===== 4. 갠트리 승강대 (Gantry Lift) =====
car = link("gantry_carriage", (MAST_X, 0, GANTRY_MIN), 30.0)
box(car + "/frame", (0.35, 0.70, 0.12), (0, 0, 0), (0.2, 0.2, 0.2))
joint(UsdPhysics.PrismaticJoint, "gantry_lift", base, car, (MAST_X, 0, GANTRY_MIN), "Z")

# ===== 5. 포크 회전 (Fork Rotate) =====
rot = link("fork_rotate", (MAST_X, 0, GANTRY_MIN + 0.08), 10.0)
cylinder(rot + "/disc", 0.25, 0.04, "Z", (0, 0, 0), (1, 0.6, 0))
joint(UsdPhysics.RevoluteJoint, "fork_rotate", car, rot, (0, 0, 0.08), "Z")

# ===== 6. 포크 신축 (Fork Length) =====
fk = link("fork_length", (MAST_X, 0, GANTRY_MIN + 0.12), 8.0)
for k, sy in enumerate((1, -1)):
    box(f"{fk}/arm_{k}", (1.0, 0.03, 0.02), (0.5 + 0.1, sy * FORK_GAP / 2, 0), (1, 0.6, 0))
box(fk + "/bridge", (0.05, FORK_GAP + 0.03, 0.02), (0.1, 0, 0), (1, 0.6, 0))
joint(UsdPhysics.PrismaticJoint, "fork_length", rot, fk, (0, 0, 0.04), "X")

print("RS6 3단계(물리/충돌체) 생성 완료. Play를 눌러 안정성을 확인하세요.")