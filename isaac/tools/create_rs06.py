# RS6-DX 근사 모델 생성 (Isaac Sim: Window > Script Editor 에서 실행 후 Play)
# 새 빈 스테이지(File > New)에서 실행하세요.
# 저장은 Play 전이나 Stop 상태에서 하세요. 재생 중에 저장하면 그 순간의 위치와 속도가 파일에 남습니다.
# 충돌체는 본체, 바퀴, 보조바퀴만 있습니다. 마스트와 포크는 눈에 보이기만 합니다.
import math
from pxr import Usd, UsdGeom, UsdPhysics, UsdShade, Gf, Sdf, Vt

# ===== 로봇 설정값에서 확인 (matrix_rs6_dx_v40.yaml) =====
FOOTPRINT = [(0.9, 0.0), (0.886, 0.156), (0.846, 0.308), (0.779, 0.45), (0.748, 0.47),
             (0.0, 0.47), (-0.748, 0.47), (-0.779, 0.45), (-0.846, 0.308),
             (-0.886, 0.156), (-0.9, 0.0), (-0.886, -0.156), (-0.846, -0.308),
             (-0.779, -0.45), (-0.748, -0.47), (0.0, -0.47), (0.748, -0.47),
             (0.779, -0.45), (0.846, -0.308), (0.886, -0.156)]
TRACK = 0.62                      # wheel_dist
GANTRY = (0.4, 6.1)               # gantry_lift 범위 (m), 최대속도 0.5 m/s
FORK_ROTATE = (-0.18, 3.32)       # rad
FORK_LENGTH = (0.0, 1.57)         # m   ※ 파일 순서로 추정, 확인 필요
FORK_WIDTH = (0.33, 0.49)         # m
FORK_FINGER = (0.0, 3.0)          # fork_finger. 단위 불확실(rad로 가정)
SUPPORT_MAX = 0.23                # left/right_support 이동량 (m)
LIDARS = [((0.703, -0.428), -0.576), ((-0.703, 0.428), 2.565)]  # URDF
# ===== 임시 가정값 (실측 후 수정) =====
WHEEL_D, WHEEL_W = 0.165, 0.04    # 타 기종 설정값을 빌림
BODY_TOP, CLEARANCE = 0.25, 0.03
LIDAR_Z = BODY_TOP + 0.05          # 라이다 높이: 몸체 위에 올려 자기 몸에 안 가리게 함
LIDAR_FOV, LIDAR_RANGE, LIDAR_RES = 270.0, 10.0, 2.0  # 시야각(도), 최대거리(m), 각도 간격(도). 실제 사양 확인 필요
CASTER_R = 0.03
CASTER_GAP = 0.002                # 캐스터를 바닥에서 띄우는 높이(m). 무게가 구동 바퀴에 실리게 함
MAST_X, MAST_DEPTH, MAST_WIDTH, MAST_H = 0.0, 0.15, 0.50, 6.3
MASS_BASE, COM_Z = 250.0, 0.30    # 무게중심을 낮게 줘서 전도를 막음
# ===== 시험 동작 =====
DRIVE_V = 0.3        # m/s
GANTRY_H = 1.30      # m (실제 로봇 대기값: 1.301)
ROTATE_RAD = 0.0     # rad (실제 대기값 약 0. 옆으로 돌리려면 1.57)
FORK_EXT = 0.0       # m (실제 대기값 약 0. 뻗으려면 0.8)
FINGER_POS = 1.0     # 실제 대기값: 1.0
FORK_GAP = 0.40      # m
SUPPORT_EXT = 0.0    # m

try:
    import omni.usd
    stage = omni.usd.get_context().get_stage()
except ImportError:
    stage = Usd.Stage.CreateInMemory()

for _p in ("/World/Ground", "/World/RS6", "/World/Materials"):
    if stage.GetPrimAtPath(_p):
        stage.RemovePrim(_p)  # 다시 실행해도 겹치지 않게 초기화 (PhysicsScene은 유지)
UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
UsdGeom.SetStageMetersPerUnit(stage, 1.0)
UsdPhysics.SetStageKilogramsPerUnit(stage, 1.0)
stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, "/World").GetPrim())
scene = UsdPhysics.Scene.Define(stage, "/World/PhysicsScene")
scene.CreateGravityDirectionAttr(Gf.Vec3f(0, 0, -1))
scene.CreateGravityMagnitudeAttr(9.81)


def material(name, friction):
    m = UsdShade.Material.Define(stage, "/World/RS6/Materials/" + name)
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


def sphere(path, r, pos, color, mat):
    s = UsdGeom.Sphere.Define(stage, path)
    s.CreateRadiusAttr(r)
    s.CreateExtentAttr([Gf.Vec3f(-r), Gf.Vec3f(r)])
    finish(s, pos, color, mat, True)
    return s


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


def drive(j, kind, stiffness, damping, max_force, pos=0.0, vel=0.0):
    d = UsdPhysics.DriveAPI.Apply(j.GetPrim(), kind)
    d.CreateTypeAttr("force")
    d.CreateStiffnessAttr(stiffness)
    d.CreateDampingAttr(damping)
    d.CreateMaxForceAttr(max_force)
    d.CreateTargetPositionAttr(pos)
    d.CreateTargetVelocityAttr(vel)


def limits(j, lo, hi):
    j.CreateLowerLimitAttr(lo)
    j.CreateUpperLimitAttr(hi)



def lidar_attrs(prim):
    """제어 스크립트가 읽는 라이다 설정값을 prim에 기록"""
    for n, v in (("lidar:fovDeg", LIDAR_FOV), ("lidar:rangeM", LIDAR_RANGE), ("lidar:resDeg", LIDAR_RES)):
        prim.CreateAttribute(n, Sdf.ValueTypeNames.Float).Set(float(v))

# 바닥
box("/World/Ground", (30, 30, 0.1), (0, 0, -0.05), (0.6, 0.6, 0.6), collide=True)

# 본체
robot = UsdGeom.Xform.Define(stage, "/World/RS6")
UsdPhysics.ArticulationRootAPI.Apply(robot.GetPrim())
base = link("base_link", (0, 0, 0), MASS_BASE)
UsdPhysics.MassAPI(stage.GetPrimAtPath(base)).CreateCenterOfMassAttr(Gf.Vec3f(0, 0, COM_Z))
prism(base + "/body", FOOTPRINT, CLEARANCE, BODY_TOP, (0.85, 0.85, 0.85))
for i, (sx, sy) in enumerate([(1, 1), (1, -1), (-1, 1), (-1, -1)]):
    sphere(f"{base}/caster_{i}", CASTER_R, (sx * 0.6, sy * 0.3, CASTER_R + CASTER_GAP),
           (0.1, 0.1, 0.1), slip)
box(base + "/mast", (MAST_DEPTH, MAST_WIDTH, MAST_H), (MAST_X, 0, BODY_TOP + MAST_H / 2),
    (0.3, 0.3, 0.35))
for i, ((lx, ly), yaw) in enumerate(LIDARS):
    cyl = UsdGeom.Cylinder.Define(stage, f"{base}/scan_{'front' if i == 0 else 'back'}")
    cyl.CreateRadiusAttr(0.04)
    cyl.CreateHeightAttr(0.06)
    cyl.CreateAxisAttr("Z")
    cyl.CreateExtentAttr([Gf.Vec3f(-0.04, -0.04, -0.03), Gf.Vec3f(0.04, 0.04, 0.03)])
    cyl.AddTranslateOp().Set(Gf.Vec3d(lx, ly, LIDAR_Z))
    cyl.AddRotateZOp().Set(math.degrees(yaw))
    cyl.CreateDisplayColorAttr([Gf.Vec3f(1, 0.5, 0)])
    lidar_attrs(cyl.GetPrim())

# 구동 바퀴
r = WHEEL_D / 2
for name, sy in (("left_wheel", 1), ("right_wheel", -1)):
    pos = (0, sy * TRACK / 2, r)
    w = link(name, pos, 4.0)
    cylinder(w + "/tire", r, WHEEL_W, "Y", (0, 0, 0), (0.05, 0.05, 0.05))
    # Isaac Sim 4.5 의 기본 원기둥 충돌체는 바닥과 접촉력이 생기지 않아 바퀴가 헛돈다.
    # 원기둥은 모양으로만 쓰고, 접촉은 반지름이 같은 보이지 않는 구가 맡는다.
    sphere(w + "/tire_collider", r, (0, 0, 0), (0.05, 0.05, 0.05), grip).CreatePurposeAttr("guide")
    j = joint(UsdPhysics.RevoluteJoint, name + "_joint", base, w, pos, "Y")
    drive(j, "angular", 0.0, 200.0, 200.0, vel=math.degrees(DRIVE_V / r))

# 좌우 지지대 (바닥 근처에서 옆으로 나옴)
for name, sy in (("left_support", 1), ("right_support", -1)):
    pos = (MAST_X, sy * 0.45, 0.14)
    s = link(name, pos, 3.0)
    box(s + "/arm", (0.12, 0.30, 0.06), (0, sy * 0.15, 0), (0.9, 0.3, 0.1))
    j = joint(UsdPhysics.PrismaticJoint, name + "_joint", base, s, pos, "Y")
    if sy > 0:
        limits(j, 0.0, SUPPORT_MAX)
        drive(j, "linear", 5e4, 5e3, 5e3, pos=SUPPORT_EXT)
    else:
        limits(j, -SUPPORT_MAX, 0.0)
        drive(j, "linear", 5e4, 5e3, 5e3, pos=-SUPPORT_EXT)

# 갠트리 승강대
gz0 = GANTRY[0]
car = link("gantry_carriage", (MAST_X, 0, gz0), 30.0)
box(car + "/frame", (0.35, 0.70, 0.12), (0, 0, 0), (0.2, 0.2, 0.2))
j = joint(UsdPhysics.PrismaticJoint, "gantry_lift", base, car, (MAST_X, 0, gz0), "Z")
limits(j, 0.0, GANTRY[1] - gz0)
drive(j, "linear", 2e5, 2e4, 3e4, pos=GANTRY_H - gz0)

# 포크 회전
rot = link("fork_rotate", (MAST_X, 0, gz0 + 0.08), 10.0)
cylinder(rot + "/disc", 0.25, 0.04, "Z", (0, 0, 0), (1, 0.6, 0))
j = joint(UsdPhysics.RevoluteJoint, "fork_rotate", car, rot, (0, 0, 0.08), "Z")
limits(j, math.degrees(FORK_ROTATE[0]), math.degrees(FORK_ROTATE[1]))
drive(j, "angular", 2e4, 2e3, 2e3, pos=math.degrees(ROTATE_RAD))

# 포크 신축 (팔 두 개, 간격 FORK_GAP)
fk = link("fork_length", (MAST_X, 0, gz0 + 0.12), 8.0)
for k, sy in enumerate((1, -1)):
    box(f"{fk}/arm_{k}", (1.0, 0.03, 0.02), (0.5 + 0.1, sy * FORK_GAP / 2, 0), (1, 0.6, 0))
box(fk + "/bridge", (0.05, FORK_GAP + 0.03, 0.02), (0.1, 0, 0), (1, 0.6, 0))
j = joint(UsdPhysics.PrismaticJoint, "fork_length", rot, fk, (0, 0, 0.04), "X")
limits(j, FORK_LENGTH[0], FORK_LENGTH[1])
drive(j, "linear", 2e4, 2e3, 2e3, pos=FORK_EXT)

# 포크 끝 핑거 (두 팔 끝에 달린 손가락)
for k, sy in enumerate((1, -1)):
    fpos = (1.1, sy * FORK_GAP / 2, 0.01)
    f = link(f"fork_finger_{k}", (MAST_X + fpos[0], sy * FORK_GAP / 2, gz0 + 0.12 + fpos[2]), 0.5)
    box(f + "/plate", (0.03, 0.03, 0.15), (0, 0, 0.075), (0.9, 0.1, 0.1))
    j = joint(UsdPhysics.RevoluteJoint, f"fork_finger_{k}", fk, f, fpos, "Y")
    limits(j, math.degrees(FORK_FINGER[0]), math.degrees(FORK_FINGER[1]))
    drive(j, "angular", 500.0, 50.0, 100.0, pos=math.degrees(FINGER_POS))

print("RS6 생성 완료. Play를 누르세요.")