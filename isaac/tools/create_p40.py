# P40 근사 모델 생성 (Isaac Sim: Window > Script Editor 에서 실행 후 Play)
# 새 빈 스테이지(File > New)에서 실행하세요.
# 자동으로 다시 만들기: <Isaac Sim 폴더>/python.sh tools/build_assets.py p40
#
# 랙 맨 아래 단 밑으로 들어가 토트를 밑에서 들어 올린다. 전체 높이 0.33 m, 레일 아랫면 0.36 m.
# 저장은 Play 전이나 Stop 상태에서 하세요. 재생 중에 저장하면 그 순간의 위치와 속도가 파일에 남습니다.
import math
from pxr import Usd, UsdGeom, UsdPhysics, UsdShade, Gf, Sdf, Vt

# ===== 로봇 설정값에서 확인 =====
LENGTH, WIDTH = 0.64, 0.44        # footprint (m)
TRACK = 0.36                      # 로봇 설정값은 0.62 지만 차체(폭 0.44) 밖으로 나와 안쪽으로 옮김
PLATE_R = 0.20                    # 리프트 원판 반지름. URDF 는 0.322 지만 차체 폭에 맞춰 줄임
LIFT_MIN, LIFT_MAX = 0.26, 0.70   # 리프트 높이
LIDAR_X = LENGTH / 2 + 0.005      # 앞뒤 범퍼의 틈에 넣는다 (tf_static 은 0.265)
# ===== 임시 가정값 (실측 후 수정) =====
WHEEL_D, WHEEL_W = 0.165, 0.04    # 타 기종 설정값을 빌림
BODY_TOP, CLEARANCE = 0.25, 0.03
LIDAR_Z = 0.17
LIDAR_FOV, LIDAR_RANGE, LIDAR_RES = 180.0, 10.0, 2.0  # 시야각(도), 최대거리(m), 각도 간격(도). 실제 사양 확인 필요
ADAPTER = (0.50, 0.30, 0.02)      # 토트 받침. 폭은 랙 레일 사이(0.34)보다 좁아야 한다
ADAPTER_TOP = 0.33                # 리프트가 가장 낮을 때 받침 윗면 높이
CASTER_R = 0.03
CASTER_GAP = 0.002                # 캐스터를 바닥에서 띄우는 높이(m). 무게가 구동 바퀴에 실리게 함
MASS_BASE, MASS_WHEEL, MASS_LIFT, MASS_TURN = 60.0, 2.0, 5.0, 2.0
# ===== 시험 동작 =====
DRIVE_V = 0.3       # m/s (설정상 max_vel_x 1.2)
LIFT_H = LIFT_MIN   # m
TURN_DEG = 0.0      # 원판 회전 각도

try:
    import omni.usd
    stage = omni.usd.get_context().get_stage()
except ImportError:
    stage = Usd.Stage.CreateInMemory()

for _p in ("/World/Ground", "/World/P40", "/World/Materials"):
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
    m = UsdShade.Material.Define(stage, "/World/P40/Materials/" + name)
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


def box(path, size, pos, color, mat=grip):
    c = UsdGeom.Cube.Define(stage, path)
    c.CreateSizeAttr(1.0)
    finish(c, pos, color, mat, True)
    c.AddScaleOp().Set(Gf.Vec3f(*size))


def cylinder(path, r, h, axis, pos, color, collide=True):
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


def prism(path, poly, z0, z1, color, collide=False):
    n = len(poly)
    m = UsdGeom.Mesh.Define(stage, path)
    m.CreatePointsAttr(Vt.Vec3fArray([Gf.Vec3f(x, y, z) for z in (z0, z1) for x, y in poly]))
    m.CreateFaceVertexCountsAttr([n, n] + [4] * n)
    m.CreateFaceVertexIndicesAttr(list(range(n, 2 * n)) + list(range(n - 1, -1, -1))
                                  + [v for i in range(n) for v in (i, (i + 1) % n, n + (i + 1) % n, n + i)])
    m.CreateSubdivisionSchemeAttr("none")
    m.CreateDisplayColorAttr([Gf.Vec3f(*color)])
    if collide:
        UsdPhysics.CollisionAPI.Apply(m.GetPrim())
        UsdPhysics.MeshCollisionAPI.Apply(m.GetPrim()).CreateApproximationAttr("convexHull")
        UsdShade.MaterialBindingAPI.Apply(m.GetPrim()).Bind(grip, materialPurpose="physics")


def rounded(length, width, r, n=6):
    """모서리가 둥근 사각형"""
    pts = []
    for k, (sx, sy) in enumerate([(1, 1), (-1, 1), (-1, -1), (1, -1)]):
        for i in range(n + 1):
            a = math.pi / 2 * (k + i / n)
            pts.append((sx * (length / 2 - r) + r * math.cos(a), sy * (width / 2 - r) + r * math.sin(a)))
    return pts


def link(name, pos, mass):
    x = UsdGeom.Xform.Define(stage, "/World/P40/" + name)
    x.AddTranslateOp().Set(Gf.Vec3d(*pos))
    UsdPhysics.RigidBodyAPI.Apply(x.GetPrim())
    UsdPhysics.MassAPI.Apply(x.GetPrim()).CreateMassAttr(mass)
    return str(x.GetPath())


def joint(cls, name, parent, child, pos0, axis):
    j = cls.Define(stage, "/World/P40/joints/" + name)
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



def lidar_attrs(prim):
    """제어 스크립트가 읽는 라이다 설정값을 prim에 기록"""
    for n, v in (("lidar:fovDeg", LIDAR_FOV), ("lidar:rangeM", LIDAR_RANGE), ("lidar:resDeg", LIDAR_RES)):
        prim.CreateAttribute(n, Sdf.ValueTypeNames.Float).Set(float(v))

# 바닥
box("/World/Ground", (20, 20, 0.1), (0, 0, -0.05), (0.6, 0.6, 0.6))

# 본체
robot = UsdGeom.Xform.Define(stage, "/World/P40")
UsdPhysics.ArticulationRootAPI.Apply(robot.GetPrim())
base = link("base_link", (0, 0, 0), MASS_BASE)
WHITE, DARK, GREY, ORANGE = (0.88, 0.89, 0.90), (0.10, 0.11, 0.13), (0.45, 0.47, 0.50), (1.0, 0.45, 0.05)
robot.GetPrim().CreateAttribute("acr:trayZ0", Sdf.ValueTypeNames.Float).Set(ADAPTER_TOP)
prism(base + "/body", rounded(LENGTH, WIDTH, 0.08), CLEARANCE, BODY_TOP - 0.02, WHITE, collide=True)
prism(base + "/bumper", rounded(LENGTH + 0.006, WIDTH + 0.006, 0.083), 0.045, 0.10, DARK)
prism(base + "/scan_slit", rounded(LENGTH + 0.002, WIDTH + 0.002, 0.081), LIDAR_Z - 0.012, LIDAR_Z + 0.012, (0.02, 0.02, 0.02))
prism(base + "/light_band", rounded(LENGTH + 0.004, WIDTH + 0.004, 0.082), 0.205, 0.215, (0.1, 0.75, 1.0))
prism(base + "/deck", rounded(LENGTH - 0.02, WIDTH - 0.02, 0.07), BODY_TOP - 0.02, BODY_TOP, DARK)
for k, sx in enumerate((1, -1)):
    for m, sy in enumerate((1, -1)):    # 비상정지 버튼
        cylinder(f"{base}/estop_{k}_{m}", 0.014, 0.012, "Z", (sx * 0.275, sy * 0.15, BODY_TOP + 0.005),
                 (0.9, 0.05, 0.05), collide=False)
for i, (sx, sy) in enumerate([(1, 1), (1, -1), (-1, 1), (-1, -1)]):
    sphere(f"{base}/caster_{i}", CASTER_R,
           (sx * (LENGTH / 2 - 0.05), sy * (WIDTH / 2 - 0.05), CASTER_R + CASTER_GAP),
           (0.1, 0.1, 0.1), slip)
for name, sx in (("scan_front", 1), ("scan_back", -1)):
    cylinder(f"{base}/{name}", 0.012, 0.02, "Z", (sx * LIDAR_X, 0, LIDAR_Z), ORANGE, collide=False)
    if sx < 0:
        UsdGeom.Xformable(stage.GetPrimAtPath(f"{base}/{name}")).AddRotateZOp().Set(180.0)
    lidar_attrs(stage.GetPrimAtPath(f"{base}/{name}"))

# 구동 바퀴
r = WHEEL_D / 2
wheel_speed = math.degrees(DRIVE_V / r)
for name, sy in (("left_wheel", 1), ("right_wheel", -1)):
    pos = (0, sy * TRACK / 2, r)
    w = link(name, pos, MASS_WHEEL)
    cylinder(w + "/tire", r, WHEEL_W, "Y", (0, 0, 0), (0.05, 0.05, 0.05), collide=False)
    # Isaac Sim 4.5 의 기본 원기둥 충돌체는 바닥과 접촉력이 생기지 않아 바퀴가 헛돈다.
    # 원기둥은 모양으로만 쓰고, 접촉은 반지름이 같은 보이지 않는 구가 맡는다.
    sphere(w + "/tire_collider", r, (0, 0, 0), (0.05, 0.05, 0.05), grip).CreatePurposeAttr("guide")
    j = joint(UsdPhysics.RevoluteJoint, name + "_joint", base, w, pos, "Y")
    drive(j, "angular", 0.0, 100.0, 50.0, vel=wheel_speed)

# 리프트
lift = link("lift_plate", (0, 0, LIFT_MIN), MASS_LIFT)
UsdPhysics.MassAPI(stage.GetPrimAtPath(lift)).CreateDiagonalInertiaAttr(Gf.Vec3f(0.06, 0.06, 0.12))
cylinder(lift + "/plate", PLATE_R, 0.018, "Z", (0, 0, 0), GREY, collide=False)
j = joint(UsdPhysics.PrismaticJoint, "linear_motor", base, lift, (0, 0, LIFT_MIN), "Z")
j.CreateLowerLimitAttr(0.0)
j.CreateUpperLimitAttr(LIFT_MAX - LIFT_MIN)
drive(j, "linear", 3e5, 3e4, 3000.0, pos=LIFT_H - LIFT_MIN)

# 회전판과 토트 받침. 받침은 랙 레일 사이를 지나 토트 바닥에 닿는다
turn = link("turn_plate", (0, 0, LIFT_MIN + 0.013), MASS_TURN)
UsdPhysics.MassAPI(stage.GetPrimAtPath(turn)).CreateDiagonalInertiaAttr(Gf.Vec3f(0.04, 0.06, 0.09))
top = ADAPTER_TOP - (LIFT_MIN + 0.013)
cylinder(turn + "/plate", PLATE_R * 0.9, 0.006, "Z", (0, 0, 0), DARK, collide=False)
cylinder(turn + "/neck", 0.10, top - ADAPTER[2], "Z", (0, 0, (top - ADAPTER[2]) / 2), GREY, collide=False)
box(turn + "/adapter", ADAPTER, (0, 0, top - ADAPTER[2] / 2), ORANGE)
for k, sy in enumerate((1, -1)):    # 미끄럼 방지 고무
    c = UsdGeom.Cube.Define(stage, f"{turn}/pad_{k}")
    c.CreateSizeAttr(1.0)
    c.AddTranslateOp().Set(Gf.Vec3d(0, sy * 0.10, top - 0.0005))
    c.AddScaleOp().Set(Gf.Vec3f(0.46, 0.05, 0.002))
    c.CreateDisplayColorAttr([Gf.Vec3f(0.03, 0.03, 0.03)])
j = joint(UsdPhysics.RevoluteJoint, "turn_plate_rotational_motor",
          lift, turn, (0, 0, 0.013), "Z")
drive(j, "angular", 2000.0, 200.0, 500.0, pos=TURN_DEG)
