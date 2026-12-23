# RS6-DX 근사 모델 생성 (Isaac Sim: Window > Script Editor 에서 실행 후 Play)
# 새 빈 스테이지(File > New)에서 실행하세요.
# 저장은 Play 전이나 Stop 상태에서 하세요. 재생 중에 저장하면 그 순간의 위치와 속도가 파일에 남습니다.
# 자동으로 다시 만들기: <Isaac Sim 폴더>/python.sh tools/build_assets.py rs6
#
# 배치 (x = 전진): 뒤 [적재 선반] - 가운데 [회전 포크] - 앞 [마스트]
# 포크 회전 0도 = 왼쪽(+y), 90도 = 뒤쪽 적재 선반, 180도 = 오른쪽(-y)
# 포크는 양옆 팔로 토트를 감싼 뒤 팔을 좁혀 옆면을 흡착해 당긴다.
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
FORK_LENGTH = (0.0, 1.57)         # m
FORK_WIDTH = (0.33, 0.49)         # 두 팔 사이 간격 (m)
SUPPORT_MAX = 0.23                # left/right_support 이동량 (m)
LIDARS = [((0.703, -0.428), -0.576), ((-0.703, 0.428), 2.565)]  # URDF
# ===== 임시 가정값 (실측 후 수정) =====
WHEEL_D, WHEEL_W = 0.165, 0.04    # 타 기종 설정값을 빌림
BODY_TOP, CLEARANCE = 0.25, 0.03
LIDAR_Z = BODY_TOP + 0.05          # 라이다 높이: 몸체 위에 올려 자기 몸에 안 가리게 함
LIDAR_FOV, LIDAR_RANGE, LIDAR_RES = 270.0, 10.0, 2.0  # 시야각(도), 최대거리(m), 각도 간격(도). 실제 사양 확인 필요
CASTER_R = 0.03
CASTER_GAP = 0.002                # 캐스터를 바닥에서 띄우는 높이(m). 무게가 구동 바퀴에 실리게 함
MAST_X, MAST_W, MAST_H = 0.66, 0.50, 6.3   # 앞쪽 기둥 두 개의 x, 바깥 폭, 높이
FORK_X = 0.18                     # 포크 회전 중심. 토트를 실은 채 반지름 약 0.41 m 안에서 회전
TRAY_Z = GANTRY[0] - 0.06         # 리프트가 가장 낮을 때 포크 받침 윗면 높이
TOTE = (0.60, 0.40, 0.34)         # 토트 깊이, 폭, 높이
ARM_L, ARM_T, ARM_H = 0.60, 0.03, 0.10     # 흡착 팔 길이, 두께, 높이
ARM_Z = 0.03                      # 받침 윗면에서 팔 아래까지
GRIP_CLOSE = (FORK_WIDTH[1] - TOTE[1]) / 2 - 0.002   # 팔 하나가 좁혀지는 거리 (토트와 2 mm 남김)
STORE_X, STORE_Z0, STORE_PITCH, STORE_N = -0.56, 0.37, 0.42, 5   # 적재 선반 중심 x, 첫 단 높이, 단 간격, 단 수
MASS_BASE, COM_Z = 250.0, 0.30    # 무게중심을 낮게 줘서 전도를 막음
# ===== 시험 동작 =====
DRIVE_V = 0.3        # m/s
GANTRY_H = 0.45      # m. 이동할 때는 낮춰서 무게중심을 내린다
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


def prism(path, poly, z0, z1, color, collide=True):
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
    if not collide:
        return
    UsdPhysics.CollisionAPI.Apply(m.GetPrim())
    UsdPhysics.MeshCollisionAPI.Apply(m.GetPrim()).CreateApproximationAttr("convexHull")
    UsdShade.MaterialBindingAPI.Apply(m.GetPrim()).Bind(grip, materialPurpose="physics")


def link(name, pos, mass, size=None):
    """size 를 주면 그 크기의 상자로 보고 관성을 정한다 (충돌체가 없는 링크용)"""
    x = UsdGeom.Xform.Define(stage, "/World/RS6/" + name)
    x.AddTranslateOp().Set(Gf.Vec3d(*pos))
    UsdPhysics.RigidBodyAPI.Apply(x.GetPrim())
    m = UsdPhysics.MassAPI.Apply(x.GetPrim())
    m.CreateMassAttr(mass)
    if size:
        a, b, c = (v * v for v in size)
        m.CreateDiagonalInertiaAttr(Gf.Vec3f(*(mass / 12 * v for v in (b + c, a + c, a + b))))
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
from pxr import PhysxSchema
PhysxSchema.PhysxArticulationAPI.Apply(robot.GetPrim()).CreateEnabledSelfCollisionsAttr(False)
# 포크 제어(acr/fork.py)가 읽는 치수
robot.GetPrim().CreateAttribute("acr:trayZ0", Sdf.ValueTypeNames.Float).Set(TRAY_Z)
robot.GetPrim().CreateAttribute("acr:gripClose", Sdf.ValueTypeNames.Float).Set(GRIP_CLOSE)
robot.GetPrim().CreateAttribute("acr:storage", Sdf.ValueTypeNames.Float3Array).Set(
    Vt.Vec3fArray([Gf.Vec3f(STORE_X, 0, STORE_Z0 + k * STORE_PITCH) for k in range(STORE_N)]))

WHITE, DARK, GREY, ORANGE, BLACK = ((0.88, 0.89, 0.90), (0.10, 0.11, 0.13), (0.45, 0.47, 0.50),
                                    (1.0, 0.45, 0.05), (0.03, 0.03, 0.03))
base = link("base_link", (0, 0, 0), MASS_BASE)
UsdPhysics.MassAPI(stage.GetPrimAtPath(base)).CreateCenterOfMassAttr(Gf.Vec3f(0, 0, COM_Z))
prism(base + "/body", FOOTPRINT, CLEARANCE, BODY_TOP, WHITE)
prism(base + "/bumper", [(x * 1.005, y * 1.005) for x, y in FOOTPRINT], 0.05, 0.10, DARK, collide=False)
prism(base + "/light_band", [(x * 1.004, y * 1.004) for x, y in FOOTPRINT], 0.185, 0.20,
      (0.1, 0.75, 1.0), collide=False)
prism(base + "/deck", [(x * 0.96, y * 0.96) for x, y in FOOTPRINT], BODY_TOP, BODY_TOP + 0.004, DARK, collide=False)
for i, (sx, sy) in enumerate([(1, 1), (1, -1), (-1, 1), (-1, -1)]):
    sphere(f"{base}/caster_{i}", CASTER_R, (sx * 0.6, sy * 0.3, CASTER_R + CASTER_GAP),
           (0.1, 0.1, 0.1), slip)
# 마스트: 기둥 두 개와 가로대
for k, sy in enumerate((1, -1)):
    y = sy * (MAST_W / 2 - 0.03)
    box(f"{base}/mast_{k}", (0.10, 0.06, MAST_H), (MAST_X, y, BODY_TOP + MAST_H / 2), GREY, collide=True)
    box(f"{base}/mast_rail_{k}", (0.012, 0.03, MAST_H - 0.05), (MAST_X - 0.055, y, BODY_TOP + MAST_H / 2), DARK)
for k in range(5):
    z = BODY_TOP + 0.04 + k * (MAST_H - 0.08) / 4
    box(f"{base}/mast_tie_{k}", (0.05, MAST_W - 0.12, 0.08), (MAST_X + 0.025, 0, z), GREY)
# 전장함, 화면, 비상정지 버튼, 상태등
box(base + "/cabinet", (0.10, 0.36, 0.75), (MAST_X + 0.10, 0, BODY_TOP + 0.375), WHITE)
box(base + "/screen", (0.006, 0.20, 0.13), (MAST_X + 0.153, 0, BODY_TOP + 0.60), BLACK)
for k, sy in enumerate((1, -1)):
    cylinder(f"{base}/estop_{k}", 0.022, 0.03, "X", (MAST_X + 0.16, sy * 0.14, BODY_TOP + 0.45), (0.9, 0.05, 0.05))
cylinder(base + "/beacon", 0.03, 0.10, "Z", (MAST_X, 0, BODY_TOP + MAST_H + 0.05), (0.1, 0.9, 0.3))
# 뒤쪽 적재 선반
top = STORE_Z0 + STORE_N * STORE_PITCH - 0.04
for k, (dx, sy) in enumerate([(0.25, 1), (0.25, -1), (-0.22, 1), (-0.22, -1)]):
    box(f"{base}/store_post_{k}", (0.03, 0.03, top - BODY_TOP),
        (STORE_X + dx, sy * 0.325, (top + BODY_TOP) / 2), GREY, collide=True)
for k in range(STORE_N + 1):
    z = STORE_Z0 + k * STORE_PITCH if k < STORE_N else top
    if k < STORE_N:
        box(f"{base}/store_tray_{k}", (TOTE[0] - 0.02, 0.36, 0.015), (STORE_X, 0, z - 0.0075), DARK, collide=True)
        box(f"{base}/store_stop_{k}", (0.012, 0.36, 0.05), (STORE_X - TOTE[0] / 2 - 0.012, 0, z + 0.025), ORANGE)
    for m, dx in enumerate((0.25, -0.22)):    # 받침을 기둥에 잇는 가로대
        box(f"{base}/store_beam_{k}_{m}", (0.03, 0.65, 0.015), (STORE_X + dx, 0, z - 0.0225), GREY)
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
    pos = (FORK_X, sy * 0.45, 0.14)
    s = link(name, pos, 3.0, (0.12, 0.30, 0.06))
    box(s + "/arm", (0.12, 0.30, 0.06), (0, -sy * 0.13, 0), ORANGE)   # 접으면 몸체 안에 들어간다
    j = joint(UsdPhysics.PrismaticJoint, name + "_joint", base, s, pos, "Y")
    if sy > 0:
        limits(j, 0.0, SUPPORT_MAX)
        drive(j, "linear", 5e4, 5e3, 5e3, pos=SUPPORT_EXT)
    else:
        limits(j, -SUPPORT_MAX, 0.0)
        drive(j, "linear", 5e4, 5e3, 5e3, pos=-SUPPORT_EXT)

# 갠트리 승강대: 기둥을 타고 오르내리며 포크를 뒤쪽으로 떠받친다
gz0 = GANTRY[0]
car = link("gantry_carriage", (MAST_X, 0, gz0), 30.0, (0.4, 0.5, 0.3))
reach = MAST_X - FORK_X
box(car + "/plate", (0.02, MAST_W - 0.02, 0.30), (-0.075, 0, 0.06), DARK)
for k, sy in enumerate((1, -1)):
    box(f"{car}/beam_{k}", (reach - 0.05, 0.05, 0.03), (-0.06 - (reach - 0.05) / 2, sy * 0.10, -0.125), DARK)
j = joint(UsdPhysics.PrismaticJoint, "gantry_lift", base, car, (MAST_X, 0, gz0), "Z")
limits(j, 0.0, GANTRY[1] - gz0)
drive(j, "linear", 1e6, 1e5, 3e4, pos=GANTRY_H - gz0)

# 포크 회전대. 아래부터는 0도(왼쪽, +y)를 기준으로 y = 뻗는 방향, x = 폭 방향
rot = link("fork_rotate", (FORK_X, 0, TRAY_Z), 15.0, (0.6, 0.56, 0.1))
cylinder(rot + "/disc", 0.17, 0.03, "Z", (0, 0, -0.035), GREY)
box(rot + "/tray", (0.36, 0.56, 0.02), (0, 0, -0.01), DARK, collide=True)
for k, sx in enumerate((1, -1)):
    box(f"{rot}/rail_{k}", (0.012, 0.56, 0.08), (sx * 0.296, 0, 0.06), WHITE)
    box(f"{rot}/rail_foot_{k}", (0.13, 0.30, 0.012), (sx * 0.237, 0, -0.012), GREY)
j = joint(UsdPhysics.RevoluteJoint, "fork_rotate", car, rot, (FORK_X - MAST_X, 0, TRAY_Z - gz0), "Z")
limits(j, math.degrees(FORK_ROTATE[0]), math.degrees(FORK_ROTATE[1]))
drive(j, "angular", 2e4, 2e3, 5e3)

# 중간 단: 팔이 뻗은 거리의 절반만 따라 나간다
mid = link("fork_mid", (FORK_X, 0, TRAY_Z), 3.0, (0.58, 0.56, 0.06))
for k, sx in enumerate((1, -1)):
    box(f"{mid}/rail_{k}", (0.010, 0.56, 0.06), (sx * 0.2835, 0, 0.06), GREY)
j = joint(UsdPhysics.PrismaticJoint, "fork_mid", rot, mid, (0, 0, 0), "Y")
limits(j, 0.0, FORK_LENGTH[1] / 2)
drive(j, "linear", 1e5, 1e4, 3e3)

# 팔 받침: 두 팔을 토트 뒤에서 잇는다. 흡착한 토트는 이 링크에 고정된다
fk = link("fork_length", (FORK_X, 0, TRAY_Z), 6.0, (0.4, 0.6, 0.1))
box(fk + "/bridge", (0.42, 0.02, 0.06), (0, -ARM_L / 2 - 0.015, ARM_Z + 0.05), GREY)
j = joint(UsdPhysics.PrismaticJoint, "fork_length", rot, fk, (0, 0, 0), "Y")
limits(j, *FORK_LENGTH)
drive(j, "linear", 1e5, 1e4, 3e3)

# 흡착 팔: 값이 커질수록 토트 쪽으로 좁혀진다
for side, sx in (("left", -1), ("right", 1)):
    arm = link("fork_arm_" + side, (FORK_X, 0, TRAY_Z), 2.0, (0.05, ARM_L, ARM_H))
    x = sx * (FORK_WIDTH[1] + ARM_T) / 2
    box(arm + "/bar", (ARM_T, ARM_L, ARM_H), (x, 0, ARM_Z + ARM_H / 2), ORANGE, collide=True)
    for k in range(3):   # 흡착 패드
        cylinder(f"{arm}/cup_{k}", 0.03, 0.004, "X",
                 (x - sx * (ARM_T / 2 + 0.001), (k - 1) * 0.2, ARM_Z + ARM_H / 2), BLACK)
    j = joint(UsdPhysics.PrismaticJoint, "fork_width_" + side, fk, arm, (0, 0, 0), "X")
    close = (FORK_WIDTH[1] - FORK_WIDTH[0]) / 2
    limits(j, *((0.0, close) if sx < 0 else (-close, 0.0)))
    drive(j, "linear", 1e5, 1e4, 1e3)
