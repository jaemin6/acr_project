# P40 근사 모델 생성 (Isaac Sim: Window > Script Editor 에서 실행 후 Play)
# 새 빈 스테이지(File > New)에서 실행하세요.
# 저장은 Play 전이나 Stop 상태에서 하세요. 재생 중에 저장하면 그 순간의 위치와 속도가 파일에 남습니다.
import math
from pxr import Usd, UsdGeom, UsdPhysics, UsdShade, Gf, Sdf

# ===== 로봇 설정값에서 확인 =====
LENGTH, WIDTH = 0.64, 0.44        # footprint (m)
TRACK = 0.62                      # wheel_dist. 본체 폭보다 커서 실측 확인 필요
PLATE_R = 0.322                   # 리프트 원판 반지름 (v22 URDF)
LIFT_MIN, LIFT_MAX = 0.26, 0.70   # 리프트 높이
LIDAR_X = 0.265                   # tf_static
# ===== 임시 가정값 (실측 후 수정) =====
WHEEL_D, WHEEL_W = 0.165, 0.04    # 타 기종 설정값을 빌림
BODY_TOP, CLEARANCE = 0.25, 0.03
LIDAR_Z = BODY_TOP + 0.05          # 라이다 높이: 몸체 위에 올려 자기 몸에 안 가리게 함
LIDAR_FOV, LIDAR_RANGE, LIDAR_RES = 270.0, 10.0, 2.0  # 시야각(도), 최대거리(m), 각도 간격(도). 실제 사양 확인 필요
CASTER_R = 0.03
CASTER_GAP = 0.002                # 캐스터를 바닥에서 띄우는 높이(m). 무게가 구동 바퀴에 실리게 함
MASS_BASE, MASS_WHEEL, MASS_LIFT, MASS_TURN = 60.0, 2.0, 5.0, 2.0
# ===== 시험 동작 =====
DRIVE_V = 0.3       # m/s (설정상 max_vel_x 1.2)
LIFT_H = 0.50       # m
TURN_DEG = 90.0     # 원판 회전 각도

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
box(base + "/body", (LENGTH, WIDTH, BODY_TOP - CLEARANCE),
    (0, 0, (BODY_TOP + CLEARANCE) / 2), (0.85, 0.85, 0.85))
for i, (sx, sy) in enumerate([(1, 1), (1, -1), (-1, 1), (-1, -1)]):
    sphere(f"{base}/caster_{i}", CASTER_R,
           (sx * (LENGTH / 2 - 0.05), sy * (WIDTH / 2 - 0.05), CASTER_R + CASTER_GAP),
           (0.1, 0.1, 0.1), slip)
cylinder(base + "/scan_front", 0.03, 0.05, "Z", (LIDAR_X, 0, LIDAR_Z),
         (1, 0.5, 0), collide=False)
lidar_attrs(stage.GetPrimAtPath(base + "/scan_front"))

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
cylinder(lift + "/plate", PLATE_R, 0.018, "Z", (0, 0, 0), (0.2, 0.2, 0.2))
j = joint(UsdPhysics.PrismaticJoint, "linear_motor", base, lift, (0, 0, LIFT_MIN), "Z")
j.CreateLowerLimitAttr(0.0)
j.CreateUpperLimitAttr(LIFT_MAX - LIFT_MIN)
drive(j, "linear", 20000.0, 2000.0, 2000.0, pos=LIFT_H - LIFT_MIN)

# 회전판
turn = link("turn_plate", (0, 0, LIFT_MIN + 0.013), MASS_TURN)
cylinder(turn + "/plate", PLATE_R, 0.006, "Z", (0, 0, 0), (1, 0.6, 0))
box(turn + "/mark", (0.2, 0.03, 0.004), (0.15, 0, 0.005), (0, 0, 0))
j = joint(UsdPhysics.RevoluteJoint, "turn_plate_rotational_motor",
          lift, turn, (0, 0, 0.013), "Z")
drive(j, "angular", 50.0, 10.0, 50.0, pos=TURN_DEG)

print("P40 생성 완료. Play를 누르세요.")