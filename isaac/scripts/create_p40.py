# P40 근사 모델 - 2단계: 외형(Visual)만 추가 (충돌체/질량/드라이브 제외)
# Isaac Sim: 새 빈 스테이지(File > New)에서 실행 후 외형 및 위치 확인
from pxr import Usd, UsdGeom, UsdPhysics, Gf, Sdf

# ===== 로봇 설정값 및 치수 =====
LENGTH, WIDTH = 0.64, 0.44        # footprint (m)
TRACK = 0.62                      # wheel_dist
PLATE_R = 0.322                   # 리프트 원판 반지름
LIFT_MIN = 0.26                   # 리프트 초기 높이
LIDAR_X = 0.265                   # 라이다 X 위치
WHEEL_D, WHEEL_W = 0.165, 0.04    # 바퀴 지름, 폭
BODY_TOP, CLEARANCE = 0.25, 0.03  # 본체 상단, 지상고
CASTER_R = 0.03                   # 캐스터 반지름

try:
    import omni.usd
    stage = omni.usd.get_context().get_stage()
except ImportError:
    stage = Usd.Stage.CreateInMemory()

UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
UsdGeom.SetStageMetersPerUnit(stage, 1.0)
UsdPhysics.SetStageKilogramsPerUnit(stage, 1.0)
stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, "/World").GetPrim())
UsdPhysics.Scene.Define(stage, "/World/PhysicsScene")


def finish(geom, pos, color):
    geom.AddTranslateOp().Set(Gf.Vec3d(*pos))
    geom.CreateDisplayColorAttr([Gf.Vec3f(*color)])


def box(path, size, pos, color):
    c = UsdGeom.Cube.Define(stage, path)
    c.CreateSizeAttr(1.0)
    finish(c, pos, color)
    c.AddScaleOp().Set(Gf.Vec3f(*size))


def cylinder(path, r, h, axis, pos, color):
    c = UsdGeom.Cylinder.Define(stage, path)
    c.CreateRadiusAttr(r)
    c.CreateHeightAttr(h)
    c.CreateAxisAttr(axis)
    e = [r, r, r]
    e["XYZ".index(axis)] = h / 2
    c.CreateExtentAttr([Gf.Vec3f(*[-v for v in e]), Gf.Vec3f(*e)])
    finish(c, pos, color)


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


# ===== 바닥 =====
box("/World/Ground", (20, 20, 0.1), (0, 0, -0.05), (0.6, 0.6, 0.6))

# ===== 아티큘레이션 루트 =====
robot = UsdGeom.Xform.Define(stage, "/World/P40")
UsdPhysics.ArticulationRootAPI.Apply(robot.GetPrim())

# ===== 1. 본체 (Base) =====
base = link("base_link", (0, 0, 0))
box(base + "/body", (LENGTH, WIDTH, BODY_TOP - CLEARANCE),
    (0, 0, (BODY_TOP + CLEARANCE) / 2), (0.85, 0.85, 0.85))
for i, (sx, sy) in enumerate([(1, 1), (1, -1), (-1, 1), (-1, -1)]):
    s = UsdGeom.Sphere.Define(stage, f"{base}/caster_{i}")
    s.CreateRadiusAttr(CASTER_R)
    s.CreateExtentAttr([Gf.Vec3f(-CASTER_R), Gf.Vec3f(CASTER_R)])
    finish(s, (sx * (LENGTH / 2 - 0.05), sy * (WIDTH / 2 - 0.05), CASTER_R), (0.1, 0.1, 0.1))
cylinder(base + "/scan_front", 0.03, 0.05, "Z", (LIDAR_X, 0, 0.2), (1, 0.5, 0))

# ===== 2. 구동 바퀴 (Wheels) =====
r = WHEEL_D / 2
for name, sy in (("left_wheel", 1), ("right_wheel", -1)):
    pos = (0, sy * TRACK / 2, r)
    w = link(name, pos)
    cylinder(w + "/tire", r, WHEEL_W, "Y", (0, 0, 0), (0.05, 0.05, 0.05))
    joint(UsdPhysics.RevoluteJoint, name + "_joint", base, w, pos, "Y")

# ===== 3. 리프트 (Lift) =====
lift = link("lift_plate", (0, 0, LIFT_MIN))
cylinder(lift + "/plate", PLATE_R, 0.018, "Z", (0, 0, 0), (0.2, 0.2, 0.2))
joint(UsdPhysics.PrismaticJoint, "linear_motor", base, lift, (0, 0, LIFT_MIN), "Z")

# ===== 4. 회전판 (Turn Plate) =====
turn = link("turn_plate", (0, 0, LIFT_MIN + 0.013))
cylinder(turn + "/plate", PLATE_R, 0.006, "Z", (0, 0, 0), (1, 0.6, 0))
box(turn + "/mark", (0.2, 0.03, 0.004), (0.15, 0, 0.005), (0, 0, 0))
joint(UsdPhysics.RevoluteJoint, "turn_plate_rotational_motor",
      lift, turn, (0, 0, 0.013), "Z")

print("P40 2단계(외형) 생성 완료.")