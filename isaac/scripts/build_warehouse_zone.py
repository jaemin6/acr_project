# 축소 창고 구역 - 2단계: 외형(Visual)만 추가 (물리 재질/충돌체/로봇 배치 제외)
# Isaac Sim: Window > Script Editor 에서 실행 후 배치와 간격 확인
from pxr import Usd, UsdGeom, UsdPhysics, Gf, Sdf, Vt

# ===== 도면에서 읽은 값 =====
RACK_W, RACK_D = 1.45, 0.606      # 랙 한 칸 (x 간격 1.45 m, 깊이 0.606 m)
# ===== 임시 가정값 (실측 후 수정) =====
RACK_H = 2.0                      # 랙 전체 높이
LEVELS = 4                        # 선반 단수
CLEARANCE = 0.35                  # 바닥에서 첫 선반까지 (P40가 아래로 들어가는 높이)
LEG, SHELF_T = 0.04, 0.02
MARGIN = 6.0                      # 구역 주변 바닥 여백 (로봇 진입 공간)
PPS_SIZE = (1.2, 0.8, 0.9)        # PPS 작업대 임시 모양
CHARGER_SIZE = (0.3, 0.6, 0.4)    # 충전소 임시 모양

# ===== 도면에서 추출한 랙 좌표 (x, y: 랙 왼쪽 아래 모서리, 미터) =====
RACKS = [
    (0.0, 0.0),
    (0.0, 0.606),
    (0.0, 2.3),
    (0.0, 2.906),
    (0.0, 7.145),
    (0.0, 7.751),
    (1.45, 0.0),
    (1.45, 0.606),
    (1.45, 2.3),
    (1.45, 2.906),
    (1.45, 4.903),
    (1.45, 5.509),
    (1.45, 7.145),
    (1.45, 7.751),
    (2.9, 0.0),
    (2.9, 0.606),
    (2.9, 2.3),
    (2.9, 2.906),
    (2.9, 4.903),
    (2.9, 5.509),
    (2.9, 7.145),
    (2.9, 7.751),
    (4.35, 0.0),
    (4.35, 0.606),
    (4.35, 2.3),
    (4.35, 2.906),
    (4.35, 4.903),
    (4.35, 5.509),
    (4.35, 7.145),
    (4.35, 7.751),
    (5.8, 0.0),
    (5.8, 0.606),
    (5.8, 2.3),
    (5.8, 2.906),
    (5.8, 4.903),
    (5.8, 5.509),
    (5.8, 7.145),
    (5.8, 7.751),
    (7.25, 0.0),
    (7.25, 0.606),
    (7.25, 2.3),
    (7.25, 2.906),
    (7.25, 4.903),
    (7.25, 5.509),
    (7.25, 7.145),
    (7.25, 7.751),
    (8.7, 0.0),
    (8.7, 0.606),
    (8.7, 2.3),
    (8.7, 2.906),
    (8.7, 4.903),
    (8.7, 5.509),
    (8.7, 7.145),
    (8.7, 7.751),
    (10.15, 0.0),
    (10.15, 0.606),
    (10.15, 2.3),
    (10.15, 2.906),
    (10.15, 7.145),
    (10.15, 7.751),
]

try:
    import omni.usd
    stage = omni.usd.get_context().get_stage()
except ImportError:
    stage = Usd.Stage.CreateInMemory()

if stage.GetPrimAtPath("/World/Zone"):
    stage.RemovePrim("/World/Zone")  # 다시 실행해도 겹치지 않게 초기화

UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
UsdGeom.SetStageMetersPerUnit(stage, 1.0)
UsdPhysics.SetStageKilogramsPerUnit(stage, 1.0)
stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, "/World").GetPrim())
UsdPhysics.Scene.Define(stage, "/World/PhysicsScene")
UsdGeom.Xform.Define(stage, "/World/Zone")


def box(path, size, pos, color):
    c = UsdGeom.Cube.Define(stage, path)
    c.CreateSizeAttr(1.0)
    c.AddTranslateOp().Set(Gf.Vec3d(*pos))
    c.AddScaleOp().Set(Gf.Vec3f(*size))
    c.CreateDisplayColorAttr([Gf.Vec3f(*color)])


xs = [x for x, _ in RACKS]
ys = [y for _, y in RACKS]
x_min, x_max = min(xs), max(xs) + RACK_W
y_min, y_max = min(ys), max(ys) + RACK_D

# ===== 바닥 =====
fx0, fx1, fy0, fy1 = x_min - MARGIN, x_max + MARGIN, y_min - MARGIN, y_max + MARGIN
box("/World/Zone/Floor", (fx1 - fx0, fy1 - fy0, 0.1),
    ((fx0 + fx1) / 2, (fy0 + fy1) / 2, -0.05), (0.62, 0.62, 0.64))

# ===== 랙 한 개 (원본). 원점은 랙 바닥 중심 =====
proto = UsdGeom.Xform.Define(stage, "/World/Zone/Prototypes/rack")
for i, (sx, sy) in enumerate([(1, 1), (1, -1), (-1, 1), (-1, -1)]):
    box(f"/World/Zone/Prototypes/rack/leg_{i}", (LEG, LEG, RACK_H),
        (sx * (RACK_W / 2 - LEG / 2), sy * (RACK_D / 2 - LEG / 2), RACK_H / 2), (0.25, 0.3, 0.55))
for k in range(LEVELS):
    z = CLEARANCE + k * (RACK_H - CLEARANCE - SHELF_T) / max(LEVELS - 1, 1)
    box(f"/World/Zone/Prototypes/rack/shelf_{k}", (RACK_W, RACK_D, SHELF_T),
        (0, 0, z + SHELF_T / 2), (0.85, 0.85, 0.88))

# ===== 랙 복제 (PointInstancer) =====
inst = UsdGeom.PointInstancer.Define(stage, "/World/Zone/Racks")
inst.CreatePrototypesRel().SetTargets([Sdf.Path("/World/Zone/Prototypes/rack")])
inst.CreatePositionsAttr(Vt.Vec3fArray([Gf.Vec3f(x + RACK_W / 2, y + RACK_D / 2, 0) for x, y in RACKS]))
inst.CreateProtoIndicesAttr(Vt.IntArray([0] * len(RACKS)))

# ===== 통로 중심선 =====
rows = sorted(set(round(y, 3) for y in ys))
aisles = []
for a, b in zip(rows, rows[1:]):
    gap = b - (a + RACK_D)
    if gap > 0.8:
        aisles.append(round(a + RACK_D + gap / 2, 3))
print("통로 중심 y(m):", aisles)

# ===== PPS (구역 서쪽, 임시) / 충전소 (구역 동쪽, 임시) =====
for i, ay in enumerate(aisles):
    box(f"/World/Zone/PPS_{i}", PPS_SIZE, (x_min - 4.0, ay, PPS_SIZE[2] / 2), (0.9, 0.3, 0.2))
    box(f"/World/Zone/Charger_{i}", CHARGER_SIZE, (x_max + 2.0, ay, CHARGER_SIZE[2] / 2), (0.2, 0.7, 0.9))

print(f"구역 2단계(외형) 생성 완료: 랙 {len(RACKS)}개, 크기 {x_max - x_min:.1f} x {y_max - y_min:.1f} m.")