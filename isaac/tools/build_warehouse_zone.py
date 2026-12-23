# 축소 창고 구역 생성 (Isaac Sim: Window > Script Editor 에서 실행)
# 인천4 2F 도면의 랙 배치(24RACK 블록) 일부를 잘라서 만든 작은 구역입니다.
# 랙 좌표는 도면에서 읽은 실제 값(미터, 구역 왼쪽 아래가 원점)이고,
# 랙 높이/단수, PPS, 충전소는 도면에서 가져오지 못해 임시로 넣은 값입니다.
import os
from pxr import Usd, UsdGeom, UsdPhysics, UsdShade, Gf, Sdf, Vt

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
# ===== 로봇 USD (없으면 로봇은 건너뜀) =====
ASSET_DIR = os.environ.get("ACR_ASSET_DIR", "/home/jemini/acr_project/isaac/assets/robots")
ADD_P40, ADD_RS6 = True, True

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

for _p in ("/World/Zone", "/World/Materials", "/World/P40_01", "/World/RS6_01"):
    if stage.GetPrimAtPath(_p):
        stage.RemovePrim(_p)  # 다시 실행해도 겹치지 않게 초기화 (PhysicsScene은 유지)

UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
UsdGeom.SetStageMetersPerUnit(stage, 1.0)
UsdPhysics.SetStageKilogramsPerUnit(stage, 1.0)
stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, "/World").GetPrim())
scene = UsdPhysics.Scene.Define(stage, "/World/PhysicsScene")
scene.CreateGravityDirectionAttr(Gf.Vec3f(0, 0, -1))
scene.CreateGravityMagnitudeAttr(9.81)
UsdGeom.Xform.Define(stage, "/World/Zone")


def material(name, friction):  # 맵(바닥, 랙)용 재질. 로봇은 자기 폴더 안에 재질을 따로 갖고 있습니다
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


def box(path, size, pos, color, collide=True):
    c = UsdGeom.Cube.Define(stage, path)
    c.CreateSizeAttr(1.0)
    c.AddTranslateOp().Set(Gf.Vec3d(*pos))
    c.AddScaleOp().Set(Gf.Vec3f(*size))
    c.CreateDisplayColorAttr([Gf.Vec3f(*color)])
    if collide:
        UsdPhysics.CollisionAPI.Apply(c.GetPrim())
        UsdShade.MaterialBindingAPI.Apply(c.GetPrim()).Bind(grip, materialPurpose="physics")


xs = [x for x, _ in RACKS]
ys = [y for _, y in RACKS]
x_min, x_max = min(xs), max(xs) + RACK_W
y_min, y_max = min(ys), max(ys) + RACK_D

# 바닥
fx0, fx1, fy0, fy1 = x_min - MARGIN, x_max + MARGIN, y_min - MARGIN, y_max + MARGIN
box("/World/Zone/Floor", (fx1 - fx0, fy1 - fy0, 0.1),
    ((fx0 + fx1) / 2, (fy0 + fy1) / 2, -0.05), (0.62, 0.62, 0.64))

# 외벽 (바닥 가장자리 바깥쪽에 세움. 라이다가 감지하는 대상)
WALL_H, WALL_T = 2.5, 0.2
wc = (0.75, 0.75, 0.78)
box("/World/Zone/Wall_N", (fx1 - fx0 + 2 * WALL_T, WALL_T, WALL_H), ((fx0 + fx1) / 2, fy1 + WALL_T / 2, WALL_H / 2), wc)
box("/World/Zone/Wall_S", (fx1 - fx0 + 2 * WALL_T, WALL_T, WALL_H), ((fx0 + fx1) / 2, fy0 - WALL_T / 2, WALL_H / 2), wc)
box("/World/Zone/Wall_E", (WALL_T, fy1 - fy0, WALL_H), (fx1 + WALL_T / 2, (fy0 + fy1) / 2, WALL_H / 2), wc)
box("/World/Zone/Wall_W", (WALL_T, fy1 - fy0, WALL_H), (fx0 - WALL_T / 2, (fy0 + fy1) / 2, WALL_H / 2), wc)
print(f"바닥/벽 범위: x {fx0:.1f}~{fx1:.1f} m, y {fy0:.1f}~{fy1:.1f} m")

# 랙 한 개 (원본). 원점은 랙 바닥 중심
# 원본은 반드시 PointInstancer 아래에 둔다. 밖에 두면 맵 원점에 랙이 하나 더 생긴다
inst = UsdGeom.PointInstancer.Define(stage, "/World/Zone/Racks")
proto = UsdGeom.Xform.Define(stage, "/World/Zone/Racks/Prototypes/rack")
for i, (sx, sy) in enumerate([(1, 1), (1, -1), (-1, 1), (-1, -1)]):
    box(f"/World/Zone/Racks/Prototypes/rack/leg_{i}", (LEG, LEG, RACK_H),
        (sx * (RACK_W / 2 - LEG / 2), sy * (RACK_D / 2 - LEG / 2), RACK_H / 2), (0.25, 0.3, 0.55))
for k in range(LEVELS):
    z = CLEARANCE + k * (RACK_H - CLEARANCE - SHELF_T) / max(LEVELS - 1, 1)
    box(f"/World/Zone/Racks/Prototypes/rack/shelf_{k}", (RACK_W, RACK_D, SHELF_T),
        (0, 0, z + SHELF_T / 2), (0.85, 0.85, 0.88))

# 랙 복제 (PointInstancer: 수백 개로 늘려도 가볍습니다)
inst.CreatePrototypesRel().SetTargets([Sdf.Path("/World/Zone/Racks/Prototypes/rack")])
inst.CreatePositionsAttr(Vt.Vec3fArray([Gf.Vec3f(x + RACK_W / 2, y + RACK_D / 2, 0) for x, y in RACKS]))
inst.CreateProtoIndicesAttr(Vt.IntArray([0] * len(RACKS)))

# 통로 중심선 (랙이 두 줄씩 붙어 있고 그 사이가 통로)
rows = sorted(set(round(y, 3) for y in ys))
aisles = []
for a, b in zip(rows, rows[1:]):
    gap = b - (a + RACK_D)
    if gap > 0.8:
        aisles.append(round(a + RACK_D + gap / 2, 3))
print("통로 중심 y(m):", aisles)

# PPS (구역 서쪽, 임시) / 충전소 (구역 동쪽, 임시)
for i, ay in enumerate(aisles):
    box(f"/World/Zone/PPS_{i}", PPS_SIZE, (x_min - 4.0, ay, PPS_SIZE[2] / 2), (0.9, 0.3, 0.2))
    box(f"/World/Zone/Charger_{i}", CHARGER_SIZE, (x_max + 2.0, ay, CHARGER_SIZE[2] / 2), (0.2, 0.7, 0.9))

# 로봇 배치 (USD 파일이 있을 때만)
def place(name, usd, src_prim, pos, yaw_deg=0.0):
    if not os.path.exists(usd):
        print("건너뜀 (파일 없음):", usd)
        return
    x = UsdGeom.Xform.Define(stage, "/World/" + name)
    x.GetPrim().GetReferences().AddReference(usd, src_prim)
    x.AddTranslateOp().Set(Gf.Vec3d(*pos))
    x.AddRotateZOp().Set(yaw_deg)
    print("배치:", name, pos)


if aisles:
    if ADD_P40:   # 첫 번째 통로 입구에서 +x 방향(통로 안쪽)으로 출발
        place("P40_01", os.path.join(ASSET_DIR, "p40.usd"), "/World/P40", (x_min - 2.0, aisles[0], 0.0))
    if ADD_RS6:   # 구역 남쪽 바깥에 놓음 (랙 구역 밖)
        place("RS6_01", os.path.join(ASSET_DIR, "rs6.usd"), "/World/RS6", (x_min + 4.0, y_min - 3.0, 0.0))

print(f"구역 생성 완료: 랙 {len(RACKS)}개, 크기 {x_max - x_min:.1f} x {y_max - y_min:.1f} m. Play를 누르세요.")