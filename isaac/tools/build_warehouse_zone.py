# 창고 구역 생성. 자동으로 다시 만들기: <Isaac Sim 폴더>/python.sh tools/build_assets.py map
#
# 서쪽: P40 구역 (인바운드, PPS) / 가운데: 랙 / 동쪽: RS6 구역 (충전소)
# 랙 칸 크기와 두 줄씩 붙는 배치는 인천4 2F 도면(24RACK)을 따르고,
# 통로는 도면(1.03~1.39 m)보다 조금 넓혔다. 랙 높이와 작업 구역은 임시 값이다.
import math
import sys
from pathlib import Path

from pxr import PhysxSchema, Usd, UsdGeom, UsdPhysics, UsdShade, Gf, Sdf, Vt

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from acr.grid import CELL, ORIGIN, P40_CHARGERS, RS6_CHARGER_X, STATIONS
from acr.qr import QR

# ===== 규모 =====
BAYS, AISLES = 10, 4              # 한 줄의 랙 칸 수, 통로 수 (랙 줄 수 = 통로 수 x 2)
AISLE_W = 1.40                    # 통로 폭
# ===== 도면에서 읽은 값 =====
RACK_W, RACK_D = 1.45, 0.606      # 랙 한 칸 (x 간격, 깊이)
# ===== 임시 가정값 (실측 후 수정) =====
LEVELS, LEVEL_Z0, LEVEL_PITCH = 5, 0.37, 0.543   # 단 수, 맨 아래 단 윗면 높이, 단 간격
SLOTS = 2                         # 한 단에 놓는 토트 수
LEG, SHELF_T = 0.04, 0.02
RAIL_IN, RAIL_OUT, RAIL_T = 0.17, 0.31, 0.01     # 맨 아래 단 레일: 토트 중심에서 안쪽, 바깥쪽 거리, 두께
WEST, EAST, SOUTH, NORTH = 10.0, 7.5, 6.5, 3.0    # 랙 바깥 바닥 여백
BELT_L = 2.4                      # 컨베이어 길이
QR_SIZE = 0.08
# 작업 구역과 충전소, 로봇이 다니는 길의 위치는 acr/grid.py 에 있다

# ===== 랙 좌표 (왼쪽 아래 모서리)와 통로 중심 =====
PAIR = 2 * RACK_D + AISLE_W       # 통로 하나와 양옆 랙이 차지하는 폭
AISLE_Y = [k * PAIR + RACK_D + AISLE_W / 2 for k in range(AISLES)]
# 종류 -> [(앞, 충전하는 자리)]. P40 은 북쪽에서 남쪽을 보고, RS6 는 통로에서 동쪽을 보고 곧장 들어간다
CHARGERS = {"P40": P40_CHARGERS, "RS6": [((RS6_CHARGER_X[0], y), (RS6_CHARGER_X[1], y)) for y in AISLE_Y]}
RACKS = [(b * RACK_W, k * PAIR + dy) for k in range(AISLES)
         for dy in (0.0, RACK_D + AISLE_W) for b in range(BAYS)]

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
fx0, fx1, fy0, fy1 = x_min - WEST, x_max + EAST, y_min - SOUTH, y_max + NORTH
box("/World/Zone/Floor", (fx1 - fx0, fy1 - fy0, 0.1),
    ((fx0 + fx1) / 2, (fy0 + fy1) / 2, -0.05), (0.62, 0.62, 0.64))

# 외벽 (바닥 가장자리 바깥쪽에 세움. 라이다가 감지하는 대상)
WALL_H, WALL_T = 3.5, 0.2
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
RACK = "/World/Zone/Racks/Prototypes/rack"
levels = [LEVEL_Z0 + k * LEVEL_PITCH for k in range(LEVELS)]
centers = [(k - (SLOTS - 1) / 2) * RACK_W / SLOTS for k in range(SLOTS)]
for name, kind, value in (("acr:levels", "FloatArray", levels), ("acr:slotX", "FloatArray", centers),
                          ("acr:depth", "Float", RACK_D)):
    proto.GetPrim().CreateAttribute(name, getattr(Sdf.ValueTypeNames, kind)).Set(value)
for i, (sx, sy) in enumerate([(1, 1), (1, -1), (-1, 1), (-1, -1)]):
    box(f"{RACK}/leg_{i}", (LEG, LEG, levels[-1] + 0.05),
        (sx * (RACK_W / 2 - LEG / 2), sy * (RACK_D / 2 - LEG / 2), (levels[-1] + 0.05) / 2), (0.16, 0.22, 0.45))
# 맨 아래 단: P40 받침이 지나갈 수 있게 가운데가 뚫린 레일. 위 선반에 매달아 앞뒤를 비운다
for k, c in enumerate(centers):
    for m, side in enumerate((-1, 1)):
        x = c + side * (RAIL_IN + RAIL_OUT) / 2
        box(f"{RACK}/rail_{k}_{m}", (RAIL_OUT - RAIL_IN, RACK_D, RAIL_T), (x, 0, levels[0] - RAIL_T / 2), (1.0, 0.45, 0.05))
        z0, z1 = levels[0] - RAIL_T, levels[1] - SHELF_T
        box(f"{RACK}/hanger_{k}_{m}", (0.008, 0.04, z1 - z0),
            (c + side * (RAIL_OUT + 0.004), RACK_D / 2 - 0.02, (z0 + z1) / 2), (0.16, 0.22, 0.45), collide=False)
        box(f"{RACK}/hanger_back_{k}_{m}", (0.008, 0.04, z1 - z0),
            (c + side * (RAIL_OUT + 0.004), -RACK_D / 2 + 0.02, (z0 + z1) / 2), (0.16, 0.22, 0.45), collide=False)
for k, z in enumerate(levels[1:], 1):
    box(f"{RACK}/shelf_{k}", (RACK_W, RACK_D, SHELF_T), (0, 0, z - SHELF_T / 2), (0.80, 0.81, 0.84))

# 랙 복제 (PointInstancer: 수백 개로 늘려도 가볍습니다)
inst.CreatePrototypesRel().SetTargets([Sdf.Path("/World/Zone/Racks/Prototypes/rack")])
inst.CreatePositionsAttr(Vt.Vec3fArray([Gf.Vec3f(x + RACK_W / 2, y + RACK_D / 2, 0) for x, y in RACKS]))
inst.CreateProtoIndicesAttr(Vt.IntArray([0] * len(RACKS)))

stage.GetPrimAtPath("/World/Zone").CreateAttribute("acr:aisles", Sdf.ValueTypeNames.FloatArray).Set(AISLE_Y)


# 작업 구역: [도크: 가운데가 뚫린 레일] + [컨베이어]. P40 은 동쪽에서 서쪽을 보고 들어온다
def belt(path, size, pos, color):
    """표면이 움직이는 물체. 속도는 재생 중에 acr/station.py 가 바꾼다"""
    box(path, size, pos, color)
    prim = stage.GetPrimAtPath(path)
    UsdPhysics.RigidBodyAPI.Apply(prim).CreateKinematicEnabledAttr(True)
    api = PhysxSchema.PhysxSurfaceVelocityAPI.Apply(prim)
    api.CreateSurfaceVelocityEnabledAttr(True)
    api.CreateSurfaceVelocityLocalSpaceAttr(False)
    api.CreateSurfaceVelocityAttr(Gf.Vec3f(0))


STEEL, RUBBER, FRAME = (0.55, 0.57, 0.60), (0.06, 0.06, 0.07), (0.20, 0.22, 0.26)
for name, kind, (DOCK_X, y) in STATIONS:
    root = "/World/Zone/Stations/" + name
    prim = UsdGeom.Xform.Define(stage, root).GetPrim()
    prim.CreateAttribute("acr:kind", Sdf.ValueTypeNames.String).Set(kind)
    prim.CreateAttribute("acr:dock", Sdf.ValueTypeNames.Float3).Set(Gf.Vec3f(DOCK_X, y, LEVEL_Z0))
    x1 = DOCK_X - 0.35            # 컨베이어 동쪽 끝
    prim.CreateAttribute("acr:beltEnd", Sdf.ValueTypeNames.Float3).Set(Gf.Vec3f(x1 - BELT_L + 0.35, y, LEVEL_Z0))
    accent = (0.15, 0.65, 0.30) if kind == "inbound" else (0.95, 0.55, 0.05)
    for k, sy in enumerate((1, -1)):
        belt(f"{root}/rail_{k}", (0.66, RAIL_OUT - RAIL_IN, RAIL_T),
             (DOCK_X, y + sy * (RAIL_IN + RAIL_OUT) / 2, LEVEL_Z0 - RAIL_T / 2), RUBBER)
        box(f"{root}/dock_wall_{k}", (0.66, 0.02, LEVEL_Z0 + 0.03), (DOCK_X, y + sy * 0.325, (LEVEL_Z0 + 0.03) / 2), accent)
        box(f"{root}/belt_side_{k}", (BELT_L, 0.03, 0.12), (x1 - BELT_L / 2, y + sy * 0.265, LEVEL_Z0 - 0.02), STEEL)
        for m in range(3):
            box(f"{root}/belt_leg_{k}_{m}", (0.05, 0.05, LEVEL_Z0 - 0.08),
                (x1 - 0.1 - m * (BELT_L - 0.2) / 2, y + sy * 0.265, (LEVEL_Z0 - 0.08) / 2), FRAME)
        if kind == "inbound":     # 토트를 도크 끝에서 세우는 턱. P40 은 토트를 더 높이 들고 나간다
            box(f"{root}/stop_{k}", (0.01, 0.12, 0.02), (DOCK_X + 0.315, y + sy * 0.24, LEVEL_Z0 + 0.01), (0.9, 0.1, 0.1))
    belt(root + "/belt", (BELT_L, 0.50, 0.06), (x1 - BELT_L / 2, y, LEVEL_Z0 - 0.03), RUBBER)
    if kind == "pps":             # 작업대, 화면, 조명
        box(root + "/desk", (1.2, 0.6, 0.04), (DOCK_X - 0.2, y + 0.75, 0.80), (0.75, 0.62, 0.45))
        for k, (dx, dy) in enumerate([(0.55, 0.25), (0.55, -0.25), (-0.55, 0.25), (-0.55, -0.25)]):
            box(f"{root}/desk_leg_{k}", (0.04, 0.04, 0.78), (DOCK_X - 0.2 + dx, y + 0.75 + dy, 0.39), FRAME)
        box(root + "/monitor_arm", (0.03, 0.03, 0.55), (DOCK_X - 0.65, y + 0.95, 1.09), FRAME)
        box(root + "/monitor", (0.03, 0.50, 0.30), (DOCK_X - 0.63, y + 0.90, 1.40), (0.02, 0.03, 0.05))
        box(root + "/screen", (0.004, 0.46, 0.26), (DOCK_X - 0.612, y + 0.90, 1.40), (0.10, 0.45, 0.80), collide=False)
    else:                         # 새 토트가 나오는 입구
        for k, sy in enumerate((1, -1)):
            box(f"{root}/gate_{k}", (0.12, 0.10, 1.2), (x1 - BELT_L + 0.7, y + sy * 0.36, 0.6), FRAME)
        box(root + "/gate_top", (0.12, 0.82, 0.12), (x1 - BELT_L + 0.7, y, 1.2), accent)
    box(root + "/sign", (0.9, 0.7, 0.004), (DOCK_X + 0.85, y, 0.002), accent, collide=False)

# 충전소
for kind, points in CHARGERS.items():
    for k, (front, dock) in enumerate(points):
        root = f"/World/Zone/Chargers/{kind}_{k + 1}"
        prim = UsdGeom.Xform.Define(stage, root).GetPrim()
        w, d = (0.45, 0.25) if kind == "P40" else (0.25, 0.45)
        # 로봇이 충전하는 자리에서 로봇 앞 길이와 틈 3 cm 를 두고 충전기를 세운다
        x, y = (dock[0], dock[1] - 0.32 - 0.03 - d / 2) if kind == "P40" else (dock[0] + 0.90 + 0.03 + w / 2, dock[1])
        box(root + "/body", (w, d, 0.70), (x, y, 0.35), (0.88, 0.89, 0.90))
        box(root + "/light", (w * 0.7, d + 0.01, 0.03) if kind == "P40" else (0.26, 0.30, 0.03),
            (x, y, 0.60), (0.1, 0.9, 0.3), collide=False)
        prim.CreateAttribute("acr:kind", Sdf.ValueTypeNames.String).Set(kind.lower())
        prim.CreateAttribute("acr:front", Sdf.ValueTypeNames.Float2).Set(Gf.Vec2f(*front))
        prim.CreateAttribute("acr:dock", Sdf.ValueTypeNames.Float2).Set(Gf.Vec2f(*dock))
        box(root + "/pad", (0.6, 0.8, 0.004) if kind == "P40" else (1.8, 1.0, 0.004), (*dock, 0.002), (0.1, 0.6, 0.3), collide=False)

# 바닥 격자: 칸의 꼭짓점마다 QR 하나. 선과 QR 은 모양만 있고 충돌체는 없다
def ticks(lo, hi, k):
    """벽에서 0.3 m 안쪽에 있는 격자선 위치"""
    first = math.ceil((lo + 0.3 - ORIGIN[k]) / CELL[k])
    return [ORIGIN[k] + n * CELL[k] for n in range(first, math.floor((hi - 0.3 - ORIGIN[k]) / CELL[k]) + 1)]


gx, gy = ticks(fx0, fx1, 0), ticks(fy0, fy1, 1)
for k, x in enumerate(gx):
    box(f"/World/Zone/Grid/x_{k}", (0.012, gy[-1] - gy[0], 0.001), (x, (gy[0] + gy[-1]) / 2, 0.001), (0.35, 0.37, 0.40), collide=False)
for k, y in enumerate(gy):
    box(f"/World/Zone/Grid/y_{k}", (gx[-1] - gx[0], 0.012, 0.001), ((gx[0] + gx[-1]) / 2, y, 0.001), (0.35, 0.37, 0.40), collide=False)
# 무늬는 모두 같고, 번호와 위치는 속성으로 읽는다
codes = [(x, y) for y in gy for x in gx]
inst = UsdGeom.PointInstancer.Define(stage, QR)
UsdGeom.Xform.Define(stage, QR + "/Prototypes/code")
box(QR + "/Prototypes/code/plate", (QR_SIZE, QR_SIZE, 0.001), (0, 0, 0), (1, 1, 1), collide=False)
cell = QR_SIZE / 8
for k, (i, j, w) in enumerate([(-2, -2, 2), (-2, 2, 2), (2, 2, 2), (0, 0, 1), (1, -2, 1), (2, -1, 1), (0, 2, 1), (-2, 0, 1)]):
    box(f"{QR}/Prototypes/code/dot_{k}", (w * cell, w * cell, 0.001), (i * cell, j * cell, 0.001), (0, 0, 0), collide=False)
inst.CreatePrototypesRel().SetTargets([Sdf.Path(QR + "/Prototypes/code")])
inst.CreatePositionsAttr(Vt.Vec3fArray([Gf.Vec3f(x, y, 0.005) for x, y in codes]))      # 표지판과 충전 자리(4 mm)보다 위
inst.CreateProtoIndicesAttr(Vt.IntArray([0] * len(codes)))
inst.CreateIdsAttr(Vt.Int64Array(list(range(1, len(codes) + 1))))
print(f"바닥 QR {len(codes)}개 ({len(gx)} x {len(gy)}, 칸 {CELL[0]} x {CELL[1]} m)")

print(f"구역 생성 완료: 랙 {len(RACKS)}개 ({BAYS}칸 x {AISLES * 2}줄 x {LEVELS}단), "
      f"통로 {[round(y, 3) for y in AISLE_Y]}, 작업 구역 {[n for n, _, _ in STATIONS]}")
