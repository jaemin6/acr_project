"""현장 도면대로 맵을 만든다. 치수는 acr/site.py, 통로 수는 configs/map.yaml.

지금은 바닥, QR, 그리드 선, 기둥, 랙, 작업대, 충전소가 있다.
"""
import sys
from pathlib import Path

from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade, Vt

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from acr.qr import QR
from acr.site import (ARM_BASE, ARM_PPS, PACK, PACK_H, PACK_SIZE, PACK_Z, BOXES_D, BOXES_X, EAST_DX, EAST_X, FRAME_W, FRAME_X, LOW_ROW, LOW_Z, PILLARS, PILLAR_SIZE,
                      P40_CHARGERS, POST, POSTS_X, RACK_D, RACK_H, RS6_CHARGER_X, STORE_Z, WEST_X, aisle_y, bay_slots, empty_y, floor, inbound_y, load, outbound_y,
                      pps_y, rack_rows)

QR_SIZE, LINE = 0.072, 0.012
MARGIN_W, MARGIN_E, MARGIN_Y = 4.0, 3.5, 3.0      # QR 바깥쪽 바닥. 작업대와 충전소 자리 (임시)
WALL_H, WALL_T = 5.5, 0.2
BELT_L = 2.4                                      # 입고 컨베이어 길이 (임시)
SHELF_T = 0.03                                    # 선반 두께 (임시)
RAIL_IN, RAIL_OUT, RAIL_T = 0.17, 0.24, 0.01      # 주고받는 단의 레일: 토트 중심에서 안쪽, 바깥쪽 거리, 두께
LEG_Z0 = 0.14                    # 랙 다리 충돌체가 시작하는 높이


def build(stage, aisles):
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdPhysics.SetStageKilogramsPerUnit(stage, 1.0)
    stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, "/World").GetPrim())
    scene = UsdPhysics.Scene.Define(stage, "/World/PhysicsScene")
    scene.CreateGravityDirectionAttr(Gf.Vec3f(0, 0, -1))
    scene.CreateGravityMagnitudeAttr(9.81)
    zone = UsdGeom.Xform.Define(stage, "/World/Zone").GetPrim()
    zone.CreateAttribute("acr:aisles", Sdf.ValueTypeNames.FloatArray).Set(aisle_y(aisles))
    zone.CreateAttribute("acr:site", Sdf.ValueTypeNames.Bool).Set(True)
    grip = UsdShade.Material.Define(stage, "/World/Materials/grip")
    api = UsdPhysics.MaterialAPI.Apply(grip.GetPrim())
    api.CreateStaticFrictionAttr(0.9)
    api.CreateDynamicFrictionAttr(0.9)

    def box(path, size, pos, color, collide=True):
        c = UsdGeom.Cube.Define(stage, path)
        c.CreateSizeAttr(1.0)
        c.AddTranslateOp().Set(Gf.Vec3d(*pos))
        c.AddScaleOp().Set(Gf.Vec3f(*size))
        c.CreateDisplayColorAttr([Gf.Vec3f(*color)])
        if collide:
            UsdPhysics.CollisionAPI.Apply(c.GetPrim())
            UsdShade.MaterialBindingAPI.Apply(c.GetPrim()).Bind(grip, materialPurpose="physics")

    # 바닥과 벽
    ys = aisle_y(aisles)
    x0, x1 = WEST_X[0] - MARGIN_W, EAST_X + EAST_DX[-1] + MARGIN_E
    y0, y1 = ys[0] - MARGIN_Y, ys[-1] + MARGIN_Y
    cx, cy, w, d = (x0 + x1) / 2, (y0 + y1) / 2, x1 - x0, y1 - y0
    box("/World/Zone/Floor", (w, d, 0.1), (cx, cy, -0.05), (0.62, 0.62, 0.64))
    for n, size, pos in (("N", (w + 2 * WALL_T, WALL_T), (cx, y1 + WALL_T / 2)), ("S", (w + 2 * WALL_T, WALL_T), (cx, y0 - WALL_T / 2)),
                         ("E", (WALL_T, d), (x1 + WALL_T / 2, cy)), ("W", (WALL_T, d), (x0 - WALL_T / 2, cy))):
        box(f"/World/Zone/Wall_{n}", (*size, WALL_H), (*pos, WALL_H / 2), (0.75, 0.75, 0.78))
    for k, (x, y) in enumerate(p for p in PILLARS if y0 < p[1] < y1):
        box(f"/World/Zone/Pillars/p_{k}", (*PILLAR_SIZE, WALL_H), (x, y, WALL_H / 2), (0.70, 0.70, 0.72))

    racks(stage, box, aisles)
    stations(stage, box, aisles)
    chargers(stage, box, aisles)

    # 바닥 그리드: 이웃한 QR 을 잇는 선. 기둥에 막힌 QR 은 빼고, 선은 그 앞에서 끊는다. 모양만 있고 충돌체는 없다
    points, lines = floor(aisles)
    grid = UsdGeom.PointInstancer.Define(stage, "/World/Zone/Grid")
    box("/World/Zone/Grid/Prototypes/line", (1, 1, 0.001), (0, 0, 0), (0.95, 0.55, 0.10), collide=False)
    # PointInstancer 의 크기는 원본에 곱해진다. 원본은 1 x 1 m
    grid.CreatePrototypesRel().SetTargets([Sdf.Path("/World/Zone/Grid/Prototypes/line")])
    grid.CreateProtoIndicesAttr(Vt.IntArray([0] * len(lines)))
    grid.CreatePositionsAttr(Vt.Vec3fArray([Gf.Vec3f((a[0] + b[0]) / 2, (a[1] + b[1]) / 2, 0.001) for a, b in lines]))
    grid.CreateScalesAttr(Vt.Vec3fArray([Gf.Vec3f(b[0] - a[0] + LINE, b[1] - a[1] + LINE, 1) for a, b in lines]))

    inst = UsdGeom.PointInstancer.Define(stage, QR)
    code = QR + "/Prototypes/code"
    UsdGeom.Xform.Define(stage, code)
    box(code + "/plate", (QR_SIZE, QR_SIZE, 0.001), (0, 0, 0), (1, 1, 1), collide=False)
    c = QR_SIZE / 8
    for k, (i, j, n) in enumerate([(-2, -2, 2), (-2, 2, 2), (2, 2, 2), (0, 0, 1), (1, -2, 1), (2, -1, 1), (0, 2, 1), (-2, 0, 1)]):
        box(f"{code}/dot_{k}", (n * c, n * c, 0.001), (i * c, j * c, 0.001), (0, 0, 0), collide=False)
    inst.CreatePrototypesRel().SetTargets([Sdf.Path(code)])
    inst.CreatePositionsAttr(Vt.Vec3fArray([Gf.Vec3f(x, y, 0.005) for x, y in points]))
    inst.CreateProtoIndicesAttr(Vt.IntArray([0] * len(points)))
    inst.CreateIdsAttr(Vt.Int64Array(list(range(1, len(points) + 1))))
    print(f"도면 맵: 통로 {aisles}개, 바닥 {w:.1f} x {d:.1f} m, QR {len(points)}개, 선 {len(lines)}개")
    return points, lines


def racks(stage, box, aisles):
    """랙 한 칸(기둥 포함)을 원본으로 만들어 복제한다. 원본의 원점은 칸 가운데의 앞면 바닥, 안쪽이 +y"""
    root, blue, grey, orange = "/World/Zone/Racks", (0.16, 0.22, 0.45), (0.80, 0.81, 0.84), (1.0, 0.45, 0.05)
    inst = UsdGeom.PointInstancer.Define(stage, root)
    kinds = {}
    for b in range(len(POSTS_X) - 1):
        kinds.setdefault(round(POSTS_X[b + 1] - POSTS_X[b], 3), b)
    for w, b in kinds.items():
        p = f"{root}/Prototypes/bay_{round(w * 1000)}"
        UsdGeom.Xform.Define(stage, p)
        mid = (POSTS_X[b] + POSTS_X[b + 1]) / 2
        for k, z in enumerate(STORE_Z):
            box(f"{p}/shelf_{k}", (w - POST, RACK_D, SHELF_T), (0, RACK_D / 2, z - SHELF_T / 2), grey)
        for k, x in enumerate(x - mid for x in bay_slots(b, True)):
            for m, side in enumerate((-1, 1)):
                box(f"{p}/rail_{k}_{m}", (RAIL_OUT - RAIL_IN, 0.60, RAIL_T), (x + side * (RAIL_IN + RAIL_OUT) / 2, LOW_ROW, LOW_Z - RAIL_T / 2), orange)
                top = STORE_Z[0] - SHELF_T            # 레일은 위 선반에 매달아 P40 이 지나갈 밑을 비운다
                for n, y in enumerate((LOW_ROW - 0.28, LOW_ROW + 0.28)):
                    box(f"{p}/hanger_{k}_{m}_{n}", (0.008, 0.04, top - LOW_Z), (x + side * (RAIL_OUT - 0.004), y, (top + LOW_Z) / 2), blue, collide=False)
    post = f"{root}/Prototypes/post"
    UsdGeom.Xform.Define(stage, post)
    for k, y in enumerate((POST / 2, RACK_D - POST / 2)):
        # P40 바퀴의 충돌체는 구라서 실제 바퀴보다 옆으로 튀어나온다. 다리 옆을 지날 때 걸리지 않게 충돌체는 그 위부터 둔다.
        # 차체(높이 0.23)와 라이다(0.17)에는 그대로 걸린다
        box(f"{post}/foot_{k}", (POST, POST, LEG_Z0), (0, y, LEG_Z0 / 2), blue, collide=False)
        box(f"{post}/leg_{k}", (POST, POST, RACK_H - LEG_Z0), (0, y, (RACK_H + LEG_Z0) / 2), blue)
    names = [f"bay_{round(w * 1000)}" for w in kinds] + ["post"]
    where = []                                       # (원본 번호, x, y, 방향)
    for y, d in rack_rows(aisles):
        for b in range(len(POSTS_X) - 1):
            where.append((list(kinds).index(round(POSTS_X[b + 1] - POSTS_X[b], 3)), (POSTS_X[b] + POSTS_X[b + 1]) / 2, y, d))
        where += [(len(names) - 1, x, y, d) for x in POSTS_X]
    inst.CreatePrototypesRel().SetTargets([Sdf.Path(f"{root}/Prototypes/{n}") for n in names])
    inst.CreateProtoIndicesAttr(Vt.IntArray([w[0] for w in where]))
    inst.CreatePositionsAttr(Vt.Vec3fArray([Gf.Vec3f(x, y, 0) for _, x, y, _ in where]))
    inst.CreateOrientationsAttr(Vt.QuathArray([Gf.Quath(1, 0, 0, 0) if d > 0 else Gf.Quath(0, 0, 0, 1) for *_, d in where]))


def stations(stage, box, aisles):
    """P40 이 서는 QR 은 모두 x = 0. PPS 는 틀과 박스 선반만 있고, 입고와 출고는 컨베이어와 레일이 있다"""
    steel, dark, rubber = (0.55, 0.57, 0.60), (0.20, 0.22, 0.26), (0.06, 0.06, 0.07)
    green, orange, wood = (0.15, 0.65, 0.30), (0.95, 0.55, 0.05), (0.72, 0.55, 0.36)

    def start(name, kind, y):
        root = f"/World/Zone/Stations/{name}"
        prim = UsdGeom.Xform.Define(stage, root).GetPrim()
        prim.CreateAttribute("acr:kind", Sdf.ValueTypeNames.String).Set(kind)
        prim.CreateAttribute("acr:dock", Sdf.ValueTypeNames.Float3).Set(Gf.Vec3f(0, y, LOW_Z))
        return root, prim

    def belt(path, size, pos):
        box(path, size, pos, rubber)
        prim = stage.GetPrimAtPath(path)
        UsdPhysics.RigidBodyAPI.Apply(prim).CreateKinematicEnabledAttr(True)
        api = PhysxSchema.PhysxSurfaceVelocityAPI.Apply(prim)
        api.CreateSurfaceVelocityEnabledAttr(True)
        api.CreateSurfaceVelocityLocalSpaceAttr(False)
        api.CreateSurfaceVelocityAttr(Gf.Vec3f(0))

    for k, y in enumerate(pps_y(aisles), 1):
        root, prim = start(f"PPS_{k}", "pps", y)
        if k == ARM_PPS:
            arm_cell(box, root, prim, y, dark, orange, wood)
            continue
        x = sum(FRAME_X) / 2
        for m, side in enumerate((-1, 1)):
            box(f"{root}/post_{m}", (FRAME_X[1] - FRAME_X[0], 0.10, 2.0), (x, y + side * (FRAME_W / 2 - 0.05), 1.0), steel)
        box(root + "/beam", (0.10, FRAME_W, 0.10), (x, y, 1.95), orange)
        box(root + "/screen", (0.03, 0.40, 0.26), (x - 0.10, y + FRAME_W / 2 - 0.25, 1.45), (0.10, 0.45, 0.80))
    ys = pps_y(aisles)
    if len(ys) > 1:                                  # 처음 두 PPS 사이의 출고 박스 선반
        root, y = "/World/Zone/BoxShelf_1", (ys[0] + ys[1]) / 2
        w, x = BOXES_X[1] - BOXES_X[0], sum(BOXES_X) / 2
        box(root + "/shelf", (w, BOXES_D, 0.04), (x, y, 0.60), steel)
        for m, (sx, sy) in enumerate(((1, 1), (1, -1), (-1, 1), (-1, -1))):
            box(f"{root}/leg_{m}", (0.05, 0.05, 0.58), (x + sx * (w / 2 - 0.03), y + sy * (BOXES_D / 2 - 0.03), 0.29), dark)
        for m in range(6):
            bx, by = x + (m % 3 - 1) * w / 3, y + (m // 3 - 0.5) * BOXES_D / 2
            box(f"{root}/box_{m}_bottom", (0.42, 0.62, 0.01), (bx, by, 0.625), wood)
            for n, (dx, dy, sx, sy) in enumerate(((0.205, 0, 0.01, 0.62), (-0.205, 0, 0.01, 0.62), (0, 0.305, 0.42, 0.01), (0, -0.305, 0.42, 0.01))):
                box(f"{root}/box_{m}_side_{n}", (sx, sy, 0.30), (bx + dx, by + dy, 0.77), wood)

    rails = [(f"IN_{k}", "inbound", y) for k, y in enumerate(inbound_y(aisles), 1)]
    rails += [(f"OUT_{k}", "outbound", y) for k, y in enumerate(outbound_y(aisles), 1)]
    rails += [(f"EMPTY_{k}", "empty", y) for k, y in enumerate(empty_y(aisles), 1)]
    for name, kind, y in rails:
        root, prim = start(name, kind, y)
        accent = {"inbound": green, "outbound": orange, "empty": (0.45, 0.35, 0.80)}[kind]
        x1 = -0.35                                   # 컨베이어 동쪽 끝
        prim.CreateAttribute("acr:beltEnd", Sdf.ValueTypeNames.Float3).Set(Gf.Vec3f(x1 - BELT_L + 0.35, y, LOW_Z))
        belt(root + "/belt", (BELT_L, 0.50, 0.06), (x1 - BELT_L / 2, y, LOW_Z - 0.03))
        for m, side in enumerate((1, -1)):
            belt(f"{root}/rail_{m}", (0.66, RAIL_OUT - RAIL_IN, RAIL_T), (0, y + side * (RAIL_IN + RAIL_OUT) / 2, LOW_Z - RAIL_T / 2))
            box(f"{root}/dock_wall_{m}", (0.66, 0.02, LOW_Z + 0.03), (0, y + side * 0.325, (LOW_Z + 0.03) / 2), accent)
            if kind == "inbound":                        # 들어온 토트를 도크 끝에서 세우는 턱
                box(f"{root}/stop_{m}", (0.01, 0.07, 0.02), (0.315, y + side * 0.205, LOW_Z + 0.01), (0.9, 0.1, 0.1))
            box(f"{root}/belt_side_{m}", (BELT_L, 0.03, 0.12), (x1 - BELT_L / 2, y + side * 0.265, LOW_Z - 0.02), steel)
            for n in range(3):
                box(f"{root}/belt_leg_{m}_{n}", (0.05, 0.05, LOW_Z - 0.08), (x1 - 0.1 - n * (BELT_L - 0.2) / 2, y + side * 0.265, (LOW_Z - 0.08) / 2), dark)
            box(f"{root}/gate_{m}", (0.12, 0.10, 1.3), (x1 - BELT_L + 0.7, y + side * 0.36, 0.65), dark)
        box(root + "/gate_top", (0.12, 0.82, 0.12), (x1 - BELT_L + 0.7, y, 1.3), accent)


def arm_cell(box, root, prim, y, dark, orange, wood):
    """암 받침대와 포장 상자. 암은 실행할 때 받침대 위에 놓는다"""
    x, dy, z = ARM_BASE
    box(root + "/pedestal", (0.20, 0.20, z), (x, y + dy, z / 2), dark)
    px, py, (w, d) = PACK[0], y + PACK[1], PACK_SIZE
    box(root + "/pack_stand", (w - 0.04, d - 0.04, PACK_Z - 0.01), (px, py, (PACK_Z - 0.01) / 2), dark)
    box(root + "/pack_trim", (w, 0.01, 0.03), (px, py - d / 2 - 0.02, PACK_Z - 0.03), orange, collide=False)
    box(root + "/pack_bottom", (w + 0.02, d + 0.02, 0.01), (px, py, PACK_Z - 0.005), wood)
    for m, side in enumerate((-1, 1)):
        box(f"{root}/pack_x_{m}", (0.01, d + 0.02, PACK_H), (px + side * (w + 0.01) / 2, py, PACK_Z + PACK_H / 2), wood)
        box(f"{root}/pack_y_{m}", (w, 0.01, PACK_H), (px, py + side * (d + 0.01) / 2, PACK_Z + PACK_H / 2), wood)
    prim.CreateAttribute("acr:arm", Sdf.ValueTypeNames.Float3).Set(Gf.Vec3f(x, y + dy, z))
    prim.CreateAttribute("acr:pack", Sdf.ValueTypeNames.Float3).Set(Gf.Vec3f(px, py, PACK_Z))


def chargers(stage, box, aisles):
    """로봇이 충전하는 자리 앞에 충전기를 세운다. 몸체와 3 cm 떨어진다"""
    spots = [("P40", front, dock) for front, dock in P40_CHARGERS]
    spots += [("RS6", (RS6_CHARGER_X[0], y), (RS6_CHARGER_X[1], y)) for y in aisle_y(aisles)]
    count = {}
    for kind, front, dock in spots:
        k = count[kind] = count.get(kind, 0) + 1
        root = f"/World/Zone/Chargers/{kind}_{k}"
        prim = UsdGeom.Xform.Define(stage, root).GetPrim()
        w, d = (0.45, 0.25) if kind == "P40" else (0.25, 0.45)
        x, y = (dock[0], dock[1] - 0.32 - 0.03 - d / 2) if kind == "P40" else (dock[0] + 0.90 + 0.03 + w / 2, dock[1])
        box(root + "/body", (w, d, 0.70), (x, y, 0.35), (0.88, 0.89, 0.90))
        box(root + "/light", (w * 0.7, d + 0.01, 0.03) if kind == "P40" else (0.26, 0.30, 0.03), (x, y, 0.60), (0.1, 0.9, 0.3), collide=False)
        box(root + "/pad", (0.6, 0.6, 0.004) if kind == "P40" else (1.8, 1.0, 0.004), (*dock, 0.002), (0.1, 0.6, 0.3), collide=False)
        prim.CreateAttribute("acr:kind", Sdf.ValueTypeNames.String).Set(kind.lower())
        prim.CreateAttribute("acr:front", Sdf.ValueTypeNames.Float2).Set(Gf.Vec2f(*front))
        prim.CreateAttribute("acr:dock", Sdf.ValueTypeNames.Float2).Set(Gf.Vec2f(*dock))


if __name__ == "__main__":
    out = Path(__file__).resolve().parent.parent / "assets" / "env" / "site_map.usd"
    stage = Usd.Stage.CreateNew(str(out)) if not out.exists() else Usd.Stage.Open(str(out))
    stage.GetRootLayer().Clear()
    build(stage, load()["aisles"])
    stage.GetRootLayer().Save()
    print("[빌드] 저장:", out)
