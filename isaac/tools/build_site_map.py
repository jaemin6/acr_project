"""현장 도면대로 맵을 만든다. 치수는 acr/site.py, 통로 수는 configs/map.yaml.

지금은 바닥, QR, 그리드 선, 기둥, 랙, 작업대, 충전소가 있다.
"""
import math
import sys
from pathlib import Path

from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade, Vt

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from acr.qr import QR
from acr.site import (rs6_codes, ARM_BASE, BAYS, BORDER_X, PACK, PACK_H, PACK_SIZE, PACK_Z, BOXES_D, BOXES_X, EAST_DX, EAST_X, FRAME_W, FRAME_X, LOW_ROW, LOW_Z, pillars, pps_side,
                      P40_CHARGERS, POST, POSTS_X, RACK_D, RACK_H, STORE_Z, WEST_X, aisle_y, bay_slots, empty_y, floor, inbound_y, load, outbound_y,
                      outline, pps_y, rack_rows, layout, rs6_chargers, zone)

QR_SIZE, LINE = 0.072, 0.012
OUTSIDE = 6.0          # 존 밖에 더 그리는 바닥
FENCE_H, FENCE_GAP = 2.2, 1.5       # 펜스 높이와 기둥 사이의 거리
MESH, WIRE = 0.07, 0.007            # 그물코 한 변과 철사 굵기
RAIL_GAP = 0.42                                   # 펜스에서 레일이 지나가는 자리의 절반 폭
BELT_L = 2.4                                      # 입고 컨베이어 길이 (임시)
SHELF_T = 0.03                                    # 선반 두께 (임시)
RAIL_IN, RAIL_OUT, RAIL_T = 0.17, 0.24, 0.01      # 주고받는 단의 레일: 토트 중심에서 안쪽, 바깥쪽 거리, 두께
LEG_Z0 = 0.14                    # 랙 다리 충돌체가 시작하는 높이


PILLAR_H = 1.5         # 건물 기둥은 천장까지 있지만, 안이 보이게 여기까지만 그린다


def build(stage, aisles):
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdPhysics.SetStageKilogramsPerUnit(stage, 1.0)
    stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, "/World").GetPrim())
    scene = UsdPhysics.Scene.Define(stage, "/World/PhysicsScene")
    scene.CreateGravityDirectionAttr(Gf.Vec3f(0, 0, -1))
    scene.CreateGravityMagnitudeAttr(9.81)
    top = UsdGeom.Xform.Define(stage, "/World/Zone").GetPrim()
    top.CreateAttribute("acr:aisles", Sdf.ValueTypeNames.FloatArray).Set(aisle_y(aisles))
    top.CreateAttribute("acr:site", Sdf.ValueTypeNames.Bool).Set(True)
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

    # 바닥과 펜스
    xs, ys, cells = zone(aisles)
    w, d = xs[-1] - xs[0], ys[-1] - ys[0]
    # 존 밖의 바닥. 건물 벽은 멀리 있어 그리지 않고, 존은 간이 펜스로만 둘러싼다
    gx, gy = [xs[0] - OUTSIDE - 3] + xs + [xs[-1] + OUTSIDE], [ys[0] - OUTSIDE] + ys + [ys[-1] + OUTSIDE]
    # 바닥 충돌체는 한 장이다. 나누면 바퀴가 이음매에 걸려 로봇이 비뚤어진다. 존 밖의 색만 얇게 덮는다
    box("/World/Zone/Floor", (gx[-1] - gx[0], gy[-1] - gy[0], 0.1), ((gx[0] + gx[-1]) / 2, (gy[0] + gy[-1]) / 2, -0.05), (0.62, 0.62, 0.64))
    for j in range(len(gy) - 1):                     # 가로로 이어진 칸은 한 장으로 깐다
        i = 0
        while i < len(gx) - 1:
            zone_in, a = (i - 1, j - 1) in cells, i
            while i < len(gx) - 1 and ((i - 1, j - 1) in cells) == zone_in:
                i += 1
            if not zone_in:
                box(f"/World/Zone/Outside/floor_{j}_{a}", (gx[i] - gx[a], gy[j + 1] - gy[j], 0.002), ((gx[a] + gx[i]) / 2, (gy[j] + gy[j + 1]) / 2, 0.001),
                    (0.42, 0.50, 0.60), collide=False)
    panels = []                                      # 그물 한 장마다 (x, y, 길이, 남북 방향인지)
    for k, (a, b) in enumerate(outline(aisles)):
        if a[0] == b[0] == BORDER_X:                 # 서쪽은 PPS 와 레일 자리를 비운다
            gaps = [(y, FRAME_W / 2) for y in pps_y(aisles)] + [(y, RAIL_GAP) for y in inbound_y(aisles) + outbound_y(aisles) + empty_y(aisles)]
            edges = [a[1]] + [v for c, h in sorted(gaps) for v in (c - h, c + h)] + [b[1]]
            for m, (p, q) in enumerate(zip(edges[::2], edges[1::2])):
                if q - p > 0.15:
                    fence(stage, box, panels, f"W{m}", (BORDER_X, p), (BORDER_X, q))
        else:
            fence(stage, box, panels, f"side{k}", a, b)
    nets(stage, panels)
    for k, (x, y, pw, pd) in enumerate(pillars(aisles)):
        box(f"/World/Zone/Pillars/p_{k}", (pw, pd, PILLAR_H), (x, y, PILLAR_H / 2), (0.70, 0.70, 0.72))
        box(f"/World/Zone/Pillars/band_{k}", (pw + 0.02, pd + 0.02, 0.15), (x, y, 0.60), (0.95, 0.75, 0.10), collide=False)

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

    points = points + rs6_codes(aisles)                  # RS6 만 다니는 곳. P40 의 길(그리드 선)에는 넣지 않는다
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
    print(f"도면 맵: 통로 {aisles}개, 존 {w:.1f} x {d:.1f} m, 펜스 {len(panels)}장, QR {len(points)}개, 선 {len(lines)}개")
    return points, lines


def racks(stage, box, aisles):
    """랙 한 칸(기둥 포함)을 원본으로 만들어 복제한다. 원본의 원점은 칸 가운데의 앞면 바닥, 안쪽이 +y"""
    root, blue, grey, orange = "/World/Zone/Racks", (0.16, 0.22, 0.45), (0.80, 0.81, 0.84), (1.0, 0.45, 0.05)
    inst = UsdGeom.PointInstancer.Define(stage, root)
    kinds = {}
    for b, (left, right) in enumerate(BAYS):
        kinds.setdefault((round(right - left, 3), bool(bay_slots(b, True))), b)
    for (w, low), b in kinds.items():
        p = f"{root}/Prototypes/bay_{round(w * 1000)}{'' if low else '_store'}"
        UsdGeom.Xform.Define(stage, p)
        mid = sum(BAYS[b]) / 2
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
    names = [f"bay_{round(w * 1000)}{'' if low else '_store'}" for w, low in kinds] + ["post"]
    where = []                                       # (원본 번호, x, y, 방향)
    for (y, d), bays in zip(rack_rows(aisles), layout(aisles)):
        for b in bays:
            left, right = BAYS[b]
            where.append((list(kinds).index((round(right - left, 3), bool(bay_slots(b, True)))), (left + right) / 2, y, d))
        where += [(len(names) - 1, x, y, d) for x in sorted({x for b in bays for x in BAYS[b]})]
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
        x = BORDER_X
        for m, side in enumerate((-1, 1)):
            box(f"{root}/post_{m}", (FRAME_X[1] - FRAME_X[0], 0.10, 2.0), (x, y + side * (FRAME_W / 2 - 0.05), 1.0), steel)
        box(root + "/beam", (0.10, FRAME_W, 0.10), (x, y, 1.95), orange)
        arm_cell(box, root, prim, y, pps_side(aisles)[k - 1], dark, orange, wood)
    ys = pps_y(aisles)
    for k, (a, b) in enumerate([p for p in zip(ys, ys[1:]) if p[1] - p[0] < 3], 1):       # 가까운 PPS 두 곳 사이의 출고 박스 선반
        root, y = f"/World/Zone/BoxShelf_{k}", (a + b) / 2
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


def fence(stage, box, panels, name, a, b):
    """a 에서 b 까지 간이 펜스의 기둥과 테두리. 그물은 panels 에 적어 두고 nets 가 한 번에 그린다"""
    yellow, along = (0.95, 0.75, 0.10), 0 if a[1] == b[1] else 1
    length = b[along] - a[along]
    n = max(1, round(length / FENCE_GAP))
    for k in range(n + 1):
        p = [a[i] + (b[i] - a[i]) * k / n for i in (0, 1)]
        p[along] += 0.02 if k == 0 else -0.02 if k == n else 0
        box(f"/World/Zone/Fence/{name}_post_{k}", (0.04, 0.04, FENCE_H), (*p, FENCE_H / 2), yellow, collide=False)
        if k:
            mid = [a[i] + (b[i] - a[i]) * (k - 0.5) / n for i in (0, 1)]
            panels.append((*mid, length / n, along == 1))
    size = [0.03, 0.03]
    size[along] = length
    mid = ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2)
    for m, z in enumerate((0.06, FENCE_H - 0.02)):
        box(f"/World/Zone/Fence/{name}_bar_{m}", (*size, 0.03), (*mid, z), yellow, collide=False)
    # 로봇과 라이다에게는 막힌 판으로 보인다
    path = f"/World/Zone/Fence/{name}_solid"
    box(path, (*size, FENCE_H), (*mid, FENCE_H / 2), yellow)
    UsdGeom.Imageable(stage.GetPrimAtPath(path)).MakeInvisible()


def nets(stage, panels):
    """마름모 그물 한 장을 만들어 펜스 칸마다 복제한다. 원본은 길이 1.5 m"""
    z0, z1, w = 0.06, FENCE_H - 0.02, FENCE_GAP
    pts, step, t = [], MESH * math.sqrt(2), WIRE / math.sqrt(2)
    for s in (1, -1):                                # 양쪽으로 45도 기운 철사: x = c + s * z
        for k in range(math.floor(-(z1 + w) / step), math.ceil((z1 + w) / step) + 1):
            c = k * step
            lo, hi = sorted(((-w / 2 - c) * s, (w / 2 - c) * s))
            a, b = max(z0, lo), min(z1, hi)
            if b - a > 0.01:
                pts += [(c + s * a - t, 0, a), (c + s * a + t, 0, a), (c + s * b + t, 0, b), (c + s * b - t, 0, b)]
    root = "/World/Zone/FenceNet"
    inst = UsdGeom.PointInstancer.Define(stage, root)
    net = UsdGeom.Mesh.Define(stage, root + "/Prototypes/net")
    net.CreatePointsAttr([Gf.Vec3f(*p) for p in pts])
    net.CreateFaceVertexCountsAttr([4] * (len(pts) // 4))
    net.CreateFaceVertexIndicesAttr(list(range(len(pts))))
    net.CreateSubdivisionSchemeAttr("none")
    net.CreateDoubleSidedAttr(True)
    net.CreateDisplayColorAttr([Gf.Vec3f(0.85, 0.68, 0.12)])
    inst.CreatePrototypesRel().SetTargets([net.GetPath()])
    inst.CreateProtoIndicesAttr(Vt.IntArray([0] * len(panels)))
    inst.CreatePositionsAttr(Vt.Vec3fArray([Gf.Vec3f(x, y, 0) for x, y, *_ in panels]))
    inst.CreateScalesAttr(Vt.Vec3fArray([Gf.Vec3f(n / w, 1, 1) for *_, n, _ in panels]))
    h = math.sqrt(0.5)
    inst.CreateOrientationsAttr(Vt.QuathArray([Gf.Quath(h, 0, 0, h) if ns else Gf.Quath(1, 0, 0, 0) for *_, ns in panels]))


def arm_cell(box, root, prim, y, side, dark, orange, wood):
    """암 받침대와 포장 상자. 모두 존 밖에 있다. 암은 실행할 때 받침대 위에 놓는다"""
    x, dy, z = ARM_BASE
    box(root + "/pedestal", (0.14, 0.20, z), (x, y + dy, z / 2), dark)
    px, py, (w, d) = PACK[0], y + side * PACK[1], PACK_SIZE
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
    spots += [("RS6", front, dock) for front, dock in rs6_chargers(aisles)]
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
