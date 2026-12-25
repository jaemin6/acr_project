"""현장 도면대로 맵을 만든다. 치수는 acr/site.py, 통로 수는 configs/map.yaml.

지금은 바닥, QR, 그리드 선, 기둥만 있다. 랙과 작업대는 아직 없다.
"""
import sys
from pathlib import Path

from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade, Vt

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from acr.qr import QR
from acr.site import (EAST_DX, EAST_ROWS, EAST_X, PILLARS, PILLAR_SIZE, WEST_ROWS, WEST_X,
                      aisle_y, codes, free, load, rows)

QR_SIZE, LINE = 0.072, 0.012
MARGIN_W, MARGIN_E, MARGIN_Y = 4.0, 3.5, 3.0      # QR 바깥쪽 바닥. 작업대와 충전소 자리 (임시)
WALL_H, WALL_T = 3.5, 0.2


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

    # 바닥 그리드: 이웃한 QR 을 잇는 선. 기둥에 막힌 QR 은 빼고, 선은 그 앞에서 끊는다. 모양만 있고 충돌체는 없다
    points, lines = [], []
    for xs, rr in ((WEST_X, rows(WEST_ROWS, aisles)), ([round(EAST_X + dx, 3) for dx in EAST_DX], rows(EAST_ROWS, aisles))):
        have = {p for p in codes(xs, rr) if free(p)}
        points += sorted(have, key=lambda p: (p[1], p[0]))
        lines += [((a, y), (b, y)) for y in rr for a, b in zip(xs, xs[1:])]
        lines += [((x, a), (x, b)) for x in xs for a, b in zip(rr, rr[1:])]
        lines = [s for s in lines if free(s[0]) and free(s[1])]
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


if __name__ == "__main__":
    out = Path(__file__).resolve().parent.parent / "assets" / "env" / "site_map.usd"
    stage = Usd.Stage.CreateNew(str(out)) if not out.exists() else Usd.Stage.Open(str(out))
    stage.GetRootLayer().Clear()
    build(stage, load()["aisles"])
    stage.GetRootLayer().Save()
    print("[빌드] 저장:", out)
