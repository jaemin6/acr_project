"""만들어 둔 도면 맵(site_map.usd)을 읽어 검사한다. 시뮬레이션은 하지 않는다.

실행:  <Isaac Sim 폴더>/python.sh tools/test_site_map.py
  토트 자리마다 받침이 있는지, 토트와 P40 이 랙에 부딪히지 않는지 확인한다.
"""
import sys
from pathlib import Path

try:
    from pxr import Usd
except ImportError:                      # python.sh 로 실행하면 pxr 은 앱을 띄운 뒤에만 보인다
    from isaacsim import SimulationApp
    app = SimulationApp({"headless": True})
from pxr import Gf, Usd, UsdGeom, UsdPhysics

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from acr.site import AISLE_W, LOW_Z, WEST_X, aisle_y, has_east, empty_y, inbound_y, load, outbound_y, pps_y, roads, rs6_chargers, slots

TOTE = (0.40, 0.60, 0.34)
P40_W, P40_L, P40_H = 0.46, 0.66, 0.34           # 토트 밑으로 들어가는 P40. 리프트를 내린 높이
EPS = 1e-4
ok = True


def check(name, good, info=""):
    global ok
    ok &= bool(good)
    print(f"[테스트] {name}: {info} | {'통과' if good else '실패'}")


stage = Usd.Stage.Open(str(ROOT / "assets/env/site_map.usd"))
n = len(stage.GetPrimAtPath("/World/Zone").GetAttribute("acr:aisles").Get())
check("통로 수", n == load()["aisles"], f"맵 {n}개, 설정 {load()['aisles']}개")

inst = UsdGeom.PointInstancer.Get(stage, "/World/Zone/Racks")
cache = UsdGeom.XformCache()
shapes = []                                      # 원본마다 충돌체 [(중심, 크기)]
for path in inst.GetPrototypesRel().GetTargets():
    base = cache.GetLocalToWorldTransform(stage.GetPrimAtPath(path)).GetInverse()
    boxes = []
    for p in Usd.PrimRange(stage.GetPrimAtPath(path)):
        if p.HasAPI(UsdPhysics.CollisionAPI):
            m = cache.GetLocalToWorldTransform(p) * base
            boxes.append((m.ExtractTranslation(), [m.GetRow3(k).GetLength() for k in range(3)]))
    shapes.append(boxes)
lo, hi = [], []
for i, pos, q in zip(inst.GetProtoIndicesAttr().Get(), inst.GetPositionsAttr().Get(), inst.GetOrientationsAttr().Get()):
    turn = Gf.Matrix4d().SetRotate(Gf.Quatd(q))
    for c, size in shapes[i]:
        c = turn.Transform(c) + Gf.Vec3d(pos)
        lo.append([c[k] - size[k] / 2 for k in range(3)])
        hi.append([c[k] + size[k] / 2 for k in range(3)])
lo, hi = np.array(lo), np.array(hi)
rack_lo, rack_hi = lo, hi


def hits(a, b):
    """상자 (a 최소, b 최대) 와 겹치는 충돌체 수"""
    return int(np.all((lo < np.array(b) - EPS) & (hi > np.array(a) + EPS), axis=1).sum())


all_slots = slots(n)
bad, bare = [], []
for s in all_slots.values():
    x, y, z = s.pos
    a, b = (x - TOTE[0] / 2, y - TOTE[1] / 2, z), (x + TOTE[0] / 2, y + TOTE[1] / 2, z + TOTE[2])
    if hits(a, b):
        bad.append(s.id)
    if not hits((a[0], a[1], z - 0.005), (b[0], b[1], z)):
        bare.append(s.id)
check("토트가 랙에 안 부딪힘", not bad, f"{len(all_slots)}곳 중 {len(bad)}곳 {bad[:3]}")
check("토트 밑에 받침이 있음", not bare, f"없는 곳 {len(bare)} {bare[:3]}")
low = [s for s in all_slots.values() if s.level == 1]
stuck = []
for s in low:
    x, y, _ = s.pos
    aisle = min(aisle_y(n), key=lambda v: abs(v - y))
    a, b = sorted((aisle, y + (P40_L / 2 if y > aisle else -P40_L / 2)))
    if hits((x - P40_W / 2, a, 0.03), (x + P40_W / 2, b, P40_H)):
        stuck.append(s.id)
check("P40 이 주고받는 단 밑으로 들어감", not stuck, f"{len(low)}곳 중 {len(stuck)}곳 막힘 {stuck[:3]}, 받침 높이 {LOW_Z} m")
clear = [hits((6.0, y - AISLE_W / 2, 0), (27.0 if has_east(k, n) else 17.0, y + AISLE_W / 2, 5)) for k, y in enumerate(aisle_y(n))]
check("통로가 비어 있음", not any(clear), f"통로마다 {clear}")

floors = [str(p.GetPath()) for p in stage.Traverse() if p.HasAPI(UsdPhysics.CollisionAPI) and "loor" in str(p.GetPath())]
check("바닥 충돌체가 이음매 없이 한 장", floors == ["/World/Zone/Floor"], f"{len(floors)}장")

# 작업대: 로봇이 서는 자리와 지나는 길에 걸리는 것이 없어야 한다
lo, hi = [], []
root = stage.GetPrimAtPath("/World/Zone/Stations")
shelf = stage.GetPrimAtPath("/World/Zone/BoxShelf_1")
for p in list(Usd.PrimRange(root)) + (list(Usd.PrimRange(shelf)) if shelf else []):
    if p.HasAPI(UsdPhysics.CollisionAPI):
        box = cache.GetLocalToWorldTransform(p)
        c, size = box.ExtractTranslation(), [box.GetRow3(k).GetLength() for k in range(3)]
        lo.append([c[k] - size[k] / 2 for k in range(3)])
        hi.append([c[k] + size[k] / 2 for k in range(3)])
lo, hi = np.array(lo), np.array(hi)
docks = [p.GetAttribute("acr:dock").Get() for p in root.GetChildren()]
check("작업대 수", len(docks) == len(pps_y(n)) + len(inbound_y(n)) + len(outbound_y(n)) + len(empty_y(n)), f"PPS {len(pps_y(n))}곳, 입고 {len(inbound_y(n))}곳, 출고 {len(outbound_y(n))}곳, 공토트 {len(empty_y(n))}곳")
qr = {(round(q[0], 3), round(q[1], 3)) for q in UsdGeom.PointInstancer.Get(stage, "/World/Zone/Qr").GetPositionsAttr().Get()}
check("서는 자리마다 QR 이 있음", all((round(d[0], 3), round(d[1], 3)) in qr for d in docks))
# RS6 는 통로에서 바퀴로만 위치를 재다가 QR 로 바로잡는다. QR 사이는 1 m, 정확히 서는 자리에서는 반 칸을 넘지 않아야 한다
rs6 = Usd.Stage.Open(str(ROOT / "assets/robots/rs6.usd"))
fork_x = rs6.GetPrimAtPath("/World/RS6/fork_rotate").GetAttribute("xformOp:translate").Get()[0]
wide, far = [], []
for k, y in enumerate(aisle_y(n)):
    stops = {round(s.pos[0] + fork_x, 3) for s in all_slots.values() if (s.row - 1) // 2 == k} | {d[0] for _, d in rs6_chargers(n) if d[1] == y}
    xs = sorted(q[0] for q in qr if abs(q[1] - y) < 0.01)
    far += [(k + 1, x) for x in stops if min(abs(x - q) for q in xs) > 0.5]
    wide += [(k + 1, a, b) for a, b in zip(xs, xs[1:]) if b - a > 1.01 and a < max(stops)]
check("RS6 가 서는 자리 옆에 QR 이 있음", not far, f"반 칸보다 먼 곳 {len(far)} {sorted(far)[:3]}, 먼 틈 {wide[:3]}")
check("RS6 통로의 QR 사이가 1 m 안쪽", not wide, f"{len(wide)}곳")
check("P40 이 들어갈 수 있음", not any(hits((-P40_L / 2, d[1] - 0.22, 0.03), (WEST_X[1], d[1] + 0.22, P40_H)) for d in docks))
check("토트가 안 걸림", not any(hits((-TOTE[1] / 2, d[1] - TOTE[0] / 2, d[2] + 0.001), (TOTE[1] / 2, d[1] + TOTE[0] / 2, d[2] + TOTE[2])) for d in docks))
lanes = hits((WEST_X[1] - 0.33, -3, 0), (WEST_X[-1], 15, 2))
# P40 이 다니는 길마다 몸체 폭(양옆 3 cm 여유)으로 쓸고 지나가 본다
swept = []
lo2, hi2 = [], []
for name in ("Pillars", "Chargers", "Stations", "Fence"):
    for p in Usd.PrimRange(stage.GetPrimAtPath(f"/World/Zone/{name}")):
        if p.HasAPI(UsdPhysics.CollisionAPI):
            box = cache.GetLocalToWorldTransform(p)
            c, size = box.ExtractTranslation(), [box.GetRow3(k).GetLength() for k in range(3)]
            lo2.append([c[k] - size[k] / 2 for k in range(3)])
            hi2.append([c[k] + size[k] / 2 for k in range(3)])
lo, hi = np.vstack([rack_lo, lo2]), np.vstack([rack_hi, hi2])
for a, b in roads(n)[1]:
    along = 0 if a[1] == b[1] else 1
    grow = [0.25, 0.25]
    grow[along] = 0.32
    if hits((min(a[0], b[0]) - grow[0], min(a[1], b[1]) - grow[1], 0.03), (max(a[0], b[0]) + grow[0], max(a[1], b[1]) + grow[1], P40_H)):
        swept.append((a, b))
    grow[1 - along] = 0.268                          # 바퀴의 충돌체(구)는 차체보다 4 cm 넓다. 여유 5 mm
    if hits((min(a[0], b[0]) - grow[0], min(a[1], b[1]) - grow[1], 0.03), (max(a[0], b[0]) + grow[0], max(a[1], b[1]) + grow[1], 0.13)):
        swept.append((a, b, "바퀴"))
check("P40 의 모든 길이 비어 있음", not swept, f"길 {len(roads(n)[1])}개 중 걸리는 곳 {len(swept)}개 {swept[:3]}")
# 동서와 남북 길이 만나는 QR 에서는 P40 이 제자리에서 돈다. 회전 반경 안에 걸리는 것이 없어야 한다
TURN_R = 0.40                                    # 회전 반경 0.39
ways = {}
for a, b in roads(n)[1]:
    for q in (a, b):
        ways.setdefault(q, set()).add("x" if a[1] == b[1] else "y")
low_ = (lo[:, 2] < P40_H) & (hi[:, 2] > 0.03)
caught = []
for q in (q for q, w in ways.items() if len(w) == 2):
    far = np.maximum(np.maximum(lo[:, :2] - q, np.array(q) - hi[:, :2]), 0)
    d = np.hypot(far[:, 0], far[:, 1])[low_].min()
    if d < TURN_R:
        caught.append((q, round(float(d), 3)))
check("P40 이 도는 자리마다 회전할 틈이 있음", not caught, f"{sum(len(w) == 2 for w in ways.values())}곳 중 걸리는 곳 {len(caught)}개 {caught[:20]}")
check("동쪽 길이 비어 있음", not lanes, f"걸리는 물체 {lanes}개")
sys.stdout.flush()
if "app" in globals():
    app.close()
sys.exit(not ok)
