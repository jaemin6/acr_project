"""도면 맵 전수 검사: 로봇이 지나가고, 돌고, 멈추는 모든 자리에서 실제 충돌체에 걸리는 곳을 찾는다.

빈 P40, 토트를 든 P40, RS6 를 따로 본다. 로봇끼리의 간격은 길 점유가 맡으므로 여기서는 보지 않는다.
암은 실행할 때 놓이는 물체라 받침대만 본다. 로봇 치수는 assets/robots 의 충돌체에서 읽은 값이다.
실행: python3 tools/inspect_map.py (USD 가 있는 파이썬)
"""
import math
import sys
from pathlib import Path

try:
    from pxr import Usd
except ImportError:
    from isaacsim import SimulationApp
    app = SimulationApp({"headless": True})
    from pxr import Usd
import numpy as np
from pxr import Gf, UsdGeom, UsdPhysics

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from acr.site import (LOW_Z, P40_CHARGERS, RS6_MIN_X, RS6_ROAD_X, WEST_X, aisle_y, load, pps_y, roads, rs6_chargers, slots, under_rack)

GAP = 0.01                                       # 이만큼은 비어 있어야 한다
# (이름, 앞뒤 절반, 옆 절반, 바닥 높이, 윗높이). 토트는 레일에서 3 cm 띄워 나른다 (입고 레일의 턱은 2 cm)
P40 = [("몸체", 0.32, 0.22, 0.03, 0.33), ("바퀴", 0.083, 0.263, 0.03, 0.12)]
TOTE = [("토트", 0.30, 0.20, LOW_Z + 0.028, LOW_Z + 0.38), ("받침판", 0.25, 0.15, 0.31, LOW_Z)]
RS6 = [("몸체", 0.90, 0.47, 0.03, 0.25), ("마스트", 0.86, 0.35, 0.25, 6.55)]
RS6_STOP = 0.60                                  # RS6 의 라이다가 멈추는 거리
found = {}


def colliders(stage):
    """맵의 모든 충돌체 (이름, 최소, 최대). 복제한 랙도 하나씩 펼친다"""
    cache, out = UsdGeom.XformCache(), []

    def add(name, m):
        h = [sum(abs(m.GetRow3(k)[i]) for k in range(3)) / 2 for i in range(3)]
        c = m.ExtractTranslation()
        out.append((name, [c[i] - h[i] for i in range(3)], [c[i] + h[i] for i in range(3)]))
    inst = UsdGeom.PointInstancer.Get(stage, "/World/Zone/Racks")
    kinds = []
    for path in inst.GetPrototypesRel().GetTargets():
        base = cache.GetLocalToWorldTransform(stage.GetPrimAtPath(path)).GetInverse()
        kinds.append([(p.GetName(), cache.GetLocalToWorldTransform(p) * base) for p in Usd.PrimRange(stage.GetPrimAtPath(path)) if p.HasAPI(UsdPhysics.CollisionAPI)])
    for i, pos, q in zip(inst.GetProtoIndicesAttr().Get(), inst.GetPositionsAttr().Get(), inst.GetOrientationsAttr().Get()):
        place = Gf.Matrix4d().SetRotate(Gf.Quatd(q)) * Gf.Matrix4d().SetTranslate(Gf.Vec3d(pos))
        for name, m in kinds[i]:
            add(f"랙 {name} ({pos[0]:.2f}, {pos[1]:.2f})", m * place)
    for p in stage.Traverse():
        path = str(p.GetPath())
        if p.HasAPI(UsdPhysics.CollisionAPI) and "/Prototypes/" not in path and path != "/World/Zone/Floor":
            add(path.replace("/World/Zone/", ""), cache.GetLocalToWorldTransform(p))
    return out


stage = Usd.Stage.Open(str(ROOT / "assets/env/site_map.usd"))
n = load()["aisles"]
things = colliders(stage)
names, lo, hi = [t[0] for t in things], np.array([t[1] for t in things]), np.array([t[2] for t in things])


def report(kind, where, i, d):
    old = found.setdefault(kind, {}).get(where)
    if old is None or d < old[1]:
        found[kind][where] = (names[i], d)


def sweep(kind, parts, a, b, extra=0.0):
    """a 에서 b 로 곧게 간다. extra 는 앞뒤로 더 비어 있어야 하는 거리"""
    along = 0 if a[1] == b[1] else 1
    for part, front, side, z0, z1 in parts:
        g = [side, side]
        g[along] = front + extra
        x = np.array([min(a[k], b[k]) - g[k] for k in (0, 1)] + [z0])
        y = np.array([max(a[k], b[k]) + g[k] for k in (0, 1)] + [z1])
        far = np.maximum(np.maximum(lo - y, x - hi), 0)
        d = np.where(far[:, 2] > 0, 9.0, np.hypot(far[:, 0], far[:, 1]))
        for i in np.nonzero(d < GAP)[0]:
            report(kind, f"{part} {a}->{b}", i, round(float(d[i]), 3))


def turn(kind, parts, q):
    """q 에서 제자리로 돈다"""
    for part, front, side, z0, z1 in parts:
        far = np.maximum(np.maximum(lo[:, :2] - q, np.array(q) - hi[:, :2]), 0)
        d = np.where((lo[:, 2] < z1) & (hi[:, 2] > z0), np.hypot(far[:, 0], far[:, 1]), 9.0) - math.hypot(front, side)
        for i in np.nonzero(d < GAP)[0]:
            report(kind, f"{part} {q}", i, round(float(d[i]), 3))


def check(kind, count):
    bad = found.get(kind, {})
    print(f"[검사] {kind}: {count}곳 중 걸리는 곳 {len(bad)}개 | {'통과' if not bad else '실패'}")
    for where, (name, d) in list(bad.items())[:12]:
        print(f"        {where}: {name}, 틈 {d * 1000:.0f} mm")


lines = roads(n)[1]
low = {(s.pos[0], s.pos[1]) for s in slots(n).values() if s.level == 1}
docked = {dock for _, dock in P40_CHARGERS}


def corners(lines):
    """동서 길과 남북 길이 만나 돌 수 있는 QR"""
    ways = {}
    for a, b in lines:
        for q in (a, b):
            ways.setdefault(q, set()).add(a[1] == b[1])
    return [q for q, w in ways.items() if len(w) == 2]


# 1. 빈 P40: 충전기는 멈출 자리에서 3 cm 뒤에 있다
for a, b in lines:
    sweep("빈 P40 이 지나가는 길", P40, a, b)
check("빈 P40 이 지나가는 길", len(lines))
turns = corners(lines)
for q in turns:
    turn("빈 P40 이 도는 자리", P40, q)
check("빈 P40 이 도는 자리", len(turns))

# 2. 토트를 든 P40: 랙 밑으로는 못 가고, 주고받는 자리에서 통로로만 나온다
full = [(a, b) for a, b in lines if not {a, b} & docked and all(not under_rack(p, n) or p in low for p in (a, b)) and not (a in low and b in low)
        and (min(a[0], b[0]) < 8.5)]
for a, b in full:
    sweep("토트를 든 P40 이 지나가는 길", TOTE, a, b)
check("토트를 든 P40 이 지나가는 길", len(full))
turns = corners(full)
for q in turns:
    turn("토트를 든 P40 이 도는 자리", TOTE, q)
check("토트를 든 P40 이 도는 자리", len(turns))
for y in pps_y(n):                               # 먼 쪽 물건을 꺼내려고 반 바퀴 돈다
    turn("PPS 에서 반 바퀴 돌기", P40 + TOTE, (0.0, y))
check("PPS 에서 반 바퀴 돌기", len(pps_y(n)))

# 3. RS6: 통로 끝에서 끝까지, 옆 통로로 넘어가는 길, 충전소
ys, count = aisle_y(n), 0
for y in ys:
    xs = [s.pos[0] for s in slots(n).values() if abs(s.pos[1] - y) < 1.6 and s.pos[0] >= RS6_MIN_X]
    sweep("RS6 가 지나가는 길", RS6, (min(xs), y), (max(max(xs), RS6_ROAD_X), y))
    sweep("RS6 가 라이다로 멈추지 않을 틈", RS6[:1], (min(xs), y), (max(xs), y), RS6_STOP)
    turn("RS6 가 도는 자리", RS6, (RS6_ROAD_X, y))
sweep("RS6 가 지나가는 길", RS6, (RS6_ROAD_X, ys[0]), (RS6_ROAD_X, ys[-1]))
sweep("RS6 가 라이다로 멈추지 않을 틈", RS6[:1], (RS6_ROAD_X, ys[0]), (RS6_ROAD_X, ys[-1]), RS6_STOP)
for front, dock in rs6_chargers(n):
    sweep("RS6 가 지나가는 길", RS6, (RS6_ROAD_X, dock[1]), dock)
    sweep("RS6 가 라이다로 멈추지 않을 틈", RS6[:1], (RS6_ROAD_X, dock[1]), front, RS6_STOP)
check("RS6 가 지나가는 길", len(ys) + 1 + len(rs6_chargers(n)))
check("RS6 가 도는 자리", len(ys))
check("RS6 가 라이다로 멈추지 않을 틈", len(ys) + 1 + len(rs6_chargers(n)))

# 4. 갇힌 자리: P40 이 닿을 수 없는 QR
near = {}
for a, b in lines:
    near.setdefault(a, []).append(b)
    near.setdefault(b, []).append(a)
seen, todo = set(), [(WEST_X[1], ys[0])]
while todo:
    p = todo.pop()
    if p not in seen:
        seen.add(p)
        todo += near.get(p, [])
lost = [p for p in roads(n)[0] if p not in seen]
print(f"[검사] P40 이 모든 QR 에 닿음: {len(seen)}곳, 못 가는 곳 {lost[:10]} | {'통과' if not lost else '실패'}")
bad = any(found.values()) or lost
print(f"[검사] 충돌체 {len(things)}개와 비교 | {'실패' if bad else '모두 통과'}")
sys.stdout.flush()
if "app" in globals():
    app.close()
sys.exit(bool(bad))
