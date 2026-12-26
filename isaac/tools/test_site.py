"""도면 맵의 QR 위치 테스트. Isaac Sim 없이 실행: python3 tools/test_site.py"""
import sys
import tempfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from acr.site import AISLE_W, BAYS, LOW_Z, POSTS_X, RACK_H, STORE_Z, EAST_ROWS, PITCH, RACK_D, WEST_ROWS, WEST_X, aisle_y, bay_slots, codes, floor, free, layout, load, outline, pps_y, rack_x, rack_rows, rows, slots

ok = True


def check(name, good, info=""):
    global ok
    ok &= bool(good)
    print(f"[테스트] {name}: {info} | {'통과' if good else '실패'}")


n = load()["aisles"]
check("설정 읽기", n >= 1, f"통로 {n}개")
for k in (1, 4, 8):
    ys = rows(WEST_ROWS, k)
    check(f"통로 {k}개", len(aisle_y(k)) == k and set(aisle_y(k)) <= set(ys) and ys == sorted(ys)
          and abs(ys[-1] - (k - 1) * PITCH) < 1e-6, f"QR 줄 {len(ys)}개, 남북 {ys[-1]:.2f} m")
gaps = [round(b - a, 3) for a, b in zip(rows(WEST_ROWS, 3), rows(WEST_ROWS, 3)[1:])]
check("도면 간격 반복", gaps == [0.84, 0.72, 0.70, 0.72, 0.84] * 2, gaps[:5])
east = [round(b - a, 3) for a, b in zip(rows(EAST_ROWS, 2), rows(EAST_ROWS, 2)[1:])]
check("세로길 간격", east == [0.955, 0.605, 0.70, 0.605, 0.955], east)
check("QR 수", len(set(codes(WEST_X, rows(WEST_ROWS, n)))) == len(WEST_X) * len(rows(WEST_ROWS, n)))
gone = [p for p in codes(WEST_X, rows(WEST_ROWS, 4)) if not free(p, 4)]
check("기둥 자리의 QR 은 뺌", gone == [(1.764, 8.48), (1.764, 9.2), (1.764, 9.9)], gone)
gone = [p for p in codes(WEST_X, rows(WEST_ROWS, 6)) if not free(p, 6)]
check("통로 6개의 기둥 자리", gone == [(0.8, 1.56), (1.764, 1.56), (0.8, 2.26), (1.764, 2.26), (0.8, 2.98), (1.764, 2.98)] + [(1.764, y) for y in (16.12, 16.84, 17.54)], gone)
check("통로를 늘려도 북쪽 PPS 는 그대로", [round(y - 7.64, 2) for y in pps_y(6)] == [-4.66, -2.26, 3.82, 6.08, 11.46], pps_y(6))
# 도면의 네 번째 랙 칸에서 잰 토트 중심
check("위 단 토트 자리", bay_slots(3) == [12.262, 12.682, 13.102, 13.522, 13.942], bay_slots(3))
check("맨 아래 단 토트 자리", bay_slots(3, low=True) == [12.352, 12.852, 13.352, 13.852], bay_slots(3, low=True))
check("좁은 칸은 보관만", (len(bay_slots(2)), len(bay_slots(2, low=True))) == (3, 0))
check("랙과 통로가 통로 간격 안에 들어감", AISLE_W + 2 * RACK_D <= PITCH + 1e-9, f"{AISLE_W + 2 * RACK_D:.3f} m")
check("단 높이", len(STORE_Z) == 8 and STORE_Z[0] == 0.952 and STORE_Z[-1] == 4.102 and STORE_Z[-1] + 0.35 < RACK_H, STORE_Z)
all_slots = slots(n)
low = [s for s in all_slots.values() if s.level == 1]
bays = [b for row in layout(n) for b in row]
check("보관 위치", len(low) == sum(len(bay_slots(b, True)) for b in bays) and len(all_slots) - len(low) == sum(len(bay_slots(b)) for b in bays) * 2 * 8,
      f"주고받는 자리 {len(low)}곳, 보관 {len(all_slots) - len(low)}곳")
TOTE = (0.40, 0.60, 0.34)
hit = 0
by_level = {}
for s in all_slots.values():
    by_level.setdefault((s.row, s.level), []).append(s)
for group in by_level.values():
    for i, p in enumerate(group):
        hit += any(all(abs(p.pos[k] - q.pos[k]) < TOTE[k] - 1e-6 for k in (0, 1)) for q in group[i + 1:])
rise = min(b - a for a, b in zip((LOW_Z,) + STORE_Z, STORE_Z))
check("토트끼리 겹치지 않음", hit == 0 and rise > TOTE[2], f"단 사이 여유 {(rise - TOTE[2]) * 1000:.0f} mm")
faces = {r: f for r, f in enumerate(rack_rows(n), 1)}
inside = all(0 <= (s.pos[1] - faces[s.row][0]) * faces[s.row][1] - 0.30 + 1e-6 and
             (s.pos[1] - faces[s.row][0]) * faces[s.row][1] + 0.30 <= RACK_D and
             BAYS[s.bay - 1][0] + 0.045 <= s.pos[0] - 0.2 and s.pos[0] + 0.2 <= BAYS[s.bay - 1][1] - 0.045 for s in all_slots.values())
check("토트가 랙 안에 들어감", inside)
# 도면에서 잰 통로 안 QR
check("통로 안의 QR", rack_x() == [6.562, 7.062, 7.562, 8.062, 8.772, 9.272, 9.772, 10.272, 10.982, 11.642, 12.352, 12.852,
                                13.352, 13.852, 14.562, 15.062, 15.562, 16.062], f"{len(rack_x())}개")
points, lines = floor(n)
seen, todo = set(), [points[0]]
near = {p: [] for p in points}
for a, b in lines:
    near[a].append(b)
    near[b].append(a)
while todo:
    p = todo.pop()
    if p not in seen:
        seen.add(p)
        todo += near[p]
check("모든 QR 이 길로 이어짐", len(seen) == len(set(points)) == len(points), f"QR {len(points)}개, 선 {len(lines)}개")
under = {(s.pos[0], s.pos[1]) for s in all_slots.values() if s.level == 1 and 0 <= s.pos[1] <= aisle_y(n)[-1]}
check("주고받는 자리마다 밑에 QR 이 있음", under <= set(points), f"{len(under)}곳")
walls = outline(n)
ends = [p for s in walls for p in s]
check("존 둘레가 끊긴 데 없이 이어짐", all(ends.count(p) == 2 for p in ends), f"선분 {len(walls)}개")
for bad in ("0", "9", "2.5", "넷", "true"):
    with tempfile.NamedTemporaryFile("w", suffix=".yaml", encoding="utf-8") as f:
        f.write(f"aisles: {bad}\n")
        f.flush()
        try:
            load(f.name)
            check(f"잘못된 통로 수 {bad}", False)
        except ValueError:
            check(f"잘못된 통로 수 {bad}", True, "오류로 알려 줌")
sys.exit(not ok)
