"""도면 맵의 QR 위치 테스트. Isaac Sim 없이 실행: python3 tools/test_site.py"""
import sys
import tempfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from acr.site import AISLE_W, EAST_ROWS, PITCH, RACK_D, WEST_ROWS, WEST_X, aisle_y, bay_slots, codes, free, load, rows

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
gone = [p for p in codes(WEST_X, rows(WEST_ROWS, 4)) if not free(p)]
check("기둥 자리의 QR 은 뺌", gone == [(1.764, 8.48), (1.764, 9.2), (1.764, 9.9)], gone)
# 도면의 네 번째 랙 칸에서 잰 토트 중심
check("위 단 토트 자리", bay_slots(3) == [12.262, 12.682, 13.102, 13.522, 13.942], bay_slots(3))
check("맨 아래 단 토트 자리", bay_slots(3, low=True) == [12.352, 12.852, 13.352, 13.852], bay_slots(3, low=True))
check("좁은 칸", (len(bay_slots(2)), len(bay_slots(2, low=True))) == (3, 2))
check("랙과 통로가 통로 간격 안에 들어감", AISLE_W + 2 * RACK_D <= PITCH + 1e-9, f"{AISLE_W + 2 * RACK_D:.3f} m")
for bad in ("0", "2.5", "넷", "true"):
    with tempfile.NamedTemporaryFile("w", suffix=".yaml", encoding="utf-8") as f:
        f.write(f"aisles: {bad}\n")
        f.flush()
        try:
            load(f.name)
            check(f"잘못된 통로 수 {bad}", False)
        except ValueError:
            check(f"잘못된 통로 수 {bad}", True, "오류로 알려 줌")
sys.exit(not ok)
