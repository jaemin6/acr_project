"""도면 맵의 QR 위치 테스트. Isaac Sim 없이 실행: python3 tools/test_site.py"""
import sys
import tempfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from acr.site import EAST_ROWS, PITCH, WEST_ROWS, WEST_X, aisle_y, codes, load, rows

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
