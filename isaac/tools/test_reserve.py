"""길 예약 규칙만 확인하는 테스트. Isaac Sim 없이 실행한다.

실행:  python3 tools/test_reserve.py
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from acr.traffic import Traffic

failed = []


def check(label, got, want):
    ok = got == want
    print(f"[테스트] {label}: {got} | {'통과' if ok else '실패'}")
    if not ok:
        failed.append(label)


t = Traffic()
t.shrink("A", [(-3.0, -1.2)])
t.shrink("B", [(-3.0, -2.1)])
check("빈 길 예약", t.reserve("A", [(-3.0, -1.2), (-1.6, -1.2), (-1.6, 4.0), (-3.2, 4.0)]), True)
check("마주 오는 길은 거절", t.reserve("B", [(-1.6, 6.5), (-1.6, 0.6)]), False)
check("가로지르는 길은 거절", t.reserve("B", [(-3.0, 1.3), (0.4, 1.3)]), False)
check("거절되면 원래 예약 유지", t.held["B"], [(-3.0, -2.1)])
t.shrink("A", [(-1.6, 3.0), (-1.6, 4.0), (-3.2, 4.0)])
check("지나간 길은 다시 예약 가능", t.reserve("B", [(-3.0, -2.1), (-1.6, -2.1), (-1.6, 0.6)]), True)
t.shrink("A", [(-3.2, 4.0)])
t.shrink("B", [(-1.6, 0.6)])
check("도크에 선 로봇 옆은 지나갈 수 있음", t.reserve("B", [(-1.6, 0.6), (-1.6, 7.4)]), True)
check("남이 선 자리로는 못 감", t.reserve("B", [(-1.6, 4.0), (-3.2, 4.0)]), False)
# 서로 멈추는 거리(1.14 m) 안에서 마주 보고 끝나는 길: 겹치지 않아도 라이다 때문에 둘 다 멈춘다
t.shrink("A", [(-3.2, 1.3), (-2.2, 1.3)])
check("끝이 마주 보는 길은 거절", t.reserve("B", [(0.4, 1.3), (-1.2, 1.3)]), False)
sys.exit(1 if failed else 0)
