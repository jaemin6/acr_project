"""엔코더 위치 추정 테스트. Isaac 없이 바로 돈다.

  python3 tools/test_localizer.py

바퀴 오차가 없으면 실제 위치와 같아야 한다. 바퀴 반지름이 조금 다르면 오차가 얼마나 쌓이는지도 잰다.
"""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from acr.localizer import Localizer

TRACK, R, DT = 0.36, 0.0825, 1 / 60      # P40


def drive(moves, start=(0.0, 0.0, 0.0), left_err=0.0, right_err=0.0):
    """(속도, 회전 속도, 시간) 대로 움직인다. 바퀴 반지름이 err 비율만큼 다를 때의 (실제 위치, 추정 위치)"""
    x, y, yaw = start
    loc = Localizer(TRACK, R, start)
    for v, w, sec in moves:
        for _ in range(round(sec / DT)):
            loc.step((v - w * TRACK / 2) * DT / (R * (1 + left_err)), (v + w * TRACK / 2) * DT / (R * (1 + right_err)))
            if w:       # 원호를 따라 움직인 실제 위치
                x += v / w * (math.sin(yaw + w * DT) - math.sin(yaw))
                y -= v / w * (math.cos(yaw + w * DT) - math.cos(yaw))
            else:
                x, y = x + v * DT * math.cos(yaw), y + v * DT * math.sin(yaw)
            yaw += w * DT
    return (x, y, yaw), (loc.x, loc.y, loc.yaw)


def error(moves, **kw):
    """(거리 오차 m, 방향 오차 rad)"""
    a, b = drive(moves, **kw)
    return math.dist(a[:2], b[:2]), abs(math.remainder(a[2] - b[2], 2 * math.pi))


if __name__ == "__main__":
    passed = 0
    CASES = [
        ("직진", [(0.8, 0.0, 10)], {}),
        ("후진", [(-0.4, 0.0, 10)], {}),
        ("제자리 회전", [(0.0, 1.2, 10)], {}),
        ("곡선", [(0.8, 0.5, 20)], {}),
        ("비스듬히 출발", [(0.8, 0.0, 5), (0.0, -1.0, 3), (0.8, 0.0, 5)], {"start": (-3.0, -1.2, 2.0)}),
    ]
    for name, moves, kw in CASES:
        d, a = error(moves, **kw)
        ok = d < 0.001 and a < 0.001
        passed += ok
        print(f"[테스트] {name}: 거리 오차 {d * 1000:.2f} mm, 방향 오차 {math.degrees(a):.3f}도 | {'통과' if ok else '실패'}")
    for e in (0.001, 0.005):
        d, a = error([(0.8, 0.0, 12.5)], left_err=e)
        print(f"[측정] 왼쪽 바퀴만 {e:.1%} 클 때 10 m 직진: 거리 오차 {d * 1000:.0f} mm, 방향 오차 {math.degrees(a):.1f}도")
    print(f"[테스트] {passed}/{len(CASES)} 통과")
    sys.exit(passed != len(CASES))
