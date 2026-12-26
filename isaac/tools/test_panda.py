"""프랑카 역기구학 테스트. Isaac Sim 없이 실행: python3 tools/test_panda.py"""
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from acr.items import CELLS, FLOOR, KINDS, layout
from acr.panda import HIGH, LOW, READY, TOOL, chain, down, solve
CLEAR = 0.03           # acr/arm.py 의 값
SPOTS = [(x, y) for y in (-0.06, 0.06) for x in (-0.13, 0.0, 0.13)]      # acr/arm_cell.py 의 값
from acr.site import ARM_BASE, LOW_Z, PACK, PACK_H, PACK_Z

bad = 0


def check(name, ok, info=""):
    global bad
    bad += not ok
    print(f"[테스트] {name}: {info} | {'통과' if ok else '실패'}")


def reach(points):
    """닿지 않는 점 수와 관절 한계까지 가장 적게 남은 각도"""
    lost, room = 0, math.inf
    for p in points:
        d = np.array(p) - base
        start = READY.copy()
        start[0] = math.atan2(d[1], d[0])
        both = [q for yaw in (0, math.pi) if (q := solve(d, down(yaw), start)) is not None]       # 손은 180도 돌려도 된다
        q = max(both, default=None, key=lambda q: min((q - LOW).min(), (HIGH - q).min()))
        if q is None:
            lost += 1
            continue
        _, tip, hand = chain(q)
        if np.linalg.norm(tip - d) > 1e-3 or hand[2, 2] > -0.999:
            lost += 1
        room = min(room, (q - LOW).min(), (HIGH - q).min())
    return lost, room


_, tip, _ = chain(READY)
check("기준 자세의 컵 끝", np.allclose(tip, (0.307, 0, 0.487 + 0.1034 - TOOL), atol=2e-3), f"{tip.round(3)}")
base = np.array(ARM_BASE)
floor, rim = LOW_Z + 0.03 + FLOOR, LOW_Z + 0.03 + 0.34
# 토트는 90도 돌아서 온다: 토트의 y 가 암에서 멀어지는 방향. 먼 줄은 P40 이 돌아서면 가까운 줄이 된다
spots = [(y + dy, x + dx) for x, y in CELLS if y < 0.1 for dx in (-0.02, 0.02) for dy in (-0.025, 0.025)]
lost, room = reach([(*p, h) for p in spots for h in (floor + 0.05, floor + 0.10, rim + 0.10 + CLEAR)])
check("토트의 가까운 줄과 가운데 줄에 닿음", lost == 0, f"못 닿는 곳 {lost}/{3 * len(spots)}, 관절 여유 {math.degrees(room):.0f}도")
lost, room = reach([(PACK[0] + x, side * PACK[1] + y, h) for side in (-1, 1) for x, y in SPOTS for h in (PACK_Z + 0.05, PACK_Z + PACK_H + 0.10 + CLEAR)])
check("포장 상자에 닿음", lost == 0, f"못 닿는 곳 {lost}, 관절 여유 {math.degrees(room):.0f}도")
count = [len(layout(k)) for k in range(KINDS)]
check("토트에 든 물건 수", set(count) == set(range(1, 7)), f"{count}")
sys.exit(bad > 0)
