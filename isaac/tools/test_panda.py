"""프랑카 역기구학 테스트. Isaac Sim 없이 실행: python3 tools/test_panda.py"""
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from acr.items import KINDS, layout
from acr.panda import HIGH, LOW, READY, chain, down, solve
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
        q = next((q for yaw in (0, math.pi) if (q := solve(d, down(yaw), start)) is not None), None)
        if q is None:
            lost += 1
            continue
        _, tip, hand = chain(q)
        if np.linalg.norm(tip - d) > 1e-3 or hand[2, 2] > -0.999:
            lost += 1
        room = min(room, (q - LOW).min(), (HIGH - q).min())
    return lost, room


_, tip, _ = chain(READY)
check("기준 자세의 손끝", np.allclose(tip, (0.307, 0, 0.487), atol=2e-3), f"{tip.round(3)}")
base = np.array(ARM_BASE)
z = LOW_Z + 0.03
lost, room = reach([(x, y, h) for x in (-0.03, 0.05, 0.12) for y in (-0.09, 0, 0.09) for h in (z + 0.04, z + 0.44)])
check("토트 안에 닿음", lost == 0, f"못 닿는 곳 {lost}, 관절 여유 {math.degrees(room):.0f}도")
lost, room = reach([(PACK[0] + x, PACK[1] + y, h) for x in (-0.13, 0, 0.13) for y in (-0.06, 0.06) for h in (PACK_Z + 0.03, PACK_Z + PACK_H + 0.15)])
check("포장 상자에 닿음", lost == 0, f"못 닿는 곳 {lost}, 관절 여유 {math.degrees(room):.0f}도")
# 토트가 어느 쪽으로 돌아서 와도 가운데나 먼 줄에 상자가 있어야 한다
none = [k for k in range(KINDS) for side in (1, -1) if not any(i.shape == "box" and side * i.pos[1] > -0.1 and side * i.pos[1] < 0.1 for i in layout(k))]
check("가운데 줄에 상자가 항상 있음", not none, f"{KINDS}가지 배치 중 없는 것 {none}")
sys.exit(bad > 0)
