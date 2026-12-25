"""엔코더만으로 계산한 위치가 실제 위치와 얼마나 벌어지는지 잰다.

실행:  <Isaac Sim 폴더>/python.sh tools/test_encoder.py
P40 과 RS6 가 넓은 통로에서 직진, 제자리 회전, 왕복을 한다. 로봇은 실제 위치로 움직이고, 추정 위치는 재기만 한다.
종료 코드: 0 = 끝까지 측정함, 1 = 움직이지 못함
"""
import os
import sys

from isaacsim import SimulationApp

app = SimulationApp({"headless": True})

import math
import traceback
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from acr.config import load_config
from acr.controller import Controller
from acr.robot import wrap
from acr.scene import build_scene
from acr.sim import IsaacEnv

LANES = {"p40": (-1.6, -2.0, 8.0), "rs6": (16.8, 1.0, 8.0)}     # x, 남쪽 끝 y, 북쪽 끝 y
TRIPS = 5           # 왕복 횟수
LIMIT = 600.0       # 제한 시간 (시뮬레이션 초)


def show(r, label, dist):
    """실제 위치에서 본 추정 위치의 오차: 앞뒤, 옆, 방향"""
    x, y, yaw = r.pose2d()
    dx, dy = r.loc.x - x, r.loc.y - y
    fwd, side = dx * math.cos(yaw) + dy * math.sin(yaw), -dx * math.sin(yaw) + dy * math.cos(yaw)
    print(f"[측정] {r.name} {label} (누적 {dist:.0f} m): 거리 오차 {math.hypot(dx, dy) * 1000:.1f} mm "
          f"(앞뒤 {fwd * 1000:+.1f}, 옆 {side * 1000:+.1f}), 방향 오차 {math.degrees(wrap(r.loc.yaw - yaw)):+.3f}도", flush=True)


def drive(r, x, y0, y1):
    north, south = math.pi / 2, -math.pi / 2
    length = y1 - y0
    yield
    show(r, "출발", 0)
    yield from r.line(x, y1, north)
    show(r, "직진", length)
    for label, way in (("왼쪽", 1), ("오른쪽", -1)):
        for k in range(1, 13):      # 120도씩 네 바퀴. 180도씩 돌면 어느 쪽으로 돌지 정해지지 않는다
            yield from r.face(north + way * k * math.radians(120))
        show(r, f"제자리에서 {label}으로 4바퀴", length)
    yield from r.face(south)
    yield from r.line(x, y0, south)
    for k in range(1, TRIPS):
        yield from r.face(north)
        yield from r.line(x, y1, north)
        yield from r.face(south)
        yield from r.line(x, y0, south)
        show(r, f"왕복 {k + 1}회", length * 2 * (k + 1))


def main():
    cfg = load_config(ROOT / "configs" / "robots.yaml", ROOT)
    names = ("P40_01", "RS6_01")
    cfg["robots"] = {n: cfg["robots"][n] for n in names}
    cfg["flow"]["enabled"] = False
    for r in cfg["robots"].values():
        x, y0, _ = LANES[r["type"]]
        r.update(start=[x, y0, 90], route=[])
    stage = build_scene(app, cfg)
    env = IsaacEnv(stage, show_lidar=False)
    env.run_fast()
    ctl = Controller(env, cfg)
    env.play()
    bots = [ctl.robots[n] for n in names]
    for n, r in zip(names, bots):
        r.run(drive(r, *LANES[cfg["robots"][n]["type"]]))
    while env.time() < LIMIT and any(r.task for r in bots):
        app.update()
        ctl.update()
    stuck = [r.name for r in bots if r.task or r.error]
    print(f"[측정] {env.time():.0f}초, " + (f"끝내지 못함: {stuck}" if stuck else "끝"))
    return 1 if stuck else 0


if __name__ == "__main__":
    code = 1
    try:
        code = main()
    except Exception:
        traceback.print_exc()
    sys.stdout.flush()
    sys.stderr.flush()
    os._exit(code)
