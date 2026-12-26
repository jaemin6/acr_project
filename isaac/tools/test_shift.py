"""RS6 가 옆 통로로 넘어가는지 확인하는 테스트. 종료 코드: 0 = 통과, 1 = 실패

실행:  <Isaac Sim 폴더>/python.sh tools/test_shift.py
  RS6 한 대가 1 -> 2 -> 4 -> 1번 통로로 옮겨 다닌다. 토트와 물류 흐름은 끈다.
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
from acr.scene import build_scene
from acr.sim import IsaacEnv

BOT, ROUTE, LIMIT = "RS6_01", (1, 3, 0), 150.0
POS_TOL, YAW_TOL = 0.02, 1.0       # 통로 중심에서 벗어난 거리 (m), 방향 (도)


def main():
    cfg = load_config(ROOT / "configs" / "robots.yaml", ROOT)
    cfg["robots"] = {BOT: cfg["robots"][BOT]}
    cfg["totes"]["fill"] = 0.0
    cfg["flow"].update(inbound_max=0, orders_max=0)
    stage = build_scene(app, cfg)
    env = IsaacEnv(stage, show_lidar=False)
    env.run_fast()
    ctl = Controller(env, cfg)
    m, bot = ctl.mission, ctl.robots[BOT]
    env.play()
    failed = []
    for k in ROUTE:
        done = []

        def task():
            yield from m.rs6_move(bot, m.tools[BOT], k, 0.0)
            done.append(True)
        bot.run(task())
        t0, tilt = m.t, 0.0
        while not done and not bot.error and m.t - t0 < LIMIT:
            app.update()
            ctl.update()
            up = env.pose(bot.base).TransformDir((0, 0, 1))[2]
            tilt = max(tilt, math.degrees(math.acos(min(1.0, up))))
        x, y, yaw = bot.true_pose()
        off, turn = abs(y - m.aisles[k]), abs(math.degrees(yaw))
        ok = bool(done) and off < POS_TOL and turn < YAW_TOL
        print(f"[테스트] {k + 1}번 통로로: {bot.error or ('도착' if done else '시간 초과')}, {m.t - t0:.0f}초, "
              f"위치 ({x:.2f}, {y:.2f}), 중심에서 {off * 1000:.0f} mm, 방향 오차 {turn:.2f}도, "
              f"최대 기울기 {tilt:.1f}도 | {'통과' if ok else '실패'}", flush=True)
        if not ok:
            failed.append(k)
            break
    return 1 if failed else 0


if __name__ == "__main__":
    code = 1
    try:
        code = main()
    except Exception:
        traceback.print_exc()
    sys.stdout.flush()
    sys.stderr.flush()
    os._exit(code)   # app.close() 는 종료 코드를 0 으로 바꾸므로 직접 끝낸다
