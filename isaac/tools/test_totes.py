"""토트 배치 자동 테스트. 종료 코드: 0 = 통과, 1 = 실패

실행:  <Isaac Sim 폴더>/python.sh tools/test_totes.py
1. 재생 후 모든 토트가 자기 위치에 그대로 있는지
2. 토트 하나를 통로로 옮기면 그것만 바닥에 떨어지고 나머지는 그대로인지
"""
import os
import sys

from isaacsim import SimulationApp

app = SimulationApp({"headless": True})

import time
import traceback
from pathlib import Path

from pxr import Gf

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from acr.config import load_config
from acr.scene import build_scene
from acr.sim import IsaacEnv
from acr.totes import TOTES, read_slots

TOL = 0.005   # 허용 위치 오차 (m)


def main():
    cfg = load_config(ROOT / "configs" / "robots.yaml", ROOT)
    stage = build_scene(app, cfg)
    env = IsaacEnv(stage, show_lidar=False)
    env.run_fast(render=False)
    for name in cfg["robots"]:
        env.set_wheels("/World/" + name, 0.0, 0.0)
    slots = read_slots(stage, cfg["totes"])
    home = {str(p.GetPath()): slots[p.GetAttribute("acr:slot").Get()]
            for p in stage.GetPrimAtPath(TOTES).GetChildren()}

    def run(sec):
        end, wall = env.time() + sec, time.time()
        while env.time() < end:
            app.update()
        return sec / (time.time() - wall)

    def off_slot():
        out = {}
        for path, slot in home.items():
            m = env.pose(path)
            d = (m.ExtractTranslation() - Gf.Vec3d(*slot.pos)).GetLength()
            up = m.TransformDir(Gf.Vec3d(0, 0, 1))[2]
            if d > TOL or up < 0.999:
                out[path] = f"{slot.id} 에서 {d:.4f} m, up.z={up:.4f}"
        return out

    env.play()
    speed = run(3.0)
    moved = off_slot()
    upper = [s for s in slots.values() if s.level > 1]     # 맨 아래 단은 비워 둔다
    expect = round(len(upper) * cfg["totes"]["fill"])
    ok1 = not moved and len(home) == len({s.id for s in home.values()}) == expect
    print(f"[테스트] 토트 {len(home)}개(예상 {expect}), 위치를 벗어난 토트 {len(moved)}개, "
          f"배속 {speed:.1f} | {'통과' if ok1 else '실패'}")
    for item in list(moved.items())[:5]:
        print("   ", *item)

    path = next(iter(home))
    x, y, _ = home[path].pos
    stage.GetPrimAtPath(path).GetAttribute("xformOp:translate").Set(Gf.Vec3d(x, y - 1.5, 0.5))
    run(2.0)
    p, moved = env.pose(path).ExtractTranslation(), off_slot()
    ok2 = set(moved) == {path} and abs(p[2]) < TOL
    print(f"[테스트] {path} 를 {home[path].id} 에서 통로로 옮김: 바닥 높이 {p[2]:+.4f} m, "
          f"움직인 토트 {len(moved)}개 | {'통과' if ok2 else '실패'}")
    return 0 if ok1 and ok2 else 1


if __name__ == "__main__":
    code = 1
    try:
        code = main()
    except Exception:
        traceback.print_exc()
    sys.stdout.flush()
    sys.stderr.flush()
    os._exit(code)   # app.close() 는 종료 코드를 0 으로 바꾸므로 직접 끝낸다
