"""P40 자동 테스트: 랙 밑으로 들어가 30 kg 토트를 들고 PPS 에 내려놓은 뒤, 다시 랙에 돌려놓는다.

실행:  <Isaac Sim 폴더>/python.sh tools/test_p40.py [--slots R01-B01-L1-S1,R02-B02-L1-S2]
종료 코드: 0 = 통과, 1 = 실패
"""
import argparse
import os
import sys

parser = argparse.ArgumentParser()
parser.add_argument("--slots", default="R01-B01-L1-S1,R02-B02-L1-S2")
args, _ = parser.parse_known_args()

from isaacsim import SimulationApp

app = SimulationApp({"headless": True})

import math
import traceback
from pathlib import Path

from pxr import Gf

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from acr.config import load_config
from acr.lifter import RAISE, Lifter
from acr.robot import Robot
from acr.scene import build_scene
from acr.sim import IsaacEnv
from acr.totes import TOTES, read_slots

CORRIDOR_X, ENTRY = -1.6, 1.3     # P40 통로의 x, 도크 앞에서 멈추는 거리
PLACE_TOL = 0.02                  # 놓은 위치 허용 오차 (m)


def main():
    cfg = load_config(ROOT / "configs" / "robots.yaml", ROOT)
    cfg["totes"].update(fill=1.0, fill_bottom=True, mass=[30.0, 30.0])
    cfg["robots"] = {"P40_01": dict(type="p40", start=[CORRIDOR_X, -2.0, 90], route=[])}
    stage = build_scene(app, cfg)
    env = IsaacEnv(stage, show_lidar=False)
    env.run_fast()
    bot = Robot(env, "P40_01", cfg["types"]["p40"], [], cfg["settings"])
    lift = Lifter(env, bot.root)
    slots = read_slots(stage, cfg["totes"])
    totes = {p.GetAttribute("acr:slot").Get(): str(p.GetPath())
             for p in stage.GetPrimAtPath(TOTES).GetChildren()}
    aisles = list(stage.GetPrimAtPath("/World/Zone").GetAttribute("acr:aisles").Get())
    dock = tuple(stage.GetPrimAtPath("/World/Zone/Stations/PPS_1").GetAttribute("acr:dock").Get())
    env.play()
    t = [0.0]

    def tick():
        app.update()
        t[0] += 1 / 60
        bot.step(1 / 60, t[0])
        lift.step(1 / 60)

    def visit(x, y, out, yaw, tote, take):
        """out 지점에서 yaw 방향으로 (x, y, z) 밑에 들어가 토트를 들거나 내린 뒤 후진해 나온다"""
        yield from bot.go(*out)
        yield from bot.face(yaw)
        yield from bot.line(x, y, yaw, 0.4, safe=False)
        yield from lift.raise_to(slots_z + RAISE if take else 0.0)
        if take:
            lift.check(tote)
        yield from bot.line(*out, yaw, 0.4, safe=False)

    slots_z = dock[2]
    failed = []

    def check(label, ok, text):
        print(f"[테스트] {label}: {text} | {'통과' if ok else '실패'}", flush=True)
        if not ok:
            failed.append(label)

    def run(label, task, tote, goal):
        t0 = t[0]
        bot.run(task)
        while bot.task and t[0] - t0 < 120:
            tick()
        for _ in range(20):
            tick()
        if goal is None:
            d = lift.offset(tote)
        else:
            d = env.pose(tote).ExtractTranslation() - Gf.Vec3d(*goal)
        up = env.pose(tote).TransformDir(Gf.Vec3d(0, 0, 1))[2]
        ok = not bot.error and not bot.task and d.GetLength() < PLACE_TOL and up > 0.999
        check(label, ok, bot.error or f"{t[0] - t0:.1f}초, 토트 어긋남 ({d[0] * 1000:+.1f}, "
                                      f"{d[1] * 1000:+.1f}, {d[2] * 1000:+.1f}) mm")
        return ok

    for _ in range(30):
        tick()
    dock_out = (dock[0] + ENTRY, dock[1])
    for name in args.slots.split(","):
        s, tote = slots[name], totes[name]
        ay = min(aisles, key=lambda a: abs(a - s.pos[1]))
        out, yaw = (s.pos[0], ay), math.copysign(math.pi / 2, s.pos[1] - ay)

        def to_rack(take):
            yield from bot.go(CORRIDOR_X, bot.pose2d()[1])
            yield from bot.go(CORRIDOR_X, ay)
            yield from visit(*s.pos[:2], out, yaw, tote, take)

        def to_dock(take):
            yield from bot.go(CORRIDOR_X, bot.pose2d()[1])
            yield from bot.go(CORRIDOR_X, dock[1])
            yield from visit(*dock[:2], dock_out, math.pi, tote, take)

        if not (run(f"{name} 랙에서 들기", to_rack(True), tote, None)
                and run(f"{name} PPS 에 내리기", to_dock(False), tote, dock)
                and run(f"{name} PPS 에서 들기", to_dock(True), tote, None)
                and run(f"{name} 랙에 돌려놓기", to_rack(False), tote, s.pos)):
            break
    moved = [n for n, p in totes.items()
             if (env.pose(p).ExtractTranslation() - Gf.Vec3d(*slots[n].pos)).GetLength() > PLACE_TOL]
    check("다른 토트", not moved, f"제자리를 벗어난 토트 {len(moved)}개 {moved[:4]}")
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
