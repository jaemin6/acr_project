"""RS6 포크 자동 테스트: 랙에서 토트를 꺼내 적재 선반에 싣고, 다시 랙에 돌려놓는다.

실행:  <Isaac Sim 폴더>/python.sh tools/test_fork.py [--levels 1,2] [--side left|right] [--mass 3]
가장 불리한 조건으로 시험한다: 토트 30 kg (--mass 로 변경), 가장 좁은 통로와 같은 거리.
종료 코드: 0 = 통과, 1 = 실패
"""
import argparse
import os
import sys

parser = argparse.ArgumentParser()
parser.add_argument("--levels", default="1,2,3,4,5")
parser.add_argument("--mass", type=float, default=30.0, help="토트 무게 (kg). 가벼울 때(3)도 확인할 것")
parser.add_argument("--side", choices=("left", "right"), default="left")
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
from acr.axes import TaskError
from acr.fork import Fork
from acr.scene import build_scene
from acr.sim import IsaacEnv
from acr.totes import TOTES, read_slots

BOT = "/World/RS6_01"
FORK_X = 0.18          # base_link 에서 포크 회전축까지 (create_rs06.py)
AISLE = 1.03           # 가장 좁은 통로 폭
PLACE_TOL = 0.015      # 돌려놓은 위치 허용 오차 (m)


def main():
    cfg = load_config(ROOT / "configs" / "robots.yaml", ROOT)
    cfg["totes"].update(fill=1.0, fill_bottom=True, mass=[args.mass, args.mass])
    # 남쪽 바깥 줄(R01) 앞, 랙 앞면이 y=0. 왼쪽 시험은 +x, 오른쪽 시험은 -x 를 보고 선다
    slot_x = 1.45 * 2 + 1.45 / 4
    sign, yaw = (1, 0) if args.side == "left" else (-1, 180)
    cfg["robots"] = {"RS6_01": dict(type="rs6", start=[slot_x - sign * FORK_X, -AISLE / 2, yaw], route=[])}
    stage = build_scene(app, cfg)
    env = IsaacEnv(stage, show_lidar=False)
    env.run_fast(render=False)
    env.set_wheels(BOT, 0.0, 0.0)
    fork = Fork(env, BOT)
    slots = read_slots(stage, cfg["totes"])
    totes = {p.GetAttribute("acr:slot").Get(): str(p.GetPath())
             for p in stage.GetPrimAtPath(TOTES).GetChildren()}
    env.play()

    def tick():
        app.update()
        fork.step(1 / 60)

    def run(task):
        """(걸린 시간, 오류)"""
        t0 = env.time()
        try:
            for _ in task:
                tick()
        except TaskError as ex:
            fork.hold()
            return env.time() - t0, str(ex)
        return env.time() - t0, None

    for _ in range(60):
        tick()
    base0 = env.pose(fork.base).ExtractTranslation()
    failed = []

    def check(label, ok, text):
        print(f"[테스트] {label}: {text} | {'통과' if ok else '실패'}", flush=True)
        if not ok:
            failed.append(label)
        return ok

    def error(tote, pos):
        m = env.pose(tote)
        return (m.ExtractTranslation() - Gf.Vec3d(*pos)).GetLength(), m.TransformDir(Gf.Vec3d(0, 0, 1))[2]

    for level in map(int, args.levels.split(",")):
        name = f"R01-B03-L{level}-S1"
        tote, slot, shelf = totes[name], slots[name].pos, level - 1
        for label, make, goal in (
                ("랙 -> 포크", lambda: fork.take(tote), None),
                (f"포크 -> 적재 선반 {shelf + 1}단", lambda: fork.put(fork.store(shelf)), lambda: fork.store(shelf)),
                ("적재 선반 -> 포크", lambda: fork.take(tote), None),
                ("포크 -> 랙", lambda: fork.put(slot), lambda: slot)):
            sec, err = run(make())
            for _ in range(20):
                tick()
            pos = goal() if goal else tuple(env.pose(BOT + "/fork_rotate").ExtractTranslation())
            d, up = error(tote, pos)
            tilt = env.pose(fork.base).TransformDir(Gf.Vec3d(0, 0, 1))[2]
            # 포크 위에서는 LIFT_GAP 만큼 떠 있다
            ok = err is None and d < PLACE_TOL and up > 0.999 and tilt > 0.9995
            if not check(f"{name} {label}", ok,
                         err or f"{sec:.1f}초, 위치 오차 {d * 1000:.1f} mm, 차체 기울기 "
                                       f"{math.degrees(math.acos(min(1, tilt))):.2f}도"):
                break
        if failed:
            break

    moved = [n for n, t in totes.items() if error(t, slots[n].pos)[0] > PLACE_TOL]
    check("다른 토트", not moved, f"제자리를 벗어난 토트 {len(moved)}개 {moved[:4]}")
    slip = (env.pose(fork.base).ExtractTranslation() - base0).GetLength()
    check("차체 고정", slip < 0.01, f"작업 중 밀린 거리 {slip * 1000:.1f} mm")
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
