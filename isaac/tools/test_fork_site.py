"""도면 맵의 랙에서 RS6 포크 테스트: 앞 토트를 로봇에 싣고, 안쪽 토트를 꺼냈다 넣고, 앞 토트를 돌려놓는다.

실행:  <Isaac Sim 폴더>/python.sh tools/test_fork_site.py [--levels 2,5,9] [--side left|right] [--mass 30]
종료 코드: 0 = 통과, 1 = 실패
"""
import argparse
import os
import sys

parser = argparse.ArgumentParser()
parser.add_argument("--levels", default="2,5,9", help="보관 단은 2~9. 주고받는 단(1)은 항상 시험한다")
parser.add_argument("--mass", type=float, default=30.0)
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

from acr.axes import TaskError
from acr.config import load_config
from acr.fork import Fork
from acr.scene import build_scene
from acr.sim import IsaacEnv
from acr.totes import TOTES, add_tote, read_slots

BOT = "/World/RS6_01"
FORK_X = 0.18          # base_link 에서 포크 회전축까지 (create_rs06.py)
PLACE_TOL = 0.015      # 돌려놓은 위치 허용 오차 (m)


def main():
    cfg = load_config(ROOT / "configs" / "robots.yaml", ROOT)
    cfg["settings"]["map"] = str(ROOT / "assets/env/site_map.usd")
    cfg["totes"].update(fill=0.0, fill_bottom=False)
    # 첫 번째 통로 한가운데. 왼쪽 시험은 +x 를 보고 북쪽 랙(R02), 오른쪽 시험은 -x 를 보고 같은 랙
    sign, yaw = (1, 0) if args.side == "left" else (-1, 180)
    cfg["robots"] = {"RS6_01": dict(type="rs6", start=[9.0, 0, yaw], route=[])}
    stage = build_scene(app, cfg)
    env = IsaacEnv(stage, show_lidar=False)
    env.run_fast()
    slots = read_slots(stage, cfg["totes"])
    row = "R02"
    # 위 단은 칸을 가득 채운다. 옆 토트와의 틈이 2 cm 뿐인 상태에서 시험한다
    totes = {}
    for i, s in slots.items():
        if s.row == int(row[1:]) and s.bay == 1 and s.level > 1:
            totes[i] = add_tote(stage, f"X{len(totes):04d}", s.pos, args.mass, i)
    env.set_wheels(BOT, 0.0, 0.0)
    fork = Fork(env, BOT)
    env.play()

    def tick():
        app.update()
        fork.step(1 / 60)

    for _ in range(60):
        tick()
    failed = []

    def check(label, ok, text):
        print(f"[테스트] {label}: {text} | {'통과' if ok else '실패'}", flush=True)
        if not ok:
            failed.append(label)
        return ok

    def step(label, task, tote, goal):
        """작업 하나를 끝까지 하고, 토트가 goal() 에 있는지 본다"""
        t0, err, lean = env.time(), None, 1.0
        try:
            for _ in task:
                tick()
                lean = min(lean, env.pose(fork.base).TransformDir(Gf.Vec3d(0, 0, 1))[2])
        except TaskError as ex:
            fork.hold()
            err = str(ex)
        for _ in range(20):
            tick()
        m = env.pose(tote)
        d = (m.ExtractTranslation() - Gf.Vec3d(*goal())).GetLength()
        up = m.TransformDir(Gf.Vec3d(0, 0, 1))[2]
        return check(label, err is None and d < PLACE_TOL and up > 0.999 and lean > 0.9990,
                     err or f"{env.time() - t0:.1f}초, 위치 오차 {d * 1000:.1f} mm, 차체가 가장 기운 각도 {math.degrees(math.acos(min(1, lean))):.2f}도")

    def on_fork():
        return tuple(env.pose(BOT + "/fork_rotate").ExtractTranslation())

    def shelf():
        return fork.store(0)

    def goto(x):
        """바퀴로 x 까지 간다"""
        for _ in range(3000):
            px = env.pose(fork.base).ExtractTranslation()[0]
            d = (x - sign * FORK_X - px) * sign
            if abs(d) < 0.001:
                break
            v = max(-0.4, min(0.4, 2.0 * d))
            w = math.degrees((v if abs(v) > 0.004 else math.copysign(0.004, v)) / 0.0825)
            env.set_wheels(BOT, w, w)
            tick()
        else:
            raise RuntimeError(f"x {x:.2f} 까지 가지 못했습니다 (지금 {px:.2f})")
        env.set_wheels(BOT, 0.0, 0.0)
        for _ in range(40):
            tick()

    def line_up(tote):
        """임무에서처럼 높이를 먼저 맞추고, 차체가 기울어 치우친 만큼 바퀴로 맞춘다"""
        for _ in fork.ready(tuple(env.pose(tote).ExtractTranslation())):
            tick()
        miss = fork.see(tote)[0] - fork.tip()
        goto(env.pose(fork.base).ExtractTranslation()[0] + sign * (FORK_X + miss))
        print(f"[측정] 높이를 맞춘 뒤 치우침 {miss * 1000:+.1f} mm -> {(fork.see(tote)[0] - fork.tip()) * 1000:+.1f} mm", flush=True)

    s1 = slots[f"{row}-B01-L2-S3-D1"]
    goto(s1.pos[0])
    for level in map(int, args.levels.split(",")):
        front, back = f"{row}-B01-L{level}-S3-D1", f"{row}-B01-L{level}-S3-D2"
        a, b = totes[front], totes[back]
        line_up(a)
        jobs = [(f"{front} 앞 토트 꺼내기", lambda: fork.take(a), a, on_fork),
                ("로봇 선반에 싣기", lambda: fork.put(fork.store(0)), a, shelf),
                (f"{back} 안쪽 토트 꺼내기", lambda: fork.take(b), b, on_fork),
                ("안쪽에 돌려놓기", lambda: fork.put(slots[back].pos), b, lambda: slots[back].pos),
                ("로봇 선반에서 꺼내기", lambda: fork.take(a), a, on_fork),
                ("앞에 돌려놓기", lambda: fork.put(slots[front].pos), a, lambda: slots[front].pos)]
        if not all(step(f"{level}단 {label}", make(), t, goal) for label, make, t, goal in jobs):
            break
    if not failed:                                   # 보관 단에서 꺼내 주고받는 단에 놓고 다시 집는다
        front = f"{row}-B01-L2-S1-D1"
        low = slots[f"{row}-B01-L1-S1-D1"].pos
        t = totes[front]
        goto(slots[front].pos[0])
        if step("2단에서 꺼내기", fork.take(t), t, on_fork):
            goto(low[0])
            step("주고받는 단에 놓기", fork.put(low), t, lambda: low) and step("주고받는 단에서 집기", fork.take(t), t, on_fork)
            goto(slots[front].pos[0])
            failed or step("2단에 돌려놓기", fork.put(slots[front].pos), t, lambda: slots[front].pos)
    off = {n: (env.pose(t).ExtractTranslation() - Gf.Vec3d(*slots[n].pos)).GetLength() for n, t in totes.items()}
    moved = [n for n, d in off.items() if d > PLACE_TOL]
    check("모든 토트가 제자리", not moved, f"벗어난 토트 {len(moved)}개 {moved[:4]}, 가장 큰 차이 {max(off.values()) * 1000:.1f} mm")
    return 1 if failed else 0


if __name__ == "__main__":
    code = 1
    try:
        code = main()
    except Exception:
        traceback.print_exc()
    sys.stdout.flush()
    sys.stderr.flush()
    os._exit(code)
