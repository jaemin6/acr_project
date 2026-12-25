"""주행 자동 테스트: 키보드 없이 명령을 주고 실제 속도를 출력한 뒤 스스로 종료한다.

실행:  <Isaac Sim 폴더>/python.sh tools/test_drive.py [옵션]
  --mode manual   전진/후진/좌회전/우회전 명령 대비 실제 속도 (기본값)
  --mode auto     빈 통로를 왕복하는 자동 주행
  --robot 이름    해당 로봇만 시험 (기본값: 종류별 첫 번째 로봇)
  --gui           창을 띄워서 실행
종료 코드: 0 = 모두 통과, 1 = 실패 있음
"""
import argparse
import os
import sys

parser = argparse.ArgumentParser()
parser.add_argument("--mode", choices=("manual", "auto"), default="manual")
parser.add_argument("--robot")
parser.add_argument("--gui", action="store_true")
args, _ = parser.parse_known_args()

from isaacsim import SimulationApp

app = SimulationApp({"headless": not args.gui, "width": 1280, "height": 720})

import math
import traceback
from pathlib import Path

from pxr import Gf

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from acr.config import load_config
from acr.controller import Controller
from acr.robot import wrap
from acr.scene import build_scene
from acr.sim import IsaacEnv

TOL = 0.05            # 명령 대비 허용 오차 (비율)
STRAY = 0.03          # 명령하지 않은 방향의 허용 속도 (m/s, rad/s)
MEASURE = 1.5         # 각 동작의 마지막 몇 초를 측정할지
AUTO_LIMIT = 90.0     # 자동 주행 제한 시간 (시뮬레이션 초)
# (이름, 누른 키, 시간)
PHASES = [("전진", ["UP"], 4.0), ("정지", [], 1.5), ("후진", ["DOWN"], 4.0), ("정지", [], 1.5),
          ("좌회전", ["LEFT"], 3.0), ("우회전", ["RIGHT"], 3.0)]


def tick(ctl):
    app.update()
    ctl.update()


def test_manual(env, ctl, names):
    """측정 구간의 평균 속도를 로봇 기준 전진/옆/회전으로 나눠 명령과 비교한다."""
    failed = set()
    for r in ctl.robots.values():
        r.set_mode("manual")
    for label, keys, sec in PHASES:
        for r in ctl.robots.values():
            r.keys = set(keys)
        end = env.time() + sec
        while env.time() < end - MEASURE:
            tick(ctl)
        t0 = env.time()
        last = {n: ctl.robots[n].true_pose() for n in names}
        move = {n: [0.0, 0.0, 0.0] for n in names}
        while env.time() < end:
            tick(ctl)
            for n in names:
                (x0, y0, a0), p = last[n], ctl.robots[n].true_pose()
                dx, dy = p[0] - x0, p[1] - y0
                move[n][0] += math.cos(a0) * dx + math.sin(a0) * dy
                move[n][1] += -math.sin(a0) * dx + math.cos(a0) * dy
                move[n][2] += wrap(p[2] - a0)
                last[n] = p
        dt = env.time() - t0
        if not keys:
            continue
        for n in names:
            r = ctl.robots[n]
            fwd, side, turn = (m / dt for m in move[n])
            ok = (abs(fwd - r.v) <= max(TOL * abs(r.v), STRAY) and abs(side) <= STRAY
                  and abs(turn - r.w) <= max(TOL * abs(r.w), STRAY))
            if not ok:
                failed.add(n)
            print(f"[테스트] {n} {label}: 명령 {r.v:+.2f} m/s {r.w:+.2f} rad/s | "
                  f"실제 전진 {fwd:+.3f} 옆 {side:+.3f} m/s 회전 {turn:+.3f} rad/s | "
                  f"{'통과' if ok else '실패'}", flush=True)
    return failed


def test_auto(env, ctl, names):
    """모든 경로점을 지나 완료했는지 확인한다."""
    names = [n for n in names if ctl.robots[n].route]
    next_log, done = 0.0, {}
    while env.time() < AUTO_LIMIT and len(done) < len(names):
        tick(ctl)
        log = env.time() >= next_log
        next_log += 5.0 if log else 0.0
        for n in names:
            r = ctl.robots[n]
            if n not in done and r.wp >= len(r.route):
                done[n] = not r.cancelled
            if log:
                x, y, yaw = r.true_pose()
                print(f"[테스트] {env.time():5.1f}s {n}: ({x:+.2f}, {y:+.2f}) "
                      f"{math.degrees(yaw):+.0f}도 목표 {r.wp}/{len(r.route)}", flush=True)
    for n in names:
        x, y, _ = ctl.robots[n].true_pose()
        state = {True: "경로 완료, 통과", False: "장애물로 중단, 실패", None: "시간 초과, 실패"}[done.get(n)]
        print(f"[테스트] {n} 자동 주행: {state} ({env.time():.1f}s, 위치 {x:+.2f}, {y:+.2f})", flush=True)
    return {n for n in names if not done.get(n)}


def main():
    cfg = load_config(ROOT / "configs" / "robots.yaml", ROOT)
    if args.robot and args.robot not in cfg["robots"]:
        raise ValueError(f"robots.yaml 에 없는 로봇: {args.robot}")
    # 같은 종류는 같은 자리에서 출발하므로 한 대만 둔다 (겹치면 서로 튕겨 나간다)
    first = {}
    for n, r in cfg["robots"].items():
        first.setdefault(r["type"], n)
    names = [args.robot] if args.robot else list(first.values())
    cfg["robots"] = {n: cfg["robots"][n] for n in names}
    cfg["flow"]["enabled"] = False
    # 넓은 곳에서 시험한다: P40 은 서쪽 통로, RS6 는 동쪽 통로
    lanes = {"p40": (-1.6, -2.0, 8.0), "rs6": (17.0, 1.0, 8.0)}
    for r in cfg["robots"].values():
        x, y0, y1 = lanes[r["type"]]
        r.update(start=[x, y0, 90], route=[(x, y1), (x, y0)])
    stage = build_scene(app, cfg)
    env = IsaacEnv(stage, show_lidar=False)
    env.run_fast(render=args.gui)
    ctl = Controller(env, cfg)
    env.play()
    failed = (test_manual if args.mode == "manual" else test_auto)(env, ctl, names)
    for n in names:
        r = ctl.robots[n]
        up = env.pose(r.base).TransformDir(Gf.Vec3d(0, 0, 1))[2]
        if up < 0.999:
            failed.add(n)
            print(f"[테스트] {n}: 차체가 기울었습니다 (up.z={up:.4f}), 실패")
    print("[테스트] 결과:", ", ".join(f"{n}={'실패' if n in failed else '통과'}" for n in names))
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
