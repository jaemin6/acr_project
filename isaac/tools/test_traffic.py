"""P40 여러 대가 서로 길을 막지 않는지 확인하는 테스트. 종료 코드: 0 = 통과, 1 = 실패

실행:  <Isaac Sim 폴더>/python.sh tools/test_traffic.py --time 600
  전체 물류 흐름을 그대로 돌리면서, 대기 자리가 아닌 곳에 오래 서 있는 P40 이 있으면 막힌 것으로 본다.
"""
import argparse
import os
import sys

parser = argparse.ArgumentParser()
parser.add_argument("--time", type=float, default=600.0, help="운영 시간 (시뮬레이션 초)")
parser.add_argument("--stuck", type=float, default=120.0, help="이만큼 서 있으면 막힌 것으로 본다 (초)")
parser.add_argument("--inbound", type=float, help="입고 간격 (초). 없으면 robots.yaml 값")
parser.add_argument("--seed", type=int, help="토트 배치와 주문 순서. 없으면 robots.yaml 값")
parser.add_argument("--battery", nargs="*", default=[], help="배터리를 켜고 처음 잔량을 정한다. 예: RS6_02=29")
parser.add_argument("--without", nargs="*", default=[], help="빼고 돌릴 로봇 이름")
parser.add_argument("--config", default="robots.yaml", help="configs 폴더의 설정 파일. 도면 맵은 site.yaml")
args, _ = parser.parse_known_args()

from isaacsim import SimulationApp

app = SimulationApp({"headless": True})

import math
import traceback
from itertools import combinations
from pathlib import Path

from pxr import Gf

ROOT = Path(__file__).resolve().parent.parent
MOVED = 50.0      # 보관 중인 토트가 자리에서 이보다 벗어나면 떨어지거나 밀린 것으로 본다 (mm)
sys.path.insert(0, str(ROOT))

from acr.config import load_config
from acr.controller import Controller
from acr.scene import build_scene
from acr.sim import IsaacEnv


def main():
    cfg = load_config(ROOT / "configs" / args.config, ROOT)
    for n in args.without:
        del cfg["robots"][n]
    for item in args.battery:
        n, level = item.split("=")
        cfg["battery"]["enabled"] = True
        cfg["robots"][n]["battery"] = {"start": float(level)}
    if args.inbound:
        cfg["flow"]["inbound_every"] = args.inbound
    if args.seed is not None:
        cfg["totes"]["seed"] = args.seed
    stage = build_scene(app, cfg)
    env = IsaacEnv(stage, show_lidar=False)
    env.run_fast()
    ctl = Controller(env, cfg)
    m = ctl.mission
    p40 = {n: r for n, r in ctl.robots.items() if r.cfg["tool"] == "lifter"}
    home = {n: r.true_pose()[:2] for n, r in p40.items()}
    last = dict(home)                      # 마지막으로 움직였다고 본 위치
    since = dict.fromkeys(p40, 0.0)        # 그때의 시각
    asked = dict.fromkeys(p40, 0.0)        # 대기 이유를 마지막으로 적은 때
    longest = dict.fromkeys(p40, 0.0)      # 가장 오래 서 있던 시간
    nearest, stuck, errors = (math.inf, ""), [], []
    env.play()
    while m.t < args.time and not stuck and not errors:
        app.update()
        ctl.update()
        pos = {n: r.true_pose()[:2] for n, r in p40.items()}
        for n, p in pos.items():
            if math.dist(p, last[n]) > 0.05 or math.dist(p, home[n]) < 0.3 or m.state[n] in ("충전", "작업대", "일 없음"):
                last[n], since[n] = p, m.t
            longest[n] = max(longest[n], m.t - since[n])
            if hasattr(m, "why") and m.t - since[n] > asked[n] + 30:       # 30초마다 왜 서 있는지 적는다
                asked[n] += 30
                print(f"[대기 {m.t:6.1f}s] {m.t - since[n]:.0f}초째: {m.why(n)}", flush=True)
            elif m.t - since[n] < 30:
                asked[n] = 0
            if m.t - since[n] > args.stuck:
                stuck.append(n)
        for a, b in combinations(pos, 2):
            nearest = min(nearest, (math.dist(pos[a], pos[b]), f"{a}-{b} {m.t:.0f}초"))
        errors = [f"{n}: {r.error}" for n, r in ctl.robots.items() if r.error]
        # 바퀴로 잰 위치와 실제 위치가 갑자기 벌어지면 무언가에 부딪혔거나 밀린 것이다
        errors += [f"{n}: {m.t:.0f}초 무언가에 밀림 ({r.pose_err[0] * 1000:.0f} mm)" for n, r in ctl.robots.items() if r.pose_err[0] > 0.10]

    print(f"[측정] 위치: {cfg['settings']['pose']}, 추정 오차 최대", {
        n: f"{r.pose_err[0] * 1000:.0f} mm {math.degrees(r.pose_err[1]):.1f}도" for n, r in ctl.robots.items()})
    held = {f.tote for f in m.tools.values() if getattr(f, "tote", None)} | set(getattr(m, "shelf", {}).values())
    print(f"[측정] RS6 가 들고 있는 토트: {sorted(m.label(t) for t in held)}")
    off = sorted(((env.pose(t).ExtractTranslation() - Gf.Vec3d(*m.slots[i].pos)).GetLength() * 1000, i)
                 for i, t in m.where.items() if t != "예약" and t not in m.busy | held)[::-1]
    print(f"[측정] 보관 중인 토트가 자리에서 벗어난 거리: 큰 것부터 {[f'{i} {d:.0f} mm' for d, i in off[:6]]}")
    print(f"[테스트] 시간 {m.t:.0f}초, 처리 {m.count}")
    print("[테스트] 통로 담당:", {k + 1: n for k, n in m.duty.owner.items()},
          "쌓인 일:", {k + 1: len(j) for k, j in m.duty.jobs.items()})
    for n, r in p40.items():
        x, y, yaw = r.true_pose()
        print(f"[테스트] {n}: ({x:.2f}, {y:.2f}, {math.degrees(yaw):.0f}도), 가장 오래 멈춘 시간 {longest[n]:.0f}초, "
              f"앞 {r.front[0]:.2f} m {r.front[1]}")
    if m.battery:
        print("[테스트] 배터리:", {n: f"{b.level:.0f}%" for n, b in m.battery.items()})
    total = {}
    for n in p40:
        for k, v in m.spent[n].items():
            total[k] = total.get(k, 0.0) + v
    print("[테스트] P40 이 쓴 시간:", ", ".join(f"{k} {100 * v / sum(total.values()):.0f}%"
                                         for k, v in sorted(total.items(), key=lambda i: -i[1])))
    print(f"[테스트] P40 중심 사이 최소 거리: {nearest[0]:.2f} m ({nearest[1]})")
    errors += [f"{i} 의 토트가 {d:.0f} mm 벗어남" for d, i in off if d > MOVED]
    ok = not stuck and not errors
    print(f"[테스트] 교통: {'; '.join(errors) or (f'막힘 {stuck}' if stuck else '막힘 없음')} | {'통과' if ok else '실패'}")
    return 0 if ok else 1


if __name__ == "__main__":
    code = 1
    try:
        code = main()
    except Exception:
        traceback.print_exc()
    sys.stdout.flush()
    sys.stderr.flush()
    os._exit(code)   # app.close() 는 종료 코드를 0 으로 바꾸므로 직접 끝낸다
