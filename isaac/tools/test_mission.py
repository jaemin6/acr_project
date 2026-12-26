"""물류 흐름 자동 테스트. 종료 코드: 0 = 통과, 1 = 실패

실행:  <Isaac Sim 폴더>/python.sh tools/test_mission.py --flow inbound|ship|return
  inbound  새 토트가 들어와 랙 위 단에 보관되기까지
  ship     주문한 토트가 PPS 를 거쳐 출고되기까지
  return   주문한 토트가 PPS 를 거쳐 랙 위 단으로 돌아오기까지
"""
import argparse
import os
import sys

parser = argparse.ArgumentParser()
parser.add_argument("--flow", choices=("inbound", "ship", "return"), default="inbound")
parser.add_argument("--count", type=int, default=1, help="처리할 토트 수")
parser.add_argument("--limit", type=float, default=300.0, help="토트 하나당 제한 시간 (시뮬레이션 초)")
parser.add_argument("--config", default="robots.yaml", help="configs 폴더의 설정 파일. 도면 맵은 site.yaml")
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
from acr.controller import Controller
from acr.scene import build_scene
from acr.sim import IsaacEnv

PLACE_TOL = 0.02      # 보관 위치 허용 오차 (m)


def main():
    cfg = load_config(ROOT / "configs" / args.config, ROOT)
    inbound = args.flow == "inbound"
    cfg["flow"].update(inbound_max=args.count if inbound else 0, orders_max=0 if inbound else args.count,
                       inbound_every=20.0, return_ratio=1.0 if args.flow == "return" else 0.0)
    stage = build_scene(app, cfg)
    env = IsaacEnv(stage, show_lidar=False)
    env.run_fast()
    ctl = Controller(env, cfg)
    m = ctl.mission
    before = len(m.where)
    env.play()
    goal = {"inbound": "stored", "ship": "shipped", "return": "returned"}[args.flow]
    errors = []
    while m.count[goal] < args.count and m.t < args.limit * args.count and not errors:
        app.update()
        ctl.update()
        errors = [f"{n}: {r.error}" for n, r in ctl.robots.items() if r.error]
    done = m.count[goal]
    for _ in range(60):
        app.update()
        ctl.update()

    print(f"[측정] 위치: {cfg['settings']['pose']}, 추정 오차 최대", {
        n: f"{r.pose_err[0] * 1000:.0f} mm {math.degrees(r.pose_err[1]):.1f}도" for n, r in ctl.robots.items()})
    failed = []

    def check(label, ok, text):
        print(f"[테스트] {label}: {text} | {'통과' if ok else '실패'}", flush=True)
        if not ok:
            failed.append(label)

    check(args.flow, done == args.count and not errors, "; ".join(errors) or f"{done}/{args.count}개 완료, {m.t:.0f}초")
    bad = []
    for sid, tote in m.where.items():
        if tote == "예약":
            bad.append(f"{sid} 예약이 남음")
            continue
        d = (env.pose(tote).ExtractTranslation() - Gf.Vec3d(*m.slots[sid].pos)).GetLength()
        if d > PLACE_TOL:
            bad.append(f"{sid} {d * 1000:.0f} mm")
    check("재고와 실제 위치", not bad, f"토트 {len(m.where)}개 중 어긋남 {len(bad)}개 {bad[:4]}")
    expect = before + {"inbound": args.count, "ship": -args.count, "return": 0}[args.flow]
    check("재고 수", len(m.where) == expect, f"{before} -> {len(m.where)} (예상 {expect})")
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
