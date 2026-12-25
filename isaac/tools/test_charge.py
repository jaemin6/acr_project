"""P40 과 RS6 가 충전소에 들어가 충전하고 나오는지 확인하는 테스트. 종료 코드: 0 = 통과, 1 = 실패

실행:  <Isaac Sim 폴더>/python.sh tools/test_charge.py
  1번 RS6 가 통로 안쪽에서 충전하러 가고, 그사이 2번 RS6 가 그 통로를 이어받아 동쪽 끝에 선다.
  충전을 마친 1번은 2번 뒤를 지나 비어 있는 2번 통로로 들어간다.
  P40 두 대는 충전소 2곳에 함께 들어갔다가 대기 자리로 돌아온다. 토트와 물류 흐름은 끈다.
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

from acr.battery import URGENT
from acr.config import load_config
from acr.controller import Controller
from acr.scene import build_scene
from acr.sim import IsaacEnv

A, B = "RS6_01", "RS6_02"
P40 = ("P40_01", "P40_02")
LAST_X = 13.96            # 통로 맨 동쪽 토트를 집을 때 RS6 의 위치


def main():
    cfg = load_config(ROOT / "configs" / "robots.yaml", ROOT)
    cfg["robots"] = {n: cfg["robots"][n] for n in (A, B, *P40)}
    cfg["robots"][A]["start"][0] = 2.0
    cfg["robots"][A]["battery"] = {"start": 29.0}
    for n in P40:
        cfg["robots"][n]["battery"] = {"start": 29.0}
    cfg["battery"].update(enabled=True, charge=1.0)     # 시험을 짧게 하려고 빨리 충전
    cfg["totes"]["fill"] = 0.0
    cfg["flow"].update(inbound_max=0, orders_max=0)
    stage = build_scene(app, cfg)
    env = IsaacEnv(stage, show_lidar=False)
    env.run_fast()
    ctl = Controller(env, cfg)
    m, a, b = ctl.mission, ctl.robots[A], ctl.robots[B]
    p40 = [ctl.robots[n] for n in P40]
    for r in p40:
        r.run(iter(()))
    b.run(iter(()))                                     # 시킬 때까지 가만히 있는다
    env.play()
    failed = []

    def run(label, limit, *tasks):
        """여러 로봇의 일을 함께 돌리고 (끝났는지, 걸린 시간)"""
        done = []

        def wrap(task):
            yield from task
            done.append(True)
        for bot, task in tasks:
            bot.run(wrap(task))
        t0 = m.t
        while len(done) < len(tasks) and not a.error and not b.error and m.t - t0 < limit:
            app.update()
            ctl.update()
        return len(done) == len(tasks), m.t - t0, a.error or b.error or ""

    def check(label, ok, text):
        print(f"[테스트] {label}: {text} | {'통과' if ok else '실패'}", flush=True)
        if not ok:
            failed.append(label)

    ok, sec, err = run("충전", 150.0, (a, m.rs6_charge(a, m.tools[A], 0.0, m.book_charger(a, "rs6", URGENT), 0)))
    x, y, yaw = a.true_pose()
    c = next((c for c in m.chargers if c.user == A), None)
    off = math.dist((x, y), c.dock) if c else math.inf
    check("충전소에서 충전", ok and off < 0.02 and m.battery[A].level >= 49.9,   # 끝난 직후 조금 줄어든다
          f"{err}{sec:.0f}초, 위치 ({x:.2f}, {y:.2f}), 충전 위치에서 {off * 1000:.0f} mm, 잔량 {m.battery[A].level:.0f}%")
    check("통로 내놓기", m.duty.owner[0] is None, f"1번 통로 주인 {m.duty.owner[0]}")

    def round_trip(r):
        yield from m.p40_charge(r, m.book_charger(r, "p40", URGENT))
        yield from m.p40_trip(r, m.home[r.name])
    ok, sec, err = run("P40", 200.0, *[(r, round_trip(r)) for r in p40])
    check("P40 두 대가 충전하고 돌아오기", ok, f"{err}{sec:.0f}초, " + ", ".join(
        "{} ({:.2f}, {:.2f}) {:.0f}% 뒤 {:.2f} m {}".format(r.name, *r.true_pose()[:2], m.battery[r.name].level, *r.back)
        for r in p40))

    if not failed:
        def take_over():
            m.duty.take(B, 0)
            yield from m.rs6_move(b, m.tools[B], 0, 0.0, 1)
            yield from b.line(LAST_X, m.aisles[0], 0.0)
        ok, sec, err = run("이어받기", 150.0, (b, take_over()))
        check("충전 중에 이어받기", ok and m.duty.owner[0] == B and m.duty.owner[1] is None,
              f"{err}{sec:.0f}초, {B} x {b.true_pose()[0]:.2f}")
    if not failed:
        m.duty.take(A, 1)
        ok, sec, err = run("나오기", 150.0, (a, m.rs6_move(a, m.tools[A], 1, 0.0)))
        x, y, _ = a.true_pose()
        check("나와서 빈 통로로", ok and abs(y - m.aisles[1]) < 0.02 and all(c.user is None for c in m.chargers),
              f"{err}{sec:.0f}초, 위치 ({x:.2f}, {y:.2f}), 앞 {a.front[0]:.2f} 뒤 {a.back[0]:.2f} m, "
              f"충전소 {[c.user for c in m.chargers]}")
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
