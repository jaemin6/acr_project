"""경로 계획기를 가짜 로봇으로 시험한다. Isaac Sim 없이 실행: python3 tools/test_planner.py

로봇마다 속도를 무작위로 바꾸고 가끔 멈춰, 예정과 다르게 움직여도 부딪히거나 막히지 않는지 본다.
"""
import argparse
import math
import random
import sys
import time
from itertools import combinations
from multiprocessing import Pool
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from acr.planner import CLEARANCE, Planner
from acr.site import WEST_X, aisle_y, empty_y, inbound_y, load, outbound_y, pps_y, rack_x, roads, under_rack

N = load()["aisles"]
POINTS, LINES = roads(N)
DOCKS = [(0.0, y) for y in pps_y(N) + inbound_y(N) + outbound_y(N) + empty_y(N)]
LOW = [(x, round(y + d * 0.955, 3)) for y in aisle_y(N) for d in (-1, 1) for x in rack_x()[:8]
       if (x, round(y + d * 0.955, 3)) in set(POINTS)]
DT = 0.1


def run(names, tasks, planner, rng, limit, noise=True):
    """tasks: {이름: [(목적지, 토트를 들었는지, 도착 뒤 머무는 초)]}. (걸린 시간, 최소 거리, 가장 오래 기다린 시간)"""
    pos = {n: planner.at(n) for n in names}
    move, stay, want, since = {}, dict.fromkeys(names, 0.0), {}, {}
    t, nearest, longest, last = 0.0, math.inf, 0.0, 0.0
    while any(tasks.values()) or want or any(planner.moving(n) for n in names):
        t += DT
        if t > limit or t - last > 120:
            return None, nearest, longest
        for n in sorted(names, key=lambda n: since.get(n, t)):      # 오래 기다린 로봇부터 길을 받는다
            if planner.moving(n):
                continue
            if n in want and planner.at(n) == want[n][0] and n not in planner.idle:
                stay[n] = t + want.pop(n)[2]
            if t < stay[n]:
                continue
            planner.idle.add(n)
            if n not in want and tasks[n]:
                want[n] = tasks[n].pop(0)
                planner.rule[n] = (lambda p: not under_rack(p, N)) if want[n][1] else (lambda p: True)      # 토트를 든 순간부터
                since[n] = t
            if n in want and round(t / DT) % 5 == 0:
                goal = want[n][0]
                if planner.request(n, goal, t):
                    longest = max(longest, t - since.pop(n))
        for n in names:
            if n not in move and (s := planner.ready(n)):
                late = rng.uniform(0.7, 1.6) + (rng.uniform(2, 8) if rng.random() < 0.02 else 0) if noise else 1.0
                move[n] = (s, t, max(DT, s.sec * late))
            if n in move:
                s, t0, sec = move[n]
                u = min(1.0, (t - t0) / sec)
                pos[n] = tuple(a + (b - a) * u for a, b in zip(s.a, s.b))
                last = t
                if u >= 1.0:
                    del move[n]
                    planner.finish(n)
        if any(t < v for v in stay.values()):
            last = t
        for a, b in combinations(names, 2):
            nearest = min(nearest, math.dist(pos[a], pos[b]))
    return t, nearest, longest


def fleet(starts):
    p = Planner(POINTS, LINES)
    for i, s in enumerate(starts, 1):
        p.add(f"P{i}", s)
    return p, list(p.plan)


def trial(a):
    seed, bots, trips = a
    rng = random.Random(seed)
    p, names = fleet([(x, y) for y in (0.0, 1.56, 4.66, 6.8, 9.9) for x in (WEST_X[4], WEST_X[6])][:bots])
    used = {}

    class Todo(list):                              # 도크와 랙 자리는 한 번에 한 대만 간다
        def __init__(self, n):
            super().__init__(range(trips))
            self.n, self.loaded = n, False

        def pop(self, _=0):
            super().pop()
            free = [g for g in (DOCKS if self.loaded else LOW) if all(math.dist(g, v) > CLEARANCE for k, v in used.items() if k != self.n)]
            goal = rng.choice(free or [p.at(self.n)])
            used[self.n] = goal
            loaded, self.loaded = self.loaded, not self.loaded
            return goal, loaded, rng.uniform(4, 9)
    t0 = time.time()
    try:
        return (*run(names, {n: Todo(n) for n in names}, p, rng, trips * 200), time.time() - t0)
    except RuntimeError as ex:
        return str(ex), 0, 0, time.time() - t0


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", type=int, default=12)
    ap.add_argument("--trips", type=int, default=12)
    ap.add_argument("--bots", type=int, default=6)
    args = ap.parse_args()
    bad = 0

    def check(name, good, info=""):
        global bad
        bad += not good
        print(f"[테스트] {name}: {info} | {'통과' if good else '실패'}", flush=True)

    rng = random.Random(0)
    p, names = fleet([(0.0, 3.82), (5.764, 3.82)])
    t, near, _ = run(names, {"P1": [((5.764, 3.82), False, 0)], "P2": [((0.0, 3.82), False, 0)]}, p, rng, 120)
    check("서로의 자리로 가기", t and near >= CLEARANCE - 1e-3, f"{t and round(t)}초, 가장 가까울 때 {near:.2f} m")
    p, names = fleet([(0.0, 3.82), (2.564, 3.82)])
    t, near, _ = run(names, {"P1": [((5.764, 3.82), False, 0)], "P2": []}, p, rng, 120)
    check("길 위의 유휴 로봇이 비킴", t and near >= CLEARANCE - 1e-3, f"{t and round(t)}초, P2 는 {p.at('P2')} 로")
    with Pool(12) as pool:
        out = pool.map(trial, [(s, args.bots, args.trips) for s in range(args.seeds)])
    good = [r for r in out if isinstance(r[0], float)]
    near = min((r[1] for r in out), default=0)
    check(f"무작위 {args.seeds}회 x {args.bots}대 x {args.trips}번", len(good) == len(out) and near >= CLEARANCE - 1e-3,
          f"완료 {len(good)}, 평균 {sum(r[0] for r in good) / max(1, len(good)):.0f}초, 가장 가까울 때 {near:.2f} m, "
          f"길을 가장 오래 기다림 {max(r[2] for r in out):.0f}초, 계산 {max(r[3] for r in out):.0f}초 {[r[0] for r in out if not isinstance(r[0], float)][:2]}")
    sys.exit(bad > 0)
