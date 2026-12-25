"""P40 이 길을 잡고 비켜 가는 규칙을 가짜 로봇으로 빠르게 시험한다. Isaac Sim 없이 실행한다.

실행:  python3 tools/test_trips.py
  Mission 의 실제 이동 코드(p40_trip)를 그대로 쓰고, 로봇만 점으로 바꿔 직선으로 움직인다.
  바퀴, 라이다, 토트는 확인하지 못하므로 tools/test_traffic.py 도 함께 돌려야 한다.
"""
import argparse
import math
import random
import sys
from itertools import combinations
from multiprocessing import Pool
from pathlib import Path
from unittest.mock import MagicMock

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
sys.modules.setdefault("pxr", MagicMock())        # 이 테스트는 USD 를 쓰지 않는다

from acr.battery import URGENT, Battery
from acr.charger import Charger
from acr.duty import Duty
from acr.grid import DOCK_ENTRY, P40_CHARGERS, P40_HOME, RS6_STOP_X, STATIONS
from acr.mission import PATIENCE, RS6_AHEAD, RS6_GAP, Mission
from acr.traffic import Traffic

DT, SPEED = 0.1, 0.8
AISLES = [1.306, 3.918, 6.530, 9.142]
DOCKS = [(x + DOCK_ENTRY, y) for _, _, (x, y) in STATIONS]
HOMES = P40_HOME
IN_AISLE = [0.3625, 1.0875, 1.8125, 2.5375]


class Bot:
    def __init__(self, name, pos):
        self.name, self.pos, self.charged = name, pos, 0

    def pose2d(self):
        return (*self.pos, 0.0)

    def go(self, x, y):
        while (d := math.dist(self.pos, (x, y))) > 1e-6:
            s = min(1.0, SPEED * DT / d)
            self.pos = (self.pos[0] + (x - self.pos[0]) * s, self.pos[1] + (y - self.pos[1]) * s)
            yield

    def line(self, x, y, yaw, vmax=None, safe=True):
        yield from self.go(x, y)

    def face(self, yaw):
        for _ in range(20):
            yield


def world(starts):
    """starts: [(위치, 통로 번호 또는 None)]"""
    m = Mission.__new__(Mission)
    m.t, m.aisles, m.log = 0.0, AISLES, lambda text: None
    m.traffic, m.inside = Traffic(), {}
    m.zone = dict.fromkeys(range(4))
    m.waiting = {k: [] for k in m.zone}
    m.blocked, m.queue, m.home, m.state, m.battery = {}, {}, {}, {}, {}
    m.cfg = {"battery": dict(start=29.0, drain_move=0.05, drain_idle=0.01, charge=1.0, idle_low=60.0,
                             idle_time=30.0, idle_max=1, urgent_low=30.0, urgent_full=50.0, stop_low=25.0)}
    m.chargers = [Charger(f"P40_{i + 1}", "p40", front, dock) for i, (front, dock) in enumerate(P40_CHARGERS)]
    bots = [Bot(f"P{i + 1}", p) for i, (p, _) in enumerate(starts)]
    for b, h, (p, k) in zip(bots, HOMES, starts):
        m.home[b.name] = h
        m.traffic.shrink(b.name, [p])
        m.inside[b.name] = k
        if k is not None:
            m.zone[k] = b.name
    return m, bots


def run(m, bots, tasks, limit, others=(), near=0.78):
    """모두 끝나면 걸린 시간, 200초 동안 아무도 못 움직이면 None. 두 로봇이 닿을 만큼 가까우면 오류"""
    before, moved = None, 0.0
    tasks = dict(zip([b.name for b in bots], tasks))
    while tasks:
        m.t += DT
        for n, b in m.battery.items():
            b.step(DT, m.state.get(n))
        now = [b.pos for b in bots]
        if now != before:
            before, moved = now, m.t
        if m.t > limit or m.t - moved > 200:
            return None
        for o in others:
            next(o, None)
        for n in list(tasks):
            if next(tasks[n], "끝") == "끝":
                del tasks[n]
        for a, b in combinations(bots, 2):
            if math.dist(a.pos, b.pos) < near:
                raise RuntimeError(f"{m.t:.1f}초에 {a.name} {a.pos} 와 {b.name} {b.pos} 가 너무 가깝습니다")
    return m.t


def swap():
    """통로 안의 P1 은 PPS_1 로, PPS_1 앞의 P2 는 그 통로로: 서로의 자리를 원한다"""
    m, bots = world([((0.3625, AISLES[0]), 0), (DOCKS[3], None)])
    return run(m, bots, [m.p40_trip(bots[0], DOCKS[3]), m.p40_trip(bots[1], (1.09, AISLES[0]), 0)], 300)


def rs6_first():
    """통로를 쓰던 P40 이 나가면, 먼저 줄 선 P40 보다 RS6 가 먼저 들어간다"""
    m, bots = world([((0.3625, AISLES[0]), 0), (HOMES[1], None)])
    r = Bot("RS6_1", None)
    late = m.p40_trip(bots[1], (1.0875, AISLES[0]), 0)
    next(late)
    enter = m.enter(r, 0)
    next(enter)
    m.exit(bots[0], 0)
    next(late)
    first = m.zone[0] is None          # P40 은 비었어도 들어가지 않는다
    next(enter, None)
    return first and m.zone[0] == r.name


def longest_first():
    """오래 기다린 P40 이 가려는 통로를 나중에 온 P40 이 먼저 잡지 않는다. 덜 기다렸으면 먼저 잡아도 된다"""
    out = []
    for wait in (PATIENCE - 1, PATIENCE + 1):
        m, bots = world([(HOMES[0], None), (HOMES[1], None)])
        m.t = 100.0
        goal = (0.3625, AISLES[0])
        m.queue[bots[0].name] = (m.t - wait, [], 0)
        out.append(m.book(bots[1], goal, 0) is not None)
    return out == [True, False]


def busy(seed, trips):
    """P40 이 모두 무작위로 계속 오간다. RS6 도 가끔 통로를 쓴다"""
    rng = random.Random(seed)
    m, bots = world([(h, None) for h in HOMES])
    goals = {}                       # 가는 중인 도크. PPS 예약처럼 같은 도크로 두 대가 가지는 않는다

    def p40(b):
        for _ in range(trips):
            c = rng.random() < 0.25 and m.book_charger(b, "p40", URGENT)
            if c:
                b.charged += 1
                yield from m.p40_charge(b, c)
                m.battery[b.name].level = 29.0
                continue
            free = [d for d in DOCKS if d not in goals.values()]
            if free and rng.random() < 0.5:
                d = rng.choice(free)
                goals[b.name] = d
                yield from m.p40_trip(b, d)
                goals.pop(b.name)
            else:
                k = rng.randrange(4)
                yield from m.p40_trip(b, (rng.choice(IN_AISLE), AISLES[k]), k)
            for _ in range(rng.randint(50, 150)):       # 토트를 들거나 내리는 시간
                yield
        yield from m.p40_trip(b, m.home[b.name])

    for b in bots:
        m.battery[b.name] = Battery(m.cfg["battery"])

    def rs6(k):
        r = Bot(f"RS6_{k + 1}", None)
        for _ in range(trips // 2):
            for _ in range(rng.randint(100, 600)):
                yield
            yield from m.enter(r, k)
            for _ in range(rng.randint(100, 400)):
                yield
            m.exit(r, k)

    return run(m, bots, [p40(b) for b in bots], trips * 400, [rs6(k) for k in range(4)])


class Rs6(Bot):
    def line(self, x, y, yaw):
        yield from self.go(x, y)

    def face(self, yaw):
        for _ in range(40):
            yield


def shift(seed, trips):
    """RS6 3대가 통로 4개를 옮겨 다닌다. 모두 끝나면 True, 막히면 None"""
    rng = random.Random(seed)
    m, _ = world([])
    m.road, m.duty = Traffic(RS6_GAP, RS6_AHEAD), Duty(AISLES)
    bots = [Rs6(f"RS6_{k + 1}", (RS6_STOP_X, AISLES[k])) for k in range(3)]
    fork = MagicMock(cmd={"lift": 0.0})
    for k, b in enumerate(bots):
        m.duty.take(b.name, k)

    def work(b):
        for _ in range(trips):
            yield from b.go(rng.uniform(0.2, 14.0), b.pos[1])     # 통로 안 아무 데서나 일한다
            for _ in range(rng.randint(0, 300)):
                yield
            free = [k for k, n in m.duty.owner.items() if n is None]
            if free:
                k = rng.choice(free)
                old = m.duty.aisle(b.name)
                m.duty.take(b.name, k)
                yield from m.rs6_move(b, fork, k, 0.0, old)
    return run(m, bots, [work(b) for b in bots], trips * 400, near=2.06)


def trial_shift(seed, trips):
    try:
        return shift(seed, trips)
    except RuntimeError as ex:
        return str(ex)


def trial(seed, trips):
    try:
        return busy(seed, trips)
    except RuntimeError as ex:
        return str(ex)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", type=int, default=20)
    ap.add_argument("--trips", type=int, default=30, help="P40 한 대의 이동 횟수")
    args = ap.parse_args()
    failed = 0
    t = swap()
    print(f"[테스트] 서로의 자리로 가기: {'%.0f초' % t if t else '300초 안에 끝나지 않음'} | {'통과' if t else '실패'}")
    failed += t is None
    good = rs6_first()
    print(f"[테스트] 통로가 비면 RS6 가 먼저: {'통과' if good else '실패'}")
    failed += not good
    good = longest_first()
    print(f"[테스트] P40 끼리는 오래 기다린 쪽이 먼저: {'통과' if good else '실패'}")
    failed += not good
    with Pool(min(8, args.seeds)) as pool:
        results = pool.starmap(trial, [(s, args.trips) for s in range(args.seeds)])
    times = [t for t in results if isinstance(t, float)]
    stuck = [s for s, t in enumerate(results) if t is None]
    near = [f"seed {s}: {t}" for s, t in enumerate(results) if isinstance(t, str)]
    print(f"[테스트] 무작위 {args.seeds}회 x {len(HOMES)}대 x {args.trips}번 이동: 완료 {len(times)}, 막힘 {len(stuck)} {stuck[:5]}, "
          f"너무 가까움 {len(near)} {near[:2]}, 평균 {sum(times) / max(1, len(times)):.0f}초 | "
          f"{'실패' if stuck or near else '통과'}")
    with Pool(min(8, args.seeds)) as pool:
        results = pool.starmap(trial_shift, [(s, args.trips) for s in range(args.seeds)])
    bad = [f"seed {s}: {t or '막힘'}" for s, t in enumerate(results) if not isinstance(t, float)]
    print(f"[테스트] RS6 3대가 통로 옮기기 {args.seeds}회: 완료 {args.seeds - len(bad)}, 문제 {len(bad)} {bad[:2]} | "
          f"{'실패' if bad else '통과'}")
    failed += bool(bad)
    sys.exit(1 if failed or stuck or near else 0)
