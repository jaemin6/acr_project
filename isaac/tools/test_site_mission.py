"""도면 맵의 임무 전체를 가짜 로봇으로 빠르게 돌린다. Isaac Sim 없이 실행: python3 tools/test_site_mission.py

실제 임무 코드와 경로 계획기를 그대로 쓰고, 로봇과 포크만 점과 시간으로 바꾼다.
로봇끼리 닿는지, 막힌 토트를 꺼내거나 찬 자리에 놓는지, 오래 멈춘 로봇이 있는지 확인한다.
"""
import argparse
import math
import random
import sys
from collections import deque
from itertools import combinations
from multiprocessing import Pool
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import MagicMock

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
sys.modules.setdefault("pxr", MagicMock())
sys.modules.setdefault("yaml", sys.modules.get("yaml") or __import__("yaml"))

import acr.mission as mission
from acr import site
from acr.charger import Charger
from acr.items import Contents
from acr.robot import wrap
from acr.site_mission import SiteMission

DT, N = 0.1, site.load()["aisles"]
RATIO, AHEAD = 0.5, 3      # 랙으로 돌아가는 비율, 미리 꺼내 둘 주문 수
STUCK = 300.0         # RS6 가 먼저라 P40 은 RS6 의 일이 끝날 때까지 기다릴 수 있다. 이보다 오래 멈추면 막힌 것으로 본다 (초)
SPEED = {"p40": (3.0, 3.0, 2.5), "rs6": (1.8, 1.2, 0.6)}          # 속도, 가속, 회전
LOAD = 1.4            # 토트를 든 RS6 의 속도


class Bot:
    def __init__(self, name, kind, x, y, yaw, rng):
        self.name, self.kind, self.x, self.y, self.yaw, self.rng = name, kind, x, y, yaw, rng
        self.cfg, self.base, self.root = {"tool": "fork" if kind == "rs6" else "lifter", "vmax": SPEED[kind][0], "acc": SPEED[kind][1]}, name, name
        self.v, self.error, self.battery, self.estimated = 0.0, None, {}, False
        self.slow, self.loaded = 1.0, False

    def run(self, task):
        self.task = task

    def pose2d(self):
        return self.x, self.y, self.yaw

    true_pose = pose2d

    def face(self, yaw):
        while abs(d := wrap(yaw - self.yaw)) > 1e-3:
            self.yaw = wrap(self.yaw + math.copysign(min(abs(d), SPEED[self.kind][2] * DT), d))
            yield

    def line(self, x, y, yaw, vmax=None, safe=True, tol=0.004, within=False):
        vm, acc, _ = SPEED[self.kind]
        vm = min(vm, LOAD) if self.kind == "rs6" and self.loaded else vm
        while (d := math.dist((self.x, self.y), (x, y))) > 1e-6:
            if self.rng.random() < 0.003:                         # 가끔 느려진다
                self.slow = self.rng.uniform(0.3, 1.0)
            elif self.rng.random() < 0.02:                        # 몇 초 뒤 제 속도로 돌아온다
                self.slow = 1.0
            self.v = min(self.v + acc * DT, (vmax or vm) * self.slow, math.sqrt(2 * acc * d) + 0.05)
            s = min(1.0, self.v * DT / d)
            self.x, self.y = self.x + (x - self.x) * s, self.y + (y - self.y) * s
            yield
        self.v = 0.0

    def go(self, x, y, vmax=None):
        yield from self.face(math.atan2(y - self.y, x - self.x))
        yield from self.line(x, y, self.yaw, vmax)


def wait(sec):
    for _ in range(int(sec / DT)):
        yield


class World:
    """토트가 실제로 어디 있는지. 로봇이 할 수 없는 일을 하면 오류를 낸다"""
    def __init__(self):
        self.at = {}                                               # 토트 -> 자리 (좌표 튜플 또는 로봇 이름)

    def spot(self, p):
        return tuple(round(v, 2) for v in p)


class FakeFork:
    def __init__(self, w, bot, slots):
        self.w, self.bot, self.cmd, self.tote = w, bot, {"lift": 0.0}, None
        self.rear = {w.spot(s.pos): w.spot(next(q.pos for q in slots.values() if q.id == s.id[:-1] + "1"))
                     for s in slots.values() if s.depth == 2}

    def store(self, k):
        return (self.bot.name, k)

    def see(self, tote):
        return (0.0,)

    local = see

    def tip(self):
        return 0.0

    def move(self, **goal):
        self.cmd.update(goal)
        yield from wait(3)

    def ready(self, pos):
        self.cmd["lift"] = pos[2]
        yield from wait(4)

    def reach(self, p):
        if p[0] != self.bot.name:
            x = self.bot.x - 0.18                                  # 서쪽을 보므로 포크는 뒤쪽이 아니라 서쪽에 있다
            if abs(x - p[0]) > 0.05:
                raise RuntimeError(f"{self.bot.name} 포크가 {p} 앞에 없습니다 ({x:.2f})")
            if self.rear.get(p) in self.w.at.values():
                raise RuntimeError(f"{self.bot.name}: 앞 토트가 막고 있습니다 {p}")

    def take(self, tote):
        p = self.w.at[tote]
        if self.tote:
            raise RuntimeError("이미 들고 있음")
        self.reach(p)
        yield from wait(6)
        self.w.at[tote], self.tote = (self.bot.name, "fork"), tote

    def put(self, pos):
        p = pos if pos[0] == self.bot.name else self.w.spot(pos)
        if p in self.w.at.values():
            raise RuntimeError(f"{self.bot.name}: 이미 토트가 있는 자리 {p}")
        under = [b.name for b in self.w.bots if b.kind == "p40" and b.loaded and pos[0] != self.bot.name and pos[2] < 0.6 and math.dist((b.x, b.y), pos[:2]) < 0.25]
        if under:
            raise RuntimeError(f"{self.bot.name}: 토트를 든 {under[0]} 이 서 있는 자리에 넣습니다 {p}")
        self.reach(p)
        yield from wait(6)
        self.w.at[self.tote], self.tote = p, None


class FakeLift:
    def __init__(self, w, bot):
        self.w, self.bot, self.tote = w, bot, None

    def raise_to(self, z):
        here = self.w.spot((self.bot.x, self.bot.y))
        if z > 0:
            self.tote = next((t for t, p in self.w.at.items() if isinstance(p[-1], float) and p[:2] == here and p[2] < 0.6), None)
            if not self.tote:
                raise RuntimeError(f"{self.bot.name}: 위에 토트가 없습니다 {here}")
            self.w.at[self.tote] = (self.bot.name, "lift")
        elif self.tote:
            p = (*here, round(site.LOW_Z, 2))
            if p in self.w.at.values():
                raise RuntimeError(f"{self.bot.name}: 이미 토트가 있는 자리 {p}")
            self.w.at[self.tote], self.tote = p, None
        yield from wait(2)

    def check(self, tote):
        if self.tote != tote:
            raise RuntimeError(f"{self.bot.name}: 다른 토트를 들었습니다")


class FakeStation:
    def __init__(self, w, name, kind, y):
        self.w, self.name, self.kind, self.dock, self.belt_end = w, name, kind, (0.0, y, site.LOW_Z), (-2.4, y, site.LOW_Z)
        self.tote, self.reserved, self.moving, self.left = None, False, 0, 0.0

    @property
    def free(self):
        return self.tote is None and not self.reserved

    def bring(self, tote):
        if self.kind == "inbound" and any(math.dist((b.x, b.y), self.dock[:2]) < 0.65 for b in self.bots):
            raise RuntimeError(f"{self.name}: P40 이 서 있는데 토트가 들어옵니다")
        self.tote, self.moving, self.left = tote, 1, 10.0

    def step(self):
        if self.moving:
            self.left -= DT
            if self.left <= 0:
                self.moving = 0
                if self.kind in ("outbound", "empty"):
                    del self.w.at[self.tote]
                    return "end"
                self.w.at[self.tote] = self.w.spot(self.dock)
                return "dock"

    send = lambda self: self.bring(self.tote)


def corners(b):
    l, w = (0.90, 0.47) if b.kind == "rs6" else (0.32, 0.22)
    c, s = math.cos(b.yaw), math.sin(b.yaw)
    return [(b.x + c * u * l - s * v * w, b.y + s * u * l + c * v * w) for u, v in ((1, 1), (1, -1), (-1, -1), (-1, 1))]


def overlap(a, b):
    """두 차체(네모)가 겹치는지"""
    if math.dist((a.x, a.y), (b.x, b.y)) > 2.1:
        return False
    A, B = corners(a), corners(b)
    for P in (A, B):
        for i in range(2):
            ux, uy = P[i + 1][0] - P[i][0], P[i + 1][1] - P[i][1]
            p, q = [x * ux + y * uy for x, y in A], [x * ux + y * uy for x, y in B]
            if max(p) <= min(q) or max(q) <= min(p):
                return False
    return True


def world(seed, p40, battery=100.0, fill=0.25):
    rng = random.Random(seed)
    w = World()
    m = SiteMission.__new__(SiteMission)
    m.slots, m.aisles = site.slots(N), site.aisle_y(N)
    m.flow = dict(inbound_every=30.0, inbound_max=1000, orders_after=0.0, orders_max=1000, work_sec=5.0, return_ratio=RATIO, pick_items=[1, 3], orders_ahead=AHEAD)
    m.cfg = {"totes": dict(seed=seed, mass=[3, 30]), "flow": m.flow,
             "battery": dict(enabled=True, start=battery, drain_move=0.05, drain_idle=0.01, charge=0.5, idle_low=60.0, idle_time=300.0,
                             idle_max=1, urgent_low=30.0, urgent_full=50.0, stop_low=25.0)}
    m.robots = {f"P40_{i + 1:02d}": Bot(f"P40_{i + 1:02d}", "p40", *site.p40_home(N)[i], 0.0, rng) for i in range(p40)}
    m.robots |= {f"RS6_{k + 1:02d}": Bot(f"RS6_{k + 1:02d}", "rs6", site.RS6_STOP_X, y, math.pi, rng) for k, y in enumerate(m.aisles)}
    w.bots = list(m.robots.values())
    m.stations = [FakeStation(w, f"PPS_{i + 1}", "pps", y) for i, y in enumerate(site.pps_y(N))]
    m.stations += [FakeStation(w, f"IN_{i + 1}", "inbound", y) for i, y in enumerate(site.inbound_y(N))]
    m.stations += [FakeStation(w, f"OUT_{i + 1}", "outbound", y) for i, y in enumerate(site.outbound_y(N))]
    m.stations += [FakeStation(w, f"EMPTY_{i + 1}", "empty", y) for i, y in enumerate(site.empty_y(N))]
    m.chargers = [Charger(f"P40_{i + 1}", "p40", f, d) for i, (f, d) in enumerate(site.P40_CHARGERS)]
    m.chargers += [Charger(f"RS6_{i + 1}", "rs6", f, d) for i, (f, d) in enumerate(site.rs6_chargers(N))]
    m.tools = {n: FakeFork(w, b, m.slots) if b.kind == "rs6" else FakeLift(w, b) for n, b in m.robots.items()}
    names = [i for i, s in m.slots.items() if s.level > 1]
    m.initial = {f"T{i:04d}": s for i, s in enumerate(rng.sample(names, round(len(names) * fill)))}
    w.at = {t: w.spot(m.slots[s].pos) for t, s in m.initial.items()}
    m.created, m.hidden, m.log = [], [], lambda text: None
    m.contents = Contents(SimpleNamespace(stage=MagicMock()))
    m.contents.show = lambda tote, left: m.contents.left.update({tote: left})        # 화면 없이 개수만 센다
    for s in m.stations:
        s.bots = [b for b in m.robots.values() if b.kind == "p40"]
    m.env = SimpleNamespace(stage=MagicMock(), pose=lambda b: SimpleNamespace(
        ExtractTranslation=lambda: (m.robots[b].x, m.robots[b].y, 0.0) if b in m.robots else (0.0 if b.endswith("fork_rotate") else 0.0,) * 3))

    def add_tote(stage, tid, pos, mass, yaw=0.0):
        w.at[tid] = ("belt", tid)
        return tid
    mission.add_tote = add_tote
    return m, w


def fork_axis(m):
    """rs6_loop 이 포크 위치를 재는 부분을 건너뛴다"""
    m.fork_x = 0.18


def tick(m, move=True):
    """한 프레임: 배터리, 작업대, 계획. move 면 로봇도 움직인다"""
    m.t += DT
    for n, s in m.state.items():
        m.battery[n].step(DT, s)
        m.spent[n][s] = m.spent[n].get(s, 0.0) + DT
    for s in m.stations:
        if s.step() == "end":
            m.ship(s)
    for item in [i for i in m.timers if i[0] <= m.t]:
        m.timers.remove(item)
        item[1]()
    m.plan()
    for n, b in m.robots.items() if move else ():
        b.loaded = m.carrying(n)
        next(b.task)


def fake_pose(m):
    """로봇 경로를 물으면 그 위치를, 나머지는 포크 회전축의 자리(0.18)를 돌려준다"""
    class Pose:
        def __init__(self, p): self.p = p
        def __mul__(self, o): return self
        def GetInverse(self): return self
        def ExtractTranslation(self): return self.p
    return lambda path: Pose((m.robots[path].x, m.robots[path].y, 0.0) if path in m.robots else (0.18, 0.0, 0.0))


def trial(a):
    seed, p40, sec, battery = a
    m, w = world(seed, p40, battery)

    m.env.pose = fake_pose(m)
    try:
        m.start()
        last = {n: (b.x, b.y, b.yaw) for n, b in m.robots.items()}
        since, longest = dict.fromkeys(m.robots, 0.0), (0.0, "")
        while m.t < sec:
            tick(m, move=False)
            for n, b in m.robots.items():
                b.loaded = m.carrying(n)
                next(b.task)
                now = (b.x, b.y, b.yaw)
                if now != last[n] or m.state[n] in ("일 없음", "충전", "일하는 중", "작업대"):
                    last[n], since[n] = now, m.t
                longest = max(longest, (m.t - since[n], f"{n} {m.t:.0f}초 {m.state[n]} ({b.x:.2f}, {b.y:.2f})"))
            if longest[0] > STUCK:
                return f"막힘: {longest[1]} 구역 {m.zone} 줄 {m.waiting}", m.count, longest, {}
            for x, y in combinations(m.robots.values(), 2):
                if overlap(x, y):
                    return f"{m.t:.0f}초 부딪힘: {x.name} ({x.x:.2f}, {x.y:.2f}) {y.name} ({y.x:.2f}, {y.y:.2f})", m.count, longest, {}
    except (RuntimeError, ValueError) as ex:
        return f"{m.t:.0f}초 {type(ex).__name__}: {ex}", m.count, longest, {}
    total = {}
    for n in m.home:
        for k, v in m.spent[n].items():
            total[k] = total.get(k, 0.0) + v
    return None, m.count, longest, {k: v / sum(total.values()) for k, v in total.items()}


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", type=int, default=12)
    ap.add_argument("--time", type=float, default=1200.0)
    ap.add_argument("--p40", type=int, default=6)
    ap.add_argument("--first", type=int, default=0, help="첫 seed 번호")
    ap.add_argument("--battery", type=float, nargs="*", default=[100.0, 31.0], help="시작 배터리 (%%)")
    ap.add_argument("--jobs", type=int, default=12)
    args = ap.parse_args()
    failed = 0
    for battery in args.battery:
        label = f"배터리 {battery:.0f}%"
        with Pool(args.jobs) as pool:
            out = pool.map(trial, [(s, args.p40, args.time, battery) for s in range(args.first, args.first + args.seeds)], chunksize=1)
        bad = [f"seed {i}: {r[0]}" for i, r in enumerate(out, args.first) if r[0]]
        avg = {k: round(sum(r[1][k] for r in out) / len(out), 1) for k in out[0][1]}
        use = {k: f"{100 * sum(r[3].get(k, 0) for r in out) / max(1, len(out) - len(bad)):.0f}%" for k in ("이동", "길 기다림", "통로 기다림", "싣고 내리기", "작업대", "충전", "일 없음")}
        print(f"[테스트] {label}, P40 {args.p40}대 {args.time:.0f}초 x {args.seeds}회: 평균 {avg}, 가장 오래 멈춤 {max(r[2] for r in out)}, "
              f"P40 {use}, 문제 {len(bad)} {bad[:3]} | {'실패' if bad else '통과'}", flush=True)
        failed += bool(bad)
    sys.exit(failed > 0)
