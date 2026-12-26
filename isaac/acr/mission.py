"""토트의 흐름을 관리하고 로봇에게 일을 나눠 준다.

들어오기: 인바운드 -> [P40] -> 랙 맨 아래 단 -> [RS6] -> 위 단
나가기:   위 단 -> [RS6] -> 맨 아래 단 -> [P40] -> PPS -> 아웃바운드, 또는 다시 랙으로

RS6 는 통로 하나를 맡아 위아래로 옮기고, P40 은 맨 아래 단과 작업 구역 사이만 다닌다.
통로 서쪽 두 칸(교환 구역)은 한 번에 한 로봇만 들어간다.
"""
import math
import random
from collections import deque
from dataclasses import dataclass

from .battery import URGENT, Battery
from .charger import find_chargers, find_free
from .duty import Duty
from .fork import Fork
from .grid import DOCK_ENTRY, LANES, RS6_ROAD_X, RS6_STOP_X
from .lifter import RAISE, Lifter
from .station import find_stations
from .totes import TOTES, add_tote, read_slots
from .traffic import Traffic

PATIENCE = 60.0       # P40 이 이만큼 기다리면 다른 P40 이 그 길을 새로 잡지 않는다 (초)
DOCK_CLEAR = 0.9       # P40 이 도크에서 이만큼 떠나야 다음 토트를 들인다 (m)
SWAP_BAYS = 2          # 교환 구역의 칸 수
RS6_CLEAR_X = 4.2      # RS6 가 이보다 동쪽이면 교환 구역을 완전히 비운 것
# RS6 가 옆 통로로 넘어가는 길. 통로 동쪽 끝에 선 RS6 와 충전 중인 RS6 양쪽에서 라이다 정지 거리(0.6)보다 멀다
EAST_X = RS6_ROAD_X
RS6_GAP, RS6_AHEAD = 2.1, 0.65     # 길 예약 간격: 두 대가 제자리에서 돌아도 닿지 않게 (회전 반경 1.03), 라이다 정지 거리 0.6
AISLE_X = RS6_STOP_X   # RS6 가 통로에 들어가 멈추는 위치
TRAVEL_LIFT = 0.8      # RS6 가 멀리 움직일 때 포크 높이 상한 (m)


@dataclass
class Job:
    tote: str
    src: object        # Slot 또는 Station
    dst: object
    then: object       # 끝나면 부를 함수


class Mission:
    # 맵에 따라 달라지는 위치. 도면 맵은 acr/site_mission.py 에서 바꾼다
    CLEAR_X, ROAD_X, STOP_X = RS6_CLEAR_X, EAST_X, AISLE_X

    def __init__(self, env, robots, cfg):
        self.env, self.cfg, self.flow = env, cfg, cfg["flow"]
        self.slots = read_slots(env.stage, cfg["totes"])
        self.aisles = list(env.stage.GetPrimAtPath("/World/Zone").GetAttribute("acr:aisles").Get())
        self.stations = find_stations(env)
        self.chargers = find_chargers(env)
        self.robots = robots
        self.tools = {n: (Fork if r.cfg["tool"] == "fork" else Lifter)(env, r.root) for n, r in robots.items()}
        for n, r in robots.items():
            if r.estimated:
                self.tools[n].pose2d = r.pose2d
        self.initial = {str(p.GetPath()): p.GetAttribute("acr:slot").Get()
                        for p in env.stage.GetPrimAtPath(TOTES).GetChildren()}
        self.created, self.hidden = [], []
        self.start()

    # --- 처음 상태
    def start(self):
        self.rng = random.Random(self.cfg["totes"]["seed"])
        self.where = {}                 # 슬롯 번호 -> 토트 경로, 또는 "예약"
        for tote, slot in self.initial.items():
            self.where[slot] = tote
        self.busy = set()               # 작업 중인 토트
        self.p40_jobs = deque()
        self.duty = Duty(self.aisles)   # RS6 가 맡은 통로와 통로마다 쌓인 일
        self.zone = dict.fromkeys(range(len(self.aisles)))      # 교환 구역 -> 쓰는 로봇
        self.waiting = {k: [] for k in self.zone}               # 교환 구역 -> 기다리는 순서
        self.served = set()             # RS6 가 일하는 통로
        self.traffic = Traffic()
        self.road = Traffic(RS6_GAP, RS6_AHEAD)     # RS6 가 옆 통로로 넘어가는 동쪽 길
        self.inside = {}                # P40 -> 들어가 있는 통로
        self.blocked = {}               # 기다리는 P40 -> 길을 막고 있는 P40 들
        self.queue = {}                 # 기다리는 P40 -> (기다리기 시작한 시각, 가려는 길들, 가려는 통로)
        self.home = {}                  # P40 -> 대기 자리
        self.state = {}                 # 로봇 -> 지금 하는 일
        self.spent = {}                 # 로봇 -> {하는 일: 쓴 시간(초)}
        self.battery = {}               # 로봇 -> 배터리. 충전 기능을 끄면 비어 있다
        self.count = dict(inbound=0, stored=0, orders=0, picked=0, shipped=0, returned=0, emptied=0)
        for c in self.chargers:
            c.user = None
        self.timers = []
        self.t = self.next_inbound = 0.0
        for n, r in self.robots.items():
            self.state[n], self.spent[n] = "일 없음", {}
            if self.cfg["battery"]["enabled"]:
                self.battery[n] = Battery({**self.cfg["battery"], **r.battery})
            y = self.env.pose(r.base).ExtractTranslation()[1]
            if r.cfg["tool"] == "fork":
                k = min(self.zone, key=lambda i: abs(self.aisles[i] - y))
                self.duty.take(n, k)
                self.served = set(self.zone)     # 주인 없는 통로도 다른 RS6 가 맡는다
                r.run(self.rs6_loop(r, self.tools[n], k))
            else:
                self.home[n] = r.pose2d()[:2]
                self.traffic.shrink(n, [self.home[n]])
                r.run(self.p40_loop(r, self.tools[n]))

    def reset(self):
        """Stop 을 눌렀을 때: 토트와 임무를 처음으로 되돌린다"""
        for n in self.tools:
            self.tools[n].home()
        for path in self.created:
            self.env.stage.RemovePrim(path)
        for path in self.hidden:
            prim = self.env.stage.GetPrimAtPath(path)
            if prim:
                prim.SetActive(True)
        self.created, self.hidden = [], []
        for s in self.stations:
            s.reset()
        self.start()

    def log(self, text):
        print(f"[임무 {self.t:6.1f}s] {text}", flush=True)

    def carrying(self, name):
        """토트를 들고 있는지. 들고 있으면 최고 속도를 vload 로 낮춘다"""
        return getattr(self.tools[name], "tote", None) is not None

    @staticmethod
    def label(x):
        return getattr(x, "id", None) or getattr(x, "name", None) or str(x).split("/")[-1]

    # --- 매 프레임
    def step(self, dt):
        self.t += dt
        for n, s in self.state.items():
            self.spent[n][s] = self.spent[n].get(s, 0.0) + dt
            if n in self.battery:
                self.battery[n].step(dt, s)
        for n, tool in self.tools.items():
            self.robots[n].loaded = self.carrying(n)
            if self.robots[n].error:
                tool.hold()
            tool.step(dt)
        for s in self.stations:
            event = s.step()
            if event == "dock":
                self.log(f"{s.name}: {self.label(s.tote)} 도착")
            elif event == "end":
                self.ship(s)
        for item in [i for i in self.timers if i[0] <= self.t]:
            self.timers.remove(item)
            item[1]()
        self.plan()

    # --- 자리
    def aisle_of(self, slot):
        return min(self.zone, key=lambda i: abs(self.aisles[i] - slot.pos[1]))

    def load(self, k):
        """통로가 얼마나 바쁜지: 교환 구역 맨 아래 단에 있거나 올 예정인 토트 수"""
        return sum(1 for i in self.where if self.slots[i].level == 1 and self.aisle_of(self.slots[i]) == k)

    def free_slot(self, k, near=None):
        """통로 k 의 빈자리. near 가 없으면 맨 아래 단, 있으면 near 에서 가장 가까운 위 단"""
        found = [s for s in self.slots.values()
                 if s.id not in self.where and self.aisle_of(s) == k
                 and (s.level > 1 if near else self.is_swap(s))]
        return min(found, default=None,
                   key=lambda s: (abs(s.pos[0] - near.pos[0]) + s.level * 0.5) if near else s.id)

    def is_swap(self, slot):
        """P40 과 RS6 가 토트를 주고받는 자리인지"""
        return slot.level == 1 and slot.bay <= SWAP_BAYS

    def can_order(self, slot):
        """RS6 가 꺼내 올 수 있는 자리인지"""
        return slot.level > 1 and self.aisle_of(slot) in self.served

    def take_in(self, tote, station, then):
        """작업 구역의 토트를 랙 위 단까지 넣는 일을 만든다. 한가한 통로부터 보고, 자리가 없으면 False"""
        for k in sorted(self.served, key=self.load):
            low = self.free_slot(k)
            high = low and self.free_slot(k, near=low)
            if high:
                break
        else:
            return False
        self.where[low.id] = self.where[high.id] = "예약"
        self.p40_jobs.append(Job(tote, station, low, lambda: self.duty.jobs[k].append(Job(tote, low, high, then))))
        self.busy.add(tote)
        return True

    # --- 계획: 들어오기, 주문, PPS
    def plan(self):
        f = self.flow
        for s in self.stations:
            if s.kind == "inbound":
                if s.free and self.clear(s) and self.t >= self.next_inbound and self.count["inbound"] < f["inbound_max"]:
                    self.arrive(s)
                elif s.tote and not s.moving and s.tote not in self.busy:
                    self.take_in(s.tote, s, lambda: self.add("stored"))
        # 주문: PPS 로 오는 중인 토트가 PPS 수보다 적으면 다음 것을 꺼낸다
        pps = [s for s in self.stations if s.kind == "pps"]
        active = self.count["orders"] - self.count["picked"]
        if self.count["orders"] < f["orders_max"] and active < len(pps) + f["orders_ahead"] and self.t >= f["orders_after"]:
            self.order()

    def clear(self, station):
        """새 토트를 들여도 되는지. P40 이 토트를 들고 아직 서 있으면 새 토트가 P40 을 밀어낸다"""
        return all(math.dist(self.robots[n].pose2d()[:2], station.dock[:2]) > DOCK_CLEAR for n in self.home)

    def add(self, key):
        self.count[key] += 1

    def arrive(self, s):
        self.add("inbound")
        self.next_inbound = self.t + self.flow["inbound_every"]
        path = add_tote(self.env.stage, f"N{self.count['inbound']:04d}", s.belt_end,
                        self.rng.uniform(*self.cfg["totes"]["mass"]), yaw=90.0)
        self.created.append(path)
        self.log(f"{s.name}: 새 토트 {self.label(path)} 입고")
        s.bring(path)

    def order(self, want=None):
        """토트 하나를 주문한다. want 는 토트 번호. 받았으면 True"""
        ready = [(self.slots[i], t) for i, t in self.where.items()
                 if t != "예약" and t not in self.busy and self.can_order(self.slots[i]) and want in (None, self.label(t))]
        if not ready:
            return False
        slot, tote = self.rng.choice(ready)
        low = min((s for s in self.slots.values() if self.is_swap(s)
                   and s.id not in self.where and self.aisle_of(s) == self.aisle_of(slot)),
                  key=lambda s: abs(s.pos[0] - slot.pos[0]), default=None)
        if low is None:
            return False
        self.where[low.id] = "예약"
        self.busy.add(tote)
        self.add("orders")
        self.log(f"주문 {self.count['orders']}: {self.label(tote)} ({slot.id})")
        self.duty.jobs[self.aisle_of(slot)].append(
            Job(tote, slot, low, lambda: self.p40_jobs.append(Job(tote, low, "pps", lambda: self.work(tote)))))
        return True

    def work(self, tote):
        """PPS 작업이 끝나면 토트를 내보내거나 랙으로 돌려보낸다"""
        s = next(s for s in self.stations if s.tote == tote)
        self.add("picked")
        out = self.rng.random() >= self.flow["return_ratio"]
        self.log(f"{s.name}: {self.label(tote)} 작업 시작")

        def done():
            if out:
                self.log(f"{s.name}: {self.label(tote)} 작업 완료, 아웃바운드로 출고")
                s.send()
            elif self.take_in(tote, s, lambda: self.add("returned")):
                self.log(f"{s.name}: {self.label(tote)} 작업 완료, 랙으로 복귀")
            else:
                self.timers.append((self.t + 2.0, done))     # 자리가 날 때까지 기다린다
        self.timers.append((self.t + self.flow["work_sec"], done))

    def ship(self, s):
        self.log(f"{s.name}: {self.label(s.tote)} {'공토트 배출' if s.kind == 'empty' else '출고'} 완료")
        self.env.stage.GetPrimAtPath(s.tote).SetActive(False)
        self.hidden.append(s.tote)
        self.busy.discard(s.tote)
        s.tote = None
        self.add("emptied" if s.kind == "empty" else "shipped")

    # --- 자리 비우기와 채우기
    def leave(self, tote, place):
        if hasattr(place, "id"):
            self.where.pop(place.id)
        else:
            place.tote = None

    def settle(self, tote, place):
        if hasattr(place, "id"):
            self.where[place.id] = tote
            if place.level > 1:
                self.busy.discard(tote)
        else:
            place.tote, place.reserved = tote, False

    # --- 교환 구역
    def enter(self, bot, k):
        """RS6 가 교환 구역에 들어간다. 기다리는 P40 보다 먼저 들어간다"""
        if self.zone[k] != bot.name and bot.name not in self.waiting[k]:
            self.waiting[k].insert(0, bot.name)
        while not self.my_turn(bot, k):
            yield
        self.take_zone(bot, k)

    def my_turn(self, bot, k):
        """줄을 서고, 구역이 비었고 들어가도 되면 True. 이미 쓰고 있으면 줄과 상관없이 True.
        P40 은 RS6 가 기다리지 않으면 순서와 상관없이 길이 나는 대로 들어간다. 길이 막힌 P40 이 빈 구역을 잡아 두지 않게 한다"""
        if self.zone[k] == bot.name:
            return True
        line = self.waiting[k]
        if bot.name not in line:
            line.append(bot.name)
        return self.zone[k] is None and (line[0] == bot.name or bot.name in self.home and line[0] in self.home)

    def take_zone(self, bot, k):
        if bot.name in self.waiting[k]:
            self.waiting[k].remove(bot.name)
        self.zone[k] = bot.name

    def exit(self, bot, k):
        if self.zone[k] == bot.name:
            self.zone[k] = None

    # --- 충전
    def book_charger(self, bot, kind, reason):
        """쓸 수 있는 충전소를 잡아 돌려준다. 없으면 None"""
        c = find_free(self.chargers, kind, reason, self.cfg["battery"]["idle_max"], bot.pose2d()[:2])
        if c:
            c.user, c.reason = bot.name, reason
            self.log(f"{bot.name}: {reason} {c.name} 로 ({self.battery[bot.name].level:.0f}%)")
        return c

    def can_work(self, bot, kind):
        """새 일을 받아도 되는지. 충전소가 모두 찼으면 조금 더 일한다"""
        battery = self.battery.get(bot.name)
        free = find_free(self.chargers, kind, URGENT, 0, bot.pose2d()[:2]) is not None
        return battery is None or battery.can_work(free)

    def fill(self, bot, c):
        """충전소에 선 채로 충전이 끝날 때까지 기다린다"""
        battery, t0 = self.battery[bot.name], self.t
        self.state[bot.name] = "충전"
        while not battery.done(c.reason, self.t - t0):
            yield
        self.state[bot.name] = "이동"
        self.log(f"{bot.name}: 충전 끝 ({battery.level:.0f}%, {self.t - t0:.0f}초)")

    # --- P40
    def p40_loop(self, bot, lift):
        battery = self.battery.get(bot.name)
        while True:
            job = self.next_p40() if self.can_work(bot, "p40") else None
            if job is None:
                reason = battery and battery.need(idle=True)
                charger = reason and self.book_charger(bot, "p40", reason)
                if charger:
                    yield from self.p40_charge(bot, charger)
                    continue
                if math.dist(bot.pose2d()[:2], self.home[bot.name]) > 0.3:      # 할 일이 없으면 대기 자리로
                    yield from self.p40_trip(bot, self.home[bot.name])
                self.state[bot.name] = "일 없음"
                yield
                continue
            self.log(f"{bot.name}: {self.label(job.tote)} {self.label(job.src)} -> {self.label(job.dst)}")
            if not (yield from self.p40_visit(bot, lift, job.src, job.tote, True)):
                self.give_back(bot, job)
                continue
            self.leave(job.tote, job.src)
            yield from self.p40_visit(bot, lift, job.dst, job.tote, False)
            self.settle(job.tote, job.dst)
            job.then()

    def give_back(self, bot, job):
        """토트를 들기 전에 충전하러 가야 하면 일을 대기열 맨 앞에 돌려준다"""
        self.log(f"{bot.name}: {self.label(job.tote)} 일을 돌려줌 ({self.battery[bot.name].level:.0f}%)")
        if getattr(job.dst, "kind", "") == "pps":
            job.dst.reserved, job.dst = False, "pps"
        self.p40_jobs.appendleft(job)

    def p40_charge(self, bot, c):
        """잡아 둔 충전소 c 로 가서 충전하고, 충전소 앞까지 나온다"""
        south = -math.pi / 2
        yield from self.p40_trip(bot, c.front)
        yield from bot.face(south)
        yield from bot.line(*c.dock, south, 0.3, safe=False)
        self.traffic.shrink(bot.name, [c.dock])
        yield from self.fill(bot, c)
        # 충전하는 동안 앞길을 비워 두었으므로 나올 때 다시 예약한다
        while not self.traffic.reserve(bot.name, [c.dock, c.front]):
            self.state[bot.name] = "길 기다림"
            yield
        self.state[bot.name] = "이동"
        yield from bot.line(*c.front, south, 0.3)
        self.traffic.shrink(bot.name, [c.front])
        c.user = None

    def next_p40(self):
        """맨 앞부터 보되, PPS 로 갈 일은 빈 PPS 가 있을 때만 시작한다"""
        for job in self.p40_jobs:
            if job.dst == "pps":
                free = next((s for s in self.stations if s.kind == "pps" and s.free), None)
                if free is None:
                    continue
                free.reserved, job.dst = True, free
            self.p40_jobs.remove(job)
            return job
        return None

    def p40_trip(self, bot, goal, k=None):
        """길을 예약하고 goal 까지 간다. k 는 goal 이 있는 통로 (통로 밖이면 None)"""
        while True:
            if k is None or self.my_turn(bot, k):
                path = self.book(bot, goal, k)
                if path:
                    break
                self.state[bot.name] = "길 기다림"
            else:
                self.queue.setdefault(bot.name, (self.t, [], k))
                self.blocked.pop(bot.name, None)     # 길이 아니라 통로 차례를 기다리는 중
                self.state[bot.name] = "통로 기다림"
            home = self.home[bot.name]
            if self.in_the_way(bot) and math.dist(bot.pose2d()[:2], home) > 0.3:
                path = self.book(bot, home, None, yielding=True)
                if path:
                    self.log(f"{bot.name}: 길을 비켜 대기 자리로")
                    yield from self.p40_drive(bot, path, None)
            yield
        if k is not None:
            self.take_zone(bot, k)
        yield from self.p40_drive(bot, path, k)

    def book(self, bot, goal, k, yielding=False):
        """goal 까지 길을 예약하고 돌려준다. 두 길이 모두 막혀 있으면 누가 막는지 적어 두고 None"""
        x, y, _ = bot.pose2d()
        old = self.inside.get(bot.name)
        if k is not None and k == old:           # 같은 통로 안에서는 바로 간다
            paths = [[(x, y), goal]]
        else:                                    # 지금 있는 쪽의 길을 먼저 본다
            lanes = LANES if old is None else LANES[::-1]
            paths = [[(x, y), (lane, y), (lane, goal[1]), goal] for lane in lanes]
        blockers = set()
        for path in paths:
            if (yielding or not self.must_yield(bot, path, k)) and self.traffic.reserve(bot.name, path):
                self.blocked.pop(bot.name, None)
                self.queue.pop(bot.name, None)
                return path
            blockers.update(self.traffic.blockers(bot.name, path))
        if not yielding:
            self.queue[bot.name] = (self.queue.get(bot.name, (self.t,))[0], paths, k)
        self.blocked[bot.name] = blockers
        return None

    def rank(self, name):
        """기다리는 P40 의 순서. 큰 쪽이 먼저: RS6 가 기다리는 통로에서 나갈 P40, 그다음 오래 기다린 P40"""
        inside = self.inside.get(name)
        rs6 = inside is not None and any(n not in self.home for n in self.waiting[inside])
        return rs6, self.t - self.queue[name][0] if name in self.queue else 0.0

    def must_yield(self, bot, path, k):
        """나보다 먼저 가야 할 P40 의 길을 막게 되면 True. 이미 그 길을 막고 서 있으면 비키는 편이 나으므로 False"""
        mine = self.rank(bot.name)
        for n, (_, paths, aisle) in self.queue.items():
            theirs = self.rank(n)
            if n == bot.name or theirs <= mine or not (theirs[0] or theirs[1] > PATIENCE):
                continue
            if bot.name in self.blocked.get(n, ()):
                continue
            if k is not None and k == aisle or all(self.traffic.overlap(path, p) for p in paths):
                return True
        return False

    def in_the_way(self, bot):
        """기다리는 동안 다른 로봇의 길이나 통로를 막고 있는지"""
        k = self.inside.get(bot.name)
        return (any(bot.name in names for n, names in self.blocked.items() if n != bot.name)
                or k is not None and any(n != bot.name for n in self.waiting[k]))

    def p40_drive(self, bot, path, k):
        """예약한 길을 따라가며 지나온 길을 놓는다"""
        old, self.inside[bot.name] = self.inside.get(bot.name), k
        self.state[bot.name] = "이동"
        for i in range(1, len(path)):
            for _ in bot.go(*path[i]):
                self.traffic.shrink(bot.name, [bot.pose2d()[:2]] + path[i:])
                yield
            if i == 1 and old is not None and old != k:
                self.exit(bot, old)              # 통로에서 완전히 나왔다
        self.traffic.shrink(bot.name, [path[-1]])

    def p40_visit(self, bot, lift, place, tote, take):
        """토트 밑으로 들어가 들거나 내린 뒤 후진해 나온다. 다음 길을 받을 때까지 그 앞에서 기다린다.
        들기 전에 충전하러 가야 하면 들지 않고 False"""
        if hasattr(place, "id"):
            (x, y, z), k = place.pos, self.aisle_of(place)
            out = (x, self.aisles[k])
            yaw = math.copysign(math.pi / 2, y - out[1])
        else:
            (x, y, z), k = place.dock, None
            out, yaw = (x + DOCK_ENTRY, y), math.pi
        yield from self.p40_trip(bot, out, k)
        if take and not self.can_work(bot, "p40"):
            return False
        self.state[bot.name] = "싣고 내리기"
        yield from bot.face(yaw)
        yield from bot.line(x, y, yaw, 0.4, safe=False)
        if take:
            yield from lift.raise_to(z + RAISE)
            lift.check(tote)
        else:
            yield from lift.raise_to(0.0)
        yield from bot.line(*out, yaw, 0.4, safe=False)
        return True

    # --- RS6
    def rs6_loop(self, bot, fork, k):
        home = bot.pose2d()
        yaw = 0.0 if math.cos(home[2]) > 0 else math.pi     # 통로에서는 돌 수 없어 방향을 유지한다
        axis = self.env.pose(bot.root + "/fork_rotate") * self.env.pose(bot.base).GetInverse()
        self.fork_x = axis.ExtractTranslation()[0]
        while True:
            queue = self.duty.jobs[k]
            to = None if queue else self.duty.pick(bot.name, bot.pose2d()[1])
            battery = self.battery.get(bot.name)
            if battery:
                kind = battery.need(idle=not queue and to is None)
                charger = kind and self.book_charger(bot, "rs6", kind)
                if charger:
                    self.state[bot.name] = "이동"
                    yield from self.rs6_clear(bot, fork, k, yaw)
                    yield from self.rs6_charge(bot, fork, yaw, charger, k)
                    while (k := self.duty.pick(bot.name, bot.pose2d()[1])) is None:
                        yield                            # 맡을 통로가 날 때까지 충전소에 있는다
                    self.log(f"{bot.name}: 충전소에서 {k + 1}번 통로로")
                    self.duty.take(bot.name, k)
                    yield from self.rs6_move(bot, fork, k, yaw)
                    continue
                if not self.can_work(bot, "rs6"):           # 충전소가 날 때까지 일을 받지 않는다
                    yield from self.rs6_rest(bot, fork, k, yaw)
                    self.state[bot.name] = "일 없음"
                    yield
                    continue
            if not queue:
                if to is not None:
                    self.log(f"{bot.name}: {k + 1}번 통로에서 {to + 1}번 통로로")
                    self.duty.take(bot.name, to)
                    self.state[bot.name] = "이동"
                    yield from self.rs6_clear(bot, fork, k, yaw)
                    yield from self.rs6_move(bot, fork, to, yaw, k)
                    k = to
                    continue
                yield from self.rs6_rest(bot, fork, k, yaw)
                self.state[bot.name] = "일 없음"
                yield
                continue
            self.state[bot.name] = "일하는 중"
            job = queue.popleft()
            self.log(f"{bot.name}: {self.label(job.tote)} {self.label(job.src)} -> {self.label(job.dst)}")
            yield from self.rs6_job(bot, fork, k, yaw, job)
            if self.waiting[k]:
                yield from self.rs6_clear(bot, fork, k, yaw)

    def rs6_job(self, bot, fork, k, yaw, job):
        yield from self.rs6_goto(bot, fork, k, yaw, job.src.pos, job.tote)
        yield from fork.take(job.tote)
        self.leave(job.tote, job.src)
        yield from self.rs6_goto(bot, fork, k, yaw, job.dst.pos)
        yield from fork.put(job.dst.pos)
        self.settle(job.tote, job.dst)
        job.then()

    def rs6_goto(self, bot, fork, k, yaw, pos, tote=None):
        """pos 앞에 서서 포크 높이를 맞춘 뒤 한 번 더 맞춘다. 집을 토트가 있으면 카메라로 본 토트에, 없으면 pos 에"""
        bx = pos[0] - self.fork_x * math.cos(yaw)
        if min(bx, bot.pose2d()[0]) < self.CLEAR_X:
            yield from self.enter(bot, k)
        if abs(bx - bot.pose2d()[0]) > 1.0 and fork.cmd["lift"] > TRAVEL_LIFT:
            yield from fork.move(lift=TRAVEL_LIFT)           # 멀리 갈 때는 무게중심을 낮춘다
        yield from bot.line(bx, self.aisles[k], yaw, tol=0.003)
        yield from fork.ready(pos)
        # 높이 올릴수록 차체의 작은 기울기로 포크가 치우친다 (2.2 m 에서 7~11 mm)
        for _ in range(4):                               # 맞추러 가는 동안 QR 을 읽으면 추정 위치가 바뀌므로, 맞을 때까지 다시 잰다
            miss = (fork.see(tote) if tote else fork.local(pos))[0] - fork.tip()
            if abs(miss) <= 0.003:
                break
            yield from bot.line(bot.pose2d()[0] + miss * math.cos(yaw), self.aisles[k], yaw, tol=0.002)
        if bx >= self.CLEAR_X:
            self.exit(bot, k)

    def rs6_clear(self, bot, fork, k, yaw):
        """교환 구역을 비워 준다"""
        if self.zone[k] == bot.name:
            yield from bot.line(self.CLEAR_X + 0.1, self.aisles[k], yaw)
            self.exit(bot, k)

    def rs6_rest(self, bot, fork, k, yaw):
        """일이 없을 때 남을 막지 않는 곳에서 쉰다"""
        yield from self.rs6_clear(bot, fork, k, yaw)

    def rs6_move(self, bot, fork, k, yaw, old=None):
        """통로 k 로 옮겨 간다: 동쪽 길로 나와서 옆으로 간 뒤 다시 통로로 들어간다. old 는 지금 있는 통로"""
        y = self.aisles[k]
        charger = next((c for c in self.chargers if c.user == bot.name), None)
        yield from self.rs6_road(bot, fork, y, self.STOP_X, yaw, old, charger)
        self.road.leave(bot.name)

    def rs6_road(self, bot, fork, y, x_end, yaw, old, charger=None):
        """동쪽 길로 나와 y 줄로 옮긴 뒤 x_end 까지 간다. 길을 예약하고, 나온 통로나 충전소는 내놓는다"""
        if fork.cmd["lift"] > TRAVEL_LIFT:
            yield from fork.move(lift=TRAVEL_LIFT)
        x, y0, _ = bot.pose2d()
        path = [(x, y0), (self.ROAD_X, y0), (self.ROAD_X, y), (x_end, y)]
        self.road.shrink(bot.name, path[:1])
        while not self.road.reserve(bot.name, path):
            yield

        def aside():
            yield from bot.go(self.ROAD_X, y)
            yield from bot.face(yaw)
        # 통로에서는 방향을 유지한 채 앞뒤로만 움직인다
        for i, leg in enumerate((bot.line(self.ROAD_X, y0, yaw), aside(), bot.line(x_end, y, yaw)), 1):
            for _ in leg:
                self.road.shrink(bot.name, [bot.pose2d()[:2]] + path[i:])
                yield
            if i == 1:                                   # 완전히 나온 뒤에 내놓는다
                if old is not None:
                    self.duty.leave(bot.name, old)
                if charger:
                    charger.user = None

    def rs6_charge(self, bot, fork, yaw, c, old=None):
        """잡아 둔 충전소 c 로 가서 충전한다. old 는 지금 있는 통로. 나올 때는 rs6_move 를 쓴다"""
        yield from self.rs6_road(bot, fork, c.dock[1], c.front[0], yaw, old)
        yield from bot.line(*c.dock, yaw, 0.3, safe=False)
        self.road.leave(bot.name)
        yield from self.fill(bot, c)
