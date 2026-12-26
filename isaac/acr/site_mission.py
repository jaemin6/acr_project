"""도면 맵의 임무: P40 은 경로 계획기로 길을 점유하며 다니고, RS6 는 두 줄로 놓인 토트를 다룬다.

- 빈 P40 은 랙 밑으로 다닌다. 토트를 들면 통로로 나와 작업대로 간다.
- 통로 서쪽(교환 구역)은 한 번에 한 로봇만 쓰고, RS6 가 먼저다. P40 은 토트를 들고 통로를 지날 때만 구역을 쓴다.
- PPS 에서는 P40 이 토트를 든 채로 서 있고, 작업이 끝나면 바로 출고 레일이나 랙으로 가져간다.
"""
import math

from .mission import TRAVEL_LIFT, Job, Mission
from .planner import Planner
from .lifter import RAISE
from .site import (LOW_ROW, AISLE_W, P40_CHARGERS, p40_home, POSTS_X, RS6_CLEAR_X, RS6_EDGE_X, RS6_MIN_X, RS6_ROAD_X, RS6_STOP_X,
                   WEST_X, in_aisle, roads, under_rack)

RETRY = 0.5           # 길을 받지 못했을 때 다시 묻는 간격 (초)
SEND_TOL = 0.8        # 명령받은 위치가 QR 에서 이보다 멀면 갈 수 없는 곳으로 본다 (m)
AISLE_TRIP = 45.0     # 통로를 쓰는 길은 이 시간 안에 도착할 수 있을 때만 잡는다. 막힌 채로 통로를 잡아 두지 않게 (초)
FRONT, OTHER = 0, 1   # 앞 토트를 잠깐 싣는 로봇 선반, 들고 있던 토트를 잠깐 싣는 선반


class SiteMission(Mission):
    CLEAR_X, ROAD_X, STOP_X = RS6_CLEAR_X, RS6_ROAD_X, RS6_STOP_X
    cells = {}            # 작업대 이름 -> 프랑카 암 (acr/arm_cell.py)

    def __init__(self, env, robots, cfg):
        from .arm_cell import make_cells
        from .items import Contents
        self.contents = Contents(env)
        self.cells = make_cells(env, cfg, self.log, self.contents)
        super().__init__(env, robots, cfg)

    def step(self, dt):
        super().step(dt)
        for cell in self.cells.values():
            cell.step(dt)

    def start(self):
        points, lines = roads(len(self.aisles))
        # 4 m 를 갈 때의 평균 속도. 짧은 길에서는 가속하느라 최고 속도를 다 쓰지 못한다
        c = next(r.cfg for r in self.robots.values() if r.cfg["tool"] == "lifter")
        self.planner = Planner(points, lines, 4 / (4 / c["vmax"] + c["vmax"] / c["acc"]))
        self.wants = {}                                      # P40 -> 가려는 QR
        self.loaded, self.sent = {}, {}                      # sent: 밖에서 보내라고 한 P40 -> QR
        self.freed, self.since, self.tried = {}, {}, {}     # 통로가 빈 시각, P40 이 기다리기 시작한 시각, 마지막으로 길을 물은 시각
        self.shelf = {}                                  # RS6 -> 로봇 선반에 잠깐 실은 토트
        self.contents.reset()
        for cell in self.cells.values():
            cell.reset()
        super().start()
        low = AISLE_W / 2 + LOW_ROW
        docks = {self.node(s.dock) for s in self.stations} | {p for c in P40_CHARGERS for p in c}
        self.planner.keep_out = docks | {p for p in points if self.in_aisle(p) or p[0] < POSTS_X[1] and p[0] > POSTS_X[0]
                                         and any(abs(abs(p[1] - y) - low) < 0.01 for y in self.aisles)}
        spots = p40_home(len(self.aisles))
        for n in self.home:
            self.planner.add(n, self.node(self.home[n]))
            self.set_loaded(n, False)
            self.home[n] = min(spots, key=lambda p: math.dist(p, self.home[n]))     # 가까운 대기 자리를 하나씩
            spots.remove(self.home[n])

    def in_aisle(self, p):
        return in_aisle(p, len(self.aisles))

    def node(self, p):
        """p 에 가장 가까운 QR"""
        return min(self.planner.near, key=lambda q: math.dist(q, p[:2]))

    def load(self, k):
        """통로가 얼마나 바쁜지: 주고받는 자리의 토트, 통로를 쓰거나 기다리는 로봇, RS6 에게 쌓인 일"""
        return super().load(k) + len(self.waiting[k]) + (self.zone[k] is not None) + len(self.duty.jobs[k])

    def carrying(self, name):
        return name in self.shelf or super().carrying(name)

    # --- 자리: 앞줄(D1)과 안쪽 줄(D2)
    def pair(self, slot, depth):
        """같은 칸의 앞줄이나 안쪽 줄 자리 번호"""
        return f"{slot.id[:-1]}{depth}"

    def blocker(self, slot):
        """안쪽 자리 앞을 막고 있는 토트. 없으면 None"""
        tote = self.where.get(self.pair(slot, 1)) if slot.level > 1 and slot.depth == 2 else None
        return None if tote == "예약" else tote

    def is_swap(self, slot):
        return slot.level == 1 and slot.bay == 1 and slot.pos[0] > RS6_MIN_X

    def can_order(self, slot):
        return super().can_order(slot) and slot.pos[0] > RS6_MIN_X

    def free_slot(self, k, near=None):
        """위 단은 안쪽 줄부터 채운다. 앞줄은 안쪽이 차 있을 때만 쓴다"""
        def ok(s):
            if s.id in self.where or self.aisle_of(s) != k or s.pos[0] < RS6_MIN_X:
                return False
            if not near:
                return self.is_swap(s)
            return s.level > 1 and (self.pair(s, 1) not in self.where if s.depth == 2 else self.pair(s, 2) in self.where)
        return min((s for s in self.slots.values() if ok(s)), default=None,
                   key=lambda s: (abs(s.pos[0] - near.pos[0]) + s.level * 0.5, s.id) if near else s.id)

    def rs6_goto(self, bot, fork, k, yaw, pos, tote=None):
        """동쪽 끝 칸에서 일할 때는 옆 통로로 넘어가는 길도 예약한다"""
        x, bx, y = bot.pose2d()[0], pos[0] - self.fork_x * math.cos(yaw), self.aisles[k]
        if max(x, bx) > RS6_EDGE_X:
            while not self.road.reserve(bot.name, [(x, y), (bx, y)]):
                yield
        yield from super().rs6_goto(bot, fork, k, yaw, pos, tote)
        if bx > RS6_EDGE_X:
            self.road.shrink(bot.name, [(bx, y)])
        else:
            self.road.leave(bot.name)

    def rs6_rest(self, bot, fork, k, yaw):
        """동쪽 끝 칸이나 동쪽 랙에서 일을 마쳤으면, 옆 통로로 넘어가는 길을 막지 않게 통로 안쪽으로 물러난다"""
        yield from super().rs6_rest(bot, fork, k, yaw)
        x, y = bot.pose2d()[0], self.aisles[k]
        if bot.name in self.road.held and abs(x - self.ROAD_X) < self.ROAD_X - RS6_EDGE_X:
            if fork.cmd["lift"] > TRAVEL_LIFT:
                yield from fork.move(lift=TRAVEL_LIFT)
            while not self.road.reserve(bot.name, [(x, y), (self.STOP_X, y)]):
                yield
            yield from bot.line(self.STOP_X, y, yaw)
            self.road.leave(bot.name)

    # --- RS6: 안쪽 토트를 꺼내거나 넣을 때 앞 토트를 로봇 선반에 잠깐 싣는다
    def rs6_job(self, bot, fork, k, yaw, job):
        front = self.blocker(job.src)
        yield from self.rs6_goto(bot, fork, k, yaw, job.src.pos, front or job.tote)
        if front:
            yield from self.stash(fork, front, FRONT)
            self.shelf[bot.name] = front
            self.log(f"{bot.name}: 앞 토트 {self.label(front)} 를 로봇 선반에 실음 ({job.src.id} 를 꺼내려고)")
        yield from fork.take(job.tote)
        self.leave(job.tote, job.src)
        yield from self.rs6_goto(bot, fork, k, yaw, job.dst.pos)
        other = self.blocker(job.dst)
        if other:                                        # 먼저 온 앞줄 토트가 있으면 비켰다가 다시 놓는다
            if front:                                    # 선반이 하나 더 필요하지 않게, 싣고 온 것을 다른 단에 둔다
                yield from fork.put(fork.store(2))
            else:
                yield from fork.put(fork.store(OTHER))
            yield from self.stash(fork, other, OTHER if front else FRONT)
            yield from fork.take(job.tote)
        yield from fork.put(job.dst.pos)
        self.settle(job.tote, job.dst)
        if other:
            yield from fork.take(other)
            yield from fork.put(self.slots[self.pair(job.dst, 1)].pos)
        job.then()
        if front:
            back = self.slots[self.pair(job.src, 1)].pos
            yield from self.rs6_goto(bot, fork, k, yaw, back)
            yield from fork.take(front)
            yield from fork.put(back)
            del self.shelf[bot.name]
            self.log(f"{bot.name}: 앞 토트 {self.label(front)} 를 제자리로 ({self.pair(job.src, 1)})")

    def stash(self, fork, tote, shelf):
        yield from fork.take(tote)
        yield from fork.put(fork.store(shelf))

    # --- P40 이동
    def set_loaded(self, name, loaded, aisle=None):
        """지금 지나갈 수 있는 곳을 정한다. aisle 은 써도 되는 통로"""
        n = len(self.aisles)
        self.loaded[name] = loaded

        def rule(p):
            if self.in_aisle(p):
                return aisle is not None and p[0] < POSTS_X[1] and abs(p[1] - self.aisles[aisle]) < AISLE_W / 2
            return not (loaded and under_rack(p, n))
        self.planner.rule[name] = rule

    def p40_trip(self, bot, goal, k=None, rest=False):
        """goal 까지 길을 점유하고 간다. k 는 토트를 들고 지나갈 통로. 기다리는 동안 다른 로봇이 비켜 달라면 비킨다.
        rest 는 쉬러 가는 길: 비킨 자리가 남의 길목이 아니면 거기서 쉰다"""
        name, goal = bot.name, self.node(goal)
        self.wants[name] = goal
        self.planner.idle.add(name)
        ask = self.since[name] = self.t
        while True:
            if self.planner.moving(name):                # 비켜 달라는 부탁을 받았다
                yield from self.p40_follow(bot)
                self.planner.idle.add(name)
                continue
            if self.planner.at(name) == goal or rest and self.planner.at(name) not in self.planner.keep_out:
                break
            turn = k is None or self.my_turn(bot, k)
            if turn and self.t >= ask and self.first(name, k):
                ask, self.tried[name] = self.t + RETRY, self.t
                self.set_loaded(name, self.loaded[name], k)
                if self.planner.request(name, goal, self.t, math.inf if k is None else self.t + AISLE_TRIP):
                    if k is not None:
                        self.take_zone(bot, k)
                    yield from self.p40_follow(bot)
                    break
                self.set_loaded(name, self.loaded[name])
            self.state[name] = "길 기다림" if turn else "통로 기다림"
            yield
        self.planner.idle.discard(name)

    def first(self, name, k):
        """통로가 비면 먼저 기다린 P40 이 먼저 길을 묻는다. 그 로봇이 길을 못 받았을 때만 다음 차례다"""
        return k is None or not any(n in self.home and self.since[n] < self.since[name] and self.tried.get(n, -1.0) < self.freed.get(k, 0.0)
                                    for n in self.waiting[k] if n != name)

    def exit(self, bot, k):
        if self.zone[k] == bot.name:
            self.freed[k] = self.t
        super().exit(bot, k)

    def p40_follow(self, bot):
        """점유한 길을 따라간다. 앞 로봇이 지나간 만큼만 나아가고, 같은 방향으로 이어지면 멈추지 않는다"""
        p, name = self.planner, bot.name
        while p.moving(name):
            s = p.ready(name)
            if s is None:
                self.state[name] = "길 기다림"
                yield
                continue
            if s.a == s.b:
                p.finish(name)
                continue
            self.state[name] = "이동"
            along = math.atan2(s.b[1] - s.a[1], s.b[0] - s.a[0])
            yaw = along + (math.pi if math.cos(bot.pose2d()[2] - along) < 0 else 0.0)      # 앞뒤가 같은 로봇이라 가까운 쪽으로 돈다
            yield from bot.face(yaw)
            ux, uy = math.cos(along), math.sin(along)
            end, line = None, None
            while True:
                # 지금 가도 되는 곧은 구간의 끝을 찾는다. 가는 동안 앞이 열리면 끝을 늘린다
                far, i = None, p.done[name]
                while i < len(p.plan[name]) - 1:
                    q = p.plan[name][i]
                    if q.a != q.b and (abs((q.b[0] - q.a[0]) * uy - (q.b[1] - q.a[1]) * ux) > 1e-6
                                       or (q.b[0] - q.a[0]) * ux + (q.b[1] - q.a[1]) * uy < 0):
                        break
                    if not all(p.done.get(n, math.inf) > j for n, j in q.after):
                        break
                    far, i = q.b, i + 1
                if far is not None and far != end:
                    end, line = far, bot.line(*far, yaw, within=True)
                stop = next(line, "끝") == "끝"
                x, y, _ = bot.pose2d()
                while p.moving(name):                    # 지나온 칸을 놓는다
                    q = p.plan[name][p.done[name]]
                    if (q.b[0] - x) * ux + (q.b[1] - y) * uy > (0.006 if q.b == end else 0.0) or q.b == end and not stop:
                        break
                    if q.a != q.b and abs((q.b[0] - q.a[0]) * uy - (q.b[1] - q.a[1]) * ux) > 1e-6:
                        break
                    last = q.b == end
                    p.finish(name)
                    if last:
                        break
                self.release_zone(bot)
                if stop:
                    break
                yield

    def why(self, name):
        """P40 이 왜 기다리는지. 앞 순서인 로봇을 따라가며 맨 앞까지 적는다 (시험에서 쓴다)"""
        p, out, seen = self.planner, [], set()
        while name in p.plan and name not in seen:
            seen.add(name)
            here = tuple(round(v, 2) for v in self.robots[name].pose2d()[:2])
            text = f"{name}{here} {self.state[name]}"
            if not p.moving(name):
                out.append(text + (self.why_no_road(name) if self.state[name] == "길 기다림" else ""))
                break
            s = p.plan[name][p.done[name]]
            wait = [(n, i) for n, i in s.after if p.done.get(n, math.inf) <= i]
            out.append(text + f" {s.a}->{s.b} 목적지 {p.goal(name)}" + (f", {len(wait)}대 기다림" if wait else ""))
            if not wait:
                break
            n, i = max(wait, key=lambda w: p.plan[w[0]][w[1]].end)
            out.append(f"[{n} 이 {i - p.done[n]}단계 뒤 {p.plan[n][i].a}->{p.plan[n][i].b} 를 지나야 함]")
            name = n
        return " <- ".join(out)

    def why_no_road(self, name):
        """길을 못 받은 까닭: 누가 없으면 길이 나는지"""
        p, goal = self.planner, self.wants.get(name)
        if goal is None:
            return ""
        soft = {n for n in p.idle if n != name and not p.moving(n)}

        def road(skip):
            return p.search(p.at(name), [goal], self.t, p.others(name, skip), p.rule[name])
        p.refresh(self.t)
        steps = road(soft)
        if steps:
            push = [f"{n}{p.at(n)} {self.state[n]}" for n in soft if any(p.clash((p.at(n),) * 2, (s.a, s.b)) for s in steps)]
            return f" 목적지 {goal}: 비켜야 할 로봇이 못 비킴 {push}" if push else f" 목적지 {goal}: 길은 있으나 {steps[-1].start - self.t:.0f}초 걸려 미룸"
        alone = [f"{n}{p.at(n)} {self.state[n]}" for n in p.plan if n != name and road(soft | {n})]
        return f" 목적지 {goal}: 막는 로봇 {alone or '여러 대'}"

    def release_zone(self, bot):
        """토트를 들고 통로에서 완전히 나왔으면 구역을 놓는다"""
        if self.planner.at(bot.name)[0] <= WEST_X[-1] and self.planner.goal(bot.name)[0] <= WEST_X[-1]:
            for k in self.zone:
                self.exit(bot, k)

    # --- 밖에서 온 명령 (acr/ros.py)
    def request_order(self, want):
        return self.order(want or None)

    def send(self, name, p):
        """P40 을 p 에 가장 가까운 QR 로 보낸다. 하던 일을 마친 뒤 출발한다. 보낼 수 있으면 그 QR"""
        goal = self.node(p)
        if math.dist(goal, p) > SEND_TOL or goal in self.planner.keep_out:
            return None
        self.sent[name] = goal
        return goal

    # --- P40 임무
    def p40_loop(self, bot, lift):
        battery = self.battery.get(bot.name)
        while True:
            if bot.name in self.sent and self.can_work(bot, "p40"):
                goal = self.sent.pop(bot.name)
                self.log(f"{bot.name}: 명령받은 자리 {goal} 로")
                yield from self.p40_trip(bot, goal)
                self.log(f"{bot.name}: 명령받은 자리에 도착")
                continue
            job = self.next_p40() if self.can_work(bot, "p40") else None
            if job:
                yield from self.p40_job(bot, lift, job)
                continue
            reason = battery and battery.need(idle=True)
            charger = reason and self.book_charger(bot, "p40", reason)
            if charger:
                yield from self.p40_charge(bot, charger)
                continue
            if self.planner.moving(bot.name):
                yield from self.p40_follow(bot)
            elif self.planner.at(bot.name) in self.planner.keep_out:                       # 남의 길목이면 대기 자리로
                yield from self.p40_trip(bot, self.home[bot.name], rest=True)
            self.planner.idle.add(bot.name)
            self.state[bot.name] = "일 없음"
            yield

    def p40_job(self, bot, lift, job):
        name = bot.name
        self.log(f"{name}: {self.label(job.tote)} {self.label(job.src)} -> {self.label(job.dst)}")
        k = self.aisle_of(job.src) if hasattr(job.src, "id") else None
        yield from self.p40_trip(bot, job.src.pos if k is not None else job.src.dock)
        if not self.can_work(bot, "p40"):
            self.give_back(bot, job)
            return
        yield from self.p40_lift(bot, lift, job.src, job.tote, True)
        self.leave(job.tote, job.src)
        if hasattr(job.dst, "id"):
            yield from self.p40_store(bot, lift, job)
            return
        # PPS: 토트를 든 채로 작업이 끝날 때까지 서 있는다. 들었어도 떠나기 전에는 자리가 비지 않았다.
        # 먼저 비우면 RS6 가 그 자리에 다른 토트를 넣으면서 기다리던 P40 을 민다
        spot = job.src.id if k is not None else None
        if spot:
            self.where[spot] = "예약"
        for _ in self.p40_trip(bot, job.dst.dock, k):
            if spot and math.dist(bot.pose2d()[:2], job.src.pos[:2]) > 0.7:
                del self.where[spot]
                spot = None
            yield
        yield from bot.face(self.straight(bot, 0.0))
        self.state[name] = "작업대"
        self.log(f"{job.dst.name}: {self.label(job.tote)} 작업 시작")
        cell, want = self.cells.get(job.dst.name), self.rng.randint(*self.flow["pick_items"])
        if cell:
            got = yield from cell.take_from(job.tote, want)                  # 암이 물건을 꺼내 들 때까지
            if got < want and self.contents.items(job.tote):
                self.log(f"{name}: {self.label(job.tote)} 의 먼 쪽 물건을 꺼내도록 돌아섬")
                yield from bot.face(bot.pose2d()[2] + math.pi)
                yield from cell.take_from(job.tote, want - got)
        t0 = self.t
        while not cell and self.t - t0 < self.flow["work_sec"]:
            yield
        if not cell:
            self.contents.take(job.tote, want)
        self.add("picked")
        empty, out = not self.contents.items(job.tote), self.rng.random() >= self.flow["return_ratio"]
        if empty or out:
            yield from self.p40_ship(bot, lift, job, "empty" if empty else "outbound")
            return
        self.busy.discard(job.tote)
        while not self.take_in(job.tote, job.dst, lambda: self.add("returned")):
            yield                                        # 랙에 자리가 날 때까지
        back = self.p40_jobs.pop()                       # 다른 P40 에게 넘기지 않고 직접 돌려놓는다
        self.log(f"{job.dst.name}: {self.label(job.tote)} 작업 완료, {self.label(back.dst)} 로")
        yield from self.p40_store(bot, lift, back, job.dst)

    def p40_ship(self, bot, lift, job, kind):
        """작업이 끝난 토트를 통로에 들르지 않고 바로 출고 레일(outbound)이나 공토트 레일(empty)에 내려놓는다. job.dst 는 비워 줄 작업대"""
        pps = job.dst
        self.log(f"{pps.name}: {self.label(job.tote)} 작업 완료, {'비어서 공토트 레일로' if kind == 'empty' else '출고로'}")
        while (out := next((s for s in self.stations if s.kind == kind and s.free), None)) is None:
            self.state[bot.name] = "출고 기다림"
            yield
        out.reserved = True
        for _ in self.p40_trip(bot, out.dock):
            if pps and self.planner.at(bot.name) != self.node(pps.dock):
                pps.reserved, pps = False, None
            yield
        yield from self.p40_lift(bot, lift, out, job.tote, False)
        self.settle(job.tote, out)
        out.send()

    def p40_store(self, bot, lift, job, pps=None):
        """들고 있는 토트를 주고받는 자리에 놓는다. pps 는 비워 줄 작업대"""
        k = self.aisle_of(job.dst)
        for _ in self.p40_trip(bot, job.dst.pos, k):
            if pps and self.planner.at(bot.name) != self.node(pps.dock):
                pps.reserved, pps = False, None
            yield
        yield from self.p40_lift(bot, lift, job.dst, job.tote, False)
        self.exit(bot, k)                                # 빈 P40 은 랙 밑에 있어 통로를 막지 않는다
        self.settle(job.tote, job.dst)
        job.then()

    @staticmethod
    def straight(bot, axis):
        """axis 방향이나 그 반대 중 지금 방향에 가까운 쪽"""
        return axis if math.cos(bot.pose2d()[2] - axis) >= 0 else axis + math.pi

    def p40_lift(self, bot, lift, place, tote, take):
        """토트 밑에서 방향과 위치를 맞추고 들거나 내린다"""
        (x, y, z), axis = (place.pos, math.pi / 2) if hasattr(place, "id") else (place.dock, 0.0)
        self.state[bot.name] = "싣고 내리기"
        yaw = self.straight(bot, axis)
        yield from bot.face(yaw)
        yield from bot.line(x, y, yaw, 0.2, safe=False)
        if take:
            yield from lift.raise_to(z + RAISE)
            lift.check(tote)
        else:
            yield from lift.raise_to(0.0)
        self.set_loaded(bot.name, take)

    def p40_charge(self, bot, c):
        yield from self.p40_trip(bot, c.dock)
        yield from self.fill(bot, c)
        yield from self.p40_trip(bot, c.front)
        c.user = None
