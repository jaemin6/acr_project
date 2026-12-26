"""P40 경로 계획: 임무를 받으면 목적지까지의 길을 시간까지 정해 미리 점유한다.

1. 다른 로봇이 점유한 길과 시간이 겹치지 않는 가장 빠른 길을 찾는다. 막히면 돌아가거나 잠깐 기다린다.
2. 길 위에 할 일 없는 로봇이 서 있으면 그 로봇을 먼저 비키게 한다.
3. 겹치는 곳은 점유한 순서대로 지나간다. 로봇이 예정보다 늦어도 순서는 바뀌지 않으므로 부딪히거나 서로 막지 않는다.
"""
import heapq
import math
from dataclasses import dataclass, field

from .traffic import gap

CLEARANCE = 0.78      # 두 P40 의 중심 사이 최소 거리. 둘 다 제자리에서 돌아도 닿지 않는다 (회전 반경 0.39)
SPEED, STOP_SEC, TURN_SEC = 1.0, 0.5, 1.5         # 예상 시간 계산용: 평균 속도 (로봇에 맞게 Planner 에 넘긴다), 서고 출발하는 시간, 90도 도는 시간


@dataclass
class Step:
    a: tuple
    b: tuple                                      # a == b 면 그 자리에서 기다림
    sec: float
    start: float = 0.0
    end: float = 0.0
    after: set = field(default_factory=set)       # 먼저 지나가야 하는 (로봇, 단계 번호)


class Planner:
    def __init__(self, points, lines, speed=SPEED):
        self.speed = speed
        self.near = {p: [] for p in points}
        for a, b in lines:
            self.near[a].append(b)
            self.near[b].append(a)
        self.plan, self.done = {}, {}             # 로봇 -> [Step], 끝낸 단계 수
        self.idle = set()                         # 할 일이 없거나 길을 기다리는 로봇. 비키게 해도 된다
        self.rule = {}                            # 로봇 -> 지나가도 되는 QR 인지 알려 주는 함수
        self.keep_out = set()                     # 비켜 줄 때 서면 안 되는 QR (작업대, 충전소, 통로)
        self.memo = {}

    # --- 로봇 등록과 진행
    def add(self, name, p):
        self.plan[name], self.done[name] = [Step(p, p, math.inf, 0.0, math.inf)], 0
        self.idle.add(name)
        self.rule[name] = lambda p: True

    def at(self, name):
        """지금 있거나 떠나고 있는 QR"""
        return self.plan[name][self.done[name]].a

    def goal(self, name):
        return self.plan[name][-1].a

    def moving(self, name):
        return self.done[name] < len(self.plan[name]) - 1

    def ready(self, name):
        """다음 단계를 시작해도 되면 Step, 앞 로봇을 기다려야 하거나 도착했으면 None"""
        s = self.plan[name][self.done[name]]
        return s if self.moving(name) and all(self.done.get(n, math.inf) > i for n, i in s.after) else None

    def finish(self, name):
        self.done[name] += 1

    # --- 계획
    def clash(self, s, t):
        """두 구간을 동시에 쓰면 너무 가까워지는지"""
        key = (s, t) if s < t else (t, s)
        if key not in self.memo:
            self.memo[key] = gap(s, t) < CLEARANCE - 1e-6
        return self.memo[key]

    def refresh(self, now):
        """남은 단계의 예상 시각을 지금 진행 상황에 맞춰 다시 계산한다. 순서는 그대로다"""
        todo = [(n, i) for n, p in self.plan.items() for i in range(self.done[n], len(p))]
        end = {}
        while todo:
            rest = []
            for n, i in todo:
                s = self.plan[n][i]
                wait = [(m, j) for m, j in s.after if self.done.get(m, math.inf) <= j]
                if (i > self.done[n] and (n, i - 1) not in end) or any(w not in end for w in wait):
                    rest.append((n, i))
                    continue
                go = max([now] + [end[w] for w in wait] + ([end[n, i - 1]] if i > self.done[n] else []))
                s.start = end[n, i - 1] if i > self.done[n] else now       # 기다리는 동안에도 자리를 차지한다
                s.end = end[n, i] = go + s.sec
            if len(rest) == len(todo):
                raise RuntimeError("점유한 순서가 서로 물렸습니다")
            todo = rest

    def others(self, name, skip=()):
        return [(n, i, s) for n, p in self.plan.items() if n != name and n not in skip
                for i, s in enumerate(p) if i >= self.done[n]]

    def search(self, start, goals, now, busy, allowed):
        """goals 중 가장 빨리 닿는 곳까지의 [Step]. 못 찾으면 None"""
        goals = set(goals)
        if not goals:
            return None

        used = {}                                 # 구간 -> 다른 로봇이 쓰는 시간들

        def times(seg):
            if seg not in used:
                used[seg] = [(s.start, s.end) for _, _, s in busy if self.clash(seg, (s.a, s.b))]
            return used[seg]

        def gaps(p):
            """p 에 서 있어도 되는 시간대 [(시작, 끝)]"""
            if p not in open_:
                out, t = [], now
                for a, b in sorted(times((p, p))):
                    if a > t:
                        out.append((t, a))
                    t = max(t, b)
                if t < math.inf:
                    out.append((t, math.inf))
                open_[p] = out
            return open_[p]
        open_ = {}

        def shut(seg):
            """이미 서 있는 로봇이 떠날 계획이 없어 기다려도 열리지 않는 곳"""
            return any(a <= now and b == math.inf for a, b in times(seg))
        # 목표에서 거꾸로 거리를 구한다. 시작 위치에 닿지 않으면 시간을 들여 찾지 않는다
        far, line = {}, [(0.0, g) for g in goals if all(b < math.inf for _, b in times((g, g)))]
        heapq.heapify(line)
        while line:
            d, q = heapq.heappop(line)
            if q in far:
                continue
            far[q] = d
            if q in goals or allowed(q):
                for p in self.near[q]:
                    if p not in far and not shut((p, q)):
                        heapq.heappush(line, (d + math.dist(p, q), p))
        if start not in far:
            return None

        def leave(seg, sec, t0, t1):
            """t0 뒤에 sec 동안 구간을 지날 수 있는 가장 빠른 출발 시각. t1 까지 떠날 수 없으면 None"""
            t = t0
            for a, b in sorted(times(seg)):
                if a < t + sec - 1e-9 and t < b - 1e-9:
                    t = b
            return t if t <= t1 else None
        # 상태는 (자리, 향한 축, 몇 번째 빈 시간대). 같은 시간대 안에서는 가장 일찍 닿은 것만 남긴다
        first = next((n for n, (a, b) in enumerate(gaps(start)) if a <= now < b), None)
        if first is None:
            return None
        best, came, heap, done = {(start, "", first): now}, {}, [(far[start] / self.speed, now, start, "", first)], set()
        while heap:
            _, t, p, axis, n = heapq.heappop(heap)
            key = (p, axis, n)
            if key in done:
                continue
            done.add(key)
            until = gaps(p)[n][1]
            if p in goals and until == math.inf:
                steps, at = [Step(p, p, math.inf, t, math.inf)], t
                while key in came:
                    prev, go = came[key]
                    steps.append(Step(prev[0], key[0], at - go, go, at))
                    if go > best[prev] + 1e-9:
                        steps.append(Step(prev[0], prev[0], go - best[prev], best[prev], go))
                    key, at = prev, best[prev]
                return steps[::-1]
            for q in self.near[p]:
                if q not in far or q not in goals and not allowed(q):
                    continue
                turn = "x" if abs(q[0] - p[0]) > abs(q[1] - p[1]) else "y"
                sec = math.dist(p, q) / self.speed + (STOP_SEC + TURN_SEC if turn != axis else 0.0)
                for m, (a, b) in enumerate(gaps(q)):
                    k = (q, turn, m)
                    if k in done or b < t + sec:
                        continue
                    if a > until + sec:
                        break
                    go = leave((p, q), sec, max(t, a - sec), until)
                    if go is None:
                        break
                    if go + sec < b and go + sec < best.get(k, math.inf) - 1e-9:
                        best[k], came[k] = go + sec, (key, go)
                        heapq.heappush(heap, (go + sec + far[q] / self.speed, go + sec, q, turn, m))
        return None

    def commit(self, name, steps):
        """길을 점유하고, 겹치는 곳마다 누가 먼저 지나갈지 적는다"""
        for n, p in self.plan.items():            # name 의 지난 단계는 모두 끝났으므로 기다릴 필요가 없다
            for s in p:
                s.after = {(m, i) for m, i in s.after if m != name}
        for n, j, t in self.others(name):
            for i, s in enumerate(steps):
                if self.clash((s.a, s.b), (t.a, t.b)):
                    if t.end <= s.start + 1e-6:
                        s.after.add((n, j))
                    else:
                        t.after.add((name, i))
        self.plan[name], self.done[name] = steps, 0

    def request(self, name, goal, now, latest=math.inf):
        """goal 까지 길을 점유한다. 지금은 길이 없거나 latest 까지 못 가면 False (나중에 다시 부른다)"""
        if self.moving(name):
            return False
        self.refresh(now)
        start = self.at(name)
        soft = {n for n in self.idle if n != name and not self.moving(n)}
        allowed = self.rule[name]
        steps = self.search(start, [goal], now, self.others(name, soft), allowed)
        if steps is None:
            return False
        saved = {n: (list(p), self.done[n]) for n, p in self.plan.items()}
        links = {id(s): set(s.after) for p in self.plan.values() for s in p}
        for n in [n for n in soft if any(self.clash((self.at(n),) * 2, (s.a, s.b)) for s in steps)]:
            here = self.at(n)
            fixed = self.others(n, {n})
            keep = [s for p in self.plan.values() for s in p]
            safe = [p for p in self.near if math.dist(p, here) < 6 and p not in self.keep_out and self.rule[n](p)
                    and not any(self.clash((p, p), (s.a, s.b)) for s in steps + keep if s.a != here or s.b != here)]
            away = self.search(here, safe, now, fixed, self.rule[n])
            if away is None:
                break
            self.commit(n, away)
        else:
            self.refresh(now)
            steps = self.search(start, [goal], now, self.others(name), allowed)
            if steps and steps[-1].start <= latest:
                self.commit(name, steps)
                self.idle.discard(name)
                return True
        for n, (p, d) in saved.items():           # 비킬 곳이 없으면 아무것도 바꾸지 않는다
            self.plan[n], self.done[n] = p, d
            for s in p:
                s.after = links[id(s)]
        return False
