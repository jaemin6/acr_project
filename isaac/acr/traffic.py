"""교통 정리: 지나갈 길을 미리 예약하고, 예약한 로봇만 출발한다.

P40 은 라이다로 앞을 보고 멈출 수는 있지만 누가 비킬지는 정하지 못한다.
그래서 출발하기 전에 목적지까지의 길 전체를 예약하고, 못 받으면 길 밖에서 기다린다.
길은 꺾은선(점 목록)이고, 서 있는 로봇은 점 하나를 예약한 것으로 본다.
"""
import math

CLEARANCE = 0.80      # 예약한 길 사이의 최소 거리. P40 두 대가 제자리에서 돌아도 닿지 않는다 (회전 반경 0.39)
AHEAD = 0.55          # 라이다가 멈추는 거리(0.5)만큼은 구간 끝보다 더 비어 있어야 한다


def point_gap(p, a, b):
    """점 p 와 선분 ab 사이의 거리"""
    dx, dy = b[0] - a[0], b[1] - a[1]
    n = dx * dx + dy * dy
    u = max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / n)) if n else 0.0
    return math.dist(p, (a[0] + u * dx, a[1] + u * dy))


def cross(a, b, c, d):
    """선분 ab 와 cd 가 서로 가로지르는지"""
    def side(p, q, r):
        return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])
    return side(a, b, c) * side(a, b, d) < 0 and side(c, d, a) * side(c, d, b) < 0


def gap(s, t):
    """두 선분 사이의 거리"""
    if cross(*s, *t):
        return 0.0
    return min(point_gap(s[0], *t), point_gap(s[1], *t), point_gap(t[0], *s), point_gap(t[1], *s))


def sweep(points, ahead):
    """꺾은선을 선분 목록으로 바꾼다. 움직이는 구간은 앞으로 ahead 만큼 늘린다"""
    if len(points) == 1:
        return [(points[0], points[0])]
    out = []
    for a, b in zip(points, points[1:]):
        n = math.dist(a, b)
        if n:
            b = (b[0] + (b[0] - a[0]) / n * ahead, b[1] + (b[1] - a[1]) / n * ahead)
        out.append((a, b))
    return out


class Traffic:
    def __init__(self, clearance=CLEARANCE, ahead=AHEAD):
        self.clearance, self.ahead = clearance, ahead       # 기본값은 P40 기준
        self.held = {}             # 로봇 이름 -> 예약한 길 (점 목록)

    def overlap(self, a, b):
        """두 길이 서로 겹치는지"""
        return any(gap(s, t) < self.clearance for s in sweep(a, self.ahead) for t in sweep(b, self.ahead))

    def blockers(self, name, points):
        """points 로 가려 할 때 길이 겹치는 로봇들"""
        mine = sweep(points, self.ahead)
        return [n for n, other in self.held.items() if n != name
                and any(gap(s, t) < self.clearance for s in mine for t in sweep(other, self.ahead))]

    def reserve(self, name, points):
        """길 전체를 예약한다. 한 군데라도 겹치면 아무것도 바꾸지 않고 False"""
        if self.blockers(name, points):
            return False
        self.held[name] = list(points)
        return True

    def shrink(self, name, points):
        """이미 지나온 길을 놓는다. points 는 지금 위치부터 남은 길"""
        self.held[name] = list(points)

    def leave(self, name):
        """길에서 완전히 나갔다"""
        self.held.pop(name, None)
