"""현장 도면(인천4 2F 로봇 구역)에서 읽은 바닥 QR 위치. 통로 수는 configs/map.yaml 에서 정한다.

도면에서는 QR 이 칸 가운데에 있지만, 현장 바닥에는 QR 끼리 잇는 선을 그려 QR 이 꼭짓점에 있다.
원점: x 는 작업대 바로 앞 QR, y 는 첫 번째 통로의 중심. 단위 m.
"""
from dataclasses import dataclass
from itertools import accumulate
from pathlib import Path

import yaml

CONFIG = Path(__file__).resolve().parent.parent / "configs" / "map.yaml"

PITCH = 3.82                                     # 통로 중심 사이의 거리
WEST_X = tuple(round(x, 3) for x in accumulate((0.8, 0.964, 0.8, 0.8, 0.8, 0.8, 0.8), initial=0.0))   # 작업대 쪽 QR
WEST_ROWS = (0.0, 0.84, 1.56, 2.26, 2.98)        # 통로 중심에서 다음 통로 중심까지의 QR 줄
EAST_X = 16.775                                  # 랙 동쪽 세로길의 첫 QR
EAST_DX = (0.0, 0.585, 1.17)                     # 랙 사이 세로길의 QR
EAST_ROWS = (0.0, 0.955, 1.56, 2.26, 2.865)


def load(path=CONFIG):
    cfg = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    n = cfg.get("aisles")
    if type(n) is not int or n < 1:
        raise ValueError(f"{path}: aisles 는 1 이상의 정수여야 합니다 ({n})")
    return cfg


def aisle_y(aisles):
    """통로 중심의 y"""
    return [round(k * PITCH, 3) for k in range(aisles)]


def rows(steps, aisles):
    """첫 통로 중심부터 마지막 통로 중심까지의 QR 줄 y"""
    return [round(y + s, 3) for y in aisle_y(aisles) for s in steps][:(aisles - 1) * len(steps) + 1]


def codes(xs, ys):
    """QR 위치. 선은 xs 와 ys 를 따라 그으므로 QR 은 항상 선이 만나는 곳에 있다"""
    return [(x, y) for y in ys for x in xs]


# 건물 기둥 (중심). 위치는 도면에서 QR 이 빠진 자리로 정했고, 크기는 도면의 다른 기둥에서 쟀다. 통로 4개 범위만 있다
PILLARS = [(1.764, 9.19)]
PILLAR_SIZE = (0.874, 1.513)


def free(p):
    """기둥에 가리지 않는 자리인지"""
    return all(abs(p[0] - x) > PILLAR_SIZE[0] / 2 or abs(p[1] - y) > PILLAR_SIZE[1] / 2 for x, y in PILLARS)


# ===== 랙: 통로 양옆에 한 줄씩. x 는 기둥 중심, 깊이는 통로 중심에서 잰 거리 =====
AISLE_W = 1.15
RACK_D = 1.335                                   # 앞뒤로 토트 2개
POSTS_X = tuple(round(6.207 + x, 3) for x in accumulate((2.21, 2.21, 1.37, 2.21, 2.21), initial=0.0))
TOTE_PITCH, TOTE_ROWS = 0.42, (0.30, 0.90)       # 위 단: 토트 옆 간격, 통로 쪽 랙 앞면에서 토트 중심까지
LOW_PITCH, LOW_ROW = 0.50, 0.38                  # 맨 아래 단: 앞줄만 있고 P40 이 밑으로 들어간다
POST = 0.09


# 높이는 도면의 랙 옆모습(8 layers rack)에서 기둥 발판 아랫면을 바닥으로 보고 쟀다
LOW_Z = 0.494                                    # 주고받는 단의 토트 바닥
STORE_Z = tuple(round(0.952 + 0.45 * k, 3) for k in range(8))      # 보관하는 8단
RACK_H = 4.722


@dataclass(frozen=True)
class Slot:
    id: str         # R02-B05-L3-S2-D1 = 랙 줄 2, 칸 5, 단 3, 옆으로 2번째, 앞줄. 단 1 은 주고받는 단, D2 는 안쪽 줄
    row: int
    bay: int
    level: int
    depth: int
    pos: tuple      # 토트 바닥 중심


def bay_slots(i, low=False):
    """i 번째 랙 칸에 놓는 토트 중심의 x. 좁은 칸에는 주고받는 단이 없다"""
    a, b = POSTS_X[i], POSTS_X[i + 1]
    if low and b - a < 2:
        return []
    pitch = LOW_PITCH if low else TOTE_PITCH
    n = int((b - a - POST - 0.40) / pitch + 1e-6) + 1
    return [round((a + b) / 2 + (k - (n - 1) / 2) * pitch, 3) for k in range(n)]


def rack_rows(aisles):
    """[(통로 쪽 랙 앞면의 y, 안쪽 방향 +1 북 / -1 남)]. 남쪽부터"""
    return [(round(y + d * AISLE_W / 2, 3), d) for y in aisle_y(aisles) for d in (-1, 1)]


def slots(aisles):
    """{위치 번호: Slot}"""
    out = {}
    for r, (face, d) in enumerate(rack_rows(aisles), 1):
        for b in range(len(POSTS_X) - 1):
            levels = [(LOW_Z, bay_slots(b, True), (LOW_ROW,))] + [(z, bay_slots(b), TOTE_ROWS) for z in STORE_Z]
            for n, (z, xs, deep) in enumerate(levels, 1):
                for i, x in enumerate(xs, 1):
                    for k, into in enumerate(deep, 1):
                        name = f"R{r:02d}-B{b + 1:02d}-L{n}-S{i}-D{k}"
                        out[name] = Slot(name, r, b + 1, n, k, (x, round(face + d * into, 3), z))
    return out


# ===== 작업대: P40 은 x = 0 의 QR 위에서 서쪽을 보고 선다 =====
FRAME_X = (-0.546, -0.346)                       # 사람과 토트 사이에 서 있는 틀
FRAME_W = 1.21
BOXES_X, BOXES_D = (-2.29, -0.80), 1.42          # 출고 박스 6개를 두는 선반. PPS 두 대 사이


def pps_y(aisles):
    """도면에서 PPS 가 있는 y. 통로 4개 범위에 3곳"""
    return [y for y in (3.82, 6.08, 11.46) if y <= (aisles - 1) * PITCH + 1e-6]


# 사람 대신 프랑카 암이 일하는 작업대. 첫 PPS 를 바꾼다. 위치는 PPS 의 P40 자리(토트 중심) 기준
ARM_PPS = 1
ARM_BASE = (-0.55, 0.0, 0.75)                    # 받침대 위의 암 바닥. 토트와 포장 상자 어디든 닿는다
PACK = (-0.60, -0.55)                            # 포장 상자 중심
PACK_SIZE, PACK_Z, PACK_H = (0.42, 0.30), 0.60, 0.20      # 안쪽 크기, 바닥 높이, 벽 높이


def inbound_y(aisles):
    """입고 레일의 y. 도면의 이 구역에는 입고가 없어 PPS 가 없는 QR 줄에 임시로 두었다"""
    return [y for y in (0.0, 1.56, 9.2) if y <= (aisles - 1) * PITCH + 1e-6]


def outbound_y(aisles):
    """출고 레일의 y. 입고처럼 도면의 이 구역에는 없어 임시로 두었다"""
    return [y for y in (7.64,) if y <= (aisles - 1) * PITCH + 1e-6]


def empty_y(aisles):
    """공토트를 내보내는 레일의 y. 마지막 통로 북쪽의 빈 QR 줄에 임시로 두었다"""
    return [round(aisle_y(aisles)[-1] + 1.56, 3)]


# ===== 충전소 (임시 위치): 도면의 이 구역에는 없어 빈 바닥에 두었다 =====
P40_CHARGERS = [((x, -1.56), (x, -2.26)) for x in (0.8, 2.564, 4.164)]        # (앞 QR, 충전하는 자리)
RS6_ROAD_X = 17.36                               # RS6 가 옆 통로로 넘어가는 길: 세로길의 가운데 QR
RS6_CHARGER_X = (19.0, 19.9)                     # 통로마다 하나씩, 세로길 동쪽


# ===== 바닥 길: QR 을 꼭짓점으로 하는 그래프 =====
NARROW_X = (10.982, 11.642)                      # 좁은 랙 칸 밑의 QR


def rack_x():
    """통로와 랙 밑의 QR x. 주고받는 단의 토트 자리 바로 밑이다"""
    return sorted([x for i in range(len(POSTS_X) - 1) for x in bay_slots(i, True)] + list(NARROW_X))


def floor(aisles):
    """(QR 위치 목록, 이웃한 QR 을 잇는 선 목록)"""
    # 첫 통로 남쪽과 마지막 통로 북쪽 랙 밑의 두 줄까지 넣는다
    top = aisle_y(aisles)[-1]
    west, east = ([-1.56, -d] + rows(steps, aisles) + [round(top + d, 3), round(top + 1.56, 3)]
                  for steps, d in ((WEST_ROWS, 0.84), (EAST_ROWS, 0.955)))
    both = sorted(set(west) & set(east))             # 작업대 쪽과 랙 쪽의 줄이 만나는 곳
    x_east = rack_x() + [round(EAST_X + dx, 3) for dx in EAST_DX]
    points = [p for p in codes(WEST_X, west) + codes(x_east, east) if free(p)] + [dock for _, dock in P40_CHARGERS]
    lines = []
    for xs, ys in ((WEST_X, west), (x_east, east)):
        lines += [((a, y), (b, y)) for y in ys for a, b in zip(xs, xs[1:])]
        lines += [((x, a), (x, b)) for x in xs for a, b in zip(ys, ys[1:])]
    lines += [((WEST_X[-1], y), (x_east[0], y)) for y in both] + P40_CHARGERS
    return points, [s for s in lines if free(s[0]) and free(s[1])]


def roads(aisles):
    """P40 이 다닐 수 있는 길. 바닥 선에서 벽이나 기둥에 걸리는 곳을 뺀다"""
    points, lines = floor(aisles)
    docks = [(0.0, y) for y in inbound_y(aisles) + outbound_y(aisles) + empty_y(aisles)]    # 입출고 레일은 양옆이 벽이라 동쪽으로만 드나든다

    def blocked(a, b):
        if any(d in (a, b) for d in docks) and a[0] == b[0]:
            return True
        # 주고받는 자리와 충전 자리에서는 옆 기둥 때문에 돌 수 없어, 남북으로만 드나든다
        if a[1] == b[1] and POSTS_X[0] < a[0] < POSTS_X[-1] and any(abs(abs(a[1] - y) - AISLE_W / 2 - LOW_ROW) < 0.01 for y in aisle_y(aisles)):
            return True
        # 기둥 바로 옆 QR 에서는 돌 자리가 없어 남북으로 지나가기만 한다
        return a[1] == b[1] and any(abs(y - a[1]) < PILLAR_SIZE[1] / 2 and min(abs(a[0] - x), abs(b[0] - x)) < 0.85 for x, y in PILLARS)
    return points, [s for s in lines if not blocked(*s)]


def under_rack(p, aisles):
    """랙 밑인지. 토트를 든 P40 은 지나갈 수 없다"""
    return POSTS_X[0] < p[0] < POSTS_X[-1] and min(abs(p[1] - y) for y in aisle_y(aisles)) > AISLE_W / 2


def in_aisle(p, aisles):
    """랙 사이 통로(RS6 와 함께 쓰는 곳)나 동쪽 세로길인지"""
    return p[0] > POSTS_X[-1] or p[0] > POSTS_X[0] and not under_rack(p, aisles)


# P40 대기 자리: 랙 밑. 주고받는 자리(x 8.1 까지)로 가는 길을 막지 않게 안쪽에 둔다
P40_HOME = [(x, y) for x in (9.772, 11.642) for y in (1.56, 5.38, 9.2)]
RS6_STOP_X = 14.5                                # RS6 가 통로에 들어가 멈추는 자리
# RS6 는 통로에서 서쪽을 본다. 이보다 서쪽 토트를 집으면 차체가 통로 밖 P40 길까지 나온다
RS6_MIN_X = 6.88
RS6_EDGE_X = 14.6                                # RS6 가 이보다 동쪽에서 일하면 동쪽 길에 있는 RS6 와 닿을 수 있다
RS6_CLEAR_X = 10.0                               # RS6 가 이보다 동쪽이면 P40 이 통로를 써도 된다 (차체 0.9, 라이다 정지 0.6)
