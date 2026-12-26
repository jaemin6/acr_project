"""현장 도면(인천4 2F 로봇 구역)에서 읽은 바닥 QR 위치. 통로 수는 configs/map.yaml 에서 정한다.

도면에서는 QR 이 칸 가운데에 있지만, 현장 바닥에는 QR 끼리 잇는 선을 그려 QR 이 꼭짓점에 있다.
원점: x 는 작업대 바로 앞 QR, y 는 첫 번째 통로의 중심. 단위 m.

도면에서 같은 간격이 이어지는 통로는 8개다. 통로 수를 늘리면 북쪽 끝 통로는 그대로 두고 남쪽 통로를 더한다.
도면에서 읽은 y 는 통로 4개일 때의 원점으로 적고, here() 가 지금 통로 수의 원점으로 옮긴다.
"""
import re
from dataclasses import dataclass
from functools import lru_cache
from itertools import accumulate
from pathlib import Path

import yaml

CONFIG = Path(__file__).resolve().parent.parent / "configs" / "map.yaml"

PITCH = 3.82                                     # 통로 중심 사이의 거리
MAX_AISLES = 8                                   # 도면에서 같은 간격이 이어지는 통로 수
WEST_X = tuple(round(x, 3) for x in accumulate((0.8, 0.964, 0.8, 0.8, 0.8, 0.8, 0.8), initial=0.0))   # 작업대 쪽 QR
WEST_ROWS = (0.0, 0.84, 1.56, 2.26, 2.98)        # 통로 중심에서 다음 통로 중심까지의 QR 줄
EAST_X = 16.775                                  # 랙 동쪽 세로길의 첫 QR
EAST_DX = (0.0, 0.585, 1.17)                     # 랙 사이 세로길의 QR
EAST_ROWS = (0.0, 0.955, 1.56, 2.26, 2.865)


def load(path=CONFIG):
    cfg = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    n = cfg.get("aisles")
    if type(n) is not int or not 1 <= n <= MAX_AISLES:
        raise ValueError(f"{path}: aisles 는 1에서 {MAX_AISLES} 사이의 정수여야 합니다 ({n})")
    rows = cfg.get("layout")
    if rows is not None and not (isinstance(rows, list) and len(rows) == 2 * n
                                 and all(isinstance(r, str) and re.fullmatch(r"#[#.]{4} (###|##\.|#\.\.|\.\.\.)", r) for r in rows)):
        raise ValueError(f"{path}: layout 은 통로마다 두 줄, 모두 {2 * n}줄이고 줄마다 '##### ###' 모양이어야 합니다")
    return cfg


@lru_cache
def layout(aisles):
    """남쪽부터 랙 줄마다 랙이 있는 칸 번호들. 설정과 다른 통로 수를 물으면 앞 5칸을 모두 채운 네모난 배치"""
    cfg = load()
    rows = cfg.get("layout") if cfg["aisles"] == aisles else None
    if not rows:
        return [tuple(range(5))] * (2 * aisles)
    return [tuple(i for i, c in enumerate(r.replace(" ", "")) if c == "#") for r in reversed(rows)]


def here(ys, aisles):
    """통로 4개일 때의 y 들을 지금 통로 수의 y 로 옮기고, 맵 안에 있는 것만 남긴다"""
    moved = [round(y + max(0, aisles - 4) * PITCH, 3) for y in ys]
    return [y for y in moved if -1e-6 <= y <= (aisles - 1) * PITCH + 1e-6]


def aisle_y(aisles):
    """통로 중심의 y"""
    return [round(k * PITCH, 3) for k in range(aisles)]


def rows(steps, aisles):
    """첫 통로 중심부터 마지막 통로 중심까지의 QR 줄 y"""
    return [round(y + s, 3) for y in aisle_y(aisles) for s in steps][:(aisles - 1) * len(steps) + 1]


def codes(xs, ys):
    """QR 위치. 선은 xs 와 ys 를 따라 그으므로 QR 은 항상 선이 만나는 곳에 있다"""
    return [(x, y) for y in ys for x in xs]


# 건물 기둥: (x, y, 가로, 세로). 위치는 도면에서 QR 이 빠진 자리로 정했다. 크기는 도면의 다른 기둥에서 쟀고, 둘째는 QR 이 빠진 폭에 맞춰 넓혔다
PILLARS = [(1.764, 9.19, 0.874, 1.513), (1.282, -5.38, 1.0, 1.513)]


# 랙 사이의 기둥: (칸 번호, y). 도면에서 앞뒤 랙이 한 칸씩 같이 빠진 자리라 기둥으로 보았다. 크기는 도면의 다른 기둥에서 쟀다
RACK_PILLARS, RACK_PILLAR_SIZE = [(3, 9.55), (4, -5.73)], (0.8, 1.2)


@lru_cache
def pillars(aisles):
    out = [(x, here([y], aisles)[0], w, d) for x, y, w, d in PILLARS if here([y], aisles)]
    rows = layout(aisles)
    for b, y in RACK_PILLARS:
        for v in here([y], aisles):
            k = int(v / PITCH)                       # 통로 k 의 북쪽 랙과 k+1 의 남쪽 랙 사이
            if b not in rows[2 * k + 1] and b not in rows[2 * k + 2]:
                out.append((round(sum(BAYS[b]) / 2, 3), v, *RACK_PILLAR_SIZE))
    return out


def free(p, aisles):
    """바닥에 QR 을 붙일 수 있는 자리인지: 기둥에 가리지 않고, P40 이 멈출 여유를 두고 존 안에 있다"""
    return all(inside(p[0] + dx, p[1] + dy, aisles) for dx, dy in ((-0.4, 0), (0.8, 0), (0, -0.8), (0, 0.8))) and all(abs(p[0] - x) > w / 2 or abs(p[1] - y) > d / 2 for x, y, w, d in pillars(aisles))


# ===== 랙: 통로 양옆에 한 줄씩. x 는 기둥 중심, 깊이는 통로 중심에서 잰 거리 =====
AISLE_W = 1.15
RACK_D = 1.335                                   # 앞뒤로 토트 2개
POSTS_X = tuple(round(6.207 + x, 3) for x in accumulate((2.21, 2.21, 1.37, 2.21, 2.21), initial=0.0))
EAST_POSTS_X = tuple(round(18.295 + 2.21 * k, 3) for k in range(4))     # 옆 통로로 넘어가는 길의 동쪽 랙. RS6 만 간다
BAYS = [*zip(POSTS_X, POSTS_X[1:]), *zip(EAST_POSTS_X, EAST_POSTS_X[1:])]     # 칸마다 양옆 기둥의 x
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
    """i 번째 랙 칸에 놓는 토트 중심의 x. 좁은 칸과 P40 이 가지 않는 동쪽 랙에는 주고받는 단이 없다"""
    a, b = BAYS[i]
    if low and (b - a < 2 or a >= EAST_POSTS_X[0]):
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
        for b in layout(aisles)[r - 1]:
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
    """도면에서 PPS 가 있는 y"""
    return here(PPS_SIDE, aisles)


def pps_side(aisles):
    """PPS 마다 포장 상자를 놓는 쪽 (-1 남쪽, 1 북쪽)"""
    return [side for y, side in PPS_SIDE.items() if here([y], aisles)]


# PPS 의 y 와 포장 상자를 놓는 쪽. 가까운 PPS 두 곳 사이에는 출고 박스 선반이 있어 그 반대쪽에 둔다
PPS_SIDE = {-9.90: -1, -4.66: -1, -2.26: 1, 3.82: -1, 6.08: 1, 11.46: -1}
# 존의 경계. PPS 의 틀이 이 선 위에 있다. 로봇은 동쪽(존 안)에만 다니고, 암과 포장 상자는 서쪽(존 밖)에 있다
BORDER_X = sum(FRAME_X) / 2
# 사람 대신 프랑카 암이 일한다. 위치는 P40 자리(토트 중심) 기준
ARM_BASE = (-0.62, 0.0, 0.80)                    # 받침대 위의 암 바닥. 틀 바로 바깥에서 틀 사이로 팔을 뻗는다
PACK = (-1.00, 0.45)                             # 포장 상자 중심. y 는 위의 쪽을 곱한다
PACK_SIZE, PACK_Z, PACK_H = (0.42, 0.30), 0.60, 0.20      # 안쪽 크기, 바닥 높이, 벽 높이


def inbound_y(aisles):
    """입고 레일의 y. 도면의 이 구역에는 입고가 없어 PPS 가 없는 QR 줄에 임시로 두었다"""
    return here((-7.64, 0.0, 1.56, 9.2), aisles)


def outbound_y(aisles):
    """출고 레일의 y. 입고처럼 도면의 이 구역에는 없어 임시로 두었다"""
    return here((-0.84, 7.64), aisles)


def empty_y(aisles):
    """공토트를 내보내는 레일의 y. 마지막 통로 북쪽의 빈 QR 줄에 임시로 두었다"""
    return [round(aisle_y(aisles)[-1] + 1.56, 3)]


# ===== 충전소 (임시 위치): 도면의 이 구역에는 없어 빈 바닥에 두었다 =====
# 앞 QR 줄로 다른 P40 이 지나가게 0.8 m 넘게 물린다. 5.764 는 남쪽 랙 밑에서 나오는 길목이다
P40_CHARGERS = [((x, -1.56), (x, -2.41)) for x in (0.8, 2.564, 4.164, 5.764)]        # (앞 QR, 충전하는 자리)
RS6_ROAD_X = 17.36                               # RS6 가 옆 통로로 넘어가는 길: 세로길의 가운데 QR
RS6_CHARGER_X = (19.0, 19.9)                     # 세로길 동쪽


def has_east(k, aisles):
    """k 번째 통로가 세로길 동쪽까지 이어지는지"""
    return any(b >= 5 for row in layout(aisles)[2 * k:2 * k + 2] for b in row)


def rs6_chargers(aisles):
    """(앞, 충전하는 자리). 동쪽에 랙이 없는 통로마다 하나씩"""
    return [((RS6_CHARGER_X[0], y), (RS6_CHARGER_X[1], y)) for k, y in enumerate(aisle_y(aisles)) if not has_east(k, aisles)]


def rs6_codes(aisles):
    """세로길 동쪽에서 RS6 만 읽는 QR. 현장에는 있지만 도면에는 표시가 없어, 간격(1 m 안쪽)은 정한 값이다"""
    x0, out = round(EAST_X + EAST_DX[-1], 3), []
    for k, y in enumerate(aisle_y(aisles)):
        if has_east(k, aisles):
            end = max(BAYS[b][1] for row in layout(aisles)[2 * k:2 * k + 2] for b in row)
            out += [(round(x0 + 0.95 * i, 3), y) for i in range(1, int((end - x0) / 0.95) + 2)]
        else:
            out += [(round((x0 + RS6_CHARGER_X[1]) / 2, 3), y), (RS6_CHARGER_X[1], y)]
    return out


# ===== 존의 모양: 로봇이 쓰는 네모들을 합친 것. 그 바깥 둘레가 펜스다 =====
GAP = 0.6                                        # 랙 뒤와 펜스 사이. 랙 밑의 P40 이 라이다로 멈추지 않을 만큼
SIDE = 0.95                                      # 랙이 없는 쪽에서 통로 중심과 펜스 사이


def areas(aisles):
    """로봇이 쓰는 네모들 (x0, x1, y0, y1)"""
    ys, rows, road = aisle_y(aisles), layout(aisles), (16.2, 18.8)
    last = RACK_D + AISLE_W / 2 + GAP                # 통로 중심에서 랙 뒤 펜스까지
    out = [(BORDER_X, 6.4, ys[0] - 3.25, ys[-1] + last), (*road, ys[0] - last, ys[-1] + last)]
    for k, y in enumerate(ys):
        out.append((6.0, road[1], y - SIDE, y + SIDE))
        for row, d in ((rows[2 * k], -1), (rows[2 * k + 1], 1)):
            west = [b for b in row if b < 5]
            out.append((6.0, BAYS[west[-1]][1] + GAP, *sorted((y, y + d * last))))
            if has_east(k, aisles):                  # RS6 가 통로 끝까지 물러날 자리를 남긴다
                end = max(BAYS[b][1] for r in rows[2 * k:2 * k + 2] for b in r) + 2.0
                out.append((road[0], end, *sorted((y, y + d * last))))
        if not has_east(k, aisles):
            out.append((road[0], 21.3, y - last, y + last))
    return out


@lru_cache
def zone(aisles):
    """(x 눈금, y 눈금, 존 안인 칸 {(i, j)}). 둘레가 막힌 빈 곳은 존 안으로 친다"""
    boxes = areas(aisles)
    xs, ys = (sorted({round(v, 3) for b in boxes for v in b[i:i + 2]}) for i in (0, 2))
    used = {(i, j) for i in range(len(xs) - 1) for j in range(len(ys) - 1)
            if any(b[0] < (xs[i] + xs[i + 1]) / 2 < b[1] and b[2] < (ys[j] + ys[j + 1]) / 2 < b[3] for b in boxes)}
    out, todo = set(), [(-1, -1)]
    while todo:
        i, j = c = todo.pop()
        if c not in out and c not in used and -1 <= i < len(xs) and -1 <= j < len(ys):
            out.add(c)
            todo += [(i + 1, j), (i - 1, j), (i, j + 1), (i, j - 1)]
    return xs, ys, {(i, j) for i in range(len(xs) - 1) for j in range(len(ys) - 1)} - out


def inside(x, y, aisles):
    xs, ys, cells = zone(aisles)
    return any(xs[i] <= x <= xs[i + 1] and ys[j] <= y <= ys[j + 1] for i, j in cells)


def outline(aisles):
    """존의 둘레를 이루는 곧은 선분들 [(시작, 끝)]"""
    xs, ys, cells = zone(aisles)
    sides = set()
    for i, j in cells:
        for cell, a, b in (((i - 1, j), (i, j), (i, j + 1)), ((i + 1, j), (i + 1, j), (i + 1, j + 1)),
                           ((i, j - 1), (i, j), (i + 1, j)), ((i, j + 1), (i, j + 1), (i + 1, j + 1))):
            if cell not in cells:
                sides.add((a, b))
    out = []
    for a, b in sorted(sides, key=lambda s: (s[0][0] != s[1][0], s[0][0] if s[0][0] == s[1][0] else s[0][1], s)):
        if out and out[-1][1] == a and (out[-1][0][0] == a[0] == b[0] or out[-1][0][1] == a[1] == b[1]):
            out[-1] = (out[-1][0], b)
        else:
            out.append((a, b))
    return [((xs[a[0]], ys[a[1]]), (xs[b[0]], ys[b[1]])) for a, b in out]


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
    points = [p for p in codes(WEST_X, west) + codes(x_east, east) if free(p, aisles)] + [dock for _, dock in P40_CHARGERS]
    lines = []
    for xs, ys in ((WEST_X, west), (x_east, east)):
        lines += [((a, y), (b, y)) for y in ys for a, b in zip(xs, xs[1:])]
        lines += [((x, a), (x, b)) for x in xs for a, b in zip(ys, ys[1:])]
    lines += [((WEST_X[-1], y), (x_east[0], y)) for y in both] + P40_CHARGERS
    return points, [s for s in lines if free(s[0], aisles) and free(s[1], aisles)]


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
        return a[1] == b[1] and any(abs(y - a[1]) < d / 2 and min(abs(a[0] - x), abs(b[0] - x)) < 0.42 + w / 2 for x, y, w, d in pillars(aisles))
    lines = [s for s in lines if not blocked(*s)]
    # PPS 와 레일 바로 옆 QR 에서 돌면 기둥이나 벽에 걸린다 (틈 0.36, 회전 반경 0.39). 동서로 곧게 지나가기만 한다
    east = {a for a, b in lines if a[0] == 0.0 and a[1] == b[1]}
    tight = {p for p in east if any(0 < abs(p[1] - y) < 0.8 for y in pps_y(aisles) + [y for _, y in docks])}
    return points, [(a, b) for a, b in lines if a[0] != b[0] or not {a, b} & tight]


def under_rack(p, aisles):
    """랙 밑인지. 토트를 든 P40 은 지나갈 수 없다"""
    return POSTS_X[0] < p[0] < POSTS_X[-1] and min(abs(p[1] - y) for y in aisle_y(aisles)) > AISLE_W / 2


def in_aisle(p, aisles):
    """랙 사이 통로(RS6 와 함께 쓰는 곳)나 동쪽 세로길인지"""
    return p[0] > POSTS_X[-1] or p[0] > POSTS_X[0] and not under_rack(p, aisles)


# P40 대기 자리: 랙 밑. 주고받는 자리(x 8.1 까지)로 가는 길을 막지 않게 안쪽에 둔다
def p40_home(aisles):
    return [(x, round(1.56 + k * PITCH, 3)) for x in (9.772, 11.642) for k in range(aisles - 1)]


RS6_STOP_X = 14.5                                # RS6 가 통로에 들어가 멈추는 자리
# RS6 는 통로에서 서쪽을 본다. 이보다 서쪽 토트를 집으면 차체가 통로 밖 P40 길까지 나온다
RS6_MIN_X = 6.88
RS6_EDGE_X = 14.6                                # RS6 가 이보다 동쪽에서 일하면 동쪽 길에 있는 RS6 와 닿을 수 있다
RS6_CLEAR_X = 10.0                               # RS6 가 이보다 동쪽이면 P40 이 통로를 써도 된다 (차체 0.9, 라이다 정지 0.6)
