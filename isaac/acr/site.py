"""현장 도면(인천4 2F 로봇 구역)에서 읽은 바닥 QR 위치. 통로 수는 configs/map.yaml 에서 정한다.

도면에서는 QR 이 칸 가운데에 있지만, 현장 바닥에는 QR 끼리 잇는 선을 그려 QR 이 꼭짓점에 있다.
원점: x 는 작업대 바로 앞 QR, y 는 첫 번째 통로의 중심. 단위 m.
"""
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


def bay_slots(i, low=False):
    """i 번째 랙 칸에 놓는 토트 중심의 x"""
    a, b = POSTS_X[i], POSTS_X[i + 1]
    pitch = LOW_PITCH if low else TOTE_PITCH
    n = int((b - a - POST - 0.40) / pitch + 1e-6) + 1
    return [round((a + b) / 2 + (k - (n - 1) / 2) * pitch, 3) for k in range(n)]
