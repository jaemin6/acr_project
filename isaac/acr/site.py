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
