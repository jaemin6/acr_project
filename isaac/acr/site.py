"""현장 도면(인천4 2F 로봇 구역)에서 읽은 배치. 통로 수는 configs/map.yaml 에서 정한다.

원점: x 는 작업대 바로 앞 QR, y 는 첫 번째 통로의 중심. 단위 m.
"""
from pathlib import Path

import yaml

CONFIG = Path(__file__).resolve().parent.parent / "configs" / "map.yaml"

PITCH = 3.82                                     # 통로 중심 사이의 거리


def load(path=CONFIG):
    cfg = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    n = cfg.get("aisles")
    if type(n) is not int or n < 1:
        raise ValueError(f"{path}: aisles 는 1 이상의 정수여야 합니다 ({n})")
    return cfg


def aisle_y(aisles):
    """통로 중심의 y"""
    return [round(k * PITCH, 3) for k in range(aisles)]
