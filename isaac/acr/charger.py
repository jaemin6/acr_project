"""충전소: 맵에 있는 위치를 읽고, 누가 쓰고 있는지 기억한다."""
import math
from dataclasses import dataclass

from .battery import IDLE

CHARGERS = "/World/Zone/Chargers"


@dataclass
class Charger:
    name: str
    kind: str           # 쓸 수 있는 로봇 종류 ("p40", "rs6")
    front: tuple        # 들어가기 전에 방향을 맞추는 위치 (x, y)
    dock: tuple         # 충전하는 위치 (x, y). front 에서 곧장 들어간다
    user: str = None    # 쓰고 있거나 오고 있는 로봇
    reason: str = None  # 유휴 충전인지 긴급 충전인지


def find_chargers(env):
    return [Charger(p.GetName(), p.GetAttribute("acr:kind").Get(), tuple(p.GetAttribute("acr:front").Get()), tuple(p.GetAttribute("acr:dock").Get()))
            for p in env.stage.GetPrimAtPath(CHARGERS).GetChildren() if p.GetAttribute("acr:dock")]


def find_free(chargers, kind, reason, idle_max, pos):
    """kind 로봇이 reason 충전에 쓸 수 있는 가장 가까운 충전소. 없으면 None"""
    mine = [c for c in chargers if c.kind == kind]
    if reason == IDLE and sum(c.user is not None and c.reason == IDLE for c in mine) >= idle_max:
        return None
    return min((c for c in mine if c.user is None), default=None, key=lambda c: math.dist(c.front, pos))
