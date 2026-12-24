"""P40 충전소: 맵에 있는 위치를 읽고, 누가 쓰고 있는지 기억한다."""
from dataclasses import dataclass

CHARGERS = "/World/Zone/Chargers"


@dataclass
class Charger:
    name: str
    front: tuple        # 충전소 앞에서 방향을 돌리는 위치 (x, y)
    dock: tuple         # 충전하는 위치 (x, y). front 에서 남쪽(-90도)을 보고 들어간다
    user: str = None    # 쓰고 있거나 오고 있는 로봇


def find_chargers(env):
    return [Charger(p.GetName(), tuple(p.GetAttribute("acr:front").Get()), tuple(p.GetAttribute("acr:dock").Get()))
            for p in env.stage.GetPrimAtPath(CHARGERS).GetChildren() if p.GetAttribute("acr:dock")]
