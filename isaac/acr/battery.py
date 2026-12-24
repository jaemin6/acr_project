"""P40 배터리: 잔량을 계산하고, 충전하러 갈 때와 다시 일할 때를 알려 준다."""


class Battery:
    def __init__(self, cfg):
        self.cfg = cfg                  # robots.yaml 의 battery
        self.level = cfg["start"]       # 잔량 (%)

    def step(self, dt, state):
        """dt 초 동안의 변화를 잔량에 반영한다. state: "충전", "일 없음", 그 밖은 모두 일하는 중"""
        raise NotImplementedError       # TODO 1

    @property
    def low(self):
        """충전하러 가야 하는지"""
        raise NotImplementedError       # TODO 2

    @property
    def full(self):
        """다시 일해도 되는지"""
        raise NotImplementedError       # TODO 3
