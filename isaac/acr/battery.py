"""P40 배터리: 잔량을 계산하고, 충전하러 갈 때와 충전을 끝낼 때를 정한다.

유휴 충전: 60% 보다 적고 할 일이 없으면 5분만 충전한다
긴급 충전: 30% 보다 적으면 할 일이 있어도 먼저 충전한다. 최소 50% 까지 채운다
기준 값은 robots.yaml 의 battery 에서 바꾼다.
"""
IDLE, URGENT = "유휴 충전", "긴급 충전"


class Battery:
    def __init__(self, cfg):
        self.cfg = cfg                  # robots.yaml 의 battery
        self.level = cfg["start"]       # 잔량 (%)

    def step(self, dt, state):
        """dt 초 동안의 변화를 잔량에 반영한다. state: "충전", "일 없음", 그 밖은 모두 일하는 중"""
        raise NotImplementedError       # TODO 1

    def need(self, idle):
        """지금 해야 할 충전. idle 은 할 일이 없는지. IDLE, URGENT, 필요 없으면 None"""
        raise NotImplementedError       # TODO 2

    def done(self, kind, seconds):
        """kind 충전을 seconds 초 동안 했을 때, 이제 끝내도 되는지"""
        raise NotImplementedError       # TODO 3
