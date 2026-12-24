"""P40 과 RS6 의 배터리: 잔량을 계산하고, 충전하러 갈 때와 충전을 끝낼 때를 정한다.

유휴 충전: 60% 보다 적고 할 일이 없으면 5분만 충전한다
긴급 충전: 30% 보다 적으면 할 일이 있어도 먼저 충전한다. 최소 50% 까지 채운다
  - 토트를 들기 전이면 일을 돌려주고, 들고 있으면 그 토트만 내려놓고 간다
  - 충전소가 모두 찼으면 25% 까지는 일하고, 그보다 적으면 자리가 날 때까지 대기 자리에서 기다린다
기준 값은 robots.yaml 의 battery 에서 바꾼다.
"""
IDLE, URGENT = "유휴 충전", "긴급 충전"


class Battery:
    def __init__(self, cfg):
        self.cfg = cfg                  # robots.yaml 의 battery
        self.level = cfg["start"]       # 잔량 (%)

    def step(self, dt, state):
        """dt 초 동안의 변화를 잔량에 반영한다. state: "충전", "일 없음", 그 밖은 모두 일하는 중"""
        if state == "충전":
            rate = self.cfg["charge"]
        elif state == "일 없음":
            rate = -self.cfg["drain_idle"]
        else:
            rate = -self.cfg["drain_move"]
        self.level = max(0.0, min(100.0, self.level + rate * dt))

    def need(self, idle):
        """지금 해야 할 충전. idle 은 할 일이 없는지. IDLE, URGENT, 필요 없으면 None"""
        if self.level < self.cfg["urgent_low"]:      # 둘 다 해당되면 긴급이 먼저
            return URGENT
        if idle and self.level < self.cfg["idle_low"]:
            return IDLE
        return None

    def done(self, kind, seconds):
        """kind 충전을 seconds 초 동안 했을 때, 이제 끝내도 되는지"""
        if self.level >= 100.0:
            return True
        if kind == URGENT:
            return self.level >= self.cfg["urgent_full"]
        return seconds >= self.cfg["idle_time"]

    def can_work(self, charger_free):
        """새 일을 받아도 되는지. charger_free 는 비어 있는 충전소가 있는지"""
        limit = self.cfg["urgent_low"] if charger_free else self.cfg["stop_low"]
        return self.level >= limit
