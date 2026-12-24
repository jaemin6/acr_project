"""P40 교통 정리: 길을 구간으로 나누고, 예약한 로봇만 구간에 들어가게 한다.

P40 은 라이다로 앞을 보고 멈출 수는 있지만 누가 비킬지는 정하지 못한다.
그래서 움직이기 전에 앞 구간을 예약하고, 못 받으면 지금 자리에서 기다린다.
"""


class Traffic:
    def __init__(self):
        self.owner = {}            # 구간 -> 예약한 로봇 이름

    def path(self, start, goal):
        """start 에서 goal 까지 지나갈 구간 목록"""
        raise NotImplementedError

    def reserve(self, name, cells):
        """cells 를 모두 예약한다. 하나라도 남이 쓰고 있으면 아무것도 잡지 않고 False"""
        raise NotImplementedError

    def release(self, name, keep=()):
        """keep 을 뺀 나머지 구간을 놓는다"""
        raise NotImplementedError
