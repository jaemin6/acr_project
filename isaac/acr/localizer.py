"""바퀴 엔코더로 로봇의 위치를 계산한다. 시뮬레이터가 알려 주는 위치는 쓰지 않는다."""


class Localizer:
    def __init__(self, track, wheel_r, pose):
        self.track, self.wheel_r = track, wheel_r
        self.x, self.y, self.yaw = pose

    def step(self, left, right):
        """지난번 이후 왼쪽, 오른쪽 바퀴가 돈 각도(rad)만큼 위치를 옮긴다"""
        raise NotImplementedError
