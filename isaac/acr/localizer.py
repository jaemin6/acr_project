"""바퀴 엔코더로 로봇의 위치를 계산한다. 시뮬레이터가 알려 주는 위치는 쓰지 않는다."""
import math


class Localizer:
    def __init__(self, track, wheel_r, pose):
        self.track, self.wheel_r = track, wheel_r
        self.x, self.y, self.yaw = pose

    def step(self, left, right):
        """지난번 이후 왼쪽, 오른쪽 바퀴가 돈 각도(rad)만큼 위치를 옮긴다"""
        dl, dr = left * self.wheel_r, right * self.wheel_r
        dist, turn = (dl + dr) / 2, (dr - dl) / self.track
        mid = self.yaw + turn / 2       # 도는 중에는 처음과 끝의 중간 방향으로 간 것으로 본다
        self.x += dist * math.cos(mid)
        self.y += dist * math.sin(mid)
        self.yaw = math.remainder(self.yaw + turn, 2 * math.pi)

    def correct(self, seen, pos_sd, yaw_sd):
        """QR 로 읽은 위치 seen 으로 추정 위치를 바로잡는다. sd 는 읽을 때의 오차 크기"""
        raise NotImplementedError
