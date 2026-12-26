"""바퀴 엔코더로 로봇의 위치를 계산하고, 바닥 QR 을 읽으면 바로잡는다 (확장 칼만 필터)."""
import math

import numpy as np

SLIP = 0.002                        # 1 m 갈 때 거리에 생기는 오차 (m)
YAW_SLIP = math.radians(0.3)        # 1 m 가거나 1 rad 돌 때 방향에 생기는 오차


class Localizer:
    def __init__(self, track, wheel_r, pose):
        self.track, self.wheel_r = track, wheel_r
        self.x, self.y, self.yaw = pose
        self.P = np.zeros((3, 3))       # x, y, 방향을 얼마나 믿을 수 있는지 (오차의 공분산)

    def step(self, left, right):
        """지난번 이후 왼쪽, 오른쪽 바퀴가 돈 각도(rad)만큼 위치를 옮긴다"""
        dl, dr = left * self.wheel_r, right * self.wheel_r
        dist, turn = (dl + dr) / 2, (dr - dl) / self.track
        mid = self.yaw + turn / 2       # 도는 중에는 처음과 끝의 중간 방향으로 간 것으로 본다
        self.x += dist * math.cos(mid)
        self.y += dist * math.sin(mid)
        self.yaw = math.remainder(self.yaw + turn, 2 * math.pi)
        # 방향이 틀어져 있으면 간 거리만큼 옆으로 벗어난다
        F = np.array([[1, 0, -dist * math.sin(mid)], [0, 1, dist * math.cos(mid)], [0, 0, 1]])
        self.P = F @ self.P @ F.T
        self.P[0, 0] += SLIP ** 2 * abs(dist)
        self.P[1, 1] += SLIP ** 2 * abs(dist)
        self.P[2, 2] += YAW_SLIP ** 2 * (abs(dist) + abs(turn))

    def correct(self, seen, pos_sd, yaw_sd):
        """QR 로 읽은 위치 seen 으로 추정 위치를 바로잡는다. sd 는 읽을 때의 오차 크기"""
        diff = np.array([seen[0] - self.x, seen[1] - self.y, math.remainder(seen[2] - self.yaw, 2 * math.pi)])
        gain = self.P @ np.linalg.inv(self.P + np.diag([pos_sd ** 2, pos_sd ** 2, yaw_sd ** 2]))
        dx, dy, dyaw = gain @ diff
        self.x, self.y = self.x + float(dx), self.y + float(dy)
        self.yaw = math.remainder(self.yaw + float(dyaw), 2 * math.pi)
        self.P = (np.eye(3) - gain) @ self.P
