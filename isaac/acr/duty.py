"""RS6 의 통로 담당: 일감은 통로에 쌓이고, 통로를 맡는 RS6 는 바뀔 수 있다.

통로는 좁아서 서로 비킬 수 없으므로 한 번에 한 대만 맡는다.
RS6 가 충전하러 가면 통로를 내놓고, 자기 통로에 일이 없는 RS6 가 그 통로를 이어받는다.
충전을 마친 RS6 는 원래 통로로 돌아가지 않고, 비어 있는 통로를 맡는다.
"""
from collections import deque


class Duty:
    def __init__(self, ys):
        self.ys = list(ys)                              # 통로 중심 y
        self.owner = dict.fromkeys(range(len(self.ys)))     # 통로 -> 맡은 RS6, 없으면 None
        self.jobs = {k: deque() for k in self.owner}    # 통로 -> 쌓인 일

    def aisle(self, name):
        """name 이 맡은 통로. 없으면 None"""
        raise NotImplementedError

    def take(self, name, k):
        """통로 k 를 맡는다. 맡고 있던 통로는 내놓는다"""
        raise NotImplementedError

    def leave(self, name):
        """맡은 통로를 내놓는다"""
        raise NotImplementedError

    def pick(self, name, y):
        """옮겨 갈 통로를 고른다. 옮길 필요가 없으면 None. y 는 로봇의 위치"""
        raise NotImplementedError
