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
        return next((k for k, n in self.owner.items() if n == name), None)

    def take(self, name, k):
        """통로 k 를 맡는다. 맡고 있던 통로는 내놓는다"""
        if self.owner[k] not in (None, name):
            raise ValueError(f"통로 {k + 1} 은 {self.owner[k]} 이 맡고 있습니다")
        self.leave(name)
        self.owner[k] = name

    def leave(self, name):
        """맡은 통로를 내놓는다"""
        k = self.aisle(name)
        if k is not None:
            self.owner[k] = None

    def pick(self, name, y):
        """옮겨 갈 통로를 고른다. 옮길 필요가 없으면 None. y 는 로봇의 위치"""
        mine = self.aisle(name)
        if mine is not None and self.jobs[mine]:
            return None
        # 맡은 통로가 있으면 일이 쌓인 빈 통로로만, 없으면(충전을 마친 뒤) 일이 없는 빈 통로로도 간다
        free = [k for k, n in self.owner.items() if n is None and (self.jobs[k] or mine is None)]
        return min(free, default=None, key=lambda k: (-len(self.jobs[k]), abs(self.ys[k] - y)))
