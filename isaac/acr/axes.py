"""리프트, 포크처럼 목표 위치로 움직이는 축들의 공통 기능.

오래 걸리는 동작은 제너레이터로 만든다. 매 프레임 한 번씩 이어서 실행된다.
"""
import math


class TaskError(RuntimeError):
    """작업을 계속할 수 없을 때. 로봇은 그 자리에 멈춘다"""


class Axes:
    AXES = {}        # 이름: (최대 속도, 가속도). 단위는 m, rad, 초
    TOL = {}         # 이름: 도착으로 보는 오차
    HOME = {}        # 이름: 처음 위치
    TIMEOUT = 25.0   # 한 동작의 제한 시간 (초)

    def __init__(self, env, root):
        self.env, self.root, self.base = env, root, root + "/base_link"
        self.name = root.split("/")[-1]
        self.home()

    def home(self):
        self.cmd, self.goal = dict(self.HOME), dict(self.HOME)
        self.vel = dict.fromkeys(self.HOME, 0.0)
        self.t = 0.0
        self.write()

    def write(self):
        raise NotImplementedError

    def actual(self):
        raise NotImplementedError

    def rel(self, path, ref):
        return self.env.pose(path) * self.env.pose(ref).GetInverse()

    def step(self, dt):
        self.t += dt
        for k, (vmax, acc) in self.AXES.items():
            self.ramp(k, vmax, acc, dt)
        self.write()

    def ramp(self, k, vmax, acc, dt):
        """부드럽게 가속하고 목표 앞에서 감속한다. 급하게 움직이면 반동으로 차체가 틀어진다"""
        d = self.goal[k] - self.cmd[k]
        want = math.copysign(min(vmax, math.sqrt(2 * acc * abs(d))), d)
        v = self.vel[k] + max(-acc * dt, min(acc * dt, want - self.vel[k]))
        if abs(d) <= max(abs(v) * dt, 1e-6) and abs(v) <= 2 * acc * dt:
            self.cmd[k], self.vel[k] = self.goal[k], 0.0
        else:
            self.cmd[k], self.vel[k] = self.cmd[k] + v * dt, v

    def hold(self):
        """지금 위치에 멈춘다"""
        self.goal = dict(self.cmd)

    def move(self, **goal):
        """목표까지 움직이고 실제로 도착할 때까지 기다린다"""
        self.goal.update(goal)
        t0 = self.t
        while True:
            yield
            if all(abs(self.cmd[k] - self.goal[k]) < 1e-9 for k in goal):
                now = self.actual()
                off = {k: abs(math.remainder(now[k] - self.goal[k], 2 * math.pi) if k == "rotate"
                              else now[k] - self.goal[k]) for k in goal if k in now}
                if all(v < self.TOL[k] for k, v in off.items()):
                    return
            if self.t - t0 > self.TIMEOUT:
                raise TaskError(f"{goal} 에 도착하지 못했습니다 (실제 {self.actual()})")

    def wait(self, sec):
        t0 = self.t
        while self.t - t0 < sec:
            yield
