"""암이 일하는 작업대: P40 이 가져온 토트에서 주문한 개수만큼 꺼내 포장 상자에 담는다."""
from .arm import Arm
from .axes import TaskError
from .scene import add_arms
from .site import PACK_H

SPOTS = [(x, y) for y in (-0.06, 0.06) for x in (-0.13, 0.0, 0.13)]      # 포장 상자 안에서 물건을 놓을 자리
SETTLE = 0.4           # 토트가 멈춘 뒤 물건이 가라앉기를 기다리는 시간 (초)


class Cell:
    def __init__(self, env, name, root, contents, tote_h, log):
        prim = env.stage.GetPrimAtPath(f"/World/Zone/Stations/{name}")
        self.env, self.name, self.contents, self.tote_h, self.log = env, name, contents, tote_h, log
        self.pack = tuple(prim.GetAttribute("acr:pack").Get())
        self.arm = Arm(env, root, prim.GetAttribute("acr:arm").Get())
        self.reset()

    def reset(self):
        self.arm.home()
        self.task, self.ready, self.got = None, True, 0   # ready: 토트에서 손을 뗐는지, got: 방금 토트에서 꺼낸 개수
        self.packed, self.taken = [], []                 # 포장 상자에 담은 물건, 지금 토트에서 꺼낸 물건
        self.picked = self.missed = 0

    def step(self, dt):
        if self.task:
            try:
                next(self.task)
            except StopIteration:
                self.task = None
            except TaskError as ex:
                self.log(f"{self.name}: 암 작업 중단, {ex}")
                self.missed += 1
                self.task = self.recover()
        self.arm.step(dt)

    def take_from(self, tote, n):
        """P40 이 부른다. 암이 토트에서 물건 n 개를 꺼내고, 마지막 것을 들어 비켜날 때까지 기다린다. 꺼낸 개수를 돌려준다.
        먼 쪽 줄은 암이 닿지 않아 n 개보다 적을 수 있다. 그때는 P40 이 반대로 돌아서서 다시 부른다"""
        while self.task:                                 # 앞 토트의 물건을 아직 담는 중
            yield
        self.ready, self.tote = False, tote
        self.task = self.work(tote, n)
        while not self.ready:
            yield
        return self.got

    def work(self, tote, n):
        yield from self.arm.wait(SETTLE)
        loose = self.contents.release(tote)
        n = min(n, len(loose))
        yield from self.arm.wait(SETTLE)
        rim = self.env.pose(tote).ExtractTranslation()[2] + self.tote_h
        for k in range(1, n + 1):
            item = self.arm.choose({p: i for p, i in loose.items() if p not in self.taken}, rim)
            if not item:
                break
            if not (yield from self.arm.pick(item, loose[item].size, rim)):
                self.missed += 1
                self.log(f"{self.name}: {tote.split('/')[-1]} 에서 물건을 집지 못함: {self.arm.why}")
                break
            self.taken.append(item)
            if k == n:
                self.leave()                             # 마지막 물건은 이미 토트 위로 올라왔다
            yield from self.put(item, loose[item].size)
        if not self.ready:
            self.leave()
        yield from self.arm.rest()

    def put(self, item, size):
        """들고 있는 물건을 포장 상자의 다음 자리에 놓는다. 다 찬 상자는 새것으로 바꾼다"""
        if len(self.packed) == len(SPOTS):
            for p in self.packed:
                self.env.stage.RemovePrim(p)
            self.packed = []
            self.log(f"{self.name}: 포장 상자 교체")
        x, y = SPOTS[len(self.packed)]
        self.packed.append(item)
        yield from self.arm.place((self.pack[0] + x, self.pack[1] + y, self.pack[2]), size, self.pack[2] + PACK_H)
        self.picked += 1
        self.log(f"{self.name}: {item.split('/')[-1]} 를 포장 상자에 담음 ({self.picked}개째)")

    def leave(self):
        """토트에 남은 물건을 다시 붙이고 P40 을 보낸다"""
        self.contents.pack(self.tote, taken=self.taken)
        self.got, self.taken, self.ready = len(self.taken), [], True

    def recover(self):
        """문제가 생기면 물건을 놓고 곧게 위로 뺀 뒤 기준 자세로 돌아간다"""
        self.arm.release()
        tip = self.arm.tip()
        yield from self.arm.line(tip, (tip[0], tip[1], max(tip[2], 1.05)), 0.0)
        if not self.ready:
            self.leave()
        yield from self.arm.rest()


def make_cells(env, cfg, log, contents):
    arms = add_arms(env.stage)
    return {n: Cell(env, n, root, contents, cfg["totes"]["size"][2], log) for n, root in arms.items()}
