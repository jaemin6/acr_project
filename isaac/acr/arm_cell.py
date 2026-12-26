"""암이 일하는 작업대: P40 이 가져온 토트에서 상자 하나를 꺼내 포장 상자에 담는다."""
from .arm import Arm
from .axes import TaskError
from .items import Contents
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
        self.contents.reset()
        self.task, self.ready = None, True               # ready: 토트에서 손을 뗐는지
        self.packed, self.picked, self.missed = [], 0, 0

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

    def take_from(self, tote):
        """P40 이 부른다. 암이 토트에서 물건을 꺼내 들고 비켜날 때까지 기다린다"""
        while self.task:                                 # 앞 토트의 물건을 아직 담는 중
            yield
        self.ready, self.tote = False, tote
        self.task = self.work(tote)
        while not self.ready:
            yield

    def work(self, tote):
        yield from self.arm.wait(SETTLE)
        loose = self.contents.release(tote)
        yield from self.arm.wait(SETTLE)
        rim = self.env.pose(tote).ExtractTranslation()[2] + self.tote_h
        item = self.arm.choose(loose, rim)
        ok = item and (yield from self.arm.pick(item, loose[item].size, rim))
        self.contents.pack(tote, taken=[item] if ok else [])
        if not ok:
            self.missed += 1
            self.log(f"{self.name}: {tote.split('/')[-1]} 에서 " + (f"상자를 집지 못함: {self.arm.why}" if item else "집을 상자가 없음"))
            self.ready = True
            yield from self.arm.rest()
            return
        size = loose[item].size
        if len(self.packed) == len(SPOTS):               # 다 찬 포장 상자는 새것으로 바꾼다
            for p in self.packed:
                self.env.stage.RemovePrim(p)
            self.packed = []
            self.log(f"{self.name}: 포장 상자 교체")
        x, y = SPOTS[len(self.packed)]
        spot = (self.pack[0] + x, self.pack[1] + y, self.pack[2] + size[2] - min(0.03, size[2] / 2) + 0.01)
        self.packed.append(item)
        self.ready = True                                # 물건은 이미 토트 위로 올라왔다
        yield from self.arm.place(spot, self.pack[2] + PACK_H)
        self.picked += 1
        self.log(f"{self.name}: {item.split('/')[-1]} 를 포장 상자에 담음 ({self.picked}개째)")
        yield from self.arm.rest()

    def recover(self):
        """문제가 생기면 손을 펴고 곧게 위로 뺀 뒤 기준 자세로 돌아간다"""
        if self.tote in self.contents.loose:
            yield from self.arm.grip(0.04)
            tip = self.arm.tip()
            yield from self.arm.line(tip, (tip[0], tip[1], max(tip[2], 1.0)), 0.0)
            self.contents.pack(self.tote)
        self.ready = True
        yield from self.arm.rest()


def make_cells(env, cfg, log):
    arms = add_arms(env.stage)
    contents = Contents(env) if arms else None
    return {n: Cell(env, n, root, contents, cfg["totes"]["size"][2], log) for n, root in arms.items()}
