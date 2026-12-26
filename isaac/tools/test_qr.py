"""로봇이 다니는 모든 길에 QR 이 충분한지 확인한다. 물리는 돌리지 않는다.

실행:  <Isaac Sim 폴더>/python.sh tools/test_qr.py [--map 맵.usd]
  Mission 의 실제 이동 코드를 가짜 로봇으로 돌려 지나간 길을 모은다.
  - 도는 자리에는 읽을 수 있는 거리 안에 QR 이 있어야 한다 (꼭짓점에서 돈다)
  - 정확히 서는 자리는 가장 가까운 QR 에서 반 칸보다 멀면 안 된다. 그 사이는 바퀴로만 위치를 계산한다
  - 직선으로 가는 동안 QR 사이가 한 칸을 넘으면 안 된다
종료 코드: 0 = 모두 통과, 1 = 실패 있음
"""
import argparse
import math
import os
import sys
from pathlib import Path
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
parser = argparse.ArgumentParser()
parser.add_argument("--map", default=str(ROOT / "assets/env/warehouse_map.usd"))
args, _ = parser.parse_known_args()
try:
    from pxr import Usd
except ImportError:
    from isaacsim import SimulationApp
    app = SimulationApp({"headless": True})
    from pxr import Usd

import yaml

from acr.charger import find_chargers
from acr.duty import Duty
from acr.grid import CELL
from acr.mission import AISLE_X, RS6_AHEAD, RS6_GAP, SWAP_BAYS, Mission
from acr.qr import READ_R, find_qr
from acr.station import find_stations
from acr.totes import read_slots
from acr.traffic import Traffic

GAP = max(CELL) + 0.01          # QR 사이 최대 거리
HALF = max(CELL) / 2            # 정확히 서는 자리에서 QR 까지 최대 거리


class Bot:
    """목표로 바로 옮겨 가며 지나간 직선과 멈춘 자리를 적는 로봇"""

    def __init__(self, name, x, y):
        self.name, self.pos, self.legs, self.stops, self.turns = name, (x, y), set(), set(), set()

    def pose2d(self):
        return (*self.pos, 0.0)

    def move(self, x, y):
        new = (round(x, 3), round(y, 3))
        if math.dist(self.pos, new) > 0.03:
            self.legs.add((self.pos, new))
        self.pos = new
        yield

    def go(self, x, y, vmax=None):
        self.turns.add(self.pos)
        yield from self.move(x, y)

    def line(self, x, y, yaw, vmax=None, safe=True, tol=0.004):
        yield from self.move(x, y)
        if not safe:
            self.stops.add(self.pos)

    def face(self, yaw):
        self.turns.add(self.pos)
        yield


def nothing(*a, **k):
    yield


def mission(stage, cfg):
    m = Mission.__new__(Mission)
    m.env = SimpleNamespace(stage=stage)
    m.slots = read_slots(stage, cfg["totes"])
    m.aisles = list(stage.GetPrimAtPath("/World/Zone").GetAttribute("acr:aisles").Get())
    m.stations, m.chargers = find_stations(m.env), find_chargers(m.env)
    m.duty, m.traffic, m.road = Duty(m.aisles), Traffic(), Traffic(RS6_GAP, RS6_AHEAD)
    m.zone = dict.fromkeys(range(len(m.aisles)))
    m.waiting = {k: [] for k in m.zone}
    m.served, m.inside, m.blocked, m.queue, m.home, m.state, m.battery, m.t = set(), {}, {}, {}, {}, {}, {}, 0.0
    m.fill = nothing
    m.log = lambda text: None
    return m


def run(task):
    for i, _ in enumerate(task):
        assert i < 1000, "끝나지 않음"


def p40_roads(m, homes):
    """대기 자리, 랙, 작업 구역, 충전소를 모두 서로 오간다"""
    lift = SimpleNamespace(raise_to=nothing, check=lambda tote: None)
    bot = Bot("P40", *homes[0])
    m.home[bot.name] = homes[0]
    low = [s for s in m.slots.values() if s.level == 1 and s.bay <= SWAP_BAYS]
    places = ([lambda s=s: m.p40_visit(bot, lift, s, "", False) for s in low + m.stations]
              + [lambda c=c: m.p40_charge(bot, c) for c in m.chargers if c.kind == "p40"]
              + [lambda h=h: m.p40_trip(bot, h) for h in homes])
    for a in places:
        for b in places:
            run(a())
            run(b())
    bot.turns.update(homes)
    return bot


def rs6_roads(m, fork_x):
    """통로 안의 모든 보관 위치에 서고, 모든 통로와 충전소를 오간다"""
    fork = SimpleNamespace(cmd={"lift": 0.0}, move=nothing)
    bot = Bot("RS6", AISLE_X, round(m.aisles[0], 3))
    for k, y in enumerate(m.aisles):
        run(m.rs6_road(bot, fork, y, AISLE_X, 0.0, None))
        for x in sorted({round(s.pos[0] - fork_x, 3) for s in m.slots.values()}):
            run(bot.line(x, y, 0.0, safe=False))
        run(bot.line(AISLE_X, y, 0.0))
        for c in (c for c in m.chargers if c.kind == "rs6"):
            run(m.rs6_charge(bot, fork, 0.0, c))
            run(m.rs6_road(bot, fork, y, AISLE_X, 0.0, None))
    return bot


def gap(leg, points):
    """직선으로 가는 동안 QR 을 못 읽는 가장 긴 거리"""
    (x0, y0), (x1, y1) = leg
    n = math.dist(*leg)
    ux, uy = (x1 - x0) / n, (y1 - y0) / n
    on = [(px - x0) * ux + (py - y0) * uy for px, py in points if abs((py - y0) * ux - (px - x0) * uy) <= READ_R]
    on = [0.0] + sorted(a for a in on if 0 < a < n) + [n]
    return max(b - a for a, b in zip(on, on[1:]))


def main():
    cfg = yaml.safe_load((ROOT / "configs/robots.yaml").read_text(encoding="utf-8"))
    stage = Usd.Stage.Open(args.map)
    points = find_qr(stage)
    near = min(math.dist(a, b) for i, a in enumerate(points) for b in points[:i])
    print(f"[테스트] QR {len(points)}개, 가장 가까운 두 QR 사이 {near:.2f} m")
    rs6 = Usd.Stage.Open(str(ROOT / cfg["types"]["rs6"]["usd"]))
    fork_x = rs6.GetPrimAtPath("/World/RS6/fork_rotate").GetAttribute("xformOp:translate").Get()[0]
    homes = [tuple(r["start"][:2]) for r in cfg["robots"].values() if r["type"] == "p40"]
    m = mission(stage, cfg)
    failed = near <= READ_R
    for bot in (p40_roads(m, homes), rs6_roads(m, fork_x)):
        for what, places, limit in (("도는 자리", bot.turns, READ_R), ("정확히 서는 자리", bot.stops, HALF)):
            off = {s: min(math.dist(s, p) for p in points) for s in places}
            bad = sorted(s for s, d in off.items() if d > limit)
            failed |= bool(bad)
            print(f"[테스트] {bot.name} {what} {len(off)}곳: QR 까지 최대 {max(off.values()):.2f} m, "
                  f"{limit:.2f} m 넘는 곳 {len(bad)} {bad[:5]} | {'실패' if bad else '통과'}")
        gaps = {leg: gap(leg, points) for leg in bot.legs}
        bad = sorted(leg for leg, g in gaps.items() if g > GAP)
        failed |= bool(bad)
        print(f"[테스트] {bot.name} 직선 {len(gaps)}개: QR 사이 최대 {max(gaps.values()):.2f} m, "
              f"한 칸 넘는 곳 {len(bad)} {bad[:5]} | {'실패' if bad else '통과'}")
    return 1 if failed else 0


if __name__ == "__main__":
    code = 1
    try:
        code = main()
    finally:
        sys.stdout.flush()
        sys.stderr.flush()
        if "app" in globals():
            os._exit(code)
    sys.exit(code)
