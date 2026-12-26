"""프랑카 암이 토트 안의 상자를 집어 포장 상자에 넣는지 확인하는 테스트. 종료 코드: 0 = 통과, 1 = 실패

실행:  <Isaac Sim 폴더>/python.sh tools/test_arm.py [--totes 4]
  P40 대신 받침 위에 토트를 놓고, 토트마다 상자를 하나씩 집는다.
"""
import argparse
import os
import sys

parser = argparse.ArgumentParser()
parser.add_argument("--totes", type=int, default=4)
parser.add_argument("--all", action="store_true", help="모든 물건 배치를 양쪽 방향으로, 토트를 조금씩 어긋나게 놓고 집는다")
parser.add_argument("--p40", action="store_true", help="받침 대신 실제 P40 이 토트를 들고 있게 한다. 토트마다 방향을 바꿔 선다")
parser.add_argument("--seed", type=int, default=0)
args, _ = parser.parse_known_args()

from isaacsim import SimulationApp

app = SimulationApp({"headless": True})

import math
import random
import traceback
from pathlib import Path

import numpy as np
from pxr import Gf, UsdGeom, UsdPhysics

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from acr.arm import Arm
from acr.axes import TaskError
from acr.config import load_config
from acr.arm_cell import SPOTS
from acr.items import KINDS, Contents, kind_of
from acr.lifter import RAISE, Lifter
from acr.robot import Robot
from acr.scene import add_arms, build_scene
from acr.sim import IsaacEnv
from acr.site import LOW_Z, PACK_H, PITCH
from acr.totes import add_tote


def main():
    cfg = load_config(ROOT / "configs" / "site.yaml", ROOT)
    cfg["totes"]["fill"] = 0.0
    cfg["robots"] = {"P40_01": dict(type="p40", start=[0.0, PITCH, 180], route=[])} if args.p40 else {}
    stage = build_scene(app, cfg)
    pps = stage.GetPrimAtPath("/World/Zone/Stations/PPS_1")
    dock, base, pack = (tuple(pps.GetAttribute(f"acr:{n}").Get()) for n in ("dock", "arm", "pack"))
    z = LOW_Z + RAISE
    if not args.p40:
        stand = UsdGeom.Cube.Define(stage, "/World/Stand")      # P40 의 받침 대신
        stand.CreateSizeAttr(1.0)
        stand.AddTranslateOp().Set(Gf.Vec3d(dock[0], dock[1], z - 0.01))
        stand.AddScaleOp().Set(Gf.Vec3f(0.5, 0.3, 0.02))
        UsdPhysics.CollisionAPI.Apply(stand.GetPrim())
    env = IsaacEnv(stage, show_lidar=False)
    env.run_fast()
    bot = Robot(env, "P40_01", cfg["types"]["p40"], [], cfg["settings"]) if args.p40 else None
    lift, clock = Lifter(env, bot.root) if bot else None, [0.0]
    root = add_arms(stage)["PPS_1"]
    arm, contents = Arm(env, root, base), Contents(env)
    env.play()
    failed = []

    def check(label, ok, text):
        print(f"[테스트] {label}: {text} | {'통과' if ok else '실패'}", flush=True)
        if not ok:
            failed.append(label)

    def tick():
        app.update()
        arm.step(1 / 60)
        clock[0] += 1 / 60
        if bot:
            bot.step(1 / 60, clock[0])
            lift.step(1 / 60)

    def where(tote):
        m = env.pose(tote)
        up = math.degrees(math.acos(min(1.0, m.TransformDir(Gf.Vec3d(0, 0, 1))[2])))
        return tuple(round(v, 3) for v in (*m.ExtractTranslation(), up, *(bot.true_pose()[:2] if bot else ())))

    def turn_to(yaw):
        """P40 이 받침을 내리고 돌아선 뒤 다시 든다"""
        yield from lift.raise_to(0.0)
        yield from bot.face(yaw)
        yield from lift.raise_to(z)

    def run(task):
        out = None
        try:
            while True:
                next(task)
                tick()
        except StopIteration as end:
            out = end.value
        except TaskError as ex:
            print("[오류]", ex, flush=True)
        return out

    def still(n):
        for _ in range(n):
            tick()
    still(90)
    want = arm.base + np.array((0.307, 0.0, 0.487))
    off = np.linalg.norm(arm.tip() - want)
    check("기준 자세", off < 0.01, f"손끝이 계산과 {off * 1000:.1f} mm 차이")
    placed, rng = [], random.Random(args.seed)
    # 배치마다 방향 수만큼 토트 이름을 찾는다. 포장한 물건과 이름이 겹치지 않게 모두 다른 토트로 한다
    names = {k: [n for i in range(2000) if kind_of(n := f"A{i:04d}") == k] for k in range(KINDS)}
    jobs = [(names[k][2 * args.seed + j], side) for k in range(KINDS) for j, side in enumerate((90.0, -90.0))] if args.all else [
        (f"A{k:04d}", 90.0 if k % 2 else -90.0) for k in range(args.totes)]
    for k, (name, side) in enumerate(jobs):
        # P40 이 싣고 온 토트처럼 위치 15 mm, 방향 1.5도까지 어긋나게 놓는다
        dx, dy, turn = (rng.uniform(-0.015, 0.015), rng.uniform(-0.015, 0.015), rng.uniform(-1.5, 1.5)) if args.all else (0, 0, 0)
        if len(placed) == len(SPOTS):                    # 다 찬 포장 상자는 비운다
            for p in placed:
                stage.RemovePrim(p)
            placed = []
        facing = math.pi if (k + k // 2 + args.seed) % 2 else 0.0
        if bot:
            bot.run(turn_to(facing))
            while bot.task:
                tick()
            p = env.pose(lift.plate).ExtractTranslation()
            print(f"[측정] P40 방향 {math.degrees(facing):.0f}도, 받침 ({p[0]:.3f}, {p[1]:.3f})", flush=True)
        tote = add_tote(stage, name, (dock[0] + dx, dock[1] + dy, z + 0.002), 10.0, yaw=side + turn)
        at = (dock[0] + dx, dock[1] + dy)
        still(30)
        trail = [where(tote)]                            # 토트가 언제 움직이는지: 놓은 뒤, 물건을 푼 뒤, 집은 뒤, 담은 뒤
        loose = contents.release(tote)
        still(40)
        trail.append(where(tote))
        rim = env.pose(tote).ExtractTranslation()[2] + cfg["totes"]["size"][2]
        path = arm.choose(loose, rim)
        size = loose[path].size
        t0 = env.time()
        ok = run(arm.pick(path, size, rim))
        print(f"[측정] {path} 크기 {[round(v * 1000) for v in size]} mm 배치 {kind_of(tote)} 방향 {side:.0f} 집기 {ok} {'' if ok else arm.why}", flush=True)
        trail.append(where(tote))
        if ok:
            x, y = SPOTS[len(placed)]
            spot = (pack[0] + x, pack[1] + y, pack[2] + size[2] - min(0.03, size[2] / 2) + 0.01)
            run(arm.place(spot, pack[2] + PACK_H))
            placed.append(path)
        run(arm.rest())
        trail.append(where(tote))
        print(f"[측정] 토트 (x, y, z, 기운 각도; P40 x, y): {trail}", flush=True)
        p = env.pose(path).ExtractTranslation()
        inside = abs(p[0] - pack[0]) < 0.21 and abs(p[1] - pack[1]) < 0.15 and p[2] < pack[2] + PACK_H
        check(f"{k + 1}번째 토트", bool(ok) and inside, f"{env.time() - t0:.1f}초, 상자 위치 ({p[0]:.2f}, {p[1]:.2f}, {p[2]:.2f})")
        others = [p for p in loose if p != path]
        t = env.pose(tote)
        away = [p for p in others if not (abs((env.pose(p) * t.GetInverse()).ExtractTranslation()[0]) < 0.19 and abs((env.pose(p) * t.GetInverse()).ExtractTranslation()[1]) < 0.29)]
        moved = math.dist(tuple(t.ExtractTranslation())[:2], at)
        check("나머지 물건과 토트", not away and moved < 0.01, f"토트 밖으로 나간 물건 {away}, 토트가 밀린 거리 {moved * 1000:.1f} mm")
        contents.pack(tote, taken=placed)
        stage.RemovePrim(tote)
        still(5)
    return 1 if failed else 0


if __name__ == "__main__":
    code = 1
    try:
        code = main()
    except Exception:
        traceback.print_exc()
    sys.stdout.flush()
    sys.stderr.flush()
    os._exit(code)
