"""프랑카 암이 토트 안의 상자를 집어 포장 상자에 넣는지 확인하는 테스트. 종료 코드: 0 = 통과, 1 = 실패

실행:  <Isaac Sim 폴더>/python.sh tools/test_arm.py [--totes 4]
  P40 대신 받침 위에 토트를 놓고, 토트마다 상자를 하나씩 집는다.
"""
import argparse
import os
import sys

parser = argparse.ArgumentParser()
parser.add_argument("--totes", type=int, default=4)
args, _ = parser.parse_known_args()

from isaacsim import SimulationApp

app = SimulationApp({"headless": True})

import math
import traceback
from pathlib import Path

import numpy as np
from pxr import Gf, UsdGeom, UsdPhysics

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from acr.arm import Arm
from acr.axes import TaskError
from acr.config import load_config
from acr.items import Contents
from acr.lifter import RAISE
from acr.scene import add_arms, build_scene
from acr.sim import IsaacEnv
from acr.site import LOW_Z, PACK_H
from acr.totes import add_tote


def main():
    cfg = load_config(ROOT / "configs" / "site.yaml", ROOT)
    cfg["totes"]["fill"], cfg["robots"] = 0.0, {}
    stage = build_scene(app, cfg)
    pps = stage.GetPrimAtPath("/World/Zone/Stations/PPS_1")
    dock, base, pack = (tuple(pps.GetAttribute(f"acr:{n}").Get()) for n in ("dock", "arm", "pack"))
    z = LOW_Z + RAISE
    stand = UsdGeom.Cube.Define(stage, "/World/Stand")      # P40 의 받침 대신
    stand.CreateSizeAttr(1.0)
    stand.AddTranslateOp().Set(Gf.Vec3d(dock[0], dock[1], z - 0.01))
    stand.AddScaleOp().Set(Gf.Vec3f(0.5, 0.3, 0.02))
    UsdPhysics.CollisionAPI.Apply(stand.GetPrim())
    env = IsaacEnv(stage, show_lidar=False)
    env.run_fast()
    root = add_arms(stage)["PPS_1"]
    arm, contents = Arm(env, root, base), Contents(env)
    env.play()
    failed = []

    def check(label, ok, text):
        print(f"[테스트] {label}: {text} | {'통과' if ok else '실패'}", flush=True)
        if not ok:
            failed.append(label)

    def run(task):
        out = None
        try:
            while True:
                next(task)
                app.update()
                arm.step(1 / 60)
        except StopIteration as end:
            out = end.value
        except TaskError as ex:
            print("[오류]", ex, flush=True)
        return out

    def still(n):
        for _ in range(n):
            app.update()
            arm.step(1 / 60)
    still(90)
    want = arm.base + np.array((0.307, 0.0, 0.487))
    off = np.linalg.norm(arm.tip() - want)
    check("기준 자세", off < 0.01, f"손끝이 계산과 {off * 1000:.1f} mm 차이")
    placed = []
    for k in range(args.totes):
        tote = add_tote(stage, f"A{k:04d}", (dock[0], dock[1], z), 10.0, yaw=90.0 if k % 2 else -90.0)
        still(30)
        loose = contents.release(tote)
        still(40)
        path = arm.choose(loose)
        size, rim = loose[path].size, z + cfg["totes"]["size"][2]
        t0 = env.time()
        ok = run(arm.pick(path, size, rim))
        print(f"[측정] {path} 크기 {[round(v * 1000) for v in size]} mm 집기 {ok}", flush=True)
        if ok:
            spot = (pack[0] + (-0.12, 0.0, 0.12)[k % 3], pack[1], pack[2] + size[2] - min(0.03, size[2] / 2) + 0.01)
            run(arm.place(spot, pack[2] + PACK_H))
            placed.append(path)
        run(arm.rest())
        p = env.pose(path).ExtractTranslation()
        inside = abs(p[0] - pack[0]) < 0.21 and abs(p[1] - pack[1]) < 0.15 and p[2] < pack[2] + PACK_H
        check(f"{k + 1}번째 토트", bool(ok) and inside, f"{env.time() - t0:.1f}초, 상자 위치 ({p[0]:.2f}, {p[1]:.2f}, {p[2]:.2f})")
        others = [p for p in loose if p != path]
        t = env.pose(tote)
        away = [p for p in others if not (abs((env.pose(p) * t.GetInverse()).ExtractTranslation()[0]) < 0.19 and abs((env.pose(p) * t.GetInverse()).ExtractTranslation()[1]) < 0.29)]
        moved = math.dist(tuple(t.ExtractTranslation())[:2], dock[:2])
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
