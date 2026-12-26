"""시뮬레이션을 창 없이 돌리며 영상(mp4)과 README 용 움직이는 그림(gif)을 만든다. ffmpeg 가 필요하다.

실행:  <Isaac Sim 폴더>/python.sh tools/record_video.py --name 05_charging [옵션]
  --time 240            찍을 시간 (시뮬레이션 초)
  --speed 8             몇 배 빠르게 보여 줄지
  --config site.yaml    도면 맵. 화면은 site_map site_west aisle arm
  --views map west      찍을 화면. VIEWS 의 이름
  --start 80            이 시간까지는 찍지 않고 넘긴다
  --battery P40_01=29   배터리를 켜고 처음 잔량을 정한다
결과: docs/videos/<name>_<화면>.mp4, .gif
"""
import argparse
import os
import sys

parser = argparse.ArgumentParser()
parser.add_argument("--name", required=True)
parser.add_argument("--config", default="robots.yaml")
parser.add_argument("--start", type=float, default=0.0)
parser.add_argument("--time", type=float, default=240.0)
parser.add_argument("--speed", type=float, default=8.0)
parser.add_argument("--views", nargs="+", default=["map", "west"])
parser.add_argument("--battery", nargs="*", default=[])
parser.add_argument("--out", default=None, help="저장할 폴더 (기본값 docs/videos)")
args, _ = parser.parse_known_args()

from isaacsim import SimulationApp

app = SimulationApp({"headless": True})

import subprocess
import traceback
from pathlib import Path

import cv2
import numpy as np
import omni.replicator.core as rep
from pxr import UsdGeom

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from acr.config import load_config
from acr.controller import Controller
from acr.scene import build_scene
from acr.sim import IsaacEnv

# 화면 이름: (카메라 위치, 바라보는 곳)
VIEWS = {
    "map": ((1.0, -21.0, 23.0), (6.2, 3.8, 0.0)),        # 창고 전체
    "west": ((-12.0, -10.5, 10.5), (-3.5, 0.9, 0.0)),        # P40 구역: 입고, PPS, 충전소
    "east": ((25.0, -8.0, 9.0), (15.5, 4.0, 0.5)),        # RS6 구역: 통로 끝, 충전소
    "site_map": ((13.0, -21.0, 29.0), (12.2, 7.6, 0.0)),    # 도면 맵 전체
    "site_west": ((-9.0, 1.0, 9.5), (2.2, 11.0, 0.0)),    # 도면 맵의 작업대와 레일, P40 구역
    "aisle": ((26.6, 3.82, 3.0), (17.0, 3.82, 1.5)),      # 도면 맵 두 번째 통로의 RS6
    "arm": ((-2.9, 7.25, 2.5), (-0.35, 5.40, 0.95)),        # 두 번째 작업대의 프랑카 암
}
HIDE = ("Wall_S", "Wall_W", "Wall_E")     # 카메라를 가리는 벽. 화면에서만 숨기고 라이다에는 그대로 보인다
SIZE, FPS = (1280, 720), 20
GIF_W, GIF_FPS, GIF_SEC = 640, 10, 15     # README 에 올릴 수 있게 앞부분만 작게 만든다


def ffmpeg(*options, **kw):
    return subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", *map(str, options)], **kw)


def main():
    cfg = load_config(ROOT / "configs" / args.config, ROOT)
    for item in args.battery:
        n, level = item.split("=")
        cfg["battery"]["enabled"] = True
        cfg["robots"][n]["battery"] = {"start": float(level)}
    out = Path(args.out) if args.out else ROOT / "docs" / "videos"
    out.mkdir(parents=True, exist_ok=True)
    stage = build_scene(app, cfg)
    for n in HIDE:
        wall = stage.GetPrimAtPath("/World/Zone/" + n)
        if wall:
            UsdGeom.Imageable(wall).MakeInvisible()
    env = IsaacEnv(stage, show_lidar=False)
    if hasattr(env, "run_fast"):        # 예전 커밋을 찍을 때는 없을 수 있다
        env.run_fast()
    ctl = Controller(env, cfg)

    env.play()
    every = max(1, round(60 * args.speed / FPS))      # 물리는 1초에 60번
    while env.time() < args.start:           # 카메라가 없으면 훨씬 빠르다. 그래서 여기까지 온 뒤에 카메라를 만든다
        app.update()
        ctl.update()
    cams = {}
    for v in args.views:
        product = rep.create.render_product(rep.create.camera(position=VIEWS[v][0], look_at=VIEWS[v][1]), SIZE)
        rgb = rep.AnnotatorRegistry.get_annotator("rgb")
        rgb.attach([product])
        path = out / f"{args.name}_{v}.mp4"
        writer = ffmpeg("-f", "rawvideo", "-pix_fmt", "rgb24", "-s", "{}x{}".format(*SIZE), "-r", FPS, "-i", "-",
                        "-c:v", "libx264", "-crf", 26, "-pix_fmt", "yuv420p", "-movflags", "+faststart", path,
                        stdin=subprocess.PIPE)
        cams[v] = (rgb, writer, path)
    for _ in range(30):         # 재질과 조명이 모두 올라올 때까지
        app.update()
        ctl.update()
    rep.orchestrator.step(rt_subframes=2)     # 한 번 불러야 그림이 들어오기 시작한다
    env.play()                                # 위에서 멈춘 시간을 다시 흐르게 한다

    frame, saved, dark = 0, 0, 0
    while env.time() < args.start + args.time:
        app.update()
        ctl.update()
        frame += 1
        if frame % every:
            continue
        for rgb, writer, _ in cams.values():
            img = np.ascontiguousarray(rgb.get_data()[:, :, :3])
            dark += img.mean() < 5
            cv2.putText(img, f"{env.time():.0f} s  (x{every * FPS / 60:.0f})", (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 0, 0), 5)
            cv2.putText(img, f"{env.time():.0f} s  (x{every * FPS / 60:.0f})", (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (255, 255, 255), 2)
            writer.stdin.write(img.tobytes())
        saved += 1
    failed = dark > 0
    for v, (_, writer, path) in cams.items():
        writer.stdin.close()
        failed |= writer.wait() != 0
        gif = path.with_suffix(".gif")
        failed |= ffmpeg("-t", GIF_SEC, "-i", path, "-vf", f"fps={GIF_FPS},scale={GIF_W}:-1:flags=lanczos,split[a][b];"
                         "[a]palettegen=max_colors=96[p];[b][p]paletteuse=dither=bayer:bayer_scale=5", gif).wait() != 0
        print(f"[영상] {path.name} {path.stat().st_size / 1e6:.1f} MB, {gif.name} {gif.stat().st_size / 1e6:.1f} MB")
    mission = getattr(ctl, "mission", None)
    print(f"[영상] {saved}장, 까만 화면 {dark}장, 처리 {mission and mission.count} | {'실패' if failed else '저장함'}")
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
