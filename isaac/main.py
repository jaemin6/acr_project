"""ACR 시뮬레이션 실행 파일.

실행:  <Isaac Sim 폴더>/python.sh main.py     (pip 설치라면 python main.py)
설정:  configs/site.yaml (도면 맵). 옛 맵은 --config robots.yaml
"""
import argparse

parser = argparse.ArgumentParser()
parser.add_argument("--config", default="site.yaml", help="configs 폴더의 설정 파일. 옛 맵은 robots.yaml")
parser.add_argument("--ros", action="store_true", help="ROS 2 로 상태를 내보내고 명령을 받는다 (acr/ros.py)")
parser.add_argument("--headless", action="store_true", help="화면 없이 실행")
args, _ = parser.parse_known_args()

from isaacsim import SimulationApp

app = SimulationApp({"headless": args.headless, "width": 1280, "height": 720})

# 아래 모듈은 Isaac Sim 이 켜진 뒤에만 불러올 수 있다
import sys
import time
import traceback
from pathlib import Path

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))

from acr.config import load_config
from acr.controller import Controller
from acr.scene import build_scene
from acr.sim import IsaacEnv


def run():
    cfg = load_config(ROOT / "configs" / args.config, ROOT)
    if args.ros:
        from isaacsim.core.utils.extensions import enable_extension
        enable_extension("isaacsim.ros2.bridge")       # rclpy 를 쓸 수 있게 한다
        app.update()
        cfg["settings"]["ros"] = True
    stage = build_scene(app, cfg)
    env = IsaacEnv(stage, cfg["settings"]["show_lidar"])
    ctl = Controller(env, cfg)
    if not args.headless:
        ctl.connect_keyboard()
    env.play()

    wall0, sim0 = time.time(), env.time()
    while app.is_running():
        app.update()
        ctl.update()
        # 시뮬레이션이 실제 시간보다 앞서면 기다리고, 많이 어긋나면 기준을 다시 잡는다
        ahead = (env.time() - sim0) - (time.time() - wall0)
        if abs(ahead) > 0.5 or not env.is_playing():
            wall0, sim0 = time.time(), env.time()
        elif ahead > 0:
            time.sleep(ahead)


if __name__ == "__main__":
    try:
        run()
    except KeyboardInterrupt:
        print("종료합니다.")
    except Exception:
        traceback.print_exc()   # close() 가 프로세스를 끝내므로 먼저 출력
    finally:
        sys.stdout.flush()
        app.close()
