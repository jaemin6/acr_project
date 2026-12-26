"""ACR 시뮬레이션 실행 파일.

실행:  <Isaac Sim 폴더>/python.sh main.py     (pip 설치라면 python main.py)
설정:  configs/robots.yaml, 도면 맵은 --config site.yaml
"""
import argparse

parser = argparse.ArgumentParser()
parser.add_argument("--config", default="robots.yaml", help="configs 폴더의 설정 파일")
args, _ = parser.parse_known_args()

from isaacsim import SimulationApp

app = SimulationApp({"headless": False, "width": 1280, "height": 720})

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
    stage = build_scene(app, cfg)
    env = IsaacEnv(stage, cfg["settings"]["show_lidar"])
    ctl = Controller(env, cfg)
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
