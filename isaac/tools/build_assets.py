"""로봇 USD 를 창 없이 다시 만든다. 기존 파일을 열어 로봇만 새로 만들고 저장한다.

실행:  <Isaac Sim 폴더>/python.sh tools/build_assets.py rs6 [p40]
"""
import os
import sys
import traceback
from pathlib import Path

names = [a for a in sys.argv[1:] if a in ("rs6", "p40")]
if not names:
    sys.exit("만들 로봇을 적어 주세요: rs6, p40")

from isaacsim import SimulationApp

app = SimulationApp({"headless": True})

import omni.usd

ROOT = Path(__file__).resolve().parent.parent
SCRIPTS = {"rs6": "create_rs06.py", "p40": "create_p40.py"}
code = 0
try:
    ctx = omni.usd.get_context()
    for n in names:
        usd = ROOT / "assets" / "robots" / f"{n}.usd"
        script = ROOT / "tools" / SCRIPTS[n]
        if not ctx.open_stage(str(usd)):
            raise RuntimeError(f"열지 못했습니다: {usd}")
        app.update()
        exec(compile(script.read_text(encoding="utf-8"), str(script), "exec"), {"__name__": "__main__"})
        if not ctx.save_stage():
            raise RuntimeError(f"저장하지 못했습니다: {usd}")
        print("[빌드] 저장:", usd)
except Exception:
    traceback.print_exc()
    code = 1
sys.stdout.flush()
sys.stderr.flush()
os._exit(code)
