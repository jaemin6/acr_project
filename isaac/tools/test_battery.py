"""배터리 계산만 확인하는 테스트. Isaac Sim 없이 실행한다.

실행:  python3 tools/test_battery.py
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from acr.battery import Battery

CFG = dict(start=50.0, drain_move=0.10, drain_idle=0.02, charge=0.50, low=30.0, full=95.0)
failed = []


def after(level, seconds, state):
    b = Battery(CFG)
    b.level = level
    for _ in range(seconds * 10):
        b.step(0.1, state)
    return round(b.level, 2)


def flag(name, level):
    b = Battery(CFG)
    b.level = level
    return getattr(b, name)


def check(label, run, want):
    try:
        got = run()
    except NotImplementedError:
        got = "아직 안 만듦"
    ok = got == want
    print(f"[테스트] {label}: {got} (예상 {want}) | {'통과' if ok else '실패'}")
    if not ok:
        failed.append(label)


check("일하면 줄어든다 (100초)", lambda: after(50.0, 100, "이동"), 40.0)
check("기다리는 것도 일하는 중이다 (100초)", lambda: after(50.0, 100, "길 기다림"), 40.0)
check("일이 없으면 천천히 줄어든다 (100초)", lambda: after(50.0, 100, "일 없음"), 48.0)
check("충전하면 늘어난다 (60초)", lambda: after(50.0, 60, "충전"), 80.0)
check("0 아래로 내려가지 않는다", lambda: after(1.0, 100, "이동"), 0.0)
check("100 을 넘지 않는다", lambda: after(99.0, 100, "충전"), 100.0)
check("30.1% 는 아직 부족하지 않다", lambda: flag("low", 30.1), False)
check("30% 부터 부족하다", lambda: flag("low", 30.0), True)
check("94.9% 는 아직 덜 찼다", lambda: flag("full", 94.9), False)
check("95% 부터 다시 일한다", lambda: flag("full", 95.0), True)
print(f"[테스트] {10 - len(failed)}/10 통과")
sys.exit(1 if failed else 0)
