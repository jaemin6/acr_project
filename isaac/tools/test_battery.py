"""배터리 계산만 확인하는 테스트. Isaac Sim 없이 실행한다.

실행:  python3 tools/test_battery.py
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from acr.battery import IDLE, URGENT, Battery
from acr.charger import Charger, find_free

CFG = dict(start=50.0, drain_move=0.05, drain_idle=0.01, charge=0.10,
           idle_low=60.0, idle_time=300.0, urgent_low=30.0, urgent_full=50.0, stop_low=25.0)
failed, total = [], 0


def after(level, seconds, state):
    b = Battery(CFG)
    b.level = level
    for _ in range(seconds * 10):
        b.step(0.1, state)
    return round(b.level, 2)


def need(level, idle):
    b = Battery(CFG)
    b.level = level
    return b.need(idle)


def done(level, kind, seconds):
    b = Battery(CFG)
    b.level = level
    return b.done(kind, seconds)


def can_work(level, charger_free):
    b = Battery(CFG)
    b.level = level
    return b.can_work(charger_free)


def check(label, run, want):
    global total
    total += 1
    try:
        got = run()
    except NotImplementedError:
        got = "아직 안 만듦"
    ok = got == want
    print(f"[테스트] {label}: {got} (예상 {want}) | {'통과' if ok else '실패'}")
    if not ok:
        failed.append(label)


# TODO 1: 잔량 계산
check("일하면 줄어든다 (100초)", lambda: after(50.0, 100, "이동"), 45.0)
check("기다리는 것도 일하는 중이다 (100초)", lambda: after(50.0, 100, "길 기다림"), 45.0)
check("일이 없으면 천천히 줄어든다 (100초)", lambda: after(50.0, 100, "일 없음"), 49.0)
check("충전하면 늘어난다 (100초)", lambda: after(50.0, 100, "충전"), 60.0)
check("0 아래로 내려가지 않는다", lambda: after(1.0, 100, "이동"), 0.0)
check("100 을 넘지 않는다", lambda: after(99.0, 100, "충전"), 100.0)
# TODO 2: 충전하러 갈 때
check("59%, 할 일 없음", lambda: need(59.0, True), IDLE)
check("59%, 일하는 중", lambda: need(59.0, False), None)
check("60%, 할 일 없음", lambda: need(60.0, True), None)
check("29%, 일하는 중", lambda: need(29.0, False), URGENT)
check("29%, 할 일 없음 (긴급이 먼저)", lambda: need(29.0, True), URGENT)
check("30%, 일하는 중", lambda: need(30.0, False), None)
# TODO 3: 충전을 끝낼 때
check("유휴: 299초", lambda: done(80.0, IDLE, 299.0), False)
check("유휴: 300초", lambda: done(80.0, IDLE, 300.0), True)
check("유휴: 5분 전이라도 가득 차면 끝", lambda: done(100.0, IDLE, 10.0), True)
check("긴급: 49%", lambda: done(49.0, URGENT, 1000.0), False)
check("긴급: 50%", lambda: done(50.0, URGENT, 10.0), True)
# TODO 4: 새 일을 받아도 되는지
check("30%, 충전소 있음: 일한다", lambda: can_work(30.0, True), True)
check("29%, 충전소 있음: 충전하러 간다", lambda: can_work(29.0, True), False)
check("29%, 충전소 없음: 조금 더 일한다", lambda: can_work(29.0, False), True)
check("25%, 충전소 없음: 조금 더 일한다", lambda: can_work(25.0, False), True)
check("24%, 충전소 없음: 대기한다", lambda: can_work(24.0, False), False)
# 충전소 고르기: 유휴 충전은 한 번에 한 대
C = [Charger("P1", "p40", (0, 0), (0, 0)), Charger("P2", "p40", (5, 0), (5, 0)), Charger("R1", "rs6", (1, 0), (1, 0))]


def pick(reason):
    c = find_free(C, "p40", reason, 1, (1, 0))
    return c and c.name


check("가까운 충전소를 고른다", lambda: pick(IDLE), "P1")
C[0].user, C[0].reason = "A", IDLE
check("유휴 충전은 한 대만", lambda: pick(IDLE), None)
check("남은 자리는 긴급 충전이 쓴다", lambda: pick(URGENT), "P2")
C[1].user, C[1].reason = "B", URGENT
check("모두 찼으면 없음", lambda: pick(URGENT), None)
print(f"[테스트] {total - len(failed)}/{total} 통과")
sys.exit(1 if failed else 0)
