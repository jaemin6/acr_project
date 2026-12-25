"""RS6 의 통로 담당 규칙만 확인하는 테스트. Isaac Sim 없이 실행한다.

실행:  python3 tools/test_duty.py
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from acr.duty import Duty

Y = [1.306, 3.918, 6.530, 9.142]
failed = []


def check(label, got, want):
    ok = got == want
    print(f"[테스트] {label}: {got} (예상 {want}) | {'통과' if ok else '실패'}")
    if not ok:
        failed.append(label)


def start():
    d = Duty(Y)
    for k in range(4):
        d.take(f"R{k + 1}", k)
    return d


d = start()
d.jobs[1].append("일")
check("주인이 있는 통로는 뺏지 않는다", d.pick("R1", Y[0]), None)
d.leave("R2", 1)
check("주인이 충전하러 가면 쉬는 로봇이 맡는다", d.pick("R1", Y[0]), 1)
d.jobs[0].append("일")
check("내 통로에 일이 있으면 옮기지 않는다", d.pick("R1", Y[0]), None)
d.take("R3", 1)
check("나오기 전에는 원래 통로도 갖고 있다", (d.owner[1], d.owner[2]), ("R3", "R3"))
d.leave("R3", 2)
check("나오면 원래 통로를 비워 둔다", (d.owner[1], d.owner[2], d.aisle("R3")), ("R3", None, 1))
check("충전을 마치면 빈 통로를 맡는다", d.pick("R2", Y[1]), 2)
try:
    d.take("R4", 1)
    check("한 통로에 두 대는 안 된다", "맡음", "거절")
except ValueError:
    check("한 통로에 두 대는 안 된다", "거절", "거절")

d = start()
d.leave("R2", 1)
check("빈 통로에 일이 없으면 옮기지 않는다", d.pick("R1", Y[0]), None)
d.leave("R4", 3)
d.jobs[1].append("일")
d.jobs[3].extend(["일", "일"])
check("일이 많이 쌓인 통로부터 맡는다", d.pick("R1", Y[0]), 3)
d.jobs[1].append("일")
check("일이 같으면 가까운 통로부터 맡는다", d.pick("R1", Y[0]), 1)
sys.exit(1 if failed else 0)
