"""실행 로그의 [임무 ...] 줄을 읽어 주문이 어느 단계에서 시간을 쓰는지 계산한다. Isaac Sim 없이 실행한다.

실행:  python3 tools/analyze_flow.py 로그파일 [로그파일 ...]
  로그는 test_traffic.py 나 main.py 의 출력을 파일로 저장한 것
"""
import re
import sys
from collections import defaultdict

LINE = re.compile(r"\[임무\s+([\d.]+)s\] (.*)")
STAGES = ("RS6 가 시작할 때까지", "RS6 꺼내기 + P40 기다림", "P40 운반 (주문 토트)", "PPS 작업",
          "출고 컨베이어", "복귀: P40 기다림", "복귀: P40 운반 + RS6 기다림")


def read(path):
    """(시각, 내용) 목록"""
    with open(path, encoding="utf-8", errors="replace") as f:
        return [(float(m[1]), m[2]) for m in map(LINE.search, f) if m]


def analyze(events):
    spent = defaultdict(list)         # 단계 -> 걸린 시간들
    mark, state = {}, {}              # 토트 -> 마지막 시각, 지금 단계
    order_at, gaps, done_at = [], [], []
    p40_start = defaultdict(list)     # P40 -> 일을 시작한 시각들
    kinds = defaultdict(int)

    def step(tote, t, stage, new):
        spent[stage].append(t - mark[tote])
        mark[tote], state[tote] = t, new

    for t, text in events:
        if m := re.match(r"주문 \d+: (\w+)", text):
            mark[m[1]], state[m[1]] = t, "주문"
            order_at.append(t)
            # 작업이 끝난 뒤 이 주문이 나오기까지. 끝난 순서대로 짝을 맞춘다
            if done_at:
                gaps.append(t - done_at.pop(0))
        elif m := re.match(r"(RS6|P40)_\d+: (\w+) (\S+) -> (\S+)", text):
            robot, tote, src, dst = m[1], m[2], m[3], m[4]
            if robot == "P40":
                p40_start[text[:6]].append(t)
                kinds["입고" if src.startswith("IN") else "복귀" if src.startswith("PPS") else "주문"] += 1
            now = state.get(tote)
            if robot == "RS6" and now == "주문":
                step(tote, t, STAGES[0], "꺼내기")
            elif robot == "P40" and now == "꺼내기":
                step(tote, t, STAGES[1], "운반")
            elif robot == "P40" and now == "작업 끝":
                step(tote, t, STAGES[5], "복귀")
            elif robot == "RS6" and now == "복귀":
                step(tote, t, STAGES[6], None)
        elif m := re.match(r"PPS_\d+: (\w+) (작업 시작|작업 완료|출고 완료)", text):
            tote = m[1]
            if m[2] == "작업 시작":
                step(tote, t, STAGES[2], "작업")
            elif m[2] == "작업 완료":
                step(tote, t, STAGES[3], "작업 끝")
                done_at.append(t)
            else:
                step(tote, t, STAGES[4], None)
    cycles = [b - a for s in p40_start.values() for a, b in zip(s, s[1:])]
    return spent, gaps, cycles, kinds


def main(paths):
    spent, gaps, cycles, kinds, total = defaultdict(list), [], [], defaultdict(int), 0.0
    for p in paths:
        events = read(p)
        if not events:
            print(f"{p}: [임무] 줄이 없습니다")
            return 1
        total += events[-1][0]
        s, g, c, k = analyze(events)
        for name, v in s.items():
            spent[name] += v
        gaps += g
        cycles += c
        for name, v in k.items():
            kinds[name] += v

    def row(name, v):
        if v:
            print(f"  {name:<24} 평균 {sum(v) / len(v):5.0f}초   최대 {max(v):4.0f}초   {len(v)}번")
    print(f"로그 {len(paths)}개, 합계 {total:.0f}초")
    print("주문 토트가 단계마다 쓴 시간")
    for name in STAGES:
        row(name, spent[name])
    print("그 밖")
    row("작업 완료 -> 다음 주문", gaps)
    row("P40 일 하나의 간격", cycles)
    print(f"  P40 이 시작한 일: {dict(kinds)}")
    work = sum(spent[STAGES[3]])
    print(f"  PPS 2곳이 실제로 작업한 시간: {100 * work / (2 * total):.1f}%")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]) if len(sys.argv) > 1 else print(__doc__))
