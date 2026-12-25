"""바닥 격자와 배치: 칸의 꼭짓점마다 QR 이 있고, 로봇은 꼭짓점에서 돌고 선다.

칸 크기는 임시 값이다. 가로는 랙의 토트 자리 간격, 세로는 통로 간격의 1/4 에 맞췄다. 실제 크기를 알면 CELL 만 바꾼다.
위치는 (가로 칸, 세로 칸) 번호로 적는다. (0, 0) 은 첫 번째 통로 중심의 가장 서쪽 토트 자리.
"""
CELL = (0.725, 0.653)
ORIGIN = (0.3625, 1.306)


def node(i, j):
    """(가로 칸, 세로 칸) 번호의 꼭짓점 좌표"""
    return round(ORIGIN[0] + i * CELL[0], 4), round(ORIGIN[1] + j * CELL[1], 4)


def off(x, y):
    """가장 가까운 꼭짓점까지의 거리"""
    dx, dy = ((v - o) / c for v, o, c in zip((x, y), ORIGIN, CELL))
    return (((dx - round(dx)) * CELL[0]) ** 2 + ((dy - round(dy)) * CELL[1]) ** 2) ** 0.5


# ===== P40 구역 =====
LANES = (node(-4, 0)[0], node(-2, 0)[0])        # 남북으로 다니는 두 길의 x: 작업 구역 쪽, 랙 쪽
DOCK_ENTRY = 2 * CELL[0]                         # 도크 앞에서 방향을 맞추는 거리
STATIONS = [("IN_1", "inbound", node(-8, -1)), ("IN_2", "inbound", node(-8, 1)), ("IN_3", "inbound", node(-8, 3)),
            ("PPS_1", "pps", node(-8, 6)), ("PPS_2", "pps", node(-8, 10))]
P40_HOME = [node(i, j) for j in (-6, -8, -10) for i in (-6, 0)]
P40_CHARGERS = [(node(i, -4), node(i, -7)) for i in (-8, -10, -12)]     # (방향을 돌리는 자리, 충전하는 자리)
# ===== RS6 구역 =====
RS6_ROAD_X = node(23, 0)[0]                      # 옆 통로로 넘어가는 길
RS6_STOP_X = node(9, 0)[0]                       # 통로에 들어가 멈추는 자리
RS6_CHARGER_X = (node(25, 0)[0], node(27, 0)[0])
