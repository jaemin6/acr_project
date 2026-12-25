"""바닥 QR: 어디에 놓을지 정하고, 맵에 놓인 위치를 읽는다."""

QR = "/World/Zone/Qr"
READ_R = 0.10       # 로봇 중심이 이 거리 안에 오면 읽을 수 있다 (바닥을 보는 카메라의 시야)


def lay(stops, lines, spacing=1.0):
    """멈추거나 도는 자리 stops 와 길 lines [(시작, 끝)] 위에 spacing 보다 멀지 않게 QR 을 놓을 위치"""
    raise NotImplementedError


def find_qr(stage):
    """맵에 있는 QR 위치 [(x, y)]"""
    raise NotImplementedError
