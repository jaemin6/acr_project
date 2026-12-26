"""프랑카 판다 팔: 관절 각도 계산(정기구학, 역기구학)과 집어 옮기는 동작.

계산은 numpy 만 쓰므로 Isaac Sim 없이 시험할 수 있다 (tools/test_panda.py).
동작은 다른 로봇처럼 제너레이터다. 매 프레임 next() 로 이어 가고 step(dt) 을 부른다.
"""
import math

import numpy as np

# 관절마다 (앞 링크 기준 위치, x 축 회전). 모두 z 축으로 돈다. 프랑카 URDF 값
JOINTS = (((0, 0, 0.333), 0), ((0, 0, 0), -1), ((0, -0.316, 0), 1), ((0.0825, 0, 0), 1),
          ((-0.0825, 0.384, 0), -1), ((0, 0, 0), 1), ((0.088, 0, 0), 1))
LOW = np.array((-2.8973, -1.7628, -2.8973, -3.0718, -2.8973, -0.0175, -2.8973))
HIGH = np.array((2.8973, 1.7628, 2.8973, -0.0698, 2.8973, 3.7525, 2.8973))
SPEED = np.array((2.175, 2.175, 2.175, 2.175, 2.61, 2.61, 2.61)) * 0.8      # 최고 속도의 80% 까지만 쓴다
READY = np.array((0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785))
TOOL = 0.24                    # 손목에 단 흡착봉의 길이. 짧으면 토트 바닥의 물건을 집을 때 손목이 테두리에 걸린다
HAND_Z = 0.107 + TOOL          # 마지막 관절에서 흡착컵 끝까지


def rot_x(k):
    c, s = (1, 0) if k == 0 else (0, k)
    return np.array(((1, 0, 0), (0, c, -s), (0, s, c)), float)


def chain(q):
    """관절마다 (위치, 방향)과 손끝의 (위치, 방향). 팔 바닥 기준"""
    p, r, out = np.zeros(3), np.eye(3), []
    for (xyz, k), a in zip(JOINTS, q):
        p = p + r @ np.array(xyz, float)
        c, s = math.cos(a), math.sin(a)
        r = r @ rot_x(k) @ np.array(((c, -s, 0), (s, c, 0), (0, 0, 1)))
        out.append((p, r))
    c = math.sqrt(0.5)
    return out, p + r[:, 2] * HAND_Z, r @ np.array(((c, c, 0), (-c, c, 0), (0, 0, 1)))      # 손은 손목에서 -45도 돌아 있다


def down(yaw):
    """흡착컵이 아래를 보고, 손의 y 축이 yaw 방향(바닥 기준)인 자세"""
    c, s = math.cos(yaw), math.sin(yaw)
    y = np.array((c, s, 0.0))
    z = np.array((0.0, 0.0, -1.0))
    return np.column_stack((np.cross(y, z), y, z))


def solve(p, r, q, tol=5e-4, steps=200):
    """손끝을 (p, r) 로 보내는 관절 각도. q 에서 시작해 가까운 답을 찾는다. 닿지 않으면 None"""
    q = np.array(q, float)
    for _ in range(steps):
        frames, tip, hand = chain(q)
        e = np.concatenate((np.asarray(p) - tip, 0.5 * sum(np.cross(hand[:, i], r[:, i]) for i in range(3))))
        if np.linalg.norm(e[:3]) < tol and np.linalg.norm(e[3:]) < 2 * tol and np.trace(hand.T @ r) > 0:
            return q
        j = np.array([np.concatenate((np.cross(f[:, 2], tip - o), f[:, 2])) for o, f in frames]).T
        inv = j.T @ np.linalg.inv(j @ j.T + 1e-4 * np.eye(6))
        # 남는 자유도로 관절을 가동 범위 가운데 쪽에 둔다
        mid = 0.05 * (READY - q)
        dq = inv @ e + (np.eye(7) - inv @ j) @ mid
        q = np.clip(q + dq * min(1.0, 0.3 / max(1e-9, np.abs(dq).max())), LOW + 0.02, HIGH - 0.02)
    return None
