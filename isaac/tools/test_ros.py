"""ROS 2 연동 테스트. Isaac Sim 없이 실행: source /opt/ros/humble/setup.bash 뒤 python3 tools/test_ros.py

가짜 로봇으로 도면 맵 임무를 돌리면서, 따로 만든 노드가 상태를 받고 주문과 이동 명령을 보낸다.
"""
import json
import math
import sys
import time
from pathlib import Path

sys.path[:0] = [str(Path(__file__).resolve().parent), str(Path(__file__).resolve().parent.parent)]
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import BatteryState
from std_msgs.msg import String

import test_site_mission as T
from acr.ros import Bridge

bad = 0


def check(name, ok, info=""):
    global bad
    bad += not ok
    print(f"[테스트] {name}: {info} | {'통과' if ok else '실패'}", flush=True)


def main():
    rclpy.init()
    m, _ = T.world(0, 6)
    m.env.pose = T.fake_pose(m)
    m.flow.update(inbound_max=0, orders_max=0)            # ROS 로 시킨 일만 한다
    m.start()
    bridge = Bridge(m, m.robots)
    user, got, spin = rclpy.create_node("test_user"), {}, SingleThreadedExecutor()
    spin.add_node(user)
    user.create_subscription(Odometry, "/P40_01/odom", lambda x: got.__setitem__("odom", x), 10)
    user.create_subscription(BatteryState, "/RS6_02/battery", lambda x: got.__setitem__("battery", x), 10)
    user.create_subscription(String, "/acr/status", lambda x: got.__setitem__("status", json.loads(x.data)), 10)
    order, goal = user.create_publisher(String, "/acr/order", 10), user.create_publisher(PoseStamped, "/P40_01/goal_pose", 10)

    def run(sec, until=lambda: False):
        end = m.t + sec
        while m.t < end and not until():
            T.tick(m)
            bridge.step(T.DT)
            spin.spin_once(timeout_sec=0.0)
        return until()
    t0 = time.time()
    while time.time() - t0 < 10 and not (order.get_subscription_count() and goal.get_subscription_count() and got):      # 서로 찾을 때까지
        run(0.1)
        time.sleep(0.02)
    run(2.0)
    check("상태 받기", {"odom", "battery", "status"} <= set(got), f"받은 것 {sorted(got)}")
    p = got["odom"].pose.pose.position
    check("위치", math.dist((p.x, p.y), m.robots["P40_01"].pose2d()[:2]) < 0.01, f"({p.x:.2f}, {p.y:.2f})")
    g = PoseStamped()
    g.pose.position.x, g.pose.position.y = 2.6, 6.0
    goal.publish(g)
    ok = run(60, lambda: math.dist(m.robots["P40_01"].pose2d()[:2], (2.564, 6.08)) < 0.05)
    p = got["odom"].pose.pose.position
    check("P40_01 을 (2.6, 6.0) 으로 보내기", ok, f"{m.t:.0f}초, 도착 ({p.x:.2f}, {p.y:.2f})")
    before = m.count["orders"]
    g.pose.position.x = -5.0
    goal.publish(g)
    run(2)
    check("갈 수 없는 위치는 거절", not m.sent and m.state["P40_01"] == "일 없음", m.state["P40_01"])
    tote = next(t for i, t in m.where.items() if t != "예약" and m.can_order(m.slots[i]))
    order.publish(String(data=tote))
    ok = run(300, lambda: m.count["picked"] == 1)
    run(1.5)
    check(f"{tote} 주문", ok and m.count["orders"] == before + 1 and got["status"]["count"]["picked"] == 1, f"{got['status']}")
    bridge.close()
    rclpy.shutdown()
    return bad > 0


if __name__ == "__main__":
    sys.exit(main())
