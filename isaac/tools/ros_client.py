"""켜져 있는 시뮬레이션에 ROS 2 로 접속해 상태를 보고 명령을 보낸다. Isaac Sim 과 다른 터미널에서 실행한다.

실행:  source /opt/ros/humble/setup.bash 뒤 python3 tools/ros_client.py [명령]
  watch                      상태를 1초마다 보여 준다
  order [토트 번호]          토트를 주문한다. 번호가 없으면 아무거나
  goto P40_01 4.2 3.8        P40 을 그 위치로 보내고 도착할 때까지 본다
  check                      위 기능이 모두 되는지 확인한다. 종료 코드: 0 = 통과, 1 = 실패
"""
import argparse
import json
import math
import sys
import time
from pathlib import Path

import rclpy
import yaml
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from nav_msgs.msg import Path as Route
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import BatteryState, JointState
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage

ROBOTS = list(yaml.safe_load((Path(__file__).resolve().parent.parent / "configs" / "site.yaml").read_text(encoding="utf-8"))["robots"])
NEAR = 0.1        # 목표에서 이 안에 서면 도착 (m). 로봇은 가장 가까운 QR 에 서므로 목표는 QR 근처로 준다


class Client:
    def __init__(self):
        rclpy.init()
        self.node, self.spin = rclpy.create_node("acr_client"), SingleThreadedExecutor()
        self.spin.add_node(self.node)
        self.got, self.times = {}, {}
        self.sub(String, "/acr/status")
        self.sub(TFMessage, "/tf")
        self.sub(JointState, "/PPS_1/joint_states")
        self.sub(OccupancyGrid, "/map", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        for r in ROBOTS:
            self.sub(Odometry, f"/{r}/odom")
            self.sub(BatteryState, f"/{r}/battery")
            self.sub(String, f"/{r}/state")
            if r.startswith("P40"):
                self.sub(Route, f"/{r}/plan")
        self.order_pub = self.node.create_publisher(String, "/acr/order", 10)
        self.goal_pub = {r: self.node.create_publisher(PoseStamped, f"/{r}/goal_pose", 10) for r in ROBOTS if r.startswith("P40")}

    def sub(self, kind, topic, qos=10):
        def keep(msg):
            self.got[topic] = msg
            self.times.setdefault(topic, []).append(time.time())
        self.node.create_subscription(kind, topic, keep, qos)

    def wait(self, sec, until=lambda: False):
        end = time.time() + sec
        while time.time() < end and not until():
            self.spin.spin_once(timeout_sec=0.05)
        return until()

    def status(self):
        return json.loads(self.got["/acr/status"].data)

    def pos(self, r):
        p = self.got[f"/{r}/odom"].pose.pose.position
        return p.x, p.y

    def order(self, tote=""):
        self.wait(10, self.order_pub.get_subscription_count)
        self.order_pub.publish(String(data=tote))

    def goto(self, r, x, y):
        self.wait(10, self.goal_pub[r].get_subscription_count)
        g = PoseStamped()
        g.header.frame_id, g.pose.position.x, g.pose.position.y, g.pose.orientation.w = "map", x, y, 1.0
        self.goal_pub[r].publish(g)

    def show(self):
        s = self.status()
        print(f"\n{s['time']:.0f}초  {s['count']}  암이 담은 상자 {s['packed']}")
        for r in ROBOTS:
            if f"/{r}/state" in self.got and f"/{r}/odom" in self.got:
                b = self.got.get(f"/{r}/battery")
                print(f"  {r}  ({self.pos(r)[0]:6.2f}, {self.pos(r)[1]:6.2f})  {self.got[f'/{r}/state'].data}" + (f"  {b.percentage * 100:.0f}%" if b else ""))


def check(c, wait):
    bad = 0

    def say(name, ok, info=""):
        nonlocal bad
        bad += not ok
        print(f"[테스트] {name}: {info} | {'통과' if ok else '실패'}", flush=True)
    if not c.wait(wait, lambda: "/acr/status" in c.got):
        say("접속", False, "상태가 오지 않습니다")
        return 1
    c.wait(5)
    c.show()
    need = ["/tf", "/map", "/PPS_1/joint_states"] + [f"/{r}/{t}" for r in ROBOTS for t in ("odom", "state")] + [f"/{r}/plan" for r in c.goal_pub]
    say("상태 받기", all(t in c.got for t in need), f"안 온 것 {[t for t in need if t not in c.got]}")
    n = [t for t in c.times["/P40_01/odom"] if t > time.time() - 4]
    say("위치 주기", len(n) > 20, f"1초에 {len(n) / 4:.0f}번")
    say("암 관절", len(c.got["/PPS_1/joint_states"].position) == 7, f"{[round(q, 2) for q in c.got['/PPS_1/joint_states'].position]}")
    say("맵", c.got["/map"].info.width > 0, f"{c.got['/map'].info.width}x{c.got['/map'].info.height}칸")
    before = c.status()["count"]["orders"]
    c.order()
    say("주문", c.wait(8, lambda: c.status()["count"]["orders"] > before), f"주문 {before} -> {c.status()['count']['orders']}")
    # 일이 없는 P40 을 골라 보낸다. 없으면 마지막 로봇이 하던 일을 마치고 간다
    r = next((r for r in ROBOTS if r.startswith("P40") and c.got[f"/{r}/state"].data == "일 없음"), "P40_06")
    c.goto(r, 4.2, 3.8)
    t = time.time()

    def planned():
        p = c.got[f"/{r}/plan"].poses
        return bool(p) and math.dist((p[-1].pose.position.x, p[-1].pose.position.y), (4.2, 3.8)) < NEAR
    say("점유한 길이 목적지까지 이어짐", c.wait(150, planned), f"점 {len(c.got[f'/{r}/plan'].poses)}개")
    say(f"{r} 를 (4.2, 3.8) 로 보내기", c.wait(150, lambda: math.dist(c.pos(r), (4.2, 3.8)) < NEAR), f"{time.time() - t:.0f}초, ({c.pos(r)[0]:.2f}, {c.pos(r)[1]:.2f})")
    c.show()
    return int(bad > 0)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("do", nargs="?", default="watch", choices=["watch", "order", "goto", "check"])
    p.add_argument("args", nargs="*")
    p.add_argument("--wait", type=float, default=30.0, help="접속을 기다리는 시간 (초)")
    a = p.parse_args()
    c = Client()
    if a.do == "check":
        return check(c, a.wait)
    if a.do == "order":
        c.order(*a.args[:1])
        c.wait(1)
    elif a.do == "goto":
        c.goto(a.args[0], float(a.args[1]), float(a.args[2]))
        c.wait(1)
    if a.do != "order" and c.wait(a.wait, lambda: "/acr/status" in c.got):
        while True:
            c.wait(1)
            c.show()
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        pass
