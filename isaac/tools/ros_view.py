"""시뮬레이션의 ROS 2 토픽을 RViz2 로 본다. Isaac Sim 과 다른 터미널에서 실행한다.

실행:  source /opt/ros/humble/setup.bash 뒤 python3 tools/ros_view.py
  RViz2 를 함께 띄운다. 창을 닫으면 끝난다. --no-rviz 를 붙이면 표시용 토픽만 내보낸다.
  RViz 위쪽의 2D Goal Pose 로 바닥을 찍으면 일이 없는 P40 중 가장 가까운 로봇이 그리로 간다.

시뮬레이션 안의 값은 쓰지 않는다. 토픽으로 받은 것만 그린다.
"""
import argparse
import math
import os
import subprocess
import sys
from pathlib import Path

import rclpy
import yaml
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from nav_msgs.msg import Path as Route
from rclpy.executors import ExternalShutdownException
from sensor_msgs.msg import BatteryState
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

CONFIGS = Path(__file__).resolve().parent.parent / "configs"
ROBOTS = list(yaml.safe_load((CONFIGS / "site.yaml").read_text(encoding="utf-8"))["robots"])
SIZE = {"P40": (0.64, 0.44, 0.26), "RS6": (1.8, 1.0, 1.6)}        # 화면에 그리는 상자 크기 (configs/robots.yaml 의 차체)
BUSY, IDLE, CHARGE, RS6 = (0.15, 0.55, 0.95), (0.6, 0.3, 0.8), (0.2, 0.8, 0.35), (0.95, 0.6, 0.1)


def paint(m, rgb, a=1.0):
    m.color.r, m.color.g, m.color.b, m.color.a = *rgb, a


class View:
    def __init__(self):
        self.node = n = rclpy.create_node("acr_view")
        self.got = {}
        for r in ROBOTS:
            for kind, topic in ((Odometry, "odom"), (String, "state"), (BatteryState, "battery")):
                n.create_subscription(kind, f"/{r}/{topic}", lambda m, k=(r, topic): self.got.__setitem__(k, m), 10)
            if r.startswith("P40"):
                n.create_subscription(Route, f"/{r}/plan", lambda m, k=(r, "plan"): self.got.__setitem__(k, m), 10)
        self.pub = n.create_publisher(MarkerArray, "/acr/markers", 10)
        n.create_timer(0.1, self.draw)
        self.hint = n.create_timer(8.0, self.check)

    def check(self):
        """시뮬레이션이 안 보이면 이유를 찾을 수 있게 알려 준다. 받기 시작하면 그만둔다"""
        if self.got:
            print("[화면] 시뮬레이션과 연결됨", flush=True)
            self.hint.cancel()
        else:
            print("[화면] 시뮬레이션에서 오는 것이 없습니다. main.py 를 --ros 로 켰는지, 두 터미널의 ROS_DOMAIN_ID 가 같은지 "
                  f"확인하세요 (여기는 {os.environ.get('ROS_DOMAIN_ID', '0')})", flush=True)

    def color(self, r):
        state = self.got[r, "state"].data if (r, "state") in self.got else ""
        return CHARGE if state == "충전" else RS6 if r.startswith("RS6") else IDLE if state == "일 없음" else BUSY

    def draw(self):
        out = MarkerArray()

        def add(ns, i, kind):
            m = Marker()
            m.header.frame_id, m.ns, m.id, m.type, m.pose.orientation.w = "map", ns, i, kind, 1.0
            m.lifetime.sec = 2                    # 시뮬레이션이 꺼지면 화면에서도 사라진다
            out.markers.append(m)
            return m
        for i, r in enumerate(ROBOTS):
            if (r, "odom") not in self.got:
                continue
            pose, size, rgb = self.got[r, "odom"].pose.pose, SIZE[r[:3]], self.color(r)
            x, y, yaw = pose.position.x, pose.position.y, 2 * math.atan2(pose.orientation.z, pose.orientation.w)
            m = add("robot", i, Marker.CUBE)
            m.pose.position.x, m.pose.position.y, m.pose.position.z, m.pose.orientation = x, y, size[2] / 2, pose.orientation
            m.scale.x, m.scale.y, m.scale.z = size
            paint(m, rgb)
            m = add("front", i, Marker.ARROW)     # 보는 방향
            m.points = [Point(x=x + d * math.cos(yaw), y=y + d * math.sin(yaw), z=size[2] + 0.02) for d in (0.0, size[0] / 2 + 0.25)]
            m.scale.x, m.scale.y = 0.08, 0.2
            paint(m, (0.1, 0.1, 0.1))
            m = add("name", i, Marker.TEXT_VIEW_FACING)
            m.pose.position.x, m.pose.position.y, m.pose.position.z, m.scale.z = x, y + 0.6, size[2] + 0.4, 0.38
            b = self.got.get((r, "battery"))
            m.text = r + (f" {b.percentage * 100:.0f}%" if b else "")
            paint(m, (0.05, 0.05, 0.05))
            route = self.got.get((r, "plan"))
            if route and len(route.poses) > 1:
                m = add("plan", i, Marker.LINE_STRIP)
                m.points, m.scale.x = [Point(x=x, y=y, z=0.05)] + [Point(x=p.pose.position.x, y=p.pose.position.y, z=0.05) for p in route.poses[1:]], 0.09
                paint(m, rgb, 0.7)
                m = add("goal", i, Marker.CYLINDER)
                m.pose.position.x, m.pose.position.y, m.pose.position.z = route.poses[-1].pose.position.x, route.poses[-1].pose.position.y, 0.05
                m.scale.x = m.scale.y = 0.4
                m.scale.z = 0.05
                paint(m, rgb, 0.7)
        self.pub.publish(out)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--no-rviz", action="store_true", help="RViz2 를 띄우지 않는다")
    a = p.parse_args()
    rclpy.init()
    view = View()
    rviz = None if a.no_rviz else subprocess.Popen(["rviz2", "-d", str(CONFIGS / "acr.rviz")])
    try:
        while rviz is None or rviz.poll() is None:
            rclpy.spin_once(view.node, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rviz and rviz.poll() is None:
            rviz.terminate()
    return 0


if __name__ == "__main__":
    sys.exit(main())
