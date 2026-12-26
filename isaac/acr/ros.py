"""ROS 2 연동. 표준 메시지만 쓴다. 켜는 방법: main.py --ros

내보냄
  /clock                     rosgraph_msgs/Clock        시뮬레이션 시각
  /tf                        tf2_msgs/TFMessage         map -> <로봇>/base_link
  /map                       nav_msgs/OccupancyGrid     존의 모양. 나중에 접속해도 받는다. 100 막힘, 50 랙(P40 만 밑으로 지나감), -1 존 밖
  /<로봇>/odom               nav_msgs/Odometry          위치와 속도 (map 기준). 추정 위치로 달리면 얼마나 믿을 수 있는지도 넣는다
  /<P40>/plan                nav_msgs/Path              점유한 길 (지금 위치부터 목적지까지). 서 있으면 비어 있다
  /<로봇>/battery            sensor_msgs/BatteryState
  /<로봇>/state              std_msgs/String            지금 하는 일
  /<작업대>/joint_states     sensor_msgs/JointState     프랑카 암 관절
  /acr/status                std_msgs/String (JSON)     처리한 수, 기다리는 일
받음
  /acr/order                 std_msgs/String            토트 번호 (비우면 아무거나) 를 주문한다
  /goal_pose                 geometry_msgs/PoseStamped  일이 없는 P40 중 가장 가까운 로봇을 보낸다 (RViz 의 2D Goal Pose)
  /<P40>/goal_pose           geometry_msgs/PoseStamped  가장 가까운 QR 로 보낸다. 하던 일을 마친 뒤 경로를 점유하고 간다
"""
import json
import math
from array import array

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import BatteryState, JointState
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage

from . import site

RATE, SLOW = 20.0, 1.0         # 위치와 관절을 내보내는 횟수, 상태를 내보내는 횟수 (1초에)
AXES = (0, 1, 5)               # ROS 공분산에서 x, y, 방향의 자리
CELL = 0.05                    # 맵 한 칸의 크기 (m)


def grid_map(aisles):
    """존의 모양을 (왼쪽 아래 모서리, 칸 값 [y][x]) 로"""
    xs, ys, cells = site.zone(aisles)
    x0, y0 = xs[0] - 1.0, ys[0] - 1.0
    out = np.full((math.ceil((ys[-1] + 1.0 - y0) / CELL), math.ceil((xs[-1] + 1.0 - x0) / CELL)), -1, np.int8)

    def fill(ax, bx, ay, by, v):
        out[round((ay - y0) / CELL):max(round((ay - y0) / CELL) + 1, round((by - y0) / CELL)),
            round((ax - x0) / CELL):max(round((ax - x0) / CELL) + 1, round((bx - x0) / CELL))] = v
    for i, j in cells:
        fill(xs[i], xs[i + 1], ys[j], ys[j + 1], 0)
    for (face, d), bays in zip(site.rack_rows(aisles), site.layout(aisles)):
        for b in bays:
            fill(*site.BAYS[b], *sorted((face, face + d * site.RACK_D)), 50)
    for x, y, w, h in site.pillars(aisles):
        fill(x - w / 2, x + w / 2, y - h / 2, y + h / 2, 100)
    for (ax, ay), (bx, by) in site.outline(aisles):
        fill(ax, bx, ay, by, 100)
    return (x0, y0), out


class Bridge:
    def __init__(self, mission, robots):
        self.mission, self.robots = mission, robots
        self.own = not rclpy.ok()
        if self.own:
            rclpy.init()
        self.node = n = rclpy.create_node("acr_sim")
        self.clock = n.create_publisher(Clock, "/clock", 10)
        self.tf = n.create_publisher(TFMessage, "/tf", 10)
        self.status = n.create_publisher(String, "/acr/status", 10)
        self.map = n.create_publisher(OccupancyGrid, "/map", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.plan = {r: n.create_publisher(Path, f"/{r}/plan", 10) for r in mission.home}
        self.odom = {r: n.create_publisher(Odometry, f"/{r}/odom", 10) for r in robots}
        self.battery = {r: n.create_publisher(BatteryState, f"/{r}/battery", 10) for r in robots}
        self.state = {r: n.create_publisher(String, f"/{r}/state", 10) for r in robots}
        self.joints = {c: n.create_publisher(JointState, f"/{c}/joint_states", 10) for c in mission.cells}
        n.create_subscription(String, "/acr/order", self.on_order, 10)
        n.create_subscription(PoseStamped, "/goal_pose", self.on_any_goal, 10)
        for r in mission.home:
            n.create_subscription(PoseStamped, f"/{r}/goal_pose", lambda m, r=r: self.on_goal(r, m), 10)
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(n)
        self.next = self.next_slow = 0.0
        self.t = 0.0
        self.last, self.route = {}, {}
        self.send_map()

    def send_map(self):
        (x0, y0), cells = grid_map(len(self.mission.aisles))
        g = OccupancyGrid()
        g.header.frame_id = "map"
        g.info.resolution, (g.info.height, g.info.width) = CELL, cells.shape
        g.info.origin.position.x, g.info.origin.position.y, g.info.origin.orientation.w = x0, y0, 1.0
        g.data = array("b", cells.tobytes())
        self.map.publish(g)

    # --- 받은 명령
    def on_order(self, msg):
        ok = self.mission.request_order(msg.data.strip())
        self.node.get_logger().info(f"주문 '{msg.data}': {'받음' if ok else '꺼낼 수 없음'}")

    def on_goal(self, name, msg):
        p = msg.pose.position
        goal = self.mission.send(name, (p.x, p.y))
        self.node.get_logger().info(f"{name} 목표 ({p.x:.2f}, {p.y:.2f}) -> " + (f"QR {goal}" if goal else "갈 수 없는 곳"))

    def on_any_goal(self, msg):
        m, p = self.mission, (msg.pose.position.x, msg.pose.position.y)
        free = [n for n in m.home if m.state[n] == "일 없음" and n not in m.sent] or [n for n in m.home if n not in m.sent]
        if free:
            self.on_goal(min(free, key=lambda n: math.dist(m.robots[n].pose2d()[:2], p)), msg)

    # --- 매 프레임
    def step(self, dt):
        self.t += dt
        if not rclpy.ok():                  # 프로그램을 끄는 중
            return
        self.executor.spin_once(timeout_sec=0.0)
        now = Time(seconds=self.t).to_msg()
        self.clock.publish(Clock(clock=now))
        if self.t >= self.next:
            self.next = self.t + 1 / RATE
            self.poses(now)
        if self.t >= self.next_slow:
            self.next_slow = self.t + 1 / SLOW
            self.slow(now)

    def poses(self, now):
        frames = []
        for name, r in self.robots.items():
            x, y, yaw = r.pose2d()
            px, py, pa, pt = self.last.get(name, (x, y, yaw, self.t - 1.0))
            dt = max(1e-6, self.t - pt)
            self.last[name] = x, y, yaw, self.t
            o = Odometry()
            o.header.stamp, o.header.frame_id, o.child_frame_id = now, "map", f"{name}/base_link"
            o.pose.pose.position.x, o.pose.pose.position.y = float(x), float(y)
            o.pose.pose.orientation.z, o.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            o.twist.twist.linear.x = ((x - px) * math.cos(yaw) + (y - py) * math.sin(yaw)) / dt
            o.twist.twist.angular.z = math.remainder(yaw - pa, 2 * math.pi) / dt
            loc = getattr(r, "loc", None)
            if loc and r.estimated:                       # x, y, 방향의 공분산을 6x6 (x y z 회전3) 자리에 옮긴다
                o.pose.covariance = [float(loc.P[AXES.index(i), AXES.index(j)]) if i in AXES and j in AXES else 0.0
                                     for i in range(6) for j in range(6)]
            self.odom[name].publish(o)
            f = TransformStamped()
            f.header, f.child_frame_id = o.header, o.child_frame_id
            f.transform.translation.x, f.transform.translation.y = float(x), float(y)
            f.transform.rotation = o.pose.pose.orientation
            frames.append(f)
        self.tf.publish(TFMessage(transforms=frames))
        self.plans(now)
        for name, cell in self.mission.cells.items():
            j = JointState()
            j.header.stamp = now
            j.name = [f"panda_joint{i}" for i in range(1, 8)]
            j.position = [float(q) for q in cell.arm.q]
            self.joints[name].publish(j)

    def plans(self, now, always=False):
        """점유한 길. 바뀐 로봇만 보내고, 늦게 접속한 쪽을 위해 1초마다 모두 보낸다"""
        p = self.mission.planner
        for name, pub in self.plan.items():
            left = [s.b for s in p.plan[name][p.done[name]:-1] if s.a != s.b] if p.moving(name) else []
            if not always and left == self.route.get(name):
                continue
            self.route[name] = left
            msg = Path()
            msg.header.stamp, msg.header.frame_id = now, "map"
            for x, y in [self.robots[name].pose2d()[:2]] + left if left else []:
                q = PoseStamped()
                q.header, q.pose.position.x, q.pose.position.y, q.pose.orientation.w = msg.header, float(x), float(y), 1.0
                msg.poses.append(q)
            pub.publish(msg)

    def slow(self, now):
        m = self.mission
        self.plans(now, always=True)
        for name in self.robots:
            self.state[name].publish(String(data=m.state[name]))
            if name in m.battery:
                b = BatteryState()
                b.header.stamp, b.percentage, b.present = now, m.battery[name].level / 100.0, True
                b.power_supply_status = b.POWER_SUPPLY_STATUS_CHARGING if m.state[name] == "충전" else b.POWER_SUPPLY_STATUS_DISCHARGING
                self.battery[name].publish(b)
        self.status.publish(String(data=json.dumps(dict(
            time=round(m.t, 1), count=m.count, p40_jobs=len(m.p40_jobs), rs6_jobs=[len(j) for j in m.duty.jobs.values()],
            packed={n: c.picked for n, c in m.cells.items()}), ensure_ascii=False)))

    def close(self):
        self.node.destroy_node()
        if self.own:
            rclpy.shutdown()
