"""ROS 2 연동. 표준 메시지만 쓴다. 켜는 방법: main.py --ros

내보냄
  /clock                     rosgraph_msgs/Clock        시뮬레이션 시각
  /tf                        tf2_msgs/TFMessage         map -> <로봇>/base_link
  /<로봇>/odom               nav_msgs/Odometry          위치와 속도 (map 기준)
  /<로봇>/battery            sensor_msgs/BatteryState
  /<로봇>/state              std_msgs/String            지금 하는 일
  /<작업대>/joint_states     sensor_msgs/JointState     프랑카 암 관절
  /acr/status                std_msgs/String (JSON)     처리한 수, 기다리는 일
받음
  /acr/order                 std_msgs/String            토트 번호 (비우면 아무거나) 를 주문한다
  /<P40>/goal_pose           geometry_msgs/PoseStamped  가장 가까운 QR 로 보낸다. 하던 일을 마친 뒤 경로를 점유하고 간다
"""
import json
import math

import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Odometry
from rclpy.executors import SingleThreadedExecutor
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import BatteryState, JointState
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage

RATE, SLOW = 20.0, 1.0         # 위치와 관절을 내보내는 횟수, 상태를 내보내는 횟수 (1초에)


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
        self.odom = {r: n.create_publisher(Odometry, f"/{r}/odom", 10) for r in robots}
        self.battery = {r: n.create_publisher(BatteryState, f"/{r}/battery", 10) for r in robots}
        self.state = {r: n.create_publisher(String, f"/{r}/state", 10) for r in robots}
        self.joints = {c: n.create_publisher(JointState, f"/{c}/joint_states", 10) for c in mission.cells}
        n.create_subscription(String, "/acr/order", self.on_order, 10)
        for r in mission.home:
            n.create_subscription(PoseStamped, f"/{r}/goal_pose", lambda m, r=r: self.on_goal(r, m), 10)
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(n)
        self.next = self.next_slow = 0.0
        self.t = 0.0
        self.last = {}

    # --- 받은 명령
    def on_order(self, msg):
        ok = self.mission.request_order(msg.data.strip())
        self.node.get_logger().info(f"주문 '{msg.data}': {'받음' if ok else '꺼낼 수 없음'}")

    def on_goal(self, name, msg):
        p = msg.pose.position
        goal = self.mission.send(name, (p.x, p.y))
        self.node.get_logger().info(f"{name} 목표 ({p.x:.2f}, {p.y:.2f}) -> " + (f"QR {goal}" if goal else "갈 수 없는 곳"))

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
            self.odom[name].publish(o)
            f = TransformStamped()
            f.header, f.child_frame_id = o.header, o.child_frame_id
            f.transform.translation.x, f.transform.translation.y = float(x), float(y)
            f.transform.rotation = o.pose.pose.orientation
            frames.append(f)
        self.tf.publish(TFMessage(transforms=frames))
        for name, cell in self.mission.cells.items():
            j = JointState()
            j.header.stamp = now
            j.name = [f"panda_joint{i}" for i in range(1, 8)] + ["panda_finger_joint1", "panda_finger_joint2"]
            j.position = [float(q) for q in cell.arm.q] + [float(cell.arm.finger)] * 2
            self.joints[name].publish(j)

    def slow(self, now):
        m = self.mission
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
