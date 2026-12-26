"""로봇 전체 관리와 키보드 조작."""
import math
import time

import carb.input
import omni.appwindow

from .mission import Mission
from .site_mission import SiteMission
from .robot import Robot, clamp, wrap


class Controller:
    def __init__(self, env, cfg):
        self.env, self.settings = env, cfg["settings"]
        self.robots = {n: Robot(env, n, cfg["types"][r["type"]], r["route"], self.settings)
                       for n, r in cfg["robots"].items()}
        for n, r in cfg["robots"].items():
            self.robots[n].battery = r.get("battery") or {}      # 이 로봇만 다르게 쓸 배터리 설정
        self.order = list(self.robots)
        self.selected = self.order[0] if self.order else None
        self.t = 0.0
        self.last_time = None      # 재생 중 마지막 시뮬레이션 시각
        self.next_draw = 0.0
        self._stat = None
        for r in self.robots.values():
            env.set_wheels(r.root, 0.0, 0.0)
        site = env.stage.GetPrimAtPath("/World/Zone").GetAttribute("acr:site").Get()        # 도면 맵이면 True
        self.mission = (SiteMission if site else Mission)(env, self.robots, cfg) if cfg["flow"]["enabled"] else None
        self.ros = None
        if self.settings.get("ros") and self.mission:
            from .ros import Bridge
            self.ros = Bridge(self.mission, self.robots)
        print("로봇:", ", ".join(f"{i + 1}={n}" for i, n in enumerate(self.order)))
        print("키: 1~9 로봇선택, M 자동/수동, 방향키 주행, X 정지, R 경로 재시작 (뷰포트 클릭 후)")

    # --- 매 프레임 (main.py 에서 호출)
    def update(self):
        if not self.env.is_playing():
            if self.env.is_stopped() and self.last_time is not None:   # Stop 을 누른 순간
                for r in self.robots.values():
                    r.reset()
                    self.env.set_wheels(r.root, 0.0, 0.0)
                if self.mission:
                    self.mission.reset()
                self.env.draw([])
                self.t = self.next_draw = 0.0
                self.last_time = None
            return
        now = self.env.time()
        dt = now - self.last_time if self.last_time is not None else 1 / 60
        self.last_time = now
        if dt <= 0:
            return
        dt = clamp(dt, 1e-4, 0.1)
        self.t += dt
        for r in self.robots.values():
            r.step(dt, self.t)
        if self.mission:
            self.mission.step(dt)
        if self.ros:
            self.ros.step(dt)
        if self.t >= self.next_draw:
            self.next_draw = self.t + 1.0 / self.settings["scan_hz"]
            self.env.draw([p for r in self.robots.values() for p in r.hits])
        self.print_status()

    def print_status(self):
        """수동 조작 중 1초마다 FPS, 배속, 명령/실제 속도를 출력"""
        r = self.robots.get(self.selected)
        if not (self.settings["manual_status"] and r and r.mode == "manual" and r.keys):
            self._stat = None
            return
        now, (x, y, yaw) = time.time(), r.pose2d()
        s = self._stat
        if s is None or s["r"] is not r:
            self._stat = dict(r=r, now=now, t=self.t, x=x, y=y, yaw=yaw, n=0, turn=0.0)
            return
        s["n"] += 1
        s["turn"] += wrap(yaw - s["yaw"])
        s["yaw"] = yaw
        real, sim = now - s["now"], max(self.t - s["t"], 1e-6)
        if real < 1.0:
            return
        print(f"[{r.name}] FPS {s['n'] / real:.0f} | 배속 {sim / real:.2f} | "
              f"전진 명령 {r.v:+.2f} 실제 {math.hypot(x - s['x'], y - s['y']) / sim:.2f} m/s | "
              f"회전 명령 {r.w:+.2f} 실제 {s['turn'] / sim:+.2f} rad/s | "
              f"여유 앞 {r.front[0]:.2f} 뒤 {r.back[0]:.2f} m")
        self._stat = None

    # --- 키보드
    def connect_keyboard(self):
        K = carb.input.KeyboardInput
        self._arrows = {K.UP: "UP", K.DOWN: "DOWN", K.LEFT: "LEFT", K.RIGHT: "RIGHT"}
        self._nums = {getattr(K, f"KEY_{i + 1}"): i for i in range(9)}
        self._keyboard = omni.appwindow.get_default_app_window().get_keyboard()
        self._input = carb.input.acquire_input_interface()
        self._sub = self._input.subscribe_to_keyboard_events(self._keyboard, self.on_key)

    def on_key(self, event, *_):
        K, T = carb.input.KeyboardInput, carb.input.KeyboardEventType
        r, key = self.robots.get(self.selected), event.input
        if event.type == T.KEY_RELEASE and key in self._arrows:
            for robot in self.robots.values():
                robot.keys.discard(self._arrows[key])
        elif event.type == T.KEY_PRESS and r:
            if key in self._arrows:
                if not self.env.is_playing():
                    print("Play 상태가 아니라서 움직이지 않습니다.")
                elif r.mode != "manual":
                    print(f"[{r.name}] 자동 모드입니다. M 을 눌러 수동으로 바꾸세요.")
                else:
                    r.keys.add(self._arrows[key])
            elif key == K.M:
                r.set_mode("manual" if r.mode == "auto" else "auto")
            elif key == K.X:
                r.set_mode("manual")
            elif key == K.R and r.task:
                print(f"[{r.name}] 임무 수행 중에는 경로를 시작할 수 없습니다.")
            elif key == K.R:
                r.goto(r.route)
                print(f"[{r.name}] 자동 경로를 처음부터 다시 시작")
            elif self._nums.get(key, 99) < len(self.order):
                self.selected = self.order[self._nums[key]]
                print(f"조종 로봇: {self.selected}")
        return True
