"""P40 리프트: 토트를 밑에서 들어 올린다. 토트는 고정하지 않고 받침의 마찰로 실려 간다."""
from pxr import Gf

from .axes import Axes, TaskError

RAISE = 0.03          # 레일에서 토트를 띄우는 높이 (인바운드 턱 0.02 m 를 넘어야 한다)
ON_TRAY = 0.05        # 받침 중심과 토트 중심의 허용 어긋남 (m)


class Lifter(Axes):
    AXES = {"lift": (0.15, 0.4)}
    TOL = {"lift": 0.004}
    HOME = {"lift": 0.0}

    def __init__(self, env, root):
        self.tray_z0 = env.stage.GetPrimAtPath(root).GetAttribute("acr:trayZ0").Get()
        self.plate = root + "/turn_plate"
        self.top = self.tray_z0 - 0.273          # turn_plate 원점에서 받침 윗면까지 (create_p40.py)
        super().__init__(env, root)

    def write(self):
        self.env.set_target(self.root + "/joints/linear_motor", "linear", self.cmd["lift"])

    def actual(self):
        return {"lift": self.rel(self.plate, self.base).ExtractTranslation()[2] + self.top - self.tray_z0}

    def raise_to(self, z):
        """받침 윗면을 월드 높이 z 로"""
        yield from self.move(lift=max(0.0, z - self.tray_z0))

    def offset(self, tote):
        """받침 윗면 중심 기준 토트 바닥 중심의 위치"""
        return self.rel(tote, self.plate).ExtractTranslation() - Gf.Vec3d(0, 0, self.top)

    def check(self, tote):
        d = self.offset(tote)
        if max(abs(d[0]), abs(d[1])) > ON_TRAY or abs(d[2]) > 0.01:
            raise TaskError(f"토트가 받침 위에 없습니다 ({d[0]:+.3f}, {d[1]:+.3f}, {d[2]:+.3f}) m")
