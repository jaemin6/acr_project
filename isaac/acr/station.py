"""작업 구역: 새 토트가 들어오는 인바운드와, 작업 후 내보내는 PPS."""
from pxr import Gf, PhysxSchema

STATIONS = "/World/Zone/Stations"
SPEED = 0.25          # 컨베이어 속도 (m/s)


class Station:
    def __init__(self, env, path):
        self.env, self.name = env, path.split("/")[-1]
        prim = env.stage.GetPrimAtPath(path)
        self.kind = prim.GetAttribute("acr:kind").Get()
        self.dock = tuple(prim.GetAttribute("acr:dock").Get())
        end = prim.GetAttribute("acr:beltEnd").Get()       # 도면 맵의 PPS 에는 컨베이어가 없다
        self.belt_end = tuple(end) if end else None
        self.belts = [PhysxSchema.PhysxSurfaceVelocityAPI(env.stage.GetPrimAtPath(f"{path}/{n}"))
                      for n in ("rail_0", "rail_1", "belt") if end]
        self.reset()

    def reset(self):
        self.tote = None        # 도크나 컨베이어 위의 토트
        self.reserved = False   # P40 이 토트를 가지고 오는 중
        self.moving = 0
        self.belt(0)

    @property
    def free(self):
        return self.tote is None and not self.reserved

    def belt(self, direction):
        self.moving = direction
        for b in self.belts:
            b.GetSurfaceVelocityAttr().Set(Gf.Vec3f(direction * SPEED, 0, 0))

    def bring(self, tote):
        """컨베이어 끝의 토트를 도크로 보낸다"""
        self.tote = tote
        self.belt(1)

    def send(self):
        """도크의 토트를 컨베이어 끝으로 내보낸다"""
        self.belt(-1)
        self.env.wake(self.tote)

    def step(self):
        """이번 프레임에 토트가 도착했으면 "dock" 또는 "end" 를 돌려준다"""
        if not self.moving:
            return None
        x = self.env.pose(self.tote).ExtractTranslation()[0]
        if self.moving > 0 and x >= self.dock[0] - 0.005:
            self.belt(0)
            return "dock"
        if self.moving < 0 and x <= self.belt_end[0] + 0.02:
            self.belt(0)
            return "end"
        return None


def find_stations(env):
    return [Station(env, str(p.GetPath())) for p in env.stage.GetPrimAtPath(STATIONS).GetChildren()]
