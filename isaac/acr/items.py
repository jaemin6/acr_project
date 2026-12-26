"""토트 속 물건. 랙에 있거나 옮기는 동안에는 보이기만 하고, 암 앞에 온 토트의 물건만 집을 수 있는 물체로 바꾼다.

물건 배치는 KINDS 가지를 미리 만들어 토트마다 하나를 고른다. 토트가 많아도 모양은 함께 쓰므로 느려지지 않는다.
"""
import random
from dataclasses import dataclass

KINDS = 16
CLASS = "/_ToteItems"          # 배치별 모양 (화면에는 나오지 않음)
LOOSE = "/World/Items"         # 집을 수 있게 풀어 놓은 물건
FLOOR = 0.015                  # 토트 바닥판 두께
CELLS = [(x, y) for y in (-0.17, 0.0, 0.17) for x in (-0.08, 0.08)]        # 토트 안의 여섯 자리 (토트 기준). 옆벽에 더 가까우면 암의 손목이 벽을 스친다
COLORS = ((0.85, 0.25, 0.2), (0.95, 0.75, 0.2), (0.3, 0.65, 0.35), (0.9, 0.9, 0.88), (0.45, 0.3, 0.65), (0.75, 0.55, 0.35))
DENSITY = 250.0                # 작은 종이 상자 정도 (kg/m³)


@dataclass
class Item:
    shape: str          # "box" 또는 "can". 암은 box 만 집는다
    size: tuple         # 토트의 x, y, 높이 방향 크기 (m)
    pos: tuple          # 토트 바닥 중심에서 물건 중심까지
    color: tuple


def layout(k):
    """k 번째 배치. 상자가 적어도 3개이고, 암이 양쪽 방향에서 모두 닿는 가운데 줄은 항상 상자다"""
    rng, out = random.Random(1000 + k), []
    side = ["box"] + [rng.choice(("box", "can")) for _ in range(3)]
    rng.shuffle(side)
    shapes = side[:2] + ["box", "box"] + side[2:]
    for (x, y), shape in zip(CELLS, shapes):
        h = rng.uniform(0.05, 0.10)
        if shape == "box":
            size = (rng.uniform(0.05, 0.10), rng.uniform(0.035, 0.06), h)      # 손가락은 y 방향으로 집는다 (최대 0.08)
        else:
            size = (rng.uniform(0.05, 0.07),) * 2 + (h,)
        out.append(Item(shape, size, (x + rng.uniform(-0.005, 0.005), y + rng.uniform(-0.01, 0.01), FLOOR + h / 2), rng.choice(COLORS)))
    return out


def kind_of(tote):
    """토트 번호로 배치를 정한다. 같은 토트는 항상 같다"""
    return random.Random(tote.split("/")[-1]).randrange(KINDS)


def draw(stage, path, item, pos=None):
    """물건 하나의 모양을 만든다"""
    from pxr import Gf, UsdGeom
    if item.shape == "box":
        g = UsdGeom.Cube.Define(stage, path)
        g.CreateSizeAttr(1.0)
        scale = item.size
    else:
        g = UsdGeom.Cylinder.Define(stage, path)
        g.CreateRadiusAttr(item.size[0] / 2)
        g.CreateHeightAttr(item.size[2])
        scale = (1, 1, 1)
    g.CreateDisplayColorAttr([Gf.Vec3f(*item.color)])
    if pos is not None:
        g.AddTranslateOp().Set(Gf.Vec3d(*pos))
    if item.shape == "box":
        g.AddScaleOp().Set(Gf.Vec3f(*scale))
    return g.GetPrim()


def define(stage):
    for k in range(KINDS):
        stage.CreateClassPrim(f"{CLASS}_{k}")
        for i, item in enumerate(layout(k)):
            draw(stage, f"{CLASS}_{k}/item_{i}", item, item.pos)


def fill(stage, tote):
    """새 토트에 물건 모양을 넣는다"""
    p = stage.DefinePrim(tote + "/contents", "Xform")
    p.GetReferences().AddInternalReference(f"{CLASS}_{kind_of(tote)}")
    p.SetInstanceable(True)


class Contents:
    """토트마다 남은 물건을 기억하고, 암 앞에서 풀었다가 다시 담는다"""

    def __init__(self, env):
        self.env, self.left, self.loose = env, {}, {}

    def items(self, tote):
        return self.left[tote] if tote in self.left else layout(kind_of(tote))

    def release(self, tote):
        """보이기만 하던 물건을 같은 자리의 진짜 물체로 바꾼다. {경로: Item}"""
        from pxr import Gf, UsdGeom, UsdPhysics
        stage, base = self.env.stage, self.env.pose(tote)
        self.hide(tote)
        out, name = {}, tote.split("/")[-1]
        for i, item in enumerate(self.items(tote)):
            path = f"{LOOSE}/{name}_{i}"
            xf = UsdGeom.Xform.Define(stage, path)
            m = Gf.Matrix4d().SetTranslate(Gf.Vec3d(item.pos[0], item.pos[1], item.pos[2] + 0.001)) * base
            xf.AddTransformOp().Set(m)
            shape = draw(stage, path + "/shape", item)
            UsdPhysics.CollisionAPI.Apply(shape)
            UsdPhysics.RigidBodyAPI.Apply(xf.GetPrim())
            UsdPhysics.MassAPI.Apply(xf.GetPrim()).CreateMassAttr(DENSITY * item.size[0] * item.size[1] * item.size[2])
            out[path] = item
        self.loose[tote] = out
        return out

    def pack(self, tote, taken=()):
        """taken 을 뺀 나머지를 지금 놓인 자리 그대로 토트에 붙인다"""
        inv, left = self.env.pose(tote).GetInverse(), []
        for path, item in self.loose.pop(tote).items():
            if path not in taken:
                p = (self.env.pose(path) * inv).ExtractTranslation()
                left.append(Item(item.shape, item.size, tuple(p), item.color))
                self.env.stage.RemovePrim(path)
        self.left[tote] = left
        self.env.stage.DefinePrim(tote + "/left", "Xform")
        for i, item in enumerate(left):
            draw(self.env.stage, f"{tote}/left/item_{i}", item, item.pos)

    def hide(self, tote):
        p = self.env.stage.GetPrimAtPath(tote + "/contents")
        if p:
            p.SetActive(False)
        self.env.stage.RemovePrim(tote + "/left")

    def reset(self):
        self.env.stage.RemovePrim(LOOSE)
        for tote in {*self.left, *self.loose}:
            self.env.stage.RemovePrim(tote + "/left")
            p = self.env.stage.GetPrimAtPath(tote + "/contents")
            if p:
                p.SetActive(True)
        self.left, self.loose = {}, {}
