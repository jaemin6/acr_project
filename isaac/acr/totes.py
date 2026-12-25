"""랙의 보관 위치(슬롯)를 계산하고 토트를 개별 물체로 배치한다.

위치 번호: R02-B05-L1-S2 = 랙 줄 2, 칸 5, 단 1, 자리 2 (모두 1부터, 줄은 남쪽부터, 칸과 자리는 서쪽부터)
토트 번호: T0001 ... 토트는 옮겨 다니므로 위치 번호와 따로 둔다.
"""
import random
from dataclasses import dataclass

from pxr import Gf, Sdf, UsdGeom, UsdPhysics, UsdShade

from . import site

RACKS = "/World/Zone/Racks"
TOTES = "/World/Totes"
TOTE_CLASS = "/_ToteShape"     # 모든 토트가 함께 쓰는 모양 (화면에는 나오지 않음)
WALL = 0.015                   # 토트 벽 두께
DROP = 0.001                   # 선반에 파묻히지 않게 띄우는 높이


@dataclass(frozen=True)
class Slot:
    id: str
    row: int
    bay: int
    level: int
    pos: tuple      # 토트 바닥 중심이 놓일 월드 좌표
    depth: int = 1  # 1 = 통로 쪽, 2 = 안쪽 줄


def read_slots(stage, cfg):
    """맵의 랙 위치와 선반 높이를 읽어 {위치 번호: Slot} 을 만든다."""
    if stage.GetPrimAtPath("/World/Zone").GetAttribute("acr:site").Get():       # 도면 맵은 치수를 acr/site.py 에서 읽는다
        n = len(stage.GetPrimAtPath("/World/Zone").GetAttribute("acr:aisles").Get())
        return {i: Slot(i, s.row, s.bay, s.level, s.pos, s.depth) for i, s in site.slots(n).items()}
    inst = UsdGeom.PointInstancer.Get(stage, RACKS)
    racks = [tuple(p) for p in inst.GetPositionsAttr().Get()]
    proto = stage.GetPrimAtPath(inst.GetPrototypesRel().GetTargets()[0])
    levels, centers = proto.GetAttribute("acr:levels").Get(), proto.GetAttribute("acr:slotX").Get()
    depth, width, height = cfg["size"]
    if depth > proto.GetAttribute("acr:depth").Get() or any(b - a <= width for a, b in zip(centers, centers[1:])):
        raise ValueError(f"토트 {cfg['size']} 가 선반 자리보다 큽니다")
    if any(b - a <= height for a, b in zip(levels, levels[1:])):
        raise ValueError(f"토트 높이 {height} m 가 선반 간격보다 큽니다")

    xs = sorted({round(x, 2) for x, _, _ in racks})
    ys = sorted({round(y, 2) for _, y, _ in racks})
    slots = {}
    for x, y, z in sorted(racks, key=lambda p: (p[1], p[0])):
        row, bay = ys.index(round(y, 2)) + 1, xs.index(round(x, 2)) + 1
        for level, top in enumerate(levels, 1):
            for s, dx in enumerate(centers, 1):
                name = f"R{row:02d}-B{bay:02d}-L{level}-S{s}"
                slots[name] = Slot(name, row, bay, level, (x + dx, y, z + top))
    return slots


def define_shape(stage, cfg):
    """위가 열린 상자 모양 + 보이지 않는 상자 충돌체. 원점은 바닥 중심."""
    depth, width, h = cfg["size"]
    stage.CreateClassPrim(TOTE_CLASS)
    mat = UsdShade.Material.Define(stage, TOTE_CLASS + "/material")
    api = UsdPhysics.MaterialAPI.Apply(mat.GetPrim())
    api.CreateStaticFrictionAttr(0.6)
    api.CreateDynamicFrictionAttr(0.5)

    def box(name, size, pos, color=(0.15, 0.4, 0.75)):
        c = UsdGeom.Cube.Define(stage, f"{TOTE_CLASS}/{name}")
        c.CreateSizeAttr(1.0)
        c.AddTranslateOp().Set(Gf.Vec3d(*pos))
        c.AddScaleOp().Set(Gf.Vec3f(*size))
        c.CreateDisplayColorAttr([Gf.Vec3f(*color)])
        return c

    box("bottom", (width, depth, WALL), (0, 0, WALL / 2))
    for i, s in enumerate((-1, 1)):
        box(f"side_{i}", (WALL, depth, h), (s * (width - WALL) / 2, 0, h / 2))
        box(f"end_{i}", (width, WALL, h), (0, s * (depth - WALL) / 2, h / 2), (0.1, 0.3, 0.6))
    col = box("collider", (width, depth, h), (0, 0, h / 2))
    col.CreatePurposeAttr("guide")
    UsdPhysics.CollisionAPI.Apply(col.GetPrim())
    UsdShade.MaterialBindingAPI.Apply(col.GetPrim()).Bind(mat, materialPurpose="physics")


def add_totes(stage, cfg):
    """fill 비율만큼 슬롯을 골라 토트를 놓고 {토트 번호: 위치 번호} 를 돌려준다."""
    slots = read_slots(stage, cfg)
    # 맨 아래 단은 RS6 와 P40 이 토트를 주고받는 자리라 비워 둔다
    names = [n for n, s in slots.items() if s.level > 1 or cfg["fill_bottom"]]
    # seed 가 같으면 항상 같은 배치가 나온다
    rng = random.Random(cfg["seed"])
    chosen = set(rng.sample(names, round(len(names) * cfg["fill"])))
    placed = {}
    define_shape(stage, cfg)
    UsdGeom.Xform.Define(stage, TOTES)
    for name in names:
        if name in chosen:
            tid = f"T{len(placed) + 1:04d}"
            add_tote(stage, tid, slots[name].pos, rng.uniform(*cfg["mass"]), name)
            placed[tid] = name
    print(f"토트: {len(placed)}개 / 보관 위치 {len(names)}곳")
    return placed


def add_tote(stage, tid, pos, mass, slot="", yaw=0.0):
    """토트 하나를 만든다. 재생 중에도 부를 수 있다 (인바운드)"""
    x, y, z = pos
    xf = UsdGeom.Xform.Define(stage, f"{TOTES}/{tid}")
    xf.AddTranslateOp().Set(Gf.Vec3d(x, y, z + DROP))
    if yaw:
        xf.AddRotateZOp().Set(float(yaw))
    prim = xf.GetPrim()
    UsdPhysics.RigidBodyAPI.Apply(prim)
    UsdPhysics.MassAPI.Apply(prim).CreateMassAttr(round(mass, 1))
    prim.CreateAttribute("acr:slot", Sdf.ValueTypeNames.String).Set(slot)   # 처음 놓인 위치
    shape = stage.DefinePrim(f"{TOTES}/{tid}/shape", "Xform")
    shape.GetReferences().AddInternalReference(TOTE_CLASS)
    shape.SetInstanceable(True)
    return f"{TOTES}/{tid}"
