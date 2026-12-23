"""랙의 보관 위치(슬롯)를 계산하고 토트를 개별 물체로 배치한다.

위치 번호: R02-B05-L1-S2 = 랙 줄 2, 칸 5, 단 1, 자리 2 (모두 1부터, 줄은 남쪽부터, 칸과 자리는 서쪽부터)
토트 번호: T0001 ... 토트는 옮겨 다니므로 위치 번호와 따로 둔다.
"""
import random
from dataclasses import dataclass

from pxr import Gf, Sdf, UsdGeom, UsdPhysics, UsdShade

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


def read_slots(stage, cfg):
    """맵의 랙 위치와 선반 높이를 읽어 {위치 번호: Slot} 을 만든다."""
    inst = UsdGeom.PointInstancer.Get(stage, RACKS)
    racks = [tuple(p) for p in inst.GetPositionsAttr().Get()]
    proto = stage.GetPrimAtPath(inst.GetPrototypesRel().GetTargets()[0])
    shelves = []
    for p in proto.GetChildren():
        if p.GetName().startswith("shelf_"):
            size = p.GetAttribute("xformOp:scale").Get()
            shelves.append((p.GetAttribute("xformOp:translate").Get()[2] + size[2] / 2, size[0], size[1]))
    shelves.sort()
    n, (depth, width, height) = cfg["per_shelf"], cfg["size"]
    pitch = shelves[0][1] / n
    if width > pitch or depth > shelves[0][2]:
        raise ValueError(f"토트 {cfg['size']} 가 선반 자리({shelves[0][2]:.3f} x {pitch:.3f} m)보다 큽니다")
    if any(b[0] - a[0] <= height for a, b in zip(shelves, shelves[1:])):
        raise ValueError(f"토트 높이 {height} m 가 선반 간격보다 큽니다")

    xs = sorted({round(x, 2) for x, _, _ in racks})
    ys = sorted({round(y, 2) for _, y, _ in racks})
    slots = {}
    for x, y, z in sorted(racks, key=lambda p: (p[1], p[0])):
        row, bay = ys.index(round(y, 2)) + 1, xs.index(round(x, 2)) + 1
        for level, (top, _, _) in enumerate(shelves, 1):
            for s in range(n):
                name = f"R{row:02d}-B{bay:02d}-L{level}-S{s + 1}"
                pos = (x + (s - (n - 1) / 2) * pitch, y, z + top)
                slots[name] = Slot(name, row, bay, level, pos)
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
    names = list(slots)
    # seed 가 같으면 항상 같은 배치가 나온다
    rng = random.Random(cfg["seed"])
    chosen = set(rng.sample(names, round(len(names) * cfg["fill"])))
    placed = {}
    define_shape(stage, cfg)
    UsdGeom.Xform.Define(stage, TOTES)
    for name in names:
        if name not in chosen:
            continue
        tid = f"T{len(placed) + 1:04d}"
        x, y, z = slots[name].pos
        xf = UsdGeom.Xform.Define(stage, f"{TOTES}/{tid}")
        xf.AddTranslateOp().Set(Gf.Vec3d(x, y, z + DROP))
        prim = xf.GetPrim()
        UsdPhysics.RigidBodyAPI.Apply(prim)
        UsdPhysics.MassAPI.Apply(prim).CreateMassAttr(round(rng.uniform(*cfg["mass"]), 1))
        prim.CreateAttribute("acr:slot", Sdf.ValueTypeNames.String).Set(name)   # 처음 놓인 위치
        shape = stage.DefinePrim(f"{TOTES}/{tid}/shape", "Xform")
        shape.GetReferences().AddInternalReference(TOTE_CLASS)
        shape.SetInstanceable(True)
        placed[tid] = name
    print(f"토트: {len(placed)}개 / 보관 위치 {len(slots)}곳")
    return placed
