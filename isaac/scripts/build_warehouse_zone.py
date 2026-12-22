from pxr import Usd, UsdGeom, UsdPhysics, Sdf

# ===== 스테이지 및 물리 씬 기본 설정 =====
stage = Usd.Stage.CreateInMemory()  # 또는 omni.usd.get_context().get_stage()
for _p in ("/World/Zone", "/World/Materials", "/World/P40_01", "/World/RS6_01"):
    if stage.GetPrimAtPath(_p):
        stage.RemovePrim(_p)

UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
UsdGeom.SetStageMetersPerUnit(stage, 1.0)
UsdPhysics.SetStageKilogramsPerUnit(stage, 1.0)
stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, "/World").GetPrim())
UsdPhysics.Scene.Define(stage, "/World/PhysicsScene")

# ===== 1. 구역 루트 (Zone) =====
UsdGeom.Xform.Define(stage, "/World/Zone")

# ===== 2. 바닥 (Floor) =====
UsdGeom.Cube.Define(stage, "/World/Zone/Floor")

# ===== 3. 랙 원본 (Prototype) 및 복제 (PointInstancer) =====
UsdGeom.Xform.Define(stage, "/World/Zone/Prototypes/rack")
inst = UsdGeom.PointInstancer.Define(stage, "/World/Zone/Racks")
inst.CreatePrototypesRel().SetTargets([Sdf.Path("/World/Zone/Prototypes/rack")])

# ===== 4. 통로별 설비 (PPS / Charger) =====
for i in range(num_aisles):  # aisles 개수만큼 반복
    UsdGeom.Cube.Define(stage, f"/World/Zone/PPS_{i}")
    UsdGeom.Cube.Define(stage, f"/World/Zone/Charger_{i}")

# ===== 5. 로봇 배치 루트 (USD Reference) =====
for name in ("P40_01", "RS6_01"):
    UsdGeom.Xform.Define(stage, "/World/" + name)