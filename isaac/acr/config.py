"""robots.yaml 을 읽고 잘못된 값을 미리 찾아낸다."""
import os
import re

import yaml

TYPE_KEYS = ("usd", "prim", "tool", "track", "wheel_r", "half_w", "front", "back",
             "vmax", "wmax", "acc", "dec", "stop", "slow")
SETTINGS = dict(ros=False, pose="true", scan_hz=10.0, qr_hz=30.0, qr_pos_sd=0.001, qr_yaw_sd=0.2, wheel_sd=0.0, show_lidar=True, manual_acc=2.0, manual_status=True)
TOTES = dict(size=[0.60, 0.40, 0.34], mass=[3.0, 30.0], fill=0.6, fill_bottom=False, seed=1)
FLOW = dict(enabled=True, inbound_every=60.0, inbound_max=1000, orders_after=0.0, orders_max=1000,
            work_sec=5.0, return_ratio=0.5, orders_ahead=0, pick_items=[1, 3])
BATTERY = dict(enabled=False, start=100.0, drain_move=0.05, drain_idle=0.01, charge=0.10,
               idle_low=60.0, idle_time=300.0, idle_max=1, urgent_low=30.0, urgent_full=50.0, stop_low=25.0)


def read(path):
    """설정 파일을 읽는다. base 가 있으면 그 파일을 먼저 읽고 다른 값만 덮어쓴다. robots 는 통째로 바꾼다"""
    with open(path, encoding="utf-8") as f:
        cfg = yaml.safe_load(f)
    if "base" not in cfg:
        return cfg
    out = read(path.parent / cfg.pop("base"))
    robots = cfg.pop("robots", None)
    merge(out, cfg)
    if robots:
        out["robots"] = robots
    return out


def merge(old, new):
    for key, value in new.items():
        if isinstance(value, dict) and isinstance(old.get(key), dict):
            merge(old[key], value)
        else:
            old[key] = value


def load_config(path, root):
    cfg = read(path)
    cfg["settings"] = {**SETTINGS, **cfg["settings"]}
    cfg["settings"]["pose"] = os.environ.get("ACR_POSE", cfg["settings"]["pose"])      # 시험할 때 바꿔 보기 쉽게
    cfg["totes"] = {**TOTES, **(cfg.get("totes") or {})}
    cfg["flow"] = {**FLOW, **(cfg.get("flow") or {})}
    cfg["battery"] = {**BATTERY, **(cfg.get("battery") or {})}
    errors = []
    if cfg["settings"]["pose"] not in ("true", "estimated"):
        errors.append("settings: pose 는 \"true\" 또는 \"estimated\" 여야 합니다")
    t = cfg["totes"]
    if len(t["size"]) != 3 or min(t["size"]) <= 0 or not 0 < t["mass"][0] <= t["mass"][1]:
        errors.append("totes: size 는 [깊이, 폭, 높이], mass 는 [최소, 최대] 이고 0보다 커야 합니다")
    if not 0 <= t["fill"] <= 1:
        errors.append("totes: fill 은 0~1 이어야 합니다")
    b = cfg["battery"]
    if not 0 < b["start"] <= 100 or not 0 < b["idle_low"] <= 100 or b["idle_time"] <= 0:
        errors.append("battery: start 와 idle_low 는 0~100, idle_time 은 0보다 커야 합니다")
    if not 0 < b["urgent_low"] < min(b["idle_low"], b["urgent_full"]) or b["urgent_full"] > 100:
        errors.append("battery: urgent_low 는 idle_low 와 urgent_full 보다 작아야 합니다")
    if not 0 < b["stop_low"] < b["urgent_low"]:
        errors.append("battery: stop_low 는 0보다 크고 urgent_low 보다 작아야 합니다")
    if min(b["drain_move"], b["drain_idle"]) < 0 or b["charge"] <= 0:
        errors.append("battery: 소모 속도는 0 이상, charge 는 0보다 커야 합니다")

    def resolve(rel):
        full = root / rel
        if not full.is_file():
            errors.append(f"파일이 없습니다: {full}")
        return str(full)

    cfg["settings"]["map"] = resolve(cfg["settings"]["map"])
    for name, t in cfg["types"].items():
        missing = [k for k in TYPE_KEYS if k not in t]
        if missing:
            errors.append(f"types.{name}: 빠진 값 {missing}")
        if "usd" in t:
            t["usd"] = resolve(t["usd"])
    for name, r in cfg["robots"].items():
        if not re.fullmatch(r"[A-Za-z_]\w*", name, re.ASCII):
            errors.append(f"robots.{name}: 이름은 영문, 숫자, _ 만 쓸 수 있습니다")
        if r.get("type") not in cfg["types"]:
            errors.append(f"robots.{name}: 없는 종류 '{r.get('type')}'")
        if len(r.get("start") or []) != 3:
            errors.append(f"robots.{name}: start 는 [x, y, 방향] 이어야 합니다")
        r["battery"] = r.get("battery") or {}
        if set(r["battery"]) - set(BATTERY):
            errors.append(f"robots.{name}: battery 에 없는 설정 {sorted(set(r['battery']) - set(BATTERY))}")
        r["route"] = [tuple(p) for p in r.get("route") or []]
        if any(len(p) != 2 for p in r["route"]):
            errors.append(f"robots.{name}: route 는 [[x, y], ...] 이어야 합니다")
    if errors:
        raise ValueError(f"{path} 설정 오류\n  - " + "\n  - ".join(errors))
    return cfg
