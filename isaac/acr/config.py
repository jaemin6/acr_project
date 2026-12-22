"""robots.yaml 을 읽고 잘못된 값을 미리 찾아낸다."""
import re

import yaml

TYPE_KEYS = ("usd", "prim", "track", "wheel_r", "half_w", "front", "back",
             "vmax", "wmax", "acc", "dec", "stop", "slow")
SETTINGS = dict(scan_hz=10.0, show_lidar=True, manual_acc=2.0, manual_status=True)


def load_config(path, root):
    with open(path, encoding="utf-8") as f:
        cfg = yaml.safe_load(f)
    cfg["settings"] = {**SETTINGS, **cfg["settings"]}
    errors = []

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
        r["route"] = [tuple(p) for p in r.get("route") or []]
        if any(len(p) != 2 for p in r["route"]):
            errors.append(f"robots.{name}: route 는 [[x, y], ...] 이어야 합니다")
    if errors:
        raise ValueError(f"{path} 설정 오류\n  - " + "\n  - ".join(errors))
    return cfg
