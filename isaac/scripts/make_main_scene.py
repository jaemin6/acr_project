# -*- coding: utf-8 -*-
"""
build_warehouse_zone.usd 를 [맵] + [로봇 참조] 로 분리해 scenes/main.usd 를 만든다.
Isaac Sim 4.5.0: Window > Script Editor 에서 실행.
"""
import os
import shutil

from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics

ROOT = "/home/jemini/acr_project/isaac"

# ===== 추가할 로봇: 이름, x[m], y[m], 방향[도] =====
ADD = [
]

# 종류: (main.usd 기준 로봇 USD 경로, 그 안의 로봇 Prim)
TYPES = {
    "P40_": ("../assets/robots/p40.usd", "/World/P40"),
    "RS6_": ("../assets/robots/rs6.usd", "/World/RS6"),
}
SRC = ROOT + "/scenes/build_warehouse_zone.usd"
MAP = ROOT + "/assets/env/warehouse_map.usd"
MAIN = ROOT + "/scenes/main.usd"


def type_of(name):
    pass


def robots_in(stage):
    pass


def split():
    """맵에서 로봇을 빼고 main.usd 를 새로 만든다."""
    pass


def main():
    pass


main()