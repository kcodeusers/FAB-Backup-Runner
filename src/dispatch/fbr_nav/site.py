"""지도 선택: 환경 변수 FBR_MAP = practice (기본, 1 섹터 실습맵) | dual (최종 두 섹터 맵, 28 × 20 m).

fbr_nav 정적 지도(nav_map*.json)와 정차표가 같은 지도를 보도록 한 곳에서 정한다.
지도는 import 때 한 번 정해지므로 FBR_MAP 은 프로세스 시작 전에 둔다 (시뮬 · Isaac 노드 공통).
"""
from __future__ import annotations

import os
from pathlib import Path

HERE = Path(__file__).resolve().parent
MAPS = {"practice": HERE / "nav_map.json", "dual": HERE / "nav_map_dual.json"}


def profile() -> str:
    p = os.environ.get("FBR_MAP", "practice").strip() or "practice"
    if p not in MAPS:
        raise ValueError(f"FBR_MAP={p!r}: {sorted(MAPS)} 중 하나")
    return p


def nav_map_path() -> Path:
    """FBR_MAP_FILE 이 있으면 그 지도 파일 (최종 통합: src/fab_run/nav.py 가 운전 지도로 지정)."""
    if os.environ.get("FBR_MAP_FILE"):
        return Path(os.environ["FBR_MAP_FILE"]).resolve(strict=True)
    return MAPS[profile()]
