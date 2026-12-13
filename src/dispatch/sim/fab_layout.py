"""현실 비율 300mm 팹 레이아웃 생성기 (이산 시뮬용 전체 팹).

구조 (unified AMHS, 스파인형):
- 가운데 인터베이 메인 레일 2트랙(동행·서행)이 레이스트랙 루프를 이루고, 중간에 되돌아가는 바이패스
- 메인 레일 위아래로 베이가 빗살처럼 붙고, 베이마다 일방통행 인트라베이 루프
  (메인에서 분기해 들어가 한 바퀴 돌고 하류에서 합류)
- 베이 입구에 베이 스토커, 루프 양쪽 아래에 장비(로드포트 1개씩)

수치 근거 (FabSpec 기본값):
- 베이 길이 25~50 m, 베이당 장비 10~30대, 베이당 OHT 최대 15대, 인터베이 2~4트랙
  → TSMC, "Optimization of AMHS Design for a Semiconductor Foundry Fab", WSC 2013
- 규모: 10베이·장비 100대(6종)·OHT 120대 → Systems 2026 테스트베드와 같은 규모
- OHT 직선 5 m/s, 곡선 2.5 m/s, 적재·하역 각 25 s
  → Ahn 외, "Schedule-Informed Empty-Vehicle Dispatching for OHT Systems", Systems 2026
- 베이 피치(폭) 12 m, 루프 폭 3 m, 메인 트랙 간격 4 m는 대표 치수 가정
"""
from __future__ import annotations

import json
from collections import Counter
from dataclasses import asdict, dataclass, field

BAY_TYPES = ["photo", "etch", "depo", "diffusion", "cmp", "metrology"]
# 10베이·장비 6종 (Systems 2026 테스트베드: 10베이, 장비 100대, 6종)
# 북쪽·남쪽에 같은 공정이 몰리지 않게 섞어 배치
DEFAULT_MIX = ["photo", "etch", "depo", "diffusion", "cmp",
               "metrology", "depo", "photo", "etch", "diffusion"]


@dataclass
class FabSpec:
    bays_per_side: int = 5            # 북·남 각 5 = 10베이 (Systems 2026 테스트베드)
    bay_length: float = 40.0          # m (TSMC 25~50)
    bay_pitch: float = 12.0           # m (가정)
    loop_width: float = 3.0           # m (가정)
    tools_per_side: int = 5           # 베이당 10대 → 100대 (Systems 2026: 베이당 10대)
    track_gap: float = 4.0            # 메인 2트랙 간격 (가정)
    end_margin: float = 10.0
    bypass_every: int = 3             # 3베이마다 되돌아가는 바이패스
    bay_mix: list[str] = field(default_factory=lambda: list(DEFAULT_MIX))
    amr_bay: str = "N01"              # Isaac 장면과 대응하는 베이 (지상 AMR 보조 구역)


class Builder:
    def __init__(self):
        self.nodes: list[tuple[float, float]] = []
        self.index: dict[tuple[float, float], int] = {}
        self.edges: list[dict] = []

    def node(self, x, y):
        key = (round(x, 3), round(y, 3))
        if key not in self.index:
            self.index[key] = len(self.nodes)
            self.nodes.append(key)
        return self.index[key]

    def edge(self, a, b, zone, curve=False):
        (ax, ay), (bx, by) = a, b
        length = abs(ax - bx) + abs(ay - by)
        self.edges.append({"from": self.node(*a), "to": self.node(*b), "length": round(length, 3),
                           "zone": zone, "curve": curve})

    def path(self, pts, zone, curve_flags=None):
        for i, (a, b) in enumerate(zip(pts, pts[1:])):
            self.edge(a, b, zone, bool(curve_flags and curve_flags[i]))


def build(spec: FabSpec | None = None) -> dict:
    s = spec or FabSpec()
    b = Builder()
    yN, yS = s.track_gap / 2, -s.track_gap / 2
    n = s.bays_per_side
    X = 2 * s.end_margin + (n - 1) * s.bay_pitch
    centers = [s.end_margin + i * s.bay_pitch for i in range(n)]
    half = s.loop_width / 2
    stations = {}
    north_breaks, south_breaks = {0.0, X}, {0.0, X}
    bay_types = {}
    mix = iter(s.bay_mix)

    def ib_zone(side, x):
        return f"ib_{side}{min(int(x // (s.bay_pitch * 2)), n)}"

    for side in ("N", "S"):
        for i, xc in enumerate(centers):
            bay = f"{side}{i:02d}"
            btype = next(mix)
            bay_types[bay] = btype
            sign = 1 if side == "N" else -1
            y0 = yN if side == "N" else yS
            # 북쪽 베이: 메인 동행(x 증가) 트랙에서 상류(x-half) 분기, 하류(x+half) 합류
            # 남쪽 베이: 메인 서행(x 감소) 트랙에서 상류(x+half) 분기, 하류(x-half) 합류
            x_in, x_out = (xc - half, xc + half) if side == "N" else (xc + half, xc - half)
            (north_breaks if side == "N" else south_breaks).update({x_in, x_out})
            y_conn = y0 + sign * 2.0
            y_far = y_conn + sign * s.bay_length
            # 베이 입구 1.5 m에 스토커, 그 뒤로 장비를 같은 간격으로 (끝 1 m 여유)
            stk_y = y_conn + sign * 1.5
            spacing = (s.bay_length - 2.5) / s.tools_per_side
            tool_ys = [y_conn + sign * (1.5 + spacing * k) for k in range(1, s.tools_per_side + 1)]
            out_dx = -1.5 if side == "N" else 1.5   # 장비는 레일 바깥쪽 바닥
            stations[f"{bay}_STK"] = {"pt": (x_in, stk_y), "bay": bay, "type": "stocker",
                                      "floor": (x_in + out_dx, stk_y)}
            for k, y in enumerate(tool_ys, 1):
                stations[f"{bay}_T{k:02d}"] = {"pt": (x_in, y), "bay": bay, "type": btype,
                                              "floor": (x_in + out_dx, y)}
            for k, y in enumerate(reversed(tool_ys), s.tools_per_side + 1):
                stations[f"{bay}_T{k:02d}"] = {"pt": (x_out, y), "bay": bay, "type": btype,
                                              "floor": (x_out - out_dx, y)}
            up = [(x_in, y0), (x_in, y_conn), (x_in, stk_y), *[(x_in, y) for y in tool_ys], (x_in, y_far)]
            b.path(up, bay, [True] + [False] * (len(up) - 2))
            b.edge((x_in, y_far), (x_out, y_far), bay, curve=True)
            down = [(x_out, y_far), *[(x_out, y) for y in reversed(tool_ys)], (x_out, y_conn), (x_out, y0)]
            b.path(down, bay, [False] * (len(down) - 2) + [True])
            # 베이 안 순환 연결: 빈 OHT가 인터베이로 안 나가고 베이 루프를 돌며 대기할 수 있게
            b.edge((x_out, y_conn), (x_in, y_conn), bay, curve=True)

    # 바이패스: 북(동행) → 남(서행)으로 되돌아가는 짧은 연결, 반대 방향은 3 m 옆
    bypass = []
    for i in range(s.bypass_every, n, s.bypass_every):
        xb = (centers[i - 1] + centers[i]) / 2
        bypass.append(xb)
        north_breaks.add(xb)
        south_breaks.update({xb, xb + 3.0})
        north_breaks.add(xb + 3.0)
        b.edge((xb, yN), (xb, yS), f"ib_X{i}", curve=True)
        b.edge((xb + 3.0, yS), (xb + 3.0, yN), f"ib_X{i}", curve=True)
    # 메인 트랙
    xs = sorted(north_breaks)
    for a, c in zip(xs, xs[1:]):
        b.edge((a, yN), (c, yN), ib_zone("N", a))
    xs = sorted(south_breaks, reverse=True)
    for a, c in zip(xs, xs[1:]):
        b.edge((a, yS), (c, yS), ib_zone("S", c))
    # 레이스트랙 양 끝 U턴
    b.edge((X, yN), (X, yS), "ib_E", curve=True)
    b.edge((0.0, yS), (0.0, yN), "ib_W", curve=True)

    indeg = Counter(e["to"] for e in b.edges)
    merges = {f"M{i}": nid for i, nid in enumerate(sorted(n_ for n_, d in indeg.items() if d >= 2))}
    st = {name: {"node": b.node(*v["pt"]), "bay": v["bay"], "type": v["type"],
                 "floor": [round(v["floor"][0], 3), round(v["floor"][1], 3)]}
          for name, v in stations.items()}
    return {
        "source": "sim/fab_layout.py (FabSpec, 공개 논문 수치 기반 대표 팹)",
        "spec": asdict(s),
        "bay_types": bay_types,
        "nodes": [list(p) for p in b.nodes],
        "edges": b.edges,
        "merges": merges,
        "stations": st,
        "vehicles": {},
    }


if __name__ == "__main__":
    import sys
    g = build()
    out = sys.argv[1] if len(sys.argv) > 1 else "data/fab_full.json"
    with open(out, "w", encoding="utf-8") as f:
        json.dump(g, f, ensure_ascii=False)
    total = sum(e["length"] for e in g["edges"])
    tools = sum(v["type"] != "stocker" for v in g["stations"].values())
    print(f"bays {len(g['bay_types'])}, tools {tools}, stockers {len(g['stations']) - tools}, "
          f"track {total:.0f} m, nodes {len(g['nodes'])}, edges {len(g['edges'])}, merges {len(g['merges'])}")
