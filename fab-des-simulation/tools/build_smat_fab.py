"""SMAT2022 공개 팹 데이터 → data/fab_smat2022.json (실제 팹 수준 이산 시뮬 입력).

SMAT2022: K. Lee, S. Song, D. Chang, S. Park (아주대), "SMAT2022: Semiconductor Manufacturing
AMHS Testbed", Winter Simulation Conference 2022 — SMT2020(Kopp 외, IEEE TSM 2020)에 실제 팹
AMHS(레일·베이·장비·포트·OHT·ZCU 구역 제어)를 더한 공개 데이터셋.
https://github.com/kwoo-lee/SMAT2022

    git clone --depth 1 https://github.com/kwoo-lee/SMAT2022.git ~/SMAT2022
    python3 tools/build_smat_fab.py ~/SMAT2022            # 기본 dataset 4 (LVHM_E, 논문 검증용)

필요: openpyxl (sudo apt install python3-openpyxl)
"""
import argparse
import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def sheets(path, names=None):
    import openpyxl
    wb = openpyxl.load_workbook(path, read_only=True)
    out = {}
    for ws in wb.worksheets:
        if names and ws.title not in names:
            continue
        rows = list(ws.iter_rows(values_only=True))
        out[ws.title] = rows[1:]
    return out


def to_min(v, unit):
    if v is None:
        return 0.0
    v = float(v)
    return {"min": v, "hr": v * 60, "sec": v / 60, "day": v * 1440}.get(unit, v)


def build(smat_dir: Path, dataset: str):
    d = smat_dir / "General Data" / f"dataset {dataset}"
    smat = next(d.glob("SMAT_2022_*.xlsx"))
    smt = next(d.glob("SMT_2020_*.xlsx"))
    S = sheets(smat)
    T = sheets(smt, {"Toolgroups", "Lotrelease", "Breakdown", "PM"} | {f"Route_Product_{i}" for i in range(1, 11)})

    # ---- 레일: 주소(노드) + 레일(방향 엣지). 좌표 mm → m
    names = [r[0] for r in S["Address"]]
    nid = {n: i for i, n in enumerate(names)}
    nodes = [[round(r[2] / 1000, 4), round(r[3] / 1000, 4)] for r in S["Address"]]
    zcu_names = sorted({r[4] for r in S["Address"] if r[4]})
    # 모든 주소가 NONE인 ZCU(구역 제어 없음)는 뺀다
    real = {z for z in zcu_names if any(r[4] == z and r[5] in ("STOP", "RESET") for r in S["Address"])}
    zid = {z: i for i, z in enumerate(sorted(real))}
    node_zone = [zid.get(r[4], -1) for r in S["Address"]]
    node_ztype = [{"STOP": 1, "RESET": 2}.get(r[5], 0) for r in S["Address"]]
    bays = [{"name": r[0], "type": r[2], "neighbors": (r[4] or "").split(",")} for r in S["Bay"]]
    bay_idx = {b["name"]: i for i, b in enumerate(bays)}
    edges, eid = [], {}
    for r in S["Rail"]:
        a, b = nid[r[3]], nid[r[4]]
        L = math.dist(nodes[a], nodes[b])
        eid[r[0]] = len(edges)
        edges.append([a, b, round(L, 4), int(r[6] or 0), float(r[5]), bay_idx[r[2]]])

    # ---- 장비·스토커·포트
    ports = {}
    for p in S["Port"]:
        if p[2] in ("EQPPort", "COMMIT", "COMPLETE") or (p[3] and p[3] != ","):
            ports.setdefault(p[3] if p[3] and p[3] != "," else p[0], []).append(
                (p[0], eid[p[4]], round(p[5] / 1000, 4)))
    equipment = []
    for e in S["Equipment"]:
        name, group, bay = e[0], e[1], e[2]
        kind = "stocker" if group == "STOCKER" else group.lower() if group in ("COMMIT", "COMPLETE") else "tool"
        ps = sorted(ports.get(name, []))
        equipment.append({"name": name, "group": group, "bay": bay, "kind": kind,
                          "box": [round(e[5] / 1000, 3), round(e[6] / 1000, 3), round(e[3] / 1000, 3),
                                  round(e[4] / 1000, 3)],
                          "ports": [[ei, off] for _, ei, off in ps]})
    # 사이드·언더 트랙 버퍼 (LSTB/RSTB/UTB) 개수만 (3D 표시용 좌표는 레일 위치)
    stb, stb_ports = {}, []
    rail_bay = {r[0]: r[2] for r in S["Rail"]}
    for p in S["Port"]:
        if p[2] in ("LSTB", "RSTB", "UTB"):
            stb.setdefault(p[2], []).append([eid[p[4]], round(p[5] / 1000, 3)])
            # 레일 옆·아래 버퍼: OHT만 닿는 천장 높이 보관대 (장비 앞이 차 있을 때 베이 안에서 대기)
            stb_ports.append([eid[p[4]], round(p[5] / 1000, 4), rail_bay[p[4]], p[2]])

    vt = S["VehicleType"][0]
    vehicle_type = {"name": vt[0], "length": vt[1] / 1000, "max_speed": vt[2] / 1000, "accel": vt[3] / 1000,
                    "decel": vt[4] / 1000, "min_distance": vt[5] / 1000}
    vehicles = [[eid[r[3]], round(r[4] / 1000, 4)] for r in S["Vehicle"]]

    # ---- SMT2020 공정: 장비 그룹·제품 경로 (처리 시간 = 1랏 25장 기준)
    tg = {}
    for r in T["Toolgroups"]:
        if not r[1]:
            continue
        tg[r[1]] = {"area": r[0], "n": r[2], "batch": bool(r[4]), "load_min": to_min(r[7], r[8]),
                    "unload_min": to_min(r[9], r[10])}
    routes = {}
    for name, rows in T.items():
        if not name.startswith("Route_"):
            continue
        steps = []
        for r in rows:
            if not r[0]:
                continue
            unit, mean, off = r[5], to_min(r[7], r[9]), to_min(r[8], r[9])
            casc = to_min(r[10], r[11]) if r[10] is not None else None
            if unit == "Wafer":
                # 웨이퍼 단위: 첫 장 처리 + 나머지 24장은 캐스케이딩 간격 (없으면 장당 시간)
                lot_min, lot_off = mean + 24 * (casc if casc is not None else mean), off * (25 if casc is None else 1)
            else:
                lot_min, lot_off = mean, off       # Lot·Batch 단위는 그대로
            steps.append({"group": r[4], "unit": unit, "min": round(lot_min, 3), "off": round(lot_off, 3),
                          "batch_min": r[12], "batch_max": r[13], "sample": r[24], "cqt_step": int(r[25]) if r[25] else None,
                          "cqt_min": to_min(r[26], r[27]) if r[26] else None})
        routes[name] = steps
    rel = []
    for r in T["Lotrelease"]:
        if r[0]:
            rel.append({"product": r[0], "route": r[1], "type": r[2], "prio": r[3], "superhot": r[4] == "yes",
                        "interval_min": to_min(r[8], r[9])})
    # ---- SMT2020 장비 고장(영역별 지수 분포)·PM(장비 그룹별 달력/처리 매수 기준)
    down = {"breakdown": {}, "pm": []}
    for r in T.get("Breakdown", []):
        if r[0] and r[1] == "area":
            down["breakdown"][r[2]] = {"mttf_min": to_min(r[5], r[6]), "mttr_min": to_min(r[8], r[9]),
                                       "ttf": r[4], "ttr": r[7]}
    for r in T.get("PM", []):
        if not r[0] or r[1] != "toolgroup":
            continue
        kind = "count" if str(r[3]).startswith("counter") else "time"
        every = float(r[4]) if kind == "count" else to_min(r[4], r[5])
        down["pm"].append({"name": r[0], "group": r[2], "kind": kind, "every": every,
                           "ttr_min": to_min(r[7], r[9]), "ttr_off_min": to_min(r[8], r[9])})
    return {
        "source": "SMAT2022 (Lee, Song, Chang, Park, WSC 2022) + SMT2020 (Kopp et al., IEEE TSM 2020), "
                  f"dataset {dataset}",
        "nodes": nodes, "edges": edges, "bays": bays,
        "zcu": {"names": sorted(real), "node_zone": node_zone, "node_type": node_ztype},
        "equipment": equipment, "stb": {k: len(v) for k, v in stb.items()}, "stb_ports": stb_ports,
        "vehicle_type": vehicle_type, "vehicles": vehicles,
        "toolgroups": tg, "routes": routes, "release": rel, "downtime": down,
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("smat_dir", type=Path)
    ap.add_argument("--dataset", default="4", help="1=HVLM 2=LVHM 3=HVLM_E 4=LVHM_E (기본 4 = 논문 검증용)")
    ap.add_argument("--out", type=Path, default=None, help="기본: data/fab_smat2022.json(1) / data/fab_smat2022_ds<N>.json")
    a = ap.parse_args()
    if a.out is None:
        a.out = ROOT / "data" / ("fab_smat2022.json" if a.dataset == "1" else f"fab_smat2022_ds{a.dataset}.json")
    g = build(a.smat_dir.expanduser(), a.dataset)
    a.out.write_text(json.dumps(g, separators=(",", ":"), ensure_ascii=False), encoding="utf-8")
    L = sum(e[2] for e in g["edges"])
    tools = sum(e["kind"] == "tool" for e in g["equipment"])
    print(f"저장: {a.out}  레일 {L/1000:.2f} km · 노드 {len(g['nodes'])} · 엣지 {len(g['edges'])} · "
          f"ZCU {len(g['zcu']['names'])} · 장비 {tools} · OHT {len(g['vehicles'])}")


if __name__ == "__main__":
    main()
