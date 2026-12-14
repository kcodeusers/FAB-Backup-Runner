"""NNFC 1층 가상 OHT 망 + 정차 장비 만들기 (Isaac 없이) — Task(장면)와 sim/(실험)이 같이 씀"""
import math

from common.oht_network import OhtNetwork, rounded_rect


def build_nnfc_network(L, tool_rects):
    """L = fab_data.nnfc_1f_layout, tool_rects = {장비ID: (구역, x, y, 폭, 깊이, 높이)} -> (net, stations)"""
    net = OhtNetwork()
    R = L.OHT_LOOPS
    for name, r in R.items():
        (x0, y0), (x1, y1) = L.px_to_m(r[0], r[1]), L.px_to_m(r[2], r[3])
        net.add_loop(name, rounded_rect(x0, y0, x1, y1, L.OHT_CORNER_R_M))
    ib = R["INTERBAY"]
    parent = getattr(L, "OHT_PARENT", {})           # {루프: 부모 루프} — 없으면 interbay 에 연결
    for name, r in R.items():                       # intrabay <-> interbay(또는 부모 루프) 분기 · 합류
        if name == "INTERBAY":
            continue
        up = parent.get(name, "INTERBAY")
        pr = R[up]
        north = r[3] < pr[1]                        # 부모보다 위에 있으면 부모 윗변과 연결
        ey_ib, ey_lp = (pr[1], r[3]) if north else (pr[3], r[1])
        for k, t in enumerate(L.OHT_LINK_AT):
            px = r[0] + (r[2] - r[0]) * t
            a, b = L.px_to_m(px, ey_ib), L.px_to_m(px, ey_lp)
            if k == 0:
                net.link(up, a, name, b)            # 분기: 부모 -> 구역
            else:
                net.link(name, b, up, a)            # 합류: 구역 -> 부모
    def assign():
        intra = [i for i in range(len(net.xy)) if net.loop_of[i] not in ("INTERBAY", "LINK")]
        st = {}
        for tid, (zone, x, y, tw, td, h) in tool_rects.items():   # 정차 위치 = 장비에 가장 가까운 노드
            n = min(intra, key=lambda k: math.dist(net.xy[k], (x, y)))
            if math.dist(net.xy[n], (x, y)) - max(tw, td) / 2 < L.STATION_RADIUS_M:
                st[tid] = n
        return st

    stations = assign()
    # 루프 둘레에서 먼 장비(구역 한가운데)도 OHT 가 닿게: 루프 안을 세로로 가로지르는 레일(위 -> 아래 한 방향)을 추가
    for _ in range(3):
        miss = [(tid, v) for tid, v in tool_rects.items() if tid not in stations]
        if not miss:
            break
        for name, r in R.items():
            if name == "INTERBAY":
                continue
            (x0, y0), (x1, y1) = L.px_to_m(r[0], r[1]), L.px_to_m(r[2], r[3])
            xs = sorted(v[1] for _, v in miss if min(x0, x1) < v[1] < max(x0, x1) and min(y0, y1) < v[2] < max(y0, y1))
            if not xs:
                continue
            cx = xs[len(xs) // 2]
            cx = min(max(cx, min(x0, x1) + L.OHT_CORNER_R_M + 0.5), max(x0, x1) - L.OHT_CORNER_R_M - 0.5)
            net.link(name, (cx, max(y0, y1)), name, (cx, min(y0, y1)), tag=name)
        stations = assign()
    return net, stations


def extracted_tools(L):
    """Isaac 없이 장비 사각형 목록 (Task 와 같은 규칙: 이름표 ID 또는 EQnnn, 구역)"""
    tools, named = {}, set()
    E = L.EXTRACTED
    for k, r in enumerate(E["tool"] + E["dark_tool"]):
        x, y, tw, td = L.rect_m(r)
        tid = f"EQ{k:03d}"
        for lid, (lz, lr, lh) in L.TOOL_LABELS.items():
            if lid not in named and r[0] <= (lr[0] + lr[2]) / 2 <= r[2] and r[1] <= (lr[1] + lr[3]) / 2 <= r[3]:
                tid = lid
                named.add(lid)
                break
        zone = next((n for n, (zr, _) in L.ZONES.items()
                     if abs(x - L.rect_m(zr)[0]) <= L.rect_m(zr)[2] / 2 and abs(y - L.rect_m(zr)[1]) <= L.rect_m(zr)[3] / 2), "CMOS")
        tools[tid] = (zone, x, y, tw, td, 2.0)
    return tools
