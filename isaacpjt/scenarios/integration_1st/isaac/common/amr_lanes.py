"""NNFC 1층 FAB 위에 AMR(OMRON LD-250) 통로망을 내고, 통로에 걸리는 장비를 밀거나 뺀다

기준 (LD-250 제원, 팀 공유 MD 2026-12-11: 본체 969 x 720 mm, 일반 정차 반복정밀도 ±75 mm)
    본체 폭 720 mm 를 통로 폭으로 쓰지 않고 주행 오차 · 회전 쓸림 · 여유를 더함 (문서 3절)
    주 통로   : 2대 교행  = 2 x (0.72 + 2 x 0.075) + 로봇 사이 0.4 + 양옆 2 x 0.3 = 2.74 -> 3.0 m (변경 없음)
    진입로    : 1대 + 막다른 끝에서 제자리 회전 = 대각선 1.21 + 2 x 0.075 + 양옆 2 x 0.2 = 1.76 -> 1.8 m
               (MiR250 때 1.5 m: 대각선 0.99 m)
    위쪽 띠 1차로 1.8 m, 대기 · 충전 자리 1.3 x 1.0 m (본체 0.97 x 0.72 + 여유)

방법
    1) 주 통로: 북쪽 절반 / 남쪽 절반을 통째로 벌려 3.0 m 를 만든다 (expand_main).
       장비 배치·순서는 도면 그대로, 청정실이 세로로 조금 길어진다.
    2) 진입로: 구역마다 장비가 가장 적게 걸리고 기둥을 피하는 x 를 자동으로 고른다 (place_spurs).
    3) 통로에 걸리는 장비·보조설비는 가까운 쪽으로 밀고(최대 MAX_PUSH_M), 안 되면 뺀다 (clear).
좌표는 도면 px (nnfc_1f_layout 과 같음, y 아래로 증가).
"""
MAIN_W_M, SPUR_W_M, CLEAR_M, MAX_PUSH_M = 3.0, 1.8, 0.1, 2.0
ROBOT_L_M, ROBOT_W_M = 0.969, 0.720   # LD-250 본체
PAD_L_M, PAD_W_M = 1.3, 1.0            # 대기 · 충전 자리
MAIN_Y = 211                     # 주 통로 중심 (도면 INTERBAY 회색 띠 가운데)
TWO_SPURS_OVER_M = 18.0          # 구역 폭이 이보다 넓으면 진입로 2개
SPUR_MIN_GAP_M = 6.0             # 진입로 2개일 때 최소 간격
SOLID = ("tool", "dark_tool", "column")
TOP_W_M = 5.0                    # 위쪽 띠 폭: 컨베이어 2줄 1.6 + AMR 1차로 1.8 + 대기·충전 1.0 + 여유 0.4


def _hit(a, b, m=0.0):
    return a[0] < b[2] + m and a[2] > b[0] - m and a[1] < b[3] + m and a[3] > b[1] - m


# ------------------------------------------------------------------ 1) 주 통로 벌리기
def expand_main(L):
    """L(nnfc_1f_layout 모듈)의 px 데이터를 제자리에서 바꾼다. 북쪽은 위로 sn, 남쪽은 아래로 ss 만큼"""
    E, P = L.EXTRACTED, L.PX_M
    hm, m = MAIN_W_M / P / 2, CLEAR_M / P
    near = 40
    north = [r for k in SOLID for r in E[k] if (r[1] + r[3]) / 2 < MAIN_Y and r[3] > MAIN_Y - near]
    south = [r for k in SOLID for r in E[k] if (r[1] + r[3]) / 2 >= MAIN_Y and r[1] < MAIN_Y + near]
    sn = max(0.0, max(r[3] for r in north) - (MAIN_Y - hm - m))
    ss = max(0.0, (MAIN_Y + hm + m) - min(r[1] for r in south))

    f = lambda y: y - sn if y < MAIN_Y else y + ss                      # noqa: E731
    by_center = lambda r: [r[0], r[1] + (f((r[1] + r[3]) / 2) - (r[1] + r[3]) / 2),  # noqa: E731
                           r[2], r[3] + (f((r[1] + r[3]) / 2) - (r[1] + r[3]) / 2)]
    stretch = lambda r: (r[0], f(r[1]), r[2], f(r[3]))                   # noqa: E731

    for k in ("tool", "dark_tool", "support", "wt", "column"):       # 물체: 크기 유지, 위치만
        E[k] = [by_center(r) for r in E[k]]
    for k in ("aisle", "litho_floor", "navy"):                       # 바닥 표시: 늘어남
        if k in E:
            E[k] = [list(stretch(r)) for r in E[k]]
    L.Y_MAP = f
    L.CLEANROOM_PX, L.SUPPORT_PX, L.FESEM_PX = stretch(L.CLEANROOM_PX), stretch(L.SUPPORT_PX), stretch(L.FESEM_PX)
    L.WALLS_PX = [stretch(w) for w in L.WALLS_PX]
    L.ZONES = {n: (stretch(r), c) for n, (r, c) in L.ZONES.items()}
    L.TOOL_LABELS = {n: (z, tuple(by_center(r)), h) for n, (z, r, h) in L.TOOL_LABELS.items()}
    L.OHT_LOOPS = {n: stretch(r) for n, r in L.OHT_LOOPS.items()}
    L.STOCKERS_PX = {n: (x, f(y)) for n, (x, y) in L.STOCKERS_PX.items()}
    L.WORKERS_PX = [(x, f(y)) for x, y in L.WORKERS_PX]
    L.AMR_PX = (L.AMR_PX[0], f(L.AMR_PX[1]))
    L.MAIN_BAND_PX = (L.CLEANROOM_PX[0] + 4, MAIN_Y - sn - hm + sn, L.CLEANROOM_PX[2] - 4, MAIN_Y - sn + hm + sn)
    # 주 통로 띠: 벌린 뒤 중심은 MAIN_Y - sn + (sn + ss)/2 근처. 정확히 두 절반 사이 가운데로
    cy = MAIN_Y + (ss - sn) / 2
    L.MAIN_BAND_PX = (L.CLEANROOM_PX[0] + 4, cy - hm, L.CLEANROOM_PX[2] - 4, cy + hm)
    return sn * P, ss * P


# ------------------------------------------------------------------ 1-b) 물류 구역 · 견학 통로
def add_logistics(L):
    """도면 아래 견학 통로 띠를 없애고, 같은 성격의 띠를 공장 위쪽(2번 물류 창고 쪽)에 TOP_W_M 폭으로 붙인다 -> L.LOGI
    위쪽 띠 (북 -> 남): 외벽 | 컨베이어 입고·출고 2줄 | AMR 1차로 | 대기·충전 자리 | 청정실 윗벽(진입로 = 문)
    컨베이어: 오른쪽 출입 구역 바깥 반입대 -> 띠를 따라 서쪽 -> 2번 창고 북서쪽 스토커로 꺾여 들어가 적재
    FE-SEM 방은 띠 바깥(위)으로 밀어 낸다"""
    P, E = L.PX_M, L.EXTRACTED
    m = lambda v: v / P                                               # noqa: E731  m -> px
    x0, top, x1, ob = L.CLEANROOM_PX
    st = L.Y_MAP(372)                                                 # 옛 견학 통로 윗벽 = 새 남쪽 외벽 (한 줄)
    tw = m(TOP_W_M)
    tt = top - tw                                                     # 위쪽 띠 북쪽 외벽 y
    # 외곽을 직사각형으로: 남쪽 외벽 st 밖(옛 견학 통로 + 7번 아래 튀어나온 부분)과 FE-SEM 방(청정실 위)은 뺀다
    cut = {"south": 0, "fesem": 0}
    for k in ("tool", "dark_tool", "support", "wt"):
        keep = []
        for r in E[k]:
            if r[3] > st - 1:
                cut["south"] += k in ("tool", "dark_tool")
            elif (r[1] + r[3]) / 2 < top:
                cut["fesem"] += k in ("tool", "dark_tool")
            else:
                keep.append(r)
        E[k] = keep
    E["column"] = [r for r in E["column"] if r[1] < st]
    E["aisle"] = [[r[0], r[1], r[2], min(r[3], st)] for r in E["aisle"] if r[1] < st - 1]
    L.TOOL_LABELS = {n: v for n, v in L.TOOL_LABELS.items() if top <= (v[1][1] + v[1][3]) / 2 < st}
    L.FESEM_PX = None
    L.WALLS_PX = [(w[0], w[1], w[2], min(w[3], st)) for w in L.WALLS_PX if w[1] < st - 0.5]   # 칸막이도 남쪽 외벽까지
    L.CLEANROOM_PX = (x0, top, x1, st)
    L.SUPPORT_PX = (L.SUPPORT_PX[0], L.SUPPORT_PX[1], L.SUPPORT_PX[2], st)
    old = []
    L.WALLS_PX = L.WALLS_PX + [(x0, top, x1, top)]                    # 청정실 윗벽 = 칸막이 (진입로 · 컨베이어 = 문)

    W = L.WAREHOUSE                                                   # 2번 창고 북서쪽 스토커 = 컨베이어 적재
    wi = min((i for i, r in enumerate(W["stockers"]) if r[0] < (W["zone"][0] + W["zone"][2]) / 2),
             key=lambda i: W["stockers"][i][1])
    W["conv_stocker"] = wi
    sr = W["stockers"][wi]
    xs = (sr[0] + sr[2]) / 2
    east = L.SUPPORT_PX[2]
    belts = {"In": [(east + m(2.5), tt + m(0.5)), (xs - m(0.4), tt + m(0.5)), (xs - m(0.4), sr[1])],
             "Out": [(east + m(2.5), tt + m(1.3)), (xs + m(0.4), tt + m(1.3)), (xs + m(0.4), sr[1])]}
    lane = (xs + m(1.5), tt + m(1.7), x1 - 4, tt + m(1.7 + SPUR_W_M))  # 띠 AMR 1차로 (컨베이어가 꺾이는 곳 동쪽부터)
    L.LOGI = {"strip": (x0, tt, east, top), "old": old, "st": st, "ob": st, "cut": cut, "lane": lane, "belts": belts,
              "door": (xs - m(1.0), top - 2, xs + m(1.0), sr[1]), "east_gap": (tt + m(0.1), tt + m(1.8)),
              "tt": tt, "pads": [], "n_charge": 3}


def place_pads(L, spurs, n_max=10):
    """위쪽 띠의 AMR 1차로와 청정실 윗벽 사이에 대기·충전 자리. 진입로와 겹치는 곳은 건너뜀"""
    P = L.PX_M
    m = lambda v: v / P                                               # noqa: E731
    G = L.LOGI
    y0 = G["lane"][3] + m(0.1)
    y1 = y0 + m(PAD_W_M)
    pads, x = [], G["lane"][0] + m(1.0)
    while x + m(PAD_L_M) < G["lane"][2] - m(0.5) and len(pads) < n_max:
        pad = (x, y0, x + m(PAD_L_M), y1)
        if any(_hit(pad, b, m(0.3)) for b in spurs.values()):
            x += m(0.4)
            continue
        pads.append(pad)
        x += m(PAD_L_M + 0.6)
    G["pads"] = pads
    L.AMR_PX = ((pads[0][0] + pads[0][2]) / 2, (pads[0][1] + pads[0][3]) / 2)


def add_warehouse(L, zone="300mm", loop="B300"):
    """2번(300mm) 구역 -> 물류 창고. 300mm 장비를 빼고 가운데 3.0 m 2차로 + 통로 양옆 선반(AMR 이 집음)
    + 벽 쪽 스토커(OHT B300 루프가 위에서 내려놓음) -> L.WAREHOUSE"""
    P, E = L.PX_M, L.EXTRACTED
    m = lambda v: v / P                                               # noqa: E731
    zr = L.ZONES[zone][0]
    x0, x1, y0, y1 = zr[0], zr[2], L.CLEANROOM_PX[1], L.MAIN_BAND_PX[1]
    for k in ("tool", "dark_tool", "support", "wt"):
        E[k] = [r for r in E[k] if not (x0 <= (r[0] + r[2]) / 2 <= x1 and y0 <= (r[1] + r[3]) / 2 <= y1)]
    E["aisle"] = [r for r in E["aisle"] if not (x0 <= (r[0] + r[2]) / 2 <= x1 and y0 <= (r[1] + r[3]) / 2 <= y1)]
    cx, hm = (x0 + x1) / 2, m(MAIN_W_M) / 2
    lane = (cx - hm, y0 + 3, cx + hm, y1)
    shelves, stockers = [], []
    y = y0 + m(1.2)
    while y + m(1.64) < y1 - m(0.3):                                  # 통로 양옆 선반 (긴 변이 통로와 나란히)
        for k, side in ((0, "W"), (1, "Wb"), (0, "E"), (1, "Eb")):   # 앞줄 = AMR, 뒷줄(b) = 등을 맞댄 보충 선반
            off = m(0.05) + k * m(0.47)
            if side[0] == "W":
                shelves.append(((lane[0] - off - m(0.42), y, lane[0] - off, y + m(1.64)), side))
            else:
                shelves.append(((lane[2] + off, y, lane[2] + off + m(0.42), y + m(1.64)), side))
        y += m(2.0)
    y = y0 + m(0.8)
    while y + m(2.4) < y1 - m(0.3):                                   # 벽 쪽 스토커 1.2 x 2.4 m
        stockers.append((x0 + m(0.3), y, x0 + m(1.5), y + m(2.4)))
        stockers.append((x1 - m(1.5), y, x1 - m(0.3), y + m(2.4)))
        y += m(2.9)
    L.WAREHOUSE = {"zone": (x0, y0, x1, y1), "lane": lane, "shelves": shelves, "stockers": stockers, "loop": loop}
    return lane


# ------------------------------------------------------------------ 2) 진입로 자리 고르기
def place_spurs(L):
    """구역(OHT intrabay 루프 사각형)마다 세로 진입로 x 를 고른다 -> {이름: (x0, y0, x1, y1)}"""
    E, P = L.EXTRACTED, L.PX_M
    hs = SPUR_W_M / P / 2
    band = L.MAIN_BAND_PX
    cols = E["column"]
    weights = (("tool", 1.0), ("dark_tool", 1.0), ("support", 0.3), ("wt", 0.3))
    named = [((v[1][0] + v[1][2]) / 2, (v[1][1] + v[1][3]) / 2) for v in L.TOOL_LABELS.values()]
    LABELED_W = 50.0                 # 이름 있는 장비(장비 목록에 있는 실제 장비)는 되도록 안 건드림

    def is_named(r):
        return any(r[0] <= cx <= r[2] and r[1] <= cy <= r[3] for cx, cy in named)

    def cost(x, y0, y1):
        lane = (x - hs, y0, x + hs, y1)
        if any(_hit(lane, c, 0.1 / P) for c in cols):
            return float("inf")
        tot = 0.0
        for k, w in weights:
            for r in E[k]:
                if _hit(lane, r):
                    tot += w * (LABELED_W if k in ("tool", "dark_tool") and is_named(r) else 1.0) * (min(lane[2], r[2]) - max(lane[0], r[0])) * (min(lane[3], r[3]) - max(lane[1], r[1]))
        return tot

    spurs = {}
    for name, r in L.OHT_LOOPS.items():
        if name == "INTERBAY" or name == getattr(L, "WAREHOUSE", {}).get("loop") or name in getattr(L, "OHT_PARENT", {}):
            continue
        north = (r[1] + r[3]) / 2 < (band[1] + band[3]) / 2
        y0, y1 = (L.CLEANROOM_PX[1] + 3, band[1]) if north else (band[3], min(r[3] + 4, L.CLEANROOM_PX[3] - 1))
        xs = [x for x in range(int(r[0] + hs + 2), int(r[2] - hs - 2))]
        scored = sorted((cost(x, y0, y1), x) for x in xs)
        n = 2 if (r[2] - r[0]) * P > TWO_SPURS_OVER_M else 1
        pick = []
        for c, x in scored:
            if c == float("inf"):
                break
            if all(abs(x - p) * P >= SPUR_MIN_GAP_M for p in pick):
                pick.append(x)
            if len(pick) == n:
                break
        G = getattr(L, "LOGI", None)
        for i, x in enumerate(sorted(pick)):
            ya = G["lane"][1] + 1 if (G and north and G["lane"][0] <= x <= G["lane"][2]) else y0   # 위쪽 띠 1차로까지
            spurs[f"{name}{'' if n == 1 else i + 1}"] = (x - hs, ya, x + hs, y1)
    return spurs


# ------------------------------------------------------------------ 3) 통로에 걸리는 것 치우기
def _moves(r, band, m):
    horiz = (band[2] - band[0]) > (band[3] - band[1])
    if horiz:
        a, b = (band[1] - m) - r[3], (band[3] + m) - r[1]
        c = (r[1] + r[3]) / 2 - (band[1] + band[3]) / 2
        return [(0, a), (0, b)] if c < 0 else [(0, b), (0, a)]
    a, b = (band[0] - m) - r[2], (band[2] + m) - r[0]
    c = (r[0] + r[2]) / 2 - (band[0] + band[2]) / 2
    return [(a, 0), (b, 0)] if c < 0 else [(b, 0), (a, 0)]


def _named(L, r):
    return any(r[0] <= (lr[0] + lr[2]) / 2 <= r[2] and r[1] <= (lr[1] + lr[3]) / 2 <= r[3]
               for _, lr, _ in L.TOOL_LABELS.values())


def _move_label(L, r, dx, dy):
    """장비를 밀면 이름표도 같이 (중심이 원래 사각형 안에 있는 이름표)"""
    for n, (z, lr, h) in list(L.TOOL_LABELS.items()):
        if r[0] <= (lr[0] + lr[2]) / 2 <= r[2] and r[1] <= (lr[1] + lr[3]) / 2 <= r[3]:
            L.TOOL_LABELS[n] = (z, (lr[0] + dx, lr[1] + dy, lr[2] + dx, lr[3] + dy), h)


def _drop_label(L, r):
    """뺀 장비의 이름표도 지움 (남아 있으면 그 자리에 새로 놓인 장비가 엉뚱한 이름을 받음)"""
    for n, (z, lr, h) in list(L.TOOL_LABELS.items()):
        if r[0] <= (lr[0] + lr[2]) / 2 <= r[2] and r[1] <= (lr[1] + lr[3]) / 2 <= r[3]:
            del L.TOOL_LABELS[n]


def clear(L, lanes):
    """lanes = {이름: 띠}. L.EXTRACTED 의 tool/dark_tool/support/wt 를 제자리에서 밀거나 뺀다
    -> (pushed{(종류, 번호): m}, removed[(종류, 번호)], blocked[(통로, 기둥)])"""
    E, P = L.EXTRACTED, L.PX_M
    m, maxp = CLEAR_M / P, MAX_PUSH_M / P
    kinds = ("tool", "dark_tool", "support", "wt")
    rects = {(k, i): list(r) for k in kinds for i, r in enumerate(E[k])}
    bands = list(lanes.values())
    pushed, removed = {}, []
    for band in bands:
        for key in [key for key, r in rects.items() if _hit(r, band, m)]:
            if key not in rects:                                       # 앞에서 이름 있는 장비 자리 만들며 뺌
                continue
            r, ok = rects[key], False
            for dx, dy in _moves(r, band, m):
                if max(abs(dx), abs(dy)) > maxp:
                    continue
                nr = [r[0] + dx, r[1] + dy, r[2] + dx, r[3] + dy]
                if any(_hit(nr, b, m) for b in bands) or any(_hit(nr, c) for c in E["column"]) or \
                        any(_hit(nr, o) for j, o in rects.items() if j != key):
                    continue
                _move_label(L, r, dx, dy)
                rects[key], ok = nr, True
                pushed[key] = round(pushed.get(key, 0) + max(abs(dx), abs(dy)) * P, 2)
                break
            if not ok and key[0] in ("tool", "dark_tool") and _named(L, r):
                # 이름 있는 장비: 옆의 이름 없는 장비 · 보조설비를 빼서라도 자리를 만들어 밂
                for dx, dy in _moves(r, band, m):
                    nr = [r[0] + dx, r[1] + dy, r[2] + dx, r[3] + dy]
                    if max(abs(dx), abs(dy)) > maxp or any(_hit(nr, b, m) for b in bands) or \
                            any(_hit(nr, c) for c in E["column"]):
                        continue
                    over = [j for j, o in rects.items() if j != key and _hit(nr, o)]
                    if any(j[0] in ("tool", "dark_tool") and _named(L, rects[j]) for j in over):
                        continue
                    for j in over:
                        _drop_label(L, rects[j])
                        removed.append(j)
                        del rects[j]
                        pushed.pop(j, None)
                    _move_label(L, r, dx, dy)
                    rects[key], ok = nr, True
                    pushed[key] = round(pushed.get(key, 0) + max(abs(dx), abs(dy)) * P, 2)
                    break
            if not ok:
                _drop_label(L, r)
                removed.append(key)
                del rects[key]
                pushed.pop(key, None)
    for k in kinds:
        E[k] = [rects[(k, i)] for i in range(len(E[k])) if (k, i) in rects]
    blocked = [(n, c) for n, b in lanes.items() for c in E["column"] if _hit(c, b)]
    return pushed, removed, blocked


# 빈 자리 채울 실제 NNFC CMOS 장비 (2025 장비 목록 기준, 크기는 가정): (ID, 폭 m, 깊이 m, 높이 m, 설명)
FILL_TOOLS = [("DOX10", 3.2, 1.6, 3.0, "산화로 Centrotherm E1200"), ("DNT10", 3.2, 1.6, 3.0, "질화막 LPCVD 로"),
              ("DCM20", 2.8, 2.2, 2.2, "산화막 CMP CTS SAEROE-K2"), ("DRT21", 2.0, 1.6, 2.0, "RTP Metron Heatpulse 8800"),
              ("LOA10", 1.8, 1.5, 1.8, "오버레이 측정 KLA Archer 10XT"), ("DWS30", 3.0, 1.4, 1.8, "습식 세정 스테이션"),
              ("MTM20", 1.6, 1.4, 1.8, "두께 측정기"), ("EOX30", 2.4, 2.0, 2.2, "산화막 식각기"),
              ("TSP20", 2.6, 2.2, 2.2, "스퍼터"), ("DIM20", 3.0, 2.2, 2.4, "이온 주입기")]
FILL_GAP_M = 0.6                 # 새 장비 둘레 최소 간격 (점검 공간)


def fill_tools(L, lanes, max_n=14):
    """주 통로 남쪽(5·6·7번) 빈 자리에 FILL_TOOLS 를 통로 가까운 곳부터 채운다 -> 넣은 장비 ID 목록"""
    import numpy as np
    E, P = L.EXTRACTED, L.PX_M
    m = lambda v: v / P                                               # noqa: E731
    x0, _, x1, y1 = L.CLEANROOM_PX
    y0 = int(L.MAIN_BAND_PX[3]) + 1
    W, H = int(x1 - x0), int(y1 - y0)
    occ = np.zeros((H, W), bool)

    def mark(r, pad):
        a, b = int(max(0, r[0] - pad - x0)), int(min(W, r[2] + pad - x0 + 1))
        c, d = int(max(0, r[1] - pad - y0)), int(min(H, r[3] + pad - y0 + 1))
        if a < b and c < d:
            occ[c:d, a:b] = True

    g = m(FILL_GAP_M)
    for k in ("tool", "dark_tool", "support", "wt", "column"):
        for r in E[k]:
            mark(r, g)
    for b in lanes.values():
        mark(b, m(0.15))
    for w in L.WALLS_PX:
        mark((min(w[0], w[2]), min(w[1], w[3]), max(w[0], w[2]), max(w[1], w[3])), m(0.4))
    mark((x0, y1 - m(0.4), x1, y1), 0)                                # 외벽 앞 여유
    occ[:, :int(m(0.4))] = True
    occ[:, W - int(m(0.4)):] = True
    lane_mask = np.zeros((H, W), bool)                                 # 통로에서 가까운 정도
    for b in lanes.values():
        a, bb = int(max(0, b[0] - x0)), int(min(W, b[2] - x0 + 1))
        c, d = int(max(0, b[1] - y0)), int(min(H, b[3] - y0 + 1))
        if a < bb and c < d:
            lane_mask[c:d, a:bb] = True
    ys, xs = np.nonzero(lane_mask)
    added, used = [], {n for n in L.TOOL_LABELS}
    specs = [t for t in FILL_TOOLS if t[0] not in used]
    for tid, tw, td, th, desc in specs * 2:
        if len(added) >= max_n:
            break
        name = tid if tid not in used else f"{tid[:-1]}{int(tid[-1]) + 1}"
        if name in used:
            continue
        best = None
        for w, h in ((m(tw), m(td)), (m(td), m(tw))):
            w, h = int(np.ceil(w)), int(np.ceil(h))
            if w >= W or h >= H:
                continue
            S = np.pad(occ.astype(np.int32).cumsum(0).cumsum(1), ((1, 0), (1, 0)))
            free = (S[h:, w:] - S[:-h, w:] - S[h:, :-w] + S[:-h, :-w]) == 0
            cy, cx = np.nonzero(free)
            if not len(cy):
                continue
            mx, my = cx + w / 2, cy + h / 2                            # 통로까지 거리 (작을수록 먼저)
            dist = np.full(len(cx), 1e9)
            for b in lanes.values():
                dx = np.maximum(0, np.maximum(b[0] - x0 - (cx + w), cx - (b[2] - x0)))
                dy = np.maximum(0, np.maximum(b[1] - y0 - (cy + h), cy - (b[3] - y0)))
                dist = np.minimum(dist, np.hypot(dx, dy))
            i = int(np.argmin(dist))
            if best is None or dist[i] < best[0]:
                best = (dist[i], cx[i], cy[i], w, h)
        if best is None:
            continue
        _, cx, cy, w, h = best
        r = [x0 + cx, y0 + cy, x0 + cx + w, y0 + cy + h]
        E["tool"].append(r)
        zone = "LITHO" if r[2] < 145 else "CMOS"
        L.TOOL_LABELS[name] = (zone, tuple(r), th)
        mark(r, g)
        used.add(name)
        added.append((name, desc))
    L.ADDED_TOOLS = [n for n, _ in added]
    return added


def reachable(L, lanes, reach_m=0.6):
    """통로 가장자리에서 reach_m 안에 면이 닿는 장비 수 / 전체 장비 수"""
    E, g = L.EXTRACTED, reach_m / L.PX_M
    tools = E["tool"] + E["dark_tool"]
    ok = [r for r in tools if any(_hit(r, b, g) for b in lanes.values())]
    return len(ok), len(tools)


def build(L):
    """한 번에: 주 통로 벌리기 -> 진입로 고르기 -> 치우기. 결과 요약 dict"""
    before = len(L.EXTRACTED["tool"]) + len(L.EXTRACTED["dark_tool"])
    sn, ss = expand_main(L)
    wh = add_warehouse(L)
    add_logistics(L)
    wh = (wh[0], L.LOGI["lane"][1] + 1, wh[2], wh[3])                 # 창고 2차로도 위쪽 띠 1차로까지
    L.WAREHOUSE["lane"] = wh
    lanes = {"MAIN": L.MAIN_BAND_PX, "LOGI": L.LOGI["lane"], "WAREHOUSE": wh}
    spurs = place_spurs(L)
    place_pads(L, {**spurs, "WAREHOUSE": wh})
    lanes.update(spurs)
    pushed, removed, blocked = clear(L, lanes)
    filled = fill_tools(L, lanes)
    # 스토커가 통로에 걸리면 통로 밖으로 (2.4 x 1.2 m 가정 박스)
    P = L.PX_M
    for n, (x, y) in list(L.STOCKERS_PX.items()):
        box = (x - 1.2 / P, y - 0.6 / P, x + 1.2 / P, y + 0.6 / P)
        for b in lanes.values():
            if _hit(box, b, CLEAR_M / P):
                (dx, dy), = _moves(box, b, CLEAR_M / P)[:1]
                x, y = x + dx, y + dy
                box = (x - 1.2 / P, y - 0.6 / P, x + 1.2 / P, y + 0.6 / P)
        L.STOCKERS_PX[n] = (x, y)
    L.AMR_LANES_PX = lanes
    ok, total = reachable(L, lanes)
    return {"open_north_m": round(sn, 2), "open_south_m": round(ss, 2), "tools_before": before,
            "tools_after": total, "pushed": pushed, "removed": removed, "blocked": blocked,
            "reachable": ok, "filled": filled, "spurs": list(spurs) + ["WAREHOUSE"]}
