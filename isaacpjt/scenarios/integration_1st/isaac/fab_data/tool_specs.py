"""장비 사양: 본체 크기 · 공정 시간 (25장 1 Lot 기준) — Isaac 장비 모델과 DES 배차가 같이 쓴다

출처 구분 (source)
    "실측"   : 제조사 사양서 · 공개 외형 치수 (예: Heatpulse 8800 사양서)
    "환산"   : 공개 처리량 WPH 로 25장 시간 환산 (T = 25 / WPH x 60)
    "가정"   : 팀 조사 문서(2026-12-11)의 임시 모델링 값 — 실제 자료를 찾으면 하나씩 교체
도면 사각형은 "장비 구역"(점검 공간 포함)으로 보고, 본체는 이 크기로 그 안에 놓는다.
"""

# 공정 종류: (한글 이름, 본체 색, 기본 공정 시간 분, 배치 처리 여부)
KINDS = {
    "litho": ("노광", (0.95, 0.85, 0.45), 15, False),
    "track": ("도포·현상", (0.95, 0.75, 0.40), 25, False),
    "etch": ("식각", (0.55, 0.70, 0.95), 40, False),
    "strip": ("감광액 제거", (0.65, 0.80, 0.95), 25, False),
    "pvd": ("금속 증착", (0.75, 0.65, 0.95), 45, False),
    "cvd": ("박막 증착", (0.70, 0.55, 0.90), 60, False),
    "ald": ("원자층 증착", (0.60, 0.45, 0.85), 120, False),
    "furnace": ("산화·확산로", (0.95, 0.55, 0.45), 120, True),
    "implant": ("이온 주입", (0.90, 0.45, 0.60), 40, False),
    "rtp": ("급속 열처리", (0.95, 0.65, 0.55), 40, False),
    "cmp": ("CMP", (0.50, 0.80, 0.75), 40, False),
    "wet": ("세정", (0.55, 0.85, 0.90), 30, False),
    "metro": ("측정·검사", (0.80, 0.82, 0.85), 25, False),
    "generic": ("공정 장비", (0.62, 0.78, 0.92), 30, False),
}

# ID: (모델, 종류, 폭 m, 깊이 m, 높이 m, 공정 시간 분, 출처)
SPECS = {
    # Litho
    "LTS20": ("ASML PAS5500/700D", "litho", 2.5, 3.0, 2.5, 14.4, "환산"),
    "LTS30": ("Nikon NSR-S204B", "litho", 2.5, 3.0, 2.5, 12.5, "환산"),
    "LTS40": ("ASML XT1250D", "litho", 3.0, 3.5, 3.0, 10.0, "환산"),
    "LST10": ("Nikon NSR-i11D", "litho", 1.8, 2.2, 2.3, 30, "가정"),
    "LST20": ("Nikon NSR-i11D", "litho", 1.8, 2.2, 2.3, 30, "가정"),
    "LTK30": ("TEL MARK-8", "track", 3.0, 1.5, 2.3, 25, "가정"),
    "LTK40": ("TEL ACT8", "track", 3.54, 1.69, 2.69, 20, "실측"),
    "LCD10": ("Hitachi S-9260A CD-SEM", "metro", 1.5, 1.8, 2.0, 30, "가정"),
    "LOA10": ("KLA Archer 10XT", "metro", 1.5, 1.8, 2.0, 20, "가정"),
    "LOA11": ("KLA Archer 10XT", "metro", 1.5, 1.8, 2.0, 20, "가정"),
    # CMOS 식각 · 감광액 제거
    "EOX10": ("Lam EXELAN HPT", "etch", 2.5, 2.8, 2.2, 37.5, "환산"),
    "EOX30": ("산화막 식각기", "etch", 2.5, 2.8, 2.2, 40, "가정"),
    "EME10": ("Lam Alliance 6", "etch", 2.5, 2.8, 2.2, 45, "가정"),
    "EPR10": ("PSK DAS2000", "strip", 1.5, 2.0, 2.0, 25, "가정"),
    "EPO10": ("Lam KIYO/FLEX45", "etch", 3.0, 3.0, 2.4, 40, "가정"),
    # CMOS 증착
    "TSP10": ("AMAT Endura 5500", "pvd", 3.0, 3.0, 2.3, 45, "가정"),
    "TSP20": ("AMAT Endura 5500 CuBS", "pvd", 3.0, 3.0, 2.3, 45, "가정"),
    "TCW10": ("AMAT P-5000", "cvd", 2.5, 2.5, 2.2, 60, "가정"),
    "TCW20": ("Novellus Concept Two Altus", "cvd", 2.8, 2.8, 2.3, 60, "가정"),
    "TPE30": ("AMAT P-5000", "cvd", 2.5, 2.5, 2.2, 45, "가정"),
    "TPE40": ("AMAT P-5000", "cvd", 2.5, 2.5, 2.2, 45, "가정"),
    "DAL20": ("CN1 Multi Chamber ALD", "ald", 2.5, 2.5, 2.2, 120, "가정"),
    # 산화 · 확산 · 열처리 · 이온 주입
    "DOX10": ("Centrotherm E1200", "furnace", 4.0, 1.5, 2.5, 120, "가정"),
    "DOX11": ("Centrotherm E1200", "furnace", 4.0, 1.5, 2.5, 120, "가정"),
    "DNT10": ("Centrotherm E1200 LPCVD", "furnace", 4.0, 1.5, 2.5, 150, "가정"),
    "DNT11": ("Centrotherm E1200 LPCVD", "furnace", 4.0, 1.5, 2.5, 150, "가정"),
    "DIM10": ("AMAT VIISta 80", "implant", 3.5, 3.0, 2.5, 40, "가정"),
    "DIM20": ("이온 주입기", "implant", 3.5, 3.0, 2.5, 40, "가정"),
    "DRT21": ("Metron Heatpulse 8800", "rtp", 1.016, 1.067, 2.083, 40, "실측"),
    # MEMS · CMP
    "NSP10": ("SORONA SS0818", "pvd", 2.0, 1.8, 2.2, 60, "가정"),
    "NSP20": ("SORONA SN120", "pvd", 2.0, 2.0, 2.2, 60, "가정"),
    "NEV20": ("EVATEC BAK641", "pvd", 1.8, 1.8, 2.3, 90, "가정"),
    "NEV30": ("KVT KVET-C500200", "pvd", 1.8, 1.8, 2.2, 90, "가정"),
    "EME20": ("Oxford PLASMALAB-100", "etch", 1.5, 1.8, 2.0, 60, "가정"),
    "EME30": ("AMAT DPS METAL", "etch", 2.8, 2.8, 2.3, 45, "가정"),
    "NDE20": ("UNAXIS VERSALINE", "etch", 2.0, 2.0, 2.2, 60, "가정"),
    "DCM10": ("Doosan Unipla 231", "cmp", 2.5, 2.0, 2.2, 40, "가정"),
    "DCM20": ("CTS SAEROE-K2", "cmp", 2.5, 2.0, 2.2, 40, "가정"),
    "NCM20": ("Doosan Unipla 231", "cmp", 2.5, 2.0, 2.2, 40, "가정"),
}

PREFIX_KIND = [  # 사양 표에 없는 장비: ID 앞글자로 종류 추정
    ("FURN", "furnace"), ("FOUP", "wet"), ("LTS", "litho"), ("LST", "litho"), ("LEL", "litho"), ("ALS", "litho"),
    ("LTK", "track"), ("LCD", "metro"), ("LOA", "metro"), ("AOA", "metro"), ("MTM", "metro"), ("ADI", "metro"),
    ("EPR", "strip"), ("E", "etch"), ("NDE", "etch"), ("NPE", "cvd"), ("TPE", "cvd"), ("TCW", "cvd"), ("TEP", "cvd"),
    ("TSP", "pvd"), ("NSP", "pvd"), ("NEV", "pvd"), ("DAL", "ald"), ("DOX", "furnace"), ("DNT", "furnace"),
    ("DIM", "implant"), ("DRT", "rtp"), ("DCM", "cmp"), ("NCM", "cmp"), ("DWS", "wet"), ("NWS", "wet"),
]


# 이름표 없는 장비(EQnnn): 구역마다 흔한 공정 구성에서 ID 순서대로 돌려 씀 (가정)
ZONE_MIX = {
    "LITHO": ["litho", "track", "metro", "litho", "track", "strip"],
    "CMOS": ["etch", "cvd", "furnace", "wet", "implant", "pvd", "cmp", "metro", "etch", "rtp"],
    "MEMS": ["pvd", "etch", "wet", "cvd", "metro", "etch", "pvd"],
}


def spec(tid, zone=None):
    """-> dict(model, kind, kind_name, color, w, d, h, minutes, batch, source). w/d/h 가 None 이면 장비 구역에 맞춤"""
    if tid in SPECS:
        model, kind, w, d, h, mins, src = SPECS[tid]
    else:
        if tid.startswith("EQ"):
            mix = ZONE_MIX.get(zone, ZONE_MIX["CMOS"])
            kind = mix[int(tid[2:]) % len(mix)]
        else:
            kind = next((k for p, k in PREFIX_KIND if tid.startswith(p)), "generic")
        model, w, d, h, mins, src = "", None, None, None, KINDS[kind][2], "가정"
    name, color, _, batch = KINDS[kind]
    return {"model": model, "kind": kind, "kind_name": name, "color": color, "w": w, "d": d, "h": h,
            "minutes": mins, "batch": batch, "source": src}

# 베이 표지판 (OHT 루프 이름 -> 영문, 한글, 구역 색). 바닥은 흰색으로 두고 표지판·신호등·노란 조명으로 구역을 구분
BAYS = {
    "LITHO_N": ("PHOTO 1", "노광 1베이", (0.96, 0.70, 0.08)),
    "LITHO_S": ("PHOTO 2", "노광 2베이", (0.96, 0.70, 0.08)),
    "B300": ("STOCKER", "물류 창고", (0.55, 0.58, 0.62)),
    "MEMS_W": ("MEMS A", "MEMS 1베이", (0.18, 0.48, 0.90)),
    "MEMS_E": ("MEMS B", "MEMS 2베이", (0.18, 0.48, 0.90)),
    "CMOS_W": ("CMOS A", "CMOS 1베이", (0.12, 0.62, 0.40)),
    "CMOS_E": ("CMOS B", "CMOS 2베이", (0.12, 0.62, 0.40)),
}
