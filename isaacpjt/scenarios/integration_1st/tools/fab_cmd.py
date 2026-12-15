"""명령창 한 줄로 운반: 출발지에서 Pod N 개 싣고 -> 목적지에 내려놓기

설비 이름은 팀 명칭 (~/Downloads/fab_station_labels_v1.png, 2026-12-14): 공정 장비 tool1~tool5, 스토커 s1~s8
    서쪽 벽 북 -> 남: tool1(EPR10) tool2(EOX10) tool3(LST10) tool4(DOX10),  동쪽 벽 북쪽: tool5(/World/Stocker)
    북쪽 벽 서 -> 동: s1(N0) s2(N1) s3(N2),  동쪽 벽 북 -> 남: s4(E4) s5(E3) s6(E2) s7(E1) s8(E0)

    python3 tools/fab_cmd.py s1 2 tool1              (스토커 s1 에서 2개 -> tool1)
    python3 tools/fab_cmd.py s1 4 tool1 tool2        (4개: tool1 에 2개 + tool2 에 2개)
    python3 tools/fab_cmd.py tool1 2 s3              (스토커로 반납)
    python3 tools/fab_cmd.py tool5+s1 4 tool3 tool4  (출발지 두 곳)
    python3 tools/fab_cmd.py s1 2 tool1 --slot-check --follow   (빈 칸 AI 자리 확인 + 따라가는 화면)
    python3 tools/fab_cmd.py --list                  (쓸 수 있는 이름)

하는 일: 시험 설정 json(integration/cmd_<시각>.json)을 만들어 tools/run_integrated_trial.py 로 실행
  주행(팀 Nav2 · 도킹 실행기) -> 출발지 도킹 -> 비전 + 팔 적재(랙 S4 -> S3 -> S2 -> S1) -> 주행 -> 목적지 도킹 -> 팔 하역 -> 끝
  스토커는 열마다 정차(한 정차에서 위 · 아래 2칸), 장비는 정차 하나에 포트 2개
  목적지 칸은 시작 때 비워 둠(시험용). 출발지는 Pod 가 있는 상태
옛 이름(EPR10 · EOX10 · LST10 · DOX10 · stocker)도 받지만 출력 · 문서는 팀 명칭만 씀. 팔 정차 파일 이름(stocker.pkl 등)은 그대로
"""
import argparse
import json
import math
import os
import subprocess
import sys
import time
from pathlib import Path

SEMI = Path(__file__).resolve().parents[1]
PLAN_DIR = SEMI.parents[2] / "src/manipulation/arm_planner/runs/stations"
PI = math.pi
BIAS = 0.012            # 도킹이 후진 방향으로 12 mm 덜 들어감 -> 목표를 그만큼 깊게 (트러블 40)

# 정차 위치: dock = 팔 계획 입력의 robot_pose (+후진 12 mm), approach = 1.2 m 앞
# 팀 분류 (practice_station_catalog.json): 스토커 = 선반 s1~s8, 공정 장비 = tool1~tool5. 아래 "stocker" 는 tool5 의 옛 USD 이름일 뿐
TOOLS = {   # 이름: (팀 이름, 팔 정차, 로봇 x, y, yaw, 포트들)
    "EPR10": ("tool1", "tool_EPR10", -2.975, 13.25, 0.0, ["EPR10_LP0", "EPR10_LP1"]),
    "EOX10": ("tool2", "tool_EOX10", -2.175, 9.85, 0.0, ["EOX10_LP0", "EOX10_LP1"]),
    "LST10": ("tool3", "tool_LST10", -2.775, 6.3, 0.0, ["LST10_LP0", "LST10_LP1"]),
    "DOX10": ("tool4", "tool_DOX10", -0.975, 3.25, 0.0, ["DOX10_LP0", "DOX10_LP1"]),
    "stocker": ("tool5", "stocker", 3.775, 14.6, PI, ["STK_IO0", "STK_IO1"]),
}
# 스토커(선반): 열마다 정차, 한 정차에서 위 · 아래 두 칸 (tools/shelf_col_stations.py). 격자(runs/stations/shelf_<선반>_C<k>_tb_grid.pkl)가 있는 열만
SHELF_OF = {"s1": "N0", "s2": "N1", "s3": "N2", "s4": "E4", "s5": "E3", "s6": "E2", "s7": "E1", "s8": "E0"}


def shelf_columns(shelf):
    """[(팔 정차, 로봇 x, y, yaw, [칸 이름: 위층, 아래층])]"""
    import pickle
    out = []
    for k in range(4):
        st = f"shelf_{shelf}_C{k}"
        f = PLAN_DIR / f"{st}_tb.pkl"
        if f.exists() and (PLAN_DIR / f"{st}_tb_grid.pkl").is_file():
            D = pickle.loads(f.read_bytes())
            x, y, yaw = (float(v) for v in D["robot_pose"])
            out.append((st, round(x, 4), round(y, 4), yaw, list(D["picks"])))
    return out


SUF = {"S4": "_tb", "S3": "_S3s4_tb", "S2": "_S2s43_tb", "S1": "_S1s432_tb"}     # 랙 칸별 격자 (위층이 찬 상태)


def grid_ok(st, rack, pod):
    """그 정차에서 pod 를 랙 rack 으로 옮기는 격자가 있나 (격자 로그 마지막 줄 '칸 성공/전체'). 칸별 정차(옛 방식)는 항상 참"""
    import re
    if "_C" not in st:
        return True
    stem = f"{st}{SUF[rack]}_grid"
    if not (PLAN_DIR / f"{stem}.pkl").is_file():
        return False
    log_file = PLAN_DIR / f"{stem}.log"
    if not log_file.is_file():
        # 기부된 계획에는 격자 로그가 생략될 수 있습니다. 실제 파지·경로 가능 여부는 팔 실행기가 확인합니다.
        return True
    lines = log_file.read_text().strip().splitlines()
    return bool(lines and any(n == pod and int(a) > 0 for n, a in re.findall(r"(\S+) (\d+)/\d+", lines[-1])))


SHELVES = {s: shelf_columns(n) for s, n in SHELF_OF.items()}
if not SHELVES["s1"]:      # 열 정차가 아직 없으면 12-13 의 칸별 정차 (위층만)
    SHELVES["s1"] = [("shelf_N0_L1_%d" % k, -1.6 + 0.4 * k, 16.065, -PI / 2, ["N0_L1_%d" % k]) for k in range(4)]
SHELVES = {s: v for s, v in SHELVES.items() if v}
ALIAS = {v[0]: k for k, v in TOOLS.items()} | {k.lower(): k for k in TOOLS}


def stop(sid, x, y, yaw, arm=None):
    c, s = math.cos(yaw), math.sin(yaw)
    # 후진 도킹: 차체 뒤(팔 · 랙)가 설비 쪽. approach = 앞쪽 1.2 m, dock = 뒤로 12 mm 더
    st = dict(station_id=sid, frame_id="map", approach=[round(x + 1.2 * c, 4), round(y + 1.2 * s, 4), yaw],
              dock=[round(x - BIAS * c, 4), round(y - BIAS * s, 4), yaw], dock_direction=-1)
    if arm:
        st["arm"] = arm
    return st


def bounds(stations):
    """예약 영역: 기본(장비 구역) + 이번 정차들의 접근 · 도킹 자리에서 0.6 m 여유 (동쪽 벽 스토커 x 5.07 은 기본 밖)"""
    pts = [p for st in stations for p in (st["approach"], st["dock"])]
    return [round(min(-3.6, min(p[0] for p in pts) - 0.6), 2), round(max(4.4, max(p[0] for p in pts) + 0.6), 2),
            round(min(-0.6, min(p[1] for p in pts) - 0.6), 2), round(max(16.3, max(p[1] for p in pts) + 0.6), 2)]


RACK = ("S4", "S3", "S2", "S1")     # 싣는 순서 (위층 먼저). 내릴 때는 실행기가 높은 칸부터 꺼냄


def build(srcs, n, dsts):
    """srcs 에서 순서대로 n 개를 싣고(장비 · 스토커는 정차당 2개, 선반은 칸마다 정차) dsts 에 순서대로 2개씩 내려놓음"""
    stations, empty, left, k = [], {}, n, 0
    for src in srcs:
        if left <= 0:
            break
        if src in SHELVES:
            for arm_st, x, y, yaw, pods in SHELVES[src]:
                take = []                                    # 이 열에서 싣는 칸: 다음 랙 칸으로 가는 격자가 있는 것만 (동쪽 선반 아래층은 일부 랙 칸 불가)
                for pod in pods:
                    if len(take) < left and grid_ok(arm_st, RACK[k + len(take)], pod):
                        take.append(pod)
                m = len(take)
                if m <= 0:
                    continue
                stations.append(stop(f"{src}_c{arm_st[-1]}", x, y, yaw, dict(op="load", station=arm_st, pods=take, rack_slots=list(RACK[k:k + m]))))
                k, left = k + m, left - m
                if left <= 0:
                    break
        else:
            team, arm_st, x, y, yaw, ports = TOOLS[src]
            m = min(left, len(ports))
            stations.append(stop(team, x, y, yaw, dict(op="load", station=arm_st, pods=[f"POD-{k + i + 1}" for i in range(m)],
                                                                 rack_slots=list(RACK[k:k + m]))))
            k, left = k + m, left - m
    if left:
        raise SystemExit(f"출발지에서 {n}개를 못 채움 ({n - left}개까지). 출발지를 + 로 더 적기 (예: stocker+s1)")
    left = n
    for dst in dsts:
        if left <= 0:
            break
        if dst in SHELVES:                                   # 스토커로 반납: 칸마다 정차, 한 칸에 하나
            for arm_st, x, y, yaw, pods in SHELVES[dst]:
                m = min(left, len(pods))
                if m <= 0:
                    break
                stations.append(stop(f"{dst}_c{arm_st[-1]}", x, y, yaw, dict(op="unload", station=arm_st, count=m, ports=pods[:m], rack_slots=list(RACK[n - left:n - left + m]))))
                empty[arm_st] = pods[:m]
                left -= m
            continue
        team, arm_st, x, y, yaw, ports = TOOLS[dst]
        m = min(left, len(ports))
        stations.append(stop(team, x, y, yaw, dict(op="unload", station=arm_st, count=m, ports=ports[:m], rack_slots=list(RACK[n - left:n - left + m]))))
        empty[arm_st] = ports[:m]
        left -= m
    if left:
        raise SystemExit(f"목적지 포트가 모자람 ({n - left}개까지). 목적지를 더 적기 (예: tool1 tool2)")
    return dict(_설명=f"명령: {'+'.join(srcs)} 에서 {n}개 -> {' '.join(dsts)} (tools/fab_cmd.py, {time.strftime('%Y-%m-%d %H:%M')})",
                stations=stations, timeout_sim_s=1200.0 + 600.0 * len(stations),
                reservation=dict(center_bounds_m=bounds(stations), valid_until_sim_s=3000.0 + 600.0 * len(stations)),
                mock_arm_duration_s=1e9, egress_to_approach=True, _arm_empty=empty)


def name_of(s):
    s = s.strip()
    if s in SHELVES or s in TOOLS:
        return s
    if s.lower() in ALIAS:
        return ALIAS[s.lower()]
    if s.upper() in TOOLS:
        return s.upper()
    raise SystemExit(f"모르는 이름 {s}. 쓸 수 있는 것: {sorted(SHELVES)} + {sorted(v[0] for v in TOOLS.values())}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("src", nargs="?")
    ap.add_argument("count", nargs="?", type=int)
    ap.add_argument("dst", nargs="*", help="목적지 (여러 곳이면 순서대로 2개씩)")
    ap.add_argument("--gui", action="store_true", help="Isaac 화면으로 보기")
    ap.add_argument("--follow", action="store_true", help="화면 카메라가 로봇을 따라감 (영상용. 마우스로 시점은 못 바꿈). --gui 포함")
    ap.add_argument("--slot-check", action="store_true", help="내려놓기 전에 빈 칸 AI 로 자리 확인")
    ap.add_argument("--occupied", type=int, default=0, help="시험용: 목적지 앞쪽 포트 이 개수만큼은 Pod 를 그대로 둠 (--slot-check 가 '차 있음'을 잡는지)")
    ap.add_argument("--dry-run", action="store_true", help="설정만 만들고 실행 안 함")
    ap.add_argument("--weights", default="runs/bench_v2")
    ap.add_argument("--work-profile", type=Path, help="선택한 정차 ID의 작업 기준 자세와 주행 자세가 들어 있는 검증된 JSON")
    ap.add_argument("--list", action="store_true")
    a = ap.parse_args()
    if a.list or not a.src:
        usd = {"stocker": "/World/Stocker"}
        print("공정 장비 (포트 2개):", ", ".join(f"{v[0]}({usd.get(k, k)})" for k, v in TOOLS.items()))
        print("스토커 (열 4개 x 위 · 아래):", ", ".join(f"{k}({SHELF_OF[k]}, {sum(len(c[4]) for c in v)}칸)" for k, v in SHELVES.items()))
        print("위치: 서쪽 벽 북->남 tool1~tool4, 동쪽 벽 북쪽 tool5, 북쪽 벽 서->동 s1~s3, 동쪽 벽 북->남 s4~s8")
        return
    srcs, dsts = [name_of(x) for x in a.src.split("+")], [name_of(x) for x in a.dst]
    if set(srcs) & set(dsts):
        raise SystemExit("출발지와 목적지가 같음")
    if not dsts or not 1 <= a.count <= 4:
        raise SystemExit("수량은 1~4 (랙 S4 -> S3 -> S2 -> S1), 목적지 필요")
    cfg = build(srcs, a.count, dsts)
    if a.work_profile:
        reviewed = json.loads(a.work_profile.read_text())
        references = reviewed.get("work_references", {})
        for key in ("scene", "initial_pose", "agreed_travel_posture"):
            if key in reviewed:
                cfg[key] = reviewed[key]
        cfg["work_references"] = {station["station_id"]: references[station["station_id"]]
                                  for station in cfg["stations"] if station["station_id"] in references}
        missing = [station["station_id"] for station in cfg["stations"]
                   if station["station_id"] not in cfg["work_references"]]
        if missing or not cfg.get("agreed_travel_posture"):
            ap.error(f"검증된 정차 기준 또는 주행 자세가 없습니다. 미등록 정차: {', '.join(missing)}")
    elif not a.dry_run:
        ap.error("--work-profile을 지정하세요. --dry-run으로 필요한 정차 ID를 먼저 확인할 수 있습니다.")
    if a.occupied:
        st0 = next(iter(cfg["_arm_empty"]))
        cfg["_arm_empty"][st0] = cfg["_arm_empty"][st0][a.occupied:] + [p_ for p_ in next(v[5] for v in TOOLS.values() if v[1] == st0) if p_ not in cfg["_arm_empty"][st0]][:a.occupied] if any(v[1] == st0 for v in TOOLS.values()) else cfg["_arm_empty"][st0]
        print(f"시험: {st0} 의 비워 둔 칸 {cfg['_arm_empty'][st0]}")
    tag = time.strftime("%m%d_%H%M%S")
    f = SEMI / f"integration/cmd_{tag}.json"
    f.write_text(json.dumps(cfg, ensure_ascii=False, indent=1))
    print(f"설정 {f}")
    for s in cfg["stations"]:
        print(f"  {s['station_id']}: 도킹 {s['dock']} {s['arm']['op']} {s['arm'].get('pods') or s['arm'].get('ports')}")
    if a.dry_run:
        return
    out = SEMI / f"runs/integrated/cmd_{tag}"
    cmd = [sys.executable, str(SEMI / "tools/run_integrated_trial.py"), "--output", str(out), "--trial", str(f),
           "--weights", a.weights, "--domain-id", os.getenv("ROS_DOMAIN_ID", "151")]
    if a.gui or a.follow:
        cmd.append("--gui")
    if a.follow:
        cmd.append("--follow")
    if a.slot_check:
        cmd.append("--slot-check")
    print("실행", " ".join(cmd))
    r = subprocess.call(cmd)
    try:
        res = json.loads((out / "run/result.json").read_text())
        arm = json.loads((out / "run/arm_results.json").read_text())
        bad = [x["station"] for x in arm if x.get("reasons")]     # 주행은 끝까지 갔어도 팔 작업이 실패한 정차 (COMPLETE 만 보면 놓침, 2026-12-14)
        print(f"\n결과 {res['status']} {res.get('failure') or ''}" + (f"  ** 팔 작업 실패: {bad} **" if bad else ""))
        for x in arm:
            print(f"  {x['station']}: {x['op']} " + (f"실음 {x.get('loaded_slots')}" if x["op"] == "load" else f"내려놓음 {x.get('ports')}")
                  + (f" 이유 {x['reasons']}" if x.get("reasons") else ""))
    except (OSError, ValueError, KeyError) as e:
        print("결과 읽기 실패", e)
    return r


if __name__ == "__main__":
    sys.exit(main() or 0)
