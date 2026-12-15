"""dual 맵 · 메카넘 4대 시험 프로필 만들기 → integ/config/fbr_dual_4amr.json

    cd src/dispatch && python3 integ/tools/make_dual_profile.py

바탕: 2차 통합 최종 프로필 integ/config/fbr_two_smoke.json (fbr_nav · 사람 · 도킹 설정 그대로)
덮어쓰기 (팀 파일에서 읽기만):
  src/navigation/tests/config/mecanum_dual_startup.json   장면 · 메카넘 · 바닥 · 라이다 · 도킹 진입 · Nav2 제어 상한
  src/navigation/tests/config/dual_tool3_s1_one_foup.json  합의 주행 팔 자세 · 메카넘 속도 상한(0.2 m/s) · 도킹 0.04 m/s
로봇: amr_01(팀 주 로봇, /World/FABMOVER_01) + amr_02–04(test_robot_peers). 시작 = 충전 패드 c1–c4.
  3대 운행 + 1대 충전 교대(형님 2026-12-15). 관제 모드(--fleet)에서는 정차가 dual 정차표 전체로 바뀐다.
작업 기준 자세(work_references)는 실행 때 run_fbr_trial.py 가 정차마다 만든다 (팔 계획 robot_pose, 없으면 도킹 자세).
"""
import json
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve()
DISPATCH = HERE.parents[2]
REPO = DISPATCH.parents[1]
sys.path.insert(0, str(DISPATCH))
from isaac_control.dual_site import DualSite  # noqa: E402

TEAM = REPO / "src/navigation/tests/config"


def station(site, sid):
    s = site.stops[sid]
    r = s.as_table()
    return dict(station_id=sid, frame_id="map", approach=r["approach"], dock=r["dock"], dock_direction=s.dock_direction)


def main(out=DISPATCH / "integ/config/fbr_dual_4amr.json"):
    base = json.loads((DISPATCH / "integ/config/fbr_two_smoke.json").read_text())
    start = json.loads((TEAM / "mecanum_dual_startup.json").read_text())
    trial = json.loads((TEAM / "dual_tool3_s1_one_foup.json").read_text())
    site = DualSite()
    cfg = dict(base)
    for k in ("isaac_command_profile", "physics_candidate", "parking_hold"):
        cfg.pop(k, None)                                   # 메카넘은 에셋 런타임이 정함 (drive_contract.effective_configuration)
    for k in ("scene", "drive_model", "initial_empty", "floor_prim", "floor_z_m", "dock_entry", "navigation"):
        cfg[k] = start[k]
    cfg["lidar"] = dict(base["lidar"], straight_design_mps=start["lidar"]["straight_design_mps"],
                        straight_design_basis=start["lidar"]["straight_design_basis"])
    cfg["dock_control"] = trial["dock_control"]
    # 메카넘 물리 240 Hz 에 맞춘 팀 값 (차동 2차 프로필의 120 Hz 주기 · 매 프레임 기록을 그대로 두면 안 됨)
    cfg["dock_obstacle_guard"] = start["dock_obstacle_guard"]
    cfg["physics_log_stride"] = trial["physics_log_stride"]
    cfg["mecanum_limits"] = trial["mecanum_limits"]
    cfg["agreed_travel_posture"] = trial["agreed_travel_posture"]
    cfg["egress_to_approach"] = True
    # 팀 속도 감시(Nav2 계획 토픽 필요)는 2차와 같이 끔 — 근처 감속은 fbr_nav 지역 회피가 함. 값은 팀 dual 시험값(메카넘 계약 검사용)
    cfg["navigation_speed_control"] = dict(trial["navigation_speed_control"], enabled=False,
                                           status=base["navigation_speed_control"]["status"])
    cfg["status"] = "fbr_nav_dual_mecanum_4amr_smoke_not_team_contract"
    cfg["scenario"] = "fbr_dual_4amr_smoke"
    cfg["footprint_status"] = start["footprint_status"]
    cfg["reservation"] = dict(center_bounds_m=[-20.4, 6.4, -0.6, 16.9], valid_until_sim_s=1200.0)
    cfg["viewport_view"] = {"eye": [-7.0, 8.0, 34.0], "target": [-7.0, 8.0, 0.6]}
    starts = site.start_poses(4)
    pose = lambda p: [round(p[0], 3), round(p[1], 3), round(math.radians(p[2]), 6)]
    # 시험 운반 (관제 없이): 팔 계획이 있는 자리. 동쪽 2대 + 서쪽 2대(#42 희범님 미러 팔 계획: tool6–8 · d1–d5)
    plan = {"amr_01": ["tool3_tool_LST10", "s1_shelf_N0_C1"], "amr_02": ["tool7_tool_EOX10_B", "d4_shelf_E1_B_C1"],
            "amr_03": ["tool6_tool_EPR10_B", "d1_shelf_E4_B_C1"], "amr_04": ["tool5_stocker", "s3_shelf_N2_C1"]}
    cfg["robot_id"] = "amr_01"
    cfg["initial_pose"] = pose(starts[0])
    cfg["stations"] = [station(site, s) for s in plan["amr_01"]]
    cfg["test_robot_peers"] = [dict(robot_id=f"amr_0{k + 1}", robot_prim=f"/World/FABMOVER_0{k + 1}",
                                    initial_pose=pose(starts[k]), stations=[station(site, s) for s in plan[f"amr_0{k + 1}"]])
                               for k in range(1, 4)]
    cfg["start_scope"] = "dual charger pads c1–c4 (fabmover_map_dual_goals.yaml), yaw as goals"
    out.write_text(json.dumps(cfg, indent=2, ensure_ascii=False) + "\n")
    print(f"→ {out}")


if __name__ == "__main__":
    main()
