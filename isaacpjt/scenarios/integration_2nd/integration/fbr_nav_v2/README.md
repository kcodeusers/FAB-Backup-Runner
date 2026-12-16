# fbr_nav v2 얹음본 (2026-12-15)

출처: `~/Downloads/fbr_v2_final_1215.zip` (기준 커밋 387e310, 자체 시험 37개 통과 - 직접 돌려 확인).
팀 저장소(`FAB-Backup-Runner/src/dispatch`)는 덮어쓰지 않는다. 바뀐 주행 파일만 여기 두고
`integration/fbr_nav_dual.py` 가 팀 파일보다 먼저 불러온다 (`FAB_NAV_V2=0` 이면 팀 파일 그대로).

## 가져온 것
| 파일 | 내용 | 쓰는가 |
|---|---|---|
| fbr_nav/split_speed.py | 곧은 길 · 주변 3 m 빔 · 방향 오차 3° 미만일 때만 직진 1.5 m/s | 씀 (`FBR_SPLIT=1`) |
| fbr_nav/traffic.py | 3대 이상 양보 고리(교착) 방지, 먼저 목적지 받은 차 먼저 | 씀 |
| fbr_nav/navigator.py | 접근점 저속 구간 사람 여유 검사, 도킹 속도 상수 등 | 씀 |
| fbr_nav/local_planner.py | 서 있는 사람과의 거리를 차체 외곽으로 | 씀 |
| fbr_nav/robot_model.py | 직진 상한 v_fwd, 축 가속 (`FBR_AXIS_ACC`) | 씀 (저장소 경로만 환경 변수로 고침) |
| isaac_control/isaac_nav.py | 축소 깊이 영상(320x180)의 카메라 행렬 비례 축소 | 씀 |
| fbr_nav/holonomic.py | 병진(옆 · 대각) 혼합 주행 | `FAB_NAV_HOLO=1` 일 때만 |
| integ/fbr_nav_node.py | 팀 주행 노드 사본 + 옆 속도 내보내기 | `FAB_NAV_HOLO=1` 일 때만 |

## 병진 혼합 (옆 · 대각 주행): `FAB_NAV_HOLO=1` 로 켬, 기본은 끔
팀 주행 노드(`integ/fbr_nav_node.py`, v2 에서 안 바뀜)는 앞 속도와 회전만 내보낸다 (`Twist.linear.x`, `angular.z`).
병진 모듈은 옆 속도(`nav.vy`)를 계산하지만 노드가 그 값을 보내지 않아, 그대로 켜면 주행 쪽은 옆으로 간다고 믿고
로봇은 안 간다. v2 의 확인(오프라인 시뮬 · Isaac 단독 보기)은 이 노드를 거치지 않는 경로였다.

-> `integ/fbr_nav_node.py` 사본을 여기 두고 옆 속도(`linear.y`)를 내보내게 고쳤다 (팀 파일과 차이 17줄, `diff` 로 확인 가능).
   `FAB_NAV_HOLO=1` 일 때만 이 사본으로 실행한다. 그 뒤 경로(팀 실행기 -> 브리지 -> 런타임)는 메카넘이면 옆 속도를 그대로 받는다.
   통합 실행에서 검증되기 전까지 기본은 끔.

## 버린 것
integ/isaac/* (다른 통합 실행 파일 · sensor_power · nav_cameras), run_fbr_trial, dual_driver, make_dual_profile,
sim/*, isaac_dual_view, dual_site, station_table, fbr_dual_4amr.json, nav_map_dual.json (내 지도 사용),
costmap · perception · site 변경 (지도 고르기 · 주석뿐).
