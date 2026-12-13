# 사용자 명칭과 실제 USD 장비·스토커 대응

2026-12-13. 원본 USD prim 이름과 이력은 보존하고 사용자가 정한 역할을 명시적으로 연결한다. 현재 정면 도킹 좌표·검증 범위는 [최신 도킹 기록](docking_workspace_20261213.md)을 따른다.

| 사용자 명칭 | 구분 | 실제 USD prim | 포트/슬롯 |
|---|---|---|---|
| tool1 | 후처리 공정 장비 | `/World/Tools/EPR10` | LP0, LP1 |
| tool2 | 후처리 공정 장비 | `/World/Tools/EOX10` | LP0, LP1 |
| tool3 | 후처리 공정 장비 | `/World/Tools/LST10` | LP0, LP1 |
| tool4 | 후처리 공정 장비 | `/World/Tools/DOX10` | LP0, LP1 |
| tool5 | 후처리 공정 장비 | `/World/Stocker` | IO0, IO1 |
| s1 | 스토커 | `/World/Shelves/N0` | Slot_0, Slot_1, Slot_2, Slot_3, Slot_4, Slot_5, Slot_6, Slot_7 |
| s2 | 스토커 | `/World/Shelves/N1` | Slot_0, Slot_1, Slot_2, Slot_3, Slot_4, Slot_5, Slot_6, Slot_7 |
| s3 | 스토커 | `/World/Shelves/N2` | Slot_0, Slot_1, Slot_2, Slot_3, Slot_4, Slot_5, Slot_6, Slot_7 |
| s4 | 스토커 | `/World/Shelves/E4` | Slot_0, Slot_1, Slot_2, Slot_3, Slot_4, Slot_5, Slot_6, Slot_7 |
| s5 | 스토커 | `/World/Shelves/E3` | Slot_0, Slot_1, Slot_2, Slot_3, Slot_4, Slot_5, Slot_6, Slot_7 |
| s6 | 스토커 | `/World/Shelves/E2` | Slot_0, Slot_1, Slot_2, Slot_3, Slot_4, Slot_5, Slot_6, Slot_7 |
| s7 | 스토커 | `/World/Shelves/E1` | Slot_0, Slot_1, Slot_2, Slot_3, Slot_4, Slot_5, Slot_6, Slot_7 |
| s8 | 스토커 | `/World/Shelves/E0` | Slot_0, Slot_1, Slot_2, Slot_3, Slot_4, Slot_5, Slot_6, Slot_7 |

왼쪽 위→아래tool1~4, 오른쪽 위 사각 장비tool5, 북쪽 왼쪽→오른쪽s1~3, 동쪽 위→아래s4~8이다. **`/World/Stocker`는 실제 역할상tool5**다. 13시설/74포트·슬롯의 존재와 공간 순서를 USD에서 대조했다.

장비 포트는 `Plate`의 월드 XY 중심/상단Z를 사용한다. 변환 없는 포트 Scope 원점을 쓰지 않는다. 스토커는 `Slot_n` Xform의 월드 translation을 사용한다. 빈 BBox 중심을 쓰지 않는다. FOUP 점유는 작성된 장면 스냅샷이며 실제 팔/관제 적재 상태 계약과 구분한다.

선택 대상은 tool3 LP0의 `/World/FOUPs/LST10_LP0`와 s1의 빈 상단 `Slot_4`다. s1 하단Slot_0~3은 FOUP가 배치돼 있다. 실제 FOUP 이동이나 슬롯 생성은 하지 않았다.

## 이전 기록 정정

- `amr_stabilize_20261213`의 IO1 왕복은 **tool3↔tool5**다. 원시 station_id=`stocker_IO1`와 당시 수치는 보존하고 정정 sidecar로 역할만 바로잡았다.
- 정면 baseline `round2_gui`는 tool3→s1→tool3 1회 완료, `round1_gui`/`round3_headless`는 Action 응답 timeout 실패다. 성공 회차만으로 반복 안정화를 선언하지 않는다.
- `kinematic_round1_gui`는 대각 후보에서 s1 이후진전 실패다. `workspace_egress_round1_gui`는 대각 후보 왕복은 완료했지만 지도 SAT47표본 겹침 및 사용자 방향 반려로 **현재 후보가 아니다**.
- 최신 `front_round1_gui`와 위 이력은 구분한다. 실패 로그를 삭제하거나 임시/GT 시험을 실제 팔·센서 성능으로 바꾸지 않는다.

## 보존/변경과 팀 인계

| 파일/범위 | 처리 |
|---|---|
| `tests/config/practice_station_catalog.json` | 사용자 이름↔실제 prim·포트·서비스 방향 |
| `tests/config/empty_robot_ports.json` | 정면 yaw 유지, 포트 중심선, s1 거리 후보·시험 전용 범위 |
| `tests/station_catalog.py` | 실제 USD 대응·빈 슬롯·정면 조건 읽기 전용 검사 |
| `tests/navigation_base.py` | 기존 L6 Task 준비에 검사 기록 연결, 바퀴만 명령 |
| `tests/nav_profile/executor.py` | 단일 기존 실행기 안의 선택형 AMR 이탈, 모의 팔·관제 블록 보존 |
| `tests/run_navigation_trial.py`, `verify_empty_trial.py` | 회차 설정·해시 동결과 포트/이탈 검증 |
| 원본 로봇·FAB·지도, limiter/Bridge/Nav2 launch | 기존 상태 보존 |
| 팔·그리퍼·관제·배차·공통 메시지, 새main `app/navigation` | 구현 변경 없음 |

공유할 항목은 map=world인GT 시험 좌표, 전체 접힌 외곽 x[-1.192,.587]/y±.370m, 선택 포트/슬롯 프레임, 정면 yaw, 미확정 TCP/허용 오차, main의 이름 대응 충돌 및 단일 명령 소유자다. 팔 담당과의 최종 도킹 계약 전에는 파지/적재 가능 거리를 확정하지 않는다. AMR 도착·팔 완료·운반 전체 완료는 별도 사건이다.

[정면 후보·실행 결과·Git 승인 절차](docking_workspace_20261213.md)를 참고한다. 원시 이력은 `Cobot3/foup_digital_twin/reports/tool3_s1_20261213/`, 당시 IO1 시험은 별도 정정 기록으로 보존한다.
