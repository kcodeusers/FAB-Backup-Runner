# 실제 FABMOVER 팹 재시험 — 부분 개선, 전체 완료 미확인

2026-12-12 KST. 원본 `FAB-Backup-Runner`의 다른 작업 브랜치는 보존하고, `fix/amr-physics-init` worktree에서 시험했다. **두 작업점 연속 이동·도킹의 완료 조건은 아직 충족하지 못했다.** 실패를 성공으로 바꾸거나 허용 오차를 넓히지 않았다.

## 시험 대상과 해석 범위

- 실제 로봇: `isaacpjt/amr_arm/robot.usda`, 최신 랙/팔 받침/센서/빈 2단 2열 POD 레이어 유지. FOUP 0개. 팔은 기존 USD Drive 목표를 유지하며 팔 작업 신호만 모의한다.
- 환경: 사용자가 지정한 `fab_practice_sector.usd`를 `fab_practice_fabmover.usda`에서 참조. 과거 `fab_sector_cmos1.usd`의 바닥 문제를 이 씬에 적용하지 않았다.
- 지도: 사용자가 제공한 `fabmover_map.yaml/.pgm`의 바이트 복사본. 0.15 m/pixel, 원점 `[-7,-2,0]`, 94×134. 임의로 통로를 지우거나 지도를 다시 그리지 않았다.
- 실행: Isaac Sim 5.1.0, 외부 ROS 2 Jazzy/NavFn A*·DWB. 각 시험의 별도 ROS domain 및 UDP 프로세스 환경을 사용했다. 전역 DDS·ROS 환경은 수정하지 않았다.
- 위치/속도: 시뮬레이터 정답 자세와 SDK 속도. `odom` 메시지에 실어도 휠 센서 측정이나 AMCL 추정이 되지 않는다. 센서 위치 추정·실제 팔·실제 배차·전체 운반 완료 검증이 아니다.
- 작업점은 시험 좌표다. 접근 `(0,1.2,π/2)` / 도킹 `(0,1.55,π/2)`, 다음 접근 `(0,3.6,π/2)` / 도킹 `(0,3.95,π/2)`. 장비·팔 담당자와 합의한 좌표/작업 범위가 아니다.

## 이해하기 쉬운 결과

| 항목 | 확인한 결과 | 판정 |
| --- | --- | --- |
| PLAY 직후 팔 급변 | 기존 6축 시작 각도를 기존 Drive 목표와 일치시켰다. 기본 PLAY 검증 이력은 이전 보고서에 보존. 이번 팹 이동 중 팔 6축의 최대 변화 약 0.275° | 급격한 고꾸라짐 개선. 팔 작업/주행 자세 승인과 별개 |
| 모터 존재 여부 | 팔 6축에 DriveAPI, 목표·강성·감쇠·최대 토크가 이미 존재 | 모터 미구현으로 단정하지 않음 |
| 카메라 IMU 오류 | 비강체 RSD455 컨테이너를 조회하던 4개 native IMU만 비활성화. 현재 센서 계약에서 IMU는 미사용. RGB/depth/프레임은 유지. 최종 기본 팹 로그의 `[Error]` 0개 | 미사용 IMU의 runtime 오류 회피. 카메라 영상·센서 추정 성공을 뜻하지 않음 |
| 기본 에셋/기존 Nav2 | 실제 위치 변화 약 1.277 m. 첫 접근점 방향 정렬을 마치지 못하고 시뮬레이션 33.225초에 ABORTED(6), `Failed to make progress` | 실패. 도킹·모의 팔 대기·다음 이동 미실행 |
| 물리 후보/기존 Nav2 | 첫 접근 17.742초, 도킹 30.258초, 모의 팔 종료 32.258초, 모의 출발 허가 32.758초. 두 번째 접근 중 63.058초에 ABORTED | 첫 도킹·정차 대기만 통과. 연속 완료 실패 |
| 후보의 모의 팔 대기 | 2초 동안 40개 상태 관측. 도킹 위치 오차 최대 21.234 mm, SDK 평면 속도 최대 0.000431 m/s, 각속도 절댓값 최대 0.000331 rad/s. 대기 시작 대비 최대 이동 0.108 mm | 해당 조건의 모의 대기만 통과. FOUP 적재 ±2 mm 성능 아님 |
| 가감속 일치 비교 | 시험 복사본의 DWB 선형 가감속을 0.4→0.3, 각가감속을 0.8→0.2로 맞춰도 첫 접근 실패 | 충분한 해결책 아님. 원본 설정에 반영하지 않음 |
| 저속 최소 비교 | 시험 복사본 상한 0.1 m/s·0.1 rad/s, 두 전진 작업점만 설정. 허용 오차 유지. 첫 접근 46.208초에 ABORTED | 실패. 운영 프로필로 채택하지 않음 |
| Stop→Play | 실제 씬에서 Stop/Play/reset 발생. 기존 명령 제거, 제한기 초기화, epoch 증가, reset 후 늦은 명령 거부 및 바퀴 명령 0을 179회 확인 | Isaac/Bridge 재시작 차단 통과. 외부 Nav2 전체의 자동 재개는 검증하지 않음 |

도킹 판정은 기존 시험용 위치 25 mm·방향 0.04 rad·속도 0.015 m/s·각속도 0.025 rad/s·연속 0.6초 및 허가 기준을 유지했다. 팔 작업 가능 범위 합의 전의 시험값이며 허용치를 넓혀 통과시키지 않았다. AMR 도착/모의 팔 종료/모의 출발 허가는 각각 다른 이벤트로 기록했다.

## 접촉 문제를 어디까지 좁혔나

1. 0.1 rad/s 제자리 회전에서 기본 볼록 Mesh는 거의 돌지 못했다. 같은 모터 설정의 구형 진단 충돌체는 SDK 평균 약 0.09825 rad/s, 자세 변화 기준 약 0.0981 rad/s였다. 구형은 폭/접촉 형태가 달라 실제 타이어 대체로 채택하지 않았다.
2. native 원통은 Cube 바닥과의 시험에서 유효 지지가 확보되지 않았다. 새 원통 prim으로 만들어도 반복됐다. 바닥의 위치·크기·두께를 그대로 둔 정적 Mesh 조건에서는 원통 접촉/회전이 복구됐다. 이것은 충돌 조합의 영향이라는 증거이며 PhysX 내부 결함을 확정한 것은 아니다.
3. 원통+정적 Mesh에서 SI 감쇠 50/500/5000의 회전 SDK 평균은 약 0.0582/0.0810/0.0834 rad/s였다. 최대 토크 20 Nm는 유지했다. 5000도 충분한 개선이 없어 채택하지 않았다.
4. 선택형 후보 `cylinder_mesh_d500`만 재현 코드에 남겼다. 반경 0.1 m·폭 0.045 m·관절·질량·윤거·최대 토크는 유지하고, 충돌 계산 표현과 시험용 감쇠 500만 바꾼다. **측정된 모터/타이어 모델 또는 승인된 기본값이 아니다.** 원본 로봇과 환경 USD에는 이 후보를 저장하지 않는다.
5. TGS velocity iteration 0, PGS, 접촉 여유·slop·마찰 패치 거리, 좁은 충돌 폭, 둥근 가장자리 Mesh, SDF도 충분한 해결 근거가 없었다. 원본에 반영하지 않았다. 일부 진단 코드의 직렬화/면 정보 누락 오류와 설치 버전 미지원 조건은 무효 시험으로 분리했다.
6. 원본 Mesh의 64각 현 오차와 실제 PhysX cooked hull 정밀도는 다르다. 가설 Mesh는 정점 192개가 cooked hull 54개로 줄었다. 이전 문서의 0.121 mm는 작성한 기하의 현 오차이며 실제 접촉 오차 검증값이 아니다.

[PhysX 충돌 형상/접촉 오프셋 공식 문서](https://docs.omniverse.nvidia.com/kit/docs/omni_physics/107.3/dev_guide/rigid_bodies_articulations/collision.html)는 형상과 collision cooking을 구분한다. 이 문서를 참고해 비교했으며 문서의 기능 설명을 현재 로봇의 성공 증거로 대신하지 않았다.

## 속도 정보의 별도 문제

이전 피드백 후보의 약 35초 구간에서 SDK 세계 속도를 적분하면 약 7 cm 전진인데 실제 자세 차이는 약 1.5 mm 후퇴였다. 그래서 SDK 값을 바로 닫힌 루프에 쓰는 PI 후보는 최종본에서 제외했다. 모든 장면에서 같은 오차가 난다는 뜻이나 엔진 버그 확정은 아니다. 다음에는 자세 차분 속도·SDK 속도·관절 속도를 같은 시각에서 대조해야 한다. 마지막 Nav2 피드백만으로 최종 정차 자세를 확정하지 않는다.

## 유지/재사용/추가 구분

| 실습/기존 코드 | 적용 역할 | 보존/변경 |
| --- | --- | --- |
| L6 Task 구성·초기화·관측 | `tests/navigation_base.py`의 PracticeTask | 실제 환경 참조, 실제 articulation 등록, 관측만 담당 |
| L6 Controller 계산 | PracticeController | 기존 MotionLimiter와 차동 바퀴 변환 재사용. 바퀴 두 DOF만 반환 |
| L6 메인 적용 | 같은 파일 run | World step → 관측 → 계산 → apply_action. 주행 중 위치 덮어쓰기 없음 |
| L5 Stop→Play | reset_needed + World.reset + Controller.reset + Bridge.invalidate | 예전 목표/명령 자동 재사용 금지. 외부 세션 새로 시작 필요 |
| Cobot3 AmrBridge | `scripts/navigation_bridge.py` | 기존 클래스 재사용, 노드 이름만 실제 베이스에 맞게 변경. Twist, `/clock`, TF, odom I/O 분리 유지 |
| 기존 ActionClient 실행기·safety·observer·Nav2 launch·BT | `tests/nav_profile/` | 재현용 원본 바이트 복사. 한 시험에 실행기 1개. BasicNavigator 실행기 중복 생성 안 함 |
| 시험 런처 | `tests/run_navigation_trial.py`, `tests/wait_for_tf.py` | 별도 domain/출력, TF 준비 확인, 자신의 프로세스만 정리. TF 미준비 중단을 주행 실패와 구분 |
| 접촉 후보 | `tests/cylinder_contact_candidate.py` | 명시적 옵션일 때만 익명 stage에 적용. 기본 로봇/환경 변경 아님 |

속도 명령 경로는 Nav2 `cmd_vel_nav` → 기존 Executor의 주행/도킹 중재 → `cmd_vel` Twist → Isaac Bridge 캐시 → 메인 루프 바퀴 명령이다. Nav2와 도킹이 동시에 바퀴를 직접 제어하지 않는다. TF는 이 시험에서 Bridge가 `map→amr_01/odom→amr_01/base_link`를 발행한다. map→odom의 항등 변환은 정답 좌표 기반 개발용이며 AMCL 구현이 아니다. 센서 TF·다중 AMR·현장 관제 계약은 별도 검증 대상이다.

## 남은 조치와 변경 범위

- **기본 에셋의 저속 회전과 연속 도킹은 미해결이다.** 후보의 한 번 도킹 성공을 완성으로 보고하지 않는다.
- DWB의 가감속 가정과 기존 Isaac 제한기(선형 0.3, 각가속도 0.2, 선형 jerk 0.3, 각 jerk 0.4)가 다르다는 사실은 확인했다. 단순한 가감속 일치/속도 상한 저하는 해결하지 못했다. 접촉 하중·모터 추종·지연·DWB 회전/정지 판단을 함께 분리해야 한다. [Jazzy DWB 파라미터 정의](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/controller_plugins/dwb_controller/dwb_params/kinematic/).
- 다음 범위 제안은 알고리즘 교체 없이 Nav2의 실제 속도 입력·가감속/정지 예측 설정과 Isaac 제한기의 결합을 조정하는 것이다. 현재 사용자 지시의 “Isaac 쪽만 최소 수정, 외부 Nav2·실행기 보존”보다 범위가 넓으므로 원본 외부 파일 변경 전에 범위를 확인해야 한다. 이번에는 시험 복사본만 바꾸고 원본은 보존했다.
- 감쇠·최대 토크·타이어 접촉 모델은 가정값이다. 에셋 담당자와 실제 기준/허용 모델을 합의해야 한다. 지도/도킹 허용치/실제 팔·배차 인터페이스를 임의 확정하지 않는다.

## 증거와 재현

상세 원시 기록: `Cobot3/foup_digital_twin/reports/amr_remaining_20261212/`. 이전 실패·무효 회차도 보존했다.

- `final_fab_gui_baseline/`: 실제 기본 수정본의 팹 GUI, 결과/메타데이터/자세·명령/화면/외부 소스 hash.
- `fab_gui_cylinder_mesh_candidate_r2/`: 기존 외부 원본을 유지한 후보의 첫 도킹·모의 대기 통과 및 두 번째 접근 실패.
- `fab_gui_cylinder_mesh_candidate/`: TF 초기 준비 경쟁으로 이동 전 중단. 물리 주행 성능 실패로 분류하지 않음.
- `fab_gui_matched_acceleration/`, `fab_gui_low_speed_minimum/`: 설정 비교 실패.
- `final_stop_play/`: 실제 reset 결과 및 사용한 진단 스크립트.
- `rotation_comparisons.json`: 회전 비교. SDK 속도와 자세 차분 속도 분리.

팀 저장소에는 재현 코드와 대표 파생 증거를 남긴다. 팀 기본 에셋에 후보 물리/시험 속도를 자동 채택하지 않는다. 기능 브랜치/초안 PR에서 검토하며 main에는 병합하지 않는다.

## 2026-12-13 빈 로봇 팹 이동·도킹 시험

후속 [조정·반복 재시험 결과](empty_robot_stability_20261213.md)에서 같은 빈 로봇 시험 프로필의 실제 포트 왕복2회·도킹6회를 확인했다. Nav2 접근 위치 인계와 최종 도킹 자세 판정을 분리하고, 내부 Action 응답 대기 초과를 조정했다. 기존 실패·임시 베이스 기록은 원래 범위와 시점 그대로 보존한다. 기본 에셋·센서 AMCL·실제 팔/관제·FOUP 운반 전체 성공을 주장하지 않는다.

## 2026-12-13 사용자 명칭 정정

이전 `stocker_IO1` 왕복은 **tool3↔tool5(공정 장비)** 시험이며 실제 스토커 s1~s8의 검증이 아니다. 원시 로그·수치·당시 ID는 보존한다. 최신 [실제 USD·포트 대응과 tool3↔s1 재시험](station_mapping_tool3_s1_20261213.md)을 따른다. 팔/관제 구현은 해당 AMR 시험에서 변경하지 않는다.
