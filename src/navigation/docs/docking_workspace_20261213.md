# 정면 도킹 방향 유지와 실제 FOUP·슬롯 정렬

2026-12-13. 사용자 결정: **처음 정면 방향을 유지하고 정차 좌표를 FOUP·적재 위치에 맞춘다. 대각/측면 도킹으로 바꾸지 않는다.** 팔 제어·그리퍼·파지/적재·배차·관제 구현은 수정하지 않는다.

## 현재 빈 로봇 시험 후보

좌표는 m/rad, `map`=Isaac world인 simulator_ground_truth 시험이다. 아래는 실제 팔 작업용으로 승인된 최종 자세가 아니다.

| 대상 | 실제 FOUP 바닥/배치 기준 XYZ | 접근 base XY/yaw | 도킹 base XY/yaw |
|---|---|---|---|
| tool3 LP0 | FOUP `[-4.025,5.980,0.908]` | `[-2.10,5.98,0]` | `[-2.45,5.98,0]` |
| s1 Slot_4 | 빈 슬롯 `[-1.800,17.315,0.958]` | `[-1.80,15.35,-π/2]` | `[-1.80,15.80,-π/2]` |

- tool3는 FOUP의 Y=5.98 중심선과 정면 방향0°를 유지한다. 안전 여유가 검증된 기존 거리도 유지했다.
- s1은 선택한 빈 Slot_4의 X=-1.8 중심선과 정면 방향−90°를 유지한다. 이전 Y=15.70보다10cm 가까운15.80을 **빈 로봇 시험 후보**로 사용한다.
- 로봇의 팔은 base 뒤쪽에 장착돼 있다. 여기서 yaw는 AMR +X축 방향이며 후진 도킹으로 팔 쪽이 설비를 향한다.
- FOUP·포트·슬롯의 원본 배치나 실제 에셋을 이동하지 않았다. base를 FOUP 원점으로 보내지 않는다.
- 접힌 주행 자세에서 그리퍼가 옆으로 보이는 모습과 실제 작업 TCP의 정렬은 다르다. 아직 확정 TCP·파지 자세 계약이 없어 시각상 그리퍼 중심을 기준으로 최종 도킹을 확정하지 않는다.

![정면 도킹과 FOUP·슬롯 중심선](evidence/tool3_s1_20261213/front_docking_alignment.png)

## 가까운 거리 후보를 확정하지 않은 이유

읽기 전용으로 USD 관절축·localPos/Rot·질량/COM·충돌체와 기존 SciPy FK/IK 계산을 대조했다. 팔에 관절 명령을 보내거나 팔 경로를 구현하지 않았다.

- tool3 X=-2.90~-3.00은 가정한 파지 방향의 수치 IK 해가 있지만, 샘플 작업 자세에서 팔과 LP0 받침대의 보수적 경계 교집합이 나타난다. 별도 IK branch 검토도 간섭 없는 작업 자세의 증명이 되지 않았다.
- 더 가까운 tool3 정차로 진입하는 동안 yaw 오차±0.04rad를 넣은 일부 접힌 자세 표본은 그리퍼와 FOUP/받침대 경계가 겹친다. 이는 간섭 가능성 검사이며 실제 접촉이 발생했다는 주장은 아니다.
- 전체 접힌 로봇의2D footprint를 기존 지도에 투영해 검사하면 tool3 X=-2.50도 허용 위치/방향 오차 조합 일부가 점유 셀과 겹친다. footprint나 지도를 임의로 줄여 통과시키지 않았다.
- 현재 유지한 tool3와 s1의 후보는 도킹 직선13위치×위치/방향 오차27조합씩 **총702표본에서2D 점유 셀 교차0건**이다. 이는 이산 표본 검사이며 연속 경로나 실제 팔 동작 안전을 보증하지 않는다.
- s1 Y=15.95~16.05의 정적 팔 작업 IK·중력 토크도 계산했지만, 전체 외곽의 지도 여유와 미확정 파지 계약 때문에 최종 설정에 채택하지 않았다.

이전 대각 후보 `tool3[-3.25,5.35,+30°]`, `s1[-1.55,16.15,-30°]`는 **사용자 지시로 폐기한 비교 이력**이다. 당시 한 회차 왕복 완료와 별개로 실제 지도 SAT 검사47표본 겹침도 남아 있다. 최신 정면 시험 성공으로 합산하지 않는다.

## 팔 담당자에게 필요한 합의

작업 TCP의 기준 링크와 변환, 개방량별 TCP 변화, FOUP 기준 파지 방향·진입/인출 방향, 승인 운반 자세·도달 가능 범위와 AMR 허용 위치/방향 오차가 필요하다. 이 정보가 확정되면 **정면 yaw를 고정한 채** 도킹 XY/거리를 다시 계산한다. 가정한 그리퍼 방향·정적 토크 감소를 실물 모터 부하나 자연스러운 파지 성공으로 보고하지 않는다.

## 실제 팹 실행 결과

`front_round1_gui`: **COMPLETE**, 운동/정차 검증 PASS. 빈 로봇 물리 궤적 27.427m.

| 작업점 | 접근 경과 | 도킹 경과 | 정차 유지 최대 위치 오차 |
|---|---:|---:|---:|
| tool3_LP0 leg0 | 40.65s | 27.05s | 13.74mm |
| s1_Slot_4 leg1 | 58.97s | 30.63s | 14.30mm |
| tool3_LP0 leg2 | 55.03s | 26.17s | 13.06mm |

실제 궤적 지도 검사: exact polygon overlap 0, 결과 True.

[운동·정차 검증](evidence/tool3_s1_20261213/front_verification.json) · [지도 검사](evidence/tool3_s1_20261213/front_footprint.json). 이번 회차의 조건 안에서만 해석하며 반복 안정화/팔 작업 성공으로 확대하지 않는다.

실행 환경은 Isaac Sim5.1 `/home/rokey/isaacsim` + 외부 ROS2 Jazzy `/opt/ros/jazzy`다. 제작 후보 빈 FABMOVER + 기존 선택형 `cylinder_mesh_d500` 접촉 후보 + 정답 좌표 추적 + 기존 모의 팔/관제 응답 조건이다. 임시 베이스 연결 시험, 실제 FOUP 운반, 센서/AMCL 추정 또는 실물 검증과 구분한다. 좌표 순간이동으로 이동하지 않는다.

정상 명령 제한0.2m/s·0.4rad/s, Isaac limiter, 기존 도킹/정차 허용치는 유지했다. 최종 속도는 실행기 하나만 Twist로 발행한다. Nav2는 접근점까지, 기존 도킹 제어는 최종 정차까지 담당한다. 이전 근접 s1 이탈 실패의 AMR 수정인 선택형 UNDOCKING은 출발 허가 후 접근점으로 저속 이탈하고 정차한 뒤 다음 Nav2 목표를 보낸다. 모의 팔/관제 처리 블록과 L5 Stop→Play 초기화는 보존한다.

`tests/station_catalog.py`의 `front_docking_required` 검사는 실제 포트 중심선과 고정 정면 yaw를 강제한다. 대각 yaw·옆으로 벗어난 중심·잘못된 설비 대응을 각각 거부하는 검사를 통과했다. `tests/docking_pose_check.py`는 이전 오프라인 FK 검사용으로 남아 있지만 현재 프로필에는 미승인 팔 작업 각도를 넣지 않는다.

## 최신 main과 분리 실행

2026-12-13 최초 fetch에서08ad629(PR#17), 후속 동기화에서 **5432d5c(PR#18)**를 확인했다. 새 배차 코드도 보존한다. 새 `app/navigation`은 변경하지 않는다. 다만 그 이름 좌표는 이 대화의 사용자 정의와 다르다: main의 `s1` 목표는[5.25,2.5,0], `tool3`는[-2.3,9.85,π]이고, 이번 선택 대상은 실제 `/World/Shelves/N0/Slot_4`와 `/World/Tools/LST10/LP0`다. 이름만으로 두 실행기의 명령을 연결하면 다른 시설로 갈 수 있다.

현재 시험은 별도 ROS_DOMAIN_ID=196의 기존 `/amr_01` 시험 프로필이며 새 `app/navigation/run_sim.sh`를 함께 실행하지 않았다. 새 main 코드를 덮어쓰거나 두 실행기/속도 발행자를 합치지 않는다. 통합 전 **명칭↔실제 USD 포트, namespace/TF, 지도 좌표, 단일 명령 소유자**를 합의해야 한다.

## 재실행과 기록

```bash
python3 -B src/navigation/tests/run_navigation_trial.py \
  --trial-profile src/navigation/tests/config/empty_robot_ports.json \
  --gui --contacts --domain-id 196 --output /tmp/fab-front-empty-run1
python3 -B src/navigation/tests/verify_empty_trial.py /tmp/fab-front-empty-run1
```

출력은 매번 새 폴더를 쓴다. 원시 실패·이전 대각 후보·계산 입력·실제 주행 로그는 `Cobot3/foup_digital_twin/reports/tool3_s1_20261213/`에 보존한다. 과거 tool3↔tool5 기록을 s1 성공으로 바꾸지 않는다.

**Git:** PR#16은 닫힌 상태를 유지한다. 최신 main 동기화와 로컬 검증 후 결과를 사용자에게 보여 준다. Push·새 PR 생성은 사용자 확인 후에만 한다.


## src/navigation 이전 후 실제 팹 재시험

`relocated_front_round1_headless` / ROS domain198: **COMPLETE**, tool3→s1→tool3 **도킹3회**·정차 유지·저속 이탈 검증 통과. 정차 유지 최대 위치 오차 **14.62mm**, 물리 궤적 27.431m. 바닥 이외 접촉/Isaac Error/지도 exact polygon 겹침0건. 별도 DDS 관측자가 simulator_ground_truth 상태와 **COMPLETE** 이벤트를 수신했다.

이전 커밋은 구조만 이동했고, 이후240초 관측 제한을 시험 watchdog과 맞춘 수정을 별도 커밋했다. 안전/제한기12검사 통과. 이 결과는 제작 후보 빈 로봇+기존 접촉 후보+GT+모의 팔/관제 조건이다. 실제 센서 위치 추정·FOUP 파지/적재·실물 검증은 아니다.

[새 경로 검증](evidence/tool3_s1_20261213/relocated_verification.json) · [지도 검사](evidence/tool3_s1_20261213/relocated_footprint.json) · [완료 사건 수신](evidence/tool3_s1_20261213/relocated_telemetry.json). 원시 중단/실패/이전 전 기록은 보존한다.
