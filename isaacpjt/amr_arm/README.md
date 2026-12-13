# FABMOVER 참고 로봇 에셋

## 2026-12-13 사용자 명칭 정정: tool3↔s1

현재 작업점 설정은 **tool3 `/World/Tools/LST10/LP0` ↔ s1 `/World/Shelves/N0/Slot_4`**이다. 오른쪽 상단 `/World/Stocker`는 사용자 명칭상 공정 장비 **tool5**이고 실제 스토커 s1~s8은 `/World/Shelves` 아래다. 과거 IO1 왕복은 tool3↔tool5 시험으로 정정하며 원시 로그/수치는 보존한다.

[전체 USD·포트 대응과 최신 재시험](docs/station_mapping_tool3_s1_20261213.md)을 먼저 확인한다. **정면 방향(tool3 0°·s1 −90°)을 유지하며 대각 후보는 폐기했다.** [현재 정면 후보·검증 한계](docs/docking_workspace_20261213.md)를 함께 확인한다. 새 main의 `app/navigation` 이름 좌표와 다르므로 두 실행 구성을 동시에 사용하지 않는다. 아래 이전 시험 기록은 당시 조건의 이력이다.

## 2026-12-13 이전 tool3↔tool5 시험 기록(대상 명칭 정정)

**당시 실행 결과(대상 정정):** 실제 `fab_practice_sector.usd`에서 빈 로봇의 tool3 LP0→tool5 IO1→tool3 복귀를 같은 시험 프로필로 두 회차 완료했다. 총6회 도킹·정차 유지 통과. 아래의 정적 점검/12월12일 실패 기록은 원래 시점의 이력으로 보존한다.

[실행 설정·결과·한계·증거](docs/empty_robot_stability_20261213.md)를 먼저 확인한다. 기존 접촉 후보 `cylinder_mesh_d500`와 정답 좌표 기반 위치 추적을 사용한 빈 로봇 시험이다. 실제 팔/FOUP 작업, 관제, AMCL·실물 동역학은 검증 범위가 아니다.

저장소 루트에서 새 출력 경로로 실행한다:

```bash
python3 -B isaacpjt/amr_arm/tests/run_navigation_trial.py \
  --trial-profile isaacpjt/amr_arm/tests/config/empty_robot_ports.json \
  --gui --contacts --domain-id 186 --output /tmp/fab-empty-ports-run1
python3 -B isaacpjt/amr_arm/tests/verify_empty_trial.py /tmp/fab-empty-ports-run1
```

기본 프로필만 선택하는 과거 명령은 12월12일 실패 조건 재현용이다. 두 작업점 시험에는 위 `--trial-profile`을 명시한다. 실제 팔 연동 전에 작업점/팔 작업 가능 범위·운반 자세·허용 오차 합의가 필요하다.


**현재 로봇에는 FOUP가 들어 있지 않습니다.** POD에 놓여 있던 테스트용 FOUP 4개를 제거했습니다. 실제 작업에는 팹 환경에 이미 있는 FOUP를 사용합니다. 빈 POD의 2단·4개 적재 공간은 그대로입니다.

## 무엇을 열면 되나요?

Isaac Sim의 `File > Open`에서 이 폴더의 **`scene.usda`**를 열면 로봇과 바닥을 함께 볼 수 있습니다. 로봇만 참조할 때는 **`robot.usd`**를 사용하세요. `source_asset`이나 예전 후보 레이어를 직접 열면 현재 수정 사항이 빠질 수 있습니다.

- 독립 장면의 로봇 경로: `/World/fabmover_01`
- 로봇 기본 경로: `/FABMOVER`
- 단위/좌표: m·kg·s, Z 위쪽, X 전방, Y 왼쪽
- 현재는 정지 화면으로 확인하는 단계입니다. 주행·파지·진동 검증은 아직 재개하지 않았습니다.

## 현재 구성과 이번 변경

| 부분 | 현재 상태 |
|---|---|
| AMR | FABMOVER 참고 차체, 1,150 × 695 × 435 mm. 제조사 원본 차체 CAD 복제본은 아닙니다. |
| 팔 | UR16e. 기존 관절 연결·높이 유지, 받침 X−0.47 m로 이동 |
| 그리퍼 | 2FGP20 기반 프로젝트 수정 모델. 헤드 길이245 mm, 손가락 폭80 mm |
| 손가락 정렬 | 쌍을22.65 mm 이동해 현재 개방량244.2 mm에서 헤드 중앙과 일치. 장착 뿌리는 양끝10.6 mm씩 남습니다. |
| 파지 관찰 카메라 | Gemini 2를 헤드 긴 측면에 반듯하게 장착. 브래킷·광학 TF 함께 갱신 |
| POD | **빈 2단 × 2열, 최대4개 공간. 트레이 포함 폭740 mm(차체보다 양쪽22.5 mm 돌출)** |
| 적재 위치 | Y±200 mm. 상·하단 모두X360 mm. 하단Z435, 상단Z825 mm 유지 |
| 테스트 FOUP | **0개. 시각 형상뿐 아니라 강체·충돌체와 운반 고정 조인트4개도 제거** |
| 주행 카메라 | 전방2개·후방2개 D455 기능 대체 모델 |
| LiDAR | 대각2개, 스캔 높이170 mm. 기존 native RTX 센서 유지 |

팹의 `fab_practice_fabmover.usda` 하위 장면에 있는 수정 FOUP를 기준으로 간격을 정했습니다. 그 형상의 손잡이 포함 폭332.5 mm와 이번 요청의 중심 간격400 mm를 적용하면 적재 시 손잡이 사이67.5 mm가 남습니다. 적재품 참고 외곽732.5 mm, 트레이 외곽740 mm를 구분합니다. **이 수치는 배치 기준이며, 현재 로봇에 FOUP를 미리 생성하거나 팹 FOUP를 자동 연결하지 않습니다.** 팹 장면 파일은 변경하지 않았습니다.

![현재 빈 POD 로봇: 실제 USD 메시 CPU 투영, Isaac 화면 아님](evidence/robot_lower_rack_layout_20261212.png)

## 아랫단 접근을 위한 이번 수정

사용자 제공 [수정 요청](design_inputs/FABMOVER_랙아랫단_수정요청_20261212.md)의 항목만 반영했습니다. `layers/lower_rack_layout_20261212.usda`가 최상위 레이어입니다.

- 랙 프레임·기둥·가로대는+X100 mm, 하단 트레이는X260→360 mm, 상단은X250→360 mm로 이동했습니다. 트레이 폭/깊이·높이와 카메라 옆면 장착은 그대로입니다.
- 팔 조립체·받침판·받침 충돌체를X−370→−470 mm로 이동하고, 팔 바닥 고정 조인트의 결합점도 함께 갱신했습니다. 다른 팔 관절/TCP/손가락/카메라의 로컬 장착 설정은 바꾸지 않았습니다.
- 슬롯 Y는±171.25→±200 mm입니다. 빈4슬롯은 유지하며 테스트 FOUP는 다시 추가하지 않았습니다.
- 문서에 명시된 그리퍼 `housing`·`cover` 충돌체만+Y22.65 mm 보정했습니다. 손가락 충돌체 이동은 유지하며, 몸체 충돌체의 toolY 범위가 시각 메시와 같은−105…+140 mm인지 검사했습니다. 기존 convex 근사형상을 정밀 CAD로 바꾼 것은 아닙니다.

뒤 기둥/가로대의 X끝은547.5 mm로 상판 끝555 mm보다7.5 mm 안쪽입니다. 팔 받침판 뒤끝은−570 mm로 차체 뒤끝−575 mm 안쪽5 mm이지만, 상판 뒤끝−555 mm보다15 mm 돌출됩니다. 이 부분의 실제 지지/체결 강도를 검증한 것은 아닙니다. 케이블 경로·서비스 루프 형상은 없어100 mm 받침 이동에 필요한 배선 여유는 미확정입니다.

트레이 외곽폭740 mm와 적재 FOUP 참고폭732.5 mm 때문에 주행 폭을 기존695 mm로 잡으면 안 됩니다. 공유 Nav2/팹 설정은 변경하지 않았으며 주행 담당자에게 새 외곽을 전달합니다. 실제 운반 자세의 팔·카메라 돌출도 별도로 반영해야 합니다.

질량 합은 유지하고 이동한 랙/받침판의 기존 균일Al 가정을 따라 base CG/관성만 계산 갱신했습니다. 팔이 이동하면서 전체 가정CG도 변합니다. 수치는 `evidence/lower_rack_layout_20261212.json`에 있으며 실측 무게중심·정지 안정성 검증이 아닙니다. 첨부 문서의 FOUP5 kg·여유10 mm·시간/토크 결과는 사용자 측 계획 결과로 구분하고, 이번에 다시 검증하거나 실제 FOUP 질량/접촉 설정을5 kg/10 mm로 바꾸지 않았습니다.

## 어디까지 확인했나요?

- 최신 빈 POD: USD 참조·단위·관절 연결·질량 설정, 테스트 FOUP/고정 조인트가 활성 구성에서 빠졌는지 확인했습니다. 빈 랙·팔·카메라의 현재 표시 자세에서 정적 메시 겹침도 검사했습니다.
- FOUP 제거 전: 실제 Isaac Sim에서 0초·정지 상태로 열어 손가락 정렬, 카메라 방향, POD 폭을 확인했습니다. [전체 화면](evidence/actual_isaac_centered_rack_20261212.png)과 [그리퍼 확대](evidence/actual_isaac_centered_tool_20261212.png)는 **테스트 FOUP 제거 및 이번 랙/팔 받침 이동 전 화면**입니다.
- 실제 주행, 파지·인출 경로, 전체 스트로크, 동역학, 진동·웨이퍼 보호, RGB/깊이·LiDAR 출력 및 ROS 송수신은 미검증입니다. Isaac 시작 시 ROS2 Bridge 오류도 남아 있습니다.
- 현재 활성 설정: 강체17개, 조인트16개, 충돌체83개, 로봇 내 Camera12개, OmniLidar2개. 전체 빈 로봇 질량 약262.44 kg는 **미실측 계산 예산**입니다.

고정 jaw와 이동 jaw를 유지했으므로 개폐 중 파지 중심은 바뀝니다. 팔 담당자는 최신 TCP/광학 TF를 사용해야 합니다. 짧게 만든 헤드의 내부 레일·모터와 전체260 mm 스트로크가 실물에서 성립하는지는 확인하지 않았습니다. Gemini 2를 반듯하게 옮긴 뒤의 최소 관측 거리·시야·가림도 재검토 대상입니다.

## 속도는 어떻게 설정돼 있나요?

| 명령 제한 | 설정값 | 근거 |
|---|---:|---|
| 최대 직진·후진 | ±1.5 m/s | 제공 KMR iisy-2 설명서 |
| 최대 회전 | ±40°/s | 제공 설명서 |
| 정상 선형 가속·감속 | ±0.3 m/s² | 가속은 설명서, 같은 감속값은 프로젝트 가정 |
| 선형 jerk | ±0.3 m/s³ | 프로젝트 가정 |
| 각가속·감속 / 각 jerk | ±0.2 rad/s² / ±0.4 rad/s³ | 프로젝트 가정 |

설정은 `config/robot.json`에 있습니다. 명령 필터는 `scripts/run_asset.py`의 경로를 통해 적용되며 다른 제어기가 USD 관절을 직접 움직이면 자동 적용되지 않습니다. 통신 이상/잘못된 입력의 즉시0 요청은 완충 필터를 우회합니다. 이 설정으로 실제 충격 감소나 웨이퍼 보호가 검증된 것은 아닙니다. 닫힌 미병합 PR #12의 속도 제한 변경을 이번 PR에 함께 포함합니다.

## 팀원이 참고할 파일

| 목적 | 파일 |
|---|---|
| AMR 경로·도킹·위치 추적 | [handoff_navigation.md](handoff_navigation.md) |
| 팔 장착·TCP·파지 조건 | [handoff_manipulation.md](handoff_manipulation.md) |
| 슬롯·물성·속도 | [config/robot.json](config/robot.json) |
| 센서 경로·TF | [config/sensors.json](config/sensors.json) |
| ROS 토픽 계약 | [config/ros2_contract.json](config/ros2_contract.json) |
| 최신 파일 검사 | [evidence/file_checks.json](evidence/file_checks.json) |
| 테스트 FOUP 제거 기록 | [evidence/empty_pod_20261212.json](evidence/empty_pod_20261212.json) |
| 형상 변경 및 출처/가정 | [evidence/centering_rack_20261212.json](evidence/centering_rack_20261212.json) |
| 이전 상세 검토 이력 | [docs/REVIEW_BEFORE_TEST_FOUP_REMOVAL_20261212.md](docs/REVIEW_BEFORE_TEST_FOUP_REMOVAL_20261212.md) |

팔 담당자는 팹 FOUP의 작업 시 연결·해제 정책을 별도로 구현해야 합니다. 로봇 안에 테스트 FOUP나 가상 운반 고정을 다시 추가할 필요는 없습니다. 사용자의 담당 범위는 AMR 경로·도킹·위치 추적을 유지합니다.

## 확인 명령과 파일 보존

```bash
# usd-core/numpy/scipy/trimesh/python-fcl 환경: 파일·정적 형상 검사
python3 scripts/check_asset.py
# 로봇·Isaac 없이 명령 필터 수치 검사만 수행
PYTHONDONTWRITEBYTECODE=1 python3 scripts/test_motion_limiter.py
# 설치된 Isaac Sim에서 재생하지 않고 정지 화면 열기
/path/to/isaacsim/isaac-sim.sh --exec /absolute/path/to/amr_arm/scripts/open_paused_stage.py
```

`robot.usda`의 레이어 순서는 `lower_rack_layout → empty_pod → centering_rack → approved_revision → manual_sensor_mounts → current_design → arm_collision → baseline`입니다. 테스트 FOUP 원본은 이전 레이어에 보존하고 최상위에서 비활성화해 활성 물리/렌더 구성에서 제외했습니다. 새 레이어를 빼면 과거 테스트 물체가 다시 나타날 수 있습니다.

원본 CAD·메시·출처·해시·라이선스는 보존했습니다. 다른 기능 폴더, 팹 FOUP, OHT 정상/AMR 보조 공급 흐름과 공유 Nav2 설정은 변경하지 않았습니다. **이 변경은 PR 검토용이며 main에 직접 병합하지 않습니다.**

## 2026-12-12 PLAY 초기화·접촉 수정

[수정·재시험 결과](docs/drive_startup_fix_20261212.md): 팔 초기 급변과 바퀴 접촉을 수정했습니다. 저속 회전과 Nav2 접근은 아직 미완료입니다.

## 2026-12-12 팹 재시험 (부분 개선)

[재시험 결과·남은 문제](docs/fab_retest_20261212.md). **두 작업점 연속 완료는 미확인**이며, 접촉 후보는 선택형 시험으로만 유지한다.

실제 수정본을 확인하려면 이 브랜치의 `../fab_scene/fab_practice_fabmover.usda`를 연다. CLI 재현은 저장소 루트에서 다음과 같다. 현재 로컬 설치 경로 `/home/rokey/isaacsim`과 `/opt/ros/jazzy`가 필요하다.

```bash
python3 -B isaacpjt/amr_arm/tests/run_navigation_trial.py --gui --domain-id 171 --output /tmp/fab_baseline_trial
```

출력 폴더는 매번 새 경로를 사용한다. 원본 Nav2·실행기는 `tests/nav_profile/`의 재현 스냅샷으로 보존하며, TF 준비를 확인한 뒤 하나의 실행기만 시작한다.

접촉 후보 비교는 `--physics-candidate cylinder_mesh_d500`을 추가한다. `--low-speed-minimum`은 속도 상한 0.1과 두 전진 작업점으로 한정한 **실패한 비교 조건**이므로 운영 설정으로 사용하지 않는다. 센서 AMCL·실제 팔 작업·전체 운반 성공을 주장하지 않는다.
