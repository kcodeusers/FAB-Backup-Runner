# FABMOVER 메카넘 로봇 에셋

이 폴더에는 로봇 USD, 충돌·질량·구동 설정과 바퀴 및 작업 고정 런타임이 있다. Nav2 주행, 도킹, 위치·진행 상태 전달은 [src/navigation](../../src/navigation/README.md)에서 다룬다.

## dual 팹 시험에서 로드하는 파일

Isaac Sim에서 [fab_practice_fabmover_dual.usda](../fab_scene/fab_practice_fabmover_dual.usda)를 열면 [dual 팹 본체](../fab_scene/fab_practice_sector_dual.usd)와 [robot.usda](robot.usda)가 함께 로드된다. 로봇 강체는 팹 씬의 `/World/FABMOVER_01/links/base_link`이며, 바닥 기준은 `/World/Floor/Slab`의 윗면 약 `Z=0 m`다.

| 항목 | 이번 시험 설정 |
|---|---|
| 롤러 접촉 | [roller_contact_dual_trial.usda](layers/roller_contact_dual_trial.usda). CAD에서 맞춘 구형 충돌체 31개를 롤러마다 사용한다. 전체 992개이며 기존 롤러 hull 32개는 이 레이어에서 비활성화된다. |
| 휠 게인·토크 | 주행 `Kp=0, Kd=500`, 작업 제동 `Kp=250, Kd=10`, 해제 후 주행 게인 복귀. `Kd`의 런타임 단위는 Nm·s/rad, 토크 상한은 바퀴당 22.9 Nm다. |
| 명령 | +X 전방, +Y 좌측, +Z 상방. 횡이동·회전 없는 전진 상한 1.5 m/s, 나머지 방향의 병진 합성 상한 1.0 m/s, 차체 회전 상한 0.35 rad/s, 바퀴별 회전 상한 20 rad/s. 운반 시험의 속도는 주행 프로필에서 지정한다. |
| 정차·작업 기준 | 240 Hz, 0.25초 누적 이동·회전 관측. 차체 0.005 m/s 및 0.005 rad/s 이하, 팔 최대 축속도 0.01 rad/s 이하. [로봇 설정](config/robot.json)과 [구동 계약](config/drive_contract.json)을 런타임이 읽는다. |
| 팔 장착 기준 | 차체 root에서 팔 기준까지 `xyz=[-0.47, 0, 0.435] m`, `wxyz=[0,0,0,1]`. 포트별 작업 자세는 주행·도킹 프로필에서 지정한다. |

기존 롤러 피팅이나 모터 설정을 실행 명령에서 한 번 더 덮어쓰면 위 값과 다른 조건으로 실행된다. 이번 구성의 실행 순서는 [주행 README](../../src/navigation/README.md)를 따른다.

## 바퀴 속도 제한과 방향 전환

[로봇 설정](config/robot.json)의 `forward_only_speed_m_s`는 1.5 m/s, `translation_speed_m_s`는 1.0 m/s다. 전진 가속은 횡이동과 회전이 없는 상태에서만 1.5 m/s까지 허용한다. 고속 전진 중 횡이동 또는 회전을 요청하면 기존 제한으로 감속한 뒤 새 방향 명령을 적용한다. 바퀴별 20 rad/s, 차체 회전 0.35 rad/s, 가감속·jerk와 작업 제동 설정은 유지한다.

이 값은 명령 상한이다. [일반 주행·저속 운반 프로필 안내](../../src/navigation/README.md)에서 구간별 제한과 프로필 확인 명령을 볼 수 있다. 명령 전환은 소프트웨어로 확인했으며 실제 팹의 고속 주행·제동 성능은 미검증이다.

## 설정을 읽는 순서

1. 씬이 `robot.usda`를 참조한다. 상위 `roller_contact_dual_trial.usda` 레이어는 기존 시각 메시와 자유 회전 조인트를 사용하면서 접촉 충돌체를 바꾼다. USD의 휠 기본 각감쇠는 8.7266464 Nm·s/deg이고 최대 토크는 22.9 Nm다.
2. [런타임](runtime/core.py)은 ROS의 차체 병진·회전 명령을 네 바퀴 FL·FR·RL·RR 명령으로 변환한다. 병진은 축별로 자르기 전에 합성 속도를 제한한다. 주행·작업 제동·해제 시의 게인은 [robot.json](config/robot.json)에서 읽는다.
3. [주행 설정](../../src/navigation/tests/config/dual_tool3_s1_one_foup.json)은 일반·회피 0.20 m/s, 장애물 근처·회전 중 병진 0.10 m/s, 도킹 0.04 m/s로 에셋 상한을 더 낮춘다. 전체 준비·실행 방법은 [주행 README](../../src/navigation/README.md)에 있다.

## 작업 고정과 검증 범위

`ideal_station_fixture`는 지정한 차체 root 자세를 시뮬레이션에서 유지한다. `begin_work_cycle`로 작업을 시작하고, 기존 팔 실행기가 각 단계를 `execute_arm_step`으로 호출한다. 수납과 지지 확인 뒤 `complete_work_cycle`과 주행 허가로 복귀한다. 세부 호출 순서와 물리·센서 갱신 경계는 [v5 통합 기록](../../src/navigation/docs/mecanum_work_cycle_v5_20261214.md)에 있다.

정차 창은 차체 위치·방향과 팔 관절 위치의 누적 변화를 사용한다. 순간 속도가 잠시 0이거나 원위치로 돌아온 왕복 움직임을 정차로 오인하지 않도록, 샘플 창이 유효할 때만 판정한다. 물리 갱신 후 작업 기준으로 차체를 고정하고 FOUP를 동기화한 뒤 센서·TF·렌더를 갱신한다. 작업 중 차체 고정은 시뮬레이션 기능이다.

| 확인한 조건 | 에셋 담당 측정 |
|---|---|
| dual 씬 시작점, 빈 로봇 | 작업 고정과 제동 해제 후 0.04 m/s 횡명령을 1.25초 적용해 차체 31.38 mm 이동 |
| dual 씬 시작점, S4의 동적 FOUP 5 kg | 동일 명령에서 차체 31.34 mm, FOUP 29.97 mm 이동. 지지 확인 전에는 해제 차단 |
| 네 바퀴에서 읽은 게인 | 주행 `0/500` → 작업 제동 `250/10` → 이탈 `0/500`, 토크 상한 22.9 Nm 유지 |

이 결과의 작업 종료와 지지 신호는 모의 입력이다. 동적 5 kg은 에셋 담당 시험 하중이고 팀 씬의 FOUP 기본 질량은 3.6 kg이다. 실제 tool3 → s1 전 과정, 단차, 다중 로봇 성능, 실물 제원은 이번 PR에서 검증하지 않았다.

## 차체 카메라 구성

차체의 기존 전방·후방 중앙 D455를 각각 한 대씩 사용한다. [센서 USD 레이어](layers/sensor_runtime.usda)가 원래 중앙 마운트를 활성화하고 네 모서리 대체 카메라를 비활성화한다. 센서별 RGB·깊이·광학 좌표는 [센서 설정](config/sensors.json)에, 발행 토픽은 [ROS 2 계약](config/ros2_contract.json)에 있다.

| 센서 | 장착 위치 | 로봇 namespace 아래 토픽 접두사 |
|---|---|---|
| `camera_front` | 차체 전방 중앙 | `camera_front/color/`, `camera_front/depth/` |
| `camera_rear` | 차체 후방 중앙 | `camera_rear/color/`, `camera_rear/depth/` |

각 스트림은 기존 `image_raw`와 `camera_info` 이름을 사용한다. Nav2의 전·후 LiDAR 장애물 입력과 그리퍼의 Gemini2 구성은 유지한다. 네 모서리 깊이 토픽을 구독하는 별도 실행기는 이 두 중앙 카메라 토픽과 이름이 다르다.

로봇 USD와 기본·dual 팹 장면의 정적 검사에서 활성 차체 카메라 두 대, RGB·깊이 경로와 광학 좌표를 확인했다. Isaac Sim PLAY와 실제 영상 발행은 미검증이다.

<details>
<summary>이전 차동구동 에셋 기록 — 현재 메카넘 실행 기준과 구분</summary>

# FABMOVER 로봇 에셋

이 경로는 로봇 USD·레이어·메시·센서 에셋·로봇 기술 설정과 에셋 제작/검사 도구를 보관한다. AMR 실행 로직은 [src/navigation](../../src/navigation/README.md)으로 이전했다. 이곳에는 바퀴 명령·Nav2 실행기·Bridge·속도 제한기의 복사본이나 실행 wrapper를 두지 않는다.

- 팹 테스트 환경: `../fab_scene/fab_practice_sector.usd`
- 팹+로봇 참조 장면: `../fab_scene/fab_practice_fabmover.usda`
- 이동/도킹 실행·검증: [src/navigation 실행 안내](../../src/navigation/README.md)
- 정면 도킹 상태/한계: [검증 기록](../../src/navigation/docs/docking_workspace_20261213.md)
- 과거 README: [이전 이력](../../src/navigation/docs/history/asset_README_before_navigation_relocation_20261213.md). 그 안의 옛 실행 경로는 당시 기록이다.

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


## 설정과 실행 경로

`config/robot.json`, `config/joints.json`, `config/sensors.json`은 에셋의 구조·설정 원본으로 유지한다. 실제 주행 시험의 명령 제한/동작 설정은 `src/navigation/tests/config/empty_robot_ports.json`과 해당 실행기가 읽는다. 설정 파일 존재 자체가 주행·센서·파지 실행 검증은 아니다.

`scripts/`에는 USD 제작·의존 에셋 준비·정지 상태 검사/미리보기 도구만 남긴다. PLAY 초기 상태 진단도 `src/navigation/scripts/inspect_play_startup.py`로 옮겼다. 로봇 파일과 FAB/지도는 경로 이전에서 변경하지 않았다.

</details>

![실제 Isaac 실행 화면 — 빨간 손가락 적용](evidence/mecanum_20261214/actual_isaac_red_runtime.png)
