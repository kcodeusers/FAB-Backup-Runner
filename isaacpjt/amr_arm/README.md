# FABMOVER 참고 메카넘 로봇 — v5 로컬 후보

차체·UR16e·2FGP20빨간80mm손가락·빈2단4슬롯·기존센서/TCP/원본형상은유지한다. 주행중에는수동현가를허용하고,작업중에는기존팀station의명시적기준pose를유지한다.

## 작업 모드

현재좌표전용모드는 `ideal_station_fixture`다. root pose/velocity를시뮬레이션에서유지하며,실물지지기구·레벨링·진동성능모델이아니다. 물리클램프가open인것을closed로표시하지않는다. `physical_clamps`모드의기존닫힘/접지/timeout기준은유지한다.

v4의LOCKING은ideal root고정과물리현가클램프허가를혼합해요구한문제였다. 실제관측에서현가속도5mm/s초과가닫힘을차단했다. v5는사용목적과허가근거를분리했다.

## 전 단계 연결

명시적station reference입력→work요청/fixture정렬·정착확인→begin_work_cycle(now)→모든팔단계execute_arm_step(phase,callback,now)→수납·하중지지확인후complete_work_cycle(now)→travel요청순서다. 작업주기중에는중간idle/계획대기/30초타이머로고정을해제할수없다. 오류시고정유지·허가차단·FAULT다.

postphysics뒤그리고sensor/TF/render앞에enforce_work_pose()를호출한다. 기존팔의hold_base/capturedpose쓰기와중복시키지않는다. [담당자프롬프트](docs/navigation_handoff_20261214/주행도킹_Codex_전달프롬프트.md)의호출순서를따른다.

## 확인 범위

43개소프트웨어검사통과. 실제Isaac에서FOUP1/4개(5kg/개가정)의각11단계33대표자세에대해고정후XYZ최대약0.000060mm/회전0deg,중간출발차단·명시완료후해제를확인했다. solver직후보정전순간변위는남으므로solver내부변위0을주장하지않는다.

실제FOUP파지/attach/detach·운반성공·전체시간경로·모든장비/slot·팀stationZ·물리안정성/진동/4대성능은검증하지않았다. 기존주행/팔실행기에v5연결이아직필요하다. 로봇은51강체/50관절/47DOF이며원본CAD/메시/라이선스/manifest를보존했다.

이번후속수정은로컬미커밋이고원격7016885에없다. 별도push/PR을하지않는다. 주행담당자가전체변경을사용자에게먼저보여준뒤확인받아에셋+주행PR하나로제출한다.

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
