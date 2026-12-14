# 메카넘 v5 — 에셋·주행·작업 사이클 로컬 통합 검토

최신 main **8a80a1c9c4bd933df9a51658dd4fa86eda48e92e**(PR34)을 fetch 후 현재 작업 브랜치에 fast-forward했다. 기존 v4·주행 미커밋 변경은 백업하고 보존했다. 이 문서는 [v4 기록](mecanum_work_pose_v4_20261214.md)의 작업 허가·hook 상태를 대체한다.

작업트리: `/home/rokey/.codex/worktrees/amr-mecanum-local/FAB-Backup-Runner` · 브랜치 `fix/mecanum-navigation`.

**단일 PR용 변경 묶음**이다. 사전 검토 단계에서는 commit/push/PR 없이 결과를 제시했고, 이후 사용자에게 단일 PR 제출 승인을 받았다(2026-12-14). 제출 시 최신 main을 다시 확인하고 팀의 commit→rebase→검사→push 규칙을 따른다. 닫힌 PR33은 재개하지 않으며 merge·브랜치 삭제는 하지 않는다.

## 에셋19파일과 기존 변경 보존

제공 `check_asset_patch.py --variant combined`는 현재 v4가 이미 있어 수동 통합 대상으로 판정했다. v4 사본과 현재 에셋이 일치하는지 먼저 검사하고, v4→v5 행 차분만 생성·적용했다. combined/incremental 원본 패치를 연달아 적용하지 않았고 파일 사본으로 덮어쓰지 않았다.

v5 대상 **19파일 모두 최종 snapshot SHA와 일치**한다. v4에서 실제 달라진 파일은14개이며 나머지도 최종 묶음에 포함된다.

```text
isaacpjt/amr_arm/
├── README.md
├── config/{robot,drive_contract}.json
├── runtime/{core,drive_config,isaac_force_adapter,mecanum_contract,ros_io,run,work_modes,work_pose}.py
├── runtime/tests/{test_drive_contract,test_work_pose,test_work_cycle}.py
└── docs/navigation_handoff_20261214/
    ├── README.md / file_check.json / software_check.json
    └── 메카넘_전체변경_정리.md / 주행도킹_Codex_전달프롬프트.md
```

PR34 장면·지도·이름 좌표 **5파일은 main과 바이트 동일**하다. USD/CAD/메시·장비 배치·센서 장착·팔 계획·TCP·라이선스는 변경하지 않았다. `src/manipulation`과 `src/vision` 구현도 보존했다.

## 이번 주행·hook 연결

| 파일 | 실제 변경과 영향 |
|---|---|
| `scripts/mecanum_runtime_adapter.py` | v5 begin/execute/complete 전달·상태 갱신. travel 요청 False를 출발 허가로 취급하지 않고 실제 work 모드를 유지 |
| `scripts/drive_contract.py` | 기존 메카넘 config·상한·후보 검증 유지. v5 API 누락 preflight, 합의된 주행 팔 자세 입력 검증 |
| `scripts/navigation_bridge.py` | 기존 x/y/yaw·허가·reference 입력 유지. 명시적 `agreed_travel_posture`를 기존 자세 합의 입력으로 연결 |
| `scripts/scene_contract.py` (추가) | wrapper/환경/지도/goal 파일·root/floor prim을 명시적으로 짝지음. 일반 지도 목표를 팔 도킹 기준으로 바꾸지 않음 |
| `tests/navigation_base.py` | I/O 준비를 매 프레임 수행. wheel→guarded arm→postphysics hold→FOUP 동기화→render/관측/TF/센서 순서. 실제 scene/장착 변환 기록 |
| `tests/run_navigation_trial.py`, `scripts/stations.py` | 선택 scene/map을 실행·dry-run에 전달, runtime 고정 사본 사용 유지 |
| `tests/config/mecanum_dual_startup.json` (추가) | dual 시작 관측 전용. 작업 port/reference가 없으며 일반 주행 시험으로 실행하면 차단 |
| `tests/config/mecanum_local_ports.json` | 기존 단일 장면을 명시해 dual로 조용히 바뀌지 않도록 함 |
| `isaacpjt/scenarios/integration_1st/isaac/integrated_main.py` | 기존 팔 계산은 재사용. I/O·실제 step·postphysics 동기화 분리, 모든 관절/attach 갱신 guard, 명시 수납 완료 처리 |
| `isaacpjt/scenarios/integration_1st/integration/executor_load.py` | Action 성공만으로 수납/적재 유효성을 true로 처리하지 않음. 최신 runtime의 cycle_complete 확인 후 기존 출발 대기로 전환 |
| `isaacpjt/scenarios/integration_1st/tools/run_integrated_trial.py` | 같은 checkout과 재배치된 팀 모듈/계획 경로를 사용. 현재 메카넘 base·선택 map·runtime snapshot 연결. prepare-only와 누락 기준 차단 |
| `tests/test_work_cycle_hook.py` (추가) | 실제 hook 클래스/완료 경계/런처를 SDK 대역으로 검사. 카메라·실제 팔 초기화 없음 |

이전 누락 키·4륜 운동학·`linear.y`·DWB 횡이동/deadband·측면/대각선 제동·속도 중재·도킹 수정은 유지했다. `src/dispatch/fbr_nav/robot_model.py`의 이전 변경은 config 파라미터 읽기 부분뿐이고 배차 정책은 변경하지 않았다. 별도 주행·운반 실행기를 만들지 않았다.

## LOCKING과 두 지원 모드

현재 `ideal_station_fixture`에서는 explicit root reference·readback·정착 확인으로 `READY_WORK_FIXTURE`를 판정한다. 클램프는 open 그대로 보고하며 가짜 닫힘 신호를 만들지 않는다. `physical_clamps`는 기존 접지·닫힘·유지력·timeout 기준을 유지한다.

이상적 좌표 고정 중 실제 현가 속도로 물리 클램프 닫힘까지 요구하던 혼합 조건을 분리한 것이다. 물리 클램프 동특성·실물 안정성을 해결한 결과가 아니다. 실제 root pose를 의도적으로 복원하므로 작업 fixture 결과는 하중·진동·웨이퍼 보호·도킹 정밀도 증거로 사용하지 않는다.

v5의 정렬 진입 범위 xy25mm/z5mm/tilt≈0.774°/yaw0.04rad와 최종 readback1e-6m/rad는 구분한다. 이전0.05°를 몰래 완화한 주행 튜닝이 아니라 제공 v5의 명시적 **초기 정렬 진입** 설정을 채택한 것이다. 실제 공정/하드웨어 허용치 확정은 아니다. suspension을0스트로크나 kinematic으로 바꾸지 않았다.

## 모든 팔 단계의 guard와 완료

```text
prepare_frame: I/O·명령 큐·heartbeat (허가가 없어도 수행, 관절 쓰기 없음)
 → Runtime.step + 메인 wheel action 1회
 → 작업 허가 및 주행 팔 자세 합의 확인
 → 첫 명령 전 begin_work_cycle
 → execute_arm_step(command:op, 기존 start)
 → execute_arm_step(op:현재 stage, 기존 step)
 → 팔 step 내부의 apply/play/attach/detach도 같은 guard 아래 실행
 → postphysics fixture 복원 → carry_rack/attached FOUP 동기화
```

- 관찰·계획·비전 대기·plan_move/wait_move/move/hold_move·wait_plan·play의 다가가기/넣기/잡기/들기/빼기/이송/선반 넣기/내리기/놓기/손빼기·settle·survey/slotcheck·수납·향후 새 stage도 동적 stage 이름으로 공통 guard를 통과한다.
- `apply`, `start`, `step`, `play`, `kinematic`, `on_attach`의 직접 무허가 호출은 차단한다. `apply`는 팔6관절+그리퍼 인덱스만 쓰며 바퀴는 건드리지 않는다.
- 메카넘의 옛 `brake/hold_base`는 즉시 반환한다. captured brake_pose와 idle30초 해제는 옛 2륜 호출에만 남고 v5의 `__call__`은 직접 실행을 거부한다.
- 중간 job 종료/계획 대기/idle은 cycle을 끝내지 않는다. travel 요청은 incomplete cycle 동안 False이며 fixture를 유지한다.
- 성공한 stow callback도 바로 완료 응답을 보내지 않는다. 큐·job 종료, 실측 팔 수납/정지, attached 없음, **신선한 외부 payload_supported=True**를 확인한 뒤 `complete_work_cycle`을 호출하고 응답한다. runtime도 같은 프레임과 수납/지지를 재검사한다.
- 외부 LoadExecutor는 실패/수납 실패를 출발 허가로 바꾸지 않는다. 최신 작업 허가와 `work_cycle_active=False`, `work_phase=cycle_complete`까지 확인한다. 팔 없는 명시적 op=none과 실제 팔 작업 완료는 구분한다.
- callback/readback 오류는 FAULT·허가 차단·fixture 유지 후 기존 main에서 중단한다. 오류를 숨기고 이전 action을 반복하지 않는다.

이 연결은 팔 계획·그리퍼·파지 성공 판정을 새로 구현한 것이 아니다. 실제 물체 파지/적재·전체 시간축 경로는 아직 통합 시험 전이다.

## 팀 station root pose/Z와 프레임

dual 지도는 PGM187×134,해상도0.15m,원점[-21,-2]이며 raster 범위는 x[-21,7.05]·y[-2,18.1]m다. 시작 점검의 영역 표시는 이 값에서 계산했고 운영 통로 예약 정책으로 사용하지 않았다.

실제 dual-map에서 `/World/FABMOVER_01`, `/World/Floor/Slab` collider와 m/Z-up을 확인했다. prim은 선택 scene에서 읽으며 모든 장면에 단일 환경 경로를 강제하지 않는다.

현재 USD의 고정 base_link→arm_base_link_inertia 변환은 column-vector 표기에서 위치 `[-0.47,0,0.435]m`, yawπ이다. 형제 prim이므로 두 world 행렬로 계산했다. USD row 행렬은 기록 후 전치해 column 표기로 사용했다.

```text
world_T_root = world_T_arm_base × inverse(root_T_arm_base)
```

팀 `.pkl`은 numpy 데이터만 허용한 제한된 reader로 읽었다. 현재 로봇 pose를 기준으로 캡처하지 않았다.

| 실제 출처 | 계산된 root 후보 xyz(m), 반올림 | 상태 |
|---|---|---|
| `src/manipulation/arm_planner/runs/stations/tool_LST10.pkl:base` | [-2.775,6.300,+0.0030] | 미승인 후보 |
| `.../tool_LST10_tb.pkl:base` | [-2.775,6.300,-0.0024] | 미승인 후보; 받침-5.4mm 보정 이력 |
| `.../shelf_N0_C0.pkl:base` | [-1.600,16.065,+0.0030] | 미승인 후보 |
| `.../shelf_N0_C0_tb.pkl:base` | [-1.600,16.065,-0.0024] | 미승인 후보 |

각 후보의 wxyz·원본 SHA·변환 출처는 `station_root_candidates.json`에 보관했다. 실제 선택할 원본/보정 계획, 작업점 ID·포트 매핑, 팀 승인 Z·주행 팔 자세를 확인하기 전 **work_references에 자동 입력하지 않았다.** 노란 dual goal은 로봇 오른쪽이 설비를 보는 일반 정지 표시이며 팔 후진 도킹 pose와 다르다는 YAML 주석을 보존했다.

현재 `integration/check_LST10.json` 준비 결과는 tool3_LST10 작업 기준과 주행 팔 자세 합의가 없어 blocked다. 초기 팔을125°나 후보 각도로 무허가 순간 이동시키지 않는다. 초기 상태가 합의 자세와 다르면 실제 수납은 담당자 경로로 해결해야 한다.

## 단일 명령/TF/clock과 갱신 순서

- 기존 Nav2 DWB→`/amr_01/cmd_vel_nav`→기존 Executor→`/amr_01/cmd_vel`(Twist x/y/yaw)→Bridge→단일 로봇 Runtime→메인 wheel 적용.
- `runtime/run.py --ros2`를 병행 실행하지 않는다. odom/TF는 기존 GT Bridge와 Native 센서 경로, clock은 primary 하나다. wheel estimate는 평가/진단이며 같은 odom/TF에 덮어쓰지 않는다.
- 팔 명령은 기존 `/fabflow/amr_1/arm/cmd/status`, 주행 허가는 `/amr_01/...` 경계다. 공통 ROS 메시지를 추가/변경하지 않았다.
- 매 프레임 I/O→pre hold→Runtime/wheel→guarded arm→hold→physics→post hold→FOUP sync→render/관측→TF/odom/센서 순서다. 대기 중 heartbeat를 계속 서비스한다.
- 새 최종 속도 발행자·smoother·collision monitor·카메라 입력은 추가하지 않았다. 실제 카메라/CV는 이번에 실행하지 않았다. 기존 opt-in 통합 진입점의 CV 구현은 담당 코드 그대로다.

## 이번 직접 검사와 제공된 실제 자료 구분

| 이번 로컬 실행 | 결과 |
|---|---:|
| 에셋 v5 소프트웨어 | 43 통과 |
| navigation/실제 hook 대역/런처/완료 경계 | 76 통과 |
| 기존 주행·속도 중재 회귀 | 35 통과 |
| 오른쪽 우선 / 접근 도킹 회귀 | 17 / 1 통과 |
| ROS 실행·종료 / 옛 limiter 회귀 | 3 / 6 통과 |
| 고유 unittest 합계 | **181 통과** |
| config-only·dual dry-run·AST·diff check | 통과 |
| 기존 통합 런처 `--prepare-only` | 자식 프로세스 없이 성공, 누락 기준을 readiness에 기록 |

처음 검사에서 imported TestCase가 중복 집계된4개를 제거했다.181개는 중복을 제외한 수다. 통합 준비 첫 시도에서 옛 차동 base를 읽던 오류를 발견해 메카넘 base 선택으로 고쳤고 실패 기록도 보존했다.

**이번 실제 Isaac**: dual-map에서 최종48틱 모두0명령,240Hz·47DOF·4륜 인덱스4~7·유한 관절·Native LiDAR front/rear setup·정상 종료exit0. 작업 reference 없음·fixture inactive·pose쓰기0회. 이동·도킹·작업 허가 획득·실제 팔/CV·RViz 장애물 지도 갱신 검증이 아니다. 초기 캡처는 WAIT_ARM_SAFE였다. 형제 프레임 장착 변환 진단을 바로잡은 최종 기록을 사용했다.

**제공받은 에셋 담당자의 native_isaac 자료**: 초기FOUP1개5kg/4개20kg 가정에서 각각11단계33대표자세·고정 후XYZ약0.000060mm·회전0°·중간 출발 차단·완료 후 해제. 이번에 전체를 재시험하지 않았다. solver 보정 전 순간 Z변위 최대약0.0147mm가 남는다. 시간축 전체 경로, 실제 FOUP grasp/attach/detach·운반 성공·모든 station·물리 클램프/하중/진동 성능을 입증하지 않는다.

독립 USD import는 번들 Python에서 pxr 초기화 전 실패했고, 실제 SimulationApp 환경에서 scene 기록을 확인했다. 재설치하지 않았다. 실제 팔 초기화·CV 의존 환경·전체 backend HTTP/ASGI·실제 경로 주행/교행은 이번에 미실행이다.

## 확인 명령과 남은 조건

```bash
# 저장소 루트, 설정만 확인
python3 -B src/navigation/tests/run_navigation_trial.py \
  --trial-profile src/navigation/tests/config/mecanum_dual_startup.json --dry-run

# 기존 통합 프로필 준비만; 출력 폴더는 새 경로
python3 -B isaacpjt/scenarios/integration_1st/tools/run_integrated_trial.py \
  --trial isaacpjt/scenarios/integration_1st/integration/check_LST10.json \
  --output /tmp/v5-integration-review-new --prepare-only
```

실제 통합 실행 전 확정 root 기준·합의된 travel posture·지지 피드백·기존 CV Python/팀 인터페이스 overlay가 필요하다. `--prepare-only` 성공을 실제 운반 성공으로 보지 않는다. 미확정 조건이면 외부 프로세스 시작 전에 차단한다.

검사·백업·단일 PR 초안·패치·SHA·후보 변환·guard mapping: `/home/rokey/Codex/Cobot3/output/mecanum_work_cycle_local_v5_20261214`.

이전부터 남은 Executor 자체 lifecycle 질의 무응답 재시도는 이번에도 미보완이며 준비 helper 검사와 구분한다.

다음은 팀 기준 선택과 실제 허가/완료·팔 hook 통합의 짧은 시험이다. 긴 주행·실제 파지·급정지·진동·4대 시험은 이번 요청만으로 시작하지 않았다. 사용자 사전 검토와 제출 승인을 완료했으며, 제출 시 commit→최신 main rebase→재검사→push→PR 하나 순서를 따른다. 병합은 리뷰어가 한다.
