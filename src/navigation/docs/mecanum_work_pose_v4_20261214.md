# 메카넘 작업 자세 v4 — 로컬 반영과 검증 범위

> 이전 v4 기록이다. 현재 작업 사이클·팔 hook·실행 방법은 [v5 후속 검토](mecanum_work_cycle_v5_20261214.md)를 따른다.

첨부 `mecanum_work_pose_handoff_v4_20261214.zip`을 이전 로컬 주행 수정과 대조해 반영했다. 작업트리는 `/home/rokey/.codex/worktrees/amr-mecanum-local/FAB-Backup-Runner`, 브랜치는 `fix/mecanum-navigation`, Git HEAD는 계속 `35430e3`다. **미커밋 로컬 변경이며 push·PR 생성/재개·merge·브랜치 삭제를 하지 않았다.** 닫힌 PR33의 7016885는 비교 기준이며 최신 v4가 아니다.

이 문서가 [이전 v2 검토](mecanum_local_review_20261214.md)의 현가·작업 자세 정책을 대체한다. 이전 검사·실패 이력은 보존했다. ZIP의 과거 검사 결과와 아래 새 실행 결과를 구분한다.

## 바뀐 동작

| 구간 | 현재 연결 |
|---|---|
| 주행 | 4개 현가 클램프 열림 확인 후 이동. 주행 중 pose를 덮어쓰지 않음 |
| 작업 진입 | 팀이 정한 **root body world xyz/wxyz·station_id·출처**가 있어야 함. 현재 자세 자동 캡처·임의 Z 생성 금지 |
| 기준 없음 | `WAIT_WORK_REFERENCE`, 팔 작업 허가 false. 기존 실행기는 `WAIT_WORK_PERMIT`에서 런타임 상태를 보고 대기 |
| 기준 진입 오차 큼 | `WAIT_DOCK_ALIGNMENT`. 먼 위치에서 작업점으로 순간 이동시키지 않음 |
| 작업 중 | 정지·수납·진입 허용 범위 확인 후 **이상적 시뮬레이션 fixture**가 지정 root 자세를 유지. 적재 개수로 목표 높이를 바꾸지 않음 |
| 작업 허가 | 기준·고정·실제 readback·정착·접지·유한 휠 제동·클램프 닫힘 확인 후 허가 |
| 출발 | 팔 수납·공구/FOUP 지지와 4개 클램프 열림 확인까지 fixture 유지. 주행 허가 후 fixture·기준·휠 제동 해제 |
| 오류 | 허가 해제·안전 wheel action 적용 후 중단. 이전 action으로 계속 주행하거나 고정 자동 해제/재시도하지 않음 |

v4의 작업 fixture만 root pose/velocity를 의도적으로 유지한다. 이는 실제 지지대·레벨링·하중·진동·웨이퍼 보호 성능 모델이 아니다. [Isaac Sim 5.1 API](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/py/source/extensions/isaacsim.core.prims/docs/index.html)도 `set_world_pose`가 pose를 즉시 바꾸는 동작임을 명시한다. 작업 정렬량과 고정 여부를 기록하고, 그 결과를 물리적 도킹 정밀도나 위치 추정 성능으로 보고하지 않는다.

후보의 진입 허용치 xy25mm/z5mm/기울기0.05°/yaw0.04rad, readback1e-6m/rad를 완화하지 않았다. 이 값은 초기 시뮬레이션 설정이며 실물 정밀도 인증값이 아니다.

## 반영 파일과 보존 사항

v4 `asset_combined.patch`의 18개 대상은 모두 적용 전 SHA와 일치했고 `git apply --check`가 통과했다. combined 한 개만 적용했다. 적용 후 18개가 최종 SHA와 일치해 `already_applied_do_not_apply_again`을 확인했다. incremental 패치는 사용하지 않았다.

- `isaacpjt/amr_arm/config/{robot,drive_contract}.json`: 주행 현가 열림과 작업 fixture 계약.
- `isaacpjt/amr_arm/runtime/{core,work_modes,isaac_force_adapter,work_pose,drive_config,mecanum_contract,run,ros_io}.py`: 전달받은 v4 런타임/API. 단독 ROS runner를 기존 navigation과 동시에 실행하지 않음.
- 에셋 README·인계 문서·runtime 검사도 패치에 포함. 형상 USD/CAD/메시·센서 장착·팔/TCP는 변경하지 않음.
- `src/navigation/scripts/drive_contract.py`: root/world 기준 검증, v4 모듈 로딩, 구형 PR33 후보 거부. 설정 상한을 낮추는 기존 정책 유지.
- `scripts/mecanum_runtime_adapter.py`: 기존 Controller에서 v4 reference/mode/명령/허가 연결. 모드 변경 전 명령 폐기, 작업 중 정상 0요청 shaping 유지, 예외 전파·중단 action.
- `scripts/navigation_bridge.py`: 기존 ROS 소유권 유지. 현재 station 선택과 `work_reference` 입력 추가. reset 시 기준 입력과 허가 무효화.
- `tests/navigation_base.py`: 기존 Task→Controller→메인 구조 안에서 pre/post physics·팔 허가·render 전 유지 순서 연결. 오류 시 런타임 재호출 없이 종료.
- `tests/peer_robot_io.py`: 각 로봇의 현재 station·runtime·접지·fixture 분리.
- `tests/nav_profile/navigation.launch.py`: Jazzy 기본 `min_y_velocity_threshold=0.5`가 현재 y속도 전체를 지우는 문제 수정. 기존 x deadband(설치 설정 0.001)와 동일하게 사용. planner/DWB 알고리즘은 유지.
- `tests/run_navigation_trial.py`: 기본 로컬 v4 런타임도 실행 폴더에 고정 사본을 만들고 그 사본을 실제 로딩. 소스가 실행 도중 바뀌는 문제 방지.
- `tests/config/mecanum_local_ports.json`: 기준이 없는 상태를 명시하고 `work_references={}` 유지. 기존 작업점 좌표를 임의로 변경하지 않음.
- `tests/verify_empty_trial.py`: fixture 사용 기록과 측정 범위를 표시해 고정 후 좌표를 물리적 도킹 정밀도로 오해하지 않도록 함.
- `tests/test_work_pose_integration.py`: 모의 root 기준 입력·고정·모드 전환·오류 경계 검사 추가. 기존 메카넘/지도 검사는 v4에 맞게 유지.

이전 수정인 x/y/yaw 전달, 4륜 변환, DWB y샘플링, 측면·대각선 제동 검사, 기존 도킹 상태 흐름은 보존했다. `src/dispatch/fbr_nav/robot_model.py`의 이전 설정 읽기 수정도 유지했고 v4에서 배차 정책은 변경하지 않았다.

해시 대조 결과 `isaacpjt/fab_scene`, `src/manipulation`, `isaacpjt/scenarios/integration_1st`와 USD·지도·메시 파일의 변경은 없다. 타 작업트리에 쓰지 않았다.

## 실제 루프 순서와 소유권

```text
ROS/상태 입력 → 활성 작업 fixture 유지
→ 기존 Controller: mode/reference 처리 → fresh command → Runtime.step(apply_action=False)
→ 메인 루프: wheel action 1회 적용 → fixture 확인
→ 허가를 받은 호환 팔 hook만 호출 → fixture 재확인
→ world.step(render=False) → fixture 복원/readback
→ render → 새 관측값 → 기존 TF/odom/센서 처리
```

정상 physics tick에는 articulation당 wheel action 한 번이다. 예외 시에는 안전 action으로 명시적으로 대체하고 중단하며, 정상 루프/종료 정리를 재시도하지 않는다. Stop→Play/reset은 이전 런타임을 버리고 새 physics handles에 재바인딩한다. 실제 reset 후 fixture/클램프 전체 동작은 미검증이다.

최종 Twist 발행자는 기존 Executor, wheel 적용자는 기존 Isaac 메인 루프다. Native LiDAR·joint/sensor TF와 GT odom은 기존 소유자를 유지하고 `/clock`은 primary 하나만 발행한다. GT와 runtime wheel estimate를 합치지 않는다. RGB/depth/CV와 팔 제어는 이번 시험에서 실행하지 않았다.

## 작업점 기준 자료 — 현재 비어 있는 이유

현재 저장소에는 다음 자료가 있지만, 같은 작업점의 확정 root/world 6D 자세로 자동 승격하지 않았다.

| 자료 | 확인한 내용과 한계 |
|---|---|
| `app/backend/app/services/station_table.json` | 팀의 x/y/yaw·arm_station·작업 목록. root Z와 기울기/wxyz는 없음 |
| 기존 navigation 프로필 | tool3_LP0 도킹 `[-2.45,5.98,0]`, s1_Slot_4 `[-1.8,15.8,-π/2]`. 과거 주행 시험 작업점 |
| 팀 station 표 tool3 | tool3_tool_LST10 `[-2.787,6.3,0]`. 위 시험점과 다름. 둘을 같은 정차로 간주하지 않음 |
| 팀 station 표 s1 | N0_C0~C3 각각 별도 정차, y16.077. Slot_4와 열/작업 매핑 확인 필요 |
| 팔 계획 데이터·`team_base_pkl.py` | `D['base']`는 팔 받침 기준이고 높이/기울기 보정 이력이 있음. root body와 같은 좌표로 사용하지 않음 |

따라서 장비/팔 좌표나 기존 도킹 좌표를 바꿔 맞추지 않았다. 확정 자료를 받으면 station ID·실제 포트·root 변환 출처와 기존 Nav2 목표의 정합을 먼저 확인해야 한다. 현재 위치나 명목 데크435mm를 근거 없이 목표 Z로 넣지 않는다.

`work_reference` 입력은 로봇 namespace의 `std_msgs/String` JSON이다. 프로필의 `work_references`도 같은 형식이며 station ID를 key로 사용한다.

| 필드 | 요구 |
|---|---|
| `station_id` | 현재 실행기가 선택한 작업점 ID와 동일 |
| `frame_id` / `body_frame` | `world` / `root_body` |
| `position_m` | 팀이 정한 xyz, 길이3 |
| `orientation_wxyz` | 팀이 정한 wxyz, 길이4, 유한하고 0이 아닌 quaternion |
| `source` | 실제 기준 파일/항목 또는 승인된 변환의 출처 |

같은 reference 재전송은 멱등이고, 활성 fixture 중 다른 reference로 바꾸면 차단·중단한다. reset은 외부 기준 입력을 무효화한다. 기존 `work_mode`, `travel_posture`, `payload_supported`, `drive_status`, `travel_permit`, `arm_work_permit` 입출력도 유지한다. 작업 후 지지 확인은 최신 피드백을 반복 제공해야 하며 모의 팔 타이머로 승인하지 않는다.

## 팔 hook 경계

실제 기존 hook은 `isaacpjt/scenarios/integration_1st/isaac/integrated_main.py`에 있다. 그 안에는 카메라/CV 초기화와 현재 pose를 캡처하는 옛 `hold_base()`가 있다. 이 파일은 이번에 수정하거나 실행하지 않았다.

새 메카넘 진입은 두 호환 선언(`supports_mecanum_work_permit`, `supports_station_work_fixture`)이 있는 hook만 받으며, 실제 호출도 최신 작업 허가가 있을 때만 한다. 옛 hook은 계속 시작 전에 차단한다. 따라서 **실제 팔의 모든 파지/인출/이송/적재/해제/수납·carry_rack 연동이 완료됐다는 뜻은 아니다.** 팔 담당자가 중복 차체 고정 제거와 단계별 허가·carry_rack/센서 frame 순서를 연결해야 한다. 전체 팔 계획·그리퍼를 여기서 재구현하지 않았다.

## 이번에 직접 실행한 검사

| 검사 | 결과 |
|---|---:|
| v4 에셋 소프트웨어 검사 | 33 통과 |
| navigation 최소/통합 검사 (v4 glue 8개 포함) | 64 통과 |
| 기존 주행·속도 중재 회귀 | 35 통과 |
| 오른쪽 우선 회피 / 접근 도킹 회귀 | 17 / 1 통과 |
| ROS 실행·종료 계약 | 3 통과 |
| 기존 2륜 limiter 참고 회귀 | 6 통과 |
| 합계 | **159개 통과** |
| config-only·dry-run·Python AST·diff check | 통과 |

에셋의 33개는 제공된 과거 로그를 복사한 수가 아니라 현재 작업트리에서 재실행한 결과다. v4 통합 검사는 명시적 **모의 station**과 SDK 대역을 사용한다. 실제 팀 작업 좌표나 FOUP 1/4개 하중 시험이 아니다. 전체 backend HTTP/ASGI 검사는 이번에도 미실행이며, 이전 DDS 모의 계약 결과는 이번 검사 수에 포함하지 않았다.

실제 Isaac 최소 초기화(`zero_startup_v4`) 결과:

- 48틱 0명령, 240Hz, 47 DOF, 구동 인덱스4~7, 관절값 유한, front/rear LiDAR setup 생성.
- 48개 shaped 명령 모두 `[0,0,0]`. 종료 정리도 0명령이며 자식 프로세스 exit0. Isaac Error/Traceback 없음.
- 약0.225sim초의 캡처 상태는 `WAIT_ARM_SAFE`, 두 허가 false. 짧은 초기화 이후 주행 허가를 획득했는지는 이 결과로 판단하지 않음.
- fixture는 inactive, reference 없음, pose 쓰기0회. **실제 작업 고정 readback·물리적 주행·도킹 성공을 검증한 것이 아님.**

검사 뒤 추가된 모듈 누락 preflight는 소프트웨어 검사로 확인했다. 위치 제어 순서와 에셋 런타임은 위 실제 초기화에 사용했다.

산출물: `/home/rokey/Codex/Cobot3/output/mecanum_work_pose_local_v4_20261214`.
수신 ZIP, 적용 전/후 검사, 이전 로컬 파일 SHA, 검사 로그, 실제 초기화 기록, 변경 manifest와 패치를 보관한다.

## 다음에 필요한 확인

1. 팀 확정 root/world 작업 기준과 station/포트 매핑을 확보하고 기존 Nav2 접근·도킹 목표와 대조.
2. 실제 Isaac에서 지정 기준의 진입 허용 범위·복원/readback·허가·안전 해제를 짧게 확인.
3. 팔 담당자와 호환 hook·전체 작업 단계 허가·적재물 운반 갱신 연결. 기존 CV/팔 구현의 담당 유지.
4. 그 뒤 별도로 승인된 빈 로봇 주행/장애물/도킹 시험. 실제 하중·진동·4대 성능 시험을 이번 수정만으로 시작하지 않음.
5. 전체 로컬 diff를 사용자에게 먼저 제시. 제출 지시가 오기 전 원격 Git 작업 금지. 이후 제출 시 main 재확인·팀 rebase 규칙 적용.
