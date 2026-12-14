# 주행·도킹 Codex에게 전달할 작업 프롬프트

팀원이 분석한 「메카넘_로봇_주행코드_불일치_20261214.md」와 아래 에셋 연동 계약을 적용해 기존 주행/도킹 코드를 메카넘 4륜에 맞춰 수정해줘. 조사부터 반복하지 말고 실제 현재 파일과 Git 상태를 먼저 확인해.

## 작업 범위와 기준

- 팀 저장소 `~/Codex/FAB-Backup-Runner`(환경에 따라 `~/workspace/FAB-Backup-Runner`). 경로를 확인한 뒤 사용한다.
- 메카넘 에셋은 `isaacpjt/amr_arm/robot.usda`; main 기준 `35430e3`, 에셋 후속 브랜치 `fix/mecanum-contract`.
- 처음에 적용 AGENTS.md·docs/git-rules.md·현재 변경·origin/main을 확인한다. 타인의 변경은 보존한다.
- 에셋 후속 PR의 병합 여부를 확인한다. 아래 API/높이 정책이 실제 파일에 없으면 의존 브랜치/첨부 에셋 patch를 먼저 대조하고 재사용한다. 이전 에셋으로 자동 복원하지 않는다.
- 에셋의 형상·팔·그리퍼·센서 장착·랙·물성·라이선스를 다시 설계하지 않는다. OHT 정상/AMR 보조 공급과 기존 관제·예약·장애물 감지·도킹 계약을 유지한다.
- 사용자는 전후/좌우/대각선 이동을 원한다. 바퀴를 좌우 두 쌍으로 묶은 차동 흉내로 완료하지 않는다.
- 사용자 역할은 AMR 경로/도킹/위치추적이다. 전체 팔 제어 구현까지 확장하지 않는다.
- 검증은 설정·소프트웨어 회귀와 필요한 짧은 시작 확인으로 제한한다. 긴 주행·파지·급정지·진동·4대 성능 시험을 임의로 시작하지 않는다.

## 확인된 원인

`navigation_base.py`는 import 중 `base.command_smoothing`/`cmd_vel_limits_proposal`을 바로 읽어 KeyError로 끝난다. 이 키는 현재 원본 base에 없고, 과거 값이 `legacy_differential_reference` 아래에 있다. 이를 원래 위치에 그대로 복사하면 안 된다. 새 반지름/축간 거리/4개 관절을 사용해야 한다.

더불어 `AmrBridge.command`, `Executor.nav_command`와 최종 발행부는 `linear.y`를 버린다. Nav2의 실제 제어기는 DWB이고 기존 기본값은 `max_vel_y=0`, `acc_lim_y=0`, `vy_samples=1`이다. 키 복원만으로는 횡이동이 동작하지 않는다.

## 에셋이 제공하는 확정 파일 설정

먼저 `config/robot.json`, `config/drive_contract.json`, `config/joints.json`, `runtime/drive_config.py`, `core.py`, `work_modes.py`, `isaac_force_adapter.py`를 읽는다.

- 좌표: +X 전방, +Y 좌측, +Z 위. m, kg, s, rad.
- 구동 관절 순서: FL_wheel_joint, FR_wheel_joint, RL_wheel_joint, RR_wheel_joint. 각 축 +Y 기준.
- r=0.1016m, 휠베이스=0.740m, 트랙=0.490m, k=(휠베이스+트랙)/2=0.615m.
- 바퀴 각속도: `[(vx-vy-k*wz),(vx+vy+k*wz),(vx+vy-k*wz),(vx-vy+k*wz)]/r`.
- `DriveModel(cfg['base']).wheel_rates((vx,vy,wz))`, `.body_twist(measured_four_wheel_rates)`를 재사용한다. 배열 인덱스를 하드코딩하지 않고 dof_names로 찾는다.
- ArticulationAction은 rad/s. USD angular drive target 속성은 deg/s이므로 혼동하지 않는다.
- runtime 제한: 병진 합성 0.5m/s, 가감속 0.3m/s², jerk 0.3m/s³; yaw 0.35rad/s, 0.2rad/s², 0.4rad/s³; 휠 20rad/s, 유한 토크 22.9Nm.
- 현재 VectorShaper는 x/y 각 축에 합성 제한의 1/√2 예산을 배정한다. x 단독도 약0.3536m/s로 보수적으로 제한된다. 이를 문서의0.5m/s와 구분한다. 제조사 최고속도나 웨이퍼 보호 인증값이 아니다.
- 제어/물리 주기 1/240s. 예전120Hz 주기·가감속을 무조건 재사용하지 않는다. 렌더링/센서 발행 주기는 별도 유지한다.
- 임시 시험 프로파일은 위 값을 낮출 수는 있지만 구형1.5m/s/40deg/s 설정으로 새 제한을 높이지 않는다. 오래된 프로파일 파일 자체를 일괄 덮어쓰지 말고 실효 설정을 기록한다.

## 사용자 추가 요구: 적재해도 높이 유지, 실제 처짐 억제

단순히 목표 높이만 고정하는 요구가 아니다. 에셋은 `ride_height_policy.mode=finite_clamp_hold_in_travel_and_work`를 적용했다.

- 바닥 위 차체 기준 원점 Z=0m, 데크 Z=0.435m를 적재량별로 변경하지 않는다. 바닥 고도가 달라지면 `floor_z_m`만 그 장면의 확인된 바닥 높이로 지정한다.
- 빈/지지된 기준 자세에서 정지·자세·접지 확인 → 유한 휠 제동 → 4개 현가 클램프 닫힘 확인 → `TRAVEL_HOLD`일 때만 출발한다. 처진 자세를 새 기준으로 자동 캘리브레이션하지 않는다.
- 주행 중에도 현가 클램프를 닫힌 채 유지한다. 이 모드에서 travel은 '현가 해제'를 뜻하지 않는다. 휠 제동만 출발 허가 후 해제한다.
- 팔 작업은 여전히 `request_mode('work')`와 `arm_work_permit`이 필요하다. `TRAVEL_HOLD`의 이동 허가가 팔 작업 허가는 아니다.
- 작업 후 팔 수납·공구/FOUP 하중 지지 확인, 4개 클램프 유지 및 주행 허가를 확인한다. 적재량으로 차체나랙을 올리거나내리지 않는다.
- finite clamp는 강성/유지력 한계가 있어 미세 변형은 남는다. 주행 중 수직 현가 절연도 줄어든다. 완전 강체/정확한 실물 높이 유지나 웨이퍼 보호가 검증됐다고 하지 않는다.
- `set_world_pose`, 차체/휠 속도 강제0, kinematic 전환, 0스트로크 현가로 이 정책을 대체하지 않는다.

## 기존 주행 루프에 연결하는 방법

한 articulation에 하나의 RobotRuntime만 사용한다. 기존 Nav2 실행기와 별도 `runtime/run.py --ros2`를 함께 켜서 같은 바퀴/odom/TF를 중복 제어하지 않는다.

1. 현재 루프의 World/SingleArticulation/센서 파이프라인을 재사용한다.
2. contact view는 World.reset 이전 scene에 등록한다. 롤러32개를 단일 정규식 `robot_path+'/links/.*_roller_.*'`로 찾고 실제 바닥 collider로 필터링한다.32개 개별 패턴과 필터1개 조합은 SDK 배열 크기 불일치가 있었으므로 쓰지 않는다.
3. 팹 장면의 실제 로봇은 `/World/FABMOVER_01`, 바닥 collider는 `/World/Floor/Slab`이다. 단독 에셋 장면의 `/World/fabmover_01`, `/World/Floor`와 구분한다. `file_check.json`에 정적 검사 결과가 있다.
4. World.reset 후 handles가 유효하고 timeline이 재생 중일 때 RobotRuntime을 만든다. `cfg.runtime.physics_dt_s`와 실제 물리 dt를 맞춘다. force adapter는 현가4축의 implicit drive를 메모리에서 끄므로 이 과정이 빠지면 중복 힘/다른 거동이 생길 수 있다.
5. 매 physics tick에 최신 명령 `unit.command(vx,vy,wz,now)`, 모드/하중지지 피드백을 전달한다. `unit.step(now,apply_action=False)` 뒤 외부 루프에서 `robot.apply_action(unit.last_action)`을 정확히1번 호출한다. False는 휠 action 적용만 미루며 현가 힘/제동 gain 갱신은 이미 수행한다. 같은시각 중복 tick은 거부된다.
6. runtime의 VectorShaper와 옛 MotionLimiter를 이중 적용하지 않는다. 실제 applied twist,4륜 목표/실측,travel/arm 허가와 실패 이유를 기록한다. stop/reset 때 이전 runtime/physics handle을 재사용하지 않는다.
7. 팔 드라이브를 주행 루프가 매 프레임 덮어쓰지 않는다. 동의된 주행 팔 자세가 다르면 팔 담당자 값과6관절 순서를 확인한 후 `set_travel_posture(joint_names,angles_rad)`로 허가 기준만 지정한다. 이 함수는 팔을 움직이지 않는다.
8. 기존 센서 native RGB/깊이/LiDAR,TF,clock,odom 발행 주체를 유지한다. 기존 bridge의 GT odom은 개발용 실제 pose이고 runtime 내부4륜 적분은 wheel estimate다. 혼용하거나동시에같은TF를발행하지 않는다.

## 파일별 수정할 지점

| 파일 | 담당 작업 |
|---|---|
| src/navigation/tests/navigation_base.py | import 시 cfg 접근 수정,실효 config adapter,4륜 runtime/접지 view 연결,reset 재생성,옛2륜 tire metadata 접근 제거/분기 |
| scripts/motion_limiter.py |2축 전용 가정 수정 또는 공통 VectorShaper 재사용. 중복 shaping 방지 |
| scripts/navigation_bridge.py | linear.y 보존,3성분 명령/신선도/stop·reset 차단 유지,mode·payload_supported 입력/허가·상태 출력 연결 |
| tests/nav_profile/executor.py | cmd_vel_nav의 x/y/yaw를 보존해 기존 단일 최종 cmd_vel 발행기로 전달. 도킹·취소·fault의3축0 보장 |
| tests/nav_profile/navigation.launch.py | 실제 DWB에 vy 양·음 범위/샘플/가속·감속 활성화,실효 속도 제한/발자국 유지. 좁은 구역 도킹 경로를 임의 변경하지 않음 |
| tests/nav_profile/dock_obstacle_guard.py | 요청·실측 모두 vy 포함한3축 지연/제동 swept footprint 검사. 측면/대각선 장애물을 무시하지 않음. 주기1/240 일치 |
| tests/nav_profile/navigation_speed_guard.py | 병진 norm 제한,이동 방향에 맞는 장애물 회랑,turn은angular.z로 판단. 정지·재계획 대기 유지 |
| tests/peer_robot_io.py | 각 AMR의3축 입력·runtime·접지/허가·reset,clock은 기존1개 소유 |
| tests/run_navigation_trial.py | 복사본 helper·source hash·실효 config에 새 계약 포함. historical cylinder_mesh_d500은 차동 전용이므로 메카넘에 적용 금지. 별도 메카넘 프로파일 제공 |
| scripts/run_asset.py, scripts/ros2_io.py | 단독 실행을 계속 지원한다면 새config/4륜/vy odom과허가 연결. 기존센서발행을잃는단순위임금지 |
| src/dispatch/fbr_nav/robot_model.py | 누락키 수정,실효속도·가속 읽기,옛2.5배각가속 제거/검토. 배차전략은유지 |

## 팔 담당과 협의할 경계 (기존 로직을 무단 재설계하지 말 것)

`isaacpjt/scenarios/integration_1st/isaac/integrated_main.py`의 `hold_base()`는 wheel speed/body speed를0으로 쓰고 `set_world_pose`로 차체를 되돌린다. 새 메카넘/높이 유지 경로에서는 사용하면 안 된다. `ArmHook`가 큐를 받아 작업 시작/계속하기 전에 최신 arm_work_permit을 확인하고,work 모드 요청·지지상태·수납자세를 연결하도록 팔 담당자와 최소 경계를 수정한다. 대기 중에도ROS처리/heartbeat는유지한다.

`init()`의 q_drive는 에셋 config 기본 travel pose와 다르다. 몰래 기준을 맞춘 것으로 처리하지 말고 일치시킬 값을 합의한다. `initial_empty=True`는 빈 로봇이라는 초기조건이지 하중 센서가 아니다. 임의로 실제 적재 확인이라고 주장하지 않는다.

기존 Executor의 mock arm timer가 잠금/허가 전에 시작하거나 끝나지 않도록 구분한다. DeviceJob/LoadPods 분업·예약·취소를 유지하고, 공통 메시지 수정이 꼭 필요하면 저장소 협업 규칙을 따른다.

## 최소 확인 및 산출물

- 새 config loading,4륜 joint 순서/부호/왕복 계산,vy 전달,3축 fault zero,제한/주기,측면 swept footprint와도킹게이트의짧은회귀검사.
- 에셋 검사: `python3 -B -m unittest discover -s isaacpjt/amr_arm/runtime/tests -v` (14개소프트웨어검사 기준). 이를실제주행시험으로보고하지않음.
- 필요하면 Isaac을짧게열어47DOF/4륜action/센서초기화만확인. 주행·파지·진동전체검증을임의재개하지않음.
- 변경파일·설정원본/프로파일우선순위·명령/TF발행주체·팔작업허가조건·남은통합시험을README에쉽게기록.
- 최신main동기화→전용브랜치→명시경로commit→즉시main rebase→확인→push→저장소PR템플릿. 병합은하지않는다.
