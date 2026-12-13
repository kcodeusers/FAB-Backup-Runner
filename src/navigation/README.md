# navigation — AMR 작업 경로·도킹·위치 추적

- **담당**: 강승묵
- **범위**: 배정된 작업의 이동 경로 생성·추종, 장애물/통로 대기·재계획, 접근/도킹, 실제 관측 위치·속도·진행 상태와 시간 기록.
- **입출력**: 이동 지시 → 접근/도킹/정차 보고. 팔/관제에는 필요한 신호만 연결하며 현재 통합 시험은 기존 모의 응답이다.
- 팔·그리퍼·파지/적재와 배차·전체 관제 구현은 이 작업의 범위가 아니다.

## 실행 경로

저장소 루트에서 확인된 Isaac Sim5.1 `~/isaacsim`, 외부 ROS2 Jazzy `/opt/ros/jazzy`를 사용한다. Python/ROS 환경은 런처가 분리한다. 출력 폴더는 매번 새 경로로 지정한다.

```bash
python3 -B src/navigation/tests/run_navigation_trial.py \
  --trial-profile src/navigation/tests/config/empty_robot_ports.json \
  --gui --contacts --domain-id 198 --output /tmp/fab-front-nav-run1
python3 -B src/navigation/tests/verify_empty_trial.py /tmp/fab-front-nav-run1
python3 -B src/navigation/docs/evidence/tool3_s1_20261213/audit_trajectory.py /tmp/fab-front-nav-run1
```

`--gui`를 생략하면 같은 설정의 headless 시험이다. 현재 시험 대상은 실제 제작 후보 FABMOVER 빈 로봇, `isaacpjt/fab_scene/fab_practice_sector.usd` 및 기존 로봇 참조 장면이다. 원본 로봇/FAB/지도는 수정하지 않는다. 선택형 접촉 후보와 simulator_ground_truth를 사용하며 실제 센서 기반 위치 추정이나 FOUP 운반 성공으로 해석하지 않는다.

현재 정면 후보는 tool3 LP0 `[-2.45,5.98,0]`, s1 Slot_4 `[-1.8,15.8,-π/2]`다. tool3 기존 안전 거리 유지, s1은10cm 가까운 빈 로봇 후보이며 팔 TCP/파지 계약은 미확정이다. [정면 도킹 기록](docs/docking_workspace_20261213.md), [실제 USD·포트 대응](docs/station_mapping_tool3_s1_20261213.md)을 먼저 확인한다.

## 구조와 보존 사항

```text
src/navigation/
  scripts/
    motion_limiter.py           # 기존 Isaac 명령 제한기
    navigation_bridge.py        # 현재 GT 시험 ROS I/O
    run_asset.py, ros2_io.py     # 이전 센서 런타임 보존, 위 시험에서는 사용하지 않음
    inspect_play_startup.py      # PLAY 초기 상태 읽기 전용 진단
    test_motion_limiter.py
  tests/
    navigation_base.py           # L6 Task → Controller → main, L5 reset 유지
    run_navigation_trial.py      # 외부 Nav2/실행기 분리 실행, 회차 설정 동결
    nav_profile/                # 기존 단일 실행기·safety·관측자·Nav2 launch/BT
    config/                     # 작업점·실제 USD 대응표, 빈 로봇 시험값
    verify_empty_trial.py        # 운동·도킹·정차·포트 대응 검사
    station_catalog.py          # 읽기 전용 정면/포트 검사
    docking_pose_check.py        # 오프라인 FK 검사, 현재 프로필은 미승인 팔 각도 미사용
  docs/                         # 실행/검증/실패·정정 이력과 증거
```

기존 NavFn A*/DWB와 ActionClient, wheel 구동, 모의 팔/관제 응답, Stop→Play 초기화는 보존한다. 외부 ROS 노드를 Isaac 메인 루프에 합치지 않는다. `run_asset.py`는 이전 센서 런타임의 기능 보존용이며 초기 관절 유지 코드가 포함돼 있다. 현재 AMR 시험의 진입점은 `tests/run_navigation_trial.py`이고 팔에 새 명령을 보내지 않는다. 두 런타임을 함께 실행하지 않는다.

최종 `/amr_01/cmd_vel` Twist는 기존 실행기만, `/amr_01/cmd_vel_nav` Twist는 Nav2 controller_server만 발행한다. Isaac Bridge가 `/clock`, odom과 GT TF를 발행한다. 접근/도킹/이탈 단계에서 Nav2와 도킹 제어가 동시에 바퀴를 지시하지 않는다. 실제 관제/팔 메시지는 팀 합의 전의 모의 인터페이스다.

## 에셋과 다른 팀 코드

`isaacpjt/amr_arm`에는 USD·레이어·센서/메시·설정·에셋 제작/정지 검사 도구를 유지한다. 이동 제어·Bridge·속도 제한기·Nav2/시험 런처는 이곳으로 **이전**했으며 옛 위치의 실행 wrapper/복사본은 제거했다. [경로 이전표](docs/navigation_relocation_20261213.md)를 참고한다.

main의 `app/navigation`과 `src/dispatch`는 보존한다. 이 구성과 별개 실행 경로이므로 같은 로봇/도메인에 동시에 연결하지 않는다. 특히 `app/navigation`의 s1/tool3 이름 좌표가 이 대화의 시설 대응과 다르다. 통합 전에 명칭·포트·map/TF·단일 속도 명령 소유자를 맞춰야 하며, 이번 경로 이전에서 다른 팀 알고리즘을 합치거나 교체하지 않았다.

## 로컬 점검

```bash
python3 -B src/navigation/tests/test_safety.py
python3 -B src/navigation/scripts/test_motion_limiter.py
```

과거 기록의 옛 절대 경로/해시는 원본 이력으로 보존하고 현재 실행 명령은 이 README를 따른다. PR#16은 닫힌 상태다. 최신 main 동기화와 로컬 검증 후 **사용자 확인을 받고** Push·새 PR을 생성한다.

## 관제 백엔드 통합 검증

[2026-12-13 분석·시험 결과](docs/backend_integration_20261213.md)를 확인한다. 기존 빈 로봇 주행과 HTTP–ROS 계약 시험은 통과했지만, 실제 관제 s3→tool1은 포트·팔 출발 계약 미정으로 차단돼 있다. `scripts/stations.py --list`와 `tests/run_navigation_trial.py --dry-run`으로 설정을 확인할 수 있다. 도킹 장애물 guard는 LiDAR 시험 재개 전까지 기본 비활성이다.
