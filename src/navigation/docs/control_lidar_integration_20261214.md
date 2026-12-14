# 관제·통신 + LiDAR AMR 통합 시험 · 2026-12-14

최신 main `c40b4df`의 기존 관제 HTTP/ROS Bridge와 DeviceJob 어댑터를 현재 LiDAR 주행 분기에 연결했다. **빈 실제 FABMOVER가 관제 허가 전 IDLE, 주행 중 pause→취소/관측 정차→동일 job 재개, s1 Slot_4 도킹, 모의 적재 응답, 이탈, tool3 LP0 도킹을 수행했다.** [측정 요약](evidence/control_lidar_20261214/summary.json).

원래 관제의 s3→tool1은 실제 포트 미정/시설 이름 충돌로 아직 차단한다. 이번 분리 DB 시험 프로세스에서만 `STATIONS={"stocker":"s1","tool_1":"tool3"}`을 명시했다. 다른 이름의 포트를 위장 매핑하지 않았다. 실제 로봇은 끝까지 비어 있었고, main의 MockLoad만 응답했다. 실제 파지·적재·하역·팔 주행 자세/적재 유효성/출발 허가 계약 완료를 의미하지 않는다.

## 변경과 보존

- main의 DeviceJobServer와 기존 Executor를 재사용한다. 새 이동 실행기/속도 발행자는 없다. 외부 `amr_1`과 내부 `amr_01`은 바인딩으로 연결한다.
- 런처 셸의 `--backend` 전달 누락을 수정했다. 누락 시 관제 pause 중 독립 smoke가 시작되는 것을 발견해 중단했고 회귀 검사를 추가했다.
- 기존 내부 wheel-angle hold를 외부 DOCKED 정차 대기에도 연결했다. 신선한 0요청·reset/FAULT/timeout 경계와 기존 단일 제한기/apply_action을 유지한다. CANCELING을 기존 제한기 경로로 병합했다.
- 실제 주 Bridge만 heartbeat와 /clock을 발행한다. 시작 확인 GetState 응답 누락은 read-only 재조회로 보완했다. 센서 fault/recovery 정책은 추가하지 않았다.
- 시험 관측자의 ROS 도메인을 맞추고 종료 신호 기록/자체 제한시간·정리를 추가했다. 물리 시험 후 발견한 중복 shutdown은 main 종료 경계만 수정해 별도 실제 ROS SIGINT 검사로 확인했다. 이동 제어 코드는 이 후처리에서 바뀌지 않았다.
- Task→Controller→main/L5 reset, 기존 NavFn A*·DWB/RotationShim·LiDAR obstacle layers·지도·에셋·MotionLimiter와 기존 로컬 변경을 보존한다. 팔/관제/배차/공통 Action 원본은 수정하지 않았다.

## 결과와 한계

도킹 직전 1초의 독립120Hz 측정에서 s1 최대 XY 오차10.281mm, tool3 11.164mm로 기존15mm/.025rad/.005mps/.01rps 시험 기준을 통과했다. tool3 도킹 후30.55sim초 최대 목표 오차11.166mm, 추가 변위0.0078mm였다. 바닥 외 환경 접촉 보고0건, 이동거리20.462m였다. `/clock`·최종 cmd_vel·이동/모의 적재 Action 소유자는 각각1, 카메라 영상/정보 토픽은 없었다. 단위/회귀63개와 실제 DDS 계약을 통과했다.

빈 로봇0.2m/s 명령 제한과 GT 위치 시험이다. 실제 센서 위치 추정/엔코더·적재 안정성·1.5m/s 결과가 아니다. 전후 새 스캔은 각각20Hz(sim)였지만 이 정적 환경 비교에는 원본 지도 밖 새 lethal 셀이 없어서 이번 회차만으로 신규 장애물 지도 갱신을 독립 증명하지 못했다. 이전 R90의 실제 peer/새 lethal 증거를 보존하며 이번 결과로 대체하지 않는다. 도킹 costmap guard는 기본 비활성이다.

현재 관제는 amr_1 한 대만 배정한다. 이번 결과를 관제 두 대 배차/교차 통합으로 확대하지 않는다. /amr_01/state 상세 위치·속도·잔여 거리는 ROS에서 받았으나 HTTP/화면의 상세 좌표 계약은 미확정이다. 실제 s3/tool1, 팔/적재/하역, 도킹 중 신규 동적 장애물 guard commissioning은 남아 있다. 이전 R90 장기 정차의 드문 속도 초과 표본도 소급 해결된 것으로 주장하지 않는다.

## 재현

최신 main의 fab_interfaces(DeviceJob/LoadPods)를 빌드한 Jazzy overlay와 백엔드 의존성 Python이 필요하다. `--backend-root`는 실제 시험할 최신 관제 체크아웃을 지정한다. 별도 출력/DB와 고유 ROS 도메인을 사용한다.

```bash
source /opt/ros/jazzy/setup.bash
source /path/to/latest-main-interface-install/setup.bash
python3 -B src/navigation/tests/integration/run_physical_backend_trial.py \
  --repo "$PWD" --backend-root /path/to/latest-main-checkout \
  --api-python /path/to/backend-venv/bin/python \
  --profile src/navigation/tests/config/backend_lidar_empty_ports_trial.json \
  --bindings src/navigation/tests/config/backend_known_ports_empty_trial.json \
  --test-station-override '{"stocker":"s1","tool_1":"tool3"}' \
  --empty-robot-mock-load --domain-id 131 --output /tmp/new-control-lidar-trial
```

전체 mock_devices.py의 이동 서버, app/navigation/run_sim.sh, fabflow_scene.py를 같은 로봇에 함께 실행하지 않는다. main의 `backend_station_bindings.json`은 미확정 포트를 계속 차단한다. 위 빈 로봇 전용 바인딩으로 실제 적재 출발을 허가하면 안 된다.

전체 원시 자료·실패/중단 회차·소스 스냅샷·실제 뷰포트/궤적·재현 스크립트는 로컬 [상세 보고서](/home/rokey/Codex/Cobot3/foup_digital_twin/reports/control_lidar_integration_20261214/관제_통신_LiDAR_AMR_통합시험_결과.md)에 있다. 이번 작업은 commit/push/PR/merge하지 않았다.
