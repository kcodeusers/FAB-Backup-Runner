# isaac_control — Isaac Sim 1차 통합용 관제 → AMR 명령

작은 실습 섹터(`isaacpjt/fab_scene/fab_practice_fabmover.usda`: 장비 4 · 스토커 1 · 선반 8 · 정차 위치 13)에서
관제가 FABMOVER(AMR + UR16e)에게 **어디로 가라 / 집어라 / 놓아라**를 보내는 부분만 따로 뺀 모듈.
전체 팹 시뮬(`sim/`)과 같은 배차 엔진(`fbr_dispatch`)을 쓰고, OHT 없이 AMR만 후보로 둔다.

| 파일 | 하는 일 | 필요 |
|---|---|---|
| `practice_map.json` | USD에서 뽑은 정차 위치·포트 74개·FOUP 35개 좌표 | - |
| `practice_map.py` | 지도, 가운데 통로 경유 경로, 엔진용 Layout | - |
| `protocol.py` | 명령·상태 JSON 형식, 토픽 이름 | - |
| `commander.py` | 요청 → AMR 선택 → MOVE/PICK/MOVE/PLACE 순서 송신, 상태 받아 다음 단계 | - |
| `motion.py` | 경로 → 시간별 자세 (회전 후 직진) | - |
| `mock_robot.py`, `demo.py` | Isaac 없이 가짜 AMR 2대로 확인 (터미널 로그 / 평면도 애니메이션) | matplotlib |
| `isaac_amr_executor.py` | Isaac Sim 안에서 명령 받아 FABMOVER 이동, FOUP 옮기기 | Isaac Sim 5.1 |
| `ros_commander.py` | ROS 2 관제 노드 | ROS 2 Jazzy |
| `send.py` | 터미널에서 요청·직접 명령 한 번 보내기 | ROS 2 Jazzy |

## 토픽 (모두 `std_msgs/String` + JSON, fab_interfaces 수정 없음)

| 토픽 | 방향 | 내용 |
|---|---|---|
| `/fabflow/transport_request` | 요청 → 관제 | `{"foup":"E0_L0_0","to":"DOX10.LP0","hot":false,"ready_in":0}` |
| `/fabflow/amr_cmd` | 관제 → AMR | `{"cmd_id","robot","type":"MOVE/PICK/PLACE/CANCEL","stop","pose","path","port","port_xyz","foup","slot","priority"}` |
| `/fabflow/amr_status` | AMR → 관제 | `{"robot","state":"IDLE/MOVING/PICKING/PLACING/DONE/FAILED","x","y","yaw","cmd_id","progress","rack"}` 5 Hz + 끝날 때 DONE |
| `/fabflow/control_state` | 관제 → 화면 | 관제 스냅샷 1 Hz |

## 관제 규칙 (엔진 그대로)

- 요청이 오면 목적지 포트를 **단독 예약** (다른 요청이 같은 포트로 못 옴)
- 핫 랏 우선, 빈 차로 가던 일반 작업은 핫 랏이 가로챌 수 있음 (집기 시작하면 잠금)
- `ready_in` 이 있으면 **예약 배차**: 준비 시각에 맞춰 미리 출발, 먼저 도착하면 포트 앞 대기
- 완료하면 그 자리에서 다음 우선순위 작업으로 (이동 시간은 실제 보낼 경로 기준)
- AMR이 빠지면(`cancel_robot`) 그 작업은 다른 AMR에게 넘어감

## 실행

```bash
cd src/dispatch
python3 -m pytest -q tests/test_isaac_control.py
python3 -m isaac_control.demo            # Isaac 없이 로그
python3 -m isaac_control.demo --view     # Isaac 없이 평면도 애니메이션

# Isaac + ROS 2 (터미널 3개, 저장소 루트에서)
~/isaacsim/python.sh src/dispatch/isaac_control/isaac_amr_executor.py --robots 2          # 1
source /opt/ros/jazzy/setup.bash && cd src/dispatch && python3 -m isaac_control.ros_commander --scenario   # 2
source /opt/ros/jazzy/setup.bash && cd src/dispatch && python3 -m isaac_control.send request E0_L0_0 DOX10.LP0  # 3
```

## 한계 (1차 통합 범위)

- 주행은 키네마틱(경로 따라 자세를 직접 놓음). 물리 주행·Nav2·LiDAR 회피 아님 → 2차에 Nav2 goal로 교체
- PICK/PLACE는 FOUP를 포트 ↔ POD 칸 사이로 들어 옮기는 표시. 팔 관절은 움직이지 않음 (`ArmHook.run()` 자리에 팔 담당 궤적을 넣으면 됨)
- AMR끼리 같은 통로에서 엇갈리는 충돌은 아직 막지 않음 (통로 예약은 다음 단계)
- POD 4칸 중 한 번에 1칸만 사용 (여러 FOUP 묶어 나르기는 다음 단계)
- 장면 USD가 바뀌면 `python3 tools/extract_practice_map.py ../../isaacpjt/fab_scene/fab_practice_fabmover.usda isaac_control/practice_map.json`
