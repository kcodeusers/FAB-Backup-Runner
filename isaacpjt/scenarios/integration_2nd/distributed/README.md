# 노트북별로 나눠 돌리기 실험 (2026-12-16)

목표 구성: Isaac 1대 + 비전 1대 + 센서(라이다 · RGB-D) 처리 1대 + 관제 1대. 이 폴더는 **관제를 뺀 나머지**가 ROS 토픽만으로 이어져도 도는지 본다.
기본 실행기(`tools/run_fleet_trial.py`, `tools/full_run.sh`)는 건드리지 않았고, 여기 것은 그 사본에 나눠 돌리기만 얹은 것이다.

## 구조

| 자리 | 도는 것 | Isaac 과 주고받는 것 |
|---|---|---|
| Isaac 노트북 | `isaac/integrated_main.py`, 팀 실행기, 팔 서버, `vision_gateway.py` | — |
| 비전 노트북 | `vision_node.py` + `tools/pod_bench/vision_server.py` (AI 모델) | 받음 `/<amr>/wrist_vision/request` (찍었을 때 한 묶음), 보냄 `/<amr>/wrist_vision/result`, `/<amr>/wrist_vision/ready` |
| 센서 노트북 | 주행 노드(`integration/fbr_nav_dual.py`), `sensor_probe.py` (처리 담당 노드 자리) | 받음 `/<ns>/odom`, `/<ns>/camera_*/depth/image_raw`, 라이다(`FAB_LIDAR=1`), `/clock`. 보냄 `/<ns>/cmd_vel_nav` |

- 손목 영상은 계속 보내지 않는다. Isaac 이 찍은 한 묶음(컬러 + 깊이 + 카메라 값 + 방법 이름)을 무손실 압축해 토픽 하나로 보내고, 결과(자세 4x4, 칸 상태)만 돌아온다.
- 요청 형식: `sensor_msgs/CompressedImage` (`format="fab_npz"`, `header.frame_id`=요청 번호, `data`=npz). 결과: `std_msgs/String` JSON `{"rid", "body"}`.
- Isaac 코드와 `vision_server.py` 는 그대로다 (둘 다 폴더에 파일을 쓰고 읽음). 창구와 노드가 양쪽 폴더를 토픽으로 잇는다. 두 폴더는 서로 다른 곳 (`run/vision_<id>` 와 `laptop_vision/<id>`).

## 실행 (노트북 한 대에서 흉내)

```bash
cd ~/workspace/semi_fab
FLEET=integration/fleet/four_cam.json METHOD=H2C:yolo11s_pose WALL=2700 bash distributed/full_run_split.sh 이름 "$(cat tools/run_base.env) FAB_HOLO_BRAKE=1 FAB_HOLO_PRETURN=1 FBR_HOLO_TURN_NEAR=7"
```

결과: `runs/split/이름/` (`run/vision_gateway_*.log` 왕복 시간 · 크기, `laptop_sensors/sensor_probe.json` 토픽별 주기 · 크기 · 지연).

## 이 실험이 보는 것과 못 보는 것

- 본다: 파일 공유 없이 토픽만으로 비전 왕복이 되는지, 한 번에 보내는 크기, 센서 토픽의 양(Mbit/s), 품질(놓은 자리 · 비전 통과)과 실제 시간이 그대로인지.
- 못 본다: 진짜 망의 지연 · 끊김 · 대역. 한 컴퓨터 안의 UDP(loopback)라 거의 지연이 없다. 프로세스는 전부 UDP 전송(`FASTDDS_BUILTIN_TRANSPORTS=UDPv4`)이라 공유 메모리는 쓰지 않는다.
- 실제 4대로 갈 때 바꿀 것: `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` -> `SUBNET`, 네 대의 `ROS_DOMAIN_ID` · `RMW_IMPLEMENTATION` 통일, 모든 노드 `use_sim_time`(`/clock`), 유선 연결.
