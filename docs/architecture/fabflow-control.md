# FabFlow 연습 팹 관제

이 작업본은 `isaacpjt/fab_scene/fab_practice_fabmover.usda`의 `FABMOVER_01`을 대상으로 합니다. 관제가 배정하는 1차 통합 경로는 `s3 → tool1`입니다. 기존 대형 팹의 OHT 분기와 다단계 가공은 이 시연에 포함되지 않습니다.

## 작업 단계와 인터페이스

| 단계 | ROS 2 Action | 다음 단계로 넘어가는 조건 |
|---|---|---|
| 스토커 이동 | `/fabflow/amr_1/run_job` (`DeviceJob`) | `destination=s3`, `completed=true` |
| 적재 | `/fabflow/amr_1/load` (`LoadPods`) | 예약한 Pod ID와 적재된 랙 칸 S3·S4 중 하나가 일치 |
| 장비 이동 | `/fabflow/amr_1/run_job` (`DeviceJob`) | `destination=tool1`, `completed=true` |

적재 Action은 여러 Pod와 랙 칸을 표현할 수 있습니다. 현재 관제는 한 번에 Pod 한 개를 요청하며 랙 칸은 AMR이 선택합니다. 적재 진행 단계와 성공·실패·이유는 HTTP 보고에 포함됩니다. 결과가 불명확하거나 적재에 실패하면 예약을 유지하고 확인을 기다립니다. 라인을 보류하면 진행 중인 Action을 취소하며, 모사 적재는 이미 시작한 Pod를 랙에 올린 뒤 중단합니다.

장비 도착 후에는 Pod가 계속 랙에 남습니다. 이번 제안 범위에는 하역이 없으므로 자동으로 다음 운반을 시작하거나 장비 재고를 늘리지 않습니다. 다시 시연하려면 새 개발 DB로 API를 실행합니다.

## 같은 PC에서 실행

아래 명령은 `~/FAB-Backup-Runner`에서 실행합니다. API, 모사 장치, 브리지, Isaac Sim을 각각 별도 터미널에서 실행하세요.

**터미널 1 · API**

```bash
cd "$HOME/FAB-Backup-Runner/app/backend"
uv run fastapi dev --port 8000
```

기본 DB는 `tmp/fabflow/practice.sqlite3`입니다. 반복 시험은 `FAB_DB="$(mktemp --suffix=.sqlite3)" uv run fastapi dev --port 8000`으로 별도 DB에서 시작할 수 있습니다. [관제 화면](http://127.0.0.1:8000/) · [API 문서](http://127.0.0.1:8000/docs)

**터미널 2 · ROS 2 인터페이스 빌드와 모사 장치**

```bash
cd "$HOME/FAB-Backup-Runner"
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=151 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros_build="/tmp/fabflow-practice-$UID"
colcon --log-base "$ros_build/log" build --base-paths src/fab_interfaces \\
  --build-base "$ros_build/build" --install-base "$ros_build/install" &&
source "$ros_build/install/setup.bash" &&
/usr/bin/python3 app/backend/mock_devices.py
```

**터미널 3 · 브리지**

```bash
cd "$HOME/FAB-Backup-Runner"
source /opt/ros/jazzy/setup.bash
source "/tmp/fabflow-practice-$UID/install/setup.bash"
export ROS_DOMAIN_ID=151 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export FAB_URL=http://127.0.0.1:8000
/usr/bin/python3 app/backend/bridge.py
```

**터미널 4 · Isaac Sim**

```bash
cd "$HOME/FAB-Backup-Runner"
env -u PYTHONPATH -u PYTHONHOME -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH \\
  ROS_DOMAIN_ID=151 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DISTRO=jazzy \\
  RMW_IMPLEMENTATION=rmw_fastrtps_cpp \\
  LD_LIBRARY_PATH="$HOME/isaacsim/exts/isaacsim.ros2.bridge/jazzy/lib" \\
  "$HOME/isaacsim/python.sh" isaacpjt/scenarios/fabflow_scene.py
```

Isaac Sim 장면은 기존 내비게이션 목표 파일에서 `s3`와 `tool1` 좌표를 읽고, ROS 2 관제 상태를 세션 레이어에 표시합니다. 원본 USDA와 로봇 에셋 파일은 저장하지 않습니다. 실제 Nav2 이동과 비전·집기 서버를 사용하려면 모사 장치를 내리고 같은 Action 계약을 제공하는 실행 노드를 연결합니다. 실제 정차 정밀도와 픽앤플레이스 성공 여부는 별도 검증이 필요합니다.
