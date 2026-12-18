# fab_interfaces

이동, 적재, 하역, FBR 주행 목표에 필요한 Python 데이터와 ROS 2 통신을 제공하는 `ament_python` 패키지다. `fab_interfaces.action`에서 `DeviceJob`, `LoadPods`, `UnloadPods`를 가져오며 데이터의 필드 이름은 기존 운반 코드와 같다.

| 작업 | 기본 경로 예시 |
| --- | --- |
| 이동 | `/fabflow/amr_1/run_job` |
| 적재 | `/fabflow/amr_1/load` |
| 하역 | `/fabflow/amr_1/unload` |
| FBR 주행 목표 (`FbrGoto`, 실행기 -> FBR) | `/amr_01/fbr_nav/goto` |

각 기본 경로에 아래 서비스와 토픽이 생긴다.

| 접미사 | ROS 타입 | 역할 |
| --- | --- | --- |
| `/_fab_job/goal` | `rcl_interfaces/srv/SetParametersAtomically` | 작업 요청과 수락 여부. `fab_job` 문자열 값에 전송 ID와 목표 JSON을 전달한다. |
| `/_fab_job/cancel` | `rcl_interfaces/srv/SetParametersAtomically` | 같은 전송 ID에 대한 취소 요청과 접수 여부 |
| `/_fab_job/status` | `std_msgs/msg/String` | 전송 ID별 피드백 JSON |
| `/_fab_job/result` | `rcl_interfaces/srv/SetParametersAtomically` | 같은 전송 ID의 종료 결과 조회 |

서비스는 표준 ROS 메시지 형식을 사용하며 ROS 파라미터를 변경하지 않는다. 취소 접수와 실제 종료는 각각 확인한다. 클라이언트는 목표 수락 응답의 확인 키로 종료 결과 서명을 검증한다. 조회 응답이 없으면 같은 전송 ID의 결과를 다시 요청하며 목표를 다시 실행하지 않는다. 서버는 살아 있는 동안 최근 종료 결과 256개를 보관한다. 브리지와 주행·팔 서버는 이 작업 통신을 함께 사용해야 한다. Nav2의 `NavigateToPose`와 기존 Isaac 팔 명령·상태 토픽은 기존 연결을 사용한다.

## 노트북에서 빌드

기존 설치 경로와 겹치지 않는 overlay를 사용한다. 전에 `install/setup.bash`를 읽은 터미널을 쓰고 있다면 새 터미널에서 시작한다.

```bash
source /opt/ros/jazzy/setup.bash
colcon --log-base log-python build --base-paths src --packages-select fab_interfaces \
  --build-base build-python --install-base install-python --symlink-install
export FAB_IFACE="$PWD/install-python"
source "$FAB_IFACE/setup.bash"
python3 -c 'from fab_interfaces.action import DeviceJob, LoadPods, UnloadPods'
```

Isaac과 AMR 브리지 터미널에서 모두 동일한 `FAB_IFACE`와 ROS 도메인을 사용한다. 준비된 서비스와 토픽은 `ros2 service list --include-hidden-services`와 `ros2 topic list --include-hidden-topics`에서 `_fab_job` 경로로 확인할 수 있다.

예전 1차 통합, 2-AMR 관제, 단일 주행 백엔드 런처도 같은 overlay를 사용한다. 런처는 `FAB_IFACE`를 우선 읽고, 지정하지 않으면 저장소의 `install-python`을 선택한다. 일반 Nav2 주행 시험에는 작업용 overlay가 필요하지 않다. 전체 모사 실행은 기존처럼 `run/mock_devices.sh`가 만드는 임시 overlay를 사용한다.
