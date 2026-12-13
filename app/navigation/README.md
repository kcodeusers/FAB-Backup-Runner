# 기물 이름으로 이동

`AMR기능`의 Nav2·Isaac·센서 코드를 이 폴더 안에 가져온 단일 로봇 실행 구성입니다.
다른 폴더의 설정과 에셋은 변경하지 않습니다. `AMR기능` 원본 폴더가 없어도 실행되며,
에셋은 이 저장소의 `isaacpjt`에서 읽습니다.

## 실행

Ubuntu / ROS 2 Jazzy / Nav2 / RViz / Isaac Sim 5.1이 필요합니다.
저장소 루트에서 첫 번째 터미널에 실행합니다.

```bash
# 기본 설치 위치가 ~/isaacsim이면 환경 변수 생략 가능
FAB_ISAAC_SIM=/path/to/isaacsim ./app/navigation/run_sim.sh
```

Isaac에서 센서와 차체 위치가 발행되고 Nav2가 준비되면 두 번째 터미널에서:

```bash
./app/navigation/go_to.sh s1
./app/navigation/go_to.sh tool1
# 한 번에 하나씩 이동합니다. 도착 결과를 확인한 뒤 다음 명령을 입력하세요.
```

이름을 반복 입력하려면:

```bash
./app/navigation/go_to.sh --interactive
# s1 입력 → 이동 결과 → tool1 입력 → 이동 결과 → q 입력으로 종료
```

조회는 Isaac 실행 없이도 가능합니다.

```bash
python3 app/navigation/scripts/go_to.py --list
python3 app/navigation/scripts/go_to.py --dry-run tool1
```

`s1`–`s8`, `tool1`–`tool5`를 지원하며 대소문자와 앞뒤 공백을 정리합니다.
잘못된 이름은 이동 명령을 보내지 않고 거절합니다.
목표의 map 좌표 및 방향을 `/navigate_to_pose` Action으로 전달합니다.
도착은 Nav2의 성공 결과로 판단하며 거절·실패·취소를 도착으로 보고하지 않습니다.
`Ctrl+C` 또는 `--timeout 600` 초과 시 취소를 요청합니다.
취소 확인을 받지 못하면 RViz에서 정지 여부를 확인해야 합니다.

기본 DDS 도메인은 기존 AMR기능과 같은 `ROS_DOMAIN_ID=50`입니다.
변경하려면 두 터미널 모두 같은 값을 지정하세요. Isaac Python과 시스템 ROS Python의
라이브러리 환경을 분리합니다. Isaac 경로는 `FAB_ISAAC_SIM`, 에셋 경로는
`run_sim.sh --assets /path/to/isaacpjt`로 지정할 수 있습니다.

## 좌표와 기존 안전 설정

사용자 요청에 따라 기물 앞 **0.8m 접근 좌표를 그대로 유지**했습니다.
`maps/fabmover_map_named_goals.json`의 `goals`가 이름 이동의 좌표 원본입니다.
`maps/fabmover_map_named_objects.json`은 영역·중심과 접근 좌표를 함께 담고 있습니다.
이동에는 기물 내부의 `center_xy_m`을 사용하지 않습니다.

**기존 global costmap의 robot_radius=1.4m와 0.8m 접근 위치가 충돌합니다.**
따라서 명령 전달 기능을 구현했더라도 Nav2가 경로를 찾지 못하거나 도착 전에 정지할 수 있습니다.
안전 반경·footprint·센서 장애물 정지 조건은 변경하지 않았습니다.
해당 거리의 실제 도착 가능성 및 정밀 도킹은 별도로 조율해야 합니다.
이 기능은 팔 동작, Pod 운반 배차 또는 정밀 도킹을 실행하지 않습니다.
현재 백엔드의 시간 기반 모사 배차와도 별도로 동작하므로 동일한 Nav2를 다른 제어기로
동시에 조작하지 마세요.

## 구성

```text
app/navigation/
  run_sim.sh                     # Nav2·RViz와 Isaac 실행
  go_to.sh                       # 시스템 ROS 환경에서 기물 이름 이동
  fabmover_nav2.launch.py         # 이 폴더의 설정·지도 연결
  config/                        # 원본 AMR기능 Nav2 YAML·BT·RViz 설정 그대로
  maps/                          # 새 이름 지도, 이름·좌표, 접근점 이미지
  scripts/
    fabmover_navigation.py        # 기존 센서·바퀴 제어, 저장소 에셋 경로 연결
    fabmover_rviz.py              # 기존 TF·LiDAR·카메라·속도 ROS 연결
    stations.py                  # 이름 → 접근 좌표
    go_to.py                     # CLI 및 반복 입력
    nav_client.py                # Nav2 Action 및 실행 결과·취소 처리
  tests/                         # 좌표 계약 및 실제 ROS Action 전송 검증
```

원본 실행기의 두 번째 왕복 로봇은 이 단일 로봇 실행 경로에서 제외했습니다.
저장소의 기본 팹 USD에는 해당 로봇과 `fabmover_patrol.json`이 없으므로,
존재하지 않는 설정을 요구하지 않도록 했습니다. 장면과 로봇 USD 파일은 수정하지 않습니다.
원본의 충돌 감지·카메라·LiDAR와 바퀴 속도 제어는 유지했습니다.

## 검증

```bash
python3 -m unittest discover -s app/navigation/tests -p test_stations.py -v
# 실제 ROS 전송을 사용하지만 가짜 Nav2 서버이며 로봇을 움직이지 않습니다.
source /opt/ros/jazzy/setup.bash
ROS_DOMAIN_ID=137 ROS_LOCALHOST_ONLY=1 python3 -m unittest discover -s app/navigation/tests -p test_nav_action.py -v
```

실제 Isaac + Nav2 주행 성공 검증은 별도로 필요합니다. 가짜 Action 서버의 성공은
실제 경로 생성이나 물리 이동 성공을 의미하지 않습니다.
