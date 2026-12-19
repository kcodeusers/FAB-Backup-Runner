# 직접 실행 명령 (저장소 루트에서 실행)

모든 명령은 이 폴더에서, 터미널마다 하나씩 실행합니다. 스크립트가 경로·ROS_DOMAIN_ID(151)를 알아서 맞춥니다.

## A. 장애물 회피 + AMR 2대 충돌 방지 (Isaac Sim)

```bash
./run/isaac_executor.sh          # 터미널 1: "AMR 2대 준비" 뜰 때까지 대기
./run/avoid_test.sh 1            # 터미널 2: 교차 1구간 (3 = 3구간)
```

- 테스트 끝날 때까지 Isaac 창을 닫지 마세요. 창을 닫으면 실행기가 종료되어 남은 구간은 FAIL로 찍힙니다.
- 테스트는 한 번에 하나만. 두 터미널에서 동시에 avoid_test를 돌리면 명령이 섞여 간격·카운터가 엉터리가 됩니다.
- 센서 비교: `AVOID=lidar ./run/isaac_executor.sh` (lidar / vision / fusion / off)
- 창에서 `/World/NavObstacles` 아래 큐브를 로봇 길로 끌어다 놓으면 바로 우회 경로를 다시 짭니다.

## B. 통합 관제 시스템 (main 관제 + 핫 랏 AI 배차)

```bash
./run/api.sh                     # 터미널 1: 화면 http://127.0.0.1:8000
./run/mock_devices.sh            # 터미널 2: 인터페이스 빌드 + AMR 모사 장치
./run/bridge.sh                  # 터미널 3: API <-> ROS 2 브리지
./run/fabflow_scene.sh           # 터미널 4 (선택): Isaac 연습 팹 상태 표시
```

- AI 배차(핫 랏 우선): 터미널 1을 `FAB_POLICY=ai FAB_HOT_PODS=pod_03 ./run/api.sh` 로 실행
- 진행 확인: `curl -s http://127.0.0.1:8000/api/control/overview`
- 흐름: 스토커(s3) 이동 → 적재(S3/S4) → tool1 이동 → `arrived_loaded`. 하역은 범위 밖이라 1건 운반 후 멈춥니다. 다시 하려면 api.sh 재실행(새 DB).
- A의 회피 실행기와 B의 fabflow_scene.sh는 둘 다 Isaac을 띄우므로 동시에 켜지 마세요.

끄기: 각 터미널에서 Ctrl+C.

## C. Isaac 없이 회피 테스트 재현 (빠른 회귀 확인)

```bash
cd src/dispatch && python3 -m sim.isaac_replay --legs 3 --t0 2 4 6 8   # avoid_test 3구간을 명령 시각별로
```

## D. 유선 연결로 dual 자동 운반 한 건 시험하기

두 PC에서 같은 커밋을 사용한다. 아래의 `10.10.0.3`은 관제 PC의 유선 IP다.
`dual_trial.py`가 각 체크아웃의 지도·관제·주행·팔 입력을 읽어
`s1 / Slot_5 → tool3 → d1 / Slot_5` 시험 설정을 생성한다.
두 PC의 실행용 `python3`에 PyYAML과 NumPy가 필요하다.

관제 PC에서 실행한다.

```bash
FAB_API_HOST=10.10.0.3 python3 -B run/dual_trial.py api
```

Isaac PC에서는 [Python ROS 인터페이스](../src/fab_interfaces/README.md#노트북에서-빌드)를
`install-python`에 빌드하고 [비전 환경](../src/vision/pod_vision/ENV.md#만드는-법)을 준비한다.
두 실행 명령은 각각 새 터미널에서 실행한다. `FAB_ISAAC_SIM`의 기본값은 `~/isaacsim`이다.

```bash
curl -fsS http://10.10.0.3:8000/api/control/overview
FAB_URL=http://10.10.0.3:8000 python3 -B run/dual_trial.py bridge
```

```bash
FAB_URL=http://10.10.0.3:8000 python3 -B run/dual_trial.py isaac --prepare-only
FAB_URL=http://10.10.0.3:8000 python3 -B run/dual_trial.py isaac
```

Isaac과 브리지의 기본 ROS 도메인은 150이다. 1대 시험도 `s1 / Slot_5`를 빈 칸으로 시작한다.
새 DB로 시험할 때는 관제에 AMR과 재고 편집이 연결된 후 **Pod 추가**로 시험 Pod를 넣는다.
기존 DB의 재고를 이어서 시험할 때는 관제에서 저장 재고 복원을 승인한다.
`d1` 접근점은 기존 후진 도킹 거리를 적용한 시험값이다. 실제 도킹과 하역은 Isaac에서 확인한다.


## E. 듀얼 팹 전체 자동 운반 시험

`--full-site`는 미완 스토커 `s1~s8`, 공정 장비 `tool1~tool8`, 완료 스토커 `d1~d5`를
연결한다. 각 스토커의 `Slot_0`~`Slot_7`에서 재고를 추가·제거할 수 있다. 작업 좌표는 각 열의 팔 계획과
기존 1.2m 접근 거리에서 가져온다. `s5`와 `d2`를 포함한 모든 스토커에 4개 열의 팔 계획을 연결해
미완 스토커 8칸에서 집고 완료 스토커 8칸에 내려놓을 수 있다.
`tool5`의 투입·배출은 각각 `IO1`, `IO0`이다.

관제와 Isaac 실행에 같은 커밋, `--full-site`, `--amrs 2`를 사용한다.
새 시험에서는 전용 DB와 빈 장면을 함께 시작한 뒤 관제의 재고 편집으로 Pod를 추가한다.
`FAB_DB`를 생략하면 `~/.local/state/fabflow/dual-full-2amr.sqlite3`를 재사용한다.
`XDG_STATE_HOME`이 있으면 그 아래 `fabflow` 디렉터리를 사용한다. 기존 시험을 이어갈 때는
기존 DB 경로를 `FAB_DB`로 지정한다.

```bash
# 관제 PC (현재 가동 중인 DB와 별도의 경로를 사용)
FAB_DB="$PWD/fab-dual-full-test.sqlite3" FAB_API_HOST=10.10.0.3 \
  python3 -B run/dual_trial.py api --amrs 2 --full-site
```

```bash
# Isaac PC의 첫 번째 브리지 터미널
FAB_IFACE="$PWD/install-python" FAB_URL=http://10.10.0.3:8000 \
  python3 -B run/dual_trial.py bridge --amrs 2 --amr amr_1
```

```bash
# Isaac PC의 두 번째 브리지 터미널
FAB_IFACE="$PWD/install-python" FAB_URL=http://10.10.0.3:8000 \
  python3 -B run/dual_trial.py bridge --amrs 2 --amr amr_2
```

```bash
# Isaac PC의 Isaac 터미널
FAB_IFACE="$PWD/install-python" FAB_URL=http://10.10.0.3:8000 \
  python3 -B run/dual_trial.py isaac --amrs 2 --full-site --prepare-only
FAB_IFACE="$PWD/install-python" FAB_URL=http://10.10.0.3:8000 \
  python3 -B run/dual_trial.py isaac --amrs 2 --full-site
```

AMR 두 대와 장비 8곳, 재고 편집이 온라인으로 표시되면 서로 다른 미완 스토커에 시험 Pod를 하나씩 추가한다.
관제가 가용 장비와 완료 스토커를 선택한다. 투입 후 배출 이벤트와 회수 작업 ID를 확인하고,
완료 스토커의 실제 하역 확인 뒤 관제에서 해당 Pod의 최종 칸을 확인한다.

### 경량 Isaac과 관제 브리지 한 번에 실행

최종 통합의 공식 실행 진입점은 `ros2 launch launch/fab.launch.py`다 ([launch/README.md](../launch/README.md)).
관제 운전은 `src/fab_run/fleet.py`에서 2차 Isaac 팔 실행기와
공유 FBR 주행 노드를 띄운다. 기존 관제 API, 정차표, 재고 DB와 AMR 브리지 명령을 사용한다.

관제 PC에서는 쓰던 DB와 같은 설비 범위, 같은 AMR 대수로 API를 실행한다. Isaac PC에서는
`FAB_URL`에 관제 PC 주소를 지정하고 아래 명령을 실행한다.

```bash
ros2 launch launch/fab.launch.py role:=isaac url:=http://10.10.0.3:8000 amrs:=4
# 같은 일 (예전 run/auto_fleet.sh): FAB_URL=http://10.10.0.3:8000 python3 -B run/dual_trial.py isaac --low-resource --with-bridges --full-site --amrs 4
```

이 명령은 Isaac GUI 없이 실행한다. 2차 통합의 `FAB_CAM_SHOT_ONLY` 방식으로 손목 카메라는
촬영 단계에서만 갱신하고, 비전 모델은 한 프로세스에서 공유한다. 기존 도킹 장애물 검사는
FBR이 발행한 코스트맵을 사용한다. 관제가 실행 중에 배차하며, FBR의 이동 목표 작업 서버(`/<ns>/fbr_nav/goto`)가
준비되면 같은 관제 주소에 AMR별 브리지를 하나씩 띄운다. 화면이 필요하면 `--gui`를
붙인다. `--prepare-only`로 설정을 점검할 수 있다. 두 실행 방식의 브리지가 같은 AMR을
맡지 않도록 이 명령을 쓰기 전에 해당 AMR의 기존 브리지를 종료한다.

`full_run.sh`로 실행하는 팀원은 레포 루트에서 `--control`을 지정한다.

```bash
FAB_URL=http://10.10.0.3:8000 METHOD=H2C:yolo11s_pose \
  bash isaacpjt/scenarios/integration_2nd/tools/full_run.sh --control 시험1 --gui
```

관제의 `--full-site --amrs 4` 설정에 맞춰 실행되고, AMR 브리지 4개가 함께 시작된다.
주행 중 장애물로 정차하면 차체가 멈춘 뒤 들어온 FBR 속도 명령을 사용한다. 주행 허가와
코스트맵 제동 검사를 통과하면 재출발한다.
팔은 `[-180, -90, -90, 90, -90, 0]°` 주행 자세에서 시작한다. 관제 정차점과 좌표가
관제 정차표와 Isaac 팔 작업은 같은 `stations_dual_home` 팔 계획에서 정차 좌표를 읽는다.
결과 경로는 `isaacpjt/scenarios/integration_2nd/runs/fleet/시험1`이다. `WALL`을 주면
실행 시간 상한을 초 단위로 설정한다. 시험 중 수행할 작업은 관제에서 배정한다.

### 관제와 Isaac 재시작 후 재고 및 운반 복구

라인을 일시정지하고 이전 Isaac과 해당 브리지를 종료한다. 관제는 같은 DB를 사용하고, 새 Isaac은
같은 정차표와 AMR 구성으로 시작한다. 화면의 **이전 Isaac 종료 확인 · 재고 및 운반 복구**를 누른다.
새 장면이 스토커와 AMR 랙의 Pod ID를 확인하면 기존 운반을 같은 AMR의 새 브리지에 인계한다.
적재 확정 전 작업은 스토커 접근부터, 적재가 확정된 작업은 랙을 복원한 뒤 목적지 접근부터 이어간다.
새 브리지가 연결되면 화면에서 **운전 재개**를 누른다.

적재·하역 실패, 가공 중인 장비, 대기 중인 재고 변경은 먼저 결과를 대조해야 한다.
복원 결과가 어긋나면 화면에 사유가 표시되고 라인은 보류된다.

빈 장면에 Pod를 넣을 때는 **Pod 추가**를 사용한다. **기존 Pod 위치만 등록**은
해당 칸에 이미 있는 Pod의 실제 ID를 입력한다. 두 경우 모두 Isaac의 확인 뒤 DB에 반영된다.

1차 통합에서 전체 설정의 Isaac 검증은 S1 접근까지 진행됐다. 후진 도킹 중 기존 LiDAR 제동 검사가
점유 셀을 감지해 목표 약 0.445m 앞에서 정지했다. 기존 주행 외곽을 최종 도킹 자세에
적용한 정적 지도 검사에서도 정차점 21곳 가운데 20곳에서 점유 셀과 외곽이 겹쳤다.
전체 설정을 운용하기 전에 팔 작업이 가능한 도킹 자세와 로봇 외곽·설비 간격을 함께
확인해야 한다. 기존 제동 검사는 유지한다.

## AMR 대수 설정

관제, Isaac, 각 브리지에 같은 `--amrs N`을 지정한다. 관제와 Isaac에 `--full-site`를 지정하면 미완 스토커 8곳, 완료 스토커 5곳, 장비 8곳을 연결한다. 브리지는 `--amr amr_1`부터 `--amr amr_N`까지 로봇별로 하나씩 실행한다. Isaac은 지도의 빈 공간을 기준으로 시작점을 생성하므로 실제 배치 가능한 수는 이 지도의 여유 공간에 따라 달라진다.

```bash
python3 -B run/dual_trial.py isaac --full-site --amrs 16 --prepare-only
```
