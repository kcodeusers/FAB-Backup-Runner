# 최종 통합 실행 (`ros2 launch`)

최종 통합의 공식 실행 진입점은 `launch/fab.launch.py` 하나다. 관제 API, AMR 브리지, Isaac, FBR 주행, 손목 비전의
설정 · 시작 순서 · 준비 확인 · 종료를 이 파일이 정한다. 저장소 루트에서 실행한다.

```bash
source /opt/ros/jazzy/setup.bash
export FAB_IFACE="$PWD/install-python"      # fab_interfaces overlay (src/fab_interfaces/README.md 의 빌드)
ros2 launch launch/fab.launch.py --show-args
```

## 역할 (`role`)

| role | 하는 일 | 끝나는 조건 |
|---|---|---|
| `all` (기본) | 한 PC 에서 관제 API -> API 준비 확인 -> Isaac · 팔 실행기 · FBR 주행 · 비전 · AMR 브리지 | 관제 API 또는 Isaac 실행이 끝나거나 Ctrl+C |
| `control` | 관제 노트북: 관제 화면 + 런처(`app/launcher/ctl_launcher.py`). [시작] 을 누르면 관제 API | 런처가 끝나거나 Ctrl+C |
| `api` | 관제 API 만 | API 가 끝나거나 Ctrl+C |
| `isaac` | Isaac 노트북: `url` 의 관제 API 준비 확인 뒤 Isaac 쪽 전부 | Isaac 실행이 끝나거나 Ctrl+C |
| `bridge` | AMR 브리지 하나 (`amr:=amr_2`) | 브리지가 끝나거나 Ctrl+C |
| `ai` | AI · 주행 노트북: FBR 주행(설정은 Isaac 쪽이 토픽으로 알려 줌) + 손목 비전 + 카메라 화면 | 주행 실행기가 끝나거나 Ctrl+C |

Ctrl+C 한 번이면 그 PC 에서 launch 가 띄운 프로세스가 모두 내려간다.

관제 PC의 `PATH`에서 `uv`가 실행되어야 한다. 최초 실행 전에 저장소 루트에서 `uv sync --locked --project app/backend`를 실행하면 관제 의존성을 미리 설치할 수 있다.
관제 PC에서 MongoDB를 쓰려면 replica set을 먼저 시작하고 `app/backend/.env`에 연결 설정을 둔다.
`all`, `api`, `control` 역할이 같은 설정을 사용한다. [MongoDB 연결 설정](../app/backend/README.md#최종-통합에서-mongodb-연결)

`role:=all`의 3D 화면은 같은 ROS 도메인에서 AMR·팔·Pod·작업자 자세를 읽는다.
이 모드의 운전 시작과 종료는 launch가 관리한다. 화면의 **시작**과 **정지** 버튼을 사용하려면 `role:=control`을 선택한다.

## 자주 쓰는 명령

```bash
# 한 PC, AMR 1대 (기본값: full_site · low_resource · with_bridges, 도메인 150)
ros2 launch launch/fab.launch.py method:=H2C:yolo11s_pose

# 한 PC, AMR 4대, Isaac 화면 보기, 결과 폴더 지정
ros2 launch launch/fab.launch.py amrs:=4 gui:=true method:=H2C:yolo11s_pose output:=runs/fleet/시험1

# 설정만 만들고 점검 (Isaac 안 띄움)
ros2 launch launch/fab.launch.py role:=isaac amrs:=4 prepare_only:=true output:=/tmp/fab-prepare

# 노트북 셋: 관제(10.10.0.5) / Isaac / AI · 주행
ros2 launch launch/fab.launch.py role:=control api_host:=10.10.0.5                        # 관제 노트북
ros2 launch launch/fab.launch.py role:=ai                                                 # AI · 주행 노트북
ros2 launch launch/fab.launch.py role:=isaac url:=http://10.10.0.5:8000 \
    split_nav:=remote split_vision:=remote method:=H2C:yolo11s_pose                       # Isaac 노트북
```

Isaac 은 관제 화면에서 [시작]한 설정(로봇 대수 · 로봇당 Pod 수 · GUI)을 `/launcher/status` 에서 읽어
`amrs` · `capacity` · `gui` 를 자동으로 맞춘다(`match_control:=true` 기본). 값이 다르면 관제가 409 로 Isaac 을
거부하기 때문이다. 런처 없이 `role:=api` 로만 켠 관제면 launch 인자 그대로 쓴다. 끄려면 `match_control:=false`.
AI 노트북은 `robots:=auto`(기본)면 Isaac 이 알려 주는 주행 설정(`/fabflow/nav_config`)의 로봇으로 주행과 카메라 화면을
맞추고, 비전 서버는 Isaac 창구가 모든 로봇 요청을 보내는 하나(`FAB_VISION_AMR`, 기본 `amr_1`)만 띄운다.
예전처럼 로봇마다 비전 서버를 띄우려면 `robots:="1 2 3 4"`.

## 예전 명령 -> `ros2 launch`

예전 파이썬 입구(`python3 -B run/dual_trial.py api|bridge|isaac ...`)는 인자 · 기본값 그대로 계속 동작한다
(내부는 `src/fab_run/cli.py`). 아래 셸 스크립트는 `legacy_integration/` 으로 옮겼다(내용 그대로, 실행용 아님).

| 예전 명령 | 같은 일을 하는 명령 |
|---|---|
| `python3 -B run/dual_trial.py api --amrs N --full-site` | `ros2 launch launch/fab.launch.py role:=api amrs:=N` |
| `FAB_API_HOST=IP python3 -B run/dual_trial.py api` | `ros2 launch launch/fab.launch.py role:=api api_host:=IP full_site:=false` |
| `python3 -B run/dual_trial.py bridge --amrs N --amr amr_K` | `ros2 launch launch/fab.launch.py role:=bridge amrs:=N amr:=amr_K url:=http://관제:8000` |
| `python3 -B run/dual_trial.py isaac --amrs N --full-site [--prepare-only]` | `ros2 launch launch/fab.launch.py role:=isaac amrs:=N low_resource:=false gui:=true with_bridges:=false [prepare_only:=true]` |
| `FAB_URL=URL bash run/auto_fleet.sh --full-site --amrs 4` | `ros2 launch launch/fab.launch.py role:=isaac url:=URL amrs:=4` |
| `bash run/auto_fleet.sh ...` (FAB_FLEET_TRIAL · FAB_ARM_STATIONS · FAB_TOOL_PORTS · FAB_STATIONS 지정) | 같은 환경 변수 + `ros2 launch launch/fab.launch.py role:=isaac given_inputs:=true full_site:=false domain:=151 low_resource:=false with_bridges:=false gui:=true` |
| `FAB_DB=... FAB_STATIONS=... bash run/auto_api.sh` | 같은 환경 변수 + `ros2 launch launch/fab.launch.py role:=api given_inputs:=true domain:=151` |
| `bash isaacpjt/scenarios/integration_2nd/tools/full_run.sh --control 이름 [--gui]` | `ros2 launch launch/fab.launch.py role:=isaac amrs:=4 output:=isaacpjt/scenarios/integration_2nd/runs/fleet/이름 [gui:=true]` |
| `bash isaacpjt/scenarios/integration_2nd/distributed/laptop_ai.sh` | `ros2 launch launch/fab.launch.py role:=ai` (DOMAIN -> `domain:=`, VISION_DOMAIN -> `vision_domain:=`, ROBOTS -> `robots:=`, WORK -> `ai_work:=`, FAB_VISION_VIEW_PORT -> `view_port:=`) |
| `bash isaacpjt/scenarios/integration_2nd/distributed/laptop_nav.sh` | `role:=ai` 에 포함 (주행만 따로 띄우던 스크립트) |
| `FAB_VISION_PYTHON=.../vision_remote.sh` | `split_vision:=remote` (`distributed/vision_remote.py` 를 씀) |
| `FAB_SPLIT_NAV=remote` · `FAB_SPLIT_VISION=remote` | `split_nav:=remote` · `split_vision:=remote` |
| `FAB_AMR_CAPACITY=K` | `capacity:=K` |
| `python3 app/launcher/ctl_launcher.py --host H --port P [--ros]` | `ros2 launch launch/fab.launch.py role:=control api_host:=H api_port:=P [ros_telemetry:=true]` |

`FAB_` 로 시작하는 다른 스위치(예: `FAB_POD_WEIGHTS`, `FAB_CTL_RUN_S`, `FAB_NAV_HOLO`)는 예전처럼 환경 변수로 준다.

## 무엇이 바뀌었나 (동작은 같게)

- 실행 사슬: `dual_trial.py -> auto_api.sh -> api.sh -> env.sh`, `auto_fleet.sh -> run_control_trial.py -> run_integrated_trial.py`
  를 `src/fab_run/` 의 파이썬으로 옮겼다 (`cli.py` 입구, `fleet.py` Isaac 쪽 실행, `env.py` ROS · overlay 환경, `trial.py` 시험표).
- 실행기 파일을 실행 중에 바꿔 끼우던 것(shutil.copyfile 몽키패치)을 명시적 복사(`fleet.write_profile`)로 바꿨다.
- FBR 주행: 실행 중에 모듈을 덮어씌우던 `integration/fbr_nav_dual.py` + `fbr_nav_v2` 사본 대신 `src/dispatch` 에 합친 코드를
  `src/fab_run/nav.py` 가 띄운다.
- 실행기 <-> FBR: Nav2 호환 `navigate_to_pose` 액션 · 가짜 lifecycle `get_state` · `wait_for_nav2.py` 대신
  `/<ns>/fbr_nav/goto` FbrGoto 작업(`fab_interfaces`, 관제 DeviceJob 과 같은 전송)으로 목표 · 취소 · 결과를 주고받고,
  준비 확인은 `src/fab_run/wait_fbr.py` 가 한다. 도킹 · 이탈 · 팔 작업 허가 · 최종 `cmd_vel` 발행은 실행기 그대로.
- 정차표 · 팔 계획: 관제와 Isaac 이 같은 팔 계획 폴더(`isaacpjt/scenarios/integration_2nd/runs/stations_dual_home`)에서
  정차 좌표를 읽는다. Isaac 쪽의 정차 다시 맞추기(realign)는 확인만 하는 `check_stations` 로 바꿨다.
