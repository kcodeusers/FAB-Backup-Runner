# 이전 통합 실행 파일 보관

최종 통합을 `ros2 launch launch/fab.launch.py` 하나로 옮기면서(2026-12-18) 저장소 안에서 더 이상 부르는 곳이 없어진
실행 파일을 원래 하위 경로 그대로 옮겨 둔 곳이다. 내용은 고치지 않았고, 여기서 실행하는 용도가 아니다
(상대 경로가 원래 위치 기준). 같은 일을 하는 새 명령은 [launch/README.md](../launch/README.md) 의 대응표에 있다.

| 파일 | 대신하는 것 |
|---|---|
| `run/auto_api.sh` | `src/fab_run/cli.py api` (`role:=api`, 정차표를 직접 줄 때 `given_inputs:=true`) |
| `run/auto_fleet.sh` | `src/fab_run/cli.py isaac --low-resource --with-bridges` (`role:=isaac`) |
| `isaacpjt/scenarios/integration_2nd/tools/run_control_trial.py` | `src/fab_run/fleet.py` |
| `isaacpjt/scenarios/integration_2nd/distributed/laptop_ai.sh` | `role:=ai` |
| `isaacpjt/scenarios/integration_2nd/distributed/laptop_nav.sh` | `role:=ai` 의 주행 부분 (`distributed/nav_remote_runner.py`) |
| `isaacpjt/scenarios/integration_2nd/distributed/vision_remote.sh` | `isaacpjt/scenarios/integration_2nd/distributed/vision_remote.py` (`split_vision:=remote`) |
