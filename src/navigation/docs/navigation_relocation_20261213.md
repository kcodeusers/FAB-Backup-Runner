# AMR 동작 로직을 src/navigation으로 이전

2026-12-13 사용자 지시에 따른 저장소 경로 정리. 알고리즘/에셋 교체와 분리하고, 아래 경로만 바꿨다. 원본 Git 이력·실패 기록·동결 실행 profile/hash는 보존한다.

| 이전 경로 | 현재 경로 | 변경 |
|---|---|---|
| `isaacpjt/amr_arm/tests/` | `src/navigation/tests/` | Isaac Task/Controller·외부 Nav2/실행기·설정/검증 함께 이전 |
| `isaacpjt/amr_arm/scripts/motion_limiter.py`, `navigation_bridge.py` | `src/navigation/scripts/` | 단일 실제 구현 이전, 옛 경로 복사본/래퍼 없음 |
| `run_asset.py`, `ros2_io.py`, 관련 제한기 검사·PLAY 진단 | `src/navigation/scripts/` | 이전 기능 보존, 현재 GT 시험과 동시 실행 안 함 |
| AMR 주행·도킹·검증 docs/evidence | `src/navigation/docs/` | 현재 명령/링크만 변경, 동결 이력 내용 유지 |
| USD·원본 레이어·메시·센서·config/robot,joints,sensors | `isaacpjt/amr_arm/` 유지 | 에셋/물리 설정 변경 없음 |

`navigation_base.py`의 script import, 시험 런처의 실행/설정/해시 경로, 이전 센서 런타임의 에셋 root와 제한기 검사 config root만 고쳤다. 원래 폴더 깊이를 유지해 `--team-root`와 로봇·FAB 참조 경로는 같은 실제 파일을 가리킨다. L6 Task/Controller·L5 reset, Nav2/ActionClient·도킹·이탈 제어 계산은 이 경로 정리에서 바꾸지 않는다.

`src/dispatch/fbr_nav/README.md`와 `src/dispatch/isaac_control/isaac_nav.py`의 예전 실행 경로 설명 한 곳씩만 현재 위치로 바꿨다. 배차/회피/관제 구현은 그대로다. 공통 메시지나 팔 구현 변경은 없다. main의 `app/navigation`도 보존한다.

## 충돌 방지와 검증 범위

- 옛 에셋 폴더에 별도 ROS 발행자나 바퀴 제어 wrapper를 남기지 않는다. 현재 시험은 src/navigation의 단일 실행 경로만 사용한다.
- 이전 센서 런타임 `scripts/run_asset.py`/`ros2_io.py`는 기존 기능·소스 보존용이며 기본 GT 시험에서 자동으로 시작하지 않는다. 센서 기반 실행 검증은 별도다.
- `front_round1_gui`는 **이전 전 경로**에서 실제 팹 왕복/도킹3회·정차 유지·지도 SAT/접촉 검증을 통과했다. DDS 관측자는240초 wall 제한으로 완료 사건 전에 종료됐으므로 완료 사건 전달을 검증한 회차로 확대하지 않는다. 런처 세션143과 별도로 실행기/Isaac 종료0을 보존한다.
- `front_round2_headless`는 사용자 경로 이전 요청에 따라 중간에 안전 중지한 회차다. 동작 실패/성공으로 집계하지 않고 interruption.json을 보존한다.
- 이전 후 시험 결과는 별도 회차로 기록한다. 이전 전 성공을 새 경로 실행 성공으로 대체하지 않는다.

## 재실행·공유

[src/navigation README](../README.md)의 명령을 따른다. 에셋 원점·외곽·도킹 좌표·허용 오차·토픽/TF와 simulator_ground_truth 구분은 경로 변경에서 유지한다. 과거 해시의 옛 파일 경로는 당시 provenance이며, 현재 파일은 [이전 manifest](evidence/navigation_relocation_20261213.json)로 찾는다.

PR 생성은 최신 main rebase/로컬 검증 후 사용자의 확인을 받은 다음 진행한다.
