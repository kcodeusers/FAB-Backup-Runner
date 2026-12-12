# FabFlow ROS 2 관제

Robo_Shot의 **웹 UI → FastAPI·DB ← HTTP 폴링 브리지 → ROS 2 Action** 구조를 FabFlow에 적용한 모사 관제입니다. 기존 FabFlow의 스토커 → Tool 1 → Tool 2 → Tool 3 → 출하 버퍼 순서, Pod 8개, OHT 1대, AMR 2대와 도착 자리 예약 규칙을 사용합니다. 로컬 저장은 SQLite로 구성했습니다.

## 실행

Ubuntu, ROS 2 Jazzy, colcon, uv, Python 3.12 및 Isaac Sim 5.1을 사용합니다. 아래 예시는 관제와 Isaac Sim을 같은 PC에서 실행합니다. 클론 경로가 다르면 각 터미널의 첫 줄을 해당 경로로 바꾸세요. [백엔드](../../app/backend/README.md) · [프론트엔드](../../app/frontend/README.md)

### 터미널 1 · API

```bash
cd "$HOME/FAB-Backup-Runner/app/backend"
uv run fastapi dev
```

[관제 화면](http://127.0.0.1:8000/)과 [API 문서](http://127.0.0.1:8000/docs)를 확인합니다. 개발 DB는 `tmp/fabflow/dev.sqlite3`입니다. 기존 테스트가 출하 완료된 경우 관제 서버를 정지한 뒤 `FAB_DB="$(mktemp --suffix=.sqlite3)" FAB_SPEED=15 uv run fastapi dev`로 새 테스트를 시작할 수 있습니다. 기존 DB는 보존됩니다.

### 터미널 2 · ROS 2 모사 장치

```bash
cd "$HOME/FAB-Backup-Runner"
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=151 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros_build="/tmp/fabflow-ros-$UID"
colcon --log-base "$ros_build/log" build --base-paths src/fab_interfaces \
  --build-base "$ros_build/build" --install-base "$ros_build/install"
source "$ros_build/install/setup.bash"
python3 app/backend/mock_devices.py
```

### 터미널 3 · 관제 브리지

```bash
cd "$HOME/FAB-Backup-Runner"
source /opt/ros/jazzy/setup.bash
source "/tmp/fabflow-ros-$UID/install/setup.bash"
export ROS_DOMAIN_ID=151 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export FAB_URL=http://127.0.0.1:8000
python3 app/backend/bridge.py
```

API를 다른 포트에서 실행했다면 `FAB_URL`도 같은 포트를 사용합니다.

### 터미널 4 · Isaac Sim USD 장면

```bash
cd "$HOME/FAB-Backup-Runner"
env -u PYTHONPATH -u PYTHONHOME -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH \
  ROS_DOMAIN_ID=151 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DISTRO=jazzy \
  RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
  LD_LIBRARY_PATH="$HOME/isaacsim/exts/isaacsim.ros2.bridge/jazzy/lib" \
  "$HOME/isaacsim/python.sh" isaacpjt/scenarios/fabflow_scene.py
```

마지막에 `--headless`를 붙이면 화면 없이 테스트할 수 있습니다. [관제 상태 API](http://127.0.0.1:8000/api/control/overview)의 `isaac_online: true`로 heartbeat를 확인하고, Isaac 터미널에서 첫 상태 반영과 AMR 이동 로그를 확인합니다.

| 관제 ID | USD 에셋 |
|---|---|
| 스토커 | `STK_CMOS` |
| Tool 1 → 2 → 3 | `NPE30` → `NPE40` → `DWS41` |
| 출하 | `Conveyor/Out/Seg1` |
| AMR 1·2 | `AMR1`, `AMR2`와 각 `TrayAnchor` |
| OHT 1 | `/World/OHT/V00` 차량 모델 |
| Pod 8개 | USD의 `FOUP_In0` 모델을 세션에 각각 참조 |

USD 장면은 읽어 오고 이동·상태 표시는 세션 레이어에만 적용합니다. AMR은 관제 진행률에 따라 시연 경로를 보간하고, 운반 중인 FOUP는 해당 AMR 트레이에 놓습니다. 이 테스트의 이동은 시간 기반 시각화입니다. Nav2 주행과 로봇팔 픽앤플레이스는 별도 연동입니다.

### 공정별 테스트 재고 조절

공정 흐름 카드의 **+1**은 해당 단계에 테스트 Pod 한 개를 넣고, **−1**은 작업에 배정되지 않은 Pod 한 개를 제거합니다. 스토커·출하 버퍼는 각각 8개, Tool 1~3은 각각 4개까지 표시합니다. 진행 중 운반이 예약한 도착 자리도 한도에 포함됩니다. 장비에 직접 추가한 Pod는 미가공으로 들어갑니다. 장비는 한 번에 한 건씩 가공하고, 목적지 투입 자리가 비워질 때 다음 자동 운반을 배정합니다.

병목을 재현할 때는 라인을 잠시 보류한 뒤 공정 카드에서 물량을 배치합니다. 예를 들어 Tool 2에 재고를 넣고 Tool 2 시험 장애를 켜면 앞 단계가 막히는 모습을 볼 수 있습니다. 장애를 해제하면 가공을 재개하며, 필요하면 작업에 배정되지 않은 대기 재고를 **−1**로 제거할 수 있습니다.

재고 편집은 `POST /api/inventory/stages/{location}/adjustments`에 `{"delta":1}` 또는 `{"delta":-1}`을 보냅니다. FastAPI가 SQLite에 반영한 후 다음 브리지 폴링에서 상태를 발행하고, Isaac Sim 장면은 ID를 기준으로 USD 세션의 FOUP 프림을 추가하거나 제거합니다. 이후 Isaac Sim에서 편집하는 기능을 붙일 때도 이 API에 요청하면 동일한 재고와 배정 검증을 사용할 수 있습니다. 현재 장면의 수동 편집은 관제 DB에 반영되지 않습니다.

### OHT 일반 반송과 AMR 선제 보충

| 다음 공정 | 물량을 회수하는 곳 | 기본 반송 |
|---|---|---|
| Tool 1 | 스토커 | OHT |
| Tool 2 | Tool 1의 완료 Pod 임시 보관 구역 | OHT |
| Tool 3 | Tool 2의 완료 Pod 임시 보관 구역 | OHT |
| 출하 | Tool 3의 완료 Pod 임시 보관 구역 | OHT |

OHT가 가용하면 일반 반송에 우선 배차합니다. OHT가 이미 운반 중이면 **현재 운반 잔여 시간 + 다음 OHT 운반 시간**을 다음 도착 예상으로 사용합니다. AMR이 먼저 도착할 수 있고 그 전에 공정의 미가공 재고가 소진될 것으로 예상될 때, 가장 먼저 부족해질 공정으로 AMR을 보냅니다. OHT 장애나 단절로 다음 도착을 예측할 수 없을 때도 AMR 보충은 가능합니다. 재고 소진 시간은 진행 중 가공의 잔여 시간과 대기 Pod의 예상 가공 시간으로 계산합니다.

두 수단이 동시에 움직일 때도 같은 Pod나 도착지를 중복 예약하지 않습니다. 이 시연에서는 공용 지상 통로에 AMR 1대씩만 진입하며 OHT는 동시에 운반할 수 있습니다. 출하 반송은 OHT가 맡습니다. 모사 시간은 가속 적용 전 OHT 120초, AMR 90초이며 두 값 모두 실제 장비에서 측정한 시간이 아닙니다.

대시보드 장치 표에서 OHT는 **일반 반송**, AMR은 **보충**으로 표시합니다. Isaac Sim에서는 원본 USD의 OHT 차량 V00과 AMR 모델을 사용하며, 좌표 보간으로 진행을 표현합니다. OHT 레일 경로 제어와 AMR 자율주행은 별도 연동입니다.

## 전체 구조와 파일별 역할

`[관제 추가]`는 이번 관제 작업에 포함된 파일입니다. `[로컬]`은 실행할 때 생성되는 데이터입니다.

```text
FAB-Backup-Runner/
├── .coderabbit.yaml  # 자동 코드 리뷰 설정
├── .github/
│   ├── ISSUE_TEMPLATE/
│   │   └── feature.md  # 기능 이슈 작성 양식
│   └── pull_request_template.md  # PR 작성 양식
├── .gitignore  # Git 추적 제외 규칙
├── README.md  # 원본 프로젝트 개요와 실행 안내
├── app/
│   ├── backend/
│   │   ├── README.md  # 원본 백엔드 담당 범위
│   │   ├── app/
│   │   │   ├── __init__.py  # [관제 추가] Python 패키지 표식
│   │   │   ├── core/
│   │   │   │   ├── __init__.py  # [관제 추가] Python 패키지 표식
│   │   │   │   └── config.py  # [관제 추가] DB 위치와 모사 배속을 환경변수에서 읽고 검증
│   │   │   ├── database/
│   │   │   │   ├── __init__.py  # [관제 추가] Python 패키지 표식
│   │   │   │   ├── connection.py  # [관제 추가] SQLite 연결·초기화, 재고·배정·보류·장애 조회와 저장
│   │   │   │   └── schema.sql  # [관제 추가] pods, jobs, faults, line 테이블 및 중복 배정 제약
│   │   │   ├── main.py  # [관제 추가] FastAPI 앱, 라우터 등록, DB 연결 수명 관리, 정적 화면 제공
│   │   │   ├── routers/
│   │   │   │   ├── __init__.py  # [관제 추가] Python 패키지 표식
│   │   │   │   ├── control.py  # [관제 추가] 관제 종합·재고 조회, 라인 보류 및 시험 장애 API
│   │   │   │   └── devices.py  # [관제 추가] 장비·AMR 조회와 브리지 작업 교환 API
│   │   │   ├── schemas/
│   │   │   │   ├── __init__.py  # [관제 추가] Python 패키지 표식
│   │   │   │   ├── control.py  # [관제 추가] 보류·시험 장애 요청의 active 값 검증
│   │   │   │   └── devices.py  # [관제 추가] 장치 보고 및 브리지 폴링 요청 형식과 진행률 검증
│   │   │   └── services/
│   │   │       ├── __init__.py  # [관제 추가] Python 패키지 표식
│   │   │       └── dispatch.py  # [관제 추가] 공정 순서, 배차, 통로 예약, 완료 보고 처리 및 상태 집계
│   │   ├── bridge.py  # [관제 추가] HTTP 폴링, ROS Action 목표 전송·취소, 피드백과 결과 회수
│   │   ├── mock_devices.py  # [관제 추가] 장비 3대, AMR 2대, OHT 1대의 시간 기반 Action 서버
│   │   ├── pyproject.toml  # [관제 추가] uv 의존성과 FastAPI 진입점
│   │   ├── uv.lock  # [관제 추가] uv 의존성 버전 잠금
│   │   └── requirements.txt  # [관제 추가] FastAPI·Uvicorn 버전 고정
│   └── frontend/
│       ├── README.md  # 원본 프론트엔드 담당 범위
│       ├── dashboard.js  # [관제 추가] FastAPI 호출, 화면 갱신, 보류·시험 장애 요청
│       ├── index.html  # [관제 추가] 관제 화면의 재고 카드·장치 표 구성
│       └── style.css  # [관제 추가] 관제 화면의 배치·색상·반응형 스타일
├── docs/
│   ├── architecture/
│   │   ├── .gitkeep  # 빈 디렉터리를 Git에서 유지하기 위한 파일
│   │   ├── fabflow-control.md  # [관제 추가] 이 문서. 전체 구조, 실행, 통신 흐름
│   │   └── 단계별_그룹.png  # 단계별 작업 그룹 도식
│   ├── briefing/
│   │   ├── .gitkeep  # 빈 디렉터리를 Git에서 유지하기 위한 파일
│   │   └── 1211/
│   │       ├── 01_전체그림.png  # 12월 11일 브리핑 전체 그림
│   │       ├── 02_플로우차트.png  # 12월 11일 작업 흐름 도식
│   │       ├── 03_단계별_그룹.png  # 12월 11일 단계별 그룹 도식
│   │       ├── 04_일정표.png  # 12월 11일 브리핑 일정표
│   │       └── 개별브리핑_1211.md  # 12월 11일 개별 브리핑 기록
│   ├── git-rules.md  # 브랜치·커밋·PR 협업 규칙
│   ├── images/
│   │   ├── flowchart.png  # 프로젝트 흐름 이미지
│   │   ├── overview.png  # 프로젝트 개요 이미지
│   │   ├── schedule.png  # 프로젝트 일정 이미지
│   │   └── stages.png  # 프로젝트 단계 이미지
│   ├── results/
│   │   └── .gitkeep  # 빈 디렉터리를 Git에서 유지하기 위한 파일
│   └── schedule/
│       ├── .gitkeep  # 빈 디렉터리를 Git에서 유지하기 위한 파일
│       └── 일정표.png  # 프로젝트 일정표
├── isaacpjt/
│   ├── amr_arm/
│   │   └── README.md  # AMR 및 로봇팔 영역 안내
│   ├── assets/
│   │   └── README.md  # Isaac 에셋 영역 안내
│   ├── common/
│   │   └── README.md  # Isaac 공통 요소 영역 안내
│   ├── fab_scene/
│   │   ├── fab_nnfc.usd  # [관제 추가] 제공된 팹 USD와 AMR·FOUP 모델
│   │   └── README.md  # Fab 장면 영역 안내
│   └── scenarios/
│       ├── README.md  # Isaac 시나리오 영역 안내
│       └── fabflow_scene.py  # [관제 추가] ROS 상태 토픽을 읽는 선택형 Isaac 시각화
├── src/
│   ├── dispatch/
│   │   └── README.md  # ROS 배차 영역 안내
│   ├── fab_interfaces/
│   │   ├── CMakeLists.txt  # [관제 추가] DeviceJob 인터페이스 생성 설정
│   │   ├── README.md  # 팀 공용 ROS 인터페이스 안내
│   │   ├── action/
│   │   │   └── DeviceJob.action  # [관제 추가] 작업 목표, 진행률 피드백, 완료 결과의 타입 정의
│   │   └── package.xml  # [관제 추가] ROS 패키지 메타데이터와 의존성 선언
│   ├── manipulation/
│   │   └── README.md  # 집기·놓기 영역 안내
│   ├── navigation/
│   │   └── README.md  # 자율주행 영역 안내
│   └── vision/
│       └── README.md  # 비전 영역 안내
└── tmp/
    └── fabflow/
        ├── build/  # [로컬] 이전 실행에서 생성된 빌드 출력
        ├── install/  # [로컬] 이전 실행에서 생성된 설치 출력
        ├── line.sqlite3  # [로컬] 로컬 재고, 미완료 작업, 보류·장애 상태 DB
        ├── log/  # [로컬] 이전 실행에서 생성된 빌드 로그
        ├── ros-logs/  # [로컬] ROS 노드 실행 로그 디렉터리
        ├── run.lock  # [로컬] 동일 실행 위치의 중복 기동 방지 잠금
        └── venv/  # [로컬] FastAPI용 로컬 Python 가상환경
```

## 통신 흐름

```text
운영자 브라우저
└── HTTP → FastAPI
    ├── 관제
    │   ├── GET /api/control/overview                 관제 화면 종합 상태
    │   ├── PUT /api/control/line-paused               라인 보류·재개
    │   └── PUT /api/control/devices/{device}/test-fault  시험 장애 주입·해제
    ├── 재고
    │   └── GET /api/inventory/pods                    Pod별 스토커·장비·출하 위치
    ├── 장비
    │   └── GET /api/equipment/status                  Tool 1~3 작업·진행 상태
    ├── 로봇
    │   └── GET /api/robots/status                     AMR 1~2 작업·진행 상태
    ├── OHT
    │   └── GET /api/oht/status                        일반 반송 차량 상태
    ├── SQLite                                        Pod 위치, 미완료 작업, 보류·장애 상태
    └── POST /api/device-bridge/task-exchange ← ROS 2 HTTP 브리지 (0.5초 주기)
        ├── Action /fabflow/{device}/run_job → Tool 1~3, AMR 1~2, OHT 1
        │   └── 장치 피드백·완료 → 브리지 → 다음 HTTP 요청
        └── Topic /fabflow/state → 선택형 Isaac Sim 시각화
```

### 작업 한 건의 왕복

1. **브라우저 → FastAPI.** `app/main.py`가 `8000`번에서 화면과 API를 함께 제공합니다. 브라우저의 `dashboard.js`는 `GET /api/control/overview`로 상태를 읽고, 응답 처리 후 750ms 뒤 다음 조회를 예약합니다. 일시정지·재개와 시험 장애는 해당 `PUT` 경로로 보냅니다.
2. **FastAPI → 배차·SQLite.** 관제 라우터가 보류·장애 상태를 저장합니다. 장치 브리지의 다음 요청이 오면 장치 라우터가 보고 형식을 확인하고 `Dispatch.exchange()`를 호출합니다. 서비스는 보고된 완료를 먼저 반영하고, 다음 장비의 포트와 AMR 가용 여부를 확인해 새 작업을 배정합니다.
3. **브리지 → ROS 2 Action.** `bridge.py`가 0.5초 주기로 `POST /api/device-bridge/task-exchange`를 호출합니다. 요청에는 장치 연결 상태·작업 ID·진행률·완료가 들어갑니다. 응답에서 작업과 실행 허가를 읽고, 예를 들어 AMR 1에는 `/fabflow/amr_1/run_job`으로 목표를 보냅니다. 목표에는 작업 ID·Pod·출발지·도착지·모사 시간(초)이 들어갑니다.
4. **장치 → 브리지 → FastAPI → 화면.** 모사 노드는 실행 중에 0~1 진행률을 피드백으로 발행하고, 성공 시 `completed=true`를 반환합니다. 브리지가 다음 HTTP 요청에 결과를 싣습니다. 저장된 배정 ID와 보고 ID가 일치하면 FastAPI가 완료를 상태에 반영하고, 브라우저는 다음 조회에서 갱신된 재고와 진행률을 표시합니다. 브리지는 FastAPI의 상태 응답을 `/fabflow/state`로도 발행합니다. 선택형 Isaac 장면은 이를 구독하고 `/fabflow/isaac/heartbeat`로 연결 상태를 알립니다.

가공 완료는 다음 구간의 운반 후보가 됩니다. 운반이 완료되면 SQLite에서 Pod 위치 변경과 기존 작업 제거를 한 트랜잭션으로 확정합니다. 보류나 시험 장애가 걸리면 서버는 작업 ID를 유지하고 브리지가 Action 취소를 요청합니다. 같은 모사 노드에서 재개하면 해당 작업의 모사 진행을 이어갑니다. 모사 노드가 재기동되면 저장된 미완료 작업은 처음부터 다시 모사합니다.

기본 실행은 시간 기반으로 공정과 운반을 모사합니다. `isaacpjt/scenarios/fabflow_scene.py`는 같은 ROS 도메인에서 `/fabflow/state`를 받아 위치를 시각화하는 선택 스크립트입니다. 관제의 기본 도메인은 `ROS_DOMAIN_ID=151`입니다. Isaac Sim을 실행하는 환경과 ROS 2 통신을 확인하는 터미널에도 같은 값을 설정합니다. Isaac Sim 5.1의 Python과 내장 Jazzy 라이브러리로 실행합니다. 실제 Nav2, 비전, 집기·놓기 연동은 별도 작업입니다.

[Robo_Shot ROS 2 브리지](https://github.com/I-Am-Na/Robo_Shot/blob/main/app/robot/src/robo_shot_bridge/robo_shot_bridge/server_bridge_node.py)
