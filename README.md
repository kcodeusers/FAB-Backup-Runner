<div align="center">

# FAB Backup Runner

**반도체 팹 물류 디지털 트윈 · 메카넘 AMR + 로봇 팔 자동 반송**

<img src="docs/images/readme/demo_three_screens.gif" width="900" alt="Isaac Sim · 관제 화면 · AI 노트북 세 화면으로 본 전체 사이클"/>

<sub>노트북 3대로 돌린 전체 사이클: 왼쪽 Isaac Sim, 오른쪽 위 관제 화면, 오른쪽 아래 AI 노트북(손목 카메라 YOLO 인식 · 주행 깊이 카메라). 5분 녹화를 빠르게 돌림</sub>

<br/><br/>
</div>

## SKILLS

![NVIDIA Isaac Sim](https://img.shields.io/badge/Isaac_Sim-5.1-76B900?style=flat-square&logo=nvidia&logoColor=white)
![ROS 2](https://img.shields.io/badge/ROS_2-Jazzy-22314E?style=flat-square&logo=ros&logoColor=white)
![Python](https://img.shields.io/badge/Python-3.12-3776AB?style=flat-square&logo=python&logoColor=white)
![FastAPI](https://img.shields.io/badge/FastAPI-009688?style=flat-square&logo=fastapi&logoColor=white)
![SQLite](https://img.shields.io/badge/SQLite-003B57?style=flat-square&logo=sqlite&logoColor=white)
![MongoDB](https://img.shields.io/badge/MongoDB-47A248?style=flat-square&logo=mongodb&logoColor=white)
![Next.js](https://img.shields.io/badge/Next.js-16-000000?style=flat-square&logo=nextdotjs&logoColor=white)
![React](https://img.shields.io/badge/React-TypeScript-61DAFB?style=flat-square&logo=react&logoColor=black)
![Three.js](https://img.shields.io/badge/Three.js-000000?style=flat-square&logo=threedotjs&logoColor=white)
![YOLO11](https://img.shields.io/badge/YOLO11s--pose-111F68?style=flat-square&logo=ultralytics&logoColor=white)
![PyTorch](https://img.shields.io/badge/PyTorch-EE4C2C?style=flat-square&logo=pytorch&logoColor=white)
![OpenCV](https://img.shields.io/badge/OpenCV-5C3EE8?style=flat-square&logo=opencv&logoColor=white)
![Lula](https://img.shields.io/badge/Lula_IK·RRT-76B900?style=flat-square&logo=nvidia&logoColor=white)
![OpenUSD](https://img.shields.io/badge/OpenUSD-5E5E5E?style=flat-square)
![Ubuntu](https://img.shields.io/badge/Ubuntu-24.04-E95420?style=flat-square&logo=ubuntu&logoColor=white)

<br/>

## 🏭 프로젝트 소개

```
- 반도체 팹에서 공정이 끝난 Pod 를 사람 대신 AMR + 로봇 팔이 옮깁니다.
- 관제가 장비 상태와 재고를 보고, 비어 있는 AMR 에 "공급"과 "회수" 운반을 배차합니다.
- AMR 은 FBR 주행(메카넘 병진 이동)으로 정차 자리까지 가서 뒤로 들어가 도킹합니다.
- 손목 카메라 비전(YOLO11s-pose → PnP → 깊이 ICP)으로 Pod 자세를 잡고, 팔이 집어 싣고 내립니다.
- 관제 · Isaac · AI 노트북 3대를 ros2 launch 하나로 띄워 함께 돌립니다.
```

- **기간**: 2026.12.11 ~ 2026.12.22
- **목표**:
  1. 운반 요청 → 배차 → 주행 → 도킹 → 집기 → 운반 → 놓기까지 무인 처리
  2. AMR 여러 대가 좁은 선반 통로에서 서로 막지 않고 운반
  3. Pod · 정차 위치가 흔들려도 비전 보정으로 집기 · 놓기 성공
  4. 로봇 · Pod · 장비 상태를 한눈에 보는 3D 관제 화면
  5. 처리 시간 · 적재 오차를 지표로 남기고 배차 방식을 비교

<br/>

### ✨ 핵심 기술 포인트

| 포인트 | 내용 |
|---|---|
| 🧭 FBR 다중 AMR 주행 | 메카넘 4대를 한 주행 프로그램이 함께 판단합니다. 경로 계획 · 물체 감지 · 회피 · 막힘 풀기, 좁은 선반 앞에서는 병진 이동으로 들어갑니다. |
| 📷 손목 비전 6D 자세 | 손목 RGB-D 사진에서 YOLO11s-pose 로 꼭짓점 12개를 찾고, PnP 로 자세를 구한 뒤 깊이 ICP 로 다듬습니다. 놓을 칸이 비었는지도 비전으로 확인합니다. |
| 🦾 IK · RRT 집기 · 놓기 | 비전 좌표로 Lula IK 를 풀고, 큰 이동은 RRT 로 경로를 만들어 UR16e 팔이 Pod 를 랙에 싣고 내립니다. |
| 🔁 장비 신호 기반 배차 | 장비가 실제로 Pod 를 배출해야 회수 요청이 생기고, 완료품 회수를 먼저, 남은 AMR 로 미완품 공급을 배차합니다. |
| 🚀 ros2 launch 하나로 실행 | `role:=control / isaac / ai` 로 노트북마다 역할만 정하면, 관제 화면에서 고른 대수 · Pod 수에 나머지가 자동으로 맞춥니다. |

<br/>

### 팹 구성

<img src="docs/images/readme/fab_map.png" width="100%" alt="두 섹터 실습맵 이름표"/>

- **Pod**: 웨이퍼 운반 용기 FOUP 를 이 저장소에서는 Pod 라고 부릅니다 (발표 자료의 FOUP 와 같은 말).
- **로봇**: 메카넘 AMR (FABMOVER) 최대 4대 + UR16e 팔 + 2FGP20 그리퍼 + 차체 랙(Pod 최대 4개)
- **센서**: 손목 RGB-D (Gemini 2), 주행 깊이 카메라 앞 · 뒤 (D455), 라이다 (SICK microScan3)
- **미완 선반 s1 ~ s8**: 공정 전 Pod (주황)
- **공정 장비 tool1 ~ tool8**: `LP1` 에 미완 Pod 를 놓고, `LP0` 에서 완성 Pod 를 집음
- **완료 선반 d1 ~ d5**: 공정 후 Pod (초록)
- **무선 충전 c1 ~ c4**: 작업이 없을 때 대기
- **시뮬레이션**: NVIDIA Isaac Sim 5.1 디지털 트윈 (두 섹터 실습맵 28 × 20 m)

<br/>
<br/>

## 🧊 주요 기능

| 기능 | 설명 |
|---|---|
| 🏗️ 공간 디자인 | NNFC 장비 이름을 붙인 두 섹터 팹, 선반 · 장비 · 로드포트 · 충전소를 실제 치수로 배치 |
| 🤖 AMR + 팔 결합 | 메카넘 차체 위에 UR16e · 그리퍼 · 랙 · 카메라를 얹고, 작업 중에는 차체를 고정 |
| 🧭 자율주행 | FBR 주행: 경로 계획, 라이다 · 깊이로 물체 감지와 회피, 정차점까지 병진 이동, 후진 도킹 |
| 📷 비전 정렬 | 손목 카메라로 Pod 6D 자세 추정, 미완 / 완성 판별, 놓을 칸이 비었는지 확인 |
| 📦 Pod 집기 · 놓기 | 비전 좌표 → IK / RRT → 그리퍼, 선반 · 장비 포트 · 차체 랙 사이 이동 |
| 🛰️ 통합 관제 | 장비 배출 신호 → 운반 요청 → 배차, 재고 · 예약 · 작업 상태 기록 |
| 🖥️ 3D 관제 화면 | Next.js + Three.js 로 로봇 · Pod · 장비 상태를 실시간 지도에 표시, 대수 · Pod 수 정하고 [시작] |
| 🎥 AI 카메라 화면 | 손목 실시간 장면, YOLO 인식 결과, 주행 깊이 카메라 8대를 한 화면에 |
| 🔋 대기 위치 복귀 | 일이 없는 AMR 은 충전소에서 대기 |
| 🧠 AI 배차 | 예약 배차 · 핫 랏 우선 · 정체 예측 배차를 시뮬레이터에서 기본 배차와 비교 (`src/dispatch`) |

<br/>

### 로봇 한 대의 한 사이클

<div align="center">
<img src="docs/images/readme/cycle_v2.png" width="100%" alt="회수 한 건의 주행 · 비전 · 팔 작업 순서 (도킹 → 팔 작업 허가 → 비전 확인 → 적재 → 주행 → 하역 → 보고 → 재고 확정)"/>
</div>

```
미완 선반 s ──집기──▶ 차체 랙 ──주행·도킹──▶ 장비 LP1 놓기 ─▶ 공정
장비 LP0 (완성) ──집기──▶ 차체 랙 ──주행·도킹──▶ 완료 선반 d 놓기
```

### 비전 닫힌 고리

<div align="center">
<img src="docs/images/readme/vision_h2f.gif" width="560" alt="손목 비전으로 Pod 자세를 잡고 놓는 시험"/>
</div>

- 찍기 → YOLO11s-pose 꼭짓점 → PnP → 깊이 ICP → 팔 계획 → 물리 재생 → 판정
- AI 5종 · 일반 영상처리 2종 · 하이브리드 3종을 비교해 **YOLO11s-pose + 깊이 ICP** 를 골랐습니다 (오프라인 96.9 %, 닫힌 고리 놓기 오차 2 mm 이하).

<br/>
<br/>

## 🧩 시스템 구조

<img src="docs/images/readme/architecture_v2.png" width="100%" alt="세 노트북(관제 · Isaac · AI)이 한 건의 운반을 처리하는 시스템 아키텍처"/>

- **관제 노트북**: 관제 화면(Next.js · Three.js)과 관제 서버(FastAPI · SQLite 또는 MongoDB). 운반 요청 · 배차 · 재고 · 장비 상태를 관리하고, 런처가 [시작] / 정지를 맡습니다.
- **Isaac 노트북**: Isaac Sim 디지털 트윈, 팔 실행기, 주행 · 작업 실행기, 관제와 HTTP 로 작업을 주고받는 브리지.
- **AI 노트북**: FBR 주행 판단(로봇 4대), 손목 비전 서버(YOLO11s-pose), 카메라 화면(:8095).
- **통신 경계**: 관제 ↔ AMR 브리지는 HTTP(작업 요청 · 결과 보고), 실행기 · FBR 주행 · 팔 · 손목 비전은 ROS 2. 브리지가 실제 하역 칸과 성공 · 수납 결과를 보내면, 관제는 예약한 칸과 맞을 때만 재고를 확정합니다.
- **작업 통신**: 이동 `DeviceJob`, 적재 `LoadPods`, 하역 `UnloadPods`, 주행 목표 `FbrGoto` 를 같은 방식(목표 · 피드백 · 취소 · 서명된 결과)으로 주고받습니다 ([`src/fab_interfaces`](src/fab_interfaces/README.md)).

<details>
<summary>📦 디렉터리 구성 펼쳐보기</summary>

```
FAB-Backup-Runner/
├─ launch/
│  └─ fab.launch.py           # 공식 실행 진입점 (role:=all|control|api|isaac|bridge|ai)
├─ app/
│  ├─ backend/                # 관제 서버 (FastAPI): 배차 · 재고 · 공정 · 저장, AMR 브리지
│  ├─ frontend/               # 3D 관제 화면 (Next.js · Three.js)
│  ├─ launcher/               # 화면 · 관제 시작/정지 · ROS 위치 연결
│  └─ Three.js/               # 3DEXPERIENCE 에셋과 변환 도구
├─ isaacpjt/
│  ├─ fab_scene/              # 팹 장면 · 지도 · 정차 좌표
│  ├─ amr_arm/                # 메카넘 AMR + 팔 에셋 · 구동 설정
│  └─ scenarios/              # 1차 · 2차(최종) 통합 시나리오, 분산 실행 프로그램
├─ src/
│  ├─ fab_run/                # launch 가 부르는 실행 코드 (관제 API · Isaac · 주행 · 준비 확인)
│  ├─ fab_interfaces/         # 작업 통신 (DeviceJob · LoadPods · UnloadPods · FbrGoto)
│  ├─ navigation/             # 주행 · 작업 실행기, 도킹 · 허가
│  ├─ dispatch/               # FBR 주행 노드, AI 배차 · 팹 시뮬레이터
│  ├─ vision/pod_vision/      # 손목 비전 (YOLO11s-pose · PnP · ICP · 빈 칸 판정)
│  └─ manipulation/           # 팔 계획 (IK · RRT)
├─ run/                       # 예전 실행 입구 (dual_trial.py 등, launch 와 같은 동작)
├─ legacy_integration/        # 정리하며 옮긴 예전 셸 스크립트 (참고용)
└─ docs/                      # 설계도 · 결과 · 일정 · Git 규칙
```

</details>

<br/>
<br/>

## 📊 결과 (2026-12-18, 리팩토링 뒤 4대 운전)

| 항목 | 결과 |
|---|---|
| 운전 | AMR 4대 · Pod 4개 (s1 ~ s4) → 공정 → 완료 선반 d1 · d2 · d4 · d5 |
| 팔 작업 | 32 / 32 성공, 고장 0 |
| 비전 적재 오차 (ICP) | 1.5 ~ 3.9 mm |
| 종료 | 모든 프로세스 정상 종료, 남은 프로세스 0 |
| 세 노트북 분리 실행 | 관제 · Isaac · AI 역할로 나눠 연결 확인 (한 PC 에서 세 역할 동시 실행 시 운반 완료) |

### 최종 발표 주요 수치 (2026-12-21)

| 영역 | 결과 | 조건 |
|---|---|---|
| 손목 비전 | 오프라인 집기 성공 **96.9 %** (10종 중 1위), 위치 오차 중앙값 **1.2 mm** (AI 단독 3.7 mm → 깊이 ICP 뒤), YOLO 한 장 2.1 ms | Isaac Sim 합성 영상 13,000장으로 학습 (실제 촬영 · 수작업 라벨 0장), 시험 2,000장, TensorRT FP16 |
| FBR 주행 (최종) | 운반 **346건 · 충돌 0** | 오프라인 4대, 12시드 × 30분 |
| FBR 주행 (Isaac) | 30분 운반 29건, **접촉 0**, AMR 최소 간격 0.40 m, 사람 여유 0.21 m | 직진 1.5 m/s · 옆 · 대각 병진 1.0 m/s, 도킹 0.04 m/s |
| FBR vs Nav2 | 작업자 최소 간격 200.4 → **272.3 mm**, AMR 사이 350.9 → **399.0 mm** | 같은 속도 0.175 m/s, 조건이 맞는 32쌍 |
| 분산 실행 | 4대 시험 실제 시간 42분 → **28.5분**, 비전 요청 왕복 56 ~ 67 ms | 손목 영상 한 장 2.57 MB → 0.5 MB |
| 300 mm 이산 시뮬레이션 | FabFlow 통합 관제(C)가 단순 OHT(A) 대비 평균 운반 시간 **−1.5 ~ −12.0 %** (8개 조건 모두 단축) | OHT 150 ~ 500대 · 고장 · 레일 차단 등 8개 조건, 조건마다 시드 8개 × 60분 ([`FabFlow_OHT500_DES`](FabFlow_OHT500_DES/README.md)) |

<br/>
<br/>

## 🚀 시작하기

### 요구 사항
- Ubuntu 24.04, ROS 2 Jazzy
- NVIDIA Isaac Sim 5.1 (`~/isaacsim` 또는 `FAB_ISAAC_SIM=설치경로`), NVIDIA 드라이버 580 계열
- Python 3.12, [uv](https://docs.astral.sh/uv/) (관제 서버)
- Node.js 24 + pnpm (관제 화면)
- 비전용 파이썬 환경 ([`src/vision/pod_vision/ENV.md`](src/vision/pod_vision/ENV.md))

### 처음 한 번: 빌드

```bash
git clone https://github.com/kcodeusers/FAB-Backup-Runner.git
cd FAB-Backup-Runner
source /opt/ros/jazzy/setup.bash

# 작업 통신 패키지 (fab_interfaces)
colcon --log-base log-python build --base-paths src --packages-select fab_interfaces \
  --build-base build-python --install-base install-python --symlink-install

# 관제 화면 (관제 노트북만)
pnpm --dir app/frontend install --frozen-lockfile
pnpm --dir app/frontend build
```

### 실행: 노트북 3대 (관제 · AI · Isaac)

모든 노트북에서 저장소 루트로 가서 아래 두 줄을 먼저 합니다.

```bash
source /opt/ros/jazzy/setup.bash
export FAB_IFACE="$PWD/install-python"
```

1. **관제 노트북**: 화면과 런처를 켭니다.
   ```bash
   ros2 launch launch/fab.launch.py role:=control api_host:=0.0.0.0
   ```
   브라우저에서 `http://관제IP:8000` 을 열고 **로봇 대수 · 로봇당 Pod 수**를 고른 뒤 **[시작]** 을 누릅니다.
   - 저장소: `app/backend/.env` 에 `MONGODB_URI` 가 있으면 MongoDB, 없으면 [시작]마다 새 SQLite 파일을 씁니다 ([`app/backend/README.md`](app/backend/README.md)). `.env` 는 접속 비밀값이 들어 있으므로 커밋하지 않습니다.
   - MongoDB 도 [시작]마다 빈 상태로 시작합니다. 이전 운전 재고를 이어 쓰려면 관제를 `FAB_MONGO_FRESH=0` 으로 켭니다.

2. **AI 노트북**: 주행 · 비전 · 카메라 화면을 켭니다. 대수는 Isaac 이 알려 주는 대로 자동으로 맞춥니다.
   ```bash
   ros2 launch launch/fab.launch.py role:=ai
   ```
   기본 비전 가중치는 새 Pod 모양(디자인 B)용 `runs/pod_designb_v1` 입니다. 예전 색 Pod 로 돌릴 때만 `WEIGHTS=runs/pod_color_v1` 을 앞에 붙입니다.
   카메라 화면은 `http://AI노트북IP:8095`.

3. **Isaac 노트북**: 관제가 응답하면 관제 화면의 설정대로 Isaac 을 띄웁니다.
   ```bash
   FAB_FOUP_SKIN=b FAB_WRIST_LIVE=1 ros2 launch launch/fab.launch.py role:=isaac url:=http://관제IP:8000 \
       split_nav:=remote split_vision:=remote method:=H2C:yolo11s_pose api_wait_s:=86400
   ```
   - `FAB_FOUP_SKIN=b`: 디자인 B Pod (AI 노트북 기본 가중치와 같은 모양)
   - `FAB_WRIST_LIVE=1`: AI 노트북 카메라 화면에 손목 실시간 장면 보내기
   - `api_wait_s:=86400`: 관제 화면에서 [시작]을 누를 때까지 계속 기다림 (기본 60초)

4. **Isaac 노트북 (새 터미널)**: 로봇 · 팔 · Pod 위치를 관제 화면에 보냅니다. 이게 없으면 관제 화면에 Pod 가 안 보이고 로봇이 끊겨 움직입니다.
   ```bash
   ROS_DOMAIN_ID=150 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET \
       python3 app/launcher/telemetry_relay.py --launcher http://관제IP:8000
   ```

5. 관제 화면에서 **Pod 추가**(예: `s1` 선반)를 하면 배차가 시작되고 AMR 이 움직입니다.

끌 때는 각 노트북에서 **Ctrl+C 한 번**이면 그 노트북이 띄운 프로세스가 모두 내려갑니다.

### 실행: PC 한 대

```bash
ros2 launch launch/fab.launch.py amrs:=4 gui:=true method:=H2C:yolo11s_pose
```

관제 API · Isaac · 주행 · 비전 · AMR 브리지가 한 PC 에서 순서대로 뜹니다. 모든 인자는 `ros2 launch launch/fab.launch.py --show-args`, 역할과 예전 명령 대응표는 [`launch/README.md`](launch/README.md) 를 봅니다.

<br/>
<br/>

## 🛠️ 트러블슈팅

프로젝트를 진행하며 마주한 문제와 해결 방법입니다.

<details>
<summary>❗ 실은 Pod 때문에 서 있는 로봇이 "움직이는 중"으로 읽혀 주행이 멈춤</summary>

- **증상**: Pod 4개를 실으면 정지 중에도 차체 회전 속도가 읽혀 작업 허가가 꺼지고 주행이 중단됨
- **원인**: 랙 아래 칸 Pod 와 차체가 한 프레임 늦게 부딪히며 작은 회전을 만듦
- **해결**: 실린 Pod 와 차체 사이 충돌을 제외 → 허가 이탈 268 회 → 4 회

</details>

<details>
<summary>❗ 선반 사이 2.1 m 통로에서 제자리 회전을 못 해 선반에 못 들어감</summary>

- **원인**: 선반 간격 2.1 m 인데 차체 제자리 회전이 2.4 m 를 씀
- **해결**: 접근 전에 방향을 미리 맞추고, 필요하면 물러나서 돌기. 마지막 접근은 메카넘 병진 이동

</details>

<details>
<summary>❗ 옆 로봇에 끼면 앞뒤가 모두 금지돼 빠져나오지 못함</summary>

- **원인**: 틈 0.165 m 에서 안전 규칙이 전진 · 후진을 모두 막고, 병진 이동은 꺼져 있었음
- **해결**: 상대와 멀어지는 움직임은 허용하고, 끼임을 감지하면 풀기 동작

</details>

<details>
<summary>❗ 실행기와 FBR 주행이 "Nav2 흉내"로 연결돼 있던 구조</summary>

- **원인**: 2차 통합 때 실행기를 고치지 않으려고 FBR 이 Nav2 액션과 준비 응답을 흉내 냄 → 중복 코드와 끊김 지점
- **해결**: 주행 목표 작업 `FbrGoto` 를 만들어 실행기가 FBR 에 목표 · 취소를 직접 보내게 함. 실행 진입점도 `ros2 launch` 하나로 정리 (#89)

</details>

<details>
<summary>❗ 관제 화면에서 고른 Pod 수와 Isaac 설정이 달라 운전이 시작되지 않음</summary>

- **증상**: Isaac 로그에 `HTTP Error 409: Conflict` 반복, 로봇이 움직이지 않음
- **원인**: 로봇당 Pod 수가 다르면 정차표가 달라져 관제가 Isaac 등록을 거부
- **해결**: Isaac 이 관제 런처의 설정(`/launcher/status`)을 읽어 대수 · Pod 수 · GUI 를 자동으로 맞춤, AI 노트북도 Isaac 의 주행 설정을 따름 (#90)

</details>

<br/>
<br/>

## 🔀 협업 규칙

- [Git · PR 규칙](docs/git-rules.md): rebase 방식, 기능 하나 = 브랜치 하나, PR 요청까지만 (머지는 리뷰어)
- 기능 폴더 = 담당자. 다른 기능 폴더를 고치면 PR 에 이유를 적습니다.
- PR 을 열면 템플릿이 자동으로 나오고, CodeRabbit 이 한국어로 자동 리뷰합니다.

<br/>
<br/>

## 🤝 팀원 소개

<div align="center">

| 이름 | 역할 | 담당 |
|---|---|---|
| 최희범 | 팀장 · 팔 · 비전 | 손목 시점 합성데이터 · FOUP 자세 추정 · 팔 경로 및 적재 · 하역 통합 |
| 강승묵 | 로봇 에셋 · 차체 | AMR 모델 · 차체 주행 · 정차 · 도킹 설계 · Isaac Sim 통합 검증 |
| 이승재 | 관제 · 연동 | FabFlow 배차 · 설비 예약 · 재고 관리 · 관제와 로봇 간 작업 전달 |
| 이호연 | 주행 · 배차 정책 | fbr_nav 다중 AMR 교행 · 회피 · 300 mm 팹 배차 정책 비교 |

</div>
