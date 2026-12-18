# FAB-Backup-Runner

<div>

반도체 팹 물류 디지털 트윈 **FAB Backup Runner** 프로젝트 입니다.<br/>
공정이 끝난 SMIF Pod을 AMR이 비전으로 정렬해 집어 다음 장비로 옮기고, 관제가 비어 있는 로봇에 운반을 배차하는 **200mm 팹 자동 반송** 시스템입니다.

</div>

<br/>

## SKILLS

![NVIDIA Isaac Sim](https://img.shields.io/badge/Isaac_Sim_5.1-76B900?style=flat-square&logo=nvidia&logoColor=white)
![ROS2 Jazzy](https://img.shields.io/badge/ROS2_Jazzy-22314E?style=flat-square&logo=ros&logoColor=white)
![Nav2](https://img.shields.io/badge/Nav2-22314E?style=flat-square&logo=ros&logoColor=white)
![Doosan M0609](https://img.shields.io/badge/Doosan_M0609-0055A4?style=flat-square&logoColor=white)
![Lula](https://img.shields.io/badge/Lula_IK·RRT-76B900?style=flat-square&logo=nvidia&logoColor=white)
![Python](https://img.shields.io/badge/Python-3776AB?style=flat-square&logo=python&logoColor=white)
![OpenCV](https://img.shields.io/badge/OpenCV-5C3EE8?style=flat-square&logo=opencv&logoColor=white)
![YOLO11](https://img.shields.io/badge/YOLO11-111F68?style=flat-square&logo=ultralytics&logoColor=white)
![USD](https://img.shields.io/badge/OpenUSD-5E5E5E?style=flat-square)
![Ubuntu](https://img.shields.io/badge/Ubuntu-E95420?style=flat-square&logo=ubuntu&logoColor=white)

<br/>

## 🏭 프로젝트 소개

```
- 장비가 공정을 마치면 관제가 "Pod 가져가라" 운반 요청을 만듭니다.
- 관제가 비어 있는 AMR에 운반을 배차합니다.
- AMR은 Nav2로 스테이션까지 자율주행하고, 카메라로 도킹 위치를 보정합니다.
- AMR 위의 M0609 팔이 비전 좌표로 Pod을 집어 다음 장비의 로드포트에 놓습니다.
- 스토커 → Tool 1 → Tool 2 → Tool 3 → 출하 버퍼까지 Pod 8개를 AMR 2대가 나눠 운반합니다.
```

- **기간**: 2026.12.11 ~ 2026.12.22
- **목표**:
  1. 운반 요청 → 배차 → 주행 → 도킹 → 집기 → 운반 → 놓기까지 무인 처리
  2. AMR 2대가 같은 통로에서 교행·충돌 없이 운반
  3. Pod·스테이션 위치가 흔들려도 비전 보정으로 집기·놓기 성공
  4. 로봇·Pod·장비 상태를 한눈에 보는 실시간 관제 화면
  5. 처리 시간·대기 시간·적재 오차를 지표로 남기고, 기본 배차와 AI 배차를 비교

<br/>

### ✨ 핵심 기술 포인트

| 포인트 | 내용 |
|---|---|
| 🧭 다중 AMR 자율주행 | Nav2로 스테이션 좌표까지 경로를 만들고 위치를 추적하며, 2대가 namespace를 나눠 같은 맵에서 교행한다. |
| 📷 비전 도킹 정렬 | 스테이션 마커와 Pod을 카메라로 인식해 AMR의 도킹 오차를 보정하고, 보정된 Pod 좌표를 팔에 넘긴다. |
| 🦾 IK·RRT 집기·놓기 | 비전 좌표로 Lula IK를 풀고, 장애물이 있는 큰 이동은 RRT로 경로를 만들어 M0609가 Pod을 옮긴다. |
| 🔁 장비 신호 기반 배차 | 장비의 공정 완료 신호가 곧 운반 요청이 되고, 비어 있는 AMR에 자동 배차한다. |
| 📊 디지털 트윈 지표 | Isaac Sim의 실제 위치와 추정 위치를 비교해 위치 오차·적재 오차·처리 시간을 정량 지표로 남긴다. |

<br/>

### 팹 구성
- **로봇**: AMR 2대 + Doosan M0609 팔 + 그리퍼 + 카메라
- **공정 장비**: Tool 1·2·3 (공정 4분 / 6분 / 3분, Tool 2 병목), 장비마다 로드포트 1개
- **보관**: 스토커 1개 (8칸, 출발), 출하 버퍼 1개 (8칸, 완료)
- **운반 물품**: 200mm SMIF Pod 8개 (웨이퍼 25장 단위)
- **시뮬레이션**: NVIDIA Isaac Sim 디지털 트윈 + ROS 2

<br/>
<br/>

## 🧊 주요 기능

| 기능 | 설명 |
|---|---|
| 🏗️ 공간 디자인 | 장비 3대·로드포트·스토커·출하 버퍼·통로를 실제 치수로 배치 |
| 🤖 AMR + 팔 결합 | AMR 위에 M0609·그리퍼·카메라를 얹어 차체와 팔이 함께 이동 |
| 🧭 자율주행 | 경로 설정 + 위치 추적, 스테이션 순서대로 이동·도착 보고 |
| 📷 비전 도킹 정렬 | 마커·Pod 인식으로 위치 오차 보정 |
| 📦 Pod 집기·놓기 | 비전 좌표 → IK/RRT → 그리퍼로 로드포트·버퍼 적재 |
| 🛰️ 통합 관제 | 장비 신호 → 운반 요청 → 배차, 로봇·Pod·장비 상태 실시간 표시 |
| 🔋 대기 위치 복귀 | 작업이 없으면 대기·충전 위치로 복귀 |
| 🎲 위치 랜덤 고도화 | Pod·스테이션 위치를 흔들어도 성공하는지 검증 |
| 🧠 AI 배차 | 정체 예측·ETA 비교 배차로 기본 배차와 지표 비교 |

<br/>
<br/>

## 🚨 예외 처리 (설계)

| 상황 | 처리 |
|---|---|
| 집기 실패 | 비전으로 다시 인식한 뒤 재시도, 반복 실패면 관제에 보고하고 대기 |
| 도킹 오차 초과 | 오차가 허용 범위를 넘으면 집지 않고 다시 정렬 |
| 통로 교행 | 먼저 진입한 AMR 우선, 다른 AMR은 대기 위치에서 기다림 |
| 로드포트 점유 | 이전 Pod이 회수되기 전에는 새 Pod을 놓지 않음 |
| AMR 작업 중 | 비어 있는 AMR이 없으면 운반 요청을 대기열에 보관 |

<br/>
<br/>

### Pod 상태 흐름

```
STOCKER ──배차──▶ MOVING ──로드포트 적재──▶ PROCESSING (Tool 1 → 2 → 3)
PROCESSING ──공정 완료 신호──▶ WAIT_PICKUP ──배차──▶ MOVING
Tool 3 완료 ──▶ MOVING ──출하 버퍼 적재──▶ DONE
```

<br/>
<br/>

## 🧩 시스템 구조

```
 [관제 PC]                                   [Isaac Sim PC]
  app/frontend  관제 화면                      isaacpjt/  팹 베이 · AMR 2대 · M0609 · 카메라
       │ HTTP                                       │
  app/backend   운반 요청 · 배차 · 지표  ◀── ROS 2 ──▶ src/navigation    자율주행 (Nav2)
       ▲                                            src/vision        비전 도킹 정렬
       │                                            src/manipulation  Pod 집기·놓기
  src/dispatch  AI 배차 (3단계)                       ▲
                                                    │ 장비 완료 신호 · 로봇 상태
```

| 폴더 | 내용 |
|---|---|
| `app/backend` | 관제 서버: 장비 신호 → 운반 요청 → 배차, 상태 수집, 지표 |
| `app/frontend` | 3DX Next.js 관제 화면. [실행 안내](app/frontend/README.md) |
| `app/Three.js` | 3DEXPERIENCE용 에셋과 변환 도구. [에셋 안내](app/Three.js/README.md) |
| `app/launcher` | 3DX 화면, 관제 시작·정지, ROS 텔레메트리 연결 |
| `isaacpjt` | Isaac Sim 스크립트 (Task / Controller / main 구조): 공간, AMR + 팔, 통합 시나리오 |
| `src` | ROS 2 노드: 공통 메시지, 자율주행, 비전, 집기·놓기, AI 배차 |
| `docs` | 브리핑, 일정, 설계도, 결과, Git 규칙 |

<details>
<summary>📦 디렉터리 구성 펼쳐보기</summary>

```
FAB-Backup-Runner/
├─ app/
│  ├─ backend/                # 배차·상태 수집·지표 API, ROS 2 브리지
│  ├─ frontend/               # Next.js 관제 화면
│  ├─ Three.js/               # 3DEXPERIENCE 에셋과 변환 도구
│  └─ launcher/               # 통합 실행과 ROS 연결
├─ isaacpjt/
│  ├─ assets/                 # USD 에셋 (장비, 로드포트, 스토커, Pod)
│  ├─ common/                 # 공용 경로·설정
│  ├─ fab_scene/              # 공간 디자인
│  ├─ amr_arm/                # AMR 차체 + 팔 결합
│  └─ scenarios/              # 1차·2차·최종 통합 실행
├─ src/
│  ├─ fab_interfaces/         # 공통 msg/srv
│  ├─ navigation/             # 자율주행
│  ├─ vision/                 # 비전 도킹 정렬
│  ├─ manipulation/           # Pod 집기·놓기
│  └─ dispatch/               # AI 배차
└─ docs/
   ├─ briefing/  schedule/  architecture/  results/  images/
   └─ git-rules.md
```

</details>

<details>
<summary>🖼️ 전체 그림 · 운영 플로우 펼쳐보기</summary>

![전체 그림](docs/images/overview.png)

![운영 플로우](docs/images/flowchart.png)

</details>

<br/>
<br/>

## 📅 개발 일정

| 단계 | 기간 | 통합 |
|---|---|---|
| 1단계 환경·크리티컬 | 12/11 ~ 12/12 | **1차 통합 12/13**: 로봇 1대 · Pod 1개 · 랜덤 없음 |
| 2단계 고도화 | 12/14 | **2차 통합 12/15**: 전체 시나리오 · 기본 지표 확보 |
| 3단계 완성·어필 | 12/16 | **최종 통합 12/17**: 기능 동결 |
| 발표 | 12/18 ~ 12/22 | 12/18 시연 · 영상 제작 · 영상 발표 |

<details>
<summary>📊 일정표 · 단계별 그룹 펼쳐보기</summary>

![일정표](docs/images/schedule.png)

![단계별 그룹](docs/images/stages.png)

</details>

<br/>
<br/>

## 🚀 시작하기

### 요구 사항
- Ubuntu 24.04, ROS 2 Jazzy
- NVIDIA Isaac Sim 5.1 (GPU PC)

### 빌드
```bash
git clone https://github.com/kcodeusers/FAB-Backup-Runner.git
cd FAB-Backup-Runner
colcon build --base-paths src --symlink-install
source install/setup.bash
```

<br/>
<br/>

## 🔀 협업 규칙

- [Git·PR 규칙](docs/git-rules.md): rebase 방식, 기능 하나 = 브랜치 하나, PR 요청까지만 (머지는 리뷰어)
- 기능 폴더 = 담당자. 다른 기능 폴더를 고치면 PR에 이유를 적습니다.
- PR을 열면 템플릿이 자동으로 나오고, CodeRabbit이 한국어로 자동 리뷰합니다.

<br/>
<br/>

## 🤝 팀원 소개

| 이름 | 담당 |
|---|---|
| 최희범 | 개발 환경 · 공간 디자인 · 비전 도킹 · Pod 집기·놓기 · 지표 |
| 강승묵 | AMR + 팔 결합 · 자율주행 · 대기 위치 복귀 · 환경 꾸미기 |
| 이승재 | 통합 관제 (인터페이스 · 화면) · 최종 통합 |
| 이호연 | 다중 AMR · 위치 랜덤 고도화 · AI 배차 |
