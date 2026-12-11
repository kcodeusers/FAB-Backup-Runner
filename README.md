<div align="center">

# 🏭 FAB Backup Runner

**200mm 반도체 팹 물류 디지털 트윈**
비전 기반 AMR이 SMIF Pod을 공정 순서대로 자동 운반하고, 관제가 배차합니다.

![Isaac Sim](https://img.shields.io/badge/Isaac%20Sim-5.1-76B900?logo=nvidia&logoColor=white)
![ROS 2](https://img.shields.io/badge/ROS%202-Jazzy-22314E?logo=ros&logoColor=white)
![Nav2](https://img.shields.io/badge/Nav2-autonomous-blue)
![Python](https://img.shields.io/badge/Python-3.11-3776AB?logo=python&logoColor=white)
![Doosan M0609](https://img.shields.io/badge/Doosan-M0609-0055A4)

</div>

---

## 📌 프로젝트 개요

반도체 팹에서는 공정이 끝난 Pod을 제때 옮기지 못하면 장비가 놀고 웨이퍼가 대기합니다.
**FAB Backup Runner**는 이 운반을 AMR이 맡는 장면을 Isaac Sim 디지털 트윈으로 구현합니다.

| 항목 | 내용 |
|---|---|
| 운반 물품 | 200mm SMIF Pod 8개 (웨이퍼 25장 단위) |
| 공정 흐름 | 스토커 → Tool 1 (4분) → Tool 2 (6분, 병목) → Tool 3 (3분) → 출하 버퍼 |
| 로봇 | AMR 2대 + Doosan M0609 팔 + 카메라 |
| 핵심 기술 | Nav2 자율주행 · 비전 도킹 정렬 · IK/RRT 집기·놓기 · 배차 |

## 🗺️ 전체 그림

![전체 그림](docs/images/overview.png)

## 🔄 운영 플로우

빨간 테두리는 **critical point**입니다. 가장 먼저 검증하는 부분입니다.

![플로우차트](docs/images/flowchart.png)

## ✨ 주요 기능

| 기능 | 설명 | 위치 |
|---|---|---|
| 공간 디자인 | 장비 3대, 로드포트, 스토커, 출하 버퍼, 통로 | `isaacpjt/fab_scene` |
| AMR + 팔 결합 | AMR 위에 M0609·그리퍼·카메라 결합 | `isaacpjt/amr_arm` |
| 자율주행 | 경로 설정 + 위치 추적, 다중 AMR 교행 | `src/navigation` |
| 비전 도킹 정렬 | 마커·Pod 인식 → 위치 오차 보정 | `src/vision` |
| Pod 집기·놓기 | 비전 좌표 → IK/RRT → 그리퍼 | `src/manipulation` |
| 통합 관제 | 장비 신호 → 운반 요청 → 배차, 실시간 화면 | `app/backend` · `app/frontend` |
| AI 배차 | 정체 예측 · ETA 비교 배차 (모드 A vs C) | `src/dispatch` |

## 🧩 개발 단계

![단계별 그룹](docs/images/stages.png)

| 단계 | 목표 | 통합 |
|---|---|---|
| 1단계 환경·크리티컬 | critical point 단위 검증 | **1차 통합 12/13**: 로봇 1대 · Pod 1개 |
| 2단계 고도화 | 다중 AMR · 위치 랜덤 · 관제 화면 | **2차 통합 12/15**: 전체 시나리오 · 기본 지표 |
| 3단계 완성·어필 | AI 배차 · 어필 지표 · 환경 꾸미기 | **최종 통합 12/17** → 시연 12/18 |

## 📅 일정

![일정표](docs/images/schedule.png)

## 👥 팀

| 이름 | 담당 |
|---|---|
| 최희범 | 개발 환경 · 공간 디자인 · 비전 도킹 · Pod 집기·놓기 · 지표 |
| 강승묵 | AMR + 팔 결합 · 자율주행 · 대기 위치 복귀 · 환경 꾸미기 |
| 이승재 | 통합 관제 (인터페이스·화면) · 최종 통합 |
| 이호연 | 다중 AMR · 위치 랜덤 고도화 · AI 배차 |

## 📁 폴더 구조

```
FAB-Backup-Runner/
├─ app/                       # 관제 웹
│  ├─ backend/                #   배차·상태 수집·지표 API, ROS 2 브리지
│  └─ frontend/               #   관제 화면
├─ isaacpjt/                  # Isaac Sim (Task / Controller / main 구조)
│  ├─ assets/                 #   USD 에셋
│  ├─ common/                 #   공용 경로·설정
│  ├─ fab_scene/              #   공간 디자인
│  ├─ amr_arm/                #   AMR 차체 + 팔 결합
│  └─ scenarios/              #   1차·2차·최종 통합 실행
├─ src/                       # ROS 2 노드
│  ├─ fab_interfaces/         #   공통 msg/srv
│  ├─ navigation/             #   자율주행
│  ├─ vision/                 #   비전 도킹 정렬
│  ├─ manipulation/           #   Pod 집기·놓기
│  └─ dispatch/               #   AI 배차
└─ docs/                      # 브리핑 · 일정 · 설계도 · 결과
```

## 🚀 빌드

```bash
git clone https://github.com/kcodeusers/FAB-Backup-Runner.git
cd FAB-Backup-Runner
colcon build --base-paths src --symlink-install
source install/setup.bash
```

## 🤝 협업 규칙

- [Git·PR 규칙](docs/git-rules.md): rebase 방식, 기능 하나 = 브랜치 하나, PR 요청까지만 (머지는 리뷰어)
- PR을 열면 템플릿이 자동으로 나오고, CodeRabbit이 한국어로 자동 리뷰합니다.
