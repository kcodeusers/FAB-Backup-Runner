# FAB Backup Runner

200mm 반도체 팹 물류 디지털 트윈 — 비전 기반 AMR 2대의 SMIF Pod 자동 운반과 배차 (Isaac Sim + ROS 2)

## 폴더 구조

```
FAB-Backup-Runner/
├─ app/                       # 관제 웹
│  ├─ backend/                #   배차·상태 수집·지표 API, ROS 2 브리지
│  └─ frontend/               #   관제 화면
├─ isaacpjt/                  # Isaac Sim 스크립트 (Task / Controller / main 구조)
│  ├─ assets/                 #   USD 에셋 (장비, 로드포트, 스토커, Pod)
│  ├─ common/                 #   공용 경로·설정
│  ├─ fab_scene/              #   공간 디자인
│  ├─ amr_arm/                #   AMR 차체 + 팔 결합
│  └─ scenarios/              #   1차·2차·최종 통합 실행
├─ src/                       # ROS 2 노드 (colcon build)
│  ├─ fab_interfaces/         #   공통 msg/srv
│  ├─ navigation/             #   자율주행 (경로 설정 + 위치 추적)
│  ├─ vision/                 #   비전 도킹 정렬
│  ├─ manipulation/           #   Pod 집기·놓기
│  └─ dispatch/               #   AI 배차 (3단계)
├─ docs/                      # 브리핑, 일정, 설계도, 결과
│  └─ git-rules.md            #   ★ Git·PR 규칙
└─ .github/                   # PR·이슈 템플릿
```

- 웹(관제)은 `app/`, 로봇 제어는 `isaacpjt/`와 `src/`에 기능별로 나뉩니다.
- 각 기능 폴더의 `README.md`에 담당자와 입출력이 적혀 있습니다.

## 빌드

```bash
cd FAB-Backup-Runner
colcon build --base-paths src --symlink-install
source install/setup.bash
```

## 협업 규칙

- [Git·PR 규칙](docs/git-rules.md): rebase 방식, 기능 하나 = 브랜치 하나, PR 요청까지만 (머지는 리뷰어)
- PR을 열면 템플릿이 자동으로 나옵니다. CodeRabbit이 한국어로 자동 리뷰합니다.

## 일정

![일정표](docs/schedule/일정표.png)
