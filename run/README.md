# 직접 실행 명령 (통합 브랜치 `feat/dispatch-avoid-sim`, 폴더 `~/Desktop/FBR-integrate`)

모든 명령은 이 폴더에서, 터미널마다 하나씩 실행합니다. 스크립트가 경로·ROS_DOMAIN_ID(151)를 알아서 맞춥니다.

## A. 장애물 회피 + AMR 2대 충돌 방지 (Isaac Sim)

```bash
cd ~/Desktop/FBR-integrate && ./run/isaac_executor.sh          # 터미널 1: "AMR 2대 준비" 뜰 때까지 대기
cd ~/Desktop/FBR-integrate && ./run/avoid_test.sh 1            # 터미널 2: 교차 1구간 (3 = 3구간)
```

- 테스트 끝날 때까지 Isaac 창을 닫지 마세요. 창을 닫으면 실행기가 종료되어 남은 구간은 FAIL로 찍힙니다.
- 테스트는 한 번에 하나만. 두 터미널에서 동시에 avoid_test를 돌리면 명령이 섞여 간격·카운터가 엉터리가 됩니다.
- 센서 비교: `AVOID=lidar ./run/isaac_executor.sh` (lidar / vision / fusion / off)
- 창에서 `/World/NavObstacles` 아래 큐브를 로봇 길로 끌어다 놓으면 바로 우회 경로를 다시 짭니다.

## B. 통합 관제 시스템 (main 관제 + 핫 랏 AI 배차)

```bash
cd ~/Desktop/FBR-integrate && ./run/api.sh                     # 터미널 1: 화면 http://127.0.0.1:8000
cd ~/Desktop/FBR-integrate && ./run/mock_devices.sh            # 터미널 2: 인터페이스 빌드 + AMR 모사 장치
cd ~/Desktop/FBR-integrate && ./run/bridge.sh                  # 터미널 3: API <-> ROS 2 브리지
cd ~/Desktop/FBR-integrate && ./run/fabflow_scene.sh           # 터미널 4 (선택): Isaac 연습 팹 상태 표시
```

- AI 배차(핫 랏 우선): 터미널 1을 `FAB_POLICY=ai FAB_HOT_PODS=pod_03 ./run/api.sh` 로 실행
- 진행 확인: `curl -s http://127.0.0.1:8000/api/control/overview`
- 흐름: 스토커(s3) 이동 → 적재(S3/S4) → tool1 이동 → `arrived_loaded`. 하역은 범위 밖이라 1건 운반 후 멈춥니다. 다시 하려면 api.sh 재실행(새 DB).
- A의 회피 실행기와 B의 fabflow_scene.sh는 둘 다 Isaac을 띄우므로 동시에 켜지 마세요.

끄기: 각 터미널에서 Ctrl+C.
