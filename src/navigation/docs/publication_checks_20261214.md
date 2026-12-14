# 최신 main 반영·게시 전 검사 — 2026-12-14

- 기존 `fix/amr-front-docking` 미커밋 작업트리를 변경하지 않고 별도 스냅샷으로 보존했다.
- 원격 main `e2d4eab8934b5384a804f99883d5cfac364d1f10`을 fetch한 뒤 새 `feat/amr-lidar-passing` 브랜치를 만들었다. 게시 직전에도 `git pull origin main --rebase`와 충돌 검사를 실행한다.
- 현재 변경 대상은 `src/navigation`뿐이다. 최신 main의 백엔드 통합 기록·DeviceJob 접점과 사용자 지도 `--map-yaml`을 유지했다. 팔·관제·카메라·공통 메시지 원본을 수정하지 않았다.
- 3-way 병합 충돌은 직접 검토했고, 자동 병합이 중복으로 만든 취소 메서드를 제거해 검증된 단일 정의를 유지했다. Python AST에서 중복 정의가 없는지 확인했다.
- 사용자 지정 지도/기본 지도의 두 대 프로필 준비 검사를2개 추가했다. 원본 지도 보존과 두 로봇의 동일 지도 참조를 확인하며 실제 프로세스를 시작하기 전 중단하는 설정 검사다.

## 결과

| 검사 | 결과 |
|---|---|
| 기본 안전·명령 제한·native scan 변환·정차 유지·launch·지도 준비 | 32개 통과 |
| 최신 fab_interfaces 기반 관제·ROS·주행·도킹·오른쪽 회피 경계 | 69개 통과 |
| 실제 DDS DeviceJob 취소/재개·중복·미확정 목적지 거부 계약 | 통과; Nav2·오도메트리는 모의 입력 |
| 문법·중복 메서드·문서 링크·충돌/공백 검사 | 게시 전 확인 |

최초 통합 검사에서는 시스템 Python에 FastAPI가 없어 백엔드 모듈 import가 실패했다. 기존 `/tmp/fab-backend-integration-venv`의 설치 패키지를 연결하고69개 전체 검사를 다시 실행해 통과했다. 저장소 의존성이나 관제 코드를 변경해 우회하지 않았다. 최신 main의 `fab_interfaces`는 `/tmp/amr-publish-interfaces`에 별도 빌드했다. 빌드는 성공했고 `CATKIN_INSTALL_INTO_PREFIX_ROOT` 미사용 CMake 경고가 있었다. 임시 build/install/log는 PR에 포함하지 않는다.

[검사 로그와 소스 대조](evidence/publication_20261214/)에 기록했다. 원본 전체 게시 작업 이력은 로컬 `Cobot3/output/navigation_publish_20261214`에 보존한다.

## 실제 물리 시험과의 관계

[직전 실제 팹 속도 시험](right_hand_speed_20261214.md)의 핵심 주행·센서 소스13개는 동기화 후에도 바이트 단위로 동일하다. 로봇/FAB 에셋 경로도 원래 시험 HEAD와 이번 main 사이에 변경이 없었다. 런처는 main의 사용자 지도 옵션을 추가 보존했으며 기본 지도의 실행 경로를 유지했다.

동기화 후 새로운 물리 시험을 했다고 보고하지 않는다. 이번 단계의 새 검증은 위 자동/설정/DDS 계약 검사다. 두 대 실제 물리 교행·도킹 결과와 약13.9sim초의 새 계획 대기 제한은 직전 보고서를 그대로 따른다. README와 기존 이력·실패/중단 기록을 함께 보존한다.
