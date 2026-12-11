# 변경 범위

2026-12-11: 새 활성 레이어 current_design/arm_collision, 이전 선택 B안 및 참조 메시의 상대경로 사본, 2단·4개 랙/수정 손잡이FOUP/80mm 손가락·패드/Gemini2, 초기 어깨pan180°, 가정 물성/센서 계약/상세README·분기인계·정적 증거를 추가했다.

기존 원본 assets/external/layers와 원본 CAD·라이선스는 삭제하지 않았다. 다른 기능 폴더·팹 장면·주행 설정·공통 메시지는 수정하지 않았다. 전후 주행센서 B안 위치/부모, 팔관절 연결/장착부/어댑터 구조는 보존했다. 새 원통/편심어댑터/갈고리/AGE-Z/서스펜션을 추가하지 않았다. dynamics·실제카메라출력 미실행.

run_asset/ros2_io 초안은 표시문구·실제 arm hierarchy 참조·Gemini legacy bridge 비활성 필터만 수정했다. 제어구현 확장/실행검증이 아니다.

기존 feat/gripper-camera는 고유 커밋이 없음을 확인 후 새 feat/fabmover-current를 최신 origin/main에서 생성하고 로컬 기존브랜치를 삭제했다. 원격에는 같은 이름 브랜치가 없어 원격삭제 대상이 없었다. PR은 main 대상이며 병합하지 않는다.
