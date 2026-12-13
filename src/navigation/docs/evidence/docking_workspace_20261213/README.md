# 기구학 비교 이력 — 현재 적용 목표와 구분

기존 `workspace_comparison.png`, `work_pose_samples.json`, `offline_pose_load_reference.py`와 관련 입력은 **폐기한 대각 후보 계산 이력**을 포함한다. 최신 설정이나 승인 파지 자세로 사용하지 않는다.

현재 적용한 정면 방향과 빈 로봇 후보는 [최신 보고서](../../docking_workspace_20261213.md)와 `tests/config/empty_robot_ports.json`을 따른다. 최종 팔 TCP/파지 계약은 미확정이다. 이 파일들의 계산은 관절 명령을 발행하지 않는다.

`front_*` 자료는 정면 후보를 다시 검토한 입력/결과다. IK 해가 있다는 사실, 보수적 경계 검사, 실제 빈 로봇 시험을 각각 구분한다. 실패한 더 가까운 후보를 최종 설정으로 적용하지 않았다.
