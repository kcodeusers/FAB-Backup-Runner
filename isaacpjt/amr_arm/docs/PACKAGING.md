# 최신 통합본 패키징

robot.usd/usda → layers/current_design + layers/arm_collision + baseline/robot_candidate → source_asset의 상대 참조다. source_asset, baseline, layers, config, licenses를 함께 전달한다. 옛 단일 층 README/evidence는 이력으로 보존되며 최신 README와 evidence/file_checks.json이 우선이다.

USD는 에디터에서 정지 상태로 열어 검토한다. 자동 시뮬레이션/파지 시험을 수행하지 않는다. scripts/run_asset.py는 미래 실행 초안이며 기본 정지다. Gemini native Camera는 사용 가능하지만 기존 ROS bridge에서는 꺼져 있다. 원본 CAD는 Cobot3 source 경로에 보존했고 source_asset/source_manifest.json을 재사용했다.
