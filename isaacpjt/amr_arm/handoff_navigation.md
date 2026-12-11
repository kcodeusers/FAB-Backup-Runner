# 주행·도킹·위치 추적 분기 인계

새 에셋은 `robot.usd`, 독립 장면은 `scene.usda`다. 기존 LD-250/MiR250 조립 USD는 사용자 요청으로 삭제했다. 공유 팹 설정을 교체하지 않았다. OHT 정상 공급·AMR 보조 공급 유지.

- 사용자는 AMR 경로·도킹·위치 추적 담당. 전체 팔 파지 제어는 다른 팀원 담당.
- 로봇 기준점은 구동 차축 중앙 바닥 투영점, m/Z-up/+X 전방/+Y 좌측. 차동 구동, 반경 0.10 m·윤거 0.48 m는 제안값이다.
- 차체 근사 외형 1.150×0.695×0.435 m에 센서/공구 돌출이 있다. `evidence/file_authoring.json`의 초기 시각 경계와 링크별 경계를 참고하되 footprint·회전 점유 영역·운영 안전 여유는 후속 검증으로 확정한다.
- 전후 SICK 2개·D455 2개는 시뮬레이션 대체 센서 구성. 실제 BEC BOM 미확인. `config/sensors.json`에 mount/optical 변환·K·prim 경로. RGB/깊이 비정렬.
- `config/ros2_contract.json`: 로봇별 `/fabmover_01/...`, `fabmover_01/odom→base_link` 및 센서 TF. `map→odom`은 위치 추적 측에서 발행. `/clock`은 전체 장면에서 한 곳만 발행. 외부 노드는 use_sim_time 활성화.
- 초기 팔 자세는 표시 후보, `travel_pose_approved:false`. 주행 중 팔 유지·인터록·가상 잠금 상태와 실제 속도 제한은 검증 후 확정한다. 기본 cmd_vel 제한 제안 0.2 m/s·0.4 rad/s, 통신 타임아웃 시 정지 초안.
- 도킹 작업 가능 영역·로드포트 접근 방향·정차 허용 오차는 미정. `approved_docking_workspace:null`. 원본 팹 로드포트와 검증 장면에 아직 연결하지 않았다.
- 단순 고정 지지부는 실제 caster/서스펜션/전방향 주행의 검증된 재현이 아니다. 전체 질량·구동·접촉 물성은 가정 포함. 평탄 주행조차 아직 실행하지 않았다.

후속 검증: Isaac에서 공개된 사용자 화면으로 로딩, 짧은 0.5 m 주행·30° 회전, 실제 RGB/깊이/LiDAR와 외부 ROS2 수신, TF·시간·센서 가림, 두 namespace 운용 확인. 이번 제작 작업에서는 전부 미실행이다.
