# FABMOVER 참고 독립 로봇 USD — 제작본, 2026-12-11

최신 사용자 요청에 따라 기존 조립 로봇 에셋을 삭제하고 **독립 FABMOVER 참고 차체 + UR16e + 실제 2FGP20 CAD 기반 그리퍼 + 2단×2열 고정 랙** 1종을 새로 작성했다. 이 문서의 ‘작성’은 동작 검증 통과를 뜻하지 않는다. **사용자가 검증을 다음 작업으로 분리했으므로 Isaac Sim을 실행하지 않았다.**

- **담당**: 강승묵 — AMR 작업 경로·도킹·위치 추적. 팔 전체 파지·적재 제어는 다른 팀원 담당.
- **입출력**: [ROS2 연동 계약](config/ros2_contract.json), [주행 인계](handoff_navigation.md), [팔·그리퍼 인계](handoff_manipulation.md). 현재 실행 검증은 미완료.

## 파일 열기

- `robot.usd`: 로봇 단일 참조 진입 파일, 기본 prim `/FABMOVER`.
- `scene.usda`: 바닥·조명·전체 보기 카메라가 있는 독립 장면. `/World/fabmover_01`에 로봇을 참조한다.
- `layers/`, `assets/`, `external/`을 함께 유지한다. 진입 USD만 다른 폴더로 복사하면 참조가 끊긴다. 내부 참조는 상대 경로다.
- 작성 대상은 설치된 Isaac Sim **5.1.0-rc.19+release.26219.9c81211b.gl**이다. 설치 버전·공유 프로젝트 설정은 변경하지 않았다.
- 이후 실행을 위한 `scripts/run_asset.py`를 첨부했다. 기본값은 장면을 열고 정지 상태로 유지한다. `--simulate`는 물리·센서 실행, `--simulate --ros2`는 ROS2 연동을 요청하는 옵션이다. **이 실행 스크립트 자체도 아직 실행하지 않았다.** 이번 전달에 자동 주행·파지 시나리오는 없다.

```bash
ISAAC_SIM_PATH="$HOME/isaacsim"  # 설치 위치에 맞게 변경
"$ISAAC_SIM_PATH/python.sh" isaacpjt/amr_arm/scripts/run_asset.py
```

## 작성한 구성

| 구성 | 작성 내용 | 근거·한계 |
|---|---|---|
| 독립 차체 | 차동 구동 2축, 4개 단순 지지부, 약 1150×695×435 mm 차체 | FABMOVER 구조 참고 신규 근사 모델. LD-250·MiR250 차체를 재명명하거나 참조하지 않음. 차체 높이·물성·구동 세부치는 제안/가정 |
| 팔 | UR16e 공식 메시·URDF 기반 6축, 한쪽 길이 끝 지지대 | 기존 출처/해시 재사용. URDF 질량 합 31.26 kg과 공개 제품 중량 33.1 kg 차이를 유지 |
| 그리퍼 | 2FGP20 STEP 분할 메시, 고정 턱 1개·직선 이동 턱 1개 | 표준 개구 158–418 mm; `gap=0.418-q`, `q∈[0,0.260] m`. 원본 메시 전체 스케일 조정 없음 |
| 어댑터 | 플랜지 앞 20 mm 공간·판, 퀵체인저 CAD 외형 | 0.45 kg 추가 질량은 가정. 실제 체결 패턴·호환 부품 미확정 |
| 랙 | 팔 반대 끝, 폭 660×깊이 320 mm, 2단×2열, 고정 선반 | 서랍 없음. 선반 지지면 Z=530/1010 mm, 단 간격 480 mm 제안. 하단 인출 접근/간섭 미검증 |
| 캐리어 | CK213 4개, 외형 252.5×224.2×213 mm 1:1 프록시 | 정확한 제조사 접촉 형상 아님. 제품 중량 2.93 kg; 적재 3.62 kg/개는 과거 계산 가정 |
| 운반 유지 | 4개 `*_VIRTUAL_TRANSPORT_LOCK` 고정 조인트, 위치 스토퍼 외형 | `simulated_fixed_attachment`. 실제 해제식 잠금장치·마찰 파지·웨이퍼 보호 성능 구현/검증 아님 |
| LiDAR | SICK microScan3 공식 Isaac 5.1 계층·OmniLidar 2개, 전후 대각 | Profile_6 20 Hz 제안. 보호 필드 9 m와 측정 farRange 64 m를 구분. BEC 출고 BOM 아님 |
| 카메라 | D455 공식 Isaac 5.1 계층 2개, 차체 전후방 | RGB·pseudo-depth 카메라 prim 4개, 640×360·15 Hz 제안. 손목 카메라 아님. IR·IMU 비활성 |

시각 메시, 별도 충돌 프록시, 관절·구동, 질량·관성, 센서 참조를 분리했다. 관절은 총 20개(가동 9축: 주행 2+팔 6+그리퍼 1), 강체 21개로 작성했다. 충돌 형상은 팔 visual convex hull과 그리퍼의 나뉜 단순 형상이며 제조사 정밀 충돌 모델과 다르다. 물성의 공식 근거와 가정 구분은 `config/robot.json`에 있다. 차체·랙·센서 합산 질량, 관성, 마찰, 구동 게인은 가정이며 실제 FABMOVER 동특성으로 쓰면 안 된다. 실제 FABMOVER 서스펜션 구조는 확인되지 않아 구현하지 않았다.

FABMOVER MAX의 1150×695×1950 mm는 공개 완성 시스템 참고치다. 1950 mm를 차체 높이 또는 이 4슬롯 모델의 확정 높이로 사용하지 않았다. 정확한 BEC CAD·상부 인터페이스가 없는 부분은 근사 형상이다. CK213 도어·돌출부·압착 한계·접촉 금지면은 미확정이다. 팔 끝 하중은 5.07+3.62+0.45=9.14 kg 가정에 추가 배선 등을 더해야 하며, 정격 16 kg 이내라는 이유만으로 자세·동하중·파지를 승인하지 않는다.

## 좌표·센서·연동

단위 m/kg/s, Z-up, `base_link`는 구동 차축 중간의 바닥 투영점, +X 전방·+Y 좌측·+Z 위다. 팔 지지면 제안 위치는 `[-0.370,0,0.970] m`, 랙 중심 X는 +0.335 m다. CK213은 세운 상태로 짧은 폭 W=224.2 mm를 가로질러 파지하도록 계약을 두었다. 선반 개방 방향은 −X(팔 방향)다. 17 mm 상승·311.25 mm 인출은 스토퍼와 선반/캐리어 길이에 따른 **기하학적 제안**이며 실행/IK/간섭 검사가 아니다.

초기 팔 각도 `[0,-110,140,-120,-90,0]°`는 표시용 접힘 후보이며 승인된 주행 자세가 아니다. 센서·공구 돌출을 포함한 초기 시각 경계는 `evidence/file_authoring.json`에 있다. 이것을 주행 footprint나 회전 시 전체 점유 영역으로 바로 채택하지 않는다. 도킹 가능 영역과 로드포트별 작업 자세는 미정이며 공유 팹 장면은 바꾸지 않았다.

`config/sensors.json`에 실제 native prim 경로, 센서 기준 변환, RGB/깊이 각각 K와 optical TF를 기록했다. USD 카메라는 −Z 전방·+Y 위, ROS optical은 +Z 전방·+X 우측·+Y 아래다. RGB와 깊이는 원본의 다른 광학 기준점을 유지하므로 **정렬 영상이 아니다**. 깊이는 이후 실제 `distance_to_image_plane`의 optical Z[m]를 `32FC1`로 내보내는 계약이다. 무효 깊이는 NaN, 무효 scan은 inf로 처리하는 초안 코드다. 이상적인 pinhole이며 실제 스테레오 노이즈·왜곡·안전 PLC·USB 드라이버의 재현은 아니다.

`config/ros2_contract.json`과 두 인계 문서를 사용한다. `/clock` 단일 발행자, 각 로봇의 namespace·TF 분리, 외부 노드의 `use_sim_time` 설정이 필요하다. cmd_vel, odom, joint_states, TF, LiDAR scan/points, 전후 RGB·깊이·CameraInfo를 위한 코드만 작성했으며 실제 ROS2 subscriber 수신은 다음 검증 범위다. `map→odom`은 위치 추적 분기 소유다. 팔은 기본 실행 초안에서 표시 자세를 유지하며 전체 파지 제어는 다른 팀원 담당이다.

## 제작 확인과 미실행 검증

`evidence/asset_preview.png`는 **USD 실제 메시를 CPU로 투영한 제작 미리보기**다. 생성형 이미지·실제 Isaac 화면·센서 출력이 아니다. 파일 열기, 단위/축, 강체·관절·센서 prim 수, 메시 및 재질 참조, 파이썬 문법과 원본 해시의 제작 무결성만 확인했다. 정적 배치 미리보기는 충돌 검사를 대신하지 않는다.

![USD 제작 미리보기 — 실제 Isaac 화면 아님](evidence/asset_preview.png)

Isaac 로딩·주행·급정지·회전·요철·RGB/깊이·LiDAR·ROS2 외부 수신·낮은 2슬롯 취출·연속 간섭·파지/미끄럼·2대 운용은 모두 `not_tested_by_user_request`다. `config/validation_status.json`에 분리했다. ISO 청정 등급·웨이퍼 보호 성능·안전 기능·완성 시스템 적합성은 주장하지 않는다.

## 출처와 기존 에셋 삭제

`source_manifest.json`, `config/source_snapshot.json`, `config/native_sensor_dependencies.json`, `licenses/`에서 기존 원본 경로·URL·commit·SHA256·라이선스 범위를 추적한다. OnRobot CAD와 NVIDIA 센서 파일은 공개 다운로드 가능하다는 이유만으로 오픈 라이선스나 재배포 허가를 부여하지 않았다. 이 폴더는 사용자 요청에 따른 Git 전달본이다. 원본 작업환경의 경로·삭제 기록은 이력으로 보존했으며, 원본 CAD·URDF·파생 NPZ는 본 Git 전달본의 실행 종속성이 아니다. 재제작에는 별도 원본 작업공간이 필요하다. [패키징 안내](docs/PACKAGING.md)를 참고한다.

`config/legacy_deletion_manifest.json`에 삭제한 구형 조립 USD·전달 ZIP의 경로/해시를 기록했다. ZIP 속 비-USD 자료는 `*_sources_reports_only.zip`으로 모두 보존했다. 원본 CAD·공식 source USD·메시·라이선스·검사 JSON·기존 보고서·영상은 남겼다. 과거 보고서의 삭제된 조립 USD 링크는 역사적 기록이다. 다른 대화의 `foup_digital_twin/` 변경은 수정하지 않았다. 이 삭제 기록은 Cobot3 원본 작업공간에서 수행한 기록이며 FAB-Backup-Runner의 다른 폴더를 삭제했다는 뜻이 아니다. 공유 공급 흐름은 OHT 정상 공급·AMR 보조 공급을 유지한다.
