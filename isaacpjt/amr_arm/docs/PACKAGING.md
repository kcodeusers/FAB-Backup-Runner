# Git 전달본 안내

2026-12-11 사용자 요청에 따라 Cobot3에서 제작한 FABMOVER 참고 로봇을 `isaacpjt/amr_arm/`에 옮겼다. USD 바이너리는 원본과 동일하며, 문서와 재제작 도구의 경로 안내만 이 저장소에 맞게 정리했다. 저장소의 다른 기능 폴더·공유 설정·팹 장면은 변경하지 않았다.

## 저장소에서 열기

Isaac Sim 5.1의 File → Open에서 이 폴더의 `scene.usda`를 연다. 다른 장면에 로봇만 추가할 때는 `robot.usd`를 reference한다. 기본 prim은 `/FABMOVER`, 단위 m, Z-up이다. 로봇 USD뿐 아니라 `assets/`, `layers/`, `external/`도 함께 받는다. Git LFS 포인터가 아닌 실제 바이너리 파일로 저장했다.

저장소 루트에서 실행 초안을 사용하는 명령은 아래와 같다. 설치 위치는 각 PC에 맞게 바꾼다.

```bash
ISAAC_SIM_PATH="$HOME/isaacsim"
"$ISAAC_SIM_PATH/python.sh" isaacpjt/amr_arm/scripts/run_asset.py
```

기본 실행 초안은 정지 상태로 장면을 연다. `--simulate`와 `--simulate --ros2`는 후속 물리·센서·ROS2 검증용 옵션이다. **이 전달 작업에서 Isaac Sim을 실행하거나 동작을 검증하지 않았다.**

## 포함 자료

| 경로 | 내용 |
|---|---|
| `robot.usd`, `scene.usda`, `layers/`, `assets/` | 로봇·독립 장면·메시·관절·충돌 프록시 |
| `external/isaac51/` | 공식 SICK·D455 및 MDL 종속 파일, 원본 해시 유지 |
| `config/robot.json`, `joints.json`, `sensors.json` | 좌표·치수·관절·물성 가정·센서 optical 변환/K |
| `config/ros2_contract.json` | 토픽·메시지·프레임·시간·QoS 계약 초안 |
| `config/validation_status.json` | 사용자가 미룬 실행 검증 항목 |
| `scripts/run_asset.py`, `ros2_io.py` | 후속 실행·연동 초안, 실행 미검증 |
| `handoff_navigation.md`, `handoff_manipulation.md` | 주행 담당·팔 담당 전달 조건 |
| `evidence/` | 원본 제작 무결성 기록과 CPU 메시 투영 미리보기 |
| `source_manifest.json`, `licenses/` | URL·commit·해시·제3자 이용조건 기록 |
| `docs/FABMOVER_에셋제작_지시서_20261211.md` | 전달받은 제작 기준 원문. 후속 사용자 요청에 따라 실행 검증은 보류 |
| `docs/original_delivery_manifest.json` | Cobot3 제작본의 원래 파일 해시 목록 |
| `docs/retire_legacy_assets.py.txt` | Cobot3 구형 조립 에셋 삭제 스크립트의 역사적 사본. 이 저장소에서 실행하지 않음 |
| `delivery_manifest.json` | 이 Git 전달본 전체 파일 해시 목록 |

`config/change_inventory.json`, `legacy_deletion_manifest.json`, `source_snapshot.json`과 원본 manifest의 Cobot3 경로는 과거 작업 이력이다. 이 저장소에 해당 원본 경로가 모두 존재한다는 뜻은 아니다. 원본 STEP·URDF·파생 NPZ는 Cobot3 작업공간에 보존했으며, 완성 USD를 여는 데 필요하지 않다. `docs/source_references.json`에는 기존 BEC·CK213 조사 출처를 함께 실었다.

## 재제작 도구와 패키지 확인

`build_asset.py`와 `inspect_file.py`는 원본 데이터가 필요한 제작 도구다. 다음처럼 원본 Cobot3 위치를 지정해야 한다. NumPy·SciPy·VTK·Pillow·OpenUSD 등이 준비된 제작 환경에서 사용한다. 원본 경로가 없는 팀원 PC에서는 배포된 USD를 바로 사용한다.

```bash
export COBOT3_SOURCE_ROOT=/path/to/Cobot3
# 원본 CAD/NPZ 보존 작업공간이 있을 때만 재제작
python3 isaacpjt/amr_arm/scripts/build_asset.py
python3 isaacpjt/amr_arm/scripts/build_sensors.py
```

`prepare_native_sensors.py`는 공식 URL에서 센서 캐시와 MDL 내부 텍스처를 다시 받는 제작 도구다. 이미 포함된 원본 센서 캐시를 사용하면 재다운로드할 필요가 없다. Git 전달 점검 중 발견한 MDL 내부 텍스처 6개를 공식 배포 경로에서 추가했고, `config/material_texture_dependencies.json`에 URL·해시를 기록했다. 기존 USD·MDL 바이트는 변경하지 않았다. 재제작 후에는 Git 전달 manifest를 다시 만들어야 한다.

이 업로드의 확인 범위는 복사 무결성·파이썬 문법·USD 파일 참조와 단위/축이다. SICK·D455 렌더링에 필요한 `OmniPBR.mdl`, `OmniGlass.mdl`은 설치된 Isaac renderer의 builtin이다. 독립 OpenUSD 검사에서 이 두 MDL이 unresolved인 것은 기록했으며 실제 renderer 해석은 아직 시험하지 않았다.

공개 자료 기반 차체/랙 근사 모델, CK213 외곽 프록시, 가상 운반 고정 조인트와 가정 물성을 포함한다. 청정도·구조 강도·안전 PLC·압착 파지·웨이퍼 보호 성능은 검증하지 않았다.

`.gitattributes`는 이 폴더에만 적용된다. 생성 USD와 공식 센서 캐시의 원본 바이트를 보존하고 MDL의 CRLF를 정규화하지 않는다. USDA exporter의 마지막 빈 줄은 포맷 그대로 유지한다.
