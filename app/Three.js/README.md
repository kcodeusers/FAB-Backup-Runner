# FABFLOW 3DX 에셋

웹 관제와 실행 안내는 [app/frontend](../frontend/README.md)에 있다. 이 디렉토리는 3DEXPERIENCE용 OBJ·MTL과 에셋 변환 도구를 관리한다. 웹에서 쓰는 GLB와 장면 데이터는 `app/frontend/public/`에 저장한다.

## 에셋과 3DEXPERIENCE 가져오기

| 화면 객체 | 저장소 원본 |
| --- | --- |
| FAB 전체 맵 | `isaacpjt/fab_scene/fab_practice_sector_dual.usd` |
| FABMOVER | `isaacpjt/amr_arm/robot.usda` |
| 미완·완료 Pod | `isaacpjt/scenarios/integration_2nd/assets/foup_design_b/`의 USD와 텍스처 |
| 상태 미확인 Pod 및 3DEXPERIENCE OBJ | `isaacpjt/scenarios/integration_1st/assets/foup/foup_custom.usda` |
| 설비 이름과 USD prim | `isaacpjt/fab_scene/maps/fabmover_map_dual_goals.yaml` |

`exports/3dexperience/`의 OBJ와 같은 이름의 MTL은 위 USD에서 추출한 시각 메시다. 사용하는 3DEXPERIENCE 앱이나 역할에 OBJ 가져오기가 있을 때 사용할 수 있다. 맵 구조와 설비를 각각 가져오고 원점을 공통으로 맞춘다. 장비 및 스토커 OBJ는 동일한 팹 월드 좌표에 이미 배치되어 있다. FABMOVER와 Pod는 개별 로컬 원점을 유지한다. **OBJ는 미터 기준, Z가 위쪽**이다. 가져오기 중 센서나 기존 Omniverse 전용 재질이 필요한 경우 색과 투명도를 다시 확인한다.

웹 화면은 같은 형상을 변환한 GLB를 사용한다. 팹 USD에 들어 있던 샘플 FOUP는 변환에서 제외하고, 현재 재고 위치와 공정 단계에 맞춰 실제 Pod 형상을 표시한다. Dassault 3DPlay 내에서 웹 팝업이나 로봇 위치를 제어하려면 해당 뷰어 SDK와 별도로 연결해야 한다. 이 패키지는 3DEXPERIENCE 계정 또는 SDK 없이 로컬에서 실행할 수 있는 관제 화면과 3DX 가져오기용 OBJ를 제공한다.

`tools/export_assets.py`는 에셋 갱신 도구다. OpenUSD의 `pxr` 패키지가 있는 Python으로 `python3 app/Three.js/tools/export_assets.py`를 실행하면 GLB·OBJ·설비 매핑·로봇 관절 데이터를 다시 생성한다. USD의 보이는 형상과 표시 색을 사용하고, 충돌용 비가시 형상과 센서 출력은 제외한다. 로봇 메시는 4 mm 셀 기준으로 정리한 시각화용 사본이다. `python3 app/Three.js/tools/export_transport_demo.py`는 해당 저장소의 팔 계획과 dual 주행 지도를 읽어 재생 데이터를 생성하며 NumPy와 PyYAML을 사용한다.

`python3 app/Three.js/tools/export_pod_design_b.py`는 OpenUSD와 Pillow로 미완·완료 Pod의 알베도, 노멀, 거칠기 텍스처를 웹 GLB에 포함한다.

3DX에서 **데모 모드**를 켜면 작업자가 통로의 방문 지점을 무작위로 골라 걸어 다닌다. **운반 시연**을 누르면 작업자가 현재 순회를 마치고 교차로로 돌아와 AMR과 같은 시간축에서 횡단한다. 운반 경로를 갱신한 뒤 `python3 app/Three.js/tools/export_worker_demo.py`를 실행하면 dispatch의 `sim.workers.Worker`로 순회와 횡단 궤적을 다시 계산한다. 내보내기에는 Node.js 24와 dispatch 시뮬레이터의 Python 의존성이 필요하다. 데모에서는 작업자가 AMR을 보고 멈추도록 dispatch의 옆걸음과 부주의 옵션을 끈다.

웹 데모의 방진복 작업자는 Isaac의 `ObstacleSpawner`가 생성한 모델이다. `python3 app/Three.js/tools/export_worker_model.py`를 실행하면 OpenUSD와 dispatch를 사용해 작업자 GLB를 다시 생성한다.

Three.js 버전은 `app/frontend/pnpm-lock.yaml`에 고정되어 있다.
