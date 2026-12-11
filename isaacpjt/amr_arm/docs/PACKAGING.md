# Git 전달본 — 기존 경로의 단층 2×2 교체

isaacpjt/amr_arm/robot.usd와 scene.usda 경로를 유지하고 같은 데크 높이·1단 평면2×2 로봇으로 교체했다. 이전 PR #4의 2단 배치는 Git 이력과 docs/history/pr4_two_level/ 기록으로 구분한다.

robot.usd의 기본 prim은 /FABMOVER, scene.usda의 로봇은 /World/fabmover_01이다. assets/·layers/·external/을 함께 받는다. 내부 참조는 상대 경로이며 .gitattributes로 USD·공식 캐시 원본 바이트를 보존한다. MDL 내부 텍스처6개와 해시는 config/material_texture_dependencies.json에 있다. OmniPBR.mdl/OmniGlass.mdl은 Isaac renderer builtin이며 이번 수정본의 실제 renderer 해석은 미검증이다.

저장소 루트에서의 후속 실행 명령:

```bash
ISAAC_SIM_PATH="$HOME/isaacsim"
"$ISAAC_SIM_PATH/python.sh" isaacpjt/amr_arm/scripts/run_asset.py
```

기본 실행 초안은 정지 상태로 장면을 연다. --simulate 및 --simulate --ros2는 후속 시험용 옵션이며 이 수정본에서는 실행 미검증이다.

| 자료 | 의미 |
|---|---|
| config/robot.json·joints.json·sensors.json | 새 배치·관절·가정 물성·센서 K/TF |
| config/validation_status.json | 실제 실행 미검증·미해결 파지/인출 간섭 |
| evidence/asset_preview.png | 새 USD 메시 CPU 투영, 실제 Isaac 화면 아님 |
| evidence/near_slots_review.json | S1/S2 제한된 IK/FCL 표본의 충돌 결과 |
| handoff_navigation.md·handoff_manipulation.md | 새 좌표·담당 범위·후속 조건 |
| source_manifest.json·licenses/ | 원본 출처·해시·이용조건 |
| docs/*original_delivery_manifest.json | 이전 로컬 제작 해시 이력 |
| delivery_manifest.json | 현재 Git 전달 파일 목록·해시 |

구형 build_asset.py는 2단 랙을 다시 만들기 때문에 활성 scripts에서 제거하고 docs/authoring_scripts/build_two_level_pr4.py.txt로 보존했다. 단층 재배치·간섭 분석의 원본 스크립트도 같은 폴더에 역사적 사본으로 뒀다. 이 사본은 Cobot3 원본 작업공간·분석 모듈을 요구하는 제작 이력이며 팀원 PC에서 바로 실행하는 도구가 아니다. 기존 제작 지시서의 2단 랙 조건은 최신 사용자 단층 배치 지시로 대체됐다.

원본 CAD·URDF·NPZ는 Cobot3에 보존했고 완성 USD의 실행 종속성이 아니다. 원본 이용조건을 유지하며 제작본 전체에 일괄 오픈 라이선스를 부여하지 않는다. 공유 팹 장면·공용 ROS2 메시지 패키지·기본 공급 흐름은 변경하지 않았다.
