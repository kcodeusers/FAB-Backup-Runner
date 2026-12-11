# FABMOVER 참고 로봇 — 1단 평면 2×2 USD

2026-12-11 최신 사용자 구성 반영 제작본. 높은 팔 지지대와 2단 랙을 제거했다. **UR16e 장착면과 CK213 4개 받침면은 모두 Z=0.435 m**다. 차체 약 1.150×0.695 m, +X 전방·+Y 좌측·Z-up, 단위 m/kg/s.

- `robot.usd`: 로봇 참조 진입점, defaultPrim `/FABMOVER`.
- `scene.usda`: 바닥·조명·전체 보기 카메라가 있는 독립 장면.
- `layers/`, `assets/`, `external/`을 함께 유지한다. ZIP을 전체 압축 해제한 뒤 USD를 연다.
- UR16e + 실제 STEP 기반 2FGP20, 전후 D455 2개·SICK microScan3 2개를 유지했다. 센서는 시뮬레이션 제안 구성이며 BEC 출고 BOM 확인값이 아니다.
- 4개 슬롯은 X=-0.015/+0.300 m, Y=±0.160 m의 평면 2×2 배치다. 팔 가까운 두 슬롯은 S1/S2다.
- CK213은 252.5×224.2×213 mm 외곽 프록시다. 3.62 kg 적재 질량과 차체/받침 물성은 가정이며 제조사 확정 풀로드가 아니다.
- 캐리어는 가상 고정 조인트로 유지된다. 실제 잠금장치·접촉 파지·청정도·웨이퍼 보호 성능의 검증을 뜻하지 않는다.

`evidence/asset_preview.png`는 이 USD 메시의 CPU 투영 이미지이며 실제 Isaac 화면이 아니다. 표시 자세의 충돌 프록시 검사에서는 간섭이 없었지만, 가까운 두 슬롯의 제한된 파지·인출 표본 검사에서는 간섭이 확인돼 **작업 경로 적합성은 미완료**다. 자세·상승량·경로 검토가 필요하다. 상세 기록은 `evidence/near_slots_review.json`에 있다. 사용자가 USD 전달을 우선 요청하여 이 수정본의 실제 Isaac 실행 검증은 진행하지 않았다.

`config/robot.json`, `joints.json`, `sensors.json`, `validation_status.json`에서 좌표·구동·가정값·미완료 범위를 확인한다. `source_manifest.json`과 `licenses/`는 이전 확보 원본의 출처·해시·이용조건을 보존한다. 정확한 BEC 제조사 CAD 복제본이 아니며 차체/받침은 근사 모델이다. 원본 CAD와 이전 2단 에셋은 보존했다.

`run_asset.py`는 후속 Isaac 실행 초안으로 여전히 미검증이다. 재제작 도구는 기존 Cobot3 원본 작업공간을 필요로 하며 완성 USD를 여는 데 필요하지 않다. 공유 팹 설정은 변경하지 않았다. PR #4 이후의 교체 작업이며 기존 진입 경로를 유지한다. [패키징 안내](docs/PACKAGING.md), [주행 인계](handoff_navigation.md), [팔 인계](handoff_manipulation.md)를 참고한다.

![동일 데크 높이·1단 평면2×2 USD 제작 미리보기](evidence/asset_preview.png)
