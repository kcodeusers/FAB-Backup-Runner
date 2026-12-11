# FABMOVER 참고 로봇 — 2단·4개 적재 최신 설계 통합본

2026-12-11. 기존 1단 평면 2×2 에셋에 이후 대화의 변경을 실제 USD 레이어로 반영했다. 구성은 **독립 FABMOVER 참고 차체 + UR16e + 2FGP20 교체 80 mm 손가락·접촉 패드 + 수정 손잡이 FOUP 4개 + 헤드 측면 Gemini 2**다. LD-250/MiR250 모델로 되돌리지 않았다. 제조사 FABMOVER의 CAD 복제본이나 인증된 실물 조합을 의미하지 않는다.

**실행 상태:** 오프라인 USD 합성·형상·좌표·파일 물성 설정만 검사했다. Isaac 실행 화면, RGB·깊이 출력, ROS2 송수신, 정지 안정성·주행·급정지·파지·진동 시험은 이번 작업에서 실행하지 않았다. 미리보기는 실제 USD 메시의 CPU 정사영이며 생성 이미지/Isaac 화면과 구분한다. OHT 정상 공급·AMR 보조 공급 흐름과 공유 팹·주행 설정은 유지했다.

## 파일 열기

- `robot.usd` 또는 `robot.usda`: defaultPrim `/FABMOVER`. 전체 폴더를 유지하고 연다.
- `scene.usda`: 바닥·조명·`/World/Overview`와 `/World/fabmover_01` 참조가 있는 독립 장면.
- `layers/current_design.usda`: 이번 랙·FOUP·손가락·Gemini·표시 자세 및 가정 물성 수정.
- `layers/arm_collision.usda`: 원래 팔 강체에 붙는 14개 convex 충돌체.
- `baseline/`: 팔 조립체 수정과 사용자가 선택한 **전후 카메라 B안**을 보존한 이전 기준 레이어.
- `source_asset/`: 위 기준 레이어가 참조하는 기존 메시·센서 및 원본 출처 기록. 경로는 패키지 안 상대경로로 정리했다.
- 기존 루트의 `assets/`, `external/`, 다른 `layers/`와 과거 `evidence/`는 이력 보존 자료다. 최신 유효 상태는 위 진입점의 합성 결과와 `evidence/file_checks.json`을 기준으로 판단한다. 이전 전달자료를 최신 레이어 위에 복원하지 않는다.

Isaac Sim 5.1에서 장면을 **정지 상태로 열어** 확인한다. 이 전달은 시뮬레이션 재개 지시가 아니다. 후속 승인 전 `--simulate`를 사용하지 않는다. 기존 `scripts/run_asset.py`는 기본 정지 열기를 유지한 실행 초안이며, 이번에도 실행 검증하지 않았다.

## 실제 반영 내용과 치수

| 항목 | 현재 USD | 근거·상태 |
|---|---|---|
| 차체 | 약 1,150×695×435 mm, 차동 구동 설정 유지 | FABMOVER 참고 프로젝트 근사값, 제조사 MAX 확정 치수 아님 |
| 팔 장착 | X=-370, Y=0, Z=435 mm | 기존 낮은 장착면·결합 구조 유지, 높은 전용 기둥 없음 |
| 랙 | **2단×2열, 총 4개**, 팔 반대쪽 | 최신 요청을 실제 반영 |
| 받침 높이 | 하단 435 / 상단 825 mm, 피치 390 mm | 배치 제안값; 구조 강도/모든 슬롯 IK 미검증 |
| 슬롯 | S1/S2: X=250,Y=∓200,Z=435 mm; S3/S4: 같은 X/Y,Z=825 mm | FOUP 바닥 중심 좌표; 개방 방향 로봇 -X |
| 랙 폭 | **820 mm**, 차체보다 양쪽 62.5 mm 돌출 | 새 내비게이션 외곽에 포함 필요, 공유 설정에는 미반영 |
| 열 간 손잡이 외곽 여유 | 400−332.5 = **67.5 mm** | 정적 형상값; 공구 전체 접근 여유 보증 아님 |
| 하단 FOUP 상면→상단 선반 밑 | 825−18−(435+213) = **159 mm** | 정적 배치 여유; 손목/공구 경로는 별도 |
| 교체 손가락 | 직선부 폭 **80 mm**, 금속 두께 5 mm 가정 | 기존 장착 뿌리 유지, 폭 186→80 mm 테이퍼; 실제 가공품 미확보 |
| 접촉 패드 | 폭 80 mm, 두께 6 mm 가정 | 패드 압착력·마찰·웨이퍼 충격 완화 미검증 |
| Gemini 2 | 공식 Isaac 5.1 센서 USD 및 RGB/Depth/IR Camera prim | 실측 설치 CAD/렌더 출력/실제 스테레오 성능 검증 아님 |

팔과 그리퍼의 기존 조립체·관절 대상·결합점·DOF는 유지했다. 기존 표시 자세는 새 상단 FOUP와 겹쳐 **어깨 pan만 0→180°**로 바꾸고 해당 drive 목표/초기 계약을 함께 갱신했다. 표시 자세에서 적재 랙 대 팔·공구의 삼각형 교차는 없었다. 이 자세는 후방으로 돌출하므로 **주행 자세 승인이나 작업 경로 검증을 뜻하지 않는다**.

현재 표시 자세의 시각 형상 전체 bbox는 약 X=[-1.1231,0.6549], Y=[-0.4100,0.4100], Z=[0,1.4050] m이다. 차체 1.15×0.695 m만으로 통로·도킹 외곽을 만들면 안 된다. 부동소수점·미리보기 LOD 오차가 있고, 팔 자세를 바꾸면 다시 계산해야 한다.

## 수정 FOUP와 안쪽 파지

사용자 제공 `그리퍼_갈고리_설계치수.md`의 **수정된 손잡이 틈 치수**를 재사용했다. 이 문서의 갈고리·바깥 벌림·특정 상승 경로는 채택하지 않았다. 새 갈고리는 없다. 최신 별도 FOUP USD가 없다는 사용자 답변에 따라 확인된 치수로 새 프록시 형상을 만들었다.

- FOUP 자체 좌표: X 좌우 / Y 앞뒤 / Z 위, 원점은 바닥 중심. 로봇에는 Z축 -90° 회전해 배치한다.
- 몸체 폭 **212.5 mm**, 높이 213 mm. 깊이 **254 mm는 앞면 Y≈-127 mm에서 대칭으로 가정**한 값이다.
- 측면 몸체 X=±106.25 mm, 틈 45 mm, 손잡이 바 15 mm, 손잡이 포함 폭 **332.5 mm**.
- 손잡이 틈 Z=50…160 mm, 높이 110 mm; 바의 앞뒤 두께 22 mm.
- 실제 공개 CK213 외형 252.5×224.2×213 mm와 구분한다. 제조사 도어·후면 돌출·발 상세 CAD는 없어 추가로 상상해 넣지 않았다. 정밀 제조사 충돌체 완성본이 아니다.

안쪽 파지 개념에서는 손가락 폭 80 mm를 틈 높이 110 mm 안에 배치해 위아래 15 mm 여유를 두며, 금속+패드 11 mm가 45 mm 틈에 들어간다. 삽입 간격 246.5→몸체 접촉 간격 212.5 mm를 가정한다. `gap=0.418-q`이므로 접촉 q=0.2055 m로 260 mm stroke 안에 있다. 고정 jaw+이동 jaw 방식이므로 닫을 때 공구 전체의 좌우 보정도 필요하다(이 개념에서 17 mm). **현재 로봇 표시 자세는 파지 자세가 아니며, 전 슬롯 접근·인출·IK는 구현/검증하지 않았다.**

AGE-Z 완충 모듈은 검토 이력이며 이번 최신 통합에 설치하지 않았다. 손목 축/몸체 중심 정렬용 새 어댑터도 미확정이다. 거절된 49.4 mm 편심과 20/35 mm A·B안을 적용하지 않았고, 기존 어댑터를 유지했다.

## 카메라·LiDAR와 TF

전후 주행용 **D455 2개는 차체 연결 B안 흰색 후면판 브래킷/부모 프레임**을 그대로 유지했다. SICK microScan3 2개도 유지했다. 이 모델명·위치는 프로젝트 기능 대체 구성이며 BEC 출고 센서 BOM 확인값이 아니다. 이전 떠 있는 센서 경로 대신 합성 결과의 실제 경로를 `config/sensors.json`에 기록했다.

파지용 Gemini 2는 `/FABMOVER/Manipulator/links/gripper_fixed/gemini2_mount/Gemini2` 아래에 있다. 부모는 움직이는 손가락이 아닌 **고정 jaw 강체**이며 흰색 L 브래킷 두 판과 카메라 외곽 충돌체가 같은 강체를 따른다. 브래킷 치수는 프로젝트 제안이고 M3 체결홀·케이블 굴곡·제조사 플랜지 상세를 검증한 제작 도면은 아니다.

- 그리퍼 고정 프레임 기준 native 센서 루트 위치: 약 **[0.008,-298.810,109.613] mm**. 정확한 4×4 회전·이동 행렬은 `config/current_integration.json` 참조.
- 삽입 열린 자세의 FOUP 기준 RGB 광학 중심 제안 [-340,-205,105] mm, 가까운 틈 [-128.75,0,105] mm를 바라본다. 이전 치수 예시보다 렌즈면을 FOUP 쪽으로 30 mm 앞당겼다.
- [Orbbec 공식 사양](https://store.orbbec.com/products/gemini-2): 90×25×30 mm / 98 g, 깊이 범위 0.15…10 m, 이상 범위 0.2…5 m; 깊이 H/V 91/66°, RGB 16:9 H/V 86/55°. USD native 광학값은 그대로 보존했으며 실제 제품 사양과 모든 값이 일치한다고 주장하지 않는다.
- 원본 센서의 geometry scale 0.01을 유지하고 **광학 extrinsic의 회전만 정규화**해 설치했다. 스케일을 역변환해 카메라가 100배 커지는 오류를 피했다.
- 이전 이상적 광선 검사에서 가까운 손잡이는 관찰 후보이나, **반대쪽 손잡이와 패드가 덮는 접촉면은 가린다**. 실제 native IR pupil 위치와 주변 팔·랙·케이블까지 포함한 전체 관측 검증은 남아 있다.
- USD camera: -Z forward/+Y up, ROS optical: +Z forward/+Y down. 정규화한 `parent_T_ROS_optical`과 각 stream prim을 `config/sensors.json`에 기록했다. 손목이 움직이므로 base_link→파지 카메라를 고정 TF로 발행하면 안 된다.
- Gemini의 RGB/Depth/좌우 IR **native Camera prim은 실제 에셋**이다. 기존 ROS bridge에는 `enabled_in_legacy_bridge=false`로 두었다. 새로운 파지 카메라 토픽/IR 영상/CameraInfo/동기화가 구현·검증됐다고 주장하지 않는다. 기존 주행 RGB·깊이 bridge 초안은 유지한다.

## 충돌체·강체·물성

설정 검사 결과 **강체 21 / 조인트 20 / ArticulationRoot 1 / collision 80 / Camera prim 8**이다(독립 scene의 Overview 카메라는 제외). 새 센서·브래킷은 중복 강체로 만들지 않았다. 팔 6축과 그리퍼 prismatic 1축, 기존 차륜 2축을 유지했다. fixed/revolute 결합점 위치 오차는 1 μm 미만이며, prismatic의 173.8 mm anchor separation은 초기 q이므로 분리 오류와 구분한다.

| 부분 | 충돌 구성 | 물성 출처·잔여 오차 |
|---|---|---|
| UR16e | 7개 링크, 14 convex 조각 | 상완·전완은 확보된 공식 collision STL; 나머지는 원본 visual LOD 분해. 관절 오목부 근사 오차 남음. URDF 질량합 31.26 kg와 제품 참고 33.1 kg 구분 |
| 2FGP20 | 하우징·cover·changer·고정/이동 금속·패드 11조각 | 수정 손가락 실제 재질/질량 미확정. jaw 사이를 하나의 hull로 막지 않음. 각 jaw의 visual/collision은 같은 강체를 따름 |
| 수정 FOUP | 몸체 1 + 손잡이 6, 각 캐리어 7조각 | 도어·후면·발/웨이퍼 세부 형상 누락. 균일 외곽 근사 관성 |
| 새 랙 | 4 tray + 2 rear post + crossbar | 단순 box, 균일 Al 밀도 2700 kg/m³ 가정; 중공·가공/볼트 제외 |
| Gemini/브래킷 | 카메라 보수적 외곽 hull + 판 2개 | 질량을 고정 jaw에 한 번 합산, 별도 nested 강체 없음 |

| 질량 항목 | 현재 파일 값 | 해석 |
|---|---:|---|
| gripper_fixed | 4.55327 kg | 기존 표준 손가락 기준 가정 4.4 + 카메라 0.098 + 브래킷 계산 0.025272 + 케이블 가정 0.030 |
| gripper_moving | 0.670 kg | 기존 분할 가정 유지; 80 mm 교체품을 실제로 잰 값 아님 |
| 어댑터 | 0.450 kg | 기존 allowance 유지 |
| 수정 FOUP 1개 | 3.620 kg | 공개 제품 2.93 kg와 웨이퍼 계산에서 온 기존 placeholder; 수정 손잡이 포함 실측값 아님 |
| 공구+어댑터+파지 FOUP 가정합 | 약 **9.293 kg** | UR16e 16 kg 정격만으로 모멘트·CG·자세·감속 허용을 보증하지 않음 |
| base_link | 217.66675 kg | 기존 202.6−옛 fixture allowance 6 + 새 실체 Al 랙 계산 21.06675; 실제 차체/랙 CG 미확정 |
| 전체 | 약 **279.080 kg** | 기존 구성+수정 프록시의 가정 합계, 실물 FABMOVER 중량 아님 |

질량 양수, 주관성 양수와 관성 삼각 부등식을 확인했다. 카메라 형상 중심·랙 균일체 중심은 **계산용 가정 CG**이며 실제 CG로 취급하지 않는다. 기존 표준 그리퍼 5.07 kg를 수정품 확정 중량으로 쓰지 않는다. 링크별 질량·CG·관성축·출처는 `config/robot.json`과 `evidence/file_checks.json`, 마찰·반발·접촉 offset은 `evidence/contact_settings.json`에 있다. 원본/계산/가정을 구분한다.

기존 4개 `*_VIRTUAL_TRANSPORT_LOCK`은 새 FOUP 위치에 맞춰 유지했다. 이는 실물 잠금/파지 성공을 의미하지 않으며 동역학 재개 전 담당자가 명시적으로 해제·제어해야 한다. 새 가상 고정이나 충돌 제외로 이번 겹침을 숨기지 않았다. 기존 인접 링크의 collisionEnabled=false 설정은 보존한 항목이며 모든 자기 충돌을 검증했다는 의미가 아니다. **서스펜션/AGE-Z/웨이퍼 충격 모델은 구현·검증하지 않았다.**

## 검사·이미지·인계

- `evidence/robot_before_after.png`: 실제 메시 기반 전체 변경 비교.
- `evidence/gripper_gemini2_detail.png`: 교체 손가락·패드·측면 센서 확대.
- `evidence/collision_before_after.png`, `contact_detail.png`: 충돌체 겹침/접촉부의 오프라인 비교. 실제 물리 접촉 시험 아님.
- `evidence/file_checks.json`: 이번 통합본의 설정 검사. `baseline` 또는 옛 evidence의 결과와 혼동하지 않는다.
- `evidence/manifest.json`, `config/native_sensor_dependencies.json`: 상대경로·크기·SHA256, 공식 센서 URL/원본 해시.
- `handoff_navigation.md`, `handoff_manipulation.md`: 분기별 조건과 미해결 사항.

USD 설정 검사(Isaac/타임라인 미시작):

```bash
# Python 환경에 usd-core, numpy, scipy, trimesh, python-fcl 필요
python3 scripts/check_asset.py
# 선택: Pillow와 한글 Noto 폰트가 있으면 CPU 미리보기
python3 scripts/preview_asset.py
```

검사 스크립트는 현재 합성 결과로 config 계약과 evidence를 갱신한다. NVIDIA SDK의 `OmniPBR.mdl`/`OmniGlass.mdl`은 오프라인 USD resolver에서 unresolved로 남는 runtime builtin 의존성이다. **미해결 로컬 메시·USD 파일은 0개**였으며, Isaac 렌더러 실행 완료를 뜻하지 않는다.

원본 CAD/라이선스/이전 에셋은 보존했다. 별도 통합본 생성 시점에 확인한 팀 기준 에셋과 B안 원본의 해시·불변 기록은 `config/current_integration.json`, 추가 출처는 `source_asset/source_manifest.json`과 `licenses/` 참조. 원본 OnRobot STEP·URDF를 수정하지 않았다. 새 형상·충돌 조각은 별도 레이어다. 다른 팀의 팹 장면·공유 인터페이스·주행 설정 파일을 변경하지 않았다. 사용자의 구현 범위는 AMR 경로·도킹·위치 추적이며 전체 팔 제어를 사용자에게 넘기지 않는다.

![전체 로봇 변경 비교 — 실제 메시 CPU 투영](evidence/robot_before_after.png)

![손가락·패드·Gemini 2 확대 — 실제 메시 CPU 투영](evidence/gripper_gemini2_detail.png)
