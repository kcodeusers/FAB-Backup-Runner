# fab-des-simulation — 실제 팹 이산 사건 시뮬레이션 (OHT + AMR 통합 관제 검증)

FAB Backup Runner 팀의 **이산 사건 시뮬레이션(DES) 최종본**입니다.
실제 300 mm 팹 공개 데이터(SMAT2022 + SMT2020)로 팹 전체(레일 11.2 km, OHT 500대, 장비 1,068대)를 재현하고,
**기존 OHT 운영(A)** 과 **우리 통합 관제(C: OHT + AMR 40대, 예측 배차·정체 예측·핫 랏·인계)** 를 같은 조건에서 비교합니다.

목표: **생산량은 그대로 유지하면서, 운반 시간과 최악 상황(꼬리 지연)을 줄인다.**

## 최종 결과 (튜닝에 안 쓴 시드 10~17, 60분, `*` = 95% 신뢰구간 유의)

| 시나리오 | 운반 평균 A → C | 운반 p95 A → C | 최악 시드 p95 A → C | 핫 랏 A → C | 생산량 A → C |
|---|---|---|---|---|---|
| 평상시 (OHT 500대) | 138.9 → 133.5 (-3.9±1.8%*) | 228 → 219 (-4.0±2.1%*) | 238 → 227 | 138.7 → 132.2 (-4.3±5.9%) | 1053 → 1053 (+0.0±0.6%) |
| 하이닉스 밀도 (OHT 374대) | 137.5 → 130.2 (-5.3±1.7%*) | 220 → 208 (-5.4±2.3%*) | 235 → 218 | 131.6 → 127.3 (-3.2±3.7%) | 1056 → 1054 (-0.2±0.5%) |
| OHT 고장 4회 (각 5분) | 144.0 → 136.7 (-4.9±3.5%*) | 244 → 228 (-6.0±7.2%) | 262 → 240 | 137.6 → 132.3 (-3.6±6.4%) | 1058 → 1049 (-0.8±0.8%*) |
| OHT 무작위 고장 (시간당 약 2대) | 158.7 → 140.0 (-9.1±12.7%) | 357 → 226 (-15.7±22.7%) | 1163 → 247 | 162.0 → 143.0 (-1.3±27.1%) | 1053 → 1054 (+0.1±0.4%) |
| 레일 30분 차단 (베이 1곳) | 149.7 → 143.9 (-3.8±3.2%*) | 240 → 229 (-4.6±3.1%*) | 263 → 241 | 153.9 → 140.8 (-8.1±5.8%*) | 1051 → 1056 (+0.4±0.7%) |
| 복합 예외 | 162.5 → 153.8 (-5.2±5.7%) | 293 → 273 (-6.4±10.1%) | 352 → 340 | 171.5 → 154.6 (-8.8±11.1%) | 1056 → 1056 (+0.0±0.7%) |
| OHT 부족 250대 | 135.3 → 126.8 (-6.2±1.6%*) | 213 → 200 (-6.4±2.2%*) | 220 → 205 | 128.9 → 123.3 (-4.1±3.9%*) | 1054 → 1055 (+0.1±0.3%) |
| OHT 부족 150대 | 144.8 → 126.0 (-12.6±4.8%*) | 243 → 195 (-17.8±10.5%*) | 314 → 202 | 142.1 → 124.4 (-12.3±3.7%*) | 1053 → 1058 (+0.5±0.6%) |

- 생산량은 모든 시나리오에서 ±0.8% 안 (장비 가동률이 생산을 정함).
- OHT가 부족하거나 고장 날수록 효과가 커짐. 개선의 주된 출처는 관제 알고리즘이고, 실물 AMR(FABMOVER)은 우리 관제 아래서만 손해 없이 최악을 막음.
- 전체 지표·해석·가정: [docs/DES_final_report.md](docs/DES_final_report.md)

## 폴더 구조

| 경로 | 내용 |
|---|---|
| `realfab/` | 팹 시뮬 본체 (OHT 운동·ZCU·호이스트, 장비 공정·고장·PM, AMR, 예외 상황, 검증·3D) |
| `fbr_dispatch/` | 배차 엔진 (롤링 헝가리안, 예측 배차, 정체 예측, ETA·비용, 모드 A·S·B·C) |
| `tools/build_smat_fab.py` | SMAT2022 원본 엑셀 → `data/fab_smat2022_ds4.json` 변환 |
| `tests/` | pytest |
| `results/` | 최종 검증 결과 (`verify_real.txt/json`), AMR 민감도 |
| `docs/` | 최종 정리 문서, AMR 물리량 근거, 3D 화면 캡처 |

## 실행 방법 (Ubuntu, Python 3.10+)

```bash
cd fab-des-simulation
pip install numpy scipy matplotlib openpyxl        # 또는 sudo apt install python3-numpy python3-scipy python3-matplotlib python3-openpyxl

# 1) 팹 데이터 만들기 (SMAT2022는 라이선스 표기가 없어 변환 결과를 커밋하지 않음)
git clone --depth 1 https://github.com/kwoo-lee/SMAT2022.git ~/SMAT2022
python3 tools/build_smat_fab.py ~/SMAT2022        # → data/fab_smat2022_ds4.json

# 2) 테스트
python3 -m pytest -q                              # 13 passed

# 3) 3D 관제 화면 (A vs C 각 10분 재생, OHT 500대) → results/real3d.html 을 브라우저로 열기
python3 -m realfab.make3d

# 4) 2D 실시간 화면 (베이 확대)
python3 -m realfab.view2d --zoom B17

# 5) 최종 검증: 8개 시나리오 × A·S·B·C0·C × 시드 10~17 (4코어 약 2시간, 같은 결과 재현)
python3 -m realfab.verify --scenario all

# 일부만 / 빠른 확인
python3 -m realfab.verify                                         # 평상시·하이닉스·고장 4회 (약 35분)
python3 -m realfab.verify --scenario base --seeds 2 --minutes 5 --out results/smoke.txt   # 몇 분짜리 확인
python3 -m realfab.verify --scenario base --set amr_dock=12       # 민감도 (AMR 도킹 0.1 m/s)
```

시나리오 이름: `base`(OHT 500), `hynix_density`(374), `breakdown`(고장 4회), `oht_fail`(무작위 고장), `rail_block`(레일 차단), `exceptions`(복합), `oht_250`, `oht_150`.
모드: A 기존 · S 강한 기준선 · B AMR만 추가 · C0 알고리즘만 · C 통합 관제.

## 참고

- `data/fab_smat2022*.json`, `results/*.html` 은 `.gitignore` 로 커밋 제외 (데이터 라이선스, 3D 파일 15 MB).
- 검증 도구는 재현성을 위해 `PYTHONHASHSEED=0` 으로 자동 재실행됨.

## 참고 논문·자료 (원문 찾기용)

| 무엇에 썼나 | 출처 |
|---|---|
| 팹 레이아웃·레일·ZCU·장비·OHT 사양·검증 지표 | K. Lee, S. Song, D. Chang, S. Park, "A New AMHS Testbed for Semiconductor Manufacturing," WSC 2022 — https://informs-sim.org/wsc22papers/339.pdf · 데이터 https://github.com/kwoo-lee/SMAT2022 |
| 공정 경로·처리 시간·고장·PM·Q-time | D. Kopp, M. Hassoun, A. Kalir, L. Mönch, "SMT2020—A Semiconductor Manufacturing Testbed," IEEE Trans. Semiconductor Manufacturing 33(4):522–531, 2020 |
| OHT 5 m/s, 적재·하역 각 25 s | J. Ahn 외, "Schedule-Informed Empty-Vehicle Dispatching for OHT Systems in Semiconductor Manufacturing," Systems 14(11):1336, 2026 — https://www.mdpi.com/2079-8954/14/11/1336 |
| 베이 크기·인트라베이 OHT ≤ 15대 | J. Tung, T. Sheen, M.-C. Kao, C.H. Chen (TSMC), "Optimization of AMHS Design for a Semiconductor Foundry Fab by Using Simulation Modeling," WSC 2013, pp. 3829–3839, DOI 10.1109/WSC.2013.6721742 |
| 하이닉스 OHT 밀도 | 전자신문 2023-11-24 "SK하이닉스, AI로 웨이퍼 옮긴다" — https://m.etnews.com/20231124000184 |
| OHT 교차로 자동 감속 | SK하이닉스 뉴스룸 2019-01-24 "웨이퍼를 실어 나르는 자율주행 시스템, OHT" — https://news.skhynix.co.kr/carrying-wafers/ |
| AMR 가감속 | KUKA KMR iisy 사양 — https://www.kuka.com/en-us/products/mobility/mobile-robot-systems/kmr-iisy-autonomous-mobile-cobot |
| OHT 고장 처리 절차 | fab24hr AMHS Engineer — https://fab24hr.com/en/blog/amhs-engineer/ |
| AMR 실물 값 | 팀 FABMOVER 에셋·fbr_nav v2 — [docs/AMR_physics.md](docs/AMR_physics.md) |

수치마다 어디서 왔는지(데이터·논문·팀·보정·튜닝·가정)와 구상·보정 과정은 [docs/DES_final_report.md](docs/DES_final_report.md) 부록 A·B에 있습니다.
