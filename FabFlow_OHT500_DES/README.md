# FabFlow OHT 500대 이산 시뮬레이션

2026-12-17 발표 기준 배포 코드 · OHT 500대 · FOUP 8.2 kg

- `realfab/`, `fbr_dispatch/`, `data/`에 시뮬레이터, 통합 배차, DS4 입력이 있습니다.
- `results/verify_real.json`에는 최종 본 검증 320회 중 OHT 500대 조건 5종 × A·S·B·C0·C × 시드 8개의 원기록 200개가 있습니다.
- `results/verify_250_150.txt`·`.json`에는 같은 최종 코드로 OHT 250대·150대 조건(평상시) × A·S·B·C0·C × 시드 8개(10~17) 80회 결과가 있습니다. C vs A 운반 평균 250대 −6.5%·150대 −12.0%, p95 −6.9%·−17.9%(95% 신뢰구간 유의), 생산량 차이 없음.
- `시연_HTML/`의 3개 파일은 압축을 풀고 WebGL을 지원하는 브라우저에서 열면 됩니다. 고장, B5 정비 차단과 AMR 대체 운반, 평상시 메인 레일 병목을 각각 재생합니다.

Python 3.10 이상에서 ZIP을 푼 폴더를 열고 실행합니다. 본 검증에는 Python 3.12를 사용했습니다.

```bash
python3 -m pip install numpy scipy matplotlib openpyxl pytest
PYTHONHASHSEED=0 python3 -m pytest -q
PYTHONHASHSEED=0 OPENBLAS_NUM_THREADS=1 python3 -m realfab.verify --scenario base,breakdown,oht_fail,rail_block,exceptions --seeds 8 --first-seed 10 --minutes 60 --workers 18 --out results/verify_500_recheck.txt
PYTHONHASHSEED=0 OPENBLAS_NUM_THREADS=1 python3 -m realfab.verify --scenario oht_250,oht_150 --seeds 8 --first-seed 10 --minutes 60 --workers 4 --out results/verify_250_150.txt
PYTHONHASHSEED=0 OPENBLAS_NUM_THREADS=1 python3 -m realfab.make3d --oht 500
```
