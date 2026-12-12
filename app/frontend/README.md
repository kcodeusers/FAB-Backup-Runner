# app/frontend — 관제 화면

담당은 이승재입니다.

공정별 Pod 재고와 공정 장비·OHT·AMR의 연결 상태, 작업 구간, 진행률을 한 화면에서 확인합니다. OHT의 일반 반송과 AMR의 선제 보충은 장치 표에서 구분해 표시합니다.

| 화면 조작 | 동작 |
|---|---|
| 공정 흐름의 `+1` / `−1` | 해당 공정에 테스트 Pod 한 개를 추가하거나 작업에 배정되지 않은 Pod 한 개를 제거 |
| 일시정지 / 운전 재개 | 라인의 작업 실행 허가를 보류하거나 복구 |
| 장애 주입 / 해제 | 장치 장애를 모사해 반송 지연과 공정 투입 부족을 시험 |

`index.html`은 화면 구조, `style.css`는 배치와 표시 스타일, `dashboard.js`는 FastAPI 호출과 화면 갱신을 담당합니다. 상태는 `GET /api/control/overview`로 조회합니다. 재고 편집은 FastAPI에 저장되고, ROS 2 브리지가 발행하는 상태를 통해 Isaac Sim 장면에도 반영됩니다.

FastAPI를 실행하면 같은 포트에서 화면이 제공됩니다. [관제 화면](http://127.0.0.1:8000/) · [백엔드 실행 안내](../backend/README.md) · [관제 통신 구조](../../docs/architecture/fabflow-control.md)
