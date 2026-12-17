# FOUP Pod — Design B (Tinted Shell Pro) 독립 패키지

다른 Isaac Sim / USD 프로젝트로 **이 폴더(`foup_design_b/`)만 통째로 복사**해서 바로 가져다 쓸 수 있도록 만든 독립 Pod 디자인 패키지입니다.

## 구성 파일

| 파일 | 설명 |
|---|---|
| `foup_design_b_raw.usda` | **미완 (주황)** — 앰버-오렌지 틴티드 폴리카보네이트 + **내부 웨이퍼 없음 (빈 카세트)** |
| `foup_design_b_done.usda` | **완성 (초록)** — 에메랄드-그린 틴티드 폴리카보네이트 + **내부 웨이퍼 13장 보임** |
| `foup_base.usda` | 기본 치수·충돌·물리·손잡이(`foup_custom.usda` 사본, 외부 경로 의존성 없음) |
| `textures/` | 5면 1024×1024 PBR 텍스처 (`*_albedo.png`, `*_normal.png`, `*_roughness.png`) |
| `preview/` | Isaac Sim 실제 렌더링 확인 사진 (`front_iso.png`, `back_iso.png`, `front.png`, `side.png`) |
| `render_preview.py` | Isaac Sim 헤드리스 미리보기 렌더 스크립트 |

## 성능 & 호환성
- **물리 / 충돌 / 손잡이**: 기존 `foup_custom.usda`와 100% 동일 (3.6 kg, ㄷ자 손잡이, 충돌 판정 동일).
- **렌더링 부하**: 실제 투명 셰이더나 3D 웨이퍼 메쉬를 쓰지 않고, 면당 1개 사각형 판(총 10개 삼각형) + 공유 PBR 텍스처만 사용하므로 **87개 이상 배치해도 Isaac Sim 성능 영향이 거의 없음**.
- **깊이 카메라 안전**: 불투명 PBR 재질이므로 손목 RGB-D 카메라 깊이 값이 흔들리지 않음.

## 다른 프로젝트에서 가져다 쓰는 법

1. `foup_design_b/` 폴더 전체를 원하는 프로젝트 경로로 복사합니다.
2. USD / Python(Isaac Sim)에서 아래처럼 참조(Reference)하면 바로 적용됩니다:

```python
# 미완 (주황, 빈 팟)
prim_raw.GetReferences().AddReference("/path/to/foup_design_b/foup_design_b_raw.usda")

# 완성 (초록, 웨이퍼 있음)
prim_done.GetReferences().AddReference("/path/to/foup_design_b/foup_design_b_done.usda")
```

## 미리보기 다시 찍기

```bash
~/isaacsim/python.sh render_preview.py
```
