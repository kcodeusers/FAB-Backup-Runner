# Git 규칙 (rebase 방식)

> main 히스토리를 한 줄로 깔끔하게 유지하기 위해 **merge 대신 rebase**로 관리한다.

---

## 1. 브랜치 규칙

| 접두사 | 용도 | 예시 |
|---|---|---|
| `feat/*` | 기능 개발 (`-` 포함 최대 3단어) | `feat/camera-event-api` |
| `fix/*` | 버그 수정 | `fix/ocr-null-crash` |
| `docs/*` | 문서 관련 작업 | `docs/readme-setup` |

```bash
git switch main
git pull origin main --rebase
git switch -c feat/camera-event-api
```

---

## 2. 커밋 규칙

형식: `<타입>: <내용>`

```
feat: 관제 카메라 이벤트 저장 API 개발
fix: 번호판 OCR 빈 결과 예외 처리
docs: 실행 방법 README 추가
```

### 올리지 않는 파일
- **`build/`, `install/`, `log/` 는 절대 커밋하지 않는다.** colcon이 자동으로 만드는 파일이라 PC마다 다르고, 올리면 충돌·용량 문제가 생긴다.
- `__pycache__/`, `*.pyc` 같은 실행 중 생기는 파일도 올리지 않는다.
- 저장소 루트의 `.gitignore` 에 위 항목을 넣어 둔다.
  ```
  build/
  install/
  log/
  __pycache__/
  *.pyc
  ```
- `git add .` 대신 **경로를 지정해서** add 하고, 커밋 전 `git status` 로 위 폴더가 섞이지 않았는지 확인한다.
- 실수로 올렸다면 파일은 남기고 Git에서만 빼기:
  ```bash
  git rm -r --cached build install log
  git commit -m "chore: 빌드 결과물 추적 제외"
  ```

---

## ★ 기본 루틴 — 커밋하면 무조건 main 가져오기

> 원칙 1: **기능 하나 = 브랜치 하나.** 새 단위 기능은 항상 최신 main에서 새 브랜치를 딴다.
> 원칙 2: **커밋 → 바로 main 위로 rebase → 확인 → push.** 자주 할수록 충돌이 작고 쉽다.

```
main ─┬─────────────┬─────────────┬──→
      └ feat/기능A ─┘(PR 머지)     └ feat/기능B ─┘ ...
         (머지 후 삭제)               (다시 main에서 새로 따기)
```

```bash
# 0) 새 단위 기능 시작 — 매번 main에서 새 브랜치
git switch main
git pull origin main --rebase
git switch -c feat/기능명            # 기능마다 새 이름 (이전 브랜치 재사용 X)

# ---- 작업 ----

# 1) 커밋
git status                           # 올릴 파일만 있는지 확인
git add src/vision            # 내 기능 폴더만 경로로 (git add . 금지)
git commit -m "feat: 내용"

# 2) 무조건 main 가져오기
git pull origin main --rebase
#   충돌 나면 → 파일 고치고 → git add <파일> → git rebase --continue
#   꼬이면   → git rebase --abort  (커밋 전 상태로 안전하게 복귀)

# 3) 돌아가는지 확인 (빌드/실행/테스트)

# 4) push
git push -u origin HEAD              # 처음 push
git push --force-with-lease          # 이미 push했던 브랜치 (rebase 후엔 항상 이걸로)

# 5) GitHub에서 PR → 템플릿 작성 → 요청까지만 (머지는 내가 안 함, 리뷰어가 Rebase and merge)
```

### 오류 줄이는 습관
- **main에서 직접 작업/커밋 금지.** 항상 브랜치에서.
- **한 브랜치에 여러 기능 섞지 않기.** 다른 기능이 생각나면 커밋 후 main에서 새 브랜치.
- **머지된 브랜치는 다시 쓰지 않기.** 이어서 할 작업도 main에서 새 브랜치로.
- **커밋은 작게, rebase는 자주.** 하루 이상 main을 안 가져오면 충돌이 커진다.
- 커밋 안 한 변경이 있으면 rebase가 안 된다 → 먼저 커밋하거나 `git stash`.
- push는 **`--force` 금지, `--force-with-lease`만.** 남의 커밋을 덮어쓰지 않는다.
- 한 브랜치는 한 사람만 작업하는 게 안전하다 (rebase+force push 때문에).
- (리뷰어가) PR 머지한 뒤에는 브랜치 정리하고 main부터 다시:
  ```bash
  git switch main && git pull origin main --rebase
  git branch -d feat/브랜치명
  ```

### 한 번만 해두면 편한 설정
```bash
git config --global pull.rebase true        # git pull 이 항상 rebase로 동작
git config --global rebase.autoStash true   # 커밋 안 한 변경을 rebase 때 자동 보관/복원
git config --global rerere.enabled true     # 같은 충돌을 한 번 해결하면 다음엔 자동 적용
```

---

## 3. 작업 → PR 순서 (상세)

```bash
# 1) 변경 사항 확인 후 스테이징 (build/log 등 불필요 파일 섞이지 않게 확인)
git status
git add src/vision            # 내 기능 폴더만 경로로 (git add . 금지)

# 2) 커밋
git commit -m "feat: 관제 카메라 이벤트 저장 API 개발"

# 3) (필요 시) 스쿼시 — 아래 4절

# 4) 최신 main 위로 rebase
git pull origin main --rebase

# 5) push
git push                          # 처음 push: git push -u origin <브랜치명>
git push --force-with-lease       # 스쿼시/rebase 후 이미 push한 브랜치일 때
```

6) GitHub에서 PR 생성 → 자동으로 뜨는 **PR 템플릿** 채워서 요청
7) **머지는 내가 하지 않는다.** PR 요청까지만 하고, 리뷰어가 **Rebase and merge**로 머지한다.

---

## 4. 스쿼시 커밋 (커밋 여러 개 → 하나로)

내 브랜치의 커밋 여러 개를 **커밋 하나로 합치는 것.**
main을 pull(rebase) 받기 전에 합쳐 두면 커밋마다 충돌을 풀 필요 없이 **한 번만** 풀면 된다.

### 언제 하나
- 커밋을 다 한 뒤, `git pull origin main --rebase` **하기 전에**.
- "오타 수정", "다시 수정"처럼 잘게 쪼개진 커밋이 쌓였을 때.
- 리뷰어가 **Rebase and merge**로 머지하면 커밋이 그대로 main에 올라가므로, PR 전에 미리 정리해 둔다.

### 먼저 커밋 개수 확인
```bash
git log --oneline origin/main..HEAD   # 내 브랜치에서 만든 커밋만 보임
```
`HEAD~N`의 N은 **여기 보이는 개수까지만** 쓴다. 더 크게 잡으면 main 쪽 커밋까지 섞인다.

### 방법 A: `git rebase -i`
```bash
git rebase -i HEAD~3      # 최근 3개 커밋 합치기
```

편집기에서 첫 줄은 `pick` 그대로, 나머지는 `squash`(또는 `s`)로:
```
pick   a1b2c3 첫 번째 커밋
squash d4e5f6 두 번째 커밋     ← pick → squash (또는 s)
squash g7h8i9 세 번째 커밋
```
저장 → 최종 커밋 메시지(`<타입>: <내용>`) 입력 → 저장

또는 **VSCode GitLens**의 squash commit 기능 사용.
꼬이면 `git rebase --abort` 로 스쿼시 전 상태로 복귀.

### 방법 B: `git reset --soft` (편집기 없이)
```bash
git reset --soft HEAD~3                # 최근 3개 커밋을 풀고, 바뀐 내용은 그대로 둠
git commit -m "feat: 합친 내용"          # 커밋 하나로 다시 만듦
```

### 스쿼시 다음 순서
```bash
git pull origin main --rebase     # main 맞추기 (충돌은 한 번만)
git push --force-with-lease       # 히스토리가 바뀌었으므로 force push 필요
```
(`--force`보다 안전: 다른 사람이 그 사이 push한 내용이 있으면 덮어쓰지 않고 멈춘다. `--force`는 금지.)

```
커밋 여러 개 → 스쿼시(rebase -i 또는 reset --soft) → git pull origin main --rebase → push --force-with-lease → PR
```

---

## 5. 충돌 났을 때 (rebase 중)

```bash
# 충돌 파일 수정 후
git add <수정한 파일>
git rebase --continue

# 포기하고 원래대로
git rebase --abort
```

---

## 요약

```
main 최신화 → 브랜치 → commit → pull origin main --rebase (무조건) → 확인 → push --force-with-lease → PR 요청 (머지는 리뷰어)
```

---

## 6. 이 프로젝트 추가 규칙

- **기능 폴더 = 담당자.** 내 기능 폴더 밖을 고쳐야 하면 PR에 이유를 적는다. 폴더가 나뉘어 있으면 충돌이 거의 생기지 않는다.
- **`src/fab_interfaces`(공통 메시지)는 모두가 쓰는 곳.** 바꾸기 전에 팀에 먼저 알리고, 그 변경만 따로 PR로 올린다.
- **PR은 템플릿을 채운다.** 특히 "변경 구조"(트리)와 "토픽·메시지 변경"은 반드시 적는다.
- **CodeRabbit 리뷰**가 자동으로 달린다. 지적 사항은 고치거나, 안 고치는 이유를 댓글로 남긴다.
- 브랜치 이름 예: `feat/vision-docking`, `feat/nav-multi-amr`, `fix/arm-root-joint`, `docs/briefing-1211`
