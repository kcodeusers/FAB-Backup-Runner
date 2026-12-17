# FabFlow 웹 관제

Next.js App Router, React, TypeScript, Tailwind CSS로 3DX, 2D v2, 클래식 관제 화면을 제공한다. 관제 상태와 재고는 기존 FastAPI와 SQLite를 사용한다.

## 저장소 구조

```text
app/
├── frontend/
│   ├── app/                   # 3DX, 2D v2, 클래식 Next.js 페이지
│   ├── src/components/        # 3DX와 2D가 공유하는 관제 패널
│   ├── src/features/          # Three.js 뷰어, 2D SVG 지도, 클래식 관제
│   └── public/                # 웹용 GLB, 2D 배치도, 설비·데모 데이터
├── 3DX/                       # 3DEXPERIENCE용 OBJ·MTL과 에셋 변환 도구
├── launcher/                  # 8000에서 화면과 FastAPI·ROS 요청 연결
└── backend/                   # 관제 FastAPI, 배차·재고·공정과 SQLite
```

## 통합 화면 시험 실행

VS Code에서 저장소 루트를 연다. 검증 환경은 Linux, Node.js 24, pnpm 11, Python 3.12, uv, WebGL 2 브라우저다. 아래 명령은 저장소 루트에서 실행한다.

```bash
pnpm --dir app/frontend install --frozen-lockfile
pnpm --dir app/frontend typecheck
pnpm --dir app/frontend test
pnpm --dir app/frontend build
python3 app/launcher/ctl_launcher.py
```

[3DX 관제](http://127.0.0.1:8000/)와 [v2 호환 주소](http://127.0.0.1:8000/v2.html)는 같은 3D 화면이다. [2D v2](http://127.0.0.1:8000/v2-2d)에서는 SVG 지도로 같은 관제 패널을 사용한다. [클래식 관제](http://127.0.0.1:8000/classic)는 설비 재고 카드와 운반 지시 폼을 제공한다.

`next build`는 `app/frontend/.next/`에 결과를 만든다. 통합 런처는 이 빌드로 `next start`를 실행하고, 8000의 화면 요청을 내부 Next.js 서버로 전달한다. UI 미리보기에는 `pnpm --dir app/frontend dev`를 사용할 수 있다. 빌드 후 FastAPI를 `run/api.sh`로 실행하는 경우에도 스크립트가 Next.js를 함께 시작해 기본 주소에서 클래식 화면을, `/v2.html`에서 2D 화면을 제공한다.

런처가 8000에서 화면, 운전 제어, 관제 API, ROS 텔레메트리를 제공한다. Next.js는 로컬에서만 접근 가능한 포트를 배정받아 화면을 제공한다. 기존 `/api/*` 요청은 내부 Unix 소켓을 통해 FastAPI로 전달된다. 기존 AMR 브리지와 Isaac의 `FAB_URL`은 관제 PC의 8000 주소를 계속 사용한다. 운전 정지 후에도 Next.js와 8000 주소는 유지된다.

- 상단 **데모 모드**를 켜고 지도에서 **운반 시연**을 누르면 AMR 1이 `s1 / Slot_5`의 주황색 Pod를 집어 랙 `S4`에 적재하고, `tool3 / LP1`으로 이동해 내려놓는다. 저장소의 UR16e 관절과 그리퍼 및 픽업·하역 계획을 표시한다. 이동 경로는 기존 dual 주행 지도에서 계산한 미리보기이며, 전체 데모는 3배속이다. **AMR 추적**으로 AMR을 가까이서 보거나 **3D / 평면**으로 전체 맵을 볼 수 있다.
- **AMR**을 누르면 **전방**, **후방**, **손목** 버튼으로 시점을 바꿀 수 있다. 팝업은 선택한 가상 시점 한 개를 브라우저에서 렌더링한다. 손목은 팔 관절값을 따라가며, 관절 수신 전에는 대기 상태를 표시한다.
- **스토커**를 누르면 8개 슬롯과 재고가 보인다. 빈 슬롯은 **바로 Pod 추가**, 점유된 슬롯은 **Pod 빼기**를 선택할 수 있다. 미완 스토커에서 **Shift+클릭**하거나 **다중 칸 선택**을 켜면 왼쪽 일괄 목록에 담긴다. 미완 스토커(`s*`)의 Pod는 주황색이고 완료 스토커(`d*`)의 Pod는 초록색이다.
- **공정 장비**를 누르면 현재 Pod와 공정 상태가 보인다. 데모에서는 **없음**, **인수 대기**, **공정 중**, **회수 대기**를 즉시 설정한다. 인수 대기는 투입 포트에 주황색, 회수 대기는 배출 포트에 초록색 Pod를 표시한다. 공정 중에는 장비 상세에서 주황색으로 표시한다.

## 기존 관제 연결

상단에서 로봇 대수와 적재량을 설정하고 **시작**을 누르면 런처가 기존 `run/dual_trial.py api --full-site`를 실행한다. 실행별 SQLite 파일은 기본적으로 `app/launcher/db/`에, 관제 로그는 `app/launcher/log/`에 저장한다. Isaac 대기 프로그램이 사용하는 `app/launcher/run_config.json`은 관제 준비가 완료되면 실행 설정으로 갱신된다. HTTP로 읽는 경우 같은 8000의 `/config`를 사용한다.

통합 모드에서는 `run/api.sh`를 별도로 띄우던 자리에 `app/launcher/ctl_launcher.py`를 실행한다. **정지**를 누르면 현재 운전의 FastAPI만 종료되며, 같은 8000 화면에서 다시 **시작**할 수 있다. 이전 Isaac의 종료를 위해 정지 시점부터 기본 25초가 지난 뒤 새 운전을 시작한다. **2D 지도**와 **기존 화면**으로 관제 화면을 전환할 수 있다. 여러 PC에서 연결할 때는 기존 `FAB_API_HOST` 또는 `--host`로 관제 PC의 유선 IP를 지정한다. 시험용 주소와 실행 상태를 분리할 때는 `--port`와 `--state-dir`을 사용한다.

실제 Isaac 데이터를 표시하려면 Isaac과 같은 ROS 2 환경에서 런처를 시작한다.

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=150 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp FASTDDS_BUILTIN_TRANSPORTS=UDPv4
python3 app/launcher/ctl_launcher.py --ros
```

150은 `run/dual_trial.py`의 기본값이다. 팀 Isaac이 다른 도메인에서 실행 중이면 같은 값으로 맞춘다.

- 설비 상태는 `GET /api/control/overview`의 `facility_status`로 갱신한다.
- Pod 추가와 제거는 `POST /api/control/fleet/stock-edits`로 요청한다. 기존 API에서 허용한 빈 슬롯 또는 제거 가능 Pod에만 요청할 수 있으며, 재고는 Isaac 확인 후 갱신한다.
- 통합 모드의 장비 상태는 기존 인수·배출 이벤트로 갱신된다. 세 가지 수동 상태 버튼은 데모에서만 활성화한다. 실운전에서 수동으로 상태를 바꾸려면 장비 내 Pod와 포트 점유를 함께 검증하는 운영자용 API가 추가로 필요하다.
- 실제 AMR의 위치·회전은 `/amr_01/odom`에서, 팔 6축과 그리퍼는 `/amr_01/joint_states`에서 읽는다. 번호 두 자리 ROS 이름을 관제의 `amr_1` ID에 맞춘다. 현재 dual 지도에서 `map → odom`이 항등인 주행 프로필을 사용한다. 카메라 시점은 저장소의 `isaacpjt/amr_arm/config/sensors.json`에 정의된 세 카메라에서 가져온다. 전방·후방은 차체를, 손목은 현재 팔 관절값으로 계산한 그리퍼를 따라간다. 3DX는 Isaac의 RGB·깊이 영상 토픽을 구독하지 않는다.
- 실제 Pod는 통합 Isaac의 `/fabflow/pods/poses`(`std_msgs/msg/String`)에서 읽는다. 저장소 커밋 `23fa9ca8`부터 `world` 기준 위치와 회전, `scene_id`, `holder`, `where`, `visible`을 기본 10 Hz로 발행한다. 이 통합 실행에서 `world`는 dual 주행 지도와 같은 좌표계다. `FAB_POD_POSE_HZ=0`이면 위치 발행을 끈다.
- 스토커에서 손으로 집고, AMR 랙으로 옮겨 운반하고, 장비에 놓는 동안 동일한 `asset`의 실제 위치·회전을 그린다. AMR 상세에는 그리퍼나 랙에서 감지된 Pod ID가 나온다. **AMR 추적**은 선택한 AMR을 확대한다.
- `visible=false`인 공정 내부 Pod는 장면에서 숨긴다. 미완·완료 색상은 FastAPI의 스토커 종류와 장비 공정 상태로 확인하고 운반 중 유지한다. 공정 색을 확인할 수 없는 Pod는 회색으로 표시한다. 최근 Pod 프레임이 없거나 관제와 Isaac의 `scene_id`가 다르면 표시가 대기 상태로 바뀐다. 재고 팝업은 FastAPI의 논리 재고를 표시한다.
- **데모 모드**에서는 저장된 픽업·운반·하역 계획을 재생한다. **관제 모드**에서는 Isaac이 발행한 AMR·팔·Pod 데이터를 표시한다.

[3DX 에셋과 변환 도구](../3DX/README.md)
