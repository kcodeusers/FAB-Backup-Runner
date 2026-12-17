import fcntl
import os
from contextlib import asynccontextmanager
from http.client import HTTPConnection, HTTPException as UpstreamError
from urllib.parse import quote

from amr_ids import configured_amrs
from fastapi import Depends, FastAPI, HTTPException, Request, Response

from .core.access import ControlAccess, operator_access
from .core.config import Settings
from .database.connection import LineStorage
from .routers import control, devices
from .services.dispatch import Dispatch
from .services.fleet import FleetDispatch
from .services.map_profile import load_map_profile_with_signature
from .services.team_route import load_team_route


@asynccontextmanager
async def lifespan(app):
    settings = Settings.from_env()
    fleet = os.getenv("FAB_FLEET") == "1"
    route = load_team_route()
    auto_dispatch = os.getenv("FAB_AUTO_DISPATCH") == "1"
    if auto_dispatch and not fleet:
        raise ValueError("FAB_AUTO_DISPATCH=1에는 다중 AMR 모드가 필요합니다.")
    if fleet and route:
        raise ValueError("다중 AMR 모드와 단일 팀 경로 모드를 함께 실행할 수 없습니다.")
    mode = "fleet" if fleet else "team" if route else "simulation"
    map_profile, facilities, station_signature = load_map_profile_with_signature()
    if auto_dispatch and map_profile not in {"dual", "mirror_west"}:
        raise ValueError("자동 배차는 dual 또는 mirror_west 프로필에서만 사용합니다.")
    if route and map_profile != "legacy":
        raise ValueError("기존 단일 팀 경로는 FAB_MAP_PROFILE=legacy에서만 실행합니다.")
    app.state.map_profile = map_profile
    app.state.facilities = facilities
    if mode != "simulation" and not os.getenv("FAB_DB"):
        raise ValueError("실물 운전에는 모사 운전과 분리한 전용 FAB_DB가 필요합니다.")
    devices_config = configured_amrs() if fleet else Dispatch.devices
    app.state.control_access = ControlAccess.from_env(devices_config, require_runtime=fleet and map_profile in {"dual", "mirror_west"}) if mode != "simulation" else None
    db = settings.database_path.resolve()
    db.parent.mkdir(parents=True, exist_ok=True)
    # 작업 검사와 배정은 단일 API 프로세스에서 직렬로 처리합니다. 같은 DB의 두 번째 워커는 시작을 거부합니다.
    with db.with_name(db.name + ".lock").open("a") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as error:
            raise RuntimeError("이 FAB_DB를 사용하는 관제 서버가 이미 실행 중입니다. 워커를 한 개만 사용하세요.") from error
        storage = LineStorage(db)
        try:
            # 같은 설비 ID라도 다른 지도의 저장 재고·예약을 이어받지 않습니다.
            storage.bind_mode(f"fleet:{map_profile}" if fleet and map_profile in {"dual", "mirror_west"} else mode)
            app.state.line = (FleetDispatch(storage, settings.simulation_speed, devices_config,
                                            facilities=facilities, map_profile=map_profile,
                                            auto_dispatch=auto_dispatch, station_signature=station_signature) if fleet
                              else Dispatch(storage, settings.simulation_speed, team_route=route))
            yield
        finally:
            storage.close()


app = FastAPI(title="FabFlow 관제 API", lifespan=lifespan)


@app.get("/", dependencies=[Depends(operator_access)], include_in_schema=False)
@app.get("/classic", dependencies=[Depends(operator_access)], include_in_schema=False)
@app.get("/classic.html", dependencies=[Depends(operator_access)], include_in_schema=False)
def dashboard(request: Request):
    return dashboard_page(request, "/classic")


@app.get("/v2.html", include_in_schema=False)
@app.get("/v2-2d", include_in_schema=False)
def dashboard_2d(request: Request):
    return dashboard_page(request, "/v2-2d")


def dashboard_page(request, path):
    port = os.getenv("FAB_NEXT_PORT")
    if not port:
        raise HTTPException(503, "관제 화면을 열려면 pnpm --dir app/frontend build를 실행하세요.")
    query = request.url.query
    target = quote(path, safe="/") + ("?" + query if query else "")
    connection = HTTPConnection("127.0.0.1", int(port), timeout=5)
    try:
        request_headers = {name: request.headers[name] for name in (
            "if-none-match", "if-modified-since", "range",
        ) if name in request.headers}
        connection.request(request.method, target, headers=request_headers)
        with connection.getresponse() as response:
            headers = {key: response.getheader(key) for key in (
                "content-type", "cache-control", "content-range", "etag", "last-modified", "vary",
            ) if response.getheader(key) is not None}
            return Response(response.read(), status_code=response.status, headers=headers)
    except (OSError, UpstreamError) as error:
        raise HTTPException(503, "Next.js 관제 화면 서버에 연결할 수 없습니다.") from error
    finally:
        connection.close()


app.include_router(control.api)
app.include_router(control.runtime_api)
app.include_router(devices.api)


@app.get("/_next/{path:path}", include_in_schema=False)
@app.get("/models/{path:path}", include_in_schema=False)
@app.get("/scene/{path:path}", include_in_schema=False)
@app.get("/fab_dual_ports.png", include_in_schema=False)
@app.get("/fab_mirror_west.png", include_in_schema=False)
@app.get("/fab_station_labels_v1.png", include_in_schema=False)
def dashboard_asset(request: Request):
    return dashboard_page(request, request.url.path)
