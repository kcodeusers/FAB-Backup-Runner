import fcntl
from hashlib import sha256
import os
from contextlib import asynccontextmanager
from pathlib import Path

from amr_ids import configured_amrs
from fastapi import Depends, FastAPI
from fastapi.responses import FileResponse
from fastapi.staticfiles import StaticFiles

from .core.access import ControlAccess, operator_access
from .core.config import Settings
from .database.connection import LineStorage
from .routers import control, devices
from .services.dispatch import Dispatch
from .services.fleet import FleetDispatch
from .services.map_profile import load_map_profile
from .services.team_route import load_team_route


FRONTEND = Path(__file__).resolve().parents[2] / "frontend"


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
    map_profile, facilities = load_map_profile()
    station_file = os.getenv("FAB_STATIONS") if map_profile == "dual" else None
    station_signature = sha256(Path(station_file).read_bytes()).hexdigest() if station_file else None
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
async def dashboard():
    return FileResponse(FRONTEND / "index.html")


app.include_router(control.api)
app.include_router(control.runtime_api)
app.include_router(devices.api)
# 루트에 정적 화면을 연결하면 하위 경로도 처리하므로 API 라우터를 먼저 등록합니다. 화면과 API는 같은 포트에서 응답합니다.
app.mount("/", StaticFiles(directory=FRONTEND, html=True))
