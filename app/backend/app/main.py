import fcntl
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
from .services.team_route import load_team_route


FRONTEND = Path(__file__).resolve().parents[2] / "frontend"


@asynccontextmanager
async def lifespan(app):
    settings = Settings.from_env()
    fleet = os.getenv("FAB_FLEET") == "1"
    route = load_team_route()
    if fleet and route:
        raise ValueError("다중 AMR 모드와 단일 팀 경로 모드를 함께 실행할 수 없습니다.")
    mode = "fleet" if fleet else "team" if route else "simulation"
    if mode != "simulation" and not os.getenv("FAB_DB"):
        raise ValueError("실물 운전에는 모사 운전과 분리한 전용 FAB_DB가 필요합니다.")
    devices_config = configured_amrs() if fleet else Dispatch.devices
    app.state.control_access = ControlAccess.from_env(devices_config) if mode != "simulation" else None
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
            storage.bind_mode(mode)
            app.state.line = (FleetDispatch(storage, settings.simulation_speed, devices_config) if fleet
                              else Dispatch(storage, settings.simulation_speed, team_route=route))
            yield
        finally:
            storage.close()


app = FastAPI(title="FabFlow 관제 API", lifespan=lifespan)


@app.get("/", dependencies=[Depends(operator_access)], include_in_schema=False)
async def dashboard():
    return FileResponse(FRONTEND / "index.html")


app.include_router(control.api)
app.include_router(devices.api)
# 루트에 정적 화면을 연결하면 하위 경로도 처리하므로 API 라우터를 먼저 등록합니다. 화면과 API는 같은 포트에서 응답합니다.
app.mount("/", StaticFiles(directory=FRONTEND, html=True))
