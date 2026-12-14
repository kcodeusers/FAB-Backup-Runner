import os
from amr_ids import configured_amrs
from contextlib import asynccontextmanager
from pathlib import Path

from fastapi import FastAPI
from fastapi.staticfiles import StaticFiles

from .core.config import Settings
from .database.connection import LineStorage
from .routers import control, devices
from .services.dispatch import Dispatch
from .services.fleet import FleetDispatch
from .services.team_route import load_team_route


@asynccontextmanager
async def lifespan(app):
    # 서버가 시작될 때 설정을 한 번 읽고 DB 연결을 엽니다. 요청은 아래에서 만든 같은 배차 서비스를 사용합니다.
    settings = Settings.from_env()
    fleet = os.getenv("FAB_FLEET") == "1"
    if fleet and not os.getenv("FAB_DB"):
        raise ValueError("다중 AMR 모드에는 전용 FAB_DB 경로가 필요합니다.")
    storage = LineStorage(settings.database_path)
    try:
        app.state.line = (FleetDispatch(storage, settings.simulation_speed, configured_amrs()) if fleet
                          else Dispatch(storage, settings.simulation_speed, team_route=load_team_route()))
        yield
    # 서버 중지나 애플리케이션 시작 실패 시에도 여기까지 열린 SQLite 연결을 정리합니다.
    finally:
        storage.close()


app = FastAPI(title="FabFlow 관제 API", lifespan=lifespan)
app.include_router(control.api)
app.include_router(devices.api)
# 루트에 정적 화면을 연결하면 하위 경로도 처리하므로 API 라우터를 먼저 등록합니다. 화면과 API는 같은 포트에서 응답합니다.
app.mount("/", StaticFiles(directory=Path(__file__).resolve().parents[2] / "frontend", html=True))
