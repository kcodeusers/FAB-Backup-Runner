from contextlib import asynccontextmanager
from pathlib import Path

from fastapi import FastAPI
from fastapi.staticfiles import StaticFiles

from .core.config import Settings
from .database.connection import LineStorage
from .routers import control, devices
from .services.dispatch import Dispatch


@asynccontextmanager
async def lifespan(app):
    # 서버가 시작될 때 설정을 한 번 읽고 DB 연결을 엽니다. 요청은 아래에서 만든 같은 배차 서비스를 사용합니다.
    settings = Settings.from_env()
    storage = LineStorage(settings.database_path)
    try:
        app.state.line = Dispatch(storage, settings.simulation_speed)
        yield
    # 서버 중지나 애플리케이션 시작 실패 시에도 여기까지 열린 SQLite 연결을 정리합니다.
    finally:
        storage.close()


app = FastAPI(title="FabFlow 관제 API", lifespan=lifespan)
app.include_router(control.api)
app.include_router(devices.api)
# 루트에 정적 화면을 연결하면 하위 경로도 처리하므로 API 라우터를 먼저 등록합니다. 화면과 API는 같은 포트에서 응답합니다.
app.mount("/", StaticFiles(directory=Path(__file__).resolve().parents[2] / "frontend", html=True))
