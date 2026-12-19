import fcntl
import logging
import math
import os
from contextlib import ExitStack, asynccontextmanager
from http.client import HTTPConnection, HTTPException as UpstreamError
from pathlib import Path
from time import monotonic
from urllib.parse import quote

from amr_ids import configured_amrs
from anyio import CapacityLimiter
from fastapi import Depends, FastAPI, HTTPException, Request, Response
from pymongo.errors import PyMongoError

from .core.access import ControlAccess, operator_access
from .core.config import Settings
from .database.connection import LineStorage
from .database.mongo import MongoLineStorage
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
    if mode != "simulation" and not (settings.mongo_uri or os.getenv("FAB_DB")):
        raise ValueError("실물 운전에는 MongoDB URI 또는 전용 SQLite 파일(FAB_DB)이 필요합니다.")
    devices_config = configured_amrs() if fleet else Dispatch.devices
    app.state.control_access = ControlAccess.from_env(devices_config, require_runtime=fleet and map_profile in {"dual", "mirror_west"}) if mode != "simulation" else None
    storage_mode = f"fleet:{map_profile}" if fleet and map_profile in {"dual", "mirror_west"} else mode
    app.state.mongo_limiter = CapacityLimiter(1) if settings.mongo_uri else None

    with ExitStack() as stack:
        try:
            if settings.mongo_uri:
                default_database = f"fabflow_{storage_mode.replace(':', '_')}"
                try:
                    storage = MongoLineStorage(settings.mongo_uri, settings.mongo_database, default_database)
                except (PyMongoError, ValueError):
                    raise RuntimeError("MongoDB URI와 DB 이름을 확인하세요.") from None
                stack.callback(storage.close)
                lock_path = Path(__file__).resolve().parents[3] / "tmp/fabflow" / f"mongo-{storage.db.name}.lock"
            else:
                db = settings.database_path.resolve()
                lock_path = db.with_name(db.name + ".lock")

            lock_path.parent.mkdir(parents=True, exist_ok=True)
            lock = stack.enter_context(lock_path.open("a"))
            try:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError as error:
                raise RuntimeError("이 DB를 사용하는 관제 서버가 이미 실행 중입니다. 워커를 한 개만 사용하세요.") from error

            if not settings.mongo_uri:
                storage = LineStorage(db)
                stack.callback(storage.close)
            storage.bind_mode(storage_mode)
            app.state.line = (FleetDispatch(storage, settings.simulation_speed, devices_config,
                                            facilities=facilities, map_profile=map_profile,
                                            auto_dispatch=auto_dispatch, station_signature=station_signature) if fleet
                              else Dispatch(storage, settings.simulation_speed, team_route=route))
        except PyMongoError:
            raise RuntimeError("MongoDB에 연결하거나 초기화할 수 없습니다. 접속 권한과 replica set 설정을 확인하세요.") from None
        logger = logging.getLogger("uvicorn.error")
        if settings.mongo_uri:
            logger.info("관제 저장소: MongoDB (%s)", storage.db.name)
        else:
            logger.info("관제 저장소: SQLite (%s)", db)
        app.state.telemetry = None
        if os.getenv("FAB_DIRECT_ROS_TELEMETRY") == "1":
            from launcher.ros_telemetry import Poses, start_ros

            app.state.telemetry = Poses()
            stack.callback(start_ros(app.state.telemetry))
        yield


app = FastAPI(title="FabFlow 관제 API", lifespan=lifespan)


@app.get("/launcher/status", include_in_schema=False)
def launcher_status():
    # The dashboard uses null to disable the buttons when ROS launch owns the process.
    return None


@app.get("/telemetry/poses", dependencies=[Depends(operator_access)], include_in_schema=False)
async def telemetry(request: Request):
    source = request.app.state.telemetry
    packet = (source.snapshot() if source is not None else
              {"poses": [], "pod_frame": None, "worker_frame": None, "parked_frame": None})
    line = request.app.state.line
    if not packet["poses"] and isinstance(line, FleetDispatch):
        for robot, pose in line.navigation_poses(monotonic()).items():
            if (isinstance(pose, list) and len(pose) == 3 and
                    all(type(value) in (int, float) and math.isfinite(value) for value in pose)):
                x, y, yaw = pose
                packet["poses"].append(dict(id=robot, x=x, y=y, z=0.0, yaw=yaw,
                                            quaternion=[math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)]))
    return packet


@app.get("/", dependencies=[Depends(operator_access)], include_in_schema=False)
def dashboard(request: Request):
    return dashboard_page(request, request.url.path)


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
def dashboard_asset(request: Request):
    return dashboard_page(request, request.url.path)
