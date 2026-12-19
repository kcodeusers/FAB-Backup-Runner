from fastapi import APIRouter, Depends, HTTPException, Request

from ..core.access import operator_access, runtime_access
from ..schemas.control import SceneReconciliation, SceneRestoration, FleetTrip, InventoryChange, PodRegistration, StockEdit, Toggle, ToolEvent, ToolRuntimePoll
from ..services.dispatch import ROUTE
from ..services.fleet import FleetDispatch
from .control_call import control_call

api = APIRouter(prefix="/api", dependencies=[Depends(operator_access)])
runtime_api = APIRouter(prefix="/api", dependencies=[Depends(runtime_access)])


# 대시보드가 재고, 장치, 브리지 상태를 한 요청으로 읽을 수 있도록 통합 스냅샷을 반환합니다.
@api.get("/control/overview", tags=["관제"])
async def state(request: Request):
    snapshot = await control_call(request, request.app.state.line.state)
    # 설비 목록은 화면 조회에 제공하고, 기존 모사 브리지의 작업 보고 응답은 그대로 둡니다.
    snapshot.setdefault("facilities", request.app.state.facilities)
    snapshot.setdefault("map_profile", request.app.state.map_profile)
    return snapshot


# 재고를 쓰는 화면이나 외부 클라이언트는 이 경로에서 Pod별 확정 위치만 조회할 수 있습니다.
@api.get("/inventory/pods", tags=["재고"])
async def pod_inventory(request: Request):
    return (await control_call(request, request.app.state.line.state))["pods"]




# Isaac Sim에서 편집 입력을 연결할 때도 이 경로를 사용하면 서버가 재고와 배정을 일관되게 검증합니다.
@api.post("/inventory/stages/{location}/adjustments", tags=["재고"])
async def adjust_inventory(request: Request, location: str, adjustment: InventoryChange):
    if location not in ROUTE:
        raise HTTPException(404, "공정 단계를 찾을 수 없습니다.")
    try:
        return await control_call(request, request.app.state.line.change_inventory, location, adjustment.delta)
    except ValueError as error:
        raise HTTPException(409, str(error)) from error


# 보류 상태는 DB에 남습니다. 다음 브리지 폴링부터 각 작업의 실행 허가에 반영됩니다.
@api.put("/control/line-paused", tags=["관제"])
async def paused(request: Request, toggle: Toggle):
    try:
        return await control_call(request, request.app.state.line.set_paused, toggle.active)
    except ValueError as error:
        raise HTTPException(409, str(error)) from error


@api.put("/control/devices/{device}/test-fault", tags=["관제"])
async def fault(request: Request, device: str, toggle: Toggle):
    # 관제에 등록된 장치만 시험 장애 대상으로 허용합니다. 조회용 응답과 같은 스냅샷으로 적용 결과를 돌려줍니다.
    if device not in request.app.state.line.devices:
        raise HTTPException(404, "장치를 찾을 수 없습니다.")
    return await control_call(request, request.app.state.line.set_fault, device, toggle.active)

@api.post("/control/fleet/pods", tags=["관제"])
async def register_pod(request: Request, body: PodRegistration):
    line = request.app.state.line
    if not isinstance(line, FleetDispatch):
        raise HTTPException(409, "다중 AMR 모드를 켜야 합니다.")
    try:
        return await control_call(request, line.register_pod, **body.model_dump())
    except ValueError as error:
        raise HTTPException(409, str(error)) from error


@api.post("/control/fleet/stock-edits", tags=["재고"], status_code=202)
async def queue_stock_edit(request: Request, body: StockEdit):
    line = request.app.state.line
    if not isinstance(line, FleetDispatch) or not line.stockers:
        raise HTTPException(409, "미러 지도 Fleet 모드에서 스토커를 편집할 수 있습니다.")
    try:
        return await control_call(request, line.queue_stock_edit, **body.model_dump())
    except ValueError as error:
        raise HTTPException(409, str(error)) from error


@api.post("/control/fleet/trips", tags=["관제"])
async def create_trip(request: Request, body: FleetTrip):
    line = request.app.state.line
    if not isinstance(line, FleetDispatch):
        raise HTTPException(409, "다중 AMR 모드를 켜야 합니다.")
    try:
        return await control_call(request, line.request_trip, **body.model_dump())
    except ValueError as error:
        raise HTTPException(409, str(error)) from error

@runtime_api.post("/control/fleet/tools/{facility}/events", tags=["공정 장비"])
async def report_tool_event(request: Request, facility: str, body: ToolEvent):
    line = request.app.state.line
    if not isinstance(line, FleetDispatch):
        raise HTTPException(409, "다중 AMR 모드를 켜야 합니다.")
    try:
        return await control_call(request, line.report_tool_event, facility, **body.model_dump())
    except ValueError as error:
        raise HTTPException(409, str(error)) from error

@runtime_api.post("/control/fleet/tool-runtime/poll", tags=["공정 장비"])
async def poll_tool_runtime(request: Request, body: ToolRuntimePoll):
    line = request.app.state.line
    if not isinstance(line, FleetDispatch):
        raise HTTPException(409, "다중 AMR 모드를 켜야 합니다.")
    try:
        return await control_call(request, line.tool_runtime_poll, **body.model_dump())
    except ValueError as error:
        raise HTTPException(409, str(error)) from error


@api.post("/control/fleet/scene-reconciliation", tags=["장면 복구"])
async def reconcile_scene(request: Request, body: SceneReconciliation):
    line = request.app.state.line
    if not isinstance(line, FleetDispatch) or not line.scenes:
        raise HTTPException(409, "장면 복구는 공정 연동 Fleet 모드에서 사용합니다.")
    try:
        return await control_call(request, line.scenes.reconcile, **body.model_dump())
    except ValueError as error:
        raise HTTPException(409, str(error)) from error


@api.post("/control/fleet/scene-restoration", tags=["장면 복구"])
async def restore_scene(request: Request, body: SceneRestoration):
    line = request.app.state.line
    if not isinstance(line, FleetDispatch) or line.map_profile != "dual":
        raise HTTPException(409, "재고 복원은 dual Fleet 모드에서 사용합니다.")
    try:
        return await control_call(request, line.scenes.start_restoration, **body.model_dump())
    except ValueError as error:
        raise HTTPException(409, str(error)) from error
