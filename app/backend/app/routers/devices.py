from fastapi import APIRouter, HTTPException, Request

from ..core.access import check_bridge_access
from ..schemas.devices import Poll
from ..services.fleet import FleetDispatch
from .control_call import control_call

api = APIRouter(prefix="/api")


# 같은 관제 스냅샷에서 공정 장비만 골라 반환합니다. 장비 번호는 배차 서비스의 정의를 따릅니다.
@api.get("/equipment/status", tags=["장비"])
async def equipment_status(request: Request):
    state = await control_call(request, request.app.state.line.state)
    # 공개 조회에는 기존 포트·확정 Pod 목록만 노출합니다. 예약·도킹 상세는 인증된 overview에서 조회합니다.
    return {name: {"ports": status["ports"], "pods": status["pods"]}
            for name, status in state.get("facility_status", {}).items()
            if status["kind"] == "process_tool"}


# AMR의 작업과 상태만 반환합니다. 진행률은 브리지가 보고한 현재 작업 기준입니다.
@api.get("/robots/status", tags=["로봇"])
async def robot_status(request: Request):
    devices = (await control_call(request, request.app.state.line.state))["devices"]
    return devices


@api.get("/oht/status", tags=["OHT"])
async def oht_status(request: Request):
    return {"online": False}


@api.post("/device-bridge/task-exchange", tags=["장치 브리지"])
async def robot_task(request: Request, poll: Poll):
    line = request.app.state.line
    registered = set(line.devices)
    received = set(poll.devices)
    reports = {device: report.model_dump() for device, report in poll.devices.items()}
    if isinstance(line, FleetDispatch) or line.team_route:
        if len(received) != 1 or not received <= registered or poll.bridge_id is None:
            raise HTTPException(422, "브리지 ID와 관제에 등록된 AMR 한 대의 상태만 보내야 합니다.")
        await check_bridge_access(request, next(iter(received)))
        try:
            if isinstance(line, FleetDispatch):
                return await control_call(request, line.exchange, reports, poll.isaac_online, poll.bridge_id, poll.scene_id)
            return await control_call(request, line.exchange, reports, poll.isaac_online, poll.bridge_id)
        except ValueError as error:
            raise HTTPException(409, str(error)) from error
    if received != registered:
        raise HTTPException(422, f"장치 상태 {len(registered)}개를 모두 보내야 합니다.")
    return await control_call(request, line.exchange, reports, poll.isaac_online)
