from fastapi import APIRouter, HTTPException, Request

from ..schemas.devices import Poll
from ..services.dispatch import DEVICES, OHT, ROBOTS, TOOLS

api = APIRouter(prefix="/api")


# 같은 관제 스냅샷에서 공정 장비만 골라 반환합니다. 장비 번호는 배차 서비스의 정의를 따릅니다.
@api.get("/equipment/status", tags=["장비"])
async def equipment_status(request: Request):
    devices = request.app.state.line.state()["devices"]
    return {name: devices[name] for name in TOOLS}


# AMR의 작업과 상태만 반환합니다. 진행률은 브리지가 보고한 현재 작업 기준입니다.
@api.get("/robots/status", tags=["로봇"])
async def robot_status(request: Request):
    devices = request.app.state.line.state()["devices"]
    return {name: devices[name] for name in ROBOTS}


@api.get("/oht/status", tags=["OHT"])
async def oht_status(request: Request):
    return request.app.state.line.state()["devices"][OHT]


@api.post("/device-bridge/task-exchange", tags=["장치 브리지"])
async def robot_task(request: Request, poll: Poll):
    # 매 폴링은 장치 전체 상태를 교체합니다. 장치가 빠진 요청을 수락하면 기존 연결 정보를 잃을 수 있어 먼저 확인합니다.
    if set(poll.devices) != set(DEVICES):
        raise HTTPException(422, f"장치 상태 {len(DEVICES)}개를 모두 보내야 합니다.")
    # 완료 보고를 먼저 반영한 뒤 배차 서비스가 결정한 작업과 실행 허가를 같은 HTTP 응답에 담습니다.
    reports = {device: report.model_dump() for device, report in poll.devices.items()}
    return request.app.state.line.exchange(reports, poll.isaac_online)
