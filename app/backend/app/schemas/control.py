from typing import Literal

from pydantic import BaseModel, Field


# 같은 요청 형식을 라인 보류와 시험 장애 제어에 사용합니다. active=true는 해당 상태 활성화, false는 해제입니다.
class Toggle(BaseModel):
    active: bool


# 테스트 재고는 요청 한 번에 Pod 한 개를 추가하거나 제거합니다.
class InventoryChange(BaseModel):
    delta: Literal[-1, 1]

class PodRegistration(BaseModel):
    pod: str = Field(min_length=1, max_length=64, pattern=r"^[A-Za-z0-9_-]+$")
    facility: str
    port: str


class FleetTrip(BaseModel):
    device: str
    pod: str
    destination: str
    port: str
    rack_slot: Literal["S1", "S2", "S3", "S4"]
