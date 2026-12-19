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


class ToolEvent(BaseModel):
    scene_id: str = Field(pattern=r"^[a-f0-9]{32}$")
    cycle_id: str = Field(pattern=r"^[a-f0-9]{32}$")
    pod: str = Field(min_length=1, max_length=64, pattern=r"^[A-Za-z0-9_-]+$")
    event: Literal["intake", "ejected"]
    port: str = Field(min_length=1, max_length=64)


class ToolRuntimePort(BaseModel):
    station: str
    arm_port: str


class StockEdit(PodRegistration):
    action: Literal["add", "remove"]


class StockEditResult(BaseModel):
    id: str = Field(pattern=r"^[a-f0-9]{32}$")
    ok: bool
    reason: str = Field(default="", max_length=250)
    observed_pod: str | None = None


class StockRestoreResult(BaseModel):
    id: str = Field(pattern=r"^[a-f0-9]{32}$")
    observed: dict[str, dict[str, str | None]]
    observed_racks: dict[str, dict[str, str]] | None = None
    reason: str = Field(default="", max_length=250)


class StockRuntime(BaseModel):
    scene_id: str = Field(pattern=r"^[a-f0-9]{32}$")
    slots: dict[str, list[str]]
    rack_slots: dict[str, dict[str, list[str]]] = Field(default_factory=dict)
    result: StockEditResult | None = None
    restore_capable: bool = False
    restore_result: StockRestoreResult | None = None
    station_signature: str | None = Field(default=None, pattern=r"^[a-f0-9]{64}$")


class ToolRuntimePoll(BaseModel):
    scene_id: str = Field(pattern=r"^[a-f0-9]{32}$")
    ports: dict[str, list[str]] = Field(min_length=1)
    bindings: dict[str, dict[str, ToolRuntimePort]] | None = None
    stock: StockRuntime | None = None


class ReconciledEdit(BaseModel):
    ok: bool
    reason: str = Field(min_length=1, max_length=250)
    observed_pod: str | None = None


class ReconciledTool(BaseModel):
    cycle_id: str
    pod: str
    port: str


class SceneReconciliation(BaseModel):
    previous_scene_id: str | None = None
    scene_id: str = Field(pattern=r"^[a-f0-9]{32}$")
    previous_scene_stopped: bool
    inventory: dict[str, dict[str, str]]
    edits: dict[str, ReconciledEdit]
    tools: dict[str, ReconciledTool]


class SceneRestoration(BaseModel):
    previous_scene_id: str | None = None
    scene_id: str = Field(pattern=r"^[a-f0-9]{32}$")
    previous_scene_stopped: bool
