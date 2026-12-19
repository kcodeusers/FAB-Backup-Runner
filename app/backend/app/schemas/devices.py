from pydantic import BaseModel, Field


class LoadResult(BaseModel):
    # ROS 결과의 배열과 개수를 HTTP 경계에서 검증합니다.
    loaded: int = Field(ge=0)
    success: bool
    loaded_pods: list[str]
    loaded_slots: list[str]
    failed_pods: list[str]
    reasons: list[str]


class UnloadResult(BaseModel):
    success: bool
    unloaded_slots: list[str]
    ports: list[str]
    reasons: list[str]
    stowed: bool


class LoadFeedback(BaseModel):
    loaded: int = Field(ge=0)
    current_pod: str
    phase: str


# 장치 하나의 보고 형식입니다. job_id로 배정과 보고를 연결하고 progress는 0~1 사이 비율로 검증합니다.
class Report(BaseModel):
    online: bool
    job_id: str = ""
    progress: float = Field(default=0, ge=0, le=1)
    # 완료는 별도 표식으로 받습니다. 화면에 진행률 100%가 먼저 표시되어도 이 값과 작업 ID가 일치해야 DB에 반영합니다.
    finished: bool = False
    load_result: LoadResult | None = None
    load_feedback: LoadFeedback | None = None
    unload_ready: bool = False
    unload_result: UnloadResult | None = None
    # 배차용 주행 정보: {"pose": [x, y, yaw], "busy": bool, "eta_s": {정차: 초}, "legs": {도착: {출발: 초}}}
    nav: dict | None = None


# 한 번의 폴링에 장치별 상태를 담습니다. Isaac 연결 여부는 선택형 시각화 상태 표시에도 들어갑니다.
class Poll(BaseModel):
    bridge_id: str | None = Field(default=None, pattern=r"^[a-f0-9]{32}$")
    scene_id: str | None = Field(default=None, pattern=r"^[a-f0-9]{32}$")
    devices: dict[str, Report]
    isaac_online: bool = False
