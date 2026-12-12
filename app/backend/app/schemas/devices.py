from pydantic import BaseModel, Field


# 장치 하나의 보고 형식입니다. job_id로 배정과 보고를 연결하고 progress는 0~1 사이 비율로 검증합니다.
class Report(BaseModel):
    online: bool
    job_id: str = ""
    progress: float = Field(default=0, ge=0, le=1)
    # 완료는 별도 표식으로 받습니다. 화면에 진행률 100%가 먼저 표시되어도 이 값과 작업 ID가 일치해야 DB에 반영합니다.
    finished: bool = False


# 한 번의 폴링에 장치별 상태를 담습니다. Isaac 연결 여부는 선택형 시각화 상태 표시에도 들어갑니다.
class Poll(BaseModel):
    devices: dict[str, Report]
    isaac_online: bool = False
