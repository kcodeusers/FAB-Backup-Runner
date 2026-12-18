"""ROS 빌드와 독립적인 FabFlow 작업 데이터."""

from dataclasses import dataclass, field


class DeviceJob:
    @dataclass
    class Goal:
        job_id: str = ""
        pod: str = ""
        source: str = ""
        destination: str = ""
        seconds: float = 0.0

    @dataclass
    class Result:
        completed: bool = False

    @dataclass
    class Feedback:
        progress: float = 0.0


class LoadPods:
    @dataclass
    class Goal:
        job_id: str = ""
        station: str = ""
        pods: list[str] = field(default_factory=list)
        rack_slots: list[str] = field(default_factory=list)

    @dataclass
    class Result:
        loaded: int = 0
        success: bool = False
        loaded_pods: list[str] = field(default_factory=list)
        loaded_slots: list[str] = field(default_factory=list)
        failed_pods: list[str] = field(default_factory=list)
        reasons: list[str] = field(default_factory=list)

    @dataclass
    class Feedback:
        loaded: int = 0
        current_pod: str = ""
        phase: str = ""


class UnloadPods:
    @dataclass
    class Goal:
        job_id: str = ""
        station: str = ""
        rack_slots: list[str] = field(default_factory=list)
        ports: list[str] = field(default_factory=list)

    @dataclass
    class Result:
        success: bool = False
        unloaded_slots: list[str] = field(default_factory=list)
        ports: list[str] = field(default_factory=list)
        reasons: list[str] = field(default_factory=list)
        stowed: bool = False

    @dataclass
    class Feedback:
        unloaded: int = 0
        phase: str = ""


class FbrGoto:
    """FBR 주행 이동 목표 (로봇 실행기 -> /<ns>/fbr_nav/goto). 목표 자세까지 경로 · 회피 · 교통을 FBR 이 맡고,
    그 방향으로 서면 성공. 도킹 · 이탈 · 팔 작업 허가 · 최종 속도 발행은 실행기가 맡는다."""

    @dataclass
    class Goal:
        x: float = 0.0
        y: float = 0.0
        yaw: float = 0.0            # rad, map
        purpose: str = "ORIGINAL"

    @dataclass
    class Result:
        error_code: int = 0         # 0 = 성공, 106 = FBR 이 목표를 포기함
        error_msg: str = ""

    @dataclass
    class Feedback:
        distance_remaining_m: float = 0.0
        estimated_time_remaining_s: float = 0.0
