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
