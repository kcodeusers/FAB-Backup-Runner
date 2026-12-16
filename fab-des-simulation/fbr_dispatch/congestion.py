"""OHT 신호 → 베이별 정체 위험도와 OHT 통과 시간 배율 (v1 규칙 기반).

v2에서는 같은 입력 특징으로 LightGBM 회귀를 학습해 predict()만 바꾼다
(Yin 외 2026, Ahn 외 2022 참고)."""
from __future__ import annotations

from dataclasses import dataclass

from .model import OhtSignal


@dataclass
class CongestionWeights:
    per_vehicle: float = 0.15     # 베이 구간 위 OHT 1대당
    per_hoisting: float = 0.35    # 호이스트로 서 있는 OHT 1대당 (뒤차를 막음)
    per_stopped: float = 0.8      # 고장·정지 OHT 1대당
    per_merge_queue: float = 0.25 # 합류점 대기 1대당
    per_demand: float = 0.2       # 앞으로 horizon 안에 생길 운반 1건당
    per_queued: float = 0.0       # 앞차에 막혀 서 있는 OHT 1대당 (OCS 차량 상태 신호)
    max_multiplier: float = 4.0


class CongestionPredictor:
    def __init__(self, bay_segments: dict[str, set[str]], weights: CongestionWeights | None = None):
        # 베이 → 그 베이에 속한 레일 구간 ID들 (합류점 구간은 "merge:" 접두사)
        self.bay_segments = bay_segments
        self.w = weights or CongestionWeights()

    def features(self, signals: list[OhtSignal], demand: dict[str, int]) -> dict[str, dict[str, float]]:
        out = {}
        for bay, segs in self.bay_segments.items():
            on = [s for s in signals if s.segment in segs]
            out[bay] = {
                "vehicles": len(on),
                "hoisting": sum(s.state == "HOISTING" for s in on),
                "stopped": sum(s.state == "STOPPED" for s in on),
                "merge_queue": sum(s.segment.startswith("merge:") and s.state != "IDLE" for s in on),
                "demand": demand.get(bay, 0),
                "queued": sum(s.state == "QUEUED" for s in on),
            }
        return out

    def predict(self, signals: list[OhtSignal], demand: dict[str, int] | None = None):
        """반환: (bay_risk 0~1, bay_multiplier >= 1)"""
        feats = self.features(signals, demand or {})
        risk, mult = {}, {}
        for bay, f in feats.items():
            score = (self.w.per_vehicle * f["vehicles"] + self.w.per_hoisting * f["hoisting"]
                     + self.w.per_stopped * f["stopped"] + self.w.per_merge_queue * f["merge_queue"]
                     + self.w.per_demand * f["demand"] + self.w.per_queued * f["queued"])
            mult[bay] = min(1.0 + score, self.w.max_multiplier)
            risk[bay] = min(score / 2.0, 1.0)
        return risk, mult
