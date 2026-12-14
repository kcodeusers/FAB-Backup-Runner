"""판단: 적재 명령 하나(load_one)를 받아 어디서 집고 랙 어느 칸에 넣을지 고르고, 결과를 판정하고, 상태 메시지를 만든다.
Isaac 을 쓰지 않음 (load_executor_main.py 가 장면 · 팔 · 비전을 연결)

명령  {"id", "op": "load_one", "station", "pod", "slot"}      (src/manipulation/load_server.py 가 보냄)
상태  {"id", "phase", "done", "ok", "slot", "reason", ...}
"""
import json

# 선반에서 집으면 아래층부터, 장비 포트 · 스토커에서 집으면 카메라 위 방향이라 위층(S4 · S3)만 됨 (2026-12-13 unload_check)
RACK_ORDER = {"shelf": ("RACK_S1", "RACK_S2", "RACK_S3", "RACK_S4"), "port": ("RACK_S4", "RACK_S3", "RACK_S2", "RACK_S1")}   # 아래층도 됨: 계획기 묶음 비교 버그 수정 (2026-12-14)
PLACE_OK_MM, PLACE_OK_DEG = 15.0, 3.0


class LoadExecutorController:
    def __init__(self, station, picks, rack_slots):
        self.station = station
        self.kind = "shelf" if station.startswith("shelf:") else "port"
        self.present = list(picks)          # 아직 Pod 가 있는 집을 자리 (장면의 FOUP 이름)
        self.rack_slots = rack_slots        # RACK_Sx -> (p, yaw)
        self.rack = {}                      # RACK_Sx -> 실린 FOUP 이름
        self.pod_of = {}                    # 관제 Pod ID -> 장면 FOUP 이름

    def check(self, cmd):
        """명령이 이 실행기에서 할 수 있는 것인지 -> 이유 문자열 또는 '' """
        if cmd.get("op") != "load_one":
            return f"모르는 명령 {cmd.get('op')}"
        if cmd.get("station") not in ("", self.station):
            return f"정차 위치 다름 (실행기 {self.station}, 명령 {cmd.get('station')})"
        return ""

    def choose_pick(self, pod):
        """관제 Pod ID -> 집을 자리. 장면 이름이면 그대로, 아니면 아직 Pod 가 있는 첫 자리"""
        if pod in self.present:
            return pod
        return self.present[0] if self.present else None

    def choose_slot(self, asked):
        if asked:
            name = asked if asked.startswith("RACK_") else f"RACK_{asked}"
            return name if name in self.rack_slots and name not in self.rack else None
        return next((s for s in RACK_ORDER[self.kind] if s in self.rack_slots and s not in self.rack), None)

    @staticmethod
    def judge(placed, dxy_mm, dyaw_deg):
        if not placed:
            return False, "못 놓음"
        if dxy_mm > PLACE_OK_MM or abs(dyaw_deg) > PLACE_OK_DEG:
            return False, f"놓기 오차 큼 ({dxy_mm:.0f} mm {dyaw_deg:.1f}°)"
        return True, ""

    def record(self, pod, pick, slot, picked, placed):
        """한 개 끝: 집었으면 원래 자리에서 빠짐, 랙에 내려놨으면 (오차가 커도) 그 칸은 찬 것으로"""
        if picked and pick in self.present:
            self.present.remove(pick)
        if placed:
            self.rack[slot] = pick
            self.pod_of[pod] = pick

    @staticmethod
    def short(slot):
        return slot.replace("RACK_", "")

    @staticmethod
    def status(cid, **kw):
        return json.dumps({"id": cid, **kw}, ensure_ascii=False)
