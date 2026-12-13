"""연습 팹에서 AMR의 이동·적재·도착을 단계별로 관리합니다."""
import json
import os
from time import monotonic
from uuid import uuid4

AMR = "amr_1"
DEVICES = (AMR,)
ROUTE = ("stocker", "tool_1")
STATIONS = {"stocker": "s3", "tool_1": "tool1"}
CAPACITY = {"stocker": 4, "tool_1": 1}


def load_hot_pods():
    """FAB_POLICY=ai이면 FAB_HOT_PODS의 핫 랏을 먼저 운반합니다. 기본값(rule)은 기존 순서 그대로입니다.

    연습 팹은 AMR 1대·스토커→tool_1 한 구간이라 src/dispatch 엔진의 다중 차량 배정 대신 핫 랏 우선만 적용합니다.
    """
    if os.getenv("FAB_POLICY", "rule").lower() != "ai":
        return set()
    return {p for p in os.getenv("FAB_HOT_PODS", "").split(",") if p}


class Dispatch:
    def __init__(self, storage, speed):
        self.storage = storage
        self.speed = speed
        self.hot_pods = load_hot_pods()
        self.reports = {}
        self.updated_at = float("-inf")
        self.isaac_online = False

    def online(self):
        return monotonic() - self.updated_at < 3 and self.reports.get(AMR, {}).get("online", False)

    def paused(self):
        return self.storage.paused()

    def set_paused(self, active):
        with self.storage.transaction():
            self.storage.set_paused(active)
        return self.state()

    def set_fault(self, device, active):
        with self.storage.transaction():
            self.storage.set_fault(device, active)
        return self.state()

    def trip(self, job):
        record = self.storage.practice_phase(job["id"])
        # 다른 팹에서 기록된 작업을 그대로 읽었을 때 실물 적재 상태를 추정하지 않습니다.
        return (record["phase"], json.loads(record["load_result"])) if record else ("blocked", {})

    def step(self, job, report):
        phase, load = self.trip(job)
        # 전체 배정은 유지하되 Action ID는 단계마다 다르게 하여 이전 도착·적재 결과가 다음 단계를 끝내지 않게 합니다.
        if report.get("job_id") != f"{job['id']}:{phase}" or not report.get("finished"):
            return
        if phase == "to_stocker":
            self.storage.set_practice_phase(job["id"], "loading")
        elif phase == "loading":
            load = report.get("load_result") or {}
            loaded = load.get("loaded_pods", [])
            slots = load.get("loaded_slots", [])
            valid = loaded == [job["pod"]] and len(slots) == 1 and slots[0] in {"S3", "S4"} and load.get("loaded") == 1
            # 결과가 실제 적재를 확인한 경우에만 출발합니다. 실패나 불명확한 결과는 예약을 유지하고 대기합니다.
            self.storage.set_practice_phase(job["id"], "to_tool" if valid else "load_failed",
                                            json.dumps(load, ensure_ascii=False))
        elif phase == "to_tool":
            # 하역은 이 통합 단계에서 다루지 않습니다. Pod를 랙에 유지하고 장비 재고로 옮기지 않습니다.
            self.storage.set_practice_phase(job["id"], "arrived_loaded", json.dumps(load, ensure_ascii=False))

    def exchange(self, reports, isaac_online):
        self.reports = reports
        self.updated_at = monotonic()
        self.isaac_online = isaac_online
        with self.storage.transaction():
            jobs = self.storage.jobs()
            for job in jobs:
                if job["device"] == AMR:
                    self.step(job, reports[AMR])
            # 장비 앞 자리가 이미 점유되어 있으면 새 운반을 예약하지 않습니다.
            if not jobs and "tool_1" not in self.pods().values() and self.online() and not self.paused() and AMR not in self.storage.faults():
                waiting = [p for p in self.storage.pods_for_dispatch() if p["location"] == 0]
                # AI 배차: 핫 랏을 먼저 꺼냅니다. 정렬이 안정적이라 나머지는 기존 순서를 유지합니다.
                waiting.sort(key=lambda p: p["id"] not in self.hot_pods)
                pod = next(iter(waiting), None)
                if pod:
                    job_id = uuid4().hex
                    self.storage.assign(AMR, job_id, pod["id"], 0, 1, max(90 / self.speed, 1))
                    self.storage.set_practice_phase(job_id, "to_stocker")
        return self.state()

    def pods(self, job=None):
        pods = {row["id"]: ROUTE[row["location"]] for row in self.storage.pod_locations()
                if 0 <= row["location"] < len(ROUTE)}
        # 랙에 실린 Pod를 스토커 재고에서 제외합니다. DB의 원래 위치는 하역이 구현될 때까지 보존합니다.
        if job:
            phase, _ = self.trip(job)
            if phase in {"to_tool", "arrived_loaded"}:
                pods[job["pod"]] = "on_amr"
        return pods

    def inventory(self, pods, jobs):
        busy = {job["pod"] for job in jobs}
        return {location: {
            "capacity": capacity,
            "reserved": int(location == "tool_1" and bool(jobs)),
            "removable": sum(where == location and pod not in busy for pod, where in pods.items()),
        } for location, capacity in CAPACITY.items()}

    def change_inventory(self, location, delta):
        with self.storage.transaction():
            jobs = self.storage.jobs()
            pods = self.pods(next((job for job in jobs if job["device"] == AMR), None))
            at_stage = [pod for pod, where in pods.items() if where == location]
            if delta > 0:
                if len(at_stage) + self.inventory(pods, jobs)[location]["reserved"] >= CAPACITY[location]:
                    raise ValueError("재고 한도에 도달했습니다.")
                self.storage.add_pod(f"pod_test_{uuid4().hex[:12]}", ROUTE.index(location), location == "stocker")
            else:
                busy = {job["pod"] for job in jobs}
                pod = next((p for p in reversed(at_stage) if p not in busy), None)
                if not pod:
                    raise ValueError("이 단계에 제거할 수 있는 미배정 Pod가 없습니다.")
                self.storage.remove_pod(pod)
        return self.state()

    def state(self):
        jobs = self.storage.jobs()
        job = next((j for j in jobs if j["device"] == AMR), None)
        phase, load = self.trip(job) if job else ("idle", {})
        paused = self.paused()
        fault = AMR in self.storage.faults()
        online = self.online()
        active = phase in {"to_stocker", "loading", "to_tool"}
        step_id = f"{job['id']}:{phase}" if job else ""
        report = self.reports.get(AMR, {})
        pickup = phase in {"to_stocker", "loading", "load_failed"}
        pods = self.pods(job)
        return {
            "paused": paused, "running": online and not paused,
            "bridge_online": monotonic() - self.updated_at < 3,
            "isaac_online": self.isaac_online and monotonic() - self.updated_at < 3,
            "devices": {AMR: {
                "online": online, "fault": fault, "enabled": active and online and not paused and not fault,
                "job_id": step_id, "phase": phase, "load_result": load,
                "load_feedback": report.get("load_feedback") if report.get("job_id") == step_id else None,
                "pod": job["pod"] if job else "", "seconds": job["seconds"] if job else 0,
                "source": "stocker" if job else "", "destination": ("stocker" if pickup else "tool_1") if job else "",
                "station": STATIONS["stocker" if pickup else "tool_1"] if job else "",
                "progress": report.get("progress", 0) if report.get("job_id") == step_id else 0,
            }},
            "pods": pods, "inventory": self.inventory(pods, jobs),
        }
