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
    def __init__(self, storage, speed, team_route=None):
        self.storage = storage
        self.speed = speed
        self.team_route = team_route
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

    devices = DEVICES

    def route_allowed(self, route):
        return route == self.team_route

    def finish_delivery(self, job, route):
        self.storage.finish(job, job["destination"], processed=False)

    def confirm_docking(self, job, route, phase):
        pass

    def confirm_pickup(self, job, route):
        pass

    def step(self, job, report):
        phase, load = self.trip(job)
        route = load.get("team_route")
        # 지도나 물리 칸 설정이 바뀌면 기존 예약을 유지하되 다른 칸으로 작업을 이어가지 않습니다.
        if not self.route_allowed(route):
            return
        # 전체 배정은 유지하되 Action ID는 단계마다 다르게 하여 이전 도착·적재 결과가 다음 단계를 끝내지 않게 합니다.
        if report.get("job_id") != self.execution_step(job, route, phase) or not report.get("finished"):
            return
        if phase in {"to_stocker", "to_tool"}:
            self.confirm_docking(job, route, phase)
        if phase == "to_stocker":
            self.storage.set_practice_phase(job["id"], "loading", json.dumps(load))
        elif phase == "loading":
            binding = load.get("bridge_id")
            load = report.get("load_result") or {}
            loaded = load.get("loaded_pods", [])
            slots = load.get("loaded_slots", [])
            if route:
                # 팔의 loaded_pods는 관제 Pod ID가 아니라 물리 칸 이름입니다. 예약한 칸과 랙을 함께 대조합니다.
                valid = (loaded == [route["pickup_slot"]] and slots == [route["rack_slot"]]
                         and load.get("loaded") == 1 and load.get("success") and not load.get("failed_pods"))
                load = {**load, "team_route": route, "bridge_id": binding}
            else:
                valid = loaded == [job["pod"]] and len(slots) == 1 and slots[0] in {"S3", "S4"} and load.get("loaded") == 1
            if valid:
                self.confirm_pickup(job, route)
            # 결과가 실제 적재를 확인한 경우에만 출발합니다. 실패나 불명확한 결과는 예약을 유지하고 대기합니다.
            self.storage.set_practice_phase(job["id"], "to_tool" if valid else "load_failed",
                                            json.dumps(load, ensure_ascii=False))
        elif phase == "to_tool":
            # 모사 운전은 도착 상태에서 끝납니다. 팀 지도 모드는 도킹 완료 후에만 하역을 요청합니다.
            self.storage.set_practice_phase(job["id"], "unloading" if route else "arrived_loaded",
                                            json.dumps(load, ensure_ascii=False))
        elif phase == "unloading" and route:
            outcome = report.get("unload_result") or {}
            placed = (outcome.get("unloaded_slots") == [route["rack_slot"]]
                      and outcome.get("ports") == [route["delivery_port"]])
            if placed and outcome.get("success") and outcome.get("stowed"):
                self.finish_delivery(job, route)
                load["unload_result"] = outcome
                self.storage.set_practice_phase(job["id"], "delivered", json.dumps(load, ensure_ascii=False))
            else:
                # 부분 하역이나 접힘 미확인은 자동 재시도하지 않습니다. 예약을 유지하고 결과 확인을 기다립니다.
                load["unload_result"] = outcome
                self.storage.set_practice_phase(job["id"], "unload_failed", json.dumps(load, ensure_ascii=False))

    def exchange(self, reports, isaac_online, bridge_id=None):
        if self.team_route:
            if not bridge_id:
                raise ValueError("팀 지도 작업에는 브리지 ID가 필요합니다.")
            for job in self.storage.jobs():
                _, metadata = self.trip(job)
                if metadata.get("bridge_id") != bridge_id:
                    # 결과를 못 받은 작업은 새 프로세스에 재전송하지 않습니다.
                    snapshot = self.state()
                    snapshot["devices"][AMR].update(enabled=False, bridge_conflict=True)
                    return snapshot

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
                route = self.team_route
                waiting = [p for p in self.storage.pods_for_dispatch()
                           if p["location"] == 0 and (not route or p["id"] == route["pod"])]
                # AI 배차: 핫 랏을 먼저 꺼냅니다. 정렬이 안정적이라 나머지는 기존 순서를 유지합니다.
                waiting.sort(key=lambda p: p["id"] not in self.hot_pods)
                pod = next(iter(waiting), None)
                if route and not reports[AMR].get("unload_ready"):
                    pod = None
                if pod:
                    job_id = uuid4().hex
                    self.storage.assign(AMR, job_id, pod["id"], 0, 1, max(90 / self.speed, 1))
                    self.storage.set_practice_phase(job_id, "to_stocker",
                                                    json.dumps({"team_route": route, "bridge_id": bridge_id}) if route else "{}")
        return self.state()

    def pods(self, job=None):
        pods = {row["id"]: ROUTE[row["location"]] for row in self.storage.pod_locations()
                if 0 <= row["location"] < len(ROUTE)}
        # 하역을 확인하기 전에는 장비 재고를 늘리지 않습니다.
        # 하역 결과가 불명확할 때는 원래 스토커에 돌아왔다고 표시하지 않습니다.
        if job:
            phase, _ = self.trip(job)
            if phase in {"to_tool", "arrived_loaded", "unloading"}:
                pods[job["pod"]] = "on_amr"
            elif phase == "unload_failed" or (phase == "load_failed" and self.trip(job)[1].get("team_route")):
                pods[job["pod"]] = "needs_confirmation"
        return pods

    def inventory(self, pods, jobs):
        busy = {job["pod"] for job in jobs}
        return {location: {
            "capacity": capacity,
            "reserved": int(location == "tool_1" and bool(jobs)),
            "removable": sum(where == location and pod not in busy for pod, where in pods.items()),
        } for location, capacity in CAPACITY.items()}

    def change_inventory(self, location, delta):
        if self.team_route:
            raise ValueError("팀 지도 모드에서는 물리 칸과 연결된 재고를 화면에서 변경할 수 없습니다.")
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

    def device_state(self, device, job, paused, fault, online):
        phase, load = self.trip(job) if job else ("idle", {})
        route = load.get("team_route")
        active = (phase in {"to_stocker", "loading", "to_tool", "unloading"}
                  and self.route_allowed(route))
        step_id = self.execution_step(job, route, phase) if job else ""
        report = self.reports.get(device, {})
        pickup = phase in {"to_stocker", "loading", "load_failed"}
        station = STATIONS["stocker" if pickup else "tool_1"] if job else ""
        payload = {}
        if route:
            station = route["pickup_stop" if pickup else "delivery_stop"]
            if phase == "loading":
                payload["load_goal"] = {"station": route["pickup_arm_station"],
                                        "pods": [route["pickup_slot"]], "rack_slots": [route["rack_slot"]]}
            elif phase == "unloading":
                payload["unload_goal"] = {"station": route["delivery_arm_station"],
                                          "rack_slots": [route["rack_slot"]], "ports": [route["delivery_port"]]}
        return {
            "online": online, "fault": fault,
            "unload_ready": report.get("unload_ready", False),
            "enabled": active and online and not paused and not fault and (not route or report.get("unload_ready", False)),
            "job_id": step_id, "phase": phase,
            "load_result": {key: value for key, value in load.items() if key not in {"team_route", "bridge_id"}},
            "load_feedback": report.get("load_feedback") if report.get("job_id") == step_id else None,
            "pod": job["pod"] if job else "", "seconds": job["seconds"] if job else 0,
            "source": (route.get("source_facility", "stocker") if route else "stocker") if job else "",
            "destination": (route.get("delivery_facility", "tool_1") if route else "tool_1") if job else "",
            "station": station, **payload,
            "progress": report.get("progress", 0) if report.get("job_id") == step_id else 0,
        }

    @staticmethod
    def execution_step(job, route, phase):
        execution_id = (route or {}).get("execution_id") or job["id"]
        return f"{execution_id}:{phase}"

    def state(self):
        jobs = self.storage.jobs()
        job = next((j for j in jobs if j["device"] == AMR), None)
        paused, online = self.paused(), self.online()
        device = self.device_state(AMR, job, paused, AMR in self.storage.faults(), online)
        # 기존 소비자는 이동 중 현재 목표의 위치를 destination으로 사용합니다.
        if device["phase"] in {"to_stocker", "loading", "load_failed"}:
            device["destination"] = "stocker"
        pods = self.pods(job)
        return {
            "paused": paused, "running": online and not paused,
            "bridge_online": monotonic() - self.updated_at < 3,
            "isaac_online": self.isaac_online and monotonic() - self.updated_at < 3,
            "devices": {AMR: device}, "pods": pods, "inventory": self.inventory(pods, jobs),
        }
