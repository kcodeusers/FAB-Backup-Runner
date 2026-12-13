"""FabFlow의 공정 순서와 배차 규칙을 HTTP 백엔드에서 실행한다."""
import os
import sys
from collections import Counter
from pathlib import Path
from time import monotonic
from uuid import uuid4

TOOLS = ("tool_1", "tool_2", "tool_3")
ROBOTS = ("amr_1", "amr_2")
OHT = "oht_1"
TRANSPORTERS = (*ROBOTS, OHT)
DEVICES = TOOLS + TRANSPORTERS
OHT_SECONDS = 120.0
AMR_SECONDS = 90.0
# 위치 순서는 SQLite에 저장하는 번호와 대응합니다. 중간 항목을 재배열하면 기존 DB가 위치를 다르게 해석합니다.
ROUTE = ("stocker", *TOOLS, "shipping")
TOOL_SECONDS = dict(zip(TOOLS, (240, 360, 180)))
# 입구와 임시 보관 구역에 둘 수 있는 재고를 합한 시각화 한도입니다.
CAPACITY = {"stocker": 8, "tool_1": 4, "tool_2": 4, "tool_3": 4, "shipping": 8}


def load_policy():
    """FAB_POLICY=ai이면 src/dispatch 배차 엔진을 사용합니다. 기본값은 기존 규칙 그대로입니다."""
    if os.getenv("FAB_POLICY", "rule").lower() != "ai":
        return None
    sys.path.insert(0, str(Path(__file__).resolve().parents[4] / "src" / "dispatch"))
    from fbr_dispatch.backend_adapter import BackendPolicy
    return BackendPolicy.from_env(route=ROUTE, tools=TOOLS, robots=ROBOTS, oht=OHT,
                                  tool_seconds=TOOL_SECONDS)


class Dispatch:
    def __init__(self, storage, speed):
        self.speed = speed
        self.policy = load_policy()
        self.storage = storage
        self.reports = {}
        self.updated_at = float("-inf")
        self.isaac_online = False
    # 최근 보고가 있는 장치 중 관제에서 시험 장애를 설정하지 않은 장치가 작업 가능합니다.
    def ready(self, device):
        return self.online(device) and device not in self.faults()

    # 브리지의 최근 성공 요청을 단조 시계로 판별합니다. 시스템 날짜가 바뀌어도 경과 시간 계산에 영향을 받지 않습니다.
    def online(self, device):
        return monotonic() - self.updated_at < 3 and self.reports.get(device, {}).get("online", False)

    def faults(self):
        return self.storage.faults()

    # 같은 작업을 보류하고 재개할 때 이 ID를 유지한다. 모사 시간에는 가속 배율과 1초 하한을 적용한다.
    def assign(self, device, pod, source, destination, seconds):
        self.storage.assign(device, uuid4().hex, pod, source, destination,
                            self.duration(seconds))

    def schedule(self):
        jobs = {row["device"]: row for row in self.storage.jobs()}
        # 후공정에 더 가까운 Pod부터 검토하고 같은 위치에서는 ID 순서로 처리한다.
        pods = self.storage.pods_for_dispatch()
        busy_pods = {row["pod"] for row in jobs.values()}
        assigned_tools = set(jobs)
        # 장비에 도착하고 아직 가공되지 않은 Pod에 공정 작업을 배정한다.
        # 가공 중에는 Pod 위치가 그대로이므로 출발지와 도착지를 같은 장비로 기록한다.
        for pod in pods:
            location = pod["location"]
            if pod["processed"] or pod["id"] in busy_pods:
                continue
            tool = ROUTE[location]
            if tool not in assigned_tools and self.ready(tool):
                self.assign(tool, pod["id"], location, location, TOOL_SECONDS[tool])
                # 같은 공정에 수동 재고가 여러 개 있어도 한 폴링에서 이 장비에는 한 건만 배정합니다.
                assigned_tools.add(tool)
        self.schedule_transport(jobs, pods, busy_pods)

    def schedule_transport(self, jobs, pods, busy_pods):
        occupied = Counter(pod["location"] for pod in pods)
        raw = Counter(pod["location"] for pod in pods if not pod["processed"])
        reserved = {job["destination"] for job in jobs.values()
                    if job["source"] != job["destination"]}
        # 완료 Pod만 직전 공정의 임시 보관 구역에서 회수합니다. 배정 ID와 도착 예약은 두 수단이 공유합니다.
        candidates = {}
        for pod in pods:
            source = pod["location"]
            destination = source + 1
            if not pod["processed"] or pod["id"] in busy_pods or destination >= len(ROUTE):
                continue
            target = ROUTE[destination]
            if destination in reserved or occupied[destination] >= CAPACITY[target]:
                continue
            if target in TOOLS and (raw[destination] > 1 or not self.ready(target)):
                continue
            upstream = ROUTE[source]
            if upstream in TOOLS and not self.ready(upstream):
                continue
            if self.policy is not None and pod["id"] in self.policy.hot_pods:
                candidates[destination] = pod  # 같은 도착지 후보 중 핫 랏을 먼저
            else:
                candidates.setdefault(destination, pod)

        if self.policy is not None:
            # AI 배차: 핫 랏·예약·정체·완료 후 재배정은 src/dispatch 엔진이 판단합니다.
            for device, pod, destination, seconds in self.policy.choose(self, jobs, pods, candidates):
                self.assign(device, pod["id"], pod["location"], destination, seconds)
            return

        oht_ready = self.ready(OHT)
        oht_job = jobs.get(OHT)
        if oht_ready and oht_job is None and candidates:
            # 기본 반송은 OHT가 먼저 가져갑니다. AMR은 같은 목적지 또는 Pod를 다시 배정받지 않습니다.
            destination = next(iter(candidates))
            pod = candidates.pop(destination)
            self.assign(OHT, pod["id"], pod["location"], destination, OHT_SECONDS)
            oht_eta = 2 * self.duration(OHT_SECONDS)
        elif oht_job and self.enabled(oht_job, True):
            oht_eta = self.remaining(oht_job) + self.duration(OHT_SECONDS)
        else:
            # 장애로 OHT의 다음 도착을 예측할 수 없으면 대기 중인 다른 공정을 AMR로 보충합니다.
            oht_eta = float("inf")

        # 바닥 공용 통로에는 AMR 하나만 보냅니다. OHT는 별도 경로에서 동시에 운반할 수 있습니다.
        if any(robot in jobs for robot in ROBOTS):
            return
        robot = next((name for name in ROBOTS if self.ready(name)), None)
        if robot is None or self.duration(AMR_SECONDS) >= oht_eta:
            return

        urgent = {}
        for destination, pod in candidates.items():
            target = ROUTE[destination]
            if target not in TOOLS:
                continue
            # 현재 가공과 미가공 대기분이 버틸 시간을 계산합니다. 완료 재고는 이 공정의 투입분이 아닙니다.
            remaining_input = raw[destination] * self.duration(TOOL_SECONDS[target])
            active = jobs.get(target)
            if active:
                remaining_input -= active["seconds"] - self.remaining(active)
            if remaining_input < oht_eta:
                urgent[destination] = (remaining_input, pod)
        if urgent:
            destination = min(urgent, key=lambda loc: (urgent[loc][0], -loc))
            pod = urgent[destination][1]
            self.assign(robot, pod["id"], pod["location"], destination, AMR_SECONDS)

    def duration(self, base_seconds):
        return max(base_seconds / self.speed, 1.0)

    def remaining(self, job):
        report = self.reports.get(job["device"], {})
        progress = report.get("progress", 0) if report.get("job_id") == job["id"] else 0
        return job["seconds"] * (1 - progress)

    # 신규 배차 때뿐 아니라 진행 중에도 장치와 양쪽 장비의 상태를 확인한다.
    # 장애 시 배정을 유지하면서 실행 허가를 내리고 조건이 회복되면 다시 허가한다.
    def enabled(self, job, running):
        if not running or not self.ready(job["device"]):
            return False
        return all(
            self.ready(port)
            for port in (ROUTE[job["source"]], ROUTE[job["destination"]])
            if port in TOOLS
        )


    def exchange(self, reports, isaac_online):
        self.reports = reports
        self.updated_at = monotonic()
        self.isaac_online = isaac_online
        # 완료 반영과 새 배차를 한 트랜잭션으로 묶어 다음 배차가 직전 작업 결과를 즉시 볼 수 있게 합니다.
        with self.storage.transaction():
            running = not self.paused()
            for job in self.storage.jobs():
                report = reports.get(job["device"], {})
                # 이전 작업의 완료 보고가 늦게 도착할 수 있으므로 현재 배정 ID가 일치하는 보고만 반영합니다.
                if report.get("job_id") != job["id"] or not report.get("finished"):
                    continue
                destination = job["destination"]
                # 운반으로 새 공정에 도착하면 가공 대기입니다. 제자리 가공 완료와 마지막 출하 도착은 완료 상태로 기록합니다.
                processed = job["source"] == destination or ROUTE[destination] == "shipping"
                self.storage.finish(job, destination, processed)
            if running:
                self.schedule()
        return self.state()

    def paused(self):
        return self.storage.paused()

    # 보류는 기존 배정을 유지합니다. 재개 시 같은 작업 ID를 사용하므로 살아 있는 모사 장치가 진행을 이어갈 수 있습니다.
    def set_paused(self, active):
        with self.storage.transaction():
            self.storage.set_paused(active)
        return self.state()

    # 시험 장애를 DB에 기록하면 다음 폴링부터 해당 장치나 연결된 포트를 이용하는 작업의 실행 허가가 내려갑니다.
    def set_fault(self, device, active):
        with self.storage.transaction():
            self.storage.set_fault(device, active)
        return self.state()

    def inventory(self, pods, jobs):
        # 운반 예약은 출발지 재고에 이미 포함됩니다. 같은 Pod를 두 번 세지 않고 도착지 자리만 예약합니다.
        busy = {job["pod"] for job in jobs}
        return {
            location: {
                "capacity": CAPACITY[location],
                "reserved": sum(
                    job["source"] != job["destination"] and ROUTE[job["destination"]] == location
                    for job in jobs
                ),
                "removable": sum(where == location and pod not in busy for pod, where in pods.items()),
            }
            for location in ROUTE
        }

    def change_inventory(self, location, delta):
        # API 콜백은 이 구간에서 await하지 않습니다. 현재 배정과 재고를 읽고 같은 DB 트랜잭션에서 수정합니다.
        with self.storage.transaction():
            jobs = self.storage.jobs()
            pods = {row["id"]: ROUTE[row["location"]] for row in self.storage.pod_locations()}
            at_stage = [pod for pod, where in pods.items() if where == location]
            inventory = self.inventory(pods, jobs)[location]
            if delta > 0:
                if len(at_stage) + inventory["reserved"] >= inventory["capacity"]:
                    raise ValueError("공정의 테스트 재고 한도에 도달했습니다. 운반 예약 자리도 포함됩니다.")
                # 공정 장비에 넣은 Pod는 미가공으로, 스토커와 출하에 넣은 Pod는 처리 완료 상태로 등록합니다.
                self.storage.add_pod(f"pod_test_{uuid4().hex[:12]}", ROUTE.index(location),
                                     location not in TOOLS)
            else:
                busy = {job["pod"] for job in jobs}
                removable = [pod for pod in at_stage if pod not in busy]
                if not removable:
                    raise ValueError("이 단계에 제거할 수 있는 미배정 Pod가 없습니다.")
                # 시험용으로 추가한 Pod를 기존 재고보다 먼저 제거합니다.
                self.storage.remove_pod(max(removable, key=lambda pod: (pod.startswith("pod_test_"), pod)))
        return self.state()

    # 웹 UI, 브리지, 선택형 Isaac 화면에서 함께 사용하는 상태 형식을 구성합니다.
    def state(self):
        paused = self.paused()
        faults = self.faults()
        jobs = {row["device"]: row for row in self.storage.jobs()}
        devices = {}
        for device in DEVICES:
            job = jobs.get(device)
            report = self.reports.get(device, {})
            # 서버가 가진 작업을 기준으로 표시합니다. 보고의 작업 ID가 달라지면 이전 작업 진행률이 새 작업에 섞이지 않습니다.
            devices[device] = {
                "online": self.online(device),
                "fault": device in faults,
                "enabled": bool(job and self.enabled(job, not paused)),
                "job_id": job["id"] if job else "",
                "transport_policy": ("regular" if device == OHT else "replenishment")
                                    if job and device in TRANSPORTERS else "",
                "seconds": job["seconds"] if job else 0,
                "pod": job["pod"] if job else "",
                "source": ROUTE[job["source"]] if job else "",
                "destination": ROUTE[job["destination"]] if job else "",
                "progress": report["progress"] if job and report.get("job_id") == job["id"] else 0,
            }
        pods = {row["id"]: ROUTE[row["location"]] for row in self.storage.pod_locations()}
        return {
            "paused": paused,
            "running": not paused and monotonic() - self.updated_at < 3,
            "bridge_online": monotonic() - self.updated_at < 3,
            "isaac_online": self.isaac_online and monotonic() - self.updated_at < 3,
            "devices": devices,
            "pods": pods,
            "inventory": self.inventory(pods, list(jobs.values())),
        }
