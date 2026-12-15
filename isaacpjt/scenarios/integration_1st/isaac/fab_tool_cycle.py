"""Isaac 장비 공정 실행기. 물리 스레드는 USD만, 별도 스레드는 관제 HTTP만 처리합니다."""
from http.client import HTTPException
from ipaddress import ip_address
from dataclasses import dataclass
import json
import os
from pathlib import Path
from queue import Empty, Queue
from threading import Thread
from time import monotonic
from urllib.parse import urlsplit
from urllib.request import HTTPRedirectHandler, Request, build_opener
from uuid import uuid4

PROCESS_SECONDS = 5.0


def validated_url(value, *, authenticated=True):
    parsed = urlsplit(value)
    try:
        loopback = parsed.hostname == "localhost" or ip_address(parsed.hostname or "").is_loopback
    except ValueError:
        loopback = False
    if (not parsed.hostname or parsed.username or parsed.password or parsed.query or parsed.fragment
            or parsed.scheme not in {"http", "https"}):
        raise ValueError("FAB_URL에는 자격증명, 쿼리, 프래그먼트 없이 HTTP(S) 주소를 지정하세요.")
    if authenticated and parsed.scheme == "http" and not loopback:
        raise ValueError("장면 토큰을 전송하는 FAB_URL은 HTTPS 또는 루프백 HTTP 주소여야 합니다.")
    return value.rstrip("/")


class NoCredentialRedirect(HTTPRedirectHandler):
    def redirect_request(self, request, fp, code, msg, headers, newurl):
        # Machine credentials are bound to the configured API endpoint.
        return None


def color_pod(stage, prim, processed):
    """운반하는 Pod의 USD 참조는 유지하고 미완·완료 표시 재질만 적용합니다."""
    from pxr import Gf, Sdf, UsdShade

    path = "/World/FabFlowProcessedPod" if processed else "/World/FabFlowRawPod"
    rgb = (.08, .65, .18) if processed else (.9, .28, .035)
    material = UsdShade.Material.Define(stage, path)
    surface = UsdShade.Shader.Define(stage, path + "/Surface")
    surface.CreateIdAttr("UsdPreviewSurface")
    surface.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*rgb))
    material.CreateSurfaceOutput().ConnectToSource(surface.ConnectableAPI(), "surface")
    UsdShade.MaterialBindingAPI.Apply(prim).Bind(material, bindingStrength=UsdShade.Tokens.strongerThanDescendants)


@dataclass
class Cycle:
    pod: str
    input_port: str
    output_port: str
    output_arm_port: str
    asset: str
    output_pose: tuple
    collisions: list
    began: float
    stage: str = "intake"


class ToolController:
    def __init__(self, hook, config_path, log, stockers=None):
        self.hook, self.log = hook, log
        self.stockers = stockers
        self.scene_id = stockers.scene_id if stockers else uuid4().hex
        self.log(f"Isaac scene_id={self.scene_id}")
        self.lease_until = 0.0
        self.pending_sent = 0.0
        config = json.loads(Path(config_path).read_text(encoding="utf-8"))
        if config.get("map_profile") not in {"dual", "mirror_west"} or not config.get("tools"):
            raise ValueError("실습 장면에서 확인된 투입·배출 포트 쌍이 필요합니다.")
        self.map_profile = config["map_profile"]
        self.tools = config["tools"]
        self.observed = None
        self.placed = {}
        self.hidden = set()
        self.cycles = {}
        self.requests = Queue()
        self.replies = Queue()
        self.pending = None
        self.next_poll = 0.0
        self.retry_after = {}
        self.last_time = None
        self.faulted = False
        self.reported_errors = set()
        # 팔 계획의 실제 정차·포트 키를 관제와 비교한 뒤에만 자동 공급을 엽니다.
        self.ports = {}
        bound_ports = set()
        for tool, ports in self.tools.items():
            if len(ports) != 2:
                raise ValueError(f"{tool}: 투입과 배출에 각각 다른 포트를 지정하세요.")
            self.ports[tool] = []
            for port, value in ports.items():
                station = hook.stations[value["station"]]
                binding = (value["station"], value["arm_port"])
                if binding in bound_ports:
                    raise ValueError(f"같은 물리 포트가 중복 설정되었습니다: {tool}/{port}")
                if value["arm_port"] not in station.nominal or value["arm_port"] not in station.D["picks"]:
                    raise ValueError(f"팔 정차표에 없는 포트: {tool}/{port}")
                bound_ports.add(binding)
                self.ports[tool].append(port)
        token = os.environ.get("FAB_SCENE_TOKEN", "")
        self.headers = {"Content-Type": "application/json"}
        if token:
            if len(token) < 16 or not token.isascii() or any(c.isspace() for c in token):
                raise ValueError("FAB_SCENE_TOKEN은 공백 없이 16자 이상의 ASCII 값이어야 합니다.")
            self.headers["Authorization"] = "Bearer " + token
        self.url = validated_url(os.getenv("FAB_URL", "http://127.0.0.1:8000"), authenticated=bool(token))
        self.opener = build_opener(NoCredentialRedirect())
        Thread(target=self.http_worker, daemon=True).start()

    def remember_unload(self, station, arm_port, asset):
        # 팔 실행기가 오차 기준을 통과한 실제 하역 결과만 재사용합니다.
        self.placed[station, arm_port] = asset

    def http_worker(self):
        while True:
            item = self.requests.get()
            if item is None:
                return
            kind, path, body = item
            try:
                request = Request(self.url + path, data=json.dumps(body).encode(), headers=self.headers)
                with self.opener.open(request, timeout=0.8) as response:
                    self.replies.put((kind, json.load(response), None))
            except (OSError, ValueError, HTTPException) as error:
                self.replies.put((kind, None, str(error)))

    def send(self, key, path, body):
        self.pending = key
        self.pending_sent = monotonic()
        self.requests.put((key, path, body))

    def submit(self, tool, cycle_id, cycle):
        port = cycle.input_port if cycle.stage == "intake" else cycle.output_port
        self.send((tool, cycle_id, cycle.stage), f"/api/control/fleet/tools/{tool}/events",
                  dict(scene_id=self.scene_id, cycle_id=cycle_id, pod=cycle.pod, event=cycle.stage, port=port))

    def note(self, key, message):
        if key not in self.reported_errors:
            self.reported_errors.add(key)
            self.log(message)

    def tick(self, now):
        self.service(now)
        self.apply_scene(now)

    def service(self, now):
        """HTTP queues and reports only; no USD or arm writes."""
        if self.last_time is not None and now < self.last_time:
            self.faulted = True
            self.log("Isaac 시간이 초기화되었습니다. 기존 공정과 실물 Pod 위치 확인 전 이벤트를 중단합니다.")
        self.last_time = now
        wall_now = monotonic()
        try:
            key, data, error = self.replies.get_nowait()
        except Empty:
            pass
        else:
            self.pending = None
            if not self.faulted:
                if error:
                    self.retry_after[key] = wall_now + .5
                    self.note(key, f"공정 통신 재시도: {error}")
                elif key == "poll":
                    if data.get("map_profile") != self.map_profile or data.get("scene_id") != self.scene_id:
                        self.faulted = True
                        self.log("관제와 Isaac의 지도 프로필이 다릅니다. 장면 변경을 중단합니다.")
                        return
                    lease_s = data.get("lease_s")
                    if type(lease_s) not in (int, float) or not 0 < lease_s <= 2.0:
                        self.faulted = True
                        self.log("Isaac 실행 임대가 유효하지 않습니다.")
                        return
                    # Count from request submission, not response arrival, so delayed replies cannot extend a lease.
                    self.lease_until = self.pending_sent + lease_s
                    if self.stockers:
                        self.stockers.receive(data)
                    self.observed = (data["tools"], data["bindings"])
                else:
                    tool, cycle_id, stage = key
                    cycle = self.cycles.get((tool, cycle_id))
                    if cycle:
                        if stage == "intake":
                            cycle.stage = "processing"
                        else:
                            del self.cycles[tool, cycle_id]
                            for phase in ("intake", "ejected"):
                                self.retry_after.pop((tool, cycle_id, phase), None)
                            self.log(f"{tool} 배출 확인: {cycle.pod}/{cycle.output_port}")
        if self.faulted:
            return
        if self.pending is not None:
            return
        for (tool, cycle_id), cycle in list(self.cycles.items()) if self.lease_valid() else []:
            if cycle.stage in {"intake", "ejected"}:
                key = (tool, cycle_id, cycle.stage)
                if wall_now >= self.retry_after.get(key, 0.0):
                    self.submit(tool, cycle_id, cycle)
                    return
        if wall_now >= max(self.next_poll, self.retry_after.get("poll", 0.0)):
            self.next_poll = wall_now + .5
            payload = {"scene_id": self.scene_id, "ports": self.ports, "bindings": self.tools}
            if self.stockers:
                payload["stock"] = self.stockers.payload()
            self.send("poll", "/api/control/fleet/tool-runtime/poll", payload)

    def lease_valid(self):
        return not self.faulted and monotonic() < self.lease_until

    def apply_scene(self, now):
        """Run once after physics/rack sync. Confirmation therefore observes a later physical frame."""
        if not self.lease_valid():
            return
        if self.observed is not None:
            records, bindings = self.observed
            self.observed = None
            self.observe(records, bindings, now)
        if self.stockers:
            self.stockers.tick()
        for (tool, cycle_id), cycle in list(self.cycles.items()):
            if cycle.stage == "processing" and now - cycle.began >= PROCESS_SECONDS:
                if self.unpark(tool, cycle):
                    cycle.stage = "verify"
            elif cycle.stage == "verify":
                # 다음 프레임의 물리 상태를 읽어 같은 Pod가 포트에 실제 놓였는지 확인합니다.
                if self.at_pose(cycle.asset, cycle.output_pose[0]) and self.is_visible(cycle.asset):
                    self.hook.port_assets[cycle.output_arm_port] = cycle.asset
                    cycle.stage = "ejected"
                else:
                    cycle.stage = "blocked"
                    self.note((tool, cycle.pod), f"{tool} 배출 위치 미확인. 회수 지시를 차단합니다.")

    def observe(self, records, bindings, now):
        for tool, record in records.items():
            if not record or record["phase"] != "awaiting_intake":
                continue
            key = (tool, record["cycle_id"])
            if key in self.cycles:
                continue
            intake, output = (bindings[tool][role] for role in ("input", "output"))
            if record["input_port"] != intake["port"]:
                self.note(key, f"{tool} DB의 투입 포트와 확인된 투입 포트가 다릅니다.")
                continue
            station, arm_port = intake["station"], intake["arm_port"]
            asset = self.placed.get((station, arm_port))
            if not asset or self.hook.job is not None or self.hook.queue or self.hook.pending_cycle_completion is not None:
                continue
            # 방금 하역한 같은 Pod가 투입 포트에 놓였고 팔이 접혔는지 물리 상태로 확인합니다.
            nominal, _ = self.hook.stations[station].nominal[arm_port]
            if not self.at_pose(asset, nominal) or not self.is_visible(asset):
                self.note(key, f"{tool} 투입 포트에 해당 Pod를 확인하지 못했습니다.")
                continue
            if not self.hook.pod_is_stowed():
                continue
            output_arm_port = output["arm_port"]
            target, yaw = self.hook.stations[output["station"]].nominal[output_arm_port]
            # 사진은 포트 역할을 지정하고, XYZ와 회전은 배출 포트의 검증된 팔 계획에서 읽습니다.
            from math import cos, sin
            import numpy as np
            pose = (target.copy(), np.array([cos(yaw / 2), 0., 0., sin(yaw / 2)]))
            try:
                collisions = self.park(asset)
            except (RuntimeError, ValueError) as error:
                self.note(key, f"{tool} 인수 보류: {error}")
                continue
            self.placed.pop((station, arm_port))
            self.hook.port_assets.pop(arm_port, None)
            self.cycles[key] = Cycle(record["pod"], intake["port"], output["port"], output_arm_port,
                                     asset, pose, collisions, now)
            self.log(f"{tool} 투입: {record['pod']}")

    def at_pose(self, asset, location):
        from math import dist
        prim = self.hook.world.stage.GetPrimAtPath(f"/World/FOUPs/{asset}")
        return (prim.IsValid() and prim.IsActive() and asset not in self.hook.rack
                and asset not in self.hook.attached
                and dist(self.hook.foups[asset].get_world_pose()[0], location) <= .025)

    def is_visible(self, asset):
        from pxr import UsdGeom
        prim = self.hook.world.stage.GetPrimAtPath(f"/World/FOUPs/{asset}")
        return UsdGeom.Imageable(prim).ComputeVisibility() != UsdGeom.Tokens.invisible

    def park(self, asset):
        from pxr import Usd, UsdGeom, UsdPhysics
        prim = self.hook.world.stage.GetPrimAtPath(f"/World/FOUPs/{asset}")
        if asset in self.hook.rack or asset in self.hook.attached:
            raise ValueError("운반·파지 중인 Pod는 장비가 인수할 수 없습니다.")
        # Equipment owns this detached Pod after placement; do not call the guarded arm mutator.
        UsdPhysics.RigidBodyAPI(prim).CreateKinematicEnabledAttr().Set(True)
        # 가공 중에는 같은 USD Pod를 숨기고 콜라이더도 끕니다. 기존 설정은 배출 때 복원합니다.
        collisions = []
        for part in Usd.PrimRange(prim):
            if part.HasAPI(UsdPhysics.CollisionAPI):
                attribute = UsdPhysics.CollisionAPI(part).CreateCollisionEnabledAttr()
                collisions.append((attribute, attribute.Get()))
                attribute.Set(False)
        UsdGeom.Imageable(prim).MakeInvisible()
        self.hidden.add(asset)
        return collisions

    def unpark(self, tool, cycle):
        from math import dist
        from pxr import UsdGeom
        if self.hook.job is not None or self.hook.queue or self.hook.pending_cycle_completion is not None:
            return False
        for name, obj in self.hook.foups.items():
            if name not in self.hidden and dist(obj.get_world_pose()[0], cycle.output_pose[0]) < .10:
                self.note((tool, cycle.pod, "blocked-port"), f"{tool}의 배출 포트가 비어 있지 않습니다.")
                return False
        stage = self.hook.world.stage
        prim = stage.GetPrimAtPath(f"/World/FOUPs/{cycle.asset}")
        if not prim.IsValid() or not prim.IsActive():
            return False
        color_pod(stage, prim, processed=True)
        self.hook.foups[cycle.asset].set_world_pose(*cycle.output_pose)
        for attribute, enabled in cycle.collisions:
            attribute.Set(enabled)
        UsdGeom.Imageable(prim).MakeVisible()
        self.hidden.remove(cycle.asset)
        return True
