"""Isaac 물리 프레임에서 스토커 재고 편집 요청을 적용하고 실제 장면 결과를 확인합니다."""
from hashlib import sha256
from math import atan2, cos, dist, sin
import os
from uuid import uuid4

from fab_tool_cycle import color_pod


class StockerScene:
    def __init__(self, hook, asset_path, robot_roots, storage_slots=None):
        self.hook = hook
        self.asset_path = asset_path
        self.arm_link_roots = [f"{root}/Manipulator/links" for root in robot_roots]
        self.scene_id = uuid4().hex
        self.station_signature = os.getenv("FAB_STATION_TABLE_SHA256")
        self.nominal = {name: {port: station.nominal[port] for port in station.D["picks"] if port in station.nominal}
                        for name, station in hook.stations.items()}
        if storage_slots:
            self.add_storage_slots(storage_slots)
        self.slots = {name: list(ports) for name, ports in self.nominal.items()}
        self.command = None
        self.verify = None
        self.result = None
        self.pod_ids = {}
        self.restore = None
        self.restore_spawned = None
        self.restore_result = None

    def add_storage_slots(self, storage_slots):
        import numpy as np
        from pxr import Gf, UsdGeom

        stage = self.hook.world.stage
        cache = UsdGeom.XformCache()
        for facility, paths in storage_slots.items():
            nominal = self.nominal.setdefault(facility, {})
            for path in paths:
                prim = stage.GetPrimAtPath(path)
                if not prim.IsValid() or not prim.IsActive() or not UsdGeom.Xformable(prim):
                    raise ValueError(f"Isaac 장면에 보관 칸이 없습니다: {path}")
                matrix = cache.GetLocalToWorldTransform(prim)
                # Match the 4 mm seating offset of the existing shelf plans.
                position = np.array(matrix.ExtractTranslation()) + [0.0, 0.0, 0.004]
                axis = matrix.TransformDir(Gf.Vec3d(1.0, 0.0, 0.0))
                nominal[path] = position, atan2(axis[1], axis[0])

    def payload(self):
        racks = {arm.amr: {name: [slot.removeprefix("RACK_") for slot in station.slots if slot.startswith("RACK_")]
                           for name, station in arm.stations.items() if station.slots}
                 for arm in self.hook.fleet_arms if getattr(arm, "ready", False) and hasattr(arm, "restore_rack_pose")}
        return {"scene_id": self.scene_id, "slots": self.slots, "result": self.result,
                "restore_capable": True, "restore_result": self.restore_result,
                "station_signature": self.station_signature, "rack_slots": racks}

    def receive(self, reply):
        if self.restore_result and reply.get("stock_restore_ack") == self.restore_result["id"]:
            self.restore = self.restore_spawned = self.restore_result = None
        restore = reply.get("stock_restore")
        if restore:
            if restore["scene_id"] != self.scene_id or (self.restore and self.restore != restore):
                raise ValueError("현재 장면의 재고 복원 요청과 다릅니다.")
            self.restore = restore
        if self.result and reply.get("stock_ack") == self.result["id"]:
            self.command = self.result = None
        if self.command is None:
            command = reply.get("stock_edit")
            if command and command.get("scene_id") != self.scene_id:
                raise ValueError("다른 Isaac 장면의 편집 명령입니다.")
            self.command = command

    def finish(self, ok, reason="", observed_pod=None):
        self.result = {"id": self.command["id"], "ok": ok, "reason": reason}
        if observed_pod is not None:
            self.result["observed_pod"] = observed_pod
        self.verify = None

    def tick(self):
        if not self.hook.tool_controller.lease_valid():
            return
        if self.restore:
            if not self.restore_result and all(arm.arm_idle() for arm in self.hook.fleet_arms):
                self.restore_scene()
            return
        if not self.command or self.result:
            return
        if self.verify is not None:
            self.confirm_scene()
        elif all(arm.arm_idle() for arm in self.hook.fleet_arms):
            self.edit_scene()

    def edit_scene(self):
        edit = self.command
        port = edit["arm_port"]
        position, yaw = self.nominal[edit["station"]][port]
        if edit["action"] == "add":
            asset = "FabStock_" + edit["id"]
            # 재전송으로 이미 만든 동일 요청의 prim을 다른 Pod로 오인하거나 중복 생성하지 않습니다.
            nearby = any(name != asset and dist(obj.get_world_pose()[0], position) <= .10
                         for name, obj in self.hook.foups.items() if name not in self.hook.tool_controller.hidden)
            if nearby:
                self.finish(False, "Isaac 장면에서 해당 스토커 칸이 이미 차 있습니다.")
                return
            try:
                self.spawn(asset, position, yaw, edit["facility"].startswith("d"))
            except (RuntimeError, ValueError) as error:
                self.discard_spawn(asset)
                self.finish(False, f"Isaac Pod 생성 실패: {str(error)[:190]}")
                return
        elif edit["action"] == "register":
            try:
                asset = self.slot_asset(position)
            except ValueError as error:
                self.finish(False, str(error))
                return
            observed = self.pod_ids.get(asset, asset)
            if observed != edit["pod"]:
                self.finish(False, f"등록 ID {edit['pod']} · 장면 ID {observed or '빈 칸'}"[:250])
                return
        elif edit["action"] == "remove":
            asset = self.hook.port_assets.get(port)
            if (asset is None or self.hook.asset_in_use(asset)
                    or asset in self.hook.tool_controller.hidden or not self.at_slot(asset, position)):
                self.finish(False, "Isaac 장면에서 해당 칸의 Pod를 확인할 수 없습니다.")
                return
            self.hook.world.stage.GetPrimAtPath(self.path(asset)).SetActive(False)
        else:
            self.finish(False, "지원하지 않는 재고 명령입니다.")
            return
        self.verify = asset, port, position

    def visible_positions(self):
        controller = self.hook.tool_controller
        stage = self.hook.world.stage
        positions = {}
        for asset, obj in self.hook.foups.items():
            prim = stage.GetPrimAtPath(self.path(asset))
            if prim.IsValid() and prim.IsActive() and controller.is_visible(asset):
                positions[asset] = obj.get_world_pose()[0]
        return positions

    def slot_asset(self, position, positions=None):
        if positions is None:
            positions = self.visible_positions()
        nearby = [asset for asset, actual in positions.items() if dist(actual, position) <= .10]
        if len(nearby) > 1 or (nearby and not self.at_slot(nearby[0], position)):
            raise ValueError("재고 칸에서 하나의 Pod와 정확한 위치를 확인할 수 없습니다.")
        return nearby[0] if nearby else None

    def restore_scene(self):
        observed, ports = {}, {}
        observed_racks, racks = {}, {}
        try:
            positions = self.visible_positions()
            for slot in self.restore["slots"]:
                station, port, pod = slot["station"], slot["arm_port"], slot["pod"]
                if port in ports:
                    raise ValueError(f"Isaac 복원 계획에서 팔 작업 칸 이름이 중복됩니다: {station}/{port}")
                if port not in self.slots.get(station, ()):
                    raise ValueError(f"Isaac 복원 칸이 없습니다: {station}/{port}")
                position, yaw = self.nominal[station][port]
                asset = self.slot_asset(position, positions)
                actual = self.pod_ids.get(asset, asset)
                observed.setdefault(station, {})[port] = actual
                ports[port] = (asset, position, yaw, slot)
                if actual != pod and (asset is not None or self.restore_spawned is not None):
                    raise ValueError(f"{station}/{port} · DB {pod or '빈 칸'} · 장면 {actual or '빈 칸'}")

            if self.restore.get("racks"):
                arms = {arm.amr: arm for arm in self.hook.fleet_arms}
                for slot in self.restore["racks"]:
                    amr, rack, pod = slot["amr"], slot["rack"], slot["pod"]
                    arm = arms.get(amr)
                    if arm is None or (amr, rack) in racks:
                        raise ValueError(f"복원할 AMR 랙을 확인하세요: {amr}/{rack}")
                    if not arm.restore_rack_ready():
                        return
                    pose = arm.restore_rack_pose(slot["station"], rack)
                    nearby = [name for name, position in positions.items() if dist(position, pose[:3, 3]) <= .10]
                    registered = arm.rack_slots.get(f"RACK_{rack}")
                    if nearby != ([registered] if registered is not None else []) or (registered is not None and (
                            registered not in arm.rack or not arm.payload_pose_matches(registered, pose))):
                        raise ValueError(f"{amr}/{rack}의 랙 점유와 Pod 위치가 다릅니다.")
                    asset = registered
                    actual = self.pod_ids.get(asset, asset)
                    if actual != pod and (asset is not None or self.restore_spawned is not None):
                        raise ValueError(f"{amr}/{rack} · DB {pod} · 장면 {actual or '빈 칸'}")
                    observed_racks.setdefault(amr, {})[rack] = actual
                    racks[amr, rack] = (arm, asset, pose, slot)

            if self.restore_spawned is None:
                # Validate the whole plan before placing any Pod. Verify on the next physics frame.
                self.restore_spawned = []
                for asset, position, yaw, slot in ports.values():
                    pod = slot["pod"]
                    if pod is None or asset is not None:
                        continue
                    self.spawn_for_restore(slot, position, yaw)
                for arm, asset, pose, slot in racks.values():
                    if asset is None:
                        yaw = atan2(pose[1, 0], pose[0, 0])
                        asset = self.spawn_for_restore(slot, pose[:3, 3], yaw)
                        arm.place_restored_rack_pod(asset, slot["rack"], pose)
                return
            for port, (asset, _, _, _) in ports.items():
                if asset is None:
                    self.hook.port_assets.pop(port, None)
                else:
                    self.hook.port_assets[port] = asset
            reason = ""
        except (KeyError, RuntimeError, ValueError) as error:
            for asset in self.restore_spawned or ():
                self.discard_spawn(asset)
            reason = str(error)[:250]
        self.restore_result = {"id": self.restore["id"], "observed": observed, "reason": reason}
        if self.restore.get("racks"):
            self.restore_result["observed_racks"] = {amr: {rack: pod for rack, pod in slots.items() if pod is not None}
                                                    for amr, slots in observed_racks.items()}

    def spawn_for_restore(self, slot, position, yaw):
        pod = slot["pod"]
        if any(self.pod_ids.get(name, name) == pod for name in self.hook.foups):
            raise ValueError(f"복원할 Pod가 다른 위치에 이미 있습니다: {pod}")
        asset = "FabRestore_" + sha256(pod.encode()).hexdigest()
        self.restore_spawned.append(asset)
        self.spawn(asset, position, yaw, slot["processed"])
        self.pod_ids[asset] = pod
        return asset

    @staticmethod
    def path(asset):
        return f"/World/FOUPs/{asset}"

    def at_slot(self, asset, position):
        return asset in self.hook.foups and self.hook.tool_controller.at_pose(asset, position)

    def spawn(self, asset, position, yaw, processed):
        from isaacsim.core.prims import SingleXFormPrim
        from isaacsim.core.utils.stage import add_reference_to_stage
        from pxr import UsdPhysics
        import numpy as np

        stage = self.hook.world.stage
        path = self.path(asset)
        if not stage.GetPrimAtPath(path).IsValid():
            add_reference_to_stage(str(self.asset_path), path)
        prim = stage.GetPrimAtPath(path)
        links = [link for root in self.arm_link_roots for link in stage.GetPrimAtPath(root).GetChildren()]
        UsdPhysics.FilteredPairsAPI.Apply(prim).CreateFilteredPairsRel().SetTargets([link.GetPath() for link in links])
        obj = SingleXFormPrim(path, position=position + np.array([0., 0., .001]),
                              orientation=np.array([cos(yaw / 2), 0., 0., sin(yaw / 2)]))
        self.hook.foups[asset] = obj
        color_pod(stage, prim, processed)

    def discard_spawn(self, asset):
        prim = self.hook.world.stage.GetPrimAtPath(self.path(asset))
        if prim.IsValid():
            prim.SetActive(False)
        self.hook.foups.pop(asset, None)
        self.pod_ids.pop(asset, None)
        for arm in self.hook.fleet_arms:
            if hasattr(arm, "rack"):
                arm.rack.pop(asset, None)
                arm.rack_slots = {slot: name for slot, name in arm.rack_slots.items() if name != asset}

    def confirm_scene(self):
        asset, port, position = self.verify
        action = self.command["action"]
        if action in {"add", "register"}:
            if not self.at_slot(asset, position) or not self.hook.tool_controller.is_visible(asset):
                # 실패 응답 전에 이 요청으로 생성한 Pod를 되돌려 DB와 장면의 상태를 유지합니다.
                if action == "add":
                    self.discard_spawn(asset)
                self.finish(False, "지정한 칸의 Pod 위치를 확인하지 못했습니다.")
                return
            self.hook.port_assets[port] = asset
            pod = self.command["pod"]
            self.pod_ids[asset] = pod
            if action == "register" and self.command["facility"] in self.hook.tool_controller.ports:
                self.hook.tool_controller.remember_unload(self.command["station"], port, asset, self.hook)
            self.finish(True, observed_pod=pod)
        else:
            prim = self.hook.world.stage.GetPrimAtPath(self.path(asset))
            if prim.IsValid() and prim.IsActive():
                self.finish(False, "Isaac 장면에서 Pod 제거를 확인하지 못했습니다.")
                return
            self.hook.port_assets.pop(port, None)
            self.hook.foups.pop(asset, None)
            self.pod_ids.pop(asset, None)
            for station in self.hook.stations.values():
                if asset in station.exe.present:
                    station.exe.present.remove(asset)
            self.finish(True)
