"""Isaac 물리 프레임에서 스토커 재고 편집 요청을 적용하고 실제 장면 결과를 확인합니다."""
from math import cos, dist, sin
from uuid import uuid4

from fab_tool_cycle import color_pod


class StockerScene:
    def __init__(self, hook, asset_path, robot_roots):
        self.hook = hook
        self.asset_path = asset_path
        self.arm_link_roots = [f"{root}/Manipulator/links" for root in robot_roots]
        self.scene_id = uuid4().hex
        self.slots = {name: [port for port in station.D["picks"] if port in station.nominal]
                      for name, station in hook.stations.items()}
        self.command = None
        self.verify = None
        self.result = None

    def payload(self):
        return {"scene_id": self.scene_id, "slots": self.slots, "result": self.result}

    def receive(self, reply):
        if self.result and reply.get("stock_ack") == self.result["id"]:
            self.command = self.result = None
        if self.command is None:
            command = reply.get("stock_edit")
            if command and command.get("scene_id") != self.scene_id:
                raise ValueError("다른 Isaac 장면의 편집 명령입니다.")
            self.command = command

    def finish(self, ok, reason=""):
        self.result = {"id": self.command["id"], "ok": ok, "reason": reason}
        self.verify = None

    def tick(self):
        if not self.hook.tool_controller.lease_valid() or not self.command or self.result:
            return
        if self.verify is not None:
            self.confirm_scene()
        elif all(arm.arm_idle() for arm in self.hook.fleet_arms):
            self.edit_scene()

    def edit_scene(self):
        edit = self.command
        port = edit["arm_port"]
        position, yaw = self.hook.stations[edit["station"]].nominal[port]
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
        else:
            asset = self.hook.port_assets.get(port)
            if (asset is None or self.hook.asset_in_use(asset)
                    or asset in self.hook.tool_controller.hidden or not self.at_slot(asset, position)):
                self.finish(False, "Isaac 장면에서 해당 칸의 Pod를 확인할 수 없습니다.")
                return
            self.hook.world.stage.GetPrimAtPath(self.path(asset)).SetActive(False)
        self.verify = asset, port, position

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

    def confirm_scene(self):
        asset, port, position = self.verify
        if self.command["action"] == "add":
            if not self.at_slot(asset, position) or not self.hook.tool_controller.is_visible(asset):
                # 실패 응답 전에 이 요청으로 생성한 Pod를 되돌려 DB와 장면의 상태를 유지합니다.
                self.discard_spawn(asset)
                self.finish(False, "생성한 Pod가 지정된 스토커 칸에 있는지 확인하지 못했습니다.")
                return
            self.hook.port_assets[port] = asset
        else:
            prim = self.hook.world.stage.GetPrimAtPath(self.path(asset))
            if prim.IsValid() and prim.IsActive():
                self.finish(False, "Isaac 장면에서 Pod 제거를 확인하지 못했습니다.")
                return
            self.hook.port_assets.pop(port, None)
            self.hook.foups.pop(asset, None)
            for station in self.hook.stations.values():
                if asset in station.exe.present:
                    station.exe.present.remove(asset)
        self.finish(True)
