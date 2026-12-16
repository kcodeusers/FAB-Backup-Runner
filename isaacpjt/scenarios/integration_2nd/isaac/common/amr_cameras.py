"""AMR 차체 카메라(D455) 켜기: 통합 구성에서 주행 중 계속 그려지는 카메라의 부하를 재기 위한 것 (2026-12-15)

    팀 에셋 config/sensors.json 의 카메라(id · 색/깊이 프림 · 640 x 360 · 15 Hz)를 로봇마다 렌더 대상으로 만듦.
    영상은 쓰지 않고 '그려지고 읽히는' 비용만 냄: 주기(hz)에 맞는 장에서만 그리기를 켜고, read 이면 그 장의 배열을 CPU 로 읽어 옴(ROS 로 내보낼 때의 복사 흉내)
    node 를 주면 깊이를 통합 쪽과 같은 토픽(/<로봇>/<카메라>/depth/image_raw, 32FC1)으로 발행까지 함 (FBR-final_1215 nav_cameras.py 와 같은 형식)
    통합 쪽 구성 = 카메라 4대 전부 · 깊이만 · 320 x 180 · 10 Hz  ->  FAB_AMR_CAMS=all FAB_AMR_CAM_STREAMS=depth FAB_AMR_CAM_RES=320x180 FAB_AMR_CAM_HZ=10
"""
import json
from pathlib import Path


class AmrCameras:
    def __init__(self, team_root, robots, cam_ids, streams=("color", "depth"), hz=15.0, read=True, render_hz=60.0, log=print, res=None, node=None, names=None,
                 tiled=""):
        """tiled: "1" = 깊이 카메라 전부를 큰 그림 한 장으로 묶어 한 번에 그리고 한 번에 읽음 (프레임 줄이기 3, 2026-12-15)
                  "check" = 묶은 것과 따로 그린 것을 같이 만들어, 묶음의 칸 순서가 카메라 순서와 맞는지 기록 (확인용, 느림)"""
        import omni.replicator.core as rep
        spec = json.loads((Path(team_root) / "isaacpjt/amr_arm/config/sensors.json").read_text())
        cams = {c["id"]: c for c in spec["cameras"]}
        self.items = []                 # (렌더 대상, 어노테이터, 발행기 또는 None, frame)
        if list(cam_ids) == ["all"]:                                  # 차체 카메라 전부 = 요청한 종류(색 · 깊이)를 다 가진 것 (손목 Gemini2 는 빠짐)
            cam_ids = sorted(k for k, c in cams.items() if all(x in c.get("streams", {}) for x in streams))
        self.node, self.sent = node, 0
        if node is not None:
            from rclpy.qos import qos_profile_sensor_data
            from sensor_msgs.msg import Image
            self.Image = Image
        self.tiled, self.tile_rp, self.tile_an, self.tiles, self.log, self.checked = tiled, None, None, [], log, 0
        if tiled and list(streams) != ["depth"]:
            raise SystemExit("타일 묶기는 깊이만 (FAB_AMR_CAM_STREAMS=depth)")
        if tiled:
            paths = []
            for prim in robots:
                for cid in cam_ids:
                    st = cams[cid]["streams"]["depth"]
                    rid = (names or {}).get(prim)
                    pub = (node.create_publisher(Image, f"/{rid}/{cid}/depth/image_raw", qos_profile_sensor_data)
                           if node is not None and rid else None)
                    paths.append(st["camera_prim"].replace("/FABMOVER", prim, 1))
                    self.tiles.append((pub, f"{rid}/{st.get('frame', cid)}"))
            self.tw, self.th = tuple(res or cams[cam_ids[0]]["streams"]["depth"]["resolution"])
            self.cols = int(-(-len(paths) ** 0.5 // 1))                      # 묶음 그림은 ceil(sqrt(n)) 칸 x ceil(sqrt(n)) 줄
            self.tile_rp = rep.create.render_product_tiled(cameras=paths, tile_resolution=(self.tw, self.th))
            # Isaac 자체 코드(isaacsim.sensors.camera camera_view.py)와 같은 방식: GPU 어노테이터를 렌더 대상의 경로에 붙임
            # (처음엔 CPU 어노테이터를 객체에 붙였더니 그림이 계속 비어 있었음 - cause_tile_check2, 2026-12-15)
            self.tile_an = rep.AnnotatorRegistry.get_annotator("distance_to_image_plane", device="cuda", do_array_copy=False)
            self.tile_an.attach(self.tile_rp.path)
            self.rows = round(len(paths) ** 0.5)                              # Isaac 배치: 줄 = round(sqrt(n)), 칸 = ceil(n / 줄)
            self.cols = (len(paths) + self.rows - 1) // self.rows
            log(f"[AMR 카메라] 타일 묶음: 카메라 {len(paths)}대 -> 그림 1장 ({self.cols} 칸, 칸 {self.tw}x{self.th})")
        for prim in (robots if tiled != "1" else []):
            for cid in cam_ids:
                if cid not in cams:
                    raise SystemExit(f"AMR 카메라 이름 없음: {cid} (있는 것 {sorted(cams)})")
                for s in streams:
                    st = cams[cid]["streams"][s]
                    path = st["camera_prim"].replace("/FABMOVER", prim, 1)
                    rp = rep.create.render_product(path, tuple(res or st["resolution"]))
                    an = rep.AnnotatorRegistry.get_annotator("rgb" if s == "color" else "distance_to_image_plane")
                    an.attach(rp)
                    rid = (names or {}).get(prim)
                    pub = (node.create_publisher(Image, f"/{rid}/{cid}/depth/image_raw", qos_profile_sensor_data)
                           if node is not None and rid and s == "depth" else None)
                    self.items.append((rp, an, pub, f"{rid}/{st.get('frame', cid)}"))
        self.every = max(1, round(render_hz / hz)) if hz > 0 else 1     # 몇 장마다 한 번 그릴지
        self.read, self.k, self.on, self.bytes = read, 0, True, 0
        log(f"[AMR 카메라] 로봇 {len(robots)}대 x 카메라 {list(cam_ids)} x {list(streams)} = 렌더 대상 {len(self.items)}개, "
            f"{tuple(res) if res else '에셋 해상도'}, {hz:.0f} Hz ({self.every}장마다), 읽기 {'함' if read else '안 함'}, 발행 {'함' if node is not None else '안 함'}")

    def _set(self, want):
        if want != self.on:
            for rp, *_ in self.items:
                rp.hydra_texture.set_updates_enabled(want)
            if self.tile_rp is not None:
                getattr(self.tile_rp, "hydra_texture", self.tile_rp).set_updates_enabled(want)
            self.on = want

    def _send(self, pub, frame, d):
        import numpy as np
        z = np.ascontiguousarray(np.asarray(d).reshape(d.shape[0], d.shape[1]), dtype=np.float32).copy()
        z[~np.isfinite(z) | (z <= 0)] = np.nan
        m = self.Image()
        t = self.node.get_clock().now().nanoseconds
        m.header.stamp.sec, m.header.stamp.nanosec = int(t // 10 ** 9), int(t % 10 ** 9)
        m.header.frame_id = frame
        m.height, m.width = int(z.shape[0]), int(z.shape[1])
        m.encoding, m.is_bigendian, m.step = "32FC1", 0, int(z.shape[1] * 4)
        m.data = z.tobytes()
        pub.publish(m)
        self.sent += 1

    def _tiles(self):
        """묶음 그림 한 장을 읽어 칸별로 나눔 (칸 순서 = 카메라를 넣은 순서, 왼쪽 위부터 줄 단위)"""
        import numpy as np
        d = self.tile_an.get_data(device="cpu")
        if hasattr(d, "numpy"):
            d = d.numpy()
        d = np.asarray(d)
        if getattr(d, "size", 0) == 0 or d.ndim < 2:
            self.empty = getattr(self, "empty", 0) + 1
            if self.empty in (3, 30):
                self.log(f"[AMR 카메라] 타일 그림이 비어 있음 ({self.empty}번째): {type(d).__name__} {getattr(d, 'shape', None)}")
            return []
        if not getattr(self, "said", False):
            self.said = True
            self.log(f"[AMR 카메라] 타일 그림 크기 {d.shape} (기대 ({self.th * self.rows}, {self.tw * self.cols}))")
        d = np.asarray(d).reshape(d.shape[0], d.shape[1])
        self.bytes += d.nbytes
        out = []
        for i in range(len(self.tiles)):
            r, c = divmod(i, self.cols)
            out.append(d[r * self.th:(r + 1) * self.th, c * self.tw:(c + 1) * self.tw])
        return out

    def _check(self, tiles):
        """칸 i 가 정말 카메라 i 인지: 따로 그린 같은 카메라 그림과 비교 (가장 비슷한 카메라 번호를 기록)"""
        import numpy as np
        singles = [np.nan_to_num(np.asarray(an.get_data(), dtype=np.float32), nan=0.0, posinf=0.0) for _, an, _, _ in self.items]
        if any(x.size == 0 for x in singles) or len(singles) != len(tiles):
            self.miss = getattr(self, "miss", 0) + 1
            if self.miss in (1, 20):
                self.log(f"[AMR 카메라] 타일 순서 확인 못 함: 따로 그린 것 {[x.shape for x in singles]}, 칸 {[np.asarray(t).shape for t in tiles]}")
            return
        best = []
        for t in tiles:
            t = np.nan_to_num(np.asarray(t, dtype=np.float32), nan=0.0, posinf=0.0)
            err = [float(np.abs(t - x.reshape(t.shape)).mean()) if x.size == t.size else 9e9 for x in singles]
            best.append((int(np.argmin(err)), round(min(err), 4)))
        self.checked += 1
        if self.checked in (5, 30, 100):
            ok = all(b[0] == i for i, b in enumerate(best))
            self.log(f"[AMR 카메라] 타일 순서 확인 {'맞음' if ok else '안 맞음'}: 칸별 (가장 비슷한 카메라, 평균 차 m) {best}")

    def frame(self):
        """화면 한 장마다 한 번 (그리기 전에). 지난 장이 그린 장이었으면 읽고, 이번 장을 그릴지 정함"""
        import os
        # FAB_AMR_CAM_GATE=0 (2026-12-16): 카메라를 켰다 껐다 하지 않고 계속 그리되, 읽기 · 발행만 정해진 주기로.
        # n_prof: 켜고 끄기(set_updates_enabled) 한 번에 2.1 ms, 한 장에 평균 4번 = 9 ms 로 내 팔 처리의 3/4 를 차지했음
        gate = os.environ.get("FAB_AMR_CAM_GATE", "1") != "0"
        due = self.on if gate else (self.k - 1) % self.every == 0
        if not due:
            pass
        elif self.read and self.on and self.k and self.tile_an is not None:
            tiles = self._tiles()
            for (pub, frame), d in zip(self.tiles, tiles):
                if pub is not None:
                    self._send(pub, frame, d)
            if self.tiled == "check" and tiles:
                self._check(tiles)
        elif self.read and self.on and self.k:
            import numpy as np
            for _, an, pub, frame in self.items:
                d = an.get_data()
                self.bytes += getattr(d, "nbytes", 0)
                if pub is None or getattr(d, "size", 0) == 0 or d.ndim < 2:
                    continue
                z = np.ascontiguousarray(np.asarray(d).reshape(d.shape[0], d.shape[1]), dtype=np.float32).copy()
                z[~np.isfinite(z) | (z <= 0)] = np.nan
                m = self.Image()
                t = self.node.get_clock().now().nanoseconds
                m.header.stamp.sec, m.header.stamp.nanosec = int(t // 10 ** 9), int(t % 10 ** 9)
                m.header.frame_id = frame
                m.height, m.width = int(z.shape[0]), int(z.shape[1])
                m.encoding, m.is_bigendian, m.step = "32FC1", 0, int(z.shape[1] * 4)
                m.data = z.tobytes()
                pub.publish(m)
                self.sent += 1
        self._set(self.k % self.every == 0 if gate else True)
        self.k += 1
