"""주행 깊이 카메라(앞뒤 중앙 2개/대: camera_front · camera_rear) — Isaac 에서 그려 fbr_nav 로 발행 (2026-12-15).

팀 메카넘 런타임은 라이다 2개만 발행하고(native_lidar: camera_streaming=excluded), 옛 카메라 발행기(ros2_io)는
메카넘이면 멈춘다 → fbr_nav 가 구독하는 /<ns>/<cam>/depth/image_raw 가 Isaac 에선 비어 있었다.
여기서 에셋에 이미 있는 깊이 카메라 프림(sensors.json streams.depth.camera_prim)에 렌더 프로덕트를 붙여
distance_to_image_plane(광학축 Z, m) 을 32FC1 로 발행한다. 팀 원본은 안 고친다.

  - 해상도: 기본 320x180 (에셋 640x360 의 절반, 같은 화각). fbr_nav 는 받은 크기에 맞춰 K 를 줄여 씀.
  - 주기: 기본 10 Hz (시뮬 시간). 에셋 표기 15 Hz 보다 낮춤 — 장애물 지도 갱신엔 충분, 렌더 부하 절약.
  - 전원: sensor_power 의 '주행 센서' 묶음에 들어감 → 충전 대기 차는 끄고, 운행 투입 때 켬.
"""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np


class NavCameras:
    def __init__(self, node, rid, robot_prim, sensors_json: Path, res=(320, 180), hz=10.0, log=print):
        import omni.replicator.core as rep
        from sensor_msgs.msg import Image
        from rclpy.qos import qos_profile_sensor_data
        self.Image, self.rid, self.hz, self.log = Image, rid, float(hz), log
        self.cams = []                  # (id, frame, annotator, render product, publisher)
        self.handles = []
        self.on = True
        self.last = -1e9
        self.sent = 0
        spec = json.loads(Path(sensors_json).read_text())
        for c in spec["cameras"]:
            d = c.get("streams", {}).get("depth")
            if not d or not d.get("camera_prim", "").startswith("/FABMOVER"):
                continue
            path = robot_prim + d["camera_prim"][len("/FABMOVER"):]
            rp = rep.create.render_product(path, tuple(int(v) for v in res))
            an = rep.AnnotatorRegistry.get_annotator("distance_to_image_plane")
            an.attach(rp)
            pub = node.create_publisher(Image, f"/{rid}/{c['id']}/depth/image_raw", qos_profile_sensor_data)
            self.cams.append((c["id"], f"{rid}/{d['frame']}", an, rp, pub))
            self.handles.append(rp)
        log(f"[주행 카메라] {rid}: {[c[0] for c in self.cams]} {res[0]}x{res[1]} {hz:g} Hz")

    def tick(self, t, on=True):
        self.on = on
        if not on or t - self.last < 1.0 / self.hz:
            return
        self.last = t
        for cid, frame, an, _rp, pub in self.cams:
            z = np.asarray(an.get_data())
            if z.size == 0 or z.ndim < 2:
                continue
            z = np.ascontiguousarray(z.reshape(z.shape[0], z.shape[1]), dtype=np.float32).copy()
            z[~np.isfinite(z) | (z <= 0)] = np.nan
            m = self.Image()
            m.header.stamp.sec = int(t)
            m.header.stamp.nanosec = int((t - int(t)) * 1e9)
            m.header.frame_id = frame
            m.height, m.width = int(z.shape[0]), int(z.shape[1])
            m.encoding, m.is_bigendian, m.step = "32FC1", 0, int(z.shape[1] * 4)
            m.data = z.tobytes()
            pub.publish(m)
            self.sent += 1
