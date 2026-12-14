"""Controller: Replicator 출력(2D 박스 · 깊이) -> YOLO 라벨 줄 · 깊이(mm) 로 바꾸는 판단 (화면 밖으로 잘린 작은 박스 버림)"""
import numpy as np
from isaacsim.core.api.controllers import BaseController

CLASSES = ("POD", "CASSETTE", "FOREIGN")


class ShelfLabelController(BaseController):
    MIN_AREA_PX = 1500

    def __init__(self, img=640, name="shelf_label_controller"):
        super().__init__(name=name)
        self.img = img

    def forward(self, bbox_out, depth_m):
        data, id2 = bbox_out["data"], bbox_out["info"]["idToLabels"]
        lines = []
        for b in data:
            lab = id2.get(str(b["semanticId"]), id2.get(b["semanticId"], {})).get("class", "").upper()
            if lab not in CLASSES:
                continue
            x0, y0, x1, y1 = (float(b[k]) for k in ("x_min", "y_min", "x_max", "y_max"))
            if (x1 - x0) * (y1 - y0) < self.MIN_AREA_PX:
                continue
            n = self.img
            lines.append(f"{CLASSES.index(lab)} {(x0 + x1) / 2 / n:.5f} {(y0 + y1) / 2 / n:.5f} {(x1 - x0) / n:.5f} {(y1 - y0) / n:.5f}")
        dep = np.nan_to_num(np.asarray(depth_m, np.float32) * 1000.0, nan=0.0, posinf=0.0)
        return lines, dep.astype(np.float16)
