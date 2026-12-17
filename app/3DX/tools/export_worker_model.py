"""Export the cleanroom worker built by the Isaac obstacle spawner."""
import os
import sys

import numpy as np
from pxr import Usd

from export_assets import MODELS, REPO, read_scene, write_glb


def main():
    os.environ.update(FBR_MAP="dual", FBR_SUIT="1")
    sys.path.insert(0, str(REPO / "src/dispatch"))
    from isaac_control.isaac_nav import ObstacleSpawner
    from sim.workers import Worker

    worker = Worker("worker0", np.random.default_rng(0), start=(0, 0), spots=[((0, 0), None)])
    stage = Usd.Stage.CreateInMemory()
    spawner = ObstacleSpawner(stage, [worker])
    spawner.update(0)
    floor_ring = f"{spawner.ROOT}/demo_{worker.name}_suit/floor_ring"
    batches = read_scene(
        stage, lambda path: path.rsplit("/", 1)[-1], .0001, exclude_root=floor_ring, round_shapes=True,
    )
    write_glb(MODELS / "worker.glb", batches)


if __name__ == "__main__":
    main()
