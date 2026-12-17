"""Record the dispatch Worker against the AMR path used by the 3DX demo."""
import json
import math
import os
from pathlib import Path
import subprocess
import sys

import numpy as np


REPO = Path(__file__).resolve().parents[3]
FRONTEND = REPO / "app/frontend"
STEP = 0.05
START = (-3.8, 11.6)
GOAL = (0.65, 11.6)
PATROL_SPOTS = [(-7.0, 10.0), (-8.0, 11.6), (-6.0, 12.2), (-7.0, 13.2)]


def walk_to(worker, goal, time):
    """Reuse dispatch routing and walking speed for one leg of a demo patrol."""
    worker.spots = [(goal, None)]
    worker.until = time
    worker.next_shuffle = math.inf
    worker.update(time, {})
    if worker.mode != "WALK":
        raise RuntimeError(f"No walk to {goal} from {tuple(worker.pos)}")
    frames = []
    for tick in range(1, 601):
        worker.update(time + tick * STEP, {})
        state = "walking" if worker.mode == "WALK" else "idle"
        frames.append([*map(float, worker.pos), worker.parts[0].yaw, state])
        if worker.mode == "INSPECT":
            if math.dist(worker.pos, goal) > .001:
                raise RuntimeError(f"Patrol did not reach {goal}")
            return frames
    raise RuntimeError(f"Patrol did not finish walking to {goal}")


def build_patrols(worker_class):
    patrols = []
    for seed, spot in enumerate(PATROL_SPOTS):
        worker = worker_class("worker_0", np.random.default_rng(seed), start=START, spots=[(spot, None)])
        outbound = walk_to(worker, spot, 0)
        pause = [outbound[-1]] * round(.8 / STEP)
        inbound = walk_to(worker, START, (len(outbound) + len(pause)) * STEP)
        patrols.append([[*START, 0, "idle"], *outbound, *pause, *inbound])
    returning = worker_class("worker_0", np.random.default_rng(25), start=GOAL, spots=[(START, None)])
    return_walk = [[*GOAL, 0, "idle"], *walk_to(returning, START, 0)]
    return patrols, return_walk


def main():
    os.environ.update(FBR_MAP="dual", FBR_WORKER_DODGE="0", FBR_WORKER_INATT="0", FBR_WORKER_GAP="0.5")
    os.environ.pop("FBR_WORKER_SCENE", None)
    sys.path.insert(0, str(REPO / "src/dispatch"))
    from sim.avoid_world import World
    from sim.workers import Worker

    scene = FRONTEND / "public/scene"
    transport = FRONTEND / "src/features/viewer3d/transport.ts"
    route = subprocess.check_output([
        "node", "--input-type=module", "-e", """
          import {readFileSync} from 'node:fs';
          const [transport, programPath, step] = process.argv.slice(1);
          const {createTransport} = await import(transport);
          const program = JSON.parse(readFileSync(programPath, 'utf8'));
          const driveStart = program.pickup.reduce((time, segment) => time + segment.duration, 0);
          const track = createTransport(program);
          const end = driveStart + program.drive.duration + 6;
          const poses = Array.from({length: Math.ceil(end / +step) + 1},
            (_, index) => track.sample(index * +step).pose);
          console.log(JSON.stringify({driveStart, poses}));
        """, transport.as_uri(), str(scene / "transport-demo.json"), str(STEP),
    ], text=True)
    route = json.loads(route)

    worker = Worker("worker_0", np.random.default_rng(21), start=START, spots=[(GOAL, None)], block_prob=0)
    worker.until = route["driveStart"] + 1.75
    worker.next_shuffle = math.inf
    start_index = math.floor(worker.until / STEP)
    frames = []
    yielded = False
    clearance = math.inf
    for index, amr in enumerate(route["poses"]):
        previous = tuple(worker.pos)
        time = index * STEP
        worker.update(time, {"amr_1": amr})
        clearance = min(clearance, World.clearance(World, worker.boxes(time)[0], worker._rbox(amr)))
        if index < start_index:
            continue
        x, y = worker.pos
        moved = math.dist(previous, worker.pos)
        if getattr(worker, "yield_s", 0) > 0 or worker.blocked_s > 0:
            state = "yielding"
            yielded = True
        elif moved > 1e-5:
            state = "resumed" if yielded else "walking"
        else:
            state = "idle"
        frames.append([x, y, worker.parts[0].yaw, state])
        if yielded and worker.mode == "INSPECT":
            break

    phases = [frame[-1] for frame in frames]
    sequence = [phase for index, phase in enumerate(phases) if not index or phase != phases[index - 1]]
    if sequence != ["idle", "walking", "yielding", "resumed", "idle"] or clearance < .3:
        raise RuntimeError(f"Invalid worker crossing: {sequence}, AMR clearance {clearance:.2f} m")
    patrols, return_walk = build_patrols(Worker)
    crossing_start = round(start_index * STEP, 4)
    if max(map(len, [*patrols, return_walk])) * STEP >= crossing_start:
        raise RuntimeError("The worker must be able to return before the AMR crossing starts")

    def pack(track):
        return [[round(x, 4), round(y, 4), round(yaw, 4), state] for x, y, yaw, state in track]

    data = {"step": STEP, "crossingStart": crossing_start, "crossing": pack(frames),
            "patrols": [pack(patrol) for patrol in patrols], "returnWalk": pack(return_walk)}
    (scene / "worker-demo.json").write_text(json.dumps(data, separators=(",", ":")) + "\n")
    print(f"Worker waited {(phases.count('yielding') * STEP):.2f} s with {clearance:.2f} m minimum AMR clearance")


if __name__ == "__main__":
    main()
