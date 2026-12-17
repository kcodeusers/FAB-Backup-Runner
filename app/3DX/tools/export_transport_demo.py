"""Export the repository's S1 Slot_5 to tool3 LP1 playback and a preview route."""
from heapq import heappop, heappush
from itertools import pairwise
import argparse
import json
import math
from pathlib import Path
import pickle

import numpy as np
import yaml

BASE = Path(__file__).resolve().parents[1]
SCENE = BASE.parent / "frontend" / "public" / "scene"
PLAN_DIR = "isaacpjt/scenarios/integration_2nd/runs/stations_dual_home"
PROFILE = "src/navigation/tests/config/dual_tool3_s1_one_foup.json"
MAP = "isaacpjt/fab_scene/maps/fabmover_map_dual.yaml"


class Segment:
    """Data-only representation of the arm planner Segment."""


class PlanReader(pickle.Unpickler):
    def find_class(self,module,name):
        if (module,name) == ("controllers.rack_shelf_controller","Segment"):
            return Segment
        if module.startswith("numpy") and name in {
            "ndarray","dtype","_reconstruct","scalar","_frombuffer"
        }:
            return super().find_class(module,name)
        raise pickle.UnpicklingError(f"Unsupported plan data type: {module}.{name}")


def load(path):
    with path.open("rb") as source:
        return PlanReader(source).load()


def segment_rows(segments):
    return [
        dict(label=segment.label.split(" ",1)[-1] if segment.label.startswith(("N0_","POD ")) else segment.label,
             duration=round(float(segment.T),5), event=segment.event[0] if segment.event else None,
             values=np.round(np.column_stack((segment.qs,segment.grips)),6).tolist())
        for segment in segments
    ]


def travel_route(map_file, start, finish):
    meta = yaml.safe_load(map_file.read_text())
    _, size, _, pixels = (map_file.parent / meta["image"]).read_bytes().split(b"\n",3)
    width,height = map(int,size.split())
    blocked = np.frombuffer(pixels,dtype=np.uint8).reshape(height,width)[::-1] <= 255*(1-meta["free_thresh"])
    cell = float(meta["resolution"])
    radius = math.ceil(.78/cell)
    padded = np.pad(blocked,radius,constant_values=True)
    free = ~blocked.copy()
    for dy in range(-radius,radius+1):
        for dx in range(-radius,radius+1):
            if dx*dx + dy*dy <= radius*radius:
                free &= ~padded[radius+dy:radius+dy+height,radius+dx:radius+dx+width]

    ox,oy,_ = meta["origin"]
    rows,cols = np.where(free)

    def nearest(point):
        x,y = point[:2]
        distance = (cols-(x-ox)/cell+.5)**2+(rows-(y-oy)/cell+.5)**2
        best = int(np.argmin(distance))
        return int(cols[best]),int(rows[best])

    def coordinate(index):
        return [ox+(index[0]+.5)*cell,oy+(index[1]+.5)*cell]

    origin,target = nearest(start),nearest(finish)
    queue = [(math.dist(origin,target),0,origin)]
    costs = {origin:0}
    previous = {origin:None}
    steps = [(x,y) for x in (-1,0,1) for y in (-1,0,1) if x or y]
    while queue:
        _,cost,index = heappop(queue)
        if index == target:
            break
        if cost != costs[index]:
            continue
        x,y = index
        for dx,dy in steps:
            a,b = x+dx,y+dy
            if not (0<=a<width and 0<=b<height and free[b,a] and free[y,a] and free[b,x]):
                continue
            next_index=(a,b)
            next_cost=cost+math.hypot(dx,dy)
            if next_cost < costs.get(next_index,math.inf):
                costs[next_index]=next_cost
                previous[next_index]=index
                heappush(queue,(next_cost+math.dist(next_index,target),next_cost,next_index))
    if target not in previous:
        raise ValueError("The dual map has no visualization route between these approaches.")
    path=[]
    index=target
    while index is not None:
        path.append(index)
        index=previous[index]
    path.reverse()

    def clear_line(a,b):
        samples=max(abs(a[0]-b[0]),abs(a[1]-b[1]))*2
        return not samples or all(free[round(a[1]+(b[1]-a[1])*i/samples),
                                      round(a[0]+(b[0]-a[0])*i/samples)] for i in range(samples+1))

    simplified=[path[0]]
    cursor=0
    while cursor < len(path)-1:
        neighbor=cursor+1
        while neighbor+1<len(path) and clear_line(path[cursor],path[neighbor+1]):
            neighbor+=1
        simplified.append(path[neighbor])
        cursor=neighbor
    return [coordinate(index) for index in simplified]


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("repo",nargs="?",type=Path,default=BASE.parents[1])
    args=parser.parse_args()
    repo=args.repo.resolve()
    plans=repo/PLAN_DIR
    source_name="N0_L1_1"
    target_name="LST10_LP1"
    rack_name="RACK_S4"
    move=load(plans/"shelf_N0_C1_tb_move.pkl")[source_name]["segments"]
    pick=load(plans/"shelf_N0_C1_tb_grid.pkl")[source_name][0]["segments"]
    unload=load(plans/"tool_LST10_tb_unload.pkl")[(rack_name,target_name)]["segments"]
    if not (np.allclose(move[-1].qs[-1],pick[0].qs[0]) and np.allclose(pick[-1].qs[-1],move[-1].qs[-1])
            and np.allclose(move[0].qs[0],unload[0].qs[0])):
        raise ValueError("The repository's travel, pickup and unloading poses no longer connect.")
    reverse=[]
    for segment in reversed(move):
        reversed_segment=Segment()
        reversed_segment.label="주행 자세로 복귀"
        reversed_segment.qs=segment.qs[::-1]
        reversed_segment.grips=segment.grips[::-1]
        reversed_segment.T=segment.T
        reversed_segment.event=None
        reverse.append(reversed_segment)
    stations={entry["station_id"]:entry for entry in json.loads((repo/PROFILE).read_text())["stations"]}
    source_dock=load(plans/"shelf_N0_C1_tb.pkl")
    target_dock=load(plans/"tool_LST10_tb.pkl")
    a=stations["s1_N0_C1"]["approach"]
    b=stations["tool3_LST10"]["approach"]
    source=source_dock["robot_pose"]
    target=target_dock["robot_pose"]
    points=[list(source[:2]),a[:2],*travel_route(repo/MAP,a,b),b[:2],list(target[:2])]
    points=[points[0],*(right for left,right in pairwise(points) if math.dist(left,right) > .015)]
    distance=sum(math.dist(left,right) for left,right in pairwise(points))
    rack_xyz,rack_angle=source_dock["slots"][rack_name]
    delta=np.asarray(rack_xyz)-[source[0],source[1],.003]
    cos,sin=math.cos(source[2]),math.sin(source[2])
    rack=[cos*delta[0]+sin*delta[1],-sin*delta[0]+cos*delta[1],delta[2],float(rack_angle)-source[2]]
    port_xyz,port_yaw=target_dock["foups"][target_name]
    output=dict(source=dict(facility="s1",port="Slot_5",dock=source),
                target=dict(facility="tool3",port="LP1",dock=target,point=list(port_xyz),yaw=float(port_yaw)),
                rack=rack,pickup=segment_rows([*move,*pick,*reverse]),unload=segment_rows(unload),
                drive=dict(points=points,duration=distance/.85))
    SCENE.mkdir(parents=True, exist_ok=True)
    (SCENE / "transport-demo.json").write_text(json.dumps(output,separators=(",",":"))+"\n")
    print(f"Exported saved pickup and unload trajectories plus a {distance:.1f} m dual-map preview route.")


if __name__ == "__main__":
    main()
