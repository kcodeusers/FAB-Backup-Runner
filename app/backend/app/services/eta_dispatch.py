"""예상 시간 기준 자동 배차 (로봇 한 대에 Pod 하나).

기존: amr_1 부터 순서대로, 목록 첫 번째 Pod · 첫 번째 장비.
여기: 그 순간 가능한 운반 전부와 쓸 수 있는 로봇 전부를 놓고, 예상 시간 합이 가장 작은 짝을 고른다.
    비용 = 로봇 -> 싣는 정차 (주행 노드가 계산: 길 · 꺾임 · 다른 로봇 · 사람 · 도킹)
         + 싣는 정차 -> 내리는 정차 (정차 간 고정 시간)
         - 회수 가산점 (장비를 먼저 비움) - 기다린 시간 가중
주행 정보가 없는 로봇은 위치로 어림(직각 거리 ÷ 0.6 m/s), 위치도 없으면 큰 값(= 예전처럼 순서대로).
FAB_DISPATCH=order 로 기존 방식.
"""
import os
from time import monotonic

MODE = os.getenv("FAB_DISPATCH", "eta")
RECOVER_BONUS = float(os.getenv("FAB_DISPATCH_RECOVER_S", "120"))   # 완성품 회수를 이만큼 먼저
WAIT_K = float(os.getenv("FAB_DISPATCH_WAIT_K", "0.5"))             # 기다린 1초당 깎는 비용
FRESH_S = 6.0                                                       # 주행 정보가 이보다 오래되면 안 씀
UNKNOWN_S = 600.0
SPEED, DOCK_S = 0.6, 30.0                                           # 어림 계산용
CROWD_M = float(os.getenv("FAB_DISPATCH_CROWD_M", "2.0"))            # 정차 접근점이 이 안이면 같은 자리로 봄
CROWD_S = float(os.getenv("FAB_DISPATCH_CROWD_S", "120"))           # 다른 로봇이 쓰는 자리 옆으로 보낼 때 더하는 시간
TOP_DEST, TOP_PODS = 2, 5                                           # 로봇마다 따져 볼 후보 수 (조합 폭 제한)


def note_nav(line, name, report):
    """브릿지 보고에 실려 온 주행 정보를 저장합니다. 정차 간 시간은 가끔만 옵니다."""
    nav = report.pop("nav", None)
    if not nav:
        return
    legs = nav.pop("legs", None)
    if legs:
        line.nav_legs = legs
    nav["at"] = monotonic()
    line.nav[name] = nav


def _xy(stop):
    point = stop.get("approach") or stop.get("dock")
    return list(point[:2]) if point else None


def _rough(a, b):
    if not a or not b:
        return UNKNOWN_S
    return (abs(a[0] - b[0]) + abs(a[1] - b[1])) / SPEED + DOCK_S


def _near(a, b):
    return bool(a and b) and abs(a[0] - b[0]) < CROWD_M and abs(a[1] - b[1]) < CROWD_M and (
        (a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2) ** 0.5 < CROWD_M


def busy_spots(line):
    """다른 로봇이 지금 가고 있거나 서 있는 정차의 접근점 [(로봇, xy)]. 붙어 있는 정차(예: tool5 와 s3 앞)로 겹쳐 보내지 않기 위함."""
    where = {stop["station_id"]: _xy(stop) for info in line.facilities.values() for stop in info.get("stops", [])}
    from . import multi_load
    out = []
    for job in line.storage.jobs():
        phase, load = line.trip(job)
        route = load.get("team_route")
        if route:
            keys = ("pickup_stop", "delivery_stop") if phase in {"to_stocker", "loading", "load_failed"} else ("delivery_stop",)
            out += [(job["device"], where.get(route[key])) for key in keys]
    out += [(device, where.get(route["delivery_stop"])) for device, _, route in multi_load.routes(line)]
    return [(device, xy) for device, xy in out if xy]


def crowd(line, amr, c, spots):
    return CROWD_S * sum(1 for device, xy in spots if device != amr and (_near(xy, c["pick_xy"]) or _near(xy, c["drop_xy"])))


def candidates(line, facilities, own=None):
    """지금 가능한 운반 전부 (Pod · 도착 설비 · 도착 정차마다 하나). own: 이 로봇이 예약한 출발 설비는 쓸 수 있음."""
    out, seen = [], set()
    for source_kind, destination_kind in (("process_tool", "done_stocker"), ("stocker", "process_tool")):
        for source, info in facilities.items():
            if info["kind"] != source_kind or info["reserved_by"] not in (None, own):
                continue
            if source_kind == "process_tool" and not line.runtime_ports(source):
                continue
            for pod in info["pickup_pods"]:
                pickup, pick = line.picks(source, "can_pick")[info["pods"][pod]]
                for destination, target in facilities.items():
                    if target["kind"] != destination_kind or target["reserved_by"]:
                        continue
                    drops = line.picks(destination, "can_drop")
                    for port, drop_racks in target["drop_ports"].items():
                        if destination_kind == "process_tool" and port not in line.runtime_ports(destination):
                            continue
                        racks = [rack for rack in pick["rack_slots"] if rack in drop_racks]
                        rack = racks[0] if racks else None
                        if not rack or port not in drops:
                            continue
                        delivery = drops[port][0]
                        key = (pod, destination, delivery["station_id"])
                        if key in seen:
                            continue
                        seen.add(key)
                        out.append({
                            "pod": pod, "source": source, "destination": destination, "port": port, "rack": rack, "racks": racks,
                            "recover": source_kind == "process_tool",
                            "pickup_stop": pickup["station_id"], "delivery_stop": delivery["station_id"],
                            "pick_xy": _xy(pickup), "drop_xy": _xy(delivery),
                            "source_dock": info["docked_by"], "destination_dock": target["docked_by"],
                        })
    return out


def cost(line, amr, c, now):
    """(비용, 내역). 다른 로봇이 도킹해 있는 설비는 못 감 -> None."""
    if c["source_dock"] not in (None, amr) or c["destination_dock"] not in (None, amr):
        return None
    nav = line.nav.get(amr)
    fresh = nav is not None and now - nav["at"] < FRESH_S
    if c["source_dock"] == amr:
        go, how = 0.0, "도킹 중"
    elif fresh and c["pickup_stop"] in nav.get("eta_s", {}):
        go, how = float(nav["eta_s"][c["pickup_stop"]]), "주행 계산"
    elif fresh and nav.get("pose"):
        go, how = _rough(nav["pose"], c["pick_xy"]), "위치 어림"
    else:
        go, how = UNKNOWN_S, "정보 없음"
    leg = line.nav_legs.get(c["delivery_stop"], {}).get(c["pickup_stop"])
    if leg is None:
        leg = _rough(c["pick_xy"], c["drop_xy"])
    waited = now - line.pod_seen.setdefault(c["pod"], now)
    jam = crowd(line, amr, c, getattr(line, "spots", []))
    total = go + float(leg) + jam - (RECOVER_BONUS if c["recover"] else 0.0) - WAIT_K * waited
    return total, {"go": round(go, 1), "leg": round(float(leg), 1), "how": how, "crowd": round(jam, 1)}


def choose(line, ready, cands, now):
    """로봇마다 Pod 하나 이하. 많이 맡기는 쪽이 먼저, 같으면 비용 합이 작은 쪽."""
    per = {}
    for amr in ready:
        by_pod = {}
        for c in cands:
            r = cost(line, amr, c, now)
            if r is not None:
                by_pod.setdefault(c["pod"], []).append((r[0], r[1], c))
        options = []
        for items in by_pod.values():
            items.sort(key=lambda x: x[0])
            options.append(items[:TOP_DEST])
        options.sort(key=lambda items: items[0][0])
        per[amr] = [x for items in options[:TOP_PODS] for x in items]
    best = [0, 0.0, []]

    def walk(i, pods, used, total, plan):
        if i == len(ready):
            if (len(plan), -total) > (best[0], -best[1]) or not best[2] and plan:
                best[:] = [len(plan), total, list(plan)]
            return
        if len(plan) + len(ready) - i < best[0]:
            return
        for value, detail, c in per[ready[i]]:
            if c["pod"] in pods or {c["source"], c["destination"]} & used:
                continue
            clash = CROWD_S * sum(1 for _, _, _, o in plan for p in (c["pick_xy"], c["drop_xy"])
                                  for q in (o["pick_xy"], o["drop_xy"]) if _near(p, q))    # 같은 회차에 붙은 자리로 둘을 보냄
            plan.append((ready[i], value + clash, detail, c))
            walk(i + 1, pods | {c["pod"]}, used | {c["source"], c["destination"]}, total + value + clash, plan)
            plan.pop()
        walk(i + 1, pods, used, total, plan)

    walk(0, frozenset(), frozenset(), 0.0, [])
    return best[2], per


def run(line):
    now = monotonic()
    if now < getattr(line, "dispatch_hold", float("-inf")):       # 맡길 짝이 없던 직후에는 0.5초 쉼 (브릿지 4개가 초당 8번 부름)
        return
    snapshot = line.state()
    ready = [amr for amr, device in snapshot["devices"].items() if device["ready_for_trip"]]
    cands = candidates(line, snapshot["facility_status"]) if ready else []
    waiting = {c["pod"] for c in cands}
    line.pod_seen = {pod: at for pod, at in line.pod_seen.items() if pod in waiting}
    if not cands:
        return
    line.spots = busy_spots(line)
    plan, per = choose(line, ready, cands, now)
    if not plan:
        line.dispatch_hold = now + 0.5
    for amr, value, detail, c in plan:
        # 그 Pod 을 맡을 수 없는 로봇(후보 없음)은 뺍니다. (NaN 을 넣으면 상태 JSON 이 깨져 관제 응답이 전부 500 이 됨, 12-17)
        others = {other: round(min(values), 1) for other in ready if other != amr
                  and (values := [v for v, _, x in per[other] if x["pod"] == c["pod"]])}
        try:
            line.request_trip(amr, c["pod"], c["destination"], c["port"], c["rack"])
        except ValueError as error:
            print(f"[배차] {amr} <- {c['pod']} 실패: {error}", flush=True)
            continue
        entry = {"amr": amr, "pod": c["pod"], "from": c["source"], "to": c["destination"], "cost": round(value, 1),
                 **detail, "others": others}
        line.dispatch_log = (line.dispatch_log + [entry])[-20:]
        print(f"[배차] {amr} <- {c['pod']} {c['source']} -> {c['destination']} 비용 {value:.1f} "
              f"(가는 길 {detail['go']} [{detail['how']}] + 운반 {detail['leg']} + 붐빔 {detail['crowd']}) 다른 로봇 {others}", flush=True)
