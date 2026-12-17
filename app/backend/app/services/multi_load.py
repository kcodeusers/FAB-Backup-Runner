"""로봇 한 대가 Pod 을 여러 개(최대 랙 4칸) 싣게 합니다.  FAB_AMR_CAPACITY (기본 1 = 기존과 같음)

작업 표(jobs)는 로봇당 한 건이라 그대로 둡니다. 대신 '싣기까지 끝난 작업'을 잠시 따로 보관합니다.
    A 싣기 끝 -> 더 실을 Pod 이 있으면 A 를 보관(carrying) -> B 배정(선반으로 -> 싣기)
    B 싣기 끝 -> 더 없으면 B 운반 · 내리기 -> 보관한 A 를 꺼내 운반 · 내리기
팔 계획이 '위 칸부터 싣고(S4 -> S3 -> S2 -> S1) 나중에 실은 것부터 내리는' 순서로만 만들어져 있어
(…_S3s4 = S4 가 찬 상태에서 S3) 꺼내는 순서는 항상 마지막에 보관한 것부터입니다.
한 건 한 건은 기존 작업과 같은 형식이라 브릿지 · 팔 서버 · Isaac 쪽 명령은 바뀌지 않습니다.
"""
import json
import os

from . import eta_dispatch

CAPACITY = max(1, min(4, int(os.getenv("FAB_AMR_CAPACITY", "1"))))
ORDER = ("S4", "S3", "S2", "S1")
BATCH_MAX_S = float(os.getenv("FAB_BATCH_MAX_S", "90"))     # 다음 Pod 까지 이보다 멀면 더 싣지 않음


def setup(line):
    line.storage.connection.execute(
        "CREATE TABLE IF NOT EXISTS fleet_held (seq INTEGER PRIMARY KEY AUTOINCREMENT, device TEXT NOT NULL, "
        "id TEXT NOT NULL, pod TEXT UNIQUE NOT NULL, source INTEGER NOT NULL, destination INTEGER NOT NULL, "
        "seconds REAL NOT NULL)")


def held(line, device=None):
    rows = line.storage.connection.execute("SELECT * FROM fleet_held ORDER BY seq").fetchall()
    return [row for row in rows if device is None or row["device"] == device]


def routes(line):
    """보관 중인 작업의 (로봇, Pod, 경로)."""
    out = []
    for row in held(line):
        route = line.trip(row)[1].get("team_route")
        if route:
            out.append((row["device"], row["pod"], route))
    return out


def _hold(line, job, load):
    c = line.storage.connection
    c.execute("INSERT INTO fleet_held (device, id, pod, source, destination, seconds) VALUES (?, ?, ?, ?, ?, ?)",
              (job["device"], job["id"], job["pod"], job["source"], job["destination"], job["seconds"]))
    c.execute("DELETE FROM jobs WHERE id = ?", (job["id"],))
    line.storage.set_practice_phase(job["id"], "carrying", json.dumps(load, ensure_ascii=False))


def _resume(line, row):
    c = line.storage.connection
    c.execute("DELETE FROM fleet_held WHERE id = ?", (row["id"],))
    line.storage.assign(row["device"], row["id"], row["pod"], row["source"], row["destination"], row["seconds"])
    load = line.trip(row)[1]
    line.storage.set_practice_phase(row["id"], "to_tool", json.dumps(load, ensure_ascii=False))


def choose(line, device, used):
    """지금 싣고 있는 로봇이 이어서 실을 Pod. 없으면 None."""
    from time import monotonic
    now = monotonic()
    snapshot = line.state()
    ready = [amr for amr, info in snapshot["devices"].items() if info["ready_for_trip"]]
    free = [slot for slot in ORDER if slot not in used]
    line.spots = eta_dispatch.busy_spots(line)
    best = None
    for c in eta_dispatch.candidates(line, snapshot["facility_status"], own=device):
        if c["recover"]:
            continue
        rack = next((slot for slot in free if slot in c["racks"]), None)
        if rack != free[0]:                      # 위 칸부터 순서대로만 (팔 계획 조건)
            continue
        mine = eta_dispatch.cost(line, device, c, now)
        if mine is None or mine[1]["go"] > BATCH_MAX_S:
            continue
        others = [r[1]["go"] for amr in ready if (r := eta_dispatch.cost(line, amr, c, now)) is not None]
        if others and min(others) < mine[1]["go"]:      # 쉬는 로봇이 더 가까우면 그 로봇 몫
            continue
        if best is None or mine[0] < best[0]:
            best = (mine[0], mine[1], c, rack)
    return best


def after_step(line, device):
    """브릿지 보고를 처리한 직후에 부릅니다 (같은 응답 안이라 브릿지는 중간 상태를 못 봄)."""
    c = line.storage.connection
    job = c.execute("SELECT * FROM jobs WHERE device = ?", (device,)).fetchone()
    mine = held(line, device)
    if job is None:
        if mine:                                 # 방금 한 개를 내려놓음 -> 마지막에 보관한 것부터 이어서
            with line.storage.transaction():
                _resume(line, mine[-1])
            print(f"[여러 개 싣기] {device}: {mine[-1]['pod']} 운반 이어감 (남은 보관 {len(mine) - 1})", flush=True)
        return
    if CAPACITY <= 1:
        return
    phase, load = line.trip(job)
    if phase != "to_tool" or load.get("tour_checked"):
        return
    load["tour_checked"] = True
    with line.storage.transaction():
        line.storage.set_practice_phase(job["id"], "to_tool", json.dumps(load, ensure_ascii=False))
    if len(mine) + 1 >= CAPACITY or (line.scenes and line.scenes.restore_blocked()) or line.paused():
        return
    used = [route["rack_slot"] for dev, _, route in routes(line) if dev == device] + [load["team_route"]["rack_slot"]]
    pick = choose(line, device, used)
    if pick is None:
        return
    value, detail, cand, rack = pick
    try:
        with line.storage.transaction():
            _hold(line, job, load)
            line.request_trip(device, cand["pod"], cand["destination"], cand["port"], rack, addon=True)
    except ValueError as error:                  # 실패하면 보관도 같이 되돌려짐 (같은 트랜잭션)
        print(f"[여러 개 싣기] {device}: {cand['pod']} 추가 실패: {error}", flush=True)
        return
    print(f"[여러 개 싣기] {device}: {job['pod']} 를 실은 채 {cand['pod']} ({cand['source']} -> {cand['destination']}, "
          f"랙 {rack}) 추가, 가는 길 {detail['go']} s [{detail['how']}]", flush=True)
