"""MongoDB storage for the same control state used by the SQLite backend."""

from contextlib import contextmanager

from bson import BSON
from pymongo import MongoClient, ReturnDocument
from pymongo.errors import DuplicateKeyError


class MongoLineStorage:
    def __init__(self, uri, database, default_database):
        self.client = MongoClient(uri, timeoutMS=4000, serverSelectionTimeoutMS=4000)
        try:
            self.db = self.client[database] if database else self.client.get_default_database(default_database)
        except Exception:
            self.close()
            raise
        self.session = None
        self.rollback_only = False
        self.fleet_view = None

    def close(self):
        self.client.close()

    @contextmanager
    def transaction(self):
        if self.session is not None:
            # The control workflows propagate inner failures to the outer transaction.
            try:
                yield
            except BaseException:
                self.rollback_only = True
                raise
            return

        with self.client.start_session() as session, session.start_transaction():
            self.session = session
            self.rollback_only = False
            try:
                yield
                if self.rollback_only:
                    raise RuntimeError("내부 저장 작업이 실패해 MongoDB 트랜잭션을 취소했습니다.")
            finally:
                self.session = None

    def _get(self, name, criteria):
        if self.fleet_view is not None and self.session is None:
            rows = self.fleet_view.get(self._read_key(name, criteria, None, 1))
            if rows is not None:
                return rows[0].copy() if rows else None
        return self.db[name].find_one(criteria, {"_id": False}, session=self.session)

    def _list(self, name, criteria=None, *, sort=None, limit=0):
        if self.fleet_view is not None and self.session is None:
            rows = self.fleet_view.get(self._read_key(name, criteria, sort, limit))
            if rows is not None:
                return [row.copy() for row in rows]
        return list(self.db[name].find(criteria, {"_id": False}, sort=sort, limit=limit, session=self.session))

    @staticmethod
    def _read_key(name, criteria, sort, limit):
        return name, BSON.encode(criteria or {}), tuple(sort or ()), limit

    @contextmanager
    def fleet_read_view(self):
        """Batch the same reads used to build one status response."""
        if self.session is not None or self.fleet_view is not None:
            yield
            return

        tables = (
            ("jobs", {}, None, 0, "jobs"),
            ("faults", {}, None, 0, "faults"),
            ("fleet_pods", {}, None, 0, "pods"),
            ("fleet_tool_process", {}, None, 0, "processes"),
            ("fleet_held", {}, [("seq", 1)], 0, "held"),
            ("fleet_docks", {}, None, 0, "docks"),
            ("fleet_stock_operations", {"status": "pending"}, [("created_at", 1), ("sequence", 1)], 0, "pending"),
            ("fleet_stock_operations", {}, [("created_at", -1), ("sequence", -1)], 12, "recent"),
            ("fleet_stock_restore", {"_id": 1}, None, 1, "restoration"),
            ("fleet_scene_owner", {"_id": 1}, None, 1, "owner"),
        )
        pipeline = [{"$match": {"_id": "line"}}, {"$project": {"_id": 0}}]
        for name, criteria, sort, limit, alias in tables:
            query = [{"$match": criteria}, {"$project": {"_id": 0}}]
            if sort:
                query.append({"$sort": dict(sort)})
            if limit:
                query.append({"$limit": limit})
            pipeline.append({"$lookup": {"from": name, "pipeline": query, "as": alias}})
        pipeline.extend([
            {"$lookup": {"from": "practice_trip", "localField": "jobs.id", "foreignField": "job_id", "as": "phases"}},
            {"$lookup": {"from": "practice_trip", "localField": "held.id", "foreignField": "job_id", "as": "held_phases"}},
            {"$lookup": {"from": "fleet_scene_claims", "localField": "recent.id", "foreignField": "operation_id", "as": "claims"}},
        ])
        with self.db.settings.aggregate(pipeline) as cursor:
            view = next(cursor, None)
        if view is None:
            yield
            return
        reads = {self._read_key(name, criteria, sort, limit): view.pop(alias)
                 for name, criteria, sort, limit, alias in tables}
        reads[self._read_key("settings", {"_id": "line"}, None, 1)] = [{"paused": view["paused"]}]
        phases = {row["job_id"]: {key: value for key, value in row.items() if key != "_id"}
                  for row in view["phases"] + view["held_phases"]}
        for job in reads[self._read_key("jobs", None, None, 0)] + reads[self._read_key("fleet_held", None, [("seq", 1)], 0)]:
            row = phases.get(job["id"])
            reads[self._read_key("practice_trip", {"job_id": job["id"]}, None, 1)] = [row] if row is not None else []
        claims = {row["operation_id"]: {"scene_id": row["scene_id"]}
                  for row in view["claims"] if row["kind"] == "stock"}
        for stock in reads[self._read_key("fleet_stock_operations", None, [("created_at", -1), ("sequence", -1)], 12)]:
            row = claims.get(stock["id"])
            reads[self._read_key("fleet_scene_claims", {"kind": "stock", "operation_id": stock["id"]}, None, 1)] = [row] if row else []
        self.fleet_view = reads
        try:
            yield
        finally:
            self.fleet_view = None

    def _insert(self, name, **fields):
        try:
            self.db[name].insert_one(fields, session=self.session)
        except DuplicateKeyError as error:
            raise ValueError("다른 작업이 같은 장치, Pod 또는 설비를 이미 사용하고 있습니다.") from error

    def _set(self, name, criteria, *, upsert=False, **fields):
        try:
            self.db[name].update_one(criteria, {"$set": fields}, upsert=upsert, session=self.session)
        except DuplicateKeyError as error:
            raise ValueError("다른 작업이 같은 장치, Pod 또는 설비를 이미 사용하고 있습니다.") from error

    def _ensure(self, name, **fields):
        self.db[name].update_one(fields, {"$setOnInsert": fields}, upsert=True, session=self.session)

    def _delete(self, name, **criteria):
        return self.db[name].delete_many(criteria, session=self.session).deleted_count

    def bind_mode(self, mode):
        topology = self.client.admin.command("hello")
        if not (topology.get("setName") or topology.get("msg") == "isdbgrid"):
            raise RuntimeError("관제 MongoDB에는 트랜잭션을 지원하는 replica set 구성이 필요합니다.")
        unique_keys = {
            "pods": ("id",), "jobs": ("device", "pod"), "faults": ("device",),
            "practice_trip": ("job_id",), "fleet_pods": ("pod", [("facility", 1), ("port", 1)]),
            "fleet_docks": ("facility", "device"), "fleet_held": ("pod", "seq"),
            "fleet_tool_process": ("facility", "pod", "cycle_id"),
            "fleet_tool_events": ([("cycle_id", 1), ("event", 1)],),
            "fleet_scene_claims": ([("kind", 1), ("operation_id", 1)],),
            "fleet_stock_results": ("edit_id",), "fleet_stock_operations": ("id",),
            "fleet_scene_recovery": ("id",),
        }
        for collection, keys in unique_keys.items():
            for key in keys:
                self.db[collection].create_index(key, unique=True)
        for key in ("facility", "pod"):
            self.db.fleet_stock_operations.create_index(
                key, unique=True, partialFilterExpression={"status": "pending"})
        self.db.fleet_stock_operations.create_index([("created_at", 1), ("sequence", 1)])

        with self.transaction():
            saved = self._get("settings", {"_id": "line"})
            if saved:
                if saved["mode"] != mode:
                    raise ValueError("MongoDB의 기존 운전 모드가 다릅니다. 모드별 전용 DB를 사용하세요.")
                return
            # A database populated outside this initializer must be reconciled before use.
            if any(self._get(name, {}) is not None for name in unique_keys):
                raise ValueError("운전 모드가 확인되지 않은 MongoDB에 관제 기록이 있습니다.")
            self.db.settings.insert_one({"_id": "line", "mode": mode, "paused": False}, session=self.session)
            for number in range(1, 5):
                self.add_pod(f"pod_{number:02d}", 0, True)

    def _next_sequence(self, name):
        counter = self.db.counters.find_one_and_update(
            {"_id": name}, {"$inc": {"value": 1}}, upsert=True,
            return_document=ReturnDocument.AFTER, session=self.session)
        return counter["value"]

    def faults(self):
        return {row["device"] for row in self._list("faults")}

    def jobs(self):
        return self._list("jobs")

    def device_job(self, device):
        if self.fleet_view is not None and self.session is None:
            return next((job for job in self.jobs() if job["device"] == device), None)
        return self._get("jobs", {"device": device})

    def pods_for_dispatch(self):
        return self._list("pods", sort=[("location", -1), ("id", 1)])

    def pod_locations(self):
        return list(self.db.pods.find({}, {"_id": False, "id": True, "location": True},
                                      sort=[("id", 1)], session=self.session))

    def add_pod(self, pod_id, location, processed):
        self._insert("pods", id=pod_id, location=location, processed=bool(processed))

    def add_pod_if_missing(self, pod):
        self.db.pods.update_one({"id": pod}, {"$setOnInsert": {"location": 0, "processed": True}},
                                upsert=True, session=self.session)

    def set_stock_pod(self, pod, processed):
        self._set("pods", {"id": pod}, upsert=True, location=0, processed=bool(processed))

    def remove_pod(self, pod_id):
        self._delete("pods", id=pod_id)

    def assign(self, device, job_id, pod, source, destination, seconds):
        self._insert("jobs", device=device, id=job_id, pod=pod, source=source, destination=destination, seconds=seconds)

    def finish(self, job, destination, processed):
        self._set("pods", {"id": job["pod"]}, location=destination, processed=bool(processed))
        self._delete("jobs", id=job["id"])

    def paused(self):
        return self._get("settings", {"_id": "line"})["paused"]

    def set_paused(self, active):
        self._set("settings", {"_id": "line"}, paused=active)

    def set_fault(self, device, active):
        if active:
            self._ensure("faults", device=device)
        else:
            self._delete("faults", device=device)

    def practice_phase(self, job_id):
        return self._get("practice_trip", {"job_id": job_id})

    def set_practice_phase(self, job_id, phase, result="{}"):
        self._set("practice_trip", {"job_id": job_id}, upsert=True, phase=phase, load_result=result)

    def fleet_pods(self):
        return self._list("fleet_pods")

    def add_fleet_pod(self, pod, facility, port):
        self._insert("fleet_pods", pod=pod, facility=facility, port=port)

    def move_fleet_pod(self, pod, facility, port):
        self._set("fleet_pods", {"pod": pod}, facility=facility, port=port)

    def move_tool_pod(self, pod, facility, port):
        self._set("fleet_pods", {"pod": pod, "facility": facility}, port=port)

    def remove_fleet_pod(self, pod, facility, port):
        return self._delete("fleet_pods", pod=pod, facility=facility, port=port) == 1

    def docks(self):
        return {row["facility"]: row["device"] for row in self._list("fleet_docks")}

    def set_dock(self, device, facility):
        self._set("fleet_docks", {"device": device}, upsert=True, facility=facility)

    def clear_dock(self, device):
        self._delete("fleet_docks", device=device)

    def held_jobs(self, device):
        if device is not None and self.fleet_view is not None and self.session is None:
            return [job for job in self.held_jobs(None) if job["device"] == device]
        criteria = {} if device is None else {"device": device}
        return self._list("fleet_held", criteria, sort=[("seq", 1)])

    def hold_job(self, job):
        self._insert("fleet_held", **job, seq=self._next_sequence("fleet_held"))
        self._delete("jobs", id=job["id"])

    def release_held_job(self, job_id):
        self._delete("fleet_held", id=job_id)

    def tool_processes(self):
        return self._list("fleet_tool_process")

    def tool_has_progress(self):
        return self._get("fleet_tool_process", {"phase": {"$ne": "awaiting_intake"}}) is not None

    def add_tool_process(self, facility, pod, cycle, port):
        self._insert("fleet_tool_process", facility=facility, pod=pod, cycle_id=cycle,
                     phase="awaiting_intake", input_port=port, output_port=None)

    def remove_tool_process(self, facility, pod):
        self._delete("fleet_tool_process", facility=facility, pod=pod)

    def set_tool_phase(self, cycle_id, phase, output_port=None):
        fields = {"phase": phase}
        if output_port is not None:
            fields["output_port"] = output_port
        self._set("fleet_tool_process", {"cycle_id": cycle_id}, **fields)

    def tool_event(self, cycle_id, event):
        return self._get("fleet_tool_events", {"cycle_id": cycle_id, "event": event})

    def add_tool_event(self, cycle_id, event, facility, pod, port):
        self._insert("fleet_tool_events", cycle_id=cycle_id, event=event, facility=facility, pod=pod, port=port)

    def stock_operations(self, pending):
        direction = 1 if pending else -1
        return self._list("fleet_stock_operations", {"status": "pending"} if pending else {},
                          sort=[("created_at", direction), ("sequence", direction)], limit=0 if pending else 12)

    def stock_operation(self, operation_id):
        return self._get("fleet_stock_operations", {"id": operation_id})

    def add_stock_operation(self, operation_id, action, pod, facility, port, station, arm_port, created_at):
        self._insert("fleet_stock_operations", id=operation_id, action=action, pod=pod, facility=facility,
                     port=port, station=station, arm_port=arm_port, created_at=created_at,
                     status="pending", reason="", sequence=self._next_sequence("fleet_stock_operations"))

    def set_stock_status(self, operation_id, action, status, reason):
        self._set("fleet_stock_operations", {"id": operation_id, "action": action}, status=status, reason=reason)

    def stock_result(self, operation_id):
        return self._get("fleet_stock_results", {"edit_id": operation_id})

    def save_stock_result(self, operation_id, scene_id, ok, reason, *, replace=False):
        fields = dict(scene_id=scene_id, ok=bool(ok), reason=reason)
        if replace:
            self._set("fleet_stock_results", {"edit_id": operation_id}, upsert=True, **fields)
        else:
            self._insert("fleet_stock_results", edit_id=operation_id, **fields)

    def scene_owner(self):
        row = self._get("fleet_scene_owner", {"_id": 1})
        return {"id": 1, **row} if row else None

    def set_scene_owner(self, scene_id, seen_at):
        self._set("fleet_scene_owner", {"_id": 1}, upsert=True, scene_id=scene_id, seen_at=seen_at)

    def scene_claim(self, kind, operation_id):
        row = self._get("fleet_scene_claims", {"kind": kind, "operation_id": operation_id})
        return row["scene_id"] if row else None

    def add_scene_claim(self, kind, operation_id, scene_id):
        keys = {"kind": kind, "operation_id": operation_id}
        self.db.fleet_scene_claims.update_one(keys, {"$setOnInsert": {"scene_id": scene_id}},
                                              upsert=True, session=self.session)

    def clear_scene_claims(self):
        self._delete("fleet_scene_claims")

    def stock_restoration(self):
        row = self._get("fleet_stock_restore", {"_id": 1})
        return {"id": 1, **row} if row else None

    def start_stock_restoration(self, request_id, scene_id, plan):
        self._set("fleet_stock_restore", {"_id": 1}, upsert=True, request_id=request_id, scene_id=scene_id,
                  plan=plan, result=None, status="pending", reason="")

    def set_restoration_result(self, result, status, reason):
        self._set("fleet_stock_restore", {"_id": 1}, result=result, status=status, reason=reason)

    def clear_stock_restoration(self):
        self.db.fleet_stock_restore.delete_one({"_id": 1}, session=self.session)

    def add_scene_recovery(self, recovery_id, details):
        self._insert("fleet_scene_recovery", id=recovery_id, details=details)
