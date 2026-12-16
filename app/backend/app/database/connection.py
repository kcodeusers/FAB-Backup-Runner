import sqlite3
from contextlib import contextmanager
from uuid import uuid4
from pathlib import Path


# 배차 서비스에서 사용하는 SQLite 저장 계층입니다. SQL과 테이블 구조는 여기에 모으고 배차 판단은 서비스에서 합니다.
class LineStorage:
    def __init__(self, path):
        path.parent.mkdir(parents=True, exist_ok=True)
        self.connection = sqlite3.connect(path)
        # 열 이름으로 행을 읽을 수 있게 설정합니다. 서비스는 위치나 작업 ID를 열 순서에 의존하지 않고 읽습니다.
        self.connection.row_factory = sqlite3.Row
        try:
            schema = Path(__file__).with_name("schema.sql").read_text(encoding="utf-8")
            self.connection.executescript(schema)
            with self.transaction():
                self.migrate_stock_operations()
                # 라인 행이 처음 만들어질 때만 연습 스토커 Pod 4개를 넣습니다. 기존 DB를 열어도 기존 위치와 작업은 보존합니다.
                seeded = self.connection.execute("INSERT OR IGNORE INTO line VALUES (1, 0)").rowcount
                if seeded:
                    self.connection.executemany("INSERT INTO pods VALUES (?, 0, 1)", [
                        (f"pod_{number:02d}",) for number in range(1, 5)
                    ])
        except Exception:
            self.close()
            raise

    def migrate_stock_operations(self):
        columns = {row["name"] for row in self.connection.execute("PRAGMA table_info(fleet_stock_edits)")}
        if "created_at" not in columns:
            self.connection.execute("ALTER TABLE fleet_stock_edits ADD COLUMN created_at REAL NOT NULL DEFAULT 0")
        if "verify_only" in columns:
            self.connection.execute(
                "INSERT INTO fleet_stock_registrations "
                "(id, pod, facility, port, station, arm_port, status, reason, created_at) "
                "SELECT id, pod, facility, port, station, arm_port, status, reason, created_at "
                "FROM fleet_stock_edits WHERE verify_only != 0")
            self.connection.execute("DELETE FROM fleet_stock_edits WHERE verify_only != 0")
        self.connection.execute("DROP TABLE IF EXISTS fleet_stock_restore_hold")

    def bind_mode(self, mode):
        with self.transaction():
            saved = self.connection.execute("SELECT mode FROM database_mode WHERE id = 1").fetchone()
            if saved:
                if saved["mode"] != mode:
                    raise ValueError("FAB_DB의 기존 운전 모드가 다릅니다. 모드별 전용 DB를 사용하세요.")
                return
            if mode != "simulation" and any(self.connection.execute(f"SELECT 1 FROM {table} LIMIT 1").fetchone()
                                             for table in ("jobs", "practice_trip", "fleet_pods")):
                # 기존 실물 운반 기록에는 도킹 점유와 브리지 신원이 없을 수 있어 자동 인계하지 않습니다.
                raise ValueError("미분류 DB에 기존 운반 기록이 있습니다. 현장 대조 후 전용 DB를 구성하세요.")
            if mode == "simulation" and (self.connection.execute("SELECT 1 FROM fleet_pods LIMIT 1").fetchone()
                    or self.connection.execute(
                        "SELECT 1 FROM practice_trip WHERE json_extract(load_result, '$.team_route') IS NOT NULL LIMIT 1"
                    ).fetchone()):
                raise ValueError("실물 운반 기록이 남은 DB를 모사 모드에서 사용할 수 없습니다.")
            self.connection.execute("INSERT INTO database_mode VALUES (1, ?)", (mode,))

    def close(self):
        self.connection.close()

    # 호출자가 한 트랜잭션으로 묶을 범위를 정합니다. 연결 컨텍스트를 정상 종료하면 커밋하고 예외가 나면 롤백합니다.
    @contextmanager
    def transaction(self):
        nested = self.connection.in_transaction
        name = "fleet_" + uuid4().hex
        self.connection.execute("SAVEPOINT " + name if nested else "BEGIN")
        try:
            yield self.connection
        except BaseException:
            if nested:
                self.connection.execute("ROLLBACK TO " + name)
                self.connection.execute("RELEASE " + name)
            else:
                self.connection.rollback()
            raise
        else:
            if nested:
                self.connection.execute("RELEASE " + name)
            else:
                self.connection.commit()

    # 시험 장애 목록은 DB에 저장되므로 서버 재시작 이후에도 유지합니다.
    def faults(self):
        return {row["device"] for row in self.connection.execute("SELECT device FROM faults")}

    # 저장된 배정은 장치당 하나입니다. 보고된 작업 ID와 비교할 때 이 목록을 기준으로 삼습니다.
    def jobs(self):
        return self.connection.execute("SELECT * FROM jobs").fetchall()

    # 공정 뒤쪽에 있는 Pod를 먼저 봅니다. 같은 위치에서는 ID를 기준으로 순서를 정합니다.
    def pods_for_dispatch(self):
        return self.connection.execute("SELECT * FROM pods ORDER BY location DESC, id").fetchall()

    # 화면에 표시하는 위치는 완료가 DB에 반영된 결과입니다. 진행 중 운반은 작업 상태에서 확인합니다.
    def pod_locations(self):
        return self.connection.execute("SELECT id, location FROM pods ORDER BY id").fetchall()

    # 시연 재고도 기존 Pod 테이블을 사용합니다. DB 구조나 완료 기록을 변환하지 않습니다.
    def add_pod(self, pod_id, location, processed):
        self.connection.execute("INSERT INTO pods VALUES (?, ?, ?)", (pod_id, location, processed))

    def remove_pod(self, pod_id):
        self.connection.execute("DELETE FROM pods WHERE id = ?", (pod_id,))

    # 장치와 Pod가 중복 배정되면 SQLite의 제약 조건이 저장을 막습니다.
    def assign(self, device, job_id, pod, source, destination, seconds):
        self.connection.execute("INSERT INTO jobs VALUES (?, ?, ?, ?, ?, ?)",
                                (device, job_id, pod, source, destination, seconds))

    # Pod 이동과 작업 제거는 호출자가 연 같은 트랜잭션에 속합니다. 둘 중 하나만 반영된 상태를 방지합니다.
    def finish(self, job, destination, processed):
        self.connection.execute("UPDATE pods SET location = ?, processed = ? WHERE id = ?",
                                (destination, processed, job["pod"]))
        self.connection.execute("DELETE FROM jobs WHERE id = ?", (job["id"],))

    def paused(self):
        return bool(self.connection.execute("SELECT paused FROM line WHERE id = 1").fetchone()[0])

    # 라인 전체의 보류 값은 id=1인 단일 행에서 관리합니다.
    def set_paused(self, active):
        self.connection.execute("UPDATE line SET paused = ? WHERE id = 1", (active,))

    # 같은 장애 요청을 반복해도 이미 설정된 값이 유지되도록 삽입과 삭제를 처리합니다.
    def set_fault(self, device, active):
        if active:
            self.connection.execute("INSERT OR IGNORE INTO faults VALUES (?)", (device,))
        else:
            self.connection.execute("DELETE FROM faults WHERE device = ?", (device,))

    def practice_phase(self, job_id):
        return self.connection.execute("SELECT * FROM practice_trip WHERE job_id = ?", (job_id,)).fetchone()

    def set_practice_phase(self, job_id, phase, result="{}"):
        self.connection.execute("""
            INSERT INTO practice_trip VALUES (?, ?, ?)
            ON CONFLICT(job_id) DO UPDATE SET phase=excluded.phase, load_result=excluded.load_result
        """, (job_id, phase, result))
