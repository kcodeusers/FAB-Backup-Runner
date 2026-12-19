-- location은 배차 서비스 ROUTE의 위치 번호입니다. processed는 해당 위치의 공정이 끝났는지 나타냅니다.
CREATE TABLE IF NOT EXISTS pods (
    id TEXT PRIMARY KEY, location INTEGER NOT NULL, processed INTEGER NOT NULL
);
-- device와 pod를 각각 유일하게 유지해 동일 장치나 Pod에 두 작업이 동시에 배정되는 것을 방지합니다.
CREATE TABLE IF NOT EXISTS jobs (
    device TEXT PRIMARY KEY, id TEXT NOT NULL, pod TEXT UNIQUE NOT NULL,
    source INTEGER NOT NULL, destination INTEGER NOT NULL, seconds REAL NOT NULL
);
-- 시험용 장애 상태를 저장합니다. 장치 연결 여부는 최근 보고 시각으로 판단합니다.
CREATE TABLE IF NOT EXISTS faults (device TEXT PRIMARY KEY);
-- 라인 보류는 설비별 값과 별개로 단일 행에 저장합니다.
CREATE TABLE IF NOT EXISTS line (
    id INTEGER PRIMARY KEY CHECK (id = 1), paused INTEGER NOT NULL
);

-- AMR 운반 예약은 jobs에 두고, 각 Action 단계와 적재 결과는 재시작 이후에도 별도로 복원합니다.
CREATE TABLE IF NOT EXISTS practice_trip (
    job_id TEXT PRIMARY KEY, phase TEXT NOT NULL, load_result TEXT NOT NULL DEFAULT '{}'
);

-- 팀 배치의 재고는 설비와 물리 칸으로 관리합니다. 같은 칸에 두 Pod를 등록할 수 없습니다.
CREATE TABLE IF NOT EXISTS fleet_pods (
    pod TEXT PRIMARY KEY, facility TEXT NOT NULL, port TEXT NOT NULL,
    UNIQUE (facility, port)
);

-- 하역 결과로 재고를 확정해도 로봇이 도킹 구역을 벗어나기 전까지 설비를 다른 AMR에 배정하지 않습니다.
CREATE TABLE IF NOT EXISTS fleet_docks (
    facility TEXT PRIMARY KEY, device TEXT NOT NULL UNIQUE
);

CREATE TABLE IF NOT EXISTS database_mode (
    id INTEGER PRIMARY KEY CHECK (id = 1), mode TEXT NOT NULL
);

-- 공정 Pod는 배출이 확인될 때까지 장비 내부에서 관리합니다.
CREATE TABLE IF NOT EXISTS fleet_tool_process (
    facility TEXT PRIMARY KEY,
    pod TEXT NOT NULL UNIQUE,
    cycle_id TEXT NOT NULL UNIQUE,
    phase TEXT NOT NULL CHECK (phase IN ('awaiting_intake', 'processing', 'awaiting_pickup')),
    input_port TEXT NOT NULL,
    output_port TEXT
);

-- Isaac 적용 확인 전에는 확정 재고와 배차를 바꾸지 않고 편집 요청을 DB에 보관합니다.
CREATE TABLE IF NOT EXISTS fleet_stock_edits (
    id TEXT PRIMARY KEY,
    action TEXT NOT NULL CHECK (action IN ('add', 'remove')),
    pod TEXT NOT NULL,
    facility TEXT NOT NULL,
    port TEXT NOT NULL,
    station TEXT NOT NULL,
    arm_port TEXT NOT NULL,
    status TEXT NOT NULL DEFAULT 'pending' CHECK (status IN ('pending', 'applied', 'rejected')),
    reason TEXT NOT NULL DEFAULT '',
    created_at REAL NOT NULL DEFAULT 0
);
CREATE UNIQUE INDEX IF NOT EXISTS fleet_stock_edits_facility_pending
    ON fleet_stock_edits (facility) WHERE status = 'pending';
CREATE UNIQUE INDEX IF NOT EXISTS fleet_stock_edits_pod_pending
    ON fleet_stock_edits (pod) WHERE status = 'pending';

-- Keep verification out of the creation queue even when a previous server opens this database.
CREATE TABLE IF NOT EXISTS fleet_stock_registrations (
    id TEXT PRIMARY KEY,
    pod TEXT NOT NULL,
    facility TEXT NOT NULL,
    port TEXT NOT NULL,
    station TEXT NOT NULL,
    arm_port TEXT NOT NULL,
    status TEXT NOT NULL DEFAULT 'pending' CHECK (status IN ('pending', 'applied', 'rejected')),
    reason TEXT NOT NULL DEFAULT '',
    created_at REAL NOT NULL DEFAULT 0
);
CREATE VIEW IF NOT EXISTS fleet_stock_operations AS
    SELECT id, action, pod, facility, port, station, arm_port, status, reason, created_at, rowid AS sequence
    FROM fleet_stock_edits
    UNION ALL
    SELECT id, 'register', pod, facility, port, station, arm_port, status, reason, created_at, rowid
    FROM fleet_stock_registrations;
CREATE TRIGGER IF NOT EXISTS fleet_stock_edits_guard_registration
    BEFORE INSERT ON fleet_stock_edits
    WHEN NEW.status = 'pending' AND EXISTS (
        SELECT 1 FROM fleet_stock_registrations
        WHERE status = 'pending' AND (facility = NEW.facility OR pod = NEW.pod)
    )
    BEGIN SELECT RAISE(ABORT, 'pending Pod registration'); END;

-- Scene ownership is persistent and never expires into automatic takeover.
CREATE TABLE IF NOT EXISTS fleet_scene_owner (
    id INTEGER PRIMARY KEY CHECK (id=1), scene_id TEXT NOT NULL, seen_at REAL NOT NULL
);
CREATE TABLE IF NOT EXISTS fleet_scene_claims (
    kind TEXT NOT NULL, operation_id TEXT NOT NULL, scene_id TEXT NOT NULL,
    PRIMARY KEY (kind, operation_id)
);
CREATE TABLE IF NOT EXISTS fleet_stock_results (
    edit_id TEXT PRIMARY KEY, scene_id TEXT NOT NULL, ok INTEGER NOT NULL, reason TEXT NOT NULL
);
CREATE TABLE IF NOT EXISTS fleet_tool_events (
    cycle_id TEXT NOT NULL, event TEXT NOT NULL, facility TEXT NOT NULL,
    pod TEXT NOT NULL, port TEXT NOT NULL, PRIMARY KEY (cycle_id, event)
);
CREATE TABLE IF NOT EXISTS fleet_scene_recovery (
    id TEXT PRIMARY KEY, details TEXT NOT NULL
);
CREATE TABLE IF NOT EXISTS fleet_stock_restore (
    id INTEGER PRIMARY KEY CHECK (id=1),
    request_id TEXT NOT NULL,
    scene_id TEXT NOT NULL,
    plan TEXT NOT NULL,
    result TEXT,
    status TEXT NOT NULL CHECK (status IN ('pending', 'applied', 'mismatch')),
    reason TEXT NOT NULL DEFAULT ''
);

-- 여러 Pod를 싣는 AMR의 임시 운반 작업. 순서를 보존해 마지막 적재부터 하역합니다.
CREATE TABLE IF NOT EXISTS fleet_held (
    seq INTEGER PRIMARY KEY AUTOINCREMENT,
    device TEXT NOT NULL, id TEXT NOT NULL, pod TEXT UNIQUE NOT NULL,
    source INTEGER NOT NULL, destination INTEGER NOT NULL, seconds REAL NOT NULL
);
