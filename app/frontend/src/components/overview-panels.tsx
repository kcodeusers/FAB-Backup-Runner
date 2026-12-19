export function OverviewPanels() {
  return (
    <aside className="col-left">
      {/* KPI 원형 게이지 타일 */}
      <section className="panel panel-kpi">
        <div className="panel-head">
          <h2>실시간 가동 요약</h2>
          <span className="clock" id="sys-clock">--:--:--</span>
        </div>
        <div className="gauge-row">
          <div className="gauge-card">
            <svg className="arc-gauge" viewBox="0 0 120 120" aria-hidden="true">
              <circle className="arc-bg" cx="60" cy="60" r="46"></circle>
              <circle className="arc-val arc-cyan" id="gauge-amr" cx="60" cy="60" r="46" strokeDasharray="289" strokeDashoffset="289"></circle>
            </svg>
            <div className="gauge-center">
              <strong id="kpi-amr-active">0/0</strong>
              <span>AMR 가동</span>
            </div>
            <div className="gauge-meta">
              <span className="tag-cyan">작업 <b id="kpi-amr-work">0</b></span>
              <span className="tag-muted">대기 <b id="kpi-amr-idle">0</b></span>
              <span className="tag-red">고장 <b id="kpi-amr-fault">0</b></span>
            </div>
          </div>

          <div className="gauge-card">
            <svg className="arc-gauge" viewBox="0 0 120 120" aria-hidden="true">
              <circle className="arc-bg" cx="60" cy="60" r="46"></circle>
              <circle className="arc-val arc-green" id="gauge-done" cx="60" cy="60" r="46" strokeDasharray="289" strokeDashoffset="289"></circle>
            </svg>
            <div className="gauge-center">
              <strong id="kpi-pod-done">0</strong>
              <span>완료 Pod</span>
            </div>
            <div className="gauge-meta">
              <span className="tag-orange">선반 <b id="kpi-pod-shelf">0</b></span>
              <span className="tag-cyan">운반 <b id="kpi-pod-amr">0</b></span>
              <span className="tag-blue">장비 <b id="kpi-pod-tool">0</b></span>
            </div>
          </div>
        </div>

        <div className="stat-strip">
          <div className="stat-box">
            <span className="stat-label">전체 Pod</span>
            <strong className="stat-num" id="kpi-pod-total">0</strong>
          </div>
          <div className="stat-box">
            <span className="stat-label">공정 가동</span>
            <strong className="stat-num text-cyan" id="kpi-tools-busy">0/8</strong>
          </div>
          <div className="stat-box">
            <span className="stat-label">배차 방식</span>
            <strong className="stat-num stat-sm" id="kpi-dispatch-mode">—</strong>
          </div>
        </div>
      </section>

      {/* 지도 선택 기반 Pod 일괄 추가 패널 */}
      <section className="panel panel-batch">
        <div className="panel-head">
          <h2>Pod 일괄 추가</h2>
          <span className="panel-hint" id="batch-count">0칸 선택</span>
        </div>
        <p className="batch-desc">지도에서 선반(s1~s8)의 빈 칸을 눌러 담거나 아래 빠른 선택을 누르세요. 추가 중 자동으로 라인을 일시정지하고 차례로 확인합니다.</p>
        <div className="batch-presets">
          <button type="button" className="btn btn-xs btn-ghost" id="btn-pick-verified" title="s1~s4의 윗단(Slot_4~6) 빈 칸을 모두 선택">s1~s4 윗단 담기</button>
          <button type="button" className="btn btn-xs btn-ghost" id="btn-pick-s14" title="s1~s4에 각 1개씩 빈 칸 선택">s1~s4 각 1개</button>
          <button type="button" className="btn btn-xs btn-ghost" id="btn-batch-clear">비우기</button>
        </div>
        <div className="batch-chips" id="batch-chips">
          <span className="empty-hint">지도에서 빈 칸을 클릭해 담아 보세요</span>
        </div>
        <div className="batch-progress" id="batch-progress" hidden>
          <div className="batch-progress-bar"><div id="batch-progress-fill"></div></div>
          <span id="batch-progress-text">처리 중...</span>
        </div>
        <div className="batch-actions">
          <button type="button" className="btn btn-cyan btn-full" id="btn-batch-run" disabled>선택한 칸에 Pod 한꺼번에 추가</button>
        </div>
      </section>

      {/* 알림 및 거부 사유 패널 */}
      <section className="panel panel-alerts">
        <div className="panel-head">
          <h2>관제 알림 · 거부 사유</h2>
          <button type="button" className="btn btn-xs btn-ghost" id="btn-clear-alerts">지우기</button>
        </div>
        <div className="restore-banner" id="restore-banner" hidden>
          <div id="restore-text"></div>
          <button type="button" className="btn btn-xs btn-orange" id="btn-restore">이전 Isaac 종료 확인 · 재고 및 운반 복구</button>
        </div>
        <div className="wait-banner" id="wait-banner" hidden></div>
        <ul className="alert-list" id="alert-list">
          <li className="alert-item info"><span className="al-time">--:--</span><span className="al-msg">관제 시스템 준비 중</span></li>
        </ul>
      </section>
    </aside>
  );
}
