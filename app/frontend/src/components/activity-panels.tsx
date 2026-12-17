export function ActivityPanels() {
  return (
    <aside className="col-right">
      <section className="panel panel-amrs">
        <div className="panel-head">
          <h2>AMR 실시간 상태</h2>
          <span className="panel-hint" id="amr-summary-hint">4대</span>
        </div>
        <div className="amr-list" id="amr-list"></div>
      </section>

      <section className="panel panel-dispatch">
        <div className="panel-head">
          <h2>배차 결정 근거 (비용 비교)</h2>
          <span className="panel-hint">최근 5건</span>
        </div>
        <div className="dispatch-list" id="dispatch-list">
          <div className="empty-hint">배차 기록이 들어오면 로봇별 예상 시간 비교가 표시됩니다.</div>
        </div>
      </section>

      <section className="panel panel-trend">
        <div className="panel-head">
          <h2>실시간 가동 · 완료 추이</h2>
          <div className="trend-legend">
            <span className="tl-cyan">● 가동 AMR</span>
            <span className="tl-green">● 완료 Pod</span>
          </div>
        </div>
        <div className="trend-wrap">
          <svg id="trend-svg" viewBox="0 0 340 92" preserveAspectRatio="none" aria-label="실시간 가동 및 완료 Pod 추이 그래프"></svg>
        </div>
      </section>
    </aside>
  );
}
