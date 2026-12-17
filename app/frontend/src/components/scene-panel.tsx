export function ScenePanel({mapMode}: {mapMode: "2d" | "3d"}) {
  const is3d = mapMode === "3d";
  return (
    <section className="panel panel-map">
      <div className="map-toolbar">
        <div className="map-title-wrap">
          <h2>팹 실시간 지도</h2>
          <div className="mode-switch" role="group" aria-label="지도 클릭 모드">
            <button type="button" className="seg-btn active" id="mode-single" data-mode="single">단일 조작</button>
            <button type="button" className="seg-btn" id="mode-multi" data-mode="multi">다중 칸 선택</button>
          </div>
          <span className="trip-banner" id="trip-banner" hidden>
            <strong id="trip-banner-text">도착 설비를 지도에서 누르세요</strong>
            <button type="button" className="btn btn-xs btn-ghost" id="btn-cancel-trip">취소</button>
          </span>
        </div>

        <div className="map-legend">
          <span className="leg"><i className="sw sw-raw"></i>미완 Pod</span>
          <span className="leg"><i className="sw sw-done"></i>완성 Pod</span>
          <span className="leg"><i className="sw sw-verified"></i>빈 칸</span>
          <span className="leg"><i className="sw sw-route"></i>목적지 방향</span>
          <span className="coord-readout" id="coord-readout">X 0.00 · Y 0.00 m</span>
        </div>
      </div>

      <div className="map-stage" id="map-stage">
        {is3d ? <>
          <div id="viewport" className="viewport absolute inset-0" aria-label="3D 팹 장면"></div>
          <div id="markers" className="markers pointer-events-none absolute inset-0" aria-label="3D 지도 객체"></div>
        </> : (
          <svg id="fab-svg" className="block h-full w-full select-none" viewBox="0 0 1086 790" role="group" aria-label="팹 실시간 설비 및 로봇 지도" />
        )}
        <div id="loading" className="map-loading" role="status">지도를 여는 중</div>
        {is3d && <div className="map3d-controls" role="group" aria-label="3D 지도 시점">
          <span id="map3d-status" className="map3d-status" role="status"></span>
          <span id="worker-status" className="map3d-status" role="status" hidden></span>
          <button type="button" className="btn btn-xs btn-ghost" id="view-iso" aria-pressed="true">3D</button>
          <button type="button" className="btn btn-xs btn-ghost" id="view-top" aria-pressed="false">평면</button>
          <button type="button" className="btn btn-xs btn-ghost" id="follow" aria-pressed="false" disabled>AMR 추적</button>
          <button type="button" className="btn btn-xs btn-cyan" id="play" hidden>운반 시연</button>
        </div>}
        <section className="map3d-detail" id="map-popover" aria-labelledby="pop-title" hidden>
          <header className="pop-head">
            <strong id="pop-title">—</strong>
            <button type="button" className="pop-close" id="pop-close" aria-label="닫기">✕</button>
          </header>
          <div className="map-slot-grid" id="map-slot-grid" role="group" aria-label="스토커 슬롯" hidden></div>
          <div className="pop-body" id="pop-body"></div>
          {is3d && <div id="camera-panel" className="camera-panel" hidden>
            <div className="camera-toolbar">
              <span className="camera-label">가상 카메라</span>
              <div id="camera-views" className="camera-views" role="group" aria-label="카메라 선택"></div>
            </div>
            <canvas id="robot-camera" aria-label="선택한 AMR의 가상 카메라"></canvas>
            <p id="camera-status" className="camera-status" role="status" hidden></p>
          </div>}
        </section>
      </div>

      <div className="map-footer">
        <span><b>선반</b> → 슬롯 선택 · <b>Shift+빈 칸 클릭</b> → 일괄 선택 · <b>Pod</b> → 운반/제거 · <b>AMR</b> → {is3d ? "카메라" : "상태"}</span>
      </div>
    </section>
  );
}
