export function ControlBar({mapMode}: {mapMode: "2d" | "3d"}) {
  return (
    <header className="topbar">
      <div className="brand-group">
        <div className="brand-mark" aria-hidden="true">
          <span></span><span></span><span></span><span></span>
        </div>
        <div>
          <div className="brand-title">
            <h1>FABFLOW</h1>
            <span className="badge badge-mode" id="mode-badge">연결 확인 중</span>
            <span className="badge badge-cap" id="cap-badge">용량 —</span>
          </div>
          <div className="brand-sub">반도체 팹 자율물류 통합 관제 시스템</div>
        </div>
      </div>

      {/* 연결 상태 인디케이터 */}
      <div className="status-cluster">
        <div className="status-pill" id="pill-server" data-state="warn">
          <i className="dot"></i><span>관제 서버</span><strong id="st-server">확인 중</strong>
        </div>
        <div className="status-pill" id="pill-isaac" data-state="warn">
          <i className="dot"></i><span>Isaac · 브리지</span><strong id="st-isaac">대기</strong>
        </div>
        <div className="status-pill" id="pill-stock" data-state="warn">
          <i className="dot"></i><span>재고 편집</span><strong id="st-stock">대기</strong>
        </div>
      </div>

      {/* 런처 통합 운전 설정 */}
      <div className="launcher-cluster" id="launcher-bar" data-online="false" title="관제 런처 연동 운전 설정">
        <div className="launcher-fields">
          <label>로봇
            <select id="cfg-amrs" defaultValue="4" disabled>
              <option value="1">1대</option>
              <option value="2">2대</option>
              <option value="3">3대</option>
              <option value="4">4대</option>
            </select>
          </label>
          <label>적재
            <select id="cfg-cap" defaultValue="2" disabled>
              <option value="1">1개</option>
              <option value="2">2개</option>
              <option value="3">3개</option>
              <option value="4">4개</option>
            </select>
          </label>
          <label title="충전소(c1~c4)에 세워 두는 로봇. 물리 · 카메라 없이 모양만 놓습니다.">충전소
            <select id="cfg-parked" defaultValue="0" disabled>
              <option value="0">0대</option>
              <option value="1">1대</option>
              <option value="2">2대</option>
              <option value="3">3대</option>
              <option value="4">4대</option>
            </select>
          </label>
          <label title="공장 안을 돌아다니는 작업자(사람). 물리 없이 모양만 움직이고, 로봇은 센서로 보고 피합니다.">작업자
            <select id="cfg-workers" defaultValue="0" disabled>
              <option value="0">0명</option>
              <option value="1">1명</option>
              <option value="2">2명</option>
              <option value="3">3명</option>
              <option value="4">4명</option>
            </select>
          </label>
          <label className="chk-label">
            <input type="checkbox" id="cfg-gui" defaultChecked disabled />
            <span>Isaac 화면</span>
          </label>
        </div>
        <div className="launcher-btns">
          <button type="button" className="btn btn-sm btn-cyan" id="btn-launch-start" disabled>시작</button>
          <button type="button" className="btn btn-sm btn-danger-outline" id="btn-launch-stop" disabled>정지</button>
        </div>
        <span className="launcher-state" id="launcher-state">런처 미연결</span>
      </div>

      {/* 핵심 제어 버튼 */}
      <div className="action-cluster">
        <button type="button" className="btn btn-pause" id="btn-pause" disabled>
          <span className="pause-icon" id="pause-icon">⏸</span>
          <span id="pause-label">일시정지</span>
        </button>
        <button type="button" className="btn btn-sm btn-ghost" id="btn-demo" title="가짜 시뮬레이션 자료로 UI 미리보기">데모 모드</button>
        <a className="btn btn-sm btn-ghost" href={mapMode === "3d" ? "/v2-2d" : "/"}>{mapMode === "3d" ? "2D 지도" : "3DX 지도"}</a>
        <a className="btn btn-sm btn-ghost" href="/classic" title="기존 관제 화면으로 이동">기존 화면</a>
      </div>
    </header>
  );
}
