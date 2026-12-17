import type { Metadata } from "next";
import { ClassicRuntime } from "../../src/features/classic/classic-runtime";

export const metadata: Metadata = { title: "FabFlow 관제" };

export default function ClassicPage() {
  return (
    <ClassicRuntime>
      <header>
        <div><span className="mode" id="mode">ROS 2 · 모사 운전</span><h1>FabFlow 관제</h1></div>
        <div className="controls">
          <a href="/v2.html">v2 화면</a>
          <span id="connection" role="status">연결 확인 중</span>
          <button id="pause" disabled>일시정지</button>
        </div>
      </header>
      <main>
        <section aria-labelledby="map-title">
          <h2 id="map-title">시험 팹 설비 배치</h2>
          <img id="facility-map-image" className="facility-map" src="/fab_dual_ports.png" width={1935} height={954}
            alt="두 섹터 실습맵. 장비별 Pod 투입 및 배출 포트와 스토커, 충전 구역." />
        </section>
        <section aria-labelledby="flow-title">
          <h2 id="flow-title">설비 재고</h2>
          <div id="facility-catalog" className="flow"></div>
          <p className="flow-help" id="legacy-help">모사 운전 재고는 s3와 tool1에만 표시됩니다.</p>
          <div id="flow" className="flow"></div>
        </section>
        <section id="stock-operations" hidden aria-labelledby="stock-title">
          <h2 id="stock-title">스토커 재고 편집</h2>
          <form id="stock-add" className="fleet-form">
            <label>Pod ID <input name="pod" required maxLength={64} pattern={String.raw`[A-Za-z0-9_\-]+`} /></label>
            <label>스토커 <select name="facility" required></select></label>
            <label>빈 칸 <select name="port" required></select></label>
            <button disabled>Pod 추가</button>
          </form>
          <form id="stock-remove" className="fleet-form">
            <label>제거할 Pod <select name="pod" required></select></label>
            <button disabled>Pod 제거</button>
          </form>
          <p id="stock-status" className="flow-help" role="status"></p>
          <p id="stock-restore-status" className="flow-help" role="status"></p>
          <button id="stock-restore" type="button" hidden disabled>이전 Isaac 종료 확인 및 저장 재고 복원</button>
        </section>
        <section id="fleet-operations" hidden aria-labelledby="fleet-title">
          <h2 id="fleet-title">운반 지시</h2>
          <form id="pod-register" className="fleet-form">
            <label>실물 Pod ID <input name="pod" required maxLength={64} pattern={String.raw`[A-Za-z0-9_\-]+`} /></label>
            <label>현재 설비 <select name="facility" required></select></label>
            <label>현재 칸 <select name="port" required></select></label>
            <button>기존 Pod 위치만 등록</button>
          </form>
          <form id="fleet-trip" className="fleet-form" aria-describedby="fleet-trip-hint">
            <label>AMR <select name="device" required></select></label>
            <label>운반할 Pod <select name="pod" required></select></label>
            <label>도착 설비 <select name="destination" required></select></label>
            <label>도착 칸·포트 <select name="port" required></select></label>
            <label>AMR 랙 칸 <select name="rack_slot" required></select></label>
            <button>운반 지시</button>
          </form>
          <p id="fleet-trip-hint" className="flow-help" role="status"></p>
        </section>
        <section aria-labelledby="device-title">
          <h2 id="device-title">AMR 상태</h2>
          <div className="table-wrap">
            <table>
              <thead><tr><th>장치</th><th>상태</th><th>Pod</th><th>작업 구간</th><th>진행률</th><th>시험 제어</th></tr></thead>
              <tbody id="devices"></tbody>
            </table>
          </div>
          <p id="message" role="status"></p>
        </section>
      </main>
    </ClassicRuntime>
  );
}
