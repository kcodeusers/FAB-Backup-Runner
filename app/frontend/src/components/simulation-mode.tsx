"use client";

import {useRef, useState} from "react";

const replays = [
  {id: "oht-failure", label: "OHT 고장 · 메인 레일 정체"},
  {id: "b5-closure", label: "B5 레일 차단 · AMR 대체 운반"},
  {id: "normal-operation", label: "평상시 · 메인 레일 병목"},
] as const;

export function SimulationMode() {
  const dialog = useRef<HTMLDialogElement>(null);
  const [selected, setSelected] = useState<(typeof replays)[number] | null>(null);

  return (
    <>
      <button
        type="button"
        className="btn btn-sm btn-ghost"
        aria-haspopup="dialog"
        onClick={() => dialog.current?.showModal()}
      >
        시뮬 모드
      </button>
      <dialog
        ref={dialog}
        className="simulation-dialog"
        aria-labelledby="simulation-title"
        onClose={() => setSelected(null)}
        onKeyDown={(event) => {
          if (event.key === "Escape") event.stopPropagation();
        }}
      >
        <div className="simulation-content">
          <div className="simulation-header">
            <h2 id="simulation-title">OHT 시뮬레이션</h2>
            <form method="dialog">
              <button type="submit" className="btn btn-sm btn-ghost">닫기</button>
            </form>
          </div>
          <div className="simulation-options" role="group" aria-label="OHT 시연 선택">
            {replays.map((replay) => (
              <button
                key={replay.id}
                type="button"
                className={`btn btn-sm btn-ghost${selected === replay ? " active" : ""}`}
                aria-pressed={selected === replay}
                onClick={() => setSelected(replay)}
              >
                {replay.label}
              </button>
            ))}
          </div>
          {selected ? (
            <iframe
              key={selected.id}
              className="simulation-frame"
              title={selected.label}
              src={`/scene/oht/${selected.id}.html`}
              sandbox="allow-scripts"
            />
          ) : (
            <p className="simulation-empty">재생할 시연을 선택하세요.</p>
          )}
        </div>
      </dialog>
    </>
  );
}
