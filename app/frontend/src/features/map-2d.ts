import type {ControlState} from "../types/control";
import {requiredElement} from "../types/dom";
import type {MapCallbacks, MapController, MapOptions} from "./map-controller";
import {AMR_COLORS, PROCESS_KR, SHELF_GEOM, TOOL_GEOM, getCarriedPods, getPodStage} from "./map-data";

interface Motion {
  x: number; y: number; deg: number;
  fx: number; fy: number; fdeg: number;
  tx: number; ty: number; tdeg: number;
  t0: number; dur: number; last: number;
  g?: SVGGElement; body?: SVGGElement;
}

const SVG_NS = "http://www.w3.org/2000/svg";
const MAP_SCALE = 37.5;
const MAP_PAD_X = 18;
const MAP_PAD_Y = 20;
const WORLD_MIN_X = -21.0;
const WORLD_MAX_Y = 18.0;

const toX = (wx: number) => MAP_PAD_X + (wx - WORLD_MIN_X) * MAP_SCALE;
const toY = (wy: number) => MAP_PAD_Y + (WORLD_MAX_Y - wy) * MAP_SCALE;
const toWorld = (sx: number, sy: number) => [
  WORLD_MIN_X + (sx - MAP_PAD_X) / MAP_SCALE,
  WORLD_MAX_Y - (sy - MAP_PAD_Y) / MAP_SCALE,
];

// nav_map_dual.json (54개 구조물 좌표)
const WALL_BOXES = [
  {name:"Walls/S_L", min:[-21.0,-2.075], max:[-8.0,-1.925]},
  {name:"Walls/S_R", min:[-6.0,-2.075], max:[7.0,-1.925]},
  {name:"Walls/N", min:[-21.0,17.925], max:[7.0,18.075]},
  {name:"Walls/W", min:[-21.075,-2.0], max:[-20.925,18.0]},
  {name:"Walls/E", min:[6.925,-2.0], max:[7.075,18.0]},
  {name:"Door/Frame0", min:[-8.08,-2.1], max:[-8.0,-1.9]},
  {name:"Door/Frame1", min:[-6.0,-2.1], max:[-5.92,-1.9]},
  {name:"Walls/Pillar0", min:[-17.65,-1.925], max:[-17.35,-1.675]},
  {name:"Walls/Pillar1", min:[-17.65,17.675], max:[-17.35,17.925]},
  {name:"Walls/Pillar2", min:[-14.15,-1.925], max:[-13.85,-1.675]},
  {name:"Walls/Pillar3", min:[-14.15,17.675], max:[-13.85,17.925]},
  {name:"Walls/Pillar4", min:[-10.65,-1.925], max:[-10.35,-1.675]},
  {name:"Walls/Pillar5", min:[-10.65,17.675], max:[-10.35,17.925]},
  {name:"Walls/Pillar6", min:[-7.15,17.675], max:[-6.85,17.925]},
  {name:"Walls/Pillar7", min:[-3.65,-1.925], max:[-3.35,-1.675]},
  {name:"Walls/Pillar8", min:[-3.65,17.675], max:[-3.35,17.925]},
  {name:"Walls/Pillar9", min:[-0.15,-1.925], max:[0.15,-1.675]},
  {name:"Walls/Pillar10", min:[-0.15,17.675], max:[0.15,17.925]},
  {name:"Walls/Pillar11", min:[3.35,-1.925], max:[3.65,-1.675]},
  {name:"Walls/Pillar12", min:[3.35,17.675], max:[3.65,17.925]},
  {name:"Walls/Pillar13", min:[-20.925,1.35], max:[-20.675,1.65]},
  {name:"Walls/Pillar14", min:[6.675,1.35], max:[6.925,1.65]},
  {name:"Walls/Pillar15", min:[-20.925,4.85], max:[-20.675,5.15]},
  {name:"Walls/Pillar16", min:[6.675,4.85], max:[6.925,5.15]},
  {name:"Walls/Pillar17", min:[-20.925,8.35], max:[-20.675,8.65]},
  {name:"Walls/Pillar18", min:[6.675,8.35], max:[6.925,8.65]},
  {name:"Walls/Pillar19", min:[-20.925,11.85], max:[-20.675,12.15]},
  {name:"Walls/Pillar20", min:[6.675,11.85], max:[6.925,12.15]},
  {name:"Walls/Pillar21", min:[-20.925,15.35], max:[-20.675,15.65]},
  {name:"Walls/Pillar22", min:[6.675,15.35], max:[6.925,15.65]},
];

const CHARGER_PADS = [
  {id:"c1", x:-18.0, y:16.2},
  {id:"c2", x:-16.0, y:16.2},
  {id:"c3", x:-14.0, y:16.2},
  {id:"c4", x:-12.0, y:16.2},
];

// 로봇 시작 자리 4곳 (6.2)
const HOME_PADS = [
  {id:"amr_1", label:"H1", x:0.0, y:0.0},
  {id:"amr_2", label:"H2", x:-6.0, y:0.5},
  {id:"amr_3", label:"H3", x:-19.28, y:-0.28},
  {id:"amr_4", label:"H4", x:-15.68, y:-0.28},
];

export function mountControlMap({root, selectItem, selectSlot, direction, closeSelection, selectHome}: MapCallbacks): MapController {
  const lifetime = new AbortController();
  const {signal} = lifetime;
  const svg = requiredElement<SVGSVGElement>(root, "fab-svg");
  const amrCount = requiredElement<HTMLSelectElement>(root, "cfg-amrs");
  let layerRoutes: SVGGElement, layerSlots: SVGGElement, layerTools: SVGGElement;
  let layerAmrs: SVGGElement, layerHomes: SVGGElement;
  let animation = 0;
  let selected: string | null = null;
  let current: ControlState | undefined;

  function svgEl<K extends keyof SVGElementTagNameMap>(tag: K, attrs: Record<string, string | number>, parent: SVGElement) {
    const node = document.createElementNS(SVG_NS, tag);
    for (const [name, value] of Object.entries(attrs)) node.setAttribute(name, String(value));
    parent.append(node);
    return node;
  }

  function buildMapBase() {
    svg.replaceChildren();

    const defs = svgEl("defs", {}, svg);
    // 발광 필터
    const glow = svgEl("filter", {id:"glow-cyan", x:"-40%", y:"-40%", width:"180%", height:"180%"}, defs);
    svgEl("feGaussianBlur", {stdDeviation:"3.2", result:"b"}, glow);
    const merge = svgEl("feMerge", {}, glow);
    svgEl("feMergeNode", {in:"b"}, merge);
    svgEl("feMergeNode", {in:"SourceGraphic"}, merge);

    // 바닥 그리드
    const gGrid = svgEl("g", {class:"layer-grid"}, svg);
    svgEl("rect", {
      x: toX(-21), y: toY(18),
      width: 28 * MAP_SCALE, height: 20 * MAP_SCALE,
      fill: "#061122", stroke: "rgba(56,189,248,0.28)", "stroke-width": 1.2,
    }, gGrid);

    for (let x = -20; x <= 6; x += 2) {
      const sx = toX(x);
      svgEl("line", {x1:sx, y1:toY(18), x2:sx, y2:toY(-2), stroke:"rgba(56,189,248,0.07)", "stroke-width":1}, gGrid);
    }
    for (let y = 0; y <= 16; y += 2) {
      const sy = toY(y);
      svgEl("line", {x1:toX(-21), y1:sy, x2:toX(7), y2:sy, stroke:"rgba(56,189,248,0.07)", "stroke-width":1}, gGrid);
    }
    // 중앙 섹터 구분선 (x = -7)
    svgEl("line", {
      x1: toX(-7), y1: toY(18), x2: toX(-7), y2: toY(-2),
      stroke: "rgba(34,211,238,0.16)", "stroke-width": 1.2, "stroke-dasharray": "6 6",
    }, gGrid);

    // 섹터 워터마크
    const lblW = svgEl("text", {x:toX(-14.5), y:toY(1.2), fill:"rgba(56,189,248,0.18)", "font-size":13, "font-weight":700, "text-anchor":"middle", "letter-spacing":"0.14em"}, gGrid);
    lblW.textContent = "WEST SECTOR · 완료 선반 · 장비";
    const lblE = svgEl("text", {x:toX(0), y:toY(1.2), fill:"rgba(56,189,248,0.18)", "font-size":13, "font-weight":700, "text-anchor":"middle", "letter-spacing":"0.14em"}, gGrid);
    lblE.textContent = "EAST SECTOR · 미완 선반 · 장비";

    // 벽 및 기둥
    const gWalls = svgEl("g", {class:"layer-walls"}, svg);
    for (const b of WALL_BOXES) {
      const x = toX(b.min[0]), y = toY(b.max[1]);
      const w = Math.max(2, (b.max[0] - b.min[0]) * MAP_SCALE);
      const h = Math.max(2, (b.max[1] - b.min[1]) * MAP_SCALE);
      svgEl("rect", {
        x, y, width:w, height:h,
        fill: b.name.startsWith("Door") ? "#38bdf8" : "#152b48",
        stroke: "rgba(56,189,248,0.45)", "stroke-width": 0.8,
      }, gWalls);
    }
    const doorTxt = svgEl("text", {x:toX(-7), y:toY(-2) + 14, fill:"#60a5fa", "font-size":10, "text-anchor":"middle"}, gWalls);
    doorTxt.textContent = "출입구";

    // 무선 충전 구역 (c1~c4)
    const gChargers = svgEl("g", {class:"layer-chargers"}, svg);
    for (const c of CHARGER_PADS) {
      const cx = toX(c.x), cy = toY(c.y);
      svgEl("rect", {
        x: cx - 18, y: cy - 18, width: 36, height: 36, rx: 5,
        fill: "rgba(15, 34, 58, 0.85)", stroke: "rgba(56, 189, 248, 0.35)", "stroke-dasharray": "3 2",
      }, gChargers);
      const t = svgEl("text", {x:cx, y:cy + 4, fill:"#7f9ec2", "font-size":11, "font-weight":700, "text-anchor":"middle"}, gChargers);
      t.textContent = c.id;
    }

    // 동적 레이어들 (순서: 시작자리 -> 이동경로 -> 장비 -> 선반슬롯 -> 로봇)
    layerHomes = svgEl("g", {class:"layer-homes"}, svg);
    layerRoutes = svgEl("g", {class:"layer-routes"}, svg);
    layerTools = svgEl("g", {class:"layer-tools"}, svg);
    layerSlots = svgEl("g", {class:"layer-slots"}, svg);
    layerAmrs = svgEl("g", {class:"layer-amrs"}, svg);

    // 좌표 hover 표시
    svg.addEventListener("mousemove", e => {
      const pt = svg.createSVGPoint();
      pt.x = e.clientX; pt.y = e.clientY;
      const matrix = svg.getScreenCTM();
      if (!matrix) return;
      const local = pt.matrixTransform(matrix.inverse());
      const [wx, wy] = toWorld(local.x, local.y);
      direction(wx, wy);
    }, {signal});
    svg.addEventListener("click", e => {
      if (e.target === svg || (e.target instanceof Element && e.target.closest(".layer-grid"))) closeSelection();
    }, {signal});
  }



  function renderHomePads() {
    layerHomes.replaceChildren();
    const wantAmrs = Number(amrCount.value) || 4;

    HOME_PADS.forEach((pad, idx) => {
      const num = idx + 1;
      const enabled = num <= wantAmrs;
      const g = svgEl("g", {class:"svg-home-pad"}, layerHomes);
      const cx = toX(pad.x), cy = toY(pad.y);
      svgEl("circle", {
        cx, cy, r: 15,
        fill: enabled ? "rgba(34,211,238,0.12)" : "rgba(15,23,42,0.5)",
        stroke: enabled ? "rgba(34,211,238,0.65)" : "rgba(100,116,139,0.4)",
        "stroke-width": enabled ? 1.5 : 1,
        "stroke-dasharray": enabled ? "" : "3 3",
      }, g);
      const t = svgEl("text", {
        x: cx, y: cy + 4, "text-anchor": "middle",
        "font-size": 10, "font-weight": 700,
        fill: enabled ? "#67e8f9" : "#64748b",
      }, g);
      t.textContent = pad.label;

      g.addEventListener("click", e => {
        e.stopPropagation();
        selectHome(num);
        renderHomePads();
      });
    });
  }

  function renderTools(state: ControlState, options: MapOptions) {
    layerTools.replaceChildren();
    const validTripDests = options.destinations;

    for (const [tid, gdef] of Object.entries(TOOL_GEOM)) {
      const fs = state?.facility_status?.[tid];
      const pStatus = fs?.process_status || "available";
      const isTarget = validTripDests.has(tid);

      const g = svgEl("g", {class: `svg-tool${isTarget ? " trip-target" : ""}`, role: "button", "aria-label": tid}, layerTools);
      const x = toX(gdef.min[0]), y = toY(gdef.max[1]);
      const w = (gdef.max[0] - gdef.min[0]) * MAP_SCALE;
      const h = (gdef.max[1] - gdef.min[1]) * MAP_SCALE;

      let fill = "#0c223f";
      let stroke = "rgba(56,189,248,0.55)";
      if (pStatus === "processing") { fill = "#0e3152"; stroke = "#22d3ee"; }
      else if (pStatus === "awaiting_pickup") { fill = "#0d332a"; stroke = "#22c55e"; }
      else if (pStatus === "awaiting_intake") { fill = "#33240d"; stroke = "#f59e0b"; }
      else if (fs?.reserved_by) { fill = "#122b4a"; stroke = "#38bdf8"; }

      svgEl("rect", {
        class: "tool-body",
        x, y, width: w, height: h, rx: 6,
        fill, stroke, "stroke-width": 1.6,
      }, g);

      // 장비 이름 + 서브라벨
      const cx = x + w / 2, cy = y + h / 2;
      const tName = svgEl("text", {
        x: cx, y: cy - 3, "text-anchor": "middle",
        fill: "#f0f9ff", "font-size": 12.5, "font-weight": 800,
      }, g);
      tName.textContent = tid;

      const tSub = svgEl("text", {
        x: cx, y: cy + 12, "text-anchor": "middle",
        fill: pStatus === "awaiting_pickup" ? "#86efac" : pStatus === "processing" ? "#67e8f9" : "#7f9ec2",
        "font-size": 9.5, "font-weight": 600,
      }, g);
      tSub.textContent = fs ? (PROCESS_KR[pStatus] || gdef.sub) : gdef.sub;

      // 투입/배출 포트 점 표시 + Pod 표시
      const pods = fs?.pods || {};
      const pp = state?.facilities?.[tid]?.process_ports || {input: tid === "tool5" ? "IO1" : "LP1", output: tid === "tool5" ? "IO0" : "LP0"};
      const inPod = Object.entries(pods).find(([, p]) => p === pp.input)?.[0];
      const outPod = Object.entries(pods).find(([, p]) => p === pp.output)?.[0];

      const ix = toX(gdef.inPort[0]), iy = toY(gdef.inPort[1]);
      svgEl("rect", {
        x: ix - 6, y: iy - 6, width: 12, height: 12, rx: 2,
        fill: inPod ? "#f59e0b" : "rgba(245,158,11,0.18)",
        stroke: "#f59e0b", "stroke-width": 1.2,
      }, g);

      const ox = toX(gdef.outPort[0]), oy = toY(gdef.outPort[1]);
      svgEl("rect", {
        x: ox - 6, y: oy - 6, width: 12, height: 12, rx: 2,
        fill: outPod ? "#22c55e" : "rgba(34,197,94,0.18)",
        stroke: "#22c55e", "stroke-width": 1.2,
      }, g);

      // 가공 중인 Pod 뱃지
      if (pStatus === "processing" && fs?.process?.pod) {
        svgEl("circle", {cx: x + w - 10, cy: y + 10, r: 4.5, fill: "#22d3ee", filter: "url(#glow-cyan)"}, g);
      }

      g.addEventListener("click", e => {
        e.stopPropagation();
        selectItem(tid, e);
      });
    }
  }

  function renderShelves(state: ControlState, options: MapOptions) {
    layerSlots.replaceChildren();
    const validTripDests = options.destinations;

    for (const [sid, sdef] of Object.entries(SHELF_GEOM)) {
      const fs = state?.facility_status?.[sid];
      const isDone = sdef.kind === "done_stocker";
      const isTarget = validTripDests.has(sid);
      const podsByPort: Record<string,string> = {};
      for (const [pod, port] of Object.entries(fs?.pods || {})) podsByPort[port] = pod;
      const addable = new Set(fs?.stock_add_ports || []);

      const g = svgEl("g", {class: "svg-shelf"}, layerSlots);
      const bx = toX(sdef.min[0]), by = toY(sdef.max[1]);
      const bw = (sdef.max[0] - sdef.min[0]) * MAP_SCALE;
      const bh = (sdef.max[1] - sdef.min[1]) * MAP_SCALE;

      // 선반 본체 (클릭하면 선반 빠른 Pod 추가 팝업)
      const bodyRect = svgEl("rect", {
        class: isDone ? "" : "svg-shelf-hit",
        x: bx, y: by, width: bw, height: bh, rx: 3,
        fill: isDone ? "rgba(22, 101, 52, 0.35)" : "rgba(180, 83, 9, 0.28)",
        stroke: isTarget ? "#fbbf24" : fs?.reserved_by ? "#38bdf8" : (isDone ? "rgba(34,197,94,0.65)" : "rgba(245,158,11,0.65)"),
        "stroke-width": isTarget ? 2.4 : 1.3,
      }, g);

      // 선반 이름표
      let lx, ly, anchor = "middle";
      if (sdef.dir === "N") { lx = bx + bw / 2; ly = by - 5; }
      else if (sdef.dir === "E") { lx = bx - 44; ly = by + bh / 2 + 4; anchor = "end"; }
      else { lx = bx + bw + 44; ly = by + bh / 2 + 4; anchor = "start"; }

      const lbl = svgEl("text", {
        class: isDone ? "" : "svg-shelf-hit",
        x: lx, y: ly, "text-anchor": anchor,
        fill: isDone ? "#86efac" : "#fcd34d",
        "font-size": 11.5, "font-weight": 800,
      }, g);
      lbl.textContent = sdef.dir === "N" && fs?.reserved_by
        ? `${sid} · ${fs.reserved_by.replace("amr_", "A")}`
        : sid;

      if (!isDone) {
        const openQuick = (e: MouseEvent) => {
          e.stopPropagation();
          selectItem(sid, e);
        };
        bodyRect.addEventListener("click", openQuick);
        lbl.addEventListener("click", openQuick);
      }

      if (fs?.reserved_by && sdef.dir !== "N") {
        const rlbl = svgEl("text", {
          x: lx, y: ly + 11, "text-anchor": anchor,
          fill: "#38bdf8", "font-size": 8.5, "font-weight": 700,
        }, g);
        rlbl.textContent = `예약:${fs.reserved_by.replace("amr_", "A")}`;
      }

      // 4열 × 2단 인터랙티브 슬롯 그리드 (C0..C3, 상단 Slot_4..7 / 하단 Slot_0..3)
      const sz = 13.5, gap = 2;
      for (let col = 0; col < 4; col++) {
        for (let tier = 0; tier < 2; tier++) {
          // tier 0: Slot_4..7 (확인된 상단 칸을 안쪽에 배치해 클릭하기 쉽게), tier 1: Slot_0..3
          const slotName = `Slot_${tier === 0 ? col + 4 : col}`;
          const podId = podsByPort[slotName] || null;
          const verified = !isDone;
          const key = `${sid}:${slotName}`;
          const selected = options.selectedSlots.has(key);

          let sx, sy;
          if (sdef.dir === "N") {
            sx = bx + col * (sz + gap) + 1;
            sy = by + bh + 3 + tier * (sz + gap);
          } else if (sdef.dir === "E") {
            sx = bx - (tier + 1) * (sz + gap) - 3;
            sy = by + col * (sz + gap) + 1;
          } else {
            sx = bx + bw + 3 + tier * (sz + gap);
            sy = by + (3 - col) * (sz + gap) + 1;
          }

          let fill, stroke;
          if (podId) {
            fill = isDone ? "#22c55e" : "#f59e0b";
            stroke = isDone ? "#bbf7d0" : "#fef3c7";
          } else if (selected) {
            fill = "rgba(34, 211, 238, 0.45)";
            stroke = "#22d3ee";
          } else if (verified) {
            fill = "rgba(34, 211, 238, 0.14)";
            stroke = "rgba(34, 211, 238, 0.72)";
          } else {
            fill = "rgba(15, 29, 52, 0.85)";
            stroke = "rgba(100, 116, 139, 0.48)";
          }

          const rect = svgEl("rect", {
            class: `svg-slot${selected ? " selected" : ""}`, role: "button",
            "aria-label": `${sid} / ${slotName}${podId ? " · " + podId : ""}`,
            x: sx, y: sy, width: sz, height: sz, rx: 2.5,
            fill, stroke,
            "stroke-width": podId ? 1.2 : (verified ? 1.2 : 0.9),
            "stroke-dasharray": !podId && !verified && !selected ? "2 1.5" : "",
          }, g);

          const title = svgEl("title", {}, rect);
          title.textContent = `${sid} ${slotName}` +
            (podId ? ` · ${podId}` : " (빈 칸)") +
            (!isDone && fs && !addable.has(slotName) && !podId ? " · 현재 추가 불가" : "");

          // 확인된 빈 칸에 작은 시안 점
          if (!podId && verified && !selected) {
            svgEl("circle", {
              cx: sx + sz / 2, cy: sy + sz / 2, r: 1.8,
              fill: "#22d3ee", "pointer-events": "none",
            }, g);
          }

          // Pod가 있으면 끝 두 자리 숫자 표시
          if (podId) {
            const pt = svgEl("text", {
              x: sx + sz / 2, y: sy + sz - 3, "text-anchor": "middle",
              fill: "#04101f", "font-size": 8, "font-weight": 900, "pointer-events": "none",
            }, g);
            pt.textContent = podId.replace(/\D/g, "").slice(-2) || "P";
          }

          rect.addEventListener("click", e => {
            e.stopPropagation();
            selectSlot(sid, slotName, e);
          });
        }
      }
    }
  }

  function renderRoutes(state: ControlState, options: MapOptions) {
    layerRoutes.replaceChildren();
    for (const [id, {target, color}] of Object.entries(options.routes)) {
      const pose = state.nav_pose[id];
      if (!pose) continue;

      const x1 = toX(pose[0]), y1 = toY(pose[1]);
      const x2 = toX(target[0]), y2 = toY(target[1]);
      const dx = x2 - x1, dy = y2 - y1;
      const len = Math.hypot(dx, dy);
      if (len < 12) continue;


      // 목적지 방향 지시선 (직선 경로가 아닌 목적지 방향 벡터임을 명확히 표현)
      svgEl("line", {
        x1, y1, x2, y2,
        stroke: color, "stroke-width": 1.4, "stroke-opacity": 0.38,
        "stroke-dasharray": "4 6",
      }, layerRoutes);

      // 로봇 앞쪽 방향 화살표 (벡터 방향 강조)
      const ux = dx / len, uy = dy / len;
      const tipDist = Math.min(44, len * 0.45);
      const tx = x1 + ux * tipDist, ty = y1 + uy * tipDist;
      const bx = tx - ux * 8, by = ty - uy * 8;
      const px = -uy * 4.2, py = ux * 4.2;
      svgEl("polygon", {
        points: `${tx.toFixed(1)},${ty.toFixed(1)} ${(bx + px).toFixed(1)},${(by + py).toFixed(1)} ${(bx - px).toFixed(1)},${(by - py).toFixed(1)}`,
        fill: color, "fill-opacity": 0.85,
      }, layerRoutes);

      // 목적지 도크 비콘 링
      svgEl("circle", {
        cx: x2, cy: y2, r: 7,
        fill: "none", stroke: color, "stroke-width": 1.4, "stroke-opacity": 0.72,
      }, layerRoutes);
      svgEl("circle", {cx: x2, cy: y2, r: 2.8, fill: color, "fill-opacity": 0.9}, layerRoutes);
    }
  }

  // ---- 로봇 움직임 부드럽게 (12-17) ----------------------------------------------------------
  // 관제의 로봇 위치는 1.5~2초에 한 번 바뀐다(Isaac 쪽 예상 시간 계산 주기). 그대로 그리면 2초마다 뚝뚝 건너뜀
  // -> 위치가 바뀔 때마다 '직전 간격'만큼의 시간에 걸쳐 이전 위치에서 새 위치로 매 화면 프레임 이어서 그림
  const amrMotion: Record<string, Motion> = {};
  function amrTarget(id: string, x: number, y: number, deg: number) {
    const now = performance.now();
    let m = amrMotion[id];
    if (!m) {
      m = amrMotion[id] = {x, y, deg, fx: x, fy: y, fdeg: deg, tx: x, ty: y, tdeg: deg, t0: now, dur: 1, last: now};
    } else if (Math.abs(m.tx - x) > 0.05 || Math.abs(m.ty - y) > 0.05 || Math.abs(m.tdeg - deg) > 0.05) {
      const jump = Math.hypot(x - m.x, y - m.y) > 400;             // 다시 시작 등으로 멀리 옮겨졌으면 바로 옮김
      m.fx = jump ? x : m.x; m.fy = jump ? y : m.y; m.fdeg = jump ? deg : m.deg;
      m.tx = x; m.ty = y; m.tdeg = deg;
      m.dur = Math.max(300, Math.min(3000, now - m.last));
      m.last = now; m.t0 = now;
    }
    return m;
  }
  function amrAnimate() {
    const now = performance.now();
    for (const m of Object.values(amrMotion)) {
      const k = Math.min(1, (now - m.t0) / m.dur);
      m.x = m.fx + (m.tx - m.fx) * k;
      m.y = m.fy + (m.ty - m.fy) * k;
      const dd = ((m.tdeg - m.fdeg + 540) % 360) - 180;            // 가까운 쪽으로 회전
      m.deg = m.fdeg + dd * k;
      if (m.g && m.g.isConnected) m.g.setAttribute("transform", `translate(${m.x.toFixed(1)}, ${m.y.toFixed(1)})`);
      if (m.body && m.body.isConnected) m.body.setAttribute("transform", `rotate(${m.deg.toFixed(1)})`);
    }
    animation = requestAnimationFrame(amrAnimate);
  }

  function renderAmrs(state: ControlState) {
    layerAmrs.replaceChildren();
    for (const id of Object.keys(amrMotion)) if (!(state?.devices || {})[id]) delete amrMotion[id];
    const poses = state?.nav_pose || {};
    const cap = state?.amr_capacity || 2;

    Object.entries(state?.devices || {}).forEach(([id, dev], idx) => {
      const fallback = HOME_PADS[idx] || {x: 0, y: 0};
      const pose = poses[id] || [fallback.x, fallback.y, Math.PI / 2];
      const cx = toX(pose[0]), cy = toY(pose[1]);
      const deg = -(pose[2] || 0) * 180 / Math.PI;
      const color = dev.fault ? "#ef4444" : (!dev.online ? "#64748b" : (AMR_COLORS[id] || "#22d3ee"));
      const focused = selected === id;

      const mo = amrTarget(id, cx, cy, deg);
      const g = svgEl("g", {
        class: "svg-amr", role: "button", "aria-label": id.toUpperCase(),
        style: "transition:none",
        transform: `translate(${mo.x.toFixed(1)}, ${mo.y.toFixed(1)})`,
      }, layerAmrs);
      mo.g = g;

      // 포커스 / 활성 헤일로
      if (dev.enabled || focused || dev.fault) {
        svgEl("circle", {
          cx: 0, cy: 0, r: focused ? 25 : 21,
          fill: "none", stroke: color,
          "stroke-width": focused ? 2.2 : 1.2,
          "stroke-opacity": focused ? 0.95 : 0.42,
          filter: "url(#glow-cyan)",
        }, g);
      }

      // 회전하는 로봇 본체 + 방향 화살표
      const body = svgEl("g", {transform: `rotate(${mo.deg.toFixed(1)})`}, g);
      mo.body = body;
      svgEl("rect", {
        x: -14, y: -11, width: 28, height: 22, rx: 5,
        fill: "#0b1e38", stroke: color, "stroke-width": 2,
      }, body);
      // 앞 방향 삼각형
      svgEl("polygon", {
        points: "12,-6 21,0 12,6",
        fill: color,
      }, body);

      // 로봇 번호
      const num = id.replace(/^amr_/, "");
      const t = svgEl("text", {
        x: 0, y: 4, "text-anchor": "middle",
        fill: "#f0f9ff", "font-size": 10.5, "font-weight": 900,
      }, g);
      t.textContent = "A" + num;

      // 로봇 옆에 싣고 있는 Pod 표시 (칸 수만큼 작은 네모)
      const carrying = getCarriedPods(dev);
      const sq = 9, sqGap = 2;
      const totalW = cap * sq + (cap - 1) * sqGap;
      for (let i = 0; i < cap; i++) {
        const pId = carrying[i];
        const stage = pId ? getPodStage(pId, state) : null;
        svgEl("rect", {
          x: -totalW / 2 + i * (sq + sqGap),
          y: -25,
          width: sq, height: sq, rx: 2,
          fill: pId ? (stage === "done" ? "#22c55e" : "#f59e0b") : "rgba(9, 20, 38, 0.85)",
          stroke: pId ? "#ffffff" : "rgba(127, 158, 194, 0.55)",
          "stroke-width": pId ? 1 : 0.9,
        }, g);
      }

      g.addEventListener("click", e => {
        e.stopPropagation();
        selectItem(id, e);
      });
    });
  }

  const facilities = [
    ...Object.keys(TOOL_GEOM).map(id => ({id, kind: "tool"})),
    ...Object.entries(SHELF_GEOM).map(([id, shelf]) => ({
      id, kind: shelf.kind === "done_stocker" ? "done" : "raw",
      slots: Object.fromEntries(Array.from({length: 8}, (_, number) => ["Slot_" + number, true])),
    })),
    ...CHARGER_PADS.map(({id}) => ({id, kind: "charger"})),
  ];
  buildMapBase();
  amrCount.addEventListener("change", renderHomePads, {signal});
  animation = requestAnimationFrame(amrAnimate);
  requiredElement(root, "loading").hidden = true;

  return {
    layout: {facilities},
    render(state, options) {
      current = state;
      renderHomePads();
      renderTools(state, options);
      renderShelves(state, options);
      renderRoutes(state, options);
      renderAmrs(state);
    },
    select(id) {
      if (selected === id) return;
      selected = id;
      if (current) renderAmrs(current);
    },
    robotPose(id) {
      const pose = id ? current?.nav_pose[id] : undefined;
      return id && pose ? {id, x: pose[0], y: pose[1], yaw: pose[2]} : undefined;
    },
    isTransporting: () => false,
    dispose() {
      lifetime.abort();
      cancelAnimationFrame(animation);
      svg.replaceChildren();
    },
  };
}
