import {
  DEFAULT_WORLD,
  PRESET_IDS,
  PRESETS,
  getPreset,
  CostmapGrid,
  wrapAngle
} from "./map-costmap.js";
import {
  DEFAULT_PLANNER_PARAMS,
  planAll
} from "./planners.js";
import {
  DEFAULT_SIM_PARAMS,
  simulatePurePursuit
} from "./simulator.js";

const WORLD_W = DEFAULT_WORLD.widthM;
const WORLD_H = DEFAULT_WORLD.heightM;
const RES = DEFAULT_WORLD.resolution;

const TOOL_HINTS = {
  move: "Drag Start/Goal bodies, drag their heading tips to rotate, or drag waypoints & obstacles.",
  rect: "Click and drag on the map to draw a rectangular wall obstacle.",
  circle: "Click for a 0.25 m pillar, or click and drag to set a custom circle radius.",
  erase: "Click or drag across obstacles or waypoints to delete them.",
  start: "Click and drag to place the Start position and set its heading arrow.",
  goal: "Click and drag to place the Goal position and set its heading arrow.",
  waypoint: "Click to append intermediate waypoints (WP 1, WP 2...). Right-click to remove nearest."
};

const PLANNER_LABELS = {
  p1: { name: "P1 Grid A* (Nav2)", short: "P1 Grid A*", mode: "nav2", colorKey: "p1" },
  p2: { name: "P2 C\u00B2 B-Spline", short: "P2 B-Spline", mode: "bspline", colorKey: "p2" },
  p3: { name: "P3 3D Hybrid A*", short: "P3 Hybrid A*", mode: "hybrid", colorKey: "p3" }
};

const VALEN_CANVAS_PALETTE = {
  bg: "#0d0c11",
  gridMajor: "rgba(255, 255, 255, 0.09)",
  gridMinor: "rgba(255, 255, 255, 0.045)",
  scaleText: "rgba(255, 255, 255, 0.48)",
  border: "rgba(255, 255, 255, 0.12)",
  text: "rgba(255, 255, 255, 0.86)",
  muted: "rgba(255, 255, 255, 0.52)",
  wallFill: "#221f2b",
  wallStroke: "rgba(209, 181, 255, 0.24)",
  wallHover: "#d1b5ff",
  wallHoverFill: "#2e2640",
  p1: "#e6b468",
  p2: "#8ab4f8",
  p3: "#d1b5ff",
  p3Rev: "#f0abfc",
  cusp: "#fbbf24",
  treeFwd: "rgba(209, 181, 255, 0.16)",
  treeRev: "rgba(240, 171, 252, 0.14)",
  lidarRay: "rgba(209, 181, 255, 0.13)",
  lidarHit: "rgba(228, 210, 255, 0.45)",
  coneSafeFill: "rgba(229, 115, 115, 0.16)",
  coneSafeStroke: "#e57373",
  coneDangerFill: "rgba(229, 115, 115, 0.34)",
  coneDangerStroke: "#fca5a5",
  estop: "#e57373",
  carBody: "#1e1b29",
  carStroke: "#d1b5ff",
  axle: "rgba(255, 255, 255, 0.22)",
  wheelFront: "#e4d2ff",
  wheelRear: "#9a94ad",
  fpSafe: "rgba(209, 181, 255, 0.22)",
  fpHit: "#e57373",
  start: "#8fd3c5",
  goal: "#e57373",
  wp: "#e4d2ff",
  wpText: "#2e1d4e",
  previewFill: "rgba(209, 181, 255, 0.16)",
  previewStroke: "#d1b5ff",
  labelBg: "rgba(13, 12, 17, 0.90)",
  labelBorder: "rgba(255, 255, 255, 0.10)",
  telemGrid: "rgba(255, 255, 255, 0.08)",
  telemAxis: "rgba(255, 255, 255, 0.16)",
  telemSteer: "#d1b5ff",
  telemVel: "#8ab4f8",
  telemCursor: "#e6b468",
  telemLabel: "rgba(255, 255, 255, 0.58)"
};

function getSandboxPalette() {
  return VALEN_CANVAS_PALETTE;
}

function clamp(v, lo, hi) {
  return Math.max(lo, Math.min(hi, v));
}

function cloneState(s) {
  return {
    start: { ...s.start },
    goal: { ...s.goal },
    waypoints: s.waypoints.map(w => ({ x: w.x, y: w.y })),
    obstacles: s.obstacles.map(o => ({ ...o }))
  };
}

function hitTestObstacle(obs, wx, wy, pad = 0.08) {
  if (obs.type === "circle") {
    return Math.hypot(wx - obs.x, wy - obs.y) <= (obs.r || 0.25) + pad;
  }
  const ang = -(obs.angle || 0);
  const dx = wx - obs.x;
  const dy = wy - obs.y;
  const lx = dx * Math.cos(ang) - dy * Math.sin(ang);
  const ly = dx * Math.sin(ang) + dy * Math.cos(ang);
  return Math.abs(lx) <= (obs.w || 0.2) * 0.5 + pad && Math.abs(ly) <= (obs.h || 0.2) * 0.5 + pad;
}

function initSandbox() {
  const canvas = document.getElementById("sbCanvas");
  const telemCanvas = document.getElementById("sbTelemCanvas");
  if (!canvas || !telemCanvas) return;

  const ctx = canvas.getContext("2d");
  const tctx = telemCanvas.getContext("2d");

  const costmap = new CostmapGrid(WORLD_W, WORLD_H, RES);
  const heatmapCanvas = document.createElement("canvas");
  heatmapCanvas.width = costmap.cols;
  heatmapCanvas.height = costmap.rows;
  const hmCtx = heatmapCanvas.getContext("2d");

  let nextObsId = 1;
  let currentPresetId = "trap";
  let tool = "move";
  let activeDriver = "p3";

  let mapState = {
    start: { x: 1.5, y: 4.0, theta: 0 },
    goal: { x: 10.0, y: 4.0, theta: 0 },
    waypoints: [],
    obstacles: []
  };
  const undoStack = [];

  // Planning & simulation results
  let plans = { p1: null, p2: null, p3: null };
  let sims = { p1: null, p2: null, p3: null };

  // Playback state
  let isPlaying = false;
  let playFrameIdx = 0;
  let playSpeed = 1.0;
  let lastRafTs = 0;
  let frameAccumulator = 0;
  let rafId = null;

  // Interaction state
  let drag = null;
  let hoverTarget = null;
  let cursorWorld = null;
  let replanTimer = null;

  // DOM references
  const els = {
    presetSelect: document.getElementById("sbPresetSelect"),
    presetPills: document.getElementById("sbPresetPills"),
    btnUndo: document.getElementById("sbBtnUndo"),
    btnClearObs: document.getElementById("sbBtnClearObs"),
    btnClearWps: document.getElementById("sbBtnClearWps"),
    btnResetPreset: document.getElementById("sbBtnResetPreset"),
    btnReplan: document.getElementById("sbBtnReplan"),
    toolHint: document.getElementById("sbToolHint"),
    cursorCoords: document.getElementById("sbCursorCoords"),

    btnPlay: document.getElementById("sbBtnPlay"),
    btnResetSim: document.getElementById("sbBtnResetSim"),
    timeSlider: document.getElementById("sbTimeSlider"),
    timeLabel: document.getElementById("sbTimeLabel"),
    speedSelect: document.getElementById("sbSpeedSelect"),
    carBadge: document.getElementById("sbCarBadge"),

    compareBody: document.getElementById("sbCompareBody"),
    telemSummary: document.getElementById("sbTelemSummary"),

    driverSelect: document.getElementById("sbDriverSelect"),
    showP1: document.getElementById("sbShowP1"),
    showP2: document.getElementById("sbShowP2"),
    showP3: document.getElementById("sbShowP3"),
    showHeatmap: document.getElementById("sbShowHeatmap"),
    showTree: document.getElementById("sbShowTree"),
    showFootprint: document.getElementById("sbShowFootprint"),
    showLidar: document.getElementById("sbShowLidar"),

    wheelbase: document.getElementById("sbWheelbase"),
    wheelbaseVal: document.getElementById("sbWheelbaseVal"),
    maxSteer: document.getElementById("sbMaxSteer"),
    maxSteerVal: document.getElementById("sbMaxSteerVal"),
    inflation: document.getElementById("sbInflation"),
    inflationVal: document.getElementById("sbInflationVal"),
    ayMax: document.getElementById("sbAyMax"),
    ayMaxVal: document.getElementById("sbAyMaxVal"),
    maxSpeed: document.getElementById("sbMaxSpeed"),
    maxSpeedVal: document.getElementById("sbMaxSpeedVal"),
    estopDist: document.getElementById("sbEstopDist"),
    estopDistVal: document.getElementById("sbEstopDistVal"),

    bsLambda: document.getElementById("sbBsLambda"),
    bsLambdaVal: document.getElementById("sbBsLambdaVal"),
    bsCostThresh: document.getElementById("sbBsCostThresh"),
    bsCostThreshVal: document.getElementById("sbBsCostThreshVal"),
    bsBackoff: document.getElementById("sbBsBackoff"),

    hybRadius: document.getElementById("sbHybRadius"),
    hybRadiusVal: document.getElementById("sbHybRadiusVal"),
    hybStep: document.getElementById("sbHybStep"),
    hybStepVal: document.getElementById("sbHybStepVal"),
    hybBins: document.getElementById("sbHybBins"),
    hybRevPen: document.getElementById("sbHybRevPen"),
    hybRevPenVal: document.getElementById("sbHybRevPenVal"),
    hybSwitchPen: document.getElementById("sbHybSwitchPen"),
    hybSwitchPenVal: document.getElementById("sbHybSwitchPenVal"),
    hybSmoothIters: document.getElementById("sbHybSmoothIters"),
    hybSmoothItersVal: document.getElementById("sbHybSmoothItersVal"),
    hyb3Pt: document.getElementById("sbHyb3Pt"),
    btnResetParams: document.getElementById("sbBtnResetParams")
  };

  function worldToPx(wx, wy) {
    return [
      (wx / WORLD_W) * canvas.width,
      canvas.height - (wy / WORLD_H) * canvas.height
    ];
  }

  function pxToWorld(px, py) {
    return {
      x: clamp((px / canvas.width) * WORLD_W, 0.1, WORLD_W - 0.1),
      y: clamp(((canvas.height - py) / canvas.height) * WORLD_H, 0.1, WORLD_H - 0.1)
    };
  }

  function eventToWorld(e) {
    const rect = canvas.getBoundingClientRect();
    const px = (e.clientX - rect.left) * (canvas.width / rect.width);
    const py = (e.clientY - rect.top) * (canvas.height / rect.height);
    return pxToWorld(px, py);
  }

  function pushUndo() {
    undoStack.push(cloneState(mapState));
    if (undoStack.length > 35) undoStack.shift();
    if (els.btnUndo) els.btnUndo.disabled = undoStack.length === 0;
  }

  function popUndo() {
    if (!undoStack.length) return;
    mapState = undoStack.pop();
    if (els.btnUndo) els.btnUndo.disabled = undoStack.length === 0;
    runReplanNow();
  }

  function getParams() {
    const wheelbase = parseFloat(els.wheelbase.value);
    const maxSteerRad = parseFloat(els.maxSteer.value);
    const inflationRadius = parseFloat(els.inflation.value);
    const ayMax = parseFloat(els.ayMax.value);
    const maxSpeed = parseFloat(els.maxSpeed.value);
    const estopDistM = parseFloat(els.estopDist.value);

    const plannerParams = {
      ...DEFAULT_PLANNER_PARAMS,
      wheelbase,
      maxSteerRad,
      bsplineLambda: parseFloat(els.bsLambda.value),
      bsplineCostThreshold: parseInt(els.bsCostThresh.value, 10),
      bsplineSafetyBackoff: els.bsBackoff.checked,
      hybridPlanRadius: parseFloat(els.hybRadius.value),
      hybridStepLen: parseFloat(els.hybStep.value),
      hybridHeadingBins: parseInt(els.hybBins.value, 10),
      hybridReversePenalty: parseFloat(els.hybRevPen.value),
      hybridSwitchPenalty: parseFloat(els.hybSwitchPen.value),
      hybridSmoothIters: parseInt(els.hybSmoothIters.value, 10),
      hybridUse3PtFootprint: els.hyb3Pt.checked
    };

    const simParams = {
      ...DEFAULT_SIM_PARAMS,
      wheelbase,
      maxSteerRad,
      ayMax,
      maxSpeed,
      estopDistM
    };

    return { inflationRadius, plannerParams, simParams };
  }

  function syncParamLabels() {
    const steerRad = parseFloat(els.maxSteer.value);
    const steerDeg = Math.round((steerRad * 180) / Math.PI);
    els.wheelbaseVal.textContent = `${parseFloat(els.wheelbase.value).toFixed(2)} m`;
    els.maxSteerVal.textContent = `${steerRad.toFixed(2)} rad (${steerDeg}\u00B0)`;
    els.inflationVal.textContent = `${parseFloat(els.inflation.value).toFixed(2)} m`;
    els.ayMaxVal.textContent = `${parseFloat(els.ayMax.value).toFixed(2)} m/s\u00B2`;
    els.maxSpeedVal.textContent = `${parseFloat(els.maxSpeed.value).toFixed(2)} m/s`;
    els.estopDistVal.textContent = `${parseFloat(els.estopDist.value).toFixed(2)} m`;

    els.bsLambdaVal.textContent = parseFloat(els.bsLambda.value).toFixed(1);
    els.bsCostThreshVal.textContent = `${els.bsCostThresh.value}`;

    els.hybRadiusVal.textContent = `${parseFloat(els.hybRadius.value).toFixed(2)} m`;
    els.hybStepVal.textContent = `${parseFloat(els.hybStep.value).toFixed(2)} m`;
    els.hybRevPenVal.textContent = `${parseFloat(els.hybRevPen.value).toFixed(1)}\u00D7`;
    els.hybSwitchPenVal.textContent = `${parseFloat(els.hybSwitchPen.value).toFixed(1)}`;
    els.hybSmoothItersVal.textContent = `${els.hybSmoothIters.value}`;
  }

  function resetParamsToDefaults() {
    els.wheelbase.value = DEFAULT_PLANNER_PARAMS.wheelbase;
    els.maxSteer.value = DEFAULT_PLANNER_PARAMS.maxSteerRad;
    els.inflation.value = 0.38;
    els.ayMax.value = DEFAULT_SIM_PARAMS.ayMax;
    els.maxSpeed.value = DEFAULT_SIM_PARAMS.maxSpeed;
    els.estopDist.value = DEFAULT_SIM_PARAMS.estopDistM;

    els.bsLambda.value = DEFAULT_PLANNER_PARAMS.bsplineLambda;
    els.bsCostThresh.value = DEFAULT_PLANNER_PARAMS.bsplineCostThreshold;
    els.bsBackoff.checked = DEFAULT_PLANNER_PARAMS.bsplineSafetyBackoff;

    els.hybRadius.value = DEFAULT_PLANNER_PARAMS.hybridPlanRadius;
    els.hybStep.value = DEFAULT_PLANNER_PARAMS.hybridStepLen;
    els.hybBins.value = String(DEFAULT_PLANNER_PARAMS.hybridHeadingBins);
    els.hybRevPen.value = DEFAULT_PLANNER_PARAMS.hybridReversePenalty;
    els.hybSwitchPen.value = DEFAULT_PLANNER_PARAMS.hybridSwitchPenalty;
    els.hybSmoothIters.value = DEFAULT_PLANNER_PARAMS.hybridSmoothIters;
    els.hyb3Pt.checked = DEFAULT_PLANNER_PARAMS.hybridUse3PtFootprint;

    syncParamLabels();
    runReplanNow();
  }

  function rebuildHeatmapCache() {
    const cols = costmap.cols;
    const rows = costmap.rows;
    const img = hmCtx.createImageData(cols, rows);
    const data = img.data;

    for (let gy = 0; gy < rows; gy++) {
      // Flip Y when writing to canvas ImageData (row 0 in ImageData is top = max Y)
      const imgRow = rows - 1 - gy;
      for (let gx = 0; gx < cols; gx++) {
        const c = costmap.cost[gy * cols + gx];
        const idx = (imgRow * cols + gx) * 4;
        if (c <= 0 || c >= 100) {
          data[idx + 3] = 0;
          continue;
        }
        if (c >= 99) {
          // Inscribed lethal zone: calm muted coral (0.44 alpha)
          data[idx] = 229;
          data[idx + 1] = 115;
          data[idx + 2] = 115;
          data[idx + 3] = 112;
        } else if (c >= 50) {
          // High inflation: smooth plum-to-coral ramp (0.24..0.38 alpha)
          const t = (c - 50) / 49;
          data[idx] = Math.round(147 + t * 82);
          data[idx + 1] = Math.round(112 + t * 3);
          data[idx + 2] = Math.round(219 - t * 104);
          data[idx + 3] = Math.round((0.24 + t * 0.14) * 255);
        } else {
          // Low/mid inflation: translucent plum rgba(147, 112, 219, 0.06..0.24)
          const t = c / 50;
          data[idx] = 147;
          data[idx + 1] = 112;
          data[idx + 2] = 219;
          data[idx + 3] = Math.round((0.06 + t * 0.18) * 255);
        }
      }
    }
    hmCtx.putImageData(img, 0, 0);
  }

  function scheduleReplan(delayMs = 80) {
    if (replanTimer) clearTimeout(replanTimer);
    replanTimer = setTimeout(() => {
      replanTimer = null;
      runReplanNow();
    }, delayMs);
  }

  function runReplanNow() {
    if (replanTimer) {
      clearTimeout(replanTimer);
      replanTimer = null;
    }
    const { inflationRadius, plannerParams, simParams } = getParams();
    costmap.rebuild(mapState.obstacles, inflationRadius, 0.16);
    rebuildHeatmapCache();

    plans = planAll(costmap, mapState.start, mapState.goal, mapState.waypoints, plannerParams);
    sims = {
      p1: simulatePurePursuit(costmap, plans.p1, mapState.start, simParams, "nav2"),
      p2: simulatePurePursuit(costmap, plans.p2, mapState.start, simParams, "bspline"),
      p3: simulatePurePursuit(costmap, plans.p3, mapState.start, simParams, "hybrid")
    };

    // Clamp or reset playback index cleanly
    const activeSim = sims[activeDriver];
    const maxIdx = activeSim && activeSim.frames.length ? activeSim.frames.length - 1 : 0;
    if (playFrameIdx > maxIdx) playFrameIdx = 0;
    syncPlaybackControls();
    renderComparisonTable();
    drawAll();
  }

  function getActiveFrame() {
    const sim = sims[activeDriver];
    if (sim && sim.frames && sim.frames.length > 0) {
      const idx = clamp(Math.floor(playFrameIdx), 0, sim.frames.length - 1);
      return sim.frames[idx];
    }
    return {
      t: 0,
      x: mapState.start.x,
      y: mapState.start.y,
      theta: mapState.start.theta,
      v: 0,
      delta: 0,
      dir: 1,
      estop: false,
      minLidarM: costmap.getDist(mapState.start.x, mapState.start.y),
      cteM: 0,
      steerRate: 0
    };
  }

  function syncPlaybackControls() {
    const sim = sims[activeDriver];
    const frames = sim && sim.frames ? sim.frames : [];
    const maxIdx = Math.max(0, frames.length - 1);
    els.timeSlider.max = String(maxIdx);
    const idx = clamp(Math.floor(playFrameIdx), 0, maxIdx);
    els.timeSlider.value = String(idx);

    const curT = frames.length ? frames[idx].t : 0;
    const totT = frames.length ? frames[maxIdx].t : 0;
    els.timeLabel.textContent = `${curT.toFixed(1)} / ${totT.toFixed(1)} s`;

    const frame = getActiveFrame();
    const badge = els.carBadge;
    let text = "IDLE";
    let cls = "badge-pill badge-warn";
    if (!sim || sim.status === "NO_PATH") {
      text = "NO PATH";
      cls = "badge-pill badge-fail";
    } else if (frame.estop || (idx === maxIdx && sim.status === "ESTOP")) {
      text = `E-STOP (${(frame.minLidarM * 100).toFixed(0)} cm)`;
      cls = "badge-pill badge-fail";
    } else if (idx === maxIdx && sim.status === "COLLISION") {
      text = "COLLISION";
      cls = "badge-pill badge-fail";
    } else if (idx === maxIdx && sim.status === "OK") {
      text = `GOAL (${sim.simTimeS.toFixed(1)} s)`;
      cls = "badge-pill badge-ok";
    } else if (frame.dir === 0) {
      text = "CUSP PAUSE (0.5 s)";
      cls = "badge-pill badge-warn";
    } else if (frame.dir < 0) {
      text = `REVERSE v=${frame.v.toFixed(2)} m/s`;
      cls = "badge-pill badge-warn";
    } else {
      text = `FWD v=${frame.v.toFixed(2)} m/s`;
      cls = "badge-pill badge-ok";
    }
    badge.className = cls;
    badge.textContent = text;
  }

  function setPlaying(next) {
    isPlaying = next;
    els.btnPlay.textContent = isPlaying ? "Pause" : "Play";
    if (isPlaying) {
      const sim = sims[activeDriver];
      const maxIdx = sim && sim.frames ? sim.frames.length - 1 : 0;
      if (playFrameIdx >= maxIdx) playFrameIdx = 0;
      lastRafTs = performance.now();
      frameAccumulator = 0;
      if (!rafId) rafId = requestAnimationFrame(tickPlayback);
    } else if (rafId) {
      cancelAnimationFrame(rafId);
      rafId = null;
    }
  }

  function tickPlayback(now) {
    if (!isPlaying) {
      rafId = null;
      return;
    }
    const sim = sims[activeDriver];
    const frames = sim && sim.frames ? sim.frames : [];
    if (frames.length <= 1) {
      setPlaying(false);
      return;
    }
    const dtWall = Math.min(0.1, (now - lastRafTs) / 1000);
    lastRafTs = now;
    const simDt = DEFAULT_SIM_PARAMS.dt || 0.05;
    frameAccumulator += (dtWall * playSpeed) / simDt;

    if (frameAccumulator >= 1) {
      const adv = Math.floor(frameAccumulator);
      frameAccumulator -= adv;
      playFrameIdx += adv;
      if (playFrameIdx >= frames.length - 1) {
        playFrameIdx = frames.length - 1;
        syncPlaybackControls();
        drawAll();
        setPlaying(false);
        return;
      }
      syncPlaybackControls();
      drawAll();
    }
    rafId = requestAnimationFrame(tickPlayback);
  }

  function formatStatusBadge(plan, sim) {
    if (!plan || !plan.ok) {
      const st = plan ? plan.status : "NO_PATH";
      return `<span class="badge-pill badge-fail">${st}</span>`;
    }
    if (!sim) return `<span class="badge-pill badge-warn">PENDING</span>`;
    if (sim.status === "OK") return `<span class="badge-pill badge-ok">OK</span>`;
    if (sim.status === "ESTOP") return `<span class="badge-pill badge-warn">E-STOP</span>`;
    return `<span class="badge-pill badge-fail">${sim.status}</span>`;
  }

  function renderComparisonTable() {
    const keys = ["p1", "p2", "p3"];
    const pal = getSandboxPalette();
    const okSims = keys.filter(k => sims[k] && sims[k].status === "OK");
    const bestSimT = okSims.length ? Math.min(...okSims.map(k => sims[k].simTimeS)) : null;
    const bestSteer = okSims.length ? Math.min(...okSims.map(k => sims[k].meanSteerRate)) : null;
    const okPlans = keys.filter(k => plans[k] && plans[k].ok);
    const bestPlanMs = okPlans.length ? Math.min(...okPlans.map(k => plans[k].planTimeMs)) : null;
    const bestMaxK = okPlans.length ? Math.min(...okPlans.map(k => plans[k].maxCurvature)) : null;

    els.compareBody.innerHTML = keys.map(k => {
      const p = plans[k];
      const s = sims[k];
      const meta = PLANNER_LABELS[k];
      const dotCol = pal[meta.colorKey];
      const isDriver = k === activeDriver;
      const pOk = p && p.ok;
      const sOk = s && s.status === "OK";

      const planMs = p ? p.planTimeMs.toFixed(1) : "\u2014";
      const pathLen = pOk ? p.pathLength.toFixed(2) : "\u2014";
      const maxK = pOk ? p.maxCurvature.toFixed(2) : "\u2014";
      const cusps = pOk ? (p.cusps ? p.cusps.length : 0) : "\u2014";
      const minClr = s && Number.isFinite(s.minClearanceM)
        ? (s.minClearanceM * 100).toFixed(1)
        : (pOk && Number.isFinite(p.minClearanceM) ? (p.minClearanceM * 100).toFixed(1) : "\u2014");
      const simT = s && s.frames.length ? s.simTimeS.toFixed(2) : "\u2014";
      const steerR = s && s.frames.length ? s.meanSteerRate.toFixed(2) : "\u2014";
      const jerks = s && s.frames.length ? String(s.servoJerks) : "\u2014";

      return `<tr data-sb-driver="${k}" class="${isDriver ? "selected-track" : ""}" title="Click to drive animated vehicle with ${meta.name}">
        <td><span class="tag-dot" style="background:${dotCol};"></span><strong>${meta.short}</strong>${isDriver ? ' <span class="mono" style="font-size:10px;opacity:0.75;">(Active)</span>' : ""}</td>
        <td>${formatStatusBadge(p, s)}</td>
        <td class="num ${pOk && p.planTimeMs === bestPlanMs ? "best-cell" : ""}">${planMs}</td>
        <td class="num">${pathLen}</td>
        <td class="num ${pOk && p.maxCurvature === bestMaxK ? "best-cell" : ""}">${maxK}</td>
        <td class="num">${cusps}</td>
        <td class="num">${minClr}</td>
        <td class="num ${sOk && s.simTimeS === bestSimT ? "best-cell" : ""}">${simT}</td>
        <td class="num ${sOk && s.meanSteerRate === bestSteer ? "best-cell" : ""}">${steerR}</td>
        <td class="num ${sOk && s.servoJerks === 0 ? "best-cell" : ""}">${jerks}</td>
      </tr>`;
    }).join("");

    els.compareBody.querySelectorAll("tr[data-sb-driver]").forEach(row => {
      row.addEventListener("click", () => {
        activeDriver = row.dataset.sbDriver;
        els.driverSelect.value = activeDriver;
        playFrameIdx = 0;
        syncPlaybackControls();
        renderComparisonTable();
        drawAll();
      });
    });
  }

  /* ========================================================================
     CANVAS RENDERING (2D MAP + VEHICLE + LIDAR + TELEMETRY)
     ======================================================================== */
  function drawAll() {
    drawMapCanvas();
    drawTelemetryCanvas();
  }

  function drawPoseHandle(x, y, theta, color, label, isHovered) {
    const [px, py] = worldToPx(x, y);
    const arrowLenPx = 30;
    const tipX = px + Math.cos(theta) * arrowLenPx;
    const tipY = py - Math.sin(theta) * arrowLenPx;
    const pal = getSandboxPalette();

    ctx.save();
    // Heading shaft
    ctx.strokeStyle = color;
    ctx.lineWidth = isHovered ? 3.5 : 2.6;
    ctx.beginPath();
    ctx.moveTo(px, py);
    ctx.lineTo(tipX, tipY);
    ctx.stroke();

    // Arrowhead / draggable rotation tip
    const headLen = 9;
    const a1 = -theta + Math.PI * 0.82;
    const a2 = -theta - Math.PI * 0.82;
    ctx.fillStyle = color;
    ctx.beginPath();
    ctx.moveTo(tipX, tipY);
    ctx.lineTo(tipX + Math.cos(a1) * headLen, tipY + Math.sin(a1) * headLen);
    ctx.lineTo(tipX + Math.cos(a2) * headLen, tipY + Math.sin(a2) * headLen);
    ctx.closePath();
    ctx.fill();

    // Outer halo if hovered
    if (isHovered) {
      ctx.strokeStyle = color;
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.arc(px, py, 13, 0, 2 * Math.PI);
      ctx.stroke();
    }

    // Center circle
    ctx.fillStyle = color;
    ctx.beginPath();
    ctx.arc(px, py, 7.5, 0, 2 * Math.PI);
    ctx.fill();
    ctx.strokeStyle = pal.bg;
    ctx.lineWidth = 2;
    ctx.stroke();

    // Label pill
    ctx.font = "600 10.5px Inter, system-ui, sans-serif";
    const tw = ctx.measureText(label).width + 10;
    ctx.fillStyle = pal.labelBg;
    ctx.fillRect(px - tw / 2, py + 11, tw, 16);
    ctx.strokeStyle = pal.labelBorder;
    ctx.lineWidth = 1;
    ctx.strokeRect(px - tw / 2, py + 11, tw, 16);
    ctx.fillStyle = color;
    ctx.textAlign = "center";
    ctx.fillText(label, px, py + 22.5);
    ctx.restore();
  }

  function drawVehicle(frame, pal) {
    const { plannerParams, simParams } = getParams();
    const L = simParams.wheelbase;
    const bodyR = simParams.bodyRadius;
    const pxPerM = canvas.width / WORLD_W;

    // 1. Optional 360-deg LiDAR rays & E-Stop safety cone
    if (els.showLidar.checked) {
      const rays = costmap.raycastLidar(frame.x, frame.y, frame.theta, 120, 6.0);
      const [ox, oy] = worldToPx(frame.x, frame.y);

      ctx.save();
      ctx.strokeStyle = pal.lidarRay;
      ctx.lineWidth = 1;
      for (let i = 0; i < rays.length; i++) {
        const r = rays[i];
        const [hx, hy] = worldToPx(r.hitX, r.hitY);
        ctx.beginPath();
        ctx.moveTo(ox, oy);
        ctx.lineTo(hx, hy);
        ctx.stroke();
      }
      ctx.fillStyle = pal.lidarHit;
      for (let i = 0; i < rays.length; i++) {
        const [hx, hy] = worldToPx(rays[i].hitX, rays[i].hitY);
        ctx.fillRect(hx - 1.5, hy - 1.5, 3, 3);
      }

      // E-Stop safety cone (flipped 180 deg when reversing!)
      const coneDir = frame.dir < 0 ? Math.PI : 0;
      const coneTheta = frame.theta + coneDir;
      const halfRad = (simParams.estopHalfAngleDeg * Math.PI) / 180;
      const coneR = simParams.estopDistM * pxPerM;
      const danger = frame.estop || frame.minLidarM < simParams.estopDistM;

      ctx.fillStyle = danger ? pal.coneDangerFill : pal.coneSafeFill;
      ctx.strokeStyle = danger ? pal.coneDangerStroke : pal.coneSafeStroke;
      ctx.lineWidth = danger ? 2.0 : 1.4;
      ctx.beginPath();
      ctx.moveTo(ox, oy);
      // Canvas Y is inverted, so world angle +theta maps to canvas angle -theta
      ctx.arc(ox, oy, coneR, -(coneTheta + halfRad), -(coneTheta - halfRad), false);
      ctx.closePath();
      ctx.fill();
      ctx.stroke();
      ctx.restore();
    }

    // 2. Optional 3-point chassis footprint circles (-0.03, 0.5*L, L+0.01)
    if (els.showFootprint.checked) {
      const offsets = [-0.03, 0.5 * L, L + 0.01];
      const cosT = Math.cos(frame.theta);
      const sinT = Math.sin(frame.theta);
      ctx.save();
      for (const off of offsets) {
        const cx = frame.x + off * cosT;
        const cy = frame.y + off * sinT;
        const hit = costmap.getDist(cx, cy) < bodyR;
        const [px, py] = worldToPx(cx, cy);
        ctx.strokeStyle = hit ? pal.fpHit : pal.fpSafe;
        ctx.lineWidth = hit ? 1.8 : 1.5;
        ctx.setLineDash([4, 3]);
        ctx.beginPath();
        ctx.arc(px, py, bodyR * pxPerM, 0, 2 * Math.PI);
        ctx.stroke();
      }
      ctx.setLineDash([]);
      ctx.restore();
    }

    // 3. Actual Ackermann 1:10 chassis rectangle + axles + rotating front wheels
    const [cx, cy] = worldToPx(frame.x, frame.y);
    const carBack = -0.08 * pxPerM;
    const carFront = (L + 0.09) * pxPerM;
    const carHalfW = 0.115 * pxPerM;
    const wheelL = 0.085 * pxPerM;
    const wheelW = 0.036 * pxPerM;
    const frontX = L * pxPerM;
    const trackHalf = 0.105 * pxPerM;

    ctx.save();
    ctx.translate(cx, cy);
    ctx.rotate(-frame.theta);

    // Body rectangle (#1e1b29 obsidian with #d1b5ff 1.5px outline)
    ctx.fillStyle = pal.carBody;
    ctx.strokeStyle = frame.estop ? pal.estop : pal.carStroke;
    ctx.lineWidth = frame.estop ? 2.0 : 1.5;
    ctx.beginPath();
    ctx.rect(carBack, -carHalfW, carFront - carBack, carHalfW * 2);
    ctx.fill();
    ctx.stroke();

    // Windshield / front nose indicator
    ctx.fillStyle = frame.dir < 0 ? pal.p3Rev : pal[PLANNER_LABELS[activeDriver].colorKey];
    ctx.globalAlpha = 0.24;
    ctx.fillRect(frontX - 4, -carHalfW + 3, carFront - frontX + 1, (carHalfW - 3) * 2);
    ctx.globalAlpha = 1.0;

    // Axles
    ctx.strokeStyle = pal.axle;
    ctx.lineWidth = 1.4;
    ctx.beginPath();
    ctx.moveTo(0, -trackHalf); ctx.lineTo(0, trackHalf);
    ctx.moveTo(frontX, -trackHalf); ctx.lineTo(frontX, trackHalf);
    ctx.moveTo(0, 0); ctx.lineTo(frontX, 0);
    ctx.stroke();

    // Rear fixed wheels (#9a94ad)
    ctx.fillStyle = pal.wheelRear;
    ctx.fillRect(-wheelL / 2, -trackHalf - wheelW / 2, wheelL, wheelW);
    ctx.fillRect(-wheelL / 2, trackHalf - wheelW / 2, wheelL, wheelW);

    // Front steerable wheels (#e4d2ff, rotated by -delta in canvas coords)
    const drawFrontWheel = wy => {
      ctx.save();
      ctx.translate(frontX, wy);
      ctx.rotate(-frame.delta);
      ctx.fillStyle = pal.wheelFront;
      ctx.fillRect(-wheelL / 2, -wheelW / 2, wheelL, wheelW);
      ctx.restore();
    };
    drawFrontWheel(-trackHalf);
    drawFrontWheel(trackHalf);

    ctx.restore();

    // Live badge floating above car (FWD / REV / PAUSE / E-STOP)
    let tag = "FWD";
    let tagCol = pal.p3;
    if (frame.estop) { tag = "E-STOP"; tagCol = pal.estop; }
    else if (frame.dir === 0) { tag = "PAUSE"; tagCol = pal.p1; }
    else if (frame.dir < 0) { tag = "REV"; tagCol = pal.p3Rev; }

    ctx.save();
    ctx.font = "600 10px Inter, system-ui, sans-serif";
    const tw = ctx.measureText(tag).width + 10;
    ctx.fillStyle = pal.labelBg;
    ctx.fillRect(cx - tw / 2, cy - 30, tw, 15);
    ctx.strokeStyle = tagCol;
    ctx.lineWidth = 1;
    ctx.strokeRect(cx - tw / 2, cy - 30, tw, 15);
    ctx.fillStyle = tagCol;
    ctx.textAlign = "center";
    ctx.fillText(tag, cx, cy - 19);
    ctx.restore();
  }

  function drawMapCanvas() {
    const pal = getSandboxPalette();
    const w = canvas.width;
    const h = canvas.height;
    const pxPerM = w / WORLD_W;

    ctx.fillStyle = pal.bg;
    ctx.fillRect(0, 0, w, h);

    // 1. Optional Costmap Heatmap
    if (els.showHeatmap.checked) {
      ctx.save();
      ctx.imageSmoothingEnabled = false;
      ctx.drawImage(heatmapCanvas, 0, 0, w, h);
      ctx.restore();
    }

    // 2. Metric grid (0.5 m minor, 1.0 m major)
    for (let x = 0; x <= WORLD_W + 0.001; x += 0.5) {
      const [px] = worldToPx(x, 0);
      const major = Math.abs(x - Math.round(x)) < 0.01;
      ctx.strokeStyle = major ? pal.gridMajor : pal.gridMinor;
      ctx.lineWidth = major ? 1.1 : 0.7;
      ctx.beginPath(); ctx.moveTo(px, 0); ctx.lineTo(px, h); ctx.stroke();
    }
    for (let y = 0; y <= WORLD_H + 0.001; y += 0.5) {
      const [, py] = worldToPx(0, y);
      const major = Math.abs(y - Math.round(y)) < 0.01;
      ctx.strokeStyle = major ? pal.gridMajor : pal.gridMinor;
      ctx.lineWidth = major ? 1.1 : 0.7;
      ctx.beginPath(); ctx.moveTo(0, py); ctx.lineTo(w, py); ctx.stroke();
    }

    // Perimeter wall border
    ctx.strokeStyle = pal.wallFill;
    ctx.lineWidth = 6;
    ctx.strokeRect(3, 3, w - 6, h - 6);
    ctx.strokeStyle = pal.wallStroke;
    ctx.lineWidth = 1;
    ctx.strokeRect(6, 6, w - 12, h - 12);

    // 3. Obstacles
    for (const obs of mapState.obstacles) {
      const isHov = (hoverTarget && hoverTarget.kind === "obs" && hoverTarget.id === obs.id)
        || (drag && drag.mode === "moveObs" && drag.id === obs.id);
      ctx.save();
      ctx.fillStyle = isHov ? pal.wallHoverFill : pal.wallFill;
      ctx.strokeStyle = isHov ? pal.wallHover : pal.wallStroke;
      ctx.lineWidth = isHov ? 2.0 : 1.2;
      if (obs.type === "circle") {
        const [cx, cy] = worldToPx(obs.x, obs.y);
        ctx.beginPath();
        ctx.arc(cx, cy, Math.max(3, obs.r * pxPerM), 0, 2 * Math.PI);
        ctx.fill();
        ctx.stroke();
      } else {
        const [cx, cy] = worldToPx(obs.x, obs.y);
        ctx.translate(cx, cy);
        ctx.rotate(-(obs.angle || 0));
        const rw = Math.max(4, obs.w * pxPerM);
        const rh = Math.max(4, obs.h * pxPerM);
        ctx.fillRect(-rw / 2, -rh / 2, rw, rh);
        ctx.strokeRect(-rw / 2, -rh / 2, rw, rh);
      }
      ctx.restore();
    }

    // 4. Optional Hybrid A* Search Tree
    if (els.showTree.checked && plans.p3 && plans.p3.exploredEdges && plans.p3.exploredEdges.length) {
      const edges = plans.p3.exploredEdges;
      ctx.save();
      ctx.lineWidth = 1.1;
      ctx.strokeStyle = pal.treeFwd;
      ctx.beginPath();
      for (let i = 0; i < edges.length; i++) {
        if (edges[i].dir < 0) continue;
        const [x1, y1] = worldToPx(edges[i].x1, edges[i].y1);
        const [x2, y2] = worldToPx(edges[i].x2, edges[i].y2);
        ctx.moveTo(x1, y1); ctx.lineTo(x2, y2);
      }
      ctx.stroke();

      ctx.strokeStyle = pal.treeRev;
      ctx.beginPath();
      for (let i = 0; i < edges.length; i++) {
        if (edges[i].dir >= 0) continue;
        const [x1, y1] = worldToPx(edges[i].x1, edges[i].y1);
        const [x2, y2] = worldToPx(edges[i].x2, edges[i].y2);
        ctx.moveTo(x1, y1); ctx.lineTo(x2, y2);
      }
      ctx.stroke();
      ctx.restore();
    }

    // 5. Planned Paths (P1, P2, P3)
    const drawPath = (plan, color, width, dash, revColor) => {
      if (!plan || !plan.ok || !plan.points || plan.points.length < 2) return;
      const pts = plan.points;
      ctx.save();
      ctx.lineWidth = width;
      ctx.lineCap = "round";
      ctx.lineJoin = "round";

      if (!revColor) {
        ctx.strokeStyle = color;
        ctx.setLineDash(dash || []);
        ctx.beginPath();
        for (let i = 0; i < pts.length; i++) {
          const [px, py] = worldToPx(pts[i].x, pts[i].y);
          if (i === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
        }
        ctx.stroke();
      } else {
        // Segment-by-segment coloring for forward vs reverse
        for (let i = 1; i < pts.length; i++) {
          const [x1, y1] = worldToPx(pts[i - 1].x, pts[i - 1].y);
          const [x2, y2] = worldToPx(pts[i].x, pts[i].y);
          const isRev = pts[i].dir < 0;
          ctx.strokeStyle = isRev ? revColor : color;
          ctx.setLineDash(isRev ? [7, 4] : []);
          ctx.beginPath();
          ctx.moveTo(x1, y1);
          ctx.lineTo(x2, y2);
          ctx.stroke();
        }
        // Highlight cusps (#fbbf24 ring with dark #0d0c11 center)
        if (plan.cusps && plan.cusps.length) {
          ctx.setLineDash([]);
          for (const ci of plan.cusps) {
            const cp = pts[clamp(ci, 0, pts.length - 1)];
            const [cx, cy] = worldToPx(cp.x, cp.y);
            ctx.fillStyle = pal.bg;
            ctx.beginPath(); ctx.arc(cx, cy, 5.5, 0, 2 * Math.PI); ctx.fill();
            ctx.strokeStyle = pal.cusp; ctx.lineWidth = 2.4; ctx.stroke();
            ctx.font = "600 10px Inter, system-ui, sans-serif";
            ctx.fillStyle = pal.cusp;
            ctx.textAlign = "center";
            ctx.fillText("Cusp", cx, cy - 10);
          }
        }
      }
      ctx.restore();
    };

    if (els.showP1.checked) drawPath(plans.p1, pal.p1, 2.2, [6, 4], null);
    if (els.showP2.checked) drawPath(plans.p2, pal.p2, 2.8, [], null);
    if (els.showP3.checked) drawPath(plans.p3, pal.p3, 3.2, [], pal.p3Rev);

    // 6. Intermediate Waypoints (#e4d2ff circle with #2e1d4e index text)
    mapState.waypoints.forEach((wp, idx) => {
      const [px, py] = worldToPx(wp.x, wp.y);
      const isHov = hoverTarget && hoverTarget.kind === "wp" && hoverTarget.index === idx;
      ctx.save();
      ctx.fillStyle = pal.wp;
      ctx.beginPath(); ctx.arc(px, py, isHov ? 8.5 : 7, 0, 2 * Math.PI); ctx.fill();
      ctx.strokeStyle = pal.bg; ctx.lineWidth = 2; ctx.stroke();
      ctx.fillStyle = pal.wpText;
      ctx.font = "700 10px Inter, system-ui, sans-serif";
      ctx.textAlign = "center";
      ctx.fillText(String(idx + 1), px, py + 3.5);
      ctx.restore();
    });

    // 7. Start & Goal Pose Handles
    drawPoseHandle(
      mapState.start.x, mapState.start.y, mapState.start.theta,
      pal.start, "Start",
      hoverTarget && (hoverTarget.kind === "start" || hoverTarget.kind === "startHead")
    );
    drawPoseHandle(
      mapState.goal.x, mapState.goal.y, mapState.goal.theta,
      pal.goal, "Goal",
      hoverTarget && (hoverTarget.kind === "goal" || hoverTarget.kind === "goalHead")
    );

    // 8. Live Drawing Preview (while dragging new rect/circle)
    if (drag && (drag.mode === "drawRect" || drag.mode === "drawCircle")) {
      ctx.save();
      ctx.fillStyle = pal.previewFill;
      ctx.strokeStyle = pal.previewStroke;
      ctx.lineWidth = 2;
      ctx.setLineDash([5, 4]);
      if (drag.mode === "drawRect") {
        const minX = Math.min(drag.x0, drag.x1), maxX = Math.max(drag.x0, drag.x1);
        const minY = Math.min(drag.y0, drag.y1), maxY = Math.max(drag.y0, drag.y1);
        const [px0, py1] = worldToPx(minX, minY);
        const [px1, py0] = worldToPx(maxX, maxY);
        ctx.fillRect(px0, py0, px1 - px0, py1 - py0);
        ctx.strokeRect(px0, py0, px1 - px0, py1 - py0);
        ctx.setLineDash([]);
        ctx.fillStyle = pal.previewStroke;
        ctx.font = "600 11px Inter, system-ui, sans-serif";
        ctx.textAlign = "center";
        ctx.fillText(`${(maxX - minX).toFixed(2)} \u00D7 ${(maxY - minY).toFixed(2)} m`, (px0 + px1) / 2, py0 - 6);
      } else {
        const r = Math.max(0.08, Math.hypot(drag.x1 - drag.x0, drag.y1 - drag.y0));
        const [cx, cy] = worldToPx(drag.x0, drag.y0);
        ctx.beginPath(); ctx.arc(cx, cy, r * pxPerM, 0, 2 * Math.PI); ctx.fill(); ctx.stroke();
        ctx.setLineDash([]);
        ctx.fillStyle = pal.previewStroke;
        ctx.font = "600 11px Inter, system-ui, sans-serif";
        ctx.textAlign = "center";
        ctx.fillText(`r = ${r.toFixed(2)} m`, cx, cy - r * pxPerM - 6);
      }
      ctx.restore();
    }

    // 9. Animated Vehicle + LiDAR + 3-pt Footprint
    const frame = getActiveFrame();
    drawVehicle(frame, pal);

    // 10. 1.0 m Scale Bar & Axis Labels
    const barPx = 1.0 * pxPerM;
    ctx.save();
    ctx.fillStyle = pal.labelBg;
    ctx.fillRect(14, h - 32, barPx + 48, 22);
    ctx.strokeStyle = pal.labelBorder;
    ctx.lineWidth = 1;
    ctx.strokeRect(14, h - 32, barPx + 48, 22);
    ctx.strokeStyle = pal.scaleText;
    ctx.lineWidth = 1.6;
    ctx.beginPath();
    ctx.moveTo(22, h - 20); ctx.lineTo(22 + barPx, h - 20);
    ctx.moveTo(22, h - 25); ctx.lineTo(22, h - 15);
    ctx.moveTo(22 + barPx, h - 25); ctx.lineTo(22 + barPx, h - 15);
    ctx.stroke();
    ctx.fillStyle = pal.scaleText;
    ctx.font = "600 11px Inter, system-ui, sans-serif";
    ctx.textAlign = "left";
    ctx.fillText("1.0 m", 28 + barPx, h - 16);
    ctx.restore();
  }

  function drawTelemetryCanvas() {
    const pal = getSandboxPalette();
    const w = telemCanvas.width;
    const h = telemCanvas.height;
    tctx.fillStyle = pal.bg;
    tctx.fillRect(0, 0, w, h);

    const sim = sims[activeDriver];
    const frames = sim && sim.frames ? sim.frames : [];
    const padL = 46, padR = 46, padT = 18, padB = 26;
    const pw = w - padL - padR;
    const ph = h - padT - padB;

    if (frames.length < 2) {
      tctx.fillStyle = pal.telemLabel;
      tctx.font = "500 12.5px Inter, system-ui, sans-serif";
      tctx.textAlign = "center";
      tctx.fillText("No simulated trajectory for active planner.", w / 2, h / 2);
      els.telemSummary.textContent = "Select a solvable planner or adjust obstacles to inspect live steering & velocity telemetry.";
      return;
    }

    const maxT = Math.max(frames[frames.length - 1].t, 0.1);
    const xAt = t => padL + (t / maxT) * pw;
    const maxSteerDeg = 36;
    const ySteer = rad => {
      const d = clamp((rad * 180) / Math.PI, -maxSteerDeg, maxSteerDeg);
      return padT + ph / 2 - (d / maxSteerDeg) * (ph / 2);
    };
    const vMin = -0.65, vMax = 1.25;
    const yVel = v => padT + ph - ((clamp(v, vMin, vMax) - vMin) / (vMax - vMin)) * ph;

    // Grid + Left axis (Steering deg, #d1b5ff) + Right axis (Velocity m/s, #8ab4f8)
    tctx.font = "500 10.5px Inter, system-ui, sans-serif";
    [-30, -15, 0, 15, 30].forEach(deg => {
      const y = padT + ph / 2 - (deg / maxSteerDeg) * (ph / 2);
      tctx.strokeStyle = deg === 0 ? pal.telemAxis : pal.telemGrid;
      tctx.lineWidth = deg === 0 ? 1.2 : 1;
      tctx.beginPath(); tctx.moveTo(padL, y); tctx.lineTo(w - padR, y); tctx.stroke();
      tctx.fillStyle = pal.telemSteer;
      tctx.textAlign = "right";
      tctx.fillText(`${deg}\u00B0`, padL - 6, y + 3.5);
    });
    [-0.5, 0.0, 0.5, 1.0].forEach(v => {
      const y = yVel(v);
      tctx.fillStyle = pal.telemVel;
      tctx.textAlign = "left";
      tctx.fillText(`${v.toFixed(1)}`, w - padR + 6, y + 3.5);
    });

    // Velocity curve v(t) (#8ab4f8)
    tctx.strokeStyle = pal.telemVel;
    tctx.lineWidth = 2.0;
    tctx.setLineDash([5, 3]);
    tctx.beginPath();
    frames.forEach((f, i) => {
      const x = xAt(f.t), y = yVel(f.v);
      if (i === 0) tctx.moveTo(x, y); else tctx.lineTo(x, y);
    });
    tctx.stroke();
    tctx.setLineDash([]);

    // Steering curve delta(t) (#d1b5ff)
    tctx.strokeStyle = pal.telemSteer;
    tctx.lineWidth = 2.2;
    tctx.beginPath();
    frames.forEach((f, i) => {
      const x = xAt(f.t), y = ySteer(f.delta);
      if (i === 0) tctx.moveTo(x, y); else tctx.lineTo(x, y);
    });
    tctx.stroke();

    // Active playback cursor (#e6b468)
    const idx = clamp(Math.floor(playFrameIdx), 0, frames.length - 1);
    const cur = frames[idx];
    const cx = xAt(cur.t);
    tctx.strokeStyle = pal.telemCursor;
    tctx.lineWidth = 1.6;
    tctx.beginPath(); tctx.moveTo(cx, padT); tctx.lineTo(cx, h - padB); tctx.stroke();

    tctx.fillStyle = pal.telemSteer;
    tctx.strokeStyle = pal.bg;
    tctx.lineWidth = 1.4;
    tctx.beginPath(); tctx.arc(cx, ySteer(cur.delta), 4.2, 0, 2 * Math.PI); tctx.fill(); tctx.stroke();

    tctx.fillStyle = pal.telemVel;
    tctx.beginPath(); tctx.arc(cx, yVel(cur.v), 4.2, 0, 2 * Math.PI); tctx.fill(); tctx.stroke();

    // Time ticks (tabular labels, rgba(255,255,255,0.58))
    for (let i = 0; i <= 4; i++) {
      const t = (i / 4) * maxT;
      tctx.fillStyle = pal.telemLabel;
      tctx.textAlign = "center";
      tctx.fillText(`${t.toFixed(1)} s`, xAt(t), h - 8);
    }

    const degNow = ((cur.delta * 180) / Math.PI).toFixed(1);
    els.telemSummary.textContent =
      `t = ${cur.t.toFixed(2)} s | v = ${cur.v.toFixed(2)} m/s | \u03B4 = ${degNow}\u00B0 | CTE = ${(cur.cteM * 100).toFixed(1)} cm | Min LiDAR = ${(cur.minLidarM * 100).toFixed(1)} cm`;
  }

  /* ========================================================================
     POINTER & MAP EDITING INTERACTIONS
     ======================================================================== */
  function hitTestAll(wx, wy) {
    // 1. Heading tips (for rotating start/goal smoothly in Move tool)
    const headDist = 0.36;
    const sTipX = mapState.start.x + Math.cos(mapState.start.theta) * headDist;
    const sTipY = mapState.start.y + Math.sin(mapState.start.theta) * headDist;
    if (Math.hypot(wx - sTipX, wy - sTipY) < 0.22) return { kind: "startHead" };

    const gTipX = mapState.goal.x + Math.cos(mapState.goal.theta) * headDist;
    const gTipY = mapState.goal.y + Math.sin(mapState.goal.theta) * headDist;
    if (Math.hypot(wx - gTipX, wy - gTipY) < 0.22) return { kind: "goalHead" };

    // 2. Start / Goal centers
    if (Math.hypot(wx - mapState.start.x, wy - mapState.start.y) < 0.28) return { kind: "start" };
    if (Math.hypot(wx - mapState.goal.x, wy - mapState.goal.y) < 0.28) return { kind: "goal" };

    // 3. Waypoints
    for (let i = mapState.waypoints.length - 1; i >= 0; i--) {
      if (Math.hypot(wx - mapState.waypoints[i].x, wy - mapState.waypoints[i].y) < 0.26) {
        return { kind: "wp", index: i };
      }
    }

    // 4. Obstacles (top-most first)
    for (let i = mapState.obstacles.length - 1; i >= 0; i--) {
      if (hitTestObstacle(mapState.obstacles[i], wx, wy, 0.08)) {
        return { kind: "obs", id: mapState.obstacles[i].id, index: i };
      }
    }
    return null;
  }

  function eraseAt(wx, wy) {
    let changed = false;
    for (let i = mapState.obstacles.length - 1; i >= 0; i--) {
      if (hitTestObstacle(mapState.obstacles[i], wx, wy, 0.10)) {
        mapState.obstacles.splice(i, 1);
        changed = true;
        break;
      }
    }
    if (!changed) {
      for (let i = mapState.waypoints.length - 1; i >= 0; i--) {
        if (Math.hypot(wx - mapState.waypoints[i].x, wy - mapState.waypoints[i].y) < 0.28) {
          mapState.waypoints.splice(i, 1);
          changed = true;
          break;
        }
      }
    }
    return changed;
  }

  canvas.addEventListener("contextmenu", e => {
    e.preventDefault();
    if (tool === "waypoint" && mapState.waypoints.length) {
      const w = eventToWorld(e);
      let bestIdx = mapState.waypoints.length - 1;
      let bestD = Infinity;
      mapState.waypoints.forEach((wp, i) => {
        const d = Math.hypot(wp.x - w.x, wp.y - w.y);
        if (d < bestD) { bestD = d; bestIdx = i; }
      });
      pushUndo();
      mapState.waypoints.splice(bestIdx, 1);
      scheduleReplan(40);
      drawMapCanvas();
    }
  });

  canvas.addEventListener("pointerdown", e => {
    if (e.button !== 0) return;
    canvas.setPointerCapture(e.pointerId);
    const w = eventToWorld(e);

    if (tool === "rect") {
      drag = { mode: "drawRect", x0: w.x, y0: w.y, x1: w.x, y1: w.y };
      drawMapCanvas();
      return;
    }
    if (tool === "circle") {
      drag = { mode: "drawCircle", x0: w.x, y0: w.y, x1: w.x, y1: w.y };
      drawMapCanvas();
      return;
    }
    if (tool === "erase") {
      drag = { mode: "erase", pushedUndo: false };
      const snap = cloneState(mapState);
      if (eraseAt(w.x, w.y)) {
        undoStack.push(snap);
        if (undoStack.length > 35) undoStack.shift();
        if (els.btnUndo) els.btnUndo.disabled = false;
        drag.pushedUndo = true;
        scheduleReplan(60);
        drawMapCanvas();
      }
      return;
    }
    if (tool === "start") {
      pushUndo();
      mapState.start.x = w.x;
      mapState.start.y = w.y;
      drag = { mode: "setStart", x0: w.x, y0: w.y };
      scheduleReplan(60);
      drawMapCanvas();
      return;
    }
    if (tool === "goal") {
      pushUndo();
      mapState.goal.x = w.x;
      mapState.goal.y = w.y;
      drag = { mode: "setGoal", x0: w.x, y0: w.y };
      scheduleReplan(60);
      drawMapCanvas();
      return;
    }
    if (tool === "waypoint") {
      pushUndo();
      mapState.waypoints.push({ x: w.x, y: w.y });
      scheduleReplan(40);
      drawMapCanvas();
      return;
    }
    if (tool === "move") {
      const hit = hitTestAll(w.x, w.y);
      if (!hit) return;
      pushUndo();
      if (hit.kind === "obs") {
        const obs = mapState.obstacles[hit.index];
        drag = { mode: "moveObs", id: obs.id, dx: obs.x - w.x, dy: obs.y - w.y };
      } else if (hit.kind === "wp") {
        drag = { mode: "moveWp", index: hit.index };
      } else if (hit.kind === "start") {
        drag = { mode: "moveStart" };
      } else if (hit.kind === "goal") {
        drag = { mode: "moveGoal" };
      } else if (hit.kind === "startHead") {
        drag = { mode: "rotStart" };
      } else if (hit.kind === "goalHead") {
        drag = { mode: "rotGoal" };
      }
    }
  });

  canvas.addEventListener("pointermove", e => {
    const w = eventToWorld(e);
    cursorWorld = w;
    if (els.cursorCoords) {
      const cost = costmap.getCost(w.x, w.y);
      els.cursorCoords.textContent = `(${w.x.toFixed(2)} m, ${w.y.toFixed(2)} m) | cost: ${cost}`;
    }

    if (!drag) {
      hoverTarget = tool === "move" || tool === "erase" ? hitTestAll(w.x, w.y) : null;
      canvas.style.cursor = tool === "move"
        ? (hoverTarget ? "grab" : "default")
        : (tool === "erase" ? "not-allowed" : "crosshair");
      drawMapCanvas();
      return;
    }

    if (drag.mode === "drawRect" || drag.mode === "drawCircle") {
      drag.x1 = w.x;
      drag.y1 = w.y;
      drawMapCanvas();
      return;
    }
    if (drag.mode === "erase") {
      const snap = !drag.pushedUndo ? cloneState(mapState) : null;
      if (eraseAt(w.x, w.y)) {
        if (!drag.pushedUndo && snap) {
          undoStack.push(snap);
          if (undoStack.length > 35) undoStack.shift();
          if (els.btnUndo) els.btnUndo.disabled = false;
          drag.pushedUndo = true;
        }
        scheduleReplan(70);
        drawMapCanvas();
      }
      return;
    }
    if (drag.mode === "setStart" || drag.mode === "rotStart") {
      const dx = w.x - mapState.start.x;
      const dy = w.y - mapState.start.y;
      if (Math.hypot(dx, dy) > 0.08) {
        mapState.start.theta = wrapAngle(Math.atan2(dy, dx));
        scheduleReplan(80);
        drawMapCanvas();
      }
      return;
    }
    if (drag.mode === "setGoal" || drag.mode === "rotGoal") {
      const dx = w.x - mapState.goal.x;
      const dy = w.y - mapState.goal.y;
      if (Math.hypot(dx, dy) > 0.08) {
        mapState.goal.theta = wrapAngle(Math.atan2(dy, dx));
        scheduleReplan(80);
        drawMapCanvas();
      }
      return;
    }
    if (drag.mode === "moveStart") {
      mapState.start.x = w.x;
      mapState.start.y = w.y;
      scheduleReplan(80);
      drawMapCanvas();
      return;
    }
    if (drag.mode === "moveGoal") {
      mapState.goal.x = w.x;
      mapState.goal.y = w.y;
      scheduleReplan(80);
      drawMapCanvas();
      return;
    }
    if (drag.mode === "moveWp") {
      mapState.waypoints[drag.index].x = w.x;
      mapState.waypoints[drag.index].y = w.y;
      scheduleReplan(80);
      drawMapCanvas();
      return;
    }
    if (drag.mode === "moveObs") {
      const obs = mapState.obstacles.find(o => o.id === drag.id);
      if (obs) {
        obs.x = clamp(w.x + drag.dx, 0.2, WORLD_W - 0.2);
        obs.y = clamp(w.y + drag.dy, 0.2, WORLD_H - 0.2);
        scheduleReplan(80);
        drawMapCanvas();
      }
    }
  });

  canvas.addEventListener("pointerup", e => {
    if (!drag) return;
    const d = drag;
    drag = null;
    try { canvas.releasePointerCapture(e.pointerId); } catch (_) { /* ignore */ }

    if (d.mode === "drawRect") {
      const rw = Math.abs(d.x1 - d.x0);
      const rh = Math.abs(d.y1 - d.y0);
      if (rw >= 0.06 || rh >= 0.06) {
        pushUndo();
        mapState.obstacles.push({
          id: `user_rect_${nextObsId++}`,
          type: "rect",
          x: (d.x0 + d.x1) / 2,
          y: (d.y0 + d.y1) / 2,
          w: Math.max(0.16, rw),
          h: Math.max(0.16, rh),
          angle: 0
        });
        runReplanNow();
      } else {
        drawMapCanvas();
      }
    } else if (d.mode === "drawCircle") {
      const dist = Math.hypot(d.x1 - d.x0, d.y1 - d.y0);
      const radius = dist < 0.08 ? 0.25 : clamp(dist, 0.12, 2.5);
      pushUndo();
      mapState.obstacles.push({
        id: `user_cyl_${nextObsId++}`,
        type: "circle",
        x: d.x0,
        y: d.y0,
        r: radius
      });
      runReplanNow();
    } else {
      scheduleReplan(20);
    }
  });

  /* ========================================================================
     PRESETS, TOOLBAR & PARAMETER EVENT WIRING
     ======================================================================== */
  function loadPreset(presetId) {
    setPlaying(false);
    currentPresetId = presetId;
    const p = getPreset(presetId);
    undoStack.length = 0;
    if (els.btnUndo) els.btnUndo.disabled = true;
    mapState = {
      start: { ...p.start },
      goal: { ...p.goal },
      waypoints: (p.waypoints || []).map(w => ({ x: w.x, y: w.y })),
      obstacles: (p.obstacles || []).map(o => ({ ...o }))
    };
    playFrameIdx = 0;
    els.presetSelect.value = presetId;
    els.presetPills.querySelectorAll(".pill").forEach(btn => {
      btn.classList.toggle("active", btn.dataset.preset === presetId);
    });
    runReplanNow();
  }

  function populatePresets() {
    els.presetSelect.innerHTML = "";
    els.presetPills.innerHTML = "";
    PRESET_IDS.forEach(id => {
      const p = PRESETS[id];
      const opt = document.createElement("option");
      opt.value = id;
      opt.textContent = p.name;
      els.presetSelect.appendChild(opt);

      const pill = document.createElement("button");
      pill.type = "button";
      pill.className = "pill" + (id === currentPresetId ? " active" : "") + (id === "trap" ? " highlight" : "");
      pill.dataset.preset = id;
      pill.textContent = p.name.split("\u2014")[0].trim();
      pill.title = p.description;
      pill.addEventListener("click", () => loadPreset(id));
      els.presetPills.appendChild(pill);
    });
  }

  function setTool(nextTool) {
    tool = nextTool;
    document.querySelectorAll("[data-sb-tool]").forEach(btn => {
      const on = btn.dataset.sbTool === nextTool;
      btn.classList.toggle("btn-primary", on);
    });
    els.toolHint.textContent = TOOL_HINTS[nextTool] || "";
    hoverTarget = null;
    drawMapCanvas();
  }

  document.querySelectorAll("[data-sb-tool]").forEach(btn => {
    btn.addEventListener("click", () => setTool(btn.dataset.sbTool));
  });

  els.presetSelect.addEventListener("change", () => loadPreset(els.presetSelect.value));
  els.btnUndo.addEventListener("click", popUndo);
  els.btnClearObs.addEventListener("click", () => {
    if (!mapState.obstacles.length) return;
    pushUndo();
    mapState.obstacles = [];
    runReplanNow();
  });
  els.btnClearWps.addEventListener("click", () => {
    if (!mapState.waypoints.length) return;
    pushUndo();
    mapState.waypoints = [];
    runReplanNow();
  });
  els.btnResetPreset.addEventListener("click", () => loadPreset(currentPresetId));
  els.btnReplan.addEventListener("click", runReplanNow);

  els.btnPlay.addEventListener("click", () => setPlaying(!isPlaying));
  els.btnResetSim.addEventListener("click", () => {
    setPlaying(false);
    playFrameIdx = 0;
    syncPlaybackControls();
    drawAll();
  });
  els.timeSlider.addEventListener("input", () => {
    setPlaying(false);
    playFrameIdx = parseInt(els.timeSlider.value, 10) || 0;
    syncPlaybackControls();
    drawAll();
  });
  els.speedSelect.addEventListener("change", () => {
    playSpeed = parseFloat(els.speedSelect.value) || 1.0;
  });

  els.driverSelect.addEventListener("change", () => {
    setPlaying(false);
    activeDriver = els.driverSelect.value;
    playFrameIdx = 0;
    syncPlaybackControls();
    renderComparisonTable();
    drawAll();
  });

  [els.showP1, els.showP2, els.showP3, els.showHeatmap, els.showTree, els.showFootprint, els.showLidar].forEach(cb => {
    cb.addEventListener("change", drawAll);
  });

  [
    els.wheelbase, els.maxSteer, els.inflation, els.ayMax, els.maxSpeed, els.estopDist,
    els.bsLambda, els.bsCostThresh, els.bsBackoff,
    els.hybRadius, els.hybStep, els.hybBins, els.hybRevPen, els.hybSwitchPen, els.hybSmoothIters, els.hyb3Pt
  ].forEach(ctrl => {
    ctrl.addEventListener("input", () => {
      syncParamLabels();
      scheduleReplan(80);
    });
    ctrl.addEventListener("change", () => {
      syncParamLabels();
      scheduleReplan(40);
    });
  });

  els.btnResetParams.addEventListener("click", resetParamsToDefaults);

  // Keyboard Undo (Ctrl+Z / Cmd+Z) while Sandbox tab is active
  window.addEventListener("keydown", e => {
    const panel = document.getElementById("panel-sandbox");
    if (!panel || !panel.classList.contains("active")) return;
    if ((e.ctrlKey || e.metaKey) && e.key.toLowerCase() === "z") {
      e.preventDefault();
      popUndo();
    }
  });

  // React to theme toggle & tab switches from index.html
  window.addEventListener("themechange", () => {
    rebuildHeatmapCache();
    renderComparisonTable();
    drawAll();
  });
  window.addEventListener("tabchange", e => {
    if (e.detail && e.detail.tab !== "sandbox") {
      setPlaying(false);
    } else {
      drawAll();
    }
  });

  // Boot Sandbox!
  populatePresets();
  syncParamLabels();
  setTool("move");
  loadPreset("trap");
}

if (document.readyState === "loading") {
  document.addEventListener("DOMContentLoaded", initSandbox);
} else {
  initSandbox();
}
