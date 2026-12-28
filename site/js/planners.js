// Copyright 2026 Remigiusz Lesny
// Autonomous RC Vehicle — Interactive Planner Sandbox
// Faithful ES module ports of the C++17 M.Sc. planners:
//   - P1: Nav2-style 8-connected Grid A* with costmap inflation penalty
//   - P2: C^2 Penalized Cubic B-Spline (bspline_trajectory_node.cpp)
//   - P3: 3D (x, y, theta) Ackermann Hybrid A* + Step-6 Cusp-Preserving Smoother
//         (hybrid_astar_node.cpp)
//
// Shared coordinate contract: right-handed world meters (+x right, +y up,
// theta CCW radians from +x), operating on a CostmapGrid instance.

const TWO_PI = 2 * Math.PI;
const SQRT2 = Math.SQRT2;

export const DEFAULT_PLANNER_PARAMS = {
  wheelbase: 0.26,
  maxSteerRad: 0.50,
  bodyRadius: 0.14,
  // Grid A* / costmap
  costWeight: 2.5,
  // B-Spline (P2)
  bsplineLambda: 18.0,
  bsplineSamplesPerSeg: 5,
  bsplineSafetyBackoff: true,
  bsplineCostThreshold: 50,
  // Hybrid A* (P3)
  hybridPlanRadius: 0.71,
  hybridStepLen: 0.22,
  hybridHeadingBins: 24, // 15 deg
  hybridReversePenalty: 2.2,
  hybridSwitchPenalty: 2.5,
  hybridCostWeight: 0.4,
  hybridSmoothIters: 6,
  hybridUse3PtFootprint: true,
  hybridMaxIterations: 28000,
  hybridTimeBudgetMs: 280
};

// ---------------------------------------------------------------------------
// Utility helpers
// ---------------------------------------------------------------------------

function nowMs() {
  return typeof performance !== 'undefined' && typeof performance.now === 'function'
    ? performance.now()
    : Date.now();
}

function wrapAngle(a) {
  let r = a;
  while (r > Math.PI) r -= TWO_PI;
  while (r <= -Math.PI) r += TWO_PI;
  return r;
}

function angleDiff(a, b) {
  return wrapAngle(a - b);
}

function finiteOr(val, fallback) {
  return typeof val === 'number' && Number.isFinite(val) ? val : fallback;
}

function sanitizeParams(params) {
  const p = { ...DEFAULT_PLANNER_PARAMS, ...(params || {}) };
  p.wheelbase = Math.max(0.08, finiteOr(p.wheelbase, DEFAULT_PLANNER_PARAMS.wheelbase));
  p.maxSteerRad = Math.max(0.1, Math.min(1.2, finiteOr(p.maxSteerRad, DEFAULT_PLANNER_PARAMS.maxSteerRad)));
  p.bodyRadius = Math.max(0.04, finiteOr(p.bodyRadius, DEFAULT_PLANNER_PARAMS.bodyRadius));
  p.costWeight = Math.max(0, finiteOr(p.costWeight, DEFAULT_PLANNER_PARAMS.costWeight));
  p.bsplineLambda = Math.max(0, finiteOr(p.bsplineLambda, DEFAULT_PLANNER_PARAMS.bsplineLambda));
  p.bsplineSamplesPerSeg = Math.max(2, Math.min(20, Math.round(finiteOr(p.bsplineSamplesPerSeg, DEFAULT_PLANNER_PARAMS.bsplineSamplesPerSeg))));
  p.bsplineSafetyBackoff = Boolean(p.bsplineSafetyBackoff);
  p.bsplineCostThreshold = Math.max(1, Math.min(99, finiteOr(p.bsplineCostThreshold, DEFAULT_PLANNER_PARAMS.bsplineCostThreshold)));
  p.hybridPlanRadius = Math.max(0.2, finiteOr(p.hybridPlanRadius, DEFAULT_PLANNER_PARAMS.hybridPlanRadius));
  p.hybridStepLen = Math.max(0.08, Math.min(0.6, finiteOr(p.hybridStepLen, DEFAULT_PLANNER_PARAMS.hybridStepLen)));
  p.hybridHeadingBins = Math.max(8, Math.min(72, Math.round(finiteOr(p.hybridHeadingBins, DEFAULT_PLANNER_PARAMS.hybridHeadingBins))));
  p.hybridReversePenalty = Math.max(1.0, finiteOr(p.hybridReversePenalty, DEFAULT_PLANNER_PARAMS.hybridReversePenalty));
  p.hybridSwitchPenalty = Math.max(0.0, finiteOr(p.hybridSwitchPenalty, DEFAULT_PLANNER_PARAMS.hybridSwitchPenalty));
  p.hybridCostWeight = Math.max(0.0, finiteOr(p.hybridCostWeight, DEFAULT_PLANNER_PARAMS.hybridCostWeight));
  p.hybridSmoothIters = Math.max(0, Math.min(20, Math.round(finiteOr(p.hybridSmoothIters, DEFAULT_PLANNER_PARAMS.hybridSmoothIters))));
  p.hybridUse3PtFootprint = Boolean(p.hybridUse3PtFootprint);
  p.hybridMaxIterations = Math.max(500, Math.round(finiteOr(p.hybridMaxIterations, DEFAULT_PLANNER_PARAMS.hybridMaxIterations)));
  p.hybridTimeBudgetMs = Math.max(20, finiteOr(p.hybridTimeBudgetMs, DEFAULT_PLANNER_PARAMS.hybridTimeBudgetMs));
  return p;
}

// Fast zero-allocation binary min-heap backed by typed arrays
class MinHeap {
  constructor(initialCap = 4096) {
    this.cap = initialCap;
    this.size = 0;
    this.keys = new Float64Array(initialCap);
    this.vals = new Int32Array(initialCap);
    this.lastKey = 0;
  }

  _grow() {
    const nextCap = this.cap * 2;
    const nk = new Float64Array(nextCap);
    const nv = new Int32Array(nextCap);
    nk.set(this.keys);
    nv.set(this.vals);
    this.keys = nk;
    this.vals = nv;
    this.cap = nextCap;
  }

  push(key, val) {
    if (this.size >= this.cap) this._grow();
    let i = this.size++;
    const keys = this.keys;
    const vals = this.vals;
    while (i > 0) {
      const parent = (i - 1) >> 1;
      if (keys[parent] <= key) break;
      keys[i] = keys[parent];
      vals[i] = vals[parent];
      i = parent;
    }
    keys[i] = key;
    vals[i] = val;
  }

  pop() {
    const keys = this.keys;
    const vals = this.vals;
    this.lastKey = keys[0];
    const out = vals[0];
    const n = --this.size;
    if (n > 0) {
      const k = keys[n];
      const v = vals[n];
      let i = 0;
      const half = n >> 1;
      while (i < half) {
        let child = (i << 1) + 1;
        const right = child + 1;
        if (right < n && keys[right] < keys[child]) child = right;
        if (k <= keys[child]) break;
        keys[i] = keys[child];
        vals[i] = vals[child];
        i = child;
      }
      keys[i] = k;
      vals[i] = v;
    }
    return out;
  }
}

// Check if a 2D point is blocked for center-based grid planners
function isPointBlocked2D(costmap, x, y) {
  if (!Number.isFinite(x) || !Number.isFinite(y)) return true;
  const { gx, gy } = costmap.worldToGrid(x, y);
  if (gx < 0 || gy < 0 || gx >= costmap.cols || gy >= costmap.rows) return true;
  if (costmap.isOccupied(x, y)) return true;
  return costmap.getCost(x, y) >= 99;
}

// Compute tangent headings (for forward-only paths) and segment-wise Menger curvature
function computeGeometryAndMetrics(costmap, rawPoints, params, options = {}) {
  const preserveTheta = Boolean(options.preserveTheta);
  const use3PtClearance = Boolean(options.use3PtClearance);
  const n = rawPoints.length;
  const points = new Array(n);

  for (let i = 0; i < n; i++) {
    const src = rawPoints[i];
    points[i] = {
      x: src.x,
      y: src.y,
      theta: finiteOr(src.theta, 0),
      dir: src.dir === -1 ? -1 : 1,
      kappa: 0
    };
  }

  // Compute cusps (indices where travel direction flips)
  const cusps = [];
  for (let i = 1; i < n; i++) {
    if (points[i].dir !== points[i - 1].dir) {
      cusps.push(i);
    }
  }

  // Compute tangent headings if not preserved from kinematic rollout
  if (!preserveTheta && n >= 2) {
    for (let i = 0; i < n; i++) {
      let dx = 0;
      let dy = 0;
      if (i > 0 && i + 1 < n && points[i - 1].dir === points[i].dir && points[i + 1].dir === points[i].dir) {
        dx = points[i + 1].x - points[i - 1].x;
        dy = points[i + 1].y - points[i - 1].y;
      } else if (i + 1 < n && points[i + 1].dir === points[i].dir) {
        dx = points[i + 1].x - points[i].x;
        dy = points[i + 1].y - points[i].y;
      } else if (i > 0 && points[i - 1].dir === points[i].dir) {
        dx = points[i].x - points[i - 1].x;
        dy = points[i].y - points[i - 1].y;
      } else if (i + 1 < n) {
        dx = points[i + 1].x - points[i].x;
        dy = points[i + 1].y - points[i].y;
      } else if (i > 0) {
        dx = points[i].x - points[i - 1].x;
        dy = points[i].y - points[i - 1].y;
      }
      if (dx * dx + dy * dy > 1e-12) {
        let th = Math.atan2(dy, dx);
        if (points[i].dir < 0) th = wrapAngle(th + Math.PI);
        points[i].theta = th;
      } else if (i > 0) {
        points[i].theta = points[i - 1].theta;
      }
    }
  }

  // Path length & segment-wise signed Menger curvature (skipping cusp boundaries)
  let pathLength = 0;
  for (let i = 1; i < n; i++) {
    pathLength += Math.hypot(points[i].x - points[i - 1].x, points[i].y - points[i - 1].y);
  }

  let maxCurvature = 0;
  if (n >= 3) {
    let segStart = 0;
    while (segStart < n) {
      const segDir = points[segStart].dir;
      let segEnd = segStart;
      while (segEnd + 1 < n && points[segEnd + 1].dir === segDir) {
        segEnd++;
      }
      for (let i = segStart + 1; i < segEnd; i++) {
        const ax = points[i].x - points[i - 1].x;
        const ay = points[i].y - points[i - 1].y;
        const bx = points[i + 1].x - points[i].x;
        const by = points[i + 1].y - points[i].y;
        const cx = points[i + 1].x - points[i - 1].x;
        const cy = points[i + 1].y - points[i - 1].y;
        const la = Math.hypot(ax, ay);
        const lb = Math.hypot(bx, by);
        const lc = Math.hypot(cx, cy);
        const denom = la * lb * lc;
        if (denom > 1e-9) {
          const cross = ax * by - ay * bx;
          const k = (2.0 * cross) / denom;
          if (Number.isFinite(k)) {
            points[i].kappa = k;
            const ak = Math.abs(k);
            if (ak > maxCurvature) maxCurvature = ak;
          }
        }
      }
      if (segEnd - segStart >= 2) {
        points[segStart].kappa = points[segStart + 1].kappa;
        points[segEnd].kappa = points[segEnd - 1].kappa;
      }
      segStart = segEnd + 1;
    }
  }

  // Minimum clearance to nearest obstacle along the path
  let minClearanceM = Infinity;
  for (let i = 0; i < n; i++) {
    const pt = points[i];
    let c;
    if (use3PtClearance && typeof costmap.checkFootprint3Pt === 'function') {
      const fp = costmap.checkFootprint3Pt(pt.x, pt.y, pt.theta, params.wheelbase, params.bodyRadius);
      c = finiteOr(fp.minClearanceM, costmap.getDist(pt.x, pt.y) - params.bodyRadius);
    } else {
      c = costmap.getDist(pt.x, pt.y) - params.bodyRadius;
    }
    if (c < minClearanceM) minClearanceM = c;
  }
  if (!Number.isFinite(minClearanceM)) minClearanceM = 0;

  return {
    points,
    cusps,
    pathLength,
    maxCurvature,
    minClearanceM
  };
}

function makeFailure(status, tStart, extra = {}) {
  return {
    ok: false,
    status,
    points: [],
    cusps: [],
    planTimeMs: Math.max(0, nowMs() - tStart),
    pathLength: 0,
    maxCurvature: 0,
    minClearanceM: 0,
    nodesExpanded: 0,
    ...extra
  };
}

// ---------------------------------------------------------------------------
// P1: Nav2-style Forward-Only 8-Connected Grid A*
// ---------------------------------------------------------------------------

const DX8 = [1, -1, 0, 0, 1, 1, -1, -1];
const DY8 = [0, 0, 1, -1, 1, -1, 1, -1];

function runSingleLegGridAStar(costmap, from, to, costWeight) {
  const cols = costmap.cols;
  const rows = costmap.rows;
  const total = cols * rows;
  const res = costmap.resolution;
  const occ = costmap.occ;
  const cost = costmap.cost;

  const s = costmap.worldToGrid(from.x, from.y);
  const g = costmap.worldToGrid(to.x, to.y);

  const sIdx = s.gy * cols + s.gx;
  const gIdx = g.gy * cols + g.gx;

  if (sIdx === gIdx) {
    return {
      ok: true,
      points: [
        { x: from.x, y: from.y, dir: 1 },
        { x: to.x, y: to.y, dir: 1 }
      ],
      nodesExpanded: 0
    };
  }

  const gScore = new Float32Array(total);
  gScore.fill(Infinity);
  const parent = new Int32Array(total);
  parent.fill(-1);
  const closed = new Uint8Array(total);

  const heap = new MinHeap(2048);
  gScore[sIdx] = 0;

  const hOctile = (x, y) => {
    const adx = Math.abs(x - g.gx);
    const ady = Math.abs(y - g.gy);
    const mn = adx < ady ? adx : ady;
    const mx = adx > ady ? adx : ady;
    return (mx + (SQRT2 - 1.0) * mn) * res;
  };

  heap.push(hOctile(s.gx, s.gy), sIdx);

  let nodesExpanded = 0;
  let found = false;

  while (heap.size > 0) {
    const curIdx = heap.pop();
    if (closed[curIdx]) continue;
    closed[curIdx] = 1;
    nodesExpanded++;

    if (curIdx === gIdx) {
      found = true;
      break;
    }

    const cx = curIdx % cols;
    const cy = (curIdx - cx) / cols;
    const curG = gScore[curIdx];

    for (let k = 0; k < 8; k++) {
      const nx = cx + DX8[k];
      const ny = cy + DY8[k];
      if (nx < 0 || ny < 0 || nx >= cols || ny >= rows) continue;
      const nIdx = ny * cols + nx;
      if (closed[nIdx]) continue;
      if (occ[nIdx] || cost[nIdx] >= 99) continue;

      // Prevent diagonal corner-cutting across lethal cells
      if (k >= 4) {
        const idxA = cy * cols + nx;
        const idxB = ny * cols + cx;
        if (occ[idxA] || cost[idxA] >= 99 || occ[idxB] || cost[idxB] >= 99) continue;
      }

      const stepDist = (k < 4 ? 1.0 : SQRT2) * res;
      const cellPenalty = 1.0 + costWeight * (cost[nIdx] / 100.0);
      const ng = curG + stepDist * cellPenalty;

      if (ng < gScore[nIdx]) {
        gScore[nIdx] = ng;
        parent[nIdx] = curIdx;
        heap.push(ng + hOctile(nx, ny), nIdx);
      }
    }
  }

  if (!found) {
    return { ok: false, points: [], nodesExpanded };
  }

  const rev = [];
  for (let idx = gIdx; idx !== -1; idx = parent[idx]) {
    rev.push(idx);
  }
  rev.reverse();

  const pts = new Array(rev.length);
  for (let i = 0; i < rev.length; i++) {
    const idx = rev[i];
    const gx = idx % cols;
    const gy = (idx - gx) / cols;
    const w = costmap.gridToWorld(gx, gy);
    pts[i] = { x: w.x, y: w.y, dir: 1 };
  }
  pts[0].x = from.x;
  pts[0].y = from.y;
  pts[pts.length - 1].x = to.x;
  pts[pts.length - 1].y = to.y;

  return { ok: true, points: pts, nodesExpanded };
}

export function planGridAStar(costmap, start, goal, waypoints = [], params = {}) {
  const t0 = nowMs();
  const p = sanitizeParams(params);
  const wps = Array.isArray(waypoints) ? waypoints : [];

  if (!costmap || !start || !goal) {
    return makeFailure('NO_PATH', t0);
  }
  if (isPointBlocked2D(costmap, start.x, start.y)) {
    return makeFailure('START_BLOCKED', t0);
  }
  if (isPointBlocked2D(costmap, goal.x, goal.y)) {
    return makeFailure('GOAL_BLOCKED', t0);
  }
  for (let i = 0; i < wps.length; i++) {
    if (isPointBlocked2D(costmap, wps[i].x, wps[i].y)) {
      return makeFailure('NO_PATH', t0);
    }
  }

  // Degenerate start == goal with no waypoints
  if (wps.length === 0 && Math.hypot(goal.x - start.x, goal.y - start.y) < 1e-3) {
    const th = finiteOr(start.theta, finiteOr(goal.theta, 0));
    const geom = computeGeometryAndMetrics(
      costmap,
      [
        { x: start.x, y: start.y, theta: th, dir: 1 },
        { x: goal.x, y: goal.y, theta: finiteOr(goal.theta, th), dir: 1 }
      ],
      p,
      { preserveTheta: true }
    );
    return {
      ok: true,
      status: 'OK',
      ...geom,
      planTimeMs: Math.max(0, nowMs() - t0),
      nodesExpanded: 0
    };
  }

  const targets = [start, ...wps, goal];
  const combined = [];
  let totalExpanded = 0;

  for (let leg = 0; leg < targets.length - 1; leg++) {
    const res = runSingleLegGridAStar(costmap, targets[leg], targets[leg + 1], p.costWeight);
    totalExpanded += res.nodesExpanded;
    if (!res.ok) {
      return makeFailure('NO_PATH', t0, { nodesExpanded: totalExpanded });
    }
    const startIdx = leg === 0 ? 0 : 1;
    for (let i = startIdx; i < res.points.length; i++) {
      combined.push(res.points[i]);
    }
  }

  const geom = computeGeometryAndMetrics(costmap, combined, p, { preserveTheta: false });
  return {
    ok: true,
    status: 'OK',
    ...geom,
    planTimeMs: Math.max(0, nowMs() - t0),
    nodesExpanded: totalExpanded
  };
}

// ---------------------------------------------------------------------------
// P2: C^2 Penalized Cubic B-Spline (port of bspline_trajectory_node.cpp)
// ---------------------------------------------------------------------------

// Uniform arc-length resampling of raw polyline into evenly spaced control points
function resampleUniform(pts, targetSpacingM = 0.18) {
  const n = pts.length;
  if (n <= 2) return pts.map((pt) => ({ x: pt.x, y: pt.y }));

  const cumLen = new Float64Array(n);
  cumLen[0] = 0;
  for (let i = 1; i < n; i++) {
    cumLen[i] = cumLen[i - 1] + Math.hypot(pts[i].x - pts[i - 1].x, pts[i].y - pts[i - 1].y);
  }
  const totalLen = cumLen[n - 1];
  if (totalLen < 1e-4) {
    return [
      { x: pts[0].x, y: pts[0].y },
      { x: pts[n - 1].x, y: pts[n - 1].y }
    ];
  }

  const numSegs = Math.max(3, Math.round(totalLen / targetSpacingM));
  const out = new Array(numSegs + 1);
  out[0] = { x: pts[0].x, y: pts[0].y };
  out[numSegs] = { x: pts[n - 1].x, y: pts[n - 1].y };

  let cursor = 0;
  for (let i = 1; i < numSegs; i++) {
    const targetS = (i / numSegs) * totalLen;
    while (cursor + 1 < n - 1 && cumLen[cursor + 1] < targetS) {
      cursor++;
    }
    const segStart = cumLen[cursor];
    const segEnd = cumLen[cursor + 1];
    const segLen = segEnd - segStart;
    const t = segLen > 1e-9 ? (targetS - segStart) / segLen : 0;
    out[i] = {
      x: pts[cursor].x + t * (pts[cursor + 1].x - pts[cursor].x),
      y: pts[cursor].y + t * (pts[cursor + 1].y - pts[cursor].y)
    };
  }
  return out;
}

// Fast O(n) SPD pentadiagonal Cholesky solver for (I + lambda * D2^T * D2) P = Q
// with exact pinned endpoints P[0] = Q[0] and P[n-1] = Q[n-1].
function solvePenalizedControlPoints(q, lambda) {
  const n = q.length;
  if (n < 4 || lambda <= 1e-9) {
    return q.map((pt) => ({ x: pt.x, y: pt.y }));
  }

  const m = n - 2; // interior unknowns P[1 .. n-2]
  const d0 = new Float64Array(m);
  const d1 = new Float64Array(m); // subdiagonal M[i+1, i]
  const d2 = new Float64Array(m); // 2nd subdiagonal M[i+2, i]
  const bx = new Float64Array(m);
  const by = new Float64Array(m);

  for (let k = 0; k < m; k++) {
    d0[k] = 1.0;
    bx[k] = q[k + 1].x;
    by[k] = q[k + 1].y;
  }

  const w = [1.0, -2.0, 1.0];
  for (let r = 0; r < n - 2; r++) {
    for (let a = 0; a < 3; a++) {
      const ca = r + a;
      if (ca < 1 || ca > n - 2) continue;
      const ia = ca - 1;
      for (let b = 0; b < 3; b++) {
        const cb = r + b;
        const val = lambda * w[a] * w[b];
        if (cb === 0) {
          bx[ia] -= val * q[0].x;
          by[ia] -= val * q[0].y;
        } else if (cb === n - 1) {
          bx[ia] -= val * q[n - 1].x;
          by[ia] -= val * q[n - 1].y;
        } else {
          const ib = cb - 1;
          if (ia === ib) d0[ia] += val;
          else if (ia === ib + 1) d1[ib] += val;
          else if (ia === ib + 2) d2[ib] += val;
        }
      }
    }
  }

  // Banded Cholesky factorization: M = L * L^T
  const L0 = new Float64Array(m);
  const L1 = new Float64Array(m);
  const L2 = new Float64Array(m);

  for (let i = 0; i < m; i++) {
    let s0 = d0[i];
    if (i >= 1) s0 -= L1[i - 1] * L1[i - 1];
    if (i >= 2) s0 -= L2[i - 2] * L2[i - 2];
    const diag = Math.sqrt(Math.max(1e-12, s0));
    L0[i] = diag;

    if (i + 1 < m) {
      let s1 = d1[i];
      if (i >= 1) s1 -= L2[i - 1] * L1[i - 1];
      L1[i] = s1 / diag;
    }
    if (i + 2 < m) {
      L2[i] = d2[i] / diag;
    }
  }

  // Forward substitution L y = b
  const yx = new Float64Array(m);
  const yy = new Float64Array(m);
  for (let i = 0; i < m; i++) {
    let sx = bx[i];
    let sy = by[i];
    if (i >= 1) {
      sx -= L1[i - 1] * yx[i - 1];
      sy -= L1[i - 1] * yy[i - 1];
    }
    if (i >= 2) {
      sx -= L2[i - 2] * yx[i - 2];
      sy -= L2[i - 2] * yy[i - 2];
    }
    yx[i] = sx / L0[i];
    yy[i] = sy / L0[i];
  }

  // Back substitution L^T x = y
  const px = new Float64Array(m);
  const py = new Float64Array(m);
  for (let i = m - 1; i >= 0; i--) {
    let sx = yx[i];
    let sy = yy[i];
    if (i + 1 < m) {
      sx -= L1[i] * px[i + 1];
      sy -= L1[i] * py[i + 1];
    }
    if (i + 2 < m) {
      sx -= L2[i] * px[i + 2];
      sy -= L2[i] * py[i + 2];
    }
    px[i] = sx / L0[i];
    py[i] = sy / L0[i];
  }

  const out = new Array(n);
  out[0] = { x: q[0].x, y: q[0].y };
  for (let i = 0; i < m; i++) {
    out[i + 1] = { x: px[i], y: py[i] };
  }
  out[n - 1] = { x: q[n - 1].x, y: q[n - 1].y };
  return out;
}

// Clamped uniform cubic (k=3) B-spline evaluation using De Boor's algorithm
function evaluateClampedCubicBSpline(ctrl, samplesPerSeg = 5) {
  const n = ctrl.length;
  const k = 3;
  if (n < k + 1) {
    return ctrl.map((pt) => ({ x: pt.x, y: pt.y, dir: 1 }));
  }

  const m = n + k + 1;
  const knots = new Float64Array(m);
  const internalSpans = n - k;
  for (let i = 0; i < m; i++) {
    if (i <= k) knots[i] = 0.0;
    else if (i >= n) knots[i] = 1.0;
    else knots[i] = (i - k) / internalSpans;
  }

  const numSamples = Math.max(n, (n - 1) * samplesPerSeg + 1);
  const curve = new Array(numSamples);
  const dx = new Float64Array(4);
  const dy = new Float64Array(4);

  curve[0] = { x: ctrl[0].x, y: ctrl[0].y, dir: 1 };
  curve[numSamples - 1] = { x: ctrl[n - 1].x, y: ctrl[n - 1].y, dir: 1 };

  for (let sIdx = 1; sIdx < numSamples - 1; sIdx++) {
    const t = sIdx / (numSamples - 1);
    let span = Math.floor(t * internalSpans) + k;
    if (span < k) span = k;
    if (span >= n) span = n - 1;
    while (span < n - 1 && t >= knots[span + 1]) span++;
    while (span > k && t < knots[span]) span--;

    for (let j = 0; j <= k; j++) {
      dx[j] = ctrl[span - k + j].x;
      dy[j] = ctrl[span - k + j].y;
    }

    for (let r = 1; r <= k; r++) {
      for (let j = k; j >= r; j--) {
        const i = span - k + j;
        const denom = knots[i + k + 1 - r] - knots[i];
        const alpha = denom > 1e-12 ? (t - knots[i]) / denom : 0.0;
        dx[j] = (1.0 - alpha) * dx[j - 1] + alpha * dx[j];
        dy[j] = (1.0 - alpha) * dy[j - 1] + alpha * dy[j];
      }
    }
    curve[sIdx] = { x: dx[k], y: dy[k], dir: 1 };
  }

  return curve;
}

function checkCurveSafety(costmap, curve, costThreshold) {
  let maxCost = 0;
  let hardCollision = false;
  let overThreshold = false;
  for (let i = 0; i < curve.length; i++) {
    const pt = curve[i];
    const { gx, gy } = costmap.worldToGrid(pt.x, pt.y);
    if (gx < 0 || gy < 0 || gx >= costmap.cols || gy >= costmap.rows || costmap.isOccupied(pt.x, pt.y)) {
      hardCollision = true;
      overThreshold = true;
      maxCost = 100;
      break;
    }
    const c = costmap.getCost(pt.x, pt.y);
    if (c > maxCost) maxCost = c;
    if (c >= 99) {
      hardCollision = true;
      overThreshold = true;
      break;
    }
    if (c >= costThreshold) {
      overThreshold = true;
    }
  }
  return { safe: !hardCollision && !overThreshold, hardCollision, overThreshold, maxCost };
}

export function planBSpline(costmap, start, goal, waypoints = [], params = {}) {
  const t0 = nowMs();
  const p = sanitizeParams(params);

  let raw = params && params.rawPath ? params.rawPath : null;
  let inheritedMs = 0;
  if (!raw) {
    raw = planGridAStar(costmap, start, goal, waypoints, p);
  } else {
    inheritedMs = finiteOr(raw.planTimeMs, 0);
  }

  if (!raw || !raw.ok) {
    return makeFailure(raw ? raw.status : 'NO_PATH', t0, {
      nodesExpanded: raw ? finiteOr(raw.nodesExpanded, 0) : 0,
      backoffSteps: 0,
      curvatureReductionPct: 0
    });
  }

  const rawPts = raw.points;
  if (rawPts.length < 4 || raw.pathLength < 0.12) {
    const geom = computeGeometryAndMetrics(costmap, rawPts, p, { preserveTheta: false });
    return {
      ok: true,
      status: 'OK',
      ...geom,
      planTimeMs: inheritedMs + Math.max(0, nowMs() - t0),
      nodesExpanded: raw.nodesExpanded,
      backoffSteps: 0,
      curvatureReductionPct: 0
    };
  }

  const q = resampleUniform(rawPts, 0.18);
  let lambda = p.bsplineLambda;
  let backoffSteps = 0;
  let chosen = null;

  // Check baseline raw max cost so tight corridors whose raw A* path already has cost >= threshold
  // still allow localized safe smoothing without falling back to jagged A*.
  let rawMaxCost = 0;
  for (let i = 0; i < rawPts.length; i++) {
    const c = costmap.getCost(rawPts[i].x, rawPts[i].y);
    if (c > rawMaxCost) rawMaxCost = c;
  }

  if (!p.bsplineSafetyBackoff) {
    const ctrl = solvePenalizedControlPoints(q, lambda);
    chosen = evaluateClampedCubicBSpline(ctrl, p.bsplineSamplesPerSeg);
  } else {
    const MAX_HALVINGS = 9;
    let curLambda = lambda;
    let lastCtrl = null;

    for (let step = 0; step <= MAX_HALVINGS; step++) {
      const ctrl = solvePenalizedControlPoints(q, curLambda);
      const candidate = evaluateClampedCubicBSpline(ctrl, p.bsplineSamplesPerSeg);
      lastCtrl = ctrl;
      const chk = checkCurveSafety(costmap, candidate, p.bsplineCostThreshold);
      if (chk.safe) {
        chosen = candidate;
        backoffSteps = step;
        break;
      }
      curLambda *= 0.5;
      if (curLambda < 0.05) curLambda = 0.0;
    }

    // Localized control-point pull-back fallback if global lambda halving couldn't satisfy threshold
    // (e.g., a narrow gate whose raw A* cost is already >= bsplineCostThreshold, or a sharp corner)
    if (!chosen && lastCtrl) {
      backoffSteps = MAX_HALVINGS + 1;
      const blended = solvePenalizedControlPoints(q, Math.min(lambda, 4.0));
      const allowedThreshold = rawMaxCost >= p.bsplineCostThreshold
        ? Math.min(98, Math.max(p.bsplineCostThreshold, rawMaxCost + 4))
        : p.bsplineCostThreshold;

      for (let pullIter = 0; pullIter < 8; pullIter++) {
        const candidate = evaluateClampedCubicBSpline(blended, p.bsplineSamplesPerSeg);
        let anyBad = false;
        const nCtrl = blended.length;
        const numSamples = candidate.length;

        for (let sIdx = 0; sIdx < numSamples; sIdx++) {
          const pt = candidate[sIdx];
          const c = costmap.isOccupied(pt.x, pt.y) ? 100 : costmap.getCost(pt.x, pt.y);
          if (c >= allowedThreshold || c >= 99) {
            anyBad = true;
            const ci = Math.round((sIdx / (numSamples - 1)) * (nCtrl - 1));
            for (let off = -2; off <= 2; off++) {
              const idx = ci + off;
              if (idx > 0 && idx < nCtrl - 1) {
                blended[idx].x = 0.5 * blended[idx].x + 0.5 * q[idx].x;
                blended[idx].y = 0.5 * blended[idx].y + 0.5 * q[idx].y;
              }
            }
          }
        }
        if (!anyBad) {
          chosen = candidate;
          break;
        }
      }

      if (!chosen) {
        // Final collision-free check on raw unsmoothed cubic B-spline (lambda = 0) or raw polyline
        const zeroCand = evaluateClampedCubicBSpline(q, p.bsplineSamplesPerSeg);
        const chk0 = checkCurveSafety(costmap, zeroCand, 99);
        chosen = !chk0.hardCollision ? zeroCand : rawPts;
      }
    }
  }

  const geom = computeGeometryAndMetrics(costmap, chosen, p, { preserveTheta: false });
  const rawMaxK = finiteOr(raw.maxCurvature, 0);
  const curvatureReductionPct =
    rawMaxK > 1e-6 ? ((rawMaxK - geom.maxCurvature) / rawMaxK) * 100.0 : 0.0;

  return {
    ok: true,
    status: 'OK',
    ...geom,
    planTimeMs: inheritedMs + Math.max(0, nowMs() - t0),
    nodesExpanded: raw.nodesExpanded,
    backoffSteps,
    curvatureReductionPct
  };
}

// ---------------------------------------------------------------------------
// P3: 3D (x, y, theta) Ackermann Hybrid A* + Step-6 Cusp-Preserving Smoother
//     (faithful port of hybrid_astar_node.cpp)
// ---------------------------------------------------------------------------

function isPoseValidHybrid(costmap, x, y, theta, p) {
  const { gx, gy } = costmap.worldToGrid(x, y);
  if (gx < 0 || gy < 0 || gx >= costmap.cols || gy >= costmap.rows) {
    return { valid: false, cost: 100 };
  }
  const centerCost = costmap.getCost(x, y);
  if (costmap.isOccupied(x, y) || centerCost >= 99) {
    return { valid: false, cost: 100 };
  }
  if (p.hybridUse3PtFootprint && typeof costmap.checkFootprint3Pt === 'function') {
    const fp = costmap.checkFootprint3Pt(x, y, theta, p.wheelbase, p.bodyRadius);
    if (fp.collision || fp.maxCost >= 99) {
      return { valid: false, cost: 100 };
    }
    return { valid: true, cost: Math.max(centerCost, finiteOr(fp.maxCost, centerCost)) };
  }
  return { valid: true, cost: centerCost };
}

// 2D holonomic-with-obstacles Dijkstra distance field from (gxWorld, gyWorld)
function computeHeuristic2D(costmap, gxWorld, gyWorld) {
  const cols = costmap.cols;
  const rows = costmap.rows;
  const ds = cols >= 80 && rows >= 80 ? 2 : 1;
  const w = Math.max(1, Math.ceil(cols / ds));
  const h = Math.max(1, Math.ceil(rows / ds));
  const res = costmap.resolution * ds;
  const total = w * h;

  const dist = new Float32Array(total);
  dist.fill(Infinity);
  const blocked = new Uint8Array(total);
  const occ = costmap.occ;
  const cost = costmap.cost;

  // Optimistic blocking: coarse cell is blocked iff ALL underlying fine cells are impassable
  // This preserves narrow pockets/doorways and keeps the heuristic strictly admissible.
  for (let y = 0; y < h; y++) {
    for (let x = 0; x < w; x++) {
      let allBlocked = true;
      for (let dy = 0; dy < ds && allBlocked; dy++) {
        const ry = y * ds + dy;
        if (ry >= rows) continue;
        for (let dx = 0; dx < ds; dx++) {
          const rx = x * ds + dx;
          if (rx >= cols) continue;
          const idx = ry * cols + rx;
          if (!occ[idx] && cost[idx] < 99) {
            allBlocked = false;
            break;
          }
        }
      }
      if (allBlocked) blocked[y * w + x] = 1;
    }
  }

  const gix = Math.max(0, Math.min(w - 1, Math.floor(gxWorld / res)));
  const giy = Math.max(0, Math.min(h - 1, Math.floor(gyWorld / res)));
  const seedIdx = giy * w + gix;
  blocked[seedIdx] = 0;
  dist[seedIdx] = 0;

  const heap = new MinHeap(2048);
  heap.push(0, seedIdx);

  const stepStraight = res;
  const stepDiag = res * SQRT2;

  while (heap.size > 0) {
    const curIdx = heap.pop();
    const curD = heap.lastKey;
    if (curD > dist[curIdx] + 1e-5) continue;

    const cx = curIdx % w;
    const cy = (curIdx - cx) / w;

    for (let k = 0; k < 8; k++) {
      const nx = cx + DX8[k];
      const ny = cy + DY8[k];
      if (nx < 0 || ny < 0 || nx >= w || ny >= h) continue;
      const nIdx = ny * w + nx;
      if (blocked[nIdx]) continue;
      if (k >= 4 && blocked[cy * w + nx] && blocked[ny * w + cx]) continue;

      const nd = curD + (k < 4 ? stepStraight : stepDiag);
      if (nd < dist[nIdx]) {
        dist[nIdx] = nd;
        heap.push(nd, nIdx);
      }
    }
  }

  return {
    w,
    h,
    res,
    dist,
    query(wx, wy, goalX, goalY) {
      const euclid = Math.hypot(goalX - wx, goalY - wy);
      const ix = Math.floor(wx / res);
      const iy = Math.floor(wy / res);
      if (ix < 0 || iy < 0 || ix >= w || iy >= h) return euclid;
      const d = dist[iy * w + ix];
      if (!Number.isFinite(d)) return Infinity;
      return d > euclid ? d : euclid;
    }
  };
}

function runSingleLegHybridAStar(
  costmap,
  legStart,
  legGoal,
  p,
  deadlineMs,
  maxExpansionsBudget,
  edgeCollector
) {
  const sx = legStart.x;
  const sy = legStart.y;
  const syaw = wrapAngle(finiteOr(legStart.theta, 0));
  const gx = legGoal.x;
  const gy = legGoal.y;

  const h2d = computeHeuristic2D(costmap, gx, gy);
  const startH = h2d.query(sx, sy, gx, gy);
  if (!Number.isFinite(startH)) {
    return { ok: false, status: 'NO_PATH', points: [], nodesExpanded: 0 };
  }

  const delta = Math.min(p.maxSteerRad, Math.atan(p.wheelbase / Math.max(0.15, p.hybridPlanRadius)));
  const steers = [-delta, 0.0, delta];
  const tanSteers = [Math.tan(-delta), 0.0, Math.tan(delta)];
  const dirs = [1, -1];

  const stepLen = p.hybridStepLen;
  const searchSubSteps = 3;
  const dsSearch = stepLen / searchSubSteps;
  const goalTol = Math.max(0.24, Math.min(0.36, stepLen * 1.2));

  // State-space grid (coarser XY for fast 3D search, exact heading bins + travel direction)
  const stateRes = Math.max(costmap.resolution, Math.min(0.10, stepLen * 0.45));
  const stateCols = Math.max(1, Math.ceil(costmap.widthM / stateRes));
  const stateRows = Math.max(1, Math.ceil(costmap.heightM / stateRes));
  const bins = p.hybridHeadingBins;
  const totalStates = stateCols * stateRows * bins * 2;

  const bestG = new Float32Array(totalStates);
  bestG.fill(Infinity);

  const stateIndex = (x, y, yaw, dir) => {
    const ix = Math.floor(x / stateRes);
    const iy = Math.floor(y / stateRes);
    if (ix < 0 || iy < 0 || ix >= stateCols || iy >= stateRows) return -1;
    let ny = wrapAngle(yaw);
    if (ny < 0) ny += TWO_PI;
    const it = Math.floor((ny / TWO_PI) * bins) % bins;
    const idir = dir >= 0 ? 1 : 0;
    return (((iy * stateCols + ix) * bins) + it) * 2 + idir;
  };

  // Flat typed-array node storage for zero-GC search speed
  let nodeCap = 8192;
  let nodeCount = 0;
  let nodeX = new Float64Array(nodeCap);
  let nodeY = new Float64Array(nodeCap);
  let nodeYaw = new Float64Array(nodeCap);
  let nodeG = new Float64Array(nodeCap);
  let nodeDir = new Int8Array(nodeCap);
  let nodeSteer = new Int8Array(nodeCap);
  let nodeParent = new Int32Array(nodeCap);

  const pushNode = (x, y, yaw, g, dir, steerIdx, parentIdx) => {
    if (nodeCount >= nodeCap) {
      const nc = nodeCap * 2;
      const growF = (a) => { const b = new Float64Array(nc); b.set(a); return b; };
      const growI8 = (a) => { const b = new Int8Array(nc); b.set(a); return b; };
      const growI32 = (a) => { const b = new Int32Array(nc); b.set(a); return b; };
      nodeX = growF(nodeX);
      nodeY = growF(nodeY);
      nodeYaw = growF(nodeYaw);
      nodeG = growF(nodeG);
      nodeDir = growI8(nodeDir);
      nodeSteer = growI8(nodeSteer);
      nodeParent = growI32(nodeParent);
      nodeCap = nc;
    }
    const idx = nodeCount++;
    nodeX[idx] = x;
    nodeY[idx] = y;
    nodeYaw[idx] = yaw;
    nodeG[idx] = g;
    nodeDir[idx] = dir;
    nodeSteer[idx] = steerIdx;
    nodeParent[idx] = parentIdx;
    return idx;
  };

  const initDir = legStart.dir === -1 ? -1 : 1;
  const startNodeIdx = pushNode(sx, sy, syaw, 0.0, initDir, 1, -1);
  const startKey = stateIndex(sx, sy, syaw, initDir);
  if (startKey >= 0) bestG[startKey] = 0.0;

  const open = new MinHeap(4096);
  const HEURISTIC_WEIGHT = 1.18;
  open.push(HEURISTIC_WEIGHT * startH, startNodeIdx);

  let goalIdx = -1;
  let expansions = 0;
  let timedOut = false;

  while (open.size > 0) {
    if (expansions >= maxExpansionsBudget) {
      timedOut = true;
      break;
    }
    if ((expansions & 63) === 0 && nowMs() >= deadlineMs) {
      timedOut = true;
      break;
    }

    const curIdx = open.pop();
    const cx = nodeX[curIdx];
    const cy = nodeY[curIdx];
    const cyaw = nodeYaw[curIdx];
    const cg = nodeG[curIdx];
    const cdir = nodeDir[curIdx];
    const csteer = nodeSteer[curIdx];
    const cparent = nodeParent[curIdx];

    const distToGoal = Math.hypot(gx - cx, gy - cy);
    if (distToGoal <= goalTol) {
      goalIdx = curIdx;
      break;
    }

    const curKey = stateIndex(cx, cy, cyaw, cdir);
    if (curKey >= 0 && cg > bestG[curKey] + 1e-5) {
      continue;
    }
    expansions++;

    for (let dIdx = 0; dIdx < 2; dIdx++) {
      const dir = dirs[dIdx];
      for (let sIdx = 0; sIdx < 3; sIdx++) {
        const tanD = tanSteers[sIdx];
        let nx = cx;
        let ny = cy;
        let nyaw = cyaw;
        let valid = true;
        let arcMaxCost = 0;

        for (let st = 0; st < searchSubSteps; st++) {
          nx += dir * dsSearch * Math.cos(nyaw);
          ny += dir * dsSearch * Math.sin(nyaw);
          nyaw = wrapAngle(nyaw + dir * (dsSearch / p.wheelbase) * tanD);
          const chk = isPoseValidHybrid(costmap, nx, ny, nyaw, p);
          if (!chk.valid) {
            valid = false;
            break;
          }
          if (chk.cost > arcMaxCost) arcMaxCost = chk.cost;
        }

        if (!valid) continue;

        let stepCost = stepLen * (dir < 0 ? p.hybridReversePenalty : 1.0);
        if (cparent >= 0 && dir !== cdir) {
          stepCost += p.hybridSwitchPenalty;
        }
        if (sIdx !== 1) {
          stepCost += 0.08 * stepLen;
        }
        if (cparent >= 0 && sIdx !== csteer) {
          stepCost += 0.05 * Math.abs(sIdx - csteer);
        }
        const normCost = arcMaxCost / 100.0;
        stepCost += p.hybridCostWeight * (3.0 * normCost + 5.0 * normCost * normCost) * stepLen;

        const ng = cg + stepCost;
        const nKey = stateIndex(nx, ny, nyaw, dir);
        if (nKey < 0) continue;
        if (ng >= bestG[nKey] - 1e-5) continue;

        const nh = h2d.query(nx, ny, gx, gy);
        if (!Number.isFinite(nh)) continue;

        bestG[nKey] = ng;
        const nextIdx = pushNode(nx, ny, nyaw, ng, dir, sIdx, curIdx);
        open.push(ng + HEURISTIC_WEIGHT * nh, nextIdx);

        // Record sampled edge for Search Tree visualization (deterministic cap)
        if (edgeCollector) {
          edgeCollector.add(cx, cy, nx, ny, dir);
        }
      }
    }
  }

  if (goalIdx < 0) {
    return {
      ok: false,
      status: timedOut ? 'TIMEOUT' : 'NO_PATH',
      points: [],
      nodesExpanded: expansions
    };
  }

  // Reconstruct chain and densify into 6 sub-steps per primitive (matching hybrid_astar_node.cpp)
  const chain = [];
  for (let idx = goalIdx; idx >= 0; idx = nodeParent[idx]) {
    chain.push(idx);
  }
  chain.reverse();

  const densifySubSteps = 6;
  const dsDense = stepLen / densifySubSteps;
  const pts = [];

  if (chain.length === 1) {
    pts.push({ x: sx, y: sy, theta: syaw, dir: initDir });
  } else {
    for (let k = 1; k < chain.length; k++) {
      const fromIdx = chain[k - 1];
      const toIdx = chain[k];
      const dir = nodeDir[toIdx];
      const tanD = tanSteers[nodeSteer[toIdx]];

      let px = nodeX[fromIdx];
      let py = nodeY[fromIdx];
      let pyaw = nodeYaw[fromIdx];

      if (k === 1) {
        pts.push({ x: px, y: py, theta: pyaw, dir });
      }
      for (let st = 0; st < densifySubSteps; st++) {
        px += dir * dsDense * Math.cos(pyaw);
        py += dir * dsDense * Math.sin(pyaw);
        pyaw = wrapAngle(pyaw + dir * (dsDense / p.wheelbase) * tanD);
        pts.push({ x: px, y: py, theta: pyaw, dir });
      }
    }
  }

  // Try appending a clean short connector right onto exact (gx, gy) if collision-free & tangent-aligned
  if (pts.length > 0) {
    const last = pts[pts.length - 1];
    const remDist = Math.hypot(gx - last.x, gy - last.y);
    if (remDist > 0.02 && remDist <= goalTol + 0.05) {
      const segHeading = Math.atan2(gy - last.y, gx - last.x);
      const expectedHeading = last.dir >= 0 ? last.theta : wrapAngle(last.theta + Math.PI);
      if (Math.abs(angleDiff(segHeading, expectedHeading)) <= 0.28) {
        const steps = Math.max(2, Math.ceil(remDist / 0.04));
        const connector = [];
        let okConn = true;
        const targetYaw = last.dir >= 0 ? segHeading : wrapAngle(segHeading + Math.PI);
        for (let s = 1; s <= steps; s++) {
          const frac = s / steps;
          const cx = last.x + frac * (gx - last.x);
          const cy = last.y + frac * (gy - last.y);
          const cyaw = wrapAngle(last.theta + frac * angleDiff(targetYaw, last.theta));
          if (!isPoseValidHybrid(costmap, cx, cy, cyaw, p).valid) {
            okConn = false;
            break;
          }
          connector.push({ x: cx, y: cy, theta: cyaw, dir: last.dir });
        }
        if (okConn) {
          for (let i = 0; i < connector.length; i++) pts.push(connector[i]);
        }
      }
    }
  }

  return {
    ok: true,
    status: 'OK',
    points: pts,
    nodesExpanded: expansions
  };
}

// Exact Step-6 collision-checked intra-segment smoother (freezes start, goal, cusps, waypoints)
function smoothHybridPathStep6(costmap, pts, frozenIndices, p) {
  const n = pts.length;
  if (n < 5 || p.hybridSmoothIters <= 0) return;

  let segStart = 0;
  while (segStart < n) {
    const segDir = pts[segStart].dir;
    let segEnd = segStart;
    while (segEnd + 1 < n && pts[segEnd + 1].dir === segDir) {
      segEnd++;
    }

    if (segEnd > segStart + 3) {
      for (let iter = 0; iter < p.hybridSmoothIters; iter++) {
        for (let i = segStart + 1; i < segEnd; i++) {
          if (frozenIndices.has(i)) continue;
          const mx = 0.5 * (pts[i - 1].x + pts[i + 1].x);
          const my = 0.5 * (pts[i - 1].y + pts[i + 1].y);
          const nx = pts[i].x + 0.35 * (mx - pts[i].x);
          const ny = pts[i].y + 0.35 * (my - pts[i].y);
          const tx = pts[i + 1].x - pts[i - 1].x;
          const ty = pts[i + 1].y - pts[i - 1].y;
          if (tx * tx + ty * ty < 1e-12) continue;
          let nyaw = Math.atan2(ty, tx);
          if (segDir < 0) nyaw = wrapAngle(nyaw + Math.PI);

          const oldChk = isPoseValidHybrid(costmap, pts[i].x, pts[i].y, pts[i].theta, p);
          const newChk = isPoseValidHybrid(costmap, nx, ny, nyaw, p);
          // Only accept smoothed move if valid and does not pull point deeper into obstacle inflation
          if (newChk.valid && newChk.cost <= Math.max(oldChk.cost, 12)) {
            pts[i].x = nx;
            pts[i].y = ny;
            pts[i].theta = nyaw;
          }
        }
      }
    }

    segStart = segEnd + 1;
  }
}

function createEdgeCollector(maxEdges = 2500) {
  const edges = [];
  let stride = 1;
  let seen = 0;
  return {
    edges,
    add(x1, y1, x2, y2, dir) {
      seen++;
      if (seen % stride !== 0) return;
      if (edges.length >= maxEdges) {
        // Deterministic thinning: keep every 2nd edge and double stride
        let write = 0;
        for (let i = 0; i < edges.length; i += 2) {
          edges[write++] = edges[i];
        }
        edges.length = write;
        stride *= 2;
      }
      edges.push({ x1, y1, x2, y2, dir });
    }
  };
}

export function planHybridAStar(costmap, start, goal, waypoints = [], params = {}) {
  const t0 = nowMs();
  const p = sanitizeParams(params);
  const wps = Array.isArray(waypoints) ? waypoints : [];

  if (!costmap || !start || !goal) {
    return makeFailure('NO_PATH', t0, { exploredEdges: [] });
  }

  const startTheta = finiteOr(start.theta, Math.atan2(goal.y - start.y, goal.x - start.x));
  const goalTheta = finiteOr(goal.theta, startTheta);

  if (!isPoseValidHybrid(costmap, start.x, start.y, startTheta, p).valid) {
    return makeFailure('START_BLOCKED', t0, { exploredEdges: [] });
  }
  // Check goal center (and 3-pt footprint when goal.theta is explicitly provided)
  if (isPointBlocked2D(costmap, goal.x, goal.y)) {
    return makeFailure('GOAL_BLOCKED', t0, { exploredEdges: [] });
  }
  if (
    typeof goal.theta === 'number' &&
    Number.isFinite(goal.theta) &&
    !isPoseValidHybrid(costmap, goal.x, goal.y, goalTheta, p).valid
  ) {
    // Allow goal if at least one orientation at (goal.x, goal.y) fits; only GOAL_BLOCKED if center or all orientations collide
    let anyValidYaw = false;
    for (let k = 0; k < 8; k++) {
      if (isPoseValidHybrid(costmap, goal.x, goal.y, (k * Math.PI) / 4, p).valid) {
        anyValidYaw = true;
        break;
      }
    }
    if (!anyValidYaw) {
      return makeFailure('GOAL_BLOCKED', t0, { exploredEdges: [] });
    }
  }
  for (let i = 0; i < wps.length; i++) {
    if (isPointBlocked2D(costmap, wps[i].x, wps[i].y)) {
      return makeFailure('NO_PATH', t0, { exploredEdges: [] });
    }
  }

  // Degenerate start == goal with no waypoints
  if (wps.length === 0 && Math.hypot(goal.x - start.x, goal.y - start.y) < 0.05) {
    const geom = computeGeometryAndMetrics(
      costmap,
      [
        { x: start.x, y: start.y, theta: startTheta, dir: 1 },
        { x: goal.x, y: goal.y, theta: goalTheta, dir: 1 }
      ],
      p,
      { preserveTheta: true, use3PtClearance: p.hybridUse3PtFootprint }
    );
    return {
      ok: true,
      status: 'OK',
      ...geom,
      planTimeMs: Math.max(0, nowMs() - t0),
      nodesExpanded: 0,
      exploredEdges: []
    };
  }

  const targets = [
    { x: start.x, y: start.y, theta: startTheta, dir: 1 },
    ...wps.map((w) => ({ x: w.x, y: w.y })),
    { x: goal.x, y: goal.y, theta: goalTheta }
  ];

  const deadlineMs = t0 + p.hybridTimeBudgetMs;
  const edgeCollector = createEdgeCollector(2500);
  const combined = [];
  const frozenIndices = new Set([0]);
  let totalExpanded = 0;
  let curStart = targets[0];

  for (let leg = 0; leg < targets.length - 1; leg++) {
    const remainingBudget = Math.max(500, p.hybridMaxIterations - totalExpanded);
    const legRes = runSingleLegHybridAStar(
      costmap,
      curStart,
      targets[leg + 1],
      p,
      deadlineMs,
      remainingBudget,
      edgeCollector
    );
    totalExpanded += legRes.nodesExpanded;

    if (!legRes.ok) {
      return makeFailure(legRes.status, t0, {
        nodesExpanded: totalExpanded,
        exploredEdges: edgeCollector.edges
      });
    }

    const startIdx = leg === 0 ? 0 : 1;
    for (let i = startIdx; i < legRes.points.length; i++) {
      combined.push(legRes.points[i]);
    }
    const lastIdx = combined.length - 1;
    frozenIndices.add(lastIdx);

    const endPt = combined[lastIdx];
    curStart = { x: endPt.x, y: endPt.y, theta: endPt.theta, dir: endPt.dir };
  }

  // Freeze cusp anchors as well
  for (let i = 1; i < combined.length; i++) {
    if (combined[i].dir !== combined[i - 1].dir) {
      frozenIndices.add(i - 1);
      frozenIndices.add(i);
    }
  }

  // Step-6 collision-checked cusp-preserving smoother
  smoothHybridPathStep6(costmap, combined, frozenIndices, p);

  const geom = computeGeometryAndMetrics(costmap, combined, p, {
    preserveTheta: true,
    use3PtClearance: p.hybridUse3PtFootprint
  });

  return {
    ok: true,
    status: 'OK',
    ...geom,
    planTimeMs: Math.max(0, nowMs() - t0),
    nodesExpanded: totalExpanded,
    exploredEdges: edgeCollector.edges
  };
}

// ---------------------------------------------------------------------------
// Convenience wrapper sharing P1 raw path with P2
// ---------------------------------------------------------------------------

export function planAll(costmap, start, goal, waypoints = [], params = {}) {
  const p1 = planGridAStar(costmap, start, goal, waypoints, params);
  const p2 = planBSpline(costmap, start, goal, waypoints, { ...params, rawPath: p1 });
  const p3 = planHybridAStar(costmap, start, goal, waypoints, params);
  return { p1, p2, p3 };
}
