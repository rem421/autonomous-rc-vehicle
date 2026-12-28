import assert from 'node:assert/strict';
import {
  DEFAULT_WORLD,
  PRESETS,
  PRESET_IDS,
  getPreset,
  CostmapGrid,
  wrapAngle,
} from '../js/map-costmap.js';
import {
  DEFAULT_PLANNER_PARAMS,
  planGridAStar,
  planBSpline,
  planHybridAStar,
  planAll,
} from '../js/planners.js';
import {
  DEFAULT_SIM_PARAMS,
  simulatePurePursuit,
} from '../js/simulator.js';

let passed = 0;
let failed = 0;
const failures = [];

function test(name, fn) {
  const t0 = performance.now();
  try {
    fn();
    const dt = (performance.now() - t0).toFixed(1);
    console.log(`  PASS  ${name} (${dt} ms)`);
    passed++;
  } catch (err) {
    const dt = (performance.now() - t0).toFixed(1);
    console.error(`  FAIL  ${name} (${dt} ms)\n        ${err.message}`);
    failed++;
    failures.push({ name, error: err.message });
  }
}

function assertFinitePlan(plan, label) {
  assert.ok(plan && typeof plan === 'object', `${label}: plan missing`);
  assert.ok(Number.isFinite(plan.planTimeMs), `${label}: planTimeMs not finite`);
  assert.ok(Number.isFinite(plan.pathLength), `${label}: pathLength not finite`);
  assert.ok(Number.isFinite(plan.maxCurvature), `${label}: maxCurvature not finite`);
  assert.ok(Number.isFinite(plan.minClearanceM), `${label}: minClearanceM not finite`);
  assert.ok(Array.isArray(plan.points), `${label}: points not array`);
  for (let i = 0; i < plan.points.length; i++) {
    const p = plan.points[i];
    for (const k of ['x', 'y', 'theta', 'dir', 'kappa']) {
      assert.ok(Number.isFinite(p[k]), `${label}: point[${i}].${k} = ${p[k]} not finite`);
    }
    assert.ok(p.dir === 1 || p.dir === -1, `${label}: point[${i}].dir = ${p.dir} invalid`);
  }
}

function assertFiniteSim(sim, label) {
  assert.ok(sim && typeof sim === 'object', `${label}: sim missing`);
  for (const k of ['simTimeS', 'distM', 'rmsCteM', 'maxCteM', 'meanSteerRate', 'servoJerks', 'minClearanceM']) {
    assert.ok(Number.isFinite(sim[k]), `${label}: sim.${k} = ${sim[k]} not finite`);
  }
  assert.ok(Array.isArray(sim.frames) && sim.frames.length > 0, `${label}: empty frames`);
  for (let i = 0; i < sim.frames.length; i++) {
    const f = sim.frames[i];
    for (const k of ['t', 'x', 'y', 'theta', 'v', 'delta', 'dir', 'minLidarM', 'cteM', 'steerRate']) {
      assert.ok(Number.isFinite(f[k]), `${label}: frame[${i}].${k} = ${f[k]} not finite`);
    }
  }
}

function dist2D(a, b) {
  return Math.hypot(a.x - b.x, a.y - b.y);
}

console.log('\n=== 1. CostmapGrid Unit Tests ===');

test('CostmapGrid dimensions, worldToGrid/gridToWorld round-trip & perimeter walls', () => {
  const cm = new CostmapGrid(DEFAULT_WORLD.widthM, DEFAULT_WORLD.heightM, DEFAULT_WORLD.resolution);
  assert.equal(cm.cols, 240);
  assert.equal(cm.rows, 160);
  cm.rebuild([], 0.38, 0.16);
  assert.equal(cm.isOccupied(0.01, 4.0), true, 'left border should be occupied');
  assert.equal(cm.isOccupied(11.99, 4.0), true, 'right border should be occupied');
  assert.equal(cm.isOccupied(6.0, 0.01), true, 'bottom border should be occupied');
  assert.equal(cm.isOccupied(6.0, 7.99), true, 'top border should be occupied');
  assert.equal(cm.isOccupied(6.0, 4.0), false, 'center should be free');
  const g = cm.worldToGrid(3.12, 5.47);
  const w = cm.gridToWorld(g.gx, g.gy);
  assert.ok(Math.abs(w.x - 3.12) <= cm.resolution, 'worldToGrid x round-trip within 1 cell');
  assert.ok(Math.abs(w.y - 5.47) <= cm.resolution, 'worldToGrid y round-trip within 1 cell');
  assert.equal(cm.inBounds(0, 0), true);
  assert.equal(cm.inBounds(-1, 0), false);
  assert.equal(cm.inBounds(cm.cols, 0), false);
});

test('CostmapGrid EDT distances and inflation cost monotonicity', () => {
  const cm = new CostmapGrid();
  const obs = [{ id: 'c1', type: 'circle', x: 6.0, y: 4.0, r: 0.5 }];
  cm.rebuild(obs, 0.50, 0.16);
  assert.equal(cm.isOccupied(6.0, 4.0), true);
  assert.equal(cm.getCost(6.0, 4.0), 100);
  assert.equal(cm.getDist(6.0, 4.0), 0);

  // Sample radially outward from circle boundary (x = 6.50 -> 7.50)
  let prevCost = 100;
  let prevDist = 0;
  for (let dx = 0.05; dx <= 0.80; dx += 0.05) {
    const x = 6.5 + dx;
    const d = cm.getDist(x, 4.0);
    const c = cm.getCost(x, 4.0);
    assert.ok(d >= prevDist - 0.051, `EDT not monotonic at dx=${dx}: ${d} < ${prevDist}`);
    assert.ok(c <= prevCost, `Inflation cost not monotonically non-increasing at dx=${dx}: ${c} > ${prevCost}`);
    prevDist = d;
    prevCost = c;
  }
  // Inside inscribed radius (dx = 0.10 < 0.16) => cost 99
  assert.equal(cm.getCost(6.60, 4.0), 99, 'within inscribedRadius should be cost 99');
  // Beyond inflation radius (dx = 0.70 > 0.50) => cost 0
  assert.equal(cm.getCost(7.20, 4.0), 0, 'beyond inflationRadius should be cost 0');
  // Accurate Euclidean distance at dx = 1.00 from boundary (x = 7.50)
  const d1 = cm.getDist(7.50, 4.0);
  assert.ok(Math.abs(d1 - 1.0) <= 0.08, `Expected ~1.0 m EDT, got ${d1}`);
});

test('CostmapGrid checkFootprint3Pt distinguishes chassis orientation near wall', () => {
  const cm = new CostmapGrid();
  // Vertical wall centered at x = 6.0, width 0.2 -> left face at x = 5.90
  cm.rebuild([{ id: 'w1', type: 'rect', x: 6.0, y: 4.0, w: 0.2, h: 4.0, angle: 0 }], 0.38, 0.16);
  // Rear axle at x = 5.60:
  // Facing +x (theta = 0): front circle center at 5.60 + 0.27 = 5.87 -> dist to wall 0.03 < bodyRadius 0.14 => COLLISION
  const facingWall = cm.checkFootprint3Pt(5.60, 4.0, 0, 0.26, 0.14);
  assert.equal(facingWall.collision, true, 'facing wall at 0.30 m from rear axle must collide');
  // Facing -x (theta = Math.PI): rear bumper at 5.60 + 0.03 = 5.63 -> dist 0.27 > 0.14 => CLEAR
  const facingAway = cm.checkFootprint3Pt(5.60, 4.0, Math.PI, 0.26, 0.14);
  assert.equal(facingAway.collision, false, 'facing away from wall at 0.30 m should clear');
  assert.ok(facingAway.minClearanceM > 0.15, `expected >0.15 m clearance, got ${facingAway.minClearanceM}`);
});

test('CostmapGrid raycastLidar detects obstacles and walls accurately', () => {
  const cm = new CostmapGrid();
  // Wall at x = 7.0, width 0.2 -> face at x = 6.90
  cm.rebuild([{ id: 'w1', type: 'rect', x: 7.0, y: 4.0, w: 0.2, h: 4.0, angle: 0 }], 0.38, 0.16);
  const rays = cm.raycastLidar(5.0, 4.0, 0, 120, 6.0);
  assert.equal(rays.length, 120);
  // Ray closest to local angle 0 (straight ahead along +x) should hit ~1.90 m
  const fwdRay = rays.reduce((best, r) => Math.abs(wrapAngle(r.angle)) < Math.abs(wrapAngle(best.angle)) ? r : best, rays[0]);
  assert.ok(Math.abs(fwdRay.dist - 1.90) < 0.12, `expected forward ray ~1.90 m, got ${fwdRay.dist}`);
  for (const r of rays) {
    assert.ok(Number.isFinite(r.dist) && r.dist > 0 && r.dist <= 6.05);
    assert.ok(Number.isFinite(r.hitX) && Number.isFinite(r.hitY));
  }
});

console.log('\n=== 2. All 6 Presets: Planning (P1/P2/P3) + Pure Pursuit Simulation ===');

const timingSummary = [];

for (const presetId of PRESET_IDS) {
  test(`Preset '${presetId}': P1, P2, P3 planning & simulation`, () => {
    const preset = getPreset(presetId);
    const cm = new CostmapGrid();
    cm.rebuild(preset.obstacles, 0.38, 0.16);

    const { p1, p2, p3 } = planAll(cm, preset.start, preset.goal, preset.waypoints, DEFAULT_PLANNER_PARAMS);
    assertFinitePlan(p1, `${presetId}/p1`);
    assertFinitePlan(p2, `${presetId}/p2`);
    assertFinitePlan(p3, `${presetId}/p3`);

    // Performance budget (< 350 ms each on Node)
    assert.ok(p1.planTimeMs < 350, `${presetId}/p1 slow: ${p1.planTimeMs.toFixed(1)} ms`);
    assert.ok(p2.planTimeMs < 350, `${presetId}/p2 slow: ${p2.planTimeMs.toFixed(1)} ms`);
    assert.ok(p3.planTimeMs < 350, `${presetId}/p3 slow: ${p3.planTimeMs.toFixed(1)} ms`);

    const sim1 = simulatePurePursuit(cm, p1, preset.start, DEFAULT_SIM_PARAMS, 'nav2');
    const sim2 = simulatePurePursuit(cm, p2, preset.start, DEFAULT_SIM_PARAMS, 'bspline');
    const sim3 = simulatePurePursuit(cm, p3, preset.start, DEFAULT_SIM_PARAMS, 'hybrid');

    assertFiniteSim(sim1, `${presetId}/sim1`);
    assertFiniteSim(sim2, `${presetId}/sim2`);
    assertFiniteSim(sim3, `${presetId}/sim3`);

    timingSummary.push({
      presetId,
      p1Ms: p1.planTimeMs.toFixed(1),
      p2Ms: p2.planTimeMs.toFixed(1),
      p3Ms: p3.planTimeMs.toFixed(1),
      p1Status: `${p1.status}/${sim1.status}`,
      p2Status: `${p2.status}/${sim2.status}`,
      p3Status: `${p3.status}/${sim3.status}`,
      cusps: p3.cusps.length,
      kRed: p2.curvatureReductionPct != null ? `${p2.curvatureReductionPct.toFixed(1)}%` : 'n/a',
    });

    if (presetId === 'trap') {
      // Trap must showcase Hybrid A* reversing out while forward-only stacks cannot complete
      assert.equal(p3.status, 'OK', `trap P3 status=${p3.status}`);
      assert.equal(p3.ok, true);
      assert.ok(p3.cusps.length >= 1, `trap P3 expected >=1 cusp, got ${p3.cusps.length}`);
      assert.ok(p3.points.some(pt => pt.dir === -1), 'trap P3 path must include reverse segment');
      // Verify 3-pt collision-free path for P3
      for (let i = 0; i < p3.points.length; i++) {
        const pt = p3.points[i];
        const fp = cm.checkFootprint3Pt(pt.x, pt.y, pt.theta, DEFAULT_PLANNER_PARAMS.wheelbase, DEFAULT_PLANNER_PARAMS.bodyRadius);
        assert.equal(fp.collision, false, `trap P3 point[${i}] collides at (${pt.x.toFixed(2)}, ${pt.y.toFixed(2)})`);
      }
      assert.equal(sim3.status, 'OK', `trap P3 sim failed: ${sim3.status}`);
      assert.ok(sim3.frames.some(f => f.dir === -1), 'trap P3 sim must execute reverse frames');
      assert.ok(sim3.frames.some(f => f.dir === 0), 'trap P3 sim must execute cusp pause frames');
      // Forward-only stacks must fail/E-Stop/timeout in the cul-de-sac
      assert.notEqual(sim1.status, 'OK', `trap P1 forward-only unexpectedly succeeded`);
      assert.notEqual(sim2.status, 'OK', `trap P2 forward-only unexpectedly succeeded`);
    } else {
      // All non-trap presets must succeed cleanly across P1, P2, P3
      assert.equal(p1.status, 'OK', `${presetId} P1 status=${p1.status}`);
      assert.equal(p2.status, 'OK', `${presetId} P2 status=${p2.status}`);
      assert.equal(p3.status, 'OK', `${presetId} P3 status=${p3.status}`);

      // Verify paths start near start and end near goal
      for (const [tag, pl] of [['P1', p1], ['P2', p2], ['P3', p3]]) {
        assert.ok(pl.points.length >= 2, `${presetId}/${tag} too few points`);
        assert.ok(dist2D(pl.points[0], preset.start) < 0.25, `${presetId}/${tag} start mismatch`);
        assert.ok(dist2D(pl.points[pl.points.length - 1], preset.goal) < 0.45, `${presetId}/${tag} goal mismatch`);
      }

      // Verify collision-free points
      for (const pt of p1.points) assert.equal(cm.isOccupied(pt.x, pt.y), false, `${presetId}/P1 occupied`);
      for (const pt of p2.points) assert.equal(cm.isOccupied(pt.x, pt.y), false, `${presetId}/P2 occupied`);
      for (let i = 0; i < p3.points.length; i++) {
        const pt = p3.points[i];
        const fp = cm.checkFootprint3Pt(pt.x, pt.y, pt.theta, DEFAULT_PLANNER_PARAMS.wheelbase, DEFAULT_PLANNER_PARAMS.bodyRadius);
        assert.equal(fp.collision, false, `${presetId}/P3 point[${i}] 3pt collision`);
      }

      // B-Spline must reduce or equal peak curvature vs jagged Grid A* on non-trivial curved maps
      if (presetId !== 'blank') {
        assert.ok(
          p2.maxCurvature < p1.maxCurvature,
          `${presetId}: expected P2 maxCurvature (${p2.maxCurvature.toFixed(2)}) < P1 (${p1.maxCurvature.toFixed(2)})`
        );
      }

      // All simulations must complete OK without collision
      assert.equal(sim1.status, 'OK', `${presetId} sim1 status=${sim1.status}`);
      assert.equal(sim2.status, 'OK', `${presetId} sim2 status=${sim2.status}`);
      assert.equal(sim3.status, 'OK', `${presetId} sim3 status=${sim3.status}`);
    }
  });
}

console.log('\n=== 3. Multi-Waypoint Chaining Tests ===');

test('Multi-waypoint chaining (3 waypoints) on open & obstacle arenas across P1, P2, P3', () => {
  const cm = new CostmapGrid();
  cm.rebuild([], 0.38, 0.16);
  const start = { x: 1.5, y: 1.5, theta: 0 };
  const goal = { x: 10.5, y: 6.5, theta: 0 };
  const wps = [
    { x: 4.5, y: 2.0 },
    { x: 6.0, y: 5.8 },
    { x: 8.8, y: 4.2 },
  ];
  const { p1, p2, p3 } = planAll(cm, start, goal, wps, DEFAULT_PLANNER_PARAMS);
  for (const [tag, pl, mode] of [['P1', p1, 'nav2'], ['P2', p2, 'bspline'], ['P3', p3, 'hybrid']]) {
    assertFinitePlan(pl, `multi-wp/${tag}`);
    assert.equal(pl.status, 'OK', `multi-wp/${tag} status=${pl.status}`);
    for (let wi = 0; wi < wps.length; wi++) {
      const minD = Math.min(...pl.points.map(pt => dist2D(pt, wps[wi])));
      assert.ok(minD < 0.70, `multi-wp/${tag} missed WP${wi + 1}: minDist=${minD.toFixed(2)} m`);
    }
    const sim = simulatePurePursuit(cm, pl, start, DEFAULT_SIM_PARAMS, mode);
    assertFiniteSim(sim, `multi-wp/${tag}/sim`);
    assert.equal(sim.status, 'OK', `multi-wp/${tag} sim status=${sim.status}`);
  }
});

console.log('\n=== 4. Parameter Sweep Tests ===');

test('Sweep bsplineLambda & bsplineSafetyBackoff produces measurable smoothing changes', () => {
  const preset = getPreset('corners90');
  const cm = new CostmapGrid();
  cm.rebuild(preset.obstacles, 0.38, 0.16);
  const raw = planGridAStar(cm, preset.start, preset.goal, preset.waypoints, DEFAULT_PLANNER_PARAMS);

  const pZero = planBSpline(cm, preset.start, preset.goal, preset.waypoints, { ...DEFAULT_PLANNER_PARAMS, rawPath: raw, bsplineLambda: 0.0 });
  const pMid = planBSpline(cm, preset.start, preset.goal, preset.waypoints, { ...DEFAULT_PLANNER_PARAMS, rawPath: raw, bsplineLambda: 18.0 });
  const pHigh = planBSpline(cm, preset.start, preset.goal, preset.waypoints, { ...DEFAULT_PLANNER_PARAMS, rawPath: raw, bsplineLambda: 80.0 });

  for (const [lbl, pl] of [['zero', pZero], ['mid', pMid], ['high', pHigh]]) {
    assertFinitePlan(pl, `bspline-lambda-${lbl}`);
    assert.equal(pl.status, 'OK');
  }
  assert.ok(pMid.maxCurvature < pZero.maxCurvature, `expected lambda=18 κ (${pMid.maxCurvature.toFixed(2)}) < lambda=0 κ (${pZero.maxCurvature.toFixed(2)})`);
  assert.ok(pMid.pathLength < pZero.pathLength, `expected lambda=18 length (${pMid.pathLength.toFixed(2)}) < lambda=0 (${pZero.pathLength.toFixed(2)})`);
  assert.ok(pHigh.backoffSteps >= 1, `expected high lambda=80 to trigger safety backoff, got ${pHigh.backoffSteps}`);

  // Verify safety backoff toggle protects clearance vs backoff disabled
  const pNoBackoff = planBSpline(cm, preset.start, preset.goal, preset.waypoints, { ...DEFAULT_PLANNER_PARAMS, rawPath: raw, bsplineLambda: 100.0, bsplineSafetyBackoff: false });
  const pBackoff = planBSpline(cm, preset.start, preset.goal, preset.waypoints, { ...DEFAULT_PLANNER_PARAMS, rawPath: raw, bsplineLambda: 100.0, bsplineSafetyBackoff: true });
  assertFinitePlan(pNoBackoff, 'bspline-nobackoff');
  assertFinitePlan(pBackoff, 'bspline-backoff');
  assert.ok(pBackoff.minClearanceM >= pNoBackoff.minClearanceM - 0.01, 'backoff should maintain or improve clearance');
});

test('Sweep Hybrid A* parameters (R_plan, smoothIters, reversePenalty, headingBins, 3Pt)', () => {
  const preset = getPreset('chicane');
  const cm = new CostmapGrid();
  cm.rebuild(preset.obstacles, 0.38, 0.16);

  for (const r of [0.55, 0.71, 0.95]) {
    const p = planHybridAStar(cm, preset.start, preset.goal, preset.waypoints, { ...DEFAULT_PLANNER_PARAMS, hybridPlanRadius: r });
    assertFinitePlan(p, `hybrid-R-${r}`);
    assert.equal(p.status, 'OK', `hybrid R=${r} failed: ${p.status}`);
  }

  const pS0 = planHybridAStar(cm, preset.start, preset.goal, preset.waypoints, { ...DEFAULT_PLANNER_PARAMS, hybridSmoothIters: 0 });
  const pS6 = planHybridAStar(cm, preset.start, preset.goal, preset.waypoints, { ...DEFAULT_PLANNER_PARAMS, hybridSmoothIters: 6 });
  assertFinitePlan(pS0, 'hybrid-smooth-0');
  assertFinitePlan(pS6, 'hybrid-smooth-6');
  assert.equal(pS0.status, 'OK');
  assert.equal(pS6.status, 'OK');
  assert.ok(pS6.pathLength <= pS0.pathLength + 0.15, 'smoothing should not wildly lengthen path');

  for (const bins of [12, 24, 36]) {
    const p = planHybridAStar(cm, preset.start, preset.goal, preset.waypoints, { ...DEFAULT_PLANNER_PARAMS, hybridHeadingBins: bins });
    assertFinitePlan(p, `hybrid-bins-${bins}`);
    assert.equal(p.status, 'OK', `hybrid bins=${bins} failed: ${p.status}`);
  }

  for (const revPen of [1.5, 2.2, 4.0]) {
    const trap = getPreset('trap');
    const cmT = new CostmapGrid();
    cmT.rebuild(trap.obstacles, 0.38, 0.16);
    const p = planHybridAStar(cmT, trap.start, trap.goal, trap.waypoints, { ...DEFAULT_PLANNER_PARAMS, hybridReversePenalty: revPen });
    assertFinitePlan(p, `hybrid-revPen-${revPen}`);
    assert.equal(p.status, 'OK', `trap hybrid revPen=${revPen} failed: ${p.status}`);
  }

  const pNo3Pt = planHybridAStar(cm, preset.start, preset.goal, preset.waypoints, { ...DEFAULT_PLANNER_PARAMS, hybridUse3PtFootprint: false });
  assertFinitePlan(pNo3Pt, 'hybrid-no3pt');
  assert.equal(pNo3Pt.status, 'OK');
});

test('Sweep inflationRadius, ayMax, and estopDistM produce measurable simulation effects', () => {
  const preset = getPreset('corners90');
  for (const inf of [0.25, 0.38, 0.50]) {
    const cm = new CostmapGrid();
    cm.rebuild(preset.obstacles, inf, 0.16);
    const res = planAll(cm, preset.start, preset.goal, preset.waypoints, DEFAULT_PLANNER_PARAMS);
    assert.equal(res.p1.status, 'OK', `inf=${inf} p1 failed`);
    assert.equal(res.p2.status, 'OK', `inf=${inf} p2 failed`);
    assert.equal(res.p3.status, 'OK', `inf=${inf} p3 failed`);
  }

  const cm = new CostmapGrid();
  cm.rebuild(preset.obstacles, 0.38, 0.16);
  const p2 = planBSpline(cm, preset.start, preset.goal, preset.waypoints, DEFAULT_PLANNER_PARAMS);
  const simSlowAy = simulatePurePursuit(cm, p2, preset.start, { ...DEFAULT_SIM_PARAMS, ayMax: 0.20 }, 'bspline');
  const simFastAy = simulatePurePursuit(cm, p2, preset.start, { ...DEFAULT_SIM_PARAMS, ayMax: 0.90 }, 'bspline');
  assert.equal(simSlowAy.status, 'OK');
  assert.equal(simFastAy.status, 'OK');
  assert.ok(simFastAy.simTimeS < simSlowAy.simTimeS, `expected higher ayMax faster: ${simFastAy.simTimeS} vs ${simSlowAy.simTimeS}`);

  // Sweep estopDistM on trap forward-only P2: larger estopDistM stops further from wall
  const trap = getPreset('trap');
  const cmT = new CostmapGrid();
  cmT.rebuild(trap.obstacles, 0.38, 0.16);
  const p2Trap = planBSpline(cmT, trap.start, trap.goal, trap.waypoints, DEFAULT_PLANNER_PARAMS);
  const simNear = simulatePurePursuit(cmT, p2Trap, trap.start, { ...DEFAULT_SIM_PARAMS, estopDistM: 0.22 }, 'bspline');
  const simFar = simulatePurePursuit(cmT, p2Trap, trap.start, { ...DEFAULT_SIM_PARAMS, estopDistM: 0.45 }, 'bspline');
  assert.equal(simNear.status, 'ESTOP');
  assert.equal(simFar.status, 'ESTOP');
  assert.ok(simFar.simTimeS <= simNear.simTimeS + 0.1, 'larger estopDistM should trigger at least as early');
});

console.log('\n=== 5. Edge Cases & Fault Resilience Tests ===');

test('Edge case: START_BLOCKED handled cleanly across P1, P2, P3', () => {
  const cm = new CostmapGrid();
  cm.rebuild([{ id: 'block', type: 'rect', x: 3.0, y: 4.0, w: 1.0, h: 1.0, angle: 0 }], 0.38, 0.16);
  const start = { x: 3.0, y: 4.0, theta: 0 };
  const goal = { x: 9.0, y: 4.0, theta: 0 };
  const { p1, p2, p3 } = planAll(cm, start, goal, [], DEFAULT_PLANNER_PARAMS);
  assert.equal(p1.status, 'START_BLOCKED');
  assert.equal(p2.status, 'START_BLOCKED');
  assert.equal(p3.status, 'START_BLOCKED');
  assert.equal(p1.ok, false);
  assert.equal(p2.ok, false);
  assert.equal(p3.ok, false);
});

test('Edge case: GOAL_BLOCKED handled cleanly across P1, P2, P3', () => {
  const cm = new CostmapGrid();
  cm.rebuild([{ id: 'block', type: 'rect', x: 9.0, y: 4.0, w: 1.0, h: 1.0, angle: 0 }], 0.38, 0.16);
  const start = { x: 3.0, y: 4.0, theta: 0 };
  const goal = { x: 9.0, y: 4.0, theta: 0 };
  const { p1, p2, p3 } = planAll(cm, start, goal, [], DEFAULT_PLANNER_PARAMS);
  assert.equal(p1.status, 'GOAL_BLOCKED');
  assert.equal(p2.status, 'GOAL_BLOCKED');
  assert.equal(p3.status, 'GOAL_BLOCKED');
});

test('Edge case: completely walled-off goal returns NO_PATH/TIMEOUT quickly without hanging', () => {
  const cm = new CostmapGrid();
  // Full vertical divider wall splitting world in two
  cm.rebuild([{ id: 'divider', type: 'rect', x: 6.0, y: 4.0, w: 0.3, h: 8.0, angle: 0 }], 0.38, 0.16);
  const start = { x: 2.0, y: 4.0, theta: 0 };
  const goal = { x: 10.0, y: 4.0, theta: 0 };
  const t0 = performance.now();
  const { p1, p2, p3 } = planAll(cm, start, goal, [], DEFAULT_PLANNER_PARAMS);
  const elapsed = performance.now() - t0;
  assert.ok(['NO_PATH', 'TIMEOUT'].includes(p1.status), `expected NO_PATH/TIMEOUT for P1, got ${p1.status}`);
  assert.ok(['NO_PATH', 'TIMEOUT'].includes(p2.status), `expected NO_PATH/TIMEOUT for P2, got ${p2.status}`);
  assert.ok(['NO_PATH', 'TIMEOUT'].includes(p3.status), `expected NO_PATH/TIMEOUT for P3, got ${p3.status}`);
  assert.ok(elapsed < 350, `walled-off search took too long: ${elapsed.toFixed(1)} ms`);
});

test('Edge case: start == goal returns OK cleanly with zero NaNs', () => {
  const cm = new CostmapGrid();
  cm.rebuild([], 0.38, 0.16);
  const pose = { x: 6.0, y: 4.0, theta: 0.5 };
  const { p1, p2, p3 } = planAll(cm, pose, { ...pose }, [], DEFAULT_PLANNER_PARAMS);
  for (const [tag, pl, mode] of [['P1', p1, 'nav2'], ['P2', p2, 'bspline'], ['P3', p3, 'hybrid']]) {
    assertFinitePlan(pl, `same-pose/${tag}`);
    assert.equal(pl.status, 'OK', `same-pose/${tag} status=${pl.status}`);
    const sim = simulatePurePursuit(cm, pl, pose, DEFAULT_SIM_PARAMS, mode);
    assertFiniteSim(sim, `same-pose/${tag}/sim`);
    assert.equal(sim.status, 'OK', `same-pose/${tag}/sim status=${sim.status}`);
  }
});

test('Edge case: reactive LiDAR E-Stop triggers when sudden obstacle blocks forward path', () => {
  // Plan on open map, then inject a surprise wall directly across the path before simulating!
  const cmOpen = new CostmapGrid();
  cmOpen.rebuild([], 0.38, 0.16);
  const start = { x: 2.0, y: 4.0, theta: 0 };
  const goal = { x: 9.0, y: 4.0, theta: 0 };
  const plan = planBSpline(cmOpen, start, goal, [], DEFAULT_PLANNER_PARAMS);
  assert.equal(plan.status, 'OK');

  const cmBlocked = new CostmapGrid();
  cmBlocked.rebuild([{ id: 'surprise', type: 'rect', x: 4.5, y: 4.0, w: 0.25, h: 3.0, angle: 0 }], 0.38, 0.16);
  const sim = simulatePurePursuit(cmBlocked, plan, start, DEFAULT_SIM_PARAMS, 'bspline');
  assertFiniteSim(sim, 'surprise-estop');
  assert.equal(sim.status, 'ESTOP', `expected ESTOP on surprise obstacle, got ${sim.status}`);
  assert.ok(sim.frames.some(f => f.estop), 'expected at least one estop frame');
  // Stopped before colliding into wall
  const last = sim.frames[sim.frames.length - 1];
  assert.ok(last.x < 4.35, `vehicle penetrated surprise wall: x=${last.x.toFixed(2)}`);
});

console.log('\n=== Preset Summary Table ===');
console.table(timingSummary);
console.log(`\nTotal: ${passed} passed, ${failed} failed.`);

if (failed > 0) {
  console.error('\nFailures:', failures);
  process.exit(1);
}
