// Copyright 2026 Remigiusz Lesny
// Kinematic Ackermann bicycle simulator with Regulated Pure Pursuit controller,
// lateral-acceleration speed modulation, gyroscopic yaw damping, bidirectional
// gear-segment cusp handling, and directional 2D LiDAR E-Stop cone.
// Faithful JS port of src/ros2_ws/src/rc_autonomy/src/pure_pursuit_node.cpp.

import { wrapAngle } from './map-costmap.js';

export const DEFAULT_SIM_PARAMS = Object.freeze({
  wheelbase: 0.26,
  maxSteerRad: 0.50,
  maxSpeed: 0.95,
  minSpeed: 0.22,
  reverseSpeed: 0.45,
  ayMax: 0.46,
  lookaheadMin: 0.32,
  lookaheadGain: 0.55,
  yawDampingKd: 0.18,
  steerSlewRate: 2.0,
  cuspPauseS: 0.5,
  estopDistM: 0.25,
  estopHalfAngleDeg: 28,
  dt: 0.05,
  maxSimTimeS: 60.0,
  bodyRadius: 0.14,
});

// Thesis servo jerk threshold: 120 deg/s = 2.094395 rad/s
const SERVO_JERK_THRESHOLD_RAD_S = 2.094;
const GOAL_TOLERANCE_M = 0.22;
const CUSP_TOLERANCE_M = 0.14;
const MAX_ACCEL_MPS2 = 1.6;
const CONE_NUM_RAYS = 21;
const CONE_MIN_HITS = 2;
const CONE_MAX_RANGE_M = 3.0;

function clamp(v, lo, hi) {
  return v < lo ? lo : v > hi ? hi : v;
}

function buildGearSegments(points, allowReversing, startPose) {
  const n = points.length;
  if (n === 0) return [];
  if (!allowReversing) {
    return [{ startIdx: 0, endIdx: n - 1, dir: 1 }];
  }

  const dirOf = (pt) => (pt && typeof pt.dir === 'number' && pt.dir < 0 ? -1 : 1);
  const segs = [];
  let segStart = 0;
  let segDir = dirOf(points[0]);

  for (let i = 1; i < n; i++) {
    const d = dirOf(points[i]);
    if (d !== segDir) {
      segs.push({ startIdx: segStart, endIdx: i - 1, dir: segDir });
      segStart = i;
      segDir = d;
    }
  }
  segs.push({ startIdx: segStart, endIdx: n - 1, dir: segDir });

  // Drop a degenerate zero-length initial segment if start point has opposite default dir
  // from the immediately following arc.
  if (segs.length > 1 && segs[0].startIdx === segs[0].endIdx && startPose) {
    const d0 = Math.hypot(points[0].x - startPose.x, points[0].y - startPose.y);
    if (d0 <= 0.08) {
      segs.shift();
    }
  }
  return segs;
}

function scanEstopCone(costmap, x, y, theta, dir, wheelbase, bodyRadius, estopDistM, halfAngleRad) {
  // Guard from front bumper circle center when moving forward, rear axle circle when reversing.
  const c = Math.cos(theta);
  const s = Math.sin(theta);
  const isFwd = dir >= 0;
  const originOff = isFwd ? wheelbase + 0.01 : -0.03;
  const ox = x + originOff * c;
  const oy = y + originOff * s;

  const centerAngle = isFwd ? 0.0 : Math.PI;
  const guardDist = isFwd
    ? estopDistM
    : Math.max(bodyRadius + 0.04, estopDistM - 0.04);

  let minDist = CONE_MAX_RANGE_M;
  let consecutiveHits = 0;
  let maxConsecutiveHits = 0;

  const hasFastCast = typeof costmap._castSingleRay === 'function';
  for (let i = 0; i < CONE_NUM_RAYS; i++) {
    const frac = CONE_NUM_RAYS > 1 ? i / (CONE_NUM_RAYS - 1) - 0.5 : 0.0;
    const relAngle = centerAngle + frac * 2.0 * halfAngleRad;
    const worldAngle = wrapAngle(theta + relAngle);

    let rayDist;
    if (hasFastCast) {
      rayDist = costmap._castSingleRay(ox, oy, worldAngle, CONE_MAX_RANGE_M).dist;
    } else {
      // Fallback stepping if a custom CostmapGrid-like object is supplied
      rayDist = CONE_MAX_RANGE_M;
      const step = Math.max(0.02, (costmap.resolution || 0.05) * 0.5);
      const rdx = Math.cos(worldAngle);
      const rdy = Math.sin(worldAngle);
      for (let d = 0; d <= CONE_MAX_RANGE_M; d += step) {
        if (costmap.isOccupied(ox + rdx * d, oy + rdy * d)) {
          rayDist = d;
          break;
        }
      }
    }

    if (rayDist < minDist) minDist = rayDist;
    if (estopDistM > 0.0 && rayDist <= guardDist) {
      consecutiveHits++;
      if (consecutiveHits > maxConsecutiveHits) {
        maxConsecutiveHits = consecutiveHits;
      }
    } else {
      consecutiveHits = 0;
    }
  }

  return {
    triggered: estopDistM > 0.0 && maxConsecutiveHits >= CONE_MIN_HITS,
    minDistM: minDist,
    guardDistM: guardDist,
  };
}

export function simulatePurePursuit(costmap, plan, start, params = {}, mode = 'hybrid') {
  const p = { ...DEFAULT_SIM_PARAMS, ...params };
  const dt = Math.max(0.01, p.dt);
  const halfAngleRad = (Math.max(1.0, p.estopHalfAngleDeg) * Math.PI) / 180.0;

  const emptyResult = (status) => ({
    status,
    frames: [],
    simTimeS: 0.0,
    distM: 0.0,
    rmsCteM: 0.0,
    maxCteM: 0.0,
    meanSteerRate: 0.0,
    servoJerks: 0,
    minClearanceM: 0.0,
    estopDistM: p.estopDistM,
  });

  if (!costmap || !plan || !plan.ok || !Array.isArray(plan.points) || plan.points.length === 0) {
    return emptyResult('NO_PATH');
  }

  const pts = plan.points;
  const initPose = start || pts[0];
  let x = Number.isFinite(initPose.x) ? initPose.x : pts[0].x;
  let y = Number.isFinite(initPose.y) ? initPose.y : pts[0].y;
  let theta = Number.isFinite(initPose.theta) ? wrapAngle(initPose.theta) : wrapAngle(pts[0].theta || 0);

  const allowReversing = mode === 'hybrid';
  const segments = buildGearSegments(pts, allowReversing, { x, y });
  if (segments.length === 0) {
    return emptyResult('NO_PATH');
  }

  const startFp = costmap.checkFootprint3Pt(x, y, theta, p.wheelbase, p.bodyRadius);
  let minClearanceM = startFp.minClearanceM;

  // Handle single-point / already-at-goal paths immediately
  const finalPt = pts[segments[segments.length - 1].endIdx];
  const initGoalDist = Math.hypot(finalPt.x - x, finalPt.y - y);
  if (segments.length === 1 && (pts.length === 1 || initGoalDist <= GOAL_TOLERANCE_M)) {
    const initCone = scanEstopCone(
      costmap,
      x,
      y,
      theta,
      segments[0].dir,
      p.wheelbase,
      p.bodyRadius,
      p.estopDistM,
      halfAngleRad
    );
    return {
      status: startFp.collision ? 'COLLISION' : 'OK',
      frames: [
        {
          t: 0.0,
          x,
          y,
          theta,
          v: 0.0,
          delta: 0.0,
          dir: segments[0].dir,
          estop: false,
          minLidarM: initCone.minDistM,
          cteM: 0.0,
          steerRate: 0.0,
        },
      ],
      simTimeS: 0.0,
      distM: 0.0,
      rmsCteM: 0.0,
      maxCteM: 0.0,
      meanSteerRate: 0.0,
      servoJerks: 0,
      minClearanceM,
      estopDistM: p.estopDistM,
    };
  }

  const frames = [];
  let segIdx = 0;
  let lastClosestIdx = segments[0].startIdx;
  let pauseTicks = 0;
  let v = 0.0;
  let delta = 0.0;
  let omegaZ = 0.0;
  let t = 0.0;
  let distM = 0.0;

  let cteSqSum = 0.0;
  let maxCteM = 0.0;
  let absSteerRateSum = 0.0;
  let controlSamples = 0;
  let servoJerks = 0;
  let status = 'TIMEOUT';

  const initCone = scanEstopCone(
    costmap,
    x,
    y,
    theta,
    segments[0].dir,
    p.wheelbase,
    p.bodyRadius,
    p.estopDistM,
    halfAngleRad
  );
  frames.push({
    t: 0.0,
    x,
    y,
    theta,
    v: 0.0,
    delta: 0.0,
    dir: segments[0].dir,
    estop: false,
    minLidarM: initCone.minDistM,
    cteM: 0.0,
    steerRate: 0.0,
  });

  if (startFp.collision) {
    return {
      status: 'COLLISION',
      frames,
      simTimeS: 0.0,
      distM: 0.0,
      rmsCteM: 0.0,
      maxCteM: 0.0,
      meanSteerRate: 0.0,
      servoJerks: 0,
      minClearanceM: 0.0,
      estopDistM: p.estopDistM,
    };
  }

  const maxSteps = Math.max(1, Math.ceil(p.maxSimTimeS / dt));

  for (let step = 1; step <= maxSteps; step++) {
    t = step * dt;

    // 1. Neutral cusp pause when shifting between forward and reverse gear
    if (pauseTicks > 0) {
      pauseTicks--;
      const prevDelta = delta;
      const centerStep = p.steerSlewRate * dt;
      if (Math.abs(delta) <= centerStep) {
        delta = 0.0;
      } else {
        delta -= Math.sign(delta) * centerStep;
      }
      const steerRate = (delta - prevDelta) / dt;
      v = 0.0;
      omegaZ = 0.0;

      const cone = scanEstopCone(
        costmap,
        x,
        y,
        theta,
        segments[segIdx].dir,
        p.wheelbase,
        p.bodyRadius,
        p.estopDistM,
        halfAngleRad
      );

      frames.push({
        t,
        x,
        y,
        theta,
        v: 0.0,
        delta,
        dir: 0,
        estop: false,
        minLidarM: cone.minDistM,
        cteM: 0.0,
        steerRate,
      });
      continue;
    }

    // 2. Advance gear segment upon reaching a direction-change cusp (Hybrid A*)
    if (allowReversing) {
      let shifted = false;
      while (segIdx + 1 < segments.length) {
        const seg = segments[segIdx];
        const segEnd = pts[seg.endIdx];
        const cdx = segEnd.x - x;
        const cdy = segEnd.y - y;
        const distCusp = Math.hypot(cdx, cdy);
        const headingDot = Math.cos(theta) * cdx + Math.sin(theta) * cdy;
        const cuspAlong = seg.dir >= 0 ? headingDot : -headingDot;

        if (
          distCusp <= CUSP_TOLERANCE_M ||
          (distCusp <= 0.26 && cuspAlong <= 0.02) ||
          (lastClosestIdx >= seg.endIdx - 1 && distCusp <= 0.24)
        ) {
          segIdx++;
          lastClosestIdx = segments[segIdx].startIdx;
          pauseTicks = Math.max(0, Math.round(p.cuspPauseS / dt));
          v = 0.0;
          omegaZ = 0.0;
          shifted = true;

          const cone = scanEstopCone(
            costmap,
            x,
            y,
            theta,
            segments[segIdx].dir,
            p.wheelbase,
            p.bodyRadius,
            p.estopDistM,
            halfAngleRad
          );
          frames.push({
            t,
            x,
            y,
            theta,
            v: 0.0,
            delta,
            dir: 0,
            estop: false,
            minLidarM: cone.minDistM,
            cteM: 0.0,
            steerRate: 0.0,
          });
          if (pauseTicks > 0) pauseTicks--;
          break;
        }
        break;
      }
      if (shifted) continue;
    }

    const seg = segments[segIdx];
    const curDir = seg.dir;

    // 3. Final goal check on last segment
    if (segIdx === segments.length - 1) {
      const gp = pts[seg.endIdx];
      const distToGoal = Math.hypot(gp.x - x, gp.y - y);
      if (distToGoal <= GOAL_TOLERANCE_M) {
        const cone = scanEstopCone(
          costmap,
          x,
          y,
          theta,
          curDir,
          p.wheelbase,
          p.bodyRadius,
          p.estopDistM,
          halfAngleRad
        );
        frames.push({
          t,
          x,
          y,
          theta,
          v: 0.0,
          delta: 0.0,
          dir: curDir,
          estop: false,
          minLidarM: cone.minDistM,
          cteM: distToGoal,
          steerRate: 0.0,
        });
        status = 'OK';
        break;
      }
    }

    // 4. Reactive directional LiDAR E-Stop cone check
    const cone = scanEstopCone(
      costmap,
      x,
      y,
      theta,
      curDir,
      p.wheelbase,
      p.bodyRadius,
      p.estopDistM,
      halfAngleRad
    );
    if (cone.triggered) {
      frames.push({
        t,
        x,
        y,
        theta,
        v: 0.0,
        delta,
        dir: curDir,
        estop: true,
        minLidarM: cone.minDistM,
        cteM: 0.0,
        steerRate: 0.0,
      });
      status = 'ESTOP';
      break;
    }

    // 5. Find closest waypoint within active gear segment (windowed with full fallback)
    const winStart = Math.max(seg.startIdx, lastClosestIdx - 5);
    const winEnd = Math.min(seg.endIdx, lastClosestIdx + 45);
    let closestIdx = winStart;
    let minDistSq = Infinity;
    for (let i = winStart; i <= winEnd; i++) {
      const dx = pts[i].x - x;
      const dy = pts[i].y - y;
      const d2 = dx * dx + dy * dy;
      if (d2 < minDistSq) {
        minDistSq = d2;
        closestIdx = i;
      }
    }
    if (minDistSq > 0.36) {
      for (let i = seg.startIdx; i <= seg.endIdx; i++) {
        const dx = pts[i].x - x;
        const dy = pts[i].y - y;
        const d2 = dx * dx + dy * dy;
        if (d2 < minDistSq) {
          minDistSq = d2;
          closestIdx = i;
        }
      }
    }
    lastClosestIdx = closestIdx;
    const cteM = Math.sqrt(minDistSq);

    // 6. Velocity-adaptive lookahead point with linear sub-segment interpolation
    let effLd;
    if (mode === 'nav2') {
      const baseLd = p.lookaheadMin * 0.85;
      effLd = clamp(baseLd + 0.15 * Math.abs(v), baseLd, 0.55);
    } else if (curDir >= 0) {
      effLd = clamp(p.lookaheadMin + p.lookaheadGain * Math.abs(v), p.lookaheadMin, 0.9);
    } else {
      effLd = Math.min(p.lookaheadMin + 0.08, 0.42);
    }

    let laIdx = seg.endIdx;
    for (let i = closestIdx; i <= seg.endIdx; i++) {
      const d = Math.hypot(pts[i].x - x, pts[i].y - y);
      if (d >= effLd) {
        laIdx = i;
        break;
      }
    }

    let lx = pts[laIdx].x;
    let ly = pts[laIdx].y;
    if (laIdx > seg.startIdx && laIdx > closestIdx) {
      const x0 = pts[laIdx - 1].x;
      const y0 = pts[laIdx - 1].y;
      const d0 = Math.hypot(x0 - x, y0 - y);
      const d1 = Math.hypot(lx - x, ly - y);
      if (d1 > d0 + 1e-6 && d0 < effLd && d1 >= effLd) {
        const frac = clamp((effLd - d0) / (d1 - d0), 0.0, 1.0);
        lx = x0 + frac * (lx - x0);
        ly = y0 + frac * (ly - y0);
      }
    }

    // 7. Pure Pursuit curvature & Ackermann steering angle (base_footprint local frame)
    const dx = lx - x;
    const dy = ly - y;
    const ct = Math.cos(theta);
    const st = Math.sin(theta);
    const xLocal = ct * dx + st * dy;
    const yLocal = -st * dx + ct * dy;

    const ldEff = Math.max(0.15, Math.hypot(xLocal, yLocal));
    const kappa = (2.0 * yLocal) / (ldEff * ldEff);
    const xAlong = curDir >= 0 ? xLocal : -xLocal;

    let rawDelta;
    if (xAlong < 0.0) {
      rawDelta = yLocal >= 0.0 ? p.maxSteerRad : -p.maxSteerRad;
    } else {
      rawDelta = clamp(Math.atan(kappa * p.wheelbase), -p.maxSteerRad, p.maxSteerRad);
      // Gyroscopic yaw-rate damping (for B-Spline & Hybrid A* forward motion)
      if (mode !== 'nav2' && curDir >= 0 && p.yawDampingKd > 0.0) {
        const straightWeight = Math.max(0.25, 1.0 - Math.abs(rawDelta) / Math.max(0.05, p.maxSteerRad));
        const damp = clamp(-p.yawDampingKd * straightWeight * omegaZ, -0.2, 0.2);
        rawDelta = clamp(rawDelta + damp, -p.maxSteerRad, p.maxSteerRad);
      }
    }

    // 8. Steering EMA filter + slew-rate limiter
    const prevDelta = delta;
    let emaAlpha;
    let maxRate;
    if (mode === 'nav2') {
      emaAlpha = 0.9;
      maxRate = Math.max(4.8, p.steerSlewRate * 2.4);
    } else if (mode === 'bspline') {
      emaAlpha = 0.65;
      maxRate = p.steerSlewRate;
    } else {
      emaAlpha = 0.65;
      maxRate = curDir >= 0 ? p.steerSlewRate : Math.max(p.steerSlewRate, 2.8);
    }

    const filteredDelta = emaAlpha * rawDelta + (1.0 - emaAlpha) * prevDelta;
    const maxStep = maxRate * dt;
    delta = clamp(filteredDelta, prevDelta - maxStep, prevDelta + maxStep);
    delta = clamp(delta, -p.maxSteerRad, p.maxSteerRad);
    const steerRate = (delta - prevDelta) / dt;

    // 9. Physics-based lateral-acceleration speed regulation
    let desiredV;
    if (curDir >= 0) {
      const absKappa = Math.abs(Math.tan(delta) / p.wheelbase);
      const ayLimit = mode === 'nav2' ? p.ayMax * 1.25 : p.ayMax;
      desiredV = clamp(
        Math.sqrt(Math.max(0.05, ayLimit) / Math.max(absKappa, 0.01)),
        p.minSpeed,
        p.maxSpeed
      );
    } else {
      const vRevMin = Math.min(p.minSpeed, p.reverseSpeed);
      const vRevMag =
        p.reverseSpeed -
        (Math.abs(delta) / Math.max(0.05, p.maxSteerRad)) *
          Math.max(0.0, p.reverseSpeed - vRevMin);
      desiredV = -clamp(vRevMag, vRevMin, p.reverseSpeed);
    }

    // Gentle approach deceleration into intermediate gear cusps
    if (allowReversing && segIdx + 1 < segments.length) {
      const segEnd = pts[seg.endIdx];
      const distToCusp = Math.hypot(segEnd.x - x, segEnd.y - y);
      if (distToCusp < 0.45) {
        const cap = Math.max(p.minSpeed, distToCusp * 1.1);
        desiredV = Math.sign(desiredV) * Math.min(Math.abs(desiredV), cap);
      }
    }

    const maxDv = MAX_ACCEL_MPS2 * dt;
    v = clamp(desiredV, v - maxDv, v + maxDv);

    // 10. Kinematic Ackermann bicycle midpoint integration
    omegaZ = (v / p.wheelbase) * Math.tan(delta);
    const thetaMid = theta + 0.5 * omegaZ * dt;
    const xNext = x + v * Math.cos(thetaMid) * dt;
    const yNext = y + v * Math.sin(thetaMid) * dt;
    const thetaNext = wrapAngle(theta + omegaZ * dt);

    distM += Math.abs(v) * dt;
    x = xNext;
    y = yNext;
    theta = thetaNext;

    // 11. 3-point chassis footprint collision check
    const fp = costmap.checkFootprint3Pt(x, y, theta, p.wheelbase, p.bodyRadius);
    if (fp.minClearanceM < minClearanceM) {
      minClearanceM = fp.minClearanceM;
    }

    // Accumulate tracking and steering smoothness metrics
    cteSqSum += cteM * cteM;
    if (cteM > maxCteM) maxCteM = cteM;
    absSteerRateSum += Math.abs(steerRate);
    controlSamples++;
    if (Math.abs(steerRate) > SERVO_JERK_THRESHOLD_RAD_S) {
      servoJerks++;
    }

    if (fp.collision) {
      frames.push({
        t,
        x,
        y,
        theta,
        v: 0.0,
        delta,
        dir: curDir,
        estop: false,
        minLidarM: cone.minDistM,
        cteM,
        steerRate,
      });
      status = 'COLLISION';
      break;
    }

    frames.push({
      t,
      x,
      y,
      theta,
      v,
      delta,
      dir: curDir,
      estop: false,
      minLidarM: cone.minDistM,
      cteM,
      steerRate,
    });
  }

  const simTimeS = frames.length > 0 ? frames[frames.length - 1].t : 0.0;
  const rmsCteM = controlSamples > 0 ? Math.sqrt(cteSqSum / controlSamples) : 0.0;
  const meanSteerRate = controlSamples > 0 ? absSteerRateSum / controlSamples : 0.0;

  return {
    status,
    frames,
    simTimeS,
    distM,
    rmsCteM,
    maxCteM,
    meanSteerRate,
    servoJerks,
    minClearanceM: Number.isFinite(minClearanceM) ? minClearanceM : 0.0,
    estopDistM: p.estopDistM,
  };
}
