// Copyright 2026 Remigiusz Lesny
// 2D occupancy grid, exact Felzenszwalb-Huttenlocher Euclidean Distance Transform,
// exponential inflation costmap, 3-point Ackermann chassis footprint checker,
// DDA 360-degree LiDAR raycaster, and 1:10-scale benchmark presets.

export const DEFAULT_WORLD = Object.freeze({
  widthM: 12.0,
  heightM: 8.0,
  resolution: 0.05,
});

const TWO_PI = Math.PI * 2.0;
const EDT_INF = 1e12;

export function wrapAngle(a) {
  let r = a;
  while (r > Math.PI) r -= TWO_PI;
  while (r <= -Math.PI) r += TWO_PI;
  return r;
}

function deepClonePreset(preset) {
  return {
    id: preset.id,
    name: preset.name,
    description: preset.description,
    start: { ...preset.start },
    goal: { ...preset.goal },
    waypoints: preset.waypoints.map((wp) => ({ ...wp })),
    obstacles: preset.obstacles.map((obs) => ({ ...obs })),
  };
}

// 6 guaranteed-solvable 1:10-scale presets in right-handed world meters [0..12] x [0..8].
// Rectangles are centered at (x, y) with full dimensions (w, h) and optional CCW rotation angle (rad).
// Circles are centered at (x, y) with radius r.
export const PRESETS = {
  trap: {
    id: 'trap',
    name: 'Cul-de-Sac Trap — Reverse Required',
    description:
      'Vehicle starts deep inside a 0.95 m dead-end pocket facing the back wall (too narrow for a 0.48 m minimum-radius forward U-turn). Forward-only planners trigger E-Stop; 3D Hybrid A* reverses out cleanly and navigates to the adjacent room.',
    start: { x: 1.95, y: 4.0, theta: Math.PI },
    goal: { x: 10.4, y: 5.8, theta: 0.0 },
    waypoints: [],
    obstacles: [
      // U-shaped cul-de-sac pocket: inner y in [3.52, 4.48] -> 0.96 m clear width
      { id: 'trap-top', type: 'rect', x: 2.5, y: 4.60, w: 3.4, h: 0.24, angle: 0 },
      { id: 'trap-bot', type: 'rect', x: 2.5, y: 3.40, w: 3.4, h: 0.24, angle: 0 },
      { id: 'trap-back', type: 'rect', x: 0.92, y: 4.0, w: 0.24, h: 1.44, angle: 0 },
      // Adjacent room partition with 1.90 m doorway (y in [2.30, 4.20])
      { id: 'trap-div-top', type: 'rect', x: 7.4, y: 6.1, w: 0.28, h: 3.8, angle: 0 },
      { id: 'trap-div-bot', type: 'rect', x: 7.4, y: 1.15, w: 0.28, h: 2.3, angle: 0 },
      // Interior pillar in target room
      { id: 'trap-pillar', type: 'circle', x: 9.2, y: 3.9, r: 0.35 },
    ],
  },

  corners90: {
    id: 'corners90',
    name: '90° Corridor & Hairpin',
    description:
      'Switchback corridor with sharp 90° inner corners and 180° hairpins, highlighting C² B-Spline curvature smoothing versus jagged 8-connected Grid A*.',
    start: { x: 1.3, y: 1.35, theta: 0.0 },
    goal: { x: 10.6, y: 6.7, theta: 0.0 },
    waypoints: [],
    obstacles: [
      { id: 'c90-baffle1', type: 'rect', x: 4.5, y: 2.85, w: 9.0, h: 0.28, angle: 0 },
      { id: 'c90-baffle2', type: 'rect', x: 7.5, y: 5.25, w: 9.0, h: 0.28, angle: 0 },
      { id: 'c90-stub', type: 'rect', x: 7.2, y: 7.4, w: 0.28, h: 1.2, angle: 0 },
    ],
  },

  chicane: {
    id: 'chicane',
    name: 'S-Curve Chicane',
    description:
      'Alternating offset baffles creating a fast S-bend that tests lateral-acceleration speed regulation and continuous steering transitions.',
    start: { x: 1.2, y: 4.0, theta: 0.0 },
    goal: { x: 10.8, y: 4.0, theta: 0.0 },
    waypoints: [],
    obstacles: [
      { id: 'chi-w1', type: 'rect', x: 3.4, y: 2.3, w: 0.3, h: 4.6, angle: 0 },
      { id: 'chi-c1', type: 'rect', x: 3.4, y: 7.45, w: 0.9, h: 1.1, angle: 0 },
      { id: 'chi-w2', type: 'rect', x: 6.0, y: 5.7, w: 0.3, h: 4.6, angle: 0 },
      { id: 'chi-c2', type: 'rect', x: 6.0, y: 0.55, w: 0.9, h: 1.1, angle: 0 },
      { id: 'chi-w3', type: 'rect', x: 8.6, y: 2.3, w: 0.3, h: 4.6, angle: 0 },
      { id: 'chi-c3', type: 'rect', x: 8.6, y: 7.45, w: 0.9, h: 1.1, angle: 0 },
    ],
  },

  obstacles: {
    id: 'obstacles',
    name: 'Obstacle Field',
    description:
      'Staggered cylindrical pillars and rotated rectangular blocks requiring smooth slalom routing with costmap inflation clearance.',
    start: { x: 1.1, y: 1.4, theta: 0.35 },
    goal: { x: 10.8, y: 6.6, theta: 0.25 },
    waypoints: [],
    obstacles: [
      { id: 'obs-c1', type: 'circle', x: 3.0, y: 2.2, r: 0.45 },
      { id: 'obs-c2', type: 'circle', x: 4.6, y: 4.8, r: 0.5 },
      { id: 'obs-r1', type: 'rect', x: 5.4, y: 2.1, w: 1.2, h: 0.55, angle: 0.35 },
      { id: 'obs-c3', type: 'circle', x: 7.2, y: 4.1, r: 0.55 },
      { id: 'obs-r2', type: 'rect', x: 7.8, y: 6.4, w: 1.1, h: 0.5, angle: -0.3 },
      { id: 'obs-c4', type: 'circle', x: 9.0, y: 2.4, r: 0.48 },
      { id: 'obs-c5', type: 'circle', x: 2.8, y: 5.8, r: 0.45 },
      { id: 'obs-r3', type: 'rect', x: 9.5, y: 4.9, w: 0.9, h: 0.45, angle: 0.5 },
    ],
  },

  slalom: {
    id: 'slalom',
    name: 'Multi-Gate Slalom',
    description:
      'Three offset 1.8 m gates with intermediate waypoints demonstrating multi-segment chaining across all three planners.',
    start: { x: 1.1, y: 4.0, theta: 0.0 },
    goal: { x: 10.9, y: 4.0, theta: 0.0 },
    waypoints: [
      { x: 3.6, y: 5.6 },
      { x: 6.2, y: 2.4 },
      { x: 8.8, y: 5.6 },
    ],
    obstacles: [
      // Gate 1 at x = 3.6, opening y in [4.7, 6.5]
      { id: 'sla-g1b', type: 'rect', x: 3.6, y: 2.35, w: 0.28, h: 4.7, angle: 0 },
      { id: 'sla-g1t', type: 'rect', x: 3.6, y: 7.25, w: 0.28, h: 1.5, angle: 0 },
      // Gate 2 at x = 6.2, opening y in [1.5, 3.3]
      { id: 'sla-g2b', type: 'rect', x: 6.2, y: 0.75, w: 0.28, h: 1.5, angle: 0 },
      { id: 'sla-g2t', type: 'rect', x: 6.2, y: 5.65, w: 0.28, h: 4.7, angle: 0 },
      // Gate 3 at x = 8.8, opening y in [4.7, 6.5]
      { id: 'sla-g3b', type: 'rect', x: 8.8, y: 2.35, w: 0.28, h: 4.7, angle: 0 },
      { id: 'sla-g3t', type: 'rect', x: 8.8, y: 7.25, w: 0.28, h: 1.5, angle: 0 },
    ],
  },

  blank: {
    id: 'blank',
    name: 'Empty Sandbox',
    description:
      'Clean 12 m × 8 m open arena with perimeter walls ready for custom obstacles, poses, and waypoints.',
    start: { x: 1.5, y: 4.0, theta: 0.0 },
    goal: { x: 10.5, y: 4.0, theta: 0.0 },
    waypoints: [],
    obstacles: [],
  },
};

export const PRESET_IDS = Object.freeze([
  'trap',
  'corners90',
  'chicane',
  'obstacles',
  'slalom',
  'blank',
]);

export function getPreset(id) {
  const src = PRESETS[id] || PRESETS.trap;
  return deepClonePreset(src);
}

// 1D squared Euclidean Distance Transform (Felzenszwalb & Huttenlocher, 2012) in O(n).
function edt1d(f, d, v, z, n) {
  let k = 0;
  v[0] = 0;
  z[0] = -EDT_INF;
  z[1] = EDT_INF;

  for (let q = 1; q < n; q++) {
    const fq = f[q] + q * q;
    let vk = v[k];
    let s = (fq - (f[vk] + vk * vk)) / (2 * (q - vk));
    while (k > 0 && s <= z[k]) {
      k--;
      vk = v[k];
      s = (fq - (f[vk] + vk * vk)) / (2 * (q - vk));
    }
    k++;
    v[k] = q;
    z[k] = s;
    z[k + 1] = EDT_INF;
  }

  k = 0;
  for (let q = 0; q < n; q++) {
    while (z[k + 1] < q) {
      k++;
    }
    const dq = q - v[k];
    d[q] = dq * dq + f[v[k]];
  }
}

export class CostmapGrid {
  constructor(
    widthM = DEFAULT_WORLD.widthM,
    heightM = DEFAULT_WORLD.heightM,
    resolution = DEFAULT_WORLD.resolution
  ) {
    this.widthM = widthM;
    this.heightM = heightM;
    this.resolution = resolution;
    this.cols = Math.max(1, Math.round(widthM / resolution));
    this.rows = Math.max(1, Math.round(heightM / resolution));
    const total = this.cols * this.rows;

    this.occ = new Uint8Array(total);
    this.distM = new Float32Array(total);
    this.cost = new Uint8Array(total);
    this.inflationRadius = 0.38;
    this.inscribedRadius = 0.16;

    // Reusable scratch buffers for zero-allocation O(W*H) EDT rebuilds
    const maxDim = Math.max(this.cols, this.rows);
    this._edtF = new Float32Array(maxDim);
    this._edtD = new Float32Array(maxDim);
    this._edtV = new Int32Array(maxDim);
    this._edtZ = new Float32Array(maxDim + 1);
    this._edtGrid = new Float32Array(total);
  }

  worldToGrid(x, y) {
    return {
      gx: Math.floor(x / this.resolution),
      gy: Math.floor(y / this.resolution),
    };
  }

  gridToWorld(gx, gy) {
    return {
      x: (gx + 0.5) * this.resolution,
      y: (gy + 0.5) * this.resolution,
    };
  }

  inBounds(gx, gy) {
    return gx >= 0 && gx < this.cols && gy >= 0 && gy < this.rows;
  }

  getCost(x, y) {
    const gx = Math.floor(x / this.resolution);
    const gy = Math.floor(y / this.resolution);
    if (gx < 0 || gx >= this.cols || gy < 0 || gy >= this.rows) {
      return 100;
    }
    return this.cost[gy * this.cols + gx];
  }

  getDist(x, y) {
    const gx = Math.floor(x / this.resolution);
    const gy = Math.floor(y / this.resolution);
    if (gx < 0 || gx >= this.cols || gy < 0 || gy >= this.rows) {
      return 0.0;
    }
    return this.distM[gy * this.cols + gx];
  }

  isOccupied(x, y) {
    const gx = Math.floor(x / this.resolution);
    const gy = Math.floor(y / this.resolution);
    if (gx < 0 || gx >= this.cols || gy < 0 || gy >= this.rows) {
      return true;
    }
    return this.occ[gy * this.cols + gx] !== 0;
  }

  rebuild(obstacles = [], inflationRadius = 0.38, inscribedRadius = 0.16) {
    const cols = this.cols;
    const rows = this.rows;
    const res = this.resolution;
    const occ = this.occ;
    const total = cols * rows;

    this.inflationRadius = Math.max(inscribedRadius + 0.02, inflationRadius);
    this.inscribedRadius = Math.max(0.0, inscribedRadius);

    // 1. Reset occupancy and rasterize perimeter boundary walls
    occ.fill(0);
    const topRowOffset = (rows - 1) * cols;
    for (let x = 0; x < cols; x++) {
      occ[x] = 1;
      occ[topRowOffset + x] = 1;
    }
    for (let y = 0; y < rows; y++) {
      const rowOff = y * cols;
      occ[rowOff] = 1;
      occ[rowOff + cols - 1] = 1;
    }

    // 2. Rasterize obstacles
    if (Array.isArray(obstacles)) {
      for (let i = 0; i < obstacles.length; i++) {
        const obs = obstacles[i];
        if (!obs) continue;

        if (obs.type === 'circle') {
          const cx = obs.x;
          const cy = obs.y;
          const r = Math.max(0.0, obs.r || 0);
          if (r <= 0) continue;
          const r2 = r * r;
          const gx0 = Math.max(0, Math.floor((cx - r) / res));
          const gx1 = Math.min(cols - 1, Math.floor((cx + r) / res));
          const gy0 = Math.max(0, Math.floor((cy - r) / res));
          const gy1 = Math.min(rows - 1, Math.floor((cy + r) / res));
          for (let gy = gy0; gy <= gy1; gy++) {
            const wy = (gy + 0.5) * res;
            const dy = wy - cy;
            const dy2 = dy * dy;
            const rowOff = gy * cols;
            for (let gx = gx0; gx <= gx1; gx++) {
              const wx = (gx + 0.5) * res;
              const dx = wx - cx;
              if (dx * dx + dy2 <= r2) {
                occ[rowOff + gx] = 1;
              }
            }
          }
          // Ensure tiny circles smaller than half a cell still mark their center cell
          const cgx = Math.floor(cx / res);
          const cgy = Math.floor(cy / res);
          if (cgx >= 0 && cgx < cols && cgy >= 0 && cgy < rows) {
            occ[cgy * cols + cgx] = 1;
          }
        } else if (obs.type === 'rect') {
          const cx = obs.x;
          const cy = obs.y;
          const hw = Math.max(0.0, obs.w || 0) * 0.5;
          const hh = Math.max(0.0, obs.h || 0) * 0.5;
          if (hw <= 0 || hh <= 0) continue;
          const angle = obs.angle || 0;

          if (Math.abs(angle) < 1e-9) {
            const gx0 = Math.max(0, Math.floor((cx - hw) / res));
            const gx1 = Math.min(cols - 1, Math.floor((cx + hw) / res));
            const gy0 = Math.max(0, Math.floor((cy - hh) / res));
            const gy1 = Math.min(rows - 1, Math.floor((cy + hh) / res));
            for (let gy = gy0; gy <= gy1; gy++) {
              const wy = (gy + 0.5) * res;
              if (Math.abs(wy - cy) > hh) continue;
              const rowOff = gy * cols;
              for (let gx = gx0; gx <= gx1; gx++) {
                const wx = (gx + 0.5) * res;
                if (Math.abs(wx - cx) <= hw) {
                  occ[rowOff + gx] = 1;
                }
              }
            }
          } else {
            const ca = Math.cos(angle);
            const sa = Math.sin(angle);
            const ex = Math.abs(hw * ca) + Math.abs(hh * sa);
            const ey = Math.abs(hw * sa) + Math.abs(hh * ca);
            const gx0 = Math.max(0, Math.floor((cx - ex) / res));
            const gx1 = Math.min(cols - 1, Math.floor((cx + ex) / res));
            const gy0 = Math.max(0, Math.floor((cy - ey) / res));
            const gy1 = Math.min(rows - 1, Math.floor((cy + ey) / res));
            for (let gy = gy0; gy <= gy1; gy++) {
              const dy = (gy + 0.5) * res - cy;
              const rowOff = gy * cols;
              for (let gx = gx0; gx <= gx1; gx++) {
                const dx = (gx + 0.5) * res - cx;
                const lx = ca * dx + sa * dy;
                const ly = -sa * dx + ca * dy;
                if (Math.abs(lx) <= hw && Math.abs(ly) <= hh) {
                  occ[rowOff + gx] = 1;
                }
              }
            }
          }
        }
      }
    }

    // 3. Exact 2D Euclidean Distance Transform (separable 1D FH squared EDT)
    const edtGrid = this._edtGrid;
    const f = this._edtF;
    const d = this._edtD;
    const v = this._edtV;
    const z = this._edtZ;

    for (let i = 0; i < total; i++) {
      edtGrid[i] = occ[i] ? 0.0 : EDT_INF;
    }

    // Pass 1: columns
    for (let x = 0; x < cols; x++) {
      for (let y = 0; y < rows; y++) {
        f[y] = edtGrid[y * cols + x];
      }
      edt1d(f, d, v, z, rows);
      for (let y = 0; y < rows; y++) {
        edtGrid[y * cols + x] = d[y];
      }
    }

    // Pass 2: rows -> meters
    const distM = this.distM;
    for (let y = 0; y < rows; y++) {
      const rowOff = y * cols;
      for (let x = 0; x < cols; x++) {
        f[x] = edtGrid[rowOff + x];
      }
      edt1d(f, d, v, z, cols);
      for (let x = 0; x < cols; x++) {
        distM[rowOff + x] = Math.sqrt(Math.max(0.0, d[x])) * res;
      }
    }

    // 4. Populate inflation costmap [0..100]
    const cost = this.cost;
    const infR = this.inflationRadius;
    const insR = this.inscribedRadius;
    const decayScale = -3.5 / Math.max(0.05, infR - insR);

    for (let i = 0; i < total; i++) {
      if (occ[i] !== 0) {
        cost[i] = 100;
      } else {
        const dm = distM[i];
        if (dm <= insR) {
          cost[i] = 99;
        } else if (dm < infR) {
          const c = Math.round(98 * Math.exp(decayScale * (dm - insR)));
          cost[i] = c > 98 ? 98 : c < 0 ? 0 : c;
        } else {
          cost[i] = 0;
        }
      }
    }

    return this;
  }

  // 3-point chassis footprint collision check matching hybrid_astar_node.cpp
  // (rear axle -0.03 m, center +L/2 = +0.13 m, front bumper +L+0.01 = +0.27 m).
  checkFootprint3Pt(x, y, theta, wheelbase = 0.26, bodyRadius = 0.14) {
    const c = Math.cos(theta);
    const s = Math.sin(theta);
    const res = this.resolution;
    const cols = this.cols;
    const rows = this.rows;
    const occ = this.occ;
    const distM = this.distM;
    const cost = this.cost;

    const o0 = -0.03;
    const o1 = 0.5 * wheelbase;
    const o2 = wheelbase + 0.01;

    let collision = false;
    let minClearance = Infinity;
    let maxCost = 0;

    for (let k = 0; k < 3; k++) {
      const off = k === 0 ? o0 : k === 1 ? o1 : o2;
      const px = x + off * c;
      const py = y + off * s;
      const gx = Math.floor(px / res);
      const gy = Math.floor(py / res);

      if (gx < 0 || gx >= cols || gy < 0 || gy >= rows) {
        collision = true;
        minClearance = 0.0;
        maxCost = 100;
        continue;
      }

      const idx = gy * cols + gx;
      const d = distM[idx];
      const cellCost = cost[idx];
      if (cellCost > maxCost) maxCost = cellCost;

      const clearance = d - bodyRadius;
      if (clearance < minClearance) minClearance = clearance;

      if (occ[idx] !== 0 || d <= bodyRadius) {
        collision = true;
      }
    }

    return {
      collision,
      minClearanceM: Number.isFinite(minClearance) ? Math.max(0.0, minClearance) : 0.0,
      maxCost,
    };
  }

  // Fast 2D Amanatides & Woo grid DDA raycast for a single ray.
  _castSingleRay(x, y, worldAngle, maxRange) {
    const res = this.resolution;
    const cols = this.cols;
    const rows = this.rows;
    const occ = this.occ;

    const dx = Math.cos(worldAngle);
    const dy = Math.sin(worldAngle);

    let gx = Math.floor(x / res);
    let gy = Math.floor(y / res);

    if (gx < 0 || gx >= cols || gy < 0 || gy >= rows || occ[gy * cols + gx] !== 0) {
      return { dist: 0.0, hitX: x, hitY: y };
    }

    const stepX = dx > 0 ? 1 : dx < 0 ? -1 : 0;
    const stepY = dy > 0 ? 1 : dy < 0 ? -1 : 0;

    let tMaxX = 1e30;
    let tDeltaX = 1e30;
    if (stepX !== 0) {
      const nextBoundaryX = (gx + (stepX > 0 ? 1 : 0)) * res;
      tMaxX = (nextBoundaryX - x) / dx;
      tDeltaX = Math.abs(res / dx);
    }

    let tMaxY = 1e30;
    let tDeltaY = 1e30;
    if (stepY !== 0) {
      const nextBoundaryY = (gy + (stepY > 0 ? 1 : 0)) * res;
      tMaxY = (nextBoundaryY - y) / dy;
      tDeltaY = Math.abs(res / dy);
    }

    let t = 0.0;
    while (t < maxRange) {
      if (tMaxX < tMaxY) {
        t = tMaxX;
        tMaxX += tDeltaX;
        gx += stepX;
      } else {
        t = tMaxY;
        tMaxY += tDeltaY;
        gy += stepY;
      }

      if (t >= maxRange) {
        t = maxRange;
        break;
      }

      if (gx < 0 || gx >= cols || gy < 0 || gy >= rows || occ[gy * cols + gx] !== 0) {
        break;
      }
    }

    const dist = Math.min(Math.max(0.0, t), maxRange);
    return {
      dist,
      hitX: x + dx * dist,
      hitY: y + dy * dist,
    };
  }

  // 360-degree LiDAR scan returning rays with relative angle in (-pi, pi] and worldAngle.
  raycastLidar(x, y, theta, numRays = 120, maxRange = 6.0) {
    const count = Math.max(1, Math.round(numRays));
    const rays = new Array(count);
    for (let i = 0; i < count; i++) {
      const rawAngle = (i / count) * TWO_PI;
      const angle = rawAngle > Math.PI ? rawAngle - TWO_PI : rawAngle;
      const worldAngle = wrapAngle(theta + angle);
      const hit = this._castSingleRay(x, y, worldAngle, maxRange);
      rays[i] = {
        angle,
        worldAngle,
        dist: hit.dist,
        hitX: hit.hitX,
        hitY: hit.hitY,
      };
    }
    return rays;
  }
}
