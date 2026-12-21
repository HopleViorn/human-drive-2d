import { clamp } from '../core/math.js';

const DIRS_8 = [
  [1, 0, 1.0],
  [-1, 0, 1.0],
  [0, 1, 1.0],
  [0, -1, 1.0],
  [1, 1, Math.SQRT2],
  [1, -1, Math.SQRT2],
  [-1, 1, Math.SQRT2],
  [-1, -1, Math.SQRT2],
];

class MinHeap {
  constructor() {
    this.nodes = [];
    this.costs = [];
  }

  get size() {
    return this.nodes.length;
  }

  push(node, cost) {
    let i = this.nodes.length;
    this.nodes.push(node);
    this.costs.push(cost);
    while (i > 0) {
      const p = (i - 1) >> 1;
      if (this.costs[p] <= cost) break;
      this.nodes[i] = this.nodes[p];
      this.costs[i] = this.costs[p];
      i = p;
    }
    this.nodes[i] = node;
    this.costs[i] = cost;
  }

  pop() {
    const n = this.nodes.length;
    if (n === 0) return -1;
    const topNode = this.nodes[0];
    const lastNode = this.nodes.pop();
    const lastCost = this.costs.pop();
    if (n > 1) {
      let i = 0;
      const len = n - 1;
      while (true) {
        let l = (i << 1) + 1;
        let r = l + 1;
        let smallest = i;
        let sCost = lastCost;
        if (l < len && this.costs[l] < sCost) {
          smallest = l;
          sCost = this.costs[l];
        }
        if (r < len && this.costs[r] < sCost) {
          smallest = r;
          sCost = this.costs[r];
        }
        if (smallest === i) break;
        this.nodes[i] = this.nodes[smallest];
        this.costs[i] = this.costs[smallest];
        i = smallest;
      }
      this.nodes[i] = lastNode;
      this.costs[i] = lastCost;
    }
    return topNode;
  }
}

function allocFloat32(len, useShared) {
  if (useShared && typeof SharedArrayBuffer !== 'undefined') {
    return new Float32Array(new SharedArrayBuffer(len * 4));
  }
  return new Float32Array(len);
}

export function flowFieldCacheKey(goalX, goalY, goalRadius = 4.5) {
  return `${Math.round(goalX)},${Math.round(goalY)},${Math.round(goalRadius * 10)}`;
}

export class FlowField {
  constructor(costmap, goalX, goalY, goalRadius = 4.0, options = {}) {
    this.costmap = costmap;
    if (options && options.hydrated) {
      const d = options.hydrated;
      this.gridW = d.gridW;
      this.gridH = d.gridH;
      this.cellSize = d.cellSize;
      this.goalX = d.goalX;
      this.goalY = d.goalY;
      this.goalRadius = d.goalRadius;
      this.dist = d.dist;
      this.undirDist = d.undirDist;
      this.gradX = d.gradX;
      this.gradY = d.gradY;
      this.undirGradX = d.undirGradX;
      this.undirGradY = d.undirGradY;
      this.maxFiniteDist = d.maxFiniteDist;
      this.maxFiniteUndirDist = d.maxFiniteUndirDist;
      return;
    }

    this.gridW = costmap.gridW;
    this.gridH = costmap.gridH;
    this.cellSize = costmap.cellSize;
    this.goalX = goalX;
    this.goalY = goalY;
    this.goalRadius = goalRadius;
    const useShared = Boolean(
      (options && options.useSharedBuffer !== undefined ? options.useSharedBuffer : costmap.useSharedBuffer) &&
        typeof SharedArrayBuffer !== 'undefined'
    );
    const n = this.gridW * this.gridH;
    this.dist = allocFloat32(n, useShared);
    this.undirDist = allocFloat32(n, useShared);
    this.gradX = allocFloat32(n, useShared);
    this.gradY = allocFloat32(n, useShared);
    this.undirGradX = allocFloat32(n, useShared);
    this.undirGradY = allocFloat32(n, useShared);
    this.maxFiniteDist = 1;
    this.maxFiniteUndirDist = 1;
    this.compute();
  }

  serialize(cacheKey = null) {
    return {
      cacheKey: cacheKey || flowFieldCacheKey(this.goalX, this.goalY, this.goalRadius),
      gridW: this.gridW,
      gridH: this.gridH,
      cellSize: this.cellSize,
      goalX: this.goalX,
      goalY: this.goalY,
      goalRadius: this.goalRadius,
      dist: this.dist,
      undirDist: this.undirDist,
      gradX: this.gradX,
      gradY: this.gradY,
      undirGradX: this.undirGradX,
      undirGradY: this.undirGradY,
      maxFiniteDist: this.maxFiniteDist,
      maxFiniteUndirDist: this.maxFiniteUndirDist,
    };
  }

  static fromSerialized(costmap, data) {
    return new FlowField(costmap, data.goalX, data.goalY, data.goalRadius, { hydrated: data });
  }

  runDijkstra(distArr, useDirected) {
    const { gridW: w, gridH: h, cellSize: cs, costmap } = this;
    distArr.fill(Infinity);

    const heap = new MinHeap();
    const rCells = Math.max(1, Math.ceil(this.goalRadius / cs));
    const gcx = clamp(Math.floor(this.goalX / cs), 0, w - 1);
    const gcy = clamp(Math.floor(this.goalY / cs), 0, h - 1);

    let seeded = 0;
    for (let dy = -rCells; dy <= rCells; dy++) {
      for (let dx = -rCells; dx <= rCells; dx++) {
        const gx = gcx + dx;
        const gy = gcy + dy;
        if (!costmap.inBounds(gx, gy)) continue;
        const i = gy * w + gx;
        if (!costmap.walkable[i]) continue;
        const wx = (gx + 0.5) * cs;
        const wy = (gy + 0.5) * cs;
        const dGoal = Math.hypot(wx - this.goalX, wy - this.goalY);
        if (dGoal <= this.goalRadius) {
          distArr[i] = dGoal * 0.25;
          heap.push(i, distArr[i]);
          seeded++;
        }
      }
    }
    if (seeded === 0) {
      const i = gcy * w + gcx;
      distArr[i] = 0;
      heap.push(i, 0);
    }

    let maxD = 1;
    while (heap.size > 0) {
      const curr = heap.pop();
      const cd = distArr[curr];
      const cx = curr % w;
      const cy = (curr / w) | 0;
      if (cd > maxD && Number.isFinite(cd)) maxD = cd;

      for (let k = 0; k < 8; k++) {
        const nx = cx + DIRS_8[k][0];
        const ny = cy + DIRS_8[k][1];
        if (nx < 0 || nx >= w || ny < 0 || ny >= h) continue;
        const ni = ny * w + nx;
        if (!costmap.walkable[ni]) continue;

        const wd = costmap.wallDist[ni];
        const curbPenalty = wd < 2.2 ? (2.2 - wd) * 0.45 : 0;
        let dirFactor = 1.0;
        if (useDirected && costmap.getDirectedStepFactor) {
          const invLen = 1 / DIRS_8[k][2];
          const moveDx = (cx - nx) * invLen;
          const moveDy = (cy - ny) * invLen;
          dirFactor = costmap.getDirectedStepFactor(nx, ny, moveDx, moveDy);
        }
        const stepCost = DIRS_8[k][2] * cs * (1.0 + curbPenalty) * dirFactor;
        const nd = cd + stepCost;
        if (nd < distArr[ni]) {
          distArr[ni] = nd;
          heap.push(ni, nd);
        }
      }
    }
    return maxD;
  }

  computeGradients(distArr, outGX, outGY) {
    const { gridW: w, gridH: h, cellSize: cs, costmap } = this;
    for (let y = 0; y < h; y++) {
      for (let x = 0; x < w; x++) {
        const i = y * w + x;
        if (!costmap.walkable[i] || !Number.isFinite(distArr[i])) continue;
        const c = distArr[i];
        let gx = 0;
        let gy = 0;
        // Downhill-only 8-neighbor descent (ignores +22x centerline ridges & curb walls)
        for (let k = 0; k < 8; k++) {
          const dx = DIRS_8[k][0];
          const dy = DIRS_8[k][1];
          const nx = x + dx;
          const ny = y + dy;
          if (nx < 0 || nx >= w || ny < 0 || ny >= h) continue;
          const ni = ny * w + nx;
          if (!costmap.walkable[ni] || !Number.isFinite(distArr[ni])) continue;
          const drop = c - distArr[ni];
          if (drop <= 1e-4) continue;
          const invL = 1 / DIRS_8[k][2];
          const weight = drop * invL;
          gx += dx * invL * weight;
          gy += dy * invL * weight;
        }
        const len = Math.hypot(gx, gy);
        if (len > 1e-6) {
          outGX[i] = gx / len;
          outGY[i] = gy / len;
        } else {
          const dx = this.goalX - (x + 0.5) * cs;
          const dy = this.goalY - (y + 0.5) * cs;
          const dl = Math.hypot(dx, dy) || 1;
          outGX[i] = dx / dl;
          outGY[i] = dy / dl;
        }
      }
    }

    // Single lightweight 3x3 direction-agreeing smoothing pass
    const n = w * h;
    const tmpX = new Float32Array(n);
    const tmpY = new Float32Array(n);
    for (let y = 0; y < h; y++) {
      for (let x = 0; x < w; x++) {
        const i = y * w + x;
        if (!costmap.walkable[i] || !Number.isFinite(distArr[i])) continue;
        const cx = outGX[i];
        const cy = outGY[i];
        let sx = cx * 2.0;
        let sy = cy * 2.0;
        for (let oy = -1; oy <= 1; oy++) {
          const ny = y + oy;
          if (ny < 0 || ny >= h) continue;
          for (let ox = -1; ox <= 1; ox++) {
            if (ox === 0 && oy === 0) continue;
            const nx = x + ox;
            if (nx < 0 || nx >= w) continue;
            const ni = ny * w + nx;
            if (!costmap.walkable[ni] || !Number.isFinite(distArr[ni])) continue;
            const gx = outGX[ni];
            const gy = outGY[ni];
            if (gx * cx + gy * cy > 0.35) {
              sx += gx;
              sy += gy;
            }
          }
        }
        const len = Math.hypot(sx, sy);
        if (len > 1e-6) {
          tmpX[i] = sx / len;
          tmpY[i] = sy / len;
        } else {
          tmpX[i] = cx;
          tmpY[i] = cy;
        }
      }
    }
    outGX.set(tmpX);
    outGY.set(tmpY);
  }

  compute() {
    const { costmap } = this;
    const snapped = costmap.getNearestWalkable(this.goalX, this.goalY, 12) || {
      x: this.goalX,
      y: this.goalY,
    };
    this.goalX = snapped.x;
    this.goalY = snapped.y;

    // Channel 1: strict directed right-hand field
    this.maxFiniteDist = this.runDijkstra(this.dist, true);
    // Channel 2: undirected geodesic bypass field (1.0x) used only while bypassing stalled breakdowns
    this.maxFiniteUndirDist = this.runDijkstra(this.undirDist, false);

    // Precompute smooth unit gradients pointing toward goal for both channels
    this.computeGradients(this.dist, this.gradX, this.gradY);
    this.computeGradients(this.undirDist, this.undirGradX, this.undirGradY);
  }

  _sampleGrid(distArr, maxFinite, x, y) {
    const w = this.gridW;
    const h = this.gridH;
    const fx = clamp(x / this.cellSize - 0.5, 0, w - 1.001);
    const fy = clamp(y / this.cellSize - 0.5, 0, h - 1.001);
    const x0 = Math.floor(fx);
    const y0 = Math.floor(fy);
    const tx = fx - x0;
    const ty = fy - y0;

    const i00 = y0 * w + x0;
    const i10 = i00 + 1;
    const i01 = i00 + w;
    const i11 = i01 + 1;

    const d00 = distArr[i00];
    const d10 = distArr[i10];
    const d01 = distArr[i01];
    const d11 = distArr[i11];

    let finiteMin = Infinity;
    if (Number.isFinite(d00) && d00 < finiteMin) finiteMin = d00;
    if (Number.isFinite(d10) && d10 < finiteMin) finiteMin = d10;
    if (Number.isFinite(d01) && d01 < finiteMin) finiteMin = d01;
    if (Number.isFinite(d11) && d11 < finiteMin) finiteMin = d11;

    if (!Number.isFinite(finiteMin)) {
      return maxFinite + Math.hypot(x - this.goalX, y - this.goalY);
    }

    const fallback = finiteMin + 4.0;
    const v00 = Number.isFinite(d00) ? d00 : fallback;
    const v10 = Number.isFinite(d10) ? d10 : fallback;
    const v01 = Number.isFinite(d01) ? d01 : fallback;
    const v11 = Number.isFinite(d11) ? d11 : fallback;

    const top = v00 + (v10 - v00) * tx;
    const bot = v01 + (v11 - v01) * tx;
    return top + (bot - top) * ty;
  }

  sampleDist(x, y) {
    return this._sampleGrid(this.dist, this.maxFiniteDist, x, y);
  }

  sampleUndirectedDist(x, y) {
    return this._sampleGrid(this.undirDist, this.maxFiniteUndirDist, x, y);
  }

  sampleGradient(x, y, useUndirected = false) {
    const w = this.gridW;
    const h = this.gridH;
    const gxArr = useUndirected ? this.undirGradX : this.gradX;
    const gyArr = useUndirected ? this.undirGradY : this.gradY;
    const fx = clamp(x / this.cellSize - 0.5, 0, w - 1.001);
    const fy = clamp(y / this.cellSize - 0.5, 0, h - 1.001);
    const x0 = Math.floor(fx);
    const y0 = Math.floor(fy);
    const tx = fx - x0;
    const ty = fy - y0;

    const i00 = y0 * w + x0;
    const i10 = i00 + 1;
    const i01 = i00 + w;
    const i11 = i01 + 1;

    const w00 = (1 - tx) * (1 - ty);
    const w10 = tx * (1 - ty);
    const w01 = (1 - tx) * ty;
    const w11 = tx * ty;

    const vx =
      gxArr[i00] * w00 + gxArr[i10] * w10 + gxArr[i01] * w01 + gxArr[i11] * w11;
    const vy =
      gyArr[i00] * w00 + gyArr[i10] * w10 + gyArr[i01] * w01 + gyArr[i11] * w11;
    const len = Math.hypot(vx, vy);
    if (len > 1e-4) {
      return { x: vx / len, y: vy / len };
    }
    const dx = this.goalX - x;
    const dy = this.goalY - y;
    const dl = Math.hypot(dx, dy) || 1;
    return { x: dx / dl, y: dy / dl };
  }
}

export function buildFlowField(costmap, goalX, goalY, goalRadius = 4.0) {
  return new FlowField(costmap, goalX, goalY, goalRadius);
}

export function registerCachedFlowField(costmap, key, ff) {
  if (!costmap.flowFieldCache) {
    costmap.flowFieldCache = new Map();
  }
  if (key) costmap.flowFieldCache.set(key, ff);
  costmap.flowFieldCache.set(flowFieldCacheKey(ff.goalX, ff.goalY, ff.goalRadius), ff);
  return ff;
}

export function getCachedFlowField(costmap, goalX, goalY, goalRadius = 4.5) {
  if (!costmap.flowFieldCache) {
    costmap.flowFieldCache = new Map();
  }
  const key = flowFieldCacheKey(goalX, goalY, goalRadius);
  let ff = costmap.flowFieldCache.get(key);
  if (!ff) {
    ff = new FlowField(costmap, goalX, goalY, goalRadius);
    registerCachedFlowField(costmap, key, ff);
  }
  return ff;
}
