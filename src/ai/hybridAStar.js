import { wrapAngle, twoCircleMinDist, clamp } from '../core/math.js';
import { VEHICLE_PARAMS } from '../core/presets.js';

const CELL_RES = 1.5;
const HEADING_BINS = 24;
const STEP_LEN = 2.2;
const PRIMITIVES = [
  { dir: 1, steer: -0.52, costMul: 1.15 },
  { dir: 1, steer: 0.0, costMul: 1.0 },
  { dir: 1, steer: 0.52, costMul: 1.15 },
  { dir: -1, steer: -0.52, costMul: 2.35 },
  { dir: -1, steer: 0.0, costMul: 2.0 },
  { dir: -1, steer: 0.52, costMul: 2.35 },
];

function stateKey(x, y, theta, gridW, level = 0, gridH = 0) {
  const gx = Math.floor(x / CELL_RES);
  const gy = Math.floor(y / CELL_RES);
  let bin = Math.floor(((wrapAngle(theta) + Math.PI) / (Math.PI * 2)) * HEADING_BINS);
  bin = clamp(bin, 0, HEADING_BINS - 1);
  return (level * gridH * gridW + gy * gridW + gx) * HEADING_BINS + bin;
}

function isStateSafe(x, y, theta, costmap, staticObstacles, minWallDist = 1.15, level = 0) {
  const wd = costmap.sampleWallDist(x, y, level);
  if (wd < minWallDist) return false;
  const egoProxy = {
    x,
    y,
    theta,
    circleOffset: VEHICLE_PARAMS.circleOffset,
    circleRadius: VEHICLE_PARAMS.circleRadius,
  };
  for (let i = 0; i < staticObstacles.length; i++) {
    const o = staticObstacles[i];
    if (twoCircleMinDist(egoProxy, o) < 0.72) return false;
  }
  return true;
}

class BinaryHeap {
  constructor() {
    this.items = [];
  }
  get size() {
    return this.items.length;
  }
  push(item) {
    let i = this.items.length;
    this.items.push(item);
    while (i > 0) {
      const p = (i - 1) >> 1;
      if (this.items[p].f <= item.f) break;
      this.items[i] = this.items[p];
      i = p;
    }
    this.items[i] = item;
  }
  pop() {
    const n = this.items.length;
    if (n === 0) return null;
    const top = this.items[0];
    const last = this.items.pop();
    if (n > 1) {
      let i = 0;
      const len = n - 1;
      while (true) {
        let l = (i << 1) + 1;
        let r = l + 1;
        let smallest = i;
        if (l < len && this.items[l].f < last.f) smallest = l;
        if (r < len && this.items[r].f < this.items[smallest].f) smallest = r;
        if (smallest === i) break;
        this.items[i] = this.items[smallest];
        i = smallest;
      }
      this.items[i] = last;
    }
    return top;
  }
}

export function planHybridAStar(start, goal, costmap, staticObstacles = [], maxExpansions = 1800, wheelbase = VEHICLE_PARAMS.wheelbase, flowField = null) {
  const gridW = Math.ceil(costmap.worldWidth / CELL_RES);
  const gridH = Math.ceil(costmap.worldHeight / CELL_RES);
  const startLevel = start.level || 0;
  const multiLevel = (costmap.numLevels || 1) > 1;
  const open = new BinaryHeap();
  const gBest = new Map();

  const startWd = costmap.sampleWallDist(start.x, start.y, startLevel);
  const minWallDist = startWd < 1.25 ? Math.max(0.75, startWd - 0.12) : 1.15;
  const evalH = (x, y, lv) => {
    if (flowField && flowField.sampleDist) {
      const fd = flowField.sampleDist(x, y, lv);
      if (Number.isFinite(fd) && fd < 1e5) return fd;
    }
    return Math.hypot(goal.x - x, goal.y - y);
  };
  const startH = evalH(start.x, start.y, startLevel);

  const startNode = {
    x: start.x,
    y: start.y,
    theta: start.theta,
    level: startLevel,
    dir: 1,
    g: 0,
    f: startH,
    parent: null,
  };
  open.push(startNode);
  gBest.set(stateKey(start.x, start.y, start.theta, gridW, startLevel, gridH), 0);

  let bestPartial = startNode;
  let bestPartialDist = startH;
  let expansions = 0;

  while (open.size > 0 && expansions < maxExpansions) {
    const cur = open.pop();
    expansions++;

    const curH = evalH(cur.x, cur.y, cur.level);
    if (curH < bestPartialDist) {
      bestPartialDist = curH;
      bestPartial = cur;
    }
    if (Math.hypot(goal.x - cur.x, goal.y - cur.y) < 3.6 && cur.level === (goal.level || 0)) {
      return reconstructPath(cur);
    }
    if (
      flowField &&
      startH > 18.0 &&
      startH - curH >= 10.0 &&
      cur.dir > 0 &&
      Math.hypot(cur.x - start.x, cur.y - start.y) >= 6.0
    ) {
      const g = flowField.sampleGradient(cur.x, cur.y, false, cur.level);
      if (Math.cos(cur.theta) * g.x + Math.sin(cur.theta) * g.y > 0.65) {
        return reconstructPath(cur);
      }
    }

    for (let p = 0; p < PRIMITIVES.length; p++) {
      const prim = PRIMITIVES[p];
      const tanD = Math.tan(prim.steer);
      const subSteps = 3;
      const ds = (STEP_LEN / subSteps) * prim.dir;
      let nx = cur.x;
      let ny = cur.y;
      let nt = cur.theta;
      let nl = cur.level;
      let safe = true;

      for (let s = 0; s < subSteps; s++) {
        const dTheta = (ds / wheelbase) * tanD;
        const midT = nt + dTheta * 0.5;
        nx += ds * Math.cos(midT);
        ny += ds * Math.sin(midT);
        nt = wrapAngle(nt + dTheta);
        if (multiLevel) nl = costmap.resolveLevel(nx, ny, nl);
        if (!isStateSafe(nx, ny, nt, costmap, staticObstacles, minWallDist, nl)) {
          safe = false;
          break;
        }
      }
      if (!safe) continue;

      const switchPenalty = cur.parent && cur.dir !== prim.dir ? 3.5 : 0;
      const ng = cur.g + STEP_LEN * prim.costMul + switchPenalty;
      const key = stateKey(nx, ny, nt, gridW, nl, gridH);
      const prevG = gBest.get(key);
      if (prevG !== undefined && ng >= prevG) continue;

      gBest.set(key, ng);
      const h = evalH(nx, ny, nl);
      open.push({
        x: nx,
        y: ny,
        theta: nt,
        level: nl,
        dir: prim.dir,
        g: ng,
        f: ng + h * 1.15,
        parent: cur,
      });
    }
  }

  // Return partial recovery path if it moved meaningfully toward the goal
  if (
    bestPartial !== startNode &&
    (bestPartialDist < startH - 1.5 || Math.hypot(bestPartial.x - start.x, bestPartial.y - start.y) > 2.5)
  ) {
    return reconstructPath(bestPartial);
  }
  return [];
}

function reconstructPath(node) {
  const path = [];
  let cur = node;
  while (cur) {
    path.push({ x: cur.x, y: cur.y, theta: cur.theta, dir: cur.dir });
    cur = cur.parent;
  }
  path.reverse();
  return path;
}
