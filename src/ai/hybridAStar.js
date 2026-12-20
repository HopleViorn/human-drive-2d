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

function stateKey(x, y, theta, gridW) {
  const gx = Math.floor(x / CELL_RES);
  const gy = Math.floor(y / CELL_RES);
  let bin = Math.floor(((wrapAngle(theta) + Math.PI) / (Math.PI * 2)) * HEADING_BINS);
  bin = clamp(bin, 0, HEADING_BINS - 1);
  return (gy * gridW + gx) * HEADING_BINS + bin;
}

function isStateSafe(x, y, theta, costmap, staticObstacles) {
  const wd = costmap.sampleWallDist(x, y);
  if (wd < 1.15) return false;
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

export function planHybridAStar(start, goal, costmap, staticObstacles = [], maxExpansions = 1800, wheelbase = VEHICLE_PARAMS.wheelbase) {
  const gridW = Math.ceil(costmap.worldWidth / CELL_RES);
  const open = new BinaryHeap();
  const gBest = new Map();

  const startNode = {
    x: start.x,
    y: start.y,
    theta: start.theta,
    dir: 1,
    g: 0,
    f: Math.hypot(goal.x - start.x, goal.y - start.y),
    parent: null,
  };
  open.push(startNode);
  gBest.set(stateKey(start.x, start.y, start.theta, gridW), 0);

  let bestPartial = startNode;
  let bestPartialDist = Math.hypot(goal.x - start.x, goal.y - start.y);
  let expansions = 0;

  while (open.size > 0 && expansions < maxExpansions) {
    const cur = open.pop();
    expansions++;

    const dGoal = Math.hypot(goal.x - cur.x, goal.y - cur.y);
    if (dGoal < bestPartialDist) {
      bestPartialDist = dGoal;
      bestPartial = cur;
    }
    if (dGoal < 3.6) {
      return reconstructPath(cur);
    }

    for (let p = 0; p < PRIMITIVES.length; p++) {
      const prim = PRIMITIVES[p];
      const tanD = Math.tan(prim.steer);
      const subSteps = 2;
      const ds = (STEP_LEN / subSteps) * prim.dir;
      let nx = cur.x;
      let ny = cur.y;
      let nt = cur.theta;
      let safe = true;

      for (let s = 0; s < subSteps; s++) {
        const dTheta = (ds / wheelbase) * tanD;
        const midT = nt + dTheta * 0.5;
        nx += ds * Math.cos(midT);
        ny += ds * Math.sin(midT);
        nt = wrapAngle(nt + dTheta);
        if (!isStateSafe(nx, ny, nt, costmap, staticObstacles)) {
          safe = false;
          break;
        }
      }
      if (!safe) continue;

      const switchPenalty = cur.parent && cur.dir !== prim.dir ? 3.5 : 0;
      const ng = cur.g + STEP_LEN * prim.costMul + switchPenalty;
      const key = stateKey(nx, ny, nt, gridW);
      const prevG = gBest.get(key);
      if (prevG !== undefined && ng >= prevG) continue;

      gBest.set(key, ng);
      const h = Math.hypot(goal.x - nx, goal.y - ny);
      open.push({
        x: nx,
        y: ny,
        theta: nt,
        dir: prim.dir,
        g: ng,
        f: ng + h * 1.15,
        parent: cur,
      });
    }
  }

  // Return partial recovery path if it moved meaningfully toward the goal
  if (bestPartial !== startNode && Math.hypot(bestPartial.x - start.x, bestPartial.y - start.y) > 2.0) {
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
