import { clamp, getTrailerPose, sampleBodyWallClearance, twoCircleMinDist, vehicleObbIntersect, wrapAngle } from '../core/math.js';
import { VEHICLE_PARAMS } from '../core/presets.js';
import { SOLID_BIT_YELLOW, SOLID_BIT_GORE } from '../map/costmap.js';
import { stepTrailerHeading } from '../sim/vehicle.js';

const CELL_RES = 1.5;
const HEADING_BINS = 24;
const TRAILER_BINS = 8;
const STEP_LEN = 2.2;
const PRIMITIVE_SPECS = [
  { dir: 1, steerSign: -1, costMul: 1.15 },
  { dir: 1, steerSign: 0, costMul: 1.0 },
  { dir: 1, steerSign: 1, costMul: 1.15 },
  { dir: -1, steerSign: -1, costMul: 2.35 },
  { dir: -1, steerSign: 0, costMul: 2.0 },
  { dir: -1, steerSign: 1, costMul: 2.35 },
];

const _hyTrailerPose = { x: 0, y: 0, theta: 0, length: 0, width: 0 };

function stateKey(x, y, theta, gridW, level = 0, gridH = 0, trailerBin = -1) {
  const gx = Math.floor(x / CELL_RES);
  const gy = Math.floor(y / CELL_RES);
  let bin = Math.floor(((wrapAngle(theta) + Math.PI) / (Math.PI * 2)) * HEADING_BINS);
  bin = clamp(bin, 0, HEADING_BINS - 1);
  const base = (level * gridH * gridW + gy * gridW + gx) * HEADING_BINS + bin;
  return trailerBin >= 0 ? base * TRAILER_BINS + trailerBin : base;
}

function articulationBin(trailerTheta, theta, limit) {
  const bin = Math.floor((wrapAngle(trailerTheta - theta) / limit + 1) * TRAILER_BINS * 0.5);
  return clamp(bin, 0, TRAILER_BINS - 1);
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
  const startSpec = start.vehicleParams || null;
  const inlineSpec =
    !startSpec &&
    (start.trailer || start.hitchOffset !== undefined || start.bodyCircleCount !== undefined || start.vehicleTypeId !== undefined)
      ? start
      : null;
  const spec = startSpec || inlineSpec || VEHICLE_PARAMS;
  const pickS = (key, def) => {
    if (startSpec && startSpec[key] !== undefined) return startSpec[key];
    if (start[key] !== undefined) return start[key];
    if (spec[key] !== undefined) return spec[key];
    return def;
  };
  const hasTrailerSpec = Boolean(spec.trailer) && start.hasTrailer !== false;
  let bodyCount = pickS('bodyCircleCount', undefined);
  if (bodyCount === undefined) {
    const totalCount = pickS('circleCount', undefined);
    const trC = hasTrailerSpec ? (spec.trailer.circleCount ?? 1) : 0;
    bodyCount = totalCount !== undefined ? Math.max(1, totalCount - trC) : 2;
  }
  const complex = Boolean(
    hasTrailerSpec || bodyCount > 2 || (pickS('circleCount', 0) || 0) > 2 || pickS('length', 4.4) > 5.0
  );
  const effectiveWb =
    (startSpec && startSpec.wheelbase) ||
    (inlineSpec && inlineSpec.wheelbase) ||
    wheelbase ||
    spec.wheelbase ||
    VEHICLE_PARAMS.wheelbase;
  const maxSteer = spec.maxSteer ?? VEHICLE_PARAMS.maxSteer;
  const maxArt = spec.maxArticulation ?? Math.PI * 0.75;
  const steerMag = Math.min(maxSteer, Math.max(0.52, maxSteer * 0.9));
  const primitives = PRIMITIVE_SPECS.map((ps) => ({
    dir: ps.dir,
    steer: ps.steerSign * steerMag,
    costMul: ps.costMul,
  }));

  const egoProxy = {
    x: start.x,
    y: start.y,
    theta: start.theta,
    trailerTheta: hasTrailerSpec ? (start.trailerTheta !== undefined ? start.trailerTheta : start.theta) : start.theta,
    vehicleParams: spec,
    hasTrailer: hasTrailerSpec,
    length: pickS('length', VEHICLE_PARAMS.length),
    width: pickS('width', VEHICLE_PARAMS.width),
    circleOffset: pickS('circleOffset', VEHICLE_PARAMS.circleOffset),
    circleRadius: pickS('circleRadius', VEHICLE_PARAMS.circleRadius),
    bodyCircleCount: bodyCount,
    circleCount: pickS('circleCount', bodyCount),
  };
  const legacyProxy = {
    x: start.x,
    y: start.y,
    theta: start.theta,
    circleOffset: VEHICLE_PARAMS.circleOffset,
    circleRadius: VEHICLE_PARAMS.circleRadius,
  };

  const hasLargeObstacle = staticObstacles.some((o) => o.hasTrailer || o.vehicleParams?.trailer || (o.length ?? 0) > 5.0);
  let obsProxies = null;
  if (complex || hasLargeObstacle) {
    obsProxies = new Array(staticObstacles.length);
    for (let i = 0; i < staticObstacles.length; i++) {
      const o = staticObstacles[i];
      if (o && o.vehicleParams) {
        obsProxies[i] = o;
        continue;
      }
      const vp = o && (o.trailer || o.hitchOffset !== undefined || o.bodyCircleCount !== undefined) ? o : null;
      obsProxies[i] = {
        x: o.x,
        y: o.y,
        theta: o.theta,
        level: o.level,
        z: o.z,
        trailerTheta: o.trailerTheta,
        vehicleParams: vp,
        hasTrailer: vp ? o.hasTrailer !== false : false,
        length: o.length ?? 4.4,
        width: o.width ?? 1.9,
        circleOffset: o.circleOffset ?? VEHICLE_PARAMS.circleOffset,
        circleRadius: o.circleRadius ?? VEHICLE_PARAMS.circleRadius,
        bodyCircleCount: o.bodyCircleCount,
      };
    }
  }

  const gridW = Math.ceil(costmap.worldWidth / CELL_RES);
  const gridH = Math.ceil(costmap.worldHeight / CELL_RES);
  const startLevel = start.level || 0;
  const multiLevel = (costmap.numLevels || 1) > 1;
  const open = new BinaryHeap();
  const gBest = new Map();

  const startWd = costmap.sampleWallDist(start.x, start.y, startLevel);
  const minWallDist = startWd < 1.25 ? Math.max(0.75, startWd - 0.12) : 1.15;
  let guardYellowAndWrongWay = false;
  if (typeof costmap.sampleLaneInfo === 'function') {
    const startLane = {};
    costmap.sampleLaneInfo(start.x, start.y, start.theta, startLane, undefined, undefined, startLevel);
    if (
      startLane.onRoad &&
      !startLane.isOneWay &&
      (startLane.laneCount || 1) >= 2 &&
      startLane.signedOff * startLane.desiredSign >= -0.15
    ) {
      guardYellowAndWrongWay = true;
    }
  }
  const hasSolidBarrierFn = typeof costmap.sampleSolidBarrier === 'function';
  const hasWrongWayFn = typeof costmap.isWrongWay === 'function';
  const isStateSafe = (x, y, theta, trailerTheta, level) => {
    const wd = costmap.sampleWallDist(x, y, level);
    if (wd < minWallDist) return false;
    egoProxy.x = x;
    egoProxy.y = y;
    egoProxy.theta = theta;
    egoProxy.trailerTheta = trailerTheta;
    if (complex) {
      if (sampleBodyWallClearance(costmap, x, y, Math.cos(theta), Math.sin(theta),
        egoProxy.length * 0.5, egoProxy.width * 0.5, level, wd) < 0.2) return false;
      if (hasTrailerSpec) {
        const tr = getTrailerPose(egoProxy, _hyTrailerPose);
        if (sampleBodyWallClearance(costmap, tr.x, tr.y, Math.cos(tr.theta), Math.sin(tr.theta),
          tr.length * 0.5, tr.width * 0.5, level) < 0.2) return false;
      }
    }
    if (obsProxies) {
      const z = multiLevel ? costmap.sampleElevation?.(x, y, level) ?? level : 0;
      for (let i = 0; i < obsProxies.length; i++) {
        const o = obsProxies[i];
        if (Math.abs((o.z ?? o.level ?? startLevel) - z) >= 0.5) continue;
        const dx = o.x - x;
        const dy = o.y - y;
        if (dx * dx + dy * dy > 900) continue;
        if (!complex && !o.vehicleParams?.trailer && o.length <= 5.0) {
          if (twoCircleMinDist(egoProxy, o) < 0.72) return false;
        } else if (vehicleObbIntersect(egoProxy, o, 0.08)) return false;
      }
    } else {
      legacyProxy.x = x;
      legacyProxy.y = y;
      legacyProxy.theta = theta;
      for (let i = 0; i < staticObstacles.length; i++) {
        if (twoCircleMinDist(legacyProxy, staticObstacles[i]) < 0.72) return false;
      }
    }
    return true;
  };

  const evalH = (x, y, lv) => {
    if (flowField && flowField.sampleDist) {
      const fd = flowField.sampleDist(x, y, lv);
      if (Number.isFinite(fd) && fd < 1e5) return fd;
    }
    return Math.hypot(goal.x - x, goal.y - y);
  };
  const startH = evalH(start.x, start.y, startLevel);
  const startTrailer = hasTrailerSpec ? egoProxy.trailerTheta : start.theta;

  const startNode = {
    x: start.x,
    y: start.y,
    theta: start.theta,
    trailerTheta: startTrailer,
    level: startLevel,
    dir: 1,
    g: 0,
    f: startH,
    parent: null,
  };
  open.push(startNode);
  const startBin = hasTrailerSpec ? articulationBin(startTrailer, start.theta, maxArt) : -1;
  gBest.set(stateKey(start.x, start.y, start.theta, gridW, startLevel, gridH, startBin), 0);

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

    for (let p = 0; p < primitives.length; p++) {
      const prim = primitives[p];
      const steer = clamp(prim.steer, -maxSteer, maxSteer);
      const tanD = Math.tan(steer);
      const subSteps = 3;
      const ds = (STEP_LEN / subSteps) * prim.dir;
      let nx = cur.x;
      let ny = cur.y;
      let nt = cur.theta;
      let nTrailer = cur.trailerTheta !== undefined ? cur.trailerTheta : cur.theta;
      let nl = cur.level;
      let safe = true;

      for (let s = 0; s < subSteps; s++) {
        const dTheta = (ds / effectiveWb) * tanD;
        const midT = nt + dTheta * 0.5;
        nx += ds * Math.cos(midT);
        ny += ds * Math.sin(midT);
        const nextT = wrapAngle(nt + dTheta);
        if (hasTrailerSpec) {
          const candTrailer = stepTrailerHeading(spec, nt, midT, nextT, nTrailer, ds, dTheta, 1, false);
          if (Math.abs(wrapAngle(nextT - candTrailer)) > maxArt * 0.96) {
            safe = false;
            break;
          }
          nTrailer = candTrailer;
        } else {
          nTrailer = nextT;
        }
        nt = nextT;
        if (multiLevel) nl = costmap.resolveLevel(nx, ny, nl);
        if (!isStateSafe(nx, ny, nt, nTrailer, nl)) {
          safe = false;
          break;
        }
      }
      if (!safe) continue;

      let barrierPenalty = 0;
      if (guardYellowAndWrongWay) {
        if (hasSolidBarrierFn) {
          const sb = costmap.sampleSolidBarrier(nx, ny, nl);
          if (sb && (sb.mask & (SOLID_BIT_YELLOW | SOLID_BIT_GORE)) !== 0) {
            barrierPenalty += 45.0;
          }
        }
        if (hasWrongWayFn && costmap.isWrongWay(nx, ny, nt, nl)) {
          barrierPenalty += 35.0;
        }
      }

      const switchPenalty = cur.parent && cur.dir !== prim.dir ? 3.5 : 0;
      const ng = cur.g + STEP_LEN * prim.costMul + switchPenalty + barrierPenalty;
      const trBin = hasTrailerSpec ? articulationBin(nTrailer, nt, maxArt) : -1;
      const key = stateKey(nx, ny, nt, gridW, nl, gridH, trBin);
      const prevG = gBest.get(key);
      if (prevG !== undefined && ng >= prevG) continue;

      gBest.set(key, ng);
      const h = evalH(nx, ny, nl);
      open.push({
        x: nx,
        y: ny,
        theta: nt,
        trailerTheta: nTrailer,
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
    path.push({ x: cur.x, y: cur.y, theta: cur.theta, trailerTheta: cur.trailerTheta, dir: cur.dir });
    cur = cur.parent;
  }
  path.reverse();
  return path;
}
