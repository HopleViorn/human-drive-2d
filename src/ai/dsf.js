import { clamp } from '../core/math.js';
import { VEHICLE_PARAMS } from '../core/presets.js';

function isInOpenZone(costmap, x, y) {
  if (!costmap || !costmap.isOpenZone) return false;
  const gx = clamp(Math.floor(x / costmap.cellSize), 0, costmap.gridW - 1);
  const gy = clamp(Math.floor(y / costmap.cellSize), 0, costmap.gridH - 1);
  return costmap.isOpenZone[gy * costmap.gridW + gx] === 1;
}

export function preparePredictedObstacles(allObstacles, patienceRelief = 0, egoState = null, costmap = null, ruleCtx = null) {
  const egoFx = egoState ? Math.cos(egoState.theta) : 1;
  const egoFy = egoState ? Math.sin(egoState.theta) : 0;
  let candidates = allObstacles;
  if (egoState) {
    const reals = [];
    const phantoms = [];
    for (let i = 0; i < allObstacles.length; i++) {
      const o = allObstacles[i];
      if (o.isPhantom) {
        phantoms.push(o);
        continue;
      }
      const dx = o.x - egoState.x;
      const dy = o.y - egoState.y;
      const d2 = dx * dx + dy * dy;
      if (d2 <= 36 * 36) {
        const along = dx * egoFx + dy * egoFy;
        const effD2 = along < -4.5 ? d2 * 6.0 : d2;
        reals.push({ o, effD2 });
      }
    }
    if (reals.length > 12) {
      reals.sort((a, b) => a.effD2 - b.effD2);
      reals.length = 12;
    }
    candidates = new Array(reals.length + Math.min(2, phantoms.length));
    let k = 0;
    for (let i = 0; i < reals.length; i++) candidates[k++] = reals[i].o;
    for (let i = 0; i < phantoms.length && i < 2; i++) candidates[k++] = phantoms[i];
  }

  // Right-hand normal in y-down coords: (-fy, fx)
  const egoRx = -egoFy;
  const egoRy = egoFx;
  const egoInOpen = egoState ? isInOpenZone(costmap, egoState.x, egoState.y) : false;

  const result = new Array(candidates.length);
  for (let i = 0; i < candidates.length; i++) {
    const o = candidates[i];
    const cos = Math.cos(o.theta);
    const sin = Math.sin(o.theta);
    const relief = o.isPhantom ? 1.0 : clamp(1.0 - patienceRelief * 0.28, 0.72, 1.0);

    let priorityMul = 1.0;
    let headOnClosing = false;
    let extraFront = 0;
    let latMul = 1.0;
    let isSameDir = false;
    let isParallelAdj = false;
    let isRearFollower = false;
    let isOncoming = false;
    let isCrossing = false;
    let isOncomingIntruder = false;
    if (egoState && !o.isPhantom && !o.isStalled) {
      const dx = o.x - egoState.x;
      const dy = o.y - egoState.y;
      const along = dx * egoFx + dy * egoFy;
      const rightDot = dx * egoRx + dy * egoRy;
      const cosRel = egoFx * cos + egoFy * sin;
      const headingDot = Math.abs(cosRel);
      isCrossing = headingDot < 0.78;
      isOncoming = cosRel < -0.55;
      const obsInOpen = isInOpenZone(costmap, o.x, o.y);
      isSameDir = cosRel > 0.72;
      isParallelAdj = cosRel > 0.80 && Math.abs(rightDot) > 2.25;
      isRearFollower = isSameDir && along < -3.8 && Math.abs(rightDot) < 2.3;
      isOncomingIntruder = Boolean(
        isOncoming &&
          along > -1.0 &&
          Math.abs(rightDot) < 3.4 &&
          costmap &&
          costmap.isWrongWay(o.x, o.y, o.theta)
      );

      if (isParallelAdj) {
        // Confident parallel-lane comfort (including stopped side-by-side red-light queuing!)
        latMul = o.v < 1.8 ? 0.48 : 0.66;
      }

      if (isOncoming && along > 0 && Math.abs(rightDot) < 5.0 && (obsInOpen || egoInOpen || (ruleCtx && !ruleCtx.allowOncomingBorrow))) {
        if (o.v > 0.8 || egoState.v > 3.5) {
          headOnClosing = true;
        }
      }

      if (ruleCtx && ruleCtx.egoApproachingRoundabout && ruleCtx.activeRoundabout) {
        const rb = ruleCtx.activeRoundabout;
        const dObs = Math.hypot(o.x - rb.x, o.y - rb.y);
        if (dObs > rb.islandRadius - 0.5 && dObs < rb.outerRadius + 1.5) {
          priorityMul = Math.max(priorityMul, 1.85);
          extraFront = Math.max(extraFront, 2.2);
        }
      } else if (ruleCtx && ruleCtx.egoInRoundabout && ruleCtx.activeRoundabout) {
        const rb = ruleCtx.activeRoundabout;
        const dObs = Math.hypot(o.x - rb.x, o.y - rb.y);
        if (dObs >= rb.outerRadius + 0.5) {
          priorityMul = Math.min(priorityMul, 0.78);
        }
      }

      if (ruleCtx && ruleCtx.egoInConflictBox && !obsInOpen) {
        priorityMul = Math.min(priorityMul, 0.72);
      }

      if (o.v > 0.8) {
        if (
          ((egoState.delta || 0) < -0.14 || (ruleCtx && ruleCtx.turnType === 'left')) &&
          isOncoming &&
          along > 0 &&
          along < 28 &&
          o.v > 1.2 &&
          o.turnSignal !== -1
        ) {
          // Left-turn yields to oncoming straight traffic
          priorityMul = Math.max(priorityMul, 1.80);
          extraFront = Math.max(extraFront, 2.0);
        } else if (ruleCtx && ruleCtx.turnType === 'right' && isCrossing && obsInOpen && o.v > 1.0) {
          // Right-turn yields to straight/circulating traffic inside junction
          priorityMul = Math.max(priorityMul, 1.55);
        } else if (
          ((rightDot > 1.2 && along > -1.2 && isCrossing && !(ruleCtx && ruleCtx.egoAtGreenLight && !obsInOpen)) ||
            (obsInOpen && !egoInOpen))
        ) {
          // Yield right-of-way to vehicle on our right or already inside the open junction
          priorityMul = Math.max(priorityMul, 1.48);
        } else if (egoInOpen && !obsInOpen && o.v < 2.0) {
          // Already inside junction; gently assert to break symmetric standoff
          priorityMul = Math.min(priorityMul, 0.80);
        } else if (along > 0.5 && rightDot < -1.5 && isCrossing && egoState.v > o.v + 1.0 && !obsInOpen) {
          priorityMul = Math.min(priorityMul, 0.92);
        }
      }
    }

    const trimStoppedParallel = isParallelAdj && o.v < 1.2;
    const baseFront = o.isStalled
      ? 2.9
      : trimStoppedParallel
        ? 2.6
        : !isSameDir && o.v < 0.8
          ? 2.75 + 1.88 * o.v
          : 3.6 + 0.82 * o.v;
    result[i] = {
      id: o.id,
      x: o.x,
      y: o.y,
      theta: o.theta,
      v: o.v,
      vx: o.vx,
      vy: o.vy,
      circleOffset: o.circleOffset !== undefined ? o.circleOffset : VEHICLE_PARAMS.circleOffset,
      circleRadius: o.circleRadius !== undefined ? o.circleRadius : VEHICLE_PARAMS.circleRadius,
      isStalled: o.isStalled,
      isPhantom: o.isPhantom,
      isSameDir,
      isParallelAdj,
      isRearFollower,
      isOncoming,
      isCrossing,
      isOncomingIntruder,
      weight: o.weight !== undefined ? o.weight : 1.0,
      cos,
      sin,
      relief,
      priorityMul,
      headOnClosing,
      lFront: (baseFront + extraFront) * relief,
      lBack: (o.isStalled ? 2.7 : trimStoppedParallel ? 2.4 : 2.65 + 0.18 * o.v) * relief,
      wLat: (o.isStalled ? 1.85 : 2.08 + 0.08 * o.v) * relief * latMul,
    };
  }
  return result;
}

export function evaluateDsfAtStep(
  egoX,
  egoY,
  egoTheta,
  egoV,
  preparedObstacles,
  tFuture,
  safetyScale = 1.0,
  out = null,
  egoCosIn = undefined,
  egoSinIn = undefined
) {
  let totalCost = 0;
  let hardCollision = false;
  let phantomHit = 0;
  let dynamicRisk = 0;

  const egoCos = egoCosIn === undefined ? Math.cos(egoTheta) : egoCosIn;
  const egoSin = egoSinIn === undefined ? Math.sin(egoTheta) : egoSinIn;
  const egoOff = VEHICLE_PARAMS.circleOffset;
  const egoRad = VEHICLE_PARAMS.circleRadius;
  const ex1 = egoX + egoCos * egoOff;
  const ey1 = egoY + egoSin * egoOff;
  const ex2 = egoX - egoCos * egoOff;
  const ey2 = egoY - egoSin * egoOff;

  for (let i = 0; i < preparedObstacles.length; i++) {
    const o = preparedObstacles[i];
    let damp = o.isPhantom ? (tFuture < 1.55 ? tFuture : 1.55) : o.isStalled ? 0 : tFuture;
    if (o.isOncomingIntruder && egoV < 2.4 && tFuture > 1.05) {
      const vFrac = clamp(Math.max(0, egoV) / 2.4, 0, 1);
      damp = 1.05 + (tFuture - 1.05) * (0.18 + 0.82 * vFrac);
    }
    const vScale =
      o.isRearFollower && egoV >= -0.05 && o.v > 0.05
        ? Math.min(1.0, Math.max(0, egoV) / o.v)
        : 1.0;
    const ox = o.x + o.vx * damp * vScale;
    const oy = o.y + o.vy * damp * vScale;

    const dx = egoX - ox;
    const dy = egoY - oy;
    if (dx * dx + dy * dy > 324) continue;

    const along = dx * o.cos + dy * o.sin;
    const lat = -dx * o.sin + dy * o.cos;

    if (o.isPhantom) {
      const lAxis = Math.max(2.0, o.lFront * 1.25 * safetyScale);
      const wAxis = Math.max(2.2, (o.wLat + 2.2) * safetyScale);
      const nx = along >= 0 ? along / lAxis : along / (o.lBack * 1.1);
      // Flat lateral plateau so shifting sideways in-lane never reduces phantom risk
      const flatLat = Math.max(0, Math.abs(lat) - 4.8);
      const ny = flatLat / wAxis;
      const r2 = nx * nx + ny * ny;
      if (r2 < 5.5) {
        const excessV = egoV > 3.6 ? egoV - 3.6 : 0;
        const speedMul = 0.04 + 0.26 * excessV * excessV;
        const risk = 72.0 * o.weight * Math.exp(-0.75 * r2) * speedMul;
        totalCost += risk;
        phantomHit += risk;
      }
      continue;
    }

    // Inline 2-circle minimum separation (zero allocation!)
    const oOff = o.circleOffset;
    const oRad = o.circleRadius;
    const bx1 = ox + o.cos * oOff;
    const by1 = oy + o.sin * oOff;
    const bx2 = ox - o.cos * oOff;
    const by2 = oy - o.sin * oOff;

    let d1x = ex1 - bx1;
    let d1y = ey1 - by1;
    let minD2 = d1x * d1x + d1y * d1y;
    d1x = ex1 - bx2;
    d1y = ey1 - by2;
    let cand = d1x * d1x + d1y * d1y;
    if (cand < minD2) minD2 = cand;
    d1x = ex2 - bx1;
    d1y = ey2 - by1;
    cand = d1x * d1x + d1y * d1y;
    if (cand < minD2) minD2 = cand;
    d1x = ex2 - bx2;
    d1y = ey2 - by2;
    cand = d1x * d1x + d1y * d1y;
    if (cand < minD2) minD2 = cand;

    const dMin = Math.sqrt(minD2) - (egoRad + oRad);
    if (dMin < 0.5) {
      const timeWeight = Math.max(0.55, 1.35 - 0.22 * tFuture);
      const speedWeight = 1.0 + 0.18 * Math.abs(egoV);
      const pen = (4800 + (0.5 - dMin) * 2400) * timeWeight * speedWeight;
      totalCost += pen;
      hardCollision = true;
      dynamicRisk += pen;
      continue;
    }
    const softThresh =
      o.isParallelAdj && Math.abs(lat) > 2.30 && egoCos * o.cos + egoSin * o.sin > 0.75
        ? o.v < 2.0
          ? 0.68
          : 0.92 * safetyScale
        : 1.25 * safetyScale;
    if (dMin < softThresh) {
      const p = softThresh - dMin;
      const pen = 520 * p * p * o.priorityMul;
      totalCost += pen;
      dynamicRisk += pen;
    }

    // Keep-right symmetry breaker on head-on closing encounters
    if (o.headOnClosing && lat > -0.4 && lat < 3.6 && along > 0 && along < 12) {
      totalCost += 34.0 * Math.exp(-0.22 * along);
    }

    // Anisotropic elliptical/teardrop Driving Safety Field (stretches with closing speed)
    const egoPosV = egoV > 0 ? egoV : 0;
    // Same-direction longitudinal IDM-like car-following envelope (neat queues & platoons!)
    if (
      o.isSameDir &&
      !o.isStalled &&
      along < -1.0 &&
      along > -26.0 &&
      Math.abs(lat) < 2.08 &&
      egoCos * o.cos + egoSin * o.sin > 0.65
    ) {
      const gap = -along - 4.4;
      const latW = Math.exp(-0.65 * lat * lat);
      const vSafe = Math.max(0, o.v + (gap - 2.5) / 1.25);
      if (egoPosV > vSafe) {
        const ex = egoPosV - vSafe;
        const fc = 15.0 * ex * ex * latW;
        totalCost += fc;
        dynamicRisk += fc;
      }
      if (gap < 2.6) {
        const dg = 2.6 - Math.max(0, gap);
        const closePen = 26.0 * dg * dg * latW;
        totalCost += closePen;
        dynamicRisk += closePen;
      }
    }

    const lAxis = (along >= 0 ? o.lFront + 0.24 * egoPosV : o.lBack) * safetyScale;
    const wAxis = o.wLat * safetyScale;
    const nx = along / (lAxis > 1.2 ? lAxis : 1.2);
    const ny = lat / (wAxis > 1.0 ? wAxis : 1.0);
    const r2 = nx * nx + ny * ny;
    if (r2 < 6.8) {
      const speedFactor = 0.65 + 0.1 * egoPosV;
      const gain = (o.isStalled ? 48.0 : 88.0) * o.priorityMul;
      const risk = gain * speedFactor * Math.exp(-1.05 * r2);
      totalCost += risk;
      dynamicRisk += risk;
    }
  }

  if (out) {
    out.cost = totalCost;
    out.hardCollision = hardCollision;
    out.phantomHit = phantomHit;
    out.dynamicRisk = dynamicRisk;
    return out;
  }
  return { cost: totalCost, hardCollision, phantomHit, dynamicRisk };
}

export function computeDsfGridForRender(worldWidth, worldHeight, step, perceivedObstacles, safetyScale = 1.0) {
  const cols = Math.floor(worldWidth / step);
  const rows = Math.floor(worldHeight / step);
  const values = new Float32Array(cols * rows);
  const prepared = preparePredictedObstacles(perceivedObstacles, 0);

  for (let gy = 0; gy < rows; gy++) {
    const wy = (gy + 0.5) * step;
    for (let gx = 0; gx < cols; gx++) {
      const wx = (gx + 0.5) * step;
      let val = 0;
      for (let i = 0; i < prepared.length; i++) {
        const o = prepared[i];
        const dx = wx - o.x;
        const dy = wy - o.y;
        if (dx * dx + dy * dy > 196) continue;
        const along = dx * o.cos + dy * o.sin;
        const lat = -dx * o.sin + dy * o.cos;
        const lAxis = (along >= 0 ? o.lFront : o.lBack) * safetyScale;
        const wAxis = (o.isPhantom ? o.wLat + 0.7 : o.wLat) * safetyScale;
        const nx = along / Math.max(1.2, lAxis);
        const ny = lat / Math.max(1.0, wAxis);
        const r2 = nx * nx + ny * ny;
        if (r2 < 5.0) {
          const w = o.isPhantom ? 0.55 * o.weight : o.isStalled ? 0.85 : 1.0;
          val += w * Math.exp(-1.15 * r2);
        }
      }
      values[gy * cols + gx] = clamp(val, 0, 1.35);
    }
  }
  return { cols, rows, step, values };
}
