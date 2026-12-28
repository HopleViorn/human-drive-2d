import { clamp } from '../core/math.js';
import { VEHICLE_PARAMS, RULE_GEOMETRY } from '../core/presets.js';

function smoothstep(edge0, edge1, x) {
  const t = clamp((x - edge0) / (edge1 - edge0), 0, 1);
  return t * t * (3 - 2 * t);
}

function isInOpenZone(costmap, x, y, level = 0) {
  if (!costmap || !costmap.isOpenZone) return false;
  const lv = level > 0 && (costmap.numLevels || 1) > 1 ? 1 : 0;
  const gx = clamp(Math.floor(x / costmap.cellSize), 0, costmap.gridW - 1);
  const gy = clamp(Math.floor(y / costmap.cellSize), 0, costmap.gridH - 1);
  const ls = costmap.layerSize || costmap.gridW * costmap.gridH;
  return costmap.isOpenZone[lv * ls + gy * costmap.gridW + gx] === 1;
}

export function preparePredictedObstacles(allObstacles, patienceRelief = 0, egoState = null, costmap = null, ruleCtx = null, perceivedPedestrians = null) {
  const egoFx = egoState ? Math.cos(egoState.theta) : 1;
  const egoFy = egoState ? Math.sin(egoState.theta) : 0;
  const egoLevel = egoState ? (egoState.level || 0) : 0;
  const egoZ = egoState ? (egoState.z !== undefined ? egoState.z : egoLevel) : 0;
  const elevSep = RULE_GEOMETRY.elevationSep;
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
      const oz = o.z !== undefined ? o.z : (o.level || 0);
      if (Math.abs(oz - egoZ) >= elevSep) continue;
      const dx = o.x - egoState.x;
      const dy = o.y - egoState.y;
      const d2 = dx * dx + dy * dy;
      if (d2 <= 42 * 42) {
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
  const egoInOpen = egoState ? isInOpenZone(costmap, egoState.x, egoState.y, egoLevel) : false;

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
    let isStationary = Boolean(o.isStalled || o.v < RULE_GEOMETRY.stationarySpeedThresh);
    if (egoState && !o.isPhantom) {
      const dx = o.x - egoState.x;
      const dy = o.y - egoState.y;
      const along = dx * egoFx + dy * egoFy;
      const rightDot = dx * egoRx + dy * egoRy;
      const cosRel = egoFx * cos + egoFy * sin;
      const headingDot = Math.abs(cosRel);
      const mov = clamp(o.v / 1.0, 0, 1);
      isStationary = o.v < RULE_GEOMETRY.stationarySpeedThresh && (o.observedStationarySec >= RULE_GEOMETRY.stationaryBlockSec || Boolean(o.isStalled));
      isCrossing = headingDot < 0.78;
      isOncoming = cosRel < -0.55;
      isSameDir = cosRel > 0.72;
      isRearFollower = isSameDir && along < -3.8 && Math.abs(rightDot) < 2.3;

      // C1 smoothstep parallel-lane envelope transition (preserves stopped side-by-side queuing!)
      const alignFactor = smoothstep(0.68, 0.88, cosRel);
      const latFactor = smoothstep(1.90, 2.60, Math.abs(rightDot));
      const parallelBlend = alignFactor * latFactor;
      const targetLatMul = 0.48 + 0.18 * smoothstep(0.8, 2.0, o.v);
      latMul = 1.0 + (targetLatMul - 1.0) * parallelBlend;
      isParallelAdj = parallelBlend > 0.5;

      const obsInOpen = isInOpenZone(costmap, o.x, o.y, o.level ?? egoLevel);
      isOncomingIntruder = Boolean(
        !isStationary &&
          isOncoming &&
          along > -1.0 &&
          Math.abs(rightDot) < 3.4 &&
          costmap &&
          costmap.isWrongWay(o.x, o.y, o.theta, o.level ?? egoLevel)
      );

      if (!isStationary && isOncoming && along > 0 && Math.abs(rightDot) < 5.0 && (obsInOpen || egoInOpen || (ruleCtx && !ruleCtx.allowOncomingBorrow))) {
        if (o.v > 0.8 || egoState.v > 3.5) {
          headOnClosing = true;
        }
      }

      // Single source of truth: consume ruleCtx.obstaclePriorities directly when provided
      if (ruleCtx && ruleCtx.obstaclePriorities) {
        const pr = ruleCtx.obstaclePriorities.get(o.id);
        if (pr) {
          priorityMul = pr.priorityMul;
          extraFront = pr.extraFront || 0;
        }
      } else if (!isStationary && o.v > 0.8) {
        // Minimal kinematic fallback for standalone DSF callers without evaluateTrafficRules
        if (rightDot > 1.2 && along > -1.2 && isCrossing) {
          priorityMul = Math.max(priorityMul, 1.48);
        } else if (obsInOpen && !egoInOpen) {
          priorityMul = Math.max(priorityMul, 1.48);
        } else if (egoInOpen && !obsInOpen && o.v < 2.0) {
          priorityMul = Math.min(priorityMul, 0.80);
        }
      }
    }

    const mov = clamp(o.v / 1.0, 0, 1);
    const stoppedTrim = isParallelAdj ? 1.0 - clamp(o.v / 1.5, 0, 1) : 0;
    const baseFront = 2.85 + mov * (0.75 + 0.82 * o.v) - stoppedTrim * 0.65;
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
      isStalled: isStationary,
      mov,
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
      lBack: (2.65 + 0.18 * o.v - stoppedTrim * 0.25) * relief,
      wLat: (1.90 + 0.18 * mov + 0.08 * o.v) * relief * latMul,
    };
  }

  // Separate top-8 quota for active/crossing roadway pedestrians (pure sidewalk walkers excluded)
  if (egoZ < elevSep && perceivedPedestrians && perceivedPedestrians.length > 0 && egoState) {
    const peds = [];
    for (let i = 0; i < perceivedPedestrians.length; i++) {
      const p = perceivedPedestrians[i];
      const isCrossing = p.pedState === 2;
      const onRoad = Boolean(costmap && costmap.isWalkableWorld(p.x, p.y));
      if (!isCrossing && !onRoad) continue;
      const dx = p.x - egoState.x;
      const dy = p.y - egoState.y;
      const d2 = dx * dx + dy * dy;
      if (d2 > 28 * 28) continue;
      const along = dx * egoFx + dy * egoFy;
      if (along < -2.5) continue;
      peds.push({ p, d2 });
    }
    if (peds.length > 8) {
      peds.sort((a, b) => a.d2 - b.d2);
      peds.length = 8;
    }
    for (let i = 0; i < peds.length; i++) {
      const p = peds[i].p;
      const th = p.theta !== undefined ? p.theta : Math.atan2(p.vy || 0, p.vx || 0);
      const pv = p.v !== undefined ? p.v : Math.hypot(p.vx || 0, p.vy || 0);
      result.push({
        id: p.id,
        x: p.x,
        y: p.y,
        theta: th,
        v: pv,
        vx: p.vx || 0,
        vy: p.vy || 0,
        circleOffset: 0,
        circleRadius: p.circleRadius !== undefined ? p.circleRadius : 0.32,
        isStalled: false,
        isPedestrian: true,
        isPhantom: false,
        priorityMul: 1.85,
        cos: Math.cos(th),
        sin: Math.sin(th),
        lFront: 1.3 + 0.55 * pv,
        lBack: 0.85,
        wLat: 1.0,
      });
    }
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
    if (o.isPedestrian) {
      const pox = o.x + o.vx * tFuture;
      const poy = o.y + o.vy * tFuture;
      const pdx = egoX - pox;
      const pdy = egoY - poy;
      if (pdx * pdx + pdy * pdy > 144) continue;
      let qx = ex1 - pox;
      let qy = ey1 - poy;
      let minD2 = qx * qx + qy * qy;
      qx = ex2 - pox;
      qy = ey2 - poy;
      const cand2 = qx * qx + qy * qy;
      if (cand2 < minD2) minD2 = cand2;
      const dMin = Math.sqrt(minD2) - (egoRad + o.circleRadius);
      const timeWeight = Math.max(0.55, 1.35 - 0.22 * tFuture);
      const speedWeight = 1.0 + 0.18 * Math.abs(egoV);
      if (dMin < 0.45) {
        const pen = (5400 + (0.45 - dMin) * 2600) * timeWeight * speedWeight;
        totalCost += pen;
        hardCollision = true;
        dynamicRisk += pen;
        continue;
      }
      const softThresh = 1.35 * safetyScale;
      if (dMin < softThresh) {
        const p = softThresh - dMin;
        const pen = 560 * p * p * o.priorityMul;
        totalCost += pen;
        dynamicRisk += pen;
      }
      const pAlong = pdx * o.cos + pdy * o.sin;
      const pLat = -pdx * o.sin + pdy * o.cos;
      const pLAxis = (pAlong >= 0 ? o.lFront : o.lBack) * safetyScale;
      const pWAxis = o.wLat * safetyScale;
      const pnx = pAlong / (pLAxis > 0.7 ? pLAxis : 0.7);
      const pny = pLat / (pWAxis > 0.7 ? pWAxis : 0.7);
      const pr2 = pnx * pnx + pny * pny;
      if (pr2 < 6.0) {
        const risk = 85.0 * o.priorityMul * (0.65 + 0.1 * (egoV > 0 ? egoV : 0)) * Math.exp(-1.1 * pr2);
        totalCost += risk;
        dynamicRisk += risk;
      }
      continue;
    }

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
    const parSoftFactor =
      smoothstep(0.68, 0.85, egoCos * o.cos + egoSin * o.sin) *
      smoothstep(2.0, 2.55, Math.abs(lat));
    const targetParSoft = (o.v < 2.0 ? 0.68 : 0.92 * safetyScale);
    const softThresh = 1.25 * safetyScale + (targetParSoft - 1.25 * safetyScale) * parSoftFactor;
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
      const gain = (48.0 + 40.0 * (o.mov !== undefined ? o.mov : (o.isStalled ? 0 : 1))) * o.priorityMul;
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
