import { clamp, MAX_VEHICLE_CIRCLES, vehicleObbIntersect, wrapAngle, writeVehicleCircles } from '../core/math.js';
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

const _egoCircles = new Float64Array(MAX_VEHICLE_CIRCLES * 3);
const _obsCircles = new Float64Array(MAX_VEHICLE_CIRCLES * 3);
const _trailerForecast = { x: 0, y: 0, theta: 0, tractorTheta: 0, cos: 1, sin: 0, rearExtent: 0 };
const _egoBox = { x: 0, y: 0, theta: 0, length: 0, width: 0, vehicleParams: null, hasTrailer: false, trailerTheta: 0 };
const _obsBox = { ..._egoBox };

function forecastTrailer(obs, elapsed, out) {
  const heading = obs.theta + obs.yawRate * elapsed;
  const gamma = clamp(wrapAngle(obs.trTheta + obs.trYawRate * elapsed - heading), -obs.maxArticulation, obs.maxArticulation);
  const angle = heading + gamma;
  out.theta = angle;
  out.tractorTheta = heading;
  out.cos = Math.cos(angle);
  out.sin = Math.sin(angle);
  const hx = obs.hitchOffset * Math.cos(heading);
  const hy = obs.hitchOffset * Math.sin(heading);
  out.x = hx - obs.trailerCenterOffset * out.cos;
  out.y = hy - obs.trailerCenterOffset * out.sin;
  const c = out.cos * obs.cos + out.sin * obs.sin;
  const s = out.sin * obs.cos - out.cos * obs.sin;
  out.rearExtent = Math.max(obs.length * 0.5,
    -(out.x * obs.cos + out.y * obs.sin) + Math.abs(c) * obs.trLength * 0.5 + Math.abs(s) * obs.trWidth * 0.5);
  return out;
}

export function cacheTrailerForecasts(obstacles, dt, steps) {
  for (let i = 0; i < obstacles.length; i++) {
    const o = obstacles[i];
    if (!o.hasTrailer || o.isRearFollower || o.isOncomingIntruder) continue;
    o.trailerForecasts = Array.from({ length: o.isStalled ? 1 : steps }, (_, t) =>
      forecastTrailer(o, o.isStalled ? 0 : (t + 1) * dt, {}));
  }
}

function twoPairDistanceSq(ax, ay, bx, by, cx, cy, dx, dy) {
  const p = (ax - cx) ** 2 + (ay - cy) ** 2;
  const q = (ax - dx) ** 2 + (ay - dy) ** 2;
  const r = (bx - cx) ** 2 + (by - cy) ** 2;
  const s = (bx - dx) ** 2 + (by - dy) ** 2;
  return Math.min(p, q, r, s);
}

function readObstacleGeom(o) {
  const vpRaw = o.vehicleParams || null;
  const src = vpRaw || o;
  const pick = (key, def) => o[key] ?? src[key] ?? def;
  const trailer =
    o.hasTrailer === false || src.hasTrailer === false
      ? null
      : (vpRaw ? vpRaw.trailer : null) || o.trailerSpec || o.trailer || null;
  const hasTrailer = Boolean(trailer);
  const trCircleCount = hasTrailer ? (trailer.circleCount ?? 1) : 0;
  let bodyCount = pick('bodyCircleCount', undefined);
  if (bodyCount === undefined) {
    const totalCount = pick('circleCount', undefined);
    bodyCount = totalCount !== undefined ? Math.max(1, totalCount - trCircleCount) : 2;
  }
  if (bodyCount < 1) bodyCount = 1;
  if (bodyCount > 4) bodyCount = 4;
  const bodyOffset = pick('circleOffset', VEHICLE_PARAMS.circleOffset);
  const bodyRadius = pick('circleRadius', VEHICLE_PARAMS.circleRadius);
  const length = pick('length', VEHICLE_PARAMS.length);
  const width = pick('width', VEHICLE_PARAMS.width);
  const hitchOffset = pick('hitchOffset', 0);
  const trailerCenterOffset = pick('trailerCenterOffset', 0);
  const maxArticulation = pick('maxArticulation', Math.PI * 0.75);
  let trCount = 0;
  let trOffset = 0;
  let trRadius = 0;
  if (hasTrailer) {
    trCount = clamp(trailer.circleCount ?? 1, 1, MAX_VEHICLE_CIRCLES - bodyCount);
    trOffset = trailer.circleOffset ?? VEHICLE_PARAMS.circleOffset;
    trRadius = trailer.circleRadius ?? VEHICLE_PARAMS.circleRadius;
  }
  const trLength = trailer?.length ?? 0;
  const trWidth = trailer?.width ?? 0;
  const trTheta = hasTrailer ? o.trailerTheta ?? src.trailerTheta ?? o.theta ?? 0 : 0;
  const gamma = trTheta - (o.theta ?? 0);
  const rearExtent = hasTrailer ? Math.max(length * 0.5,
    -hitchOffset + (trailerCenterOffset + trLength * 0.5) * Math.cos(gamma) + trWidth * 0.5 * Math.abs(Math.sin(gamma))) : length * 0.5;
  const circleReach = Math.max(bodyOffset + bodyRadius, hasTrailer ? Math.abs(hitchOffset) + trailerCenterOffset + trOffset + trRadius : 0);
  return {
    hasTrailer,
    bodyCount,
    bodyOffset,
    bodyRadius,
    trCount,
    trOffset,
    trRadius,
    trTheta,
    trYawRate: o.trailerYawRate ?? src.trailerYawRate ?? 0,
    yawRate: o.yawRate ?? 0,
    trLength,
    trWidth,
    hitchOffset,
    trailerCenterOffset,
    maxArticulation,
    length,
    width,
    rearExtent,
    circleReach,
  };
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
  const egoChangingLane = Boolean(ruleCtx && ruleCtx.isActivelyChangingLane);
  const egoStoppingForRule = Boolean(ruleCtx && (ruleCtx.hasYieldStop || ruleCtx.hasActiveRedStop));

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
    let evalSocialDisruption = false;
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

      if (!isStationary && o.v > 1.0 && !(egoStoppingForRule && isRearFollower)) {
        if (isRearFollower && !egoChangingLane) {
          // CRITICAL EXEMPTION: normal rear follower behind lane-keeping ego must never deter braking
          evalSocialDisruption = false;
        } else if (
          isCrossing ||
          isOncomingIntruder ||
          egoChangingLane ||
          (isSameDir && along < 2.0 && Math.abs(rightDot) >= 1.8 && Math.abs(rightDot) <= 5.5)
        ) {
          evalSocialDisruption = true;
        }
      }
    }

    const geom = readObstacleGeom(o);
    const mov = clamp(o.v / 1.0, 0, 1);
    const stoppedTrim = isParallelAdj ? 1.0 - clamp(o.v / 1.5, 0, 1) : 0;
    const baseFront = 2.85 + mov * (0.75 + 0.82 * o.v) - stoppedTrim * 0.65;
    const frontExtra = Math.max(0, geom.length * 0.5 - 2.2);
    const rearExtra = geom.hasTrailer ? 0 : Math.max(0, geom.rearExtent - 2.2);
    const widthExtra = Math.max(0, geom.width * 0.5 - 0.95);
    result[i] = {
      id: o.id,
      x: o.x,
      y: o.y,
      theta: o.theta,
      v: o.v,
      vx: o.vx ?? o.v * cos,
      vy: o.vy ?? o.v * sin,
      ...geom,
      vehicleParams: o.vehicleParams ?? o,
      circleOffset: geom.bodyOffset,
      circleRadius: geom.bodyRadius,
      frontExtent: geom.length * 0.5,
      uniformRadius: !geom.hasTrailer || geom.trRadius === geom.bodyRadius,
      trailerForecasts: null,
      confirmWithObb: Boolean(ruleCtx?.egoInConflictBox && !ruleCtx.hasYieldStop),
      isStalled: isStationary,
      mov,
      isPhantom: o.isPhantom,
      isSameDir,
      isParallelAdj,
      isRearFollower,
      isOncoming,
      isCrossing,
      isOncomingIntruder,
      evalSocialDisruption,
      weight: o.weight !== undefined ? o.weight : 1.0,
      cos,
      sin,
      relief,
      priorityMul,
      headOnClosing,
      lFront: (baseFront + extraFront + frontExtra) * relief,
      lBack: (2.65 + 0.18 * o.v - stoppedTrim * 0.25 + rearExtra) * relief,
      wLat: (1.90 + 0.18 * mov + 0.08 * o.v + widthExtra) * relief * latMul,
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
  egoSinIn = undefined,
  egoGeom = null,
  forecastStep = -1,
  svoPos = 0
) {
  let totalCost = 0;
  let hardCollision = false;
  let phantomHit = 0;
  let dynamicRisk = 0;
  let socialCost = 0;

  const egoCos = egoCosIn === undefined ? Math.cos(egoTheta) : egoCosIn;
  const egoSin = egoSinIn === undefined ? Math.sin(egoTheta) : egoSinIn;
  if (preparedObstacles.length === 0) {
    if (!out) return { cost: 0, hardCollision: false, phantomHit: 0, dynamicRisk: 0, socialCost: 0 };
    out.cost = out.phantomHit = out.dynamicRisk = out.socialCost = 0;
    out.hardCollision = false;
    return out;
  }
  const eg = egoGeom ?? VEHICLE_PARAMS;
  const spec = eg.vehicleParams ?? eg;
  const trailer = eg.hasTrailer === false ? null : (spec.trailer ?? eg.trailerSpec);
  const bodyOff = eg.circleOffset ?? spec.circleOffset ?? 1.15;
  const egoRad0 = eg.circleRadius ?? spec.circleRadius ?? 1;
  let egoCount;
  if (!trailer && (eg.bodyCircleCount ?? spec.bodyCircleCount ?? eg.circleCount ?? 2) === 2) {
    const offX = egoCos * bodyOff;
    const offY = egoSin * bodyOff;
    _egoCircles[0] = egoX + offX;
    _egoCircles[1] = egoY + offY;
    _egoCircles[2] = egoRad0;
    _egoCircles[3] = egoX - offX;
    _egoCircles[4] = egoY - offY;
    _egoCircles[5] = egoRad0;
    egoCount = 2;
  } else {
    egoCount = writeVehicleCircles(eg, _egoCircles, egoCos, egoSin, egoX, egoY, egoTheta);
  }
  const egoUniform = !trailer || (trailer.circleRadius ?? 1) === egoRad0;
  const egoFrontExtent = (eg.length ?? spec.length ?? VEHICLE_PARAMS.length) * 0.5;
  const egoHalfWidth = (eg.width ?? spec.width ?? VEHICLE_PARAMS.width) * 0.5;
  const egoCircleReach = Math.max(bodyOff + egoRad0, trailer
    ? Math.abs(spec.hitchOffset ?? 0) + (spec.trailerCenterOffset ?? 0) + (trailer.circleOffset ?? 1.15) + (trailer.circleRadius ?? 1) : 0);
  const circleMargin = Math.max(0.68, 1.25 * safetyScale);
  const egoPosV = Math.max(0, egoV);

  for (let i = 0; i < preparedObstacles.length; i++) {
    const o = preparedObstacles[i];
    if (o.isPedestrian) {
      const pox = o.x + o.vx * tFuture;
      const poy = o.y + o.vy * tFuture;
      const pdx = egoX - pox;
      const pdy = egoY - poy;
      if (pdx * pdx + pdy * pdy > 144) continue;
      let minD = Infinity;
      const oRad = o.circleRadius;
      for (let ci = 0; ci < egoCount; ci++) {
        const j = ci * 3;
        const qx = _egoCircles[j] - pox;
        const qy = _egoCircles[j + 1] - poy;
        const cand = Math.sqrt(qx * qx + qy * qy) - (_egoCircles[j + 2] + oRad);
        if (cand < minD) minD = cand;
      }
      const dMin = minD;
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
    const d2 = dx * dx + dy * dy;
    if (d2 > 676) continue;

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

    const pairReach = egoCircleReach + (o.circleReach ?? 2.15) + circleMargin;
    const tr = o.hasTrailer
      ? (forecastStep >= 0 ? o.trailerForecasts?.[o.isStalled ? 0 : forecastStep] : null) || forecastTrailer(o, damp * vScale, _trailerForecast)
      : null;
    let dMin = Infinity;
    if (d2 <= pairReach * pairReach) {
      const bCount = o.bodyCount ?? 2;
      const bOffset = o.circleOffset;
      const bRadius = o.circleRadius;
      if (!tr && egoCount === 2 && bCount === 2) {
        const offX = o.cos * bOffset;
        const offY = o.sin * bOffset;
        dMin = Math.sqrt(twoPairDistanceSq(_egoCircles[0], _egoCircles[1], _egoCircles[3], _egoCircles[4],
          ox + offX, oy + offY, ox - offX, oy - offY)) - (egoRad0 + bRadius);
      } else {
        for (let k = 0; k < bCount; k++) {
          const offset = bCount === 1 ? 0 : bOffset * (1 - 2 * k / (bCount - 1));
          _obsCircles[k * 3] = ox + o.cos * offset;
          _obsCircles[k * 3 + 1] = oy + o.sin * offset;
          _obsCircles[k * 3 + 2] = bRadius;
        }
        if (tr) {
          for (let k = 0; k < o.trCount; k++) {
            const offset = o.trCount === 1 ? 0 : o.trOffset * (1 - 2 * k / (o.trCount - 1));
            const j = (bCount + k) * 3;
            _obsCircles[j] = ox + tr.x + tr.cos * offset;
            _obsCircles[j + 1] = oy + tr.y + tr.sin * offset;
            _obsCircles[j + 2] = o.trRadius;
          }
        }
        const nObs = bCount + (tr ? o.trCount : 0);
        const uniform = egoUniform && o.uniformRadius !== false;
        let minD2 = Infinity;
        for (let ej = 0; ej < egoCount * 3; ej += 3) {
          const ex = _egoCircles[ej];
          const ey = _egoCircles[ej + 1];
          const er = _egoCircles[ej + 2];
          for (let oj = 0; oj < nObs * 3; oj += 3) {
            const ddx = ex - _obsCircles[oj];
            const ddy = ey - _obsCircles[oj + 1];
            const sq = ddx * ddx + ddy * ddy;
            if (uniform) minD2 = Math.min(minD2, sq);
            else dMin = Math.min(dMin, Math.sqrt(sq) - (er + _obsCircles[oj + 2]));
          }
        }
        if (uniform) dMin = Math.sqrt(minD2) - (egoRad0 + bRadius);
      }
    }

    if (dMin < 0.5 && o.confirmWithObb && Math.abs(egoV) < 3.2 && !o.isOncomingIntruder &&
        (tr || trailer || o.bodyCount > 2 || egoCount > 2)) {
      _egoBox.x = egoX;
      _egoBox.y = egoY;
      _egoBox.theta = egoTheta;
      _egoBox.length = egoFrontExtent * 2;
      _egoBox.width = egoHalfWidth * 2;
      _egoBox.vehicleParams = spec;
      _egoBox.hasTrailer = Boolean(trailer);
      _egoBox.trailerTheta = eg.trailerTheta ?? egoTheta;
      _obsBox.x = ox;
      _obsBox.y = oy;
      _obsBox.theta = tr?.tractorTheta ?? o.theta;
      _obsBox.length = o.length;
      _obsBox.width = o.width;
      _obsBox.vehicleParams = o.vehicleParams;
      _obsBox.hasTrailer = o.hasTrailer;
      _obsBox.trailerTheta = tr?.theta ?? o.theta;
      if (!vehicleObbIntersect(_egoBox, _obsBox, 0.25)) dMin = 0.8;
    }
    if (dMin < 0.5) {
      const timeWeight = Math.max(0.55, 1.35 - 0.22 * tFuture);
      const speedWeight = 1.0 + 0.18 * Math.abs(egoV);
      const pen = (4800 + (0.5 - dMin) * 2400) * timeWeight * speedWeight;
      totalCost += pen;
      hardCollision = true;
      dynamicRisk += pen;
      continue;
    }

    if (svoPos > 0.01 && o.evalSocialDisruption) {
      const g = along - (o.frontExtent ?? 2.2) - egoFrontExtent;
      if (g > -0.5 && g < 22.0 && Math.abs(lat) < 3.2) {
        const cosRelStep = egoCos * o.cos + egoSin * o.sin;
        const vEgoPar = egoPosV * cosRelStep;
        const vClose = o.v - vEgoPar;
        if (vClose > 0.1 || g < o.v * 1.1) {
          const vc = vClose > 0 ? vClose : 0;
          const denom = g - 1.2 > 0.8 ? g - 1.2 : 0.8;
          const aKin = (vc * vc) / (2.0 * denom);
          const gapDef = o.v * 1.1 - g;
          const aGap = gapDef > 0 ? gapDef / 1.8 : 0;
          const da = aKin + aGap - 1.0;
          if (da > 0 || (vc > 0.3 && g < 4.5)) {
            const latNorm = lat / 3.2;
            const wLat = 1.0 - latNorm * latNorm;
            const wLat2 = wLat * wLat;
            const raw = wLat2 * ((da > 0 ? 14.0 * da * da : 0) + (g < 4.5 ? 6.0 * vc : 0));
            const timeFade = Math.max(0.4, 1.0 - 0.18 * tFuture);
            const pen = svoPos * timeFade * (raw < 85.0 ? raw : 85.0);
            totalCost += pen;
            socialCost += pen;
          }
        }
      }
    }
    if (dMin < circleMargin) {
      const parSoftFactor = smoothstep(0.68, 0.85, egoCos * o.cos + egoSin * o.sin) * smoothstep(2.0, 2.55, Math.abs(lat));
      const targetParSoft = o.v < 2.0 ? 0.68 : 0.92 * safetyScale;
      const p = 1.25 * safetyScale + (targetParSoft - 1.25 * safetyScale) * parSoftFactor - dMin;
      if (p > 0) {
        const pen = 520 * p * p * o.priorityMul;
        totalCost += pen;
        dynamicRisk += pen;
      }
    }

    // Keep-right symmetry breaker on head-on closing encounters
    if (o.headOnClosing && lat > -0.4 && lat < 3.6 && along > 0 && along < 12) {
      totalCost += 34.0 * Math.exp(-0.22 * along);
    }

    // Same-direction longitudinal IDM-like car-following envelope.
    const followLatHalf = o.width !== undefined ? o.width * 0.5 : 0.95;
    if (
      o.isSameDir &&
      !o.isStalled &&
      along < -1.0 &&
      along > -26.0 &&
      Math.abs(lat) < Math.max(2.08, egoHalfWidth + followLatHalf + 0.18) &&
      egoCos * o.cos + egoSin * o.sin > 0.65
    ) {
      const gap = -along - egoFrontExtent - (tr?.rearExtent ?? o.rearExtent ?? 2.2);
      const vSafe = Math.max(0, o.v + (gap - 2.5) / 1.25);
      if (egoPosV > vSafe || gap < 2.6) {
        const ex = Math.max(0, egoPosV - vSafe);
        const dg = Math.max(0, 2.6 - Math.max(0, gap));
        const pen = (15.0 * ex * ex + 26.0 * dg * dg) * Math.exp(-0.65 * lat * lat);
        totalCost += pen;
        dynamicRisk += pen;
      }
    }

    const lAxis = (along >= 0 ? o.lFront + 0.24 * egoPosV : o.lBack) * safetyScale;
    const wAxis = Math.max(1, o.wLat * safetyScale);
    const nx = along / Math.max(1.2, lAxis);
    const ny = lat / wAxis;
    let r2 = nx * nx + ny * ny;
    if (tr) {
      const tx = dx - tr.x;
      const ty = dy - tr.y;
      const tn = (tx * tr.cos + ty * tr.sin) / Math.max(1.2, (o.trLength * 0.5 + 0.75) * safetyScale);
      const ts = (ty * tr.cos - tx * tr.sin) / wAxis;
      r2 = Math.min(r2, tn * tn + ts * ts);
    }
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
    out.socialCost = socialCost;
    return out;
  }
  return { cost: totalCost, hardCollision, phantomHit, dynamicRisk, socialCost };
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
