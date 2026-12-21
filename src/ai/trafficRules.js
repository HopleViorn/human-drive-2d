import { clamp } from '../core/math.js';

const _egoLane = {
  onRoad: false,
  dirX: 1,
  dirY: 0,
  absProj: 0,
  signedOff: 0,
  halfWidth: 5.7,
  lanesPerDir: 1,
  desiredSign: 1,
  isSolid: false,
  laneErr: 0,
  innerOff: 0,
  outerOff: 0,
};

const _obsLane = {
  onRoad: false,
  dirX: 1,
  dirY: 0,
  absProj: 0,
  signedOff: 0,
  halfWidth: 5.7,
  lanesPerDir: 1,
  desiredSign: 1,
  isSolid: false,
  laneErr: 0,
  innerOff: 0,
  outerOff: 0,
};

function isInOpenZone(costmap, x, y) {
  if (!costmap || !costmap.isOpenZone) return false;
  const gx = clamp(Math.floor(x / costmap.cellSize), 0, costmap.gridW - 1);
  const gy = clamp(Math.floor(y / costmap.cellSize), 0, costmap.gridH - 1);
  return costmap.isOpenZone[gy * costmap.gridW + gx] === 1;
}

export function evaluateTrafficRules(ego, costmap, perceivedVehicles, driverParams, opts = {}) {
  const turnGuide = opts.turnGuide || null;
  const activeStopLines = opts.activeStopLines || null;
  const patienceRelief = opts.patienceRelief || 0;
  const ruleWaitSec = opts.ruleWaitSec || 0;
  const egoAtGreenLight = Boolean(opts.egoAtGreenLight);
  const ruleWeight = driverParams ? driverParams.ruleWeight : 1.0;
  const targetSpeed = driverParams ? driverParams.targetSpeed : 8.2;

  const fx = Math.cos(ego.theta);
  const fy = Math.sin(ego.theta);
  const egoInOpen = isInOpenZone(costmap, ego.x, ego.y);

  const hasLaneFn = Boolean(costmap && costmap.sampleLaneInfo);
  if (hasLaneFn) {
    costmap.sampleLaneInfo(ego.x, ego.y, ego.theta, _egoLane);
  } else {
    _egoLane.onRoad = false;
  }

  const onRoad = _egoLane.onRoad;
  const lanesPerDir = onRoad ? _egoLane.lanesPerDir : 1;
  const isMultiLane = onRoad && lanesPerDir >= 2;
  const desiredSign = onRoad ? _egoLane.desiredSign : 1;
  const halfWidth = onRoad ? _egoLane.halfWidth : 5.7;
  const alreadyInOncoming = onRoad && _egoLane.signedOff * desiredSign < -0.15;

  let lockedLaneOff = 0;
  if (onRoad) {
    if (isMultiLane) {
      lockedLaneOff =
        Math.abs(_egoLane.signedOff - _egoLane.innerOff) <= Math.abs(_egoLane.signedOff - _egoLane.outerOff)
          ? _egoLane.innerOff
          : _egoLane.outerOff;
    } else {
      lockedLaneOff = desiredSign * halfWidth * 0.5;
    }
  }

  const ctx = {
    onRoad,
    isMultiLane,
    lanesPerDir,
    desiredSign,
    halfWidth,
    lockedLaneOff,
    alreadyInOncoming,
    stalledInOwnLane: false,
    nearestStalledAlong: Infinity,
    allowOncomingBorrow: false,
    waitingForOncomingBorrow: false,
    yieldForOncomingIntruder: false,
    roundaboutYield: false,
    egoInRoundabout: false,
    egoApproachingRoundabout: false,
    activeRoundabout: null,
    leftTurnYield: false,
    turnType: turnGuide ? turnGuide.turnType : null,
    hasCrossingConflict: false,
    boxBlockedYield: false,
    slowLeadInLane: false,
    adjLaneUnsafe: false,
    allowSameDirLaneChange: false,
    holdCurrentLane: true,
    yieldSpeedNotLane: false,
    hasYieldStop: false,
    yieldStopDist: Infinity,
    yieldClearTime: 0,
    yieldBarrierGain: 0,
    yieldReason: null,
  };

  const registerStop = (stopDist, clearTime, gain, reason) => {
    if (
      !ctx.hasYieldStop ||
      stopDist < ctx.yieldStopDist - 0.05 ||
      (Math.abs(stopDist - ctx.yieldStopDist) <= 0.05 && gain > ctx.yieldBarrierGain)
    ) {
      ctx.hasYieldStop = true;
      ctx.yieldStopDist = stopDist;
      ctx.yieldClearTime = clearTime;
      ctx.yieldBarrierGain = gain;
      ctx.yieldReason = reason;
    }
  };

  const list = perceivedVehicles || [];

  // 1. Own-lane stalled check (road-axis coordinates so pulling out left never drops stalledInOwnLane!)
  for (let i = 0; i < list.length; i++) {
    const o = list[i];
    if (!o.isStalled) continue;
    const dx = o.x - ego.x;
    const dy = o.y - ego.y;
    const along = dx * fx + dy * fy;
    const lat = -dx * fy + dy * fx;
    let inOwn = false;
    let roadAlong = along;

    if (onRoad && hasLaneFn) {
      costmap.sampleLaneInfo(o.x, o.y, ego.theta, _obsLane);
      const rdx = _egoLane.dirX;
      const rdy = _egoLane.dirY;
      roadAlong = dx * rdx + dy * rdy;
      const sameCorridor =
        _obsLane.onRoad && Math.abs(_obsLane.dirX * rdx + _obsLane.dirY * rdy) > 0.72;
      if (isMultiLane) {
        inOwn =
          sameCorridor &&
          _obsLane.signedOff * _obsLane.desiredSign > 0 &&
          Math.abs(_obsLane.signedOff - lockedLaneOff) < 2.25 &&
          roadAlong > -2.5 &&
          roadAlong < 22.0;
      } else {
        const obsSide = _obsLane.signedOff * desiredSign;
        const obsLatErr = Math.abs(_obsLane.signedOff - lockedLaneOff);
        inOwn =
          sameCorridor &&
          obsSide > -0.25 &&
          obsLatErr < 3.4 &&
          (alreadyInOncoming
            ? roadAlong > -6.5 && roadAlong < 18.0
            : roadAlong > -5.5 && roadAlong < 26.0);
      }
    } else {
      inOwn = along > -2.0 && along < 18.0 && Math.abs(lat) < 2.5;
    }

    if (inOwn) {
      ctx.stalledInOwnLane = true;
      if (roadAlong > -1.0 && roadAlong < ctx.nearestStalledAlong) {
        ctx.nearestStalledAlong = roadAlong;
      }
    }
  }

  const stallAheadDist = Number.isFinite(ctx.nearestStalledAlong) ? ctx.nearestStalledAlong : 10.0;
  const committedPullOut =
    onRoad && !isMultiLane && ctx.stalledInOwnLane && _egoLane.signedOff * desiredSign < halfWidth * 0.3;

  // 2. Pre-borrow oncoming clearance check (借道让原车道直行车)
  if (!isMultiLane && ctx.stalledInOwnLane) {
    if (alreadyInOncoming || committedPullOut) {
      // Already committed to overtaking around the stalled car; finish & return right
      ctx.allowOncomingBorrow = true;
    } else {
      let oncomingBlocksBorrow = false;
      if (ruleWeight >= 0.45) {
        for (let i = 0; i < list.length; i++) {
          const o = list[i];
          if (o.isStalled || o.isPhantom) continue;
          const dx = o.x - ego.x;
          const dy = o.y - ego.y;
          const along = dx * fx + dy * fy;
          const lat = -dx * fy + dy * fx;
          const cosRel = fx * Math.cos(o.theta) + fy * Math.sin(o.theta);
          if (cosRel >= -0.55 || along <= -1.0 || along >= 44.0) continue;
          if (Math.abs(lat) >= halfWidth + 2.8) continue;

          const conflictRange =
            clamp(stallAheadDist + 14.0 + o.v * 1.9, 22.0, 42.0) * (1.0 - 0.22 * patienceRelief);
          if ((o.v > 0.8 && along < conflictRange) || (o.v <= 0.8 && along < stallAheadDist + 10.0)) {
            oncomingBlocksBorrow = true;
            break;
          }
        }
      }
      if (oncomingBlocksBorrow) {
        ctx.allowOncomingBorrow = false;
        ctx.waitingForOncomingBorrow = true;
        registerStop(Math.max(0, stallAheadDist - 8.5), 3.2, 420.0, 'borrow_wait');
      } else {
        ctx.allowOncomingBorrow = true;
      }
    }
  } else {
    ctx.allowOncomingBorrow = false;
  }

  // 3. Oncoming intruder occupying our lane (对向车遇借道车，原车道等待，绝不逆行绕道)
  if (onRoad && !alreadyInOncoming && ruleWeight >= 0.40) {
    for (let i = 0; i < list.length; i++) {
      const o = list[i];
      if (o.isStalled || o.isPhantom) continue;
      const dx = o.x - ego.x;
      const dy = o.y - ego.y;
      const along = dx * fx + dy * fy;
      const lat = -dx * fy + dy * fx;
      const cosRel = fx * Math.cos(o.theta) + fy * Math.sin(o.theta);
      if (cosRel >= -0.55 || along <= 0.5 || along >= 36.0) continue;

      let intruding = Math.abs(lat) < 2.65;
      if (!intruding && hasLaneFn && costmap.isWrongWay(o.x, o.y, o.theta)) {
        costmap.sampleLaneInfo(o.x, o.y, ego.theta, _obsLane);
        if (_obsLane.onRoad && _obsLane.signedOff * desiredSign > -0.35) {
          intruding = true;
        }
      }
      if (intruding) {
        ctx.yieldForOncomingIntruder = true;
        registerStop(Math.max(0, along - (8.0 + o.v * 1.1)), 3.2, 520.0, 'oncoming_intruder');
      }
    }
  }

  // 4. Roundabout yield-to-circulating (环岛进环让环内)
  if (costmap && costmap.roundabouts && costmap.roundabouts.length > 0) {
    for (let r = 0; r < costmap.roundabouts.length; r++) {
      const rb = costmap.roundabouts[r];
      const rx = ego.x - rb.x;
      const ry = ego.y - rb.y;
      const dEgo = Math.hypot(rx, ry);
      if (dEgo > rb.islandRadius - 0.5 && dEgo < rb.outerRadius + 0.5) {
        ctx.egoInRoundabout = true;
        ctx.activeRoundabout = rb;
      } else if (
        dEgo >= rb.outerRadius - 1.2 &&
        dEgo < rb.outerRadius + 18.0 &&
        dEgo > 1e-3 &&
        (rx * fx + ry * fy) / dEgo < -0.45
      ) {
        ctx.egoApproachingRoundabout = true;
        ctx.activeRoundabout = rb;
      }
    }

    if (ctx.egoApproachingRoundabout && ctx.activeRoundabout && ruleWeight >= 0.45 && ruleWaitSec < 5.5) {
      const rb = ctx.activeRoundabout;
      const angEgo = Math.atan2(ego.y - rb.y, ego.x - rb.x);
      const dEgo = Math.hypot(ego.x - rb.x, ego.y - rb.y);
      for (let i = 0; i < list.length; i++) {
        const o = list[i];
        if (o.isStalled || o.isPhantom) continue;
        const orx = o.x - rb.x;
        const ory = o.y - rb.y;
        const dObs = Math.hypot(orx, ory);
        if (dObs <= rb.islandRadius - 0.5 || dObs >= rb.outerRadius + 1.5) continue;
        const tangDot = Math.cos(o.theta) * (ory / dObs) + Math.sin(o.theta) * (-orx / dObs);
        if (tangDot <= 0.25) continue;
        // y-down coordinates: CCW decreases atan2, so upstream vehicles have positive (angObs - angEgo) mod 2π
        const upstreamRad = (((Math.atan2(ory, orx) - angEgo) % (Math.PI * 2)) + Math.PI * 2) % (Math.PI * 2);
        const arcDist = upstreamRad * dObs;
        if ((upstreamRad < 1.35 && o.v > 0.6 && arcDist < 8.0 + o.v * 2.5) || upstreamRad < 0.42) {
          ctx.roundaboutYield = true;
          const stopDist = Math.max(0, dEgo - (rb.outerRadius + 2.0));
          const clearTime = clamp((arcDist + 6.0) / Math.max(2.0, o.v), 1.0, 2.8);
          registerStop(stopDist, clearTime, 460.0, 'roundabout');
        }
      }
    }
  }

  // 5. Left-turn yields to oncoming straight (转弯让直行)
  if (turnGuide && turnGuide.turnType === 'left' && ruleWeight >= 0.45 && ruleWaitSec < 5.0) {
    const pastCenter = (ego.x - turnGuide.junctionX) * fx + (ego.y - turnGuide.junctionY) * fy;
    if (pastCenter < 1.8) {
      const distCenter = Math.max(0, -pastCenter);
      for (let i = 0; i < list.length; i++) {
        const o = list[i];
        if (o.isStalled || o.isPhantom || o.v <= 1.0) continue;
        const dx = o.x - ego.x;
        const dy = o.y - ego.y;
        const along = dx * fx + dy * fy;
        const oCos = Math.cos(o.theta);
        const oSin = Math.sin(o.theta);
        const cosRel = fx * oCos + fy * oSin;
        if (cosRel >= -0.55 || along <= 0.5 || along >= 34.0) continue;
        if (Math.hypot(o.x - turnGuide.junctionX, o.y - turnGuide.junctionY) >= turnGuide.boxRadius + 24.0) continue;
        const towardJ = (turnGuide.junctionX - o.x) * oCos + (turnGuide.junctionY - o.y) * oSin;
        if (towardJ <= -4.0) continue;

        ctx.leftTurnYield = true;
        const stopDist = Math.max(0, distCenter - 4.2);
        const clearTime = clamp((along + 4.0) / Math.max(2.5, o.v), 1.0, 2.8);
        registerStop(stopDist, clearTime, 440.0, 'left_turn');
      }
    }
  }

  // 6. Crossing-vehicle in-lane speed yield (让速不让道 — 遇穿越车先减速等待)
  if ((onRoad || turnGuide) && !ctx.allowOncomingBorrow && ruleWeight >= 0.45 && ruleWaitSec < 5.0) {
    for (let i = 0; i < list.length; i++) {
      const o = list[i];
      if (o.isStalled || o.isPhantom) continue;
      const dx = o.x - ego.x;
      const dy = o.y - ego.y;
      const distSq = dx * dx + dy * dy;
      if (distSq > 30 * 30) continue;
      const cosRel = fx * Math.cos(o.theta) + fy * Math.sin(o.theta);
      if (Math.abs(cosRel) >= 0.78) continue;

      const along = dx * fx + dy * fy;
      const lat0 = -dx * fy + dy * fx;
      if (o.v < 0.7 && Math.abs(lat0) >= 2.8) continue;

      const vLat = -o.vx * fy + o.vy * fx;
      const vAlong = o.vx * fx + o.vy * fy;
      const obsInOpen = isInOpenZone(costmap, o.x, o.y);

      let shouldYield = false;
      let tCross = 0;
      let alongCross = along;

      if (Math.abs(lat0) < 3.0 && along > 0.8 && along < 24.0) {
        shouldYield = true;
        tCross = 0;
        alongCross = along;
      } else if (lat0 * vLat < -0.2) {
        tCross = -lat0 / vLat;
        if (tCross >= 0 && tCross <= 3.0) {
          alongCross = along + vAlong * tCross;
          if (alongCross > 1.0 && alongCross < 26.0) {
            if (!(egoInOpen && !obsInOpen && Math.abs(lat0) > 3.2)) {
              const tEgo = alongCross / Math.max(2.2, ego.v);
              const obsHasBox = obsInOpen && !egoInOpen && tCross < tEgo + 1.2;
              const obsClearlyFirst = tCross < tEgo - 0.55 && tCross < 2.2;
              const rightBeforeLeft = lat0 > 0.6 && Math.abs(tCross - tEgo) < 1.25 && !egoAtGreenLight;
              const rightTurnYields = Boolean(turnGuide && turnGuide.turnType === 'right' && obsInOpen);
              if (obsHasBox || obsClearlyFirst || rightBeforeLeft || rightTurnYields) {
                shouldYield = true;
              }
            }
          }
        }
      }

      if (shouldYield) {
        ctx.hasCrossingConflict = true;
        const stopDist = Math.max(0, alongCross - 6.2);
        const clearTime = clamp(tCross + 0.95, 0.9, 2.6);
        registerStop(stopDist, clearTime, 420.0, 'crossing');
      }
    }
  }

  // 7. Don't block the box (防堵路口)
  if (turnGuide && !egoInOpen && ruleWeight >= 0.55 && ruleWaitSec < 5.0 && patienceRelief < 0.75) {
    const distJ = Math.hypot(ego.x - turnGuide.junctionX, ego.y - turnGuide.junctionY);
    if (distJ > turnGuide.boxRadius + 1.2 && distJ < turnGuide.boxRadius + 18.0) {
      const exitPt = turnGuide.points[turnGuide.points.length - 1];
      for (let i = 0; i < list.length; i++) {
        const o = list[i];
        if (o.isStalled || o.isPhantom || o.v >= 1.2) continue;
        const hDot = Math.cos(o.theta) * exitPt.tx + Math.sin(o.theta) * exitPt.ty;
        if (hDot <= 0.55) continue;
        const ex = o.x - exitPt.x;
        const ey = o.y - exitPt.y;
        const alongExit = ex * exitPt.tx + ey * exitPt.ty;
        const latExit = Math.abs(-ex * exitPt.ty + ey * exitPt.tx);
        if (alongExit >= -1.5 && alongExit <= 6.2 && latExit < 2.1) {
          ctx.boxBlockedYield = true;
          registerStop(Math.max(0, distJ - (turnGuide.boxRadius + 2.2)), 3.0, 360.0, 'box_blocked');
          break;
        }
      }
    }
  }

  // 8. 4-Lane Safe Lane-Change & Slow-Lead Discipline (变道礼让 & 4车道让速不让道)
  let slowLeadV = Infinity;
  for (let i = 0; i < list.length; i++) {
    const o = list[i];
    if (o.isStalled || o.isPhantom) continue;
    const dx = o.x - ego.x;
    const dy = o.y - ego.y;
    const along = dx * fx + dy * fy;
    const lat = -dx * fy + dy * fx;
    const cosRel = fx * Math.cos(o.theta) + fy * Math.sin(o.theta);
    if (cosRel > 0.72 && along > 0.5 && along < 22.0 && Math.abs(lat) < 2.15 && o.v < targetSpeed * 0.75) {
      ctx.slowLeadInLane = true;
      if (o.v < slowLeadV) slowLeadV = o.v;
    }
  }

  if (isMultiLane) {
    const adjOff =
      Math.abs(lockedLaneOff - _egoLane.innerOff) < 0.5 ? _egoLane.outerOff : _egoLane.innerOff;
    for (let i = 0; i < list.length; i++) {
      const o = list[i];
      if (o.isPhantom) continue;
      const dx = o.x - ego.x;
      const dy = o.y - ego.y;
      const along = dx * fx + dy * fy;
      if (along < -14.0 || along > 7.5) continue;
      if (!hasLaneFn) continue;
      costmap.sampleLaneInfo(o.x, o.y, ego.theta, _obsLane);
      if (!_obsLane.onRoad || Math.abs(_obsLane.signedOff - adjOff) >= 1.95) continue;
      if (along > -8.5 || (!o.isStalled && o.v > ego.v + 1.0)) {
        ctx.adjLaneUnsafe = true;
        break;
      }
    }
    const noActiveStop = !activeStopLines || activeStopLines.length === 0;
    ctx.allowSameDirLaneChange =
      !ctx.adjLaneUnsafe &&
      (ctx.stalledInOwnLane ||
        (ctx.slowLeadInLane && slowLeadV < 1.8 && patienceRelief > 0.35 && noActiveStop));
    ctx.holdCurrentLane = !ctx.allowSameDirLaneChange;
  } else {
    ctx.allowSameDirLaneChange = false;
    ctx.holdCurrentLane = !ctx.allowOncomingBorrow;
  }

  ctx.yieldSpeedNotLane = Boolean(
    (onRoad || turnGuide) &&
      !ctx.allowOncomingBorrow &&
      ruleWeight >= 0.45 &&
      (ctx.hasYieldStop ||
        ctx.slowLeadInLane ||
        ctx.hasCrossingConflict ||
        ctx.yieldForOncomingIntruder ||
        ctx.roundaboutYield ||
        ctx.leftTurnYield ||
        ctx.waitingForOncomingBorrow)
  );

  return ctx;
}
