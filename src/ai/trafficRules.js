import { clamp } from '../core/math.js';
import {
  isPointInJunctionBox,
  classifyVehicleAtJunction,
  queryTurnGuide,
  sampleTurnGuideAtS,
} from '../map/junctionGuides.js';

const _obsJClass = { inBox: false, approachLegIdx: -1, distToEntry: Infinity, approachLeg: null };
const _obsGuideQ = { distSq: 0, dist: 0, tx: 1, ty: 0, s: 0 };
const _egoGuideQ = { distSq: 0, dist: 0, tx: 1, ty: 0, s: 0 };
const _predictedGuidePt = { x: 0, y: 0, tx: 1, ty: 0 };

function conflictsWithGuide(ego, guide, egoS, obs, obsCos, obsSin) {
  const first = guide.points[0];
  const last = guide.points[guide.points.length - 1];
  const speed = Math.max(0, ego.v);
  const timeToCruise = Math.max(0, (5.5 - speed) / 2.4);
  const speedObs = obs.isStalled ? 0 : obs.v;
  const eo = ego.circleOffset ?? 1.15;
  const oo = obs.circleOffset ?? 1.15;
  const radius = (ego.circleRadius ?? 1.0) + (obs.circleRadius ?? 1.0) + 0.7;
  const centerRange = radius + eo + oo;
  for (let t = 0; t <= 3.0; t += 0.25) {
    const accelTime = Math.min(t, timeToCruise);
    const s = egoS + speed * t + 2.4 * accelTime * (t - 0.5 * accelTime);
    if (s < 0 || s > guide.totalLen) {
      const p = s < 0 ? first : last;
      _predictedGuidePt.x = p.x + p.tx * (s - p.s);
      _predictedGuidePt.y = p.y + p.ty * (s - p.s);
      _predictedGuidePt.tx = p.tx;
      _predictedGuidePt.ty = p.ty;
    } else {
      sampleTurnGuideAtS(guide, s, _predictedGuidePt);
    }
    const ox = obs.x + obsCos * speedObs * t;
    const oy = obs.y + obsSin * speedObs * t;
    const dx = _predictedGuidePt.x - ox;
    const dy = _predictedGuidePt.y - oy;
    if (dx * dx + dy * dy > centerRange * centerRange) continue;
    for (let sign = 1; sign >= -1; sign -= 2) {
      const fx = dx + sign * eo * _predictedGuidePt.tx;
      const fy = dy + sign * eo * _predictedGuidePt.ty;
      const nearX = fx - oo * obsCos;
      const nearY = fy - oo * obsSin;
      const farX = fx + oo * obsCos;
      const farY = fy + oo * obsSin;
      if (Math.min(nearX * nearX + nearY * nearY, farX * farX + farY * farY) < radius * radius) return true;
    }
  }
  return false;
}

function hasQueuedLeader(vehicle, vehicles, dirX, dirY) {
  for (const lead of vehicles) {
    if (lead === vehicle || lead.isPhantom) continue;
    if (!lead.isStalled && lead.turnSignal !== -1 && lead.v > Math.max(2.0, vehicle.v - 1.0)) continue;
    const dx = lead.x - vehicle.x;
    const dy = lead.y - vehicle.y;
    const gap = dx * dirX + dy * dirY;
    if (gap <= 0.5 || gap >= 9.0 || Math.abs(-dx * dirY + dy * dirX) >= 2.2) continue;
    if (lead.isStalled || dirX * Math.cos(lead.theta) + dirY * Math.sin(lead.theta) > 0.72) return true;
  }
  return false;
}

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
  const simTime = opts.simTime || 0;
  const trafficLights = opts.trafficLights || null;
  const egoAtGreenLightBase = Boolean(opts.egoAtGreenLight);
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

  const hasGuideJ = Boolean(turnGuide && turnGuide.junction && turnGuide.inLeg);
  const guideJ = hasGuideJ ? turnGuide.junction : null;
  const inLeg = hasGuideJ ? turnGuide.inLeg : null;
  const outLeg = hasGuideJ ? turnGuide.outLeg : null;
  const egoInConflictBox = hasGuideJ ? isPointInJunctionBox(guideJ, ego.x, ego.y, 0.3) : false;
  const egoApproachProj = hasGuideJ
    ? (ego.x - guideJ.x) * inLeg.dirX + (ego.y - guideJ.y) * inLeg.dirY
    : Infinity;
  const egoExitProj =
    hasGuideJ && outLeg
      ? (ego.x - guideJ.x) * outLeg.dirX + (ego.y - guideJ.y) * outLeg.dirY
      : -Infinity;
  const egoExitedBox =
    hasGuideJ && !egoInConflictBox && outLeg ? egoExitProj >= outLeg.mouthDist - 0.5 : false;
  const egoApproachingJunction =
    hasGuideJ && !egoInConflictBox && !egoExitedBox && egoApproachProj >= inLeg.mouthDist - 0.5;
  const distToEntryStop = hasGuideJ
    ? Math.max(0, egoApproachProj - (inLeg.mouthDist + 2.2 + (inLeg.stopExtraBack || 0)))
    : Infinity;
  const signalInfo =
    hasGuideJ && trafficLights && trafficLights.enabled
      ? trafficLights.getLightAtJunction(guideJ.x, guideJ.y, simTime)
      : null;
  const egoAxis = hasGuideJ
    ? Math.abs(inLeg.dirX) >= Math.abs(inLeg.dirY)
      ? 'ew'
      : 'ns'
    : Math.abs(fx) >= Math.abs(fy)
      ? 'ew'
      : 'ns';
  const egoLightColor = signalInfo
    ? egoAxis === 'ew'
      ? signalInfo.state.ew
      : signalInfo.state.ns
    : null;
  const egoAtGreenLight = egoAtGreenLightBase || egoLightColor === 'green';
  const isSignalizedJunction = Boolean(signalInfo);

  const ctx = {
    onRoad,
    isMultiLane,
    lanesPerDir,
    desiredSign,
    halfWidth,
    lockedLaneOff,
    alreadyInOncoming,
    egoInOpen,
    egoInConflictBox,
    egoApproachingJunction,
    egoExitedBox,
    egoAtGreenLight,
    isSignalizedJunction,
    greenApproach: isSignalizedJunction && egoLightColor === 'green' && egoApproachingJunction,
    preferredTurnLaneOff: null,
    distToEntryStop,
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

  // 5A. Box Occupancy, Exit-Clearance, & 4-Lane Scissor-Cut Protection (NEVER gated by patienceRelief/ruleWaitSec)
  const greenApproach = ctx.greenApproach;
  const clearingSignal = isSignalizedJunction && egoInConflictBox;
  let egoGuideS = 0;
  if (greenApproach || clearingSignal) {
    const guideEntry = turnGuide.points[0];
    const entryProjection = (ego.x - guideEntry.x) * guideEntry.tx + (ego.y - guideEntry.y) * guideEntry.ty;
    queryTurnGuide(turnGuide, ego.x, ego.y, _egoGuideQ);
    egoGuideS = entryProjection < 0 ? entryProjection : _egoGuideQ.s;
  }
  if (hasGuideJ && egoApproachingJunction && egoApproachProj < inLeg.mouthDist + 22.0 && ruleWeight >= 0.45) {
    let slowInBoxCount = 0;
    const exitPt = turnGuide.points[turnGuide.points.length - 1];
    const guideMid = turnGuide.points[Math.floor(turnGuide.points.length * 0.5)];
    const wrongLeft =
      isMultiLane &&
      turnGuide.turnType === 'left' &&
      Math.abs(_egoLane.signedOff - _egoLane.outerOff) < Math.abs(_egoLane.signedOff - _egoLane.innerOff);
    const wrongRight =
      isMultiLane &&
      turnGuide.turnType === 'right' &&
      Math.abs(_egoLane.signedOff - _egoLane.innerOff) < Math.abs(_egoLane.signedOff - _egoLane.outerOff);

    for (let i = 0; i < list.length; i++) {
      const o = list[i];
      if (o.isPhantom) continue;
      if (Math.hypot(o.x - guideJ.x, o.y - guideJ.y) > guideJ.boxRadius + 16.0) continue;

      // Keep room for the whole vehicle beyond the exit mouth, not just the tip of the guide.
      if (o.isStalled || o.v < 1.8) {
        const ex = o.x - exitPt.x;
        const ey = o.y - exitPt.y;
        const alongExit = ex * exitPt.tx + ey * exitPt.ty;
        const latExit = Math.abs(-ex * exitPt.ty + ey * exitPt.tx);
        const exitProj = (o.x - guideJ.x) * outLeg.dirX + (o.y - guideJ.y) * outLeg.dirY;
        const blocked = greenApproach
          ? exitProj >= outLeg.mouthDist && exitProj < outLeg.mouthDist + 6.5
          : alongExit >= -2.5 && alongExit <= 7.5;
        if (blocked && latExit < 2.25) {
          ctx.boxBlockedYield = true;
          registerStop(distToEntryStop, 2.8, 460.0, 'box_blocked');
        }
      }

      // Conflict-box occupancy check
      const obsInBox = isPointInJunctionBox(guideJ, o.x, o.y, 0.3);
      if (obsInBox) {
        const oCos = Math.cos(o.theta);
        const oSin = Math.sin(o.theta);
        const cosRel = fx * oCos + fy * oSin;
        if (o.isStalled || o.v < 1.5) slowInBoxCount++;
        if (greenApproach) {
          if (conflictsWithGuide(ego, turnGuide, egoGuideS, o, oCos, oSin)) {
            ctx.boxBlockedYield = true;
            registerStop(distToEntryStop, 2.4, 480.0, 'box_blocked');
          }
          continue;
        }
        queryTurnGuide(turnGuide, o.x, o.y, _obsGuideQ);
        const guideDist = _obsGuideQ.dist;

        if (Math.abs(cosRel) < 0.72) {
          const toGuideDot = (guideMid.x - o.x) * oCos + (guideMid.y - o.y) * oSin;
          if (
            (o.v < 1.5 && guideDist < 5.2) ||
            guideDist < 4.4 ||
            (o.v >= 1.5 && toGuideDot > -2.5 && guideDist < 8.5)
          ) {
            ctx.boxBlockedYield = true;
            registerStop(distToEntryStop, 2.4, 480.0, 'box_blocked');
          }
        } else if (cosRel <= -0.72) {
          const towardJ = (guideJ.x - o.x) * oCos + (guideJ.y - o.y) * oSin;
          if (turnGuide.turnType === 'left') {
            if (isSignalizedJunction ? guideDist < 4.5 : towardJ > -2.5 || (o.v < 1.8 && guideDist < 4.5)) {
              ctx.leftTurnYield = true;
              registerStop(distToEntryStop, 2.4, 480.0, 'left_turn');
            }
          } else if (guideDist < 3.1) {
            ctx.boxBlockedYield = true;
            registerStop(distToEntryStop, 2.4, 480.0, 'box_blocked');
          }
        } else if (
          guideDist < 2.4 &&
          (o.isStalled || o.v < 1.6 || (!isSignalizedJunction && o.turnSignal === -1 && o.v < 5.0))
        ) {
          ctx.boxBlockedYield = true;
          registerStop(distToEntryStop, 2.4, 460.0, 'box_blocked');
        }
      } else if (wrongLeft || wrongRight) {
        // 4-lane scissor-cut protection
        const dx = o.x - ego.x;
        const dy = o.y - ego.y;
        const along = dx * fx + dy * fy;
        const lat = -dx * fy + dy * fx;
        const cosRel = fx * Math.cos(o.theta) + fy * Math.sin(o.theta);
        const crossLane = (wrongLeft && lat < -1.5 && lat > -5.5) || (wrongRight && lat > 1.5 && lat < 5.5);
        if (crossLane && cosRel > 0.72 && along > -4.5 && along < 10.5 && (o.v > 0.5 || along > 0.5)) {
          const obsClearing = wrongLeft && o.turnSignal === -1 && (o.v > 1.2 || Math.abs(along) < 5.5);
          const conflict = !greenApproach || obsClearing ||
            conflictsWithGuide(ego, turnGuide, egoGuideS, o, Math.cos(o.theta), Math.sin(o.theta));
          if (conflict) {
            ctx.hasCrossingConflict = true;
            const distance = greenApproach && obsClearing
              ? Math.max(distToEntryStop, egoApproachProj - inLeg.mouthDist)
              : distToEntryStop;
            registerStop(distance, 1.8, 440.0, 'crossing');
          }
        }
      }
    }

    if (slowInBoxCount >= (isSignalizedJunction ? 2 : 1)) {
      ctx.boxBlockedYield = true;
      registerStop(distToEntryStop, 2.5, 480.0, 'box_blocked');
    }
  }

  // 5B. Outside-Box Left-Turn Yielding (转弯让直行，且停在进入线外)
  if (turnGuide && turnGuide.turnType === 'left' && ruleWeight >= 0.45) {
    const jx = turnGuide.junctionX;
    const jy = turnGuide.junctionY;
    const pastCenter = (ego.x - jx) * fx + (ego.y - jy) * fy;
    if (hasGuideJ && egoApproachingJunction && egoApproachProj < inLeg.mouthDist + 20.0) {
      const distEgoToCenter = Math.hypot(ego.x - jx, ego.y - jy);
      const jPhaseOff = (Math.round(guideJ.x) * 7 + Math.round(guideJ.y) * 13) % 10;
      const flipBit = Math.floor((simTime + jPhaseOff) / 5.0) & 1;
      for (let i = 0; i < list.length; i++) {
        const o = list[i];
        if (o.isStalled || o.isPhantom) continue;
        const dx = o.x - ego.x;
        const dy = o.y - ego.y;
        const along = dx * fx + dy * fy;
        const oCos = Math.cos(o.theta);
        const oSin = Math.sin(o.theta);
        const cosRel = fx * oCos + fy * oSin;
        if (cosRel >= -0.55 || along <= 0.5 || along >= 32.0) continue;
        const distObsToCenter = Math.hypot(o.x - jx, o.y - jy);
        const towardJ = (jx - o.x) * oCos + (jy - o.y) * oSin;
        const obsInBox = isPointInJunctionBox(guideJ, o.x, o.y, 0.3);
        const isOppLeft = o.turnSignal === -1;
        const oppLeftQueued =
          isOppLeft &&
          distObsToCenter < guideJ.boxRadius + 6.0 &&
          (!isSignalizedJunction || egoLightColor === 'green');
        if (greenApproach && obsInBox) continue; // Already handled by the predicted box clearance check.
        if (towardJ < -1.5 || (!obsInBox && o.v < 1.0 && !oppLeftQueued)) continue;

        if (isOppLeft && !obsInBox) {
          if (greenApproach && turnGuide.insideLeft) continue;
          let oWins;
          if (isSignalizedJunction) {
            // Keep priority stable for the whole green. A turn waiting behind its leader cannot claim the box.
            const egoWaits = Math.abs(inLeg.dirX) >= Math.abs(inLeg.dirY) ? inLeg.dirX < 0 : inLeg.dirY < 0;
            oWins = greenApproach && oppLeftQueued && egoWaits && towardJ < inLeg.mouthDist + 5.0 &&
              (o.v > 1.0 || Math.abs(towardJ - egoApproachProj) < 3.5) &&
              !hasQueuedLeader(o, list, oCos, oSin);
          } else {
            oWins =
              distObsToCenter < distEgoToCenter - 3.5 ||
              (Math.abs(distObsToCenter - distEgoToCenter) <= 3.5 &&
                (flipBit === 0 ? o.id < ego.id : o.id > ego.id));
          }
          if (oWins) {
            ctx.leftTurnYield = true;
            const tObs = Math.max(0, distObsToCenter - guideJ.boxRadius * 0.5) / Math.max(2.0, o.v);
            registerStop(distToEntryStop, clamp(tObs + 0.8, 0.9, 2.5), 460.0, 'left_turn');
          }
        } else {
          const tObs = isSignalizedJunction
            ? Math.max(0, towardJ - inLeg.mouthDist) / Math.max(2.0, o.v)
            : Math.max(0, distObsToCenter - guideJ.boxRadius * 0.5) / Math.max(2.0, o.v);
          const approachingConflict = isSignalizedJunction
            ? greenApproach && tObs < 2.5 && !hasQueuedLeader(o, list, oCos, oSin) &&
              conflictsWithGuide(ego, turnGuide, egoGuideS, o, oCos, oSin)
            : distObsToCenter < guideJ.boxRadius + 15.0 || tObs < 3.4;
          if (obsInBox || (ruleWaitSec < 7.0 && o.v > 1.2 && approachingConflict)) {
            ctx.leftTurnYield = true;
            registerStop(distToEntryStop, clamp(tObs + 0.8, 0.9, 2.8), 460.0, 'left_turn');
          }
        }
      }
    } else if (hasGuideJ && egoInConflictBox && pastCenter < 0.8) {
      // Already committed inside the box: only pause briefly for a fast oncoming straight vehicle directly ahead
      for (let i = 0; i < list.length; i++) {
        const o = list[i];
        if (o.isStalled || o.isPhantom || o.turnSignal === -1 || o.v <= 1.8) continue;
        const dx = o.x - ego.x;
        const dy = o.y - ego.y;
        const along = dx * fx + dy * fy;
        const oCos = Math.cos(o.theta);
        const oSin = Math.sin(o.theta);
        const cosRel = fx * oCos + fy * oSin;
        if (cosRel >= -0.55 || along <= 0.5 || along >= 14.0) continue;
        const towardJ = (jx - o.x) * oCos + (jy - o.y) * oSin;
        if (towardJ <= -1.0) continue;
        if (clearingSignal && !conflictsWithGuide(ego, turnGuide, egoGuideS, o, oCos, oSin)) continue;
        ctx.leftTurnYield = true;
        registerStop(0.0, 1.4, 420.0, 'left_turn');
        break;
      }
    } else if (!hasGuideJ && pastCenter < 1.8 && ruleWaitSec < 5.0) {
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
        if (Math.hypot(o.x - jx, o.y - jy) >= turnGuide.boxRadius + 24.0) continue;
        const towardJ = (jx - o.x) * oCos + (jy - o.y) * oSin;
        if (towardJ <= -4.0) continue;

        ctx.leftTurnYield = true;
        const stopDist = Math.max(0, distCenter - 4.2);
        const clearTime = clamp((along + 4.0) / Math.max(2.5, o.v), 1.0, 2.8);
        registerStop(stopDist, clearTime, 440.0, 'left_turn');
      }
    }
  }

  // 5C. Unsignalized Intersection Acyclic Priority Arbitration (eliminates 4-way ring deadlocks)
  if (
    hasGuideJ &&
    !isSignalizedJunction &&
    egoApproachingJunction &&
    egoApproachProj < inLeg.mouthDist + 18.0 &&
    ruleWeight >= 0.45
  ) {
    const jPhaseOff = (Math.round(guideJ.x) * 7 + Math.round(guideJ.y) * 13) % 10;
    const courtesyPhase = (((simTime + jPhaseOff) % 10.0) + 10.0) % 10.0;
    const priorityAxis = courtesyPhase < 5.0 ? 'ew' : 'ns';
    const flipBit = Math.floor((simTime + jPhaseOff) / 5.0) & 1;
    const dEgo = Math.max(0, egoApproachProj - inLeg.mouthDist);
    const etaEgo = dEgo / Math.max(2.5, ego.v);

    for (let i = 0; i < list.length; i++) {
      const o = list[i];
      if (o.isStalled || o.isPhantom) continue;
      if (Math.hypot(o.x - guideJ.x, o.y - guideJ.y) > guideJ.boxRadius + 20.0) continue;
      classifyVehicleAtJunction(guideJ, o, _obsJClass);
      if (
        _obsJClass.inBox ||
        _obsJClass.approachLegIdx < 0 ||
        _obsJClass.approachLegIdx === turnGuide.inLegIdx
      ) {
        continue;
      }
      const dObs = Math.max(0, _obsJClass.distToEntry);
      if (dObs > 18.0 || (o.v < 0.3 && dObs > 6.5) || (dObs > 9.0 && o.v < 1.5)) continue;
      const cosRel = fx * Math.cos(o.theta) + fy * Math.sin(o.theta);
      if (cosRel > 0.72 || cosRel < -0.72) continue;

      const etaObs = dObs / Math.max(2.5, o.v);
      let otherWins;
      if (dObs < dEgo - 3.5 && etaObs < etaEgo - 0.55) {
        otherWins = true;
      } else if (dEgo < dObs - 3.5 && etaEgo < etaObs - 0.55) {
        otherWins = false;
      } else {
        const oLeg = _obsJClass.approachLeg;
        const oAxis = Math.abs(oLeg.dirX) >= Math.abs(oLeg.dirY) ? 'ew' : 'ns';
        if (egoAxis !== oAxis) {
          otherWins = oAxis === priorityAxis;
        } else {
          otherWins =
            flipBit === 0
              ? _obsJClass.approachLegIdx < turnGuide.inLegIdx
              : _obsJClass.approachLegIdx > turnGuide.inLegIdx;
        }
      }

      if (otherWins) {
        ctx.hasCrossingConflict = true;
        registerStop(distToEntryStop, clamp(etaObs + 1.4, 1.0, 2.6), 460.0, 'crossing');
      }
    }
  }

  // 5D. Crossing-vehicle in-lane speed yield (让速不让道 — 遇穿越车先减速等待)
  if (!greenApproach && (onRoad || turnGuide || egoInOpen) && !ctx.allowOncomingBorrow && ruleWeight >= 0.45 && ruleWaitSec < 5.0) {
    const openCourtesyPhase = ((simTime % 10.0) + 10.0) % 10.0;
    const openPriorityAxis = openCourtesyPhase < 5.0 ? 'ew' : 'ns';
    const egoOpenAxis = Math.abs(fx) >= Math.abs(fy) ? 'ew' : 'ns';

    for (let i = 0; i < list.length; i++) {
      const o = list[i];
      if (o.isStalled || o.isPhantom) continue;
      // Never yield inside conflict box or after exiting to vehicles inside/outside the box behind us
      if (hasGuideJ && egoInConflictBox && !isPointInJunctionBox(guideJ, o.x, o.y, 0.3)) continue;
      if (hasGuideJ && egoExitedBox && isPointInJunctionBox(guideJ, o.x, o.y, 0.3)) continue;
      const obsInOpen = isInOpenZone(costmap, o.x, o.y);
      if (!hasGuideJ && egoInOpen && !obsInOpen) continue;
      const dx = o.x - ego.x;
      const dy = o.y - ego.y;
      const distSq = dx * dx + dy * dy;
      if (distSq > 30 * 30) continue;
      const oCos = Math.cos(o.theta);
      const oSin = Math.sin(o.theta);
      const cosRel = fx * oCos + fy * oSin;
      if (Math.abs(cosRel) >= 0.78) continue;

      const along = dx * fx + dy * fy;
      const lat0 = -dx * fy + dy * fx;
      if (clearingSignal && !conflictsWithGuide(ego, turnGuide, egoGuideS, o, oCos, oSin)) continue;
      if (o.v < 0.7 && Math.abs(lat0) >= 2.25) continue;

      // Both slow inside open zone/box and not nose-to-bumper -> deterministic ID tie-break
      const bothInsideSlow =
        (egoInConflictBox || egoInOpen) &&
        (hasGuideJ ? isPointInJunctionBox(guideJ, o.x, o.y, 0.3) : obsInOpen) &&
        ego.v < 1.2 &&
        o.v < 1.2 &&
        !(Math.abs(lat0) < 1.8 && along > 0.5 && along < 5.5);
      if (bothInsideSlow) {
        if (o.id < ego.id) {
          ctx.hasCrossingConflict = true;
          registerStop(Math.max(0, along - 5.2), 1.4, 380.0, 'crossing');
        }
        continue;
      }

      const vLat = -o.vx * fy + o.vy * fx;
      const vAlong = o.vx * fx + o.vy * fy;

      let shouldYield = false;
      let tCross = 0;
      let alongCross = along;

      if (Math.abs(lat0) < 2.25 && along > 0.8 && along < 14.0) {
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
              let simTieYield = false;
              if (!hasGuideJ && !egoInOpen && !obsInOpen && Math.abs(tCross - tEgo) < 1.25 && !egoAtGreenLight) {
                const oOpenAxis = Math.abs(oCos) >= Math.abs(oSin) ? 'ew' : 'ns';
                simTieYield = egoOpenAxis !== oOpenAxis ? oOpenAxis === openPriorityAxis : o.id < ego.id;
              }
              const rightTurnYields = Boolean(turnGuide && turnGuide.turnType === 'right' && obsInOpen);
              if (obsHasBox || obsClearlyFirst || simTieYield || rightTurnYields) {
                shouldYield = true;
              }
            }
          }
        }
      }

      if (shouldYield) {
        ctx.hasCrossingConflict = true;
        const stopDist =
          hasGuideJ && egoApproachingJunction
            ? Math.min(distToEntryStop, Math.max(0, alongCross - 6.2))
            : Math.max(0, alongCross - 6.2);
        const clearTime = clamp(tCross + 0.95, 0.9, 2.6);
        registerStop(stopDist, clearTime, 420.0, 'crossing');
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
    let allowTurnLaneChange = false;
    if (
      hasGuideJ &&
      egoApproachingJunction &&
      turnGuide.preferredLaneOff !== null &&
      egoApproachProj > turnGuide.entryLineDist + 3.5
    ) {
      const desiredOff = desiredSign * turnGuide.preferredLaneOff;
      if (Math.abs(lockedLaneOff - desiredOff) > 0.8) {
        ctx.preferredTurnLaneOff = desiredOff;
        if (!ctx.adjLaneUnsafe && (noActiveStop || ego.v > 2.2)) {
          allowTurnLaneChange = true;
        }
      }
    }
    ctx.allowSameDirLaneChange =
      allowTurnLaneChange ||
      (!ctx.adjLaneUnsafe &&
        (ctx.stalledInOwnLane ||
          (ctx.slowLeadInLane && slowLeadV < 1.2 && patienceRelief > 0.15 && noActiveStop && !ctx.hasYieldStop) ||
          (ctx.slowLeadInLane && slowLeadV < 1.8 && patienceRelief > 0.35 && noActiveStop)));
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
