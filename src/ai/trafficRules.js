import { clamp, getVehicleProjection } from '../core/math.js';
import { RULE_GEOMETRY, ROAD_CLASS, ROAD_CLASS_META, getSvoMetrics, vehicleStopLineBuffer } from '../core/presets.js';
import { getLaneCenterOffset } from '../map/costmap.js';
import { PED_STATE_WAIT, PED_STATE_CROSSING } from '../parallel/protocol.js';
import { getSignalColorForTurn } from '../sim/trafficLights.js';
import {
  isPointInJunctionBox,
  classifyVehicleAtJunction,
  queryTurnGuide,
  sampleTurnGuideAtS,
} from '../map/junctionGuides.js';

function makeLaneScratch() {
  return {
    onRoad: false,
    dirX: 1,
    dirY: 0,
    absProj: 0,
    signedOff: 0,
    halfWidth: 5.7,
    laneCount: 1,
    laneWidth: 5.7,
    laneIndex: 0,
    lanesPerDir: 1,
    desiredSign: 1,
    isSolid: false,
    laneErr: 0,
    innerOff: 0,
    outerOff: 0,
  };
}

export function createRuleScratch() {
  return {
    obsJClass: { inBox: false, approachLegIdx: -1, distToEntry: Infinity, approachLeg: null },
    obsGuideQ: { distSq: 0, dist: 0, tx: 1, ty: 0, s: 0 },
    egoGuideQ: { distSq: 0, dist: 0, tx: 1, ty: 0, s: 0 },
    predictedGuidePt: { x: 0, y: 0, tx: 1, ty: 0 },
    egoLane: makeLaneScratch(),
    obsLane: makeLaneScratch(),
    bounds: { min: 0, max: 0 },
    stopPoint: { x: 0, y: 0 },
    stopDir: { x: 1, y: 0 },
    obstaclePriorities: new Map(),
    priorityPool: [],
  };
}

function vehicleTotalLength(v) {
  return v.vehicleParams?.totalLength ?? v.length ?? 4.4;
}

function conflictsWithGuide(ego, guide, egoS, obs, obsCos, obsSin, predictedGuidePt) {
  const first = guide.points[0];
  const last = guide.points[guide.points.length - 1];
  const speed = Math.max(0, ego.v);
  const timeToCruise = Math.max(0, (5.5 - speed) / 2.4);
  const speedObs = obs.v < RULE_GEOMETRY.stationarySpeedThresh ? 0 : obs.v;
  const eo = ego.circleOffset ?? 1.15;
  const oo = obs.circleOffset ?? 1.15;
  const radius = (ego.circleRadius ?? 1.0) + (obs.circleRadius ?? 1.0) + 0.7;
  const centerRange = radius + eo + oo;
  for (let t = 0; t <= 3.0; t += 0.25) {
    const accelTime = Math.min(t, timeToCruise);
    const s = egoS + speed * t + 2.4 * accelTime * (t - 0.5 * accelTime);
    if (s < 0 || s > guide.totalLen) {
      const p = s < 0 ? first : last;
      predictedGuidePt.x = p.x + p.tx * (s - p.s);
      predictedGuidePt.y = p.y + p.ty * (s - p.s);
      predictedGuidePt.tx = p.tx;
      predictedGuidePt.ty = p.ty;
    } else {
      sampleTurnGuideAtS(guide, s, predictedGuidePt);
    }
    const ox = obs.x + obsCos * speedObs * t;
    const oy = obs.y + obsSin * speedObs * t;
    const dx = predictedGuidePt.x - ox;
    const dy = predictedGuidePt.y - oy;
    if (dx * dx + dy * dy > centerRange * centerRange) continue;
    for (let sign = 1; sign >= -1; sign -= 2) {
      const fx = dx + sign * eo * predictedGuidePt.tx;
      const fy = dy + sign * eo * predictedGuidePt.ty;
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
  for (let i = 0; i < vehicles.length; i++) {
    const lead = vehicles[i];
    if (lead === vehicle || lead.isPhantom) continue;
    const isStat =
      lead.v < RULE_GEOMETRY.stationarySpeedThresh &&
      (lead.observedStationarySec || 0) >= RULE_GEOMETRY.stationaryBlockSec;
    if (!isStat && lead.turnSignal !== -1 && lead.v > Math.max(2.0, vehicle.v - 1.0)) continue;
    const dx = lead.x - vehicle.x;
    const dy = lead.y - vehicle.y;
    const gap = dx * dirX + dy * dirY;
    if (gap <= 0.5 || gap >= 9.0 || Math.abs(-dx * dirY + dy * dirX) >= 2.2) continue;
    if (isStat || dirX * Math.cos(lead.theta) + dirY * Math.sin(lead.theta) > 0.72) return true;
  }
  return false;
}

function isInOpenZone(costmap, x, y, level = 0) {
  if (!costmap || !costmap.isOpenZone) return false;
  const lv = level > 0 && (costmap.numLevels || 1) > 1 ? 1 : 0;
  const gx = clamp(Math.floor(x / costmap.cellSize), 0, costmap.gridW - 1);
  const gy = clamp(Math.floor(y / costmap.cellSize), 0, costmap.gridH - 1);
  const ls = costmap.layerSize || costmap.gridW * costmap.gridH;
  return costmap.isOpenZone[lv * ls + gy * costmap.gridW + gx] === 1;
}

export function evaluateTrafficRules(ego, costmap, perceivedVehicles, driverParams, opts = {}) {
  const scratch = opts.scratch || createRuleScratch();
  const obsJClass = scratch.obsJClass;
  const obsGuideQ = scratch.obsGuideQ;
  const egoGuideQ = scratch.egoGuideQ;
  const predictedGuidePt = scratch.predictedGuidePt;
  const egoLane = scratch.egoLane;
  const obsLane = scratch.obsLane;
  const obstaclePriorities = scratch.obstaclePriorities;
  const priorityPool = scratch.priorityPool;
  obstaclePriorities.clear();
  let poolIdx = 0;

  const setObsPriority = (id, priorityMul, extraFront, relation) => {
    const prev = obstaclePriorities.get(id);
    if (prev) {
      if (priorityMul > 1.0) {
        prev.priorityMul = Math.max(prev.priorityMul, priorityMul);
        prev.extraFront = Math.max(prev.extraFront, extraFront);
        if (relation) prev.relation = relation;
      } else if (prev.priorityMul <= 1.0) {
        prev.priorityMul = Math.min(prev.priorityMul, priorityMul);
      }
      return;
    }
    let rec = priorityPool[poolIdx];
    if (!rec) {
      rec = { priorityMul: 1.0, extraFront: 0, relation: 'neutral' };
      priorityPool[poolIdx] = rec;
    }
    poolIdx++;
    rec.priorityMul = priorityMul;
    rec.extraFront = extraFront;
    rec.relation = relation || 'neutral';
    obstaclePriorities.set(id, rec);
  };

  const turnGuide = opts.turnGuide || null;
  const patienceRelief = opts.patienceRelief || 0;
  const ruleWaitSec = opts.ruleWaitSec || 0;
  const simTime = opts.simTime || 0;
  const planDt = opts.planDt !== undefined ? opts.planDt : 0.0667;
  const trafficLights = opts.trafficLights || null;
  const laneDirective = opts.laneDirective || null;
  const arbiterState = opts.arbiterState || null;
  const ruleRng = opts.ruleRng || null;
  const egoAtGreenLightBase = Boolean(opts.egoAtGreenLight);
  const ruleWeight = driverParams ? driverParams.ruleWeight : 1.0;
  const targetSpeed = driverParams ? driverParams.targetSpeed : 8.2;
  const svoM = getSvoMetrics(driverParams);
  const courtesyWaitSec = opts.courtesyWaitSec || 0;
  const socialMul = clamp(1.0 + 0.18 * (svoM.svo - 0.45), 0.85, 1.15);

  const egoLevel = ego.level || 0;
  const egoZ = ego.z !== undefined ? ego.z : egoLevel;
  const elevSep = RULE_GEOMETRY.elevationSep;
  const fx = Math.cos(ego.theta);
  const fy = Math.sin(ego.theta);
  const egoInOpen = isInOpenZone(costmap, ego.x, ego.y, egoLevel);

  const hasLaneFn = Boolean(costmap && costmap.sampleLaneInfo);
  if (hasLaneFn) {
    costmap.sampleLaneInfo(ego.x, ego.y, ego.theta, egoLane, undefined, undefined, egoLevel);
  } else {
    egoLane.onRoad = false;
  }

  const onRoad = egoLane.onRoad;
  const isOneWay = onRoad && Boolean(egoLane.isOneWay);
  const laneCount = onRoad ? Math.max(1, egoLane.laneCount || egoLane.lanesPerDir || 1) : 1;
  const isMultiLane = onRoad && laneCount >= 2;
  const desiredSign = onRoad ? egoLane.desiredSign : 1;
  const halfWidth = onRoad ? egoLane.halfWidth : 5.7;
  const alreadyInOncoming = onRoad && !isOneWay && egoLane.signedOff * desiredSign < -0.15;
  const laneIndex = onRoad ? clamp(egoLane.laneIndex || 0, 0, laneCount - 1) : 0;

  let lockedLaneOff = 0;
  if (onRoad) {
    if (laneDirective && laneDirective.targetLaneOff !== null) {
      lockedLaneOff = laneDirective.targetLaneOff;
    } else {
      lockedLaneOff = getLaneCenterOffset(laneIndex, desiredSign, halfWidth, laneCount, isOneWay);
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
    hasGuideJ && !egoInConflictBox && outLeg
      ? egoExitProj >= outLeg.mouthDist - 0.5 && fx * outLeg.dirX + fy * outLeg.dirY > 0.25
      : false;
  const egoApproachingJunction =
    hasGuideJ && !egoInConflictBox && !egoExitedBox && egoApproachProj >= inLeg.mouthDist - 0.5;
  const entryStopDistFromCenter = hasGuideJ
    ? inLeg.mouthDist + vehicleStopLineBuffer(ego) + (inLeg.stopExtraBack || 0)
    : 0;
  const distToEntryStop = hasGuideJ
    ? Math.max(0, egoApproachProj - entryStopDistFromCenter)
    : Infinity;

  const signalInfo =
    hasGuideJ && trafficLights && trafficLights.enabled
      ? trafficLights.getLightAtJunction(guideJ.x, guideJ.y, simTime, guideJ.level || 0)
      : null;
  const egoAxis = hasGuideJ
    ? Math.abs(inLeg.dirX) >= Math.abs(inLeg.dirY)
      ? 'ew'
      : 'ns'
    : Math.abs(fx) >= Math.abs(fy)
      ? 'ew'
      : 'ns';
  const egoTurnType =
    (turnGuide && turnGuide.turnType) ||
    (ego.turnSignal === -1 ? 'left' : ego.turnSignal === 1 ? 'right' : 'straight');
  const egoLightColor = signalInfo
    ? getSignalColorForTurn(signalInfo.state, egoAxis, egoTurnType)
    : null;
  const egoAtGreenLight = egoAtGreenLightBase || egoLightColor === 'green';
  const isSignalizedJunction = Boolean(signalInfo);

  const allowOncomingBorrow = laneDirective ? Boolean(laneDirective.allowOncomingBorrow) : false;
  const waitingForOncomingBorrow = laneDirective ? laneDirective.state === 'BORROW_WAIT' : false;
  const blockageAhead = laneDirective ? Boolean(laneDirective.blockageAhead) : false;
  const allowSameDirLaneChange = laneDirective
    ? laneDirective.state === 'COMMITTED' || laneDirective.state === 'PREPARE'
    : false;
  const holdCurrentLane = laneDirective ? laneDirective.holdLaneWeight > 0 : !allowOncomingBorrow;

  const stopDirective = {
    active: false,
    stopDist: Infinity,
    stopPoint: null,
    stopDir: null,
    clearTime: 0,
    barrierGain: 0,
    reason: null,
  };

  const ctx = {
    onRoad,
    isMultiLane,
    lanesPerDir: laneCount,
    laneCount,
    laneIndex,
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
    preferredTurnLaneOff:
      turnGuide && turnGuide.preferredLaneOff !== null ? desiredSign * turnGuide.preferredLaneOff : null,
    distToEntryStop,
    stalledInOwnLane: blockageAhead,
    nearestStalledAlong: laneDirective ? laneDirective.nearestBlockAlong : Infinity,
    allowOncomingBorrow,
    waitingForOncomingBorrow,
    yieldForOncomingIntruder: false,
    roundaboutYield: false,
    egoInRoundabout: false,
    egoApproachingRoundabout: false,
    activeRoundabout: null,
    leftTurnYield: false,
    rampMergeYield: false,
    hierarchyYield: false,
    turnType: turnGuide ? turnGuide.turnType : null,
    hasCrossingConflict: false,
    pedestrianYield: false,
    slowLeadInLane: laneDirective ? Boolean(laneDirective.slowLeadInLane) : false,
    adjLaneUnsafe: false,
    allowSameDirLaneChange,
    holdCurrentLane,
    yieldSpeedNotLane: false,
    hasYieldStop: false,
    yieldStopDist: Infinity,
    yieldClearTime: 0,
    yieldBarrierGain: 0,
    yieldReason: null,
    svo: svoM.svo,
    svoPos: svoM.svoPos,
    egoScale: svoM.egoScale,
    courtesyYield: false,
    courtesyTargetSpeed: Infinity,
    isActivelyChangingLane: Boolean(laneDirective && (laneDirective.state === 'COMMITTED' || laneDirective.state === 'PREPARE' || laneDirective.allowOncomingBorrow)),
    hasActiveRedStop: Boolean(opts.activeStopLines && opts.activeStopLines.length > 0),
    stopDirective,
    obstaclePriorities,
  };

  const registerHardStop = (stopDist, clearTime, gain, reason, dirX = fx, dirY = fy, worldPt = null) => {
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

      stopDirective.active = true;
      stopDirective.stopDist = stopDist;
      if (worldPt) {
        scratch.stopPoint.x = worldPt.x;
        scratch.stopPoint.y = worldPt.y;
      } else {
        scratch.stopPoint.x = ego.x + dirX * stopDist;
        scratch.stopPoint.y = ego.y + dirY * stopDist;
      }
      scratch.stopDir.x = dirX;
      scratch.stopDir.y = dirY;
      stopDirective.stopPoint = scratch.stopPoint;
      stopDirective.stopDir = scratch.stopDir;
      stopDirective.clearTime = clearTime;
      stopDirective.barrierGain = gain;
      stopDirective.reason = reason;
    }
  };

  const entryDirX = hasGuideJ ? -inLeg.dirX : fx;
  const entryDirY = hasGuideJ ? -inLeg.dirY : fy;
  const entryWorldPt = hasGuideJ
    ? {
        x: ego.x + entryDirX * distToEntryStop,
        y: ego.y + entryDirY * distToEntryStop,
      }
    : null;

  // Register borrow-wait stop from LaneChangeManager if active
  if (waitingForOncomingBorrow && laneDirective && Number.isFinite(laneDirective.borrowWaitStopDist)) {
    registerHardStop(laneDirective.borrowWaitStopDist, 3.2, 420.0, 'borrow_wait', fx, fy, null);
  }

  const list = (perceivedVehicles || []).filter(
    (o) => o.isPhantom || Math.abs((o.z !== undefined ? o.z : (o.level || 0)) - egoZ) < elevSep
  );
  const perceivedPeds = egoZ < elevSep ? (opts.perceivedPedestrians || []) : [];
  const statSpeed = RULE_GEOMETRY.stationarySpeedThresh;
  const statDur = RULE_GEOMETRY.stationaryBlockSec;

  const isObsObservedStationary = (o) =>
    o.v < statSpeed && (o.observedStationarySec || 0) >= statDur;

  // Track mutual ties separately from hard physical conflicts so private creep can break symmetric standoffs
  let mutualStandoff = false;
  let hardBoxBlocked = false;
  let tieStopDist = Infinity;
  let tieClearTime = 1.6;
  let tieBarrierGain = 420.0;
  let tieReason = 'crossing';
  let tieDirX = entryDirX;
  let tieDirY = entryDirY;
  let tieWorldPt = entryWorldPt;
  let rivalActiveOrCloser = false;

  const recordTieStop = (stopDist, clearTime, gain, reason, dirX = entryDirX, dirY = entryDirY, worldPt = entryWorldPt) => {
    mutualStandoff = true;
    if (stopDist < tieStopDist) {
      tieStopDist = stopDist;
      tieClearTime = clearTime;
      tieBarrierGain = gain;
      tieReason = reason;
      tieDirX = dirX;
      tieDirY = dirY;
      tieWorldPt = worldPt;
    }
  };

  // 1. Oncoming intruder occupying our lane (stay in own lane, yield longitudinally)
  if (onRoad && !isOneWay && !alreadyInOncoming && ruleWeight >= 0.40) {
    for (let i = 0; i < list.length; i++) {
      const o = list[i];
      if (o.isPhantom || isObsObservedStationary(o)) continue;
      const dx = o.x - ego.x;
      const dy = o.y - ego.y;
      const along = dx * fx + dy * fy;
      const lat = -dx * fy + dy * fx;
      const cosRel = fx * Math.cos(o.theta) + fy * Math.sin(o.theta);
      if (cosRel >= -0.55 || along <= 0.5 || along >= 36.0) continue;

      let intruding = Math.abs(lat) < 2.65;
      if (!intruding && hasLaneFn && costmap.isWrongWay(o.x, o.y, o.theta, o.level ?? egoLevel)) {
        costmap.sampleLaneInfo(o.x, o.y, ego.theta, obsLane, undefined, undefined, o.level ?? egoLevel);
        if (obsLane.onRoad && obsLane.signedOff * desiredSign > -0.35) {
          intruding = true;
        }
      }
      if (intruding) {
        ctx.yieldForOncomingIntruder = true;
        setObsPriority(o.id, 1.0 + 0.50 * socialMul, 1.5 * socialMul, 'oncoming_intruder');
        registerHardStop(Math.max(0, along - (8.0 + o.v * 1.1)), 3.2, 520.0, 'oncoming_intruder', fx, fy, null);
      }
    }
  }

  // 1C. Ramp-to-mainline merge yield (yield smoothly to fast mainline expressway/arterial traffic)
  if (
    onRoad &&
    egoLane.roadClass === ROAD_CLASS.RAMP &&
    !egoApproachingJunction &&
    ruleWeight >= 0.45 &&
    ruleWaitSec < 5.0
  ) {
    let mergeAheadDist = Infinity;
    for (const dCheck of [10.0, 18.0, 26.0]) {
      const px = ego.x + fx * dCheck;
      const py = ego.y + fy * dCheck;
      const pLv = costmap.resolveLevel ? costmap.resolveLevel(px, py, egoLevel) : egoLevel;
      const pCls = costmap.sampleRoadClass ? costmap.sampleRoadClass(px, py, pLv) : 0;
      if (pCls === ROAD_CLASS.EXPRESSWAY || pCls === ROAD_CLASS.ARTERIAL) {
        mergeAheadDist = dCheck;
        break;
      }
    }
    if (Number.isFinite(mergeAheadDist)) {
      const etaEgo = mergeAheadDist / Math.max(2.5, ego.v);
      for (let i = 0; i < list.length; i++) {
        const o = list[i];
        if (o.isPhantom || isObsObservedStationary(o) || o.v < 1.8) continue;
        const oLv = o.level ?? egoLevel;
        costmap.sampleLaneInfo(o.x, o.y, o.theta, obsLane, undefined, undefined, oLv);
        if (
          !obsLane.onRoad ||
          (obsLane.roadClass !== ROAD_CLASS.EXPRESSWAY && obsLane.roadClass !== ROAD_CLASS.ARTERIAL)
        ) {
          continue;
        }
        const cosRel = fx * Math.cos(o.theta) + fy * Math.sin(o.theta);
        if (cosRel <= 0.35) continue;
        const dx = o.x - ego.x;
        const dy = o.y - ego.y;
        const along = dx * fx + dy * fy;
        const lat = Math.abs(-dx * fy + dy * fx);
        if (along < -22.0 || along > 10.0 || lat > 6.5) continue;
        const dObsToMerge = Math.max(0, mergeAheadDist - along);
        const etaObs = dObsToMerge / Math.max(2.5, o.v);
        if (etaObs >= etaEgo - 2.2 && etaObs <= etaEgo + 1.8) {
          ctx.rampMergeYield = true;
          setObsPriority(o.id, 1.0 + 0.72 * socialMul, 1.8 * socialMul, 'ramp_merge_yield');
          registerHardStop(Math.max(0, mergeAheadDist - 6.0), clamp(etaObs + 0.8, 0.9, 2.2), 380.0, 'ramp_merge', fx, fy, null);
        }
      }
    }
  }

  // 1B. Pedestrian crosswalk & roadway yielding (pure sidewalk walkers strictly excluded)
  if (ruleWeight >= 0.35 && perceivedPeds.length > 0) {
    const cwList = costmap && costmap.crosswalks ? costmap.crosswalks : null;
    const pedBuf = Math.max(RULE_GEOMETRY.pedCrosswalkBuffer, vehicleStopLineBuffer(ego)) + 1.2;
    const pedMaxDecel = RULE_GEOMETRY.pedYieldMaxDecel;
    let pedEgoGuideS = 0;
    if (turnGuide && turnGuide.points && turnGuide.points.length > 1) {
      const g0 = turnGuide.points[0];
      const ep = (ego.x - g0.x) * g0.tx + (ego.y - g0.y) * g0.ty;
      queryTurnGuide(turnGuide, ego.x, ego.y, egoGuideQ);
      pedEgoGuideS = ep < 0 ? ep : egoGuideQ.s;
    }

    for (let i = 0; i < perceivedPeds.length; i++) {
      const p = perceivedPeds[i];
      const dx = p.x - ego.x;
      const dy = p.y - ego.y;
      if (dx * dx + dy * dy > 36 * 36) continue;

      const onRoadway = Boolean(costmap && costmap.isWalkableWorld(p.x, p.y));
      const pState = p.pedState !== undefined ? p.pedState : 0;
      const isCrossing = pState === PED_STATE_CROSSING;
      let isUnsigWait = false;
      if (pState === PED_STATE_WAIT && cwList && p.crosswalkId >= 0 && p.crosswalkId < cwList.length) {
        const cw = cwList[p.crosswalkId];
        const sig = trafficLights ? trafficLights.getCrosswalkPedSignal(cw, simTime) : 'unsignalized';
        if (sig === 'unsignalized' && !egoInConflictBox && ruleWaitSec < 2.2) {
          let cwBlockedByVeh = false;
          for (let j = 0; j < list.length; j++) {
            const ov = list[j];
            if (ov.isPhantom) continue;
            const odx = ov.x - cw.cx;
            const ody = ov.y - cw.cy;
            if (Math.abs(odx * cw.ux + ody * cw.uy) <= cw.roadHalfWidth + 1.2 &&
                Math.abs(odx * cw.nx + ody * cw.ny) < cw.width * 0.5 + 2.25) {
              cwBlockedByVeh = true;
              break;
            }
          }
          isUnsigWait = !cwBlockedByVeh;
        }
      }
      if (!isCrossing && !onRoadway && !isUnsigWait) continue;

      const pvx = p.vx || 0;
      const pvy = p.vy || 0;

      // Path A: vehicle has an active junction turnGuide (covers straight/left/right exit crosswalks)
      let matchedGuide = false;
      if (turnGuide && turnGuide.points && turnGuide.points.length > 1) {
        const q0 = queryTurnGuide(turnGuide, p.x, p.y, obsGuideQ);
        const s0Ahead = q0.s - pedEgoGuideS;
        if (s0Ahead > 0.4 && s0Ahead < 26.0 && q0.dist < 8.0) {
          let hit = false;
          let hitSAhead = s0Ahead;
          if (q0.dist < 2.35 && (isCrossing || onRoadway)) {
            if (q0.dist > 2.0 && isCrossing) {
              const qNext = queryTurnGuide(turnGuide, p.x + pvx * 0.6, p.y + pvy * 0.6, obsGuideQ);
              if (qNext.dist <= q0.dist + 0.15) hit = true;
            } else {
              hit = true;
            }
          } else if (isUnsigWait && q0.dist < 4.5 && s0Ahead - 3.2 >= (ego.v * ego.v) / (2 * pedMaxDecel)) {
            hit = true;
          } else if (isCrossing || onRoadway) {
            const qPrevDist = q0.dist;
            for (let t = 0.6; t <= 2.4; t += 0.6) {
              const qt = queryTurnGuide(turnGuide, p.x + pvx * t, p.y + pvy * t, obsGuideQ);
              if (qt.s - pedEgoGuideS > 0.4 && qt.dist < 2.35 && qt.dist <= qPrevDist + 0.05) {
                const candSAhead = qt.s - pedEgoGuideS;
                const candStopDist = candSAhead - pedBuf;
                const dBrake = (ego.v * ego.v) / (2 * 3.8);
                const willClearBeforePed =
                  ego.v > 1.8 && candStopDist < dBrake - 0.3 && (candSAhead + 3.2) / ego.v < t - 0.55;
                if (!willClearBeforePed) {
                  hit = true;
                  hitSAhead = candSAhead;
                  break;
                }
              }
            }
          }
          if (hit) {
            matchedGuide = true;
            const stopDist = Math.max(0, hitSAhead - pedBuf);
            const sPt = clamp(pedEgoGuideS + stopDist, 0, turnGuide.totalLen);
            sampleTurnGuideAtS(turnGuide, sPt, predictedGuidePt);
            ctx.pedestrianYield = true;
            setObsPriority(p.id, 1.9, 0.8, 'pedestrian_yield');
            registerHardStop(
              stopDist,
              2.2,
              560.0,
              'pedestrian_yield',
              predictedGuidePt.tx,
              predictedGuidePt.ty,
              { x: predictedGuidePt.x, y: predictedGuidePt.y }
            );
            continue;
          }
        }
      }

      if (matchedGuide) continue;

      // Path B: straight/corridor check
      const along = dx * fx + dy * fy;
      if (along <= 0.4 || along >= 30.0) continue;
      const lat = -dx * fy + dy * fx;
      const vLat = -pvx * fy + pvy * fx;
      const absLat = Math.abs(lat);

      // Already passed our half-road and moving away
      if (absLat > 2.2 && lat * vLat > 0.15) continue;

      const inCorridor = absLat < 2.25 && (isCrossing || onRoadway);
      let enteringCorridor = false;
      if (!inCorridor && (isCrossing || onRoadway) && absLat < 7.5 && lat * vLat < -0.1) {
        const tEdge = (absLat - 2.15) / Math.abs(vLat);
        if (tEdge >= 0 && tEdge <= 3.0) {
          enteringCorridor = true;
          const candStopDist = along - pedBuf;
          const dBrake = (ego.v * ego.v) / (2 * 3.8);
          if (ego.v > 1.8 && candStopDist < dBrake - 0.3 && (along + 3.2) / ego.v < tEdge - 0.55) {
            enteringCorridor = false;
          }
        }
      }
      const unsigCurbYield =
        isUnsigWait && absLat < 5.5 && along - 3.4 >= (ego.v * ego.v) / (2 * pedMaxDecel);

      if (inCorridor || enteringCorridor || unsigCurbYield) {
        const stopDist = Math.max(0, along - pedBuf);
        ctx.pedestrianYield = true;
        setObsPriority(p.id, 1.9, 0.8, 'pedestrian_yield');
        registerHardStop(stopDist, 2.2, 560.0, 'pedestrian_yield', fx, fy, null);
      }
    }
  }

  // 2. Roundabout yield-to-circulating
  if (egoLevel === 0 && costmap && costmap.roundabouts && costmap.roundabouts.length > 0) {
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

    if (ctx.activeRoundabout) {
      const rb = ctx.activeRoundabout;
      const angEgo = Math.atan2(ego.y - rb.y, ego.x - rb.x);
      const dEgo = Math.hypot(ego.x - rb.x, ego.y - rb.y);
      for (let i = 0; i < list.length; i++) {
        const o = list[i];
        if (o.isPhantom || isObsObservedStationary(o)) continue;
        const orx = o.x - rb.x;
        const ory = o.y - rb.y;
        const dObs = Math.hypot(orx, ory);
        if (ctx.egoApproachingRoundabout && dObs > rb.islandRadius - 0.5 && dObs < rb.outerRadius + 1.5) {
          setObsPriority(o.id, 1.85, 2.2, 'roundabout_yield');
          if (ruleWeight >= 0.45 && ruleWaitSec < 5.5) {
            const tangDot = Math.cos(o.theta) * (ory / dObs) + Math.sin(o.theta) * (-orx / dObs);
            if (tangDot <= 0.25) continue;
            const upstreamRad = (((Math.atan2(ory, orx) - angEgo) % (Math.PI * 2)) + Math.PI * 2) % (Math.PI * 2);
            const arcDist = upstreamRad * dObs;
            if ((upstreamRad < 1.35 && o.v > 0.6 && arcDist < 8.0 + o.v * 2.5) || upstreamRad < 0.42) {
              ctx.roundaboutYield = true;
              const stopDist = Math.max(0, dEgo - (rb.outerRadius + 2.0));
              const clearTime = clamp((arcDist + 6.0) / Math.max(2.0, o.v), 1.0, 2.8);
              registerHardStop(stopDist, clearTime, 460.0, 'roundabout', fx, fy, null);
            }
          }
        } else if (ctx.egoInRoundabout && dObs >= rb.outerRadius + 0.5) {
          setObsPriority(o.id, 0.78, 0, 'roundabout_circulating');
        }
      }
    }
  }

  // 3A. Conflict-box occupancy, exit clearance & multi-lane scissor-cut protection
  const greenApproach = ctx.greenApproach;
  const clearingSignal = isSignalizedJunction && egoInConflictBox;
  let egoGuideS = 0;
  if (hasGuideJ && (greenApproach || clearingSignal || turnGuide.nearSideLeft)) {
    const guideEntry = turnGuide.points[0];
    const entryProjection = (ego.x - guideEntry.x) * guideEntry.tx + (ego.y - guideEntry.y) * guideEntry.ty;
    queryTurnGuide(turnGuide, ego.x, ego.y, egoGuideQ);
    egoGuideS = entryProjection < 0 ? entryProjection : egoGuideQ.s;
  }

  if (hasGuideJ && egoInConflictBox) {
    for (let i = 0; i < list.length; i++) {
      const o = list[i];
      if (o.isPhantom) continue;
      if (!isPointInJunctionBox(guideJ, o.x, o.y, 0.3) && !isInOpenZone(costmap, o.x, o.y, o.level ?? egoLevel)) {
        setObsPriority(o.id, 0.72, 0, 'ego_in_box');
      } else if (
        ruleWeight >= 0.45 &&
        turnGuide.turnType === 'left' &&
        !isObsObservedStationary(o) &&
        o.v > 1.0 &&
        ruleWaitSec < 3.0
      ) {
        const oCos = Math.cos(o.theta);
        const oSin = Math.sin(o.theta);
        const cosRel = fx * oCos + fy * oSin;
        const oppFarLeft = !turnGuide.nearSideLeft && cosRel < -0.35 && o.turnSignal === -1;
        if (
          oppFarLeft ||
          (cosRel < 0.25 && conflictsWithGuide(ego, turnGuide, egoGuideS, o, oCos, oSin, predictedGuidePt))
        ) {
          const dEgoCenter = Math.hypot(ego.x - guideJ.x, ego.y - guideJ.y);
          const dObsCenter = Math.hypot(o.x - guideJ.x, o.y - guideJ.y);
          const dPair = Math.hypot(o.x - ego.x, o.y - ego.y);
          if (
            dPair < 28.0 &&
            (dEgoCenter > dObsCenter + 1.2 ||
              (Math.abs(dEgoCenter - dObsCenter) <= 1.2 && ego.v + 0.8 < o.v))
          ) {
            ctx.leftTurnYield = true;
            ctx.yieldSpeedNotLane = true;
            setObsPriority(o.id, 1.0 + 0.80 * socialMul, 2.0 * socialMul, 'left_turn_yield');
            const stopD = oppFarLeft ? Math.max(0.5, dEgoCenter - 5.5) : Math.max(0.5, dPair - 6.8);
            registerHardStop(stopD, 1.8, 440.0, 'left_turn', fx, fy, null);
          }
        }
      }
    }
  }

  if (hasGuideJ && egoApproachingJunction && egoApproachProj < inLeg.mouthDist + 22.0 && ruleWeight >= 0.45) {
    const guideMid = turnGuide.points[Math.floor(turnGuide.points.length * 0.5)];
    const allowedLanes = turnGuide.allowedLaneIndices;
    const wrongLeft =
      isMultiLane &&
      turnGuide.turnType === 'left' &&
      (allowedLanes && allowedLanes.length > 0
        ? laneIndex > allowedLanes[allowedLanes.length - 1]
        : laneIndex > 0);
    const wrongRight =
      isMultiLane &&
      turnGuide.turnType === 'right' &&
      (allowedLanes && allowedLanes.length > 0
        ? laneIndex < allowedLanes[0]
        : laneIndex < laneCount - 1);

    for (let i = 0; i < list.length; i++) {
      const o = list[i];
      if (o.isPhantom) continue;
      if (Math.hypot(o.x - guideJ.x, o.y - guideJ.y) > guideJ.boxRadius + 16.0) continue;

      const obsStat = isObsObservedStationary(o);
      const obsInBox = isPointInJunctionBox(guideJ, o.x, o.y, 0.3);
      if (obsInBox) {
        const oCos = Math.cos(o.theta);
        const oSin = Math.sin(o.theta);
        const cosRel = fx * oCos + fy * oSin;
        if (greenApproach) {
          const obsAheadOfCenter = (o.x - guideJ.x) * fx + (o.y - guideJ.y) * fy;
          const oppLeftInBoxConflict =
            turnGuide.turnType === 'left' &&
            !turnGuide.nearSideLeft &&
            !obsStat &&
            ruleWaitSec < 3.2 &&
            cosRel < -0.55 &&
            o.turnSignal === -1 &&
            obsAheadOfCenter > 0.0;
          const outerRightClearing = wrongRight && o.turnSignal === 1 &&
            (o.vehicleParams?.totalLength ?? o.length ?? 4.4) > 5.0 &&
            (cosRel > 0.45 || oCos * outLeg.dirX + oSin * outLeg.dirY > 0.55) &&
            ((o.x - ego.x) * -fy + (o.y - ego.y) * fx) > 0.5;
          if (
            oppLeftInBoxConflict || outerRightClearing ||
            conflictsWithGuide(ego, turnGuide, egoGuideS, o, oCos, oSin, predictedGuidePt)
          ) {
            setObsPriority(
              o.id,
              oppLeftInBoxConflict ? 1.0 + 0.80 * socialMul : 1.55,
              oppLeftInBoxConflict ? 2.0 * socialMul : 1.0,
              oppLeftInBoxConflict ? 'left_turn_yield' : 'obs_in_box'
            );
            if (oppLeftInBoxConflict) {
              ctx.leftTurnYield = true;
            } else {
              ctx.hasCrossingConflict = true;
            }
            hardBoxBlocked = true;
            registerHardStop(
              distToEntryStop,
              2.4,
              480.0,
              oppLeftInBoxConflict ? 'left_turn' : 'crossing',
              entryDirX,
              entryDirY,
              entryWorldPt
            );
          }
          continue;
        }
        setObsPriority(o.id, 1.55, 1.0, 'obs_in_box');
        queryTurnGuide(turnGuide, o.x, o.y, obsGuideQ);
        const guideDist = obsGuideQ.dist;

        if (Math.abs(cosRel) < 0.72) {
          const toGuideDot = (guideMid.x - o.x) * oCos + (guideMid.y - o.y) * oSin;
          if (
            (o.v < 1.5 && guideDist < 5.2) ||
            guideDist < 4.4 ||
            (o.v >= 1.5 && toGuideDot > -2.5 && guideDist < 8.5)
          ) {
            ctx.hasCrossingConflict = true;
            hardBoxBlocked = true;
            registerHardStop(distToEntryStop, 2.4, 480.0, 'crossing', entryDirX, entryDirY, entryWorldPt);
          }
        } else if (cosRel <= -0.72) {
          const towardJ = (guideJ.x - o.x) * oCos + (guideJ.y - o.y) * oSin;
          if (turnGuide.turnType === 'left') {
            if (turnGuide.nearSideLeft && o.turnSignal === -1) {
              if (conflictsWithGuide(ego, turnGuide, egoGuideS, o, oCos, oSin, predictedGuidePt)) {
                ctx.leftTurnYield = true;
                hardBoxBlocked = true;
                setObsPriority(o.id, 1.0 + 0.80 * socialMul, 2.0 * socialMul, 'left_turn_yield');
                registerHardStop(distToEntryStop, 2.4, 480.0, 'left_turn', entryDirX, entryDirY, entryWorldPt);
              }
            } else if (isSignalizedJunction ? guideDist < 4.5 : towardJ > -2.5 || (o.v < 1.8 && guideDist < 4.5)) {
              ctx.leftTurnYield = true;
              hardBoxBlocked = true;
              setObsPriority(o.id, 1.0 + 0.80 * socialMul, 2.0 * socialMul, 'left_turn_yield');
              registerHardStop(distToEntryStop, 2.4, 480.0, 'left_turn', entryDirX, entryDirY, entryWorldPt);
            }
          } else if (guideDist < 3.1) {
            ctx.hasCrossingConflict = true;
            hardBoxBlocked = true;
            registerHardStop(distToEntryStop, 2.4, 480.0, 'crossing', entryDirX, entryDirY, entryWorldPt);
          }
        }
      } else if (wrongLeft || wrongRight) {
        // Multi-lane scissor-cut protection
        const dx = o.x - ego.x;
        const dy = o.y - ego.y;
        const along = dx * fx + dy * fy;
        const lat = -dx * fy + dy * fx;
        const cosRel = fx * Math.cos(o.theta) + fy * Math.sin(o.theta);
        const crossLane = (wrongLeft && lat < -1.5 && lat > -5.5) || (wrongRight && lat > 1.5 && lat < 5.5);
        const longTurn = wrongRight && o.turnSignal === 1 && (o.vehicleParams?.totalLength ?? o.length ?? 4.4) > 5.0;
        const rearClear = longTurn ? -(o.vehicleParams?.totalLength ?? o.length) * 0.5 : -4.5;
        if (crossLane && cosRel > 0.72 && along > rearClear && along < 10.5 && (o.v > 0.5 || along > 0.5 || longTurn)) {
          const obsClearing = wrongLeft && o.turnSignal === -1 && (o.v > 1.2 || Math.abs(along) < 5.5);
          const conflict =
            !greenApproach ||
            obsClearing ||
            longTurn ||
            conflictsWithGuide(ego, turnGuide, egoGuideS, o, Math.cos(o.theta), Math.sin(o.theta), predictedGuidePt);
          if (conflict) {
            ctx.hasCrossingConflict = true;
            setObsPriority(o.id, 1.55, 1.0, 'scissor_cut');
            const distance = greenApproach && obsClearing
              ? Math.max(distToEntryStop, egoApproachProj - inLeg.mouthDist)
              : distToEntryStop;
            registerHardStop(distance, 1.8, 440.0, 'crossing', entryDirX, entryDirY, {
              x: ego.x + entryDirX * distance,
              y: ego.y + entryDirY * distance,
            });
          }
        }
      }
    }
  }

  // 3B. Left-Turn Yielding (pure local kinematics + symmetric standoff creep, zero ID/axis bias!)
  if (turnGuide && turnGuide.turnType === 'left' && ruleWeight >= 0.45) {
    const jx = turnGuide.junctionX;
    const jy = turnGuide.junctionY;
    const pastCenter = (ego.x - jx) * fx + (ego.y - jy) * fy;
    if (hasGuideJ && egoApproachingJunction && egoApproachProj < inLeg.mouthDist + 20.0) {
      const distEgoToCenter = Math.hypot(ego.x - jx, ego.y - jy);
      for (let i = 0; i < list.length; i++) {
        const o = list[i];
        if (o.isPhantom || isObsObservedStationary(o)) continue;
        const dx = o.x - ego.x;
        const dy = o.y - ego.y;
        const along = dx * fx + dy * fy;
        const oCos = Math.cos(o.theta);
        const oSin = Math.sin(o.theta);
        const cosRel = fx * oCos + fy * oSin;
        if (cosRel >= -0.55 || along <= 0.5 || along >= 40.0) continue;
        const distObsToCenter = Math.hypot(o.x - jx, o.y - jy);
        const towardJ = (jx - o.x) * oCos + (jy - o.y) * oSin;
        const obsInBox = isPointInJunctionBox(guideJ, o.x, o.y, 0.3);
        const isOppLeft = o.turnSignal === -1;
        const oppLeftQueued =
          isOppLeft &&
          distObsToCenter < guideJ.boxRadius + 6.0 &&
          (!isSignalizedJunction || egoLightColor === 'green');
        if (greenApproach && obsInBox) continue;
        if (towardJ < -1.5 || (!obsInBox && o.v < 1.0 && !oppLeftQueued)) continue;

        if (isOppLeft && !obsInBox) {
          // Single-lane orthogonal opposing lefts follow non-intersecting near-side arcs
          if (turnGuide.nearSideLeft) continue;
          if (distObsToCenter < distEgoToCenter - 2.5) {
            ctx.leftTurnYield = true;
            rivalActiveOrCloser = true;
            setObsPriority(o.id, 1.0 + 0.70 * socialMul, 1.6 * socialMul, 'left_turn_yield');
            const tObs = Math.max(0, distObsToCenter - guideJ.boxRadius * 0.5) / Math.max(2.0, o.v);
            registerHardStop(distToEntryStop, clamp(tObs + 0.8, 0.9, 2.5), 460.0, 'left_turn', entryDirX, entryDirY, entryWorldPt);
          } else if (o.v > 1.2 && ego.v < 1.0 && distObsToCenter < distEgoToCenter + 3.5) {
            ctx.leftTurnYield = true;
            rivalActiveOrCloser = true;
            setObsPriority(o.id, 1.0 + 0.70 * socialMul, 1.6 * socialMul, 'left_turn_yield');
            const tObs = Math.max(0, distObsToCenter - guideJ.boxRadius * 0.5) / Math.max(2.0, o.v);
            registerHardStop(distToEntryStop, clamp(tObs + 0.8, 0.9, 2.4), 460.0, 'left_turn', entryDirX, entryDirY, entryWorldPt);
          } else if (Math.abs(distObsToCenter - distEgoToCenter) <= 2.5 && o.v <= 1.2 && ego.v <= 1.2) {
            // Symmetric mutual standoff between opposing left-turners -> private creep breaks deadlock
            setObsPriority(o.id, 1.35, 1.2, 'left_turn_tie');
            recordTieStop(distToEntryStop, 1.8, 420.0, 'left_turn', entryDirX, entryDirY, entryWorldPt);
          }
        } else {
          const tObs = isSignalizedJunction
            ? Math.max(0, towardJ - inLeg.mouthDist) / Math.max(2.0, o.v)
            : Math.max(0, distObsToCenter - guideJ.boxRadius * 0.5) / Math.max(2.0, o.v);
          const approachingConflict = isSignalizedJunction
            ? greenApproach &&
              tObs < 2.5 &&
              !hasQueuedLeader(o, list, oCos, oSin) &&
              conflictsWithGuide(ego, turnGuide, egoGuideS, o, oCos, oSin, predictedGuidePt)
            : distObsToCenter < guideJ.boxRadius + 15.0 || tObs < 3.4;
          if (obsInBox || (ruleWaitSec < 7.0 && o.v > 1.2 && approachingConflict)) {
            ctx.leftTurnYield = true;
            rivalActiveOrCloser = true;
            setObsPriority(o.id, 1.0 + 0.80 * socialMul, 2.0 * socialMul, 'left_turn_yield');
            registerHardStop(distToEntryStop, clamp(tObs + 0.8, 0.9, 2.8), 460.0, 'left_turn', entryDirX, entryDirY, entryWorldPt);
          }
        }
      }
    } else if (hasGuideJ && egoInConflictBox && pastCenter < 0.8) {
      for (let i = 0; i < list.length; i++) {
        const o = list[i];
        if (o.isPhantom || isObsObservedStationary(o) || o.turnSignal === -1 || o.v <= 1.8) continue;
        const dx = o.x - ego.x;
        const dy = o.y - ego.y;
        const along = dx * fx + dy * fy;
        const oCos = Math.cos(o.theta);
        const oSin = Math.sin(o.theta);
        const cosRel = fx * oCos + fy * oSin;
        if (cosRel >= -0.55 || along <= 0.5 || along >= 14.0) continue;
        const towardJ = (jx - o.x) * oCos + (jy - o.y) * oSin;
        if (towardJ <= -1.0) continue;
        if (clearingSignal && !conflictsWithGuide(ego, turnGuide, egoGuideS, o, oCos, oSin, predictedGuidePt)) continue;
        ctx.leftTurnYield = true;
        setObsPriority(o.id, 1.0 + 0.80 * socialMul, 2.0 * socialMul, 'left_turn_yield');
        registerHardStop(0.0, 1.4, 420.0, 'left_turn', fx, fy, null);
        break;
      }
    } else if (!hasGuideJ && pastCenter < 1.8 && ruleWaitSec < 5.0) {
      const distCenter = Math.max(0, -pastCenter);
      for (let i = 0; i < list.length; i++) {
        const o = list[i];
        if (o.isPhantom || isObsObservedStationary(o) || o.v <= 1.0) continue;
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
        setObsPriority(o.id, 1.0 + 0.80 * socialMul, 2.0 * socialMul, 'left_turn_yield');
        const stopDist = Math.max(0, distCenter - 4.2);
        const clearTime = clamp((along + 4.0) / Math.max(2.5, o.v), 1.0, 2.8);
        registerHardStop(stopDist, clearTime, 440.0, 'left_turn', fx, fy, null);
      }
    }
  }

  // 3C. Unsignalized Intersection Priority: First-Arrival -> Right-Hand Priority -> Private Creep
  if (
    hasGuideJ &&
    !isSignalizedJunction &&
    egoApproachingJunction &&
    egoApproachProj < inLeg.mouthDist + 18.0 &&
    ruleWeight >= 0.45
  ) {
    const dEgo = Math.max(0, egoApproachProj - inLeg.mouthDist);
    const etaEgo = dEgo / Math.max(2.5, ego.v);

    for (let i = 0; i < list.length; i++) {
      const o = list[i];
      if (o.isPhantom || isObsObservedStationary(o)) continue;
      if (Math.hypot(o.x - guideJ.x, o.y - guideJ.y) > guideJ.boxRadius + 20.0) continue;
      classifyVehicleAtJunction(guideJ, o, obsJClass);
      if (obsJClass.inBox || obsJClass.approachLegIdx === -1 || obsJClass.approachLegIdx === turnGuide.inLegIdx) {
        continue;
      }
      const dObs = Math.max(0, obsJClass.distToEntry);
      if (dObs > 18.0 || (o.v < 0.3 && dObs > 6.5) || (dObs > 9.0 && o.v < 1.5)) continue;
      const cosRel = fx * Math.cos(o.theta) + fy * Math.sin(o.theta);
      if (cosRel > 0.72 || cosRel < -0.72) continue;

      const etaObs = dObs / Math.max(2.5, o.v);
      // Right-hand side in y-down coords: dot(o - ego, (-fy, fx)) > 0 means rival is on Ego's RIGHT
      const oLeg = obsJClass.approachLeg;
      const egoRank = costmap.hasRoadHierarchy ? (ROAD_CLASS_META[inLeg.roadClass]?.priority ?? 2) : 2;
      const obsRank = costmap.hasRoadHierarchy ? (ROAD_CLASS_META[oLeg.roadClass]?.priority ?? 2) : 2;
      if (obsRank > egoRank) {
        if (dObs < 26.0 && (o.v > 0.8 || dObs < 10.0)) {
          ctx.hierarchyYield = true;
          rivalActiveOrCloser = true;
          setObsPriority(o.id, 1.68, 1.2, 'hierarchy_yield');
          registerHardStop(distToEntryStop, clamp(etaObs + 1.2, 1.0, 2.6), 460.0, 'hierarchy_yield', entryDirX, entryDirY, entryWorldPt);
        }
        continue;
      }
      if (egoRank > obsRank) {
        // Major road vehicle holds right-of-way over minor street approach
        continue;
      }

      const approachRightDot = turnGuide.inDirX * oLeg.dirY - turnGuide.inDirY * oLeg.dirX;
      const onEgoRight = approachRightDot > 0.25;

      if (dObs < dEgo - 2.8 && etaObs < etaEgo - 0.45) {
        ctx.hasCrossingConflict = true;
        rivalActiveOrCloser = true;
        setObsPriority(o.id, 1.55, 1.0, 'first_arrival');
        registerHardStop(distToEntryStop, clamp(etaObs + 1.4, 1.0, 2.6), 460.0, 'crossing', entryDirX, entryDirY, entryWorldPt);
      } else if (dEgo < dObs - 2.8 && etaEgo < etaObs - 0.45) {
        // Ego clearly arrived first
      } else if (o.v < 1.0 && ego.v < 1.0) {
        // Both stopped at unsignalized entry -> mutual standoff broken by private stochastic creep
        if (onEgoRight) {
          setObsPriority(o.id, 1.0 + 0.48 * socialMul, 0.8 * socialMul, 'right_hand_yield');
        }
        recordTieStop(distToEntryStop, 1.6, 420.0, 'crossing', entryDirX, entryDirY, entryWorldPt);
      } else if (onEgoRight) {
        ctx.hasCrossingConflict = true;
        if (o.v > 1.2) rivalActiveOrCloser = true;
        setObsPriority(o.id, 1.0 + 0.48 * socialMul, 0.8 * socialMul, 'right_hand_yield');
        registerHardStop(distToEntryStop, clamp(etaObs + 1.4, 1.0, 2.6), 460.0, 'crossing', entryDirX, entryDirY, entryWorldPt);
      }
    }
  }

  // 3C-bis. Uncontrolled right-turn on red (single/dual signal lights) yields to cross traffic entering outLeg
  if (
    hasGuideJ &&
    isSignalizedJunction &&
    turnGuide &&
    turnGuide.turnType === 'right' &&
    outLeg &&
    egoLightColor === 'uncontrolled' &&
    egoApproachingJunction &&
    egoApproachProj < inLeg.mouthDist + 18.0 &&
    ruleWeight >= 0.45
  ) {
    for (let i = 0; i < list.length; i++) {
      const o = list[i];
      if (o.isPhantom || isObsObservedStationary(o)) continue;
      if (Math.hypot(o.x - guideJ.x, o.y - guideJ.y) > guideJ.boxRadius + 26.0) continue;
      const oCos = Math.cos(o.theta);
      const oSin = Math.sin(o.theta);
      if (oCos * outLeg.dirX + oSin * outLeg.dirY <= 0.65) continue;
      const projAlongOut = (o.x - guideJ.x) * outLeg.dirX + (o.y - guideJ.y) * outLeg.dirY;
      if (projAlongOut < -guideJ.boxRadius - 24.0 || projAlongOut > outLeg.mouthDist + 6.0) continue;
      const obsInBoxNow = isPointInJunctionBox(guideJ, o.x, o.y, 0.3);
      if (!(o.v > 1.0 || (obsInBoxNow && o.v > 0.4))) continue;
      const tReach = Math.max(0, outLeg.mouthDist + 6.0 - projAlongOut) / Math.max(2.0, o.v);
      if (tReach < 2.8) {
        ctx.hasCrossingConflict = true;
        rivalActiveOrCloser = true;
        setObsPriority(o.id, 1.75, 1.8, 'right_turn_yield');
        registerHardStop(
          distToEntryStop,
          clamp(tReach, 0.9, 2.5),
          460.0,
          'crossing',
          entryDirX,
          entryDirY,
          entryWorldPt
        );
      }
    }
  }

  // 3D. Crossing-vehicle in-lane speed yield (right-hand priority + private creep for symmetric open-zone ties)
  if (
    !greenApproach &&
    (onRoad || turnGuide || egoInOpen) &&
    !allowOncomingBorrow &&
    ruleWeight >= 0.45 &&
    ruleWaitSec < 5.0
  ) {
    for (let i = 0; i < list.length; i++) {
      const o = list[i];
      if (o.isPhantom || isObsObservedStationary(o)) continue;
      if (hasGuideJ && egoInConflictBox && !isPointInJunctionBox(guideJ, o.x, o.y, 0.3)) continue;
      if (hasGuideJ && egoExitedBox && isPointInJunctionBox(guideJ, o.x, o.y, 0.3)) continue;
      const obsInOpen = isInOpenZone(costmap, o.x, o.y, o.level ?? egoLevel);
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
      if (clearingSignal && !conflictsWithGuide(ego, turnGuide, egoGuideS, o, oCos, oSin, predictedGuidePt)) continue;
      if (o.v < 0.7 && Math.abs(lat0) >= 2.25) continue;

      if (turnGuide && turnGuide.turnType === 'right' && obsInOpen && o.v > 1.0) {
        setObsPriority(o.id, 1.55, 0.8, 'right_turn_yield');
      } else if (lat0 > 1.2 && along > -1.2 && !(egoAtGreenLight && !obsInOpen)) {
        setObsPriority(o.id, 1.0 + 0.48 * socialMul, 0.6 * socialMul, 'right_hand_yield');
      } else if (obsInOpen && !egoInOpen) {
        setObsPriority(o.id, 1.48, 0.6, 'obs_in_open');
      } else if (egoInOpen && !obsInOpen && o.v < 2.0) {
        setObsPriority(o.id, 0.80, 0, 'ego_in_open');
      } else if (along > 0.5 && lat0 < -1.5 && ego.v > o.v + 1.0 && !obsInOpen) {
        setObsPriority(o.id, 0.92, 0, 'ego_ahead_cross');
      }

      // Both slow inside open zone/box and not nose-to-bumper -> local stochastic creep
      const bothInsideSlow =
        (egoInConflictBox || egoInOpen) &&
        (hasGuideJ ? isPointInJunctionBox(guideJ, o.x, o.y, 0.3) : obsInOpen) &&
        ego.v < 1.2 &&
        o.v < 1.2 &&
        !(Math.abs(lat0) < 1.8 && along > 0.5 && along < 5.5);
      if (bothInsideSlow) {
        recordTieStop(Math.max(0, along - 5.2), 1.4, 380.0, 'crossing', fx, fy, null);
        continue;
      }

      const vLat = -o.vx * fy + o.vy * fx;
      const vAlong = o.vx * fx + o.vy * fy;

      let shouldYield = false;
      let isTie = false;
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
              const rightTurnYields = Boolean(turnGuide && turnGuide.turnType === 'right' && obsInOpen);
              const simTie = !hasGuideJ && !egoInOpen && !obsInOpen && Math.abs(tCross - tEgo) < 1.25 && !egoAtGreenLight;
              if (obsHasBox || obsClearlyFirst || rightTurnYields) {
                shouldYield = true;
              } else if (simTie) {
                if (lat0 > 0) shouldYield = true;
                else if (Math.abs(lat0) < 1.5 && o.v < 1.0 && ego.v < 1.0) isTie = true;
              }
            }
          }
        }
      }

      const stopDist =
        hasGuideJ && egoApproachingJunction
          ? Math.min(distToEntryStop, Math.max(0, alongCross - 6.2))
          : Math.max(0, alongCross - 6.2);
      const clearTime = clamp(tCross + 0.95, 0.9, 2.6);
      if (shouldYield) {
        ctx.hasCrossingConflict = true;
        if (o.v > 1.2) rivalActiveOrCloser = true;
        registerHardStop(
          stopDist,
          clearTime,
          420.0,
          'crossing',
          hasGuideJ && egoApproachingJunction ? entryDirX : fx,
          hasGuideJ && egoApproachingJunction ? entryDirY : fy,
          hasGuideJ && egoApproachingJunction
            ? { x: ego.x + entryDirX * stopDist, y: ego.y + entryDirY * stopDist }
            : null
        );
      } else if (isTie) {
        recordTieStop(stopDist, clearTime, 400.0, 'crossing', fx, fy, null);
      }
    }
  }

  // 1D. Courtesy yield to adjacent-lane vehicles signaling toward Ego's lane (pure SVO, non-rule)
  if (
    onRoad &&
    isMultiLane &&
    ego.v > 0.5 &&
    !egoInConflictBox &&
    !ctx.hasYieldStop &&
    !mutualStandoff &&
    !ctx.hasActiveRedStop &&
    svoM.svo > 0.15 &&
    courtesyWaitSec < 2.5 &&
    (!laneDirective || laneDirective.state === 'KEEP')
  ) {
    for (let i = 0; i < list.length; i++) {
      const o = list[i];
      if (o.isPhantom || isObsObservedStationary(o)) continue;
      if (o.v <= 0.5 && ego.v <= 0.3) continue;
      const sig = o.turnSignal || 0;
      if (sig === 0) continue;
      const cosRel = fx * Math.cos(o.theta) + fy * Math.sin(o.theta);
      if (cosRel <= 0.72) continue;
      const dx = o.x - ego.x;
      const dy = o.y - ego.y;
      const along = dx * fx + dy * fy;
      if (along <= 0.2 || along >= 15.0) continue;
      const lat = -dx * fy + dy * fx;
      const absLat = Math.abs(lat);
      if (absLat <= 1.85 || absLat >= 5.2) continue;
      const signalingIntoEgo = (lat < 0 && sig === 1) || (lat > 0 && sig === -1);
      if (!signalingIntoEgo) continue;
      const dv = Math.max(0, ego.v - (o.v - 1.0));
      const reqDecel = (dv * dv) / Math.max(2.0, 2.0 * along);
      if (reqDecel <= 2.2) {
        ctx.courtesyYield = true;
        ctx.courtesyTargetSpeed = Math.min(ctx.courtesyTargetSpeed, Math.max(1.5, o.v - 1.2));
        setObsPriority(o.id, 1.0 + 0.65 * svoM.svoPos, 1.4 * svoM.svoPos, 'courtesy_merge');
      }
    }
  }

  // 4. Per-agent private stochastic standoff creep / backoff (breaks symmetric deadlocks with zero ID/clock coupling)
  if (arbiterState) {
    const rng = ruleRng || Math.random;
    const effSvo = svoM.svo * (1.0 - 0.75 * clamp(patienceRelief, 0, 1));
    const effCreepScale = clamp(1.0 + 0.65 * effSvo, 0.55, 1.65);
    const effBackoffScale = clamp(1.0 + 0.50 * effSvo, 0.60, 1.50);
    arbiterState.backoffTimer = Math.max(0, arbiterState.backoffTimer - planDt);
    arbiterState.creepTimer = Math.max(0, arbiterState.creepTimer - planDt);

    if (arbiterState.creepTimer > 0) {
      if (hardBoxBlocked || rivalActiveOrCloser) {
        arbiterState.creepTimer = 0;
        arbiterState.standoffSec = 0;
        arbiterState.backoffTimer = (0.35 + rng() * 0.55) * effBackoffScale;
      } else {
        // Assert priority locally during creep window (suppress tie-only yield!)
        mutualStandoff = false;
      }
    } else if (mutualStandoff && !hardBoxBlocked && ego.v < 1.0 && arbiterState.backoffTimer <= 0) {
      arbiterState.standoffSec += planDt;
      if (arbiterState.standoffSec >= arbiterState.creepThreshold * effCreepScale) {
        arbiterState.creepTimer = 2.6;
        arbiterState.standoffSec = 0;
        const pScale = clamp((driverParams ? driverParams.patienceSec : 2.2) / 2.2, 0.75, 1.35);
        arbiterState.creepThreshold = (0.22 + rng() * 0.78) * pScale;
        mutualStandoff = false;
      }
    } else if (!mutualStandoff) {
      arbiterState.standoffSec = Math.max(0, arbiterState.standoffSec - planDt * 2.0);
    }
  }

  if (mutualStandoff) {
    if (tieReason === 'left_turn') ctx.leftTurnYield = true;
    else ctx.hasCrossingConflict = true;
    registerHardStop(tieStopDist, tieClearTime, tieBarrierGain, tieReason, tieDirX, tieDirY, tieWorldPt);
  }

  // Unified yieldSpeedNotLane: NEVER fights an active/committed lane change from LaneChangeManager!
  if (ctx.pedestrianYield && ruleWeight >= 0.35) {
    ctx.yieldSpeedNotLane = true;
  } else if (laneDirective) {
    ctx.yieldSpeedNotLane = Boolean(laneDirective.holdLaneWeight > 0 && ruleWeight >= 0.45);
  } else {
    ctx.yieldSpeedNotLane = Boolean(
      (onRoad || turnGuide) &&
        !allowOncomingBorrow &&
        ruleWeight >= 0.45 &&
        (ctx.hasYieldStop ||
          ctx.slowLeadInLane ||
          ctx.hasCrossingConflict ||
          ctx.yieldForOncomingIntruder ||
          ctx.roundaboutYield ||
          ctx.leftTurnYield ||
          ctx.waitingForOncomingBorrow)
    );
  }

  return ctx;
}
