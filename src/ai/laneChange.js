import * as mathCore from '../core/math.js';
import { RULE_GEOMETRY, ROAD_CLASS, getSvoMetrics, isHeavyVehicle as presetIsHeavyVehicle } from '../core/presets.js';
import {
  getLaneCenterOffset,
  SOLID_BIT_WHITE,
  SOLID_BIT_YELLOW,
  SOLID_BIT_GORE,
  SOLID_BIT_JUNCTION,
} from '../map/costmap.js';

const clamp = mathCore.clamp;

const DEFAULT_VEHICLE_LENGTH = 4.4;
const DEFAULT_VEHICLE_WIDTH = 1.9;
const BASE_PAIR_LENGTH = 8.8;
const HEAVY_KEEP_RIGHT_WEIGHT = 0.85;
const SIDE_CLEARANCE_MARGIN = 1.2;
const REAR_SCAN_DIST = 26.0;
const FRONT_SCAN_DIST = 24.0;
const HEAVY_OVERTAKE_SCALE = 1.8;

export function getVehicleKeepRightWeight(veh) {
  if (!veh) return 0;
  const vp = veh.vehicleParams;
  if (vp && Number.isFinite(vp.keepRightWeight)) return vp.keepRightWeight;
  if (Number.isFinite(veh.keepRightWeight)) return veh.keepRightWeight;
  return 0;
}

export function isHeavyVehicle(veh) {
  if (!veh) return false;
  if (veh.vehicleParams && Number.isFinite(veh.vehicleParams.keepRightWeight)) {
    return presetIsHeavyVehicle(veh);
  }
  return getVehicleKeepRightWeight(veh) >= HEAVY_KEEP_RIGHT_WEIGHT;
}

function getVehicleTotalLength(veh) {
  if (!veh) return DEFAULT_VEHICLE_LENGTH;
  const vp = veh.vehicleParams;
  if (vp) {
    if (Number.isFinite(vp.totalLength)) return vp.totalLength;
    if (Number.isFinite(vp.length)) return vp.length;
  }
  if (Number.isFinite(veh.totalLength)) return veh.totalLength;
  if (Number.isFinite(veh.length)) return veh.length;
  return DEFAULT_VEHICLE_LENGTH;
}

function getVehicleBodyLength(veh) {
  if (!veh) return DEFAULT_VEHICLE_LENGTH;
  const vp = veh.vehicleParams;
  if (vp && Number.isFinite(vp.length)) return vp.length;
  if (Number.isFinite(veh.length)) return veh.length;
  return getVehicleTotalLength(veh);
}

function getVehicleWidth(veh) {
  if (!veh) return DEFAULT_VEHICLE_WIDTH;
  const vp = veh.vehicleParams;
  if (vp && Number.isFinite(vp.width)) return vp.width;
  if (Number.isFinite(veh.width)) return veh.width;
  return DEFAULT_VEHICLE_WIDTH;
}

// Absolute OBB (tractor + trailer, if any) projection onto a unit axis.
// Prefers the shared geometry helper; falls back to a tractor-front-anchored
// bounding rectangle when only plain geometry fields are available.
function projectVehicle(veh, axisX, axisY, out) {
  const hasGeom =
    veh &&
    (veh.vehicleParams || Number.isFinite(veh.length) || Number.isFinite(veh.totalLength));
  if (hasGeom && typeof mathCore.getVehicleProjection === 'function') {
    return mathCore.getVehicleProjection(veh, axisX, axisY, out);
  }
  const totalLen = getVehicleTotalLength(veh);
  const bodyLen = getVehicleBodyLength(veh);
  const width = getVehicleWidth(veh);
  const th = veh && Number.isFinite(veh.theta) ? veh.theta : 0;
  const c = Math.cos(th);
  const s = Math.sin(th);
  const cx = veh ? veh.x || 0 : 0;
  const cy = veh ? veh.y || 0 : 0;
  const centerProj = cx * axisX + cy * axisY;
  const headingDot = c * axisX + s * axisY;
  const widthDot = -s * axisX + c * axisY;
  const frontProj = centerProj + bodyLen * 0.5 * headingDot;
  const tailProj = frontProj - totalLen * headingDot;
  const halfWidth = width * 0.5 * Math.abs(widthDot);
  out.min = Math.min(frontProj, tailProj) - halfWidth;
  out.max = Math.max(frontProj, tailProj) + halfWidth;
  return out;
}

function isArterialOrExpressway(roadClass) {
  return (
    roadClass === ROAD_CLASS.ARTERIAL ||
    roadClass === ROAD_CLASS.EXPRESSWAY ||
    roadClass === 0 ||
    roadClass === undefined ||
    roadClass === null
  );
}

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

export class LaneChangeManager {
  constructor() {
    this.state = 'KEEP';
    this.targetLaneIdx = 0;
    this.desiredLaneIdx = -1;
    this.prepareTimer = 0;
    this.cooldownTimer = 0;
    this.slowLeadTimer = 0;
    this.borrowClearTimer = 0;
    this.lastDesiredSign = 0;
    this.commitReason = 'keep';
    this.lastFromLaneIdx = -1;
    this.lastChangeCooldown = 0;

    this._egoLane = makeLaneScratch();
    this._obsLane = makeLaneScratch();
    this._egoProj = { min: 0, max: 0 };
    this._obsProj = { min: 0, max: 0 };
    this._directive = {
      state: 'KEEP',
      currentLaneIdx: 0,
      targetLaneIdx: 0,
      targetLaneOff: null,
      holdLaneWeight: 0,
      allowLaneDeviation: false,
      allowOncomingBorrow: false,
      useUndirectedFlow: false,
      blockageAhead: false,
      borrowWaitStopDist: Infinity,
      desiredTurnSignal: 0,
      nearestBlockAlong: Infinity,
      slowLeadInLane: false,
      reason: 'keep',
      gapSeekSpeedScale: 1.0,
    };
  }

  reset() {
    this.state = 'KEEP';
    this.targetLaneIdx = 0;
    this.desiredLaneIdx = -1;
    this.prepareTimer = 0;
    this.cooldownTimer = 0;
    this.slowLeadTimer = 0;
    this.borrowClearTimer = 0;
    this.lastDesiredSign = 0;
    this.commitReason = 'keep';
    this.lastFromLaneIdx = -1;
    this.lastChangeCooldown = 0;
  }

  getState() {
    return {
      state: this.state,
      targetLaneIdx: this.targetLaneIdx,
      desiredLaneIdx: this.desiredLaneIdx,
      prepareTimer: this.prepareTimer,
      cooldownTimer: this.cooldownTimer,
      slowLeadTimer: this.slowLeadTimer,
      borrowClearTimer: this.borrowClearTimer,
      lastDesiredSign: this.lastDesiredSign,
      commitReason: this.commitReason,
      lastFromLaneIdx: this.lastFromLaneIdx,
      lastChangeCooldown: this.lastChangeCooldown,
    };
  }

  setState(snap) {
    if (!snap) {
      this.reset();
      return;
    }
    this.state = snap.state || 'KEEP';
    this.targetLaneIdx = snap.targetLaneIdx || 0;
    this.desiredLaneIdx = snap.desiredLaneIdx !== undefined ? snap.desiredLaneIdx : -1;
    this.prepareTimer = snap.prepareTimer || 0;
    this.cooldownTimer = snap.cooldownTimer || 0;
    this.slowLeadTimer = snap.slowLeadTimer || 0;
    this.borrowClearTimer = snap.borrowClearTimer || 0;
    this.lastDesiredSign = snap.lastDesiredSign || 0;
    this.commitReason = snap.commitReason || 'keep';
    this.lastFromLaneIdx = snap.lastFromLaneIdx !== undefined ? snap.lastFromLaneIdx : -1;
    this.lastChangeCooldown = snap.lastChangeCooldown || 0;
  }

  _writeDirective(
    state,
    currentLaneIdx,
    targetLaneIdx,
    targetLaneOff,
    holdLaneWeight,
    allowLaneDeviation,
    allowOncomingBorrow,
    useUndirectedFlow,
    blockageAhead,
    borrowWaitStopDist,
    desiredTurnSignal,
    nearestBlockAlong,
    slowLeadInLane,
    reason = 'keep',
    gapSeekSpeedScale = 1.0
  ) {
    const d = this._directive;
    d.state = state;
    d.currentLaneIdx = currentLaneIdx;
    d.targetLaneIdx = targetLaneIdx;
    d.targetLaneOff = targetLaneOff;
    d.holdLaneWeight = holdLaneWeight;
    d.allowLaneDeviation = allowLaneDeviation;
    d.allowOncomingBorrow = allowOncomingBorrow;
    d.useUndirectedFlow = useUndirectedFlow;
    d.blockageAhead = blockageAhead;
    d.borrowWaitStopDist = borrowWaitStopDist;
    d.desiredTurnSignal = desiredTurnSignal;
    d.nearestBlockAlong = nearestBlockAlong;
    d.slowLeadInLane = slowLeadInLane;
    d.reason = reason;
    d.gapSeekSpeedScale = gapSeekSpeedScale;
    return d;
  }

  _isAtRedStopLine(obs, trafficLights, simTime, turnTypeHint = null) {
    if (!trafficLights || !trafficLights.enabled) return false;
    const hasRedAt = (t, tt) => {
      const sls = trafficLights.getActiveStopLinesForAgent(obs, t, tt);
      for (let i = 0; i < sls.length; i++) {
        if (sls[i].color === 'red' && sls[i].s0 > -31.5) return true;
      }
      return false;
    };
    if (hasRedAt(simTime, null)) return true;
    if (turnTypeHint && hasRedAt(simTime, turnTypeHint)) return true;
    // Green-onset discharge grace: vehicles stopped at a stop line that was red <= 3.5s ago
    // are waiting for the startup wave to reach them, never stalled breakdown obstacles.
    if ((obs.v || 0) < 1.2) {
      const tPrev = simTime - 3.0;
      if (hasRedAt(tPrev, null)) return true;
      if (turnTypeHint && hasRedAt(tPrev, turnTypeHint)) return true;
    }
    return false;
  }

  _isNearJunctionApproach(obs, costmap, level = 0) {
    const junctions = costmap && costmap.junctions;
    if (!junctions || junctions.length === 0) return false;
    const oCos = Math.cos(obs.theta);
    const oSin = Math.sin(obs.theta);
    for (let i = 0; i < junctions.length; i++) {
      const j = junctions[i];
      if ((j.level || 0) !== level) continue;
      const maxR = (j.boxRadius || 10.0) + 18.0;
      const dx = j.x - obs.x;
      const dy = j.y - obs.y;
      if (dx * dx + dy * dy <= maxR * maxR && dx * oCos + dy * oSin > -1.0) {
        return true;
      }
    }
    return false;
  }

  _isQueuedTraffic(obs, list, costmap, trafficLights, simTime, isMultiLane, level = 0, qOpts = null) {
    const turnTypeHint = qOpts && qOpts.turnType ? qOpts.turnType : null;
    const singleTurnLane = Boolean(qOpts && qOpts.singleTurnLane);
    if (this._isAtRedStopLine(obs, trafficLights, simTime, turnTypeHint)) return true;
    if ((!isMultiLane || singleTurnLane) && this._isNearJunctionApproach(obs, costmap, level)) return true;

    // Follow same-direction queue chain up to 10 vehicles ahead (supports long queues & heavy vehicles)
    let curX = obs.x;
    let curY = obs.y;
    let curTheta = obs.theta;
    let curId = obs.id;
    const visited = new Set([curId]);
    for (let hop = 0; hop < 10; hop++) {
      const hfx = Math.cos(curTheta);
      const hfy = Math.sin(curTheta);
      let bestLead = null;
      let bestAlong = Infinity;
      for (let i = 0; i < list.length; i++) {
        const c = list[i];
        if (c.isPhantom || c.id === curId || visited.has(c.id)) continue;
        if ((c.level || 0) !== level) continue;
        const dx = c.x - curX;
        const dy = c.y - curY;
        const along = dx * hfx + dy * hfy;
        const lat = Math.abs(-dx * hfy + dy * hfx);
        const headingDot = hfx * Math.cos(c.theta) + hfy * Math.sin(c.theta);
        if (along >= 1.0 && along <= 18.0 && lat < 2.35 && headingDot > 0.6 && along < bestAlong) {
          bestAlong = along;
          bestLead = c;
        }
      }
      if (!bestLead) break;
      visited.add(bestLead.id);
      // Moving leader directly ahead of the stopped chain means the queue is actively discharging
      if (bestLead.v >= 0.45) return true;
      if (this._isAtRedStopLine(bestLead, trafficLights, simTime, turnTypeHint)) return true;
      if ((!isMultiLane || singleTurnLane) && this._isNearJunctionApproach(bestLead, costmap, level)) return true;
      curX = bestLead.x;
      curY = bestLead.y;
      curTheta = bestLead.theta;
      curId = bestLead.id;
    }
    return false;
  }

  update(ego, costmap, perceived, opts = {}) {
    const dt = opts.dt !== undefined ? opts.dt : 0.0667;
    const driverParams = opts.driverParams || null;
    const patienceRelief = opts.patienceRelief || 0;
    const targetLanePreference =
      opts.targetLanePreference !== undefined ? opts.targetLanePreference : null;
    const allowedLaneIndices = opts.allowedLaneIndices || null;
    const activeStopLines = opts.activeStopLines || null;
    const waitingAtRedLight = Boolean(opts.waitingAtRedLight);
    const hasYieldStop = Boolean(opts.hasYieldStop);
    const egoInConflictBox = Boolean(opts.egoInConflictBox);
    const distToJunctionEntry =
      opts.distToJunctionEntry !== undefined ? opts.distToJunctionEntry : Infinity;
    const upcomingLeftTurn = Boolean(opts.upcomingLeftTurn);
    const turnType = opts.turnType || null;
    const trafficLights = opts.trafficLights || null;
    const simTime = opts.simTime || 0;
    const heavyKeepRightEnabled =
      opts.heavyKeepRightEnabled !== undefined ? Boolean(opts.heavyKeepRightEnabled) : true;
    const heavyVehicle = isHeavyVehicle(ego);
    const heavyKeepRightActive = heavyVehicle && heavyKeepRightEnabled;

    const targetSpeed = driverParams ? driverParams.targetSpeed : 8.2;
    const ruleWeight = driverParams ? driverParams.ruleWeight : 1.0;
    const svoGapScale = getSvoMetrics(driverParams).gapScale;
    const hasActiveRedStop = Boolean(
      activeStopLines && activeStopLines.length > 0 && activeStopLines.some((sl) => sl.color === 'red')
    );

    this.cooldownTimer = Math.max(0, this.cooldownTimer - dt);
    this.lastChangeCooldown = Math.max(0, this.lastChangeCooldown - dt);

    const egoLevel = ego.level || 0;
    const effTargetSpeed =
      costmap && costmap.hasRoadHierarchy && typeof costmap.getEffectiveSpeedLimit === 'function'
        ? clamp((costmap.getEffectiveSpeedLimit(ego.x, ego.y, egoLevel) || 8.2) * (targetSpeed / 8.2), 3.8, targetSpeed + 1.8)
        : targetSpeed;
    const hasLaneFn = Boolean(costmap && costmap.sampleLaneInfo);
    const egoLane = this._egoLane;
    if (hasLaneFn) {
      costmap.sampleLaneInfo(ego.x, ego.y, ego.theta, egoLane, undefined, undefined, egoLevel);
    } else {
      egoLane.onRoad = false;
    }

    if (!egoLane.onRoad || egoInConflictBox) {
      const keepBorrow =
        egoLane.onRoad &&
        !egoInConflictBox &&
        (this.state === 'BORROW_COMMITTED' || this.state === 'BORROW_RETURN');
      if (!keepBorrow) {
        if (this.state === 'PREPARE' || this.state === 'COMMITTED') {
          this.state = 'KEEP';
          this.desiredLaneIdx = -1;
          this.prepareTimer = 0;
        }
        this.slowLeadTimer = Math.max(0, this.slowLeadTimer - dt * 1.5);
        return this._writeDirective(
          'KEEP',
          0,
          0,
          null,
          0,
          false,
          false,
          false,
          false,
          Infinity,
          0,
          Infinity,
          false
        );
      }
    }

    const desiredSign = egoLane.desiredSign;
    const isOneWay = Boolean(egoLane.isOneWay);
    const hw = egoLane.halfWidth;
    const laneCount = Math.max(1, egoLane.laneCount || egoLane.lanesPerDir || 1);
    const laneWidth = egoLane.laneWidth || (isOneWay ? (2 * hw) / laneCount : hw / laneCount);
    const curIdx = clamp(egoLane.laneIndex || 0, 0, laneCount - 1);
    const rdx = egoLane.dirX;
    const rdy = egoLane.dirY;
    let clearSegAhead =
      opts.clearSegmentAhead !== undefined ? opts.clearSegmentAhead : Infinity;
    if (heavyKeepRightActive && opts.clearSegmentAhead === undefined && costmap && Array.isArray(costmap.junctions)) {
      const jList = costmap.junctions;
      for (let ji = 0; ji < jList.length; ji++) {
        const j = jList[ji];
        if (!j || (j.level || 0) !== egoLevel) continue;
        const dxJ = j.x - ego.x;
        const dyJ = j.y - ego.y;
        const fwd = dxJ * rdx + dyJ * rdy;
        if (fwd <= 0) continue;
        const lat = Math.abs(dxJ * -rdy + dyJ * rdx);
        if (lat > hw + 4.0) continue;
        const dClear = fwd - (j.boxRadius || 10.0);
        if (dClear < clearSegAhead) clearSegAhead = dClear;
      }
    }
    if (Number.isFinite(distToJunctionEntry) && distToJunctionEntry < clearSegAhead) {
      clearSegAhead = distToJunctionEntry;
    }
    const fx = Math.cos(ego.theta);
    const fy = Math.sin(ego.theta);
    const isMultiLane = laneCount >= 2;
    const alreadyInOncoming = !isOneWay && egoLane.signedOff * desiredSign < -0.15;
    const egoTotalLength = getVehicleTotalLength(ego);
    const egoProj = this._egoProj;
    projectVehicle(ego, fx, fy, egoProj);

    if (this.lastDesiredSign !== 0 && this.lastDesiredSign !== desiredSign) {
      this.state = 'KEEP';
      this.targetLaneIdx = curIdx;
      this.desiredLaneIdx = -1;
      this.prepareTimer = 0;
    }
    this.lastDesiredSign = desiredSign;

    const lockedIdx =
      this.state === 'COMMITTED' ? clamp(this.targetLaneIdx, 0, laneCount - 1) : curIdx;
    const lockedOff = getLaneCenterOffset(lockedIdx, desiredSign, hw, laneCount, isOneWay);
    const obsLane = this._obsLane;
    const list = perceived || [];

    const inSingleAllowedTurnLane = Boolean(
      isMultiLane &&
        allowedLaneIndices &&
        allowedLaneIndices.length === 1 &&
        allowedLaneIndices[0] === curIdx
    );
    const queueOpts = {
      turnType,
      singleTurnLane: inSingleAllowedTurnLane || (!isMultiLane && turnType === 'left'),
    };

    // 1. Scan own lane for observed stationary blockage (NO isStalled oracle!) and slow moving leaders
    let blockageAhead = false;
    let nearestBlockAlong = Infinity;
    let slowLeadInLane = false;
    let slowLeadV = Infinity;
    const statSpeed = RULE_GEOMETRY.stationarySpeedThresh;
    const statDur = RULE_GEOMETRY.stationaryBlockSec;

    for (let i = 0; i < list.length; i++) {
      const o = list[i];
      if (o.isPhantom) continue;
      const dx = o.x - ego.x;
      const dy = o.y - ego.y;
      const along = dx * fx + dy * fy;
      const lat = -dx * fy + dy * fx;
      const roadAlong = dx * rdx + dy * rdy;

      // Stationary blockage check using observed duration + not waiting at red light
      if (o.v < statSpeed) {
        costmap.sampleLaneInfo(o.x, o.y, ego.theta, obsLane, undefined, undefined, o.level ?? egoLevel);
        const sameCorridor =
          obsLane.onRoad && Math.abs(obsLane.dirX * rdx + obsLane.dirY * rdy) > 0.72;
        const obsStatSec = o.observedStationarySec || 0;
        const isObservedStationary =
          obsStatSec >= statDur ||
          (!isMultiLane && alreadyInOncoming && roadAlong > -6.5 && roadAlong < 18.0);
        if (sameCorridor && isObservedStationary) {
          let inOwn = false;
          if (isMultiLane) {
            inOwn =
              (isOneWay || obsLane.signedOff * obsLane.desiredSign > 0) &&
              Math.abs(obsLane.signedOff - lockedOff) < Math.max(1.9, laneWidth * 0.6) &&
              roadAlong > -2.5 &&
              roadAlong < 22.0;
          } else {
            const obsSide = obsLane.signedOff * desiredSign;
            const obsLatErr = Math.abs(obsLane.signedOff - lockedOff);
            inOwn =
              (isOneWay || obsSide > -0.25) &&
              obsLatErr < 3.4 &&
              (alreadyInOncoming
                ? roadAlong > -6.5 && roadAlong < 18.0
                : roadAlong > -5.5 && roadAlong < 26.0);
          }
          if (
            inOwn &&
            !(o.turnSignal && o.turnSignal !== 0 && distToJunctionEntry < 75.0) &&
            !this._isQueuedTraffic(o, list, costmap, trafficLights, simTime, isMultiLane, egoLevel, queueOpts)
          ) {
            blockageAhead = true;
            if (roadAlong > -1.0 && roadAlong < nearestBlockAlong) {
              nearestBlockAlong = roadAlong;
            }
            continue;
          }
        }
      }

      // Moving slow leader check (triggers whenever leader is noticeably slower than desired cruise speed)
      const cosRel = fx * Math.cos(o.theta) + fy * Math.sin(o.theta);
      if (
        cosRel > 0.72 &&
        along > 0.5 &&
        along < 28.0 &&
        Math.abs(lat) < Math.max(2.05, laneWidth * 0.56) &&
        o.v < effTargetSpeed - 1.2
      ) {
        slowLeadInLane = true;
        if (o.v < slowLeadV) slowLeadV = o.v;
      }
    }

    if (slowLeadInLane && slowLeadV < effTargetSpeed - 1.4) {
      this.slowLeadTimer += dt * clamp((effTargetSpeed - slowLeadV) / 2.8, 0.65, 1.35);
    } else {
      this.slowLeadTimer = Math.max(0, this.slowLeadTimer - dt * 1.5);
    }

    // 2. Multi-lane same-direction lane change state machine (generic N lanes)
    if (isMultiLane) {
      const inAllowedTurnLane = Boolean(
        allowedLaneIndices && allowedLaneIndices.length > 0 && allowedLaneIndices.includes(curIdx)
      );
      const inForbiddenTurnLane = Boolean(
        allowedLaneIndices && allowedLaneIndices.length > 0 && !allowedLaneIndices.includes(curIdx)
      );
      const allowWrongLaneCutIn = inForbiddenTurnLane && distToJunctionEntry > 2.5;
      let minRedStopMargin = Infinity;
      if (hasActiveRedStop && activeStopLines) {
        const fallbackBuf = Math.max(2.6, egoTotalLength * 0.5 + 0.4);
        for (let i = 0; i < activeStopLines.length; i++) {
          const sl = activeStopLines[i];
          if (sl.color !== 'red' || sl.s0 > 0.5) continue;
          const buf = sl.stopBuffer !== undefined ? sl.stopBuffer : fallbackBuf;
          const margin = -buf - sl.s0;
          if (margin < minRedStopMargin) minRedStopMargin = margin;
        }
      }
      const blockedByCloseRedLine =
        hasActiveRedStop && minRedStopMargin < Math.max(3.8, egoTotalLength * 0.42);

      const checkTargetLane = (candIdx, isMandatory, slowCutIn = false) => {
        const candOff = getLaneCenterOffset(candIdx, desiredSign, hw, laneCount, isOneWay);
        let minFrontLeadV = Infinity;
        let minFrontGap = Infinity;
        let minRearGap = Infinity;
        let minRearV = Infinity;
        let emergencyConflict = false;
        let safe = true;
        const roadEgoProj = this._obsProj;
        projectVehicle(ego, rdx, rdy, roadEgoProj);
        const egoMin = roadEgoProj.min;
        const egoMax = roadEgoProj.max;
        const obsProj = { min: 0, max: 0 };

        for (let i = 0; i < list.length; i++) {
          const o = list[i];
          if (o.isPhantom) continue;

          projectVehicle(o, rdx, rdy, obsProj);
          const obsMin = obsProj.min;
          const obsMax = obsProj.max;
          if (obsMax < egoMin - REAR_SCAN_DIST || obsMin > egoMax + FRONT_SCAN_DIST) continue;

          costmap.sampleLaneInfo(o.x, o.y, ego.theta, obsLane, undefined, undefined, o.level ?? egoLevel);
          if (
            !obsLane.onRoad ||
            Boolean(obsLane.isOneWay) !== isOneWay ||
            obsLane.desiredSign !== desiredSign ||
            (isOneWay && obsLane.dirX * rdx + obsLane.dirY * rdy <= 0.72) ||
            Math.abs(obsLane.signedOff - candOff) >= Math.max(1.8, laneWidth * 0.55)
          ) {
            continue;
          }

          // Scale clearance windows and TTC margins by combined total length (incl. trailers).
          const pairScale = clamp(
            (egoTotalLength + getVehicleTotalLength(o)) / BASE_PAIR_LENGTH,
            1.0,
            2.4
          );
          const sideMargin =
            (slowCutIn && o.v < 3.0 ? 0.75 : SIDE_CLEARANCE_MARGIN) * pairScale;

          // Side-by-side physical overlap (longitudinal projection overlap)
          if (obsMax > egoMin - sideMargin && obsMin < egoMax + sideMargin) {
            safe = false;
            emergencyConflict = true;
            continue;
          }

          // Rear approaching vehicle TTC gap check
          if (obsMax <= egoMin - sideMargin) {
            const gap = egoMin - obsMax;
            if (gap > REAR_SCAN_DIST) continue;
            if (gap < minRearGap) {
              minRearGap = gap;
              minRearV = o.v;
            }
            const vClose = o.v - ego.v;
            const politeRearGap =
              slowCutIn && o.v < 3.0
                ? 1.6 * pairScale * Math.min(1.0, svoGapScale)
                : 2.2 * pairScale * svoGapScale;
            if (gap < politeRearGap) {
              safe = false;
              if (gap < 1.5 * pairScale) emergencyConflict = true;
            } else if (vClose > 0.3) {
              const ttc = gap / vClose;
              if (ttc < 2.2 * pairScale * svoGapScale || gap < (4.5 + vClose * 1.4) * pairScale * svoGapScale) {
                safe = false;
                if (ttc < 0.75 * pairScale) emergencyConflict = true;
              }
            }
            continue;
          }

          // Front vehicle in target lane TTC & forward merge-room check
          if (obsMin >= egoMax + sideMargin) {
            const gap = obsMin - egoMax;
            if (gap > FRONT_SCAN_DIST) continue;
            const vClose = ego.v - o.v;
            if (vClose > 0.5 && gap / vClose < 1.8 * pairScale * svoGapScale) {
              safe = false;
              if (gap < 1.5 * pairScale || gap / vClose < 0.75 * pairScale) emergencyConflict = true;
            }
            // Geometric merge-room check: a low-speed vehicle (especially a bus/truck) cannot
            // laterally swing into a queued lane when a stopped leader sits immediately ahead.
            if (o.v < 2.2 && (slowCutIn || ego.v < 3.5)) {
              const minFrontRoom = heavyVehicle
                ? Math.max(6.2, egoTotalLength * 0.62)
                : Math.max(2.6, egoTotalLength * 0.58);
              if (gap < minFrontRoom) {
                safe = false;
                if (gap < minFrontRoom * 0.6) emergencyConflict = true;
              }
            }
            if (o.v < minFrontLeadV) minFrontLeadV = o.v;
            if (gap < minFrontGap) minFrontGap = gap;
            if (!isMandatory && o.v < statSpeed && (o.observedStationarySec || 0) >= statDur) {
              safe = false;
            }
          }
        }

        // Prevent squeezing into a tight queued pocket between two stopped/crawling cars
        if (
          safe &&
          Number.isFinite(minFrontGap) &&
          Number.isFinite(minRearGap) &&
          minFrontLeadV < 2.0 &&
          minRearV < 2.0
        ) {
          const minCombinedPocket = heavyVehicle ? 8.5 : 4.2;
          if (minFrontGap + minRearGap < minCombinedPocket) {
            safe = false;
          }
        }

        if (!isMandatory && Number.isFinite(slowLeadV) && minFrontLeadV < slowLeadV + 1.8) {
          safe = false;
        }

        return { safe, emergencyConflict, minFrontLeadV, minFrontGap };
      };

      if (this.state === 'BORROW_WAIT' || this.state === 'BORROW_COMMITTED' || this.state === 'BORROW_RETURN') {
        this.state = 'KEEP';
      }

      if (this.state === 'COMMITTED') {
        const tgtIdx = clamp(this.targetLaneIdx, 0, laneCount - 1);
        const tgtOff = getLaneCenterOffset(tgtIdx, desiredSign, hw, laneCount, isOneWay);
        const err = Math.abs(egoLane.signedOff - tgtOff);
        // Abort if we reached a junction solid line while still mostly in the original lane
        const distToSolidStartC = Number.isFinite(distToJunctionEntry) ? distToJunctionEntry - 15.6 : Infinity;
        const keepCutIn =
          allowWrongLaneCutIn &&
          (this.commitReason === 'junction_cut_in' || this.commitReason === 'junction_turn');
        const abortCloseRedCutIn =
          (this.commitReason === 'junction_cut_in' || this.commitReason === 'junction_turn') &&
          hasActiveRedStop &&
          minRedStopMargin < Math.max(2.6, egoTotalLength * 0.30) &&
          err > laneWidth * 0.38 &&
          ego.v < 1.2;
        if (
          abortCloseRedCutIn ||
          (!blockageAhead && !keepCutIn && err > laneWidth * 0.42 && Number.isFinite(distToJunctionEntry) && distToSolidStartC <= 0.5)
        ) {
          this.state = 'KEEP';
          this.desiredLaneIdx = -1;
          this.prepareTimer = 0;
          this.cooldownTimer = 0.8;
          this.commitReason = 'keep';
          const curOff = getLaneCenterOffset(curIdx, desiredSign, hw, laneCount, isOneWay);
          return this._writeDirective(
            'KEEP',
            curIdx,
            curIdx,
            curOff,
            hasYieldStop || slowLeadInLane || hasActiveRedStop ? 1.0 : 0.0,
            false,
            false,
            false,
            blockageAhead,
            Infinity,
            0,
            nearestBlockAlong,
            slowLeadInLane,
            'keep'
          );
        }
        if (err < 0.35) {
          this.state = 'KEEP';
          this.desiredLaneIdx = -1;
          this.prepareTimer = 0;
          const stillNeedTurnLane =
            targetLanePreference !== null && clamp(targetLanePreference, 0, laneCount - 1) !== curIdx;
          this.cooldownTimer = stillNeedTurnLane ? 0 : 1.6;
          this.commitReason = 'keep';
          return this._writeDirective(
            'KEEP',
            curIdx,
            curIdx,
            getLaneCenterOffset(curIdx, desiredSign, hw, laneCount, isOneWay),
            hasYieldStop || slowLeadInLane || hasActiveRedStop ? 1.0 : 0.0,
            false,
            false,
            false,
            blockageAhead,
            Infinity,
            0,
            nearestBlockAlong,
            slowLeadInLane,
            'keep'
          );
        }

        // Only abort if mostly still in original lane AND imminent collision
        if (err > laneWidth * (this.commitReason === 'junction_cut_in' ? 0.45 : 0.52)) {
          const check = checkTargetLane(tgtIdx, true, this.commitReason === 'junction_cut_in' && ego.v < 2.5);
          if (check.emergencyConflict) {
            this.state = 'KEEP';
            this.desiredLaneIdx = -1;
            this.prepareTimer = 0;
            this.cooldownTimer = 1.0;
            this.commitReason = 'keep';
            const curOff = getLaneCenterOffset(curIdx, desiredSign, hw, laneCount, isOneWay);
            return this._writeDirective(
              'KEEP',
              curIdx,
              curIdx,
              curOff,
              hasYieldStop || slowLeadInLane || hasActiveRedStop ? 1.0 : 0.0,
              false,
              false,
              false,
              blockageAhead,
              Infinity,
              0,
              nearestBlockAlong,
              slowLeadInLane,
              'keep'
            );
          }
        }

        const sig = tgtIdx < curIdx ? -1 : tgtIdx > curIdx ? 1 : 0;
        return this._writeDirective(
          'COMMITTED',
          curIdx,
          tgtIdx,
          tgtOff,
          0.0,
          true,
          false,
          false,
          blockageAhead,
          Infinity,
          sig,
          nearestBlockAlong,
          slowLeadInLane,
          this.commitReason || 'keep'
        );
      }

      // KEEP or PREPARE
      let wantIdx = -1;
      let isMandatory = false;
      let wantReason = 'keep';
      let gapSeekSpeedScale = 1.0;
      const distToSolidStart = Number.isFinite(distToJunctionEntry)
        ? distToJunctionEntry - 15.6
        : Infinity;
      const isSolidCrossBlocked = (candIdx, allowWhiteBypass) => {
        if (!allowWhiteBypass && Number.isFinite(distToJunctionEntry) && distToSolidStart <= 0) {
          return true;
        }
        if (costmap && typeof costmap.hasSolidLineBetween === 'function') {
          const curOff = getLaneCenterOffset(curIdx, desiredSign, hw, laneCount, isOneWay);
          const candOff = getLaneCenterOffset(candIdx, desiredSign, hw, laneCount, isOneWay);
          const rnx = -rdy;
          const rny = rdx;
          const bx = ego.x + rdx * 1.5;
          const by = ego.y + rdy * 1.5;
          const dCur = (curOff - egoLane.signedOff) * desiredSign;
          const dCand = (candOff - egoLane.signedOff) * desiredSign;
          const x1 = bx + rnx * dCur;
          const y1 = by + rny * dCur;
          const x2 = bx + rnx * dCand;
          const y2 = by + rny * dCand;
          const filter = allowWhiteBypass
            ? SOLID_BIT_GORE | SOLID_BIT_YELLOW
            : SOLID_BIT_WHITE | SOLID_BIT_YELLOW | SOLID_BIT_GORE | SOLID_BIT_JUNCTION;
          if (costmap.hasSolidLineBetween(x1, y1, x2, y2, egoLevel, filter)) {
            return true;
          }
        }
        return false;
      };
      const prefIdx =
        targetLanePreference !== null ? clamp(targetLanePreference, 0, laneCount - 1) : null;
      const isLaneAllowedByJunction = (candIdx) => {
        if (
          allowedLaneIndices &&
          allowedLaneIndices.length > 0 &&
          distToJunctionEntry < 60.0 &&
          !allowedLaneIndices.includes(candIdx)
        ) {
          return false;
        }
        if (
          prefIdx !== null &&
          (!allowedLaneIndices || allowedLaneIndices.length <= 1) &&
          Math.abs(candIdx - prefIdx) > Math.abs(curIdx - prefIdx)
        ) {
          return false;
        }
        return true;
      };
      const measureLaneClearance = (candIdx, scanDist = 42.0) => {
        const candOff = getLaneCenterOffset(candIdx, desiredSign, hw, laneCount, isOneWay);
        let nearestAhead = scanDist;
        let leadV = Infinity;
        let countAhead = 0;
        for (let i = 0; i < list.length; i++) {
          const o = list[i];
          if (o.isPhantom) continue;
          const dx = o.x - ego.x;
          const dy = o.y - ego.y;
          const roadAlong = dx * rdx + dy * rdy;
          if (roadAlong <= 0.5 || roadAlong >= scanDist) continue;
          costmap.sampleLaneInfo(o.x, o.y, ego.theta, obsLane, undefined, undefined, o.level ?? egoLevel);
          if (
            !obsLane.onRoad ||
            Boolean(obsLane.isOneWay) !== isOneWay ||
            obsLane.desiredSign !== desiredSign ||
            (isOneWay && obsLane.dirX * rdx + obsLane.dirY * rdy <= 0.72) ||
            Math.abs(obsLane.signedOff - candOff) >= Math.max(1.8, laneWidth * 0.55)
          ) {
            continue;
          }
          countAhead++;
          if (roadAlong < nearestAhead) {
            nearestAhead = roadAlong;
            leadV = o.v;
          }
        }
        return { nearestAhead, leadV, countAhead };
      };
      const pickBestAdjacent = (mandatory) => {
        const cands = [];
        if (heavyKeepRightActive) {
          // Heavy vehicles prefer merging right; fall back to the left lane only if needed.
          if (curIdx + 1 < laneCount) cands.push(curIdx + 1);
          if (curIdx - 1 >= 0) cands.push(curIdx - 1);
        } else {
          if (curIdx - 1 >= 0) cands.push(curIdx - 1); // prefer inner/left overtake first
          if (curIdx + 1 < laneCount) cands.push(curIdx + 1);
        }
        if (mandatory) {
          for (let i = 0; i < cands.length; i++) {
            const cand = cands[i];
            if (isSolidCrossBlocked(cand, blockageAhead)) continue;
            if (checkTargetLane(cand, true).safe) return cand;
          }
          return -1;
        }
        const curClear = measureLaneClearance(curIdx, 42.0);
        let bestCand = -1;
        let bestScore = -Infinity;
        for (let i = 0; i < cands.length; i++) {
          const cand = cands[i];
          if (!isLaneAllowedByJunction(cand)) continue;
          if (isSolidCrossBlocked(cand, false)) continue;
          if (
            heavyKeepRightActive &&
            laneCount >= 3 &&
            cand === 0 &&
            isArterialOrExpressway(egoLane.roadClass)
          ) {
            // Keep heavy vehicles out of the innermost fast lane unless forced by a blockage.
            continue;
          }
          if (this.lastChangeCooldown > 0 && cand === this.lastFromLaneIdx) {
            continue;
          }
          if (!checkTargetLane(cand, false).safe) continue;
          const candClear = measureLaneClearance(cand, 42.0);
          const meaningfullyClearer =
            candClear.nearestAhead >= curClear.nearestAhead + 8.0 ||
            candClear.leadV >= slowLeadV + 1.8;
          if (!meaningfullyClearer) continue;
          const tieBias = i === 0 ? 2.5 : 0;
          const score = candClear.nearestAhead + tieBias;
          if (score > bestScore) {
            bestScore = score;
            bestCand = cand;
          }
        }
        return bestCand;
      };

      const isExpresswayRoad = egoLane.roadClass === ROAD_CLASS.EXPRESSWAY;
      const isUrbanMinor =
        egoLane.roadClass === ROAD_CLASS.COLLECTOR || egoLane.roadClass === ROAD_CLASS.LOCAL;
      // On expressways: gently prefer outer lanes; on urban roads: only gently leave innermost
      // lane 0 on long continuous segments (>= 95m arterial / >= 120m collector), never forcing
      // heavy vehicles into the rightmost lane on 3+ lane urban streets or short blocks.
      const heavyRightLaneEligible = isExpresswayRoad
        ? curIdx < laneCount - 1 && clearSegAhead >= 80.0
        : curIdx === 0 && clearSegAhead >= (isUrbanMinor ? 120.0 : 95.0);
      const heavyRightWanted =
        heavyKeepRightActive &&
        targetLanePreference === null &&
        !upcomingLeftTurn &&
        heavyRightLaneEligible &&
        this.cooldownTimer <= 0 &&
        this.lastChangeCooldown <= 0 &&
        ego.v > 1.2 &&
        !hasActiveRedStop &&
        !waitingAtRedLight &&
        !hasYieldStop &&
        !(costmap.hasRoadHierarchy && distToJunctionEntry < 14.0) &&
        isLaneAllowedByJunction(curIdx + 1) &&
        !isSolidCrossBlocked(curIdx + 1, false) &&
        !this._isQueuedTraffic(ego, list, costmap, trafficLights, simTime, isMultiLane, egoLevel);

      let pendingTurnSignal = 0;
      const suppressSingleTurnBypass = inSingleAllowedTurnLane && distToJunctionEntry < 55.0;
      if (blockageAhead && !suppressSingleTurnBypass) {
        isMandatory = true;
        wantIdx = pickBestAdjacent(true);
        if (wantIdx !== -1) wantReason = 'blockage';
      } else if (
        targetLanePreference !== null &&
        clamp(targetLanePreference, 0, laneCount - 1) !== curIdx &&
        !(inAllowedTurnLane && distToSolidStart <= 2.0) &&
        distToJunctionEntry > 2.5 &&
        !blockedByCloseRedLine &&
        (!hasActiveRedStop || ego.v > 2.2 || inForbiddenTurnLane || distToJunctionEntry > 8.0)
      ) {
        const pref = clamp(targetLanePreference, 0, laneCount - 1);
        const stepIdx = pref < curIdx ? curIdx - 1 : curIdx + 1;
        isMandatory = true;
        const allowWhiteBypass = allowWrongLaneCutIn;
        const slowCutIn = inForbiddenTurnLane && ego.v < 2.5;
        if (!isSolidCrossBlocked(stepIdx, allowWhiteBypass)) {
          if (checkTargetLane(stepIdx, true, slowCutIn).safe) {
            wantIdx = stepIdx;
            wantReason = distToSolidStart <= 0 ? 'junction_cut_in' : 'junction_turn';
          } else {
            pendingTurnSignal = stepIdx < curIdx ? -1 : 1;
            const targetClear = measureLaneClearance(stepIdx, 50.0);
            const targetQueueAhead = targetClear.nearestAhead < 46.0 && targetClear.leadV < 2.2;
            if (inForbiddenTurnLane && distToJunctionEntry < 40.0 && ego.v > 1.0) {
              gapSeekSpeedScale = targetQueueAhead
                ? clamp(0.28 + (Math.max(0, distToSolidStart) / 28.0) * 0.22, 0.28, 0.50)
                : clamp(0.28 + (Math.max(0, distToJunctionEntry - 4.0) / 36.0) * 0.40, 0.28, 0.68);
            } else if ((upcomingLeftTurn || (distToSolidStart > 0 && distToJunctionEntry < 90.0)) && ego.v > 1.8) {
              gapSeekSpeedScale = targetQueueAhead
                ? clamp(0.32 + (Math.max(0, Math.min(distToSolidStart, 60.0)) / 60.0) * 0.28, 0.32, 0.60)
                : clamp(0.45 + (Math.max(0, Math.min(distToJunctionEntry, 65.0)) / 65.0) * 0.25, 0.45, 0.70);
            }
          }
        } else if (inForbiddenTurnLane) {
          pendingTurnSignal = stepIdx < curIdx ? -1 : 1;
        }
      } else {
        costmap.sampleLaneInfo(ego.x + rdx * 10.0, ego.y + rdy * 10.0, ego.theta, obsLane, undefined, undefined, egoLevel);
        const onCurveSegment = !obsLane.onRoad || obsLane.dirX * rdx + obsLane.dirY * rdy < 0.992;

        // Multi-allowed-lane junction sightline load balancing (spread queues instead of forming snakes)
        if (
          !onCurveSegment &&
          inAllowedTurnLane &&
          allowedLaneIndices &&
          allowedLaneIndices.length >= 2 &&
          distToSolidStart > 5.0 &&
          ego.v > 1.2 &&
          this.cooldownTimer <= 0 &&
          this.lastChangeCooldown <= 0
        ) {
          const curClear = measureLaneClearance(curIdx, 40.0);
          if (curClear.nearestAhead < 34.0) {
            let bestBalCand = -1;
            let bestBalAhead = curClear.nearestAhead;
            const balCands = [];
            if (curIdx - 1 >= 0) balCands.push(curIdx - 1);
            if (curIdx + 1 < laneCount) balCands.push(curIdx + 1);
            for (let i = 0; i < balCands.length; i++) {
              const cand = balCands[i];
              if (!allowedLaneIndices.includes(cand)) continue;
              if (isSolidCrossBlocked(cand, false)) continue;
              if (
                heavyKeepRightActive &&
                laneCount >= 3 &&
                cand === 0 &&
                isArterialOrExpressway(egoLane.roadClass)
              ) {
                continue;
              }
              if (!checkTargetLane(cand, false).safe) continue;
              const candClear = measureLaneClearance(cand, 40.0);
              const clearlyBetter =
                candClear.nearestAhead >= curClear.nearestAhead + 10.0 ||
                (curClear.countAhead >= candClear.countAhead + 2 &&
                  candClear.nearestAhead >= curClear.nearestAhead + 6.0);
              if (clearlyBetter && candClear.nearestAhead > bestBalAhead) {
                bestBalAhead = candClear.nearestAhead;
                bestBalCand = cand;
              }
            }
            if (bestBalCand !== -1) {
              isMandatory = false;
              wantIdx = bestBalCand;
              wantReason = 'lane_balance';
            }
          }
        }
        if (wantIdx === -1 && heavyRightWanted) {
          // Priority 3: heavy vehicle returns to the rightmost lane when safe and unobstructed.
          const rightCheck = checkTargetLane(curIdx + 1, false);
          const rightBlockedBySlower =
            (Number.isFinite(rightCheck.minFrontLeadV) && rightCheck.minFrontLeadV < ego.v + 0.5) ||
            rightCheck.minFrontGap < 20.0;
          if (rightCheck.safe && !rightBlockedBySlower) {
            isMandatory = false;
            wantIdx = curIdx + 1;
            wantReason = 'heavy_keep_right';
          }
        }
        if (
          wantIdx === -1 &&
          slowLeadInLane &&
          !onCurveSegment &&
          distToSolidStart > 5.0 &&
          !(targetLanePreference !== null && (!allowedLaneIndices || allowedLaneIndices.length <= 1)) &&
          !hasActiveRedStop &&
          !hasYieldStop &&
          !(costmap.hasRoadHierarchy && distToJunctionEntry < 14.0) &&
          this.cooldownTimer <= 0 &&
          ((slowLeadV < 1.6 &&
            this.slowLeadTimer >= 0.45 * (heavyKeepRightActive ? HEAVY_OVERTAKE_SCALE : 1.0)) ||
            (this.slowLeadTimer >= 1.65 * (heavyKeepRightActive ? HEAVY_OVERTAKE_SCALE : 1.0) &&
              slowLeadV < effTargetSpeed - 1.5) ||
            (patienceRelief > 0.15 * (heavyKeepRightActive ? HEAVY_OVERTAKE_SCALE : 1.0) &&
              slowLeadV < effTargetSpeed - 1.0))
        ) {
          isMandatory = false;
          wantIdx = pickBestAdjacent(false);
          if (wantIdx !== -1) wantReason = 'overtake';
        }
      }

      if (wantIdx !== -1) {
        const sig = wantIdx < curIdx ? -1 : 1;
        if (this.state !== 'PREPARE' || this.desiredLaneIdx !== wantIdx) {
          this.state = 'PREPARE';
          this.desiredLaneIdx = wantIdx;
          this.prepareTimer = dt;
          this.commitReason = wantReason;
        } else {
          this.prepareTimer += dt;
          this.commitReason = wantReason;
        }

        const fastCutIn = wantReason === 'junction_cut_in' && ego.v < 2.5;
        const commitThreshold = fastCutIn ? 0.08 : 0.2;
        if (this.prepareTimer >= commitThreshold && checkTargetLane(wantIdx, isMandatory, fastCutIn).safe) {
          this.state = 'COMMITTED';
          this.targetLaneIdx = wantIdx;
          this.desiredLaneIdx = wantIdx;
          this.prepareTimer = 0;
          this.commitReason = wantReason;
          this.lastFromLaneIdx = curIdx;
          this.lastChangeCooldown = isMandatory ? 0 : 6.0;
          const tgtOff = getLaneCenterOffset(wantIdx, desiredSign, hw, laneCount, isOneWay);
          return this._writeDirective(
            'COMMITTED',
            curIdx,
            wantIdx,
            tgtOff,
            0.0,
            true,
            false,
            false,
            blockageAhead,
            Infinity,
            sig,
            nearestBlockAlong,
            slowLeadInLane,
            wantReason
          );
        }

        const curOff = getLaneCenterOffset(curIdx, desiredSign, hw, laneCount, isOneWay);
        return this._writeDirective(
          'PREPARE',
          curIdx,
          wantIdx,
          curOff,
          hasYieldStop || slowLeadInLane || hasActiveRedStop ? 1.0 : 0.0,
          false,
          false,
          false,
          blockageAhead,
          Infinity,
          sig,
          nearestBlockAlong,
          slowLeadInLane,
          wantReason
        );
      }

      this.state = 'KEEP';
      this.desiredLaneIdx = -1;
      this.prepareTimer = 0;
      this.commitReason = 'keep';
      const curOff = getLaneCenterOffset(curIdx, desiredSign, hw, laneCount, isOneWay);
      return this._writeDirective(
        'KEEP',
        curIdx,
        curIdx,
        curOff,
        hasYieldStop || slowLeadInLane || hasActiveRedStop ? 1.0 : 0.0,
        false,
        false,
        false,
        blockageAhead,
        Infinity,
        pendingTurnSignal,
        nearestBlockAlong,
        slowLeadInLane,
        'keep',
        gapSeekSpeedScale
      );
    }

    // 2b. Single-lane one-way road (e.g. overpass ramp): never borrow oncoming lane
    if (isOneWay) {
      this.state = 'KEEP';
      return this._writeDirective(
        'KEEP',
        0,
        0,
        0,
        hasYieldStop || slowLeadInLane || hasActiveRedStop ? 1.0 : 0.0,
        false,
        false,
        false,
        blockageAhead,
        Infinity,
        0,
        nearestBlockAlong,
        slowLeadInLane
      );
    }

    // 3. Single-lane per direction: oncoming borrow state machine
    const ownCenterOff = desiredSign * hw * 0.5;
    const oncCenterOff = -desiredSign * hw * 0.42;
    const blockDist = Number.isFinite(nearestBlockAlong) ? nearestBlockAlong : 10.0;
    const committedPullOut = blockageAhead && egoLane.signedOff * desiredSign < hw * 0.3;

    let oncomingBlocksBorrow = false;
    if (blockageAhead && !alreadyInOncoming && !committedPullOut && ruleWeight >= 0.45) {
      for (let i = 0; i < list.length; i++) {
        const o = list[i];
        if (o.isPhantom) continue;
        if (o.v < statSpeed && (o.observedStationarySec || 0) >= statDur) continue;
        const dx = o.x - ego.x;
        const dy = o.y - ego.y;
        const along = dx * fx + dy * fy;
        const lat = -dx * fy + dy * fx;
        const cosRel = fx * Math.cos(o.theta) + fy * Math.sin(o.theta);
        if (cosRel >= -0.55 || along <= -1.0 || along >= 44.0) continue;
        if (Math.abs(lat) >= hw + 2.8) continue;

        const conflictRange =
          clamp(blockDist + 14.0 + o.v * 1.9, 22.0, 42.0) * (1.0 - 0.22 * patienceRelief);
        if ((o.v > 0.8 && along < conflictRange) || (o.v <= 0.8 && along < blockDist + 10.0)) {
          oncomingBlocksBorrow = true;
          break;
        }
      }
    }

    if (alreadyInOncoming || committedPullOut) {
      if (blockageAhead) {
        this.state = 'BORROW_COMMITTED';
        this.borrowClearTimer = 0;
        return this._writeDirective(
          'BORROW_COMMITTED',
          0,
          0,
          oncCenterOff,
          0.0,
          true,
          true,
          true,
          true,
          Infinity,
          -1,
          nearestBlockAlong,
          slowLeadInLane,
          'oncoming_borrow'
        );
      }
      if (egoLane.signedOff * desiredSign < 0.25) {
        this.state = 'BORROW_RETURN';
        return this._writeDirective(
          'BORROW_RETURN',
          0,
          0,
          ownCenterOff,
          0.0,
          true,
          false,
          false,
          false,
          Infinity,
          1,
          Infinity,
          slowLeadInLane,
          'borrow_return'
        );
      }
      this.state = 'KEEP';
    } else if (this.state === 'BORROW_RETURN' && egoLane.signedOff * desiredSign < 0.25) {
      return this._writeDirective(
        'BORROW_RETURN',
        0,
        0,
        ownCenterOff,
        0.0,
        true,
        false,
        false,
        false,
        Infinity,
        1,
        Infinity,
        slowLeadInLane,
        'borrow_return'
      );
    } else if (blockageAhead && blockDist < 19.0 && !waitingAtRedLight && !hasActiveRedStop && distToJunctionEntry >= 18.0) {
      if (oncomingBlocksBorrow) {
        this.state = 'BORROW_WAIT';
        return this._writeDirective(
          'BORROW_WAIT',
          0,
          0,
          ownCenterOff,
          1.0,
          false,
          false,
          false,
          true,
          Math.max(0, blockDist - 8.5),
          -1,
          nearestBlockAlong,
          slowLeadInLane,
          'borrow_wait'
        );
      }
      this.state = 'BORROW_COMMITTED';
      return this._writeDirective(
        'BORROW_COMMITTED',
        0,
        0,
        oncCenterOff,
        0.0,
        true,
        true,
        true,
        true,
        Infinity,
        -1,
        nearestBlockAlong,
        slowLeadInLane,
        'oncoming_borrow'
      );
    } else {
      this.state = 'KEEP';
    }

    return this._writeDirective(
      'KEEP',
      0,
      0,
      ownCenterOff,
      hasYieldStop || slowLeadInLane || hasActiveRedStop ? 1.0 : 0.0,
      false,
      false,
      false,
      false,
      Infinity,
      0,
      Infinity,
      slowLeadInLane
    );
  }
}
