import { clamp } from '../core/math.js';
import { RULE_GEOMETRY } from '../core/presets.js';
import { getLaneCenterOffset } from '../map/costmap.js';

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

    this._egoLane = makeLaneScratch();
    this._obsLane = makeLaneScratch();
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
    slowLeadInLane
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
    return d;
  }

  _isAtRedStopLine(obs, trafficLights, simTime) {
    if (!trafficLights || !trafficLights.enabled) return false;
    const sls = trafficLights.getActiveStopLinesForAgent(obs, simTime);
    for (let i = 0; i < sls.length; i++) {
      if (sls[i].color === 'red' && sls[i].s0 > -14.0) return true;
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

  _isQueuedTraffic(obs, list, costmap, trafficLights, simTime, isMultiLane, level = 0) {
    if (this._isAtRedStopLine(obs, trafficLights, simTime)) return true;
    if (!isMultiLane && this._isNearJunctionApproach(obs, costmap, level)) return true;

    // Follow same-direction stopped queue chain up to 4 cars ahead
    let curX = obs.x;
    let curY = obs.y;
    let curTheta = obs.theta;
    let curId = obs.id;
    for (let hop = 0; hop < 4; hop++) {
      const hfx = Math.cos(curTheta);
      const hfy = Math.sin(curTheta);
      let bestLead = null;
      let bestAlong = Infinity;
      for (let i = 0; i < list.length; i++) {
        const c = list[i];
        if (c.isPhantom || c.id === curId || c.v >= 1.5) continue;
        const dx = c.x - curX;
        const dy = c.y - curY;
        const along = dx * hfx + dy * hfy;
        const lat = Math.abs(-dx * hfy + dy * hfx);
        const headingDot = hfx * Math.cos(c.theta) + hfy * Math.sin(c.theta);
        if (along >= 1.0 && along <= 12.0 && lat < 2.2 && headingDot > 0.65 && along < bestAlong) {
          bestAlong = along;
          bestLead = c;
        }
      }
      if (!bestLead) break;
      if (this._isAtRedStopLine(bestLead, trafficLights, simTime)) return true;
      if (!isMultiLane && this._isNearJunctionApproach(bestLead, costmap, level)) return true;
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
    const trafficLights = opts.trafficLights || null;
    const simTime = opts.simTime || 0;

    const targetSpeed = driverParams ? driverParams.targetSpeed : 8.2;
    const ruleWeight = driverParams ? driverParams.ruleWeight : 1.0;
    const hasActiveRedStop = Boolean(
      activeStopLines && activeStopLines.length > 0 && activeStopLines.some((sl) => sl.color === 'red')
    );

    this.cooldownTimer = Math.max(0, this.cooldownTimer - dt);

    const egoLevel = ego.level || 0;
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
    const fx = Math.cos(ego.theta);
    const fy = Math.sin(ego.theta);
    const isMultiLane = laneCount >= 2;
    const alreadyInOncoming = !isOneWay && egoLane.signedOff * desiredSign < -0.15;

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
          if (inOwn && !this._isQueuedTraffic(o, list, costmap, trafficLights, simTime, isMultiLane, egoLevel)) {
            blockageAhead = true;
            if (roadAlong > -1.0 && roadAlong < nearestBlockAlong) {
              nearestBlockAlong = roadAlong;
            }
            continue;
          }
        }
      }

      // Moving slow leader check
      const cosRel = fx * Math.cos(o.theta) + fy * Math.sin(o.theta);
      if (
        cosRel > 0.72 &&
        along > 0.5 &&
        along < 22.0 &&
        Math.abs(lat) < Math.max(2.05, laneWidth * 0.56) &&
        o.v < targetSpeed * 0.75
      ) {
        slowLeadInLane = true;
        if (o.v < slowLeadV) slowLeadV = o.v;
      }
    }

    if (slowLeadInLane && slowLeadV < targetSpeed * 0.58) {
      this.slowLeadTimer += dt;
    } else {
      this.slowLeadTimer = Math.max(0, this.slowLeadTimer - dt * 1.5);
    }

    // 2. Multi-lane same-direction lane change state machine (generic N lanes)
    if (isMultiLane) {
      const checkTargetLane = (candIdx, isMandatory) => {
        const candOff = getLaneCenterOffset(candIdx, desiredSign, hw, laneCount, isOneWay);
        let minFrontLeadV = Infinity;
        let emergencyConflict = false;
        let safe = true;

        for (let i = 0; i < list.length; i++) {
          const o = list[i];
          if (o.isPhantom) continue;
          const dx = o.x - ego.x;
          const dy = o.y - ego.y;
          const along = dx * fx + dy * fy;
          if (along < -30.0 || along > 28.0) continue;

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

          // Side-by-side physical overlap
          if (along > -5.5 && along < 6.0) {
            safe = false;
            emergencyConflict = true;
            continue;
          }

          // Rear approaching vehicle TTC gap check
          if (along <= -5.5 && along > -30.0) {
            const gap = -along - 4.8;
            const vClose = o.v - ego.v;
            if (gap < 2.2) {
              safe = false;
              if (gap < 1.5) emergencyConflict = true;
            } else if (vClose > 0.3) {
              const ttc = gap / vClose;
              if (ttc < 2.2 || gap < 4.5 + vClose * 1.4) {
                safe = false;
                if (ttc < 0.75) emergencyConflict = true;
              }
            }
            continue;
          }

          // Front vehicle in target lane TTC & forward gain check
          if (along >= 6.0 && along < 28.0) {
            const gap = along - 4.8;
            const vClose = ego.v - o.v;
            if (vClose > 0.5 && gap / vClose < 1.8) {
              safe = false;
              if (gap < 1.5 || gap / vClose < 0.75) emergencyConflict = true;
            }
            if (o.v < minFrontLeadV) minFrontLeadV = o.v;
            if (!isMandatory && o.v < statSpeed && (o.observedStationarySec || 0) >= statDur) {
              safe = false;
            }
          }
        }

        if (!isMandatory && Number.isFinite(slowLeadV) && minFrontLeadV < slowLeadV + 1.8) {
          safe = false;
        }

        return { safe, emergencyConflict };
      };

      if (this.state === 'BORROW_WAIT' || this.state === 'BORROW_COMMITTED' || this.state === 'BORROW_RETURN') {
        this.state = 'KEEP';
      }

      if (this.state === 'COMMITTED') {
        const tgtIdx = clamp(this.targetLaneIdx, 0, laneCount - 1);
        const tgtOff = getLaneCenterOffset(tgtIdx, desiredSign, hw, laneCount, isOneWay);
        const err = Math.abs(egoLane.signedOff - tgtOff);
        if (err < 0.35) {
          this.state = 'KEEP';
          this.desiredLaneIdx = -1;
          this.prepareTimer = 0;
          this.cooldownTimer = 0.5;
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
            slowLeadInLane
          );
        }

        // Only abort if mostly still in original lane AND imminent collision
        if (err > laneWidth * 0.52) {
          const check = checkTargetLane(tgtIdx, true);
          if (check.emergencyConflict) {
            this.state = 'KEEP';
            this.desiredLaneIdx = -1;
            this.prepareTimer = 0;
            this.cooldownTimer = 1.0;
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
              slowLeadInLane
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
          slowLeadInLane
        );
      }

      // KEEP or PREPARE
      let wantIdx = -1;
      let isMandatory = false;
      const pickBestAdjacent = (mandatory) => {
        const cands = [];
        if (curIdx - 1 >= 0) cands.push(curIdx - 1); // prefer inner/left overtake first
        if (curIdx + 1 < laneCount) cands.push(curIdx + 1);
        for (let i = 0; i < cands.length; i++) {
          if (
            !mandatory &&
            costmap.hasRoadHierarchy &&
            allowedLaneIndices &&
            allowedLaneIndices.length > 0 &&
            distToJunctionEntry < 48.0 &&
            !allowedLaneIndices.includes(cands[i])
          ) {
            continue;
          }
          if (checkTargetLane(cands[i], mandatory).safe) return cands[i];
        }
        return -1;
      };

      if (blockageAhead) {
        isMandatory = true;
        wantIdx = pickBestAdjacent(true);
      } else if (
        targetLanePreference !== null &&
        clamp(targetLanePreference, 0, laneCount - 1) !== curIdx &&
        distToJunctionEntry > 3.5 &&
        (!hasActiveRedStop || ego.v > 2.2)
      ) {
        const pref = clamp(targetLanePreference, 0, laneCount - 1);
        const stepIdx = pref < curIdx ? curIdx - 1 : curIdx + 1;
        isMandatory = true;
        if (checkTargetLane(stepIdx, true).safe) {
          wantIdx = stepIdx;
        }
      } else if (
        slowLeadInLane &&
        !hasActiveRedStop &&
        !hasYieldStop &&
        !(costmap.hasRoadHierarchy && distToJunctionEntry < 14.0) &&
        this.cooldownTimer <= 0 &&
        ((slowLeadV < 1.6 && this.slowLeadTimer >= 0.45) ||
          (patienceRelief > 0.15 && slowLeadV < targetSpeed * 0.6))
      ) {
        isMandatory = false;
        wantIdx = pickBestAdjacent(false);
      }

      if (wantIdx !== -1) {
        const sig = wantIdx < curIdx ? -1 : 1;
        if (this.state !== 'PREPARE' || this.desiredLaneIdx !== wantIdx) {
          this.state = 'PREPARE';
          this.desiredLaneIdx = wantIdx;
          this.prepareTimer = dt;
        } else {
          this.prepareTimer += dt;
        }

        if (this.prepareTimer >= 0.2 && checkTargetLane(wantIdx, isMandatory).safe) {
          this.state = 'COMMITTED';
          this.targetLaneIdx = wantIdx;
          this.desiredLaneIdx = wantIdx;
          this.prepareTimer = 0;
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
            slowLeadInLane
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
          slowLeadInLane
        );
      }

      this.state = 'KEEP';
      this.desiredLaneIdx = -1;
      this.prepareTimer = 0;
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
        slowLeadInLane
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
          slowLeadInLane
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
          slowLeadInLane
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
        slowLeadInLane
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
          slowLeadInLane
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
        slowLeadInLane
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
