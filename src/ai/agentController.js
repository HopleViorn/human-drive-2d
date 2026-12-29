import {
  angleDiff, circleSetsMinDist, clamp, createRng, distSq, getVehicleEnvelopeRadius, getVehicleProjection,
  MAX_VEHICLE_CIRCLES, vehicleObbIntersect, wrapAngle, writeVehicleCircles,
} from '../core/math.js';
import { DRIVER_PRESETS, isHeavyVehicle, ROAD_CLASS, RULE_GEOMETRY, vehicleStopLineBuffer } from '../core/presets.js';
import { getTrailerYawRate, stepTrailerHeading } from '../sim/vehicle.js';
import { getCachedFlowField } from '../map/flowfield.js';
import { JunctionGuideResolver, getLegLaneTurns, isPointInJunctionBox } from '../map/junctionGuides.js';
import { HumanPerception } from './perception.js';
import { MPPIPlanner } from './mppi.js';
import { planHybridAStar } from './hybridAStar.js';
import { LaneChangeManager } from './laneChange.js';
import { evaluateTrafficRules, createRuleScratch } from './trafficRules.js';
import { NavSession } from '../nav/tbtRouter.js';

const AEB_HORIZONS = [0.15, 0.35, 0.55, 0.75];

export class AgentController {
  constructor(opts) {
    this.vehicle = opts.vehicle;
    this.isEgo = Boolean(opts.isEgo);
    this.presetId = opts.presetId || 'balanced';
    this.driverParams = { ...DRIVER_PRESETS[this.presetId], ...(opts.driverParams || {}) };
    this.baseRuleWeight = this.driverParams.ruleWeight;
    this.baseSvo = this.driverParams.svo ?? 0.45;
    this.courtesyWaitSec = 0;
    this.seed = opts.seed || 2026;
    this.planSlot = opts.planSlot || 0;
    this.routeIndex = opts.routeIndex !== undefined ? opts.routeIndex : -1;

    this.perception = new HumanPerception(opts.costmap, this.seed + 17);
    this.mppi = new MPPIPlanner(this.seed + 101, opts.mppiConfig || {});

    this.goal = opts.goal ? { ...opts.goal, level: opts.goal.level || 0 } : { x: 0, y: 0, radius: 4.5, level: 0 };
    this.goalNodeIndex = opts.goalNodeIndex !== undefined ? opts.goalNodeIndex : -1;
    if (opts.navSession) {
      this.navSession = opts.navSession;
      this.flowField = this.navSession.activeFlowField
        || opts.flowField
        || getCachedFlowField(opts.costmap, this.goal.x, this.goal.y, this.goal.radius || 4.5, this.goal.level || 0);
    } else if (opts.roadGraph && opts.roadGraph.enabled && opts.corridorCache) {
      this.navSession = new NavSession({
        roadGraph: opts.roadGraph,
        costmap: opts.costmap,
        corridorCache: opts.corridorCache,
        seed: this.seed,
        presetId: this.presetId,
      });
      const ok = this.navSession.planGoal(this.vehicle, this.goal, opts.edgeTravelTime || null, opts.simTime || 0);
      if (ok && this.navSession.activeFlowField) {
        this.flowField = this.navSession.activeFlowField;
      } else {
        this.flowField = opts.flowField || getCachedFlowField(opts.costmap, this.goal.x, this.goal.y, this.goal.radius || 4.5, this.goal.level || 0);
      }
    } else {
      this.navSession = null;
      this.flowField = opts.flowField || getCachedFlowField(opts.costmap, this.goal.x, this.goal.y, this.goal.radius || 4.5, this.goal.level || 0);
    }

    this.currentCmd = { accel: 0.4, steerRate: 0 };
    this.allowReverse = false;
    this.waitingAtRedLight = false;
    this.queuedBehindRedLight = false;
    this.waitingInQueue = false;
    this.lastInteractions = [];
    this.activeStopLines = [];
    this.hybridPath = [];
    this.hybridCursor = 0;
    this.hybridTimer = 0;
    this.stuckStartPos = null;
    this.hybridProgressAnchor = null;
    this.progressAnchor = { x: this.vehicle.x, y: this.vehicle.y, t: null };
    this.patienceAccum = 0;
    this.stuckTotalSec = 0;
    this.ruleWaitSec = 0;
    this.lastRuleCtx = null;
    this.lastStopDirective = null;
    this.lastLaneDirective = null;
    this.lastLaneSummary = null;
    this._pendingBoxEscapeReroute = false;
    this.lastInteractions = [];
    this.waitingAtRedLight = false;
    this.queuedBehindRedLight = false;
    this.waitingInQueue = false;
    this.activeJunctionState = null;
    this.lastLaneSummary = null;
    this._pendingBoxEscapeReroute = false;
    this.lastPlanTime = 0;

    this.ruleRng = createRng(this.seed + 313);
    this.arbiterState = {
      standoffSec: 0,
      creepThreshold: 0.25 + this.ruleRng() * 0.75,
      creepTimer: 0,
      backoffTimer: 0,
    };
    this.laneChanger = new LaneChangeManager();
    this._ruleScratch = createRuleScratch();
    this._guideQ = { distSq: 0, dist: 0, tx: 1, ty: 0, s: 0 };
    this._junctionResolver = null;

    this.mode = 'MPPI 巡航';
    this.lastPlanMs = 0;
    this.phantomTriggers = 0;
    this.hybridTriggers = 0;
    this._aebBuf = [];
    this._aebPredictions = AEB_HORIZONS.map(() => new Float64Array(MAX_VEHICLE_CIRCLES * 3));
    this._aebCircles = new Float64Array(MAX_VEHICLE_CIRCLES * 3);
    this._aebPedCircle = new Float64Array(3);
    this._aebPose = {};
    this._aebObs = {};
    this._aebProjection = {};
    this._stallBuf = [];
    this._radarBuf = [];
    this._seenIdsBuf = new Set();
    this.lastPerception = this.perception.update(
      0,
      1 / 60,
      this.vehicle,
      opts.initialVehicles || [],
      opts.stalledCars || [],
      this.driverParams
    );
  }

  setVehicleType(keyOrId) {
    if (!this.vehicle.setVehicleType(keyOrId)) return false;
    this.currentCmd = { accel: 0, steerRate: 0 };
    this.allowReverse = false;
    this.waitingAtRedLight = false;
    this.queuedBehindRedLight = false;
    this.waitingInQueue = false;
    this.lastInteractions = [];
    this.vehicle.v = Math.max(0, this.vehicle.v);
    this.activeStopLines = [];
    this.hybridPath = [];
    this.hybridCursor = 0;
    this.hybridTimer = 0;
    this.hybridProgressAnchor = null;
    this.stuckStartPos = null;
    this.stuckTotalSec = 0;
    this.progressAnchor = { x: this.vehicle.x, y: this.vehicle.y, t: this.lastPlanTime };
    this.activeJunctionState = null;
    this.lastLaneDirective = null;
    this.lastRuleCtx = null;
    this.lastStopDirective = null;
    this.lastLaneSummary = null;
    this._pendingBoxEscapeReroute = false;
    this.courtesyWaitSec = 0;
    this.laneChanger.reset();
    this.mppi.reset(this.seed + 101);
    return true;
  }

  setGoal(costmap, x, y, radius = 4.5, simTime = 0, goalNodeIndex = -1, useCache = true, goalLevel = 0, edgeTravelTime = null) {
    const snapped = costmap.getNearestWalkable(x, y, 12, goalLevel);
    if (!snapped) return false;
    this.goal = { x: snapped.x, y: snapped.y, radius, level: goalLevel };
    this.goalNodeIndex = goalNodeIndex;
    if (this.navSession) {
      const ok = this.navSession.planGoal(this.vehicle, this.goal, edgeTravelTime, simTime);
      if (ok && this.navSession.activeFlowField) {
        this.flowField = this.navSession.activeFlowField;
      } else {
        this.flowField = getCachedFlowField(costmap, snapped.x, snapped.y, radius, goalLevel);
      }
    } else {
      this.flowField = getCachedFlowField(costmap, snapped.x, snapped.y, radius, goalLevel);
    }
    this.hybridPath = [];
    this.hybridCursor = 0;
    this.hybridTimer = 0;
    this.stuckStartPos = null;
    this.hybridProgressAnchor = null;
    this.ruleWaitSec = 0;
    this.courtesyWaitSec = 0;
    this.lastRuleCtx = null;
    this.lastStopDirective = null;
    this.lastLaneDirective = null;
    this.lastLaneSummary = null;
    this._pendingBoxEscapeReroute = false;
    this.lastInteractions = [];
    this.waitingAtRedLight = false;
    this.queuedBehindRedLight = false;
    this.waitingInQueue = false;
    this.activeJunctionState = null;
    this.laneChanger.reset();
    this.arbiterState.standoffSec = 0;
    this.arbiterState.creepTimer = 0;
    this.arbiterState.backoffTimer = 0;
    this.progressAnchor = { x: this.vehicle.x, y: this.vehicle.y, t: simTime };
    return true;
  }

  getActiveLocalTarget() {
    if (this.hybridPath.length === 0) return null;
    while (this.hybridCursor < this.hybridPath.length - 1) {
      const wp = this.hybridPath[this.hybridCursor];
      const nextWp = this.hybridPath[this.hybridCursor + 1];
      const dist = Math.hypot(wp.x - this.vehicle.x, wp.y - this.vehicle.y);
      const isCusp = wp.dir !== nextWp.dir;
      if (isCusp) {
        const headingOk = Math.abs(angleDiff(wp.theta, this.vehicle.theta)) < 0.26 || this.hybridTimer > 5.0;
        if (dist < 0.85 && headingOk) {
          this.hybridCursor++;
        } else {
          break;
        }
      } else if (dist < 1.55) {
        this.hybridCursor++;
      } else {
        break;
      }
    }
    const segDir = this.hybridPath[this.hybridCursor].dir;
    let lookIdx = this.hybridCursor;
    const maxLook = Math.min(this.hybridPath.length - 1, this.hybridCursor + 2);
    while (lookIdx < maxLook && this.hybridPath[lookIdx + 1].dir === segDir) {
      lookIdx++;
    }
    return this.hybridPath[lookIdx];
  }

  checkStallAndRecovery(simTime, dt, distGoal, costmap, allVehicles, stalledCars, spatialGrid = null) {
    this.waitingInQueue = false;
    // A new agent may first plan well after the world clock started.
    if (this.progressAnchor.t === null) this.progressAnchor.t = simTime;
    if (this.hybridPath.length > 0) {
      this.hybridTimer += dt;
      const v = this.vehicle;
      if (!this.hybridProgressAnchor) {
        this.hybridProgressAnchor = { x: v.x, y: v.y, t: simTime };
      } else if (Math.hypot(v.x - this.hybridProgressAnchor.x, v.y - this.hybridProgressAnchor.y) > 0.6) {
        this.hybridProgressAnchor.x = v.x;
        this.hybridProgressAnchor.y = v.y;
        this.hybridProgressAnchor.t = simTime;
      }

      const lastWp = this.hybridPath[this.hybridPath.length - 1];
      const curWp = this.hybridPath[this.hybridCursor];
      const progressed = this.stuckStartPos
        ? Math.hypot(v.x - this.stuckStartPos.x, v.y - this.stuckStartPos.y)
        : 0;

      let completedReverseCusp = false;
      if (curWp && curWp.dir > 0) {
        for (let i = 1; i < this.hybridCursor; i++) {
          if (this.hybridPath[i].dir < 0) {
            completedReverseCusp = true;
            break;
          }
        }
      }
      let earlyClear = false;
      if (!this._pendingBoxEscapeReroute && curWp && curWp.dir > 0 && (progressed >= 3.5 || completedReverseCusp)) {
        const g = this.flowField.sampleGradient(v.x, v.y, false, v.level || 0);
        const gAng = Math.atan2(g.y, g.x);
        const fx = Math.cos(v.theta);
        const fy = Math.sin(v.theta);
        const curveAng = v.theta + v.delta * 0.6;
        const clearForHandover =
          progressed >= 3.5
            ? Math.abs(angleDiff(gAng, v.theta)) < 0.85
            : v.v > 0.35 &&
              Math.abs(angleDiff(gAng, v.theta)) < 1.45 &&
              costmap.sampleWallDist(v.x, v.y, v.level || 0) >= 1.6 &&
              costmap.sampleWallDist(v.x + Math.cos(curveAng) * 2.2, v.y + Math.sin(curveAng) * 2.2, v.level || 0) >= 1.2;
        if (clearForHandover) {
          let blockedAhead = false;
          const blindR2 = RULE_GEOMETRY.blindSpotRadius * RULE_GEOMETRY.blindSpotRadius;
          const percList = this.lastPerception.vehicles;
          for (let i = 0; i < percList.length; i++) {
            const o = percList[i];
            if (o.v >= RULE_GEOMETRY.stationarySpeedThresh) continue;
            const dx = o.x - v.x;
            const dy = o.y - v.y;
            const along = dx * fx + dy * fy;
            const lat = Math.abs(-dx * fy + dy * fx);
            if (along > 0.5 && along < 6.0 && lat < 2.2) {
              blockedAhead = true;
              break;
            }
          }
          if (!blockedAhead) {
            for (let i = 0; i < stalledCars.length; i++) {
              const sc = stalledCars[i];
              const dx = sc.x - v.x;
              const dy = sc.y - v.y;
              if (dx * dx + dy * dy > blindR2) continue;
              const along = dx * fx + dy * fy;
              const lat = Math.abs(-dx * fy + dy * fx);
              if (along > 0.5 && along < 6.0 && lat < 2.2) {
                blockedAhead = true;
                break;
              }
            }
          }
          if (!blockedAhead) earlyClear = true;
        }
      }

      const stalledPlan =
        (simTime - this.hybridProgressAnchor.t > 2.2 && Math.abs(v.v) < 0.35) ||
        (this.hybridTimer > 3.5 && progressed < 0.6 && Math.abs(v.v) < 0.2);
      if (earlyClear || stalledPlan || Math.hypot(lastWp.x - v.x, lastWp.y - v.y) < 3.5 || this.hybridTimer > 6.5) {
        this.hybridPath = [];
        this.hybridCursor = 0;
        this.hybridTimer = 0;
        this.stuckStartPos = null;
        this.hybridProgressAnchor = null;
        this.progressAnchor = { x: v.x, y: v.y, t: simTime };
        if (this._pendingBoxEscapeReroute) {
          this._pendingBoxEscapeReroute = false;
          if (this.navSession && this.goal) {
            if (this.navSession.planGoal(v, this.goal, null, simTime) && this.navSession.activeFlowField) {
              this.flowField = this.navSession.activeFlowField;
              this.activeJunctionState = null;
            }
          }
        }
      }
      return;
    }

    if (distGoal < 5.5) {
      this.stuckTotalSec = 0;
      return;
    }

    // Queued calmly at a red light (1st car) or behind a red-light queue (2nd+ car): freeze stuck timers!
    if (this.waitingAtRedLight) {
      this.progressAnchor.t += dt;
      this.stuckTotalSec = 0;
      this.waitingInQueue = false;
      return;
    }
    if (this.queuedBehindRedLight) {
      this.progressAnchor.t += dt;
      this.stuckTotalSec = 0;
      this.waitingInQueue = true;
      return;
    }

    const inBoxNow = Boolean(
      this.lastRuleCtx && (this.lastRuleCtx.egoInConflictBox || this.lastRuleCtx.egoInOpen)
    );

    // Waiting politely for traffic rules outside the conflict box (or yielding to pedestrians even in-box!): freeze stuck timers!
    if (
      this.lastRuleCtx &&
      this.lastRuleCtx.yieldReason === 'pedestrian_yield' &&
      this.ruleWaitSec < 12.0
    ) {
      this.progressAnchor.t += dt;
      this.stuckTotalSec = 0;
      return;
    }
    const legallyYieldingBeforeBox = Boolean(
      this.lastRuleCtx &&
        this.lastRuleCtx.hasYieldStop &&
        !this.lastRuleCtx.egoInConflictBox &&
        (this.lastRuleCtx.egoApproachingJunction || (!this.lastRuleCtx.egoInOpen && this.ruleWaitSec < 14.0))
    );
    if (legallyYieldingBeforeBox) {
      this.progressAnchor.t += dt;
      this.stuckTotalSec = 0;
      return;
    }

    const moved = Math.hypot(this.vehicle.x - this.progressAnchor.x, this.vehicle.y - this.progressAnchor.y);
    if (moved > 1.15) {
      this.progressAnchor = { x: this.vehicle.x, y: this.vehicle.y, t: simTime };
      this.patienceAccum = Math.max(0, this.patienceAccum - dt * 1.5);
      this.stuckTotalSec = 0;
      return;
    }

    let waitingFastTraffic = false;
    let waitingSameDirQueue = false;
    let minSameDirGap = Infinity;
    let hasNearbySlowObs = false;
    const egoHalfLen = (this.vehicle.length ?? 4.4) * 0.5;
    const leadRearExtent = (o) => {
      const halfLen = (o.length ?? 4.4) * 0.5;
      const totalLen = o.vehicleParams?.totalLength ?? o.totalLength ?? (o.length ?? 4.4);
      return Math.max(halfLen, totalLen - halfLen);
    };
    const tightQueueGap = isHeavyVehicle(this.vehicle) ? 6.0 : 5.0;
    const fx = Math.cos(this.vehicle.theta);
    const fy = Math.sin(this.vehicle.theta);
    const vLv = this.vehicle.level || 0;
    const vZ = this.vehicle.z !== undefined ? this.vehicle.z : vLv;
    const stuckDur = simTime - this.progressAnchor.t;
    const gStuck = this.flowField.sampleGradient(this.vehicle.x, this.vehicle.y, false, vLv);
    const gLen = Math.hypot(gStuck.x, gStuck.y);
    const gx = gLen > 1e-4 ? gStuck.x / gLen : fx;
    const gy = gLen > 1e-4 ? gStuck.y / gLen : fy;
    const egoRoadCls = costmap.sampleRoadClass ? costmap.sampleRoadClass(this.vehicle.x, this.vehicle.y, vLv) : 0;
    const egoOnRamp = egoRoadCls === ROAD_CLASS.RAMP;
    const perceived = this.lastPerception.vehicles;
    const hasVehicleAheadOf = (cand) => {
      const cfx = Math.cos(cand.theta);
      const cfy = Math.sin(cand.theta);
      const cLv = cand.level || 0;
      for (let j = 0; j < perceived.length; j++) {
        const o2 = perceived[j];
        if (o2.id === cand.id || o2.id === this.vehicle.id) continue;
        if ((o2.level || 0) !== cLv) continue;
        const dx2 = o2.x - cand.x;
        const dy2 = o2.y - cand.y;
        if (dx2 * dx2 + dy2 * dy2 > 13.0 * 13.0) continue;
        const along2 = dx2 * cfx + dy2 * cfy;
        const lat2 = Math.abs(-dx2 * cfy + dy2 * cfx);
        const headingDot2 = cfx * Math.cos(o2.theta) + cfy * Math.sin(o2.theta);
        if (along2 >= 0.8 && along2 <= 13.0 && lat2 < 3.2 && headingDot2 > 0.35) {
          return true;
        }
      }
      return false;
    };
    for (let i = 0; i < perceived.length; i++) {
      const v = perceived[i];
      if ((v.level || 0) !== vLv) continue;
      const dx = v.x - this.vehicle.x;
      const dy = v.y - this.vehicle.y;
      const d = Math.hypot(dx, dy);
      if (d < 15.0) {
        const alongF = dx * fx + dy * fy;
        if (v.v > 2.0 && alongF > -4.0) waitingFastTraffic = true;
        else if (v.v <= 2.2) hasNearbySlowObs = true;
      }
      if (d <= 22.0) {
        const vCos = Math.cos(v.theta);
        const vSin = Math.sin(v.theta);
        const along = dx * fx + dy * fy;
        const lat = Math.abs(-dx * fy + dy * fx);
        const headingDot = fx * vCos + fy * vSin;
        const gDot = gx * vCos + gy * vSin;
        const alongG = dx * gx + dy * gy;
        const latG = Math.abs(-dx * gy + dy * gx);
        const matchStraight = along >= 0.5 && along <= 21.0 && lat < 2.8 && (headingDot > 0.38 || gDot > 0.55);
        const matchCurve = !matchStraight && alongG >= 0.5 && alongG <= 21.0 && latG < 2.8 && gDot > 0.55;
        if (matchStraight || matchCurve) {
          const scoreAlong = matchStraight ? along : alongG;
          const gap = scoreAlong - egoHalfLen - leadRearExtent(v);
          if (gap <= tightQueueGap + 2.5) {
            if (v.v >= 0.25) {
              waitingSameDirQueue = true;
              if (gap < minSameDirGap) minSameDirGap = gap;
            } else if (!this.lastLaneDirective?.blockageAhead || egoOnRamp || hasVehicleAheadOf(v)) {
              waitingSameDirQueue = true;
              if (gap < minSameDirGap) minSameDirGap = gap;
            }
          }
        }
      }
    }

    const isActivelyChangingLane = Boolean(this.lastLaneDirective && this.lastLaneDirective.state === 'COMMITTED');
    if (!inBoxNow && !isActivelyChangingLane && waitingSameDirQueue && minSameDirGap <= tightQueueGap && stuckDur < 12.0) {
      this.progressAnchor.t += dt;
      this.stuckTotalSec = 0;
      this.waitingInQueue = true;
      return;
    }

    if (this.vehicle.v < 1.35) {
      this.patienceAccum += dt;
      this.stuckTotalSec += dt;
    }

    const facingAway = fx * gStuck.x + fy * gStuck.y < -0.25;
    const headingMisaligned = fx * gx + fy * gy < 0.55;
    const wallDist = costmap.sampleWallDist(this.vehicle.x, this.vehicle.y, vLv);
    const frontExtra = Math.max(0, this.vehicle.length * 0.5 - 2.2);
    const straightWall =
      costmap.sampleWallDist(this.vehicle.x + fx * (3.5 + frontExtra), this.vehicle.y + fy * (3.5 + frontExtra), vLv) < 1.15 ||
      costmap.sampleWallDist(this.vehicle.x + fx * (6.0 + frontExtra), this.vehicle.y + fy * (6.0 + frontExtra), vLv) < 1.15;
    const curveWall =
      costmap.sampleWallDist(this.vehicle.x + gStuck.x * (3.5 + frontExtra), this.vehicle.y + gStuck.y * (3.5 + frontExtra), vLv) < 1.15;
    const wallAhead = straightWall && (curveWall || facingAway);
    const stuckLimit = inBoxNow
      ? facingAway || headingMisaligned || wallDist < 2.0 || wallAhead
        ? 2.2
        : 3.8
      : wallAhead || headingMisaligned
        ? 2.6
        : 3.8;
    let boxClearingActive = false;
    if (inBoxNow) {
      for (let i = 0; i < perceived.length; i++) {
        const pv = perceived[i];
        if (pv.v > 1.2 && Math.hypot(pv.x - this.vehicle.x, pv.y - this.vehicle.y) < 10.0) {
          boxClearingActive = true;
          break;
        }
      }
    }
    const blockedInJunction = Boolean(this.lastRuleCtx?.egoInConflictBox && this.vehicle.v < 0.7 &&
      stuckDur > 3.4 && !this.lastRuleCtx.hasYieldStop);
    const waitingForLaneGap = Boolean(
      this.lastLaneDirective &&
        !this.lastLaneDirective.blockageAhead &&
        (this.lastLaneDirective.state === 'PREPARE' || this.lastLaneDirective.desiredTurnSignal !== 0) &&
        (waitingFastTraffic ||
          (this.activeStopLines && this.activeStopLines.length > 0) ||
          (hasNearbySlowObs && this.lastRuleCtx && this.lastRuleCtx.egoApproachingJunction))
    );
    const laneGapStuckLimit =
      this.activeStopLines && this.activeStopLines.length > 0
        ? 22.0
        : hasNearbySlowObs && this.lastRuleCtx && this.lastRuleCtx.egoApproachingJunction
          ? 20.0
          : hasNearbySlowObs
            ? 10.0
            : 6.0;
    const openRoadStall =
      this.vehicle.v < 0.35 &&
      stuckDur > (inBoxNow ? 3.6 : 4.0) &&
      (!waitingFastTraffic || stuckDur >= 5.2) &&
      (!waitingForLaneGap || stuckDur >= laneGapStuckLimit) &&
      !this.waitingAtRedLight &&
      !this.queuedBehindRedLight &&
      !this.waitingInQueue &&
      !(this.lastRuleCtx && this.lastRuleCtx.hasYieldStop);
    if (
      blockedInJunction ||
      openRoadStall ||
      (stuckDur > stuckLimit &&
        (!waitingFastTraffic || stuckDur >= 5.2) &&
        (!waitingForLaneGap || stuckDur >= laneGapStuckLimit) &&
        (!boxClearingActive || wallAhead || stuckDur >= 4.2) &&
        (hasNearbySlowObs || facingAway || headingMisaligned || wallDist < 2.2 || wallAhead || inBoxNow))
    ) {
      // Perception-bounded static obstacles: slow perceived vehicles + <6m blind-spot radar
      const staticObs = [];
      const seenIds = this._seenIdsBuf;
      seenIds.clear();
      const blindR = RULE_GEOMETRY.blindSpotRadius + Math.max(0, getVehicleEnvelopeRadius(this.vehicle) - 2.4);
      for (let i = 0; i < perceived.length; i++) {
        const po = perceived[i];
        if (Math.abs(po.v) < 1.0 && Math.abs((po.z ?? po.level ?? 0) - vZ) < RULE_GEOMETRY.elevationSep &&
            distSq(po.x, po.y, this.vehicle.x, this.vehicle.y) < 22 ** 2) {
          staticObs.push(po);
          seenIds.add(po.id);
        }
      }
      for (let i = 0; i < stalledCars.length; i++) {
        const sc = stalledCars[i];
        if (seenIds.has(sc.id)) continue;
        if (Math.abs((sc.z !== undefined ? sc.z : (sc.level || 0)) - vZ) >= RULE_GEOMETRY.elevationSep) continue;
        const reach = blindR + Math.max(0, getVehicleEnvelopeRadius(sc) - 2.4);
        if (distSq(sc.x, sc.y, this.vehicle.x, this.vehicle.y) <= reach * reach) {
          staticObs.push(sc);
          seenIds.add(sc.id);
        }
      }
      const gridR = blindR + Math.max(0, (spatialGrid?.maxVehicleEnvelope ?? 0) - 2.4);
      const candVehicles = spatialGrid
        ? spatialGrid.queryRadius(this.vehicle.x, this.vehicle.y, gridR, this._stallBuf)
        : allVehicles;
      for (let i = 0; i < candVehicles.length; i++) {
        const other = candVehicles[i];
        if (other.id === this.vehicle.id || seenIds.has(other.id) || Math.abs(other.v) >= 1.0) continue;
        if (Math.abs((other.z ?? other.level ?? 0) - vZ) >= RULE_GEOMETRY.elevationSep) continue;
        const reach = blindR + Math.max(0, getVehicleEnvelopeRadius(other) - 2.4);
        if (distSq(other.x, other.y, this.vehicle.x, this.vehicle.y) <= reach * reach) {
          staticObs.push(other);
          seenIds.add(other.id);
        }
      }
      let path = planHybridAStar(
        this.vehicle,
        { x: this.flowField.goalX, y: this.flowField.goalY, level: this.flowField.goalLevel || 0 },
        costmap,
        staticObs,
        1500,
        this.vehicle.wheelbase,
        this.flowField
      );
      let usedBoxEscape = false;
      if (path.length < 2 && inBoxNow && this.vehicle.v < 0.45) {
        const v = this.vehicle;
        const stepDists = [2.2, 4.4, 6.6, 8.8, 11.0, 13.2, 15.4];
        const clearPoints = [];
        for (let si = 0; si < stepDists.length; si++) {
          const dStep = stepDists[si];
          const px = v.x + fx * dStep;
          const py = v.y + fy * dStep;
          if (!costmap.isWalkableWorld(px, py, vLv) || costmap.sampleWallDist(px, py, vLv) < 1.25) {
            break;
          }
          const probe = {
            ...v,
            x: px,
            y: py,
            theta: v.theta,
            trailerTheta: v.theta,
          };
          let hitObs = false;
          for (let oi = 0; oi < staticObs.length; oi++) {
            if (vehicleObbIntersect(probe, staticObs[oi], 0.15)) {
              hitObs = true;
              break;
            }
          }
          if (hitObs) break;
          clearPoints.push({ x: px, y: py, theta: v.theta, trailerTheta: v.theta, dir: 1 });
        }
        if (clearPoints.length >= 5) {
          path = [{ x: v.x, y: v.y, theta: v.theta, trailerTheta: v.trailerTheta, dir: 1 }, ...clearPoints];
          usedBoxEscape = true;
        }
      }
      if (path.length >= 2) {
        this.hybridPath = path;
        this.hybridCursor = 1;
        this.hybridTimer = 0;
        this.stuckStartPos = { x: this.vehicle.x, y: this.vehicle.y };
        this.hybridProgressAnchor = { x: this.vehicle.x, y: this.vehicle.y, t: simTime };
        this._pendingBoxEscapeReroute = usedBoxEscape;
        this.hybridTriggers++;
      } else {
        this.progressAnchor.t = simTime - 1.2;
      }
    }
  }

  planStep(simTime, planDt, costmap, allVehicles, stalledCars, opts = {}) {
    const holdAtGoal = Boolean(opts.holdAtGoal);
    const params = this.vehicle.vehicleParams;
    const heavyKeepRightEnabled = opts.heavyKeepRightEnabled !== false;
    const exportSamples = Boolean(opts.exportSamples);
    const trafficLights = opts.trafficLights || null;
    const spatialGrid = opts.spatialGrid || null;

    this.lastPerception = this.perception.update(
      simTime,
      planDt,
      this.vehicle,
      allVehicles,
      stalledCars,
      this.driverParams,
      trafficLights,
      spatialGrid,
      opts.pedestrians || null,
      opts.pedSpatialGrid || null
    );

    const perceived = this.lastPerception.vehicles;

    const distGoal = Math.hypot(this.vehicle.x - this.flowField.goalX, this.vehicle.y - this.flowField.goalY);
    if (holdAtGoal) {
      this.activeStopLines = [];
      this.allowReverse = false;
      this.waitingAtRedLight = false;
      this.queuedBehindRedLight = false;
      this.waitingInQueue = false;
      this.lastInteractions = [];
      this.lastRuleCtx = null;
      this.ruleWaitSec = 0;
      this.currentCmd = {
        accel: clamp(-this.vehicle.v * 2.2, params.maxBrake, 0.2),
        steerRate: clamp(-this.vehicle.delta * 2.0, -params.maxSteerRate, params.maxSteerRate),
      };
      this.lastLaneSummary = this.computeLaneSummary(costmap, null, null, null, false, false);
      this.mode = '到达目标';
      this.lastPlanMs = 0;
      return { computeMs: 0, mode: this.mode, phantomActive: false, borrowedLane: false, waitingRed: false };
    }

    if (this.navSession && this.navSession.route) {
      const inJunctionBox = Boolean(
        this.activeJunctionState &&
          this.activeJunctionState.guide &&
          this.activeJunctionState.guide.junction &&
          isPointInJunctionBox(this.activeJunctionState.guide.junction, this.vehicle.x, this.vehicle.y, 0.4)
      );
      const navRes = this.navSession.update(
        this.vehicle,
        opts.edgeTravelTime || null,
        opts.edgeSpeedRatio || null,
        simTime,
        { inJunctionBox }
      );
      if (navRes && navRes.flowField) {
        this.flowField = navRes.flowField;
      }
      if (navRes && navRes.rerouted && !inJunctionBox) {
        this.activeJunctionState = null;
      }
    }

    const localTarget = this.getActiveLocalTarget();
    const allowReverse = Boolean(localTarget && localTarget.dir < 0);
    this.allowReverse = allowReverse;
    const patienceRelief = clamp((this.patienceAccum - this.driverParams.patienceSec) / 1.5, 0, 1);

    let turnGuide = null;
    if (!localTarget && !allowReverse && costmap.junctions && costmap.junctions.length > 0) {
      if (!this._junctionResolver || this._junctionResolver.junctions !== costmap.junctions) {
        this._junctionResolver = new JunctionGuideResolver(costmap.junctions);
      }
      this.activeJunctionState = this._junctionResolver.resolveForAgent(
        this.vehicle,
        this.flowField,
        this.activeJunctionState,
        {
          committedLaneIdx: this.laneChanger.state === 'COMMITTED' ? this.laneChanger.targetLaneIdx : null,
          qOut: this._guideQ,
          heavy: heavyKeepRightEnabled && isHeavyVehicle(this.vehicle),
          vehicle: this.vehicle,
        }
      );
      turnGuide = this.activeJunctionState ? this.activeJunctionState.guide : null;
    } else {
      this.activeJunctionState = null;
    }

    const egoTurnTypeBase = turnGuide ? turnGuide.turnType : null;
    let approachingUTurn = false;
    if (!turnGuide && this.navSession && this.navSession.route && this.navSession.route.maneuvers) {
      const route = this.navSession.route;
      const curIdx = this.navSession.edgeCursor || 0;
      const mans = route.maneuvers;
      for (let i = 0; i < mans.length; i++) {
        const m = mans[i];
        if (m.index < curIdx) continue;
        if (m.turnType === 'uturn') {
          const d = Math.hypot(m.x - this.vehicle.x, m.y - this.vehicle.y);
          if (d < 35.0) approachingUTurn = true;
        }
        break;
      }
    }
    this._approachingUTurn = approachingUTurn;
    const egoTurnType = egoTurnTypeBase || (approachingUTurn ? 'left' : null);
    this.activeStopLines = trafficLights
      ? trafficLights.getActiveStopLinesForAgent(this.vehicle, simTime, egoTurnType)
      : [];

    // Two-tier local red-light waiting state:
    //   1. waitingAtRedLight ('红灯等待'): ONLY the front vehicle right at the red stop line
    //   2. queuedBehindRedLight ('排队等待'): 2nd+ vehicle tightly queued behind a red-light leader (no fill-in gap)
    let waitingRed = false;
    let queuedRed = false;
    if (
      trafficLights &&
      trafficLights.enabled &&
      this.driverParams.ruleWeight >= 0.65
    ) {
      const egoHalfLen = (this.vehicle.length ?? 4.4) * 0.5;
      const egoFx = Math.cos(this.vehicle.theta);
      const egoFy = Math.sin(this.vehicle.theta);
      const egoLv = this.vehicle.level || 0;
      const hasFlowGrad = Boolean(this.flowField && typeof this.flowField.sampleGradient === 'function');
      const gEgo = hasFlowGrad ? this.flowField.sampleGradient(this.vehicle.x, this.vehicle.y, false, egoLv) : null;
      const gEgoLen = gEgo ? Math.hypot(gEgo.x, gEgo.y) : 0;
      const eGx = gEgoLen > 1e-4 ? gEgo.x / gEgoLen : egoFx;
      const eGy = gEgoLen > 1e-4 ? gEgo.y / gEgoLen : egoFy;

      let sameLaneLead = null;
      let sameLaneLeadAlong = Infinity;
      for (let i = 0; i < perceived.length; i++) {
        const o = perceived[i];
        if (o.isPhantom || o.id === this.vehicle.id) continue;
        if ((o.level || 0) !== egoLv) continue;
        const dx = o.x - this.vehicle.x;
        const dy = o.y - this.vehicle.y;
        const oCos = Math.cos(o.theta);
        const oSin = Math.sin(o.theta);
        const along = dx * egoFx + dy * egoFy;
        const lat = Math.abs(-dx * egoFy + dy * egoFx);
        const headingDot = egoFx * oCos + egoFy * oSin;
        const gDot = eGx * oCos + eGy * oSin;
        const alongG = dx * eGx + dy * eGy;
        const latG = Math.abs(-dx * eGy + dy * eGx);
        const matchStraight = along > 0.5 && along <= 36.0 && lat < 2.2 && (headingDot > 0.45 || gDot > 0.6);
        const matchCurve = !matchStraight && alongG > 0.5 && alongG <= 36.0 && latG < 2.2 && gDot > 0.6;
        if (matchStraight || matchCurve) {
          const scoreAlong = matchStraight ? along : alongG;
          if (scoreAlong < sameLaneLeadAlong) {
            sameLaneLeadAlong = scoreAlong;
            sameLaneLead = o;
          }
        }
      }
      const leadRearExtent = (o) => {
        const halfLen = (o.length ?? 4.4) * 0.5;
        const totalLen = o.vehicleParams?.totalLength ?? o.totalLength ?? (o.length ?? 4.4);
        return Math.max(halfLen, totalLen - halfLen);
      };
      const frontGap = sameLaneLead
        ? sameLaneLeadAlong - egoHalfLen - leadRearExtent(sameLaneLead)
        : Infinity;
      const tightGap = isHeavyVehicle(this.vehicle) ? 6.0 : 5.0;

      // Tier 1: first car right at the red stop line
      if (this.vehicle.v < 1.8) {
        for (let i = 0; i < this.activeStopLines.length; i++) {
          const sl = this.activeStopLines[i];
          if (sl.color !== 'red' || sl.s0 > 0.5) continue;
          const stopBuf = sl.stopBuffer ?? vehicleStopLineBuffer(this.vehicle);
          const distToStopBuf = -stopBuf - sl.s0;
          const noCarBeforeLine = !sameLaneLead || sameLaneLeadAlong > -sl.s0 + 1.0;
          if (distToStopBuf <= 3.5 && noCarBeforeLine) {
            waitingRed = true;
            break;
          }
        }
      }

      // Tier 2: tightly queued behind a red-light leader (up to 11 hops, directional-turn & curve tolerant)
      if (!waitingRed && this.vehicle.v < 1.8 && sameLaneLead && sameLaneLead.v < 1.8 && frontGap <= tightGap) {
        const isCandAtRed = (cand) => {
          const slsDefault = trafficLights.getActiveStopLinesForAgent(cand, simTime);
          if (slsDefault.some((sl) => sl.color === 'red' && sl.s0 > -31.5)) return true;
          if (egoTurnType === 'left' || egoTurnType === 'right') {
            const slsTurn = trafficLights.getActiveStopLinesForAgent(cand, simTime, egoTurnType);
            if (slsTurn.some((sl) => sl.color === 'red' && sl.s0 > -31.5)) return true;
          }
          return false;
        };
        if (isCandAtRed(sameLaneLead)) {
          queuedRed = true;
        } else {
          let curX = sameLaneLead.x;
          let curY = sameLaneLead.y;
          let curTheta = sameLaneLead.theta;
          let curId = sameLaneLead.id;
          const visited = new Set([this.vehicle.id, curId]);
          for (let hop = 0; hop < 10 && !queuedRed; hop++) {
            const hfx = Math.cos(curTheta);
            const hfy = Math.sin(curTheta);
            const gHop = hasFlowGrad ? this.flowField.sampleGradient(curX, curY, false, egoLv) : null;
            const gLen = gHop ? Math.hypot(gHop.x, gHop.y) : 0;
            const gx = gLen > 1e-4 ? gHop.x / gLen : hfx;
            const gy = gLen > 1e-4 ? gHop.y / gLen : hfy;
            let bestLead = null;
            let bestAlong = Infinity;
            for (let i = 0; i < perceived.length; i++) {
              const o = perceived[i];
              if (o.isPhantom || o.id === curId || visited.has(o.id) || o.v >= 1.8) continue;
              const dx = o.x - curX;
              const dy = o.y - curY;
              const oCos = Math.cos(o.theta);
              const oSin = Math.sin(o.theta);
              const along = dx * hfx + dy * hfy;
              const lat = Math.abs(-dx * hfy + dy * hfx);
              const headingDot = hfx * oCos + hfy * oSin;
              const gDot = gx * oCos + gy * oSin;
              const alongG = dx * gx + dy * gy;
              const latG = Math.abs(-dx * gy + dy * gx);
              const matchStraight = along >= 0.8 && along <= 21.0 && lat < 3.6 && (headingDot > 0.35 || gDot > 0.55);
              const matchCurve = !matchStraight && alongG >= 0.8 && alongG <= 21.0 && latG < 3.6 && gDot > 0.55;
              if (matchStraight || matchCurve) {
                const scoreAlong = matchStraight ? along : alongG;
                if (scoreAlong < bestAlong) {
                  bestAlong = scoreAlong;
                  bestLead = o;
                }
              }
            }
            if (!bestLead) break;
            visited.add(bestLead.id);
            if (isCandAtRed(bestLead)) {
              queuedRed = true;
              break;
            }
            curX = bestLead.x;
            curY = bestLead.y;
            curTheta = bestLead.theta;
            curId = bestLead.id;
          }
        }
      }
    }
    this.waitingAtRedLight = waitingRed;
    this.queuedBehindRedLight = queuedRed;

    const egoInConflictBox = Boolean(
      turnGuide && turnGuide.junction && isPointInJunctionBox(turnGuide.junction, this.vehicle.x, this.vehicle.y, 0.3)
    );
    const egoApproachProj =
      turnGuide && turnGuide.junction && turnGuide.inLeg
        ? (this.vehicle.x - turnGuide.junction.x) * turnGuide.inLeg.dirX +
          (this.vehicle.y - turnGuide.junction.y) * turnGuide.inLeg.dirY
        : Infinity;
    const egoExitProj =
      turnGuide && turnGuide.junction && turnGuide.outLeg
        ? (this.vehicle.x - turnGuide.junction.x) * turnGuide.outLeg.dirX +
          (this.vehicle.y - turnGuide.junction.y) * turnGuide.outLeg.dirY
        : -Infinity;
    const egoExitedBox = Boolean(
      turnGuide &&
        turnGuide.outLeg &&
        !egoInConflictBox &&
        egoExitProj >= turnGuide.outLeg.mouthDist - 0.5 &&
        Math.cos(this.vehicle.theta) * turnGuide.outLeg.dirX +
          Math.sin(this.vehicle.theta) * turnGuide.outLeg.dirY >
          0.25
    );
    const egoApproachingJunction = Boolean(
      turnGuide && turnGuide.inLeg && !egoInConflictBox && !egoExitedBox && egoApproachProj >= turnGuide.inLeg.mouthDist - 0.5
    );
    const distToJunctionEntry =
      turnGuide && turnGuide.inLeg && egoApproachingJunction
        ? Math.max(0, egoApproachProj - turnGuide.inLeg.mouthDist)
        : Infinity;

    let targetLanePreference =
      turnGuide && egoApproachingJunction && turnGuide.preferredLaneIdx !== null
        ? turnGuide.preferredLaneIdx
        : approachingUTurn
          ? 0
          : null;

    const egoLv = this.vehicle.level || 0;
    const navTurnHint =
      this.navSession &&
      this.navSession.route &&
      typeof this.navSession.getNextTurnHint === 'function'
        ? this.navSession.getNextTurnHint(this.vehicle)
        : null;

    // Early TBT turn-lane pre-selection before entering JunctionGuideResolver range
    // Also pre-bias within an intermediate straight junction's allowedLaneIndices (no ping-pong).
    if (
      targetLanePreference === null &&
      (!turnGuide || (egoApproachingJunction && turnGuide.turnType === 'straight')) &&
      navTurnHint &&
      navTurnHint.level === egoLv &&
      costmap.sampleLaneInfo
    ) {
      const laneTmp = this._ruleScratch.egoLane;
      costmap.sampleLaneInfo(this.vehicle.x, this.vehicle.y, this.vehicle.theta, laneTmp, undefined, undefined, egoLv);
      const maxHintDist = laneTmp.laneCount >= 3 ? 135.0 : 115.0;
      if (laneTmp.onRoad && laneTmp.laneCount >= 2 && navTurnHint.distM <= maxHintDist) {
        const straightAllowed =
          turnGuide && turnGuide.turnType === 'straight' && turnGuide.allowedLaneIndices && turnGuide.allowedLaneIndices.length > 0
            ? turnGuide.allowedLaneIndices
            : null;
        if (navTurnHint.turnType === 'left' || navTurnHint.turnType === 'uturn') {
          targetLanePreference = straightAllowed ? straightAllowed[0] : 0;
        } else if (navTurnHint.turnType === 'right' || navTurnHint.turnType === 'ramp_enter') {
          targetLanePreference = straightAllowed
            ? straightAllowed[straightAllowed.length - 1]
            : laneTmp.laneCount - 1;
        }
      }
    }

    // If TBT cursor has already advanced onto a ramp edge while vehicle is still on a multi-lane
    // carriageway approaching the diverge mouth, keep pulling to the outermost exit lane.
    if (
      targetLanePreference === null &&
      !turnGuide &&
      this.navSession &&
      this.navSession.route &&
      this.navSession.roadGraph &&
      costmap.sampleLaneInfo
    ) {
      const curEdgeId = this.navSession.route.edgeIds[this.navSession.edgeCursor];
      const curEdge = curEdgeId !== undefined ? this.navSession.roadGraph.edges[curEdgeId] : null;
      if (curEdge && curEdge.roadClass === ROAD_CLASS.RAMP) {
        const laneTmp = this._ruleScratch.egoLane;
        costmap.sampleLaneInfo(this.vehicle.x, this.vehicle.y, this.vehicle.theta, laneTmp, undefined, undefined, egoLv);
        if (
          laneTmp.onRoad &&
          laneTmp.roadClass !== ROAD_CLASS.RAMP &&
          laneTmp.laneCount >= 2 &&
          laneTmp.laneIndex < laneTmp.laneCount - 1
        ) {
          targetLanePreference = laneTmp.laneCount - 1;
        }
      }
    }

    // Look ahead on multi-lane one-way carriageways (e.g. elevated expressway) to merge right early for off-ramps
    const goalOnDiffLevel = Boolean(this.goal && (this.goal.level || 0) !== (this.vehicle.level || 0));
    if (
      targetLanePreference === null &&
      !turnGuide &&
      costmap.numLevels > 1 &&
      costmap.sampleLaneInfo &&
      (goalOnDiffLevel || distGoal > 55.0)
    ) {
      const egoLv = this.vehicle.level || 0;
      const laneTmp = this._ruleScratch.egoLane;
      costmap.sampleLaneInfo(this.vehicle.x, this.vehicle.y, this.vehicle.theta, laneTmp, undefined, undefined, egoLv);
      if (laneTmp.onRoad && laneTmp.isOneWay && laneTmp.laneCount >= 2 && laneTmp.laneIndex < laneTmp.laneCount - 1) {
        const rdx = laneTmp.dirX;
        const rdy = laneTmp.dirY;
        const rnx = -rdy;
        const rny = rdx;
        const g20 = this.flowField.sampleGradient(this.vehicle.x + rdx * 20, this.vehicle.y + rdy * 20, false, egoLv);
        const g30 = this.flowField.sampleGradient(this.vehicle.x + rdx * 30, this.vehicle.y + rdy * 30, false, egoLv);
        let needRightExit = g20.x * rnx + g20.y * rny > 0.25 || g30.x * rnx + g30.y * rny > 0.25;
        if (!needRightExit && laneTmp.laneCount >= 3) {
          const g45 = this.flowField.sampleGradient(this.vehicle.x + rdx * 45, this.vehicle.y + rdy * 45, false, egoLv);
          needRightExit = g45.x * rnx + g45.y * rny > 0.25;
        }
        if (needRightExit) {
          targetLanePreference = laneTmp.laneCount - 1;
        }
      }
    }

    const laneDirective = this.laneChanger.update(this.vehicle, costmap, perceived, {
      dt: planDt,
      heavyKeepRightEnabled,
      driverParams: this.driverParams,
      patienceRelief,
      targetLanePreference,
      upcomingLeftTurn: Boolean(
        navTurnHint &&
          (navTurnHint.turnType === 'left' || navTurnHint.turnType === 'uturn') &&
          navTurnHint.distM <= 160.0 &&
          navTurnHint.level === egoLv
      ),
      allowedLaneIndices: turnGuide && egoApproachingJunction ? turnGuide.allowedLaneIndices : null,
      turnType: egoTurnType,
      activeStopLines: this.activeStopLines,
      waitingAtRedLight: this.waitingAtRedLight,
      hasYieldStop: Boolean(this.lastRuleCtx && this.lastRuleCtx.hasYieldStop),
      egoInConflictBox,
      egoApproachingJunction,
      distToJunctionEntry,
      trafficLights,
      simTime,
    });

    const egoAtGreenLight = Boolean(
      trafficLights &&
        trafficLights.enabled &&
        trafficLights.isPointAtGreenIntersection(this.vehicle.x, this.vehicle.y, this.vehicle, simTime, egoTurnType)
    );
    const ruleCtx = evaluateTrafficRules(this.vehicle, costmap, perceived, this.driverParams, {
      turnGuide,
      activeStopLines: this.activeStopLines,
      patienceRelief,
      ruleWaitSec: this.ruleWaitSec,
      courtesyWaitSec: this.courtesyWaitSec,
      egoAtGreenLight,
      simTime,
      planDt,
      trafficLights,
      laneDirective,
      arbiterState: this.arbiterState,
      ruleRng: this.ruleRng,
      scratch: this._ruleScratch,
      perceivedPedestrians: this.lastPerception.pedestrians || [],
    });
    this.lastPlanTime = simTime;
    this.lastLaneDirective = laneDirective;
    this.lastLaneSummary = this.computeLaneSummary(
      costmap,
      turnGuide,
      laneDirective,
      targetLanePreference,
      egoInConflictBox,
      egoApproachingJunction
    );
    this.lastStopDirective = ruleCtx.stopDirective;
    this.lastRuleCtx = ruleCtx;

    if (ruleCtx.courtesyYield && this.vehicle.v < this.driverParams.targetSpeed * 0.85) {
      this.courtesyWaitSec += planDt;
    } else {
      this.courtesyWaitSec = Math.max(0, this.courtesyWaitSec - planDt * 2.0);
    }

    const egoTotalLen = this.vehicle.vehicleParams?.totalLength ?? this.vehicle.length ?? 4.4;
    let minRedMargin = Infinity;
    for (let i = 0; i < this.activeStopLines.length; i++) {
      const sl = this.activeStopLines[i];
      if (sl.color !== 'red' || sl.s0 > 0.5) continue;
      const buf = sl.stopBuffer ?? vehicleStopLineBuffer(this.vehicle);
      const m = -buf - sl.s0;
      if (m < minRedMargin) minRedMargin = m;
    }
    if (
      laneDirective &&
      laneDirective.state === 'COMMITTED' &&
      (laneDirective.reason === 'junction_cut_in' || laneDirective.reason === 'junction_turn') &&
      minRedMargin >= Math.max(2.6, egoTotalLen * 0.30)
    ) {
      this.waitingAtRedLight = false;
    }

    if (this.waitingAtRedLight || this.queuedBehindRedLight) {
      this.ruleWaitSec = 0;
    } else if (ruleCtx.hasYieldStop && this.vehicle.v < 1.8) {
      this.ruleWaitSec += planDt;
    } else if (this.vehicle.v > 2.2) {
      this.ruleWaitSec = Math.max(0, this.ruleWaitSec - planDt * 2.5);
    } else if (
      !ruleCtx.hasYieldStop &&
      !ruleCtx.egoInConflictBox &&
      (!ruleCtx.greenApproach || this.vehicle.v > 1.2)
    ) {
      this.ruleWaitSec = Math.max(0, this.ruleWaitSec - planDt * 1.0);
    }

    this.checkStallAndRecovery(simTime, planDt, distGoal, costmap, allVehicles, stalledCars, spatialGrid);
    const updatedLocalTarget = this.getActiveLocalTarget();
    const updatedAllowReverse = Boolean(updatedLocalTarget && updatedLocalTarget.dir < 0);
    this.allowReverse = updatedAllowReverse;

    const stalledAhead = laneDirective.blockageAhead;
    const allowOncomingBorrow = laneDirective.allowOncomingBorrow;

    const res = this.mppi.plan(
      this.vehicle,
      this.flowField,
      costmap,
      this.lastPerception.allObstacles,
      this.driverParams,
      {
        allowReverse: updatedAllowReverse,
        heavyKeepRightEnabled,
        localTarget: updatedLocalTarget,
        patienceRelief,
        hybridActive: Boolean(updatedLocalTarget),
        exportSamples,
        activeStopLines: this.activeStopLines,
        stalledAhead,
        allowOncomingBorrow,
        planDt,
        trafficLights,
        turnGuide,
        ruleCtx,
        laneDirective,
        waitingAtRedLight: this.waitingAtRedLight,
        perceivedPedestrians: this.lastPerception.pedestrians || [],
      }
    );

    this.currentCmd = { accel: res.accelCmd, steerRate: res.steerRateCmd };
    this.lastInteractions = res.interactions || [];
    const committedLaneChange = Boolean(laneDirective && laneDirective.state === 'COMMITTED');
    if (
      (this.waitingAtRedLight || ruleCtx.hasYieldStop) &&
      !updatedLocalTarget &&
      !updatedAllowReverse &&
      !committedLaneChange &&
      Math.abs(this.vehicle.v) < 0.35
    ) {
      this.currentCmd.steerRate = clamp(-this.vehicle.delta * 2.5, -0.8, 0.8);
    }
    if (!updatedLocalTarget && this.waitingAtRedLight) {
      this.mode = '红灯等待';
    } else if (
      !updatedLocalTarget &&
      !committedLaneChange &&
      this.waitingInQueue &&
      this.vehicle.v < 1.2 &&
      (this.queuedBehindRedLight ||
        res.mode === 'MPPI 巡航' ||
        res.mode === '红灯等待' ||
        res.mode === '礼让博弈')
    ) {
      this.mode = '排队等待';
    } else {
      this.mode = res.mode;
    }
    this.lastPlanMs = res.computeMs;
    if (res.phantomActive) this.phantomTriggers++;
    return { ...res, waitingRed: this.waitingAtRedLight };
  }

  applySafetyShield(accelCmd, allVehicles, stalledCars, spatialGrid = null, opts = {}) {
    const ego = this.vehicle;
    const v = ego.v;
    const fx = Math.cos(ego.theta);
    const fy = Math.sin(ego.theta);
    const rx = -fy;
    const ry = fx;
    const simTime = opts && opts.simTime !== undefined ? opts.simTime : this.lastPlanTime;
    const trafficLights = opts && opts.trafficLights ? opts.trafficLights : null;
    const elapsed = clamp(simTime - this.lastPlanTime, 0, 0.15);
    const blindR = RULE_GEOMETRY.blindSpotRadius;
    const params = ego.vehicleParams;
    const maxBrake = params.maxBrake;
    const egoExtra = Math.max(0, getVehicleEnvelopeRadius(ego) - 2.4);
    const egoZ = ego.z ?? ego.level ?? 0;
    const elevSep = RULE_GEOMETRY.elevationSep;
    const reversing = this.allowReverse;
    const probingReverse = reversing && v >= -0.15;
    if (probingReverse && (!ego.hasTrailer || accelCmd >= 0 || v > 0.3)) return accelCmd;

    if (!reversing && v <= 0.25) {
      const sdLow = (this.lastRuleCtx && this.lastRuleCtx.stopDirective) || this.lastStopDirective;
      if (
        this.driverParams.ruleWeight >= 0.35 &&
        sdLow &&
        sdLow.active &&
        sdLow.reason === 'pedestrian_yield' &&
        sdLow.stopPoint &&
        sdLow.stopDir
      ) {
        const liveDist = Math.max(0, (sdLow.stopPoint.x - ego.x) * sdLow.stopDir.x + (sdLow.stopPoint.y - ego.y) * sdLow.stopDir.y);
        if (liveDist <= 1.2) {
          this.mode = '礼让行人';
          return Math.min(accelCmd, -2.5);
        }
      }
      return accelCmd;
    }

    const aebList = this._aebBuf;
    aebList.length = 0;
    const seenIds = this._seenIdsBuf;
    seenIds.clear();
    const perc = this.lastPerception?.vehicles || [];
    for (let i = 0; i < perc.length; i++) {
      const o = perc[i];
      if (o.isPhantom || Math.abs((o.z ?? o.level ?? 0) - egoZ) >= elevSep) continue;
      seenIds.add(o.id);
      aebList.push(o);
    }
    const delayedCount = aebList.length;
    const radarR = blindR + egoExtra + Math.max(0, (spatialGrid?.maxVehicleEnvelope ?? 0) - 2.4);
    const radarCands = spatialGrid ? spatialGrid.queryRadius(ego.x, ego.y, radarR, this._radarBuf) : allVehicles;
    for (let group = 0; group < 2; group++) {
      const candidates = (group === 0 ? radarCands : stalledCars) || [];
      for (let i = 0; i < candidates.length; i++) {
        const other = candidates[i];
        if (other.id === ego.id || Math.abs((other.z ?? other.level ?? 0) - egoZ) >= elevSep) continue;
        const extent = Math.max(0, getVehicleEnvelopeRadius(other) - 2.4);
        const r = blindR + egoExtra + extent;
        if (distSq(ego.x, ego.y, other.x, other.y) > r * r) continue;
        if (seenIds.has(other.id)) {
          if (egoExtra === 0 && extent === 0) continue;
          const found = aebList.findIndex((o) => o?.id === other.id);
          if (found >= 0) aebList[found] = null;
        }
        seenIds.add(other.id);
        aebList.push(other);
      }
    }

    let outAccel = accelCmd;
    const sweepV = probingReverse ? -0.7 : v;
    const omega = (sweepV / ego.wheelbase) * Math.tan(ego.delta);
    const pose = this._aebPose;
    pose.vehicleParams = params;
    pose.length = ego.length;
    pose.width = ego.width;
    pose.bodyCircleCount = ego.bodyCircleCount;
    pose.circleOffset = ego.circleOffset;
    pose.circleRadius = ego.circleRadius;
    pose.hasTrailer = ego.hasTrailer;
    let circleCount = 0;
    for (let hi = 0; hi < AEB_HORIZONS.length; hi++) {
      const t = AEB_HORIZONS[hi];
      const mid = ego.theta + omega * t * 0.5;
      pose.x = ego.x + sweepV * t * Math.cos(mid);
      pose.y = ego.y + sweepV * t * Math.sin(mid);
      pose.theta = ego.theta + omega * t;
      if (ego.hasTrailer) {
        pose.trailerTheta = stepTrailerHeading(params, ego.theta, mid, pose.theta, ego.trailerTheta, sweepV, omega, t);
      }
      circleCount = writeVehicleCircles(pose, this._aebPredictions[hi]);
    }
    const egoAlong = ego.x * fx + ego.y * fy;
    const egoLat = ego.x * rx + ego.y * ry;
    const egoBounds = getVehicleProjection(ego, fx, fy, this._aebProjection);
    const egoRear = egoBounds.min;
    const egoFront = egoBounds.max;
    const obs = this._aebObs;
    for (let i = 0; i < aebList.length; i++) {
      const other = aebList[i];
      if (!other) continue;
      const delay = i < delayedCount ? elapsed : 0;
      const reach = 11.5 + egoExtra + Math.max(0, getVehicleEnvelopeRadius(other) - 2.4);
      if (distSq(ego.x, ego.y, other.x, other.y) > (reach + delay * Math.abs(other.v)) ** 2) continue;
      const stationary = other.isStalled || (other.v < RULE_GEOMETRY.stationarySpeedThresh &&
        (other.observedStationarySec || 0) >= RULE_GEOMETRY.stationaryBlockSec);
      const ov = stationary ? 0 : other.v;
      const oCos = Math.cos(other.theta);
      const oSin = Math.sin(other.theta);
      const ovx = ov * oCos;
      const ovy = ov * oSin;
      const ox = other.x + (delay > 0 ? (other.vx ?? ovx) * delay : 0);
      const oy = other.y + (delay > 0 ? (other.vy ?? ovy) * delay : 0);
      const along = ox * fx + oy * fy - egoAlong;
      const lat = ox * rx + oy * ry - egoLat;
      const articulatedPair = ego.hasTrailer || other.hasTrailer;
      if (!reversing && along <= 0.2 && !articulatedPair) continue;
      if (reversing && along >= 0 && !ego.hasTrailer) continue;
      const otherYaw = other.hasTrailer && !stationary ? (other.yawRate ?? (ov / other.wheelbase) * Math.tan(other.delta || 0)) : 0;
      const trailerTheta = other.trailerTheta ?? other.theta;
      const trailerYaw = other.hasTrailer && !stationary
        ? (other.trailerYawRate ?? getTrailerYawRate(other.vehicleParams, other.theta, trailerTheta, ov, otherYaw)) : 0;
      obs.x = ox;
      obs.y = oy;
      obs.theta = other.theta + otherYaw * delay;
      obs.length = other.length;
      obs.width = other.width;
      obs.vehicleParams = other.vehicleParams;
      obs.hasTrailer = other.hasTrailer;
      obs.trailerTheta = trailerTheta + trailerYaw * delay;
      obs.bodyCircleCount = other.bodyCircleCount;
      obs.circleOffset = other.circleOffset;
      obs.circleRadius = other.circleRadius;

      const bothCars = ego.vehicleTypeId === 0 && (other.vehicleTypeId ?? 0) === 0;
      const frontGap = getVehicleProjection(obs, fx, fy, this._aebProjection).min - egoFront;
      const forwardDot = fx * oCos + fy * oSin;
      if (reversing) {
        if (bothCars) {
          if (along < -0.5 && Math.abs(lat) < 2.25 && distSq(ox, oy, ego.x, ego.y) <= 49) {
            outAccel = Math.max(outAccel, params.maxAccel);
          }
          continue;
        }
        const rearGap = egoRear - this._aebProjection.max;
        if (along < -0.5 && rearGap > -1 && rearGap < 2.6 + Math.max(0, ov * forwardDot) * 0.4) {
          const side = getVehicleProjection(obs, rx, ry, this._aebProjection);
          const sideCenter = ego.hasTrailer ? this._aebPredictions[0][(circleCount - 1) * 3] * rx +
            this._aebPredictions[0][(circleCount - 1) * 3 + 1] * ry : egoLat;
          if (side.min - 1.25 < sideCenter && side.max + 1.25 > sideCenter) {
            outAccel = Math.max(outAccel, probingReverse ? 0 : params.maxAccel);
          }
        }
      } else if (!stationary && along > 1.5 && forwardDot > 0.45 &&
          (bothCars ? along < 4.8 + v * 0.42 && Math.abs(lat) < 1.95
            : frontGap < 0.55 + v * 0.45 && Math.abs(lat) < (ego.width + obs.width) * 0.5 + 0.2)) {
        const vClose = v - ov * forwardDot;
        if (vClose > 0.4) outAccel = Math.min(outAccel, clamp(-2.2 - vClose * 1.4, maxBrake, -1.8));
      }

      if (!reversing && along <= 0.2 && !(ego.hasTrailer && Math.abs(omega) > 0.04)) continue;
      const preciseSweep = !bothCars && (egoExtra > 0.15 || other.hasTrailer) &&
        (this.lastRuleCtx?.egoInConflictBox || (reversing && along < 0));
      for (let hi = 0; hi < AEB_HORIZONS.length; hi++) {
        const t = AEB_HORIZONS[hi];
        obs.x = ox + ovx * t;
        obs.y = oy + ovy * t;
        obs.theta = other.theta + otherYaw * (delay + t);
        if (other.hasTrailer) {
          const limit = other.vehicleParams.maxArticulation;
          const gamma = clamp(wrapAngle(obs.theta - trailerTheta - trailerYaw * (delay + t)), -limit, limit);
          obs.trailerTheta = obs.theta - gamma;
        }
        const otherCount = writeVehicleCircles(obs, this._aebCircles,
          otherYaw === 0 ? oCos : Math.cos(obs.theta), otherYaw === 0 ? oSin : Math.sin(obs.theta));
        const dPred = circleSetsMinDist(this._aebPredictions[hi], circleCount, this._aebCircles, otherCount);
        if (dPred < 0.42) {
          if (preciseSweep) {
            const mid = ego.theta + omega * t * 0.5;
            pose.x = ego.x + sweepV * t * Math.cos(mid);
            pose.y = ego.y + sweepV * t * Math.sin(mid);
            pose.theta = ego.theta + omega * t;
            if (ego.hasTrailer) pose.trailerTheta = stepTrailerHeading(params, ego.theta, mid, pose.theta, ego.trailerTheta, sweepV, omega, t);
            if (!vehicleObbIntersect(pose, obs, 0.18)) continue;
          }
          if (reversing) outAccel = Math.max(outAccel, probingReverse ? 0 : params.maxAccel);
          else {
            const reqBrake = t <= 0.35 || dPred < 0.18 ? maxBrake
              : clamp(-(v * v) / Math.max(0.8, 2 * Math.max(0.4, bothCars ? along - 4.2 : frontGap + 0.2)), maxBrake, -4.5);
            outAccel = Math.min(outAccel, reqBrake);
          }
          break;
        }
      }
    }

    if (outAccel < -3.5 && outAccel < accelCmd - 0.5) {
      this.mode = '紧急避障';
    }

    // 60Hz single-circle pedestrian AEB (strictly ignores pure sidewalk walkers)
    const shieldCostmap = opts && opts.costmap ? opts.costmap : null;
    const pedListRaw = opts && opts.pedestrians ? opts.pedestrians : null;
    const pedGrid = opts && opts.pedSpatialGrid ? opts.pedSpatialGrid : null;
    const percPeds = this.lastPerception && this.lastPerception.pedestrians ? this.lastPerception.pedestrians : null;
    if (egoZ < elevSep && ((percPeds && percPeds.length > 0) || pedListRaw || pedGrid)) {
      const pedBuf = this._aebBuf;
      pedBuf.length = 0;
      seenIds.clear();
      if (percPeds) {
        for (let i = 0; i < percPeds.length; i++) {
          const p = percPeds[i];
          seenIds.add(p.id);
          pedBuf.push({
            id: p.id,
            x: p.x + (p.vx || 0) * elapsed,
            y: p.y + (p.vy || 0) * elapsed,
            vx: p.vx || 0,
            vy: p.vy || 0,
            radius: p.circleRadius !== undefined ? p.circleRadius : RULE_GEOMETRY.pedRadius,
            state: p.pedState !== undefined ? p.pedState : 0,
          });
        }
      }
      const pedRadarR = blindR + egoExtra;
      const radarPeds = pedGrid
        ? pedGrid.queryRadius(ego.x, ego.y, pedRadarR, this._radarBuf)
        : pedListRaw;
      if (radarPeds) {
        for (let i = 0; i < radarPeds.length; i++) {
          const rp = radarPeds[i];
          if (seenIds.has(rp.id)) continue;
          const dx = rp.x - ego.x;
          const dy = rp.y - ego.y;
          if (dx * dx + dy * dy <= pedRadarR * pedRadarR) {
            seenIds.add(rp.id);
            pedBuf.push({
              id: rp.id,
              x: rp.x,
              y: rp.y,
              vx: rp.vx || 0,
              vy: rp.vy || 0,
              radius: rp.radius !== undefined ? rp.radius : RULE_GEOMETRY.pedRadius,
              state: rp.state !== undefined ? rp.state : 0,
            });
          }
        }
      }
      let pedTriggered = false;
      for (let i = 0; i < pedBuf.length; i++) {
        const p = pedBuf[i];
        const isCrossing = p.state === 2;
        const onRoad = Boolean(shieldCostmap && shieldCostmap.isWalkableWorld(p.x, p.y));
        if (!isCrossing && !onRoad) continue;
        const dx0 = p.x - ego.x;
        const dy0 = p.y - ego.y;
        if (dx0 * dx0 + dy0 * dy0 > (11.5 + egoExtra) ** 2) continue;
        const along = dx0 * fx + dy0 * fy;
        if (!ego.hasTrailer && (reversing ? along >= 0.1 : along <= 0.1)) continue;
        if (ego.hasTrailer && !reversing && along <= 0.1 && Math.abs(omega) < 0.04) continue;
        const pedCircle = this._aebPedCircle;
        pedCircle[2] = p.radius;
        for (let hi = 0; hi < AEB_HORIZONS.length; hi++) {
          const t = AEB_HORIZONS[hi];
          pedCircle[0] = p.x + p.vx * t;
          pedCircle[1] = p.y + p.vy * t;
          const dPred = circleSetsMinDist(this._aebPredictions[hi], circleCount, pedCircle, 1);
          if (dPred >= 0.48) continue;
          if (reversing) {
            outAccel = Math.max(outAccel, probingReverse ? 0 : params.maxAccel);
          } else {
            const buffer = Math.max(RULE_GEOMETRY.pedCrosswalkBuffer, vehicleStopLineBuffer(ego));
            const reqBrake = t <= 0.35 || dPred < 0.22 ? maxBrake
              : clamp(-(v * v) / Math.max(0.7, 2 * Math.max(0.3, along - buffer)), maxBrake, -4.0);
            if (reqBrake < outAccel) {
              outAccel = reqBrake;
              pedTriggered = true;
            }
          }
          break;
        }
      }
      if (pedTriggered) {
        this.mode = outAccel <= -5.0 ? '紧急避障' : '礼让行人';
      }
    }

    // 60Hz entry-line yield guard using live distance to world-coordinate stopDirective.stopPoint
    const sd = (this.lastRuleCtx && this.lastRuleCtx.stopDirective) || this.lastStopDirective;
    if (
      !this.allowReverse &&
      v > 0.35 &&
      this.driverParams.ruleWeight >= 0.35 &&
      sd &&
      sd.active &&
      sd.stopPoint &&
      sd.stopDir &&
      (sd.reason === 'pedestrian_yield' ||
        (this.driverParams.ruleWeight >= 0.55 &&
          this.lastRuleCtx &&
          this.lastRuleCtx.egoApproachingJunction &&
          (sd.reason === 'crossing' || sd.reason === 'left_turn')))
    ) {
      const liveDist = Math.max(0, (sd.stopPoint.x - ego.x) * sd.stopDir.x + (sd.stopPoint.y - ego.y) * sd.stopDir.y);
      if (sd.reason === 'pedestrian_yield' && liveDist <= 0.85) {
        if (-2.5 < outAccel) {
          outAccel = -2.5;
          this.mode = '礼让行人';
        }
      } else if (liveDist <= 4.5 && v * v > 2 * 2.2 * Math.max(0.1, liveDist)) {
        const reqBrake = clamp(
          -(v * v) / Math.max(0.5, 2 * Math.max(0.2, liveDist - 0.15)),
          maxBrake,
          -1.8
        );
        if (reqBrake < outAccel) {
          outAccel = reqBrake;
          if (sd.reason === 'pedestrian_yield') this.mode = '礼让行人';
        }
      }
    }

    // Live 60Hz red-light stop-line halt guard (releases immediately when light turns green!)
    const shieldTurnType =
      this.activeJunctionState && this.activeJunctionState.guide
        ? this.activeJunctionState.guide.turnType
        : this._approachingUTurn
          ? 'left'
          : null;
    const liveStopLines =
      trafficLights && opts && opts.simTime !== undefined
        ? trafficLights.getActiveStopLinesForAgent(ego, simTime, shieldTurnType)
        : this.activeStopLines;
    if (this.driverParams.ruleWeight >= 0.65 && liveStopLines?.length && !reversing && v > 0.15) {
      for (let i = 0; i < liveStopLines.length; i++) {
        const sl = liveStopLines[i];
        if (sl.color !== 'red') continue;
        const stopBuf = sl.stopBuffer ?? vehicleStopLineBuffer(ego);
        const dx = ego.x - sl.x;
        const dy = ego.y - sl.y;
        const s0 = dx * sl.nx + dy * sl.ny;
        const lat0 = Math.abs(-dx * sl.ny + dy * sl.nx);
        const distToStopBuf = -stopBuf - s0;
        const brakeDistNeeded = v * 0.14 + (v * v) / (2 * Math.max(2.5, -maxBrake * 0.72));
        if (lat0 <= sl.halfWidth + 1.2 && s0 <= 0 && distToStopBuf <= brakeDistNeeded + 0.35) {
          const reqBrake =
            distToStopBuf <= 0.25
              ? maxBrake
              : clamp(-(v * v) / Math.max(0.5, 2 * distToStopBuf), maxBrake, -0.4);
          if (reqBrake < outAccel) {
            outAccel = reqBrake;
            if (distToStopBuf <= 3.5) this.mode = '红灯等待';
          }
        }
      }
    }

    return outAccel;
  }

  physicsStep(dt, costmap, allVehicles = null, stalledCars = null, spatialGrid = null, shieldOpts = null) {
    const safeAccel = allVehicles
      ? this.applySafetyShield(this.currentCmd.accel, allVehicles, stalledCars, spatialGrid, shieldOpts || {})
      : this.currentCmd.accel;

    const maxSpeedCap = costmap.hasRoadHierarchy
      ? Math.max(
          this.driverParams.targetSpeed + 1.2,
          (costmap.getEffectiveSpeedLimit(this.vehicle.x, this.vehicle.y, this.vehicle.level || 0) || 8.2) *
            (this.driverParams.targetSpeed / 8.2) +
            1.5
        )
      : this.driverParams.targetSpeed + 1.2;

    this.vehicle.step(
      safeAccel,
      this.currentCmd.steerRate,
      dt,
      this.vehicle.vehicleParams,
      maxSpeedCap,
      this.allowReverse
    );
    if (costmap.numLevels > 1) {
      this.vehicle.level = costmap.resolveLevel(this.vehicle.x, this.vehicle.y, this.vehicle.level || 0);
      this.vehicle.z = costmap.sampleElevation(this.vehicle.x, this.vehicle.y, this.vehicle.level);
    }
    const guideTurn =
      this.activeJunctionState && this.activeJunctionState.guide
        ? this.activeJunctionState.guide.turnType
        : null;
    if (this.lastLaneDirective && this.lastLaneDirective.desiredTurnSignal !== 0) {
      this.vehicle.turnSignal = this.lastLaneDirective.desiredTurnSignal;
    } else if (guideTurn === 'left' || (!guideTurn && this._approachingUTurn)) {
      this.vehicle.turnSignal = -1;
    } else if (guideTurn === 'right') {
      this.vehicle.turnSignal = 1;
    } else {
      this.vehicle.turnSignal = this.vehicle.delta < -0.18 ? -1 : this.vehicle.delta > 0.18 ? 1 : 0;
    }

    const wrongWayNow = costmap.isWrongWay(this.vehicle.x, this.vehicle.y, this.vehicle.theta, this.vehicle.level || 0);
    if (this.vehicle.trail.length > 0) {
      this.vehicle.trail[this.vehicle.trail.length - 1].wrongWay = wrongWayNow;
    }

    this.vehicle.x = clamp(this.vehicle.x, 1.5, costmap.worldWidth - 1.5);
    this.vehicle.y = clamp(this.vehicle.y, 1.5, costmap.worldHeight - 1.5);
    return wrongWayNow;
  }

  computeLaneSummary(
    costmap,
    turnGuide = null,
    laneDirective = null,
    targetLanePreference = null,
    egoInConflictBox = false,
    egoApproachingJunction = false
  ) {
    const v = this.vehicle;
    const laneTmp = this._ruleScratch.egoLane;
    const hasLaneFn = Boolean(costmap && typeof costmap.sampleLaneInfo === 'function');
    if (hasLaneFn) {
      costmap.sampleLaneInfo(v.x, v.y, v.theta, laneTmp, undefined, undefined, v.level || 0);
    } else {
      laneTmp.onRoad = false;
    }
    const onRoad = Boolean(laneTmp.onRoad);
    const inBox = Boolean(egoInConflictBox);
    const laneCount = onRoad ? Math.max(1, laneTmp.laneCount || laneTmp.lanesPerDir || 1) : 0;
    const currentLane = onRoad ? clamp(laneTmp.laneIndex || 0, 0, laneCount - 1) : -1;
    let targetLane = currentLane;
    if (laneDirective && (laneDirective.state === 'COMMITTED' || laneDirective.state === 'PREPARE')) {
      targetLane = onRoad ? clamp(laneDirective.targetLaneIdx, 0, laneCount - 1) : laneDirective.targetLaneIdx;
    } else if (targetLanePreference !== null && onRoad) {
      targetLane = clamp(targetLanePreference, 0, laneCount - 1);
    }
    const allowedLanes =
      turnGuide && egoApproachingJunction && Array.isArray(turnGuide.allowedLaneIndices) && turnGuide.allowedLaneIndices.length > 0
        ? [...turnGuide.allowedLaneIndices]
        : null;
    const laneTurns =
      turnGuide && egoApproachingJunction && turnGuide.junction && turnGuide.inLegIdx >= 0
        ? [...getLegLaneTurns(turnGuide.junction, turnGuide.inLegIdx)]
        : null;
    const inWrongLane = Boolean(
      onRoad && !inBox && allowedLanes && allowedLanes.length > 0 && !allowedLanes.includes(currentLane)
    );
    return {
      onRoad,
      inBox,
      currentLane,
      laneCount,
      targetLane,
      allowedLanes,
      laneTurns,
      state: laneDirective ? laneDirective.state : 'KEEP',
      reason: laneDirective ? laneDirective.reason : 'keep',
      turnType: turnGuide ? turnGuide.turnType : (this._approachingUTurn ? 'uturn' : null),
      inWrongLane,
    };
  }

  getLaneSummary(costmap = null) {
    if (this.lastLaneSummary) return this.lastLaneSummary;
    if (!costmap) return null;
    const guide = this.activeJunctionState ? this.activeJunctionState.guide : null;
    const inBox = Boolean(
      guide && guide.junction && isPointInJunctionBox(guide.junction, this.vehicle.x, this.vehicle.y, 0.3)
    );
    const approaching = Boolean(guide && guide.inLeg && !inBox);
    return this.computeLaneSummary(costmap, guide, this.lastLaneDirective, null, inBox, approaching);
  }

  getNavSummary(edgeTravelTime = null, edgeSpeedRatio = null, simTime = 0) {
    if (!this.navSession) return null;
    return this.navSession.getSummary(this.vehicle, edgeTravelTime, edgeSpeedRatio, simTime);
  }
}
