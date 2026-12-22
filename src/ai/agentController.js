import { clamp, angleDiff } from '../core/math.js';
import { DRIVER_PRESETS, VEHICLE_PARAMS } from '../core/presets.js';
import { getCachedFlowField } from '../map/flowfield.js';
import { JunctionGuideResolver } from '../map/junctionGuides.js';
import { HumanPerception } from './perception.js';
import { MPPIPlanner } from './mppi.js';
import { planHybridAStar } from './hybridAStar.js';
import { evaluateTrafficRules } from './trafficRules.js';

export class AgentController {
  constructor(opts) {
    this.vehicle = opts.vehicle;
    this.isEgo = Boolean(opts.isEgo);
    this.presetId = opts.presetId || 'balanced';
    this.driverParams = { ...DRIVER_PRESETS[this.presetId], ...(opts.driverParams || {}) };
    this.baseRuleWeight = this.driverParams.ruleWeight;
    this.seed = opts.seed || 2026;
    this.planSlot = opts.planSlot || 0;
    this.routeIndex = opts.routeIndex !== undefined ? opts.routeIndex : -1;

    this.perception = new HumanPerception(opts.costmap, this.seed + 17);
    this.mppi = new MPPIPlanner(this.seed + 101, opts.mppiConfig || {});

    this.goal = opts.goal ? { ...opts.goal } : { x: 0, y: 0, radius: 4.5 };
    this.goalNodeIndex = opts.goalNodeIndex !== undefined ? opts.goalNodeIndex : -1;
    this.flowField = opts.flowField || getCachedFlowField(opts.costmap, this.goal.x, this.goal.y, this.goal.radius || 4.5);

    this.currentCmd = { accel: 0.4, steerRate: 0 };
    this.allowReverse = false;
    this.waitingAtRedLight = false;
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
    this.activeJunctionState = null;

    this.mode = 'MPPI 巡航';
    this.lastPlanMs = 0;
    this.phantomTriggers = 0;
    this.hybridTriggers = 0;
    this._aebBuf = [];
    this._stallBuf = [];
    this.lastPerception = this.perception.update(
      0,
      1 / 60,
      this.vehicle,
      opts.initialVehicles || [],
      opts.stalledCars || [],
      this.driverParams
    );
  }

  setGoal(costmap, x, y, radius = 4.5, simTime = 0, goalNodeIndex = -1, useCache = true) {
    const snapped = costmap.getNearestWalkable(x, y, 12);
    if (!snapped) return false;
    this.goal = { x: snapped.x, y: snapped.y, radius };
    this.goalNodeIndex = goalNodeIndex;
    this.flowField = useCache
      ? getCachedFlowField(costmap, snapped.x, snapped.y, radius)
      : getCachedFlowField(costmap, snapped.x, snapped.y, radius);
    this.hybridPath = [];
    this.hybridCursor = 0;
    this.hybridTimer = 0;
    this.stuckStartPos = null;
    this.hybridProgressAnchor = null;
    this.ruleWaitSec = 0;
    this.lastRuleCtx = null;
    this.activeJunctionState = null;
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

      let earlyClear = false;
      if (progressed >= 3.5 && curWp && curWp.dir > 0) {
        const g = this.flowField.sampleGradient(v.x, v.y);
        const gAng = Math.atan2(g.y, g.x);
        if (Math.abs(angleDiff(gAng, v.theta)) < 0.85) {
          const fx = Math.cos(v.theta);
          const fy = Math.sin(v.theta);
          let blockedAhead = false;
          for (let i = 0; i < stalledCars.length; i++) {
            const sc = stalledCars[i];
            const dx = sc.x - v.x;
            const dy = sc.y - v.y;
            const along = dx * fx + dy * fy;
            const lat = Math.abs(-dx * fy + dy * fx);
            if (along > 0.5 && along < 6.0 && lat < 2.2) {
              blockedAhead = true;
              break;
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
      }
      return;
    }

    if (distGoal < 5.5) {
      this.stuckTotalSec = 0;
      return;
    }

    // Queued calmly at a red light (or behind a red-light queue): freeze stuck timers!
    if (this.waitingAtRedLight) {
      this.progressAnchor.t += dt;
      this.stuckTotalSec = 0;
      return;
    }

    const inBoxNow = Boolean(
      this.lastRuleCtx && (this.lastRuleCtx.egoInConflictBox || this.lastRuleCtx.egoInOpen)
    );

    // Waiting politely for traffic rules outside the conflict box: freeze stuck timers!
    if (
      !inBoxNow &&
      this.lastRuleCtx &&
      this.lastRuleCtx.hasYieldStop &&
      (this.lastRuleCtx.egoApproachingJunction ||
        this.lastRuleCtx.boxBlockedYield ||
        this.lastRuleCtx.yieldReason === 'box_blocked' ||
        this.ruleWaitSec < 14.0)
    ) {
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
    let hasNearbySlowObs = false;
    const fx = Math.cos(this.vehicle.theta);
    const fy = Math.sin(this.vehicle.theta);
    const perceived = this.lastPerception.vehicles;
    for (let i = 0; i < perceived.length; i++) {
      const v = perceived[i];
      const dx = v.x - this.vehicle.x;
      const dy = v.y - this.vehicle.y;
      const d = Math.hypot(dx, dy);
      if (d < 13.5) {
        if (!v.isStalled && v.v > 2.2) waitingFastTraffic = true;
        else hasNearbySlowObs = true;
      }
      if (!v.isStalled && d < 12.5) {
        const along = dx * fx + dy * fy;
        const lat = Math.abs(-dx * fy + dy * fx);
        const headingDot = fx * Math.cos(v.theta) + fy * Math.sin(v.theta);
        if (along > 0.5 && along < 11.5 && lat < 2.2 && headingDot > 0.45) {
          waitingSameDirQueue = true;
        }
      }
    }

    if (!inBoxNow && waitingSameDirQueue) {
      this.progressAnchor.t += dt;
      this.stuckTotalSec = 0;
      return;
    }

    if (this.vehicle.v < 1.35) {
      this.patienceAccum += dt;
      this.stuckTotalSec += dt;
    }

    const stuckDur = simTime - this.progressAnchor.t;
    const gStuck = this.flowField.sampleGradient(this.vehicle.x, this.vehicle.y);
    const facingAway = fx * gStuck.x + fy * gStuck.y < -0.25;
    const wallDist = costmap.sampleWallDist(this.vehicle.x, this.vehicle.y);
    const wallAhead =
      costmap.sampleWallDist(this.vehicle.x + fx * 3.5, this.vehicle.y + fy * 3.5) < 1.15 ||
      costmap.sampleWallDist(this.vehicle.x + fx * 6.0, this.vehicle.y + fy * 6.0) < 1.15;
    const stuckLimit = inBoxNow
      ? facingAway || wallDist < 2.0 || wallAhead
        ? 2.8
        : 5.2
      : wallAhead
        ? 3.5
        : 4.6;
    let boxClearingActive = false;
    if (inBoxNow) {
      for (let i = 0; i < perceived.length; i++) {
        const pv = perceived[i];
        if (!pv.isStalled && pv.v > 1.2 && Math.hypot(pv.x - this.vehicle.x, pv.y - this.vehicle.y) < 10.0) {
          boxClearingActive = true;
          break;
        }
      }
    }
    if (
      stuckDur > stuckLimit &&
      !waitingFastTraffic &&
      (!boxClearingActive || wallAhead) &&
      (hasNearbySlowObs || facingAway || wallDist < 2.2 || wallAhead || (inBoxNow && stuckDur > 5.2))
    ) {
      const staticObs = [];
      for (let i = 0; i < stalledCars.length; i++) staticObs.push(stalledCars[i]);
      const candVehicles = spatialGrid
        ? spatialGrid.queryRadius(this.vehicle.x, this.vehicle.y, 22.5, this._stallBuf)
        : allVehicles;
      for (let i = 0; i < candVehicles.length; i++) {
        const other = candVehicles[i];
        if (other.id !== this.vehicle.id && other.v < 1.0 && Math.hypot(other.x - this.vehicle.x, other.y - this.vehicle.y) < 22) {
          staticObs.push(other);
        }
      }
      const path = planHybridAStar(
        { x: this.vehicle.x, y: this.vehicle.y, theta: this.vehicle.theta },
        { x: this.flowField.goalX, y: this.flowField.goalY },
        costmap,
        staticObs,
        1500,
        this.vehicle.wheelbase,
        this.flowField
      );
      if (path.length >= 2) {
        this.hybridPath = path;
        this.hybridCursor = 1;
        this.hybridTimer = 0;
        this.stuckStartPos = { x: this.vehicle.x, y: this.vehicle.y };
        this.hybridProgressAnchor = { x: this.vehicle.x, y: this.vehicle.y, t: simTime };
        this.hybridTriggers++;
      } else {
        this.progressAnchor.t = simTime - 1.2;
      }
    }
  }

  planStep(simTime, planDt, costmap, allVehicles, stalledCars, opts = {}) {
    const holdAtGoal = Boolean(opts.holdAtGoal);
    const exportSamples = Boolean(opts.exportSamples);
    const trafficLights = opts.trafficLights || null;
    const redLightWaitSet = opts.redLightWaitSet || null;
    const spatialGrid = opts.spatialGrid || null;

    this.lastPerception = this.perception.update(
      simTime,
      planDt,
      this.vehicle,
      allVehicles,
      stalledCars,
      this.driverParams,
      trafficLights,
      spatialGrid
    );

    this.activeStopLines = trafficLights
      ? trafficLights.getActiveStopLinesForAgent(this.vehicle, simTime)
      : [];

    const fx = Math.cos(this.vehicle.theta);
    const fy = Math.sin(this.vehicle.theta);
    const perceived = this.lastPerception.vehicles;

    // Detect if queued at a red light OR queued behind another car waiting at red
    let waitingRed = false;
    if (this.vehicle.v < 1.4 && this.driverParams.ruleWeight >= 0.65) {
      if (this.activeStopLines.some((sl) => sl.color === 'red' && sl.s0 > -11.0)) {
        waitingRed = true;
      } else if (redLightWaitSet && redLightWaitSet.size > 0) {
        for (let i = 0; i < perceived.length; i++) {
          const o = perceived[i];
          if (!redLightWaitSet.has(o.id)) continue;
          const dx = o.x - this.vehicle.x;
          const dy = o.y - this.vehicle.y;
          const along = dx * fx + dy * fy;
          const lat = Math.abs(-dx * fy + dy * fx);
          const headingDot = fx * Math.cos(o.theta) + fy * Math.sin(o.theta);
          if (along > 1.0 && along < 10.5 && lat < 2.4 && headingDot > 0.65) {
            waitingRed = true;
            break;
          }
        }
      }
    }
    this.waitingAtRedLight = waitingRed;

    const distGoal = Math.hypot(this.vehicle.x - this.flowField.goalX, this.vehicle.y - this.flowField.goalY);
    if (holdAtGoal) {
      this.allowReverse = false;
      this.waitingAtRedLight = false;
      this.lastRuleCtx = null;
      this.ruleWaitSec = 0;
      this.currentCmd = {
        accel: clamp(-this.vehicle.v * 2.2, VEHICLE_PARAMS.maxBrake, 0.2),
        steerRate: clamp(-this.vehicle.delta * 2.0, -VEHICLE_PARAMS.maxSteerRate, VEHICLE_PARAMS.maxSteerRate),
      };
      this.mode = '到达目标';
      this.lastPlanMs = 0;
      return { computeMs: 0, mode: this.mode, phantomActive: false, borrowedLane: false, waitingRed: false };
    }

    const localTarget = this.getActiveLocalTarget();
    const allowReverse = Boolean(localTarget && localTarget.dir < 0);
    this.allowReverse = allowReverse;
    const patienceRelief = clamp((this.patienceAccum - this.driverParams.patienceSec) / 1.5, 0, 1);

    let turnGuide = null;
    if (!localTarget && !allowReverse && costmap.junctions && costmap.junctions.length > 0) {
      if (!costmap._junctionResolver) {
        costmap._junctionResolver = new JunctionGuideResolver(costmap.junctions);
      }
      this.activeJunctionState = costmap._junctionResolver.resolveForAgent(
        this.vehicle,
        this.flowField,
        this.activeJunctionState,
        trafficLights,
        simTime
      );
      turnGuide = this.activeJunctionState ? this.activeJunctionState.guide : null;
    } else {
      this.activeJunctionState = null;
    }

    const egoAtGreenLight = Boolean(
      trafficLights &&
        trafficLights.enabled &&
        trafficLights.isPointAtGreenIntersection(this.vehicle.x, this.vehicle.y, this.vehicle, simTime)
    );
    const ruleCtx = evaluateTrafficRules(this.vehicle, costmap, perceived, this.driverParams, {
      turnGuide,
      activeStopLines: this.activeStopLines,
      patienceRelief,
      ruleWaitSec: this.ruleWaitSec,
      egoAtGreenLight,
      simTime,
      trafficLights,
    });
    this.lastRuleCtx = ruleCtx;

    if (this.waitingAtRedLight) {
      this.ruleWaitSec = 0;
    } else if (ruleCtx.hasYieldStop && this.vehicle.v < 1.8) {
      this.ruleWaitSec += planDt;
    } else if (this.vehicle.v > 2.2) {
      this.ruleWaitSec = Math.max(0, this.ruleWaitSec - planDt * 2.5);
    } else if (!ruleCtx.hasYieldStop && !ruleCtx.egoInConflictBox) {
      this.ruleWaitSec = Math.max(0, this.ruleWaitSec - planDt * 1.0);
    }

    this.checkStallAndRecovery(simTime, planDt, distGoal, costmap, allVehicles, stalledCars, spatialGrid);
    const updatedLocalTarget = this.getActiveLocalTarget();
    const updatedAllowReverse = Boolean(updatedLocalTarget && updatedLocalTarget.dir < 0);
    this.allowReverse = updatedAllowReverse;

    const stalledAhead = ruleCtx.stalledInOwnLane;
    const allowOncomingBorrow = ruleCtx.allowOncomingBorrow;

    const res = this.mppi.plan(
      this.vehicle,
      this.flowField,
      costmap,
      this.lastPerception.allObstacles,
      this.driverParams,
      {
        allowReverse: updatedAllowReverse,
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
      }
    );

    this.currentCmd = { accel: res.accelCmd, steerRate: res.steerRateCmd };
    if (
      (this.waitingAtRedLight || ruleCtx.hasYieldStop) &&
      !updatedLocalTarget &&
      !updatedAllowReverse &&
      Math.abs(this.vehicle.v) < 0.35
    ) {
      this.currentCmd.steerRate = clamp(-this.vehicle.delta * 2.5, -0.8, 0.8);
    }
    this.mode = this.waitingAtRedLight && !updatedLocalTarget ? '红灯排队' : res.mode;
    this.lastPlanMs = res.computeMs;
    if (res.phantomActive) this.phantomTriggers++;
    return { ...res, waitingRed: this.waitingAtRedLight };
  }

  applySafetyShield(accelCmd, allVehicles, stalledCars, spatialGrid = null) {
    const ego = this.vehicle;
    const v = ego.v;
    const fx = Math.cos(ego.theta);
    const fy = Math.sin(ego.theta);
    const rx = -fy;
    const ry = fx;

    // Reverse-gear safety guard: never back into traffic behind Ego
    if (this.allowReverse) {
      if (v >= -0.15) return accelCmd;
      let outRev = accelCmd;
      const revVehicles = spatialGrid
        ? spatialGrid.queryRadius(ego.x, ego.y, 7.5, this._aebBuf)
        : allVehicles;
      for (let group = 0; group < 2; group++) {
        const list = group === 0 ? revVehicles : stalledCars;
        if (!list) continue;
        for (let i = 0; i < list.length; i++) {
          const other = list[i];
          if (other.id === ego.id) continue;
          const dx0 = other.x - ego.x;
          const dy0 = other.y - ego.y;
          if (dx0 * dx0 + dy0 * dy0 > 49.0) continue; // 7.0m
          const along = dx0 * fx + dy0 * fy;
          const lat = dx0 * rx + dy0 * ry;
          if (along < -0.5 && Math.abs(lat) < 2.25) {
            outRev = Math.max(outRev, 3.8);
          }
        }
      }
      return outRev;
    }

    if (v <= 0.25) return accelCmd;

    let outAccel = accelCmd;
    const omega = (v / (ego.wheelbase || VEHICLE_PARAMS.wheelbase)) * Math.tan(ego.delta);
    const eOff = ego.circleOffset !== undefined ? ego.circleOffset : VEHICLE_PARAMS.circleOffset;
    const eRad = ego.circleRadius !== undefined ? ego.circleRadius : VEHICLE_PARAMS.circleRadius;
    const horizons = [0.15, 0.35, 0.55, 0.75];
    const fwdVehicles = spatialGrid
      ? spatialGrid.queryRadius(ego.x, ego.y, 12.0, this._aebBuf)
      : allVehicles;

    for (let group = 0; group < 2; group++) {
      const list = group === 0 ? fwdVehicles : stalledCars;
      if (!list) continue;
      for (let i = 0; i < list.length; i++) {
        const other = list[i];
        if (other.id === ego.id) continue;
        const dx0 = other.x - ego.x;
        const dy0 = other.y - ego.y;
        const d2 = dx0 * dx0 + dy0 * dy0;
        if (d2 > 132.25) continue; // 11.5m fast reject

        const along = dx0 * fx + dy0 * fy;
        const lat = dx0 * rx + dy0 * ry;
        const ov = other.isStalled ? 0 : other.v;
        const oCos = Math.cos(other.theta);
        const oSin = Math.sin(other.theta);
        const ovx = ov * oCos;
        const ovy = ov * oSin;
        const oOff = other.circleOffset !== undefined ? other.circleOffset : VEHICLE_PARAMS.circleOffset;
        const oRad = other.circleRadius !== undefined ? other.circleRadius : VEHICLE_PARAMS.circleRadius;

        // Smooth car-following cap strictly for same-direction moving vehicles ahead
        if (
          !other.isStalled &&
          along > 1.5 &&
          along < 4.8 + v * 0.42 &&
          Math.abs(lat) < 1.95 &&
          fx * oCos + fy * oSin > 0.45
        ) {
          const vClose = v - (ovx * fx + ovy * fy);
          if (vClose > 0.4) {
            const cap = clamp(-2.2 - vClose * 1.4, VEHICLE_PARAMS.maxBrake, -1.8);
            if (cap < outAccel) outAccel = cap;
          }
        }

        // Short-horizon swept 2-circle collision check (AEB)
        const obx1 = oCos * oOff;
        const oby1 = oSin * oOff;
        for (let hi = 0; hi < 4; hi++) {
          const t = horizons[hi];
          const midT = ego.theta + omega * t * 0.5;
          const eX = ego.x + v * t * Math.cos(midT);
          const eY = ego.y + v * t * Math.sin(midT);
          const eT = ego.theta + omega * t;
          const eCos = Math.cos(eT);
          const eSin = Math.sin(eT);

          const oX = other.x + ovx * t;
          const oY = other.y + ovy * t;

          const ex1 = eX + eCos * eOff;
          const ey1 = eY + eSin * eOff;
          const ex2 = eX - eCos * eOff;
          const ey2 = eY - eSin * eOff;
          const bx1 = oX + obx1;
          const by1 = oY + oby1;
          const bx2 = oX - obx1;
          const by2 = oY - oby1;

          let qx = ex1 - bx1;
          let qy = ey1 - by1;
          let minD2 = qx * qx + qy * qy;
          qx = ex1 - bx2;
          qy = ey1 - by2;
          let c = qx * qx + qy * qy;
          if (c < minD2) minD2 = c;
          qx = ex2 - bx1;
          qy = ey2 - by1;
          c = qx * qx + qy * qy;
          if (c < minD2) minD2 = c;
          qx = ex2 - bx2;
          qy = ey2 - by2;
          c = qx * qx + qy * qy;
          if (c < minD2) minD2 = c;

          const dPred = Math.sqrt(minD2) - (eRad + oRad);
          if (dPred < 0.42 && along > 0.2) {
            const reqBrake =
              t <= 0.35 || dPred < 0.18
                ? VEHICLE_PARAMS.maxBrake
                : clamp(-(v * v) / Math.max(0.8, 2 * Math.max(0.4, along - 4.2)), VEHICLE_PARAMS.maxBrake, -4.5);
            if (reqBrake < outAccel) outAccel = reqBrake;
            break;
          }
        }
      }
    }

    if (outAccel < -3.5 && outAccel < accelCmd - 0.5) {
      this.mode = '紧急避障';
    }

    // 60Hz entry-line yield guard to prevent creeping into blocked/conflicting intersection boxes
    if (
      !this.allowReverse &&
      v > 0.35 &&
      this.driverParams.ruleWeight >= 0.55 &&
      this.lastRuleCtx &&
      this.lastRuleCtx.egoApproachingJunction &&
      this.lastRuleCtx.hasYieldStop &&
      (this.lastRuleCtx.yieldReason === 'box_blocked' ||
        this.lastRuleCtx.yieldReason === 'crossing' ||
        this.lastRuleCtx.yieldReason === 'left_turn') &&
      this.lastRuleCtx.yieldStopDist <= 4.5 &&
      v * v > 2 * 2.2 * Math.max(0.1, this.lastRuleCtx.yieldStopDist)
    ) {
      const reqBrake = clamp(
        -(v * v) / Math.max(0.5, 2 * Math.max(0.2, this.lastRuleCtx.yieldStopDist - 0.15)),
        VEHICLE_PARAMS.maxBrake,
        -1.8
      );
      if (reqBrake < outAccel) {
        outAccel = reqBrake;
      }
    }

    // Crisp red-light stop-line halt guard when lawfulness is enabled
    if (this.driverParams.ruleWeight >= 0.65 && this.activeStopLines.length > 0 && !this.allowReverse && v > 0.15) {
      for (let i = 0; i < this.activeStopLines.length; i++) {
        const sl = this.activeStopLines[i];
        if (sl.color !== 'red') continue;
        const dx = ego.x - sl.x;
        const dy = ego.y - sl.y;
        const s0 = dx * sl.nx + dy * sl.ny;
        const lat0 = Math.abs(-dx * sl.ny + dy * sl.nx);
        if (lat0 <= sl.halfWidth + 1.2 && s0 >= -7.5 && s0 <= -1.6) {
          const reqBrake = clamp(
            -(v * v) / Math.max(0.6, 2 * Math.max(0.25, -2.2 - s0)),
            VEHICLE_PARAMS.maxBrake,
            -1.5
          );
          if (reqBrake < outAccel) {
            outAccel = reqBrake;
            this.mode = '红灯排队';
          }
        }
      }
    }

    return outAccel;
  }

  physicsStep(dt, costmap, allVehicles = null, stalledCars = null, spatialGrid = null) {
    const safeAccel = allVehicles
      ? this.applySafetyShield(this.currentCmd.accel, allVehicles, stalledCars, spatialGrid)
      : this.currentCmd.accel;

    this.vehicle.step(
      safeAccel,
      this.currentCmd.steerRate,
      dt,
      VEHICLE_PARAMS,
      this.driverParams.targetSpeed + 1.2,
      this.allowReverse
    );
    const guideTurn =
      this.activeJunctionState && this.activeJunctionState.guide
        ? this.activeJunctionState.guide.turnType
        : null;
    if (guideTurn === 'left' || (this.lastRuleCtx && this.lastRuleCtx.allowOncomingBorrow)) {
      this.vehicle.turnSignal = -1;
    } else if (guideTurn === 'right') {
      this.vehicle.turnSignal = 1;
    } else {
      this.vehicle.turnSignal = this.vehicle.delta < -0.18 ? -1 : this.vehicle.delta > 0.18 ? 1 : 0;
    }

    const wrongWayNow = costmap.isWrongWay(this.vehicle.x, this.vehicle.y, this.vehicle.theta);
    if (this.vehicle.trail.length > 0) {
      this.vehicle.trail[this.vehicle.trail.length - 1].wrongWay = wrongWayNow;
    }

    this.vehicle.x = clamp(this.vehicle.x, 1.5, costmap.worldWidth - 1.5);
    this.vehicle.y = clamp(this.vehicle.y, 1.5, costmap.worldHeight - 1.5);
    return wrongWayNow;
  }
}
