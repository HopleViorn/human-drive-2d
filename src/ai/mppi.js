import { angleDiff, clamp, createRng, randn, sampleBodyWallClearance } from '../core/math.js';
import { VEHICLE_PARAMS, RULE_GEOMETRY, ROAD_CLASS, getSvoMetrics, vehicleStopLineBuffer } from '../core/presets.js';
import { getLaneCenterOffset, SOLID_BIT_YELLOW, SOLID_BIT_GORE } from '../map/costmap.js';
import {
  isPointInJunctionBox,
  queryTurnGuide,
  sampleTurnGuideAtS,
} from '../map/junctionGuides.js';
import { stepKinematics } from '../sim/vehicle.js';
import { cacheTrailerForecasts, preparePredictedObstacles, evaluateDsfAtStep } from './dsf.js';

const INTERACTION_LABEL_MAP = {
  courtesy_merge: { label: '礼让并线', severity: 'social' },
  left_turn_yield: { label: '左转博弈', severity: 'yield' },
  left_turn_tie: { label: '左转博弈', severity: 'standoff' },
  right_hand_yield: { label: '路口博弈', severity: 'yield' },
  first_arrival: { label: '路口博弈', severity: 'yield' },
  ramp_merge_yield: { label: '匝道汇入', severity: 'yield' },
  hierarchy_yield: { label: '主路让行', severity: 'yield' },
  roundabout_yield: { label: '环岛博弈', severity: 'yield' },
  roundabout_circulating: { label: '环岛博弈', severity: 'priority' },
  oncoming_intruder: { label: '对向会车', severity: 'yield' },
  obs_in_box: { label: '路口让行', severity: 'yield' },
  scissor_cut: { label: '防剪刀切', severity: 'yield' },
  right_turn_yield: { label: '右转让行', severity: 'yield' },
  pedestrian_yield: { label: '礼让行人', severity: 'yield' },
  ego_in_box: { label: '路权优先', severity: 'priority' },
  ego_in_open: { label: '路权优先', severity: 'priority' },
  ego_ahead_cross: { label: '路权优先', severity: 'priority' },
};

const INTERACTION_SEVERITY_RANK = {
  yield: 3,
  standoff: 3,
  social: 2,
  priority: 1,
};

function getVehicleParams(ego) {
  return (ego && ego.vehicleParams) || VEHICLE_PARAMS;
}

function getEgoLength(ego, vp) {
  const raw = ego && ego.vehicleParams;
  if (raw && raw.length !== undefined) return raw.length;
  return (ego && ego.length) ?? (vp && vp.length) ?? VEHICLE_PARAMS.length;
}

function getStopLineBuffer(ego, vp) {
  return vehicleStopLineBuffer({ length: getEgoLength(ego, vp) });
}

export class MPPIPlanner {
  constructor(seed = 2026, config = {}) {
    this.T = config.T || 19;
    this.dt = config.dt || 0.16;
    this.K = config.K || 80;
    this.seedCount = Math.min(12, this.K);
    this.arAlpha = 0.72;
    this.rng = createRng(seed);

    // Pre-allocated typed buffers to avoid GC churn inside multi-agent planning
    this.uAccel = new Float32Array(this.T);
    this.uSteer = new Float32Array(this.T);
    this.candAccel = new Float32Array(this.K * this.T);
    this.candSteer = new Float32Array(this.K * this.T);
    this.costs = new Float32Array(this.K);
    this.weights = new Float32Array(this.K);
    this.trajX = new Float32Array(this.K * (this.T + 1));
    this.trajY = new Float32Array(this.K * (this.T + 1));
    this.weightedAccel = new Float32Array(this.T);
    this.weightedSteer = new Float32Array(this.T);
    this.weightedX = new Float32Array(this.T + 1);
    this.weightedY = new Float32Array(this.T + 1);

    this.lastBestCost = 0;
    this.lastSamples = [];
    this.lastBestTraj = [];
    this.lastInteractions = [];
    this.lastMode = 'MPPI 巡航';
    this.lastSteerRate = 0;
    this._laneInfo = {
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
    this._laneInfo2 = { ...this._laneInfo };
    this._dsfOut = { cost: 0, hardCollision: false, phantomHit: 0, dynamicRisk: 0, socialCost: 0 };
    this._guideOut = { distSq: 0, dist: 0, tx: 1, ty: 0, s: 0 };
    this._guidePt = { x: 0, y: 0, tx: 1, ty: 0 };
    this._state = {
      x: 0,
      y: 0,
      theta: 0,
      v: 0,
      delta: 0,
      a: 0,
      prevA: 0,
      jerk: 0,
      latAcc: 0,
      wheelbase: VEHICLE_PARAMS.wheelbase,
      level: 0,
      trailerTheta: 0,
      trailerYawRate: 0,
      yawRate: 0,
      vehicleParams: VEHICLE_PARAMS,
      hasTrailer: false,
      length: VEHICLE_PARAMS.length,
      width: VEHICLE_PARAMS.width,
      circleOffset: VEHICLE_PARAMS.circleOffset,
      circleRadius: VEHICLE_PARAMS.circleRadius,
      bodyCircleCount: 2,
      circleCount: 2,
    };
    this._egoParams = VEHICLE_PARAMS;
    this._egoStopBuf = RULE_GEOMETRY.stopLineBuffer;
    this._heavyKeepRight = false;
    this._evalCtx = null;
  }

  syncRolloutState(s, ego) {
    const vp = getVehicleParams(ego);
    s.x = ego.x;
    s.y = ego.y;
    s.theta = ego.theta;
    s.v = ego.v;
    s.delta = ego.delta;
    s.a = ego.a;
    s.prevA = ego.prevA;
    s.wheelbase = ego.wheelbase ?? vp.wheelbase;
    s.level = ego.level || 0;
    s.vehicleParams = vp;
    s.hasTrailer = ego.hasTrailer ?? Boolean(vp.trailer);
    s.trailerTheta = ego.trailerTheta ?? ego.theta;
    s.trailerYawRate = ego.trailerYawRate ?? 0;
    s.yawRate = ego.yawRate ?? 0;
    s.length = ego.length ?? vp.length;
    s.width = ego.width ?? vp.width;
    s.circleOffset = ego.circleOffset ?? vp.circleOffset;
    s.circleRadius = ego.circleRadius ?? vp.circleRadius;
    const trailerCount = s.hasTrailer ? vp.trailer?.circleCount ?? 0 : 0;
    s.bodyCircleCount = ego.bodyCircleCount ?? vp.bodyCircleCount ?? Math.max(1, (ego.circleCount ?? 2 + trailerCount) - trailerCount);
    s.circleCount = s.bodyCircleCount + trailerCount;
    return vp;
  }

  reset(seed = 2026) {
    this.rng = createRng(seed);
    this.uAccel.fill(0);
    this.uSteer.fill(0);
    this.lastSamples = [];
    this.lastBestTraj = [];
    this.lastInteractions = [];
    this.lastMode = 'MPPI 巡航';
    this.lastSteerRate = 0;
  }

  shiftWarmStart(planDt = 0.0667) {
    const frac = clamp(planDt / this.dt, 0, 1);
    const inv = 1 - frac;
    for (let t = 0; t < this.T - 1; t++) {
      this.uAccel[t] = this.uAccel[t] * inv + this.uAccel[t + 1] * frac;
      this.uSteer[t] = this.uSteer[t] * inv + this.uSteer[t + 1] * frac;
    }
    this.uAccel[this.T - 1] *= 1 - 0.5 * frac;
    this.uSteer[this.T - 1] *= 1 - 0.7 * frac;
  }

  rolloutGuidedSeed(k, ego, flowField, costmap, preparedObs, activeStopLines, driverParams, opts) {
    const s = this._state;
    const vp = this.syncRolloutState(s, ego);
    const multiLevel = (costmap.numLevels || 1) > 1;
    const hasHierarchy = Boolean(costmap.hasRoadHierarchy);
    const speedFactor = driverParams.targetSpeed / 8.2;

    const T = this.T;
    const dt = this.dt;
    const base = k * T;
    const speedScale = opts.speedScale !== undefined ? opts.speedScale : 1.0;
    const rawAccelCap = opts.maxAccelCap !== undefined ? opts.maxAccelCap : vp.maxAccel;
    const maxAccelCap = Math.min(rawAccelCap, vp.maxAccel);
    const brakeOverride = opts.brakeOverride !== undefined ? opts.brakeOverride : null;
    const egoFront = (s.length ?? VEHICLE_PARAMS.length) * 0.5;
    const stopBuf = this._egoStopBuf;
    const maxSpeedCap = Math.max(3.8, (vp.maxSpeed ?? VEHICLE_PARAMS.maxSpeed) - 0.5);
    const maxSteer = vp.maxSteer ?? VEHICLE_PARAMS.maxSteer;
    const maxSteerRate = vp.maxSteerRate ?? VEHICLE_PARAMS.maxSteerRate;
    const latMode = opts.latMode || 'keep';
    const latOffset = opts.latOffset || 0;
    const explicitTargetOff = opts.targetOff !== undefined ? opts.targetOff : null;
    const useUndir = Boolean(opts.useUndir);
    const pullOut = Boolean(opts.pullOut);
    const turnGuide = opts.turnGuide || null;
    const ruleCtx = opts.ruleCtx || null;
    const laneDirective = opts.laneDirective || null;
    const borrowMode = Boolean(laneDirective && laneDirective.useUndirectedFlow);
    const effUseUndir = useUndir || borrowMode;
    let effSpeedScale = borrowMode ? Math.min(speedScale, 0.78) : speedScale;
    if (laneDirective && laneDirective.gapSeekSpeedScale !== undefined && laneDirective.gapSeekSpeedScale < 1.0) {
      effSpeedScale = Math.min(effSpeedScale, laneDirective.gapSeekSpeedScale);
    }
    const targetSpeed = Math.min(driverParams.targetSpeed, vp.maxSpeed ?? driverParams.targetSpeed);
    const maxLatAccel = driverParams.maxLatAccel || 3.5;
    const ruleW = driverParams.ruleWeight;
    const hasLaneFn = Boolean(costmap && costmap.sampleLaneInfo);
    const laneInfo = this._laneInfo;
    const guideOut = this._guideOut;
    const guidePt = this._guidePt;
    let sTraveled = 0;
    let startOnRoad = false;
    let startRoadDirX = 0;
    let startRoadDirY = 0;
    if (hasLaneFn) {
      costmap.sampleLaneInfo(ego.x, ego.y, ego.theta, laneInfo, undefined, undefined, s.level);
      if (laneInfo.onRoad) {
        startOnRoad = true;
        startRoadDirX = laneInfo.dirX;
        startRoadDirY = laneInfo.dirY;
      }
    }

    for (let t = 0; t < T; t++) {
      const cosT = Math.cos(s.theta);
      const sinT = Math.sin(s.theta);
      const lookL = hasHierarchy
        ? clamp(2.8 + 0.52 * Math.max(0, s.v), 2.8, 8.5)
        : clamp(2.8 + 0.52 * Math.max(0, s.v), 2.8, 6.8);
      const g = flowField.sampleGradient(s.x + cosT * lookL, s.y + sinT * lookL, effUseUndir, s.level);
      let desiredTheta = Math.atan2(g.y, g.x);
      let deltaRef;
      let srCmd;
      let eLat = 0;
      let laneReady = false;

      if (hasLaneFn) {
        costmap.sampleLaneInfo(s.x, s.y, s.theta, laneInfo, cosT, sinT, s.level);
        laneReady = laneInfo.onRoad;
      }
      const isOneWay = laneReady && Boolean(laneInfo.isOneWay);
      const sameStartRoad =
        startOnRoad &&
        laneReady &&
        laneInfo.dirX * startRoadDirX + laneInfo.dirY * startRoadDirY > 0.72;

      const isHeavyTurn = Boolean(s.hasTrailer || (s.length ?? vp.length ?? 4.4) >= 7.0);
      let inGuideBox = Boolean(
        turnGuide &&
          !pullOut &&
          !useUndir &&
          (turnGuide.junction
            ? isPointInJunctionBox(turnGuide.junction, s.x, s.y, 0.5)
            : Math.hypot(s.x - turnGuide.junctionX, s.y - turnGuide.junctionY) <= turnGuide.boxRadius + 0.8)
      );
      if (!inGuideBox && turnGuide && turnGuide.narrowHeavyRight && isHeavyTurn && !pullOut && !useUndir && turnGuide.outLeg && turnGuide.junction) {
        const outProjTail =
          (s.x - turnGuide.junctionX) * turnGuide.outLeg.dirX +
          (s.y - turnGuide.junctionY) * turnGuide.outLeg.dirY;
        if (outProjTail >= -2.0 && outProjTail <= turnGuide.outLeg.mouthDist + 8.0) {
          inGuideBox = true;
        }
      }
      if (inGuideBox) {
        if (isHeavyTurn) {
          queryTurnGuide(
            turnGuide,
            s.x + cosT * s.wheelbase * 0.48,
            s.y + sinT * s.wheelbase * 0.48,
            guideOut
          );
        } else {
          queryTurnGuide(turnGuide, s.x, s.y, guideOut);
        }
        if (guideOut.dist >= (turnGuide.narrowHeavyRight ? 5.2 : 3.8)) {
          inGuideBox = false;
        }
      }

      let seedTargetOff = null;
      const lpdCheck = laneReady ? Math.max(1, laneInfo.laneCount || laneInfo.lanesPerDir || 1) : 1;
      const gRight = laneReady ? g.x * -laneInfo.dirY + g.y * laneInfo.dirX : 0;
      const divergingRightOffRamp = Boolean(
        laneReady && !pullOut && lpdCheck >= 2 && (laneInfo.laneIndex || 0) >= lpdCheck - 1 && gRight > 0.16
      );
      const nearGoalLateral = Boolean(
        laneReady &&
        !pullOut &&
        lpdCheck >= 2 &&
        Math.hypot(s.x - flowField.goalX, s.y - flowField.goalY) < 30.0 &&
        Math.abs(gRight) > 0.16
      );
      if (inGuideBox) {
        const lookS = isHeavyTurn
          ? turnGuide.narrowHeavyRight
            ? guideOut.s + clamp(3.4 + 0.35 * Math.max(0, s.v), 3.4, 5.2)
            : guideOut.s + clamp(4.5 + 0.48 * Math.max(0, s.v) + (s.hasTrailer ? 1.4 : 0.6), 4.5, 7.5)
          : guideOut.s + clamp(3.2 + 0.42 * Math.max(0, s.v), 3.2, 6.2);
        sampleTurnGuideAtS(turnGuide, lookS, guidePt);
        const dx = guidePt.x - s.x;
        const dy = guidePt.y - s.y;
        const lookDist = Math.hypot(dx, dy);
        const alpha = angleDiff(Math.atan2(dy, dx), s.theta);
        deltaRef = clamp(
          Math.atan2(2 * s.wheelbase * Math.sin(alpha), Math.max(2.6, lookDist)),
          -maxSteer,
          maxSteer
        );
        srCmd = clamp((deltaRef - s.delta) / 0.30, -maxSteerRate, maxSteerRate);
      } else {
        let curveAhead = false;
        let curveTheta = null;
        if (laneReady) {
          const ax = s.x + laneInfo.dirX * 8.0;
          const ay = s.y + laneInfo.dirY * 8.0;
          costmap.sampleLaneInfo(ax, ay, s.theta, this._laneInfo2, cosT, sinT, s.level);
          const dirDot = this._laneInfo2.onRoad
            ? this._laneInfo2.dirX * laneInfo.dirX + this._laneInfo2.dirY * laneInfo.dirY
            : 0;
          if (!this._laneInfo2.onRoad || dirDot < 0.96 || costmap.sampleWallDist(ax, ay, s.level) < 1.35) {
            curveAhead = true;
            if (this._laneInfo2.onRoad && dirDot > 0.55) {
              curveTheta = Math.atan2(this._laneInfo2.dirY, this._laneInfo2.dirX);
            }
          }
        }
        if (
          laneReady &&
          laneInfo.absProj > 0.45 &&
          !pullOut &&
          !useUndir &&
          !divergingRightOffRamp &&
          !nearGoalLateral &&
          !curveAhead &&
          g.x * laneInfo.dirX + g.y * laneInfo.dirY > -0.25
        ) {
          const ds = laneInfo.desiredSign;
          const hw = laneInfo.halfWidth;
          const lpd = Math.max(1, laneInfo.laneCount || laneInfo.lanesPerDir || 1);
          let targetOff;
          if (sameStartRoad && explicitTargetOff !== null) {
            targetOff = explicitTargetOff;
          } else if (sameStartRoad && laneDirective && laneDirective.targetLaneOff !== null && latMode === 'keep') {
            targetOff = laneDirective.targetLaneOff;
          } else if (lpd >= 2) {
            const curIdx = clamp(laneInfo.laneIndex || 0, 0, lpd - 1);
            if (latMode === 'inner' || latMode === 'wideLeft') {
              targetOff = getLaneCenterOffset(Math.max(0, curIdx - 1), ds, hw, lpd, isOneWay);
            } else if (latMode === 'outer') {
              targetOff = getLaneCenterOffset(Math.min(lpd - 1, curIdx + 1), ds, hw, lpd, isOneWay);
            } else if (ruleCtx && ruleCtx.holdCurrentLane && sameStartRoad) {
              targetOff = ruleCtx.lockedLaneOff;
            } else {
              targetOff = getLaneCenterOffset(curIdx, ds, hw, lpd, isOneWay);
            }
          } else if (isOneWay) {
            targetOff = 0;
          } else {
            const centerOff = ds * hw * 0.5;
            if (latMode === 'inner') targetOff = centerOff - ds * latOffset;
            else if (latMode === 'outer') targetOff = centerOff + ds * latOffset;
            else if (latMode === 'wideLeft') targetOff = -ds * hw * 0.5;
            else targetOff = centerOff;
          }
          if (!isOneWay && (latMode === 'yieldRight' || (latMode === 'keep' && ruleCtx && ruleCtx.yieldForOncomingIntruder))) {
            const absRight = Math.min(hw - 1.75, Math.abs(targetOff) + 0.45);
            targetOff = ds * Math.max(Math.abs(targetOff), absRight);
          }
          seedTargetOff = targetOff;

          // Critically-damped straight-road lane tracking (crisper lateral pull during authorized multi-lane change)
          eLat = (laneInfo.signedOff - targetOff) * ds;
          const laneTheta = Math.atan2(laneInfo.dirY, laneInfo.dirX);
          const ePsi = angleDiff(laneTheta, s.theta);
          const activeLaneChange =
            lpd >= 2 && (explicitTargetOff !== null || latMode === 'inner' || latMode === 'outer' || (laneDirective && laneDirective.state === 'COMMITTED')) && Math.abs(eLat) > 0.35;
          const isCutInCommit = Boolean(
            laneDirective &&
              laneDirective.state === 'COMMITTED' &&
              (laneDirective.reason === 'junction_cut_in' ||
                (laneDirective.reason === 'junction_turn' &&
                  turnGuide &&
                  turnGuide.allowedLaneIndices &&
                  !turnGuide.allowedLaneIndices.includes(laneDirective.currentLaneIdx)))
          );
          const nearStop = Boolean(((activeStopLines && activeStopLines.length > 0) || (ruleCtx && ruleCtx.hasYieldStop)) && s.v < 5.5);
          const cteScale = isCutInCommit ? 1.0 : (nearStop ? clamp((s.v - 0.6) / 3.5, 0.12, 1.0) : 1.0);
          const isUrgentLC = Boolean(
            isCutInCommit ||
              (laneDirective &&
                (laneDirective.reason === 'blockage' ||
                  laneDirective.reason === 'junction_cut_in' ||
                  laneDirective.reason === 'junction_turn'))
          );
          const isSmoothLC = activeLaneChange && !isUrgentLC && s.v >= 2.0;
          const isHeavyOrInnerCutIn =
            isCutInCommit &&
            ((vp.length ?? VEHICLE_PARAMS.length) > 6.5 ||
              (!isOneWay && laneDirective && laneDirective.targetLaneIdx === 0));
          const kPsi = nearStop
            ? 1.65
            : isHeavyOrInnerCutIn
              ? 1.55
              : isSmoothLC
                ? 1.48
                : activeLaneChange
                  ? 1.32
                  : 1.22;
          const kCte = isHeavyOrInnerCutIn
            ? -1.05
            : isCutInCommit
              ? -1.45
              : isSmoothLC
                ? -0.48
                : activeLaneChange
                  ? -1.35
                  : lpd >= 2
                    ? -0.82
                    : -0.55;
          const vMinCte = isHeavyOrInnerCutIn
            ? 2.4
            : isCutInCommit
              ? 1.6
              : isSmoothLC
                ? 5.5
                : activeLaneChange
                  ? 2.8
                  : lpd >= 2
                    ? 3.8
                    : 4.5;
          let eCte = Math.atan2(kCte * cteScale * eLat, Math.max(vMinCte, Math.max(0, s.v)));
          if (isSmoothLC) eCte = clamp(eCte, -0.22, 0.22);
          else if (isHeavyOrInnerCutIn) eCte = clamp(eCte, -0.30, 0.30);
          else if (isUrgentLC) eCte = clamp(eCte, -0.42, 0.42);
          deltaRef = clamp(kPsi * ePsi + eCte, -maxSteer, maxSteer);
          const srTau = isSmoothLC ? 0.52 : activeLaneChange ? 0.24 : 0.34;
          srCmd = clamp((deltaRef - s.delta) / srTau, -maxSteerRate, maxSteerRate);
        } else {
          if (laneReady && !divergingRightOffRamp && !nearGoalLateral && laneInfo.absProj > 0.35) {
            const ds = laneInfo.desiredSign;
            const hw = laneInfo.halfWidth;
            const lpd = Math.max(1, laneInfo.laneCount || laneInfo.lanesPerDir || 1);
            let targetOff;
            if (sameStartRoad && explicitTargetOff !== null) {
              targetOff = explicitTargetOff;
            } else if (lpd >= 2) {
              const curIdx = clamp(laneInfo.laneIndex || 0, 0, lpd - 1);
              if (latMode === 'inner' || latMode === 'wideLeft') targetOff = getLaneCenterOffset(Math.max(0, curIdx - 1), ds, hw, lpd, isOneWay);
              else if (latMode === 'outer') targetOff = getLaneCenterOffset(Math.min(lpd - 1, curIdx + 1), ds, hw, lpd, isOneWay);
              else targetOff = getLaneCenterOffset(curIdx, ds, hw, lpd, isOneWay);
            } else if (isOneWay) {
              targetOff = 0;
            } else {
              const centerOff = ds * hw * 0.5;
              if (latMode === 'inner') targetOff = centerOff - ds * latOffset;
              else if (latMode === 'outer') targetOff = centerOff + ds * latOffset;
              else if (latMode === 'wideLeft') targetOff = -ds * hw * 0.5;
              else targetOff = centerOff;
            }
            seedTargetOff = targetOff;

            eLat = (laneInfo.signedOff - targetOff) * ds;
            const laneTheta = Math.atan2(laneInfo.dirY, laneInfo.dirX);
            if (curveAhead && curveTheta !== null) {
              const gDiff = angleDiff(desiredTheta, curveTheta);
              if (Math.abs(gDiff) < 0.85) {
                desiredTheta = curveTheta + gDiff * 0.25;
              }
            } else {
              const turnFade = curveAhead
                ? 0
                : latMode === 'wideLeft'
                  ? 1.0
                  : clamp((0.55 - Math.abs(angleDiff(desiredTheta, laneTheta))) / 0.25, 0, 1);
              if (turnFade > 0.01) {
                const alignFade = clamp((laneInfo.absProj - 0.35) / 0.4, 0, 1) * turnFade;
                const stanley = pullOut
                  ? Math.atan2(-1.45 * eLat, Math.max(2.0, Math.max(0, s.v)))
                  : Math.atan2(-0.72 * eLat, Math.max(4.0, Math.max(0, s.v)));
                const blendTheta = laneTheta + stanley;
                desiredTheta = desiredTheta + angleDiff(blendTheta, desiredTheta) * alignFade;
              }
            }
          }

          const headErr = angleDiff(desiredTheta, s.theta);
          const sharpTurn = pullOut || Math.abs(headErr) > 0.5;
          deltaRef = clamp(
            headErr * (sharpTurn ? 1.25 : 0.95),
            -maxSteer,
            maxSteer
          );
          srCmd = clamp(
            (deltaRef - s.delta) / (sharpTurn ? 0.24 : 0.38),
            -maxSteerRate,
            maxSteerRate
          );
        }
      }

      let stepTargetSpeed = targetSpeed;
      if (hasHierarchy) {
        const lim = costmap.getEffectiveSpeedLimit(s.x, s.y, s.level) || 8.2;
        const lx = s.x + cosT * 14.0;
        const ly = s.y + sinT * 14.0;
        const lLv = multiLevel ? costmap.resolveLevel(lx, ly, s.level) : s.level;
        const lookLim = costmap.getEffectiveSpeedLimit(lx, ly, lLv) || lim;
        stepTargetSpeed = clamp(Math.min(lim, lookLim * 1.08) * speedFactor, 3.8, maxSpeedCap);
      }
      let aCmd;
      if (brakeOverride !== null) {
        aCmd = brakeOverride;
      } else {
        const curv = Math.abs(Math.tan(deltaRef)) / s.wheelbase;
        const vCurv = Math.sqrt(maxLatAccel / Math.max(curv, 0.01));
        let vRef = Math.min(stepTargetSpeed * effSpeedScale, vCurv);
        if (ruleCtx && ruleCtx.courtesyYield && Number.isFinite(ruleCtx.courtesyTargetSpeed) && ruleCtx.courtesyTargetSpeed < vRef) {
          vRef = ruleCtx.courtesyTargetSpeed;
        }
        if (isHeavyTurn && turnGuide && turnGuide.turnType === 'right' && turnGuide.inLeg && turnGuide.junction) {
          const dEntryR =
            (s.x - turnGuide.junctionX) * turnGuide.inLeg.dirX +
            (s.y - turnGuide.junctionY) * turnGuide.inLeg.dirY -
            turnGuide.inLeg.mouthDist;
          if (inGuideBox || dEntryR < 18.0) {
            const capLow = turnGuide.narrowHeavyRight ? 3.0 : 3.8;
            const tRamp = inGuideBox ? 0 : clamp(dEntryR / 18.0, 0, 1);
            const vTurnCap = capLow + (stepTargetSpeed - capLow) * tRamp * tRamp;
            if (vTurnCap < vRef) vRef = vTurnCap;
          }
        }

        if (ruleW >= 0.55 && activeStopLines && activeStopLines.length > 0) {
          for (let i = 0; i < activeStopLines.length; i++) {
            const sl = activeStopLines[i];
            const dx = s.x - sl.x;
            const dy = s.y - sl.y;
            const lat = Math.abs(-dx * sl.ny + dy * sl.nx);
            if (lat > sl.halfWidth + 1.4) continue;
            const sLine = dx * sl.nx + dy * sl.ny;
            if (sLine < 0.5) {
              const sb = sl.stopBuffer !== undefined ? sl.stopBuffer : stopBuf;
              const distToStop = -(sb + 0.15) - sLine;
              if (distToStop <= 0.15) {
                vRef = 0;
              } else {
                const vStop = Math.sqrt(2.0 * 1.65 * distToStop);
                if (vStop < vRef) vRef = vStop;
              }
            }
          }
        }

        if (ruleW >= 0.45 && ruleCtx && ruleCtx.hasYieldStop && t * dt <= ruleCtx.yieldClearTime) {
          const distToYield = ruleCtx.yieldStopDist - sTraveled;
          if (distToYield <= 0.25) {
            vRef = 0;
          } else {
            const vYield = Math.sqrt(2.0 * 2.1 * distToYield);
            if (vYield < vRef) vRef = vYield;
          }
        }

        if (preparedObs && preparedObs.length > 0) {
          const lpd = Math.max(1, laneInfo.laneCount || laneInfo.lanesPerDir || 1);
          const headingToDiffLane = laneReady && lpd >= 2 && seedTargetOff !== null && Math.abs(eLat) > 1.2;
          const tNow = t * dt;
          for (let i = 0; i < preparedObs.length; i++) {
            const o = preparedObs[i];
            if (o.isStalled || o.isPhantom) continue;
            const ox = o.x + o.vx * tNow;
            const oy = o.y + o.vy * tNow;
            const dx = ox - s.x;
            const dy = oy - s.y;
            const along = dx * cosT + dy * sinT;
            const lat = -dx * sinT + dy * cosT;
            if (o.isPedestrian) {
              if (along > 0.3 && along < 18.0 && Math.abs(lat) < 2.2) {
                const vPedSafe = Math.max(0, (along - (egoFront + 1.4)) / 1.15);
                if (vPedSafe < vRef) vRef = vPedSafe;
              }
            } else if (o.isSameDir) {
              if (along > 0.5 && along < 24.0 && Math.abs(lat) < Math.max(2.02, (vp.width ?? 1.9) * 0.5 + (o.width ?? 1.9) * 0.5 + 0.08)) {
                if (headingToDiffLane && along > 5.0) continue;
                const leadRear = o.rearExtent ?? 2.2;
                const vLeadSafe = Math.max(0, o.v + (along - egoFront - leadRear - 2.6) / 1.25);
                if (vLeadSafe < vRef) vRef = vLeadSafe;
              }
            } else if (o.isOncomingIntruder) {
              if (along > 0.5 && along < 28.0 && Math.abs(lat) < 2.8) {
                const vIntrudeSafe = Math.max(0, (along - (egoFront + 7.3)) / 1.4);
                if (vIntrudeSafe < vRef) vRef = vIntrudeSafe;
              }
            } else if (o.isCrossing && o.priorityMul >= 1.0) {
              if (along > 0.5 && along < 16.0 && Math.abs(lat) < 2.6) {
                const vCrossSafe = Math.max(0, (along - (egoFront + 2.3)) / 1.2);
                if (vCrossSafe < vRef) vRef = vCrossSafe;
              }
            }
          }
        }

        const kAcc = vRef < s.v ? 2.8 : 1.45;
        aCmd = clamp((vRef - s.v) * kAcc, vp.maxBrake ?? VEHICLE_PARAMS.maxBrake, maxAccelCap);
        if (vRef <= 0.05 && s.v > 0.08) {
          aCmd = Math.min(aCmd, -3.5);
        }
        if (pullOut && Math.abs(deltaRef - s.delta) > 0.18 && s.v < 3.5) {
          aCmd = Math.min(aCmd, 0.5);
        }
        if (s.v < 0.6 && Math.abs(deltaRef - s.delta) > 0.28) {
          aCmd = Math.min(aCmd, 0.0);
          srCmd = clamp((deltaRef - s.delta) / 0.16, -maxSteerRate, maxSteerRate);
        }
      }

      this.candAccel[base + t] = aCmd;
      this.candSteer[base + t] = srCmd;
      stepKinematics(s, aCmd, srCmd, dt, vp, false, stepTargetSpeed + 1.5, false, true);
      if (multiLevel) s.level = costmap.resolveLevel(s.x, s.y, s.level);
      sTraveled += Math.max(0, s.v) * dt;
    }
  }

  seedConstantCandidate(k, egoDelta, accel, targetDelta, waitForSteer = false) {
    const base = k * this.T;
    const vp = this._egoParams || VEHICLE_PARAMS;
    const maxSteer = vp.maxSteer ?? VEHICLE_PARAMS.maxSteer;
    const maxSteerRate = vp.maxSteerRate ?? VEHICLE_PARAMS.maxSteerRate;
    let curDelta = egoDelta;
    for (let t = 0; t < this.T; t++) {
      this.candAccel[base + t] =
        waitForSteer && accel !== 0 && Math.abs(targetDelta - curDelta) > 0.35 ? 0.0 : accel;
      const sr = clamp((targetDelta - curDelta) / 0.36, -maxSteerRate, maxSteerRate);
      this.candSteer[base + t] = sr;
      curDelta = clamp(curDelta + sr * this.dt, -maxSteer, maxSteer);
    }
  }

  seedStructuredCandidates(ego, flowField, costmap, preparedObs, activeStopLines, driverParams, allowReverse, localTarget, allowOncomingBorrow, turnGuide = null, ruleCtx = null, laneDirective = null) {
    const egoDelta = ego.delta;
    const vp = this._egoParams || getVehicleParams(ego);
    const maxSteer = vp.maxSteer ?? VEHICLE_PARAMS.maxSteer;
    const maxSteerRate = vp.maxSteerRate ?? VEHICLE_PARAMS.maxSteerRate;
    const allowLaneChange = laneDirective
      ? laneDirective.state === 'COMMITTED' || laneDirective.state === 'PREPARE' || laneDirective.allowLaneDeviation
      : !ruleCtx || ruleCtx.allowSameDirLaneChange || !ruleCtx.holdCurrentLane;
    const dirTargetOff = laneDirective && laneDirective.targetLaneOff !== null ? laneDirective.targetLaneOff : null;
    const egoLane = this._laneInfo;
    const hasLaneFn = Boolean(costmap && costmap.sampleLaneInfo);
    const egoLevel = ego.level || 0;
    if (hasLaneFn) costmap.sampleLaneInfo(ego.x, ego.y, ego.theta, egoLane, undefined, undefined, egoLevel);
    else egoLane.onRoad = false;
    const isOneWay = egoLane.onRoad && Boolean(egoLane.isOneWay);
    const isMulti = egoLane.onRoad && Math.max(1, egoLane.laneCount || egoLane.lanesPerDir || 1) >= 2;
    const lpd = isMulti ? Math.max(1, egoLane.laneCount || egoLane.lanesPerDir || 1) : 1;
    const curIdx = isMulti ? clamp(egoLane.laneIndex || 0, 0, lpd - 1) : 0;
    const leftAdjOff = isMulti ? getLaneCenterOffset(Math.max(0, curIdx - 1), egoLane.desiredSign, egoLane.halfWidth, lpd, isOneWay) : null;
    const rightAdjOff = isMulti ? getLaneCenterOffset(Math.min(lpd - 1, curIdx + 1), egoLane.desiredSign, egoLane.halfWidth, lpd, isOneWay) : null;

    const isHeavyNarrowRight = Boolean(
      (vp.trailer || (vp.length ?? 4.4) >= 7.0) &&
        turnGuide &&
        turnGuide.narrowHeavyRight &&
        !allowReverse &&
        !localTarget &&
        !allowOncomingBorrow
    );
    const outThetaNR =
      isHeavyNarrowRight && turnGuide.outLeg
        ? Math.atan2(turnGuide.outLeg.dirY, turnGuide.outLeg.dirX)
        : ego.theta;
    const egoIntoBoxNR =
      isHeavyNarrowRight && turnGuide.inLeg
        ? turnGuide.inLeg.mouthDist -
          ((ego.x - turnGuide.junctionX) * turnGuide.inLeg.dirX +
            (ego.y - turnGuide.junctionY) * turnGuide.inLeg.dirY)
        : 0;
    const seedNarrowRightA = (k) => {
      const base = k * this.T;
      const needPush = Math.max(0, 1.8 - egoIntoBoxNR);
      const pushSteps = egoIntoBoxNR >= 1.5 ? 0 : Math.min(4, Math.ceil(needPush / 0.42));
      let curDelta = egoDelta;
      let curTheta = ego.theta;
      let vEst = Math.max(0, ego.v);
      const wb = vp.wheelbase ?? VEHICLE_PARAMS.wheelbase;
      for (let t = 0; t < this.T; t++) {
        const remTurn = angleDiff(outThetaNR, curTheta);
        const targetDelta =
          t < pushSteps
            ? 0.0
            : remTurn > 0.14
              ? maxSteer * 0.95
              : clamp(remTurn * 1.4, -maxSteer * 0.5, maxSteer * 0.5);
        const a = clamp((2.4 - vEst) * 2.0, vp.maxBrake ?? -4.6, vp.maxAccel ?? 1.4);
        this.candAccel[base + t] = a;
        const sr = clamp((targetDelta - curDelta) / 0.24, -maxSteerRate, maxSteerRate);
        this.candSteer[base + t] = sr;
        curDelta = clamp(curDelta + sr * this.dt, -maxSteer, maxSteer);
        vEst = Math.max(0, vEst + a * this.dt);
        curTheta = curTheta + (vEst / wb) * Math.tan(curDelta) * this.dt;
      }
    };
    const seedNarrowRightB = (k) => {
      const base = k * this.T;
      let curDelta = egoDelta;
      let curTheta = ego.theta;
      let vEst = Math.max(0, ego.v);
      const wb = vp.wheelbase ?? VEHICLE_PARAMS.wheelbase;
      for (let t = 0; t < this.T; t++) {
        const remTurn = angleDiff(outThetaNR, curTheta);
        const targetDelta =
          remTurn > 0.12
            ? maxSteer * 0.98
            : clamp(remTurn * 1.5, -maxSteer * 0.5, maxSteer * 0.5);
        const a = clamp((2.3 - vEst) * 2.0, vp.maxBrake ?? -4.6, vp.maxAccel ?? 1.4);
        this.candAccel[base + t] = a;
        const sr = clamp((targetDelta - curDelta) / 0.22, -maxSteerRate, maxSteerRate);
        this.candSteer[base + t] = sr;
        curDelta = clamp(curDelta + sr * this.dt, -maxSteer, maxSteer);
        vEst = Math.max(0, vEst + a * this.dt);
        curTheta = curTheta + (vEst / wb) * Math.tan(curDelta) * this.dt;
      }
    };
    const nearNarrowRightEntry =
      isHeavyNarrowRight &&
      (!allowLaneChange ||
        (turnGuide.inLeg &&
          (ego.x - turnGuide.junctionX) * turnGuide.inLeg.dirX +
            (ego.y - turnGuide.junctionY) * turnGuide.inLeg.dirY -
            turnGuide.inLeg.mouthDist <
            14.0));

    // 0-7: Informed closed-loop Ackermann rollouts following FlowField + Lane + TurnGuide + Traffic Lights + Rules + IDM
    this.rolloutGuidedSeed(0, ego, flowField, costmap, preparedObs, activeStopLines, driverParams, { latMode: 'keep', targetOff: dirTargetOff, speedScale: 1.0, turnGuide, ruleCtx, laneDirective });
    this.rolloutGuidedSeed(1, ego, flowField, costmap, preparedObs, activeStopLines, driverParams, { latMode: 'keep', targetOff: dirTargetOff, speedScale: 0.72, turnGuide, ruleCtx, laneDirective });
    this.rolloutGuidedSeed(2, ego, flowField, costmap, preparedObs, activeStopLines, driverParams, { latMode: 'keep', targetOff: dirTargetOff, brakeOverride: -2.4, turnGuide, ruleCtx, laneDirective });
    this.rolloutGuidedSeed(3, ego, flowField, costmap, preparedObs, activeStopLines, driverParams, { latMode: 'keep', targetOff: dirTargetOff, brakeOverride: -5.6, turnGuide, ruleCtx, laneDirective });
    if (nearNarrowRightEntry) {
      seedNarrowRightA(4);
      seedNarrowRightB(5);
    } else if (allowLaneChange && isMulti) {
      this.rolloutGuidedSeed(4, ego, flowField, costmap, preparedObs, activeStopLines, driverParams, { latMode: 'keep', targetOff: laneDirective && laneDirective.state === 'COMMITTED' ? dirTargetOff : leftAdjOff, speedScale: 0.95, turnGuide, ruleCtx, laneDirective });
      this.rolloutGuidedSeed(5, ego, flowField, costmap, preparedObs, activeStopLines, driverParams, { latMode: 'keep', targetOff: rightAdjOff, speedScale: 0.95, turnGuide, ruleCtx, laneDirective });
    } else if (
      !allowReverse &&
      !localTarget &&
      ego.v < 1.5 &&
      ruleCtx &&
      (ruleCtx.egoInOpen || ruleCtx.alreadyInOncoming) &&
      !ruleCtx.hasYieldStop &&
      (!activeStopLines || activeStopLines.length === 0)
    ) {
      this.seedConstantCandidate(4, egoDelta, 1.8, maxSteer, ego.v < 1.2);
      this.seedConstantCandidate(5, egoDelta, 1.8, -maxSteer, ego.v < 1.2);
    } else {
      this.rolloutGuidedSeed(4, ego, flowField, costmap, preparedObs, activeStopLines, driverParams, { latMode: 'keep', targetOff: dirTargetOff, speedScale: 0.35, maxAccelCap: 1.4, turnGuide, ruleCtx, laneDirective });
      this.rolloutGuidedSeed(5, ego, flowField, costmap, preparedObs, activeStopLines, driverParams, { latMode: 'yieldRight', brakeOverride: -3.4, turnGuide, ruleCtx, laneDirective });
    }
    if (allowOncomingBorrow) {
      this.rolloutGuidedSeed(6, ego, flowField, costmap, preparedObs, activeStopLines, driverParams, { latMode: 'wideLeft', latOffset: 5.5, speedScale: 0.80, maxAccelCap: 2.2, useUndir: true, pullOut: true, turnGuide, ruleCtx, laneDirective });
    } else if (isHeavyNarrowRight && !nearNarrowRightEntry) {
      seedNarrowRightA(6);
    } else if (isMulti && laneDirective && laneDirective.blockageAhead && laneDirective.state === 'COMMITTED') {
      this.rolloutGuidedSeed(6, ego, flowField, costmap, preparedObs, activeStopLines, driverParams, { latMode: 'keep', targetOff: dirTargetOff, speedScale: 0.65, maxAccelCap: 1.9, turnGuide, ruleCtx, laneDirective });
    } else {
      this.rolloutGuidedSeed(6, ego, flowField, costmap, preparedObs, activeStopLines, driverParams, { latMode: 'keep', targetOff: dirTargetOff, speedScale: 0.50, turnGuide, ruleCtx, laneDirective });
    }
    this.rolloutGuidedSeed(7, ego, flowField, costmap, preparedObs, activeStopLines, driverParams, { latMode: 'keep', targetOff: dirTargetOff, speedScale: 1.06, maxAccelCap: 3.2, turnGuide, ruleCtx, laneDirective });

    // 8: Guided Hybrid A* recovery arc (if active), S-curve pull-out (only if borrow allowed), else gentle in-lane brake
    if (localTarget) {
      const segDir = allowReverse ? -1 : 1;
      const L = ego.wheelbase || vp.wheelbase || VEHICLE_PARAMS.wheelbase;
      const dx = localTarget.x - ego.x;
      const dy = localTarget.y - ego.y;
      const dist = Math.hypot(dx, dy);
      const travelHeading = segDir > 0 ? ego.theta : ego.theta + Math.PI;
      const alpha = angleDiff(Math.atan2(dy, dx), travelHeading);
      const ppDelta = segDir * Math.atan2(2 * L * Math.sin(alpha), Math.max(2.4, dist));
      const headDelta =
        localTarget.theta !== undefined
          ? segDir * clamp(angleDiff(localTarget.theta, ego.theta) * 0.65, -0.55, 0.55)
          : 0;
      const guidedDelta = clamp(
        localTarget.theta !== undefined ? ppDelta * 0.72 + headDelta * 0.28 : ppDelta,
        -maxSteer,
        maxSteer
      );
      this.seedConstantCandidate(8, egoDelta, allowReverse ? -1.7 : 2.0, guidedDelta, Math.abs(ego.v) < 1.2);
    } else if (isHeavyNarrowRight && !nearNarrowRightEntry) {
      seedNarrowRightB(8);
    } else if (allowOncomingBorrow) {
      const base8 = 8 * this.T;
      let curDelta = egoDelta;
      for (let t = 0; t < this.T; t++) {
        const targetDelta = t < 8 ? -0.56 : 0.26;
        const a = t < 3 ? 0.6 : t < 8 ? 1.7 : 1.5;
        this.candAccel[base8 + t] = a;
        const sr = clamp((targetDelta - curDelta) / 0.24, -maxSteerRate, maxSteerRate);
        this.candSteer[base8 + t] = sr;
        curDelta = clamp(curDelta + sr * this.dt, -maxSteer, maxSteer);
      }
    } else if (
      !allowReverse &&
      ego.v < 2.0 &&
      ruleCtx &&
      !ruleCtx.alreadyInOncoming &&
      costmap.sampleWallDist(ego.x, ego.y, egoLevel) < 2.2 &&
      !ruleCtx.hasYieldStop &&
      (!activeStopLines || activeStopLines.length === 0)
    ) {
      this.seedConstantCandidate(8, egoDelta, 1.8, -maxSteer, ego.v < 1.2);
    } else {
      this.rolloutGuidedSeed(8, ego, flowField, costmap, preparedObs, activeStopLines, driverParams, { latMode: 'keep', brakeOverride: -1.4, turnGuide, ruleCtx });
    }

    // 9: Warm-start smooth hold (or Reverse-Left if reverse cusp active)
    if (allowReverse) {
      const revWait = Math.abs(ego.v) < 1.2;
      this.seedConstantCandidate(9, egoDelta, -1.6, -maxSteer, revWait);
      this.seedConstantCandidate(10, egoDelta, -1.6, 0.0, revWait);
      this.seedConstantCandidate(11, egoDelta, -1.6, maxSteer, revWait);
    } else {
      const base9 = 9 * this.T;
      for (let t = 0; t < this.T; t++) {
        this.candAccel[base9 + t] = this.uAccel[t];
        this.candSteer[base9 + t] = this.uSteer[t];
      }
      if (allowOncomingBorrow) {
        this.seedConstantCandidate(10, egoDelta, -3.2, -0.45);
      } else if (
        !localTarget &&
        ego.v < 2.0 &&
        ruleCtx &&
        (ruleCtx.egoInOpen || ruleCtx.alreadyInOncoming || costmap.sampleWallDist(ego.x, ego.y, egoLevel) < 2.5) &&
        !ruleCtx.hasYieldStop &&
        (!activeStopLines || activeStopLines.length === 0)
      ) {
        this.seedConstantCandidate(10, egoDelta, 1.8, maxSteer, ego.v < 1.2);
      } else if (
        !allowReverse &&
        !localTarget &&
        !allowOncomingBorrow &&
        ego.v < 1.5 &&
        (!ruleCtx || !ruleCtx.hasYieldStop) &&
        (!activeStopLines || activeStopLines.length === 0)
      ) {
        this.rolloutGuidedSeed(10, ego, flowField, costmap, preparedObs, activeStopLines, driverParams, {
          latMode: 'keep',
          speedScale: 0.55,
          maxAccelCap: 1.6,
          useUndir: false,
          pullOut: true,
          turnGuide,
          ruleCtx,
          laneDirective,
        });
      } else {
        this.rolloutGuidedSeed(10, ego, flowField, costmap, preparedObs, activeStopLines, driverParams, { latMode: 'keep', brakeOverride: -4.2, turnGuide, ruleCtx });
      }
      this.seedConstantCandidate(11, egoDelta, -7.0, 0.0);
    }
  }

  sampleColoredNoiseCandidates(sigmaA, sigmaS) {
    const { K, T, seedCount, arAlpha } = this;
    const vp = this._egoParams || VEHICLE_PARAMS;
    const maxBrake = vp.maxBrake ?? VEHICLE_PARAMS.maxBrake;
    const maxAccel = vp.maxAccel ?? VEHICLE_PARAMS.maxAccel;
    const maxSteerRate = vp.maxSteerRate ?? VEHICLE_PARAMS.maxSteerRate;
    const scale = Math.sqrt(1 - arAlpha * arAlpha);
    for (let k = seedCount; k < K; k++) {
      const base = k * T;
      let ea = 0;
      let es = 0;
      const spreadScale = k > K - 18 ? 2.2 : 1.0; // wider exploratory tail
      for (let t = 0; t < T; t++) {
        ea = arAlpha * ea + randn(this.rng) * scale;
        es = arAlpha * es + randn(this.rng) * scale;
        this.candAccel[base + t] = clamp(this.uAccel[t] + ea * sigmaA * spreadScale, maxBrake, maxAccel);
        this.candSteer[base + t] = clamp(this.uSteer[t] + es * sigmaS * spreadScale, -maxSteerRate, maxSteerRate);
      }
    }
  }

  evaluateSequence(ego, accelArr, steerArr, offset, flowField, costmap, preparedObs, driverParams, outX, outY, outOffset, startDist, allowReverse, localTarget, patienceRelief = 0, activeStopLines = null, allowOncomingBorrow = false, trafficLights = null, turnGuide = null, ruleCtx = null, laneDirective = null) {
    const s = this._state;
    const vp = this.syncRolloutState(s, ego);

    const T = this.T;
    const dt = this.dt;
    const comfortW = driverParams.comfortWeight;
    const ruleW = driverParams.ruleWeight;
    const safetyScale = driverParams.safetyScale;
    const svoM = getSvoMetrics(driverParams);
    const driverLat = driverParams.maxLatAccel || 3.5;
    const maxLatAccel = vp.maxLatAccel !== undefined ? Math.min(driverLat, vp.maxLatAccel) : driverLat;
    const targetSpeed = Math.min(driverParams.targetSpeed, vp.maxSpeed ?? driverParams.targetSpeed);
    const maxSpeedCap = Math.max(3.8, (vp.maxSpeed ?? VEHICLE_PARAMS.maxSpeed) - 0.5);
    const egoLength = s.length ?? VEHICLE_PARAMS.length;
    const longVehicle = Boolean(
      (vp.bodyCircleCount ?? s.bodyCircleCount ?? 2) > 2 ||
        egoLength > 5.2 ||
        (s.hasTrailer && vp.trailer)
    );
    const stopBuf = this._egoStopBuf;

    outX[outOffset] = s.x;
    outY[outOffset] = s.y;

    let cost = 0;
    let totalPhantom = 0;
    let totalDsf = 0;
    let totalSocial = 0;
    let totalStopLine = 0;
    let hadCollision = false;
    let borrowedLane = false;

    const effRuleW = allowOncomingBorrow
      ? ruleW * clamp(0.06 - 0.02 * patienceRelief, 0.03, 0.07)
      : ruleW;

    const useLocalTarget = Boolean(localTarget);
    const localStartDist = useLocalTarget ? Math.hypot(ego.x - localTarget.x, ego.y - localTarget.y) : 0;
    let minLocalDist = localStartDist;
    const useTurnGuide = Boolean(turnGuide && !allowOncomingBorrow && !useLocalTarget && !allowReverse);
    let needTurnAround = false;
    if (!useLocalTarget && !allowReverse && !useTurnGuide) {
      const egoGrad = flowField.sampleGradient(ego.x, ego.y, allowOncomingBorrow, ego.level || 0);
      needTurnAround = Math.cos(ego.theta) * egoGrad.x + Math.sin(ego.theta) * egoGrad.y < 0.15;
    }
    const atStopLine = Boolean(activeStopLines && activeStopLines.length > 0);
    const hasYieldStop = Boolean(ruleCtx && ruleCtx.hasYieldStop);
    const laneHoldW = laneDirective
      ? laneDirective.holdLaneWeight
      : ruleCtx && ruleCtx.yieldSpeedNotLane
        ? 1.0
        : 0.0;
    const allowLaneDev = laneDirective ? Boolean(laneDirective.allowLaneDeviation) : allowOncomingBorrow;
    const committedLaneTarget =
      laneDirective && laneDirective.state === 'COMMITTED' && laneDirective.targetLaneOff !== null
        ? laneDirective.targetLaneOff
        : null;
    const holdTargetOff =
      laneDirective && laneDirective.targetLaneOff !== null
        ? laneDirective.targetLaneOff
        : ruleCtx
          ? ruleCtx.lockedLaneOff
          : null;
    const laneInfo = this._laneInfo;
    const hasLaneFn = Boolean(costmap && costmap.sampleLaneInfo);
    const guideOut = this._guideOut;
    let startGuideS = -1;
    if (
      useTurnGuide &&
      Math.hypot(ego.x - turnGuide.junctionX, ego.y - turnGuide.junctionY) <= turnGuide.boxRadius + 4.0
    ) {
      queryTurnGuide(turnGuide, ego.x, ego.y, guideOut);
      startGuideS = guideOut.s;
    }
    let prevSr = this.lastSteerRate;
    let sTraveled = 0;
    const recoveringWrongSide = Boolean(ruleCtx && (ruleCtx.egoInOpen || ruleCtx.alreadyInOncoming));
    const multiLevel = (costmap.numLevels || 1) > 1;
    const hasHierarchy = Boolean(costmap.hasRoadHierarchy);
    const speedFactor = driverParams.targetSpeed / 8.2;
    s.level = ego.level || 0;
    const keepRightWeight = vp.keepRightWeight ?? 0;
    const laneChangeBusy = Boolean(
      laneDirective &&
        (laneDirective.state === 'COMMITTED' ||
          laneDirective.state === 'PREPARE' ||
          laneDirective.allowLaneDeviation ||
          laneDirective.blockageAhead)
    );
    const turnActive = Boolean(
      useTurnGuide ||
        (laneDirective && laneDirective.desiredTurnSignal !== 0) ||
        (ruleCtx && (ruleCtx.turnType === 'left' || ruleCtx.turnType === 'right' || ruleCtx.turnType === 'uturn'))
    );
    const keepRightActive =
      keepRightWeight > 0 &&
      this._heavyKeepRight &&
      !allowOncomingBorrow &&
      !allowReverse &&
      !useLocalTarget &&
      !laneChangeBusy &&
      !turnActive;
    const keepRightLaneW = keepRightActive ? keepRightWeight : 0;
    const ctx = this._evalCtx && this._evalCtx.ego === ego ? this._evalCtx : null;
    const startWd = ctx ? ctx.startWd : costmap.sampleWallDist(ego.x, ego.y, s.level);
    const hardWallThresh = useLocalTarget && startWd < 1.15 ? 0.68 : 0.85;
    const escapingCurb =
      !allowOncomingBorrow &&
      !allowReverse &&
      !useLocalTarget &&
      ego.v < 2.5 &&
      startWd < 2.2 &&
      !atStopLine &&
      !hasYieldStop;
    let startOnRoad = false;
    let startRoadDirX = 0;
    let startRoadDirY = 0;
    let startLaneCount = 0;
    let prevOnRoad = false;
    let prevLaneIdx = -1;
    if (ctx) {
      startOnRoad = ctx.startOnRoad;
      startRoadDirX = ctx.startRoadDirX;
      startRoadDirY = ctx.startRoadDirY;
      startLaneCount = ctx.startLaneCount;
      prevOnRoad = ctx.startOnRoad;
      prevLaneIdx = ctx.startLaneIdx;
    } else if (hasLaneFn) {
      costmap.sampleLaneInfo(ego.x, ego.y, ego.theta, laneInfo, undefined, undefined, s.level);
      if (laneInfo.onRoad) {
        startOnRoad = true;
        startRoadDirX = laneInfo.dirX;
        startRoadDirY = laneInfo.dirY;
        startLaneCount = laneInfo.laneCount || 1;
        prevOnRoad = true;
        prevLaneIdx = clamp(laneInfo.laneIndex || 0, 0, Math.max(1, laneInfo.laneCount || 1) - 1);
      }
    }
    const startDistToEntry = ctx
      ? ctx.startDistToEntry
      : useTurnGuide && turnGuide.inLeg && turnGuide.junction
        ? (ego.x - turnGuide.junctionX) * turnGuide.inLeg.dirX +
          (ego.y - turnGuide.junctionY) * turnGuide.inLeg.dirY -
          turnGuide.inLeg.mouthDist
        : Infinity;
    let prevInBox = ctx
      ? ctx.startInBox
      : Boolean(
          useTurnGuide && turnGuide.junction && isPointInJunctionBox(turnGuide.junction, s.x, s.y, 0.3)
        );
    let wrongEntryPenalized = false;
    const solidCostArr = !allowReverse && !useLocalTarget ? costmap.solidBarrierCost : null;
    const solidMaskArr = solidCostArr ? costmap.solidBarrierMask : null;
    const cmGridW = costmap.gridW || 0;
    const cmGridH = costmap.gridH || 0;
    const cmInvCs = costmap.cellSize > 0 ? 1.0 / costmap.cellSize : 0;
    const cmLayerSize = costmap.layerSize || cmGridW * cmGridH;
    const cmNumLevels = costmap.numLevels || 1;
    const wrongLaneTrappedInSolid =
      startDistToEntry <= 12.5 && (!laneDirective || laneDirective.state === 'KEEP');
    const checkWrongTurnLane = Boolean(
      useTurnGuide &&
      !wrongLaneTrappedInSolid &&
      turnGuide.allowedLaneIndices &&
      turnGuide.allowedLaneIndices.length > 0 &&
      turnGuide.inLeg &&
      turnGuide.junction &&
      !allowOncomingBorrow &&
      !allowReverse &&
      !useLocalTarget &&
      ruleW >= 0.45
    );
    const jBoxR2 = useTurnGuide ? (turnGuide.boxRadius + 2.5) * (turnGuide.boxRadius + 2.5) : 0;
    const nearGoal = ctx ? ctx.nearGoal : Math.hypot(ego.x - flowField.goalX, ego.y - flowField.goalY) < 40.0;
    const gapSeekScale =
      laneDirective && laneDirective.gapSeekSpeedScale !== undefined && laneDirective.gapSeekSpeedScale < 1.0
        ? laneDirective.gapSeekSpeedScale
        : 1.0;
    const isHeavyEval = Boolean(s.hasTrailer || (s.length ?? vp.length ?? 4.4) >= 7.0);
    const narrowHeavyRightActive = Boolean(
      useTurnGuide && turnGuide.narrowHeavyRight && isHeavyEval && turnGuide.outLeg && turnGuide.junction
    );
    let hasCloseOncoming = false;
    if (narrowHeavyRightActive && preparedObs && preparedObs.length > 0) {
      for (let oi = 0; oi < preparedObs.length; oi++) {
        const o = preparedObs[oi];
        if (o.isPhantom || o.isStalled || o.isSameDir) continue;
        if (Math.hypot(o.x - ego.x, o.y - ego.y) < 18.0) {
          hasCloseOncoming = true;
          break;
        }
      }
    }
    const useUndirProgress = Boolean(
      (allowOncomingBorrow || (narrowHeavyRightActive && !hasCloseOncoming)) &&
        flowField.sampleUndirectedDist
    );
    const evalStartDist = useUndirProgress
      ? flowField.sampleUndirectedDist(ego.x, ego.y, ego.level || 0)
      : startDist;
    const fusedSoftLane = hasLaneFn && typeof costmap.sampleSoftCost === 'function' && costmap.solidBarrierCost !== undefined;
    let prevGx = -1;
    let prevGy = -1;

    for (let t = 0; t < T; t++) {
      const prevX = s.x;
      const prevY = s.y;
      const aCmd = accelArr[offset + t];
      const srCmd = steerArr[offset + t];
      const prevA = s.a;
      let stepTargetSpeed = targetSpeed;
      if (hasHierarchy) {
        const lim = costmap.getEffectiveSpeedLimit(s.x, s.y, s.level) || 8.2;
        stepTargetSpeed = clamp(lim * speedFactor, 3.8, maxSpeedCap);
      }
      if (gapSeekScale < 1.0) {
        stepTargetSpeed *= gapSeekScale;
      }
      stepKinematics(s, aCmd, srCmd, dt, vp, false, stepTargetSpeed + 1.5, allowReverse, true);
      if (multiLevel) s.level = costmap.resolveLevel(s.x, s.y, s.level);
      sTraveled += Math.max(0, s.v) * dt;
      const tFuture = (t + 1) * dt;

      outX[outOffset + t + 1] = s.x;
      outY[outOffset + t + 1] = s.y;
      if (useLocalTarget && !allowReverse) {
        const ldStep = Math.hypot(s.x - localTarget.x, s.y - localTarget.y);
        if (ldStep < minLocalDist) minLocalDist = ldStep;
      }

      const cosT = Math.cos(s.theta);
      const sinT = Math.sin(s.theta);
      let laneSampled = false;

      // 1. Static walls & soft lane costmap (relax soft lane-centering during active reverse recovery)
      let isActiveRightReturn = false;
      let isStuckRightReturn = false;
      const wd = costmap.sampleWallDist(s.x, s.y, s.level);
      if (wd <= hardWallThresh) {
        cost += 3500 + (hardWallThresh - wd) * 1800;
        hadCollision = true;
      } else {
        if (useLocalTarget && startWd < 1.15 && wd < 0.95) {
          const p = 0.95 - wd;
          cost += 260 * p * p;
        }
        if (recoveringWrongSide && !allowOncomingBorrow && !allowReverse && !useLocalTarget && hasLaneFn) {
          if (!laneSampled) {
            costmap.sampleLaneInfo(s.x, s.y, s.theta, laneInfo, cosT, sinT, s.level);
            laneSampled = true;
          }
          if (laneInfo.onRoad && !laneInfo.isOneWay) {
            const signedSide0 = laneInfo.signedOff * laneInfo.desiredSign;
            if (signedSide0 < -0.15) {
              const returnRightDot0 = cosT * -laneInfo.dirY + sinT * laneInfo.dirX;
              if (s.v > 0.12 && (returnRightDot0 > 0.05 || (returnRightDot0 > -0.10 && s.delta > 0.18) || (isHeavyEval && s.delta > 0.25 && returnRightDot0 > -0.15))) {
                isActiveRightReturn = true;
              } else if (ego.v < 1.5 && patienceRelief > 0.25 && returnRightDot0 > -0.05) {
                isStuckRightReturn = true;
              }
            }
          }
        }
        let isCurbRecovery = false;
        if (escapingCurb && !isActiveRightReturn && !isStuckRightReturn) {
          if (hasLaneFn && !laneSampled) {
            costmap.sampleLaneInfo(s.x, s.y, s.theta, laneInfo, cosT, sinT, s.level);
            laneSampled = true;
          }
          if (!hasLaneFn || !laneInfo.onRoad || laneInfo.isOneWay || laneInfo.signedOff * laneInfo.desiredSign >= -0.15) {
            isCurbRecovery = true;
          }
        }
        let allowNarrowRightBorrow = false;
        if (narrowHeavyRightActive && !hasCloseOncoming) {
          const outProj =
            (s.x - turnGuide.junctionX) * turnGuide.outLeg.dirX +
            (s.y - turnGuide.junctionY) * turnGuide.outLeg.dirY;
          if (
            isPointInJunctionBox(turnGuide.junction, s.x, s.y, 0.5) ||
            (outProj <= turnGuide.outLeg.mouthDist + 13.0 && outProj >= -2.0)
          ) {
            allowNarrowRightBorrow = true;
          }
        }
        const rawSc =
          fusedSoftLane && !laneSampled
            ? costmap.sampleSoftCost(s.x, s.y, s.theta, cosT, sinT, s.level, laneInfo)
            : costmap.sampleSoftCost(s.x, s.y, s.theta, cosT, sinT, s.level);
        if (fusedSoftLane && !laneSampled) laneSampled = true;
        const sc = isActiveRightReturn
          ? Math.min(rawSc, 16.0)
          : isStuckRightReturn
            ? Math.min(rawSc, 20.0)
            : allowNarrowRightBorrow
              ? Math.min(rawSc, 14.0)
              : isCurbRecovery
                ? Math.min(rawSc, 8.0)
                : rawSc;
        cost += effRuleW * sc * (allowReverse ? 0.12 : 0.78);
        if (allowOncomingBorrow && rawSc > 38.0 && wd > 1.8 && !isActiveRightReturn && !allowNarrowRightBorrow) {
          borrowedLane = true;
        }
      }

      if (longVehicle && wd > hardWallThresh) {
        let clearance = sampleBodyWallClearance(costmap, s.x, s.y, cosT, sinT, s.length * 0.5, s.width * 0.5, s.level, wd);
        const trSpec = s.hasTrailer ? vp.trailer : null;
        if (trSpec) {
          const trTheta = s.trailerTheta;
          const trCos = Math.cos(trTheta);
          const trSin = Math.sin(trTheta);
          const tx = s.x + cosT * vp.hitchOffset - vp.trailerCenterOffset * trCos;
          const ty = s.y + sinT * vp.hitchOffset - vp.trailerCenterOffset * trSin;
          clearance = Math.min(clearance,
            sampleBodyWallClearance(costmap, tx, ty, trCos, trSin, trSpec.length * 0.5, trSpec.width * 0.5, s.level));
          if (solidMaskArr && cmGridW > 0) {
            const tlv = s.level > 0 && cmNumLevels > 1 ? 1 : 0;
            let tgx = (tx * cmInvCs) | 0;
            let tgy = (ty * cmInvCs) | 0;
            if (tgx < 0) tgx = 0; else if (tgx >= cmGridW) tgx = cmGridW - 1;
            if (tgy < 0) tgy = 0; else if (tgy >= cmGridH) tgy = cmGridH - 1;
            if ((solidMaskArr[tlv * cmLayerSize + tgy * cmGridW + tgx] & SOLID_BIT_GORE) !== 0) {
              cost += ruleW * 75.0;
            }
          }
          const artSoftFrac = narrowHeavyRightActive ? 0.85 : 0.72;
          const excess = Math.abs(angleDiff(s.theta, trTheta)) - artSoftFrac * vp.maxArticulation;
          if (excess > 0) cost += 380 * excess * excess + 70 * excess;
        }
        if (clearance < 0.24) {
          cost += 2600 + (0.24 - clearance) * 2400;
          hadCollision = true;
        } else if (narrowHeavyRightActive && turnGuide.outLeg.halfRoad <= 6.2) {
          if (clearance < 0.45) {
            const mNR = 0.45 - clearance;
            cost += 120 * mNR * mNR;
          }
        } else if (clearance < 0.55) {
          const margin = 0.55 - clearance;
          cost += 420 * margin * margin;
        }
      }

      // 1-solid. Universal anti-tunneling solid-line & gore-zone barrier cost (midpoint + endpoint O(1) inline lookup)
      if (solidCostArr && cmGridW > 0) {
        const slv = s.level > 0 && cmNumLevels > 1 ? cmLayerSize : 0;
        let egx = (s.x * cmInvCs) | 0;
        let egy = (s.y * cmInvCs) | 0;
        if (egx < 0) egx = 0; else if (egx >= cmGridW) egx = cmGridW - 1;
        if (egy < 0) egy = 0; else if (egy >= cmGridH) egy = cmGridH - 1;
        const eIdx = slv + egy * cmGridW + egx;
        let sCost;
        let sMask;
        if (t > 0 && egx === prevGx && egy === prevGy) {
          sCost = solidCostArr[eIdx];
          sMask = sCost > 0 ? solidMaskArr[eIdx] : 0;
        } else {
          let mgx = (((prevX + s.x) * 0.5) * cmInvCs) | 0;
          let mgy = (((prevY + s.y) * 0.5) * cmInvCs) | 0;
          if (mgx < 0) mgx = 0; else if (mgx >= cmGridW) mgx = cmGridW - 1;
          if (mgy < 0) mgy = 0; else if (mgy >= cmGridH) mgy = cmGridH - 1;
          const mIdx = slv + mgy * cmGridW + mgx;
          const cMid = solidCostArr[mIdx];
          const cEnd = solidCostArr[eIdx];
          sCost = cMid > cEnd ? cMid : cEnd;
          sMask = sCost > 0 ? (solidMaskArr[mIdx] | solidMaskArr[eIdx]) : 0;
        }
        prevGx = egx;
        prevGy = egy;
        if (sCost > 0) {
          const pureYellow = (sMask & ~SOLID_BIT_YELLOW) === 0;
          const isWhiteOnly = (sMask & (SOLID_BIT_GORE | SOLID_BIT_YELLOW)) === 0;
          if (pureYellow && (allowOncomingBorrow || recoveringWrongSide || isActiveRightReturn || isStuckRightReturn)) {
            // Allow single-lane stalled-car bypass and smooth return to own lane
          } else if (isWhiteOnly && laneDirective && laneDirective.reason === 'junction_cut_in') {
            cost += ruleW * sCost * 0.08;
          } else if (isWhiteOnly && laneDirective && laneDirective.reason === 'junction_turn') {
            cost += ruleW * sCost * 0.20;
          } else if (isWhiteOnly && laneDirective && laneDirective.blockageAhead) {
            cost += ruleW * sCost * 0.18;
          } else if (isWhiteOnly) {
            cost += ruleW * sCost * 0.45;
          } else {
            cost += ruleW * sCost * 0.85;
          }
        }
      }

      // 1a. Strict non-borrow centerline barrier & "让速不让道" lane holding
      if (!allowOncomingBorrow && !allowReverse && !useLocalTarget && hasLaneFn) {
        if (!laneSampled) {
          costmap.sampleLaneInfo(s.x, s.y, s.theta, laneInfo, cosT, sinT, s.level);
          laneSampled = true;
        }
        if (laneInfo.onRoad) {
          const sameStartRoad =
            startOnRoad &&
            laneInfo.dirX * startRoadDirX + laneInfo.dirY * startRoadDirY > 0.72;
          if (!laneInfo.isOneWay && laneInfo.absProj > 0.35) {
            const signedSide = laneInfo.signedOff * laneInfo.desiredSign;
            if (signedSide < -0.15) {
              const stepNarrowBorrow =
                narrowHeavyRightActive &&
                !hasCloseOncoming &&
                (isPointInJunctionBox(turnGuide.junction, s.x, s.y, 0.5) ||
                  ((s.x - turnGuide.junctionX) * turnGuide.outLeg.dirX +
                    (s.y - turnGuide.junctionY) * turnGuide.outLeg.dirY <=
                    turnGuide.outLeg.mouthDist + 13.0 &&
                    (s.x - turnGuide.junctionX) * turnGuide.outLeg.dirX +
                      (s.y - turnGuide.junctionY) * turnGuide.outLeg.dirY >=
                      -2.0));
              if (isActiveRightReturn || stepNarrowBorrow) {
                // returning right smoothly or narrow heavy right-turn swing-out; cost capped in Section 1
              } else if (isStuckRightReturn) {
                cost += ruleW * (12.0 + 8.0 * Math.abs(signedSide));
              } else {
                cost += ruleW * (220.0 + 55.0 * Math.abs(signedSide));
                borrowedLane = true;
              }
            }
          }
          if (
            laneHoldW > 0.01 &&
            holdTargetOff !== null &&
            laneInfo.absProj > 0.40 &&
            sameStartRoad
          ) {
            let laneDrift = (laneInfo.signedOff - holdTargetOff) * laneInfo.desiredSign;
            if (ruleCtx && ruleCtx.yieldForOncomingIntruder && laneDrift > 0) {
              laneDrift = Math.max(0, laneDrift - 0.55);
            }
            cost += ruleW * laneHoldW * (38.0 * Math.min(12.0, laneDrift * laneDrift) + 95.0 * (1.0 - laneInfo.absProj));
          } else if (
            laneDirective &&
            laneDirective.state === 'KEEP' &&
            !allowLaneDev &&
            !useTurnGuide &&
            holdTargetOff !== null &&
            laneInfo.laneCount >= 2 &&
            laneInfo.laneCount === startLaneCount &&
            !nearGoal &&
            laneInfo.absProj > 0.45 &&
            sameStartRoad
          ) {
            const driftErr = (laneInfo.signedOff - holdTargetOff) * laneInfo.desiredSign;
            let atOuterExit = false;
            if ((laneInfo.laneIndex || 0) >= (laneInfo.laneCount || 1) - 1 && driftErr > 0) {
              const gStep = flowField.sampleGradient(s.x, s.y, false, s.level);
              atOuterExit = gStep.x * -laneInfo.dirY + gStep.y * laneInfo.dirX > 0.14;
            }
            if (!atOuterExit) {
              const driftW = laneInfo.isOneWay ? 14.0 : 9.0;
              cost += effRuleW * driftW * Math.min(10.0, driftErr * driftErr);
            }
          }
          if (
            committedLaneTarget !== null &&
            (!ruleCtx || !ruleCtx.egoInConflictBox) &&
            laneInfo.lanesPerDir >= 2 &&
            sameStartRoad
          ) {
            const pErr = laneInfo.signedOff - committedLaneTarget;
            const isUrgentCommit = Boolean(
              laneDirective &&
                (laneDirective.reason === 'junction_cut_in' ||
                  laneDirective.reason === 'blockage' ||
                  laneDirective.reason === 'junction_turn')
            );
            const commitGain = isUrgentCommit ? 8.5 : 2.8;
            cost += effRuleW * commitGain * Math.min(12.0, pErr * pErr);
            if (
              laneDirective &&
              laneDirective.state === 'COMMITTED' &&
              !isUrgentCommit &&
              s.v > 2.0 &&
              laneInfo.absProj > 0.5
            ) {
              const yawExcess = (1.0 - laneInfo.absProj) - 0.045;
              if (yawExcess > 0) {
                cost += effRuleW * 180.0 * yawExcess;
              }
            } else if (
              laneDirective &&
              laneDirective.state === 'COMMITTED' &&
              isUrgentCommit &&
              laneInfo.onRoad &&
              laneInfo.absProj < 0.80
            ) {
              const uYaw = 0.80 - laneInfo.absProj;
              cost += effRuleW * (140.0 * uYaw + 460.0 * uYaw * uYaw);
            }
          }
          // Heavy vehicle gentle keep-right preference (expressway / long highway cruise only)
          if (
            keepRightLaneW > 0 &&
            sameStartRoad &&
            laneInfo.absProj > 0.5 &&
            laneInfo.roadClass === ROAD_CLASS.EXPRESSWAY
          ) {
            const lc = laneInfo.laneCount || laneInfo.lanesPerDir || 1;
            if (lc >= 2) {
              const lIdx = clamp(laneInfo.laneIndex || 0, 0, lc - 1);
              if (lIdx < lc - 1) {
                const rightFrac = (lc - 1 - lIdx) / (lc - 1);
                cost += effRuleW * keepRightLaneW * rightFrac * 0.9;
              }
            }
          }
        }
      }

      // 1b. Soft intersection turning-path reward/cost (zero rails!)
      if (useTurnGuide) {
        const jdx = s.x - turnGuide.junctionX;
        const jdy = s.y - turnGuide.junctionY;
        const jDistSq = jdx * jdx + jdy * jdy;
        const nearJBox = jDistSq <= jBoxR2;
        const jr = turnGuide.boxRadius + 1.0;
        const insideGuide = nearJBox && (turnGuide.junction
          ? isPointInJunctionBox(turnGuide.junction, s.x, s.y, 0.4)
          : jDistSq <= jr * jr);
        if (insideGuide) {
          queryTurnGuide(turnGuide, s.x, s.y, guideOut);
          if (guideOut.s > 0.05 && guideOut.s < turnGuide.totalLen - 0.05) {
            const dErr = guideOut.dist;
            const align = cosT * guideOut.tx + sinT * guideOut.ty;
            const guideDistW = narrowHeavyRightActive
              ? 2.0
              : ruleCtx && ruleCtx.yieldSpeedNotLane
                ? 10.5
                : 4.2;
            const guideAlignW = ruleCtx && ruleCtx.yieldSpeedNotLane ? 22.0 : 16.0;
            cost += effRuleW * (guideDistW * Math.min(16.0, dErr * dErr) + guideAlignW * (1.0 - Math.max(-0.2, align)));
          }
        }

        // Wrong-turn-lane ramp penalty & illegal box-entry penalty
        if (checkWrongTurnLane) {
          const stepInBox = nearJBox && isPointInJunctionBox(turnGuide.junction, s.x, s.y, 0.3);
          const allowed = turnGuide.allowedLaneIndices;
          if (!stepInBox && hasLaneFn) {
            if (!laneSampled) {
              costmap.sampleLaneInfo(s.x, s.y, s.theta, laneInfo, cosT, sinT, s.level);
              laneSampled = true;
            }
            const sameStartRoad =
              startOnRoad &&
              laneInfo.onRoad &&
              laneInfo.dirX * startRoadDirX + laneInfo.dirY * startRoadDirY > 0.72;
            if (sameStartRoad && laneInfo.laneCount >= 2) {
              const stepDistToEntry =
                (s.x - turnGuide.junctionX) * turnGuide.inLeg.dirX +
                (s.y - turnGuide.junctionY) * turnGuide.inLeg.dirY -
                turnGuide.inLeg.mouthDist;
              if (stepDistToEntry >= -0.5 && stepDistToEntry < 45.0) {
                const curL = clamp(laneInfo.laneIndex || 0, 0, laneInfo.laneCount - 1);
                if (!allowed.includes(curL)) {
                  const lW =
                    laneInfo.laneWidth ||
                    (laneInfo.isOneWay
                      ? (2 * laneInfo.halfWidth) / laneInfo.laneCount
                      : laneInfo.halfWidth / laneInfo.laneCount);
                  let minOffErr = Infinity;
                  for (let ai = 0; ai < allowed.length; ai++) {
                    const aOff = getLaneCenterOffset(
                      allowed[ai],
                      laneInfo.desiredSign,
                      laneInfo.halfWidth,
                      laneInfo.laneCount,
                      Boolean(laneInfo.isOneWay)
                    );
                    const err = Math.abs(laneInfo.signedOff - aOff);
                    if (err < minOffErr) minOffErr = err;
                  }
                  const laneDistCont = Math.max(0.15, minOffErr / Math.max(2.5, lW));
                  const prox = 1.0 - clamp(stepDistToEntry / 45.0, 0, 1);
                  const rampGain = 70.0 * prox * (0.25 + 0.75 * prox);
                  cost += ruleW * rampGain * laneDistCont;
                }
              }
            }
          }
          // Guard: only penalize box entry if agent started > 5m upstream of mouth
          if (!prevInBox && stepInBox && !wrongEntryPenalized && startDistToEntry > 5.0 && prevOnRoad && prevLaneIdx >= 0) {
            if (!allowed.includes(prevLaneIdx)) {
              cost += 420.0 * ruleW;
              wrongEntryPenalized = true;
            }
          }
          prevInBox = stepInBox;
        }
      }

      // 1c. Non-rail traffic-light stop-line soft barrier (NEVER discounted by allowOncomingBorrow!)
      if (trafficLights && activeStopLines && activeStopLines.length > 0) {
        const stopCost = trafficLights.evaluateStopLinesAtStep(s.x, s.y, s.v, activeStopLines, ruleW, s.theta, allowLaneDev);
        if (stopCost > 0) {
          cost += stopCost;
          totalStopLine += stopCost;
        }
        // Fallback nose buffer for long vehicles when stop line metadata lacks explicit stopBuffer
        if (stopBuf > RULE_GEOMETRY.stopLineBuffer + 0.01) {
          for (let si = 0; si < activeStopLines.length; si++) {
            const sl = activeStopLines[si];
            if (sl.stopBuffer !== undefined) continue; // TrafficLightManager already owns per-line buffer penalty
            const sBuf = stopBuf;
            if (sBuf <= RULE_GEOMETRY.stopLineBuffer + 0.01) continue;
            const dxs = s.x - sl.x;
            const dys = s.y - sl.y;
            const latSL = Math.abs(-dxs * sl.ny + dys * sl.nx);
            if (latSL > sl.halfWidth + 1.4) continue;
            const sLine = dxs * sl.nx + dys * sl.ny;
            if (sLine > -(sBuf - 0.2)) {
              const base = sl.color === 'red' ? 620.0 : 240.0;
              const pen = ruleW * base * (1.0 + Math.max(0, sLine + (sBuf - 0.2)) * 0.5);
              cost += pen;
              totalStopLine += pen;
            } else if (sLine > -18.5) {
              const distToStop = Math.max(0, -(sBuf - 0.1) - sLine);
              const vAllow = Math.sqrt(2.0 * 2.0 * distToStop);
              if (s.v > vAllow + 0.25) {
                const ex = s.v - (vAllow + 0.25);
                const pen = ruleW * 8.0 * ex * ex;
                cost += pen;
                totalStopLine += pen;
              }
            }
          }
        }
      }

      // 1d. Soft traffic-rule yield barrier (oncoming wait, roundabout, left-turn, crossing, box-block)
      if (hasYieldStop && !allowReverse && !useLocalTarget && ruleW >= 0.35) {
        if (tFuture <= ruleCtx.yieldClearTime && sTraveled > ruleCtx.yieldStopDist + 0.5) {
          const overshoot = sTraveled - (ruleCtx.yieldStopDist + 0.5);
          cost += ruleW * ruleCtx.yieldBarrierGain * (1.0 + 0.35 * overshoot);
        }
        if (ruleCtx.yieldStopDist < 0.8 && tFuture <= 1.0 && s.v > 0.25) {
          cost += ruleW * 18.0 * s.v * s.v;
        }
      }

      // 1e. Keep slow/queued vehicles aligned cleanly parallel to their lane
      if (
        s.v < 3.5 &&
        !useLocalTarget &&
        !allowReverse &&
        !allowOncomingBorrow &&
        !isActiveRightReturn &&
        !isStuckRightReturn &&
        hasLaneFn
      ) {
        if (!laneSampled) {
          costmap.sampleLaneInfo(s.x, s.y, s.theta, laneInfo, cosT, sinT, s.level);
          laneSampled = true;
        }
        if (
          laneInfo.onRoad &&
          laneInfo.absProj > 0.5 &&
          !(recoveringWrongSide && laneInfo.signedOff * laneInfo.desiredSign < 0.25)
        ) {
          cost += effRuleW * (allowLaneDev ? 0.12 : 1.0) * 260.0 * (1.0 - laneInfo.absProj);
        }
      }

      // 2. Dynamic Driving Safety Field (DSF) — zero allocation via this._dsfOut
      const dsf = evaluateDsfAtStep(
        s.x,
        s.y,
        s.theta,
        s.v,
        preparedObs,
        tFuture,
        safetyScale,
        this._dsfOut,
        cosT,
        sinT,
        s,
        t,
        svoM.svoPos
      );
      cost += dsf.cost;
      totalPhantom += dsf.phantomHit;
      totalDsf += dsf.dynamicRisk;
      totalSocial += dsf.socialCost || 0;
      if (dsf.hardCollision) hadCollision = true;

      // 3. Curvature-aware speed preference (reverse target when tracking a Hybrid A* reverse cusp)
      if (allowReverse) {
        const revErr = s.v - -1.6;
        cost += revErr * revErr * 1.4;
        if (s.v > 0.15) cost += 26.0 + s.v * 18.0;
        if (s.v < -2.0) cost += (Math.abs(s.v) - 2.0) * 32.0;
      } else {
        const vCurvMax = Math.sqrt(maxLatAccel / Math.max(s.curvature, 0.01));
        let vRef = Math.min(stepTargetSpeed, vCurvMax);
        if (ruleCtx && ruleCtx.courtesyYield && Number.isFinite(ruleCtx.courtesyTargetSpeed) && ruleCtx.courtesyTargetSpeed < vRef) {
          vRef = ruleCtx.courtesyTargetSpeed;
        }
        if (isHeavyEval && useTurnGuide && turnGuide.turnType === 'right' && turnGuide.inLeg && turnGuide.junction) {
          const dEntryR =
            (s.x - turnGuide.junctionX) * turnGuide.inLeg.dirX +
            (s.y - turnGuide.junctionY) * turnGuide.inLeg.dirY -
            turnGuide.inLeg.mouthDist;
          const inBoxNow = isPointInJunctionBox(turnGuide.junction, s.x, s.y, 0.5);
          if (inBoxNow || dEntryR < 18.0) {
            const capLow = turnGuide.narrowHeavyRight ? 3.0 : 3.8;
            const tRamp = inBoxNow ? 0 : clamp(dEntryR / 18.0, 0, 1);
            const vTurnCap = capLow + (stepTargetSpeed - capLow) * tRamp * tRamp;
            if (vTurnCap < vRef) vRef = vTurnCap;
          }
        }
        if (s.v > vRef) {
          const overspeed = s.v - vRef;
          cost += overspeed * overspeed * 14.0;
        } else {
          const underspeed = vRef - Math.max(0, s.v);
          const underW = hasYieldStop && tFuture <= ruleCtx.yieldClearTime ? 0.15 : 0.85;
          cost += underspeed * underW;
        }
        // 4. Reverse forbidden outside Hybrid A* reverse cusp
        if (s.v < -0.05) {
          cost += 48.0 + Math.abs(s.v) * 30.0;
        }
      }

      // 5. Comfort (relaxed during tight Hybrid A* recovery & narrow heavy right turns so driver willingly uses full-lock steering)
      const relaxNRComfort =
        narrowHeavyRightActive &&
        (isPointInJunctionBox(turnGuide.junction, s.x, s.y, 0.8) || startDistToEntry < 8.0);
      const effComfortW = useLocalTarget ? comfortW * 0.22 : relaxNRComfort ? comfortW * 0.35 : comfortW;
      const da = s.a - prevA;
      const dsr = srCmd - prevSr;
      prevSr = srCmd;
      cost += effComfortW * (0.35 * aCmd * aCmd + 1.35 * da * da + 3.4 * srCmd * srCmd + 3.8 * dsr * dsr + 0.65 * s.latAcc * s.latAcc);
      if (Math.abs(s.v) < 1.2 && !useLocalTarget && !allowReverse && !allowLaneDev) {
        let nearStopLane = atStopLine || hasYieldStop;
        if (!nearStopLane && hasLaneFn) {
          if (!laneSampled) {
            costmap.sampleLaneInfo(s.x, s.y, s.theta, laneInfo, cosT, sinT, s.level);
            laneSampled = true;
          }
          nearStopLane = laneInfo.onRoad;
        }
        if (nearStopLane) {
          const wSteerStop = atStopLine || hasYieldStop ? 28.0 : 12.0;
          cost += effComfortW * wSteerStop * s.delta * s.delta;
        }
      }

      if (laneSampled) {
        prevOnRoad = laneInfo.onRoad;
        prevLaneIdx = laneInfo.onRoad
          ? clamp(laneInfo.laneIndex || 0, 0, Math.max(1, laneInfo.laneCount || 1) - 1)
          : -1;
      }

      // 6. Intermediate mild progress nudge (undirected channel while bypassing a stalled car)
      if ((t & 3) === 3 && t < T - 1) {
        if (useLocalTarget) {
          const ld = Math.hypot(s.x - localTarget.x, s.y - localTarget.y);
          cost += (ld - localStartDist) * 2.2;
        } else {
          const fd = useUndirProgress
            ? flowField.sampleUndirectedDist(s.x, s.y, s.level)
            : flowField.sampleDist(s.x, s.y, s.level);
          cost += (fd - evalStartDist) * 2.2;
        }
      }
    }

    // Terminal progress & alignment
    if (useLocalTarget) {
      const endDist = Math.hypot(s.x - localTarget.x, s.y - localTarget.y);
      const termDist = allowReverse ? endDist : Math.min(endDist, minLocalDist * 0.8 + endDist * 0.2);
      cost += (termDist - localStartDist) * 28.0;
      if (localTarget.theta !== undefined) {
        cost += Math.abs(angleDiff(localTarget.theta, s.theta)) * 48.0;
      }
    } else {
      const endDist = useUndirProgress
        ? flowField.sampleUndirectedDist(s.x, s.y, s.level)
        : flowField.sampleDist(s.x, s.y, s.level);
      const progressScale = (!atStopLine && !hasYieldStop && !allowReverse && !useLocalTarget) ? svoM.egoScale : 1.0;
      cost += (endDist - evalStartDist) * 26.0 * progressScale;
      if (startGuideS >= 0) {
        queryTurnGuide(turnGuide, s.x, s.y, guideOut);
        if (guideOut.dist < 6.0 && guideOut.s > startGuideS && !hadCollision) {
          // Uniform guide arc-length progress across all junction topologies
          const progressWeight = atStopLine || hasYieldStop ? 3.5 : 18.0;
          cost -= progressWeight * (guideOut.s - startGuideS);
        }
      }
      if (needTurnAround) {
        const endGrad = flowField.sampleGradient(s.x, s.y, allowOncomingBorrow, s.level);
        cost += Math.abs(angleDiff(Math.atan2(endGrad.y, endGrad.x), s.theta)) * 22.0;
      }
      // Terminal goal braking/alignment when close to goal
      const euclidGoal = Math.hypot(s.x - flowField.goalX, s.y - flowField.goalY);
      if (euclidGoal < 9.0) {
        cost += Math.max(0, s.v - 3.5) * 3.0;
      }
    }

    return { cost, totalPhantom, totalDsf, totalSocial, totalStopLine, hadCollision, borrowedLane };
  }

  plan(ego, flowField, costmap, allObstacles, driverParams, opts = {}) {
    const t0 = typeof performance !== 'undefined' ? performance.now() : Date.now();
    const allowReverse = Boolean(opts.allowReverse);
    const localTarget = opts.localTarget || null;
    const patienceRelief = opts.patienceRelief || 0;
    const hybridActive = Boolean(opts.hybridActive);
    const exportSamples = opts.exportSamples !== undefined ? Boolean(opts.exportSamples) : true;
    const activeStopLines = opts.activeStopLines || null;
    const stalledAhead = Boolean(opts.stalledAhead);
    const allowOncomingBorrow = opts.allowOncomingBorrow !== undefined ? Boolean(opts.allowOncomingBorrow) : stalledAhead;
    const trafficLights = opts.trafficLights || null;
    const planDt = opts.planDt !== undefined ? opts.planDt : 0.0667;
    const turnGuide = opts.turnGuide || null;
    const ruleCtx = opts.ruleCtx || null;
    const laneDirective = opts.laneDirective || null;
    const perceivedPedestrians = opts.perceivedPedestrians || null;
    this._egoParams = getVehicleParams(ego);
    this._egoStopBuf = getStopLineBuffer(ego, this._egoParams);
    this._heavyKeepRight =
      opts.heavyKeepRightEnabled !== undefined
        ? Boolean(opts.heavyKeepRightEnabled)
        : ruleCtx && ruleCtx.heavyKeepRightEnabled !== undefined
          ? Boolean(ruleCtx.heavyKeepRightEnabled)
          : true;

    this.shiftWarmStart(planDt);
    const preparedObs = preparePredictedObstacles(allObstacles, patienceRelief, ego, costmap, ruleCtx, perceivedPedestrians);
    cacheTrailerForecasts(preparedObs, this.dt, this.T);
    this.seedStructuredCandidates(
      ego,
      flowField,
      costmap,
      preparedObs,
      activeStopLines,
      driverParams,
      allowReverse,
      localTarget,
      allowOncomingBorrow,
      turnGuide,
      ruleCtx,
      laneDirective
    );
    this.sampleColoredNoiseCandidates(1.50, 0.20);

    const egoLv = ego.level || 0;
    const startDist =
      allowOncomingBorrow && !localTarget && flowField.sampleUndirectedDist
        ? flowField.sampleUndirectedDist(ego.x, ego.y, egoLv)
        : flowField.sampleDist(ego.x, ego.y, egoLv);

    let minCost = Infinity;
    let bestIdx = 0;
    let bestInfo = null;
    const stride = this.T + 1;

    const startLv = ego.level || 0;
    const startWd = costmap.sampleWallDist(ego.x, ego.y, startLv);
    let startOnRoad = false;
    let startRoadDirX = 0;
    let startRoadDirY = 0;
    let startLaneCount = 0;
    let startLaneIdx = -1;
    if (costmap && costmap.sampleLaneInfo) {
      costmap.sampleLaneInfo(ego.x, ego.y, ego.theta, this._laneInfo, undefined, undefined, startLv);
      if (this._laneInfo.onRoad) {
        startOnRoad = true;
        startRoadDirX = this._laneInfo.dirX;
        startRoadDirY = this._laneInfo.dirY;
        startLaneCount = this._laneInfo.laneCount || 1;
        startLaneIdx = clamp(this._laneInfo.laneIndex || 0, 0, Math.max(1, startLaneCount) - 1);
      }
    }
    const startDistToEntry =
      turnGuide && turnGuide.inLeg && turnGuide.junction
        ? (ego.x - turnGuide.junctionX) * turnGuide.inLeg.dirX +
          (ego.y - turnGuide.junctionY) * turnGuide.inLeg.dirY -
          turnGuide.inLeg.mouthDist
        : Infinity;
    const startInBox = Boolean(
      turnGuide && turnGuide.junction && isPointInJunctionBox(turnGuide.junction, ego.x, ego.y, 0.3)
    );
    const nearGoal = Math.hypot(ego.x - flowField.goalX, ego.y - flowField.goalY) < 40.0;
    this._evalCtx = {
      ego,
      startWd,
      startOnRoad,
      startRoadDirX,
      startRoadDirY,
      startLaneCount,
      startLaneIdx,
      startDistToEntry,
      startInBox,
      nearGoal,
    };

    for (let k = 0; k < this.K; k++) {
      const res = this.evaluateSequence(
        ego,
        this.candAccel,
        this.candSteer,
        k * this.T,
        flowField,
        costmap,
        preparedObs,
        driverParams,
        this.trajX,
        this.trajY,
        k * stride,
        startDist,
        allowReverse,
        localTarget,
        patienceRelief,
        activeStopLines,
        allowOncomingBorrow,
        trafficLights,
        turnGuide,
        ruleCtx,
        laneDirective
      );
      this.costs[k] = res.cost;
      if (res.cost < minCost) {
        minCost = res.cost;
        bestIdx = k;
        bestInfo = res;
      }
    }

    // Adaptive softmax temperature lambda clamped to [10, 60]
    let costSum = 0;
    let validCount = 0;
    const cap = minCost + 280;
    for (let k = 0; k < this.K; k++) {
      if (this.costs[k] < cap) {
        costSum += this.costs[k] - minCost;
        validCount++;
      }
    }
    const meanSpread = validCount > 0 ? costSum / validCount : 30;
    const lambda = clamp(meanSpread * 0.28, 4.5, 24.0);

    let weightSum = 0;
    for (let k = 0; k < this.K; k++) {
      const w = Math.exp(-(this.costs[k] - minCost) / lambda);
      this.weights[k] = w;
      weightSum += w;
    }

    this.weightedAccel.fill(0);
    this.weightedSteer.fill(0);
    if (weightSum > 1e-8) {
      const inv = 1 / weightSum;
      for (let k = 0; k < this.K; k++) {
        const w = this.weights[k] * inv;
        if (w < 1e-4) continue;
        const base = k * this.T;
        for (let t = 0; t < this.T; t++) {
          this.weightedAccel[t] += this.candAccel[base + t] * w;
          this.weightedSteer[t] += this.candSteer[base + t] * w;
        }
      }
    } else {
      const base = bestIdx * this.T;
      for (let t = 0; t < this.T; t++) {
        this.weightedAccel[t] = this.candAccel[base + t];
        this.weightedSteer[t] = this.candSteer[base + t];
      }
    }

    // Multimodal-Split Guard: never average two paths into an obstacle!
    const wEval = this.evaluateSequence(
      ego,
      this.weightedAccel,
      this.weightedSteer,
      0,
      flowField,
      costmap,
      preparedObs,
      driverParams,
      this.weightedX,
      this.weightedY,
      0,
      startDist,
      allowReverse,
      localTarget,
      patienceRelief,
      activeStopLines,
      allowOncomingBorrow,
      trafficLights,
      turnGuide,
      ruleCtx,
      laneDirective
    );
    this._evalCtx = null;

    const useWeighted = !wEval.hadCollision && wEval.cost <= minCost * 1.12 + 60;
    const chosenInfo = useWeighted ? wEval : bestInfo;

    const chosenTraj = [];
    if (useWeighted) {
      for (let t = 0; t < this.T; t++) {
        this.uAccel[t] = this.weightedAccel[t];
        this.uSteer[t] = this.weightedSteer[t];
      }
      for (let t = 0; t <= this.T; t++) {
        chosenTraj.push([this.weightedX[t], this.weightedY[t]]);
      }
    } else {
      const base = bestIdx * this.T;
      const bOff = bestIdx * stride;
      for (let t = 0; t < this.T; t++) {
        this.uAccel[t] = this.candAccel[base + t];
        this.uSteer[t] = this.candSteer[base + t];
      }
      for (let t = 0; t <= this.T; t++) {
        chosenTraj.push([this.trajX[bOff + t], this.trajY[bOff + t]]);
      }
    }

    // Pack lightweight samples ONLY for the inspected agent to save GC at high agent counts
    let samples = [];
    if (exportSamples) {
      const maxSpread = Math.max(40, Math.min(280, (this.costs[bestIdx] + 240) - minCost));
      for (let k = 0; k < this.K; k += 2) {
        const pts = [];
        const bOff = k * stride;
        for (let t = 0; t <= this.T; t += 2) {
          pts.push([this.trajX[bOff + t], this.trajY[bOff + t]]);
        }
        samples.push({
          pts,
          normCost: clamp((this.costs[k] - minCost) / maxSpread, 0, 1),
        });
      }
    }

    // Classify human-readable behavioral mode
    let mode = 'MPPI 巡航';
    if (hybridActive) {
      mode = 'Hybrid A* 脱困';
    } else if (
      opts.waitingAtRedLight === true ||
      (opts.waitingAtRedLight === undefined && activeStopLines && activeStopLines.length > 0 && (ego.v < 1.2 || chosenInfo.totalStopLine > 25))
    ) {
      mode = '红灯等待';
    } else if (this.uAccel[0] < -4.2 && chosenInfo.totalDsf > 220) {
      mode = '紧急避障';
    } else if (chosenInfo.borrowedLane) {
      mode = '借道绕行';
    } else if (laneDirective && laneDirective.state === 'COMMITTED' && laneDirective.reason === 'junction_cut_in') {
      mode = '变道加塞';
    } else if (
      ruleCtx &&
      ruleCtx.hasYieldStop &&
      (ego.v < driverParams.targetSpeed * 0.72 || this.uAccel[0] < -0.5)
    ) {
      if (ruleCtx.yieldReason === 'pedestrian_yield') mode = '礼让行人';
      else if (ruleCtx.yieldReason === 'ramp_merge') mode = '匝道汇入';
      else if (ruleCtx.yieldReason === 'hierarchy_yield') mode = '主路让行';
      else if (ruleCtx.yieldReason === 'oncoming_intruder') mode = '对向礼让';
      else if (ruleCtx.yieldReason === 'borrow_wait') mode = '借道等待';
      else if (ruleCtx.yieldReason === 'roundabout') mode = '环岛让行';
      else if (ruleCtx.yieldReason === 'left_turn') mode = '转弯让直';
      else mode = '让速等待';
    } else if (ruleCtx && ruleCtx.courtesyYield && (ego.v < driverParams.targetSpeed * 0.85 || this.uAccel[0] < -0.2)) {
      mode = '礼让并线';
    } else if (chosenInfo.totalPhantom > 18 && this.uAccel[0] < 0.2) {
      mode = '盲区减速';
    } else if ((chosenInfo.totalDsf > 55 || chosenInfo.totalSocial > 35) && ego.v < driverParams.targetSpeed * 0.72) {
      mode = '礼让博弈';
    }

    // Zero-hot-loop-overhead negotiation attribution (ONLY for the inspected agent)
    let interactions = [];
    if (exportSamples) {
      const liveMap = new Map();
      if (allObstacles) {
        for (let i = 0; i < allObstacles.length; i++) {
          const o = allObstacles[i];
          if (!o || o.isPhantom || o.id === undefined || o.id === null) continue;
          liveMap.set(o.id, {
            id: o.id,
            kind: o.isPedestrian ? 'pedestrian' : 'vehicle',
            x: o.x,
            y: o.y,
            level: o.level || 0,
          });
        }
      }
      if (perceivedPedestrians) {
        for (let i = 0; i < perceivedPedestrians.length; i++) {
          const p = perceivedPedestrians[i];
          if (!p || p.id === undefined || p.id === null) continue;
          liveMap.set(p.id, {
            id: p.id,
            kind: 'pedestrian',
            x: p.x,
            y: p.y,
            level: p.level || 0,
          });
        }
      }

      const interMap = new Map();
      if (ruleCtx && ruleCtx.obstaclePriorities) {
        for (const [id, pr] of ruleCtx.obstaclePriorities.entries()) {
          const live = liveMap.get(id);
          if (!live || !pr) continue;
          const rel = pr.relation || 'neutral';
          const mapped =
            INTERACTION_LABEL_MAP[rel] ||
            (pr.priorityMul < 1.0
              ? { label: '路权优先', severity: 'priority' }
              : { label: '近距博弈', severity: 'yield' });
          interMap.set(id, {
            id: live.id,
            kind: live.kind,
            x: live.x,
            y: live.y,
            level: live.level,
            relation: rel,
            label: mapped.label,
            priorityMul: pr.priorityMul ?? 1.0,
            socialCost: 0,
            dynamicRisk: 0,
            severity: mapped.severity,
          });
        }
      }

      const nObs = preparedObs.length;
      if (nObs > 0) {
        const obsSocial = new Float32Array(nObs);
        const obsRisk = new Float32Array(nObs);
        const singleObs = [null];
        const dsfOut = this._dsfOut;
        const sAttr = this._state;
        const vpAttr = this.syncRolloutState(sAttr, ego);
        const svoM = getSvoMetrics(driverParams);
        const hasHierarchy = Boolean(costmap.hasRoadHierarchy);
        const multiLevel = (costmap.numLevels || 1) > 1;
        const targetSpeed = Math.min(driverParams.targetSpeed, vpAttr.maxSpeed ?? driverParams.targetSpeed);
        const speedFactor = driverParams.targetSpeed / 8.2;
        const maxSpeedCap = Math.max(3.8, (vpAttr.maxSpeed ?? VEHICLE_PARAMS.maxSpeed) - 0.5);
        const gapSeekScale =
          laneDirective && laneDirective.gapSeekSpeedScale !== undefined && laneDirective.gapSeekSpeedScale < 1.0
            ? laneDirective.gapSeekSpeedScale
            : 1.0;
        const safetyScale = driverParams.safetyScale;
        const dt = this.dt;

        for (let t = 0; t < this.T; t++) {
          let stepTargetSpeed = targetSpeed;
          if (hasHierarchy) {
            const lim = costmap.getEffectiveSpeedLimit(sAttr.x, sAttr.y, sAttr.level) || 8.2;
            stepTargetSpeed = clamp(lim * speedFactor, 3.8, maxSpeedCap);
          }
          if (gapSeekScale < 1.0) stepTargetSpeed *= gapSeekScale;
          stepKinematics(sAttr, this.uAccel[t], this.uSteer[t], dt, vpAttr, false, stepTargetSpeed + 1.5, allowReverse, true);
          if (multiLevel) sAttr.level = costmap.resolveLevel(sAttr.x, sAttr.y, sAttr.level);
          const tFuture = (t + 1) * dt;
          const cosT = Math.cos(sAttr.theta);
          const sinT = Math.sin(sAttr.theta);
          for (let oi = 0; oi < nObs; oi++) {
            const o = preparedObs[oi];
            if (!o || o.isPhantom) continue;
            singleObs[0] = o;
            const dsf = evaluateDsfAtStep(
              sAttr.x,
              sAttr.y,
              sAttr.theta,
              sAttr.v,
              singleObs,
              tFuture,
              safetyScale,
              dsfOut,
              cosT,
              sinT,
              sAttr,
              t,
              svoM.svoPos
            );
            obsSocial[oi] += dsf.socialCost || 0;
            obsRisk[oi] += dsf.dynamicRisk || 0;
          }
        }

        for (let oi = 0; oi < nObs; oi++) {
          const o = preparedObs[oi];
          if (!o || o.isPhantom || o.id === undefined || o.id === null) continue;
          const sc = obsSocial[oi];
          const dr = obsRisk[oi];
          const existing = interMap.get(o.id);
          if (existing) {
            existing.socialCost += sc;
            existing.dynamicRisk += dr;
          } else if (sc > 12) {
            const live = liveMap.get(o.id);
            interMap.set(o.id, {
              id: o.id,
              kind: live ? live.kind : (o.isPedestrian ? 'pedestrian' : 'vehicle'),
              x: live ? live.x : o.x,
              y: live ? live.y : o.y,
              level: live ? live.level : (o.isPedestrian ? 0 : egoLv),
              relation: 'svo_yield',
              label: '社会让行',
              priorityMul: 1.0,
              socialCost: sc,
              dynamicRisk: dr,
              severity: 'social',
            });
          } else if (dr > 45) {
            const live = liveMap.get(o.id);
            interMap.set(o.id, {
              id: o.id,
              kind: live ? live.kind : (o.isPedestrian ? 'pedestrian' : 'vehicle'),
              x: live ? live.x : o.x,
              y: live ? live.y : o.y,
              level: live ? live.level : (o.isPedestrian ? 0 : egoLv),
              relation: 'dsf_negotiation',
              label: '近距博弈',
              priorityMul: 1.0,
              socialCost: sc,
              dynamicRisk: dr,
              severity: 'yield',
            });
          }
        }
      }

      interactions = Array.from(interMap.values());
      interactions.sort((a, b) => {
        const ra = INTERACTION_SEVERITY_RANK[a.severity] || 0;
        const rb = INTERACTION_SEVERITY_RANK[b.severity] || 0;
        if (rb !== ra) return rb - ra;
        if (b.priorityMul !== a.priorityMul) return b.priorityMul - a.priorityMul;
        return (b.socialCost + b.dynamicRisk * 0.05) - (a.socialCost + a.dynamicRisk * 0.05);
      });
      if (interactions.length > 3) interactions.length = 3;
      for (let i = 0; i < interactions.length; i++) {
        delete interactions[i].dynamicRisk;
      }
    }

    this.lastBestCost = chosenInfo.cost;
    this.lastSamples = samples;
    this.lastBestTraj = chosenTraj;
    this.lastInteractions = interactions;
    this.lastMode = mode;
    this.lastSteerRate = this.uSteer[0];

    const computeMs = (typeof performance !== 'undefined' ? performance.now() : Date.now()) - t0;
    return {
      accelCmd: this.uAccel[0],
      steerRateCmd: this.uSteer[0],
      bestTrajectory: chosenTraj,
      sampledTrajectories: samples,
      interactions: this.lastInteractions,
      mode,
      computeMs,
      borrowedLane: chosenInfo.borrowedLane,
      phantomActive: chosenInfo.totalPhantom > 18,
    };
  }
}
