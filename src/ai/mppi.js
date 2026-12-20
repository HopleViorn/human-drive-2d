import { clamp, createRng, randn, angleDiff } from '../core/math.js';
import { VEHICLE_PARAMS } from '../core/presets.js';
import { stepKinematics } from '../sim/vehicle.js';
import { preparePredictedObstacles, evaluateDsfAtStep } from './dsf.js';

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
    this.lastMode = 'MPPI 巡航';
    this.lastSteerRate = 0;
    this._laneInfo = {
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
    this._dsfOut = { cost: 0, hardCollision: false, phantomHit: 0, dynamicRisk: 0 };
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
    };
  }

  reset(seed = 2026) {
    this.rng = createRng(seed);
    this.uAccel.fill(0);
    this.uSteer.fill(0);
    this.lastSamples = [];
    this.lastBestTraj = [];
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
    s.x = ego.x;
    s.y = ego.y;
    s.theta = ego.theta;
    s.v = ego.v;
    s.delta = ego.delta;
    s.a = ego.a;
    s.prevA = ego.prevA;
    s.wheelbase = ego.wheelbase;

    const T = this.T;
    const dt = this.dt;
    const base = k * T;
    const speedScale = opts.speedScale !== undefined ? opts.speedScale : 1.0;
    const maxAccelCap = opts.maxAccelCap !== undefined ? opts.maxAccelCap : VEHICLE_PARAMS.maxAccel;
    const brakeOverride = opts.brakeOverride !== undefined ? opts.brakeOverride : null;
    const latMode = opts.latMode || 'keep';
    const latOffset = opts.latOffset || 0;
    const useUndir = Boolean(opts.useUndir);
    const pullOut = Boolean(opts.pullOut);
    const targetSpeed = driverParams.targetSpeed;
    const maxLatAccel = driverParams.maxLatAccel || 3.5;
    const ruleW = driverParams.ruleWeight;
    const hasLaneFn = Boolean(costmap && costmap.sampleLaneInfo);
    const laneInfo = this._laneInfo;

    for (let t = 0; t < T; t++) {
      const cosT = Math.cos(s.theta);
      const sinT = Math.sin(s.theta);
      const lookL = clamp(2.8 + 0.52 * Math.max(0, s.v), 2.8, 6.8);
      const g = flowField.sampleGradient(s.x + cosT * lookL, s.y + sinT * lookL, useUndir);
      let desiredTheta = Math.atan2(g.y, g.x);

      if (hasLaneFn) {
        costmap.sampleLaneInfo(s.x, s.y, s.theta, laneInfo);
        if (laneInfo.onRoad && laneInfo.absProj > 0.35) {
          const ds = laneInfo.desiredSign;
          const hw = laneInfo.halfWidth;
          let targetOff;
          if (laneInfo.lanesPerDir >= 2) {
            if (latMode === 'inner' || latMode === 'wideLeft') targetOff = laneInfo.innerOff;
            else if (latMode === 'outer') targetOff = laneInfo.outerOff;
            else {
              targetOff = Math.abs(laneInfo.signedOff - laneInfo.innerOff) <= Math.abs(laneInfo.signedOff - laneInfo.outerOff)
                ? laneInfo.innerOff
                : laneInfo.outerOff;
            }
          } else {
            const centerOff = ds * hw * 0.5;
            if (latMode === 'inner') targetOff = centerOff - ds * latOffset;
            else if (latMode === 'outer') targetOff = centerOff + ds * latOffset;
            else if (latMode === 'wideLeft') targetOff = -ds * hw * 0.5;
            else targetOff = centerOff;
          }

          // Positive eLat => vehicle is to the right of target center => steer LEFT (negative delta)
          const eLat = (laneInfo.signedOff - targetOff) * ds;
          const laneTheta = Math.atan2(laneInfo.dirY, laneInfo.dirX);
          const turnFade = latMode === 'wideLeft' ? 1.0 : clamp((0.55 - Math.abs(angleDiff(desiredTheta, laneTheta))) / 0.25, 0, 1);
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

      const deltaRef = clamp(
        angleDiff(desiredTheta, s.theta) * (pullOut ? 1.25 : 0.95),
        -VEHICLE_PARAMS.maxSteer,
        VEHICLE_PARAMS.maxSteer
      );
      const srCmd = clamp(
        (deltaRef - s.delta) / (pullOut ? 0.24 : 0.38),
        -VEHICLE_PARAMS.maxSteerRate,
        VEHICLE_PARAMS.maxSteerRate
      );

      let aCmd;
      if (brakeOverride !== null) {
        aCmd = brakeOverride;
      } else {
        const curv = Math.abs(Math.tan(deltaRef)) / s.wheelbase;
        const vCurv = Math.sqrt(maxLatAccel / Math.max(curv, 0.01));
        let vRef = Math.min(targetSpeed * speedScale, vCurv);

        if (ruleW >= 0.55 && activeStopLines && activeStopLines.length > 0) {
          for (let i = 0; i < activeStopLines.length; i++) {
            const sl = activeStopLines[i];
            const dx = s.x - sl.x;
            const dy = s.y - sl.y;
            const lat = Math.abs(-dx * sl.ny + dy * sl.nx);
            if (lat > sl.halfWidth + 1.4) continue;
            const sLine = dx * sl.nx + dy * sl.ny;
            if (sLine < 0.5) {
              const vStop = Math.sqrt(2.0 * 1.9 * Math.max(0, -2.2 - sLine));
              if (vStop < vRef) vRef = vStop;
            }
          }
        }

        if (preparedObs && preparedObs.length > 0) {
          const tNow = t * dt;
          for (let i = 0; i < preparedObs.length; i++) {
            const o = preparedObs[i];
            if (!o.isSameDir || o.isStalled || o.isPhantom) continue;
            const ox = o.x + o.vx * tNow;
            const oy = o.y + o.vy * tNow;
            const dx = ox - s.x;
            const dy = oy - s.y;
            const along = dx * cosT + dy * sinT;
            const lat = -dx * sinT + dy * cosT;
            if (along > 0.5 && along < 24.0 && Math.abs(lat) < 2.2) {
              const vLeadSafe = Math.max(0, o.v + (along - 4.4 - 2.6) / 1.25);
              if (vLeadSafe < vRef) vRef = vLeadSafe;
            }
          }
        }

        aCmd = clamp((vRef - s.v) * 1.45, VEHICLE_PARAMS.maxBrake, maxAccelCap);
        if (pullOut && Math.abs(deltaRef - s.delta) > 0.18 && s.v < 3.5) {
          aCmd = Math.min(aCmd, 0.5);
        }
      }

      this.candAccel[base + t] = aCmd;
      this.candSteer[base + t] = srCmd;
      stepKinematics(s, aCmd, srCmd, dt, VEHICLE_PARAMS, false, targetSpeed + 1.5, false);
    }
  }

  seedConstantCandidate(k, egoDelta, accel, targetDelta) {
    const base = k * this.T;
    let curDelta = egoDelta;
    for (let t = 0; t < this.T; t++) {
      this.candAccel[base + t] = accel;
      const sr = clamp((targetDelta - curDelta) / 0.36, -VEHICLE_PARAMS.maxSteerRate, VEHICLE_PARAMS.maxSteerRate);
      this.candSteer[base + t] = sr;
      curDelta = clamp(curDelta + sr * this.dt, -VEHICLE_PARAMS.maxSteer, VEHICLE_PARAMS.maxSteer);
    }
  }

  seedStructuredCandidates(ego, flowField, costmap, preparedObs, activeStopLines, driverParams, allowReverse, localTarget, allowOncomingBorrow) {
    const egoDelta = ego.delta;

    // 0-7: Informed closed-loop Ackermann rollouts following FlowField + Lane + Traffic Lights + IDM
    this.rolloutGuidedSeed(0, ego, flowField, costmap, preparedObs, activeStopLines, driverParams, { latMode: 'keep', speedScale: 1.0 });
    this.rolloutGuidedSeed(1, ego, flowField, costmap, preparedObs, activeStopLines, driverParams, { latMode: 'keep', speedScale: 0.72 });
    this.rolloutGuidedSeed(2, ego, flowField, costmap, preparedObs, activeStopLines, driverParams, { latMode: 'keep', brakeOverride: -2.4 });
    this.rolloutGuidedSeed(3, ego, flowField, costmap, preparedObs, activeStopLines, driverParams, { latMode: 'keep', brakeOverride: -5.6 });
    this.rolloutGuidedSeed(4, ego, flowField, costmap, preparedObs, activeStopLines, driverParams, { latMode: 'inner', latOffset: 2.6, speedScale: 0.95 });
    this.rolloutGuidedSeed(5, ego, flowField, costmap, preparedObs, activeStopLines, driverParams, { latMode: 'outer', latOffset: 1.6, speedScale: 0.95 });
    this.rolloutGuidedSeed(6, ego, flowField, costmap, preparedObs, activeStopLines, driverParams, { latMode: 'wideLeft', latOffset: 5.5, speedScale: allowOncomingBorrow ? 0.80 : 0.65, maxAccelCap: 2.2, useUndir: allowOncomingBorrow, pullOut: true });
    this.rolloutGuidedSeed(7, ego, flowField, costmap, preparedObs, activeStopLines, driverParams, { latMode: 'keep', speedScale: 1.06, maxAccelCap: 3.2 });

    // 8: Guided Hybrid A* recovery arc (if active) else S-curve gentle-accel left pull-out
    if (localTarget) {
      const segDir = allowReverse ? -1 : 1;
      const L = ego.wheelbase || VEHICLE_PARAMS.wheelbase;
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
        -VEHICLE_PARAMS.maxSteer,
        VEHICLE_PARAMS.maxSteer
      );
      this.seedConstantCandidate(8, egoDelta, allowReverse ? -1.7 : 2.0, guidedDelta);
    } else {
      const base8 = 8 * this.T;
      let curDelta = egoDelta;
      for (let t = 0; t < this.T; t++) {
        const targetDelta = t < 8 ? -0.56 : 0.26;
        const a = t < 3 ? 0.6 : t < 8 ? 1.7 : 1.5;
        this.candAccel[base8 + t] = a;
        const sr = clamp((targetDelta - curDelta) / 0.24, -VEHICLE_PARAMS.maxSteerRate, VEHICLE_PARAMS.maxSteerRate);
        this.candSteer[base8 + t] = sr;
        curDelta = clamp(curDelta + sr * this.dt, -VEHICLE_PARAMS.maxSteer, VEHICLE_PARAMS.maxSteer);
      }
    }

    // 9: Warm-start smooth hold (or Reverse-Left if reverse cusp active)
    if (allowReverse) {
      this.seedConstantCandidate(9, egoDelta, -1.6, -0.54);
      this.seedConstantCandidate(10, egoDelta, -1.6, 0.0);
      this.seedConstantCandidate(11, egoDelta, -1.6, 0.54);
    } else {
      const base9 = 9 * this.T;
      for (let t = 0; t < this.T; t++) {
        this.candAccel[base9 + t] = this.uAccel[t];
        this.candSteer[base9 + t] = this.uSteer[t];
      }
      this.seedConstantCandidate(10, egoDelta, -3.2, -0.45);
      this.seedConstantCandidate(11, egoDelta, -7.0, 0.0);
    }
  }

  sampleColoredNoiseCandidates(sigmaA, sigmaS) {
    const { K, T, seedCount, arAlpha } = this;
    const scale = Math.sqrt(1 - arAlpha * arAlpha);
    for (let k = seedCount; k < K; k++) {
      const base = k * T;
      let ea = 0;
      let es = 0;
      const spreadScale = k > K - 18 ? 1.8 : 1.0; // wider exploratory tail
      for (let t = 0; t < T; t++) {
        ea = arAlpha * ea + randn(this.rng) * scale;
        es = arAlpha * es + randn(this.rng) * scale;
        this.candAccel[base + t] = clamp(this.uAccel[t] + ea * sigmaA * spreadScale, VEHICLE_PARAMS.maxBrake, VEHICLE_PARAMS.maxAccel);
        this.candSteer[base + t] = clamp(this.uSteer[t] + es * sigmaS * spreadScale, -VEHICLE_PARAMS.maxSteerRate, VEHICLE_PARAMS.maxSteerRate);
      }
    }
  }

  evaluateSequence(ego, accelArr, steerArr, offset, flowField, costmap, preparedObs, driverParams, outX, outY, outOffset, startDist, allowReverse, localTarget, patienceRelief = 0, activeStopLines = null, allowOncomingBorrow = false, trafficLights = null) {
    const s = this._state;
    s.x = ego.x;
    s.y = ego.y;
    s.theta = ego.theta;
    s.v = ego.v;
    s.delta = ego.delta;
    s.a = ego.a;
    s.prevA = ego.prevA;
    s.wheelbase = ego.wheelbase;

    const T = this.T;
    const dt = this.dt;
    const comfortW = driverParams.comfortWeight;
    const ruleW = driverParams.ruleWeight;
    const safetyScale = driverParams.safetyScale;
    const maxLatAccel = driverParams.maxLatAccel || 3.5;
    const targetSpeed = driverParams.targetSpeed;

    outX[outOffset] = s.x;
    outY[outOffset] = s.y;

    let cost = 0;
    let totalPhantom = 0;
    let totalDsf = 0;
    let totalStopLine = 0;
    let hadCollision = false;
    let borrowedLane = false;

    const effRuleW = allowOncomingBorrow
      ? ruleW * clamp(0.06 - 0.02 * patienceRelief, 0.03, 0.07)
      : ruleW;

    const useLocalTarget = Boolean(localTarget);
    const localStartDist = useLocalTarget ? Math.hypot(ego.x - localTarget.x, ego.y - localTarget.y) : 0;

    for (let t = 0; t < T; t++) {
      const aCmd = accelArr[offset + t];
      const srCmd = steerArr[offset + t];
      const prevA = s.a;
      stepKinematics(s, aCmd, srCmd, dt, VEHICLE_PARAMS, false, targetSpeed + 1.5, allowReverse);

      outX[outOffset + t + 1] = s.x;
      outY[outOffset + t + 1] = s.y;

      // 1. Static walls & soft lane costmap (relax soft lane-centering during active reverse recovery)
      const wd = costmap.sampleWallDist(s.x, s.y);
      if (wd <= 0.85) {
        cost += 3500 + (0.85 - wd) * 1800;
        hadCollision = true;
      } else {
        const sc = costmap.sampleSoftCost(s.x, s.y, s.theta);
        cost += effRuleW * sc * (allowReverse ? 0.12 : 0.78);
        if (sc > 38.0 && wd > 1.8) borrowedLane = true;
      }

      // 1b. Non-rail traffic-light stop-line soft barrier (NEVER discounted by allowOncomingBorrow!)
      if (trafficLights && activeStopLines && activeStopLines.length > 0) {
        const stopCost = trafficLights.evaluateStopLinesAtStep(s.x, s.y, s.v, activeStopLines, ruleW);
        if (stopCost > 0) {
          cost += stopCost;
          totalStopLine += stopCost;
        }
      }

      // 2. Dynamic Driving Safety Field (DSF) — zero allocation via this._dsfOut
      const tFuture = (t + 1) * dt;
      const dsf = evaluateDsfAtStep(s.x, s.y, s.theta, s.v, preparedObs, tFuture, safetyScale, this._dsfOut);
      cost += dsf.cost;
      totalPhantom += dsf.phantomHit;
      totalDsf += dsf.dynamicRisk;
      if (dsf.hardCollision) hadCollision = true;

      // 3. Curvature-aware speed preference (reverse target when tracking a Hybrid A* reverse cusp)
      if (allowReverse) {
        const revErr = s.v - -1.6;
        cost += revErr * revErr * 1.4;
        if (s.v > 0.15) cost += 26.0 + s.v * 18.0;
        if (s.v < -2.0) cost += (Math.abs(s.v) - 2.0) * 32.0;
      } else {
        const curv = Math.abs(Math.tan(s.delta)) / s.wheelbase;
        const vCurvMax = Math.sqrt(maxLatAccel / Math.max(curv, 0.01));
        const vRef = Math.min(targetSpeed, vCurvMax);
        if (s.v > vRef) {
          const overspeed = s.v - vRef;
          cost += overspeed * overspeed * 14.0;
        } else {
          const underspeed = vRef - Math.max(0, s.v);
          cost += underspeed * 0.85;
        }
        // 4. Reverse forbidden outside Hybrid A* reverse cusp
        if (s.v < -0.05) {
          cost += 48.0 + Math.abs(s.v) * 30.0;
        }
      }

      // 5. Comfort (relaxed during tight Hybrid A* recovery so driver willingly uses full-lock steering)
      const effComfortW = useLocalTarget ? comfortW * 0.22 : comfortW;
      const da = s.a - prevA;
      cost += effComfortW * (0.35 * aCmd * aCmd + 1.35 * da * da + 2.35 * srCmd * srCmd + 0.32 * s.latAcc * s.latAcc);
      if (t === 0) {
        const dsr = srCmd - this.lastSteerRate;
        cost += effComfortW * 3.6 * dsr * dsr;
      }

      // 6. Intermediate mild progress nudge (undirected channel while bypassing a stalled car)
      if ((t & 3) === 3 && t < T - 1) {
        if (useLocalTarget) {
          const ld = Math.hypot(s.x - localTarget.x, s.y - localTarget.y);
          cost += (ld - localStartDist) * 2.2;
        } else {
          const fd =
            allowOncomingBorrow && flowField.sampleUndirectedDist
              ? flowField.sampleUndirectedDist(s.x, s.y)
              : flowField.sampleDist(s.x, s.y);
          cost += (fd - startDist) * 2.2;
        }
      }
    }

    // Terminal progress & alignment
    if (useLocalTarget) {
      const endDist = Math.hypot(s.x - localTarget.x, s.y - localTarget.y);
      cost += (endDist - localStartDist) * 28.0;
      if (localTarget.theta !== undefined) {
        cost += Math.abs(angleDiff(localTarget.theta, s.theta)) * 48.0;
      }
    } else {
      const endDist =
        allowOncomingBorrow && flowField.sampleUndirectedDist
          ? flowField.sampleUndirectedDist(s.x, s.y)
          : flowField.sampleDist(s.x, s.y);
      cost += (endDist - startDist) * 26.0;
      // Terminal goal braking/alignment when close to goal
      const euclidGoal = Math.hypot(s.x - flowField.goalX, s.y - flowField.goalY);
      if (euclidGoal < 9.0) {
        cost += Math.max(0, s.v - 3.5) * 3.0;
      }
    }

    return { cost, totalPhantom, totalDsf, totalStopLine, hadCollision, borrowedLane };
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

    this.shiftWarmStart(planDt);
    const preparedObs = preparePredictedObstacles(allObstacles, patienceRelief, ego, costmap);
    this.seedStructuredCandidates(
      ego,
      flowField,
      costmap,
      preparedObs,
      activeStopLines,
      driverParams,
      allowReverse,
      localTarget,
      allowOncomingBorrow
    );
    this.sampleColoredNoiseCandidates(1.55, 0.28);

    const startDist =
      allowOncomingBorrow && !localTarget && flowField.sampleUndirectedDist
        ? flowField.sampleUndirectedDist(ego.x, ego.y)
        : flowField.sampleDist(ego.x, ego.y);

    let minCost = Infinity;
    let bestIdx = 0;
    let bestInfo = null;
    const stride = this.T + 1;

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
        trafficLights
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
    const lambda = clamp(meanSpread * 0.42, 10, 60);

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
      trafficLights
    );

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
    } else if (activeStopLines && activeStopLines.length > 0 && (ego.v < 1.2 || chosenInfo.totalStopLine > 25)) {
      mode = '红灯排队';
    } else if (this.uAccel[0] < -4.2 && chosenInfo.totalDsf > 220) {
      mode = '紧急避障';
    } else if (chosenInfo.borrowedLane) {
      mode = '借道绕行';
    } else if (chosenInfo.totalPhantom > 18 && this.uAccel[0] < 0.2) {
      mode = '盲区减速';
    } else if (chosenInfo.totalDsf > 55 && ego.v < driverParams.targetSpeed * 0.72) {
      mode = '礼让博弈';
    }

    this.lastBestCost = chosenInfo.cost;
    this.lastSamples = samples;
    this.lastBestTraj = chosenTraj;
    this.lastMode = mode;
    this.lastSteerRate = this.uSteer[0];

    const computeMs = (typeof performance !== 'undefined' ? performance.now() : Date.now()) - t0;
    return {
      accelCmd: this.uAccel[0],
      steerRateCmd: this.uSteer[0],
      bestTrajectory: chosenTraj,
      sampledTrajectories: samples,
      mode,
      computeMs,
      borrowedLane: chosenInfo.borrowedLane,
      phantomActive: chosenInfo.totalPhantom > 18,
    };
  }
}
