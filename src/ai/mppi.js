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
  }

  shiftWarmStart() {
    for (let t = 0; t < this.T - 1; t++) {
      this.uAccel[t] = this.uAccel[t + 1];
      this.uSteer[t] = this.uSteer[t + 1];
    }
    this.uAccel[this.T - 1] *= 0.5;
    this.uSteer[this.T - 1] *= 0.3;
  }

  seedStructuredCandidates(ego, allowReverse, localTarget = null) {
    const egoDelta = ego.delta;
    let guidedSeed = { a: -0.8, targetDelta: -0.58 };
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
      guidedSeed = { a: allowReverse ? -1.7 : 2.0, targetDelta: guidedDelta };
    }

    const specs = [
      { a: 0.9, targetDelta: egoDelta },        // 0: keep heading cruise
      { a: -2.0, targetDelta: egoDelta },       // 1: gentle brake
      { a: -5.8, targetDelta: egoDelta * 0.5 }, // 2: hard brake
      { a: 1.4, targetDelta: 0.0 },             // 3: straighten & accelerate
      { a: 0.4, targetDelta: -0.22 },           // 4: gentle left
      { a: 0.4, targetDelta: 0.22 },            // 5: gentle right
      { a: 0.0, targetDelta: -0.44 },           // 6: medium left
      { a: 0.0, targetDelta: 0.44 },            // 7: medium right
      guidedSeed,                               // 8: sharp left OR guided Hybrid A* recovery arc
      { a: allowReverse ? -1.6 : -0.8, targetDelta: allowReverse ? -0.54 : 0.58 },   // 9: rev left or sharp right
      { a: allowReverse ? -1.6 : -3.2, targetDelta: allowReverse ? 0.0 : -0.45 },    // 10: rev straight or brake+left
      { a: allowReverse ? -1.6 : -7.0, targetDelta: allowReverse ? 0.54 : 0.0 },     // 11: rev right or straight stop
    ];

    for (let k = 0; k < this.seedCount; k++) {
      const spec = specs[k];
      const base = k * this.T;
      let curDelta = egoDelta;
      for (let t = 0; t < this.T; t++) {
        this.candAccel[base + t] = spec.a;
        const sr = clamp((spec.targetDelta - curDelta) / 0.36, -VEHICLE_PARAMS.maxSteerRate, VEHICLE_PARAMS.maxSteerRate);
        this.candSteer[base + t] = sr;
        curDelta = clamp(curDelta + sr * this.dt, -VEHICLE_PARAMS.maxSteer, VEHICLE_PARAMS.maxSteer);
      }
    }
  }

  sampleColoredNoiseCandidates(sigmaA, sigmaS) {
    const { K, T, seedCount, arAlpha } = this;
    const scale = Math.sqrt(1 - arAlpha * arAlpha);
    for (let k = seedCount; k < K; k++) {
      const base = k * T;
      let ea = 0;
      let es = 0;
      const spreadScale = k > K - 18 ? 1.55 : 1.0; // wider exploratory tail
      for (let t = 0; t < T; t++) {
        ea = arAlpha * ea + randn(this.rng) * scale;
        es = arAlpha * es + randn(this.rng) * scale;
        this.candAccel[base + t] = clamp(this.uAccel[t] + ea * sigmaA * spreadScale, VEHICLE_PARAMS.maxBrake, VEHICLE_PARAMS.maxAccel);
        this.candSteer[base + t] = clamp(this.uSteer[t] + es * sigmaS * spreadScale, -VEHICLE_PARAMS.maxSteerRate, VEHICLE_PARAMS.maxSteerRate);
      }
    }
  }

  evaluateSequence(ego, accelArr, steerArr, offset, flowField, costmap, preparedObs, driverParams, outX, outY, outOffset, startDist, allowReverse, localTarget, patienceRelief = 0, activeStopLines = null, stalledAhead = false, trafficLights = null) {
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

    const effRuleW = stalledAhead
      ? ruleW * clamp(0.14 - 0.05 * patienceRelief, 0.08, 0.16)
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
        cost += effRuleW * sc * (allowReverse ? 0.12 : 0.42);
        if (sc > 24.0 && wd > 1.8) borrowedLane = true;
      }

      // 1b. Non-rail traffic-light stop-line soft barrier (NEVER discounted by stalledAhead!)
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
      cost += effComfortW * (0.35 * aCmd * aCmd + 1.35 * da * da + 1.65 * srCmd * srCmd + 0.32 * s.latAcc * s.latAcc);

      // 6. Intermediate mild progress nudge (undirected channel while bypassing a stalled car)
      if ((t & 3) === 3 && t < T - 1) {
        if (useLocalTarget) {
          const ld = Math.hypot(s.x - localTarget.x, s.y - localTarget.y);
          cost += (ld - localStartDist) * 2.2;
        } else {
          const fd =
            stalledAhead && flowField.sampleUndirectedDist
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
        stalledAhead && flowField.sampleUndirectedDist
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
    const trafficLights = opts.trafficLights || null;

    this.shiftWarmStart();
    this.seedStructuredCandidates(ego, allowReverse, localTarget);
    this.sampleColoredNoiseCandidates(2.1, 0.56);

    const preparedObs = preparePredictedObstacles(allObstacles, patienceRelief, ego, costmap);
    const startDist =
      stalledAhead && !localTarget && flowField.sampleUndirectedDist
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
        stalledAhead,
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
      stalledAhead,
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
