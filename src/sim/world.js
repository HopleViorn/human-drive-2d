import { obbIntersect, twoCircleMinDist } from '../core/math.js';
import { DRIVER_PRESETS } from '../core/presets.js';
import { SpatialGrid } from '../core/spatialGrid.js';
import { createScenario } from '../map/scenarios.js';
import { CostMap } from '../map/costmap.js';
import { getCachedFlowField } from '../map/flowfield.js';
import { Vehicle } from './vehicle.js';
import { TrafficManager } from './traffic.js';
import { TrafficLightManager } from './trafficLights.js';
import { AgentController } from '../ai/agentController.js';

export class SimulationWorld {
  constructor(options = {}) {
    this.autoRotateGoal = options.autoRotateGoal !== undefined ? options.autoRotateGoal : false;
    this.presetId = options.presetId || 'balanced';
    this.driverParams = { ...DRIVER_PRESETS[this.presetId], ...(options.driverParams || {}) };
    this.seed = options.seed || 2026;
    this.scenarioId = options.scenarioId || 'five_way';
    this.requestedAgentCount = options.agentCount !== undefined ? options.agentCount : null;

    this.fixedDt = 1 / 60;
    this.planInterval = 4;
    this.frameCount = 0;
    this.simTime = 0;
    this.goalHoldTimer = 0;
    this.goalExitCursor = 0;
    this.userStallSeq = 1;
    this.inspectedAgentId = 'ego';

    this.egoCooldown = 0;
    this.pairCooldowns = new Map();
    this.redLightWaitSet = new Set();
    this.prevRedLightSet = new Set();

    this.loadScenario(this.scenarioId, this.seed, this.requestedAgentCount);
  }

  computePlanInterval(totalAgents) {
    return totalAgents > 24 ? 5 : 4;
  }

  loadScenario(scenarioId, seed = this.seed, agentCountOverride = null) {
    this.scenarioId = scenarioId;
    this.seed = seed;
    this.scenario = createScenario(scenarioId);
    this.costmap = new CostMap(this.scenario);

    const desiredTotal = agentCountOverride !== null
      ? Math.max(1, Math.min(this.scenario.maxAgentCount || 16, agentCountOverride))
      : this.scenario.defaultAgentCount || 6;
    this.planInterval = this.computePlanInterval(desiredTotal);

    this.stalledCars = (this.scenario.stalledCars || []).map((c) => new Vehicle({
      id: c.id,
      x: c.x,
      y: c.y,
      theta: c.theta || 0,
      v: 0,
      length: c.length || 4.4,
      width: c.width || 1.95,
      color: '#f59e0b',
      isStalled: true,
      maxTrail: 1,
    }));

    const egoVeh = new Vehicle({
      id: 'ego',
      x: this.scenario.egoStart.x,
      y: this.scenario.egoStart.y,
      theta: this.scenario.egoStart.theta,
      v: 2.2,
      color: '#38bdf8',
      isEgo: true,
      maxTrail: 260,
    });

    const goalRadius = this.scenario.goal.radius || 4.5;
    this.egoController = new AgentController({
      vehicle: egoVeh,
      isEgo: true,
      presetId: this.presetId,
      driverParams: this.driverParams,
      seed: this.seed,
      planSlot: 0,
      costmap: this.costmap,
      goal: { x: this.scenario.goal.x, y: this.scenario.goal.y, radius: goalRadius },
      flowField: getCachedFlowField(this.costmap, this.scenario.goal.x, this.scenario.goal.y, goalRadius),
      initialVehicles: [],
      stalledCars: this.stalledCars,
    });

    this.trafficManager = new TrafficManager(this.scenario, this.costmap, this.seed);
    this.trafficLights = new TrafficLightManager(this.scenario);
    this.spatialGrid = new SpatialGrid(this.costmap.worldWidth, this.costmap.worldHeight, 16, Math.max(64, desiredTotal + 32));
    this._queryBuf = [];
    this.trafficManager.seedInitial(this.egoController, this.stalledCars, desiredTotal - 1, this.planInterval);
    this.trafficManager.reassignPlanSlots(this.planInterval);

    // Ensure Ego gets an initial perception snapshot that sees the newly spawned fleet
    this.egoController.lastPerception = this.egoController.perception.update(
      0,
      this.fixedDt,
      this.egoController.vehicle,
      this.getAllVehicles(),
      this.stalledCars,
      this.egoController.driverParams
    );

    this.inspectedAgentId = 'ego';
    this.frameCount = 0;
    this.simTime = 0;
    this.goalHoldTimer = 0;
    this.goalExitCursor = 0;
    this.egoCooldown = 0;
    this.pairCooldowns.clear();
    this.redLightWaitSet.clear();
    this.prevRedLightSet.clear();

    this.stats = {
      elapsedSec: 0,
      collisions: 0,
      allAgentCollisions: 0,
      wallContacts: 0,
      goalsReached: 0,
      goalReached: false,
      npcTripsCompleted: 0,
      redLightStops: 0,
      wrongWayFrames: 0,
      movingFrames: 0,
      fleetWrongWayPct: 0,
      totalAgents: 1 + this.trafficManager.agents.length,
      maxJerk: 0,
      planCount: 0,
      totalPlanMs: 0,
      avgPlanMs: 0,
      lastPlanMs: 0,
      totalFramePlanMs: 0,
      framePlanMs: 0,
      mode: 'MPPI 巡航',
      laneBorrowDetected: false,
      minCornerSpeed: Infinity,
      phantomTriggers: 0,
      hybridTriggers: 0,
      distToGoal: Math.hypot(
        this.ego.x - this.egoFlowField.goalX,
        this.ego.y - this.egoFlowField.goalY
      ),
    };
  }

  // Backward-compatible property getters so existing UI/tests work smoothly
  get ego() {
    return this.egoController.vehicle;
  }
  get egoFlowField() {
    return this.egoController.flowField;
  }
  get mppi() {
    return this.egoController.mppi;
  }
  get perception() {
    return this.egoController.perception;
  }
  get lastPerception() {
    return this.egoController.lastPerception;
  }
  get hybridPath() {
    return this.egoController.hybridPath;
  }

  getAllAgents() {
    return [this.egoController, ...this.trafficManager.agents];
  }

  getAllVehicles() {
    const out = [this.egoController.vehicle];
    for (let i = 0; i < this.trafficManager.agents.length; i++) {
      out.push(this.trafficManager.agents[i].vehicle);
    }
    return out;
  }

  getInspectedAgent() {
    if (this.inspectedAgentId === 'ego') return this.egoController;
    const found = this.trafficManager.agents.find((a) => a.vehicle.id === this.inspectedAgentId);
    if (found) return found;
    this.inspectedAgentId = 'ego';
    return this.egoController;
  }

  setInspectedAgent(id) {
    if (id === 'ego' || this.trafficManager.agents.some((a) => a.vehicle.id === id)) {
      this.inspectedAgentId = id;
      return true;
    }
    return false;
  }

  findAnyAgentAt(x, y, maxDist = 3.6) {
    let best = null;
    let bestD = maxDist;
    const all = this.getAllAgents();
    for (let i = 0; i < all.length; i++) {
      const v = all[i].vehicle;
      const d = Math.hypot(x - v.x, y - v.y);
      if (d < bestD) {
        bestD = d;
        best = all[i];
      }
    }
    return best;
  }

  setAgentCount(totalCount) {
    const clamped = Math.max(1, Math.min(this.scenario.maxAgentCount || 20, Math.round(totalCount)));
    this.planInterval = this.computePlanInterval(clamped);
    this.egoController.planSlot = 0;
    this.trafficManager.setTargetCount(clamped - 1, this.egoController, this.stalledCars, this.simTime, this.planInterval);
    this.trafficManager.reassignPlanSlots(this.planInterval);
    this.stats.totalAgents = 1 + this.trafficManager.agents.length;
    return this.stats.totalAgents;
  }

  applyPreset(presetId) {
    if (!DRIVER_PRESETS[presetId]) return;
    this.presetId = presetId;
    this.driverParams = { ...DRIVER_PRESETS[presetId] };
    this.egoController.presetId = presetId;
    this.egoController.driverParams = { ...DRIVER_PRESETS[presetId] };
  }

  setParam(key, value) {
    const v = Number(value);
    this.driverParams[key] = v;
    this.egoController.driverParams[key] = v;
    if (key === 'ruleWeight') {
      this.setFleetLawfulness(v);
    }
  }

  setTrafficLightsEnabled(enabled) {
    this.trafficLights.setEnabled(enabled);
    if (!enabled) {
      this.redLightWaitSet.clear();
      this.prevRedLightSet.clear();
      for (const a of this.getAllAgents()) {
        a.waitingAtRedLight = false;
        a.activeStopLines = [];
      }
    }
  }

  setFleetLawfulness(ruleWeight) {
    const base = DRIVER_PRESETS[this.presetId]?.ruleWeight || 1.15;
    const scale = Math.max(0.1, Number(ruleWeight) / base);
    this.driverParams.ruleWeight = Number(ruleWeight);
    this.egoController.driverParams.ruleWeight = Number(ruleWeight);
    for (let i = 0; i < this.trafficManager.agents.length; i++) {
      const a = this.trafficManager.agents[i];
      a.driverParams.ruleWeight = Math.max(0.1, Math.min(2.4, a.baseRuleWeight * scale));
    }
  }

  setGoal(x, y, radius = 4.5) {
    const ok = this.egoController.setGoal(this.costmap, x, y, radius, this.simTime, -1, true);
    if (!ok) return false;
    this.scenario.goal = { x: this.egoController.goal.x, y: this.egoController.goal.y, radius };
    this.stats.goalReached = false;
    this.goalHoldTimer = 0;
    return true;
  }

  addStalledCar(x, y, theta = this.ego.theta) {
    const snapped = this.costmap.getNearestWalkable(x, y, 4);
    if (!snapped) return null;
    if (Math.hypot(snapped.x - this.ego.x, snapped.y - this.ego.y) < 3.5) return null;
    const car = new Vehicle({
      id: `user-stall-${this.userStallSeq++}`,
      x: snapped.x,
      y: snapped.y,
      theta,
      v: 0,
      length: 4.4,
      width: 1.95,
      color: '#f59e0b',
      isStalled: true,
      maxTrail: 1,
    });
    this.stalledCars.push(car);
    return car;
  }

  moveStalledCar(id, x, y) {
    const car = this.stalledCars.find((c) => c.id === id);
    if (!car) return false;
    const snapped = this.costmap.getNearestWalkable(x, y, 3);
    if (!snapped) return false;
    car.x = snapped.x;
    car.y = snapped.y;
    return true;
  }

  removeStalledCar(id) {
    const idx = this.stalledCars.findIndex((c) => c.id === id);
    if (idx < 0) return false;
    this.stalledCars.splice(idx, 1);
    return true;
  }

  findStalledCarAt(x, y, maxDist = 3.0) {
    let best = null;
    let bestD = maxDist;
    for (let i = 0; i < this.stalledCars.length; i++) {
      const c = this.stalledCars[i];
      const d = Math.hypot(x - c.x, y - c.y);
      if (d < bestD) {
        bestD = d;
        best = c;
      }
    }
    return best;
  }

  checkCollisions(allVehicles, dt) {
    if (this.egoCooldown > 0) this.egoCooldown -= dt;
    for (const [k, cd] of this.pairCooldowns) {
      if (cd - dt <= 0) this.pairCooldowns.delete(k);
      else this.pairCooldowns.set(k, cd - dt);
    }

    // 1. Ego vs stalled + curb
    if (this.egoCooldown <= 0) {
      let egoHit = false;
      for (let i = 0; i < this.stalledCars.length; i++) {
        if (obbIntersect(this.ego, this.stalledCars[i])) {
          egoHit = true;
          this.stats.collisions++;
          this.stats.allAgentCollisions++;
          this.egoCooldown = 1.0;
          break;
        }
      }
      if (!egoHit && this.costmap.sampleWallDist(this.ego.x, this.ego.y) < 0.55) {
        this.stats.wallContacts++;
        this.stats.collisions++;
        this.stats.allAgentCollisions++;
        this.egoCooldown = 1.0;
      }
    }

    // 2. Pairwise OBB check across ALL active agents via SpatialGrid
    this.spatialGrid.rebuild(allVehicles);
    for (let i = 0; i < allVehicles.length; i++) {
      const a = allVehicles[i];
      const nearby = this.spatialGrid.queryRadius(a.x, a.y, 5.5, this._queryBuf);
      for (let j = 0; j < nearby.length; j++) {
        const b = nearby[j];
        if (!(a.id < b.id)) continue;
        const dx = a.x - b.x;
        const dy = a.y - b.y;
        if (dx * dx + dy * dy > 26) continue;
        const key = `${a.id}|${b.id}`;
        if (this.pairCooldowns.has(key)) continue;
        if (obbIntersect(a, b)) {
          this.pairCooldowns.set(key, 1.2);
          this.stats.allAgentCollisions++;
          if (a.isEgo || b.isEgo) {
            this.stats.collisions++;
            this.egoCooldown = 1.0;
          }
        }
      }
    }
  }

  step() {
    const dt = this.fixedDt;
    this.simTime += dt;
    this.stats.elapsedSec = this.simTime;

    // 1. Maintain unified background agent roster (arrivals, respawns, recycling)
    this.trafficManager.maintainRoster(dt, this.simTime, this.egoController, this.stalledCars, this.planInterval);
    this.stats.npcTripsCompleted = this.trafficManager.tripsCompleted;

    const allAgents = this.getAllAgents();
    const allVehicles = allAgents.map((a) => a.vehicle);
    this.spatialGrid.rebuild(allVehicles);
    this.stats.totalAgents = allAgents.length;

    // 2. Check Ego goal arrival
    const distGoal = Math.hypot(
      this.ego.x - this.egoFlowField.goalX,
      this.ego.y - this.egoFlowField.goalY
    );
    this.stats.distToGoal = distGoal;
    const goalRadius = this.scenario.goal.radius || 4.5;
    if (distGoal <= goalRadius) {
      if (!this.stats.goalReached) {
        this.stats.goalReached = true;
        this.stats.goalsReached++;
      }
      if (this.autoRotateGoal && this.scenario.exitPoints && this.scenario.exitPoints.length > 1) {
        this.goalHoldTimer += dt;
        if (this.goalHoldTimer > 1.8) {
          this.pickNextExitGoal();
        }
      }
    }

    // 2b. Multi-car red-light queue propagation (3 fast passes so queues stay coherent)
    if (this.trafficLights && this.trafficLights.enabled) {
      const nextRedSet = new Set();
      for (let i = 0; i < allAgents.length; i++) {
        const a = allAgents[i];
        const v = a.vehicle;
        if (v.v < 2.2 && a.driverParams.ruleWeight >= 0.65) {
          const sls = this.trafficLights.getActiveStopLinesForAgent(v, this.simTime);
          if (sls.some((sl) => sl.color === 'red' && sl.s0 > -13.0)) {
            nextRedSet.add(v.id);
          }
        }
      }
      for (let pass = 0; pass < 2; pass++) {
        for (let i = 0; i < allAgents.length; i++) {
          const a = allAgents[i];
          const v = a.vehicle;
          if (nextRedSet.has(v.id) || v.v >= 2.2 || a.driverParams.ruleWeight < 0.65) continue;
          const fx = Math.cos(v.theta);
          const fy = Math.sin(v.theta);
          const nearby = this.spatialGrid.queryRadius(v.x, v.y, 13.0, this._queryBuf);
          for (let j = 0; j < nearby.length; j++) {
            const ov = nearby[j];
            if (ov.id === v.id || !nextRedSet.has(ov.id)) continue;
            const dx = ov.x - v.x;
            const dy = ov.y - v.y;
            const along = dx * fx + dy * fy;
            const lat = Math.abs(-dx * fy + dy * fx);
            const headingDot = fx * Math.cos(ov.theta) + fy * Math.sin(ov.theta);
            if (along >= 1.5 && along <= 12.0 && lat < 2.15 && headingDot > 0.65) {
              nextRedSet.add(v.id);
              break;
            }
          }
        }
      }
      for (let i = 0; i < allAgents.length; i++) {
        const a = allAgents[i];
        const id = a.vehicle.id;
        if (nextRedSet.has(id)) {
          a.waitingAtRedLight = true;
          this.redLightWaitSet.add(id);
          if (!this.prevRedLightSet.has(id)) {
            this.stats.redLightStops++;
            this.prevRedLightSet.add(id);
          }
        } else {
          a.waitingAtRedLight = false;
          this.redLightWaitSet.delete(id);
          this.prevRedLightSet.delete(id);
        }
      }
    }

    // 3. Staggered unified planning across ALL agents (identical stack!)
    const slot = this.frameCount % this.planInterval;
    const planDt = dt * this.planInterval;
    const inspectedId = this.getInspectedAgent().vehicle.id;
    let framePlanMs = 0;

    for (let i = 0; i < allAgents.length; i++) {
      const agent = allAgents[i];
      if (agent.planSlot !== slot) continue;

      const isEgoHold = agent.isEgo && this.stats.goalReached && distGoal <= goalRadius + 0.8;
      const res = agent.planStep(this.simTime, planDt, this.costmap, allVehicles, this.stalledCars, {
        holdAtGoal: isEgoHold,
        exportSamples: agent.vehicle.id === inspectedId,
        trafficLights: this.trafficLights,
        redLightWaitSet: this.redLightWaitSet,
        spatialGrid: this.spatialGrid,
      });

      if (this.trafficLights && this.trafficLights.enabled && this.redLightWaitSet.has(agent.vehicle.id)) {
        agent.waitingAtRedLight = true;
      } else if (agent.waitingAtRedLight) {
        if (!this.prevRedLightSet.has(agent.vehicle.id)) {
          this.stats.redLightStops++;
          this.prevRedLightSet.add(agent.vehicle.id);
        }
        this.redLightWaitSet.add(agent.vehicle.id);
      } else {
        this.redLightWaitSet.delete(agent.vehicle.id);
        this.prevRedLightSet.delete(agent.vehicle.id);
      }

      if (res.computeMs > 0) {
        framePlanMs += res.computeMs;
        this.stats.planCount++;
        this.stats.totalPlanMs += res.computeMs;
        this.stats.avgPlanMs = this.stats.totalPlanMs / this.stats.planCount;
      }

      if (agent.isEgo) {
        this.stats.mode = agent.mode;
        this.stats.lastPlanMs = agent.lastPlanMs;
        if (res.phantomActive) this.stats.phantomTriggers++;
      }
    }

    this.stats.totalFramePlanMs += framePlanMs;
    this.stats.framePlanMs = this.stats.totalFramePlanMs / (this.frameCount + 1);
    this.stats.hybridTriggers = this.egoController.hybridTriggers;

    // 4. Step 60Hz kinematics + unified AEB safety shield for ALL agents
    for (let i = 0; i < allAgents.length; i++) {
      const wrongWay = allAgents[i].physicsStep(dt, this.costmap, allVehicles, this.stalledCars, this.spatialGrid);
      if (Math.abs(allAgents[i].vehicle.v) > 1.0) {
        this.stats.movingFrames++;
        if (wrongWay) this.stats.wrongWayFrames++;
      }
      if (allAgents[i].isEgo) {
        this.stats.mode = allAgents[i].mode;
        if (wrongWay && Math.abs(this.ego.v) > 1.0) {
          this.stats.laneBorrowDetected = true;
        }
      }
    }
    this.stats.fleetWrongWayPct =
      this.stats.movingFrames > 0
        ? (this.stats.wrongWayFrames / this.stats.movingFrames) * 100
        : 0;

    // 5. Track blind-corner approach speed & max jerk for Ego
    const cz = this.scenario.cornerCheckZone;
    if (cz && this.ego.x >= cz.x1 && this.ego.x <= cz.x2 && this.ego.y >= cz.y1 && this.ego.y <= cz.y2) {
      if (this.ego.v < this.stats.minCornerSpeed) {
        this.stats.minCornerSpeed = this.ego.v;
      }
    }
    const absJerk = Math.abs(this.ego.jerk);
    if (this.simTime > 0.4 && absJerk > this.stats.maxJerk) {
      this.stats.maxJerk = absJerk;
    }

    // 6. Exact OBB SAT collision accounting (Ego + all pairwise agent encounters)
    this.checkCollisions(allVehicles, dt);

    this.frameCount++;
  }

  pickNextExitGoal() {
    const exits = this.scenario.exitPoints;
    if (!exits || exits.length < 2) return;
    const minDist = this.scenario.networkNodes
      ? Math.max(52, Math.min(this.costmap.worldWidth, this.costmap.worldHeight) * 0.35)
      : 32;
    const fx = Math.cos(this.ego.theta);
    const fy = Math.sin(this.ego.theta);
    const goalRadius = this.scenario.networkNodes ? 5.0 : 4.8;
    let chosen = null;

    for (let attempt = 0; attempt < exits.length; attempt++) {
      const idx = (this.goalExitCursor + 1 + attempt) % exits.length;
      const cand = exits[idx];
      if (Math.hypot(cand.x - this.ego.x, cand.y - this.ego.y) <= minDist) continue;
      const ff = getCachedFlowField(this.costmap, cand.x, cand.y, goalRadius);
      const g = ff.sampleGradient(this.ego.x, this.ego.y);
      if (g.x * fx + g.y * fy > 0.35) {
        this.goalExitCursor = idx;
        chosen = cand;
        break;
      }
    }
    if (!chosen) {
      for (let attempt = 0; attempt < exits.length; attempt++) {
        this.goalExitCursor = (this.goalExitCursor + 1) % exits.length;
        const cand = exits[this.goalExitCursor];
        if (Math.hypot(cand.x - this.ego.x, cand.y - this.ego.y) > minDist) {
          chosen = cand;
          break;
        }
      }
    }
    if (!chosen) chosen = exits[(this.goalExitCursor + 1) % exits.length];
    this.setGoal(chosen.x, chosen.y, goalRadius);
  }

  getClearanceToNearestObstacle() {
    let minD = Infinity;
    const all = [...this.trafficManager.npcs, ...this.stalledCars];
    for (let i = 0; i < all.length; i++) {
      const d = twoCircleMinDist(this.ego, all[i]);
      if (d < minD) minD = d;
    }
    return minD;
  }
}
