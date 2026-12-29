import {
  distSq, getVehicleEnvelopeRadius, vehicleCircleMinDist, vehicleObbCircleIntersect,
  vehicleObbIntersect, vehicleTouchesWall,
} from '../core/math.js';
import { DRIVER_PRESETS, getVehicleType, RULE_GEOMETRY } from '../core/presets.js';
import { SpatialGrid } from '../core/spatialGrid.js';
import { createScenario } from '../map/scenarios.js';
import { CostMap } from '../map/costmap.js';
import { getCachedFlowField } from '../map/flowfield.js';
import { MAX_PEDESTRIANS } from '../parallel/protocol.js';
import { PedestrianManager } from '../ped/pedestrianManager.js';
import { Vehicle } from './vehicle.js';
import { TrafficManager } from './traffic.js';
import { TrafficLightManager } from './trafficLights.js';
import { LaneDisciplineMonitor } from './laneDisciplineMetrics.js';
import { StuckVehicleMonitor } from './stuckMetrics.js';
import { AgentController } from '../ai/agentController.js';
import { buildRoadGraph } from '../nav/roadGraph.js';
import { TrafficStateEstimator } from '../nav/trafficState.js';
import { CorridorFlowFieldCache } from '../nav/corridorFlowField.js';
import { planTbtRoute } from '../nav/tbtRouter.js';

export class SimulationWorld {
  constructor(options = {}) {
    this.autoRotateGoal = options.autoRotateGoal !== undefined ? options.autoRotateGoal : false;
    this.presetId = options.presetId || 'balanced';
    this.driverParams = { ...DRIVER_PRESETS[this.presetId], ...(options.driverParams || {}) };
    this.seed = options.seed || 2026;
    this.scenarioId = options.scenarioId || 'five_way';
    this.requestedAgentCount = options.agentCount !== undefined ? options.agentCount : null;
    this.requestedPedestrianCount = options.pedestrianCount !== undefined ? options.pedestrianCount : null;
    this.congestionAware = options.congestionAware !== undefined ? Boolean(options.congestionAware) : true;
    this.egoVehicleType = getVehicleType(options.egoVehicleType).key;
    this.heavyKeepRightEnabled = options.heavyKeepRightEnabled !== false;
    this.mixedFleetEnabled = options.mixedFleetEnabled !== false;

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
    this._prevRedStopIds = new Set();

    this.loadScenario(this.scenarioId, this.seed, this.requestedAgentCount, this.requestedPedestrianCount);
  }

  computePlanInterval(totalAgents) {
    return totalAgents > 24 ? 5 : 4;
  }

  loadScenario(scenarioId, seed = this.seed, agentCountOverride = null, pedCountOverride = null) {
    this.scenarioId = scenarioId;
    this.seed = seed;
    this.scenario = createScenario(scenarioId);
    this.costmap = new CostMap(this.scenario);
    this.roadGraph = buildRoadGraph(this.scenario, this.costmap);
    this.corridorCache = this.roadGraph.enabled ? new CorridorFlowFieldCache(384) : null;
    this.trafficState = this.roadGraph.enabled ? new TrafficStateEstimator(this.roadGraph, { useSharedBuffer: false }) : null;
    if (this.trafficState) {
      this.trafficState.setCongestionAware(this.congestionAware);
    }

    const desiredTotal = agentCountOverride !== null
      ? Math.max(1, Math.min(this.scenario.maxAgentCount || 16, agentCountOverride))
      : this.scenario.defaultAgentCount || 6;
    this.planInterval = this.computePlanInterval(desiredTotal);

    this.stalledCars = (this.scenario.stalledCars || []).map((c) => new Vehicle({
      id: c.id,
      x: c.x,
      y: c.y,
      theta: c.theta || 0,
      level: c.level || 0,
      z: c.z !== undefined ? c.z : this.costmap.sampleElevation(c.x, c.y, c.level || 0),
      v: 0,
      vehicleType: c.vehicleType ?? c.vehicleTypeId,
      trailerTheta: c.trailerTheta,
      length: c.length,
      width: c.width ?? (getVehicleType(c.vehicleType ?? c.vehicleTypeId).typeId === 0 ? 1.95 : undefined),
      color: '#f59e0b',
      isStalled: true,
      maxTrail: 1,
    }));

    const egoStartLv = this.scenario.egoStart.level || 0;
    const egoStartZ = this.costmap.sampleElevation(this.scenario.egoStart.x, this.scenario.egoStart.y, egoStartLv);
    const egoVeh = new Vehicle({
      id: 'ego',
      vehicleType: this.egoVehicleType,
      x: this.scenario.egoStart.x,
      y: this.scenario.egoStart.y,
      theta: this.scenario.egoStart.theta,
      level: egoStartLv,
      z: egoStartZ,
      v: this.costmap.hasRoadHierarchy && egoStartLv > 0 ? 8.5 : 2.2,
      color: '#38bdf8',
      isEgo: true,
      maxTrail: 260,
    });

    const goalRadius = this.scenario.goal.radius || 4.5;
    const goalLevel = this.scenario.goal.level || 0;
    this.egoController = new AgentController({
      vehicle: egoVeh,
      isEgo: true,
      presetId: this.presetId,
      driverParams: this.driverParams,
      seed: this.seed,
      planSlot: 0,
      costmap: this.costmap,
      goal: { x: this.scenario.goal.x, y: this.scenario.goal.y, radius: goalRadius, level: goalLevel },
      flowField: this.roadGraph.enabled ? null : getCachedFlowField(this.costmap, this.scenario.goal.x, this.scenario.goal.y, goalRadius, goalLevel),
      roadGraph: this.roadGraph,
      corridorCache: this.corridorCache,
      edgeTravelTime: this.trafficState?.edgeTravelTime || null,
      simTime: 0,
      initialVehicles: [],
      stalledCars: this.stalledCars,
    });

    this.trafficManager = new TrafficManager(this.scenario, this.costmap, this.seed, {
      roadGraph: this.roadGraph,
      corridorCache: this.corridorCache,
      trafficState: this.trafficState,
      mixedFleetEnabled: this.mixedFleetEnabled,
      heavyKeepRightEnabled: this.heavyKeepRightEnabled,
    });
    this.trafficLights = new TrafficLightManager(this.scenario);
    this.spatialGrid = new SpatialGrid(this.costmap.worldWidth, this.costmap.worldHeight, 16, Math.max(64, desiredTotal + 32));
    this.pedSpatialGrid = new SpatialGrid(this.costmap.worldWidth, this.costmap.worldHeight, 16, MAX_PEDESTRIANS);
    this._queryBuf = [];
    this._pedQueryBuf = [];
    this.pedestrianManager = new PedestrianManager(this.scenario, this.seed, pedCountOverride);
    this.pedSpatialGrid.rebuild(this.pedestrianManager.pedestrians, this.pedestrianManager.pedestrians.length);
    this.trafficManager.seedInitial(this.egoController, this.stalledCars, desiredTotal - 1, this.planInterval);
    this.trafficManager.reassignPlanSlots(this.planInterval);

    // Ensure Ego gets an initial perception snapshot that sees the newly spawned fleet
    this.egoController.lastPerception = this.egoController.perception.update(
      0,
      this.fixedDt,
      this.egoController.vehicle,
      this.getAllVehicles(),
      this.stalledCars,
      this.egoController.driverParams,
      this.trafficLights,
      this.spatialGrid,
      this.pedestrianManager.pedestrians,
      this.pedSpatialGrid
    );

    this.inspectedAgentId = 'ego';
    this.frameCount = 0;
    this.simTime = 0;
    this.goalHoldTimer = 0;
    this.goalExitCursor = 0;
    this.egoCooldown = 0;
    this.pairCooldowns.clear();
    this._prevRedStopIds.clear();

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
      totalPedestrians: this.pedestrianManager.pedestrians.length,
      pedestrianCollisions: 0,
      pedCrossingsCompleted: 0,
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
  get pedestrians() {
    return this.pedestrianManager ? this.pedestrianManager.pedestrians : [];
  }
  get edgeSpeedRatio() {
    return this.trafficState ? this.trafficState.edgeSpeedRatio : null;
  }

  setCongestionAware(enabled) {
    this.congestionAware = Boolean(enabled);
    if (this.trafficState) {
      this.trafficState.setCongestionAware(this.congestionAware);
    }
  }

  setEgoVehicleType(keyOrId) {
    const key = getVehicleType(keyOrId).key;
    if (this.egoController.setVehicleType(key)) this.spatialGrid.rebuild(this.getAllVehicles());
    this.egoVehicleType = key;
    return key;
  }

  setHeavyKeepRightEnabled(enabled) {
    this.heavyKeepRightEnabled = Boolean(enabled);
    this.trafficManager.heavyKeepRightEnabled = this.heavyKeepRightEnabled;
    return this.heavyKeepRightEnabled;
  }

  setPedestrianCount(count) {
    if (!this.pedestrianManager) return 0;
    const n = this.pedestrianManager.setTargetCount(count);
    this.pedSpatialGrid.rebuild(this.pedestrianManager.pedestrians, n);
    this.stats.totalPedestrians = n;
    return n;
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
    let bestLv = -1;
    const all = this.getAllAgents();
    for (let i = 0; i < all.length; i++) {
      const v = all[i].vehicle;
      const d = Math.hypot(x - v.x, y - v.y);
      const lv = v.level || 0;
      if (d < maxDist && (lv > bestLv || (lv === bestLv && d < bestD))) {
        bestD = d;
        bestLv = lv;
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
    this.egoController.baseRuleWeight = this.driverParams.ruleWeight;
    this.egoController.baseSvo = this.driverParams.svo;
  }

  setParam(key, value) {
    const v = Number(value);
    this.driverParams[key] = v;
    this.egoController.driverParams[key] = v;
    if (key === 'ruleWeight') {
      this.setFleetLawfulness(v);
    } else if (key === 'svo') {
      this.setFleetSvo(v);
    }
  }

  setTrafficLightsEnabled(enabled) {
    this.trafficLights.setEnabled(enabled);
    if (this.trafficState) {
      this.trafficState.setTrafficLightsEnabled(enabled);
    }
    if (!enabled) {
      this._prevRedStopIds.clear();
      for (const a of this.getAllAgents()) {
        a.waitingAtRedLight = false;
        a.queuedBehindRedLight = false;
        a.waitingInQueue = false;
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

  setFleetSvo(svo) {
    const base = DRIVER_PRESETS[this.presetId]?.svo ?? 0.45;
    const clamped = Math.max(-0.25, Math.min(1.0, Number(svo)));
    const delta = clamped - base;
    this.driverParams.svo = clamped;
    this.egoController.driverParams.svo = clamped;
    for (let i = 0; i < this.trafficManager.agents.length; i++) {
      const a = this.trafficManager.agents[i];
      const baseA = a.baseSvo !== undefined ? a.baseSvo : (a.driverParams.svo ?? 0.45);
      a.driverParams.svo = Math.max(-0.25, Math.min(1.0, baseA + delta));
    }
  }

  setGoal(x, y, radius = 4.5, level = 0) {
    const ok = this.egoController.setGoal(
      this.costmap,
      x,
      y,
      radius,
      this.simTime,
      -1,
      true,
      level,
      this.trafficState?.edgeTravelTime || null
    );
    if (!ok) return false;
    this.scenario.goal = { x: this.egoController.goal.x, y: this.egoController.goal.y, radius, level };
    this.stats.goalReached = false;
    this.goalHoldTimer = 0;
    return true;
  }

  addStalledCar(x, y, theta = this.ego.theta, level = 0, vehicleType = 'car') {
    const snapped = this.costmap.getNearestWalkable(x, y, 4, level);
    if (!snapped) return null;
    const z = this.costmap.sampleElevation(snapped.x, snapped.y, level);
    const spec = getVehicleType(vehicleType);
    const car = new Vehicle({
      id: `user-stall-${this.userStallSeq}`,
      x: snapped.x,
      y: snapped.y,
      theta,
      level,
      z,
      vehicleType: spec.key,
      width: spec.typeId === 0 ? 1.95 : spec.width,
      color: '#f59e0b',
      isStalled: true,
      maxTrail: 1,
    });
    if (Math.abs(this.ego.z - z) < RULE_GEOMETRY.elevationSep &&
        (distSq(car.x, car.y, this.ego.x, this.ego.y) < 3.5 ** 2 || vehicleObbIntersect(car, this.ego))) return null;
    if (vehicleTouchesWall(car, this.costmap)) return null;
    this.userStallSeq++;
    this.stalledCars.push(car);
    return car;
  }

  moveStalledCar(id, x, y) {
    const car = this.stalledCars.find((c) => c.id === id);
    if (!car) return false;
    const lv = car.level || 0;
    const snapped = this.costmap.getNearestWalkable(x, y, 3, lv);
    if (!snapped) return false;
    car.x = snapped.x;
    car.y = snapped.y;
    car.z = this.costmap.sampleElevation(snapped.x, snapped.y, lv);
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

    const elevSep = RULE_GEOMETRY.elevationSep;
    const egoZ = this.ego.z !== undefined ? this.ego.z : (this.ego.level || 0);
    // 1. Ego vs stalled + curb
    if (this.egoCooldown <= 0) {
      let egoHit = false;
      for (let i = 0; i < this.stalledCars.length; i++) {
        const sc = this.stalledCars[i];
        if (Math.abs((sc.z !== undefined ? sc.z : (sc.level || 0)) - egoZ) >= elevSep) continue;
        if (vehicleObbIntersect(this.ego, sc)) {
          egoHit = true;
          this.stats.collisions++;
          this.stats.allAgentCollisions++;
          this.egoCooldown = 1.0;
          break;
        }
      }
      if (!egoHit && vehicleTouchesWall(this.ego, this.costmap)) {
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
      const aZ = a.z ?? a.level ?? 0;
      const aRadius = getVehicleEnvelopeRadius(a);
      const nearby = this.spatialGrid.queryRadius(a.x, a.y, aRadius + this.spatialGrid.maxVehicleEnvelope, this._queryBuf);
      for (let j = 0; j < nearby.length; j++) {
        const b = nearby[j];
        if (!(a.id < b.id)) continue;
        if (Math.abs(aZ - (b.z ?? b.level ?? 0)) >= elevSep) continue;
        if (distSq(a.x, a.y, b.x, b.y) > (aRadius + getVehicleEnvelopeRadius(b)) ** 2) continue;
        const key = `${a.id}|${b.id}`;
        if (this.pairCooldowns.has(key)) continue;
        if (vehicleObbIntersect(a, b)) {
          this.pairCooldowns.set(key, 1.2);
          this.stats.allAgentCollisions++;
          if (a.isEgo || b.isEgo) {
            this.stats.collisions++;
            this.egoCooldown = 1.0;
          }
        }
      }
    }

    // 3. Vehicle (OBB) vs Pedestrian (circle) collision checks (ground level only)
    const peds = this.pedestrianManager ? this.pedestrianManager.pedestrians : [];
    if (peds.length > 0) {
      for (let i = 0; i < allVehicles.length; i++) {
        const v = allVehicles[i];
        if ((v.z !== undefined ? v.z : (v.level || 0)) >= elevSep) continue;
        const nearPeds = this.pedSpatialGrid.queryRadius(v.x, v.y, getVehicleEnvelopeRadius(v) + RULE_GEOMETRY.pedRadius, this._pedQueryBuf);
        for (let j = 0; j < nearPeds.length; j++) {
          const p = nearPeds[j];
          const key = `${v.id}|${p.id}`;
          if (this.pairCooldowns.has(key)) continue;
          if (vehicleObbCircleIntersect(v, p.x, p.y, p.radius)) {
            this.pairCooldowns.set(key, 1.2);
            this.stats.pedestrianCollisions++;
            if (v.isEgo && this.egoCooldown <= 0) {
              this.stats.collisions++;
              this.egoCooldown = 1.0;
            }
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
    if (this.trafficState && this.frameCount % 30 === 0) {
      this.trafficState.update(allVehicles, this.stalledCars, 0.5, this.simTime, {
        trafficLights: this.trafficLights,
        agents: allAgents,
      });
    }
    this.spatialGrid.rebuild(allVehicles);
    this.pedestrianManager.step(dt, this.simTime, allVehicles, this.stalledCars, this.trafficLights, this.spatialGrid);
    const allPeds = this.pedestrianManager.pedestrians;
    this.pedSpatialGrid.rebuild(allPeds, allPeds.length);
    this.stats.totalAgents = allAgents.length;
    this.stats.totalPedestrians = allPeds.length;
    this.stats.pedCrossingsCompleted = this.pedestrianManager.crossingsCompleted;

    // 2. Check Ego goal arrival
    const distGoal = Math.hypot(
      this.ego.x - this.egoFlowField.goalX,
      this.ego.y - this.egoFlowField.goalY
    );
    this.stats.distToGoal = distGoal;
    const goalRadius = this.scenario.goal.radius || 4.5;
    const goalLevelOk =
      Math.abs((this.ego.z !== undefined ? this.ego.z : (this.ego.level || 0)) - (this.egoFlowField.goalLevel || 0)) < 0.45;
    if (distGoal <= goalRadius && goalLevelOk) {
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

    // 2b. Staggered unified planning across ALL agents (each agent detects red-light queues locally!)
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
        heavyKeepRightEnabled: this.heavyKeepRightEnabled,
        exportSamples: agent.vehicle.id === inspectedId,
        trafficLights: this.trafficLights,
        spatialGrid: this.spatialGrid,
        pedestrians: allPeds,
        pedSpatialGrid: this.pedSpatialGrid,
        edgeTravelTime: this.trafficState?.edgeTravelTime || null,
        edgeSpeedRatio: this.trafficState?.edgeSpeedRatio || null,
      });

      // Read-only telemetry tracking of per-agent red-light stops
      if (agent.waitingAtRedLight) {
        if (!this._prevRedStopIds.has(agent.vehicle.id)) {
          this.stats.redLightStops++;
          this._prevRedStopIds.add(agent.vehicle.id);
        }
      } else {
        this._prevRedStopIds.delete(agent.vehicle.id);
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
    const shieldOpts = {
      trafficLights: this.trafficLights,
      simTime: this.simTime,
      costmap: this.costmap,
      pedestrians: allPeds,
      pedSpatialGrid: this.pedSpatialGrid,
    };
    for (let i = 0; i < allAgents.length; i++) {
      const wrongWay = allAgents[i].physicsStep(dt, this.costmap, allVehicles, this.stalledCars, this.spatialGrid, shieldOpts);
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

    const egoLv = this.ego.level || 0;
    const edgeTT = this.trafficState?.edgeTravelTime || null;
    for (let attempt = 0; attempt < exits.length; attempt++) {
      const idx = (this.goalExitCursor + 1 + attempt) % exits.length;
      const cand = exits[idx];
      if (Math.hypot(cand.x - this.ego.x, cand.y - this.ego.y) <= minDist) continue;
      if (this.roadGraph && this.roadGraph.enabled) {
        const route = planTbtRoute(
          this.roadGraph,
          { x: this.ego.x, y: this.ego.y, theta: this.ego.theta, level: egoLv },
          { x: cand.x, y: cand.y, radius: goalRadius, level: cand.level || 0 },
          edgeTT,
          { diversityStrength: 0 }
        );
        if (!route) continue;
        let dot = ((cand.x - this.ego.x) * fx + (cand.y - this.ego.y) * fy) / Math.max(1e-3, Math.hypot(cand.x - this.ego.x, cand.y - this.ego.y));
        if (route.polyline && route.polyline.length >= 2) {
          const gx = route.polyline[1][0] - route.polyline[0][0];
          const gy = route.polyline[1][1] - route.polyline[0][1];
          const gl = Math.hypot(gx, gy);
          if (gl > 1e-4) dot = (gx * fx + gy * fy) / gl;
        }
        if (dot > 0.35) {
          this.goalExitCursor = idx;
          chosen = cand;
          break;
        }
      } else {
        const ff = getCachedFlowField(this.costmap, cand.x, cand.y, goalRadius, cand.level || 0);
        const d = ff.sampleDist(this.ego.x, this.ego.y, egoLv);
        if (!Number.isFinite(d) || d >= ff.maxFiniteDist + 50) continue;
        const g = ff.sampleGradient(this.ego.x, this.ego.y, false, egoLv);
        if (g.x * fx + g.y * fy > 0.35) {
          this.goalExitCursor = idx;
          chosen = cand;
          break;
        }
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
    this.setGoal(chosen.x, chosen.y, goalRadius, chosen.level || 0);
  }

  createLaneDisciplineMonitor(opts = {}) {
    return new LaneDisciplineMonitor(this.scenario, this.costmap, opts);
  }

  createStuckMonitor(opts = {}) {
    return new StuckVehicleMonitor(this.scenario, this.costmap, opts);
  }

  getClearanceToNearestObstacle() {
    let minD = Infinity;
    const all = [...this.trafficManager.npcs, ...this.stalledCars];
    for (let i = 0; i < all.length; i++) {
      const d = vehicleCircleMinDist(this.ego, all[i]);
      if (d < minD) minD = d;
    }
    return minD;
  }
}
