import { createRng } from '../core/math.js';
import { DRIVER_PRESETS, RULE_GEOMETRY } from '../core/presets.js';
import { getCachedFlowField } from '../map/flowfield.js';
import { Vehicle } from './vehicle.js';
import { AgentController } from '../ai/agentController.js';

const PERSONALITY_CYCLE = ['balanced', 'cautious', 'balanced', 'aggressive'];
const PERSONALITY_COLORS = {
  balanced: '#60a5fa',
  cautious: '#34d399',
  aggressive: '#fb923c',
};

export class TrafficManager {
  constructor(scenario, costmap, seed = 2026, options = {}) {
    this.scenario = scenario;
    this.costmap = costmap;
    this.seed = seed;
    this.rng = createRng(seed + 503);
    this.agents = [];
    this.idSeq = 1;
    this.targetCount = Math.max(0, (scenario.defaultAgentCount || 4) - 1);
    this.tripsCompleted = 0;
    this.isPortalMode = Boolean(
      scenario.entryPortals && scenario.exitPortals && scenario.exitPortals.length >= 2
    );
    this.isNetworkMode = Boolean(scenario.networkNodes && scenario.networkNodes.length >= 2);
    this.respawnTimer = 0;

    // Prewarm shared FlowField cache for exit portals, network nodes, or routes
    if (!options || !options.skipFlowFieldPrewarm) {
      if (this.isPortalMode) {
        for (const p of scenario.exitPortals) {
          getCachedFlowField(costmap, p.x, p.y, 5.2, p.level || 0);
        }
      } else if (this.isNetworkMode) {
        for (const n of scenario.networkNodes) {
          getCachedFlowField(costmap, n.x, n.y, 5.0, n.level || 0);
        }
      } else {
        for (const r of scenario.npcRoutes || []) {
          getCachedFlowField(costmap, r.goal.x, r.goal.y, 4.8, r.goal.level || 0);
        }
      }
    }
  }

  get npcs() {
    return this.agents.map((a) => a.vehicle);
  }

  setTargetCount(npcCount, egoController, stalledCars, simTime = 0, planInterval = 4) {
    this.targetCount = Math.max(0, Math.floor(npcCount));
    while (this.agents.length > this.targetCount) {
      this.agents.pop();
    }
    this.fillUpToTarget(egoController, stalledCars, simTime, planInterval);
  }

  seedInitial(egoController, stalledCars, targetNpcCount, planInterval = 4) {
    this.agents = [];
    this.idSeq = 1;
    this.tripsCompleted = 0;
    this.rng = createRng(this.seed + 503);
    this.targetCount = Math.max(0, targetNpcCount);
    this.fillUpToTarget(egoController, stalledCars, 0, planInterval);
  }

  canSpawnAt(x, y, egoVehicle, stalledCars, minClear = 12.0, level = 0) {
    if (!this.costmap.isWalkableWorld(x, y, level)) return false;
    const z = this.costmap.sampleElevation(x, y, level);
    const sep = RULE_GEOMETRY.elevationSep;
    if (
      egoVehicle &&
      Math.abs((egoVehicle.z !== undefined ? egoVehicle.z : (egoVehicle.level || 0)) - z) < sep &&
      Math.hypot(x - egoVehicle.x, y - egoVehicle.y) < minClear
    ) {
      return false;
    }
    for (let i = 0; i < this.agents.length; i++) {
      const v = this.agents[i].vehicle;
      if (Math.abs((v.z !== undefined ? v.z : (v.level || 0)) - z) >= sep) continue;
      if (Math.hypot(x - v.x, y - v.y) < minClear) return false;
    }
    for (let i = 0; i < stalledCars.length; i++) {
      const sc = stalledCars[i];
      if (Math.abs((sc.z !== undefined ? sc.z : (sc.level || 0)) - z) >= sep) continue;
      if (Math.hypot(x - sc.x, y - sc.y) < 9.5) return false;
    }
    return true;
  }

  pickDistantNode(fromX, fromY, excludeIdx = -1, minDist = 52) {
    const nodes = this.scenario.networkNodes;
    const cands = [];
    for (let i = 0; i < nodes.length; i++) {
      if (i === excludeIdx) continue;
      const d = Math.hypot(nodes[i].x - fromX, nodes[i].y - fromY);
      if (d >= minDist) cands.push(i);
    }
    if (cands.length === 0) {
      for (let i = 0; i < nodes.length; i++) {
        if (i !== excludeIdx) cands.push(i);
      }
    }
    const pick = cands[Math.floor(this.rng() * cands.length)] ?? 0;
    return { index: pick, node: nodes[pick] };
  }

  pickForwardExit(fromX, fromY, fromTheta, minDist = null, fromLevel = 0) {
    const effMinDist =
      minDist !== null
        ? minDist
        : Math.max(65, Math.min(this.costmap.worldWidth, this.costmap.worldHeight) * 0.45);
    const exits = this.scenario.exitPortals;
    const fx = Math.cos(fromTheta);
    const fy = Math.sin(fromTheta);
    const balanced = Boolean(this.scenario.balancedExitWeights);
    const strong = [];
    const mild = [];
    let farthestIdx = 0;
    let farthestD = -1;

    for (let i = 0; i < exits.length; i++) {
      const p = exits[i];
      const pLv = p.level || 0;
      const dx = p.x - fromX;
      const dy = p.y - fromY;
      const d = Math.hypot(dx, dy);
      if (d > farthestD) {
        farthestD = d;
        farthestIdx = i;
      }
      if (d < effMinDist) continue;
      const ff = getCachedFlowField(this.costmap, p.x, p.y, 5.2, pLv);
      const routeDist = ff.sampleDist(fromX, fromY, fromLevel);
      if (!Number.isFinite(routeDist) || routeDist >= ff.maxFiniteDist + 50) continue;
      const g = ff.sampleGradient(fromX, fromY, false, fromLevel);
      const dot = g.x * fx + g.y * fy;
      if (dot <= 0.15) continue;
      if (balanced) {
        (dot > 0.45 ? strong : mild).push({ index: i, weight: 1 / Math.max(1, routeDist) });
      } else {
        // Prefer direct routes without funneling every vehicle to the same exit.
        const detour = routeDist - d;
        const offAxis = Math.max(0, d - (dx * fx + dy * fy));
        const cost = Math.max(1, routeDist + 2 * detour + 2 * offAxis);
        (dot > 0.45 ? strong : mild).push({ index: i, weight: 1 / Math.pow(cost, 3) });
      }
    }

    const pool = strong.length > 0 ? strong : mild;
    let ticket = this.rng() * pool.reduce((sum, candidate) => sum + candidate.weight, 0);
    let pick = farthestIdx;
    for (const candidate of pool) {
      pick = candidate.index;
      ticket -= candidate.weight;
      if (ticket <= 0) break;
    }
    return { index: pick, node: exits[pick] };
  }

  hasVehicleAheadInLane(x, y, theta, egoVehicle, minAhead = 13.0, level = 0) {
    const fx = Math.cos(theta);
    const fy = Math.sin(theta);
    const z = this.costmap.sampleElevation(x, y, level);
    const sep = RULE_GEOMETRY.elevationSep;
    const check = (v) => {
      if (Math.abs((v.z !== undefined ? v.z : (v.level || 0)) - z) >= sep) return false;
      const dx = v.x - x;
      const dy = v.y - y;
      const along = dx * fx + dy * fy;
      const lat = Math.abs(-dx * fy + dy * fx);
      return along > 0 && along < minAhead && lat < 2.6;
    };
    if (egoVehicle && check(egoVehicle)) return true;
    for (let i = 0; i < this.agents.length; i++) {
      if (check(this.agents[i].vehicle)) return true;
    }
    return false;
  }

  shuffleIndices(len) {
    const arr = new Array(len);
    for (let i = 0; i < len; i++) arr[i] = i;
    for (let i = len - 1; i > 0; i--) {
      const j = Math.floor(this.rng() * (i + 1));
      const tmp = arr[i];
      arr[i] = arr[j];
      arr[j] = tmp;
    }
    return arr;
  }

  createUnifiedAgent(spawn, goal, speedOverride, egoVehicle, stalledCars, routeIndex, goalNodeIndex, simTime, planInterval, initSpeedRatio = 0.5, initSpeedCap = 4.0) {
    const idx = this.idSeq++;
    const presetId = PERSONALITY_CYCLE[(idx - 1) % PERSONALITY_CYCLE.length];
    const base = DRIVER_PRESETS[presetId];
    const jitter = (this.rng() - 0.5) * 1.1;
    const targetSpeed = Math.max(
      5.2,
      Math.min(11.4, (speedOverride !== null ? speedOverride : base.targetSpeed) + jitter * 0.65)
    );
    const driverParams = {
      ...base,
      targetSpeed,
      patienceSec: Math.max(0.7, base.patienceSec + (this.rng() - 0.5) * 0.6),
    };

    const spawnLevel = spawn.level || 0;
    const spawnZ = this.costmap.sampleElevation(spawn.x, spawn.y, spawnLevel);
    const goalLevel = goal.level || 0;
    const initV = this.costmap.hasRoadHierarchy
      ? Math.min((this.costmap.getEffectiveSpeedLimit(spawn.x, spawn.y, spawnLevel) || targetSpeed) * 0.72, spawnLevel > 0 ? 10.2 : 6.2)
      : Math.min(targetSpeed * initSpeedRatio, initSpeedCap);
    const veh = new Vehicle({
      id: `agent-${idx}`,
      x: spawn.x,
      y: spawn.y,
      theta: spawn.theta,
      level: spawnLevel,
      z: spawnZ,
      v: initV,
      color: PERSONALITY_COLORS[presetId],
      routeIndex,
      desiredSpeed: targetSpeed,
      maxTrail: 36,
    });

    const otherVehicles = [egoVehicle, ...this.agents.map((a) => a.vehicle)];
    const goalRadius = this.isPortalMode || this.isNetworkMode ? 5.2 : 4.8;
    const ctrl = new AgentController({
      vehicle: veh,
      isEgo: false,
      presetId,
      driverParams,
      seed: this.seed + idx * 73,
      planSlot: idx % planInterval,
      routeIndex,
      costmap: this.costmap,
      goal: { x: goal.x, y: goal.y, radius: goalRadius, level: goalLevel },
      goalNodeIndex,
      flowField: getCachedFlowField(this.costmap, goal.x, goal.y, goalRadius, goalLevel),
      initialVehicles: otherVehicles,
      stalledCars,
    });
    ctrl.progressAnchor = { x: veh.x, y: veh.y, t: simTime };
    return ctrl;
  }

  fillUpToTarget(egoController, stalledCars, simTime, planInterval) {
    if (!egoController) return;
    const egoVeh = egoController.vehicle;
    let attempts = 0;

    if (this.isPortalMode) {
      if (simTime === 0) {
        const pool = [...(this.scenario.interiorSpawns || []), ...this.scenario.entryPortals];
        const order = this.shuffleIndices(pool.length);
        const minClear = this.targetCount >= 80 ? 10.5 : 13.5;
        for (let idx = 0; idx < order.length && this.agents.length < this.targetCount; idx++) {
          const start = pool[order[idx]];
          const sLv = start.level || 0;
          if (!this.canSpawnAt(start.x, start.y, egoVeh, stalledCars, minClear, sLv)) continue;
          const pick = this.pickForwardExit(start.x, start.y, start.theta, null, sLv);
          this.agents.push(
            this.createUnifiedAgent(start, pick.node, null, egoVeh, stalledCars, -1, pick.index, simTime, planInterval, 0.72, 6.2)
          );
        }
        if (this.agents.length < this.targetCount && this.scenario.extraSpawns && this.scenario.extraSpawns.length > 0) {
          const extras = this.scenario.extraSpawns;
          const eOrder = this.shuffleIndices(extras.length);
          const extraClear = this.targetCount > 80 ? 10.5 : 12.0;
          for (let idx = 0; idx < eOrder.length && this.agents.length < this.targetCount; idx++) {
            const start = extras[eOrder[idx]];
            const sLv = start.level || 0;
            if (!this.canSpawnAt(start.x, start.y, egoVeh, stalledCars, extraClear, sLv)) continue;
            const pick = this.pickForwardExit(start.x, start.y, start.theta, null, sLv);
            this.agents.push(
              this.createUnifiedAgent(start, pick.node, null, egoVeh, stalledCars, -1, pick.index, simTime, planInterval, 0.72, 6.2)
            );
          }
        }
        return;
      }

      const entries = this.scenario.entryPortals;
      const order = this.shuffleIndices(entries.length);
      for (let idx = 0; idx < order.length && this.agents.length < this.targetCount; idx++) {
        const entry = entries[order[idx]];
        const eLv = entry.level || 0;
        if (!this.canSpawnAt(entry.x, entry.y, egoVeh, stalledCars, 15.0, eLv)) continue;
        if (this.hasVehicleAheadInLane(entry.x, entry.y, entry.theta, egoVeh, 13.0, eLv)) continue;
        const pick = this.pickForwardExit(entry.x, entry.y, entry.theta, null, eLv);
        this.agents.push(
          this.createUnifiedAgent(entry, pick.node, null, egoVeh, stalledCars, -1, pick.index, simTime, planInterval, 0.68, 5.8)
        );
      }
      if (this.targetCount - this.agents.length > 20) {
        const fallback = this.scenario.extraSpawns && this.scenario.extraSpawns.length > 0
          ? this.scenario.extraSpawns
          : (this.scenario.interiorSpawns || []);
        if (fallback.length > 0) {
          const fOrder = this.shuffleIndices(fallback.length);
          for (let idx = 0; idx < fOrder.length && this.agents.length < this.targetCount; idx++) {
            const start = fallback[fOrder[idx]];
            const sLv = start.level || 0;
            if (!this.canSpawnAt(start.x, start.y, egoVeh, stalledCars, 12.5, sLv)) continue;
            const pick = this.pickForwardExit(start.x, start.y, start.theta, null, sLv);
            this.agents.push(
              this.createUnifiedAgent(start, pick.node, null, egoVeh, stalledCars, -1, pick.index, simTime, planInterval, 0.68, 5.8)
            );
          }
        }
      }
      return;
    }

    if (this.isNetworkMode) {
      const nodes = this.scenario.networkNodes;
      while (this.agents.length < this.targetCount && attempts < nodes.length * 3) {
        attempts++;
        const startIdx = Math.floor(this.rng() * nodes.length);
        const start = nodes[startIdx];
        if (!this.canSpawnAt(start.x, start.y, egoVeh, stalledCars, 12.5)) continue;
        const pick = this.pickDistantNode(start.x, start.y, startIdx, 58);
        const agent = this.createUnifiedAgent(
          start,
          pick.node,
          null,
          egoVeh,
          stalledCars,
          -1,
          pick.index,
          simTime,
          planInterval
        );
        this.agents.push(agent);
      }
      return;
    }

    const routes = this.scenario.npcRoutes || [];
    if (routes.length === 0) return;
    while (this.agents.length < this.targetCount && attempts < routes.length * 2) {
      attempts++;
      const rIdx = this.agents.length % routes.length;
      const route = routes[rIdx];
      if (!this.canSpawnAt(route.spawn.x, route.spawn.y, egoVeh, stalledCars, 13.0)) {
        // Try another route index if preferred is busy
        let found = -1;
        for (let j = 0; j < routes.length; j++) {
          const alt = routes[j];
          if (this.canSpawnAt(alt.spawn.x, alt.spawn.y, egoVeh, stalledCars, 13.0)) {
            found = j;
            break;
          }
        }
        if (found < 0) break;
        const altRoute = routes[found];
        this.agents.push(
          this.createUnifiedAgent(altRoute.spawn, altRoute.goal, altRoute.speed, egoVeh, stalledCars, found, -1, simTime, planInterval)
        );
        continue;
      }
      this.agents.push(
        this.createUnifiedAgent(route.spawn, route.goal, route.speed, egoVeh, stalledCars, rIdx, -1, simTime, planInterval)
      );
    }
  }

  reassignPlanSlots(planInterval) {
    for (let i = 0; i < this.agents.length; i++) {
      this.agents[i].planSlot = (i + 1) % planInterval;
    }
  }

  maintainRoster(dt, simTime, egoController, stalledCars, planInterval) {
    // 1. Handle goal arrivals & stuck/off-road recycling
    const survivors = [];
    for (let i = 0; i < this.agents.length; i++) {
      const a = this.agents[i];
      const v = a.vehicle;
      const vLv = v.level || 0;
      const distGoal = Math.hypot(v.x - a.flowField.goalX, v.y - a.flowField.goalY);
      const goalLevelMatch = Math.abs((v.z !== undefined ? v.z : vLv) - (a.flowField.goalLevel || 0)) < 0.45;
      const offRoad = !this.costmap.isWalkableWorld(v.x, v.y, vLv);

      if (this.isPortalMode) {
        if (distGoal < 6.0 && goalLevelMatch) {
          this.tripsCompleted++;
          const goalPortal = this.scenario.exitPortals[a.goalNodeIndex];
          if (goalPortal && goalPortal.continueLoop) {
            const pick = this.pickForwardExit(v.x, v.y, v.theta, null, vLv);
            a.setGoal(this.costmap, pick.node.x, pick.node.y, 5.2, simTime, pick.index, true, pick.node.level || 0);
            survivors.push(a);
            continue;
          }
          continue; // Cleanly exit the city; respawn enters from an edge portal
        }
        if (offRoad || a.stuckTotalSec > 18.0) {
          const entries = this.scenario.entryPortals;
          let relocated = false;
          for (let tries = 0; tries < 8; tries++) {
            const ni = Math.floor(this.rng() * entries.length);
            const node = entries[ni];
            const nLv = node.level || 0;
            if (
              this.canSpawnAt(node.x, node.y, egoController.vehicle, stalledCars, 15.0, nLv) &&
              !this.hasVehicleAheadInLane(node.x, node.y, node.theta, egoController.vehicle, 13.0, nLv)
            ) {
              v.x = node.x;
              v.y = node.y;
              v.theta = node.theta;
              v.level = nLv;
              v.z = this.costmap.sampleElevation(node.x, node.y, nLv);
              v.v = this.costmap.hasRoadHierarchy && nLv > 0
                ? Math.min(a.driverParams.targetSpeed * 0.9, 9.8)
                : Math.min(a.driverParams.targetSpeed * 0.68, 5.8);
              v.delta = 0;
              v.trail = [];
              a.stuckTotalSec = 0;
              a.mppi.reset(a.seed + 101 + Math.floor(simTime * 10));
              const pick = this.pickForwardExit(node.x, node.y, node.theta, null, nLv);
              a.setGoal(this.costmap, pick.node.x, pick.node.y, 5.2, simTime, pick.index, true, pick.node.level || 0);
              relocated = true;
              break;
            }
          }
          if (!relocated) continue;
        }
        survivors.push(a);
      } else if (this.isNetworkMode) {
        if (distGoal < 5.6) {
          this.tripsCompleted++;
          const pick = this.pickDistantNode(v.x, v.y, a.goalNodeIndex, 55);
          a.setGoal(this.costmap, pick.node.x, pick.node.y, 5.2, simTime, pick.index, true);
        }
        if (offRoad || a.stuckTotalSec > 12.0) {
          // Recycle cleanly to a clear network node without masking collision metrics
          const nodes = this.scenario.networkNodes;
          let relocated = false;
          for (let tries = 0; tries < 8; tries++) {
            const ni = Math.floor(this.rng() * nodes.length);
            const node = nodes[ni];
            if (this.canSpawnAt(node.x, node.y, egoController.vehicle, stalledCars, 14.0)) {
              v.x = node.x;
              v.y = node.y;
              v.theta = node.theta;
              v.v = 2.0;
              v.delta = 0;
              v.trail = [];
              a.stuckTotalSec = 0;
              a.mppi.reset(a.seed + 101 + Math.floor(simTime * 10));
              const pick = this.pickDistantNode(node.x, node.y, ni, 55);
              a.setGoal(this.costmap, pick.node.x, pick.node.y, 5.2, simTime, pick.index, true);
              relocated = true;
              break;
            }
          }
          if (!relocated) continue;
        }
        survivors.push(a);
      } else {
        if (distGoal < 5.6 || offRoad || a.stuckTotalSec > 12.0) {
          if (distGoal < 5.6) this.tripsCompleted++;
          continue;
        }
        survivors.push(a);
      }
    }
    this.agents = survivors;

    // 2. Smoothly replenish up to targetCount
    this.respawnTimer -= dt;
    if (this.respawnTimer <= 0 && this.agents.length < this.targetCount) {
      this.respawnTimer = this.isPortalMode ? 0.25 : 0.55;
      this.fillUpToTarget(egoController, stalledCars, simTime, planInterval);
    }
  }
}
