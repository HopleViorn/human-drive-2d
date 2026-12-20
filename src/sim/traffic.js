import { createRng } from '../core/math.js';
import { DRIVER_PRESETS } from '../core/presets.js';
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
  constructor(scenario, costmap, seed = 2026) {
    this.scenario = scenario;
    this.costmap = costmap;
    this.seed = seed;
    this.rng = createRng(seed + 503);
    this.agents = [];
    this.idSeq = 1;
    this.targetCount = Math.max(0, (scenario.defaultAgentCount || 4) - 1);
    this.tripsCompleted = 0;
    this.isNetworkMode = Boolean(scenario.networkNodes && scenario.networkNodes.length >= 2);
    this.respawnTimer = 0;

    // Prewarm shared FlowField cache for network nodes or routes
    if (this.isNetworkMode) {
      for (const n of scenario.networkNodes) {
        getCachedFlowField(costmap, n.x, n.y, 5.0);
      }
    } else {
      for (const r of scenario.npcRoutes || []) {
        getCachedFlowField(costmap, r.goal.x, r.goal.y, 4.8);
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

  canSpawnAt(x, y, egoVehicle, stalledCars, minClear = 12.0) {
    if (!this.costmap.isWalkableWorld(x, y)) return false;
    if (egoVehicle && Math.hypot(x - egoVehicle.x, y - egoVehicle.y) < minClear) return false;
    for (let i = 0; i < this.agents.length; i++) {
      const v = this.agents[i].vehicle;
      if (Math.hypot(x - v.x, y - v.y) < minClear) return false;
    }
    for (let i = 0; i < stalledCars.length; i++) {
      if (Math.hypot(x - stalledCars[i].x, y - stalledCars[i].y) < 9.5) return false;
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

  createUnifiedAgent(spawn, goal, speedOverride, egoVehicle, stalledCars, routeIndex, goalNodeIndex, simTime, planInterval) {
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

    const veh = new Vehicle({
      id: `agent-${idx}`,
      x: spawn.x,
      y: spawn.y,
      theta: spawn.theta,
      v: Math.min(targetSpeed * 0.5, 4.0),
      color: PERSONALITY_COLORS[presetId],
      routeIndex,
      desiredSpeed: targetSpeed,
      maxTrail: 36,
    });

    const otherVehicles = [egoVehicle, ...this.agents.map((a) => a.vehicle)];
    const goalRadius = this.isNetworkMode ? 5.2 : 4.8;
    const ctrl = new AgentController({
      vehicle: veh,
      isEgo: false,
      presetId,
      driverParams,
      seed: this.seed + idx * 73,
      planSlot: idx % planInterval,
      routeIndex,
      costmap: this.costmap,
      goal: { x: goal.x, y: goal.y, radius: goalRadius },
      goalNodeIndex,
      flowField: getCachedFlowField(this.costmap, goal.x, goal.y, goalRadius),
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
      const distGoal = Math.hypot(v.x - a.flowField.goalX, v.y - a.flowField.goalY);
      const offRoad = !this.costmap.isWalkableWorld(v.x, v.y);

      if (this.isNetworkMode) {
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
      this.respawnTimer = 0.55;
      this.fillUpToTarget(egoController, stalledCars, simTime, planInterval);
    }
  }
}
