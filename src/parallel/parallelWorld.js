import {
  getVehicleEnvelopeRadius,
  vehicleObbIntersect,
  vehicleObbCircleIntersect,
  vehicleCircleMinDist,
  vehicleTouchesWall,
} from '../core/math.js';
import { DRIVER_PRESETS, RULE_GEOMETRY, getVehicleType } from '../core/presets.js';
import { SpatialGrid } from '../core/spatialGrid.js';
import { createScenario } from '../map/scenarios.js';
import { CostMap } from '../map/costmap.js';
import {
  FlowField,
  flowFieldCacheKey,
  registerCachedFlowField,
} from '../map/flowfield.js';
import { PedestrianManager } from '../ped/pedestrianManager.js';
import { Vehicle } from '../sim/vehicle.js';
import { TrafficManager } from '../sim/traffic.js';
import { TrafficLightManager } from '../sim/trafficLights.js';
import { buildRoadGraph } from '../nav/roadGraph.js';
import { TrafficStateEstimator } from '../nav/trafficState.js';
import { CorridorFlowFieldCache } from '../nav/corridorFlowField.js';
import { planTbtRoute } from '../nav/tbtRouter.js';
import {
  canUseSharedArrayBuffer,
  getDefaultWorkerCount,
  createUniversalWorker,
} from './workerBridge.js';
import {
  VEH_STRIDE,
  RES_STRIDE,
  TRAJ_STRIDE,
  STALL_STRIDE,
  PED_STRIDE,
  MAX_STALLED,
  MAX_PEDESTRIANS,
  FLAG_EGO,
  FLAG_WAITING_RED,
  FLAG_WRONG_WAY,
  FLAG_ACTIVE,
  FLAG_BORROWED_LANE,
  FLAG_PHANTOM_ACTIVE,
  FLAG_QUEUED_RED,
  FLAG_WAITING_QUEUE,
  VEH_OFF_VEHICLE_TYPE_ID,
  VEH_OFF_CIRCLE_COUNT,
  VEH_OFF_TRAILER_THETA,
  STALL_OFF_VEHICLE_TYPE_ID,
  STALL_OFF_CIRCLE_COUNT,
  STALL_OFF_TRAILER_THETA,
  getVehicleTypeId,
  getVehicleCircleCount,
  idToMode,
  createDynamicBuffers,
  parseAgentIdNum,
  writeVehicleToBuf,
  readVehicleFromBuf,
} from './protocol.js';

export const MAX_MANUAL_WORKERS = 32;

const FALLBACK_CAR_SPEC = getVehicleType('car');

function getTypeSpec(keyOrId) {
  return getVehicleType(keyOrId);
}

function vehicleEnvelopeRadius(v) {
  return getVehicleEnvelopeRadius(v);
}

function vehObbIntersect(a, b, padding = 0) {
  return vehicleObbIntersect(a, b, padding);
}

function vehObbCircleIntersect(v, cx, cy, r) {
  return vehicleObbCircleIntersect(v, cx, cy, r);
}

function vehCircleMinDist(a, b) {
  return vehicleCircleMinDist(a, b);
}

function vehTouchesWall(veh, costmap, level) {
  return vehicleTouchesWall(veh, costmap, level);
}

function isTrailerType(spec) {
  return Boolean(spec && spec.trailer);
}

function specTotalLength(spec) {
  if (!spec) return 4.4;
  if (Number.isFinite(spec.totalLength)) return spec.totalLength;
  const base = Number.isFinite(spec.length) ? spec.length : 4.4;
  const tr = spec.trailer;
  if (isTrailerType(spec) && tr) return base + (Number.isFinite(tr.length) ? tr.length : 0);
  return base;
}

const PERSONALITY_CYCLE = ['balanced', 'cautious', 'balanced', 'aggressive'];
const PERSONALITY_COLORS = {
  balanced: '#60a5fa',
  cautious: '#34d399',
  aggressive: '#fb923c',
};

function makeGoalProxy(x, y, radius = 4.5, level = 0) {
  return {
    goalX: x,
    goalY: y,
    goalRadius: radius,
    goalLevel: level,
    maxFiniteDist: 1000,
    maxFiniteUndirDist: 1000,
    sampleDist: (px, py) => Math.hypot(px - x, py - y),
    sampleUndirectedDist: (px, py) => Math.hypot(px - x, py - y),
    sampleGradient: (px, py) => {
      const dx = x - px;
      const dy = y - py;
      const d = Math.hypot(dx, dy) || 1;
      return { x: dx / d, y: dy / d };
    },
  };
}

function createEmptyPerception() {
  return {
    eye: { x: 0, y: 0 },
    polygon: [],
    pedestrians: [],
    phantoms: [],
    allObstacles: [],
    visibleIds: new Set(),
    visiblePedIds: new Set(),
  };
}

class WorkerRpc {
  constructor(worker, workerId) {
    this.worker = worker;
    this.workerId = workerId;
    this._waiters = [];
    this._workerError = null;
    this.worker.onMessage((msg) => {
      if (msg && msg.type === 'error') {
        const err = new Error(`[simWorker ${workerId}] ${msg.message}\n${msg.stack || ''}`);
        while (this._waiters.length > 0) {
          this._waiters.shift().reject(err);
        }
        return;
      }
      if (this._waiters.length > 0) {
        const idx = this._waiters.findIndex((w) => !w.expectType || w.expectType === msg.type);
        if (idx >= 0) {
          const waiter = this._waiters.splice(idx, 1)[0];
          waiter.resolve(msg);
        }
      }
    });
    this.worker.onError((err) => {
      this._workerError ||= err instanceof Error ? err : new Error(err?.message || String(err));
      while (this._waiters.length > 0) {
        this._waiters.shift().reject(this._workerError);
      }
    });
  }

  call(msg, expectType, transferList) {
    if (this._workerError) return Promise.reject(this._workerError);
    return new Promise((resolve, reject) => {
      this._waiters.push({ expectType, resolve, reject });
      try {
        this.worker.postMessage(msg, transferList);
      } catch (err) {
        this._waiters.pop();
        reject(err);
      }
    });
  }

  async terminate() {
    this._workerError ||= new Error(`[simWorker ${this.workerId}] terminated`);
    while (this._waiters.length > 0) {
      this._waiters.shift().reject(this._workerError);
    }
    await this.worker.terminate();
  }
}

async function createWorkers(count, firstId = 0) {
  const workerUrl = new URL('./simWorker.js', import.meta.url);
  const results = await Promise.allSettled(Array.from({ length: count }, async (_, i) => {
    const worker = await createUniversalWorker(workerUrl);
    return new WorkerRpc(worker, firstId + i);
  }));
  const created = results.filter((r) => r.status === 'fulfilled').map((r) => r.value);
  const failure = results.find((r) => r.status === 'rejected');
  if (failure) {
    await Promise.allSettled(created.map((w) => w.terminate()));
    throw failure.reason;
  }
  return created;
}

export class ParallelSimulationWorld {
  constructor(options = {}) {
    this.autoRotateGoal = options.autoRotateGoal !== undefined ? options.autoRotateGoal : false;
    this.presetId = options.presetId || 'balanced';
    this.driverParams = { ...DRIVER_PRESETS[this.presetId], ...(options.driverParams || {}) };
    this.seed = options.seed || 2026;
    this.scenarioId = options.scenarioId || 'urban_grid';
    this.customScenario = options.scenario || null;
    this.requestedAgentCount = options.agentCount !== undefined ? options.agentCount : null;
    this.requestedPedestrianCount = options.pedestrianCount !== undefined ? options.pedestrianCount : null;
    this.useSharedBuffer =
      options.useSharedBuffer !== undefined
        ? Boolean(options.useSharedBuffer && typeof SharedArrayBuffer !== 'undefined')
        : canUseSharedArrayBuffer();
    this._requestedWorkerCount = options.workerCount || null;
    this.workerCount = 1;
    this.workers = [];
    this.workerLoads = [];
    this.workerPlanSlotCounts = [];

    this.fixedDt = 1 / 60;
    this.planInterval = 4;
    this.frameCount = 0;
    this.simTime = 0;
    this.goalHoldTimer = 0;
    this.goalExitCursor = 0;
    this.userStallSeq = 1;
    this.inspectedAgentId = 'ego';
    this.exportAllPlans = options.exportAllPlans !== undefined ? Boolean(options.exportAllPlans) : true;
    this.exportInspectedOverlay =
      options.exportInspectedOverlay !== undefined ? Boolean(options.exportInspectedOverlay) : true;

    const egoTypeSpec = getTypeSpec(options.egoVehicleType || 'car') || FALLBACK_CAR_SPEC;
    this.egoVehicleType = egoTypeSpec.key || 'car';
    this.heavyKeepRightEnabled =
      options.heavyKeepRightEnabled !== undefined ? Boolean(options.heavyKeepRightEnabled) : true;
    this.mixedFleetEnabled =
      options.mixedFleetEnabled !== undefined ? Boolean(options.mixedFleetEnabled) : true;
    this._egoTypeSyncSeq = 0;
    this._egoTypeDispatchSeq = 0;

    this.egoCooldown = 0;
    this.pairCooldowns = new Map();
    this._prevRedStopIds = new Set();

    this.stalledCars = [];
    this._stalledDirty = true;
    this._queryBuf = [];
    this._pedQueryBuf = [];
    this._pendingOps = [];
    this._mirrorBySlot = new Map();
    this._sortedSlots = [];
    this._allAgentsCache = [];
    this._allVehiclesCache = [];
    this._rosterCacheDirty = true;
    this._spatialGridValid = false;
    this._freeSlots = [];
    this._highWater = 1;
    this._maxCapacity = 256;
    this._destroyed = false;
    this._opQueue = Promise.resolve();
    this._pendingFlowFieldTasks = [];
    this.congestionAware = true;
    this.roadGraph = null;
    this.corridorCache = null;
    this.trafficState = null;
    this._lastSentTrafficVersion = -1;
  }

  get edgeSpeedRatio() {
    return this.trafficState ? this.trafficState.edgeSpeedRatio : null;
  }

  setCongestionAware(enabled) {
    this.congestionAware = Boolean(enabled);
    if (this.trafficState) this.trafficState.setCongestionAware(this.congestionAware);
  }

  setEgoVehicleType(key) {
    const spec = getTypeSpec(key);
    if (!spec) return false;
    const canonical = spec.key || 'car';
    this.egoVehicleType = canonical;
    this._egoTypeSyncSeq++;
    const ctrl = this.egoController;
    if (!ctrl) return canonical;
    const v = ctrl.vehicle;
    const prevKey = v.vehicleType;
    const prevChanged = prevKey !== undefined && prevKey !== canonical;
    let changed = false;
    if (typeof v.setVehicleType === 'function') {
      changed = Boolean(v.setVehicleType(canonical));
    } else {
      v.vehicleType = canonical;
      v.vehicleTypeId = spec.typeId;
      v.length = spec.length;
      v.width = spec.width;
      v.wheelbase = spec.wheelbase;
      v.vehicleParams = spec;
      v.hasTrailer = isTrailerType(spec);
      v.circleCount = spec.circleCount || 2;
      changed = prevChanged;
    }
    if (changed || prevChanged || v.vehicleType !== canonical) {
      v.vehicleType = canonical;
      v.vehicleTypeId = spec.typeId;
      if (v.vehicleParams === undefined) v.vehicleParams = spec;
      if (v.hasTrailer === undefined) v.hasTrailer = isTrailerType(spec);
      if (v.circleCount === undefined) v.circleCount = spec.circleCount || 2;
      // Re-align the trailer with the heading after a geometry swap.
      v.trailerTheta = v.theta;
      v.v = Math.max(0, v.v);
      if (v.trailerYawRate !== undefined) v.trailerYawRate = 0;
      if (v.yawRate !== undefined) v.yawRate = 0;
      changed = true;
    }
    if (this.buffers) {
      writeVehicleToBuf(this.buffers.inVeh, ctrl.slotIdx, v, FLAG_ACTIVE | FLAG_EGO);
    }
    const wId = ctrl.workerId;
    if (this._pendingOps && this._pendingOps[wId]) {
      this._pendingOps[wId].push({
        kind: 'setVehicleType',
        slotIdx: ctrl.slotIdx,
        vehicleType: canonical,
      });
    }
    return canonical;
  }

  setHeavyKeepRightEnabled(enabled) {
    this.heavyKeepRightEnabled = Boolean(enabled);
    if (this.trafficManager) this.trafficManager.heavyKeepRightEnabled = this.heavyKeepRightEnabled;
    return this.heavyKeepRightEnabled;
  }

  setMixedFleetEnabled(enabled) {
    this.mixedFleetEnabled = Boolean(enabled);
    if (this.trafficManager) this.trafficManager.mixedFleetEnabled = this.mixedFleetEnabled;
    return this.mixedFleetEnabled;
  }

  static async create(options = {}) {
    const world = new ParallelSimulationWorld(options);
    try {
      await world.init();
      return world;
    } catch (err) {
      await world.destroy();
      throw err;
    }
  }

  async init() {
    this.workerCount = this._requestedWorkerCount
      ? Math.max(1, Math.round(this._requestedWorkerCount))
      : await getDefaultWorkerCount(this.useSharedBuffer);

    this.workers = await createWorkers(this.workerCount);
    this.workerLoads = new Array(this.workerCount).fill(0);
    this.workerPlanSlotCounts = Array.from({ length: this.workerCount }, () => new Int32Array(8));
    this._pendingOps = Array.from({ length: this.workerCount }, () => []);

    await this._loadScenarioImpl(this.scenarioId, this.seed, this.requestedAgentCount, this.customScenario, this.requestedPedestrianCount);
  }

  _initWorkers(workers) {
    const costmapData = this.costmap.serialize();
    const roadGraphData = this.roadGraph && this.roadGraph.enabled ? this.roadGraph.serialize() : null;
    return Promise.all(workers.map((w) => w.call({
      type: 'init',
      workerId: w.workerId,
      useShared: this.useSharedBuffer,
      maxAgents: this._maxCapacity,
      costmapData,
      roadGraphData,
      trafficLightsConfig: this.trafficLights.lights,
      trafficLightsEnabled: this.trafficLights.enabled,
      heavyKeepRightEnabled: this.heavyKeepRightEnabled,
      buffers: this.useSharedBuffer ? this.buffers : null,
    }, 'initDone')));
  }

  _enqueue(fn) {
    const next = this._opQueue.then(fn, fn);
    this._opQueue = next.catch(() => {});
    return next;
  }

  setWorkerCount(requested = null) {
    if (requested !== null && (!Number.isInteger(requested) || requested < 1 || requested > MAX_MANUAL_WORKERS)) {
      return Promise.reject(new RangeError(`workerCount must be an integer between 1 and ${MAX_MANUAL_WORKERS}`));
    }
    return this._enqueue(async () => {
      if (this._destroyed) throw new Error('Simulation world has been destroyed');
      const count = requested ?? (await getDefaultWorkerCount(this.useSharedBuffer));
      if (count !== this.workerCount) await this._resizeWorkerPool(count);
      return this.workerCount;
    });
  }

  async _resizeWorkerPool(count) {
    await this._flushSyncOps();
    const previous = this.workers;
    const kept = Math.min(previous.length, count);
    const added = count > kept ? await createWorkers(count - kept, kept) : [];
    const workers = previous.slice(0, kept).concat(added);
    const loads = new Array(count).fill(0);
    const byPlanSlot = Array.from({ length: count }, () => new Int32Array(8));
    const toExport = previous.map(() => []);
    const destinations = new Map();

    try {
      if (added.length > 0) {
        await this._initWorkers(added);
        await this._registerFlowFieldsOnWorkers(added);
        if (!this.useSharedBuffer) this._lastSentTrafficVersion = -1;
      }
      for (const agent of this.getAllAgents()) {
        // Keep the staggered schedule unchanged and balance each planning slot across the new pool.
        const planSlot = agent.planSlot;
        let workerId = 0;
        if (!agent.isEgo) {
          for (let w = 1; w < count; w++) {
            if (byPlanSlot[w][planSlot] < byPlanSlot[workerId][planSlot] ||
                (byPlanSlot[w][planSlot] === byPlanSlot[workerId][planSlot] && loads[w] < loads[workerId])) {
              workerId = w;
            }
          }
        }
        byPlanSlot[workerId][planSlot]++;
        loads[workerId]++;
        if (workerId !== agent.workerId) {
          toExport[agent.workerId].push(agent.slotIdx);
          destinations.set(agent.slotIdx, workerId);
        }
      }

      // Copy controller state before switching ownership. A failed import leaves the original pool usable.
      const exports = await Promise.all(previous.map((w, id) => toExport[id].length > 0
        ? w.call({ type: 'exportAgents', slots: toExport[id] }, 'agentsExported') : null));
      const imports = workers.map(() => []);
      for (const result of exports) {
        if (!result) continue;
        for (const agent of result.agents) imports[destinations.get(agent.slotIdx)].push(agent);
      }
      const results = await Promise.allSettled(workers.map((w, id) => imports[id].length > 0
        ? w.call({ type: 'importAgents', agents: imports[id] }, 'agentsImported') : null));
      const failure = results.find((r) => r.status === 'rejected');
      if (failure) {
        await Promise.allSettled(previous.slice(0, kept).map((w, id) => imports[id].length > 0
          ? w.call({ type: 'syncAgents', ops: imports[id].map((a) => ({ kind: 'remove', slotIdx: a.slotIdx })) }, 'syncDone')
          : null));
        throw failure.reason;
      }
    } catch (err) {
      await Promise.allSettled(added.map((w) => w.terminate()));
      throw err;
    }

    const pendingOps = workers.map(() => []);
    for (const [slotIdx, workerId] of destinations) {
      const agent = this._mirrorBySlot.get(slotIdx);
      if (agent.workerId < kept) pendingOps[agent.workerId].push({ kind: 'remove', slotIdx });
      agent.workerId = workerId;
    }
    // Synchronous UI setters can enqueue changes while workers are booting. Route them to the final owners.
    for (let id = 0; id < this._pendingOps.length; id++) {
      for (const op of this._pendingOps[id]) {
        if (op.kind === 'setTrafficLightsEnabled') {
          if (id === 0) for (const ops of pendingOps) ops.push(op);
        } else {
          const agent = this._mirrorBySlot.get(op.slotIdx);
          if (agent) pendingOps[agent.workerId].push(op);
        }
      }
    }
    this.workers = workers;
    this.workerCount = count;
    this.workerLoads = loads;
    this.workerPlanSlotCounts = byPlanSlot;
    this._pendingOps = pendingOps;
    this.stats.workerCount = count;
    this.stats.engineLabel = `${count}T·${this.useSharedBuffer ? 'SAB' : 'Msg'}`;
    await Promise.allSettled(previous.slice(kept).map((w) => w.terminate()));
  }

  async _registerFlowFieldsOnWorkers(workers) {
    if (!this.costmap.flowFieldCache || this.costmap.flowFieldCache.size === 0) return;
    const items = Array.from(this.costmap.flowFieldCache, ([key, ff]) => ff.serialize(key));
    await Promise.all(workers.map(async (w) => {
      for (let i = 0; i < items.length; i += 4) {
        await w.call({ type: 'registerFlowFields', items: items.slice(i, i + 4) }, 'flowFieldsRegistered');
      }
    }));
  }

  computePlanInterval(totalAgents) {
    return totalAgents > 24 ? 5 : 4;
  }

  _allocateSlot(isEgo = false) {
    if (isEgo) return 0;
    if (this._freeSlots.length > 0) {
      this._freeSlots.sort((a, b) => a - b);
      const s = this._freeSlots.shift();
      if (s + 1 > this._highWater) this._highWater = s + 1;
      return s;
    }
    const s = this._highWater++;
    return s;
  }

  _ensureRosterCaches() {
    if (!this._rosterCacheDirty) return;
    const sorted = Array.from(this._mirrorBySlot.keys()).sort((a, b) => a - b);
    const agents = new Array(sorted.length);
    const vehicles = new Array(sorted.length);
    for (let i = 0; i < sorted.length; i++) {
      const m = this._mirrorBySlot.get(sorted[i]);
      agents[i] = m;
      vehicles[i] = m.vehicle;
    }
    this._sortedSlots = sorted;
    this._allAgentsCache = agents;
    this._allVehiclesCache = vehicles;
    this._rosterCacheDirty = false;
  }

  _releaseSlot(slotIdx) {
    if (slotIdx === 0) return;
    this._mirrorBySlot.delete(slotIdx);
    this._rosterCacheDirty = true;
    this._spatialGridValid = false;
    this.buffers.inVeh[slotIdx * VEH_STRIDE + 15] = 0;
    this.buffers.outVeh[slotIdx * VEH_STRIDE + 15] = 0;
    this.buffers.trajLen[slotIdx] = 0;
    this._freeSlots.push(slotIdx);
  }

  _pickWorkerAndPlanSlot(isEgo = false) {
    if (isEgo) {
      this.workerLoads[0]++;
      this.workerPlanSlotCounts[0][0]++;
      return { workerId: 0, planSlot: 0 };
    }
    let bestW = 0;
    let minLoad = this.workerLoads[0];
    for (let w = 1; w < this.workerCount; w++) {
      if (this.workerLoads[w] < minLoad) {
        minLoad = this.workerLoads[w];
        bestW = w;
      }
    }
    const counts = this.workerPlanSlotCounts[bestW];
    let bestSlot = 0;
    let minSC = counts[0];
    for (let s = 1; s < this.planInterval; s++) {
      if (counts[s] < minSC) {
        minSC = counts[s];
        bestSlot = s;
      }
    }
    this.workerLoads[bestW]++;
    counts[bestSlot]++;
    return { workerId: bestW, planSlot: bestSlot };
  }

  _releaseWorkerAndPlanSlot(workerId, planSlot) {
    this.workerLoads[workerId] = Math.max(0, this.workerLoads[workerId] - 1);
    const counts = this.workerPlanSlotCounts[workerId];
    if (planSlot >= 0 && planSlot < counts.length) {
      counts[planSlot] = Math.max(0, counts[planSlot] - 1);
    }
  }

  _collectInitialFlowFieldTasks() {
    const tasks = [];
    const seen = new Set();
    const addTask = (x, y, radius, goalLevel = 0) => {
      const key = flowFieldCacheKey(x, y, radius, goalLevel);
      if (seen.has(key)) return;
      seen.add(key);
      tasks.push({ key, x, y, radius, goalLevel });
    };

    addTask(this.scenario.goal.x, this.scenario.goal.y, this.scenario.goal.radius || 4.5, this.scenario.goal.level || 0);
    if (this.scenario.entryPortals && this.scenario.exitPortals && this.scenario.exitPortals.length >= 2) {
      for (const p of this.scenario.exitPortals) addTask(p.x, p.y, 5.2, p.level || 0);
    } else if (this.scenario.networkNodes && this.scenario.networkNodes.length >= 2) {
      for (const n of this.scenario.networkNodes) addTask(n.x, n.y, 5.0, n.level || 0);
    } else {
      for (const r of this.scenario.npcRoutes || []) addTask(r.goal.x, r.goal.y, 4.8, r.goal.level || 0);
    }
    return tasks;
  }

  async _prewarmFlowFieldsParallel(tasks) {
    if (tasks.length === 0) return;
    let nextIdx = 0;
    const allItems = [];

    await Promise.all(
      this.workers.map(async (w, wId) => {
        while (true) {
          const idx = nextIdx++;
          if (idx >= tasks.length) break;
          const r = await w.call({ type: 'buildFlowFields', tasks: [tasks[idx]] }, 'flowFieldsBuilt');
          for (let i = 0; i < r.items.length; i++) {
            const item = r.items[i];
            const ff = FlowField.fromSerialized(this.costmap, item);
            registerCachedFlowField(this.costmap, item.cacheKey, ff);
            allItems.push({ owner: wId, item });
          }
        }
      })
    );

    await Promise.all(
      this.workers.map((w, wId) => {
        const foreign = [];
        for (let i = 0; i < allItems.length; i++) {
          if (allItems[i].owner !== wId) foreign.push(allItems[i].item);
        }
        if (foreign.length === 0) return Promise.resolve();
        return w.call({ type: 'registerFlowFields', items: foreign }, 'flowFieldsRegistered');
      })
    );
  }

  async _ensureFlowField(x, y, radius = 4.5, goalLevel = 0) {
    const key = flowFieldCacheKey(x, y, radius, goalLevel);
    if (this.costmap.flowFieldCache && this.costmap.flowFieldCache.has(key)) {
      return { key, ff: this.costmap.flowFieldCache.get(key) };
    }
    const r = await this.workers[0].call(
      { type: 'buildFlowFields', tasks: [{ key, x, y, radius, goalLevel }] },
      'flowFieldsBuilt'
    );
    const item = r.items[0];
    const ff = FlowField.fromSerialized(this.costmap, item);
    registerCachedFlowField(this.costmap, key, ff);
    if (this.workerCount > 1) {
      await Promise.all(
        this.workers.slice(1).map((w) =>
          w.call({ type: 'registerFlowFields', items: [item] }, 'flowFieldsRegistered')
        )
      );
    }
    return { key, ff };
  }

  _vehicleClearanceExtra(vehicleType) {
    if (!vehicleType) return 0;
    const spec = getTypeSpec(vehicleType);
    if (!spec) return 0;
    const total = specTotalLength(spec);
    return Math.max(0, (total - 4.4) * 0.5);
  }

  _spawnClearance(vehOrType, x, y, theta, minClear, level, mode = 'spawn', opts = null) {
    const tm = this.trafficManager;
    const typeKey = typeof vehOrType === 'string'
      ? vehOrType
      : (vehOrType && (vehOrType.vehicleType || vehOrType.vehicleTypeId));
    const extra = this._vehicleClearanceExtra(typeKey);
    const queryR = minClear + extra + 4.5;
    const nearby = this.spatialGrid.queryRadius(x, y, queryR, this._queryBuf);
    const baseOpts = opts && typeof opts === 'object' ? opts : {};
    return tm.spawnClearance(vehOrType, { x, y, theta, level }, minClear, {
      mode,
      egoVehicle: null,
      vehicles: nearby,
      stalledCars: this.stalledCars,
      ...baseOpts,
    });
  }

  _canSpawnAt(x, y, minClear = 12.0, level = 0, vehicleType = null, opts = null) {
    const theta = opts && opts.theta !== undefined ? opts.theta : 0;
    return this._spawnClearance(vehicleType || 'car', x, y, theta, minClear, level, 'spawn', opts);
  }

  _canSpawnAtPose(pose, minClear = 12.0, vehicleType = null, opts = null) {
    return this._spawnClearance(
      vehicleType || pose.vehicleType || 'car',
      pose.x,
      pose.y,
      pose.theta || 0,
      minClear,
      pose.level || 0,
      'spawn',
      opts
    );
  }

  _hasVehicleAheadInLane(x, y, theta, minAhead = 13.0, level = 0, vehicleType = null, opts = null) {
    return !this._spawnClearance(vehicleType || 'car', x, y, theta, minAhead, level, 'ahead', opts);
  }

  _insertVehicleIntoSpatialGrid(veh) {
    const list = [];
    for (const m of this._mirrorBySlot.values()) list.push(m.vehicle);
    list.push(veh);
    this.spatialGrid.rebuild(list, list.length);
  }

  _createMirrorAgent(opts) {
    const veh = new Vehicle(opts.vehicle);
    if (typeof veh.setVehicleType === 'function') {
      const spec = getTypeSpec(opts.vehicle.vehicleType || 'car') || FALLBACK_CAR_SPEC;
      if (veh.vehicleType !== spec.key) veh.setVehicleType(spec.key);
    } else if (opts.vehicle.vehicleType !== undefined && veh.vehicleType === undefined) {
      veh.vehicleType = opts.vehicle.vehicleType;
    }
    if (opts.vehicle.trailerTheta !== undefined && Number.isFinite(opts.vehicle.trailerTheta)) {
      veh.trailerTheta = opts.vehicle.trailerTheta;
    } else if (!Number.isFinite(veh.trailerTheta)) {
      veh.trailerTheta = veh.theta;
    }
    const agent = {
      vehicle: veh,
      isEgo: Boolean(opts.isEgo),
      presetId: opts.presetId,
      driverParams: { ...opts.driverParams },
      baseRuleWeight: opts.baseRuleWeight !== undefined ? opts.baseRuleWeight : opts.driverParams.ruleWeight,
      baseSvo: opts.baseSvo !== undefined ? opts.baseSvo : (opts.driverParams.svo ?? 0.45),
      seed: opts.seed,
      slotIdx: opts.slotIdx,
      workerId: opts.workerId,
      planSlot: opts.planSlot,
      idNum: opts.idNum,
      routeIndex: opts.routeIndex !== undefined ? opts.routeIndex : -1,
      goal: { ...opts.goal },
      goalNodeIndex: opts.goalNodeIndex !== undefined ? opts.goalNodeIndex : -1,
      flowField: opts.flowField,
      navSession: null,
      navSummary: null,
      _corridorViewKey: '',
      mode: opts.isEgo ? 'MPPI 巡航' : 'MPPI 巡航',
      lastPlanMs: 0,
      stuckTotalSec: 0,
      waitingAtRedLight: false,
      queuedBehindRedLight: false,
      waitingInQueue: false,
      hybridTriggers: 0,
      phantomTriggers: 0,
      roadClass: 0,
      lastPerception: createEmptyPerception(),
      lastInteractions: [],
      lastLaneSummary: null,
      hybridPath: [],
      mppi: { lastSamples: [], lastBestTraj: [] },
    };
    this._mirrorBySlot.set(opts.slotIdx, agent);
    this._rosterCacheDirty = true;
    this._spatialGridValid = false;
    writeVehicleToBuf(this.buffers.inVeh, opts.slotIdx, veh, FLAG_ACTIVE | (opts.isEgo ? FLAG_EGO : 0));
    this.buffers.idNums[opts.slotIdx] = opts.idNum;
    return agent;
  }

  _prepareSpawnPose(start, vehicleType = null) {
    const tm = this.trafficManager;
    const reqType = vehicleType !== null && vehicleType !== undefined
      ? vehicleType
      : (this.mixedFleetEnabled ? null : 'car');
    if (tm && typeof tm.prepareSpawn === 'function') {
      const pose = tm.prepareSpawn(start, this.heavyKeepRightEnabled, reqType);
      if (!pose) return null;
      const rawType = pose.vehicleType !== undefined && pose.vehicleType !== null
        ? pose.vehicleType
        : (reqType || 'car');
      const spec = getTypeSpec(rawType) || getTypeSpec('car');
      return {
        x: pose.x,
        y: pose.y,
        theta: pose.theta,
        level: pose.level || 0,
        vehicleType: spec.key || 'car',
      };
    }
    const spec = getTypeSpec(reqType || 'car') || getTypeSpec('car');
    return {
      x: start.x,
      y: start.y,
      theta: start.theta,
      level: start.level || 0,
      vehicleType: spec.key || 'car',
    };
  }

  _spawnBackgroundAgents(targetTotal, simTime, isInitial = false) {
    const tm = this.trafficManager;
    const desiredNpc = Math.max(0, targetTotal - 1);
    const currentNpc = this._mirrorBySlot.size - 1;
    let needed = desiredNpc - currentNpc;
    if (needed <= 0) return;

    const vehiclesList = [];
    for (const m of this._mirrorBySlot.values()) vehiclesList.push(m.vehicle);
    this.spatialGrid.rebuild(vehiclesList, vehiclesList.length);

    const addOne = (spawn, goal, speedOverride, routeIndex, goalNodeIndex, initSpeedRatio, initSpeedCap) => {
      const idx = tm.idSeq++;
      const presetId = PERSONALITY_CYCLE[(idx - 1) % PERSONALITY_CYCLE.length];
      const base = DRIVER_PRESETS[presetId];
      const jitter = (tm.rng() - 0.5) * 1.1;
      const targetSpeed = Math.max(
        5.2,
        Math.min(11.4, (speedOverride !== null ? speedOverride : base.targetSpeed) + jitter * 0.65)
      );
      const driverParams = {
        ...base,
        targetSpeed,
        patienceSec: Math.max(0.7, base.patienceSec + (tm.rng() - 0.5) * 0.6),
        svo: Math.max(-0.25, Math.min(1.0, (base.svo ?? 0.45) + (tm.rng() - 0.5) * 0.45)),
      };
      const spawnLv = spawn.level || 0;
      const spawnZ = this.costmap.sampleElevation(spawn.x, spawn.y, spawnLv);
      const goalLv = goal.level || 0;
      const initV = this.costmap.hasRoadHierarchy
        ? Math.min((this.costmap.getEffectiveSpeedLimit(spawn.x, spawn.y, spawnLv) || targetSpeed) * 0.72, spawnLv > 0 ? 10.2 : 6.2)
        : Math.min(targetSpeed * initSpeedRatio, initSpeedCap);
      const spawnType = spawn.vehicleType || 'car';
      const vehOpts = {
        id: `agent-${idx}`,
        x: spawn.x,
        y: spawn.y,
        theta: spawn.theta,
        level: spawnLv,
        z: spawnZ,
        v: initV,
        color: PERSONALITY_COLORS[presetId],
        routeIndex,
        desiredSpeed: targetSpeed,
        vehicleType: spawnType,
        trailerTheta: spawn.theta,
        maxTrail: 36,
      };
      const goalRadius = tm.isPortalMode || tm.isNetworkMode ? 5.2 : 4.8;
      const useTbt = Boolean(this.roadGraph && this.roadGraph.enabled);
      const ffKey = useTbt ? null : flowFieldCacheKey(goal.x, goal.y, goalRadius, goalLv);
      const ff = useTbt ? makeGoalProxy(goal.x, goal.y, goalRadius, goalLv) : this.costmap.flowFieldCache.get(ffKey);
      const slotIdx = this._allocateSlot(false);
      const { workerId, planSlot } = this._pickWorkerAndPlanSlot(false);
      const seed = this.seed + idx * 73;

      const mirror = this._createMirrorAgent({
        vehicle: vehOpts,
        isEgo: false,
        presetId,
        driverParams,
        baseRuleWeight: driverParams.ruleWeight,
        baseSvo: driverParams.svo,
        seed,
        slotIdx,
        workerId,
        planSlot,
        idNum: idx,
        routeIndex,
        goal: { x: goal.x, y: goal.y, radius: goalRadius, level: goalLv },
        goalNodeIndex,
        flowField: ff,
      });

      this._pendingOps[workerId].push({
        kind: 'add',
        slotIdx,
        idNum: idx,
        isEgo: false,
        vehicle: vehOpts,
        presetId,
        driverParams,
        baseRuleWeight: driverParams.ruleWeight,
        baseSvo: driverParams.svo,
        seed,
        planSlot,
        routeIndex,
        goal: { x: goal.x, y: goal.y, radius: goalRadius, level: goalLv },
        goalNodeIndex,
        flowFieldKey: ffKey,
        simTime,
      });

      vehiclesList.push(mirror.vehicle);
      this.spatialGrid.rebuild(vehiclesList, vehiclesList.length);
      needed--;
    };

    if (tm.isPortalMode) {
      if (isInitial) {
        const pool = [...(this.scenario.interiorSpawns || []), ...this.scenario.entryPortals];
        const order = tm.shuffleIndices(pool.length);
        const minClear = targetTotal > 80 ? 10.5 : 13.5;
        for (let i = 0; i < order.length && needed > 0; i++) {
          const prep = this._prepareSpawnPose(pool[order[i]], null);
          if (!prep) continue;
          const sLv = prep.level || 0;
          if (!this._canSpawnAtPose(prep, minClear, prep.vehicleType)) continue;
          const pick = tm.pickForwardExit(prep.x, prep.y, prep.theta, null, sLv);
          addOne(prep, pick.node, null, -1, pick.index, 0.72, 6.2);
        }
        if (needed > 0 && this.scenario.extraSpawns && this.scenario.extraSpawns.length > 0) {
          const extras = this.scenario.extraSpawns;
          const eOrder = tm.shuffleIndices(extras.length);
          const extraClear = targetTotal > 80 ? 10.5 : 12.0;
          for (let i = 0; i < eOrder.length && needed > 0; i++) {
            const prep = this._prepareSpawnPose(extras[eOrder[i]], null);
            if (!prep) continue;
            const sLv = prep.level || 0;
            if (!this._canSpawnAtPose(prep, extraClear, prep.vehicleType)) continue;
            const pick = tm.pickForwardExit(prep.x, prep.y, prep.theta, null, sLv);
            addOne(prep, pick.node, null, -1, pick.index, 0.72, 6.2);
          }
        }
        return;
      }

      const entries = this.scenario.entryPortals;
      const order = tm.shuffleIndices(entries.length);
      for (let i = 0; i < order.length && needed > 0; i++) {
        const prep = this._prepareSpawnPose(entries[order[i]], null);
        if (!prep) continue;
        const eLv = prep.level || 0;
        if (!this._canSpawnAtPose(prep, 15.0, prep.vehicleType)) continue;
        if (this._hasVehicleAheadInLane(prep.x, prep.y, prep.theta, 13.0, eLv, prep.vehicleType)) continue;
        const pick = tm.pickForwardExit(prep.x, prep.y, prep.theta, null, eLv);
        addOne(prep, pick.node, null, -1, pick.index, 0.68, 5.8);
      }
      if (needed > 20) {
        const fallback =
          this.scenario.extraSpawns && this.scenario.extraSpawns.length > 0
            ? this.scenario.extraSpawns
            : (this.scenario.interiorSpawns || []);
        if (fallback.length > 0) {
          const fOrder = tm.shuffleIndices(fallback.length);
          for (let i = 0; i < fOrder.length && needed > 0; i++) {
            const prep = this._prepareSpawnPose(fallback[fOrder[i]], null);
            if (!prep) continue;
            const sLv = prep.level || 0;
            if (!this._canSpawnAtPose(prep, 11.5, prep.vehicleType)) continue;
            const pick = tm.pickForwardExit(prep.x, prep.y, prep.theta, null, sLv);
            addOne(prep, pick.node, null, -1, pick.index, 0.68, 5.8);
          }
        }
      }
      return;
    }

    if (tm.isNetworkMode) {
      const nodes = this.scenario.networkNodes;
      let attempts = 0;
      while (needed > 0 && attempts < nodes.length * 3) {
        attempts++;
        const startIdx = Math.floor(tm.rng() * nodes.length);
        const prep = this._prepareSpawnPose(nodes[startIdx], null);
        if (!prep) continue;
        if (!this._canSpawnAtPose(prep, 12.5, prep.vehicleType)) continue;
        const pick = tm.pickDistantNode(prep.x, prep.y, startIdx, 58);
        addOne(prep, pick.node, null, -1, pick.index, 0.5, 4.0);
      }
      return;
    }

    const routes = this.scenario.npcRoutes || [];
    if (routes.length === 0) return;
    let attempts = 0;
    while (needed > 0 && attempts < routes.length * 2) {
      attempts++;
      const rIdx = (this._mirrorBySlot.size - 1) % routes.length;
      const route = routes[rIdx];
      const prep = this._prepareSpawnPose(route.spawn, null);
      if (prep && this._canSpawnAtPose(prep, 13.0, prep.vehicleType)) {
        addOne(prep, route.goal, route.speed, rIdx, -1, 0.5, 4.0);
        continue;
      }
      let found = -1;
      let altPrep = null;
      for (let j = 0; j < routes.length; j++) {
        const candidate = this._prepareSpawnPose(routes[j].spawn, null);
        if (candidate && this._canSpawnAtPose(candidate, 13.0, candidate.vehicleType)) {
          found = j;
          altPrep = candidate;
          break;
        }
      }
      if (found < 0) break;
      const alt = routes[found];
      addOne(altPrep, alt.goal, alt.speed, found, -1, 0.5, 4.0);
    }
  }

  async _loadScenarioImpl(scenarioId, seed = this.seed, agentCountOverride = null, customScenario = null, pedCountOverride = null) {
    const t0 = typeof performance !== 'undefined' ? performance.now() : Date.now();
    this.scenarioId = customScenario ? customScenario.id : scenarioId;
    this.seed = seed;
    this.customScenario = customScenario;
    this.scenario = customScenario || createScenario(scenarioId);
    this.costmap = new CostMap(this.scenario, { useSharedBuffer: this.useSharedBuffer });
    this.trafficLights = new TrafficLightManager(this.scenario);

    const desiredTotal = agentCountOverride !== null
      ? Math.max(1, Math.min(this.scenario.maxAgentCount || 200, agentCountOverride))
      : this.scenario.defaultAgentCount || 22;
    this.planInterval = this.computePlanInterval(desiredTotal);
    this._maxCapacity = Math.max(64, this.scenario.maxAgentCount || 256, desiredTotal + 32);

    this.roadGraph = buildRoadGraph(this.scenario, this.costmap);
    this.corridorCache = this.roadGraph.enabled ? new CorridorFlowFieldCache(384) : null;
    this.buffers = createDynamicBuffers(
      this._maxCapacity,
      this.useSharedBuffer,
      this.roadGraph.enabled ? this.roadGraph.edgeCount : 0
    );
    if (this.roadGraph.enabled) {
      this.trafficState = new TrafficStateEstimator(this.roadGraph, {
        useSharedBuffer: this.useSharedBuffer,
        edgeTravelTime: this.buffers.edgeTravelTime,
        edgeSpeedRatio: this.buffers.edgeSpeedRatio,
      });
      this.trafficState.setCongestionAware(this.congestionAware);
      this._lastSentTrafficVersion = -1;
    } else {
      this.trafficState = null;
      this._lastSentTrafficVersion = -1;
    }
    this.spatialGrid = new SpatialGrid(this.costmap.worldWidth, this.costmap.worldHeight, 16, this._maxCapacity);
    this.pedSpatialGrid = new SpatialGrid(this.costmap.worldWidth, this.costmap.worldHeight, 16, MAX_PEDESTRIANS);
    this.pedestrianManager = new PedestrianManager(this.scenario, this.seed, pedCountOverride);
    this.pedSpatialGrid.rebuild(this.pedestrianManager.pedestrians, this.pedestrianManager.pedestrians.length);

    this.stalledCars = (this.scenario.stalledCars || []).map((c) => {
      const hasExplicitType = c.vehicleType !== undefined && c.vehicleType !== null;
      const spec = getTypeSpec(hasExplicitType ? c.vehicleType : 'car') || FALLBACK_CAR_SPEC;
      const opts = {
        id: c.id,
        x: c.x,
        y: c.y,
        theta: c.theta || 0,
        level: c.level || 0,
        z: c.z !== undefined ? c.z : this.costmap.sampleElevation(c.x, c.y, c.level || 0),
        v: 0,
        vehicleType: spec.key || 'car',
        trailerTheta: c.trailerTheta !== undefined ? c.trailerTheta : (c.theta || 0),
        color: '#f59e0b',
        isStalled: true,
        maxTrail: 1,
      };
      if (c.length !== undefined || !hasExplicitType) opts.length = c.length || 4.4;
      if (c.width !== undefined || !hasExplicitType) opts.width = c.width || 1.95;
      return new Vehicle(opts);
    });
    this._stalledDirty = true;

    this._egoTypeSyncSeq = 0;
    this._egoTypeDispatchSeq = 0;
    this._mirrorBySlot.clear();
    this._sortedSlots = [];
    this._allAgentsCache = [];
    this._allVehiclesCache = [];
    this._rosterCacheDirty = true;
    this._spatialGridValid = false;
    this._freeSlots = [];
    this._highWater = 1;
    this.workerLoads.fill(0);
    for (let w = 0; w < this.workerCount; w++) {
      this.workerPlanSlotCounts[w].fill(0);
      this._pendingOps[w] = [];
    }

    await this._initWorkers(this.workers);

    if (!this.roadGraph.enabled) {
      const ffTasks = this._collectInitialFlowFieldTasks();
      await this._prewarmFlowFieldsParallel(ffTasks);
    }

    this.trafficManager = new TrafficManager(this.scenario, this.costmap, this.seed, {
      skipFlowFieldPrewarm: true,
      roadGraph: this.roadGraph,
      corridorCache: this.corridorCache,
      trafficState: this.trafficState,
      heavyKeepRightEnabled: this.heavyKeepRightEnabled,
      mixedFleetEnabled: this.mixedFleetEnabled,
    });
    this.trafficManager.targetCount = Math.max(0, desiredTotal - 1);

    // Slot 0 = Ego
    const goalRadius = this.scenario.goal.radius || 4.5;
    const goalLevel = this.scenario.goal.level || 0;
    const egoStartLv = this.scenario.egoStart.level || 0;
    const egoStartZ = this.costmap.sampleElevation(this.scenario.egoStart.x, this.scenario.egoStart.y, egoStartLv);
    const useTbt = Boolean(this.roadGraph.enabled);
    const egoFfKey = useTbt ? null : flowFieldCacheKey(this.scenario.goal.x, this.scenario.goal.y, goalRadius, goalLevel);
    const egoFf = useTbt
      ? makeGoalProxy(this.scenario.goal.x, this.scenario.goal.y, goalRadius, goalLevel)
      : this.costmap.flowFieldCache.get(egoFfKey);
    const egoVehOpts = {
      id: 'ego',
      x: this.scenario.egoStart.x,
      y: this.scenario.egoStart.y,
      theta: this.scenario.egoStart.theta,
      level: egoStartLv,
      z: egoStartZ,
      v: this.costmap.hasRoadHierarchy && egoStartLv > 0 ? 8.5 : 2.2,
      color: '#38bdf8',
      isEgo: true,
      vehicleType: this.egoVehicleType,
      trailerTheta: this.scenario.egoStart.theta || 0,
      maxTrail: 260,
    };
    const egoSlot = this._allocateSlot(true);
    const egoAssign = this._pickWorkerAndPlanSlot(true);
    this.egoController = this._createMirrorAgent({
      vehicle: egoVehOpts,
      isEgo: true,
      presetId: this.presetId,
      driverParams: this.driverParams,
      baseRuleWeight: this.driverParams.ruleWeight,
      baseSvo: this.driverParams.svo,
      seed: this.seed,
      slotIdx: egoSlot,
      workerId: egoAssign.workerId,
      planSlot: egoAssign.planSlot,
      idNum: 0,
      goal: { x: this.scenario.goal.x, y: this.scenario.goal.y, radius: goalRadius, level: goalLevel },
      flowField: egoFf,
    });
    this._pendingOps[egoAssign.workerId].push({
      kind: 'add',
      slotIdx: egoSlot,
      idNum: 0,
      isEgo: true,
      vehicle: egoVehOpts,
      presetId: this.presetId,
      driverParams: { ...this.driverParams },
      baseRuleWeight: this.driverParams.ruleWeight,
      baseSvo: this.driverParams.svo,
      seed: this.seed,
      planSlot: egoAssign.planSlot,
      goal: { x: this.scenario.goal.x, y: this.scenario.goal.y, radius: goalRadius, level: goalLevel },
      flowFieldKey: egoFfKey,
      simTime: 0,
    });

    this._spawnBackgroundAgents(desiredTotal, 0, true);
    await this._flushSyncOps();

    this.inspectedAgentId = 'ego';
    this.frameCount = 0;
    this.simTime = 0;
    this.goalHoldTimer = 0;
    this.goalExitCursor = 0;
    this.egoCooldown = 0;
    this.pairCooldowns.clear();
    this._prevRedStopIds.clear();

    const loadMs = (typeof performance !== 'undefined' ? performance.now() : Date.now()) - t0;
    const modeTag = this.useSharedBuffer ? 'SAB' : 'Msg';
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
      totalAgents: this._mirrorBySlot.size,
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
      distToGoal: Math.hypot(this.ego.x - this.egoFlowField.goalX, this.ego.y - this.egoFlowField.goalY),
      loadMs,
      lastStepWallMs: 0,
      workerMinMs: 0,
      workerMaxMs: 0,
      workerCount: this.workerCount,
      useSharedBuffer: this.useSharedBuffer,
      engineLabel: `${this.workerCount}T·${modeTag}`,
    };
  }

  loadScenario(scenarioId, seed = this.seed, agentCountOverride = null, customScenario = null, pedCountOverride = null) {
    return this._enqueue(() => this._loadScenarioImpl(scenarioId, seed, agentCountOverride, customScenario, pedCountOverride));
  }

  get pedestrians() {
    return this.pedestrianManager ? this.pedestrianManager.pedestrians : [];
  }

  setPedestrianCount(count) {
    if (!this.pedestrianManager) return 0;
    const n = this.pedestrianManager.setTargetCount(count);
    this.pedSpatialGrid.rebuild(this.pedestrianManager.pedestrians, n);
    this.stats.totalPedestrians = n;
    return n;
  }

  async _flushSyncOps() {
    const tasks = [];
    for (let w = 0; w < this.workerCount; w++) {
      const ops = this._pendingOps[w];
      if (!ops || ops.length === 0) continue;
      this._pendingOps[w] = [];
      tasks.push(this.workers[w].call({ type: 'syncAgents', ops }, 'syncDone'));
    }
    if (tasks.length > 0) await Promise.all(tasks);
  }

  get ego() {
    return this.egoController.vehicle;
  }

  get egoFlowField() {
    return this.egoController.flowField;
  }

  getAllAgents() {
    this._ensureRosterCaches();
    return this._allAgentsCache;
  }

  getInspectedAgent() {
    if (this.inspectedAgentId === 'ego') return this.egoController;
    for (const a of this._mirrorBySlot.values()) {
      if (a.vehicle.id === this.inspectedAgentId) return a;
    }
    this.inspectedAgentId = 'ego';
    return this.egoController;
  }

  setInspectedAgent(id) {
    if (id === 'ego') {
      this.inspectedAgentId = 'ego';
      for (const a of this._mirrorBySlot.values()) {
        if (!a.isEgo && a.lastInteractions && a.lastInteractions.length > 0) a.lastInteractions = [];
        if (!a.isEgo && a.lastLaneSummary !== null) a.lastLaneSummary = null;
      }
      return true;
    }
    let found = false;
    for (const a of this._mirrorBySlot.values()) {
      if (a.vehicle.id === id) {
        found = true;
      }
    }
    if (!found) return false;
    this.inspectedAgentId = id;
    for (const a of this._mirrorBySlot.values()) {
      if (a.vehicle.id !== id && a.lastInteractions && a.lastInteractions.length > 0) a.lastInteractions = [];
      if (a.vehicle.id !== id && a.lastLaneSummary !== null) a.lastLaneSummary = null;
    }
    return true;
  }

  findAnyAgentAt(x, y, maxDist = 3.6) {
    let best = null;
    let bestD = maxDist;
    let bestLv = -1;
    for (const a of this._mirrorBySlot.values()) {
      const v = a.vehicle;
      const d = Math.hypot(x - v.x, y - v.y);
      const lv = v.level || 0;
      if (d < maxDist && (lv > bestLv || (lv === bestLv && d < bestD))) {
        bestD = d;
        bestLv = lv;
        best = a;
      }
    }
    return best;
  }

  setAgentCount(totalCount) {
    return this._enqueue(async () => {
      const clamped = Math.max(1, Math.min(this.scenario.maxAgentCount || 200, Math.round(totalCount)));
      const newInterval = this.computePlanInterval(clamped);
      const intervalChanged = newInterval !== this.planInterval;
      this.planInterval = newInterval;
      this.trafficManager.targetCount = Math.max(0, clamped - 1);

      while (this._mirrorBySlot.size > clamped) {
        let removeSlot = -1;
        for (const s of this._mirrorBySlot.keys()) {
          if (s !== 0 && s > removeSlot) removeSlot = s;
        }
        if (removeSlot < 0) break;
        const m = this._mirrorBySlot.get(removeSlot);
        this._pendingOps[m.workerId].push({ kind: 'remove', slotIdx: removeSlot });
        this._releaseWorkerAndPlanSlot(m.workerId, m.planSlot);
        this._releaseSlot(removeSlot);
      }

      if (intervalChanged) {
        for (let w = 0; w < this.workerCount; w++) this.workerPlanSlotCounts[w].fill(0);
        for (const m of this._mirrorBySlot.values()) {
          if (m.isEgo) {
            m.planSlot = 0;
            this.workerPlanSlotCounts[m.workerId][0]++;
          } else {
            const counts = this.workerPlanSlotCounts[m.workerId];
            let bestS = 0;
            for (let s = 1; s < this.planInterval; s++) {
              if (counts[s] < counts[bestS]) bestS = s;
            }
            m.planSlot = bestS;
            counts[bestS]++;
            this._pendingOps[m.workerId].push({ kind: 'setPlanSlot', slotIdx: m.slotIdx, planSlot: bestS });
          }
        }
      }

      if (this._mirrorBySlot.size < clamped) {
        this._spawnBackgroundAgents(clamped, this.simTime, false);
      }

      await this._flushSyncOps();
      this.stats.totalAgents = this._mirrorBySlot.size;
      return this.stats.totalAgents;
    });
  }

  applyPreset(presetId) {
    if (!DRIVER_PRESETS[presetId]) return;
    this.presetId = presetId;
    this.driverParams = { ...DRIVER_PRESETS[presetId] };
    this.egoController.presetId = presetId;
    this.egoController.driverParams = { ...DRIVER_PRESETS[presetId] };
    this.egoController.baseRuleWeight = this.driverParams.ruleWeight;
    this.egoController.baseSvo = this.driverParams.svo;
    this._pendingOps[this.egoController.workerId].push({
      kind: 'setParams',
      slotIdx: 0,
      presetId,
      driverParams: { ...this.driverParams },
      baseRuleWeight: this.driverParams.ruleWeight,
      baseSvo: this.driverParams.svo,
    });
  }

  setParam(key, value) {
    const v = Number(value);
    this.driverParams[key] = v;
    this.egoController.driverParams[key] = v;
    if (key === 'ruleWeight') {
      this.setFleetLawfulness(v);
      return;
    }
    if (key === 'svo') {
      this.setFleetSvo(v);
      return;
    }
    this._pendingOps[this.egoController.workerId].push({
      kind: 'setParams',
      slotIdx: 0,
      driverParams: { ...this.egoController.driverParams },
    });
  }

  setFleetLawfulness(ruleWeight) {
    const base = DRIVER_PRESETS[this.presetId]?.ruleWeight || 1.15;
    const scale = Math.max(0.1, Number(ruleWeight) / base);
    this.driverParams.ruleWeight = Number(ruleWeight);
    this.egoController.driverParams.ruleWeight = Number(ruleWeight);
    for (const m of this._mirrorBySlot.values()) {
      if (m.isEgo) {
        this._pendingOps[m.workerId].push({
          kind: 'setParams',
          slotIdx: 0,
          ruleWeight: this.driverParams.ruleWeight,
        });
      } else {
        const nextRw = Math.max(0.1, Math.min(2.4, m.baseRuleWeight * scale));
        m.driverParams.ruleWeight = nextRw;
        this._pendingOps[m.workerId].push({
          kind: 'setParams',
          slotIdx: m.slotIdx,
          ruleWeight: nextRw,
        });
      }
    }
  }

  setFleetSvo(svo) {
    const base = DRIVER_PRESETS[this.presetId]?.svo ?? 0.45;
    const clamped = Math.max(-0.25, Math.min(1.0, Number(svo)));
    const delta = clamped - base;
    this.driverParams.svo = clamped;
    this.egoController.driverParams.svo = clamped;
    for (const m of this._mirrorBySlot.values()) {
      if (m.isEgo) {
        this._pendingOps[m.workerId].push({
          kind: 'setParams',
          slotIdx: 0,
          svo: clamped,
        });
      } else {
        const baseA = m.baseSvo !== undefined ? m.baseSvo : (m.driverParams.svo ?? 0.45);
        const nextSvo = Math.max(-0.25, Math.min(1.0, baseA + delta));
        m.driverParams.svo = nextSvo;
        this._pendingOps[m.workerId].push({
          kind: 'setParams',
          slotIdx: m.slotIdx,
          svo: nextSvo,
        });
      }
    }
  }

  setTrafficLightsEnabled(enabled) {
    this.trafficLights.setEnabled(enabled);
    if (this.trafficState) {
      this.trafficState.setTrafficLightsEnabled(enabled);
    }
    if (!enabled) {
      this._prevRedStopIds.clear();
      for (const m of this._mirrorBySlot.values()) {
        m.waitingAtRedLight = false;
        m.queuedBehindRedLight = false;
        m.waitingInQueue = false;
      }
    }
    for (let w = 0; w < this.workerCount; w++) {
      this._pendingOps[w].push({ kind: 'setTrafficLightsEnabled', enabled: Boolean(enabled) });
    }
  }

  setGoal(x, y, radius = 4.5, level = 0) {
    return this._enqueue(async () => {
      const snapped = this.costmap.getNearestWalkable(x, y, 12, level);
      if (!snapped) return false;
      if (this.roadGraph && this.roadGraph.enabled) {
        this.egoController.goal = { x: snapped.x, y: snapped.y, radius, level };
        this.egoController.flowField = makeGoalProxy(snapped.x, snapped.y, radius, level);
        this.egoController.navSession = null;
        this.egoController.navSummary = null;
        this.egoController._corridorViewKey = '';
        this.scenario.goal = { x: snapped.x, y: snapped.y, radius, level };
        this.stats.goalReached = false;
        this.goalHoldTimer = 0;
        this._pendingOps[0].push({
          kind: 'setGoal',
          slotIdx: 0,
          x: snapped.x,
          y: snapped.y,
          radius,
          goalLevel: level,
          flowFieldKey: null,
          simTime: this.simTime,
        });
        await this._flushSyncOps();
        return true;
      }
      const { key, ff } = await this._ensureFlowField(snapped.x, snapped.y, radius, level);
      this.egoController.goal = { x: ff.goalX, y: ff.goalY, radius, level };
      this.egoController.flowField = ff;
      this.scenario.goal = { x: ff.goalX, y: ff.goalY, radius, level };
      this.stats.goalReached = false;
      this.goalHoldTimer = 0;
      this._pendingOps[0].push({
        kind: 'setGoal',
        slotIdx: 0,
        x: ff.goalX,
        y: ff.goalY,
        radius,
        goalLevel: level,
        flowFieldKey: key,
        simTime: this.simTime,
      });
      await this._flushSyncOps();
      return true;
    });
  }

  addStalledCar(x, y, theta = this.ego.theta, level = 0, vehicleType = 'car') {
    return this.addStalledCarAt(x, y, theta, level, vehicleType);
  }

  addStalledCarAt(x, y, theta = this.ego.theta, level = 0, vehicleType = 'car') {
    const spec = getTypeSpec(vehicleType);
    if (!spec) return null;
    const snapped = this.costmap.getNearestWalkable(x, y, 4, level);
    if (!snapped) return null;
    const z = this.costmap.sampleElevation(snapped.x, snapped.y, level);
    if (this.stalledCars.length >= MAX_STALLED) return null;
    const car = new Vehicle({
      id: `user-stall-${this.userStallSeq}`,
      x: snapped.x,
      y: snapped.y,
      theta,
      level,
      z,
      v: 0,
      vehicleType: spec.key || 'car',
      width: spec.typeId === 0 ? 1.95 : spec.width,
      trailerTheta: theta,
      color: '#f59e0b',
      isStalled: true,
      maxTrail: 1,
    });
    const egoZ = this.ego.z !== undefined ? this.ego.z : (this.ego.level || 0);
    if (
      Math.abs(egoZ - z) < RULE_GEOMETRY.elevationSep &&
      (Math.hypot(car.x - this.ego.x, car.y - this.ego.y) < 3.5 || vehObbIntersect(car, this.ego))
    ) {
      return null;
    }
    if (vehTouchesWall(car, this.costmap)) return null;
    this.userStallSeq++;
    this.stalledCars.push(car);
    this._stalledDirty = true;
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
    this._stalledDirty = true;
    return true;
  }

  removeStalledCar(id) {
    const idx = this.stalledCars.findIndex((c) => c.id === id);
    if (idx < 0) return false;
    this.stalledCars.splice(idx, 1);
    this._stalledDirty = true;
    return true;
  }

  clearStalledCars() {
    const n = this.stalledCars.length;
    this.stalledCars = [];
    this._stalledDirty = true;
    return n;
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

  _packStalled() {
    const n = Math.min(this.stalledCars.length, MAX_STALLED);
    const buf = this.buffers.stalled;
    for (let i = 0; i < n; i++) {
      const c = this.stalledCars[i];
      const o = i * STALL_STRIDE;
      buf[o] = c.x;
      buf[o + 1] = c.y;
      buf[o + 2] = c.theta;
      buf[o + 3] = c.length;
      buf[o + 4] = c.width;
      buf[o + 5] = c.circleOffset;
      buf[o + 6] = c.circleRadius;
      buf[o + 7] = i + 1;
      buf[o + 8] = c.z !== undefined ? c.z : (c.level || 0);
      buf[o + 9] = c.level || 0;
      buf[o + STALL_OFF_VEHICLE_TYPE_ID] = getVehicleTypeId(c);
      buf[o + STALL_OFF_CIRCLE_COUNT] = getVehicleCircleCount(c);
      buf[o + STALL_OFF_TRAILER_THETA] =
        c.trailerTheta !== undefined && Number.isFinite(c.trailerTheta) ? c.trailerTheta : (c.theta || 0);
    }
    this._stalledDirty = false;
  }

  _maintainRoster(dt) {
    const tm = this.trafficManager;
    const useTbt = Boolean(this.roadGraph && this.roadGraph.enabled);
    const toRemove = [];
    this._ensureRosterCaches();
    if (!this._spatialGridValid) {
      this.spatialGrid.rebuild(this._allVehiclesCache, this._allVehiclesCache.length);
      this._spatialGridValid = true;
    }

    for (let i = 0; i < this._allAgentsCache.length; i++) {
      const m = this._allAgentsCache[i];
      if (m.isEgo) continue;
      const v = m.vehicle;
      const vLv = v.level || 0;
      const distGoal = Math.hypot(v.x - m.flowField.goalX, v.y - m.flowField.goalY);
      const goalLevelMatch = Math.abs((v.z !== undefined ? v.z : vLv) - (m.flowField.goalLevel || 0)) < 0.45;
      const offRoad = !this.costmap.isWalkableWorld(v.x, v.y, vLv);

      if (tm.isPortalMode) {
        if (distGoal < 6.0 && goalLevelMatch) {
          tm.tripsCompleted++;
          const goalPortal = this.scenario.exitPortals[m.goalNodeIndex];
          if (goalPortal && goalPortal.continueLoop) {
            const pick = tm.pickForwardExit(v.x, v.y, v.theta, null, vLv);
            const gLv = pick.node.level || 0;
            const ffKey = useTbt ? null : flowFieldCacheKey(pick.node.x, pick.node.y, 5.2, gLv);
            const ff = useTbt ? makeGoalProxy(pick.node.x, pick.node.y, 5.2, gLv) : this.costmap.flowFieldCache.get(ffKey);
            m.goal = { x: pick.node.x, y: pick.node.y, radius: 5.2, level: gLv };
            m.goalNodeIndex = pick.index;
            m.flowField = ff;
            this._pendingOps[m.workerId].push({
              kind: 'setGoal',
              slotIdx: m.slotIdx,
              x: ff.goalX,
              y: ff.goalY,
              radius: 5.2,
              goalLevel: gLv,
              goalNodeIndex: pick.index,
              flowFieldKey: ffKey,
              simTime: this.simTime,
            });
            continue;
          }
          toRemove.push(m);
          continue;
        }
        if (offRoad || m.stuckTotalSec > 18.0) {
          const entries = this.scenario.entryPortals;
          let relocated = false;
          for (let tries = 0; tries < 8; tries++) {
            const ni = Math.floor(tm.rng() * entries.length);
            const node = entries[ni];
            const vType = v.vehicleType || v.vehicleTypeId || 'car';
            const prep = this._prepareSpawnPose(node, vType);
            if (!prep) continue;
            const nLv = prep.level || 0;
            const relocOpts = { ignoreVehicle: v };
            if (
              this._canSpawnAtPose(prep, 15.0, vType, relocOpts) &&
              !this._hasVehicleAheadInLane(prep.x, prep.y, prep.theta, 13.0, nLv, vType, relocOpts)
            ) {
              const pick = tm.pickForwardExit(prep.x, prep.y, prep.theta, null, nLv);
              const gLv = pick.node.level || 0;
              const ffKey = useTbt ? null : flowFieldCacheKey(pick.node.x, pick.node.y, 5.2, gLv);
              const ff = useTbt ? makeGoalProxy(pick.node.x, pick.node.y, 5.2, gLv) : this.costmap.flowFieldCache.get(ffKey);
              v.x = prep.x;
              v.y = prep.y;
              v.theta = prep.theta;
              v.level = nLv;
              v.z = this.costmap.sampleElevation(prep.x, prep.y, nLv);
              v.v = this.costmap.hasRoadHierarchy && nLv > 0
                ? Math.min(m.driverParams.targetSpeed * 0.9, 9.8)
                : Math.min(m.driverParams.targetSpeed * 0.68, 5.8);
              v.delta = 0;
              v.trailerTheta = v.theta;
              if (v.trailerYawRate !== undefined) v.trailerYawRate = 0;
              if (v.yawRate !== undefined) v.yawRate = 0;
              v.trail = [];
              m.stuckTotalSec = 0;
              m.goal = { x: pick.node.x, y: pick.node.y, radius: 5.2, level: gLv };
              m.goalNodeIndex = pick.index;
              m.flowField = ff;
              writeVehicleToBuf(this.buffers.inVeh, m.slotIdx, v, FLAG_ACTIVE);
              this._spatialGridValid = false;
              this._pendingOps[m.workerId].push({
                kind: 'relocate',
                slotIdx: m.slotIdx,
                x: prep.x,
                y: prep.y,
                theta: prep.theta,
                trailerTheta: v.theta,
                level: nLv,
                z: v.z,
                v: v.v,
                mppiSeed: m.seed + 101 + Math.floor(this.simTime * 10),
                goal: m.goal,
                goalNodeIndex: pick.index,
                flowFieldKey: ffKey,
                simTime: this.simTime,
              });
              relocated = true;
              break;
            }
          }
          if (!relocated) toRemove.push(m);
        }
      } else if (tm.isNetworkMode) {
        if (distGoal < 5.6) {
          tm.tripsCompleted++;
          const pick = tm.pickDistantNode(v.x, v.y, m.goalNodeIndex, 55);
          const ffKey = useTbt ? null : flowFieldCacheKey(pick.node.x, pick.node.y, 5.2);
          const ff = useTbt ? makeGoalProxy(pick.node.x, pick.node.y, 5.2, 0) : this.costmap.flowFieldCache.get(ffKey);
          m.goal = { x: pick.node.x, y: pick.node.y, radius: 5.2 };
          m.goalNodeIndex = pick.index;
          m.flowField = ff;
          this._pendingOps[m.workerId].push({
            kind: 'setGoal',
            slotIdx: m.slotIdx,
            x: ff.goalX,
            y: ff.goalY,
            radius: 5.2,
            goalNodeIndex: pick.index,
            flowFieldKey: ffKey,
            simTime: this.simTime,
          });
        }
        if (offRoad || m.stuckTotalSec > 12.0) {
          const nodes = this.scenario.networkNodes;
          let relocated = false;
          for (let tries = 0; tries < 8; tries++) {
            const ni = Math.floor(tm.rng() * nodes.length);
            const node = nodes[ni];
            const vType = v.vehicleType || v.vehicleTypeId || 'car';
            const prep = this._prepareSpawnPose(node, vType);
            if (!prep) continue;
            const relocOpts = { ignoreVehicle: v };
            if (this._canSpawnAtPose(prep, 14.0, vType, relocOpts)) {
              const pick = tm.pickDistantNode(prep.x, prep.y, ni, 55);
              const ffKey = useTbt ? null : flowFieldCacheKey(pick.node.x, pick.node.y, 5.2);
              const ff = useTbt ? makeGoalProxy(pick.node.x, pick.node.y, 5.2, 0) : this.costmap.flowFieldCache.get(ffKey);
              v.x = prep.x;
              v.y = prep.y;
              v.theta = prep.theta;
              v.level = prep.level || 0;
              v.z = this.costmap.sampleElevation(prep.x, prep.y, v.level);
              v.v = 2.0;
              v.delta = 0;
              v.trailerTheta = v.theta;
              if (v.trailerYawRate !== undefined) v.trailerYawRate = 0;
              if (v.yawRate !== undefined) v.yawRate = 0;
              v.trail = [];
              m.stuckTotalSec = 0;
              m.goal = { x: pick.node.x, y: pick.node.y, radius: 5.2 };
              m.goalNodeIndex = pick.index;
              m.flowField = ff;
              writeVehicleToBuf(this.buffers.inVeh, m.slotIdx, v, FLAG_ACTIVE);
              this._spatialGridValid = false;
              this._pendingOps[m.workerId].push({
                kind: 'relocate',
                slotIdx: m.slotIdx,
                x: prep.x,
                y: prep.y,
                theta: prep.theta,
                trailerTheta: v.theta,
                level: prep.level || 0,
                z: v.z,
                v: 2.0,
                mppiSeed: m.seed + 101 + Math.floor(this.simTime * 10),
                goal: m.goal,
                goalNodeIndex: pick.index,
                flowFieldKey: ffKey,
                simTime: this.simTime,
              });
              relocated = true;
              break;
            }
          }
          if (!relocated) toRemove.push(m);
        }
      } else if (distGoal < 5.6 || offRoad || m.stuckTotalSec > 12.0) {
        if (distGoal < 5.6) tm.tripsCompleted++;
        toRemove.push(m);
      }
    }

    for (let i = 0; i < toRemove.length; i++) {
      const m = toRemove[i];
      this._pendingOps[m.workerId].push({ kind: 'remove', slotIdx: m.slotIdx });
      this._releaseWorkerAndPlanSlot(m.workerId, m.planSlot);
      this._releaseSlot(m.slotIdx);
    }

    tm.respawnTimer -= dt;
    if (tm.respawnTimer <= 0 && this._mirrorBySlot.size - 1 < tm.targetCount) {
      tm.respawnTimer = tm.isPortalMode ? 0.25 : 0.55;
      this._spawnBackgroundAgents(tm.targetCount + 1, this.simTime, false);
    }
    this.stats.npcTripsCompleted = tm.tripsCompleted;
  }

  _checkCollisions(allVehicles, dt) {
    if (this.egoCooldown > 0) this.egoCooldown -= dt;
    for (const [k, cd] of this.pairCooldowns) {
      if (cd - dt <= 0) this.pairCooldowns.delete(k);
      else this.pairCooldowns.set(k, cd - dt);
    }

    const elevSep = RULE_GEOMETRY.elevationSep;
    const egoZ = this.ego.z !== undefined ? this.ego.z : (this.ego.level || 0);
    if (this.egoCooldown <= 0) {
      let egoHit = false;
      for (let i = 0; i < this.stalledCars.length; i++) {
        const sc = this.stalledCars[i];
        if (Math.abs((sc.z !== undefined ? sc.z : (sc.level || 0)) - egoZ) >= elevSep) continue;
        if (vehObbIntersect(this.ego, sc)) {
          egoHit = true;
          this.stats.collisions++;
          this.stats.allAgentCollisions++;
          this.egoCooldown = 1.0;
          break;
        }
      }
      if (!egoHit && vehTouchesWall(this.ego, this.costmap, this.ego.level || 0)) {
        this.stats.wallContacts++;
        this.stats.collisions++;
        this.stats.allAgentCollisions++;
        this.egoCooldown = 1.0;
      }
    }

    this.spatialGrid.rebuild(allVehicles, allVehicles.length);
    this._spatialGridValid = true;
    let maxEnv = 0;
    for (let i = 0; i < allVehicles.length; i++) {
      const r = vehicleEnvelopeRadius(allVehicles[i]);
      if (r > maxEnv) maxEnv = r;
    }
    for (let i = 0; i < allVehicles.length; i++) {
      const a = allVehicles[i];
      const aZ = a.z !== undefined ? a.z : (a.level || 0);
      const envA = vehicleEnvelopeRadius(a);
      const nearby = this.spatialGrid.queryRadius(a.x, a.y, envA + maxEnv + 1.0, this._queryBuf);
      for (let j = 0; j < nearby.length; j++) {
        const b = nearby[j];
        if (!(a.id < b.id)) continue;
        if (Math.abs(aZ - (b.z !== undefined ? b.z : (b.level || 0))) >= elevSep) continue;
        const dx = a.x - b.x;
        const dy = a.y - b.y;
        const prune = envA + vehicleEnvelopeRadius(b) + 0.25;
        if (dx * dx + dy * dy > prune * prune) continue;
        const key = `${a.id}|${b.id}`;
        if (this.pairCooldowns.has(key)) continue;
        if (vehObbIntersect(a, b)) {
          this.pairCooldowns.set(key, 1.2);
          this.stats.allAgentCollisions++;
          if (a.isEgo || b.isEgo) {
            this.stats.collisions++;
            this.egoCooldown = 1.0;
          }
        }
      }
    }

    const peds = this.pedestrianManager ? this.pedestrianManager.pedestrians : [];
    if (peds.length > 0) {
      for (let i = 0; i < allVehicles.length; i++) {
        const v = allVehicles[i];
        if ((v.z !== undefined ? v.z : (v.level || 0)) >= elevSep) continue;
        const nearPeds = this.pedSpatialGrid.queryRadius(v.x, v.y, vehicleEnvelopeRadius(v) + 0.6, this._pedQueryBuf);
        for (let j = 0; j < nearPeds.length; j++) {
          const p = nearPeds[j];
          const key = `${v.id}|${p.id}`;
          if (this.pairCooldowns.has(key)) continue;
          if (vehObbCircleIntersect(v, p.x, p.y, p.radius)) {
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

  async _pickNextExitGoalAsync() {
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
    const useTbt = Boolean(this.roadGraph && this.roadGraph.enabled);
    for (let attempt = 0; attempt < exits.length; attempt++) {
      const idx = (this.goalExitCursor + 1 + attempt) % exits.length;
      const cand = exits[idx];
      if (Math.hypot(cand.x - this.ego.x, cand.y - this.ego.y) <= minDist) continue;
      if (useTbt) {
        const route = planTbtRoute(
          this.roadGraph,
          { x: this.ego.x, y: this.ego.y, theta: this.ego.theta, level: egoLv },
          { x: cand.x, y: cand.y, level: cand.level || 0 },
          this.buffers.edgeTravelTime,
          { seed: this.egoController.seed, presetId: this.egoController.presetId, goalRadius }
        );
        if (!route || !route.polyline || route.polyline.length < 2) continue;
        const p0 = route.polyline[0];
        const p1 = route.polyline[1];
        const pdx = p1[0] - p0[0];
        const pdy = p1[1] - p0[1];
        const plen = Math.hypot(pdx, pdy) || 1;
        if ((pdx / plen) * fx + (pdy / plen) * fy > 0.35) {
          this.goalExitCursor = idx;
          chosen = cand;
          break;
        }
        continue;
      }
      const { ff } = await this._ensureFlowField(cand.x, cand.y, goalRadius, cand.level || 0);
      const d = ff.sampleDist(this.ego.x, this.ego.y, egoLv);
      if (!Number.isFinite(d) || d >= ff.maxFiniteDist + 50) continue;
      const g = ff.sampleGradient(this.ego.x, this.ego.y, false, egoLv);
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
    const cLv = chosen.level || 0;
    if (useTbt) {
      this.egoController.goal = { x: chosen.x, y: chosen.y, radius: goalRadius, level: cLv };
      this.egoController.flowField = makeGoalProxy(chosen.x, chosen.y, goalRadius, cLv);
      this.egoController.navSummary = null;
      this.egoController._corridorViewKey = '';
      this.scenario.goal = { x: chosen.x, y: chosen.y, radius: goalRadius, level: cLv };
      this.stats.goalReached = false;
      this.goalHoldTimer = 0;
      this._pendingOps[0].push({
        kind: 'setGoal',
        slotIdx: 0,
        x: chosen.x,
        y: chosen.y,
        radius: goalRadius,
        goalLevel: cLv,
        flowFieldKey: null,
        simTime: this.simTime,
      });
      return;
    }
    const { key, ff } = await this._ensureFlowField(chosen.x, chosen.y, goalRadius, cLv);
    this.egoController.goal = { x: ff.goalX, y: ff.goalY, radius: goalRadius, level: cLv };
    this.egoController.flowField = ff;
    this.scenario.goal = { x: ff.goalX, y: ff.goalY, radius: goalRadius, level: cLv };
    this.stats.goalReached = false;
    this.goalHoldTimer = 0;
    this._pendingOps[0].push({
      kind: 'setGoal',
      slotIdx: 0,
      x: ff.goalX,
      y: ff.goalY,
      radius: goalRadius,
      goalLevel: cLv,
      flowFieldKey: key,
      simTime: this.simTime,
    });
  }

  step() {
    return this._enqueue(() => this._stepImpl());
  }

  async _stepImpl() {
    if (this._destroyed) return;
    const stepT0 = typeof performance !== 'undefined' ? performance.now() : Date.now();
    const dt = this.fixedDt;
    this.simTime += dt;
    this.stats.elapsedSec = this.simTime;

    // 1. Roster maintenance (arrivals, recycling, replenishment)
    this._maintainRoster(dt);

    const allAgents = this.getAllAgents();
    const allVehicles = this._allVehiclesCache;
    if (!this._spatialGridValid) {
      this.spatialGrid.rebuild(allVehicles, allVehicles.length);
      this._spatialGridValid = true;
    }
    this.pedestrianManager.step(dt, this.simTime, allVehicles, this.stalledCars, this.trafficLights, this.spatialGrid);
    const allPeds = this.pedestrianManager.pedestrians;
    this.pedSpatialGrid.rebuild(allPeds, allPeds.length);
    const pedCount = this.pedestrianManager.packToBuffer(this.buffers.inPed, MAX_PEDESTRIANS);
    if (this.trafficState && this.frameCount % 30 === 0) {
      this.trafficState.update(allVehicles, this.stalledCars, 0.5, this.simTime, {
        trafficLights: this.trafficLights,
        agents: allAgents,
      });
    }
    this.stats.totalAgents = allAgents.length;
    this.stats.totalPedestrians = allPeds.length;
    this.stats.pedCrossingsCompleted = this.pedestrianManager.crossingsCompleted;

    // 2. Ego goal arrival & optional auto-rotation
    const distGoal = Math.hypot(this.ego.x - this.egoFlowField.goalX, this.ego.y - this.egoFlowField.goalY);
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
          await this._pickNextExitGoalAsync();
        }
      }
    }

    if (this._stalledDirty) this._packStalled();
    const stalledCount = Math.min(this.stalledCars.length, MAX_STALLED);

    const slot = this.frameCount % this.planInterval;
    const planDt = dt * this.planInterval;
    const inspected = this.getInspectedAgent();
    const inspectedSlot = inspected.slotIdx;
    const egoHoldAtGoal = this.stats.goalReached && distGoal <= goalRadius + 0.8;
    const highWater = this._highWater;

    // 3. Dispatch single-barrier step to all workers (piggybacking any pending sync ops)
    const inVehSlice = this.useSharedBuffer ? null : this.buffers.inVeh.slice(0, highWater * VEH_STRIDE);
    const idNumsSlice = this.useSharedBuffer ? null : this.buffers.idNums.slice(0, highWater);
    const stalledSlice = this.useSharedBuffer || stalledCount === 0
      ? null
      : this.buffers.stalled.slice(0, stalledCount * STALL_STRIDE);
    const inPedSlice = this.useSharedBuffer || pedCount === 0
      ? null
      : this.buffers.inPed.slice(0, pedCount * PED_STRIDE);
    let edgeTravelTimeSlice = null;
    let edgeSpeedRatioSlice = null;
    if (!this.useSharedBuffer && this.trafficState && this.trafficState.version !== this._lastSentTrafficVersion) {
      edgeTravelTimeSlice = this.buffers.edgeTravelTime.slice();
      edgeSpeedRatioSlice = this.buffers.edgeSpeedRatio.slice();
      this._lastSentTrafficVersion = this.trafficState.version;
    }

    this._egoTypeDispatchSeq = this._egoTypeSyncSeq;
    const heavyKeepRightEnabled = this.heavyKeepRightEnabled;
    const stepReplies = await Promise.all(
      this.workers.map((w, wId) => {
        const ops = this._pendingOps[wId];
        this._pendingOps[wId] = [];
        return w.call(
          {
            type: 'step',
            ops,
            simTime: this.simTime,
            dt,
            planDt,
            slot,
            vehicleCount: highWater,
            stalledCount,
            pedCount,
            egoHoldAtGoal,
            inspectedSlot,
            heavyKeepRightEnabled,
            exportAllPlans: this.exportAllPlans,
            exportInspectedOverlay: this.exportInspectedOverlay,
            inVeh: inVehSlice,
            idNums: idNumsSlice,
            stalled: stalledSlice,
            inPed: inPedSlice,
            edgeTravelTime: edgeTravelTimeSlice,
            edgeSpeedRatio: edgeSpeedRatioSlice,
          },
          'stepDone'
        );
      })
    );

    // 4. Deterministic reduction in ascending slotIdx order
    const outVeh = this.buffers.outVeh;
    const resBuf = this.buffers.res;
    const trajBuf = this.buffers.traj;
    const trajLenBuf = this.buffers.trajLen;

    let framePlanMs = 0;
    let wMin = Infinity;
    let wMax = 0;
    let inspectedOverlay = null;

    for (let i = 0; i < stepReplies.length; i++) {
      const r = stepReplies[i];
      if (r.workerMs < wMin) wMin = r.workerMs;
      if (r.workerMs > wMax) wMax = r.workerMs;
      if (r.planCount > 0) {
        this.stats.planCount += r.planCount;
        this.stats.totalPlanMs += r.planMsSum;
        framePlanMs += r.planMsSum;
      }
      if (r.inspectedOverlay) inspectedOverlay = r.inspectedOverlay;

      if (!this.useSharedBuffer && r.shardOut) {
        const { slots, veh, res, trajLen, traj } = r.shardOut;
        for (let k = 0; k < slots.length; k++) {
          const sIdx = slots[k];
          outVeh.set(veh.subarray(k * VEH_STRIDE, (k + 1) * VEH_STRIDE), sIdx * VEH_STRIDE);
          resBuf.set(res.subarray(k * RES_STRIDE, (k + 1) * RES_STRIDE), sIdx * RES_STRIDE);
          trajLenBuf[sIdx] = trajLen[k];
          if (traj) {
            trajBuf.set(traj.subarray(k * TRAJ_STRIDE, (k + 1) * TRAJ_STRIDE), sIdx * TRAJ_STRIDE);
          }
        }
      }
    }

    if (this.stats.planCount > 0) {
      this.stats.avgPlanMs = this.stats.totalPlanMs / this.stats.planCount;
    }

    this.buffers.inVeh.set(outVeh.subarray(0, highWater * VEH_STRIDE));

    this._ensureRosterCaches();
    const sortedSlots = this._sortedSlots;
    const allAgentsArr = this._allAgentsCache;
    const updatedVehicles = this._allVehiclesCache;
    for (let i = 0; i < sortedSlots.length; i++) {
      const sIdx = sortedSlots[i];
      const m = allAgentsArr[i];
      const flags = readVehicleFromBuf(outVeh, sIdx, m.vehicle);
      if (m.isEgo && (m.vehicle.vehicleType !== this.egoVehicleType ||
          m.vehicle.vehicleTypeId !== (getTypeSpec(this.egoVehicleType) || FALLBACK_CAR_SPEC).typeId)) {
        // A synchronous UI switch can race with an already in-flight step; the stale
        // result must never overwrite the freshly selected ego geometry.
        const spec = getTypeSpec(this.egoVehicleType) || FALLBACK_CAR_SPEC;
        if (typeof m.vehicle.setVehicleType === 'function') m.vehicle.setVehicleType(this.egoVehicleType);
        m.vehicle.vehicleType = spec.key || 'car';
        m.vehicle.vehicleTypeId = spec.typeId;
        m.vehicle.length = spec.length;
        m.vehicle.width = spec.width;
        m.vehicle.wheelbase = spec.wheelbase;
        m.vehicle.vehicleParams = spec;
        m.vehicle.hasTrailer = isTrailerType(spec);
        m.vehicle.circleCount = spec.circleCount || 2;
        m.vehicle.trailerTheta = m.vehicle.theta;
        writeVehicleToBuf(outVeh, sIdx, m.vehicle, flags);
        writeVehicleToBuf(this.buffers.inVeh, sIdx, m.vehicle, flags);
      }
      const rOff = sIdx * RES_STRIDE;
      m.mode = idToMode(resBuf[rOff] | 0);
      m.lastPlanMs = resBuf[rOff + 1];
      m.stuckTotalSec = resBuf[rOff + 2];
      m.hybridTriggers = resBuf[rOff + 3] | 0;
      m.phantomTriggers = resBuf[rOff + 4] | 0;
      m.roadClass = resBuf[rOff + 9] | 0;
      const plannedThisStep = resBuf[rOff + 5] === 1;
      const waitingRed = Boolean(flags & FLAG_WAITING_RED);
      const queuedRed = Boolean(flags & FLAG_QUEUED_RED);
      const waitingQueue = Boolean(flags & FLAG_WAITING_QUEUE);
      const wrongWay = Boolean(flags & FLAG_WRONG_WAY);
      const borrowedLane = Boolean(flags & FLAG_BORROWED_LANE);
      const phantomActive = Boolean(flags & FLAG_PHANTOM_ACTIVE);

      m.queuedBehindRedLight = queuedRed;
      m.waitingInQueue = waitingQueue;

      if (waitingRed) {
        m.waitingAtRedLight = true;
        if (plannedThisStep && !this._prevRedStopIds.has(m.vehicle.id)) {
          this.stats.redLightStops++;
          this._prevRedStopIds.add(m.vehicle.id);
        }
      } else {
        m.waitingAtRedLight = false;
        if (plannedThisStep) {
          this._prevRedStopIds.delete(m.vehicle.id);
        }
      }

      if (Math.abs(m.vehicle.v) > 1.0) {
        this.stats.movingFrames++;
        if (wrongWay) this.stats.wrongWayFrames++;
      }

      if (m.isEgo) {
        this.stats.mode = m.mode;
        this.stats.lastPlanMs = m.lastPlanMs;
        if (phantomActive) this.stats.phantomTriggers++;
        if (wrongWay && Math.abs(m.vehicle.v) > 1.0) this.stats.laneBorrowDetected = true;
      }

      if (sIdx !== inspectedSlot && m.lastInteractions && m.lastInteractions.length > 0) {
        m.lastInteractions = [];
      }
      if (sIdx !== inspectedSlot && m.lastLaneSummary !== null) {
        m.lastLaneSummary = null;
      }

      if (this.exportAllPlans && plannedThisStep && sIdx !== inspectedSlot) {
        const len = trajLenBuf[sIdx];
        if (len >= 2) {
          const base = sIdx * TRAJ_STRIDE;
          const pts = m.mppi.lastBestTraj;
          pts.length = len;
          for (let p = 0; p < len; p++) {
            if (pts[p]) {
              pts[p][0] = trajBuf[base + p * 2];
              pts[p][1] = trajBuf[base + p * 2 + 1];
            } else {
              pts[p] = [trajBuf[base + p * 2], trajBuf[base + p * 2 + 1]];
            }
          }
        } else {
          m.mppi.lastBestTraj.length = 0;
        }
      }
    }

    if (inspectedOverlay) {
      const m = this._mirrorBySlot.get(inspectedOverlay.slotIdx);
      if (m) {
        m.mode = inspectedOverlay.mode;
        m.lastPlanMs = inspectedOverlay.lastPlanMs;
        m.lastInteractions = inspectedOverlay.slotIdx === inspectedSlot
          ? (inspectedOverlay.lastInteractions || [])
          : [];
        m.lastLaneSummary = inspectedOverlay.slotIdx === inspectedSlot
          ? (inspectedOverlay.laneSummary || null)
          : null;
        if (inspectedOverlay.svo !== undefined && m.driverParams) {
          m.driverParams.svo = inspectedOverlay.svo;
        }
        m.mppi.lastSamples = inspectedOverlay.lastSamples;
        m.mppi.lastBestTraj = inspectedOverlay.lastBestTraj;
        m.hybridPath = inspectedOverlay.hybridPath;
        m.vehicle.trail = inspectedOverlay.trail;
        m.navSummary = inspectedOverlay.navSummary || null;
        const nav = m.navSummary;
        if (
          this.exportInspectedOverlay &&
          this.roadGraph &&
          this.roadGraph.enabled &&
          this.corridorCache &&
          nav &&
          nav.active &&
          nav.edgeIds.length > 0 &&
          nav.goal
        ) {
          const viewKey = `${nav.edgeCursor}:${nav.corridorEdgeIds.join(',')}:${Math.round(nav.goal.x)},${Math.round(nav.goal.y)}`;
          if (m._corridorViewKey !== viewKey) {
            m._corridorViewKey = viewKey;
            const pseudoRoute = {
              edgeIds: nav.edgeIds,
              goalEdgeId: nav.edgeIds[nav.edgeIds.length - 1],
              goalS: 0,
              goal: nav.goal,
              tailDistByIndex: new Float32Array(nav.edgeIds.length),
            };
            m.flowField = this.corridorCache.getForRouteWindow(this.costmap, this.roadGraph, pseudoRoute, nav.edgeCursor);
          }
        }
        const lp = inspectedOverlay.lastPerception || {};
        m.lastPerception = {
          ...lp,
          eye: lp.eye,
          polygon: lp.polygon || [],
          pedestrians: lp.pedestrians || [],
          phantoms: lp.phantoms || [],
          allObstacles: lp.allObstacles || [],
          visibleIds: new Set(lp.visibleIds || []),
          visiblePedIds: new Set(lp.visiblePedIds || []),
        };
      }
    }

    this.stats.totalFramePlanMs += framePlanMs;
    this.stats.framePlanMs = this.stats.totalFramePlanMs / (this.frameCount + 1);
    this.stats.hybridTriggers = this.egoController.hybridTriggers;
    this.stats.fleetWrongWayPct =
      this.stats.movingFrames > 0
        ? (this.stats.wrongWayFrames / this.stats.movingFrames) * 100
        : 0;

    const cz = this.scenario.cornerCheckZone;
    if (cz && this.ego.x >= cz.x1 && this.ego.x <= cz.x2 && this.ego.y >= cz.y1 && this.ego.y <= cz.y2) {
      if (this.ego.v < this.stats.minCornerSpeed) this.stats.minCornerSpeed = this.ego.v;
    }
    const absJerk = Math.abs(this.ego.jerk);
    if (this.simTime > 0.4 && absJerk > this.stats.maxJerk) {
      this.stats.maxJerk = absJerk;
    }

    this._checkCollisions(updatedVehicles, dt);
    this.frameCount++;

    this.stats.workerMinMs = Number.isFinite(wMin) ? wMin : 0;
    this.stats.workerMaxMs = wMax;
    this.stats.lastStepWallMs = (typeof performance !== 'undefined' ? performance.now() : Date.now()) - stepT0;
  }

  getClearanceToNearestObstacle() {
    let minD = Infinity;
    for (const m of this._mirrorBySlot.values()) {
      if (m.isEgo) continue;
      const d = vehCircleMinDist(this.ego, m.vehicle);
      if (d < minD) minD = d;
    }
    for (let i = 0; i < this.stalledCars.length; i++) {
      const d = vehCircleMinDist(this.ego, this.stalledCars[i]);
      if (d < minD) minD = d;
    }
    return minD;
  }

  async destroy() {
    this._destroyed = true;
    await this._opQueue;
    const workers = this.workers;
    this.workers = [];
    await Promise.allSettled(workers.map((w) => w.terminate()));
  }
}
