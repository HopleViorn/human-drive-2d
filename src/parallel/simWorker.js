import { createRng } from '../core/math.js';
import { CostMap } from '../map/costmap.js';
import {
  FlowField,
  flowFieldCacheKey,
  getCachedFlowField,
  registerCachedFlowField,
} from '../map/flowfield.js';
import { TrafficLightManager } from '../sim/trafficLights.js';
import { Vehicle } from '../sim/vehicle.js';
import { AgentController } from '../ai/agentController.js';
import { SpatialGrid } from '../core/spatialGrid.js';
import { RoadGraph } from '../nav/roadGraph.js';
import { CorridorFlowFieldCache } from '../nav/corridorFlowField.js';
import { NavSession } from '../nav/tbtRouter.js';
import { attachWorkerSelf } from './workerBridge.js';
import {
  VEH_STRIDE,
  RES_STRIDE,
  TRAJ_MAX_PTS,
  TRAJ_STRIDE,
  STALL_STRIDE,
  MAX_STALLED,
  PED_STRIDE,
  MAX_PEDESTRIANS,
  FLAG_EGO,
  FLAG_WAITING_RED,
  FLAG_WRONG_WAY,
  FLAG_ACTIVE,
  FLAG_BORROWED_LANE,
  FLAG_PHANTOM_ACTIVE,
  FLAG_QUEUED_RED,
  FLAG_WAITING_QUEUE,
  STALL_OFF_VEHICLE_TYPE_ID,
  STALL_OFF_CIRCLE_COUNT,
  STALL_OFF_TRAILER_THETA,
  modeToId,
  createDynamicBuffers,
  writeVehicleToBuf,
  readVehicleFromBuf,
  readPedestrianFromBuf,
  applyVehicleTypeSpec,
  resolveVehicleType,
} from './protocol.js';

const idStrCache = ['ego'];
function getCachedIdStr(num) {
  let s = idStrCache[num];
  if (s === undefined) {
    s = num === 0 ? 'ego' : `agent-${num}`;
    idStrCache[num] = s;
  }
  return s;
}

let workerId = 0;
let useShared = false;
let maxAgents = 256;
let costmap = null;
let roadGraph = null;
let corridorCache = null;
let trafficLights = null;
let flowFields = new Map();
let buffers = null;
let spatialGrid = null;
let pedSpatialGrid = null;
let vehicleProxies = [];
let stalledProxies = [];
let pedProxies = [];
const activeVehList = [];
const activeStallList = [];
const activePedList = [];
const ownedAgents = new Map();
let sortedOwned = [];
let heavyKeepRightEnabled = true;

function rebuildSortedOwned() {
  sortedOwned = Array.from(ownedAgents.values()).sort((a, b) => a.slotIdx - b.slotIdx);
}

function allocProxies(count) {
  vehicleProxies = new Array(count);
  for (let i = 0; i < count; i++) {
    vehicleProxies[i] = new Vehicle({ id: 'ego', maxTrail: 1 });
  }
  stalledProxies = new Array(MAX_STALLED);
  for (let i = 0; i < MAX_STALLED; i++) {
    stalledProxies[i] = new Vehicle({ id: `stall-${i}`, isStalled: true, maxTrail: 1 });
  }
  pedProxies = new Array(MAX_PEDESTRIANS);
  for (let i = 0; i < MAX_PEDESTRIANS; i++) {
    pedProxies[i] = { id: 'ped-0', idNum: 0, x: 0, y: 0, vx: 0, vy: 0, radius: 0.32, state: 0, activeCrosswalkId: -1 };
  }
}

function lookupFlowField(key, x, y, radius = 4.5, goalLevel = 0) {
  if (key && flowFields.has(key)) return flowFields.get(key);
  if (key && costmap.flowFieldCache && costmap.flowFieldCache.has(key)) {
    const ff = costmap.flowFieldCache.get(key);
    flowFields.set(key, ff);
    return ff;
  }
  const ckey = flowFieldCacheKey(x, y, radius, goalLevel);
  if (costmap.flowFieldCache && costmap.flowFieldCache.has(ckey)) {
    const ff = costmap.flowFieldCache.get(ckey);
    flowFields.set(ckey, ff);
    return ff;
  }
  const ff = getCachedFlowField(costmap, x, y, radius, goalLevel);
  if (key) flowFields.set(key, ff);
  flowFields.set(ckey, ff);
  return ff;
}

function packTrajectory(trajBuf, trajLenBuf, slotIdx, bestTraj) {
  if (!bestTraj || bestTraj.length === 0) {
    trajLenBuf[slotIdx] = 0;
    return;
  }
  const base = slotIdx * TRAJ_STRIDE;
  const n = bestTraj.length;
  if (n <= TRAJ_MAX_PTS) {
    for (let i = 0; i < n; i++) {
      trajBuf[base + i * 2] = bestTraj[i][0];
      trajBuf[base + i * 2 + 1] = bestTraj[i][1];
    }
    trajLenBuf[slotIdx] = n;
    return;
  }
  for (let i = 0; i < TRAJ_MAX_PTS; i++) {
    const src = Math.round((i * (n - 1)) / (TRAJ_MAX_PTS - 1));
    trajBuf[base + i * 2] = bestTraj[src][0];
    trajBuf[base + i * 2 + 1] = bestTraj[src][1];
  }
  trajLenBuf[slotIdx] = TRAJ_MAX_PTS;
}

function handleInit(msg, reply) {
  workerId = msg.workerId;
  useShared = Boolean(msg.useShared && typeof SharedArrayBuffer !== 'undefined');
  maxAgents = msg.maxAgents;
  costmap = CostMap.fromSerialized(msg.costmapData);
  roadGraph = msg.roadGraphData ? RoadGraph.fromSerialized(msg.roadGraphData) : null;
  corridorCache = roadGraph && roadGraph.enabled ? new CorridorFlowFieldCache(384) : null;
  trafficLights = new TrafficLightManager({ trafficLights: msg.trafficLightsConfig || [] });
  trafficLights.setEnabled(msg.trafficLightsEnabled !== false);
  heavyKeepRightEnabled = msg.heavyKeepRightEnabled !== false;
  flowFields = new Map();
  ownedAgents.clear();
  sortedOwned = [];
  buffers = useShared
    ? msg.buffers
    : createDynamicBuffers(maxAgents, false, roadGraph && roadGraph.enabled ? roadGraph.edgeCount : 0);
  spatialGrid = new SpatialGrid(costmap.worldWidth, costmap.worldHeight, 16, maxAgents);
  pedSpatialGrid = new SpatialGrid(costmap.worldWidth, costmap.worldHeight, 16, MAX_PEDESTRIANS);
  allocProxies(maxAgents);
  reply({ type: 'initDone', workerId });
}

function handleBuildFlowFields(msg, reply) {
  const tasks = msg.tasks || [];
  const items = new Array(tasks.length);
  for (let i = 0; i < tasks.length; i++) {
    const t = tasks[i];
    const ff = new FlowField(costmap, t.x, t.y, t.radius, { useSharedBuffer: useShared, goalLevel: t.goalLevel || 0 });
    registerCachedFlowField(costmap, t.key, ff);
    flowFields.set(t.key, ff);
    flowFields.set(flowFieldCacheKey(ff.goalX, ff.goalY, ff.goalRadius, ff.goalLevel || 0), ff);
    items[i] = ff.serialize(t.key);
  }
  reply({ type: 'flowFieldsBuilt', workerId, items });
}

function handleRegisterFlowFields(msg, reply) {
  const items = msg.items || [];
  for (let i = 0; i < items.length; i++) {
    const item = items[i];
    const ff = FlowField.fromSerialized(costmap, item);
    registerCachedFlowField(costmap, item.cacheKey, ff);
    flowFields.set(item.cacheKey, ff);
    flowFields.set(flowFieldCacheKey(ff.goalX, ff.goalY, ff.goalRadius, ff.goalLevel || 0), ff);
  }
  reply({ type: 'flowFieldsRegistered', workerId });
}

function exportAgents(slots) {
  return slots.map((slotIdx) => {
    const { id, idNum, controller } = ownedAgents.get(slotIdx);
    const {
      flowField,
      navSession,
      mppi,
      perception,
      ruleRng,
      laneChanger,
      _ruleScratch,
      _guideQ,
      _junctionResolver,
      _aebBuf,
      _aebPredictions,
      _aebCircles,
      _aebPedCircle,
      _aebPose,
      _aebObs,
      _aebProjection,
      _stallBuf,
      _radarBuf,
      _seenIdsBuf,
      lastRuleCtx,
      lastStopDirective,
      lastLaneDirective,
      arbiterState,
      ...state
    } = controller;
    const serializedStop = lastStopDirective
      ? {
          ...lastStopDirective,
          stopPoint: lastStopDirective.stopPoint ? { ...lastStopDirective.stopPoint } : null,
          stopDir: lastStopDirective.stopDir ? { ...lastStopDirective.stopDir } : null,
        }
      : null;
    const serializedRuleCtx = lastRuleCtx
      ? {
          ...lastRuleCtx,
          stopDirective: serializedStop,
          obstaclePriorities: lastRuleCtx.obstaclePriorities
            ? Array.from(lastRuleCtx.obstaclePriorities.entries())
            : null,
        }
      : null;
    return {
      slotIdx,
      id,
      idNum,
      state: {
        ...state,
        lastRuleCtx: serializedRuleCtx,
        lastStopDirective: serializedStop,
        lastLaneDirective: lastLaneDirective ? { ...lastLaneDirective } : null,
      },
      ruleRngState: ruleRng.getState(),
      arbiterState: { ...arbiterState },
      laneChangerState: laneChanger.getState(),
      lastPlanTime: controller.lastPlanTime,
      navSessionState: navSession ? navSession.exportState() : null,
      flowFieldKey: !navSession && flowField
        ? flowFieldCacheKey(flowField.goalX, flowField.goalY, flowField.goalRadius, flowField.goalLevel || 0)
        : flowFieldCacheKey(controller.goal.x, controller.goal.y, controller.goal.radius || 4.5, controller.goal.level || 0),
      planner: {
        rngState: mppi.rng.getState(),
        uAccel: mppi.uAccel,
        uSteer: mppi.uSteer,
        lastSteerRate: mppi.lastSteerRate,
        lastBestCost: mppi.lastBestCost,
        lastBestTraj: mppi.lastBestTraj,
        lastSamples: mppi.lastSamples,
        lastMode: mppi.lastMode,
      },
      perception: {
        history: perception.history,
        noiseState: perception.noiseState,
        stationaryMemory: Array.from(perception.stationaryMemory.entries()),
        rngState: perception.rng.getState(),
      },
    };
  });
}

function importAgents(agents) {
  for (const snapshot of agents) {
    const {
      slotIdx,
      id,
      idNum,
      state,
      ruleRngState,
      arbiterState,
      laneChangerState,
      lastPlanTime,
      flowFieldKey,
      navSessionState,
      planner,
      perception,
    } = snapshot;
    const vehState = state.vehicle || {};
    const vehicle = new Vehicle(vehState);
    Object.assign(vehicle, vehState);
    const typeKey = vehState.vehicleType !== undefined ? vehState.vehicleType : vehState.vehicleTypeId;
    if (typeKey !== undefined && typeKey !== null) {
      const spec = resolveVehicleType(typeKey);
      if (spec) {
        vehicle.vehicleParams = spec;
        vehicle.vehicleType = spec.key;
        vehicle.vehicleTypeId = spec.typeId;
        vehicle.hasTrailer = Boolean(spec.trailer);
        vehicle.circleCount = spec.circleCount;
        vehicle.bodyCircleCount = spec.bodyCircleCount;
      } else if (vehicle.vehicleType === undefined) {
        vehicle.vehicleType = typeKey;
      }
    }
    if (vehState.trailerTheta !== undefined && Number.isFinite(vehState.trailerTheta)) {
      vehicle.trailerTheta = vehState.trailerTheta;
    } else if (!Number.isFinite(vehicle.trailerTheta)) {
      vehicle.trailerTheta = vehicle.theta;
    }
    if (vehState.trailerYawRate !== undefined) vehicle.trailerYawRate = vehState.trailerYawRate;
    if (vehState.yawRate !== undefined) vehicle.yawRate = vehState.yawRate;
    let navSession = null;
    let flowField = null;
    if (navSessionState && roadGraph && roadGraph.enabled && corridorCache) {
      navSession = new NavSession({
        roadGraph,
        costmap,
        corridorCache,
        seed: state.seed,
        presetId: state.presetId,
      });
      navSession.importState(navSessionState, buffers.edgeTravelTime || null);
      flowField = navSession.activeFlowField || lookupFlowField(flowFieldKey, state.goal.x, state.goal.y, state.goal.radius, state.goal.level || 0);
    } else {
      flowField = lookupFlowField(flowFieldKey, state.goal.x, state.goal.y, state.goal.radius, state.goal.level || 0);
    }
    const controller = new AgentController({
      ...state,
      vehicle,
      flowField,
      costmap,
      roadGraph: navSession ? roadGraph : null,
      corridorCache: navSession ? corridorCache : null,
      edgeTravelTime: buffers.edgeTravelTime || null,
      navSession,
    });
    const restoredRuleCtx = state.lastRuleCtx
      ? {
          ...state.lastRuleCtx,
          obstaclePriorities: state.lastRuleCtx.obstaclePriorities
            ? new Map(state.lastRuleCtx.obstaclePriorities)
            : new Map(),
        }
      : null;
    Object.assign(controller, state, {
      vehicle,
      lastRuleCtx: restoredRuleCtx,
      lastPlanTime: lastPlanTime || 0,
      arbiterState: { ...arbiterState },
      ruleRng: createRng(ruleRngState),
    });
    if (navSession) {
      controller.navSession = navSession;
      if (navSession.activeFlowField) controller.flowField = navSession.activeFlowField;
    }
    controller.laneChanger.setState(laneChangerState);
    const { rngState, uAccel, uSteer, ...lastPlan } = planner;
    controller.mppi.rng = createRng(rngState);
    controller.mppi.uAccel.set(uAccel);
    controller.mppi.uSteer.set(uSteer);
    Object.assign(controller.mppi, lastPlan);
    controller.perception.history = perception.history;
    controller.perception.noiseState = perception.noiseState;
    controller.perception.stationaryMemory = new Map(perception.stationaryMemory || []);
    controller.perception.rng = createRng(perception.rngState);
    ownedAgents.set(slotIdx, { slotIdx, id, idNum, controller });
  }
  rebuildSortedOwned();
}

function applySyncOps(ops) {
  if (!ops || ops.length === 0) return;
  let dirty = false;
  for (let i = 0; i < ops.length; i++) {
    const op = ops[i];
    switch (op.kind) {
      case 'add': {
        const veh = new Vehicle(op.vehicle);
        {
          const typeKey = op.vehicleType !== undefined ? op.vehicleType
            : (op.vehicle && (op.vehicle.vehicleType !== undefined ? op.vehicle.vehicleType : op.vehicle.vehicleTypeId));
          if (typeKey !== undefined && typeKey !== null) {
            const spec = resolveVehicleType(typeKey);
            const canonical = spec ? spec.key : typeKey;
            if (veh.vehicleType !== canonical && typeof veh.setVehicleType === 'function') {
              veh.setVehicleType(canonical);
            }
          }
          if (op.vehicle && op.vehicle.trailerTheta !== undefined && Number.isFinite(op.vehicle.trailerTheta)) {
            veh.trailerTheta = op.vehicle.trailerTheta;
          } else if (!Number.isFinite(veh.trailerTheta)) {
            veh.trailerTheta = veh.theta;
          }
        }
        const useTbt = Boolean(roadGraph && roadGraph.enabled && corridorCache);
        const ff = useTbt
          ? null
          : lookupFlowField(op.flowFieldKey, op.goal.x, op.goal.y, op.goal.radius || 4.5, op.goal.level || 0);
        const ctrl = new AgentController({
          vehicle: veh,
          isEgo: Boolean(op.isEgo),
          presetId: op.presetId,
          driverParams: op.driverParams,
          seed: op.seed,
          planSlot: op.planSlot,
          routeIndex: op.routeIndex !== undefined ? op.routeIndex : -1,
          costmap,
          goal: op.goal,
          goalNodeIndex: op.goalNodeIndex !== undefined ? op.goalNodeIndex : -1,
          flowField: ff,
          roadGraph: useTbt ? roadGraph : null,
          corridorCache: useTbt ? corridorCache : null,
          edgeTravelTime: buffers.edgeTravelTime || null,
          simTime: op.simTime || 0,
          initialVehicles: [],
          stalledCars: [],
        });
        ctrl.baseRuleWeight = op.baseRuleWeight !== undefined ? op.baseRuleWeight : ctrl.driverParams.ruleWeight;
        ctrl.baseSvo = op.baseSvo !== undefined ? op.baseSvo : (ctrl.driverParams.svo ?? 0.45);
        ctrl.progressAnchor = { x: veh.x, y: veh.y, t: op.simTime || 0 };
        ownedAgents.set(op.slotIdx, {
          slotIdx: op.slotIdx,
          id: veh.id,
          idNum: op.idNum,
          controller: ctrl,
        });
        dirty = true;
        break;
      }
      case 'remove': {
        if (ownedAgents.delete(op.slotIdx)) dirty = true;
        break;
      }
      case 'setGoal': {
        const entry = ownedAgents.get(op.slotIdx);
        if (!entry) break;
        const gLv = op.goalLevel || 0;
        const ctrl = entry.controller;
        ctrl.queuedBehindRedLight = false;
        ctrl.waitingInQueue = false;
        ctrl.lastInteractions = [];
        if (ctrl.navSession) {
          ctrl.setGoal(
            costmap,
            op.x,
            op.y,
            op.radius || 4.5,
            op.simTime || 0,
            op.goalNodeIndex !== undefined ? op.goalNodeIndex : -1,
            true,
            gLv,
            buffers.edgeTravelTime || null
          );
          break;
        }
        const ff = lookupFlowField(op.flowFieldKey, op.x, op.y, op.radius || 4.5, gLv);
        ctrl.goal = { x: ff.goalX, y: ff.goalY, radius: op.radius || 4.5, level: gLv };
        ctrl.goalNodeIndex = op.goalNodeIndex !== undefined ? op.goalNodeIndex : -1;
        ctrl.flowField = ff;
        ctrl.hybridPath = [];
        ctrl.hybridCursor = 0;
        ctrl.hybridTimer = 0;
        ctrl.stuckStartPos = null;
        ctrl.ruleWaitSec = 0;
        ctrl.courtesyWaitSec = 0;
        ctrl.lastRuleCtx = null;
        ctrl.lastStopDirective = null;
        ctrl.lastLaneDirective = null;
        ctrl.activeJunctionState = null;
        ctrl.laneChanger.reset();
        ctrl.arbiterState.standoffSec = 0;
        ctrl.arbiterState.creepTimer = 0;
        ctrl.arbiterState.backoffTimer = 0;
        ctrl.progressAnchor = { x: ctrl.vehicle.x, y: ctrl.vehicle.y, t: op.simTime || 0 };
        break;
      }
      case 'relocate': {
        const entry = ownedAgents.get(op.slotIdx);
        if (!entry) break;
        const ctrl = entry.controller;
        const v = ctrl.vehicle;
        v.x = op.x;
        v.y = op.y;
        v.theta = op.theta;
        v.trailerTheta = op.trailerTheta !== undefined && Number.isFinite(op.trailerTheta) ? op.trailerTheta : v.theta;
        if (v.trailerYawRate !== undefined) v.trailerYawRate = 0;
        if (v.yawRate !== undefined) v.yawRate = 0;
        v.level = op.level || 0;
        v.z = op.z !== undefined ? op.z : v.level;
        v.v = op.v;
        v.delta = 0;
        v.a = 0;
        v.prevA = 0;
        v.jerk = 0;
        v.latAcc = 0;
        v.turnSignal = 0;
        v.trail = [];
        ctrl.stuckTotalSec = 0;
        ctrl.patienceAccum = 0;
        ctrl.ruleWaitSec = 0;
        ctrl.courtesyWaitSec = 0;
        ctrl.waitingAtRedLight = false;
        ctrl.queuedBehindRedLight = false;
        ctrl.waitingInQueue = false;
        ctrl.lastInteractions = [];
        ctrl.mppi.reset(op.mppiSeed !== undefined ? op.mppiSeed : ctrl.seed + 101);
        ctrl.perception.reset(ctrl.seed + 17);
        const gLv = op.goal.level || 0;
        if (
          ctrl.navSession &&
          ctrl.navSession.planGoal(
            v,
            { x: op.goal.x, y: op.goal.y, radius: op.goal.radius || 4.5, level: gLv },
            buffers.edgeTravelTime || null,
            op.simTime || 0
          ) &&
          ctrl.navSession.activeFlowField
        ) {
          ctrl.flowField = ctrl.navSession.activeFlowField;
          ctrl.goal = { x: ctrl.flowField.goalX, y: ctrl.flowField.goalY, radius: op.goal.radius || 4.5, level: gLv };
        } else {
          const ff = lookupFlowField(op.flowFieldKey, op.goal.x, op.goal.y, op.goal.radius || 4.5, gLv);
          ctrl.goal = { x: ff.goalX, y: ff.goalY, radius: op.goal.radius || 4.5, level: gLv };
          ctrl.flowField = ff;
        }
        ctrl.goalNodeIndex = op.goalNodeIndex !== undefined ? op.goalNodeIndex : -1;
        ctrl.hybridPath = [];
        ctrl.hybridCursor = 0;
        ctrl.hybridTimer = 0;
        ctrl.stuckStartPos = null;
        ctrl.lastRuleCtx = null;
        ctrl.lastStopDirective = null;
        ctrl.lastLaneDirective = null;
        ctrl.activeJunctionState = null;
        ctrl.laneChanger.reset();
        ctrl.ruleRng = createRng((op.mppiSeed !== undefined ? op.mppiSeed : ctrl.seed) + 313);
        ctrl.arbiterState.standoffSec = 0;
        ctrl.arbiterState.creepTimer = 0;
        ctrl.arbiterState.backoffTimer = 0;
        ctrl.arbiterState.creepThreshold = 0.25 + ctrl.ruleRng() * 0.75;
        ctrl.progressAnchor = { x: v.x, y: v.y, t: op.simTime || 0 };
        break;
      }
      case 'setVehicleType': {
        const entry = ownedAgents.get(op.slotIdx);
        if (!entry) break;
        const ctrl = entry.controller;
        const v = ctrl.vehicle;
        const spec = resolveVehicleType(op.vehicleType);
        const canonical = spec ? spec.key : op.vehicleType;
        if (typeof ctrl.setVehicleType === 'function') {
          ctrl.setVehicleType(canonical);
        } else if (typeof v.setVehicleType === 'function') {
          v.setVehicleType(canonical);
        } else {
          applyVehicleTypeSpec(v, spec ? spec.typeId : op.vehicleTypeId);
        }
        if (op.trailerTheta !== undefined && Number.isFinite(op.trailerTheta)) {
          v.trailerTheta = op.trailerTheta;
        } else if (v.trailerTheta === undefined || !Number.isFinite(v.trailerTheta)) {
          v.trailerTheta = v.theta;
        }
        if (v.trailerYawRate !== undefined) v.trailerYawRate = 0;
        if (v.yawRate !== undefined) v.yawRate = 0;
        break;
      }
      case 'setHeavyKeepRightEnabled': {
        heavyKeepRightEnabled = Boolean(op.enabled);
        break;
      }
      case 'setParams': {
        const entry = ownedAgents.get(op.slotIdx);
        if (!entry) break;
        const ctrl = entry.controller;
        if (op.presetId !== undefined) ctrl.presetId = op.presetId;
        if (op.driverParams) ctrl.driverParams = { ...op.driverParams };
        if (op.ruleWeight !== undefined) ctrl.driverParams.ruleWeight = op.ruleWeight;
        if (op.baseRuleWeight !== undefined) ctrl.baseRuleWeight = op.baseRuleWeight;
        if (op.svo !== undefined) ctrl.driverParams.svo = op.svo;
        if (op.baseSvo !== undefined) ctrl.baseSvo = op.baseSvo;
        break;
      }
      case 'setPlanSlot': {
        const entry = ownedAgents.get(op.slotIdx);
        if (!entry) break;
        entry.controller.planSlot = op.planSlot;
        break;
      }
      case 'setTrafficLightsEnabled': {
        trafficLights.setEnabled(Boolean(op.enabled));
        if (!op.enabled) {
          for (let j = 0; j < sortedOwned.length; j++) {
            const c = sortedOwned[j].controller;
            c.waitingAtRedLight = false;
            c.queuedBehindRedLight = false;
            c.waitingInQueue = false;
            c.activeStopLines = [];
          }
        }
        break;
      }
      default:
        break;
    }
  }
  if (dirty) rebuildSortedOwned();
}

function handleStep(msg, reply) {
  const t0 = typeof performance !== 'undefined' ? performance.now() : Date.now();
  if (msg.ops && msg.ops.length > 0) applySyncOps(msg.ops);

  const highWater = msg.vehicleCount;
  const stalledCount = msg.stalledCount;
  const pedCount = msg.pedCount || 0;
  const simTime = msg.simTime;
  const dt = msg.dt;
  const planDt = msg.planDt;
  const slot = msg.slot;
  const egoHoldAtGoal = Boolean(msg.egoHoldAtGoal);
  const inspectedSlot = msg.inspectedSlot;
  const exportAllPlans = Boolean(msg.exportAllPlans);
  const exportInspectedOverlay = msg.exportInspectedOverlay !== false;
  if (typeof msg.heavyKeepRightEnabled === 'boolean') {
    heavyKeepRightEnabled = msg.heavyKeepRightEnabled;
  }

  if (!useShared) {
    buffers.inVeh.set(msg.inVeh);
    buffers.idNums.set(msg.idNums);
    if (stalledCount > 0 && msg.stalled) {
      buffers.stalled.set(msg.stalled);
    }
    if (pedCount > 0 && msg.inPed) {
      buffers.inPed.set(msg.inPed);
    }
    if (buffers.edgeTravelTime && msg.edgeTravelTime) {
      buffers.edgeTravelTime.set(msg.edgeTravelTime);
    }
    if (buffers.edgeSpeedRatio && msg.edgeSpeedRatio) {
      buffers.edgeSpeedRatio.set(msg.edgeSpeedRatio);
    }
  }

  const inVeh = buffers.inVeh;
  const outVeh = buffers.outVeh;
  const idNums = buffers.idNums;
  const stalledBuf = buffers.stalled;
  const inPedBuf = buffers.inPed;
  const resBuf = buffers.res;
  const trajBuf = buffers.traj;
  const trajLenBuf = buffers.trajLen;

  activeVehList.length = 0;
  for (let i = 0; i < highWater; i++) {
    const flags = inVeh[i * VEH_STRIDE + 15];
    if (!(flags & FLAG_ACTIVE)) continue;
    const proxy = vehicleProxies[i];
    readVehicleFromBuf(inVeh, i, proxy);
    const idStr = getCachedIdStr(idNums[i]);
    proxy.id = idStr;
    proxy.isEgo = Boolean(flags & FLAG_EGO);
    proxy.isStalled = false;
    activeVehList.push(proxy);
  }

  activeStallList.length = 0;
  for (let i = 0; i < stalledCount; i++) {
    const o = i * STALL_STRIDE;
    const sp = stalledProxies[i];
    applyVehicleTypeSpec(sp, stalledBuf[o + STALL_OFF_VEHICLE_TYPE_ID] | 0);
    sp.x = stalledBuf[o];
    sp.y = stalledBuf[o + 1];
    sp.theta = stalledBuf[o + 2];
    sp.length = stalledBuf[o + 3];
    sp.width = stalledBuf[o + 4];
    sp.circleOffset = stalledBuf[o + 5];
    sp.circleRadius = stalledBuf[o + 6];
    sp.circleCount = stalledBuf[o + STALL_OFF_CIRCLE_COUNT] | 0;
    sp.trailerTheta = stalledBuf[o + STALL_OFF_TRAILER_THETA];
    sp.id = `stall-${stalledBuf[o + 7] | 0}`;
    sp.z = stalledBuf[o + 8];
    sp.level = stalledBuf[o + 9] | 0;
    sp.v = 0;
    activeStallList.push(sp);
  }

  activePedList.length = 0;
  for (let i = 0; i < pedCount; i++) {
    const pp = pedProxies[i];
    readPedestrianFromBuf(inPedBuf, i, pp);
    activePedList.push(pp);
  }

  spatialGrid.rebuild(activeVehList, activeVehList.length);
  pedSpatialGrid.rebuild(activePedList, activePedList.length);

  let planCount = 0;
  let planMsSum = 0;
  let inspectedOverlay = null;

  const shieldOpts = {
    trafficLights,
    simTime,
    costmap,
    pedestrians: activePedList,
    pedSpatialGrid,
  };
  for (let i = 0; i < sortedOwned.length; i++) {
    const entry = sortedOwned[i];
    const slotIdx = entry.slotIdx;
    const ctrl = entry.controller;

    let plannedThisStep = false;
    let borrowedLane = false;
    let phantomActive = false;

    if (ctrl.planSlot === slot) {
      const isEgoHold = ctrl.isEgo && egoHoldAtGoal;
      const pRes = ctrl.planStep(simTime, planDt, costmap, activeVehList, activeStallList, {
        holdAtGoal: isEgoHold,
        exportSamples: slotIdx === inspectedSlot,
        trafficLights,
        spatialGrid,
        pedestrians: activePedList,
        pedSpatialGrid,
        edgeTravelTime: buffers.edgeTravelTime || null,
        edgeSpeedRatio: buffers.edgeSpeedRatio || null,
        heavyKeepRightEnabled,
      });
      plannedThisStep = true;
      borrowedLane = Boolean(pRes.borrowedLane);
      phantomActive = Boolean(pRes.phantomActive);
      if (pRes.computeMs > 0) {
        planCount++;
        planMsSum += pRes.computeMs;
      }
    }

    const wrongWay = ctrl.physicsStep(dt, costmap, activeVehList, activeStallList, spatialGrid, shieldOpts);

    let outFlags = FLAG_ACTIVE;
    if (ctrl.isEgo) outFlags |= FLAG_EGO;
    if (ctrl.waitingAtRedLight) outFlags |= FLAG_WAITING_RED;
    if (ctrl.queuedBehindRedLight) outFlags |= FLAG_QUEUED_RED;
    if (ctrl.waitingInQueue) outFlags |= FLAG_WAITING_QUEUE;
    if (wrongWay) outFlags |= FLAG_WRONG_WAY;
    if (borrowedLane) outFlags |= FLAG_BORROWED_LANE;
    if (phantomActive) outFlags |= FLAG_PHANTOM_ACTIVE;

    writeVehicleToBuf(outVeh, slotIdx, ctrl.vehicle, outFlags);

    const rOff = slotIdx * RES_STRIDE;
    resBuf[rOff] = modeToId(ctrl.mode);
    resBuf[rOff + 1] = ctrl.lastPlanMs;
    resBuf[rOff + 2] = ctrl.stuckTotalSec;
    resBuf[rOff + 3] = ctrl.hybridTriggers;
    resBuf[rOff + 4] = ctrl.phantomTriggers;
    resBuf[rOff + 5] = plannedThisStep ? 1 : 0;
    resBuf[rOff + 6] = ctrl.flowField.goalX;
    resBuf[rOff + 7] = ctrl.flowField.goalY;
    resBuf[rOff + 8] = ctrl.flowField.goalLevel || 0;
    resBuf[rOff + 9] = costmap.sampleRoadClass ? costmap.sampleRoadClass(ctrl.vehicle.x, ctrl.vehicle.y, ctrl.vehicle.level || 0) : 0;

    if (exportAllPlans && plannedThisStep) {
      packTrajectory(trajBuf, trajLenBuf, slotIdx, ctrl.mppi.lastBestTraj);
    }

    if (exportInspectedOverlay && slotIdx === inspectedSlot) {
      const lp = ctrl.lastPerception || {};
      inspectedOverlay = {
        slotIdx,
        mode: ctrl.mode,
        lastPlanMs: ctrl.lastPlanMs,
        lastInteractions: ctrl.lastInteractions || [],
        laneSummary: ctrl.lastLaneSummary || null,
        svo: ctrl.driverParams?.svo ?? 0.45,
        lastSamples: ctrl.mppi.lastSamples,
        lastBestTraj: ctrl.mppi.lastBestTraj,
        hybridPath: ctrl.hybridPath,
        trail: ctrl.vehicle.trail,
        navSummary: ctrl.getNavSummary(buffers.edgeTravelTime || null, buffers.edgeSpeedRatio || null, simTime),
        lastPerception: {
          ...lp,
          eye: lp.eye,
          polygon: lp.polygon || [],
          pedestrians: lp.pedestrians || [],
          phantoms: lp.phantoms || [],
          allObstacles: lp.allObstacles || [],
          visibleIds: Array.from(lp.visibleIds || []),
          visiblePedIds: Array.from(lp.visiblePedIds || []),
        },
      };
    }
  }

  const workerMs = (typeof performance !== 'undefined' ? performance.now() : Date.now()) - t0;

  if (!useShared) {
    const n = sortedOwned.length;
    const slots = new Int32Array(n);
    const veh = new Float32Array(n * VEH_STRIDE);
    const res = new Float32Array(n * RES_STRIDE);
    const trajLen = new Uint8Array(n);
    const traj = exportAllPlans ? new Float32Array(n * TRAJ_STRIDE) : null;
    for (let i = 0; i < n; i++) {
      const sIdx = sortedOwned[i].slotIdx;
      slots[i] = sIdx;
      veh.set(outVeh.subarray(sIdx * VEH_STRIDE, (sIdx + 1) * VEH_STRIDE), i * VEH_STRIDE);
      res.set(resBuf.subarray(sIdx * RES_STRIDE, (sIdx + 1) * RES_STRIDE), i * RES_STRIDE);
      trajLen[i] = trajLenBuf[sIdx];
      if (traj) {
        traj.set(trajBuf.subarray(sIdx * TRAJ_STRIDE, (sIdx + 1) * TRAJ_STRIDE), i * TRAJ_STRIDE);
      }
    }
    const transfers = [slots.buffer, veh.buffer, res.buffer, trajLen.buffer];
    if (traj) transfers.push(traj.buffer);
    reply(
      {
        type: 'stepDone',
        workerId,
        workerMs,
        planCount,
        planMsSum,
        inspectedOverlay,
        shardOut: { slots, veh, res, trajLen, traj },
      },
      transfers
    );
    return;
  }

  reply({
    type: 'stepDone',
    workerId,
    workerMs,
    planCount,
    planMsSum,
    inspectedOverlay,
    shardOut: null,
  });
}

attachWorkerSelf((msg, reply) => {
  if (!msg || !msg.type) return;
  try {
    switch (msg.type) {
      case 'init':
        handleInit(msg, reply);
        break;
      case 'buildFlowFields':
        handleBuildFlowFields(msg, reply);
        break;
      case 'registerFlowFields':
        handleRegisterFlowFields(msg, reply);
        break;
      case 'exportAgents':
        reply({ type: 'agentsExported', agents: exportAgents(msg.slots) });
        break;
      case 'importAgents':
        importAgents(msg.agents);
        reply({ type: 'agentsImported' });
        break;
      case 'syncAgents':
        applySyncOps(msg.ops);
        reply({ type: 'syncDone', workerId });
        break;
      case 'step':
        handleStep(msg, reply);
        break;
      default:
        break;
    }
  } catch (err) {
    reply({
      type: 'error',
      workerId,
      message: err && err.message ? err.message : String(err),
      stack: err && err.stack ? err.stack : '',
    });
  }
});
