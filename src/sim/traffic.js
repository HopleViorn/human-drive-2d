import { createRng } from '../core/math.js';
import {
  DRIVER_PRESETS,
  RULE_GEOMETRY,
  ROAD_CLASS,
  VEHICLE_TYPES,
  getVehicleType,
} from '../core/presets.js';
import { getCachedFlowField } from '../map/flowfield.js';
import { Vehicle } from './vehicle.js';
import { AgentController } from '../ai/agentController.js';
import { planTbtRoute } from '../nav/tbtRouter.js';

const COMPACT_VEHICLE_SCENARIOS = new Set([
  'five_way',
  'stalled_overtake',
  'blind_intersection',
  'plaza_chaos',
]);
const CAR_HALF_LENGTH = 2.2;
const DEFAULT_LATERAL_PAD = 0.7;
const ARTICULATED_MIN_LANE_WIDTH = 2.95;
const BUS_MIN_LANE_WIDTH = 2.75;

function getVehicleTypeList() {
  if (Array.isArray(VEHICLE_TYPES)) return VEHICLE_TYPES;
  if (VEHICLE_TYPES && typeof VEHICLE_TYPES === 'object') return Object.values(VEHICLE_TYPES);
  return [];
}

const VEHICLE_TYPE_LIST = getVehicleTypeList();

export function pickVehicleType(rng, roadClass, laneInfo, scenario) {
  if (typeof rng !== 'function') return 'car';
  const r = rng();
  const types = VEHICLE_TYPE_LIST;
  if (types.length === 0) return 'car';
  const scenarioId = typeof scenario === 'string' ? scenario : (scenario && scenario.id) || '';
  const compactScenario = COMPACT_VEHICLE_SCENARIOS.has(scenarioId);
  let rc = roadClass;
  if ((rc === undefined || rc === null || rc === 0) && laneInfo && laneInfo.roadClass) {
    rc = laneInfo.roadClass;
  }
  const onRoad = laneInfo ? laneInfo.onRoad !== false : true;
  let laneWidth = 0;
  if (laneInfo) {
    if (laneInfo.laneWidth > 0) {
      laneWidth = laneInfo.laneWidth;
    } else if (laneInfo.halfWidth > 0 && laneInfo.laneCount > 0) {
      const fullLaneSpan = laneInfo.isOneWay ? laneInfo.halfWidth * 2 : laneInfo.halfWidth;
      laneWidth = fullLaneSpan / Math.max(1, laneInfo.laneCount);
    }
  }
  const allowArticulated =
    !compactScenario &&
    rc !== ROAD_CLASS.LOCAL &&
    onRoad &&
    (laneWidth <= 0 || laneWidth >= ARTICULATED_MIN_LANE_WIDTH);
  const allowBus = laneWidth <= 0 || laneWidth >= BUS_MIN_LANE_WIDTH;

  let total = 0;
  const allowed = [];
  for (let i = 0; i < types.length; i++) {
    const spec = types[i];
    if (!spec) continue;
    const share = spec.fleetShare > 0 ? spec.fleetShare : 0;
    if (share <= 0) continue;
    if (spec.trailer && !allowArticulated) continue;
    if (spec.key === 'bus' && !allowBus) continue;
    allowed.push(spec);
    total += share;
  }
  if (allowed.length === 0) return 'car';
  const u = r >= 0 && r < 1 ? r : 0;
  let ticket = u * total;
  for (let i = 0; i < allowed.length; i++) {
    ticket -= allowed[i].fleetShare;
    if (ticket < 0) return allowed[i].key;
  }
  return allowed[allowed.length - 1].key;
}

function computeForwardGraphDistances(roadGraph, startX, startY, startTheta, startLevel) {
  const edgeCount = roadGraph.edgeCount || roadGraph.edges.length;
  if (edgeCount === 0) return null;
  const edges = roadGraph.edges;
  const outgoing = roadGraph.outgoing;

  let startEdgeId = -1;
  let startS = 0;
  const match = roadGraph.matchPose(startX, startY, startTheta, startLevel);
  if (match && match.edgeId >= 0 && match.edgeId < edgeCount) {
    startEdgeId = match.edgeId;
    startS = Math.max(0, Math.min(edges[startEdgeId].length || 0, match.s));
  } else {
    const cands = roadGraph.findCandidateEdgesForPoint(startX, startY, startLevel, 28);
    if (!cands || cands.length === 0) return null;
    const fx = Math.cos(startTheta);
    const fy = Math.sin(startTheta);
    let bestScore = Infinity;
    for (let i = 0; i < cands.length; i++) {
      const c = cands[i];
      if (c.edgeId < 0 || c.edgeId >= edgeCount) continue;
      const pt = roadGraph.getEdgePointAtS(c.edgeId, c.s);
      const dirDot = pt ? pt.dx * fx + pt.dy * fy : 0;
      const score = c.dist - dirDot * 6.0;
      if (score < bestScore) {
        bestScore = score;
        startEdgeId = c.edgeId;
        startS = Math.max(0, Math.min(edges[c.edgeId].length || 0, c.s));
      }
    }
  }
  if (startEdgeId < 0) return null;

  const distToStart = new Float64Array(edgeCount);
  const distToEnd = new Float64Array(edgeCount);
  const firstStep = new Int32Array(edgeCount);
  const visited = new Uint8Array(edgeCount);
  distToStart.fill(Infinity);
  distToEnd.fill(Infinity);
  firstStep.fill(-1);

  const startRem = Math.max(0, (edges[startEdgeId].length || 0) - startS);
  distToEnd[startEdgeId] = startRem;

  // Compact binary min-heap keyed by distToEnd
  const heapId = [startEdgeId];
  const heapD = [startRem];
  const heapPush = (id, d) => {
    let i = heapId.length;
    heapId.push(id);
    heapD.push(d);
    while (i > 0) {
      const p = (i - 1) >> 1;
      if (heapD[p] <= d) break;
      heapId[i] = heapId[p];
      heapD[i] = heapD[p];
      i = p;
    }
    heapId[i] = id;
    heapD[i] = d;
  };
  const heapPop = () => {
    const top = heapId[0];
    const lastId = heapId.pop();
    const lastD = heapD.pop();
    const sz = heapId.length;
    if (sz > 0) {
      let i = 0;
      while (true) {
        const l = (i << 1) + 1;
        if (l >= sz) break;
        const r = l + 1;
        const s = r < sz && heapD[r] < heapD[l] ? r : l;
        if (heapD[s] >= lastD) break;
        heapId[i] = heapId[s];
        heapD[i] = heapD[s];
        i = s;
      }
      heapId[i] = lastId;
      heapD[i] = lastD;
    }
    return top;
  };

  while (heapId.length > 0) {
    const u = heapPop();
    if (visited[u]) continue;
    visited[u] = 1;
    const uEnd = distToEnd[u];
    const outs = outgoing ? outgoing[u] : null;
    if (!outs) continue;
    for (let i = 0; i < outs.length; i++) {
      if (outs[i].turnType === 'uturn') continue;
      const v = outs[i].toEdge;
      if (v < 0 || v >= edgeCount) continue;
      if (uEnd < distToStart[v]) {
        distToStart[v] = uEnd;
        firstStep[v] = u === startEdgeId ? v : firstStep[u];
      }
      if (visited[v]) continue;
      const candEnd = uEnd + (edges[v].length || 0);
      if (candEnd < distToEnd[v]) {
        distToEnd[v] = candEnd;
        heapPush(v, candEnd);
      }
    }
  }

  return { startEdgeId, startS, startRem, distToStart, firstStep };
}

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
    this.typeRng = createRng(seed + 811);
    this.heavyKeepRightEnabled =
      options && options.heavyKeepRightEnabled !== undefined
        ? Boolean(options.heavyKeepRightEnabled)
        : true;
    this.mixedFleetEnabled =
      options && options.mixedFleetEnabled !== undefined ? Boolean(options.mixedFleetEnabled) : true;
    this.agents = [];
    this.idSeq = 1;
    this.targetCount = Math.max(0, (scenario.defaultAgentCount || 4) - 1);
    this.tripsCompleted = 0;
    this.isPortalMode = Boolean(
      scenario.entryPortals && scenario.exitPortals && scenario.exitPortals.length >= 2
    );
    this.isNetworkMode = Boolean(scenario.networkNodes && scenario.networkNodes.length >= 2);
    this.respawnTimer = 0;
    this.roadGraph = options && options.roadGraph ? options.roadGraph : null;
    this.corridorCache = options && options.corridorCache ? options.corridorCache : null;
    this.trafficState = options && options.trafficState ? options.trafficState : null;

    // Prewarm shared FlowField cache only when road-graph TBT routing is not active
    if (!(options && options.skipFlowFieldPrewarm) && !(this.roadGraph && this.roadGraph.enabled)) {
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
    this.typeRng = createRng(this.seed + 811);
    this.targetCount = Math.max(0, targetNpcCount);
    this.fillUpToTarget(egoController, stalledCars, 0, planInterval);
  }

  _vehicleMetrics(veh, fallbackType = null) {
    let spec = null;
    let typeKey = null;
    if (typeof veh === 'string') {
      typeKey = veh;
    } else if (typeof veh === 'number') {
      typeKey = veh;
    } else if (veh && typeof veh === 'object') {
      if (veh.vehicleParams && veh.vehicleParams.totalLength) spec = veh.vehicleParams;
      const rawType = veh.vehicleType;
      if (rawType !== undefined && rawType !== null) {
        if (typeof rawType === 'string' || typeof rawType === 'number') {
          typeKey = rawType;
        } else if (typeof rawType === 'object') {
          spec = rawType;
          typeKey = rawType.key !== undefined ? rawType.key : null;
        }
      }
      if (typeKey === null && veh.vehicleTypeId !== undefined && veh.vehicleTypeId !== null) {
        typeKey = veh.vehicleTypeId;
      }
    }
    if (!spec && typeKey === null && fallbackType !== null && fallbackType !== undefined) {
      typeKey = fallbackType;
    }
    if (!spec && typeKey !== null && typeKey !== undefined) {
      spec = getVehicleType(typeKey);
    }
    let totalLength = 0;
    let width = 0;
    if (spec) {
      totalLength = spec.totalLength || spec.length || 0;
      width = spec.width || 0;
      if (spec.trailer && spec.trailer.width > width) width = spec.trailer.width;
    }
    if (!totalLength && veh && typeof veh === 'object') {
      totalLength = veh.totalLength || veh.length || 0;
      width = Math.max(width, veh.width || 0);
    }
    if (!totalLength) totalLength = 4.4;
    if (!width) width = 1.9;
    const canonicalKey =
      spec && spec.key !== undefined
        ? spec.key
        : (typeof typeKey === 'string' ? typeKey : null);
    return {
      spec,
      typeKey: canonicalKey,
      totalLength,
      halfLength: totalLength * 0.5,
      halfWidth: width * 0.5,
    };
  }

  _footprintPointOk(x, y, cosT, sinT, s, latOff, level) {
    const px = x + cosT * s;
    const py = y + sinT * s;
    if (!this.costmap.isWalkableWorld(px, py, level)) return false;
    if (latOff > 0.2) {
      const rx = -sinT * latOff;
      const ry = cosT * latOff;
      if (!this.costmap.isWalkableWorld(px + rx, py + ry, level)) return false;
      if (!this.costmap.isWalkableWorld(px - rx, py - ry, level)) return false;
    }
    return true;
  }

  _poseFitsVehicle(pose, spec, level) {
    const cosT = Math.cos(pose.theta);
    const sinT = Math.sin(pose.theta);
    const halfLen = (spec.length || 4.4) * 0.5;
    let front = halfLen;
    let rear = -halfLen;
    let width = spec.width || 1.9;
    if (spec.trailer) {
      const trailerLen = spec.trailer.length || 0;
      const trailerWidth = spec.trailer.width || 0;
      if (trailerWidth > width) width = trailerWidth;
      const hitch = spec.hitchOffset || 0;
      const centerOff = spec.trailerCenterOffset || 0;
      const trailerRear = hitch - centerOff - trailerLen * 0.5;
      const trailerFront = hitch - centerOff + trailerLen * 0.5;
      if (trailerRear < rear) rear = trailerRear;
      if (trailerFront > front) front = trailerFront;
    }
    if (spec.totalLength && front - rear < spec.totalLength - 0.25) {
      rear = Math.min(rear, front - spec.totalLength);
    }
    const latOff = Math.max(0, width * 0.5 - 0.25);
    const step = 1.6;
    for (let s = rear; s <= front + 1e-4; s += step) {
      if (!this._footprintPointOk(pose.x, pose.y, cosT, sinT, s, latOff, level)) return false;
    }
    if (!this._footprintPointOk(pose.x, pose.y, cosT, sinT, front, latOff, level)) return false;
    if (!this._footprintPointOk(pose.x, pose.y, cosT, sinT, rear, latOff, level)) return false;
    return true;
  }

  prepareSpawn(start, heavyKeepRightEnabled = true, vehicleType = null) {
    if (!start) return null;
    const level = start.level || 0;
    const baseX = start.x;
    const baseY = start.y;
    if (!this.costmap.isWalkableWorld(baseX, baseY, level)) return null;
    const theta = start.theta || 0;
    const cosT = Math.cos(theta);
    const sinT = Math.sin(theta);
    const laneInfo = {};
    if (typeof this.costmap.sampleLaneInfo === 'function') {
      this.costmap.sampleLaneInfo(baseX, baseY, theta, laneInfo, cosT, sinT, level);
    }

    let requested = vehicleType !== null && vehicleType !== undefined ? vehicleType : null;
    if (requested === null && start.vehicleType !== undefined && start.vehicleType !== null) {
      requested = start.vehicleType;
    }
    let spec;
    let typeKey;
    if (requested !== null) {
      spec = getVehicleType(requested);
      typeKey = spec && spec.key !== undefined ? spec.key : (typeof requested === 'string' ? requested : 'car');
    } else if (this.mixedFleetEnabled) {
      const roadClass = laneInfo.onRoad ? laneInfo.roadClass || 0 : 0;
      typeKey = pickVehicleType(this.typeRng, roadClass, laneInfo, this.scenario);
      spec = getVehicleType(typeKey);
      typeKey = spec && spec.key !== undefined ? spec.key : typeKey;
    } else {
      typeKey = 'car';
      spec = getVehicleType('car');
    }
    if (!spec) {
      spec = getVehicleType('car');
      typeKey = 'car';
    }

    const hasTrailer = Boolean(spec.trailer);
    if (hasTrailer && !laneInfo.onRoad) return null;

    let x = baseX;
    let y = baseY;
    let shifted = false;
    const nearJunction =
      Array.isArray(this.scenario?.junctions) &&
      this.scenario.junctions.some(
        (j) => (j.level || 0) === level && Math.hypot(j.x - baseX, j.y - baseY) < 35.0
      );
    if (
      heavyKeepRightEnabled &&
      spec.keepRightWeight >= 0.85 &&
      laneInfo.onRoad &&
      laneInfo.roadClass === ROAD_CLASS.EXPRESSWAY &&
      !nearJunction &&
      laneInfo.laneCount >= 2 &&
      laneInfo.laneIndex < laneInfo.laneCount - 1 &&
      laneInfo.outerOff !== undefined &&
      laneInfo.signedOff !== undefined &&
      laneInfo.dirX !== undefined &&
      laneInfo.dirY !== undefined
    ) {
      const delta = laneInfo.outerOff - laneInfo.signedOff;
      if (Math.abs(delta) > 0.05) {
        const desiredSign = laneInfo.desiredSign || 1;
        const nx = delta * desiredSign * -laneInfo.dirY;
        const ny = delta * desiredSign * laneInfo.dirX;
        const cx = baseX + nx;
        const cy = baseY + ny;
        if (this.costmap.isWalkableWorld(cx, cy, level)) {
          x = cx;
          y = cy;
          shifted = true;
        }
      }
    }

    const needFootprint = hasTrailer || (spec.totalLength || spec.length || 0) > 5.0;
    if (needFootprint) {
      if (!this._poseFitsVehicle({ x, y, theta }, spec, level)) {
        if (!shifted) return null;
        if (!this._poseFitsVehicle({ x: baseX, y: baseY, theta }, spec, level)) return null;
        x = baseX;
        y = baseY;
      }
    }

    return {
      ...start,
      x,
      y,
      theta,
      level,
      vehicleType: typeKey,
    };
  }

  _clearanceBlocked(cand, pose, cosT, sinT, z, other, minClear, sep, lateralPad, ignoreVehicle, aheadMode) {
    if (!other) return false;
    const ov = other.vehicle ? other.vehicle : other;
    if (!ov) return false;
    if (
      ignoreVehicle &&
      (other === ignoreVehicle ||
        ov === ignoreVehicle ||
        (ignoreVehicle.id !== undefined && ov.id !== undefined && ignoreVehicle.id === ov.id))
    ) {
      return false;
    }
    const oz = ov.z !== undefined ? ov.z : ov.level || 0;
    if (Math.abs(oz - z) >= sep) return false;
    const dx = ov.x - pose.x;
    const dy = ov.y - pose.y;
    if (!aheadMode && dx * dx + dy * dy < minClear * minClear) return true;
    const along = dx * cosT + dy * sinT;
    const latSigned = -dx * sinT + dy * cosT;
    const otherM = this._vehicleMetrics(ov, null);
    const extraCand = Math.max(0, cand.halfLength - CAR_HALF_LENGTH);
    const extraOther = Math.max(0, otherM.halfLength - CAR_HALF_LENGTH);
    const dPhi = (ov.theta || 0) - (pose.theta || 0);
    const cdp = Math.abs(Math.cos(dPhi));
    const sdp = Math.abs(Math.sin(dPhi));
    const otherProjHalfWidth = sdp * otherM.halfLength + cdp * otherM.halfWidth;
    if (aheadMode) {
      if (along <= 0) return false;
      const aheadLimit = minClear + extraCand + extraOther;
      if (along >= aheadLimit) return false;
      const latLimit = Math.max(2.6, cand.halfWidth + otherProjHalfWidth + lateralPad);
      return Math.abs(latSigned) < latLimit;
    }
    const alongLimit = minClear + extraCand + extraOther;
    if (Math.abs(along) >= alongLimit) return false;
    const latLimit = Math.max(2.6, cand.halfWidth + otherProjHalfWidth + lateralPad);
    return Math.abs(latSigned) < latLimit;
  }

  spawnClearance(veh, spawnPose, minClear = 12.0, mode = null) {
    if (!spawnPose) return false;
    const opts = mode && typeof mode === 'object' ? mode : null;
    const modeStr = typeof mode === 'string' ? mode : opts && opts.mode ? opts.mode : 'spawn';
    const aheadMode = modeStr === 'ahead';
    const level = spawnPose.level || 0;
    const x = spawnPose.x;
    const y = spawnPose.y;
    const theta = spawnPose.theta || 0;
    const cosT = Math.cos(theta);
    const sinT = Math.sin(theta);
    const fallbackType = spawnPose.vehicleType !== undefined ? spawnPose.vehicleType : null;
    const cand = this._vehicleMetrics(veh !== null && veh !== undefined ? veh : fallbackType, fallbackType);
    const sep = opts && opts.elevationSep !== undefined ? opts.elevationSep : RULE_GEOMETRY.elevationSep;
    const lateralPad = opts && opts.lateralPad !== undefined ? opts.lateralPad : DEFAULT_LATERAL_PAD;
    const ignoreVehicle = opts ? opts.ignoreVehicle || opts.ignore || null : null;
    if (!aheadMode && (!opts || opts.checkWalkable !== false)) {
      if (!this.costmap.isWalkableWorld(x, y, level)) return false;
    }
    const z = this.costmap.sampleElevation(x, y, level);
    const egoVehicle = opts ? opts.egoVehicle || opts.ego || null : null;
    if (
      egoVehicle &&
      this._clearanceBlocked(
        cand,
        spawnPose,
        cosT,
        sinT,
        z,
        egoVehicle,
        minClear,
        sep,
        lateralPad,
        ignoreVehicle,
        aheadMode
      )
    ) {
      return false;
    }
    const vehicles = opts && opts.vehicles !== undefined
      ? opts.vehicles
      : opts && opts.agents !== undefined
        ? opts.agents
        : this.agents;
    if (vehicles) {
      for (let i = 0; i < vehicles.length; i++) {
        if (
          this._clearanceBlocked(
            cand,
            spawnPose,
            cosT,
            sinT,
            z,
            vehicles[i],
            minClear,
            sep,
            lateralPad,
            ignoreVehicle,
            aheadMode
          )
        ) {
          return false;
        }
      }
    }
    if (!aheadMode && opts && opts.stalledCars) {
      const stalledCars = opts.stalledCars;
      const stalledClear = opts.stalledClear !== undefined ? opts.stalledClear : 9.5;
      for (let i = 0; i < stalledCars.length; i++) {
        if (
          this._clearanceBlocked(
            cand,
            spawnPose,
            cosT,
            sinT,
            z,
            stalledCars[i],
            stalledClear,
            sep,
            lateralPad,
            ignoreVehicle,
            false
          )
        ) {
          return false;
        }
      }
    }
    return true;
  }

  canSpawnAt(x, y, egoVehicle, stalledCars, minClear = 12.0, level = 0, vehicleType = null) {
    return this.spawnClearance(vehicleType || 'car', { x, y, theta: 0, level }, minClear, {
      egoVehicle: egoVehicle || null,
      stalledCars: stalledCars || [],
      vehicles: this.agents,
    });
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

    if (this.roadGraph && this.roadGraph.enabled) {
      const rg = this.roadGraph;
      const fwd = computeForwardGraphDistances(rg, fromX, fromY, fromTheta, fromLevel);
      const startPt = fwd ? rg.getEdgePointAtS(fwd.startEdgeId, fwd.startS) : null;
      let bestReachableIdx = -1;
      let bestReachableD = -1;

      if (fwd) {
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
          const gCands = rg.findCandidateEdgesForPoint(p.x, p.y, pLv, 28);
          if (!gCands || gCands.length === 0) continue;
          const onSideCands = gCands.filter((c) => c.onSide);
          const useCands = onSideCands.length > 0 ? onSideCands : gCands;
          let minGoalDist = Infinity;
          for (let j = 0; j < useCands.length; j++) {
            if (useCands[j].dist < minGoalDist) minGoalDist = useCands[j].dist;
          }
          let routeDist = Infinity;
          let stepEdge = -1;
          for (let j = 0; j < useCands.length; j++) {
            const c = useCands[j];
            if (c.dist > minGoalDist + 6.0) continue;
            let candDist = Infinity;
            let candStep = -1;
            if (c.edgeId === fwd.startEdgeId && c.s >= fwd.startS - 2.0) {
              candDist = Math.max(0, c.s - fwd.startS);
              candStep = fwd.startEdgeId;
            } else if (Number.isFinite(fwd.distToStart[c.edgeId])) {
              candDist = fwd.distToStart[c.edgeId] + c.s;
              candStep = fwd.firstStep[c.edgeId];
            }
            if (candDist < routeDist) {
              routeDist = candDist;
              stepEdge = candStep;
            }
          }
          if (!Number.isFinite(routeDist)) continue;
          if (d > bestReachableD) {
            bestReachableD = d;
            bestReachableIdx = i;
          }
          if (d < effMinDist) continue;
          let dirPt = startPt;
          if (fwd.startRem <= 4.0 && stepEdge >= 0 && stepEdge !== fwd.startEdgeId) {
            dirPt = rg.getEdgePointAtS(stepEdge, 0) || startPt;
          }
          const dirDot = dirPt ? dirPt.dx * fx + dirPt.dy * fy : (dx * fx + dy * fy) / Math.max(1e-3, d);
          if (dirDot <= 0.15) continue;
          const goalDot = (dx * fx + dy * fy) / Math.max(1e-3, d);
          const sameRingLoop = Boolean(fromLevel > 0 && pLv === fromLevel && p.continueLoop);
          if (!sameRingLoop && goalDot <= -0.15) continue;
          const isStrong = sameRingLoop ? dirDot > 0.45 : dirDot > 0.45 && goalDot > 0.25;
          if (balanced) {
            (isStrong ? strong : mild).push({ index: i, weight: 1 / Math.max(1, routeDist) });
          } else {
            const detour = routeDist - d;
            const offAxis = Math.max(0, d - (dx * fx + dy * fy));
            const cost = Math.max(1, routeDist + 2 * detour + 2 * offAxis);
            (isStrong ? strong : mild).push({ index: i, weight: 1 / Math.pow(cost, 3) });
          }
        }
      } else {
        // Fallback when start pose is slightly off-graph
        const edgeTT = this.trafficState?.edgeTravelTime || null;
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
          const route = planTbtRoute(
            rg,
            { x: fromX, y: fromY, theta: fromTheta, level: fromLevel },
            { x: p.x, y: p.y, radius: 5.2, level: pLv },
            edgeTT,
            { diversityStrength: 0 }
          );
          if (!route) continue;
          if (route.maneuvers?.[0]?.index === 0 && route.maneuvers[0].turnType === 'uturn') continue;
          if (d > bestReachableD) {
            bestReachableD = d;
            bestReachableIdx = i;
          }
          if (d < effMinDist) continue;
          const routeDist = route.totalLength;
          let dot = (dx * fx + dy * fy) / Math.max(1e-3, d);
          if (route.polyline && route.polyline.length >= 2) {
            const gx = route.polyline[1][0] - route.polyline[0][0];
            const gy = route.polyline[1][1] - route.polyline[0][1];
            const gl = Math.hypot(gx, gy);
            if (gl > 1e-4) dot = (gx * fx + gy * fy) / gl;
          }
          if (dot <= 0.15) continue;
          const goalDot = (dx * fx + dy * fy) / Math.max(1e-3, d);
          const sameRingLoop = Boolean(fromLevel > 0 && pLv === fromLevel && p.continueLoop);
          if (!sameRingLoop && goalDot <= -0.15) continue;
          const isStrong = sameRingLoop ? dot > 0.45 : dot > 0.45 && goalDot > 0.25;
          if (balanced) {
            (isStrong ? strong : mild).push({ index: i, weight: 1 / Math.max(1, routeDist) });
          } else {
            const detour = routeDist - d;
            const offAxis = Math.max(0, d - (dx * fx + dy * fy));
            const cost = Math.max(1, routeDist + 2 * detour + 2 * offAxis);
            (isStrong ? strong : mild).push({ index: i, weight: 1 / Math.pow(cost, 3) });
          }
        }
      }

      const pool = strong.length > 0 ? strong : mild;
      if (pool.length === 0) {
        const fallbackIdx = bestReachableIdx >= 0 ? bestReachableIdx : farthestIdx;
        return { index: fallbackIdx, node: exits[fallbackIdx] };
      }
      let ticket = this.rng() * pool.reduce((sum, candidate) => sum + candidate.weight, 0);
      let pick = bestReachableIdx >= 0 ? bestReachableIdx : farthestIdx;
      for (const candidate of pool) {
        pick = candidate.index;
        ticket -= candidate.weight;
        if (ticket <= 0) break;
      }
      return { index: pick, node: exits[pick] };
    }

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

  hasVehicleAheadInLane(x, y, theta, egoVehicle, minAhead = 13.0, level = 0, vehicleType = null) {
    return !this.spawnClearance(vehicleType || 'car', { x, y, theta, level }, minAhead, {
      mode: 'ahead',
      egoVehicle: egoVehicle || null,
      vehicles: this.agents,
    });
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
      svo: Math.max(-0.25, Math.min(1.0, (base.svo ?? 0.45) + (this.rng() - 0.5) * 0.45)),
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
      vehicleType: spawn.vehicleType || 'car',
      trailerTheta: spawn.theta,
      maxTrail: 36,
    });

    const otherVehicles = [egoVehicle, ...this.agents.map((a) => a.vehicle)];
    const goalRadius = this.isPortalMode || this.isNetworkMode ? 5.2 : 4.8;
    const useRoadGraph = Boolean(this.roadGraph && this.roadGraph.enabled);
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
      flowField: useRoadGraph ? null : getCachedFlowField(this.costmap, goal.x, goal.y, goalRadius, goalLevel),
      roadGraph: useRoadGraph ? this.roadGraph : null,
      corridorCache: useRoadGraph ? this.corridorCache : null,
      edgeTravelTime: useRoadGraph ? (this.trafficState?.edgeTravelTime || null) : null,
      simTime,
      initialVehicles: otherVehicles,
      stalledCars,
    });
    ctrl.progressAnchor = { x: veh.x, y: veh.y, t: simTime };
    return ctrl;
  }

  _spawnClearForPose(vehicleType, pose, minClear, egoVehicle, stalledCars, needAhead = false, aheadMin = 13.0) {
    if (
      !this.spawnClearance(vehicleType, pose, minClear, {
        egoVehicle,
        stalledCars,
        vehicles: this.agents,
      })
    ) {
      return false;
    }
    if (
      needAhead &&
      !this.spawnClearance(vehicleType, pose, aheadMin, {
        mode: 'ahead',
        egoVehicle,
        vehicles: this.agents,
      })
    ) {
      return false;
    }
    return true;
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
          const pose = this.prepareSpawn(start, this.heavyKeepRightEnabled, null);
          if (!pose) continue;
          const sLv = pose.level || 0;
          if (!this._spawnClearForPose(pose.vehicleType, pose, minClear, egoVeh, stalledCars)) continue;
          const pick = this.pickForwardExit(pose.x, pose.y, pose.theta, null, sLv);
          this.agents.push(
            this.createUnifiedAgent(pose, pick.node, null, egoVeh, stalledCars, -1, pick.index, simTime, planInterval, 0.72, 6.2)
          );
        }
        if (this.agents.length < this.targetCount && this.scenario.extraSpawns && this.scenario.extraSpawns.length > 0) {
          const extras = this.scenario.extraSpawns;
          const eOrder = this.shuffleIndices(extras.length);
          const extraClear = this.targetCount > 80 ? 10.5 : 12.0;
          for (let idx = 0; idx < eOrder.length && this.agents.length < this.targetCount; idx++) {
            const start = extras[eOrder[idx]];
            const pose = this.prepareSpawn(start, this.heavyKeepRightEnabled, null);
            if (!pose) continue;
            const sLv = pose.level || 0;
            if (!this._spawnClearForPose(pose.vehicleType, pose, extraClear, egoVeh, stalledCars)) continue;
            const pick = this.pickForwardExit(pose.x, pose.y, pose.theta, null, sLv);
            this.agents.push(
              this.createUnifiedAgent(pose, pick.node, null, egoVeh, stalledCars, -1, pick.index, simTime, planInterval, 0.72, 6.2)
            );
          }
        }
        return;
      }

      const entries = this.scenario.entryPortals;
      const order = this.shuffleIndices(entries.length);
      for (let idx = 0; idx < order.length && this.agents.length < this.targetCount; idx++) {
        const entry = entries[order[idx]];
        const pose = this.prepareSpawn(entry, this.heavyKeepRightEnabled, null);
        if (!pose) continue;
        const eLv = pose.level || 0;
        if (!this._spawnClearForPose(pose.vehicleType, pose, 15.0, egoVeh, stalledCars, true, 13.0)) continue;
        const pick = this.pickForwardExit(pose.x, pose.y, pose.theta, null, eLv);
        this.agents.push(
          this.createUnifiedAgent(pose, pick.node, null, egoVeh, stalledCars, -1, pick.index, simTime, planInterval, 0.68, 5.8)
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
            const pose = this.prepareSpawn(start, this.heavyKeepRightEnabled, null);
            if (!pose) continue;
            const sLv = pose.level || 0;
            if (!this._spawnClearForPose(pose.vehicleType, pose, 12.5, egoVeh, stalledCars)) continue;
            const pick = this.pickForwardExit(pose.x, pose.y, pose.theta, null, sLv);
            this.agents.push(
              this.createUnifiedAgent(pose, pick.node, null, egoVeh, stalledCars, -1, pick.index, simTime, planInterval, 0.68, 5.8)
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
        const pose = this.prepareSpawn(start, this.heavyKeepRightEnabled, null);
        if (!pose) continue;
        if (!this._spawnClearForPose(pose.vehicleType, pose, 12.5, egoVeh, stalledCars)) continue;
        const pick = this.pickDistantNode(pose.x, pose.y, startIdx, 58);
        const agent = this.createUnifiedAgent(
          pose,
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
      const pose = this.prepareSpawn(route.spawn, this.heavyKeepRightEnabled, null);
      if (pose && this._spawnClearForPose(pose.vehicleType, pose, 13.0, egoVeh, stalledCars)) {
        this.agents.push(
          this.createUnifiedAgent(pose, route.goal, route.speed, egoVeh, stalledCars, rIdx, -1, simTime, planInterval)
        );
        continue;
      }
      // Try another route index if preferred is busy
      let found = -1;
      let altPose = null;
      for (let j = 0; j < routes.length; j++) {
        if (j === rIdx) continue;
        const alt = routes[j];
        const p = this.prepareSpawn(alt.spawn, this.heavyKeepRightEnabled, null);
        if (p && this._spawnClearForPose(p.vehicleType, p, 13.0, egoVeh, stalledCars)) {
          found = j;
          altPose = p;
          break;
        }
      }
      if (found < 0) break;
      const altRoute = routes[found];
      this.agents.push(
        this.createUnifiedAgent(altPose, altRoute.goal, altRoute.speed, egoVeh, stalledCars, found, -1, simTime, planInterval)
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
            a.setGoal(this.costmap, pick.node.x, pick.node.y, 5.2, simTime, pick.index, true, pick.node.level || 0, this.trafficState?.edgeTravelTime || null);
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
            const pose = this.prepareSpawn(node, this.heavyKeepRightEnabled, v.vehicleType || null);
            if (!pose) continue;
            const nLv = pose.level || 0;
            const clear =
              this.spawnClearance(v, pose, 15.0, {
                egoVehicle: egoController.vehicle,
                stalledCars,
                vehicles: this.agents,
                ignoreVehicle: v,
              }) &&
              this.spawnClearance(v, pose, 13.0, {
                mode: 'ahead',
                egoVehicle: egoController.vehicle,
                vehicles: this.agents,
                ignoreVehicle: v,
              });
            if (clear) {
              v.x = pose.x;
              v.y = pose.y;
              v.theta = pose.theta;
              v.level = nLv;
              v.z = this.costmap.sampleElevation(pose.x, pose.y, nLv);
              v.v = this.costmap.hasRoadHierarchy && nLv > 0
                ? Math.min(a.driverParams.targetSpeed * 0.9, 9.8)
                : Math.min(a.driverParams.targetSpeed * 0.68, 5.8);
              v.delta = 0;
              v.trail = [];
              v.trailerTheta = v.theta;
              v.trailerYawRate = 0;
              v.yawRate = 0;
              a.stuckTotalSec = 0;
              a.mppi.reset(a.seed + 101 + Math.floor(simTime * 10));
              const pick = this.pickForwardExit(pose.x, pose.y, pose.theta, null, nLv);
              a.setGoal(this.costmap, pick.node.x, pick.node.y, 5.2, simTime, pick.index, true, pick.node.level || 0, this.trafficState?.edgeTravelTime || null);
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
          a.setGoal(this.costmap, pick.node.x, pick.node.y, 5.2, simTime, pick.index, true, 0, this.trafficState?.edgeTravelTime || null);
        }
        if (offRoad || a.stuckTotalSec > 12.0) {
          // Recycle cleanly to a clear network node without masking collision metrics
          const nodes = this.scenario.networkNodes;
          let relocated = false;
          for (let tries = 0; tries < 8; tries++) {
            const ni = Math.floor(this.rng() * nodes.length);
            const node = nodes[ni];
            const pose = this.prepareSpawn(node, this.heavyKeepRightEnabled, v.vehicleType || null);
            if (!pose) continue;
            const clear = this.spawnClearance(v, pose, 14.0, {
              egoVehicle: egoController.vehicle,
              stalledCars,
              vehicles: this.agents,
              ignoreVehicle: v,
            });
            if (clear) {
              v.x = pose.x;
              v.y = pose.y;
              v.theta = pose.theta;
              v.v = 2.0;
              v.delta = 0;
              v.trail = [];
              v.trailerTheta = v.theta;
              v.trailerYawRate = 0;
              v.yawRate = 0;
              a.stuckTotalSec = 0;
              a.mppi.reset(a.seed + 101 + Math.floor(simTime * 10));
              const pick = this.pickDistantNode(pose.x, pose.y, ni, 55);
              a.setGoal(this.costmap, pick.node.x, pick.node.y, 5.2, simTime, pick.index, true, 0, this.trafficState?.edgeTravelTime || null);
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
