import { clamp, createRng, getVehicleProjection } from '../core/math.js';
import { RULE_GEOMETRY } from '../core/presets.js';
import { SpatialGrid } from '../core/spatialGrid.js';
import {
  MAX_PEDESTRIANS,
  PED_STATE_SIDEWALK,
  PED_STATE_WAIT,
  PED_STATE_CROSSING,
  writePedestrianToBuf,
} from '../parallel/protocol.js';
import { Pedestrian } from './pedestrian.js';

const PED_COLORS = [
  '#f472b6',
  '#a78bfa',
  '#2dd4bf',
  '#fbbf24',
  '#fb7185',
  '#4ade80',
  '#38bdf8',
  '#c084fc',
];

export class PedestrianManager {
  constructor(scenario, seed = 2026, targetCount = null) {
    this.scenario = scenario || {};
    this.graph = this.scenario.sidewalkGraph || null;
    this.crosswalks = this.scenario.crosswalks || [];
    this.worldWidth = this.scenario.worldWidth || 360;
    this.worldHeight = this.scenario.worldHeight || 240;
    this.maxCount = Math.min(MAX_PEDESTRIANS, this.scenario.maxPedestrianCount || 0);
    this.seed = seed;
    this.rng = createRng(seed + 907);
    this.pedestrians = [];
    this.idSeq = 1;
    this.crossingsCompleted = 0;
    this.pedSpatialGrid = new SpatialGrid(this.worldWidth, this.worldHeight, 8, MAX_PEDESTRIANS);
    this._pedBuf = [];
    this._vehBuf = [];
    this._vehicleProjection = {};

    this._edgeMap = new Map();
    this._sidewalkEdges = [];
    if (this.graph && this.graph.edges) {
      for (let i = 0; i < this.graph.edges.length; i++) {
        const e = this.graph.edges[i];
        this._edgeMap.set(`${e.a}:${e.b}`, e);
        this._edgeMap.set(`${e.b}:${e.a}`, e);
        if (e.kind === 'sidewalk') {
          this._sidewalkEdges.push(e);
        }
      }
    }

    const desired =
      targetCount !== null && targetCount !== undefined
        ? targetCount
        : this.scenario.defaultPedestrianCount || 0;
    this.targetCount = this.graph ? clamp(Math.round(desired), 0, this.maxCount) : 0;
    this.fillUpToTarget();
  }

  setTargetCount(count) {
    if (!this.graph || this.maxCount <= 0) {
      this.targetCount = 0;
      this.pedestrians = [];
      return 0;
    }
    const clamped = clamp(Math.round(count), 0, this.maxCount);
    this.targetCount = clamped;
    while (this.pedestrians.length > clamped) {
      this.pedestrians.pop();
    }
    this.fillUpToTarget();
    return this.pedestrians.length;
  }

  getEdge(a, b) {
    return this._edgeMap.get(`${a}:${b}`) || null;
  }

  findPath(startId, goalId) {
    if (!this.graph) return [];
    const nodes = this.graph.nodes;
    if (startId === goalId) return [startId];
    const n = nodes.length;
    const gScore = new Float32Array(n);
    const fScore = new Float32Array(n);
    const cameFrom = new Int32Array(n);
    const closed = new Uint8Array(n);
    const inOpen = new Uint8Array(n);
    gScore.fill(Infinity);
    fScore.fill(Infinity);
    cameFrom.fill(-1);

    const goal = nodes[goalId];
    const open = [startId];
    inOpen[startId] = 1;
    gScore[startId] = 0;
    fScore[startId] = Math.hypot(goal.x - nodes[startId].x, goal.y - nodes[startId].y);

    while (open.length > 0) {
      let bestPos = 0;
      let cur = open[0];
      let bestF = fScore[cur];
      for (let i = 1; i < open.length; i++) {
        const id = open[i];
        if (fScore[id] < bestF) {
          bestF = fScore[id];
          cur = id;
          bestPos = i;
        }
      }
      if (cur === goalId) {
        const path = [];
        let k = cur;
        while (k !== -1) {
          path.push(k);
          k = cameFrom[k];
        }
        path.reverse();
        return path;
      }
      open.splice(bestPos, 1);
      inOpen[cur] = 0;
      closed[cur] = 1;

      const curNode = nodes[cur];
      const adj = curNode.adj;
      for (let i = 0; i < adj.length; i++) {
        const next = adj[i].to;
        if (closed[next]) continue;
        const pen = adj[i].kind === 'crosswalk' ? 1.15 : 1.0;
        const tentG = gScore[cur] + adj[i].len * pen;
        if (tentG < gScore[next]) {
          cameFrom[next] = cur;
          gScore[next] = tentG;
          fScore[next] = tentG + Math.hypot(goal.x - nodes[next].x, goal.y - nodes[next].y);
          if (!inOpen[next]) {
            open.push(next);
            inOpen[next] = 1;
          }
        }
      }
    }
    return [];
  }

  pickGoalNode(fromId, minDist = null) {
    const nodes = this.graph.nodes;
    const from = nodes[fromId];
    const effMin =
      minDist !== null
        ? minDist
        : Math.max(40, Math.min(this.worldWidth, this.worldHeight) * 0.25);
    const cands = [];
    for (let i = 0; i < nodes.length; i++) {
      if (i === fromId || nodes[i].adj.length === 0) continue;
      if (Math.hypot(nodes[i].x - from.x, nodes[i].y - from.y) >= effMin) {
        cands.push(i);
      }
    }
    if (cands.length === 0) {
      for (let i = 0; i < nodes.length; i++) {
        if (i !== fromId && nodes[i].adj.length > 0) cands.push(i);
      }
    }
    return cands[Math.floor(this.rng() * cands.length)] ?? fromId;
  }

  hasPedNearby(x, y, minDist = 1.2) {
    const d2 = minDist * minDist;
    for (let i = 0; i < this.pedestrians.length; i++) {
      const p = this.pedestrians[i];
      const dx = p.x - x;
      const dy = p.y - y;
      if (dx * dx + dy * dy < d2) return true;
    }
    return false;
  }

  spawnOne() {
    if (!this.graph || this._sidewalkEdges.length === 0) return false;
    const nodes = this.graph.nodes;
    for (let attempt = 0; attempt < 24; attempt++) {
      const e = this._sidewalkEdges[Math.floor(this.rng() * this._sidewalkEdges.length)];
      if (e.len < 6.0) continue;
      const t = 0.15 + this.rng() * 0.7;
      const forward = this.rng() >= 0.5;
      const fromId = forward ? e.a : e.b;
      const toId = forward ? e.b : e.a;
      const ux = forward ? e.ux : -e.ux;
      const uy = forward ? e.uy : -e.uy;
      const rx = -uy;
      const ry = ux;
      const sideBias = 0.22 + this.rng() * 0.16;
      const x = nodes[e.a].x + (nodes[e.b].x - nodes[e.a].x) * t + rx * sideBias;
      const y = nodes[e.a].y + (nodes[e.b].y - nodes[e.a].y) * t + ry * sideBias;
      if (attempt < 16 && this.hasPedNearby(x, y, 1.35)) continue;

      const goalId = this.pickGoalNode(toId);
      const rest = this.findPath(toId, goalId);
      if (rest.length === 0) continue;

      const idNum = this.idSeq++;
      const desiredSpeed = 1.25 + this.rng() * 0.3;
      const briskSpeed = 2.08 + this.rng() * 0.2;
      const ped = new Pedestrian({
        id: `ped-${idNum}`,
        idNum,
        x,
        y,
        vx: ux * desiredSpeed * 0.5,
        vy: uy * desiredSpeed * 0.5,
        theta: Math.atan2(uy, ux),
        v: desiredSpeed * 0.5,
        radius: RULE_GEOMETRY.pedRadius,
        desiredSpeed,
        briskSpeed,
        color: PED_COLORS[(idNum - 1) % PED_COLORS.length],
        state: PED_STATE_SIDEWALK,
        activeCrosswalkId: -1,
        routeNodes: [fromId, ...rest],
        routeCursor: 0,
        sideBias,
        waitOffset: (this.rng() - 0.5) * 1.4,
      });
      this.pedestrians.push(ped);
      return true;
    }
    return false;
  }

  fillUpToTarget() {
    while (this.pedestrians.length < this.targetCount) {
      if (!this.spawnOne()) break;
    }
  }

  isStalledCarBlockingCrosswalk(cw, stalledCars) {
    if (!stalledCars || stalledCars.length === 0) return false;
    for (let i = 0; i < stalledCars.length; i++) {
      const sc = stalledCars[i];
      if ((sc.z ?? sc.level ?? 0) >= RULE_GEOMETRY.elevationSep) continue;
      if (sc.hasTrailer || (sc.length ?? 0) > 4.5) {
        if (this.getCrosswalkVehicleGap(cw, sc, 0.65) <= 0) return true;
        continue;
      }
      const dx = sc.x - cw.cx;
      const dy = sc.y - cw.cy;
      const along = dx * cw.ux + dy * cw.uy;
      const roadDist = dx * cw.nx + dy * cw.ny;
      if (Math.abs(along) < cw.roadHalfWidth + 0.8 && Math.abs(roadDist) < cw.width * 0.5 + 2.6) {
        return true;
      }
    }
    return false;
  }

  getCrosswalkVehicleGap(cw, vehicle, padding = 0) {
    const tangent = cw.cx * cw.ux + cw.cy * cw.uy;
    const normal = cw.cx * cw.nx + cw.cy * cw.ny;
    const span = cw.roadHalfWidth + padding;
    const proj = getVehicleProjection(vehicle, cw.ux, cw.uy, this._vehicleProjection);
    if (proj.min > tangent + span || proj.max < tangent - span) return Infinity;
    getVehicleProjection(vehicle, cw.nx, cw.ny, proj);
    return Math.max(proj.min - normal, normal - proj.max) - cw.width * 0.5 - padding;
  }

  canStartCrossing(cw, simTime, trafficLights, vehicleSpatialGrid, allVehicles, stalledCars) {
    const sig = trafficLights ? trafficLights.getCrosswalkPedSignal(cw, simTime) : 'unsignalized';
    if (sig !== 'unsignalized' && sig !== 'walk') {
      return false;
    }
    if (this.isStalledCarBlockingCrosswalk(cw, stalledCars)) {
      return false;
    }

    const queryR = (sig === 'unsignalized' ? 32.0 : 24.0) + Math.max(0, (vehicleSpatialGrid?.maxVehicleEnvelope ?? 0) - 2.4);
    const nearby = vehicleSpatialGrid
      ? vehicleSpatialGrid.queryRadius(cw.cx, cw.cy, queryR, this._vehBuf)
      : (allVehicles || []);

    for (let i = 0; i < nearby.length; i++) {
      const v = nearby[i];
      if ((v.z !== undefined ? v.z : (v.level || 0)) >= RULE_GEOMETRY.elevationSep) continue;
      const dx = v.x - cw.cx;
      const dy = v.y - cw.cy;
      const along = dx * cw.ux + dy * cw.uy;
      const roadDist = dx * cw.nx + dy * cw.ny;
      const speed = Math.max(0, v.v);
      const vDotN = Math.cos(v.theta) * cw.nx + Math.sin(v.theta) * cw.ny;

      const longVehicle = v.hasTrailer || (v.length ?? 0) > 4.5;
      if (!longVehicle && Math.abs(along) > cw.roadHalfWidth + 1.6) continue;

      const overlapMargin = Math.abs(v.v) < 0.8 ? 2.25 : 2.6;
      const shapeGap = longVehicle ? this.getCrosswalkVehicleGap(cw, v, 0.4) : Infinity;
      if (longVehicle ? shapeGap < 0 : Math.abs(roadDist) < cw.width * 0.5 + overlapMargin) {
        // Vehicle physically overlapping or immediately exiting/entering the crosswalk strip
        return false;
      }

      const approaching = roadDist * vDotN < -0.15;
      if (!approaching) continue;
      const dToCw = longVehicle ? shapeGap : Math.abs(roadDist) - 2.2 - cw.width * 0.5;
      const approachSpeed = Math.abs(speed * vDotN);

      if (sig !== 'unsignalized') {
        if (approachSpeed > 2.2 && dToCw < Math.max(6.0, approachSpeed * 1.5)) {
          return false;
        }
      } else {
        if (dToCw < 1.0) return false;
        if (approachSpeed > 1.2 && dToCw / approachSpeed < 3.4) {
          return false;
        }
      }
    }
    return true;
  }

  hasWaitingVehicleNearCrosswalk(cw, vehicleSpatialGrid, allVehicles) {
    const nearby = vehicleSpatialGrid
      ? vehicleSpatialGrid.queryRadius(cw.cx, cw.cy, cw.roadHalfWidth + 12.0, this._vehBuf)
      : (allVehicles || []);
    for (let i = 0; i < nearby.length; i++) {
      const v = nearby[i];
      if ((v.z !== undefined ? v.z : (v.level || 0)) >= RULE_GEOMETRY.elevationSep) continue;
      const dx = v.x - cw.cx;
      const dy = v.y - cw.cy;
      if (Math.abs(dx * cw.ux + dy * cw.uy) > cw.roadHalfWidth + 1.8) continue;
      if (Math.abs(dx * cw.nx + dy * cw.ny) < 12.0 && Math.abs(v.v) < 2.5) {
        return true;
      }
    }
    return false;
  }

  computeSfmRepulsion(ped, fwdX, fwdY, weight = 1.0) {
    const nearby = this.pedSpatialGrid.queryRadius(ped.x, ped.y, 1.9, this._pedBuf);
    let fx = 0;
    let fy = 0;
    for (let i = 0; i < nearby.length; i++) {
      const o = nearby[i];
      if (o === ped) continue;
      const dx = ped.x - o.x;
      const dy = ped.y - o.y;
      const d = Math.hypot(dx, dy);
      if (d < 0.05 || d > 1.85) continue;
      // Ignore pedestrians strictly behind
      const along = (-dx * fwdX + -dy * fwdY) / d;
      if (along < -0.55) continue;
      const minSep = ped.radius + o.radius + 0.16;
      const mag = weight * 1.45 * Math.exp((minSep - d) / 0.34);
      fx += (dx / d) * mag;
      fy += (dy / d) * mag;
    }
    return { x: fx, y: fy };
  }

  getStoppedVehicleBypassTarget(ped, farX, farY, vehicleSpatialGrid, allVehicles) {
    const nearby = vehicleSpatialGrid
      ? vehicleSpatialGrid.queryRadius(ped.x, ped.y, 5.5, this._vehBuf)
      : (allVehicles || []);
    let best = null;
    let bestDistSq = Infinity;
    for (let i = 0; i < nearby.length; i++) {
      const v = nearby[i];
      if ((v.z !== undefined ? v.z : (v.level || 0)) >= RULE_GEOMETRY.elevationSep) continue;
      if (Math.abs(v.v) >= 1.2) continue;
      const cos = Math.cos(v.theta);
      const sin = Math.sin(v.theta);
      const dx = ped.x - v.x;
      const dy = ped.y - v.y;
      const lx = dx * cos + dy * sin;
      const ly = -dx * sin + dy * cos;
      const hlHard = (v.length || 4.4) * 0.5 + ped.radius + 0.14;
      const hwHard = (v.width || 1.9) * 0.5 + ped.radius + 0.14;
      if (Math.abs(lx) >= hlHard + 0.75 || Math.abs(ly) >= hwHard + 0.75) continue;

      const fdx = farX - v.x;
      const fdy = farY - v.y;
      const flx = fdx * cos + fdy * sin;
      const fly = -fdx * sin + fdy * cos;
      if (Math.abs(lx) >= hlHard + 0.05 && lx * (flx - lx) >= 0) continue;
      if (Math.abs(ly) >= hwHard + 0.05 && ly * (fly - ly) >= 0) continue;

      const distSq = dx * dx + dy * dy;
      if (distSq < bestDistSq) {
        bestDistSq = distSq;
        best = { v, cos, sin, lx, ly, fly, hlHard, hwHard };
      }
    }
    if (!best) {
      ped._avoidVehId = null;
      return null;
    }

    const { v, cos, sin, lx, ly, fly, hlHard, hwHard } = best;
    const endSign =
      ped._avoidVehId === v.id && ped._avoidEndSign
        ? ped._avoidEndSign
        : (lx >= 0 ? 1 : -1);
    ped._avoidVehId = v.id;
    ped._avoidEndSign = endSign;

    const farSideY = fly >= 0 ? 1 : -1;
    const endX = endSign * (hlHard + 0.65);
    let tgtLy;
    if (lx * endSign < hlHard + 0.25 && ly * farSideY < 0) {
      tgtLy = (ly >= 0 ? 1 : -1) * (hwHard + 0.32);
    } else {
      tgtLy = farSideY * (hwHard + 0.45);
    }
    return {
      x: v.x + endX * cos - tgtLy * sin,
      y: v.y + endX * sin + tgtLy * cos,
    };
  }

  enforceStoppedVehicleClearance(ped, vehicleSpatialGrid, allVehicles) {
    const nearby = vehicleSpatialGrid
      ? vehicleSpatialGrid.queryRadius(ped.x, ped.y, 5.5, this._vehBuf)
      : (allVehicles || []);
    for (let i = 0; i < nearby.length; i++) {
      const v = nearby[i];
      if ((v.z !== undefined ? v.z : (v.level || 0)) >= RULE_GEOMETRY.elevationSep) continue;
      if (Math.abs(v.v) >= 1.2) continue;
      const cos = Math.cos(v.theta);
      const sin = Math.sin(v.theta);
      const dx = ped.x - v.x;
      const dy = ped.y - v.y;
      const lx = dx * cos + dy * sin;
      const ly = -dx * sin + dy * cos;
      const hlHard = (v.length || 4.4) * 0.5 + ped.radius + 0.14;
      const hwHard = (v.width || 1.9) * 0.5 + ped.radius + 0.14;
      if (Math.abs(lx) >= hlHard || Math.abs(ly) >= hwHard) continue;

      const penX = hlHard - Math.abs(lx);
      const penY = hwHard - Math.abs(ly);
      let outLx = lx;
      let outLy = ly;
      let nlx = 0;
      let nly = 0;
      if (penX <= penY) {
        nlx = lx >= 0 ? 1 : -1;
        outLx = nlx * hlHard;
      } else {
        nly = ly >= 0 ? 1 : -1;
        outLy = nly * hwHard;
      }
      ped.x = v.x + outLx * cos - outLy * sin;
      ped.y = v.y + outLx * sin + outLy * cos;
      const wx = nlx * cos - nly * sin;
      const wy = nlx * sin + nly * cos;
      const vn = ped.vx * wx + ped.vy * wy;
      if (vn < 0) {
        ped.vx -= vn * wx;
        ped.vy -= vn * wy;
      }
    }
  }

  rerouteFromCurrent(ped, anchorNodeId) {
    const goalId = this.pickGoalNode(anchorNodeId);
    const nextPath = this.findPath(anchorNodeId, goalId);
    if (nextPath.length >= 2) {
      ped.routeNodes = nextPath;
      ped.routeCursor = 0;
    } else {
      const adj = this.graph.nodes[anchorNodeId].adj;
      if (adj.length > 0) {
        ped.routeNodes = [anchorNodeId, adj[0].to];
        ped.routeCursor = 0;
      }
    }
  }

  step(dt, simTime, allVehicles = [], stalledCars = [], trafficLights = null, vehicleSpatialGrid = null) {
    if (!this.graph || this.pedestrians.length === 0) return;
    const nodes = this.graph.nodes;
    this.pedSpatialGrid.rebuild(this.pedestrians, this.pedestrians.length);

    for (let i = 0; i < this.pedestrians.length; i++) {
      const ped = this.pedestrians[i];
      if (ped.routeCursor >= ped.routeNodes.length - 1) {
        this.rerouteFromCurrent(ped, ped.routeNodes[ped.routeNodes.length - 1] ?? 0);
        if (ped.routeNodes.length < 2) continue;
      }

      const fromId = ped.routeNodes[ped.routeCursor];
      const toId = ped.routeNodes[ped.routeCursor + 1];
      const edge = this.getEdge(fromId, toId);
      if (!edge) {
        this.rerouteFromCurrent(ped, fromId);
        continue;
      }

      if (edge.kind === 'sidewalk') {
        const na = nodes[fromId];
        const nb = nodes[toId];
        const forward = fromId === edge.a;
        const ux = forward ? edge.ux : -edge.ux;
        const uy = forward ? edge.uy : -edge.uy;
        const rx = -uy;
        const ry = ux;

        const targetX = nb.x + rx * ped.sideBias;
        const targetY = nb.y + ry * ped.sideBias;
        const tx = targetX - ped.x;
        const ty = targetY - ped.y;
        const tDist = Math.hypot(tx, ty) || 1;
        const desVx = (tx / tDist) * ped.desiredSpeed;
        const desVy = (ty / tDist) * ped.desiredSpeed;
        const rep = this.computeSfmRepulsion(ped, ux, uy, 1.0);
        const ax = clamp((desVx - ped.vx) * 4.5 + rep.x, -4.0, 4.0);
        const ay = clamp((desVy - ped.vy) * 4.5 + rep.y, -4.0, 4.0);

        ped.vx += ax * dt;
        ped.vy += ay * dt;
        const sp = Math.hypot(ped.vx, ped.vy);
        if (sp > ped.desiredSpeed) {
          ped.vx = (ped.vx / sp) * ped.desiredSpeed;
          ped.vy = (ped.vy / sp) * ped.desiredSpeed;
        }
        ped.x += ped.vx * dt;
        ped.y += ped.vy * dt;

        // Strictly clamp pedestrian inside the sidewalk corridor
        const relX = ped.x - na.x;
        const relY = ped.y - na.y;
        const s = clamp(relX * ux + relY * uy, -0.35, edge.len + 0.35);
        const lat = clamp(relX * rx + relY * ry, -edge.halfWidth, edge.halfWidth);
        ped.x = na.x + ux * s + rx * lat;
        ped.y = na.y + uy * s + ry * lat;

        ped.v = Math.hypot(ped.vx, ped.vy);
        if (ped.v > 0.12) ped.theta = Math.atan2(ped.vy, ped.vx);
        ped.state = PED_STATE_SIDEWALK;
        ped.activeCrosswalkId = -1;
        ped.waitTimer = 0;

        if (Math.hypot(ped.x - nb.x, ped.y - nb.y) < 0.9 || s >= edge.len - 0.35) {
          ped.routeCursor++;
        }
        continue;
      }

      // Crosswalk edge: law-abiding curb wait + brisk clearance
      const cw = this.crosswalks[edge.crosswalkId];
      if (!cw) {
        ped.routeCursor++;
        continue;
      }
      const dir = fromId === cw.nodeA ? 1 : -1;
      const uDirX = dir * cw.ux;
      const uDirY = dir * cw.uy;
      const latMax = cw.width * 0.44;
      const latOff = clamp(ped.waitOffset, -latMax, latMax);
      const startNode = nodes[fromId];
      const farNode = nodes[toId];
      const startCurb = dir > 0 ? cw.curbA : cw.curbB;
      const farCurb = dir > 0 ? cw.curbB : cw.curbA;
      const waitBase = dir > 0 ? cw.waitA : cw.waitB;
      const waitX = waitBase.x + cw.nx * latOff;
      const waitY = waitBase.y + cw.ny * latOff;
      const farX = farNode.x + cw.nx * latOff;
      const farY = farNode.y + cw.ny * latOff;

      if (ped.state !== PED_STATE_CROSSING) {
        const dWait = Math.hypot(waitX - ped.x, waitY - ped.y);
        const relCurbS = (ped.x - startCurb.x) * uDirX + (ped.y - startCurb.y) * uDirY;

        if (dWait > 0.65 && relCurbS < -0.58) {
          // Still approaching curb wait point on sidewalk
          const tx = waitX - ped.x;
          const ty = waitY - ped.y;
          const desVx = (tx / dWait) * ped.desiredSpeed;
          const desVy = (ty / dWait) * ped.desiredSpeed;
          const rep = this.computeSfmRepulsion(ped, uDirX, uDirY, 0.7);
          ped.vx += clamp((desVx - ped.vx) * 4.5 + rep.x, -4.0, 4.0) * dt;
          ped.vy += clamp((desVy - ped.vy) * 4.5 + rep.y, -4.0, 4.0) * dt;
          const sp = Math.hypot(ped.vx, ped.vy);
          if (sp > ped.desiredSpeed) {
            ped.vx = (ped.vx / sp) * ped.desiredSpeed;
            ped.vy = (ped.vy / sp) * ped.desiredSpeed;
          }
          ped.x += ped.vx * dt;
          ped.y += ped.vy * dt;

          // Keep strictly behind curb before permission
          const rs = (ped.x - startCurb.x) * uDirX + (ped.y - startCurb.y) * uDirY;
          const lat = clamp((ped.x - startNode.x) * cw.nx + (ped.y - startNode.y) * cw.ny, -latMax, latMax);
          const clampedRs = Math.min(rs, -0.55);
          ped.x = startCurb.x + uDirX * clampedRs + cw.nx * lat;
          ped.y = startCurb.y + uDirY * clampedRs + cw.ny * lat;
          ped.v = Math.hypot(ped.vx, ped.vy);
          if (ped.v > 0.12) ped.theta = Math.atan2(ped.vy, ped.vx);
          ped.state = PED_STATE_SIDEWALK;
          ped.activeCrosswalkId = -1;
          continue;
        }

        // At curb wait zone
        ped.state = PED_STATE_WAIT;
        ped.activeCrosswalkId = cw.id;
        ped.waitTimer += dt;
        ped.theta = Math.atan2(uDirY, uDirX);

        if (this.canStartCrossing(cw, simTime, trafficLights, vehicleSpatialGrid, allVehicles, stalledCars)) {
          ped.state = PED_STATE_CROSSING;
          ped.waitTimer = 0;
        } else {
          // Hold safely behind curb
          ped.vx *= Math.max(0, 1 - dt * 10);
          ped.vy *= Math.max(0, 1 - dt * 10);
          ped.v = Math.hypot(ped.vx, ped.vy);
          const rs = Math.min((ped.x - startCurb.x) * uDirX + (ped.y - startCurb.y) * uDirY, -0.55);
          const lat = clamp((ped.x - cw.cx) * cw.nx + (ped.y - cw.cy) * cw.ny, -latMax, latMax);
          ped.x = startCurb.x + uDirX * rs + cw.nx * lat;
          ped.y = startCurb.y + uDirY * rs + cw.ny * lat;
          continue;
        }
      }

      // Crossing state: commit briskly straight to the far curb, never turn back
      const sig = trafficLights ? trafficLights.getCrosswalkPedSignal(cw, simTime) : 'unsignalized';
      const urgent =
        (sig !== 'unsignalized' && sig !== 'walk') ||
        this.hasWaitingVehicleNearCrosswalk(cw, vehicleSpatialGrid, allVehicles);
      const targetSpd = urgent ? ped.briskSpeed : ped.desiredSpeed * 1.15;

      const prevLat = (ped.x - cw.cx) * cw.nx + (ped.y - cw.cy) * cw.ny;
      const bypassPt = this.getStoppedVehicleBypassTarget(ped, farX, farY, vehicleSpatialGrid, allVehicles);
      const aimX = bypassPt ? bypassPt.x : farX;
      const aimY = bypassPt ? bypassPt.y : farY;
      const tx = aimX - ped.x;
      const ty = aimY - ped.y;
      const dTgt = Math.hypot(tx, ty) || 1;
      const rep = this.computeSfmRepulsion(ped, uDirX, uDirY, 0.45);
      const desVx = (tx / dTgt) * targetSpd;
      const desVy = (ty / dTgt) * targetSpd;
      ped.vx += clamp((desVx - ped.vx) * 5.2 + rep.x, -6.0, 6.0) * dt;
      ped.vy += clamp((desVy - ped.vy) * 5.2 + rep.y, -6.0, 6.0) * dt;
      const sp = Math.hypot(ped.vx, ped.vy);
      if (sp > targetSpd) {
        ped.vx = (ped.vx / sp) * targetSpd;
        ped.vy = (ped.vy / sp) * targetSpd;
      }
      ped.x += ped.vx * dt;
      ped.y += ped.vy * dt;

      // Clamp strictly inside crosswalk stripes (non-snapping +3.4m relaxation around stopped cars)
      const maxBypassLat = latMax + 3.4;
      const effLatMax = bypassPt ? maxBypassLat : Math.max(latMax, Math.min(maxBypassLat, Math.abs(prevLat)));
      const lat = clamp((ped.x - cw.cx) * cw.nx + (ped.y - cw.cy) * cw.ny, -effLatMax, effLatMax);
      const sCw = (ped.x - cw.cx) * cw.ux + (ped.y - cw.cy) * cw.uy;
      ped.x = cw.cx + cw.ux * sCw + cw.nx * lat;
      ped.y = cw.cy + cw.uy * sCw + cw.ny * lat;
      this.enforceStoppedVehicleClearance(ped, vehicleSpatialGrid, allVehicles);
      ped.v = Math.hypot(ped.vx, ped.vy);
      if (ped.v > 0.12) ped.theta = Math.atan2(ped.vy, ped.vx);

      const pastFarCurb = (ped.x - farCurb.x) * uDirX + (ped.y - farCurb.y) * uDirY >= 0.4;
      if (pastFarCurb || Math.hypot(ped.x - farX, ped.y - farY) < 0.78) {
        ped.state = PED_STATE_SIDEWALK;
        ped.activeCrosswalkId = -1;
        ped._avoidVehId = null;
        ped.crossingsCompleted++;
        this.crossingsCompleted++;
        ped.routeCursor++;
      }
    }
  }

  packToBuffer(buf, maxCount = MAX_PEDESTRIANS) {
    const n = Math.min(this.pedestrians.length, maxCount);
    for (let i = 0; i < n; i++) {
      writePedestrianToBuf(buf, i, this.pedestrians[i]);
    }
    return n;
  }
}
