import {
  angleDiff, clamp, createRng, getObbCorners, getVehicleEnvelopeRadius, getVehicleObbParts,
  polygonEdges, randn, raySegmentIntersect, wrapAngle,
} from '../core/math.js';
import { getVehicleType, RULE_GEOMETRY, ROAD_CLASS } from '../core/presets.js';
import { getTrailerYawRate } from '../sim/vehicle.js';

function rayBoxDistance(ox, oy, dx, dy, box) {
  const px = ox - box.x;
  const py = oy - box.y;
  const x = px * box.cos + py * box.sin;
  const y = py * box.cos - px * box.sin;
  const vx = dx * box.cos + dy * box.sin;
  const vy = dy * box.cos - dx * box.sin;
  let near = 0;
  let far = Infinity;
  if (Math.abs(vx) < 1e-8) {
    if (Math.abs(x) > box.halfLength) return Infinity;
  } else {
    const t1 = (-box.halfLength - x) / vx;
    const t2 = (box.halfLength - x) / vx;
    near = Math.max(near, Math.min(t1, t2));
    far = Math.min(far, Math.max(t1, t2));
  }
  if (Math.abs(vy) < 1e-8) {
    if (Math.abs(y) > box.halfWidth) return Infinity;
  } else {
    const t1 = (-box.halfWidth - y) / vy;
    const t2 = (box.halfWidth - y) / vy;
    near = Math.max(near, Math.min(t1, t2));
    far = Math.min(far, Math.max(t1, t2));
  }
  return near <= far ? near : Infinity;
}

export class HumanPerception {
  constructor(costmap, seed = 42) {
    this.costmap = costmap;
    this.rng = createRng(seed);
    this.fovRad = (220 * Math.PI) / 180;
    this.rayCount = 56;
    this.maxRange = 46;
    this.pedMaxRange = 38;
    this.rearRange = 12;
    this.pedRearRange = 9;
    this.history = []; // ring buffer of { t, vehicles: Map<id, snapshot>, pedestrians: Map<id, snapshot> }
    this.noiseState = new Map(); // id -> { dx, dy, dv } OU noise state
    this.stationaryMemory = new Map(); // id -> { anchorX, anchorY, dur, lastSeenT }
    this.lastPolygon = [];
    this.lastPhantoms = [];
    this.lastPerceived = [];
    this.lastPerceivedPeds = [];
    this.lastVisibleIds = new Set();
    this.lastVisiblePedIds = new Set();
    this._culledSegs = [];
    this._occluders = [];
    this._occluderPool = [];
    this._obbParts = [{}, {}];
    this._trailerPose = {};
    this._nearbyBuf = [];
    this._nearbyPedBuf = [];
  }

  reset(seed = 42) {
    this.rng = createRng(seed);
    this.history = [];
    this.noiseState.clear();
    this.stationaryMemory.clear();
    this.lastPolygon = [];
    this.lastPhantoms = [];
    this.lastPerceived = [];
    this.lastPerceivedPeds = [];
    this.lastVisibleIds.clear();
    this.lastVisiblePedIds.clear();
  }

  getEyePosition(ego) {
    const forward = 0.65 + Math.max(0, ((ego.length ?? 4.4) - 4.4) * 0.5);
    return {
      x: ego.x + Math.cos(ego.theta) * forward,
      y: ego.y + Math.sin(ego.theta) * forward,
    };
  }

  buildOcclusionSegments(stalledCars) {
    // Copy static building segments + stalled car boxes (smaller visual occluders)
    const segs = [];
    const base = this.costmap.occlusionSegments;
    for (let i = 0; i < base.length; i++) {
      segs.push({ seg: base[i], kind: 'building' });
    }
    for (let i = 0; i < stalledCars.length; i++) {
      const parts = getVehicleObbParts(stalledCars[i], this._obbParts);
      for (let j = 0; j < parts.length; j++) {
        const edges = polygonEdges(getObbCorners(parts[j]));
        for (let k = 0; k < edges.length; k++) segs.push({ seg: edges[k], kind: 'car' });
      }
    }
    return segs;
  }

  collectVehicleOccluders(ego, eye, vehicles, stalledCars) {
    const boxes = this._occluders;
    const egoZ = ego.z ?? ego.level ?? 0;
    boxes.length = 0;
    for (let group = 0; group < 2; group++) {
      const list = group === 0 ? vehicles : stalledCars;
      for (let i = 0; i < list.length; i++) {
        const v = list[i];
        if (v.id === ego.id || Math.abs((v.z ?? v.level ?? 0) - egoZ) >= RULE_GEOMETRY.elevationSep) continue;
        if (!v.vehicleParams?.trailer && (v.length ?? 0) < 8) continue;
        const reach = this.maxRange + getVehicleEnvelopeRadius(v);
        if ((v.x - eye.x) ** 2 + (v.y - eye.y) ** 2 > reach * reach) continue;
        const parts = getVehicleObbParts(v, this._obbParts);
        for (let j = 0; j < parts.length; j++) {
          const p = parts[j];
          const box = this._occluderPool[boxes.length] ||= {};
          box.id = v.id;
          box.x = p.x;
          box.y = p.y;
          box.cos = Math.cos(p.theta);
          box.sin = Math.sin(p.theta);
          box.halfLength = p.length * 0.5;
          box.halfWidth = p.width * 0.5;
          box.radius = Math.hypot(box.halfLength, box.halfWidth);
          boxes.push(box);
        }
      }
    }
  }

  castVehicleRay(ox, oy, dx, dy, maxDist, targetId) {
    let best = maxDist;
    for (let i = 0; i < this._occluders.length; i++) {
      const box = this._occluders[i];
      if (box.id === targetId) continue;
      const px = box.x - ox;
      const py = box.y - oy;
      const proj = px * dx + py * dy;
      if (proj < -box.radius || proj > best + box.radius || Math.abs(px * dy - py * dx) > box.radius) continue;
      best = Math.min(best, rayBoxDistance(ox, oy, dx, dy, box));
    }
    return best;
  }

  castRay(ox, oy, dx, dy, maxDist, buildingSegs) {
    let bestT = maxDist;
    let hitKind = 'none';
    for (let i = 0; i < buildingSegs.length; i++) {
      const s = buildingSegs[i];
      const t = raySegmentIntersect(ox, oy, dx, dy, s[0], s[1], s[2], s[3]);
      if (t < bestT) {
        bestT = t;
        hitKind = 'building';
      }
    }
    return { dist: bestT, x: ox + dx * bestT, y: oy + dy * bestT, hitKind };
  }

  hasLineOfSight(ox, oy, tx, ty, buildingSegs, targetId = null) {
    const dx = tx - ox;
    const dy = ty - oy;
    const dist = Math.hypot(dx, dy);
    if (dist < 1e-4) return true;
    const ux = dx / dist;
    const uy = dy / dist;
    for (let i = 0; i < buildingSegs.length; i++) {
      const s = buildingSegs[i];
      const t = raySegmentIntersect(ox, oy, ux, uy, s[0], s[1], s[2], s[3]);
      if (t < dist - 0.65) return false;
    }
    return this.castVehicleRay(ox, oy, ux, uy, dist, targetId) >= dist - 0.65;
  }

  canSeeVehiclePoint(eye, x, y, heading, halfFov, rearRange, buildingSegs, id) {
    const dx = x - eye.x;
    const dy = y - eye.y;
    const d2 = dx * dx + dy * dy;
    if (d2 > this.maxRange * this.maxRange) return false;
    if (d2 > rearRange * rearRange && Math.abs(angleDiff(Math.atan2(dy, dx), heading)) > halfFov) return false;
    if (d2 < 5.5 * 5.5) return true;
    return this.hasLineOfSight(eye.x, eye.y, x, y, buildingSegs, id);
  }

  collectLocalBuildingSegments(ox, oy, range) {
    const segs = this._culledSegs;
    segs.length = 0;
    const bodies = this.costmap.buildingBodies;
    if (!bodies) {
      return this.costmap.occlusionSegments;
    }
    const minX = ox - range;
    const maxX = ox + range;
    const minY = oy - range;
    const maxY = oy + range;
    for (let i = 0; i < bodies.length; i++) {
      const b = bodies[i];
      if (b.maxX < minX || b.minX > maxX || b.maxY < minY || b.minY > maxY) continue;
      const edges = b.edges;
      for (let j = 0; j < edges.length; j++) {
        segs.push(edges[j]);
      }
    }
    return segs;
  }

  update(simTime, dt, ego, npcs, stalledCars, driverParams, trafficLights = null, spatialGrid = null, pedestrians = null, pedSpatialGrid = null) {
    const egoLevel = ego.level || 0;
    const egoZ = ego.z !== undefined ? ego.z : egoLevel;
    const elevSep = RULE_GEOMETRY.elevationSep;
    const eye = this.getEyePosition(ego);
    const buildingSegs =
      egoLevel >= 1 && egoZ >= 0.7 ? [] : this.collectLocalBuildingSegments(eye.x, eye.y, this.maxRange);
    const vehList = spatialGrid?.count
      ? spatialGrid.queryRadius(eye.x, eye.y, this.maxRange + Math.max(1, spatialGrid.maxVehicleEnvelope), this._nearbyBuf)
      : (npcs || []);
    this.collectVehicleOccluders(ego, eye, vehList, stalledCars);
    const halfFov = this.fovRad * 0.5;
    const rearRange = this.rearRange + Math.max(0, getVehicleEnvelopeRadius(ego) - 2.4);
    const rayData = [];
    const polygon = [];

    // 1. Cast 56 rays across 220° forward FOV (with AABB-culled building segments)
    for (let i = 0; i < this.rayCount; i++) {
      const frac = i / (this.rayCount - 1);
      const relAng = -halfFov + frac * this.fovRad;
      const absAng = wrapAngle(ego.theta + relAng);
      const dx = Math.cos(absAng);
      const dy = Math.sin(absAng);
      const hit = this.castRay(eye.x, eye.y, dx, dy, this.maxRange, buildingSegs);
      const vehicleDist = this.castVehicleRay(eye.x, eye.y, dx, dy, hit.dist, null);
      rayData.push({
        relAng,
        absAng,
        dx,
        dy,
        dist: hit.dist,
        x: hit.x,
        y: hit.y,
        hitKind: hit.hitKind,
      });
      polygon.push([eye.x + dx * vehicleDist, eye.y + dy * vehicleDist]);
    }
    this.lastPolygon = polygon;

    // 2. Determine currently visible vehicles (forward FOV + short rear mirror bubble)
    const nowVisible = new Map();
    const visibleIds = new Set();
    for (let group = 0; group < 2; group++) {
      const list = group === 0 ? vehList : stalledCars;
      for (let i = 0; i < list.length; i++) {
        const v = list[i];
        if (v.id === ego.id) continue;
        const vz = v.z ?? v.level ?? 0;
        if (Math.abs(vz - egoZ) >= elevSep) continue;
        let visible = this.canSeeVehiclePoint(eye, v.x, v.y, ego.theta, halfFov, rearRange, buildingSegs, v.id);
        let viewX = v.x;
        let viewY = v.y;
        if (!visible && v.hasTrailer) {
          const tail = getVehicleObbParts(v, this._obbParts)[1];
          if (tail) {
            viewX = tail.x;
            viewY = tail.y;
            visible = this.canSeeVehiclePoint(eye, viewX, viewY, ego.theta, halfFov, rearRange, buildingSegs, v.id);
          }
        }
        if (!visible) continue;
        const spec = v.vehicleParams || getVehicleType(v.vehicleType ?? v.vehicleTypeId);
        const yawRate = v.yawRate ?? (v.v / (v.wheelbase ?? spec.wheelbase)) * Math.tan(v.delta || 0);
        const trailerTheta = v.trailerTheta ?? v.theta;
        const hasTrailer = v.hasTrailer ?? Boolean(spec.trailer);
        visibleIds.add(v.id);
        nowVisible.set(v.id, {
          id: v.id,
          x: v.x,
          y: v.y,
          theta: v.theta,
          v: v.v,
          vx: v.v * Math.cos(v.theta),
          vy: v.v * Math.sin(v.theta),
          length: v.length ?? spec.length,
          width: v.width ?? spec.width,
          wheelbase: v.wheelbase ?? spec.wheelbase,
          circleOffset: v.circleOffset ?? spec.circleOffset,
          circleRadius: v.circleRadius ?? spec.circleRadius,
          vehicleType: spec.key,
          vehicleTypeId: spec.typeId,
          vehicleParams: spec,
          bodyCircleCount: v.bodyCircleCount ?? spec.bodyCircleCount,
          circleCount: v.circleCount ?? spec.circleCount,
          hasTrailer,
          trailerTheta,
          yawRate,
          trailerYawRate: v.trailerYawRate ?? (hasTrailer ? getTrailerYawRate(spec, v.theta, trailerTheta, v.v, yawRate) : 0),
          isPhantom: false,
          turnSignal: v.turnSignal || 0,
          level: v.level || 0,
          z: vz,
          dist: Math.hypot(viewX - eye.x, viewY - eye.y),
        });
      }
    }
    this.lastVisibleIds = visibleIds;

    // 2b. Determine currently visible pedestrians (same FOV + building occlusion, kept strictly out of stationaryMemory)
    const nowVisiblePeds = new Map();
    const visiblePedIds = new Set();
    const hasPeds = egoZ < elevSep && Boolean((pedestrians && pedestrians.length > 0) || pedSpatialGrid);
    if (hasPeds) {
      const pedList = pedSpatialGrid
        ? pedSpatialGrid.queryRadius(eye.x, eye.y, this.pedMaxRange + 0.5, this._nearbyPedBuf)
        : pedestrians;
      const pedRangeSq = this.pedMaxRange * this.pedMaxRange;
      for (let i = 0; i < pedList.length; i++) {
        const p = pedList[i];
        const dx = p.x - eye.x;
        const dy = p.y - eye.y;
        const distSq = dx * dx + dy * dy;
        if (distSq > pedRangeSq) continue;
        const dist = Math.sqrt(distSq);
        const angTo = Math.atan2(dy, dx);
        const rel = Math.abs(angleDiff(angTo, ego.theta));
        if (rel > halfFov && dist > this.pedRearRange) continue;
        if (dist < 4.5 || this.hasLineOfSight(eye.x, eye.y, p.x, p.y, buildingSegs)) {
          const pvx = p.vx !== undefined ? p.vx : 0;
          const pvy = p.vy !== undefined ? p.vy : 0;
          const pv = p.v !== undefined ? p.v : Math.hypot(pvx, pvy);
          const pTheta = pv > 0.08 ? Math.atan2(pvy, pvx) : (p.theta || 0);
          const pRad = p.radius !== undefined ? p.radius : RULE_GEOMETRY.pedRadius;
          visiblePedIds.add(p.id);
          nowVisiblePeds.set(p.id, {
            id: p.id,
            kind: 'pedestrian',
            isPedestrian: true,
            x: p.x,
            y: p.y,
            theta: pTheta,
            v: pv,
            vx: pvx,
            vy: pvy,
            length: pRad * 2,
            width: pRad * 2,
            circleOffset: 0,
            circleRadius: pRad,
            isPhantom: false,
            pedState: p.state !== undefined ? p.state : 0,
            crosswalkId: p.activeCrosswalkId !== undefined ? p.activeCrosswalkId : -1,
            dist,
          });
        }
      }
    }
    this.lastVisiblePedIds = visiblePedIds;

    // Push snapshot to reaction-delay ring buffer
    this.history.push({ t: simTime, vehicles: nowVisible, pedestrians: nowVisiblePeds });
    const keepFrom = simTime - 1.2;
    while (this.history.length > 2 && this.history[0].t < keepFrom) {
      this.history.shift();
    }

    // 3. Read delayed observation at t - reactionDelay (with close-range peripheral reflex override)
    const delay = clamp(driverParams.reactionDelay || 0, 0, 0.7);
    const targetTime = simTime - delay;
    let delayedEntry = this.history[0];
    for (let i = this.history.length - 1; i >= 0; i--) {
      if (this.history[i].t <= targetTime) {
        delayedEntry = this.history[i];
        break;
      }
    }
    const delayedSnap = delayedEntry.vehicles;
    const delayedPedSnap = delayedEntry.pedestrians || new Map();

    // OU noise update
    const noiseLevel = clamp(driverParams.noiseLevel || 0, 0, 0.8);
    const ouDecay = Math.exp(-Math.max(dt, 0.01) / 0.65);
    const ouSigma = Math.sqrt(1 - ouDecay * ouDecay);

    const perceived = [];
    const seenIds = new Set();

    const addWithNoise = (snap, applyNoise) => {
      if (seenIds.has(snap.id)) return;
      seenIds.add(snap.id);
      if (!applyNoise || noiseLevel <= 0.005 || snap.v < 0.08) {
        perceived.push({ ...snap });
        return;
      }
      let ns = this.noiseState.get(snap.id);
      if (!ns) {
        ns = { dx: 0, dy: 0, dv: 0 };
        this.noiseState.set(snap.id, ns);
      }
      ns.dx = ns.dx * ouDecay + randn(this.rng) * ouSigma;
      ns.dy = ns.dy * ouDecay + randn(this.rng) * ouSigma;
      ns.dv = ns.dv * ouDecay + randn(this.rng) * ouSigma;

      const distFactor = clamp(snap.dist / 22.0, 0.15, 1.5);
      const posErr = noiseLevel * 0.42 * distFactor;
      const velErr = noiseLevel * 0.55 * distFactor;
      const vNoisy = Math.max(0, snap.v + ns.dv * velErr);
      perceived.push({
        ...snap,
        x: snap.x + ns.dx * posErr,
        y: snap.y + ns.dy * posErr,
        v: vNoisy,
        vx: vNoisy * Math.cos(snap.theta),
        vy: vNoisy * Math.sin(snap.theta),
      });
    };

    // Close-range peripheral emergency awareness (< 9.5m) bypasses full reaction lag
    for (const [id, snap] of nowVisible) {
      if (snap.dist < 9.5 || delay < 0.03) {
        addWithNoise(snap, false);
      }
    }
    for (const [_id, snap] of delayedSnap) {
      addWithNoise(snap, true);
    }

    // 3a. Delayed + OU-noised pedestrian perception (separate from vehicle array & stationaryMemory)
    const perceivedPeds = [];
    const seenPedIds = new Set();
    const addPedWithNoise = (snap, applyNoise) => {
      if (seenPedIds.has(snap.id)) return;
      seenPedIds.add(snap.id);
      if (!applyNoise || noiseLevel <= 0.005 || snap.v < 0.08) {
        perceivedPeds.push({ ...snap });
        return;
      }
      let ns = this.noiseState.get(snap.id);
      if (!ns) {
        ns = { dx: 0, dy: 0, dv: 0 };
        this.noiseState.set(snap.id, ns);
      }
      ns.dx = ns.dx * ouDecay + randn(this.rng) * ouSigma;
      ns.dy = ns.dy * ouDecay + randn(this.rng) * ouSigma;
      ns.dv = ns.dv * ouDecay + randn(this.rng) * ouSigma;

      const distFactor = clamp(snap.dist / 22.0, 0.15, 1.4);
      const posErr = noiseLevel * 0.28 * distFactor;
      const velErr = noiseLevel * 0.35 * distFactor;
      const vNoisy = Math.max(0, snap.v + ns.dv * velErr);
      perceivedPeds.push({
        ...snap,
        x: snap.x + ns.dx * posErr,
        y: snap.y + ns.dy * posErr,
        v: vNoisy,
        vx: vNoisy * Math.cos(snap.theta),
        vy: vNoisy * Math.sin(snap.theta),
      });
    };
    if (hasPeds) {
      for (const [_id, snap] of nowVisiblePeds) {
        if (snap.dist < 10.0 || delay < 0.03) {
          addPedWithNoise(snap, false);
        }
      }
      for (const [_id, snap] of delayedPedSnap) {
        addPedWithNoise(snap, true);
      }
    }
    this.lastPerceivedPeds = perceivedPeds;

    // 3b. Update per-agent private stationary observation memory (no simulator isStalled oracle!)
    const statSpeed = RULE_GEOMETRY.stationarySpeedThresh;
    const statMove = RULE_GEOMETRY.stationaryMoveThresh;
    const stepDt = Math.max(dt, 0);
    for (let i = 0; i < perceived.length; i++) {
      const item = perceived[i];
      if (item.v < statSpeed) {
        let mem = this.stationaryMemory.get(item.id);
        if (!mem || Math.hypot(item.x - mem.anchorX, item.y - mem.anchorY) > statMove) {
          mem = { anchorX: item.x, anchorY: item.y, dur: 0, lastSeenT: simTime };
          this.stationaryMemory.set(item.id, mem);
        } else {
          mem.dur += stepDt;
          mem.lastSeenT = simTime;
        }
        item.observedStationarySec = mem.dur;
      } else {
        this.stationaryMemory.delete(item.id);
        item.observedStationarySec = 0;
      }
    }
    for (const [id, mem] of this.stationaryMemory) {
      if (!seenIds.has(id) && simTime - mem.lastSeenT > 1.0) {
        this.stationaryMemory.delete(id);
      }
    }

    // 4. Detect blind-corner building occlusions -> Phantom risk emitters
    const phantoms = [];
    const phantomWeight = driverParams.phantomWeight !== undefined ? driverParams.phantomWeight : 1.0;
    const egoRoadCls = this.costmap.sampleRoadClass ? this.costmap.sampleRoadClass(ego.x, ego.y, egoLevel) : 0;
    const skipPhantoms =
      egoLevel >= 1 || egoRoadCls === ROAD_CLASS.EXPRESSWAY || egoRoadCls === ROAD_CLASS.RAMP;
    if (phantomWeight > 0.05 && !skipPhantoms) {
      const candidates = [];
      const egoFx = Math.cos(ego.theta);
      const egoFy = Math.sin(ego.theta);
      const egoRx = -egoFy;
      const egoRy = egoFx;

      for (let i = 0; i < rayData.length - 1; i++) {
        const a = rayData[i];
        const b = rayData[i + 1];
        const aBuilding = a.hitKind === 'building' && a.dist < 26 && a.dist > 3.5;
        const bBuilding = b.hitKind === 'building' && b.dist < 26 && b.dist > 3.5;
        if (aBuilding === bBuilding) continue;
        const diff = Math.abs(b.dist - a.dist);
        if (diff < 7.5) continue;

        const nearRay = aBuilding ? a : b;
        const farRay = aBuilding ? b : a;
        // Ensure occlusion is ahead of Ego (not behind)
        const relX = nearRay.x - ego.x;
        const relY = nearRay.y - ego.y;
        const along = relX * egoFx + relY * egoFy;
        if (along < 4.5 || along > 26.5) continue;

        // Place phantom slightly behind the occluded building edge inside the hidden walkable road
        const deepDist = nearRay.dist + 3.2;
        const px = eye.x + farRay.dx * deepDist;
        const py = eye.y + farRay.dy * deepDist;

        // Check slightly further side-shifted into hidden street (toward building shadow side)
        const sideSign = nearRay.x * egoRx + nearRay.y * egoRy > eye.x * egoRx + eye.y * egoRy ? 1 : -1;
        const testPts = [
          [px + egoRx * sideSign * 2.2, py + egoRy * sideSign * 2.2],
          [px, py],
          [eye.x + farRay.dx * (nearRay.dist + 5.5), eye.y + farRay.dy * (nearRay.dist + 5.5)],
        ];
        let valid = null;
        for (let t = 0; t < testPts.length; t++) {
          const tx = testPts[t][0];
          const ty = testPts[t][1];
          if (this.costmap.isWalkableWorld(tx, ty, egoLevel)) {
            valid = [tx, ty];
            break;
          }
        }
        if (!valid) continue;

        // Skip blind-corner phantom risk when Ego has a green light at this intersection
        if (trafficLights && trafficLights.isPointAtGreenIntersection(valid[0], valid[1], ego, simTime)) {
          continue;
        }

        // Phantom velocity points from blind mouth back toward the road corridor in front of Ego
        const aimX = ego.x + egoFx * (along + 3.5);
        const aimY = ego.y + egoFy * (along + 3.5);
        const vdx = aimX - valid[0];
        const vdy = aimY - valid[1];
        const vlen = Math.hypot(vdx, vdy) || 1;
        const ux = vdx / vlen;
        const uy = vdy / vlen;
        // Require phantom travel direction to actually converge laterally across Ego's path
        if (Math.abs(ux * egoRx + uy * egoRy) <= 0.35) continue;

        const cornerLat = Math.abs(relX * egoRx + relY * egoRy);
        const latProx = clamp(1.35 - cornerLat / 10.5, 0.22, 1.0);
        const pTheta = Math.atan2(uy, ux);
        const pSpeed = 5.8;

        candidates.push({
          id: `phantom-${candidates.length}`,
          x: valid[0],
          y: valid[1],
          cornerX: nearRay.x,
          cornerY: nearRay.y,
          theta: pTheta,
          v: pSpeed,
          vx: ux * pSpeed,
          vy: uy * pSpeed,
          length: 3.4,
          width: 1.8,
          circleOffset: 0.8,
          circleRadius: 0.9,
          isStalled: false,
          isPhantom: true,
          weight: clamp(phantomWeight * (1.2 - along / 32) * latProx, 0.2, 2.0),
          dist: Math.hypot(valid[0] - ego.x, valid[1] - ego.y),
          sideSign,
        });
      }

      // Deduplicate by keeping at most 1 closest phantom per side (left/right)
      const bestLeft = candidates.filter((c) => c.sideSign < 0).sort((a, b) => a.dist - b.dist)[0];
      const bestRight = candidates.filter((c) => c.sideSign > 0).sort((a, b) => a.dist - b.dist)[0];
      if (bestLeft) phantoms.push(bestLeft);
      if (bestRight) phantoms.push(bestRight);
    }

    this.lastPhantoms = phantoms;
    this.lastPerceived = [...perceived, ...phantoms];

    return {
      eye,
      polygon,
      vehicles: perceived,
      pedestrians: perceivedPeds,
      phantoms,
      allObstacles: this.lastPerceived,
      visibleIds,
      visiblePedIds,
    };
  }
}
