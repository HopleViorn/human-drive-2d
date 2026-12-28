import { clamp, pointInPolygon, polygonEdges } from '../core/math.js';
import { ROAD_CLASS, ROAD_CLASS_META } from '../core/presets.js';

function smoothstep01(edge0, edge1, x) {
  const t = clamp((x - edge0) / (edge1 - edge0), 0, 1);
  return t * t * (3 - 2 * t);
}

export function getLaneCenterOffset(laneIndex, desiredSign, halfWidth, laneCount, isOneWay = false) {
  const count = Math.max(1, laneCount || 1);
  const idx = clamp(laneIndex, 0, count - 1);
  if (isOneWay) {
    return -halfWidth + ((idx + 0.5) / count) * (2 * halfWidth);
  }
  return desiredSign * ((idx + 0.5) / count) * halfWidth;
}

function allocArray(Ctor, len, useShared) {
  if (useShared && typeof SharedArrayBuffer !== 'undefined') {
    return new Ctor(new SharedArrayBuffer(len * Ctor.BYTES_PER_ELEMENT));
  }
  return new Ctor(len);
}

export class CostMap {
  constructor(scenario, options = {}) {
    if (options && options.hydrated) {
      const d = options.hydrated;
      this.worldWidth = d.worldWidth;
      this.worldHeight = d.worldHeight;
      this.cellSize = d.cellSize;
      this.gridW = d.gridW;
      this.gridH = d.gridH;
      this.numLevels = d.numLevels || 1;
      this.layerSize = d.layerSize || this.gridW * this.gridH;
      this.hasRoadHierarchy = Boolean(d.hasRoadHierarchy);
      this.useSharedBuffer = Boolean(d.useSharedBuffer);

      this.walkable = d.walkable;
      this.isBuilding = d.isBuilding;
      this.isOpenZone = d.isOpenZone;
      this.wallDist = d.wallDist;
      this.staticSoftCost = d.staticSoftCost;

      this.roadIsTwoWay = d.roadIsTwoWay;
      this.roadIsOneWay = d.roadIsOneWay || new Uint8Array(this.layerSize * this.numLevels);
      this.roadDirX = d.roadDirX;
      this.roadDirY = d.roadDirY;
      this.roadSignedOffset = d.roadSignedOffset;
      this.roadHalfWidth = d.roadHalfWidth;
      this.roadDividerPenalty = d.roadDividerPenalty;
      this.roadLanesPerDir = d.roadLanesPerDir;
      this.roadIsSolid = d.roadIsSolid;
      this.roadClass = d.roadClass || new Uint8Array(this.layerSize * this.numLevels);
      this.roadSpeedLimit = d.roadSpeedLimit || new Float32Array(this.layerSize * this.numLevels);
      this.roadFlowCost = d.roadFlowCost || new Float32Array(this.layerSize * this.numLevels).fill(1.0);
      this.elevation = d.elevation || new Float32Array(this.layerSize * this.numLevels);
      this.rampPortalDir = d.rampPortalDir || new Int8Array(this.layerSize * this.numLevels);
      this.rampProgress = d.rampProgress || new Float32Array(this.layerSize * this.numLevels).fill(-1);
      this.junctionCenterCost = d.junctionCenterCost;
      this.junctionFlowFactor = d.junctionFlowFactor;

      this.junctionCcwZones = d.junctionCcwZones || [];
      this.islands = d.islands || [];
      this.roundabouts = d.roundabouts || [];
      this.junctions = d.junctions || [];
      this.crosswalks = d.crosswalks || [];

      this.occlusionSegments = d.occlusionSegments || [];
      this.buildingBodies = d.buildingBodies || [];
      this.buildingPolygons = d.buildingPolygons || [];
      this.flowFieldCache = new Map();
      return;
    }

    this.worldWidth = scenario.worldWidth;
    this.worldHeight = scenario.worldHeight;
    this.cellSize = scenario.cellSize || 1.0;
    this.gridW = Math.round(this.worldWidth / this.cellSize);
    this.gridH = Math.round(this.worldHeight / this.cellSize);
    this.numLevels =
      scenario.numLevels ||
      ((scenario.elevatedRoadPolygons && scenario.elevatedRoadPolygons.length > 0) ||
      (scenario.ramps && scenario.ramps.length > 0)
        ? 2
        : 1);
    this.layerSize = this.gridW * this.gridH;
    this.hasRoadHierarchy = Boolean(scenario.enableRoadHierarchy);
    this.useSharedBuffer = Boolean(options && options.useSharedBuffer && typeof SharedArrayBuffer !== 'undefined');
    const n = this.layerSize * this.numLevels;
    const shared = this.useSharedBuffer;

    this.walkable = allocArray(Uint8Array, n, shared);
    this.isBuilding = allocArray(Uint8Array, n, shared);
    this.isOpenZone = allocArray(Uint8Array, n, shared);
    this.wallDist = allocArray(Float32Array, n, shared);
    this.staticSoftCost = allocArray(Float32Array, n, shared);

    // Heading-aware soft lane metadata (only set where a single road branch covers the cell)
    this.roadIsTwoWay = allocArray(Uint8Array, n, shared);
    this.roadIsOneWay = allocArray(Uint8Array, n, shared);
    this.roadDirX = allocArray(Float32Array, n, shared);
    this.roadDirY = allocArray(Float32Array, n, shared);
    this.roadSignedOffset = allocArray(Float32Array, n, shared);
    this.roadHalfWidth = allocArray(Float32Array, n, shared);
    this.roadDividerPenalty = allocArray(Float32Array, n, shared);
    this.roadLanesPerDir = allocArray(Uint8Array, n, shared);
    this.roadIsSolid = allocArray(Uint8Array, n, shared);
    this.roadClass = allocArray(Uint8Array, n, shared);
    this.roadSpeedLimit = allocArray(Float32Array, n, shared);
    this.roadFlowCost = allocArray(Float32Array, n, shared);
    this.roadFlowCost.fill(1.0);
    this.elevation = allocArray(Float32Array, n, shared);
    this.rampPortalDir = allocArray(Int8Array, n, shared);
    this.rampProgress = allocArray(Float32Array, n, shared);
    this.rampProgress.fill(-1);
    this.junctionCenterCost = allocArray(Float32Array, n, shared);
    this.junctionFlowFactor = allocArray(Float32Array, n, shared);
    this.junctionFlowFactor.fill(1.0);
    this.junctionCcwZones = [];
    this.islands = scenario.islands || [];
    this.roundabouts = scenario.roundabouts || [];
    this.junctions = scenario.junctions || [];
    this.crosswalks = scenario.crosswalks || [];

    this.occlusionSegments = [];
    this.buildingBodies = [];
    this.buildingPolygons = scenario.buildings || [];
    this.flowFieldCache = new Map();
    this.build(scenario);
  }

  serialize() {
    return {
      worldWidth: this.worldWidth,
      worldHeight: this.worldHeight,
      cellSize: this.cellSize,
      gridW: this.gridW,
      gridH: this.gridH,
      numLevels: this.numLevels,
      layerSize: this.layerSize,
      hasRoadHierarchy: this.hasRoadHierarchy,
      useSharedBuffer: this.useSharedBuffer,
      walkable: this.walkable,
      isBuilding: this.isBuilding,
      isOpenZone: this.isOpenZone,
      wallDist: this.wallDist,
      staticSoftCost: this.staticSoftCost,
      roadIsTwoWay: this.roadIsTwoWay,
      roadIsOneWay: this.roadIsOneWay,
      roadDirX: this.roadDirX,
      roadDirY: this.roadDirY,
      roadSignedOffset: this.roadSignedOffset,
      roadHalfWidth: this.roadHalfWidth,
      roadDividerPenalty: this.roadDividerPenalty,
      roadLanesPerDir: this.roadLanesPerDir,
      roadIsSolid: this.roadIsSolid,
      roadClass: this.roadClass,
      roadSpeedLimit: this.roadSpeedLimit,
      roadFlowCost: this.roadFlowCost,
      elevation: this.elevation,
      rampPortalDir: this.rampPortalDir,
      rampProgress: this.rampProgress,
      junctionCenterCost: this.junctionCenterCost,
      junctionFlowFactor: this.junctionFlowFactor,
      junctionCcwZones: this.junctionCcwZones,
      islands: this.islands,
      roundabouts: this.roundabouts,
      junctions: this.junctions,
      crosswalks: this.crosswalks,
      occlusionSegments: this.occlusionSegments,
      buildingBodies: this.buildingBodies,
      buildingPolygons: this.buildingPolygons,
    };
  }

  static fromSerialized(data) {
    return new CostMap(null, { hydrated: data });
  }

  idx(gx, gy, level = 0) {
    const lv = level > 0 && this.numLevels > 1 ? 1 : 0;
    return lv * this.layerSize + gy * this.gridW + gx;
  }

  inBounds(gx, gy) {
    return gx >= 0 && gx < this.gridW && gy >= 0 && gy < this.gridH;
  }

  build(scenario) {
    const { roadPolygons, buildings, openZones, lanes } = scenario;
    const elevatedRoadPolygons = scenario.elevatedRoadPolygons || [];
    const elevatedOpenZones = scenario.elevatedOpenZones || [];
    const ramps = scenario.ramps || [];
    const cs = this.cellSize;

    for (let i = 0; i < buildings.length; i++) {
      const poly = buildings[i];
      const edges = polygonEdges(poly);
      let minX = Infinity;
      let maxX = -Infinity;
      let minY = Infinity;
      let maxY = -Infinity;
      for (let k = 0; k < poly.length; k++) {
        const px = poly[k][0];
        const py = poly[k][1];
        if (px < minX) minX = px;
        if (px > maxX) maxX = px;
        if (py < minY) minY = py;
        if (py > maxY) maxY = py;
      }
      this.buildingBodies.push({ minX, maxX, minY, maxY, edges });
      for (let j = 0; j < edges.length; j++) {
        this.occlusionSegments.push(edges[j]);
      }
    }

    const makePolyBounds = (polys) => {
      if (!polys || polys.length === 0) return [];
      return polys.map((poly) => {
        let minX = Infinity;
        let maxX = -Infinity;
        let minY = Infinity;
        let maxY = -Infinity;
        for (let k = 0; k < poly.length; k++) {
          const px = poly[k][0];
          const py = poly[k][1];
          if (px < minX) minX = px;
          if (px > maxX) maxX = px;
          if (py < minY) minY = py;
          if (py > maxY) maxY = py;
        }
        return { poly, minX, maxX, minY, maxY };
      });
    };

    const gRoadPolys = [...(roadPolygons || [])];
    const eRoadPolys = [...elevatedRoadPolygons];
    const rampTransitions = scenario.rampTransitions || [];
    for (let t = 0; t < rampTransitions.length; t++) {
      const tr = rampTransitions[t];
      if (!tr) continue;
      const target = (tr.level || 0) === 1 ? eRoadPolys : gRoadPolys;
      if (tr.auxiliaryPolygon) target.push(tr.auxiliaryPolygon);
      if (tr.goreDeckPolygon) target.push(tr.goreDeckPolygon);
    }
    for (let r = 0; r < ramps.length; r++) {
      if (ramps[r].groundPolygon) gRoadPolys.push(ramps[r].groundPolygon);
      if (ramps[r].elevatedPolygon) eRoadPolys.push(ramps[r].elevatedPolygon);
    }

    const roadBounds = makePolyBounds(gRoadPolys);
    const openBounds = makePolyBounds(openZones);
    const elevRoadBounds = makePolyBounds(eRoadPolys);
    const elevOpenBounds = makePolyBounds(elevatedOpenZones);
    const islands = this.islands;

    // 1. Rasterize Layer 0 (ground) walkable, building & physical island cells
    for (let gy = 0; gy < this.gridH; gy++) {
      const wy = (gy + 0.5) * cs;
      for (let gx = 0; gx < this.gridW; gx++) {
        const wx = (gx + 0.5) * cs;
        const i = this.idx(gx, gy, 0);
        this.elevation[i] = 0.0;

        let insideBuilding = false;
        for (let b = 0; b < this.buildingBodies.length; b++) {
          const bb = this.buildingBodies[b];
          if (wx < bb.minX || wx > bb.maxX || wy < bb.minY || wy > bb.maxY) continue;
          if (pointInPolygon(wx, wy, buildings[b])) {
            insideBuilding = true;
            break;
          }
        }
        if (insideBuilding) {
          this.isBuilding[i] = 1;
          this.walkable[i] = 0;
          continue;
        }

        // Physical curbed islands (non-walkable, do NOT occlude sightlines)
        let insideIsland = false;
        for (let k = 0; k < islands.length; k++) {
          const isl = islands[k];
          if ((isl.level || 0) !== 0) continue;
          const dx = wx - isl.x;
          const dy = wy - isl.y;
          if (dx * dx + dy * dy <= isl.radius * isl.radius) {
            insideIsland = true;
            break;
          }
          if (isl.polygon && pointInPolygon(wx, wy, isl.polygon)) {
            insideIsland = true;
            break;
          }
        }
        if (insideIsland) {
          this.walkable[i] = 0;
          continue;
        }

        // Keep outer 1-cell border unwalkable for clean safety
        if (gx === 0 || gy === 0 || gx === this.gridW - 1 || gy === this.gridH - 1) {
          this.walkable[i] = 0;
          continue;
        }

        let onRoad = false;
        for (let r = 0; r < roadBounds.length; r++) {
          const rb = roadBounds[r];
          if (wx < rb.minX || wx > rb.maxX || wy < rb.minY || wy > rb.maxY) continue;
          if (pointInPolygon(wx, wy, rb.poly)) {
            onRoad = true;
            break;
          }
        }
        this.walkable[i] = onRoad ? 1 : 0;

        if (onRoad && openBounds.length > 0) {
          for (let z = 0; z < openBounds.length; z++) {
            const ob = openBounds[z];
            if (wx < ob.minX || wx > ob.maxX || wy < ob.minY || wy > ob.maxY) continue;
            if (pointInPolygon(wx, wy, ob.poly)) {
              this.isOpenZone[i] = 1;
              break;
            }
          }
        }
      }
    }

    // 1b. Rasterize Layer 1 (elevated overpass & upper ramp buffers — ignores ground buildings)
    if (this.numLevels > 1) {
      for (let gy = 0; gy < this.gridH; gy++) {
        const wy = (gy + 0.5) * cs;
        for (let gx = 0; gx < this.gridW; gx++) {
          const wx = (gx + 0.5) * cs;
          const i = this.idx(gx, gy, 1);
          this.elevation[i] = 1.0;

          if (gx === 0 || gy === 0 || gx === this.gridW - 1 || gy === this.gridH - 1) {
            this.walkable[i] = 0;
            continue;
          }

          let onRoad = false;
          for (let r = 0; r < elevRoadBounds.length; r++) {
            const rb = elevRoadBounds[r];
            if (wx < rb.minX || wx > rb.maxX || wy < rb.minY || wy > rb.maxY) continue;
            if (pointInPolygon(wx, wy, rb.poly)) {
              onRoad = true;
              break;
            }
          }
          this.walkable[i] = onRoad ? 1 : 0;

          if (onRoad && elevOpenBounds.length > 0) {
            for (let z = 0; z < elevOpenBounds.length; z++) {
              const ob = elevOpenBounds[z];
              if (wx < ob.minX || wx > ob.maxX || wy < ob.minY || wy > ob.maxY) continue;
              if (pointInPolygon(wx, wy, ob.poly)) {
                this.isOpenZone[i] = 1;
                break;
              }
            }
          }
        }
      }
    }

    // 2. Euclidean distance transform to nearest non-walkable cell (per level)
    this.computeWallDistance();

    // 3. Base static soft cost (curb buffer)
    const totalN = this.layerSize * this.numLevels;
    for (let i = 0; i < totalN; i++) {
      if (!this.walkable[i]) {
        this.staticSoftCost[i] = 200;
        continue;
      }
      const d = this.wallDist[i];
      if (d < 1.85) {
        const p = 1.85 - d;
        this.staticSoftCost[i] = 16 * p * p;
      } else {
        this.staticSoftCost[i] = 0;
      }
    }

    // 3b. Painted ramp gore zones (gentle soft-cost deterrence so vehicles follow merge/diverge lines)
    const goreZones = scenario.goreZones || [];
    if (goreZones.length > 0) {
      for (let g = 0; g < goreZones.length; g++) {
        const gz = goreZones[g];
        if (!gz || !gz.polygon || gz.polygon.length < 3) continue;
        const lv = gz.level > 0 && this.numLevels > 1 ? 1 : 0;
        const pen = gz.cost !== undefined ? gz.cost : 10.0;
        if (pen <= 0) continue;
        let minX = Infinity, maxX = -Infinity, minY = Infinity, maxY = -Infinity;
        for (let k = 0; k < gz.polygon.length; k++) {
          const px = gz.polygon[k][0];
          const py = gz.polygon[k][1];
          if (px < minX) minX = px;
          if (px > maxX) maxX = px;
          if (py < minY) minY = py;
          if (py > maxY) maxY = py;
        }
        const gx0 = Math.max(0, Math.floor(minX / cs));
        const gx1 = Math.min(this.gridW - 1, Math.ceil(maxX / cs));
        const gy0 = Math.max(0, Math.floor(minY / cs));
        const gy1 = Math.min(this.gridH - 1, Math.ceil(maxY / cs));
        for (let gy = gy0; gy <= gy1; gy++) {
          const wy = (gy + 0.5) * cs;
          for (let gx = gx0; gx <= gx1; gx++) {
            const wx = (gx + 0.5) * cs;
            const i = this.idx(gx, gy, lv);
            if (!this.walkable[i]) continue;
            if (pointInPolygon(wx, wy, gz.polygon)) {
              this.staticSoftCost[i] = Math.max(this.staticSoftCost[i], pen);
            }
          }
        }
      }
    }

    // 4. Lane soft-cost & road-hierarchy metadata (per level, higher lanePriority wins merge gore zones)
    for (let lv = 0; lv < this.numLevels; lv++) {
      const levelLanes = [];
      if (lanes && lanes.length > 0) {
        for (let l = 0; l < lanes.length; l++) {
          if ((lanes[l].level || 0) === lv) levelLanes.push(lanes[l]);
        }
      }
      for (let r = 0; r < ramps.length; r++) {
        const rl = ramps[r].lanes;
        if (!rl) continue;
        for (let l = 0; l < rl.length; l++) {
          if ((rl[l].level || 0) === lv) levelLanes.push(rl[l]);
        }
      }
      if (levelLanes.length === 0) continue;

      const laneBounds = levelLanes.map((lane) => {
        const pad = lane.width * 0.5 + 0.5;
        return {
          minX: Math.min(lane.x1, lane.x2) - pad,
          maxX: Math.max(lane.x1, lane.x2) + pad,
          minY: Math.min(lane.y1, lane.y2) - pad,
          maxY: Math.max(lane.y1, lane.y2) + pad,
          prio:
            lane.lanePriority !== undefined
              ? lane.lanePriority
              : ROAD_CLASS_META[lane.roadClass]?.lanePriority ?? 2,
        };
      });

      for (let gy = 0; gy < this.gridH; gy++) {
        const wy = (gy + 0.5) * cs;
        for (let gx = 0; gx < this.gridW; gx++) {
          const i = this.idx(gx, gy, lv);
          if (!this.walkable[i] || this.isOpenZone[i]) continue;
          const wx = (gx + 0.5) * cs;

          let bestPrio = -Infinity;
          let bestDist = Infinity;
          let hitCount = 0;
          let bestLane = null;
          let bestSignedOff = 0;
          const hitLanes = [];

          for (let l = 0; l < levelLanes.length; l++) {
            const lb = laneBounds[l];
            if (wx < lb.minX || wx > lb.maxX || wy < lb.minY || wy > lb.maxY) continue;
            const lane = levelLanes[l];
            const sx = lane.x2 - lane.x1;
            const sy = lane.y2 - lane.y1;
            const segLenSq = sx * sx + sy * sy;
            if (segLenSq < 1e-6) continue;
            const t = ((wx - lane.x1) * sx + (wy - lane.y1) * sy) / segLenSq;
            if (t < -0.02 || t > 1.02) continue;
            const ct = clamp(t, 0, 1);
            const px = lane.x1 + ct * sx;
            const py = lane.y1 + ct * sy;
            const rx = -lane.dirY;
            const ry = lane.dirX;
            const signedOff = (wx - px) * rx + (wy - py) * ry;
            const absOff = Math.abs(signedOff);
            const hw = lane.width * 0.5;
            if (absOff <= hw + 0.3) {
              hitCount++;
              hitLanes.push(lane);
              if (lb.prio > bestPrio || (lb.prio === bestPrio && absOff < bestDist)) {
                bestPrio = lb.prio;
                bestDist = absOff;
                bestLane = lane;
                bestSignedOff = signedOff;
              }
            }
          }

          let hasConflict = false;
          if (bestLane && hitCount > 1) {
            for (let k = 0; k < hitLanes.length; k++) {
              const hl = hitLanes[k];
              if (Math.abs(hl.dirX * bestLane.dirX + hl.dirY * bestLane.dirY) < 0.75) {
                hasConflict = true;
                break;
              }
            }
          }

          if (bestLane && !hasConflict) {
            const lpd = bestLane.lanesPerDir || 1;
            const isOneWay = Boolean(bestLane.isOneWay);
            const isSolid = !isOneWay && (bestLane.isDividerSolid || lpd >= 2);
            const cls = bestLane.roadClass || 0;
            this.roadDirX[i] = bestLane.dirX;
            this.roadDirY[i] = bestLane.dirY;
            this.roadSignedOffset[i] = bestSignedOff;
            this.roadHalfWidth[i] = bestLane.width * 0.5;
            this.roadLanesPerDir[i] = lpd;
            this.roadClass[i] = cls;
            if (isOneWay) {
              this.roadIsOneWay[i] = 1;
              this.roadIsTwoWay[i] = 0;
              this.roadIsSolid[i] = 0;
              this.roadDividerPenalty[i] = 0;
            } else {
              this.roadIsOneWay[i] = 0;
              this.roadIsTwoWay[i] = bestLane.isTwoWay !== false ? 1 : 0;
              this.roadIsSolid[i] = isSolid ? 1 : 0;
              if (Math.abs(bestSignedOff) < 0.72) {
                this.roadDividerPenalty[i] = isSolid ? 28.0 : 5.5;
              }
            }
            if (this.hasRoadHierarchy) {
              const meta = ROAD_CLASS_META[cls];
              if (meta) {
                this.roadSpeedLimit[i] = bestLane.speedLimit || meta.speedLimit;
                this.roadFlowCost[i] = bestLane.flowCostFactor || meta.flowCostFactor;
              } else if (bestLane.speedLimit > 0) {
                this.roadSpeedLimit[i] = bestLane.speedLimit;
              }
            }
          }
        }
      }
    }

    // 4b. Ramp elevation profile & vertical transition portal seam bands
    if (this.numLevels > 1 && ramps.length > 0) {
      for (let r = 0; r < ramps.length; r++) {
        const ramp = ramps[r];
        const segs = ramp.elevationSegments || [];
        const pDir = ramp.portalDir || 2;
        const hw = (ramp.width || 6.4) * 0.5 + 0.5;
        for (let s = 0; s < segs.length; s++) {
          const seg = segs[s];
          const sx = seg.x2 - seg.x1;
          const sy = seg.y2 - seg.y1;
          const segLenSq = sx * sx + sy * sy;
          if (segLenSq < 1e-6) continue;
          const minX = Math.max(0, Math.floor((Math.min(seg.x1, seg.x2) - hw) / cs));
          const maxX = Math.min(this.gridW - 1, Math.ceil((Math.max(seg.x1, seg.x2) + hw) / cs));
          const minY = Math.max(0, Math.floor((Math.min(seg.y1, seg.y2) - hw) / cs));
          const maxY = Math.min(this.gridH - 1, Math.ceil((Math.max(seg.y1, seg.y2) + hw) / cs));
          for (let gy = minY; gy <= maxY; gy++) {
            const wy = (gy + 0.5) * cs;
            for (let gx = minX; gx <= maxX; gx++) {
              const wx = (gx + 0.5) * cs;
              const t = ((wx - seg.x1) * sx + (wy - seg.y1) * sy) / segLenSq;
              if (t < -0.05 || t > 1.05) continue;
              const ct = clamp(t, 0, 1);
              const px = seg.x1 + ct * sx;
              const py = seg.y1 + ct * sy;
              if (Math.hypot(wx - px, wy - py) > hw) continue;
              const uElev = seg.uElev1 + (seg.uElev2 - seg.uElev1) * ct;
              const zVal = smoothstep01(0.08, 0.92, uElev);
              const inSeam = uElev >= 0.42 && uElev <= 0.58;

              if (uElev <= 0.70) {
                const i0 = this.idx(gx, gy, 0);
                if (this.walkable[i0]) {
                  const cls0 = this.roadClass[i0];
                  const isMainline = cls0 === ROAD_CLASS.EXPRESSWAY || cls0 === ROAD_CLASS.ARTERIAL || cls0 === ROAD_CLASS.COLLECTOR;
                  if (!isMainline || uElev >= 0.08) {
                    this.elevation[i0] = zVal;
                    if (uElev >= 0.08) this.rampProgress[i0] = uElev;
                    if (inSeam) this.rampPortalDir[i0] = pDir;
                  }
                }
              }
              if (uElev >= 0.30) {
                const i1 = this.idx(gx, gy, 1);
                if (this.walkable[i1]) {
                  const cls1 = this.roadClass[i1];
                  const isMainline = cls1 === ROAD_CLASS.EXPRESSWAY || cls1 === ROAD_CLASS.ARTERIAL || cls1 === ROAD_CLASS.COLLECTOR;
                  if (!isMainline || uElev <= 0.92) {
                    this.elevation[i1] = zVal;
                    if (uElev <= 0.92) this.rampProgress[i1] = uElev;
                    if (inSeam) this.rampPortalDir[i1] = pDir;
                  }
                }
              }
            }
          }
        }
      }
    }

    // 5. Gentle keep-right mounds at exact centers of 4-way intersections + plaza roundabout (guides wide left turns)
    if (scenario.junctionCenters && scenario.junctionCenters.length > 0) {
      for (let c = 0; c < scenario.junctionCenters.length; c++) {
        const jc = scenario.junctionCenters[c];
        const jcLv = jc.level || 0;
        const rad = jc.radius || 2.1;
        const peak = jc.cost || 6.0;
        const fMul = jc.flowMul || 1.35;
        if (jc.ccwRadius > 0) {
          this.junctionCcwZones.push({
            x: jc.x,
            y: jc.y,
            level: jcLv,
            ccwRadius: jc.ccwRadius,
            ccwRadiusSq: jc.ccwRadius * jc.ccwRadius,
            ccwGain: jc.ccwGain || 3.2,
          });
        }
        const span = rad + 0.5;
        const minX = Math.max(0, Math.floor((jc.x - span) / cs));
        const maxX = Math.min(this.gridW - 1, Math.ceil((jc.x + span) / cs));
        const minY = Math.max(0, Math.floor((jc.y - span) / cs));
        const maxY = Math.min(this.gridH - 1, Math.ceil((jc.y + span) / cs));
        for (let gy = minY; gy <= maxY; gy++) {
          const wy = (gy + 0.5) * cs;
          for (let gx = minX; gx <= maxX; gx++) {
            const wx = (gx + 0.5) * cs;
            const d = Math.hypot(wx - jc.x, wy - jc.y);
            if (d < rad) {
              const p = 1 - d / rad;
              const i = this.idx(gx, gy, jcLv);
              const val = peak * p * p;
              if (val > this.junctionCenterCost[i]) this.junctionCenterCost[i] = val;
              const fv = 1.0 + (fMul - 1.0) * p * p;
              if (fv > this.junctionFlowFactor[i]) this.junctionFlowFactor[i] = fv;
            }
          }
        }
      }
    }
  }

  computeWallDistance() {
    const w = this.gridW;
    const h = this.gridH;
    const ls = this.layerSize;
    const INF = 1e6;
    const dist = this.wallDist;
    const ortho = this.cellSize;
    const diag = this.cellSize * Math.SQRT2;

    for (let lv = 0; lv < this.numLevels; lv++) {
      const base = lv * ls;
      for (let i = base; i < base + ls; i++) {
        dist[i] = this.walkable[i] ? INF : 0;
      }

      // Forward pass
      for (let y = 0; y < h; y++) {
        for (let x = 0; x < w; x++) {
          const i = base + y * w + x;
          let d = dist[i];
          if (d === 0) continue;
          if (x > 0 && dist[i - 1] + ortho < d) d = dist[i - 1] + ortho;
          if (y > 0) {
            const up = i - w;
            if (dist[up] + ortho < d) d = dist[up] + ortho;
            if (x > 0 && dist[up - 1] + diag < d) d = dist[up - 1] + diag;
            if (x < w - 1 && dist[up + 1] + diag < d) d = dist[up + 1] + diag;
          }
          dist[i] = d;
        }
      }

      // Backward pass
      for (let y = h - 1; y >= 0; y--) {
        for (let x = w - 1; x >= 0; x--) {
          const i = base + y * w + x;
          let d = dist[i];
          if (d === 0) continue;
          if (x < w - 1 && dist[i + 1] + ortho < d) d = dist[i + 1] + ortho;
          if (y < h - 1) {
            const dn = i + w;
            if (dist[dn] + ortho < d) d = dist[dn] + ortho;
            if (x < w - 1 && dist[dn + 1] + diag < d) d = dist[dn + 1] + diag;
            if (x > 0 && dist[dn - 1] + diag < d) d = dist[dn - 1] + diag;
          }
          dist[i] = d;
        }
      }
    }
  }

  isWalkableWorld(x, y, level = 0) {
    const gx = Math.floor(x / this.cellSize);
    const gy = Math.floor(y / this.cellSize);
    if (!this.inBounds(gx, gy)) return false;
    return this.walkable[this.idx(gx, gy, level)] === 1;
  }

  sampleWallDist(x, y, level = 0) {
    const fx = x / this.cellSize - 0.5;
    const fy = y / this.cellSize - 0.5;
    const x0 = Math.floor(fx);
    const y0 = Math.floor(fy);
    if (x0 < 0 || y0 < 0 || x0 >= this.gridW - 1 || y0 >= this.gridH - 1) {
      return 0;
    }
    const tx = fx - x0;
    const ty = fy - y0;
    const base = (level > 0 && this.numLevels > 1 ? 1 : 0) * this.layerSize;
    const i00 = base + y0 * this.gridW + x0;
    const i10 = i00 + 1;
    const i01 = i00 + this.gridW;
    const i11 = i01 + 1;
    const top = this.wallDist[i00] + (this.wallDist[i10] - this.wallDist[i00]) * tx;
    const bot = this.wallDist[i01] + (this.wallDist[i11] - this.wallDist[i01]) * tx;
    return top + (bot - top) * ty;
  }

  sampleElevation(x, y, level = 0) {
    if (this.numLevels <= 1) return 0;
    const lv = level > 0 ? 1 : 0;
    const fx = clamp(x / this.cellSize - 0.5, 0, this.gridW - 1.001);
    const fy = clamp(y / this.cellSize - 0.5, 0, this.gridH - 1.001);
    const x0 = Math.floor(fx);
    const y0 = Math.floor(fy);
    const tx = fx - x0;
    const ty = fy - y0;
    const base = lv * this.layerSize;
    const i00 = base + y0 * this.gridW + x0;
    const i10 = i00 + 1;
    const i01 = i00 + this.gridW;
    const i11 = i01 + 1;
    let sum = 0;
    let wSum = 0;
    const add = (idx, w) => {
      if (this.walkable[idx]) {
        sum += this.elevation[idx] * w;
        wSum += w;
      }
    };
    add(i00, (1 - tx) * (1 - ty));
    add(i10, tx * (1 - ty));
    add(i01, (1 - tx) * ty);
    add(i11, tx * ty);
    return wSum > 1e-4 ? sum / wSum : lv;
  }

  resolveLevel(x, y, curLevel = 0) {
    if (this.numLevels <= 1) return 0;
    const lv = curLevel > 0 ? 1 : 0;
    const gx = clamp(Math.floor(x / this.cellSize), 0, this.gridW - 1);
    const gy = clamp(Math.floor(y / this.cellSize), 0, this.gridH - 1);
    const u = this.rampProgress[this.idx(gx, gy, lv)];
    if (u < 0) return lv;
    if (lv === 0 && u >= 0.52 && this.walkable[this.idx(gx, gy, 1)]) return 1;
    if (lv === 1 && u <= 0.48 && this.walkable[this.idx(gx, gy, 0)]) return 0;
    return lv;
  }

  sampleRoadClass(x, y, level = 0) {
    const gx = clamp(Math.floor(x / this.cellSize), 0, this.gridW - 1);
    const gy = clamp(Math.floor(y / this.cellSize), 0, this.gridH - 1);
    return this.roadClass[this.idx(gx, gy, level)];
  }

  getEffectiveSpeedLimit(x, y, level = 0) {
    const gx = clamp(Math.floor(x / this.cellSize), 0, this.gridW - 1);
    const gy = clamp(Math.floor(y / this.cellSize), 0, this.gridH - 1);
    const i = this.idx(gx, gy, level);
    const lim = this.roadSpeedLimit[i];
    if (lim > 0) return lim;
    if (!this.hasRoadHierarchy) return 0;
    if (this.isOpenZone[i] === 1 && this.junctions.length > 0) {
      let bestD2 = Infinity;
      let bestLim = 7.6;
      for (let jIdx = 0; jIdx < this.junctions.length; jIdx++) {
        const j = this.junctions[jIdx];
        if ((j.level || 0) !== (level > 0 && this.numLevels > 1 ? 1 : 0)) continue;
        const d2 = (x - j.x) * (x - j.x) + (y - j.y) * (y - j.y);
        if (d2 < bestD2 && d2 <= ((j.boxRadius || 12) + 4) ** 2) {
          bestD2 = d2;
          let maxL = 6.0;
          if (j.legs) {
            for (let li = 0; li < j.legs.length; li++) {
              const meta = ROAD_CLASS_META[j.legs[li].roadClass];
              if (meta && meta.speedLimit > maxL) maxL = meta.speedLimit;
            }
          }
          bestLim = Math.min(maxL, 8.2);
        }
      }
      return bestLim;
    }
    return level > 0 ? 12.0 : 8.2;
  }

  sampleSoftCost(x, y, heading = 0, cosHeading = undefined, sinHeading = undefined, level = 0) {
    const lv = level > 0 && this.numLevels > 1 ? 1 : 0;
    const gx = clamp(Math.floor(x / this.cellSize), 0, this.gridW - 1);
    const gy = clamp(Math.floor(y / this.cellSize), 0, this.gridH - 1);
    const i = this.idx(gx, gy, lv);
    if (!this.walkable[i]) return 200;

    let cosH = cosHeading;
    let sinH = sinHeading;
    let cost = this.staticSoftCost[i] + this.junctionCenterCost[i];
    if (this.roundabouts.length > 0 && this.isOpenZone[i] === 1) {
      for (let k = 0; k < this.roundabouts.length; k++) {
        const rb = this.roundabouts[k];
        if ((rb.level || 0) !== lv) continue;
        const rx = x - rb.x;
        const ry = y - rb.y;
        const d2 = rx * rx + ry * ry;
        const maxR = rb.outerRadius + 0.5;
        if (d2 >= rb.islandRadius * rb.islandRadius && d2 <= maxR * maxR) {
          const d = Math.sqrt(d2);
          const tx = ry / d;
          const ty = -rx / d;
          if (cosH === undefined) {
            cosH = Math.cos(heading);
            sinH = Math.sin(heading);
          }
          const tangDot = cosH * tx + sinH * ty;
          if (tangDot < -0.15) {
            cost += 55.0 * -tangDot;
          }
          cost += (1.0 - clamp(tangDot, 0, 1)) * 10.0;
          const r1 = rb.islandRadius + 3.5;
          const r2 = rb.outerRadius - 3.8;
          const rErr = Math.min(Math.abs(d - r1), Math.abs(d - r2));
          cost += Math.min(8.0, 1.2 * rErr * rErr);
          break;
        }
      }
    }
    if (this.roadIsOneWay[i] === 1) {
      if (cosH === undefined) {
        cosH = Math.cos(heading);
        sinH = Math.sin(heading);
      }
      const rdx = this.roadDirX[i];
      const rdy = this.roadDirY[i];
      const proj = cosH * rdx + sinH * rdy;
      if (proj < -0.15) {
        cost += 95.0 * -proj + 45.0;
      } else {
        cost += (1.0 - Math.max(0, proj)) * 22.0;
        const cx = (gx + 0.5) * this.cellSize;
        const cy = (gy + 0.5) * this.cellSize;
        const signedOff = this.roadSignedOffset[i] + (x - cx) * -rdy + (y - cy) * rdx;
        const hw = this.roadHalfWidth[i];
        const lpd = Math.max(1, this.roadLanesPerDir[i] || 1);
        const laneWidth = (2 * hw) / lpd;
        const idx = clamp(Math.floor((signedOff + hw) / laneWidth), 0, lpd - 1);
        const center = -hw + (idx + 0.5) * laneWidth;
        const err = Math.abs(signedOff - center);
        let dirCost = Math.min(16.0, 2.6 * err * err);
        if (lpd >= 2) {
          for (let k = 1; k < lpd; k++) {
            const sep = -hw + k * laneWidth;
            if (Math.abs(signedOff - sep) < 0.5) {
              dirCost += 3.2;
              break;
            }
          }
        }
        cost += dirCost * clamp(proj / 0.35, 0, 1);
      }
      return cost;
    }
    if (this.roadIsTwoWay[i] === 1) {
      if (cosH === undefined) {
        cosH = Math.cos(heading);
        sinH = Math.sin(heading);
      }
      const rdx = this.roadDirX[i];
      const rdy = this.roadDirY[i];
      const proj = cosH * rdx + sinH * rdy;
      const absProj = Math.abs(proj);
      const perpPenalty = (1 - absProj) * 28.0;
      const cx = (gx + 0.5) * this.cellSize;
      const cy = (gy + 0.5) * this.cellSize;
      const rx = -rdy;
      const ry = rdx;
      const signedOff = this.roadSignedOffset[i] + (x - cx) * rx + (y - cy) * ry;
      const divPen = Math.abs(signedOff) < 0.72 ? (this.roadIsSolid[i] ? 28.0 : 5.5) : 0;
      cost += divPen + perpPenalty;

      const alignFade = clamp(absProj / 0.35, 0, 1);
      if (alignFade > 0.01) {
        const desiredSign = proj >= 0 ? 1 : -1;
        const hw = this.roadHalfWidth[i];
        const lpd = Math.max(1, this.roadLanesPerDir[i] || 1);
        let dirCost = 0;

        if (lpd >= 2) {
          const laneWidth = hw / lpd;
          const absSide = signedOff * desiredSign;
          const idx = clamp(Math.floor(absSide / laneWidth), 0, lpd - 1);
          const center = desiredSign * (idx + 0.5) * laneWidth;
          const err = Math.abs(signedOff - center);
          dirCost = Math.min(16.0, 2.6 * err * err);
          // Mild ripple on dashed white separators between same-direction lanes
          if (absSide > 0) {
            for (let k = 1; k < lpd; k++) {
              if (Math.abs(absSide - k * laneWidth) < 0.52) {
                dirCost += 3.2;
                break;
              }
            }
          }
        } else {
          const desiredOff = desiredSign * hw * 0.5;
          const err = signedOff - desiredOff;
          dirCost = Math.min(18.0, 2.8 * err * err);
        }

        // Strong everyday wrong-way penalty (still overridden when a stalled car forces bypass!)
        if (signedOff * desiredSign < -0.35) {
          dirCost += 68.0 + 3.0 * Math.abs(signedOff);
        }
        cost += dirCost * alignFade;
      }
    }
    return cost;
  }

  sampleLaneInfo(x, y, heading, out, cosHeading = undefined, sinHeading = undefined, level = 0) {
    const lv = level > 0 && this.numLevels > 1 ? 1 : 0;
    const gx = clamp(Math.floor(x / this.cellSize), 0, this.gridW - 1);
    const gy = clamp(Math.floor(y / this.cellSize), 0, this.gridH - 1);
    const i = this.idx(gx, gy, lv);
    if (!this.walkable[i] || this.isOpenZone[i] || (this.roadIsTwoWay[i] !== 1 && this.roadIsOneWay[i] !== 1)) {
      out.onRoad = false;
      out.isOneWay = false;
      out.roadClass = 0;
      out.speedLimit = 0;
      return out;
    }
    const rdx = this.roadDirX[i];
    const rdy = this.roadDirY[i];
    const cx = (gx + 0.5) * this.cellSize;
    const cy = (gy + 0.5) * this.cellSize;
    const proj =
      cosHeading === undefined
        ? Math.cos(heading) * rdx + Math.sin(heading) * rdy
        : cosHeading * rdx + sinHeading * rdy;
    const hw = this.roadHalfWidth[i];
    const signedOff = this.roadSignedOffset[i] + (x - cx) * -rdy + (y - cy) * rdx;
    const lpd = Math.max(1, this.roadLanesPerDir[i] || 1);

    if (this.roadIsOneWay[i] === 1) {
      const laneWidth = (2 * hw) / lpd;
      const laneIndex = clamp(Math.floor((signedOff + hw) / laneWidth), 0, lpd - 1);
      const targetOff = getLaneCenterOffset(laneIndex, 1, hw, lpd, true);
      out.onRoad = true;
      out.isOneWay = true;
      out.roadClass = this.roadClass[i];
      out.speedLimit = this.roadSpeedLimit[i];
      out.proj = proj;
      out.dirX = rdx;
      out.dirY = rdy;
      out.absProj = Math.max(0, proj);
      out.signedOff = signedOff;
      out.halfWidth = hw;
      out.laneCount = lpd;
      out.laneWidth = laneWidth;
      out.laneIndex = laneIndex;
      out.lanesPerDir = lpd;
      out.desiredSign = 1;
      out.isSolid = false;
      out.laneErr = signedOff - targetOff;
      out.innerOff = getLaneCenterOffset(0, 1, hw, lpd, true);
      out.outerOff = getLaneCenterOffset(lpd - 1, 1, hw, lpd, true);
      return out;
    }

    const desiredSign = proj >= 0 ? 1 : -1;
    const laneWidth = hw / lpd;
    const laneIndex = clamp(Math.floor((signedOff * desiredSign) / laneWidth), 0, lpd - 1);
    const targetOff = getLaneCenterOffset(laneIndex, desiredSign, hw, lpd, false);
    const innerOff = getLaneCenterOffset(0, desiredSign, hw, lpd, false);
    const outerOff = getLaneCenterOffset(lpd - 1, desiredSign, hw, lpd, false);

    out.onRoad = true;
    out.isOneWay = false;
    out.roadClass = this.roadClass[i];
    out.speedLimit = this.roadSpeedLimit[i];
    out.proj = proj;
    out.dirX = rdx * desiredSign;
    out.dirY = rdy * desiredSign;
    out.absProj = Math.abs(proj);
    out.signedOff = signedOff;
    out.halfWidth = hw;
    out.laneCount = lpd;
    out.laneWidth = laneWidth;
    out.laneIndex = laneIndex;
    out.lanesPerDir = lpd;
    out.desiredSign = desiredSign;
    out.isSolid = this.roadIsSolid[i] === 1;
    out.laneErr = (signedOff - targetOff) * desiredSign;
    out.innerOff = innerOff;
    out.outerOff = outerOff;
    return out;
  }

  getDirectedStepFactor(gx, gy, moveDx, moveDy, level = 0) {
    if (!this.inBounds(gx, gy)) return 1.0;
    const lv = level > 0 && this.numLevels > 1 ? 1 : 0;
    const i = this.idx(gx, gy, lv);
    let factor = this.junctionFlowFactor[i] * this.roadFlowCost[i];
    if (this.isOpenZone[i] === 1 && this.roundabouts.length > 0) {
      const wx = (gx + 0.5) * this.cellSize;
      const wy = (gy + 0.5) * this.cellSize;
      for (let k = 0; k < this.roundabouts.length; k++) {
        const rb = this.roundabouts[k];
        if ((rb.level || 0) !== lv) continue;
        const rx = wx - rb.x;
        const ry = wy - rb.y;
        const d2 = rx * rx + ry * ry;
        const maxR = rb.outerRadius + 2.0;
        if (d2 > rb.islandRadius * rb.islandRadius && d2 < maxR * maxR) {
          const d = Math.sqrt(d2);
          // Unit counterclockwise tangent in y-down coords: (ry/d, -rx/d)
          const tx = ry / d;
          const ty = -rx / d;
          const tangDot = moveDx * tx + moveDy * ty;
          if (tangDot < -0.15) return 18.0; // Strictly forbid clockwise wrong-way macro routing
          if (tangDot < 0.2) return 1.65;
          const r1 = rb.islandRadius + 3.5;
          const r2 = rb.outerRadius - 3.8;
          const rErr = Math.min(Math.abs(d - r1), Math.abs(d - r2));
          return 1.0 + Math.min(0.25, 0.08 * rErr * rErr);
        }
      }
    }
    if (this.isOpenZone[i] === 1 && this.junctionCcwZones.length > 0) {
      const wx = (gx + 0.5) * this.cellSize;
      const wy = (gy + 0.5) * this.cellSize;
      for (let k = 0; k < this.junctionCcwZones.length; k++) {
        const z = this.junctionCcwZones[k];
        if ((z.level || 0) !== lv) continue;
        const rx = wx - z.x;
        const ry = wy - z.y;
        const d2 = rx * rx + ry * ry;
        if (d2 < z.ccwRadiusSq && d2 > 0.64) {
          const d = Math.sqrt(d2);
          const crossNorm = (rx * moveDy - ry * moveDx) / d;
          if (crossNorm > 0.12) {
            factor *= 1.0 + z.ccwGain * (crossNorm - 0.12);
          }
        }
      }
    }
    if (this.roadIsOneWay[i] === 1) {
      const proj = moveDx * this.roadDirX[i] + moveDy * this.roadDirY[i];
      if (proj < -0.15) return factor * 24.0;
      if (proj < 0.25) return factor * 3.5;
      const hw = this.roadHalfWidth[i];
      const lpd = Math.max(1, this.roadLanesPerDir[i] || 1);
      const laneWidth = (2 * hw) / lpd;
      const signedOff = this.roadSignedOffset[i];
      const idx = clamp(Math.floor((signedOff + hw) / laneWidth), 0, lpd - 1);
      const err = Math.abs(signedOff - (-hw + (idx + 0.5) * laneWidth));
      return factor * (1.0 + Math.min(0.2, 0.1 * err * err));
    }
    if (this.roadIsTwoWay[i] !== 1) return factor;
    if (Math.abs(this.roadSignedOffset[i]) < 0.85) {
      return factor * (this.roadIsSolid[i] ? 22.0 : 12.0); // Avoid crossing centerlines mid-block
    }
    const proj = moveDx * this.roadDirX[i] + moveDy * this.roadDirY[i];
    if (Math.abs(proj) < 0.25) return factor * 3.5;
    const desiredSign = proj >= 0 ? 1 : -1;
    const signedOff = this.roadSignedOffset[i];
    const signedSide = signedOff * desiredSign;
    if (signedSide < -0.45) return factor * 8.5; // Strongly discourage wrong-way macro routing
    const hw = this.roadHalfWidth[i];
    const lpd = Math.max(1, this.roadLanesPerDir[i] || 1);
    const laneWidth = hw / lpd;
    const idx = clamp(Math.floor(signedSide / laneWidth), 0, lpd - 1);
    const err = Math.abs(signedOff - desiredSign * (idx + 0.5) * laneWidth);
    return factor * (1.0 + Math.min(0.28, 0.14 * err * err));
  }

  isWrongWay(x, y, heading, level = 0) {
    const lv = level > 0 && this.numLevels > 1 ? 1 : 0;
    const gx = clamp(Math.floor(x / this.cellSize), 0, this.gridW - 1);
    const gy = clamp(Math.floor(y / this.cellSize), 0, this.gridH - 1);
    const i = this.idx(gx, gy, lv);
    if (!this.walkable[i]) return false;
    if (this.roundabouts.length > 0 && this.isOpenZone[i] === 1) {
      for (let k = 0; k < this.roundabouts.length; k++) {
        const rb = this.roundabouts[k];
        if ((rb.level || 0) !== lv) continue;
        const rx = x - rb.x;
        const ry = y - rb.y;
        const d = Math.hypot(rx, ry);
        if (d > rb.islandRadius && d < rb.outerRadius - 1.5) {
          const tangDot = Math.cos(heading) * (ry / d) + Math.sin(heading) * (-rx / d);
          if (tangDot < -0.35) return true;
        }
      }
    }
    if (this.roadIsOneWay[i] === 1) {
      return Math.cos(heading) * this.roadDirX[i] + Math.sin(heading) * this.roadDirY[i] < -0.25;
    }
    if (this.roadIsTwoWay[i] !== 1) return false;
    const rdx = this.roadDirX[i];
    const rdy = this.roadDirY[i];
    const proj = Math.cos(heading) * rdx + Math.sin(heading) * rdy;
    if (Math.abs(proj) < 0.3) return false;
    const cx = (gx + 0.5) * this.cellSize;
    const cy = (gy + 0.5) * this.cellSize;
    const signedOff = this.roadSignedOffset[i] + (x - cx) * -rdy + (y - cy) * rdx;
    const desiredSign = proj >= 0 ? 1 : -1;
    return signedOff * desiredSign < -0.6;
  }

  getNearestWalkable(x, y, maxRadius = 10, level = 0) {
    const lv = level > 0 && this.numLevels > 1 ? 1 : 0;
    const cx = clamp(Math.floor(x / this.cellSize), 0, this.gridW - 1);
    const cy = clamp(Math.floor(y / this.cellSize), 0, this.gridH - 1);
    if (this.walkable[this.idx(cx, cy, lv)]) {
      return { x: (cx + 0.5) * this.cellSize, y: (cy + 0.5) * this.cellSize };
    }
    for (let r = 1; r <= maxRadius; r++) {
      let bestDist = Infinity;
      let bx = -1;
      let by = -1;
      for (let dy = -r; dy <= r; dy++) {
        for (let dx = -r; dx <= r; dx++) {
          if (Math.abs(dx) !== r && Math.abs(dy) !== r) continue;
          const gx = cx + dx;
          const gy = cy + dy;
          if (!this.inBounds(gx, gy)) continue;
          if (this.walkable[this.idx(gx, gy, lv)]) {
            const d = dx * dx + dy * dy;
            if (d < bestDist) {
              bestDist = d;
              bx = gx;
              by = gy;
            }
          }
        }
      }
      if (bx >= 0) {
        return { x: (bx + 0.5) * this.cellSize, y: (by + 0.5) * this.cellSize };
      }
    }
    return null;
  }
}
