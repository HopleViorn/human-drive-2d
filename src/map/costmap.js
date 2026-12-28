import { clamp, pointInPolygon, polygonEdges } from '../core/math.js';

export function getLaneCenterOffset(laneIndex, desiredSign, halfWidth, laneCount) {
  const count = Math.max(1, laneCount || 1);
  const idx = clamp(laneIndex, 0, count - 1);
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
      this.useSharedBuffer = Boolean(d.useSharedBuffer);

      this.walkable = d.walkable;
      this.isBuilding = d.isBuilding;
      this.isOpenZone = d.isOpenZone;
      this.wallDist = d.wallDist;
      this.staticSoftCost = d.staticSoftCost;

      this.roadIsTwoWay = d.roadIsTwoWay;
      this.roadDirX = d.roadDirX;
      this.roadDirY = d.roadDirY;
      this.roadSignedOffset = d.roadSignedOffset;
      this.roadHalfWidth = d.roadHalfWidth;
      this.roadDividerPenalty = d.roadDividerPenalty;
      this.roadLanesPerDir = d.roadLanesPerDir;
      this.roadIsSolid = d.roadIsSolid;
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
    this.useSharedBuffer = Boolean(options && options.useSharedBuffer && typeof SharedArrayBuffer !== 'undefined');
    const n = this.gridW * this.gridH;
    const shared = this.useSharedBuffer;

    this.walkable = allocArray(Uint8Array, n, shared);
    this.isBuilding = allocArray(Uint8Array, n, shared);
    this.isOpenZone = allocArray(Uint8Array, n, shared);
    this.wallDist = allocArray(Float32Array, n, shared);
    this.staticSoftCost = allocArray(Float32Array, n, shared);

    // Heading-aware soft lane metadata (only set where a single road branch covers the cell)
    this.roadIsTwoWay = allocArray(Uint8Array, n, shared);
    this.roadDirX = allocArray(Float32Array, n, shared);
    this.roadDirY = allocArray(Float32Array, n, shared);
    this.roadSignedOffset = allocArray(Float32Array, n, shared);
    this.roadHalfWidth = allocArray(Float32Array, n, shared);
    this.roadDividerPenalty = allocArray(Float32Array, n, shared);
    this.roadLanesPerDir = allocArray(Uint8Array, n, shared);
    this.roadIsSolid = allocArray(Uint8Array, n, shared);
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
      useSharedBuffer: this.useSharedBuffer,
      walkable: this.walkable,
      isBuilding: this.isBuilding,
      isOpenZone: this.isOpenZone,
      wallDist: this.wallDist,
      staticSoftCost: this.staticSoftCost,
      roadIsTwoWay: this.roadIsTwoWay,
      roadDirX: this.roadDirX,
      roadDirY: this.roadDirY,
      roadSignedOffset: this.roadSignedOffset,
      roadHalfWidth: this.roadHalfWidth,
      roadDividerPenalty: this.roadDividerPenalty,
      roadLanesPerDir: this.roadLanesPerDir,
      roadIsSolid: this.roadIsSolid,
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

  idx(gx, gy) {
    return gy * this.gridW + gx;
  }

  inBounds(gx, gy) {
    return gx >= 0 && gx < this.gridW && gy >= 0 && gy < this.gridH;
  }

  build(scenario) {
    const { roadPolygons, buildings, openZones, lanes } = scenario;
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
    const roadBounds = makePolyBounds(roadPolygons);
    const openBounds = makePolyBounds(openZones);
    const islands = this.islands;

    // 1. Rasterize walkable, building & physical island cells (with fast AABB rejection)
    for (let gy = 0; gy < this.gridH; gy++) {
      const wy = (gy + 0.5) * cs;
      for (let gx = 0; gx < this.gridW; gx++) {
        const wx = (gx + 0.5) * cs;
        const i = this.idx(gx, gy);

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

    // 2. Euclidean distance transform to nearest non-walkable cell (2-pass chamfer + exact refinement)
    this.computeWallDistance();

    // 3. Base static soft cost (curb buffer)
    const n = this.gridW * this.gridH;
    for (let i = 0; i < n; i++) {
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

    // 4. Lane soft-cost metadata (ONLY outside open zones, NEVER acts as a rail)
    if (lanes && lanes.length > 0) {
      const coverage = new Uint8Array(n);
      for (let gy = 0; gy < this.gridH; gy++) {
        const wy = (gy + 0.5) * cs;
        for (let gx = 0; gx < this.gridW; gx++) {
          const i = this.idx(gx, gy);
          if (!this.walkable[i] || this.isOpenZone[i]) continue;
          const wx = (gx + 0.5) * cs;

          let bestDist = Infinity;
          let hitCount = 0;
          let bestLane = null;
          let bestSignedOff = 0;
          const hitLanes = [];

          for (let l = 0; l < lanes.length; l++) {
            const lane = lanes[l];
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
              if (absOff < bestDist) {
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

          coverage[i] = hitCount;
          if (bestLane && !hasConflict) {
            const lpd = bestLane.lanesPerDir || 1;
            const isSolid = bestLane.isDividerSolid || lpd >= 2;
            this.roadIsTwoWay[i] = bestLane.isTwoWay ? 1 : 0;
            this.roadDirX[i] = bestLane.dirX;
            this.roadDirY[i] = bestLane.dirY;
            this.roadSignedOffset[i] = bestSignedOff;
            this.roadHalfWidth[i] = bestLane.width * 0.5;
            this.roadLanesPerDir[i] = lpd;
            this.roadIsSolid[i] = isSolid ? 1 : 0;
            if (Math.abs(bestSignedOff) < 0.72) {
              this.roadDividerPenalty[i] = isSolid ? 28.0 : 5.5;
            }
          }
        }
      }
    }

    // 5. Gentle keep-right mounds at exact centers of 4-way intersections + plaza roundabout (guides wide left turns)
    if (scenario.junctionCenters && scenario.junctionCenters.length > 0) {
      for (let c = 0; c < scenario.junctionCenters.length; c++) {
        const jc = scenario.junctionCenters[c];
        const rad = jc.radius || 2.1;
        const peak = jc.cost || 6.0;
        const fMul = jc.flowMul || 1.35;
        if (jc.ccwRadius > 0) {
          this.junctionCcwZones.push({
            x: jc.x,
            y: jc.y,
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
              const i = this.idx(gx, gy);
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
    const n = w * h;
    const INF = 1e6;
    const dist = this.wallDist;
    for (let i = 0; i < n; i++) {
      dist[i] = this.walkable[i] ? INF : 0;
    }

    const ortho = this.cellSize;
    const diag = this.cellSize * Math.SQRT2;

    // Forward pass
    for (let y = 0; y < h; y++) {
      for (let x = 0; x < w; x++) {
        const i = y * w + x;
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
        const i = y * w + x;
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

  isWalkableWorld(x, y) {
    const gx = Math.floor(x / this.cellSize);
    const gy = Math.floor(y / this.cellSize);
    if (!this.inBounds(gx, gy)) return false;
    return this.walkable[this.idx(gx, gy)] === 1;
  }

  sampleWallDist(x, y) {
    const fx = x / this.cellSize - 0.5;
    const fy = y / this.cellSize - 0.5;
    const x0 = Math.floor(fx);
    const y0 = Math.floor(fy);
    if (x0 < 0 || y0 < 0 || x0 >= this.gridW - 1 || y0 >= this.gridH - 1) {
      return 0;
    }
    const tx = fx - x0;
    const ty = fy - y0;
    const i00 = y0 * this.gridW + x0;
    const i10 = i00 + 1;
    const i01 = i00 + this.gridW;
    const i11 = i01 + 1;
    const top = this.wallDist[i00] + (this.wallDist[i10] - this.wallDist[i00]) * tx;
    const bot = this.wallDist[i01] + (this.wallDist[i11] - this.wallDist[i01]) * tx;
    return top + (bot - top) * ty;
  }

  sampleSoftCost(x, y, heading = 0, cosHeading = undefined, sinHeading = undefined) {
    const gx = clamp(Math.floor(x / this.cellSize), 0, this.gridW - 1);
    const gy = clamp(Math.floor(y / this.cellSize), 0, this.gridH - 1);
    const i = this.idx(gx, gy);
    if (!this.walkable[i]) return 200;

    let cosH = cosHeading;
    let sinH = sinHeading;
    let cost = this.staticSoftCost[i] + this.junctionCenterCost[i];
    if (this.roundabouts.length > 0 && this.isOpenZone[i] === 1) {
      for (let k = 0; k < this.roundabouts.length; k++) {
        const rb = this.roundabouts[k];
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

  sampleLaneInfo(x, y, heading, out, cosHeading = undefined, sinHeading = undefined) {
    const gx = clamp(Math.floor(x / this.cellSize), 0, this.gridW - 1);
    const gy = clamp(Math.floor(y / this.cellSize), 0, this.gridH - 1);
    const i = this.idx(gx, gy);
    if (!this.walkable[i] || this.isOpenZone[i] || this.roadIsTwoWay[i] !== 1) {
      out.onRoad = false;
      return out;
    }
    const rdx = this.roadDirX[i];
    const rdy = this.roadDirY[i];
    const cx = (gx + 0.5) * this.cellSize;
    const cy = (gy + 0.5) * this.cellSize;
    const rx = -rdy;
    const ry = rdx;
    const proj =
      cosHeading === undefined
        ? Math.cos(heading) * rdx + Math.sin(heading) * rdy
        : cosHeading * rdx + sinHeading * rdy;
    const desiredSign = proj >= 0 ? 1 : -1;
    const hw = this.roadHalfWidth[i];
    const signedOff = this.roadSignedOffset[i] + (x - cx) * -rdy + (y - cy) * rdx;
    const lpd = Math.max(1, this.roadLanesPerDir[i] || 1);
    const laneWidth = hw / lpd;
    const laneIndex = clamp(Math.floor((signedOff * desiredSign) / laneWidth), 0, lpd - 1);
    const targetOff = getLaneCenterOffset(laneIndex, desiredSign, hw, lpd);
    const innerOff = getLaneCenterOffset(0, desiredSign, hw, lpd);
    const outerOff = getLaneCenterOffset(lpd - 1, desiredSign, hw, lpd);

    out.onRoad = true;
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

  getDirectedStepFactor(gx, gy, moveDx, moveDy) {
    if (!this.inBounds(gx, gy)) return 1.0;
    const i = this.idx(gx, gy);
    let factor = this.junctionFlowFactor[i];
    if (this.isOpenZone[i] === 1 && this.roundabouts.length > 0) {
      const wx = (gx + 0.5) * this.cellSize;
      const wy = (gy + 0.5) * this.cellSize;
      for (let k = 0; k < this.roundabouts.length; k++) {
        const rb = this.roundabouts[k];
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

  isWrongWay(x, y, heading) {
    const gx = clamp(Math.floor(x / this.cellSize), 0, this.gridW - 1);
    const gy = clamp(Math.floor(y / this.cellSize), 0, this.gridH - 1);
    const i = this.idx(gx, gy);
    if (!this.walkable[i]) return false;
    if (this.roundabouts.length > 0 && this.isOpenZone[i] === 1) {
      for (let k = 0; k < this.roundabouts.length; k++) {
        const rb = this.roundabouts[k];
        const rx = x - rb.x;
        const ry = y - rb.y;
        const d = Math.hypot(rx, ry);
        if (d > rb.islandRadius && d < rb.outerRadius - 1.5) {
          const tangDot = Math.cos(heading) * (ry / d) + Math.sin(heading) * (-rx / d);
          if (tangDot < -0.35) return true;
        }
      }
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

  getNearestWalkable(x, y, maxRadius = 10) {
    const cx = clamp(Math.floor(x / this.cellSize), 0, this.gridW - 1);
    const cy = clamp(Math.floor(y / this.cellSize), 0, this.gridH - 1);
    if (this.walkable[this.idx(cx, cy)]) {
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
          if (this.walkable[this.idx(gx, gy)]) {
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
