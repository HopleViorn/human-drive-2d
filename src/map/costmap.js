import { clamp, pointInPolygon, polygonEdges } from '../core/math.js';

export class CostMap {
  constructor(scenario) {
    this.worldWidth = scenario.worldWidth;
    this.worldHeight = scenario.worldHeight;
    this.cellSize = scenario.cellSize || 1.0;
    this.gridW = Math.round(this.worldWidth / this.cellSize);
    this.gridH = Math.round(this.worldHeight / this.cellSize);
    const n = this.gridW * this.gridH;

    this.walkable = new Uint8Array(n);
    this.isBuilding = new Uint8Array(n);
    this.isOpenZone = new Uint8Array(n);
    this.wallDist = new Float32Array(n);
    this.staticSoftCost = new Float32Array(n);

    // Heading-aware soft lane metadata (only set where a single road branch covers the cell)
    this.roadIsTwoWay = new Uint8Array(n);
    this.roadDirX = new Float32Array(n);
    this.roadDirY = new Float32Array(n);
    this.roadSignedOffset = new Float32Array(n);
    this.roadHalfWidth = new Float32Array(n);
    this.roadDividerPenalty = new Float32Array(n);
    this.roadLanesPerDir = new Uint8Array(n);
    this.junctionCenterCost = new Float32Array(n);

    this.occlusionSegments = [];
    this.buildingBodies = [];
    this.buildingPolygons = scenario.buildings || [];
    this.flowFieldCache = new Map();
    this.build(scenario);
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

    // 1. Rasterize walkable & building cells
    for (let gy = 0; gy < this.gridH; gy++) {
      const wy = (gy + 0.5) * cs;
      for (let gx = 0; gx < this.gridW; gx++) {
        const wx = (gx + 0.5) * cs;
        const i = this.idx(gx, gy);

        let insideBuilding = false;
        for (let b = 0; b < buildings.length; b++) {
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

        // Keep outer 1-cell border unwalkable for clean safety
        if (gx === 0 || gy === 0 || gx === this.gridW - 1 || gy === this.gridH - 1) {
          this.walkable[i] = 0;
          continue;
        }

        let onRoad = false;
        for (let r = 0; r < roadPolygons.length; r++) {
          if (pointInPolygon(wx, wy, roadPolygons[r])) {
            onRoad = true;
            break;
          }
        }
        this.walkable[i] = onRoad ? 1 : 0;

        if (onRoad && openZones) {
          for (let z = 0; z < openZones.length; z++) {
            if (pointInPolygon(wx, wy, openZones[z])) {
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
              if (absOff < bestDist) {
                bestDist = absOff;
                bestLane = lane;
                bestSignedOff = signedOff;
              }
            }
          }

          coverage[i] = hitCount;
          if (bestLane && hitCount === 1) {
            const lpd = bestLane.lanesPerDir || 1;
            this.roadIsTwoWay[i] = bestLane.isTwoWay ? 1 : 0;
            this.roadDirX[i] = bestLane.dirX;
            this.roadDirY[i] = bestLane.dirY;
            this.roadSignedOffset[i] = bestSignedOff;
            this.roadHalfWidth[i] = bestLane.width * 0.5;
            this.roadLanesPerDir[i] = lpd;
            if (Math.abs(bestSignedOff) < 0.72) {
              this.roadDividerPenalty[i] = bestLane.isDividerSolid || lpd >= 2 ? 22.0 : 3.2;
            }
          }
        }
      }
    }

    // 5. Gentle keep-right mounds at exact centers of 4-way intersections (guides wide left turns)
    if (scenario.junctionCenters && scenario.junctionCenters.length > 0) {
      for (let c = 0; c < scenario.junctionCenters.length; c++) {
        const jc = scenario.junctionCenters[c];
        const minX = Math.max(0, Math.floor((jc.x - 2.5) / cs));
        const maxX = Math.min(this.gridW - 1, Math.ceil((jc.x + 2.5) / cs));
        const minY = Math.max(0, Math.floor((jc.y - 2.5) / cs));
        const maxY = Math.min(this.gridH - 1, Math.ceil((jc.y + 2.5) / cs));
        for (let gy = minY; gy <= maxY; gy++) {
          const wy = (gy + 0.5) * cs;
          for (let gx = minX; gx <= maxX; gx++) {
            const wx = (gx + 0.5) * cs;
            const d = Math.hypot(wx - jc.x, wy - jc.y);
            if (d < 2.1) {
              const p = 1 - d / 2.1;
              const i = this.idx(gx, gy);
              const val = 6.0 * p * p;
              if (val > this.junctionCenterCost[i]) this.junctionCenterCost[i] = val;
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

  sampleSoftCost(x, y, heading = 0) {
    const gx = clamp(Math.floor(x / this.cellSize), 0, this.gridW - 1);
    const gy = clamp(Math.floor(y / this.cellSize), 0, this.gridH - 1);
    const i = this.idx(gx, gy);
    if (!this.walkable[i]) return 200;

    let cost = this.staticSoftCost[i] + this.junctionCenterCost[i];
    if (this.roadIsTwoWay[i] === 1) {
      const fx = Math.cos(heading);
      const fy = Math.sin(heading);
      const proj = fx * this.roadDirX[i] + fy * this.roadDirY[i];
      const absProj = Math.abs(proj);
      const perpPenalty = (1 - absProj) * (1 - absProj) * 14.0;
      cost += this.roadDividerPenalty[i] + perpPenalty;

      const alignFade = clamp(absProj / 0.35, 0, 1);
      if (alignFade > 0.01) {
        const desiredSign = proj >= 0 ? 1 : -1;
        const hw = this.roadHalfWidth[i];
        const signedOff = this.roadSignedOffset[i];
        let dirCost = 0;

        if (this.roadLanesPerDir[i] >= 2) {
          // 4-lane boulevard: two legal same-direction lane centers
          const c1 = desiredSign * hw * 0.25;
          const c2 = desiredSign * hw * 0.75;
          const err = Math.min(Math.abs(signedOff - c1), Math.abs(signedOff - c2));
          dirCost = Math.min(4.8, 0.9 * err * err);
          // Mild ripple on dashed white separator between same-direction lanes
          if (signedOff * desiredSign > 0 && Math.abs(Math.abs(signedOff) - hw * 0.5) < 0.45) {
            dirCost += 1.8;
          }
        } else {
          const desiredOff = desiredSign * hw * 0.5;
          const err = signedOff - desiredOff;
          dirCost = Math.min(6.0, 0.85 * err * err);
        }

        // Strong everyday wrong-way penalty (still overridden when a stalled car forces bypass!)
        if (signedOff * desiredSign < -0.35) {
          dirCost += 44.0 + 2.2 * Math.abs(signedOff);
        }
        cost += dirCost * alignFade;
      }
    }
    return cost;
  }

  getDirectedStepFactor(gx, gy, moveDx, moveDy) {
    if (!this.inBounds(gx, gy)) return 1.0;
    const i = this.idx(gx, gy);
    if (this.roadIsTwoWay[i] !== 1) return 1.0;
    const proj = moveDx * this.roadDirX[i] + moveDy * this.roadDirY[i];
    if (Math.abs(proj) < 0.25) return 1.25;
    const signedSide = this.roadSignedOffset[i] * (proj >= 0 ? 1 : -1);
    if (signedSide < -0.45) return 4.5; // Strongly discourage wrong-way macro routing
    if (Math.abs(this.roadSignedOffset[i]) < 0.65) return 1.8; // Avoid riding center divider
    return 1.0;
  }

  isWrongWay(x, y, heading) {
    const gx = clamp(Math.floor(x / this.cellSize), 0, this.gridW - 1);
    const gy = clamp(Math.floor(y / this.cellSize), 0, this.gridH - 1);
    const i = this.idx(gx, gy);
    if (!this.walkable[i] || this.roadIsTwoWay[i] !== 1) return false;
    const proj = Math.cos(heading) * this.roadDirX[i] + Math.sin(heading) * this.roadDirY[i];
    if (Math.abs(proj) < 0.3) return false;
    const desiredSign = proj >= 0 ? 1 : -1;
    return this.roadSignedOffset[i] * desiredSign < -0.6;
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
