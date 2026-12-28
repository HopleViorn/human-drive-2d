import { ROAD_CLASS, ROAD_CLASS_META } from '../core/presets.js';

const DEFAULT_SPEED_LIMIT = 8.2;
const SPATIAL_CELL_SIZE = 32;
const MERGE_DIST_TOL = 1.6;
const MERGE_DIR_DOT = 0.85;
const ATTACH_PAD = 8.0;
const RAMP_ATTACH_PAD = 2.5;
const RAMP_DIR_DOT = 0.5;
const SIGNAL_MATCH_DIST = 3.5;
const SIGNAL_DELAY_SEC = 2.2;
const MIN_SPLIT_FRAC = 0.02;
const MAX_SPLIT_FRAC = 0.98;
const SPLIT_MERGE_DIST = 0.5;

const TURN_PENALTY_SEC = Object.freeze({
  straight: 0.5,
  right: 1.2,
  left: 2.6,
  uturn: 5.5,
  ramp_enter: 0.8,
  ramp_exit: 0.6,
  roundabout_enter: 1.4,
  roundabout_loop: 0.1,
  roundabout_exit: 0.6,
});

function normalizeAngle(a) {
  let out = a;
  while (out <= -Math.PI) out += Math.PI * 2;
  while (out > Math.PI) out -= Math.PI * 2;
  return out;
}

function pointKey(x, y, level) {
  // Coarse bucket for fast endpoint adjacency lookup
  return `${level}:${Math.round(x * 0.5)}:${Math.round(y * 0.5)}`;
}

function computeEdgeMeta(rawPts, fromLevel, toLevel) {
  const pts = [];
  let s = 0;
  let minX = Infinity;
  let maxX = -Infinity;
  let minY = Infinity;
  let maxY = -Infinity;

  for (let i = 0; i < rawPts.length; i++) {
    const p = rawPts[i];
    if (i > 0) {
      const prev = pts[pts.length - 1];
      const step = Math.hypot(p.x - prev.x, p.y - prev.y);
      if (step < 1e-4 && i < rawPts.length - 1) continue;
      s += step;
    }
    if (p.x < minX) minX = p.x;
    if (p.x > maxX) maxX = p.x;
    if (p.y < minY) minY = p.y;
    if (p.y > maxY) maxY = p.y;
    pts.push({
      x: p.x,
      y: p.y,
      s,
      dx: 1,
      dy: 0,
      uElev: p.uElev !== undefined ? p.uElev : (fromLevel === toLevel ? (fromLevel > 0 ? 1 : 0) : 0),
    });
  }

  if (pts.length < 2) {
    const p0 = pts[0] || { x: 0, y: 0, s: 0, dx: 1, dy: 0, uElev: 0 };
    pts.push({ x: p0.x, y: p0.y, s: 0, dx: 1, dy: 0, uElev: p0.uElev });
  }

  const totalLen = pts[pts.length - 1].s;
  for (let i = 0; i < pts.length; i++) {
    const a = pts[Math.max(0, i - 1)];
    const b = pts[Math.min(pts.length - 1, i + 1)];
    let dx = b.x - a.x;
    let dy = b.y - a.y;
    let len = Math.hypot(dx, dy);
    if (len < 1e-6) {
      if (i > 0) {
        dx = pts[i - 1].dx;
        dy = pts[i - 1].dy;
      } else {
        dx = 1;
        dy = 0;
      }
      len = 1;
    }
    pts[i].dx = dx / len;
    pts[i].dy = dy / len;
    if (rawPts[i]?.uElev === undefined && fromLevel !== toLevel) {
      const u = totalLen > 1e-6 ? pts[i].s / totalLen : 0;
      pts[i].uElev = fromLevel === 0 ? u : 1 - u;
    }
  }

  return {
    points: pts,
    length: totalLen,
    bbox: { minX, maxX, minY, maxY },
  };
}

function getEdgeEndTangent(edge) {
  const pts = edge.points;
  const n = pts.length;
  if (n < 2) return { dx: 1, dy: 0 };
  const a = pts[n - 2];
  const b = pts[n - 1];
  const dx = b.x - a.x;
  const dy = b.y - a.y;
  const len = Math.hypot(dx, dy);
  if (len > 1e-5) return { dx: dx / len, dy: dy / len };
  return { dx: b.dx, dy: b.dy };
}

function getEdgeStartTangent(edge) {
  const pts = edge.points;
  if (pts.length < 2) return { dx: 1, dy: 0 };
  const a = pts[0];
  const b = pts[1];
  const dx = b.x - a.x;
  const dy = b.y - a.y;
  const len = Math.hypot(dx, dy);
  if (len > 1e-5) return { dx: dx / len, dy: dy / len };
  return { dx: a.dx, dy: a.dy };
}

function reverseRawPoints(pts) {
  const out = new Array(pts.length);
  for (let i = 0; i < pts.length; i++) {
    const p = pts[pts.length - 1 - i];
    out[i] = { x: p.x, y: p.y, uElev: p.uElev };
  }
  return out;
}

function slicePolylineByS(edge, sStart, sEnd) {
  const pts = edge.points;
  const n = pts.length;
  const a = Math.max(0, Math.min(edge.length, sStart));
  const b = Math.max(a, Math.min(edge.length, sEnd));

  const samplePoint = (targetS) => {
    if (targetS <= 0) return { x: pts[0].x, y: pts[0].y, uElev: pts[0].uElev };
    if (targetS >= edge.length) return { x: pts[n - 1].x, y: pts[n - 1].y, uElev: pts[n - 1].uElev };
    for (let i = 0; i < n - 1; i++) {
      const p0 = pts[i];
      const p1 = pts[i + 1];
      if (targetS <= p1.s + 1e-9) {
        const segLen = p1.s - p0.s;
        const t = segLen > 1e-6 ? Math.max(0, Math.min(1, (targetS - p0.s) / segLen)) : 0;
        return {
          x: p0.x + (p1.x - p0.x) * t,
          y: p0.y + (p1.y - p0.y) * t,
          uElev: p0.uElev + (p1.uElev - p0.uElev) * t,
        };
      }
    }
    return { x: pts[n - 1].x, y: pts[n - 1].y, uElev: pts[n - 1].uElev };
  };

  const out = [samplePoint(a)];
  for (let i = 0; i < n; i++) {
    const p = pts[i];
    if (p.s > a + 1e-4 && p.s < b - 1e-4) {
      out.push({ x: p.x, y: p.y, uElev: p.uElev });
    }
  }
  out.push(samplePoint(b));
  return out;
}

function projectOntoEdgeObject(edge, x, y) {
  const pts = edge.points;
  const n = pts.length;
  let bestDist2 = Infinity;
  let bestS = 0;
  let bestX = pts[0].x;
  let bestY = pts[0].y;
  let bestDx = pts[0].dx;
  let bestDy = pts[0].dy;
  let bestUElev = pts[0].uElev;

  for (let i = 0; i < n - 1; i++) {
    const a = pts[i];
    const b = pts[i + 1];
    const sx = b.x - a.x;
    const sy = b.y - a.y;
    const len2 = sx * sx + sy * sy;
    let t = 0;
    if (len2 > 1e-10) {
      t = ((x - a.x) * sx + (y - a.y) * sy) / len2;
      if (t < 0) t = 0;
      else if (t > 1) t = 1;
    }
    const px = a.x + sx * t;
    const py = a.y + sy * t;
    const ex = x - px;
    const ey = y - py;
    const d2 = ex * ex + ey * ey;
    if (d2 < bestDist2) {
      bestDist2 = d2;
      const segLen = Math.sqrt(len2);
      bestS = a.s + t * segLen;
      bestX = px;
      bestY = py;
      if (segLen > 1e-6) {
        bestDx = sx / segLen;
        bestDy = sy / segLen;
      } else {
        bestDx = a.dx;
        bestDy = a.dy;
      }
      bestUElev = a.uElev + (b.uElev - a.uElev) * t;
    }
  }

  return {
    s: bestS,
    dist: Math.sqrt(bestDist2),
    projX: bestX,
    projY: bestY,
    dx: bestDx,
    dy: bestDy,
    uElev: bestUElev,
  };
}

function edgeMatchesLevel(edge, level, uElev) {
  if (edge.kind === 'ramp' && edge.fromLevel !== edge.toLevel) {
    return level === 0 ? uElev <= 0.70 : uElev >= 0.30;
  }
  return edge.level === level;
}

function mergeOneWaySegments(segments) {
  const n = segments.length;
  if (n === 0) return [];

  const startBuckets = new Map();
  const endBuckets = new Map();
  const addBucket = (map, key, idx) => {
    let arr = map.get(key);
    if (!arr) {
      arr = [];
      map.set(key, arr);
    }
    arr.push(idx);
  };

  for (let i = 0; i < n; i++) {
    const s = segments[i];
    addBucket(startBuckets, pointKey(s.x1, s.y1, s.level), i);
    addBucket(endBuckets, pointKey(s.x2, s.y2, s.level), i);
  }

  const getNeighbors = (map, x, y, level) => {
    const bx = Math.round(x * 0.5);
    const by = Math.round(y * 0.5);
    const out = [];
    for (let dx = -1; dx <= 1; dx++) {
      for (let dy = -1; dy <= 1; dy++) {
        const arr = map.get(`${level}:${bx + dx}:${by + dy}`);
        if (arr) {
          for (let k = 0; k < arr.length; k++) out.push(arr[k]);
        }
      }
    }
    return out;
  };

  const compatibleProps = (a, b) =>
    a.level === b.level &&
    a.isOneWay === b.isOneWay &&
    a.lanesPerDir === b.lanesPerDir &&
    a.roadClass === b.roadClass &&
    Math.abs(a.width - b.width) < 0.05;

  const findUniqueNext = (segIdx) => {
    const a = segments[segIdx];
    const cands = getNeighbors(startBuckets, a.x2, a.y2, a.level);
    let best = -1;
    let bestDist = MERGE_DIST_TOL;
    let secondDist = Infinity;
    for (let k = 0; k < cands.length; k++) {
      const j = cands[k];
      if (j === segIdx) continue;
      const b = segments[j];
      if (!compatibleProps(a, b)) continue;
      const d = Math.hypot(b.x1 - a.x2, b.y1 - a.y2);
      if (d >= MERGE_DIST_TOL) continue;
      const dot = a.dirX * b.dirX + a.dirY * b.dirY;
      if (dot <= MERGE_DIR_DOT) continue;
      if (d < bestDist) {
        secondDist = bestDist;
        bestDist = d;
        best = j;
      } else if (d < secondDist) {
        secondDist = d;
      }
    }
    // Reject true branch/fork ambiguity (multiple candidates at the same seam)
    if (best < 0 || secondDist - bestDist < 0.15) return -1;

    // Mutual-closest check: ensure `a` is also the unique closest predecessor of `best`
    const b = segments[best];
    const prevCands = getNeighbors(endBuckets, b.x1, b.y1, b.level);
    let bestIn = -1;
    let bestInDist = MERGE_DIST_TOL;
    let secondInDist = Infinity;
    for (let k = 0; k < prevCands.length; k++) {
      const i = prevCands[k];
      if (i === best) continue;
      const p = segments[i];
      if (!compatibleProps(p, b)) continue;
      const d = Math.hypot(b.x1 - p.x2, b.y1 - p.y2);
      if (d >= MERGE_DIST_TOL) continue;
      const dot = p.dirX * b.dirX + p.dirY * b.dirY;
      if (dot <= MERGE_DIR_DOT) continue;
      if (d < bestInDist) {
        secondInDist = bestInDist;
        bestInDist = d;
        bestIn = i;
      } else if (d < secondInDist) {
        secondInDist = d;
      }
    }
    if (bestIn !== segIdx || secondInDist - bestInDist < 0.15) return -1;
    return best;
  };

  const nextOf = new Int32Array(n).fill(-1);
  const prevOf = new Int32Array(n).fill(-1);
  for (let i = 0; i < n; i++) {
    const j = findUniqueNext(i);
    if (j >= 0) {
      nextOf[i] = j;
      prevOf[j] = i;
    }
  }

  const visited = new Uint8Array(n);
  const merged = [];

  const emitChain = (startIdx) => {
    const rawPts = [];
    let cur = startIdx;
    const base = segments[startIdx];
    rawPts.push({ x: base.x1, y: base.y1 });
    let closed = false;
    while (cur >= 0 && !visited[cur]) {
      visited[cur] = 1;
      const seg = segments[cur];
      rawPts.push({ x: seg.x2, y: seg.y2 });
      const nxt = nextOf[cur];
      if (nxt === startIdx) {
        closed = true;
        break;
      }
      cur = nxt;
    }
    merged.push({
      rawPts,
      width: base.width,
      isOneWay: base.isOneWay,
      lanesPerDir: base.lanesPerDir,
      roadClass: base.roadClass,
      level: base.level,
      speedLimit: base.speedLimit,
      closed,
    });
  };

  // Start from open chain heads first
  for (let i = 0; i < n; i++) {
    if (!visited[i] && prevOf[i] === -1) {
      emitChain(i);
    }
  }
  // Then any remaining pure closed loops
  for (let i = 0; i < n; i++) {
    if (!visited[i]) {
      emitChain(i);
    }
  }

  return merged;
}

function buildSpatialGrid(edges, worldWidth, worldHeight, cellSize = SPATIAL_CELL_SIZE) {
  const cols = Math.max(1, Math.ceil(worldWidth / cellSize));
  const rows = Math.max(1, Math.ceil(worldHeight / cellSize));
  const cells = new Array(cols * rows);
  for (let i = 0; i < cells.length; i++) cells[i] = null;

  for (let eIdx = 0; eIdx < edges.length; eIdx++) {
    const e = edges[eIdx];
    const pad = e.halfWidth + 4.0;
    const c0 = Math.max(0, Math.floor((e.bbox.minX - pad) / cellSize));
    const c1 = Math.min(cols - 1, Math.floor((e.bbox.maxX + pad) / cellSize));
    const r0 = Math.max(0, Math.floor((e.bbox.minY - pad) / cellSize));
    const r1 = Math.min(rows - 1, Math.floor((e.bbox.maxY + pad) / cellSize));
    for (let r = r0; r <= r1; r++) {
      const rowOff = r * cols;
      for (let c = c0; c <= c1; c++) {
        let bucket = cells[rowOff + c];
        if (!bucket) {
          bucket = [];
          cells[rowOff + c] = bucket;
        }
        bucket.push(eIdx);
      }
    }
  }

  return { cellSize, cols, rows, cells };
}

function classifyJunctionTurn(inDir, outDir) {
  const dot = inDir.dx * outDir.dx + inDir.dy * outDir.dy;
  if (dot <= -0.35) return null;
  if (dot > 0.82) return 'straight';
  // y-down coords: cross < 0 is left turn, cross > 0 is right turn
  const cross = inDir.dx * outDir.dy - inDir.dy * outDir.dx;
  return cross < 0 ? 'left' : 'right';
}

export class RoadGraph {
  constructor(data) {
    this.enabled = Boolean(data.enabled);
    this.worldWidth = data.worldWidth || 0;
    this.worldHeight = data.worldHeight || 0;
    this.numLevels = data.numLevels || 1;
    this.hasRoadHierarchy = Boolean(data.hasRoadHierarchy);
    this.maxSpeedLimit = data.maxSpeedLimit || DEFAULT_SPEED_LIMIT;
    this.nodes = data.nodes || [];
    this.edges = data.edges || [];
    this.edgeCount = this.edges.length;
    this.outgoing = data.outgoing || [];
    this.nodeOutEdges = data.nodeOutEdges || [];
    this.nodeInEdges = data.nodeInEdges || [];
    this.junctions = data.junctions || [];
    this.roundabouts = data.roundabouts || [];
    this._grid = buildSpatialGrid(this.edges, this.worldWidth, this.worldHeight, SPATIAL_CELL_SIZE);
  }

  _collectNearbyEdges(x, y, radius) {
    const g = this._grid;
    const c0 = Math.max(0, Math.floor((x - radius) / g.cellSize));
    const c1 = Math.min(g.cols - 1, Math.floor((x + radius) / g.cellSize));
    const r0 = Math.max(0, Math.floor((y - radius) / g.cellSize));
    const r1 = Math.min(g.rows - 1, Math.floor((y + radius) / g.cellSize));
    const seen = new Set();
    const out = [];
    for (let r = r0; r <= r1; r++) {
      const rowOff = r * g.cols;
      for (let c = c0; c <= c1; c++) {
        const bucket = g.cells[rowOff + c];
        if (!bucket) continue;
        for (let k = 0; k < bucket.length; k++) {
          const eid = bucket[k];
          if (!seen.has(eid)) {
            seen.add(eid);
            out.push(eid);
          }
        }
      }
    }
    return out;
  }

  projectPointOnEdge(edgeId, x, y) {
    const edge = this.edges[edgeId];
    if (!edge) return null;
    const p = projectOntoEdgeObject(edge, x, y);
    return {
      s: p.s,
      dist: p.dist,
      projX: p.projX,
      projY: p.projY,
      dx: p.dx,
      dy: p.dy,
    };
  }

  getEdgePointAtS(edgeId, s) {
    const edge = this.edges[edgeId];
    if (!edge) return null;
    const pts = edge.points;
    const n = pts.length;
    if (n === 0) return { x: 0, y: 0, dx: 1, dy: 0, level: edge.level };
    const targetS = Math.max(0, Math.min(edge.length, s));
    if (targetS <= 0 || n === 1) {
      const p0 = pts[0];
      const lv = edge.fromLevel !== edge.toLevel ? (p0.uElev >= 0.5 ? 1 : 0) : edge.level;
      return { x: p0.x, y: p0.y, dx: p0.dx, dy: p0.dy, level: lv };
    }
    if (targetS >= edge.length) {
      const pe = pts[n - 1];
      const lv = edge.fromLevel !== edge.toLevel ? (pe.uElev >= 0.5 ? 1 : 0) : edge.level;
      return { x: pe.x, y: pe.y, dx: pe.dx, dy: pe.dy, level: lv };
    }

    for (let i = 0; i < n - 1; i++) {
      const a = pts[i];
      const b = pts[i + 1];
      if (targetS <= b.s + 1e-9) {
        const segLen = b.s - a.s;
        const t = segLen > 1e-6 ? Math.max(0, Math.min(1, (targetS - a.s) / segLen)) : 0;
        const x = a.x + (b.x - a.x) * t;
        const y = a.y + (b.y - a.y) * t;
        let dx = b.x - a.x;
        let dy = b.y - a.y;
        const len = Math.hypot(dx, dy);
        if (len > 1e-6) {
          dx /= len;
          dy /= len;
        } else {
          dx = a.dx;
          dy = a.dy;
        }
        const uElev = a.uElev + (b.uElev - a.uElev) * t;
        const level = edge.fromLevel !== edge.toLevel ? (uElev >= 0.5 ? 1 : 0) : edge.level;
        return { x, y, dx, dy, level };
      }
    }

    const pe = pts[n - 1];
    const lv = edge.fromLevel !== edge.toLevel ? (pe.uElev >= 0.5 ? 1 : 0) : edge.level;
    return { x: pe.x, y: pe.y, dx: pe.dx, dy: pe.dy, level: lv };
  }

  findCandidateEdgesForPoint(x, y, level = 0, maxRadius = 26) {
    const lv = level > 0 && this.numLevels > 1 ? 1 : 0;
    const candidates = this._collectNearbyEdges(x, y, maxRadius);
    const results = [];
    for (let i = 0; i < candidates.length; i++) {
      const eid = candidates[i];
      const edge = this.edges[eid];
      if (edge.kind !== 'ramp' && edge.level !== lv) continue;
      if (edge.kind === 'ramp' && edge.fromLevel !== lv && edge.toLevel !== lv) continue;
      const proj = projectOntoEdgeObject(edge, x, y);
      if (proj.dist > maxRadius) continue;
      if (!edgeMatchesLevel(edge, lv, proj.uElev)) continue;
      // Signed lateral offset using y-down right-hand normal (-dy, dx)
      const lateral = (x - proj.projX) * (-proj.dy) + (y - proj.projY) * proj.dx;
      const alongGap = Math.sqrt(Math.max(0, proj.dist * proj.dist - lateral * lateral));
      let sideDist;
      let onSide;
      if (edge.isOneWay || !edge.isTwoWay) {
        sideDist = Math.max(0, proj.dist - edge.halfWidth);
        onSide = proj.dist <= edge.halfWidth + 2.0 && alongGap <= 2.5;
      } else {
        // Two-way road: legal right-hand carriageway is lateral ∈ [0, edge.halfWidth]
        const latGap = lateral < 0 ? -lateral : (lateral > edge.halfWidth ? lateral - edge.halfWidth : 0);
        sideDist = Math.hypot(alongGap, latGap);
        onSide = lateral >= -0.35 && lateral <= edge.halfWidth + 2.0 && alongGap <= 2.5;
      }
      results.push({ edgeId: eid, s: proj.s, dist: proj.dist, lateral, sideDist, onSide });
    }
    results.sort((a, b) => (a.sideDist - b.sideDist) || (a.dist - b.dist));
    return results;
  }

  matchPose(x, y, theta, level = 0, opts = {}) {
    if (this.edges.length === 0) return null;
    const lv = level > 0 && this.numLevels > 1 ? 1 : 0;
    const minDirDot = opts.minDirDot !== undefined ? opts.minDirDot : 0.35;
    const searchRadius = opts.maxRadius !== undefined ? opts.maxRadius : 24;
    const hx = Math.cos(theta);
    const hy = Math.sin(theta);

    const candidates = this._collectNearbyEdges(x, y, searchRadius);
    let best = null;
    let bestScore = Infinity;

    for (let i = 0; i < candidates.length; i++) {
      const eid = candidates[i];
      const edge = this.edges[eid];
      if (edge.kind !== 'ramp' && edge.level !== lv) continue;
      if (edge.kind === 'ramp' && edge.fromLevel !== lv && edge.toLevel !== lv) continue;

      const proj = projectOntoEdgeObject(edge, x, y);
      const maxAllowedDist = opts.maxDist !== undefined ? opts.maxDist : Math.max(edge.halfWidth + 6.0, 8.0);
      if (proj.dist > maxAllowedDist) continue;
      if (!edgeMatchesLevel(edge, lv, proj.uElev)) continue;

      const dirDot = hx * proj.dx + hy * proj.dy;
      if (dirDot < minDirDot) continue;

      // Signed lateral offset: + = right of edge tangent in y-down coords (-dy, dx)
      const lateral = (x - proj.projX) * (-proj.dy) + (y - proj.projY) * proj.dx;
      // Primary metric: distance to edge centerline; tie-break by heading alignment
      let score = proj.dist - dirDot * 0.05;
      if (edge.isTwoWay && !edge.isOneWay && lateral < -0.5) {
        score += 2.0;
      }
      if (score < bestScore) {
        bestScore = score;
        best = {
          edgeId: eid,
          s: proj.s,
          dist: proj.dist,
          lateral,
          dirDot,
        };
      }
    }

    return best;
  }

  serialize() {
    return {
      enabled: this.enabled,
      worldWidth: this.worldWidth,
      worldHeight: this.worldHeight,
      numLevels: this.numLevels,
      hasRoadHierarchy: this.hasRoadHierarchy,
      maxSpeedLimit: this.maxSpeedLimit,
      edgeCount: this.edgeCount,
      nodes: this.nodes.map((n) => ({
        id: n.id,
        x: n.x,
        y: n.y,
        level: n.level,
        kind: n.kind,
        junctionIdx: n.junctionIdx,
        roundaboutIdx: n.roundaboutIdx,
        boxRadius: n.boxRadius,
      })),
      edges: this.edges.map((e) => ({
        id: e.id,
        fromNode: e.fromNode,
        toNode: e.toNode,
        level: e.level,
        fromLevel: e.fromLevel,
        toLevel: e.toLevel,
        points: e.points.map((p) => ({
          x: p.x,
          y: p.y,
          s: p.s,
          dx: p.dx,
          dy: p.dy,
          uElev: p.uElev,
        })),
        length: e.length,
        width: e.width,
        halfWidth: e.halfWidth,
        isOneWay: e.isOneWay,
        isTwoWay: e.isTwoWay,
        lanesPerDir: e.lanesPerDir,
        roadClass: e.roadClass,
        speedLimit: e.speedLimit,
        freeTime: e.freeTime,
        signalDelaySec: e.signalDelaySec,
        kind: e.kind,
        junctionFromIdx: e.junctionFromIdx,
        junctionToIdx: e.junctionToIdx,
        inLegIdx: e.inLegIdx,
        outLegIdx: e.outLegIdx,
        roundaboutIdx: e.roundaboutIdx,
        bbox: {
          minX: e.bbox.minX,
          maxX: e.bbox.maxX,
          minY: e.bbox.minY,
          maxY: e.bbox.maxY,
        },
      })),
      outgoing: this.outgoing.map((list) =>
        list.map((t) => ({
          toEdge: t.toEdge,
          turnType: t.turnType,
          turnPenaltySec: t.turnPenaltySec,
          junctionIdx: t.junctionIdx,
          roundaboutIdx: t.roundaboutIdx,
          inLegIdx: t.inLegIdx,
          outLegIdx: t.outLegIdx,
        }))
      ),
      nodeOutEdges: this.nodeOutEdges.map((arr) => arr.slice()),
      nodeInEdges: this.nodeInEdges.map((arr) => arr.slice()),
      junctions: this.junctions.map((j) => ({
        x: j.x,
        y: j.y,
        level: j.level,
        boxRadius: j.boxRadius,
        legs: (j.legs || []).map((l) => ({ ...l })),
      })),
      roundabouts: this.roundabouts.map((rb) => ({
        x: rb.x,
        y: rb.y,
        level: rb.level,
        islandRadius: rb.islandRadius,
        outerRadius: rb.outerRadius,
      })),
    };
  }

  static fromSerialized(data) {
    return new RoadGraph(data);
  }
}

export function buildRoadGraph(scenario, _costmap = null) {
  const worldWidth = scenario.worldWidth || 0;
  const worldHeight = scenario.worldHeight || 0;
  const numLevels = scenario.numLevels || 1;
  const hasRoadHierarchy = Boolean(scenario.enableRoadHierarchy);
  const rawLanes = scenario.lanes || [];
  const rawJunctions = scenario.junctions || [];
  const rawRoundabouts = scenario.roundabouts || [];
  const rawRamps = scenario.ramps || [];
  const rawLights = scenario.trafficLights || [];

  const junctions = rawJunctions.map((j) => ({
    x: j.x,
    y: j.y,
    level: j.level || 0,
    boxRadius: j.boxRadius || 10.0,
    legs: (j.legs || []).map((l) => ({ ...l })),
  }));

  const roundabouts = rawRoundabouts.map((rb) => ({
    x: rb.x,
    y: rb.y,
    level: rb.level || 0,
    islandRadius: rb.islandRadius,
    outerRadius: rb.outerRadius,
  }));

  // Determine which junctions are signalized
  const junctionSignalized = new Uint8Array(junctions.length);
  for (let li = 0; li < rawLights.length; li++) {
    const tl = rawLights[li];
    const tlLevel = tl.level || 0;
    for (let ji = 0; ji < junctions.length; ji++) {
      const j = junctions[ji];
      if (j.level !== tlLevel) continue;
      if (Math.hypot(tl.x - j.x, tl.y - j.y) <= SIGNAL_MATCH_DIST) {
        junctionSignalized[ji] = 1;
      }
    }
  }

  const nodes = [];
  const addNode = (x, y, level, kind, opts = {}) => {
    const id = nodes.length;
    nodes.push({
      id,
      x,
      y,
      level,
      kind,
      junctionIdx: opts.junctionIdx !== undefined ? opts.junctionIdx : -1,
      roundaboutIdx: opts.roundaboutIdx !== undefined ? opts.roundaboutIdx : -1,
      boxRadius: opts.boxRadius !== undefined ? opts.boxRadius : 0,
    });
    return id;
  };

  // Create junction nodes up front
  const junctionNodeIds = new Array(junctions.length);
  for (let ji = 0; ji < junctions.length; ji++) {
    const j = junctions[ji];
    junctionNodeIds[ji] = addNode(j.x, j.y, j.level, 'junction', {
      junctionIdx: ji,
      boxRadius: j.boxRadius,
    });
  }

  const edges = [];
  const speedLimitFor = (roadClass, laneSpeedLimit) => {
    if (!hasRoadHierarchy) return DEFAULT_SPEED_LIMIT;
    return laneSpeedLimit || ROAD_CLASS_META[roadClass]?.speedLimit || DEFAULT_SPEED_LIMIT;
  };

  const makeEdge = (opts) => {
    const fromLevel = opts.fromLevel !== undefined ? opts.fromLevel : opts.level;
    const toLevel = opts.toLevel !== undefined ? opts.toLevel : opts.level;
    const meta = computeEdgeMeta(opts.rawPts, fromLevel, toLevel);
    const width = opts.width;
    const roadClass = opts.roadClass || ROAD_CLASS.NONE;
    const speedLimit = speedLimitFor(roadClass, opts.speedLimit);
    const freeTime = Math.max(0.1, meta.length / speedLimit);
    const edge = {
      id: edges.length,
      fromNode: opts.fromNode !== undefined ? opts.fromNode : -1,
      toNode: opts.toNode !== undefined ? opts.toNode : -1,
      level: opts.level,
      fromLevel,
      toLevel,
      points: meta.points,
      length: meta.length,
      width,
      halfWidth: width * 0.5,
      isOneWay: Boolean(opts.isOneWay),
      isTwoWay: !opts.isOneWay,
      lanesPerDir: opts.lanesPerDir || 1,
      roadClass,
      speedLimit,
      freeTime,
      signalDelaySec: 0,
      kind: opts.kind || 'road',
      junctionFromIdx: opts.junctionFromIdx !== undefined ? opts.junctionFromIdx : -1,
      junctionToIdx: opts.junctionToIdx !== undefined ? opts.junctionToIdx : -1,
      inLegIdx: opts.inLegIdx !== undefined ? opts.inLegIdx : -1,
      outLegIdx: opts.outLegIdx !== undefined ? opts.outLegIdx : -1,
      roundaboutIdx: opts.roundaboutIdx !== undefined ? opts.roundaboutIdx : -1,
      bbox: meta.bbox,
      _closedLoop: Boolean(opts.closed),
    };
    edges.push(edge);
    return edge;
  };

  // 1. Collect and merge raw lane segments
  const oneWaySegs = [];
  const twoWaySegs = [];
  for (let i = 0; i < rawLanes.length; i++) {
    const lane = rawLanes[i];
    const dx = lane.x2 - lane.x1;
    const dy = lane.y2 - lane.y1;
    const len = Math.hypot(dx, dy);
    if (len < 0.5) continue;
    const isOneWay = Boolean(lane.isOneWay) || lane.isTwoWay === false;
    const seg = {
      x1: lane.x1,
      y1: lane.y1,
      x2: lane.x2,
      y2: lane.y2,
      dirX: dx / len,
      dirY: dy / len,
      width: lane.width || 11.4,
      isOneWay,
      lanesPerDir: lane.lanesPerDir || 1,
      roadClass: lane.roadClass || ROAD_CLASS.NONE,
      level: lane.level || 0,
      speedLimit: lane.speedLimit || 0,
    };
    if (isOneWay) oneWaySegs.push(seg);
    else twoWaySegs.push(seg);
  }

  const mergedOneWay = mergeOneWaySegments(oneWaySegs);
  const mergedTwoWay = mergeOneWaySegments(twoWaySegs);

  for (let i = 0; i < mergedOneWay.length; i++) {
    const m = mergedOneWay[i];
    makeEdge({
      rawPts: m.rawPts,
      level: m.level,
      width: m.width,
      isOneWay: true,
      lanesPerDir: m.lanesPerDir,
      roadClass: m.roadClass,
      speedLimit: m.speedLimit,
      kind: 'road',
      closed: m.closed,
    });
  }

  for (let i = 0; i < mergedTwoWay.length; i++) {
    const m = mergedTwoWay[i];
    // Forward directed edge sharing full road width
    makeEdge({
      rawPts: m.rawPts,
      level: m.level,
      width: m.width,
      isOneWay: false,
      lanesPerDir: m.lanesPerDir,
      roadClass: m.roadClass,
      speedLimit: m.speedLimit,
      kind: 'road',
    });
    // Reverse directed edge sharing the exact same centerline geometry reversed
    makeEdge({
      rawPts: reverseRawPoints(m.rawPts),
      level: m.level,
      width: m.width,
      isOneWay: false,
      lanesPerDir: m.lanesPerDir,
      roadClass: m.roadClass,
      speedLimit: m.speedLimit,
      kind: 'road',
    });
  }

  // 2. Roundabouts: capture radial arms, create CCW curved ring edges
  const baseRoadEdgeCount = edges.length;
  for (let rIdx = 0; rIdx < roundabouts.length; rIdx++) {
    const rb = roundabouts[rIdx];
    const captureR = rb.outerRadius + ATTACH_PAD;
    const captureR2 = captureR * captureR;
    const arms = []; // { angle, inEdges: [], outEdges: [] }

    const getOrAddArm = (angle) => {
      for (let i = 0; i < arms.length; i++) {
        if (Math.abs(normalizeAngle(arms[i].angle - angle)) < 0.12) {
          return arms[i];
        }
      }
      const arm = { angle, inEdges: [], outEdges: [], nodeId: -1 };
      arms.push(arm);
      return arm;
    };

    for (let eIdx = 0; eIdx < baseRoadEdgeCount; eIdx++) {
      const e = edges[eIdx];
      if (e.level !== rb.level || e._closedLoop) continue;
      const pEnd = e.points[e.points.length - 1];
      const dEnd2 = (pEnd.x - rb.x) ** 2 + (pEnd.y - rb.y) ** 2;
      if (dEnd2 <= captureR2) {
        const endTan = getEdgeEndTangent(e);
        const toCenterX = rb.x - pEnd.x;
        const toCenterY = rb.y - pEnd.y;
        if (endTan.dx * toCenterX + endTan.dy * toCenterY > 0) {
          const angle = Math.atan2(pEnd.y - rb.y, pEnd.x - rb.x);
          getOrAddArm(angle).inEdges.push(eIdx);
        }
      }
      const pStart = e.points[0];
      const dStart2 = (pStart.x - rb.x) ** 2 + (pStart.y - rb.y) ** 2;
      if (dStart2 <= captureR2) {
        const startTan = getEdgeStartTangent(e);
        const fromCenterX = pStart.x - rb.x;
        const fromCenterY = pStart.y - rb.y;
        if (startTan.dx * fromCenterX + startTan.dy * fromCenterY > 0) {
          const angle = Math.atan2(pStart.y - rb.y, pStart.x - rb.x);
          getOrAddArm(angle).outEdges.push(eIdx);
        }
      }
    }

    if (arms.length === 0) continue;

    // Sort arms by angle descending => CCW driving direction in y-down coordinates
    arms.sort((a, b) => b.angle - a.angle);
    const midR = (rb.islandRadius + rb.outerRadius) * 0.5;
    const ringWidth = rb.outerRadius - rb.islandRadius;

    for (let i = 0; i < arms.length; i++) {
      const arm = arms[i];
      arm.nodeId = addNode(
        rb.x + Math.cos(arm.angle) * midR,
        rb.y + Math.sin(arm.angle) * midR,
        rb.level,
        'roundabout',
        { roundaboutIdx: rIdx, boxRadius: ringWidth * 0.5 }
      );
      for (const eIdx of arm.inEdges) {
        edges[eIdx].toNode = arm.nodeId;
        edges[eIdx].roundaboutIdx = rIdx;
      }
      for (const eIdx of arm.outEdges) {
        edges[eIdx].fromNode = arm.nodeId;
        edges[eIdx].roundaboutIdx = rIdx;
      }
    }

    // Chain CCW arc edges between consecutive roundabout nodes (decreasing angle)
    for (let i = 0; i < arms.length; i++) {
      const a0 = arms[i];
      const a1 = arms[(i + 1) % arms.length];
      let endAngle = a1.angle;
      while (endAngle >= a0.angle) endAngle -= Math.PI * 2;
      const arcSpan = a0.angle - endAngle; // positive
      const arcLen = arcSpan * midR;
      const steps = Math.max(6, Math.ceil(arcLen / 2.5));
      const arcPts = [];
      for (let s = 0; s <= steps; s++) {
        const ang = a0.angle - (arcSpan * s) / steps;
        arcPts.push({
          x: rb.x + Math.cos(ang) * midR,
          y: rb.y + Math.sin(ang) * midR,
        });
      }
      makeEdge({
        rawPts: arcPts,
        fromNode: a0.nodeId,
        toNode: a1.nodeId,
        level: rb.level,
        width: ringWidth,
        isOneWay: true,
        lanesPerDir: 2,
        roadClass: ROAD_CLASS.COLLECTOR,
        kind: 'roundabout',
        roundaboutIdx: rIdx,
      });
    }
  }

  // 3. Attach remaining road endpoints to junctions (respecting leg allowIn/allowOut)
  const findMatchingJunction = (x, y, level, dirX, dirY, isIncoming) => {
    let bestJ = -1;
    let bestLeg = -1;
    let bestDist = Infinity;
    for (let ji = 0; ji < junctions.length; ji++) {
      const j = junctions[ji];
      if (j.level !== level) continue;
      const d = Math.hypot(x - j.x, y - j.y);
      if (d > j.boxRadius + ATTACH_PAD || d >= bestDist) continue;
      // Outward ray from junction center along the road leg
      const rayX = isIncoming ? -dirX : dirX;
      const rayY = isIncoming ? -dirY : dirY;
      let legIdx = -1;
      let bestDot = 0.55;
      for (let li = 0; li < j.legs.length; li++) {
        const leg = j.legs[li];
        if (isIncoming && leg.allowIn === false) continue;
        if (!isIncoming && leg.allowOut === false) continue;
        const dot = leg.dirX * rayX + leg.dirY * rayY;
        if (dot > bestDot) {
          bestDot = dot;
          legIdx = li;
        }
      }
      if (legIdx >= 0) {
        bestDist = d;
        bestJ = ji;
        bestLeg = legIdx;
      }
    }
    return bestJ >= 0 ? { junctionIdx: bestJ, legIdx: bestLeg } : null;
  };

  for (let eIdx = 0; eIdx < baseRoadEdgeCount; eIdx++) {
    const e = edges[eIdx];
    if (e._closedLoop) {
      // Closed loop seam node is only created later if no interior ramp splits break the loop
      continue;
    }

    if (e.toNode === -1) {
      const pEnd = e.points[e.points.length - 1];
      const tan = getEdgeEndTangent(e);
      const match = findMatchingJunction(pEnd.x, pEnd.y, e.level, tan.dx, tan.dy, true);
      if (match) {
        e.toNode = junctionNodeIds[match.junctionIdx];
        e.junctionToIdx = match.junctionIdx;
        e.inLegIdx = match.legIdx;
      }
    }

    if (e.fromNode === -1) {
      const pStart = e.points[0];
      const tan = getEdgeStartTangent(e);
      const match = findMatchingJunction(pStart.x, pStart.y, e.level, tan.dx, tan.dy, false);
      if (match) {
        e.fromNode = junctionNodeIds[match.junctionIdx];
        e.junctionFromIdx = match.junctionIdx;
        e.outLegIdx = match.legIdx;
      }
    }
  }

  // Assign endpoint nodes to remaining unattached road endpoints
  // (reusing nodes if two one-way edges meet cleanly at the same seam)
  const freeOneWayEnds = new Map();
  const findFreeOneWayNode = (x, y, level) => {
    const bx = Math.round(x * 0.5);
    const by = Math.round(y * 0.5);
    let bestId = -1;
    let bestDist = MERGE_DIST_TOL;
    for (let dx = -1; dx <= 1; dx++) {
      for (let dy = -1; dy <= 1; dy++) {
        const arr = freeOneWayEnds.get(`${level}:${bx + dx}:${by + dy}`);
        if (!arr) continue;
        for (let k = 0; k < arr.length; k++) {
          const item = arr[k];
          const d = Math.hypot(x - item.x, y - item.y);
          if (d < bestDist) {
            bestDist = d;
            bestId = item.id;
          }
        }
      }
    }
    return bestId;
  };
  const recordFreeOneWayNode = (id, x, y, level) => {
    const key = pointKey(x, y, level);
    let arr = freeOneWayEnds.get(key);
    if (!arr) {
      arr = [];
      freeOneWayEnds.set(key, arr);
    }
    arr.push({ id, x, y });
  };
  for (let eIdx = 0; eIdx < baseRoadEdgeCount; eIdx++) {
    const e = edges[eIdx];
    if (e._closedLoop) continue;
    if (e.fromNode === -1) {
      const p = e.points[0];
      let nid = e.isOneWay ? findFreeOneWayNode(p.x, p.y, e.level) : -1;
      if (nid === -1) {
        nid = addNode(p.x, p.y, e.level, 'endpoint');
        if (e.isOneWay) recordFreeOneWayNode(nid, p.x, p.y, e.level);
      }
      e.fromNode = nid;
    }
    if (e.toNode === -1) {
      const p = e.points[e.points.length - 1];
      let nid = e.isOneWay ? findFreeOneWayNode(p.x, p.y, e.level) : -1;
      if (nid === -1) {
        nid = addNode(p.x, p.y, e.level, 'endpoint');
        if (e.isOneWay) recordFreeOneWayNode(nid, p.x, p.y, e.level);
      }
      e.toNode = nid;
    }
  }

  // 4. Attach ramps & collect mainline splits
  const rampAttachments = [];
  const splitsByEdge = new Map();

  const findMainlineAttachment = (x, y, level, dirX, dirY) => {
    let bestEdge = -1;
    let bestProj = null;
    let bestDist = Infinity;
    for (let eIdx = 0; eIdx < baseRoadEdgeCount; eIdx++) {
      const e = edges[eIdx];
      if (e.kind !== 'road' || e.level !== level) continue;
      // Quick bbox pre-check
      const pad = e.halfWidth + RAMP_ATTACH_PAD;
      if (x < e.bbox.minX - pad || x > e.bbox.maxX + pad || y < e.bbox.minY - pad || y > e.bbox.maxY + pad) {
        continue;
      }
      const proj = projectOntoEdgeObject(e, x, y);
      if (proj.dist > e.halfWidth + RAMP_ATTACH_PAD) continue;
      const dot = dirX * proj.dx + dirY * proj.dy;
      if (dot <= RAMP_DIR_DOT) continue;
      if (proj.dist < bestDist) {
        bestDist = proj.dist;
        bestEdge = eIdx;
        bestProj = proj;
      }
    }
    return bestEdge >= 0 ? { edgeId: bestEdge, proj: bestProj } : null;
  };

  for (let ri = 0; ri < rawRamps.length; ri++) {
    const ramp = rawRamps[ri];
    const srcPts = ramp._pts || ramp.centerline;
    if (!srcPts || srcPts.length < 2) continue;

    const fromLevel = ramp.fromLevel;
    const toLevel = ramp.toLevel;
    const rampPts = srcPts.map((p) => ({
      x: p.x,
      y: p.y,
      uElev: p.uElev !== undefined ? p.uElev : (fromLevel === 0 ? p.u : 1 - p.u),
    }));
    const pStart = rampPts[0];
    const pEnd = rampPts[rampPts.length - 1];
    const sTan = (() => {
      const dx = rampPts[1].x - pStart.x;
      const dy = rampPts[1].y - pStart.y;
      const len = Math.hypot(dx, dy) || 1;
      return { dx: dx / len, dy: dy / len };
    })();
    const eTan = (() => {
      const prev = rampPts[rampPts.length - 2];
      const dx = pEnd.x - prev.x;
      const dy = pEnd.y - prev.y;
      const len = Math.hypot(dx, dy) || 1;
      return { dx: dx / len, dy: dy / len };
    })();

    const resolveEnd = (pt, level, tan, isIncomingToMainline) => {
      // Diamond ramps land directly at a ground junction center
      const jMatch = findMatchingJunction(pt.x, pt.y, level, tan.dx, tan.dy, !isIncomingToMainline);
      if (jMatch) {
        return {
          type: 'junction',
          nodeId: junctionNodeIds[jMatch.junctionIdx],
          junctionIdx: jMatch.junctionIdx,
          legIdx: jMatch.legIdx,
        };
      }
      // Otherwise snap alongside a matching-direction mainline edge
      const mMatch = findMainlineAttachment(pt.x, pt.y, level, tan.dx, tan.dy);
      if (mMatch) {
        return {
          type: 'mainline',
          edgeId: mMatch.edgeId,
          s: mMatch.proj.s,
          projX: mMatch.proj.projX,
          projY: mMatch.proj.projY,
          level,
        };
      }
      return {
        type: 'free',
        nodeId: addNode(pt.x, pt.y, level, 'endpoint'),
      };
    };

    const startAttach = resolveEnd(pStart, fromLevel, sTan, false);
    const endAttach = resolveEnd(pEnd, toLevel, eTan, true);

    const info = {
      ramp,
      rampPts,
      fromLevel,
      toLevel,
      startAttach,
      endAttach,
      startNodeId: startAttach.nodeId !== undefined ? startAttach.nodeId : -1,
      endNodeId: endAttach.nodeId !== undefined ? endAttach.nodeId : -1,
    };
    rampAttachments.push(info);

    if (startAttach.type === 'mainline') {
      if (!splitsByEdge.has(startAttach.edgeId)) splitsByEdge.set(startAttach.edgeId, []);
      splitsByEdge.get(startAttach.edgeId).push({
        s: startAttach.s,
        projX: startAttach.projX,
        projY: startAttach.projY,
        level: startAttach.level,
        assign: (nid) => { info.startNodeId = nid; },
      });
    }
    if (endAttach.type === 'mainline') {
      if (!splitsByEdge.has(endAttach.edgeId)) splitsByEdge.set(endAttach.edgeId, []);
      splitsByEdge.get(endAttach.edgeId).push({
        s: endAttach.s,
        projX: endAttach.projX,
        projY: endAttach.projY,
        level: endAttach.level,
        assign: (nid) => { info.endNodeId = nid; },
      });
    }
  }

  // Execute mainline splits cleanly (sorted by s ascending per edge)
  const finalEdges = [];
  const pushFinal = (edgeObj) => {
    edgeObj.id = finalEdges.length;
    delete edgeObj._closedLoop;
    finalEdges.push(edgeObj);
    return edgeObj;
  };

  for (let eIdx = 0; eIdx < edges.length; eIdx++) {
    const e = edges[eIdx];
    const reqs = splitsByEdge.get(eIdx);
    if (!reqs || reqs.length === 0) {
      if (e._closedLoop && e.fromNode === -1) {
        const p0 = e.points[0];
        const seamId = addNode(p0.x, p0.y, e.level, 'endpoint');
        e.fromNode = seamId;
        e.toNode = seamId;
      }
      pushFinal(e);
      continue;
    }

    reqs.sort((a, b) => a.s - b.s);
    const interiorStations = []; // { s, nodeId }

    for (let k = 0; k < reqs.length; k++) {
      const r = reqs[k];
      if (!e._closedLoop && r.s <= MIN_SPLIT_FRAC * e.length) {
        r.assign(e.fromNode);
        continue;
      }
      if (!e._closedLoop && r.s >= MAX_SPLIT_FRAC * e.length) {
        r.assign(e.toNode);
        continue;
      }
      const prev = interiorStations.length > 0 ? interiorStations[interiorStations.length - 1] : null;
      if (prev && Math.abs(r.s - prev.s) < SPLIT_MERGE_DIST) {
        r.assign(prev.nodeId);
        continue;
      }
      const nid = addNode(r.projX, r.projY, r.level, 'ramp_split');
      r.assign(nid);
      interiorStations.push({ s: r.s, nodeId: nid });
    }

    if (interiorStations.length === 0) {
      if (e._closedLoop && e.fromNode === -1) {
        const p0 = e.points[0];
        const seamId = addNode(p0.x, p0.y, e.level, 'endpoint');
        e.fromNode = seamId;
        e.toNode = seamId;
      }
      pushFinal(e);
      continue;
    }

    const buildSubEdge = (rawPts, fromNode, toNode, isFirst, isLast) => {
      const meta = computeEdgeMeta(rawPts, e.fromLevel, e.toLevel);
      const speedLimit = e.speedLimit;
      return {
        id: -1,
        fromNode,
        toNode,
        level: e.level,
        fromLevel: e.fromLevel,
        toLevel: e.toLevel,
        points: meta.points,
        length: meta.length,
        width: e.width,
        halfWidth: e.halfWidth,
        isOneWay: e.isOneWay,
        isTwoWay: e.isTwoWay,
        lanesPerDir: e.lanesPerDir,
        roadClass: e.roadClass,
        speedLimit,
        freeTime: Math.max(0.1, meta.length / speedLimit),
        signalDelaySec: 0,
        kind: e.kind,
        junctionFromIdx: isFirst ? e.junctionFromIdx : -1,
        junctionToIdx: isLast ? e.junctionToIdx : -1,
        inLegIdx: isLast ? e.inLegIdx : -1,
        outLegIdx: isFirst ? e.outLegIdx : -1,
        roundaboutIdx: (isFirst || isLast) ? e.roundaboutIdx : -1,
        bbox: meta.bbox,
      };
    };

    if (e._closedLoop) {
      // Split closed loop cleanly into a cycle of open edges between interiorStations
      const m = interiorStations.length;
      for (let i = 0; i < m; i++) {
        const curSt = interiorStations[i];
        const nxtSt = interiorStations[(i + 1) % m];
        let subPts;
        if (i < m - 1) {
          subPts = slicePolylineByS(e, curSt.s, nxtSt.s);
        } else {
          const tail = slicePolylineByS(e, curSt.s, e.length);
          const head = slicePolylineByS(e, 0, nxtSt.s);
          subPts = [...tail, ...head.slice(1)];
        }
        pushFinal(buildSubEdge(subPts, curSt.nodeId, nxtSt.nodeId, false, false));
      }
    } else {
      let curS = 0;
      let curNode = e.fromNode;
      for (let i = 0; i < interiorStations.length; i++) {
        const st = interiorStations[i];
        const subPts = slicePolylineByS(e, curS, st.s);
        pushFinal(buildSubEdge(subPts, curNode, st.nodeId, i === 0, false));
        curS = st.s;
        curNode = st.nodeId;
      }
      const tailPts = slicePolylineByS(e, curS, e.length);
      pushFinal(buildSubEdge(tailPts, curNode, e.toNode, false, true));
    }
  }

  // Append ramp edges to finalEdges
  for (let i = 0; i < rampAttachments.length; i++) {
    const info = rampAttachments[i];
    const ramp = info.ramp;
    const roadClass = ramp.roadClass || ROAD_CLASS.RAMP;
    const width = ramp.width || 6.2;
    const meta = computeEdgeMeta(info.rampPts, info.fromLevel, info.toLevel);
    const speedLimit = speedLimitFor(roadClass, ramp.speedLimit);
    finalEdges.push({
      id: finalEdges.length,
      fromNode: info.startNodeId,
      toNode: info.endNodeId,
      level: info.fromLevel,
      fromLevel: info.fromLevel,
      toLevel: info.toLevel,
      points: meta.points,
      length: meta.length,
      width,
      halfWidth: width * 0.5,
      isOneWay: true,
      isTwoWay: false,
      lanesPerDir: ramp.lanesPerDir || 1,
      roadClass,
      speedLimit,
      freeTime: Math.max(0.1, meta.length / speedLimit),
      signalDelaySec: 0,
      kind: 'ramp',
      junctionFromIdx: info.startAttach.type === 'junction' ? info.startAttach.junctionIdx : -1,
      junctionToIdx: info.endAttach.type === 'junction' ? info.endAttach.junctionIdx : -1,
      inLegIdx: info.endAttach.type === 'junction' ? info.endAttach.legIdx : -1,
      outLegIdx: info.startAttach.type === 'junction' ? info.startAttach.legIdx : -1,
      roundaboutIdx: -1,
      bbox: meta.bbox,
    });
  }

  // 5. Signal delays & maxSpeedLimit
  let maxSpeedLimit = 0;
  for (let i = 0; i < finalEdges.length; i++) {
    const e = finalEdges[i];
    if (e.junctionToIdx >= 0 && junctionSignalized[e.junctionToIdx]) {
      e.signalDelaySec = SIGNAL_DELAY_SEC;
    }
    if (e.speedLimit > maxSpeedLimit) {
      maxSpeedLimit = e.speedLimit;
    }
  }
  if (maxSpeedLimit <= 0) maxSpeedLimit = DEFAULT_SPEED_LIMIT;

  // 6. Build nodeOutEdges / nodeInEdges & outgoing turn table
  const nodeOutEdges = Array.from({ length: nodes.length }, () => []);
  const nodeInEdges = Array.from({ length: nodes.length }, () => []);
  for (let i = 0; i < finalEdges.length; i++) {
    const e = finalEdges[i];
    if (e.fromNode >= 0) nodeOutEdges[e.fromNode].push(i);
    if (e.toNode >= 0) nodeInEdges[e.toNode].push(i);
  }

  const outgoing = Array.from({ length: finalEdges.length }, () => []);
  let totalTurns = 0;

  for (let ni = 0; ni < nodes.length; ni++) {
    const node = nodes[ni];
    const ins = nodeInEdges[ni];
    const outs = nodeOutEdges[ni];
    if (ins.length === 0 || outs.length === 0) continue;

    for (let ii = 0; ii < ins.length; ii++) {
      const inId = ins[ii];
      const inEdge = finalEdges[inId];
      const inDir = getEdgeEndTangent(inEdge);

      for (let oi = 0; oi < outs.length; oi++) {
        const outId = outs[oi];
        if (inId === outId) continue;
        const outEdge = finalEdges[outId];
        const outDir = getEdgeStartTangent(outEdge);

        if (node.kind === 'junction') {
          let turnType = classifyJunctionTurn(inDir, outDir);
          if (!turnType) {
            const dot = inDir.dx * outDir.dx + inDir.dy * outDir.dy;
            const sameLeg = inEdge.inLegIdx >= 0 && inEdge.inLegIdx === outEdge.outLegIdx;
            const jObj = junctions[node.junctionIdx];
            const outLegObj = jObj && jObj.legs ? jObj.legs[outEdge.outLegIdx] : null;
            const allowOut = !outLegObj || outLegObj.allowOut !== false;
            if (inEdge.isTwoWay && outEdge.isTwoWay && sameLeg && dot <= -0.85 && allowOut) {
              turnType = 'uturn';
            }
          }
          if (!turnType) continue;
          outgoing[inId].push({
            toEdge: outId,
            turnType,
            turnPenaltySec: TURN_PENALTY_SEC[turnType],
            junctionIdx: node.junctionIdx,
            roundaboutIdx: -1,
            inLegIdx: inEdge.inLegIdx,
            outLegIdx: outEdge.outLegIdx,
          });
          totalTurns++;
        } else if (node.kind === 'roundabout') {
          let turnType = null;
          if (inEdge.kind === 'roundabout' && outEdge.kind === 'roundabout') {
            turnType = 'roundabout_loop';
          } else if (inEdge.kind !== 'roundabout' && outEdge.kind === 'roundabout') {
            turnType = 'roundabout_enter';
          } else if (inEdge.kind === 'roundabout' && outEdge.kind !== 'roundabout') {
            turnType = 'roundabout_exit';
          }
          if (!turnType) continue;
          outgoing[inId].push({
            toEdge: outId,
            turnType,
            turnPenaltySec: TURN_PENALTY_SEC[turnType],
            junctionIdx: -1,
            roundaboutIdx: node.roundaboutIdx,
            inLegIdx: -1,
            outLegIdx: -1,
          });
          totalTurns++;
        } else if (node.kind === 'ramp_split') {
          let turnType = null;
          let penalty = 0;
          if (inEdge.kind !== 'ramp' && outEdge.kind === 'ramp') {
            turnType = 'ramp_enter';
            penalty = TURN_PENALTY_SEC.ramp_enter;
          } else if (inEdge.kind === 'ramp' && outEdge.kind !== 'ramp') {
            turnType = 'ramp_exit';
            penalty = TURN_PENALTY_SEC.ramp_exit;
          } else if (inEdge.kind !== 'ramp' && outEdge.kind !== 'ramp') {
            const dot = inDir.dx * outDir.dx + inDir.dy * outDir.dy;
            if (dot <= 0.35) continue;
            turnType = 'straight';
            penalty = 0;
          } else {
            const dot = inDir.dx * outDir.dx + inDir.dy * outDir.dy;
            if (dot <= 0.35) continue;
            turnType = 'ramp_enter';
            penalty = 0;
          }
          outgoing[inId].push({
            toEdge: outId,
            turnType,
            turnPenaltySec: penalty,
            junctionIdx: -1,
            roundaboutIdx: -1,
            inLegIdx: -1,
            outLegIdx: -1,
          });
          totalTurns++;
        } else if (node.kind === 'endpoint') {
          // One-way seam continuation (e.g. width/class change between consecutive segments)
          if (inEdge.isOneWay && outEdge.isOneWay) {
            const dot = inDir.dx * outDir.dx + inDir.dy * outDir.dy;
            if (dot > 0.5) {
              outgoing[inId].push({
                toEdge: outId,
                turnType: 'straight',
                turnPenaltySec: 0,
                junctionIdx: -1,
                roundaboutIdx: -1,
                inLegIdx: -1,
                outLegIdx: -1,
              });
            }
          }
        }
      }
    }
  }

  const enabled = finalEdges.length >= 4 && totalTurns > 0;

  return new RoadGraph({
    enabled,
    worldWidth,
    worldHeight,
    numLevels,
    hasRoadHierarchy,
    maxSpeedLimit,
    nodes,
    edges: finalEdges,
    outgoing,
    nodeOutEdges,
    nodeInEdges,
    junctions,
    roundabouts,
  });
}
