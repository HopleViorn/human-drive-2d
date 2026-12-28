import { clamp } from '../core/math.js';

export const OUTSIDE_PENALTY = 28.0;

const WINDOW_TARGET_LEN = 90.0;
const MAX_WINDOW_EDGES = 10;
const BBOX_BUFFER_M = 8.0;
const EDGE_BBOX_PAD_M = 2.5;
const EDGE_MASK_PAD_M = 1.5;
const JUNCTION_MASK_PAD_M = 2.2;
const ROUNDABOUT_INNER_PAD_M = 0.5;
const ROUNDABOUT_OUTER_PAD_M = 2.0;
const SEED_ALONG_TOL_M = 3.5;
const SEED_FALLBACK_RADIUS_M = 5.5;
const SEED_ALONG_GRAD_SLOPE = 0.15;

const DIRS_DX = new Int8Array([1, -1, 0, 0, 1, 1, -1, -1]);
const DIRS_DY = new Int8Array([0, 0, 1, -1, 1, -1, 1, -1]);
const DIRS_COST = new Float32Array([1.0, 1.0, 1.0, 1.0, Math.SQRT2, Math.SQRT2, Math.SQRT2, Math.SQRT2]);
const DIRS_INV_LEN = new Float32Array([1.0, 1.0, 1.0, 1.0, Math.SQRT1_2, Math.SQRT1_2, Math.SQRT1_2, Math.SQRT1_2]);

class MinHeap {
  constructor() {
    this.nodes = [];
    this.costs = [];
    this.lastCost = 0;
  }

  get size() {
    return this.nodes.length;
  }

  clear() {
    this.nodes.length = 0;
    this.costs.length = 0;
    this.lastCost = 0;
  }

  push(node, cost) {
    const nodes = this.nodes;
    const costs = this.costs;
    let i = nodes.length;
    nodes.push(node);
    costs.push(cost);
    while (i > 0) {
      const p = (i - 1) >> 1;
      if (costs[p] <= cost) break;
      nodes[i] = nodes[p];
      costs[i] = costs[p];
      i = p;
    }
    nodes[i] = node;
    costs[i] = cost;
  }

  pop() {
    const nodes = this.nodes;
    const costs = this.costs;
    const n = nodes.length;
    if (n === 0) return -1;
    const topNode = nodes[0];
    this.lastCost = costs[0];
    const lastNode = nodes.pop();
    const lastCost = costs.pop();
    if (n > 1) {
      let i = 0;
      const len = n - 1;
      while (true) {
        const l = (i << 1) + 1;
        const r = l + 1;
        let smallest = i;
        let sCost = lastCost;
        if (l < len && costs[l] < sCost) {
          smallest = l;
          sCost = costs[l];
        }
        if (r < len && costs[r] < sCost) {
          smallest = r;
          sCost = costs[r];
        }
        if (smallest === i) break;
        nodes[i] = nodes[smallest];
        costs[i] = costs[smallest];
        i = smallest;
      }
      nodes[i] = lastNode;
      costs[i] = lastCost;
    }
    return topNode;
  }
}

// Reusable per-isolate scratch buffers to keep core builds low-GC and < 2ms.
const _scratchHeap = new MinHeap();
let _scratchTmpX = new Float32Array(0);
let _scratchTmpY = new Float32Array(0);

function ensureGradScratch(len) {
  if (_scratchTmpX.length < len) {
    const cap = Math.max(len, _scratchTmpX.length * 2, 1024);
    _scratchTmpX = new Float32Array(cap);
    _scratchTmpY = new Float32Array(cap);
  }
}

function getEdgeHalfWidth(edge) {
  if (edge.halfWidth !== undefined && edge.halfWidth > 0) return edge.halfWidth;
  if (edge.width !== undefined && edge.width > 0) return edge.width * 0.5;
  return 3.5;
}

function getEdgeEndLevel(edge, numLevels) {
  if (numLevels <= 1) return 0;
  const lv = edge.toLevel !== undefined ? edge.toLevel : (edge.level || 0);
  return clamp(lv, 0, numLevels - 1);
}

function getEdgeSegmentDir(pts) {
  if (!pts || pts.length === 0) return { x: 1, y: 0 };
  const last = pts[pts.length - 1];
  if (last.dx !== undefined && last.dy !== undefined) {
    const l = Math.hypot(last.dx, last.dy);
    if (l > 1e-5) return { x: last.dx / l, y: last.dy / l };
  }
  for (let i = pts.length - 1; i > 0; i--) {
    const dx = pts[i].x - pts[i - 1].x;
    const dy = pts[i].y - pts[i - 1].y;
    const l = Math.hypot(dx, dy);
    if (l > 1e-5) return { x: dx / l, y: dy / l };
  }
  return { x: 1, y: 0 };
}

const UTURN_STUB_MAX_LEN_M = 16.0;
const UTURN_STUB_LEN_FRAC = 0.65;
const UTURN_SEED_MAX_S_M = 14.0;
const UTURN_SEED_S_FRAC = 0.55;
const TWO_WAY_LEFT_PAD_M = 0.5;
const UTURN_RIGHT_MIN_LAT_M = 0.15;
const UTURN_SEED_MIN_LAT_M = 0.9;

function getPointTangent(pts, idx) {
  if (!pts || pts.length === 0) return { x: 1, y: 0 };
  const p = pts[idx];
  if (p && p.dx !== undefined && p.dy !== undefined) {
    const l = Math.hypot(p.dx, p.dy);
    if (l > 1e-6) return { x: p.dx / l, y: p.dy / l };
  }
  if (idx + 1 < pts.length) {
    const dx = pts[idx + 1].x - p.x;
    const dy = pts[idx + 1].y - p.y;
    const l = Math.hypot(dx, dy);
    if (l > 1e-6) return { x: dx / l, y: dy / l };
  }
  if (idx > 0) {
    const dx = p.x - pts[idx - 1].x;
    const dy = p.y - pts[idx - 1].y;
    const l = Math.hypot(dx, dy);
    if (l > 1e-6) return { x: dx / l, y: dy / l };
  }
  return { x: 1, y: 0 };
}

function getPointAtS(edge, s) {
  if (!edge || !edge.points || edge.points.length === 0) {
    return { x: 0, y: 0, dx: 1, dy: 0, level: edge ? (edge.level || 0) : 0 };
  }
  const pts = edge.points;
  const n = pts.length;
  const totalLen = edge.length || 0;
  const targetS = clamp(s, 0, totalLen > 0 ? totalLen : 0);
  if (n === 1 || targetS <= 0) {
    const p0 = pts[0];
    const d = getPointTangent(pts, 0);
    const lv = edge.fromLevel !== undefined ? edge.fromLevel : (edge.level || 0);
    return { x: p0.x, y: p0.y, dx: d.x, dy: d.y, level: lv };
  }
  let accS = 0;
  for (let i = 0; i < n - 1; i++) {
    const a = pts[i];
    const b = pts[i + 1];
    const segLen = (a.s !== undefined && b.s !== undefined) ? (b.s - a.s) : Math.hypot(b.x - a.x, b.y - a.y);
    const s0 = a.s !== undefined ? a.s : accS;
    const s1 = b.s !== undefined ? b.s : accS + segLen;
    accS = s1;
    if (targetS <= s1 + 1e-9 || i === n - 2) {
      const t = segLen > 1e-6 ? clamp((targetS - s0) / segLen, 0, 1) : 0;
      const sx = b.x - a.x;
      const sy = b.y - a.y;
      const len = Math.hypot(sx, sy);
      let dx = 1;
      let dy = 0;
      if (len > 1e-6) {
        dx = sx / len;
        dy = sy / len;
      } else {
        const d = getPointTangent(pts, i);
        dx = d.x;
        dy = d.y;
      }
      const lv = edge.fromLevel !== undefined && edge.toLevel !== undefined && edge.fromLevel !== edge.toLevel
        ? (((a.uElev || 0) + ((b.uElev || 0) - (a.uElev || 0)) * t) >= 0.5 ? 1 : 0)
        : (edge.level || 0);
      return { x: a.x + sx * t, y: a.y + sy * t, dx, dy, level: lv };
    }
  }
  const pe = pts[n - 1];
  const d = getEdgeSegmentDir(pts);
  const lv = edge.toLevel !== undefined ? edge.toLevel : (edge.level || 0);
  return { x: pe.x, y: pe.y, dx: d.x, dy: d.y, level: lv };
}

function isUTurnTransition(outgoing, fromEdgeId, toEdgeId) {
  if (!outgoing) return false;
  const list = outgoing[fromEdgeId];
  if (!list) return false;
  for (let i = 0; i < list.length; i++) {
    const t = list[i];
    if (t.toEdge === toEdgeId && t.turnType === 'uturn') return true;
  }
  return false;
}

export function selectCorridorWindow(roadGraph, route, edgeCursor) {
  const edgeIds = route.edgeIds;
  const len = edgeIds.length;
  const edges = roadGraph.edges;
  const outgoing = roadGraph.outgoing;
  const startIdx = clamp(edgeCursor | 0, 0, len - 1);
  let endIdx = startIdx;
  let accumLen = edges[edgeIds[startIdx]] ? (edges[edgeIds[startIdx]].length || 0) : 0;

  while (endIdx < len - 1 && endIdx - startIdx + 1 < MAX_WINDOW_EDGES) {
    if (accumLen >= WINDOW_TARGET_LEN && endIdx - startIdx >= 1) break;
    const curEdgeId = edgeIds[endIdx];
    const nextEdgeId = edgeIds[endIdx + 1];
    if (isUTurnTransition(outgoing, curEdgeId, nextEdgeId)) {
      const curEdge = edges[curEdgeId];
      const uTurnJunctionIdx = curEdge && curEdge.junctionToIdx !== undefined ? curEdge.junctionToIdx : -1;
      return {
        startIdx,
        endIdx,
        windowEdgeIds: edgeIds.slice(startIdx, endIdx + 1),
        isTerminal: false,
        isUTurnWindow: true,
        uTurnExitEdgeId: nextEdgeId,
        uTurnJunctionIdx,
      };
    }
    endIdx++;
    const e = edges[nextEdgeId];
    accumLen += e ? (e.length || 0) : 0;
  }

  // Ensure clean exit guidance when the window ends on a ramp or roundabout edge.
  if (endIdx < len - 1) {
    const endEdge = edges[edgeIds[endIdx]];
    if (endEdge && (endEdge.kind === 'ramp' || endEdge.kind === 'roundabout')) {
      const nextEdgeId = edgeIds[endIdx + 1];
      if (isUTurnTransition(outgoing, edgeIds[endIdx], nextEdgeId)) {
        const uTurnJunctionIdx = endEdge.junctionToIdx !== undefined ? endEdge.junctionToIdx : -1;
        return {
          startIdx,
          endIdx,
          windowEdgeIds: edgeIds.slice(startIdx, endIdx + 1),
          isTerminal: false,
          isUTurnWindow: true,
          uTurnExitEdgeId: nextEdgeId,
          uTurnJunctionIdx,
        };
      }
      endIdx++;
    }
  }

  const windowEdgeIds = edgeIds.slice(startIdx, endIdx + 1);
  const isTerminal = endIdx === len - 1;
  return {
    startIdx,
    endIdx,
    windowEdgeIds,
    isTerminal,
    isUTurnWindow: false,
    uTurnExitEdgeId: -1,
    uTurnJunctionIdx: -1,
  };
}

function buildCoreCacheKey(winIds, isTerminal, goal, numLevels, isUTurnWindow = false, uTurnExitEdgeId = -1) {
  const prefix = winIds.join('>');
  if (isUTurnWindow) return `${prefix}!U${uTurnExitEdgeId}`;
  if (!isTerminal) return prefix;
  const gLv = clamp(goal && goal.level ? goal.level : 0, 0, numLevels - 1);
  const gRad = Math.round(((goal && goal.radius) || 4.5) * 10);
  return `${prefix}@${Math.round(goal.x)},${Math.round(goal.y)},${gRad},L${gLv}`;
}

export class CorridorFlowFieldCore {
  constructor(costmap, roadGraph, corridorEdgeIds, options = {}) {
    const numLevels = costmap.numLevels || roadGraph.numLevels || 1;
    const cs = costmap.cellSize;
    const gw = costmap.gridW;
    const gh = costmap.gridH;
    const edges = roadGraph.edges;
    const junctions = roadGraph.junctions || [];
    const roundabouts = roadGraph.roundabouts || [];

    this.cellSize = cs;
    this.numLevels = numLevels;
    this.corridorEdgeIds = corridorEdgeIds;
    this.isTerminal = Boolean(options.isTerminal);
    this.isUTurnWindow = Boolean(options.isUTurnWindow);
    this.uTurnExitEdgeId = this.isUTurnWindow && options.uTurnExitEdgeId !== undefined ? options.uTurnExitEdgeId : -1;
    this.uTurnJunctionIdx = this.isUTurnWindow && options.uTurnJunctionIdx !== undefined ? options.uTurnJunctionIdx : -1;
    const uTurnExitEdge = this.isUTurnWindow && this.uTurnExitEdgeId >= 0 ? edges[this.uTurnExitEdgeId] : null;
    const uTurnExitLen = uTurnExitEdge ? (uTurnExitEdge.length || 0) : 0;
    this.uTurnSeedS = uTurnExitEdge ? Math.min(UTURN_SEED_MAX_S_M, uTurnExitLen * UTURN_SEED_S_FRAC) : 0;
    this.uTurnExitRemaining = uTurnExitEdge ? Math.max(0, uTurnExitLen - this.uTurnSeedS) : 0;
    const uTurnStubLen = uTurnExitEdge ? Math.min(UTURN_STUB_MAX_LEN_M, uTurnExitLen * UTURN_STUB_LEN_FRAC) : 0;
    const goal = options.goal || null;
    const goalLevel = goal ? clamp(goal.level || 0, 0, numLevels - 1) : 0;
    const goalRadius = goal && goal.radius !== undefined ? goal.radius : 4.5;

    // 1. Collect connecting junctions & visited roundabouts and compute compact bbox.
    let minX = Infinity;
    let minY = Infinity;
    let maxX = -Infinity;
    let maxY = -Infinity;

    const connectingJunctions = [];
    const visitedRoundabouts = [];
    const seenJ = new Set();
    const seenRb = new Set();
    const anchorList = [];

    for (let k = 0; k < corridorEdgeIds.length; k++) {
      const e = edges[corridorEdgeIds[k]];
      if (!e) continue;
      const hw = getEdgeHalfWidth(e);
      const pad = hw + EDGE_BBOX_PAD_M;
      if (e.bbox) {
        if (e.bbox.minX - pad < minX) minX = e.bbox.minX - pad;
        if (e.bbox.minY - pad < minY) minY = e.bbox.minY - pad;
        if (e.bbox.maxX + pad > maxX) maxX = e.bbox.maxX + pad;
        if (e.bbox.maxY + pad > maxY) maxY = e.bbox.maxY + pad;
      } else if (e.points && e.points.length > 0) {
        for (let i = 0; i < e.points.length; i++) {
          const p = e.points[i];
          if (p.x - pad < minX) minX = p.x - pad;
          if (p.y - pad < minY) minY = p.y - pad;
          if (p.x + pad > maxX) maxX = p.x + pad;
          if (p.y + pad > maxY) maxY = p.y + pad;
        }
      }

      if (e.points && e.points.length > 0) {
        const p0 = e.points[0];
        const pm = e.points[e.points.length >> 1];
        const pe = e.points[e.points.length - 1];
        if (k === 0) anchorList.push(p0.x, p0.y);
        if (pm !== p0 && pm !== pe) anchorList.push(pm.x, pm.y);
        anchorList.push(pe.x, pe.y);
      }

      // Include junctions connecting consecutive edges inside the window.
      if (k < corridorEdgeIds.length - 1) {
        const nextE = edges[corridorEdgeIds[k + 1]];
        const jTo = e.junctionToIdx;
        if (nextE && jTo !== undefined && jTo >= 0 && jTo === nextE.junctionFromIdx) {
          if (!seenJ.has(jTo) && junctions[jTo]) {
            seenJ.add(jTo);
            const j = junctions[jTo];
            connectingJunctions.push(j);
            const jp = (j.boxRadius || 12) + EDGE_BBOX_PAD_M;
            if (j.x - jp < minX) minX = j.x - jp;
            if (j.y - jp < minY) minY = j.y - jp;
            if (j.x + jp > maxX) maxX = j.x + jp;
            if (j.y + jp > maxY) maxY = j.y + jp;
          }
        }
      }

      if (e.roundaboutIdx !== undefined && e.roundaboutIdx >= 0 && !seenRb.has(e.roundaboutIdx)) {
        const rb = roundabouts[e.roundaboutIdx];
        if (rb) {
          seenRb.add(e.roundaboutIdx);
          visitedRoundabouts.push(rb);
          const rp = (rb.outerRadius || 18) + EDGE_BBOX_PAD_M;
          if (rb.x - rp < minX) minX = rb.x - rp;
          if (rb.y - rp < minY) minY = rb.y - rp;
          if (rb.x + rp > maxX) maxX = rb.x + rp;
          if (rb.y + rp > maxY) maxY = rb.y + rp;
        }
      }
    }

    if (this.isUTurnWindow) {
      if (this.uTurnJunctionIdx >= 0 && !seenJ.has(this.uTurnJunctionIdx) && junctions[this.uTurnJunctionIdx]) {
        seenJ.add(this.uTurnJunctionIdx);
        const j = junctions[this.uTurnJunctionIdx];
        connectingJunctions.push(j);
        const jp = (j.boxRadius || 12) + EDGE_BBOX_PAD_M;
        if (j.x - jp < minX) minX = j.x - jp;
        if (j.y - jp < minY) minY = j.y - jp;
        if (j.x + jp > maxX) maxX = j.x + jp;
        if (j.y + jp > maxY) maxY = j.y + jp;
      }
      if (uTurnExitEdge && uTurnExitEdge.points && uTurnExitEdge.points.length > 0 && uTurnStubLen > 0) {
        const exitHw = getEdgeHalfWidth(uTurnExitEdge);
        const ePad = exitHw + EDGE_BBOX_PAD_M;
        const pts = uTurnExitEdge.points;
        let accS = 0;
        for (let i = 0; i < pts.length; i++) {
          const p = pts[i];
          if (i > 0) {
            const prev = pts[i - 1];
            accS = (prev.s !== undefined && p.s !== undefined) ? p.s : accS + Math.hypot(p.x - prev.x, p.y - prev.y);
          } else {
            accS = p.s !== undefined ? p.s : 0;
          }
          if (p.x - ePad < minX) minX = p.x - ePad;
          if (p.y - ePad < minY) minY = p.y - ePad;
          if (p.x + ePad > maxX) maxX = p.x + ePad;
          if (p.y + ePad > maxY) maxY = p.y + ePad;
          if (accS >= uTurnStubLen) break;
        }
        const stubEnd = getPointAtS(uTurnExitEdge, uTurnStubLen);
        if (stubEnd.x - ePad < minX) minX = stubEnd.x - ePad;
        if (stubEnd.y - ePad < minY) minY = stubEnd.y - ePad;
        if (stubEnd.x + ePad > maxX) maxX = stubEnd.x + ePad;
        if (stubEnd.y + ePad > maxY) maxY = stubEnd.y + ePad;
      }
    }

    if (this.isTerminal && goal) {
      const gp = Math.max(goalRadius, 4.5) + EDGE_BBOX_PAD_M;
      if (goal.x - gp < minX) minX = goal.x - gp;
      if (goal.y - gp < minY) minY = goal.y - gp;
      if (goal.x + gp > maxX) maxX = goal.x + gp;
      if (goal.y + gp > maxY) maxY = goal.y + gp;
    }

    if (!Number.isFinite(minX)) {
      minX = 0;
      minY = 0;
      maxX = costmap.worldWidth;
      maxY = costmap.worldHeight;
    }

    minX -= BBOX_BUFFER_M;
    minY -= BBOX_BUFFER_M;
    maxX += BBOX_BUFFER_M;
    maxY += BBOX_BUFFER_M;

    const minGx = clamp(Math.floor(minX / cs), 0, gw - 1);
    const maxGx = clamp(Math.floor(maxX / cs), 0, gw - 1);
    const minGy = clamp(Math.floor(minY / cs), 0, gh - 1);
    const maxGy = clamp(Math.floor(maxY / cs), 0, gh - 1);
    const localW = maxGx - minGx + 1;
    const localH = maxGy - minGy + 1;
    const layerSize = localW * localH;
    const total = layerSize * numLevels;

    this.minGx = minGx;
    this.minGy = minGy;
    this.maxGx = maxGx;
    this.maxGy = maxGy;
    this.localW = localW;
    this.localH = localH;
    this.layerSize = layerSize;
    this.bboxWorld = {
      minX: minGx * cs,
      maxX: (maxGx + 1) * cs,
      minY: minGy * cs,
      maxY: (maxGy + 1) * cs,
    };

    this.anchorPts = new Float32Array(anchorList);

    const endEdge = edges[corridorEdgeIds[corridorEdgeIds.length - 1]];
    const endPts = endEdge && endEdge.points;
    if (this.isTerminal && goal) {
      this.anchorX = goal.x;
      this.anchorY = goal.y;
      this.anchorLevel = goalLevel;
    } else if (this.isUTurnWindow && uTurnExitEdge) {
      const seedPt = getPointAtS(uTurnExitEdge, this.uTurnSeedS);
      this.anchorX = seedPt.x;
      this.anchorY = seedPt.y;
      this.anchorLevel = numLevels > 1 ? clamp(seedPt.level || 0, 0, numLevels - 1) : 0;
    } else if (endPts && endPts.length > 0) {
      const ep = endPts[endPts.length - 1];
      this.anchorX = ep.x;
      this.anchorY = ep.y;
      this.anchorLevel = getEdgeEndLevel(endEdge, numLevels);
    } else {
      this.anchorX = (this.bboxWorld.minX + this.bboxWorld.maxX) * 0.5;
      this.anchorY = (this.bboxWorld.minY + this.bboxWorld.maxY) * 0.5;
      this.anchorLevel = 0;
    }

    // 2. Allocate dual local masks (directed side-separated vs undirected borrowing) & rasterize corridor.
    const corridorMask = new Uint8Array(total);
    const undirMask = new Uint8Array(total);
    this.corridorMask = corridorMask;
    this.undirMask = undirMask;
    this.dist = new Float32Array(total);
    this.undirDist = new Float32Array(total);
    this.gradX = new Float32Array(total);
    this.gradY = new Float32Array(total);
    this.undirGradX = new Float32Array(total);
    this.undirGradY = new Float32Array(total);

    this._rasterizeCorridor(
      costmap,
      roadGraph,
      connectingJunctions,
      visitedRoundabouts,
      goal,
      goalLevel,
      goalRadius,
      uTurnExitEdge,
      uTurnStubLen
    );

    // 3. Dual-channel local Dijkstra.
    const dRes = this._runDijkstra(costmap, this.dist, true, endEdge, uTurnExitEdge, goal, goalLevel, goalRadius);
    this.maxFiniteDist = dRes.maxD;
    const uRes = this._runDijkstra(costmap, this.undirDist, false, endEdge, uTurnExitEdge, goal, goalLevel, goalRadius);
    this.maxFiniteUndirDist = uRes.maxD;

    // 4. Downhill-only 8-neighbor gradient + 3x3 direction-agreeing smoothing.
    this._computeGradients(costmap, this.dist, this.gradX, this.gradY, dRes.levelMask);
    this._computeGradients(costmap, this.undirDist, this.undirGradX, this.undirGradY, uRes.levelMask);
  }

  _rasterizeEdge(costmap, e, maxS, forceRightOnly) {
    if (!e || !e.points || e.points.length === 0) return;
    const { minGx, minGy, localW, localH, layerSize, numLevels, cellSize: cs, corridorMask, undirMask } = this;
    const walkable = costmap.walkable;
    const gw = costmap.gridW;
    const cmLs = costmap.layerSize;
    const invCs = 1 / cs;

    const pts = e.points;
    const hw = getEdgeHalfWidth(e);
    const pad = hw + EDGE_MASK_PAD_M;
    const padSq = pad * pad;
    const isTwoWay = Boolean(e.isTwoWay && !e.isOneWay);
    const allowFullUndir = !isTwoWay || (!forceRightOnly && (e.lanesPerDir || 1) === 1);
    // On U-turn windows, strictly keep the opposing centerline cell out of both sides' masks
    // so Dijkstra cannot leak straight across the shared centerline before the junction box.
    const minDirectedLat = this.isUTurnWindow ? UTURN_RIGHT_MIN_LAT_M : -TWO_WAY_LEFT_PAD_M;
    const isRamp = numLevels > 1 && (e.kind === 'ramp' || e.fromLevel !== e.toLevel);
    const fixedLv = !isRamp ? clamp(e.level || 0, 0, numLevels - 1) : 0;
    const fixedLocalBase = fixedLv * layerSize;
    const fixedGlobalBase = fixedLv * cmLs + minGy * gw + minGx;
    const globalBase0 = minGy * gw + minGx;
    const globalBase1 = cmLs + minGy * gw + minGx;
    const nSeg = Math.max(1, pts.length - 1);

    if (pts.length === 1) {
      const p0 = pts[0];
      let segDx = 1;
      let segDy = 0;
      if (p0.dx !== undefined && p0.dy !== undefined) {
        const pl = Math.hypot(p0.dx, p0.dy);
        if (pl > 1e-9) {
          segDx = p0.dx / pl;
          segDy = p0.dy / pl;
        }
      }
      const normX = -segDy;
      const normY = segDx;
      const lx0 = clamp(Math.floor((p0.x - pad) * invCs) - minGx, 0, localW - 1);
      const lx1 = clamp(Math.floor((p0.x + pad) * invCs) - minGx, 0, localW - 1);
      const ly0 = clamp(Math.floor((p0.y - pad) * invCs) - minGy, 0, localH - 1);
      const ly1 = clamp(Math.floor((p0.y + pad) * invCs) - minGy, 0, localH - 1);
      for (let ly = ly0; ly <= ly1; ly++) {
        const wy = (minGy + ly + 0.5) * cs;
        const dy = wy - p0.y;
        const rowL = ly * localW;
        const rowG = ly * gw;
        for (let lx = lx0; lx <= lx1; lx++) {
          const wx = (minGx + lx + 0.5) * cs;
          const dx = wx - p0.x;
          if (dx * dx + dy * dy > padSq) continue;
          let inDirected = true;
          let inUndir = true;
          if (isTwoWay) {
            const lat = dx * normX + dy * normY;
            inDirected = lat >= minDirectedLat && lat <= pad;
            inUndir = allowFullUndir || inDirected;
          }
          if (!inDirected && !inUndir) continue;
          if (isRamp) {
            const u = p0.uElev !== undefined ? p0.uElev : (e.fromLevel === 1 ? 1 : 0);
            if (u <= 0.72 && walkable[globalBase0 + rowG + lx]) {
              if (inDirected) corridorMask[rowL + lx] = 1;
              if (inUndir) undirMask[rowL + lx] = 1;
            }
            if (u >= 0.28 && walkable[globalBase1 + rowG + lx]) {
              if (inDirected) corridorMask[layerSize + rowL + lx] = 1;
              if (inUndir) undirMask[layerSize + rowL + lx] = 1;
            }
          } else if (walkable[fixedGlobalBase + rowG + lx]) {
            if (inDirected) corridorMask[fixedLocalBase + rowL + lx] = 1;
            if (inUndir) undirMask[fixedLocalBase + rowL + lx] = 1;
          }
        }
      }
      return;
    }

    let accS = 0;
    for (let i = 0; i < pts.length - 1; i++) {
      const p0 = pts[i];
      const p1 = pts[i + 1];
      let sx = p1.x - p0.x;
      let sy = p1.y - p0.y;
      let lenSq = sx * sx + sy * sy;
      let segLen = Math.sqrt(lenSq);
      const s0 = p0.s !== undefined ? p0.s : accS;
      const s1 = p1.s !== undefined ? p1.s : accS + segLen;
      accS = s1;

      if (s0 >= maxS) break;
      let p1x = p1.x;
      let p1y = p1.y;
      let u0 = 0;
      let du = 0;
      if (isRamp) {
        u0 = p0.uElev !== undefined ? p0.uElev : (e.fromLevel === 1 ? 1 - i / nSeg : i / nSeg);
        const u1 = p1.uElev !== undefined ? p1.uElev : (e.fromLevel === 1 ? 1 - (i + 1) / nSeg : (i + 1) / nSeg);
        du = u1 - u0;
      }

      if (s1 > maxS) {
        const span = s1 - s0;
        const frac = span > 1e-6 ? clamp((maxS - s0) / span, 0, 1) : 0;
        sx *= frac;
        sy *= frac;
        p1x = p0.x + sx;
        p1y = p0.y + sy;
        lenSq = sx * sx + sy * sy;
        segLen = Math.sqrt(lenSq);
        if (isRamp) du *= frac;
      }

      const invLenSq = lenSq > 1e-9 ? 1 / lenSq : 0;
      let segDx = 1;
      let segDy = 0;
      if (lenSq > 1e-9) {
        const invLen = 1 / segLen;
        segDx = sx * invLen;
        segDy = sy * invLen;
      } else if (p0.dx !== undefined && p0.dy !== undefined) {
        const pl = Math.hypot(p0.dx, p0.dy);
        if (pl > 1e-9) {
          segDx = p0.dx / pl;
          segDy = p0.dy / pl;
        }
      }
      const normX = -segDy;
      const normY = segDx;

      const segMinX = (p0.x < p1x ? p0.x : p1x) - pad;
      const segMaxX = (p0.x > p1x ? p0.x : p1x) + pad;
      const segMinY = (p0.y < p1y ? p0.y : p1y) - pad;
      const segMaxY = (p0.y > p1y ? p0.y : p1y) + pad;

      const lx0 = clamp(Math.floor(segMinX * invCs) - minGx, 0, localW - 1);
      const lx1 = clamp(Math.floor(segMaxX * invCs) - minGx, 0, localW - 1);
      const ly0 = clamp(Math.floor(segMinY * invCs) - minGy, 0, localH - 1);
      const ly1 = clamp(Math.floor(segMaxY * invCs) - minGy, 0, localH - 1);

      for (let ly = ly0; ly <= ly1; ly++) {
        const wy = (minGy + ly + 0.5) * cs;
        const py0 = wy - p0.y;
        const rowL = ly * localW;
        const rowG = ly * gw;
        for (let lx = lx0; lx <= lx1; lx++) {
          const wx = (minGx + lx + 0.5) * cs;
          const px0 = wx - p0.x;
          let t = 0;
          if (invLenSq > 0) {
            t = (px0 * sx + py0 * sy) * invLenSq;
            if (t < 0) t = 0;
            else if (t > 1) t = 1;
          }
          const ex = px0 - t * sx;
          const ey = py0 - t * sy;
          if (ex * ex + ey * ey > padSq) continue;

          let inDirected = true;
          let inUndir = true;
          if (isTwoWay) {
            const lat = ex * normX + ey * normY;
            inDirected = lat >= minDirectedLat && lat <= pad;
            inUndir = allowFullUndir || inDirected;
          }
          if (!inDirected && !inUndir) continue;

          if (isRamp) {
            const u = u0 + du * t;
            if (u <= 0.72 && walkable[globalBase0 + rowG + lx]) {
              if (inDirected) corridorMask[rowL + lx] = 1;
              if (inUndir) undirMask[rowL + lx] = 1;
            }
            if (u >= 0.28 && walkable[globalBase1 + rowG + lx]) {
              if (inDirected) corridorMask[layerSize + rowL + lx] = 1;
              if (inUndir) undirMask[layerSize + rowL + lx] = 1;
            }
          } else if (walkable[fixedGlobalBase + rowG + lx]) {
            if (inDirected) corridorMask[fixedLocalBase + rowL + lx] = 1;
            if (inUndir) undirMask[fixedLocalBase + rowL + lx] = 1;
          }
        }
      }
      if (s1 >= maxS) break;
    }
  }

  _rasterizeCorridor(
    costmap,
    roadGraph,
    connectingJunctions,
    visitedRoundabouts,
    goal,
    goalLevel,
    goalRadius,
    uTurnExitEdge,
    uTurnStubLen
  ) {
    const { minGx, minGy, localW, localH, layerSize, numLevels, cellSize: cs, corridorMask, undirMask } = this;
    const walkable = costmap.walkable;
    const gw = costmap.gridW;
    const cmLs = costmap.layerSize;
    const edges = roadGraph.edges;
    const invCs = 1 / cs;

    // 2a. Corridor edge polylines (side-separated on multi-lane two-way edges for directed mask).
    for (let k = 0; k < this.corridorEdgeIds.length; k++) {
      this._rasterizeEdge(costmap, edges[this.corridorEdgeIds[k]], Infinity, false);
    }

    // 2a'. U-turn exit stub only (right-hand carriageway from s = 0 to stubLen in BOTH masks).
    if (this.isUTurnWindow && uTurnExitEdge && uTurnStubLen > 0) {
      this._rasterizeEdge(costmap, uTurnExitEdge, uTurnStubLen, true);
    }

    // 2b. Connecting junctions & U-turn junction (boxRadius + 2.2m on j.level) in BOTH masks.
    for (let k = 0; k < connectingJunctions.length; k++) {
      const j = connectingJunctions[k];
      const lv = numLevels > 1 ? clamp(j.level || 0, 0, numLevels - 1) : 0;
      const r = (j.boxRadius || 12) + JUNCTION_MASK_PAD_M;
      const rSq = r * r;
      const lBase = lv * layerSize;
      const gBase = lv * cmLs + minGy * gw + minGx;
      const lx0 = clamp(Math.floor((j.x - r) * invCs) - minGx, 0, localW - 1);
      const lx1 = clamp(Math.floor((j.x + r) * invCs) - minGx, 0, localW - 1);
      const ly0 = clamp(Math.floor((j.y - r) * invCs) - minGy, 0, localH - 1);
      const ly1 = clamp(Math.floor((j.y + r) * invCs) - minGy, 0, localH - 1);
      for (let ly = ly0; ly <= ly1; ly++) {
        const wy = (minGy + ly + 0.5) * cs;
        const dy = wy - j.y;
        const dy2 = dy * dy;
        const rowL = lBase + ly * localW;
        const rowG = gBase + ly * gw;
        for (let lx = lx0; lx <= lx1; lx++) {
          const wx = (minGx + lx + 0.5) * cs;
          const dx = wx - j.x;
          if (dx * dx + dy2 <= rSq && walkable[rowG + lx]) {
            corridorMask[rowL + lx] = 1;
            undirMask[rowL + lx] = 1;
          }
        }
      }
    }

    // 2c. Visited roundabouts (ring mask on rb.level) in BOTH masks.
    for (let k = 0; k < visitedRoundabouts.length; k++) {
      const rb = visitedRoundabouts[k];
      const lv = numLevels > 1 ? clamp(rb.level || 0, 0, numLevels - 1) : 0;
      const innerR = Math.max(0, (rb.islandRadius || 0) - ROUNDABOUT_INNER_PAD_M);
      const outerR = (rb.outerRadius || 18) + ROUNDABOUT_OUTER_PAD_M;
      const innerSq = innerR * innerR;
      const outerSq = outerR * outerR;
      const lBase = lv * layerSize;
      const gBase = lv * cmLs + minGy * gw + minGx;
      const lx0 = clamp(Math.floor((rb.x - outerR) * invCs) - minGx, 0, localW - 1);
      const lx1 = clamp(Math.floor((rb.x + outerR) * invCs) - minGx, 0, localW - 1);
      const ly0 = clamp(Math.floor((rb.y - outerR) * invCs) - minGy, 0, localH - 1);
      const ly1 = clamp(Math.floor((rb.y + outerR) * invCs) - minGy, 0, localH - 1);
      for (let ly = ly0; ly <= ly1; ly++) {
        const wy = (minGy + ly + 0.5) * cs;
        const dy = wy - rb.y;
        const dy2 = dy * dy;
        const rowL = lBase + ly * localW;
        const rowG = gBase + ly * gw;
        for (let lx = lx0; lx <= lx1; lx++) {
          const wx = (minGx + lx + 0.5) * cs;
          const dx = wx - rb.x;
          const d2 = dx * dx + dy2;
          if (d2 >= innerSq && d2 <= outerSq && walkable[rowG + lx]) {
            corridorMask[rowL + lx] = 1;
            undirMask[rowL + lx] = 1;
          }
        }
      }
    }

    // 2d. Terminal goal circle so goal seed cells are guaranteed inside both masks.
    if (this.isTerminal && goal) {
      const r = Math.max(goalRadius, 2.0);
      const rSq = r * r;
      const lBase = goalLevel * layerSize;
      const gBase = goalLevel * cmLs + minGy * gw + minGx;
      const lx0 = clamp(Math.floor((goal.x - r) * invCs) - minGx, 0, localW - 1);
      const lx1 = clamp(Math.floor((goal.x + r) * invCs) - minGx, 0, localW - 1);
      const ly0 = clamp(Math.floor((goal.y - r) * invCs) - minGy, 0, localH - 1);
      const ly1 = clamp(Math.floor((goal.y + r) * invCs) - minGy, 0, localH - 1);
      for (let ly = ly0; ly <= ly1; ly++) {
        const wy = (minGy + ly + 0.5) * cs;
        const dy = wy - goal.y;
        const dy2 = dy * dy;
        const rowL = lBase + ly * localW;
        const rowG = gBase + ly * gw;
        for (let lx = lx0; lx <= lx1; lx++) {
          const wx = (minGx + lx + 0.5) * cs;
          const dx = wx - goal.x;
          if (dx * dx + dy2 <= rSq && walkable[rowG + lx]) {
            corridorMask[rowL + lx] = 1;
            undirMask[rowL + lx] = 1;
          }
        }
      }
    }
  }

  _seedDijkstra(costmap, distArr, heap, mask, endEdge, uTurnExitEdge, goal, goalLevel, goalRadius) {
    const { minGx, minGy, localW, localH, layerSize: ls, numLevels, cellSize: cs } = this;
    const walkable = costmap.walkable;
    const gw = costmap.gridW;
    const cmLs = costmap.layerSize;
    const invCs = 1 / cs;

    if (this.isTerminal && goal) {
      const snapped = costmap.getNearestWalkable
        ? costmap.getNearestWalkable(goal.x, goal.y, 12, goalLevel)
        : null;
      const sgx = snapped ? snapped.x : goal.x;
      const sgy = snapped ? snapped.y : goal.y;
      const lBase = goalLevel * ls;
      const gBase = goalLevel * cmLs + minGy * gw + minGx;
      const rCells = Math.max(1, Math.ceil(goalRadius * invCs));
      const gcx = clamp(Math.floor(sgx * invCs) - minGx, 0, localW - 1);
      const gcy = clamp(Math.floor(sgy * invCs) - minGy, 0, localH - 1);
      const lx0 = Math.max(0, gcx - rCells);
      const lx1 = Math.min(localW - 1, gcx + rCells);
      const ly0 = Math.max(0, gcy - rCells);
      const ly1 = Math.min(localH - 1, gcy + rCells);

      let seeded = 0;
      for (let ly = ly0; ly <= ly1; ly++) {
        const wy = (minGy + ly + 0.5) * cs;
        const rowL = lBase + ly * localW;
        const rowG = gBase + ly * gw;
        for (let lx = lx0; lx <= lx1; lx++) {
          const gi = rowG + lx;
          if (!walkable[gi]) continue;
          const wx = (minGx + lx + 0.5) * cs;
          const dGoal = Math.hypot(wx - sgx, wy - sgy);
          if (dGoal <= goalRadius) {
            const li = rowL + lx;
            distArr[li] = dGoal * 0.25;
            heap.push(li, distArr[li]);
            seeded++;
          }
        }
      }
      if (seeded === 0) {
        const li = lBase + gcy * localW + gcx;
        distArr[li] = 0;
        heap.push(li, 0);
      }
      return;
    }

    // U-turn window: seed a cross-section across the return exit stub's right-hand carriageway at uTurnSeedS.
    let pEnd;
    let endLv;
    let hw;
    let tx;
    let ty;
    let rightOnlySeed = false;

    if (this.isUTurnWindow && uTurnExitEdge) {
      const seedPt = getPointAtS(uTurnExitEdge, this.uTurnSeedS);
      pEnd = seedPt;
      endLv = numLevels > 1 ? clamp(seedPt.level !== undefined ? seedPt.level : (uTurnExitEdge.level || 0), 0, numLevels - 1) : 0;
      hw = getEdgeHalfWidth(uTurnExitEdge);
      const tl = Math.hypot(seedPt.dx, seedPt.dy) || 1;
      tx = seedPt.dx / tl;
      ty = seedPt.dy / tl;
      rightOnlySeed = Boolean(uTurnExitEdge.isTwoWay && !uTurnExitEdge.isOneWay);
    } else {
      // Intermediate window: seed a cross-section across the exit road carriageway.
      const pts = endEdge && endEdge.points;
      pEnd = pts && pts.length > 0 ? pts[pts.length - 1] : { x: this.anchorX, y: this.anchorY };
      endLv = endEdge ? getEdgeEndLevel(endEdge, numLevels) : this.anchorLevel;
      hw = endEdge ? getEdgeHalfWidth(endEdge) : 3.5;
      const dir = getEdgeSegmentDir(pts);
      tx = dir.x;
      ty = dir.y;
    }
    const nx = -ty;
    const ny = tx;
    const latLimit = hw + EDGE_MASK_PAD_M;

    const lBase = endLv * ls;
    const gBase = endLv * cmLs + minGy * gw + minGx;
    const scanR = Math.max(SEED_FALLBACK_RADIUS_M, latLimit + 1.0);
    const rCells = Math.max(2, Math.ceil(scanR * invCs));
    const ecx = clamp(Math.floor(pEnd.x * invCs) - minGx, 0, localW - 1);
    const ecy = clamp(Math.floor(pEnd.y * invCs) - minGy, 0, localH - 1);
    const lx0 = Math.max(0, ecx - rCells);
    const lx1 = Math.min(localW - 1, ecx + rCells);
    const ly0 = Math.max(0, ecy - rCells);
    const ly1 = Math.min(localH - 1, ecy + rCells);

    // Pass 1: anti-leak cross-section oriented along target edge tangent.
    const minSeedLat = rightOnlySeed ? Math.min(UTURN_SEED_MIN_LAT_M, hw * 0.35) : -latLimit;
    let seeded = 0;
    for (let ly = ly0; ly <= ly1; ly++) {
      const wy = (minGy + ly + 0.5) * cs;
      const ry = wy - pEnd.y;
      const rowL = lBase + ly * localW;
      const rowG = gBase + ly * gw;
      for (let lx = lx0; lx <= lx1; lx++) {
        const li = rowL + lx;
        if (!mask[li] || !walkable[rowG + lx]) continue;
        const wx = (minGx + lx + 0.5) * cs;
        const rx = wx - pEnd.x;
        const along = rx * tx + ry * ty;
        if (Math.abs(along) > SEED_ALONG_TOL_M) continue;
        const lat = rx * nx + ry * ny;
        if (lat < minSeedLat || lat > latLimit) continue;
        // Tiny forward slope breaks ties inside the seed strip without distorting distance.
        distArr[li] = (SEED_ALONG_TOL_M - along) * SEED_ALONG_GRAD_SLOPE;
        heap.push(li, distArr[li]);
        seeded++;
      }
    }

    // Pass 2: masked walkable cells within 5.5m of the seed point.
    if (seeded === 0) {
      const fbSq = SEED_FALLBACK_RADIUS_M * SEED_FALLBACK_RADIUS_M;
      for (let ly = ly0; ly <= ly1; ly++) {
        const wy = (minGy + ly + 0.5) * cs;
        const dy = wy - pEnd.y;
        const dy2 = dy * dy;
        const rowL = lBase + ly * localW;
        const rowG = gBase + ly * gw;
        for (let lx = lx0; lx <= lx1; lx++) {
          const li = rowL + lx;
          if (!mask[li] || !walkable[rowG + lx]) continue;
          const wx = (minGx + lx + 0.5) * cs;
          const dx = wx - pEnd.x;
          const d2 = dx * dx + dy2;
          if (d2 <= fbSq) {
            distArr[li] = Math.sqrt(d2) * 0.25;
            heap.push(li, distArr[li]);
            seeded++;
          }
        }
      }
    }

    // Pass 3: nearest walkable cell to endpoint inside local bbox.
    if (seeded === 0) {
      let bestLi = -1;
      let bestD2 = Infinity;
      const searchR = Math.max(rCells, 12);
      const sx0 = Math.max(0, ecx - searchR);
      const sx1 = Math.min(localW - 1, ecx + searchR);
      const sy0 = Math.max(0, ecy - searchR);
      const sy1 = Math.min(localH - 1, ecy + searchR);
      for (let ly = sy0; ly <= sy1; ly++) {
        const wy = (minGy + ly + 0.5) * cs;
        const dy = wy - pEnd.y;
        const dy2 = dy * dy;
        const rowL = lBase + ly * localW;
        const rowG = gBase + ly * gw;
        for (let lx = sx0; lx <= sx1; lx++) {
          if (!walkable[rowG + lx]) continue;
          const wx = (minGx + lx + 0.5) * cs;
          const dx = wx - pEnd.x;
          const d2 = dx * dx + dy2;
          if (d2 < bestD2) {
            bestD2 = d2;
            bestLi = rowL + lx;
          }
        }
      }
      if (bestLi < 0) bestLi = lBase + ecy * localW + ecx;
      distArr[bestLi] = 0;
      heap.push(bestLi, 0);
    }
  }

  _runDijkstra(costmap, distArr, useDirected, endEdge, uTurnExitEdge, goal, goalLevel, goalRadius) {
    const { minGx, minGy, localW: w, localH: h, layerSize: ls, numLevels, cellSize: cs } = this;
    const mask = useDirected ? this.corridorMask : this.undirMask;
    const walkable = costmap.walkable;
    const wallDist = costmap.wallDist;
    const gw = costmap.gridW;
    const cmLs = costmap.layerSize;
    const portalArr = numLevels > 1 ? costmap.rampPortalDir : null;
    const dirStepFn = useDirected && costmap.getDirectedStepFactor ? costmap : null;

    distArr.fill(Infinity);
    const heap = _scratchHeap;
    heap.clear();
    this._seedDijkstra(costmap, distArr, heap, mask, endEdge, uTurnExitEdge, goal, goalLevel, goalRadius);

    let maxD = 1;
    let levelMask = 0;
    while (heap.size > 0) {
      const curr = heap.pop();
      const cd = distArr[curr];
      if (heap.lastCost > cd) continue;
      if (cd > maxD && Number.isFinite(cd)) maxD = cd;

      const lv = curr >= ls ? 1 : 0;
      levelMask |= lv === 0 ? 1 : 2;
      const base = lv * ls;
      const local = curr - base;
      const cx = local % w;
      const cy = (local / w) | 0;
      const gBase = lv * cmLs + minGy * gw + minGx;

      for (let k = 0; k < 8; k++) {
        const nx = cx + DIRS_DX[k];
        const ny = cy + DIRS_DY[k];
        if (nx < 0 || nx >= w || ny < 0 || ny >= h) continue;
        const ni = base + ny * w + nx;
        const gi = gBase + ny * gw + nx;
        if (!walkable[gi]) continue;

        const wd = wallDist[gi];
        const curbPenalty = wd < 2.2 ? (2.2 - wd) * 0.45 : 0;
        let dirFactor = 1.0;
        if (dirStepFn) {
          const invLen = DIRS_INV_LEN[k];
          const moveDx = (cx - nx) * invLen;
          const moveDy = (cy - ny) * invLen;
          dirFactor = dirStepFn.getDirectedStepFactor(minGx + nx, minGy + ny, moveDx, moveDy, lv);
        }
        const corridorPenalty = mask[ni] ? 1.0 : OUTSIDE_PENALTY;
        const stepCost = DIRS_COST[k] * cs * (1.0 + curbPenalty) * dirFactor * corridorPenalty;
        const nd = Math.fround(cd + stepCost);
        if (nd < distArr[ni]) {
          distArr[ni] = nd;
          heap.push(ni, nd);
        }
      }

      // Vertical ramp portal seam relaxation (reverse edge: forward travel goes otherLv -> lv).
      if (portalArr) {
        const gCurr = gBase + cy * gw + cx;
        const pDir = portalArr[gCurr];
        if (pDir !== 0) {
          const otherLv = 1 - lv;
          const oi = otherLv * ls + local;
          const gOther = otherLv * cmLs + (minGy + cy) * gw + (minGx + cx);
          if (walkable[gOther]) {
            const legal =
              (lv === 1 && (pDir === 1 || pDir === 2)) ||
              (lv === 0 && (pDir === -1 || pDir === 2));
            if (!useDirected || legal) {
              const seamPen = mask[oi] ? 0.05 : 0.05 * OUTSIDE_PENALTY;
              const nd = Math.fround(cd + seamPen);
              if (nd < distArr[oi]) {
                distArr[oi] = nd;
                heap.push(oi, nd);
              }
            }
          }
        }
      }
    }

    return { maxD, levelMask };
  }

  _computeGradients(costmap, distArr, outGX, outGY, levelMask) {
    const { minGx, minGy, localW: w, localH: h, layerSize: ls, numLevels, cellSize: cs } = this;
    const walkable = costmap.walkable;
    const gw = costmap.gridW;
    const cmLs = costmap.layerSize;

    ensureGradScratch(ls);
    const tmpX = _scratchTmpX;
    const tmpY = _scratchTmpY;

    for (let lv = 0; lv < numLevels; lv++) {
      if ((levelMask & (lv === 0 ? 1 : 2)) === 0) continue;
      const base = lv * ls;
      const gBase = lv * cmLs + minGy * gw + minGx;
      for (let y = 0; y < h; y++) {
        const rowL = base + y * w;
        const rowG = gBase + y * gw;
        for (let x = 0; x < w; x++) {
          const i = rowL + x;
          const c = distArr[i];
          if (!walkable[rowG + x] || !Number.isFinite(c)) continue;
          let gx = 0;
          let gy = 0;
          for (let k = 0; k < 8; k++) {
            const dx = DIRS_DX[k];
            const dy = DIRS_DY[k];
            const nx = x + dx;
            const ny = y + dy;
            if (nx < 0 || nx >= w || ny < 0 || ny >= h) continue;
            const ni = base + ny * w + nx;
            const nd = distArr[ni];
            if (!walkable[gBase + ny * gw + nx] || !Number.isFinite(nd)) continue;
            const drop = c - nd;
            if (drop <= 1e-4) continue;
            const invL = DIRS_INV_LEN[k];
            const weight = drop * invL;
            gx += dx * invL * weight;
            gy += dy * invL * weight;
          }
          const len = Math.hypot(gx, gy);
          if (len > 1e-6) {
            outGX[i] = gx / len;
            outGY[i] = gy / len;
          } else {
            const dx = this.anchorX - (minGx + x + 0.5) * cs;
            const dy = this.anchorY - (minGy + y + 0.5) * cs;
            const dl = Math.hypot(dx, dy) || 1;
            outGX[i] = dx / dl;
            outGY[i] = dy / dl;
          }
        }
      }

      // Single lightweight 3x3 direction-agreeing smoothing pass (matching FlowField).
      for (let y = 0; y < h; y++) {
        const rowL = y * w;
        const rowG = gBase + y * gw;
        for (let x = 0; x < w; x++) {
          const local = rowL + x;
          const i = base + local;
          if (!walkable[rowG + x] || !Number.isFinite(distArr[i])) {
            tmpX[local] = 0;
            tmpY[local] = 0;
            continue;
          }
          const cx = outGX[i];
          const cy = outGY[i];
          let sx = cx * 2.0;
          let sy = cy * 2.0;
          for (let oy = -1; oy <= 1; oy++) {
            const ny = y + oy;
            if (ny < 0 || ny >= h) continue;
            const nRowL = base + ny * w;
            const nRowG = gBase + ny * gw;
            for (let ox = -1; ox <= 1; ox++) {
              if (ox === 0 && oy === 0) continue;
              const nx = x + ox;
              if (nx < 0 || nx >= w) continue;
              const ni = nRowL + nx;
              if (!walkable[nRowG + nx] || !Number.isFinite(distArr[ni])) continue;
              const gx = outGX[ni];
              const gy = outGY[ni];
              if (gx * cx + gy * cy > 0.35) {
                sx += gx;
                sy += gy;
              }
            }
          }
          const len = Math.hypot(sx, sy);
          if (len > 1e-6) {
            tmpX[local] = sx / len;
            tmpY[local] = sy / len;
          } else {
            tmpX[local] = cx;
            tmpY[local] = cy;
          }
        }
      }
      outGX.set(tmpX.subarray(0, ls), base);
      outGY.set(tmpY.subarray(0, ls), base);
    }
  }
}

export class CorridorFlowFieldView {
  constructor(core, route, windowStartIdx, windowEndIdx) {
    this.isCorridorField = true;
    this.core = core;
    const goal = route.goal;
    this.goalX = goal.x;
    this.goalY = goal.y;
    this.goalRadius = goal.radius !== undefined ? goal.radius : 4.5;
    this.goalLevel = clamp(goal.level || 0, 0, core.numLevels - 1);

    const tailArr = route.tailDistByIndex;
    let tailOffset = 0;
    if (!core.isTerminal && tailArr) {
      if (core.isUTurnWindow && windowEndIdx + 1 < tailArr.length) {
        tailOffset = core.uTurnExitRemaining + (tailArr[windowEndIdx + 1] || 0);
      } else if (windowEndIdx < tailArr.length) {
        tailOffset = tailArr[windowEndIdx] || 0;
      }
    }
    this.tailDistOffset = tailOffset;
    this.maxFiniteDist = core.maxFiniteDist + tailOffset;
    this.maxFiniteUndirDist = core.maxFiniteUndirDist + tailOffset;
    this.corridorEdgeIds = core.corridorEdgeIds;
    this.bboxWorld = core.bboxWorld;
    this.windowStartIdx = windowStartIdx;
    this.windowEndIdx = windowEndIdx;
  }

  _sampleLocal(distArr, maxFinite, x, y, level) {
    const core = this.core;
    const w = core.localW;
    const h = core.localH;
    const cs = core.cellSize;
    const rawFx = x / cs - 0.5 - core.minGx;
    const rawFy = y / cs - 0.5 - core.minGy;

    if (rawFx < -0.5 || rawFx > w - 0.5 || rawFy < -0.5 || rawFy > h - 0.5) {
      const bb = core.bboxWorld;
      const cx = x < bb.minX ? bb.minX : x > bb.maxX ? bb.maxX : x;
      const cy = y < bb.minY ? bb.minY : y > bb.maxY ? bb.maxY : y;
      return maxFinite + Math.hypot(x - cx, y - cy) + 2.0 + this.tailDistOffset;
    }

    const fx = w > 1 ? clamp(rawFx, 0, w - 1.001) : 0;
    const fy = h > 1 ? clamp(rawFy, 0, h - 1.001) : 0;
    const x0 = fx | 0;
    const y0 = fy | 0;
    const tx = fx - x0;
    const ty = fy - y0;
    const lv = level > 0 && core.numLevels > 1 ? 1 : 0;
    const base = lv * core.layerSize;
    const row0 = base + y0 * w;
    const row1 = h > 1 ? row0 + w : row0;
    const x1 = w > 1 ? x0 + 1 : x0;

    const d00 = distArr[row0 + x0];
    const d10 = distArr[row0 + x1];
    const d01 = distArr[row1 + x0];
    const d11 = distArr[row1 + x1];

    let finiteMin = Infinity;
    if (d00 < finiteMin) finiteMin = d00;
    if (d10 < finiteMin) finiteMin = d10;
    if (d01 < finiteMin) finiteMin = d01;
    if (d11 < finiteMin) finiteMin = d11;

    if (!Number.isFinite(finiteMin)) {
      return maxFinite + Math.hypot(x - core.anchorX, y - core.anchorY) + this.tailDistOffset;
    }

    const fallback = finiteMin + 4.0;
    const v00 = Number.isFinite(d00) ? d00 : fallback;
    const v10 = Number.isFinite(d10) ? d10 : fallback;
    const v01 = Number.isFinite(d01) ? d01 : fallback;
    const v11 = Number.isFinite(d11) ? d11 : fallback;

    const top = v00 + (v10 - v00) * tx;
    const bot = v01 + (v11 - v01) * tx;
    return top + (bot - top) * ty + this.tailDistOffset;
  }

  sampleDist(x, y, level = 0) {
    const core = this.core;
    return this._sampleLocal(core.dist, core.maxFiniteDist, x, y, level);
  }

  sampleUndirectedDist(x, y, level = 0) {
    const core = this.core;
    return this._sampleLocal(core.undirDist, core.maxFiniteUndirDist, x, y, level);
  }

  _fallbackGradient(x, y) {
    const core = this.core;
    const pts = core.anchorPts;
    let bestAx = core.anchorX;
    let bestAy = core.anchorY;
    let bestD2 = Infinity;
    for (let i = 0; i < pts.length; i += 2) {
      const dx = pts[i] - x;
      const dy = pts[i + 1] - y;
      const d2 = dx * dx + dy * dy;
      if (d2 > 1e-4 && d2 < bestD2) {
        bestD2 = d2;
        bestAx = pts[i];
        bestAy = pts[i + 1];
      }
    }
    const dx = bestAx - x;
    const dy = bestAy - y;
    const dl = Math.hypot(dx, dy);
    if (dl > 1e-5) {
      return { x: dx / dl, y: dy / dl };
    }
    const adx = core.anchorX - x;
    const ady = core.anchorY - y;
    const adl = Math.hypot(adx, ady) || 1;
    return { x: adx / adl, y: ady / adl };
  }

  sampleGradient(x, y, useUndirected = false, level = 0) {
    const core = this.core;
    const w = core.localW;
    const h = core.localH;
    const cs = core.cellSize;
    const rawFx = x / cs - 0.5 - core.minGx;
    const rawFy = y / cs - 0.5 - core.minGy;

    if (rawFx < -0.5 || rawFx > w - 0.5 || rawFy < -0.5 || rawFy > h - 0.5) {
      return this._fallbackGradient(x, y);
    }

    const fx = w > 1 ? clamp(rawFx, 0, w - 1.001) : 0;
    const fy = h > 1 ? clamp(rawFy, 0, h - 1.001) : 0;
    const x0 = fx | 0;
    const y0 = fy | 0;
    const tx = fx - x0;
    const ty = fy - y0;
    const lv = level > 0 && core.numLevels > 1 ? 1 : 0;
    const base = lv * core.layerSize;
    const row0 = base + y0 * w;
    const row1 = h > 1 ? row0 + w : row0;
    const x1 = w > 1 ? x0 + 1 : x0;
    const gxArr = useUndirected ? core.undirGradX : core.gradX;
    const gyArr = useUndirected ? core.undirGradY : core.gradY;

    const omx = 1 - tx;
    const omy = 1 - ty;
    const w00 = omx * omy;
    const w10 = tx * omy;
    const w01 = omx * ty;
    const w11 = tx * ty;

    const vx = gxArr[row0 + x0] * w00 + gxArr[row0 + x1] * w10 + gxArr[row1 + x0] * w01 + gxArr[row1 + x1] * w11;
    const vy = gyArr[row0 + x0] * w00 + gyArr[row0 + x1] * w10 + gyArr[row1 + x0] * w01 + gyArr[row1 + x1] * w11;
    const len = Math.hypot(vx, vy);
    if (len > 1e-4) {
      return { x: vx / len, y: vy / len };
    }
    return this._fallbackGradient(x, y);
  }

  isInsideCorridor(x, y, level = 0) {
    const core = this.core;
    const gx = Math.floor(x / core.cellSize) - core.minGx;
    const gy = Math.floor(y / core.cellSize) - core.minGy;
    if (gx < 0 || gx >= core.localW || gy < 0 || gy >= core.localH) return false;
    const lv = level > 0 && core.numLevels > 1 ? 1 : 0;
    return core.corridorMask[lv * core.layerSize + gy * core.localW + gx] === 1;
  }
}

export class CorridorFlowFieldCache {
  constructor(maxEntries = 384) {
    this.maxEntries = Math.max(1, maxEntries | 0);
    this.map = new Map();
  }

  getForRouteWindow(costmap, roadGraph, route, edgeCursor = 0) {
    const {
      startIdx,
      endIdx,
      windowEdgeIds,
      isTerminal,
      isUTurnWindow,
      uTurnExitEdgeId,
      uTurnJunctionIdx,
    } = selectCorridorWindow(roadGraph, route, edgeCursor);
    const numLevels = costmap.numLevels || roadGraph.numLevels || 1;
    const key = buildCoreCacheKey(windowEdgeIds, isTerminal, route.goal, numLevels, isUTurnWindow, uTurnExitEdgeId);

    let core = this.map.get(key);
    if (core) {
      // Refresh LRU position.
      this.map.delete(key);
      this.map.set(key, core);
    } else {
      core = new CorridorFlowFieldCore(costmap, roadGraph, windowEdgeIds, {
        isTerminal,
        goal: isTerminal ? route.goal : null,
        isUTurnWindow,
        uTurnExitEdgeId,
        uTurnJunctionIdx,
      });
      if (this.map.size >= this.maxEntries) {
        const oldestKey = this.map.keys().next().value;
        this.map.delete(oldestKey);
      }
      this.map.set(key, core);
    }

    return new CorridorFlowFieldView(core, route, startIdx, endIdx);
  }

  clear() {
    this.map.clear();
  }
}
