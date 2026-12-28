/**
 * Turn-by-turn edge-based A* router and rolling navigation session.
 * Zero external dependencies, pure deterministic hashing (no Math.random / Date.now).
 */

function clamp(v, lo, hi) {
  return v < lo ? lo : v > hi ? hi : v;
}

/**
 * Pure deterministic integer hash -> float in [-1, 1].
 */
function hashPairSigned(a, b) {
  let h = Math.imul((a | 0) ^ 0x9e3779b9, 0x85ebca6b);
  h = Math.imul(h ^ (b | 0), 0xc2b2ae35);
  h ^= h >>> 16;
  h = Math.imul(h, 0x7feb352d);
  h ^= h >>> 15;
  return ((h >>> 0) / 0xffffffff) * 2 - 1;
}

/**
 * Pure deterministic edge cost diversity multiplier.
 * @param {number} seed
 * @param {number} edgeId
 * @param {string} [presetId='balanced']
 * @param {number} [diversityStrength=0.12]
 * @returns {number} clamped in [0.75, 1.35]
 */
export function edgeDiversityMul(seed, edgeId, presetId = 'balanced', diversityStrength = 0.12) {
  const u = hashPairSigned(seed, edgeId);
  // Subtle preset salt only affects diversity multiplier? Keep pure seed+edgeId mix
  // as specified; preset road-class bias and congestion sensitivity are applied in router.
  void presetId;
  const mul = 1.0 + u * diversityStrength;
  return clamp(mul, 0.75, 1.35);
}

/**
 * Lightweight zero-object binary min-heap keyed by priority f.
 */
class MinHeap {
  constructor() {
    this._id = [];
    this._f = [];
  }

  get size() {
    return this._id.length;
  }

  peekF() {
    return this._f[0];
  }

  push(id, f) {
    const ids = this._id;
    const fs = this._f;
    let i = ids.length;
    ids.push(id);
    fs.push(f);
    while (i > 0) {
      const p = (i - 1) >> 1;
      if (fs[p] <= f) break;
      ids[i] = ids[p];
      fs[i] = fs[p];
      i = p;
    }
    ids[i] = id;
    fs[i] = f;
  }

  popId() {
    const ids = this._id;
    const fs = this._f;
    const n = ids.length;
    if (n === 0) return -1;
    const topId = ids[0];
    const lastId = ids.pop();
    const lastF = fs.pop();
    if (n > 1) {
      const size = n - 1;
      let i = 0;
      while (true) {
        let l = (i << 1) + 1;
        if (l >= size) break;
        const r = l + 1;
        let s = (r < size && fs[r] < fs[l]) ? r : l;
        if (fs[s] >= lastF) break;
        ids[i] = ids[s];
        fs[i] = fs[s];
        i = s;
      }
      ids[i] = lastId;
      fs[i] = lastF;
    }
    return topId;
  }
}

const MANEUVER_LABELS = {
  left: '左转',
  right: '右转',
  uturn: '掉头',
  ramp_enter: '驶入匝道',
  ramp_exit: '驶出匝道',
  roundabout_enter: '进入环岛',
  roundabout_exit: '环岛驶出',
  straight: '直行',
  arrive: '到达目标',
};

function getFreeBase(edge) {
  return (edge.freeTime || 0) + (edge.signalDelaySec || 0);
}

function getLiveEdgeTime(edge, edgeId, edgeTravelTime) {
  const freeBase = getFreeBase(edge);
  if (edgeTravelTime && edgeId < edgeTravelTime.length) {
    const t = edgeTravelTime[edgeId];
    if (Number.isFinite(t) && t > 0) return t;
  }
  return Math.max(0.05, freeBase);
}

function computeSearchEdgeCost(edge, edgeId, edgeTravelTime, seed, presetId, diversityStrength) {
  const freeBase = getFreeBase(edge);
  let baseT = getLiveEdgeTime(edge, edgeId, edgeTravelTime);
  if (presetId === 'aggressive' && freeBase > 0 && baseT > freeBase * 1.15) {
    baseT = freeBase * 1.15 + (baseT - freeBase * 1.15) * 1.15;
  }
  if (presetId === 'cautious') {
    if (edge.roadClass === 1) baseT *= 1.08;
    else if (edge.roadClass === 4) baseT *= 0.94;
  }
  return baseT * edgeDiversityMul(seed, edgeId, presetId, diversityStrength);
}

function findTurn(outgoing, fromEdge, toEdge) {
  if (!outgoing) return null;
  const list = outgoing[fromEdge];
  if (!list) return null;
  for (let i = 0; i < list.length; i++) {
    if (list[i].toEdge === toEdge) return list[i];
  }
  return null;
}

function getEdgeEndPoint(roadGraph, edgeId) {
  const edge = roadGraph.edges[edgeId];
  if (edge && edge.points && edge.points.length > 0) {
    const p = edge.points[edge.points.length - 1];
    return { x: p.x, y: p.y, level: edge.toLevel != null ? edge.toLevel : (edge.level || 0) };
  }
  if (typeof roadGraph.getEdgePointAtS === 'function') {
    return roadGraph.getEdgePointAtS(edgeId, edge ? edge.length : 0);
  }
  const node = roadGraph.nodes && edge ? roadGraph.nodes[edge.toNode] : null;
  return node
    ? { x: node.x, y: node.y, level: node.level || 0 }
    : { x: 0, y: 0, level: 0 };
}

function getEdgeLatOffset(edge) {
  if (!edge || !edge.isTwoWay || edge.isOneWay) return 0;
  const hw = edge.halfWidth || (edge.width != null ? edge.width * 0.5 : 0) || 3.5;
  return hw * 0.5;
}

function getPointLevel(p, edge, levelFallback) {
  return p.level != null
    ? p.level
    : (p.uElev != null && edge.fromLevel != null && edge.toLevel != null
      ? edge.fromLevel + (edge.toLevel - edge.fromLevel) * p.uElev
      : levelFallback);
}

function getPointTangent(pts, j, fallbackDx = 1, fallbackDy = 0) {
  const p = pts[j];
  if (p && p.dx != null && p.dy != null) {
    return { dx: p.dx, dy: p.dy };
  }
  const a = j > 0 ? pts[j - 1] : pts[j];
  const b = j < pts.length - 1 ? pts[j + 1] : pts[j];
  if (a && b && a !== b) {
    const len = Math.hypot(b.x - a.x, b.y - a.y);
    if (len > 1e-6) return { dx: (b.x - a.x) / len, dy: (b.y - a.y) / len };
  }
  return { dx: fallbackDx, dy: fallbackDy };
}

function buildPolyline(roadGraph, edgeIds, startS, goalS, maxPoints = 120) {
  const raw = [];
  const edges = roadGraph.edges;
  const outgoing = roadGraph.outgoing;
  const lastIdx = edgeIds.length - 1;

  for (let i = 0; i < edgeIds.length; i++) {
    const eId = edgeIds[i];
    const edge = edges[eId];
    const pts = edge && edge.points;
    if (!pts || pts.length === 0) continue;

    const minS = i === 0 ? startS : -Infinity;
    const maxS = i === lastIdx ? goalS : Infinity;
    const levelFallback = edge.level || 0;
    const latOff = getEdgeLatOffset(edge);

    if (i === 0 && typeof roadGraph.getEdgePointAtS === 'function') {
      const sp = roadGraph.getEdgePointAtS(eId, startS);
      if (sp) {
        const st = (sp.dx != null && sp.dy != null) ? { dx: sp.dx, dy: sp.dy } : getPointTangent(pts, 0, 1, 0);
        const sx = sp.x - st.dy * latOff;
        const sy = sp.y + st.dx * latOff;
        raw.push([sx, sy, sp.level != null ? sp.level : levelFallback]);
      }
    }

    for (let j = 0; j < pts.length; j++) {
      const p = pts[j];
      const ps = p.s != null ? p.s : 0;
      if (ps < minS - 1e-3 || ps > maxS + 1e-3) continue;
      const lvl = getPointLevel(p, edge, levelFallback);
      const t = getPointTangent(pts, j, 1, 0);
      const px = p.x - t.dy * latOff;
      const py = p.y + t.dx * latOff;
      const prev = raw.length > 0 ? raw[raw.length - 1] : null;
      if (!prev || Math.hypot(px - prev[0], py - prev[1]) > 0.2) {
        raw.push([px, py, lvl]);
      }
    }

    if (i === lastIdx && typeof roadGraph.getEdgePointAtS === 'function') {
      const gp = roadGraph.getEdgePointAtS(eId, goalS);
      if (gp) {
        const gt = (gp.dx != null && gp.dy != null)
          ? { dx: gp.dx, dy: gp.dy }
          : getPointTangent(pts, pts.length - 1, 1, 0);
        const gx = gp.x - gt.dy * latOff;
        const gy = gp.y + gt.dx * latOff;
        const prev = raw.length > 0 ? raw[raw.length - 1] : null;
        if (!prev || Math.hypot(gx - prev[0], gy - prev[1]) > 0.2) {
          raw.push([gx, gy, gp.level != null ? gp.level : levelFallback]);
        }
      }
    }

    if (i < lastIdx) {
      const nextId = edgeIds[i + 1];
      const turn = findTurn(outgoing, eId, nextId);
      if (turn && turn.turnType === 'uturn') {
        const nextEdge = edges[nextId];
        const nextPts = nextEdge && nextEdge.points;
        if (nextPts && nextPts.length > 0) {
          const endRaw = pts[pts.length - 1];
          const endTan = getPointTangent(pts, pts.length - 1, 1, 0);
          const endLen = Math.hypot(endTan.dx, endTan.dy);
          const fdx = endLen > 1e-6 ? endTan.dx / endLen : 1;
          const fdy = endLen > 1e-6 ? endTan.dy / endLen : 0;
          const ax = endRaw.x - fdy * latOff;
          const ay = endRaw.y + fdx * latOff;
          const endLvl = getPointLevel(endRaw, edge, levelFallback);

          const nextLatOff = getEdgeLatOffset(nextEdge);
          const nextFallbackLvl = nextEdge.level || 0;
          const nextStartRaw = nextPts[0];
          const nextTan = getPointTangent(nextPts, 0, -fdx, -fdy);
          const nextLen = Math.hypot(nextTan.dx, nextTan.dy);
          const ndx = nextLen > 1e-6 ? nextTan.dx / nextLen : -fdx;
          const ndy = nextLen > 1e-6 ? nextTan.dy / nextLen : -fdy;
          const bx = nextStartRaw.x - ndy * nextLatOff;
          const by = nextStartRaw.y + ndx * nextLatOff;
          const nextLvl = getPointLevel(nextStartRaw, nextEdge, nextFallbackLvl);

          const cx = (ax + bx) * 0.5;
          const cy = (ay + by) * 0.5;
          const rx = ax - cx;
          const ry = ay - cy;
          const r = Math.hypot(rx, ry);
          if (r > 0.05) {
            for (let k = 1; k <= 5; k++) {
              const ang = (Math.PI * k) / 6;
              const cosA = Math.cos(ang);
              const sinA = Math.sin(ang);
              const px = cx + rx * cosA + fdx * r * sinA;
              const py = cy + ry * cosA + fdy * r * sinA;
              const plv = endLvl + (nextLvl - endLvl) * (k / 6);
              raw.push([px, py, plv]);
            }
          }
        }
      }
    }
  }

  if (raw.length <= maxPoints) return raw;

  const out = [];
  const step = (raw.length - 1) / (maxPoints - 1);
  for (let i = 0; i < maxPoints - 1; i++) {
    out.push(raw[Math.round(i * step)]);
  }
  out.push(raw[raw.length - 1]);
  return out;
}

function buildRouteObject(roadGraph, edgeIds, startS, goalEdgeId, goalS, goalPose, goalRadius, edgeTravelTime) {
  const edges = roadGraph.edges;
  const outgoing = roadGraph.outgoing;
  const n = edgeIds.length;
  const lastIdx = n - 1;

  // Tail distance from END of edgeIds[i] to goal (last entry = 0)
  const tailDistByIndex = new Float32Array(n);
  if (n > 1) {
    tailDistByIndex[lastIdx - 1] = clamp(goalS, 0, edges[edgeIds[lastIdx]].length || 0);
    for (let i = lastIdx - 2; i >= 0; i--) {
      tailDistByIndex[i] = tailDistByIndex[i + 1] + (edges[edgeIds[i + 1]].length || 0);
    }
  }

  // Total length from startS on edgeIds[0] to goalS on edgeIds[lastIdx]
  let totalLength = 0;
  if (n === 1) {
    totalLength = Math.max(0, goalS - startS);
  } else {
    totalLength = Math.max(0, (edges[edgeIds[0]].length || 0) - startS) + tailDistByIndex[0];
  }

  // Maneuvers along route
  const maneuvers = [];
  let cumDist = 0;
  let inRoundabout = false;
  let roundaboutExitCount = 0;

  for (let i = 0; i < lastIdx; i++) {
    const curId = edgeIds[i];
    const nextId = edgeIds[i + 1];
    const curEdge = edges[curId];
    const curLen = curEdge.length || 0;
    const segLen = i === 0 ? Math.max(0, curLen - startS) : curLen;
    cumDist += segLen;

    const turn = findTurn(outgoing, curId, nextId);
    const turnType = turn ? (turn.turnType || 'straight') : 'straight';

    if (turnType === 'roundabout_enter') {
      inRoundabout = true;
      roundaboutExitCount = 1;
      const pt = getEdgeEndPoint(roadGraph, curId);
      maneuvers.push({
        index: i,
        edgeId: curId,
        turnType,
        label: MANEUVER_LABELS.roundabout_enter,
        x: pt.x,
        y: pt.y,
        level: pt.level,
        distFromStart: cumDist,
      });
      continue;
    }

    if (turnType === 'roundabout_loop') {
      if (!inRoundabout) {
        inRoundabout = true;
        roundaboutExitCount = 1;
      }
      roundaboutExitCount++;
      continue;
    }

    if (turnType === 'roundabout_exit') {
      const pt = getEdgeEndPoint(roadGraph, curId);
      const label = inRoundabout && roundaboutExitCount >= 1
        ? `第 ${roundaboutExitCount} 出口`
        : MANEUVER_LABELS.roundabout_exit;
      inRoundabout = false;
      roundaboutExitCount = 0;
      maneuvers.push({
        index: i,
        edgeId: curId,
        turnType,
        label,
        x: pt.x,
        y: pt.y,
        level: pt.level,
        distFromStart: cumDist,
      });
      continue;
    }

    if (turnType === 'straight') continue;

    const pt = getEdgeEndPoint(roadGraph, curId);
    maneuvers.push({
      index: i,
      edgeId: curId,
      turnType,
      label: MANEUVER_LABELS[turnType] || MANEUVER_LABELS.straight,
      x: pt.x,
      y: pt.y,
      level: pt.level,
      distFromStart: cumDist,
    });
  }

  maneuvers.push({
    index: lastIdx,
    edgeId: goalEdgeId,
    turnType: 'arrive',
    label: MANEUVER_LABELS.arrive,
    x: goalPose.x,
    y: goalPose.y,
    level: goalPose.level || 0,
    distFromStart: totalLength,
  });

  const polyline = buildPolyline(roadGraph, edgeIds, startS, goalS, 120);

  const route = {
    edgeIds,
    startS,
    goalEdgeId,
    goalS,
    goal: {
      x: goalPose.x,
      y: goalPose.y,
      radius: goalRadius,
      level: goalPose.level || 0,
    },
    totalLength,
    etaSec: 0,
    tailDistByIndex,
    maneuvers,
    polyline,
  };

  route.etaSec = computeRemainingEta(roadGraph, route, 0, startS, edgeTravelTime);
  return route;
}

function computeRemainingEta(roadGraph, route, cursor, curS, edgeTravelTime) {
  const edgeIds = route.edgeIds;
  const n = edgeIds.length;
  if (n === 0) return Infinity;
  const edges = roadGraph.edges;
  const outgoing = roadGraph.outgoing;
  const lastIdx = n - 1;
  const idx = clamp(cursor | 0, 0, lastIdx);

  if (idx === lastIdx) {
    const eId = edgeIds[idx];
    const edge = edges[eId];
    const len = Math.max(0.01, edge.length || 0);
    const goalS = route.goalS != null ? route.goalS : len;
    const remLen = Math.max(0, goalS - curS);
    return getLiveEdgeTime(edge, eId, edgeTravelTime) * clamp(remLen / len, 0, 1);
  }

  let eta = 0;
  for (let i = idx; i < n; i++) {
    const eId = edgeIds[i];
    const edge = edges[eId];
    const len = Math.max(0.01, edge.length || 0);
    const tEdge = getLiveEdgeTime(edge, eId, edgeTravelTime);

    if (i === idx) {
      eta += tEdge * clamp((len - curS) / len, 0, 1);
    } else if (i === lastIdx) {
      const goalS = route.goalS != null ? route.goalS : len;
      eta += tEdge * clamp(goalS / len, 0, 1);
    } else {
      eta += tEdge;
    }

    if (i < lastIdx) {
      const turn = findTurn(outgoing, eId, edgeIds[i + 1]);
      if (turn && turn.turnPenaltySec) eta += turn.turnPenaltySec;
    }
  }
  return eta;
}

function getVehicleSOnEdge(roadGraph, edgeId, vehicle, fallbackS = 0) {
  if (!vehicle || typeof roadGraph.projectPointOnEdge !== 'function') return fallbackS;
  const edge = roadGraph.edges[edgeId];
  const proj = roadGraph.projectPointOnEdge(edgeId, vehicle.x, vehicle.y);
  if (!proj) return fallbackS;
  return clamp(proj.s, 0, edge ? (edge.length || 0) : proj.s);
}

/**
 * Estimate remaining travel time from edgeCursor along route using live edgeTravelTime.
 * @param {object} roadGraph
 * @param {object} route
 * @param {number} edgeCursor
 * @param {object} vehicle
 * @param {Float32Array|null} edgeTravelTime
 * @returns {number}
 */
export function estimateRouteEta(roadGraph, route, edgeCursor, vehicle, edgeTravelTime) {
  if (!roadGraph || !route || !route.edgeIds || route.edgeIds.length === 0) return Infinity;
  const idx = clamp(edgeCursor | 0, 0, route.edgeIds.length - 1);
  const fallbackS = (idx === 0 && route.startS != null) ? route.startS : 0;
  const curS = getVehicleSOnEdge(roadGraph, route.edgeIds[idx], vehicle, fallbackS);
  return computeRemainingEta(roadGraph, route, idx, curS, edgeTravelTime);
}

function computeRemainingDist(roadGraph, route, edgeCursor, vehicle) {
  if (!roadGraph || !route || !route.edgeIds || route.edgeIds.length === 0) return 0;
  const edgeIds = route.edgeIds;
  const lastIdx = edgeIds.length - 1;
  const idx = clamp(edgeCursor | 0, 0, lastIdx);
  const curEdge = roadGraph.edges[edgeIds[idx]];
  const fallbackS = (idx === 0 && route.startS != null) ? route.startS : 0;
  const curS = getVehicleSOnEdge(roadGraph, edgeIds[idx], vehicle, fallbackS);

  if (idx === lastIdx) {
    const goalS = route.goalS != null ? route.goalS : (curEdge.length || 0);
    return Math.max(0, goalS - curS);
  }
  const tail = route.tailDistByIndex ? route.tailDistByIndex[idx] : 0;
  return Math.max(0, (curEdge.length || 0) - curS) + tail;
}

function routesDiffer(candRoute, curRoute, edgeCursor) {
  const a = candRoute.edgeIds;
  const b = curRoute.edgeIds;
  const remLen = b.length - edgeCursor;
  if (a.length !== remLen) return true;
  for (let i = 0; i < a.length; i++) {
    if (a[i] !== b[edgeCursor + i]) return true;
  }
  return false;
}

/**
 * Plan a turn-by-turn route on the road graph using edge-based A*.
 * @param {object} roadGraph
 * @param {object} startPose { x, y, theta, level }
 * @param {object} goalPose  { x, y, level }
 * @param {Float32Array|null} edgeTravelTime
 * @param {object} [opts]
 * @returns {object|null} NavigationRoute
 */
export function planTbtRoute(roadGraph, startPose, goalPose, edgeTravelTime, opts = {}) {
  if (!roadGraph || roadGraph.enabled === false || !startPose || !goalPose) return null;
  const edges = roadGraph.edges;
  const outgoing = roadGraph.outgoing;
  const edgeCount = roadGraph.edgeCount != null ? roadGraph.edgeCount : (edges ? edges.length : 0);
  if (edgeCount === 0) return null;

  const seed = opts.seed != null ? opts.seed : 2026;
  const presetId = opts.presetId || 'balanced';
  const diversityStrength = opts.diversityStrength != null ? opts.diversityStrength : 0.12;
  const forcedStartEdgeId = opts.forcedStartEdgeId != null ? opts.forcedStartEdgeId : -1;
  const forcedPrevEdgeId = opts.prevEdgeId != null ? opts.prevEdgeId : -1;
  const goalRadius = opts.goalRadius != null ? opts.goalRadius : 5.0;

  // 1. Resolve start edge and startS
  let startEdgeId = -1;
  let startS = 0;
  const startLevel = startPose.level || 0;

  if (forcedStartEdgeId >= 0 && forcedStartEdgeId < edgeCount) {
    startEdgeId = forcedStartEdgeId;
    const proj = roadGraph.projectPointOnEdge(startEdgeId, startPose.x, startPose.y);
    startS = proj ? clamp(proj.s, 0, edges[startEdgeId].length || 0) : 0;
  } else {
    const match = roadGraph.matchPose(startPose.x, startPose.y, startPose.theta || 0, startLevel);
    if (match && match.edgeId >= 0 && match.edgeId < edgeCount) {
      startEdgeId = match.edgeId;
      startS = clamp(match.s, 0, edges[startEdgeId].length || 0);
    } else {
      const cands = roadGraph.findCandidateEdgesForPoint(startPose.x, startPose.y, startLevel, 28);
      if (!cands || cands.length === 0) return null;
      const cos = Math.cos(startPose.theta || 0);
      const sin = Math.sin(startPose.theta || 0);
      let bestScore = Infinity;
      for (let i = 0; i < cands.length; i++) {
        const c = cands[i];
        if (c.edgeId < 0 || c.edgeId >= edgeCount) continue;
        const pt = roadGraph.getEdgePointAtS(c.edgeId, c.s);
        const dirDot = pt ? (pt.dx * cos + pt.dy * sin) : 0;
        const score = c.dist - dirDot * 6.0;
        if (score < bestScore) {
          bestScore = score;
          startEdgeId = c.edgeId;
          startS = clamp(c.s, 0, edges[c.edgeId].length || 0);
        }
      }
    }
  }
  if (startEdgeId < 0) return null;

  // 2. Resolve goal candidate edges (side-aware when onSide is provided)
  const goalLevel = goalPose.level || 0;
  const goalCands = roadGraph.findCandidateEdgesForPoint(goalPose.x, goalPose.y, goalLevel, 28);
  if (!goalCands || goalCands.length === 0) return null;

  let hasOnSide = false;
  let minOnSideDist = Infinity;
  let minGoalDist = Infinity;
  for (let i = 0; i < goalCands.length; i++) {
    const c = goalCands[i];
    const d = c.sideDist != null ? c.sideDist : c.dist;
    if (d < minGoalDist) minGoalDist = d;
    if (c.onSide === true) {
      hasOnSide = true;
      if (d < minOnSideDist) minOnSideDist = d;
    }
  }

  const goalMap = new Map();
  for (let i = 0; i < goalCands.length; i++) {
    const c = goalCands[i];
    if (c.edgeId < 0 || c.edgeId >= edgeCount) continue;
    const d = c.sideDist != null ? c.sideDist : c.dist;
    if (hasOnSide) {
      if (c.onSide !== true || d > minOnSideDist + 1.2) continue;
    } else {
      if (d > minGoalDist + 6.0) continue;
    }
    const prev = goalMap.get(c.edgeId);
    if (!prev || d < prev.sideDist || (d === prev.sideDist && c.dist < prev.dist)) {
      goalMap.set(c.edgeId, {
        s: clamp(c.s, 0, edges[c.edgeId].length || 0),
        dist: c.dist,
        sideDist: d,
      });
    }
  }
  if (goalMap.size === 0) return null;

  // 3. Same-edge forward shortcut
  const startGoalInfo = goalMap.get(startEdgeId);
  if (startGoalInfo && startGoalInfo.s >= startS - 2.0) {
    const finalGoalS = clamp(Math.max(startS, startGoalInfo.s), 0, edges[startEdgeId].length || 0);
    return buildRouteObject(
      roadGraph,
      [startEdgeId],
      startS,
      startEdgeId,
      finalGoalS,
      goalPose,
      goalRadius,
      edgeTravelTime
    );
  }

  // 4. Edge-based A*
  const maxSpeed = Math.max(1.0, roadGraph.maxSpeedLimit || 15.0);
  const hScale = 0.85 / maxSpeed;

  const gScore = new Float64Array(edgeCount);
  gScore.fill(Infinity);
  const cameFrom = new Int32Array(edgeCount);
  cameFrom.fill(-1);
  const closed = new Uint8Array(edgeCount);
  const edgeCostCache = new Float64Array(edgeCount);
  edgeCostCache.fill(-1);

  const getCost = (eId) => {
    let c = edgeCostCache[eId];
    if (c < 0) {
      c = computeSearchEdgeCost(edges[eId], eId, edgeTravelTime, seed, presetId, diversityStrength);
      edgeCostCache[eId] = c;
    }
    return c;
  };

  const heuristic = (eId) => {
    const ep = getEdgeEndPoint(roadGraph, eId);
    return Math.hypot(ep.x - goalPose.x, ep.y - goalPose.y) * hScale;
  };

  const startEdge = edges[startEdgeId];
  const startLen = Math.max(0.01, startEdge.length || 0);
  const startRemFrac = clamp((startLen - startS) / startLen, 0, 1);
  gScore[startEdgeId] = getCost(startEdgeId) * startRemFrac;

  const heap = new MinHeap();
  heap.push(startEdgeId, gScore[startEdgeId] + heuristic(startEdgeId));

  let bestGoalG = Infinity;
  let bestGoalEdge = -1;
  let bestGoalPrev = -1;
  let bestGoalS = 0;

  while (heap.size > 0) {
    if (heap.peekF() >= bestGoalG) break;
    const u = heap.popId();
    if (closed[u]) continue;
    closed[u] = 1;

    const uG = gScore[u];
    const outs = outgoing ? outgoing[u] : null;
    if (!outs || outs.length === 0) continue;

    const uEdge = edges[u];
    const uLpd = Math.max(1, uEdge.lanesPerDir || 1);
    const prevU = cameFrom[u] >= 0 ? cameFrom[u] : (u === startEdgeId ? forcedPrevEdgeId : -1);
    let shortRampWeaveBase = false;
    if (prevU >= 0 && uLpd >= 2 && edges[prevU] && edges[prevU].kind === 'ramp') {
      const prevTurn = findTurn(outgoing, prevU, u);
      const minWeaveDist = 16.0 + (uLpd - 1) * 14.0;
      if (prevTurn && prevTurn.turnType === 'ramp_exit' && (uEdge.length || 0) < minWeaveDist) {
        shortRampWeaveBase = true;
      }
    }

    for (let i = 0; i < outs.length; i++) {
      const turn = outs[i];
      const v = turn.toEdge;
      if (v < 0 || v >= edgeCount) continue;

      let turnPen = turn.turnPenaltySec || 0;
      if (shortRampWeaveBase && (turn.turnType === 'left' || turn.turnType === 'uturn')) {
        turnPen += 75.0;
      }
      const vCost = getCost(v);
      const vEdge = edges[v];
      const vLen = Math.max(0.01, vEdge.length || 0);

      // Check goal arrival along edge v (also handles looping back onto startEdgeId when goalS < startS - 2.0)
      const gInfo = goalMap.get(v);
      if (gInfo) {
        const arriveFrac = clamp(gInfo.s / vLen, 0, 1);
        const arriveG = uG + turnPen + vCost * arriveFrac;
        if (arriveG < bestGoalG) {
          bestGoalG = arriveG;
          bestGoalEdge = v;
          bestGoalPrev = u;
          bestGoalS = gInfo.s;
        }
      }

      if (closed[v]) continue;
      const tentativeG = uG + turnPen + vCost;
      if (tentativeG < gScore[v] && tentativeG < bestGoalG) {
        gScore[v] = tentativeG;
        cameFrom[v] = u;
        heap.push(v, tentativeG + heuristic(v));
      }
    }
  }

  if (bestGoalEdge < 0) return null;

  // Reconstruct edge sequence cleanly (even when bestGoalEdge === startEdgeId loop-back)
  const edgeIds = [bestGoalEdge];
  let cur = bestGoalPrev;
  let guard = edgeCount + 2;
  while (cur >= 0 && guard-- > 0) {
    edgeIds.push(cur);
    if (cur === startEdgeId) break;
    cur = cameFrom[cur];
  }
  edgeIds.reverse();

  return buildRouteObject(
    roadGraph,
    edgeIds,
    startS,
    bestGoalEdge,
    bestGoalS,
    goalPose,
    goalRadius,
    edgeTravelTime
  );
}

/**
 * Per-agent rolling TBT navigation session with corridor flow-field windowing
 * and hysteresis-gated dynamic congestion rerouting.
 */
export class NavSession {
  /**
   * @param {object} params
   * @param {object} params.roadGraph
   * @param {object} params.costmap
   * @param {object} params.corridorCache
   * @param {number} [params.seed=2026]
   * @param {string} [params.presetId='balanced']
   * @param {number} [params.diversityStrength=0.12]
   */
  constructor({ roadGraph, costmap, corridorCache, seed = 2026, presetId = 'balanced', diversityStrength = 0.12 }) {
    this.roadGraph = roadGraph;
    this.costmap = costmap;
    this.corridorCache = corridorCache;
    this.seed = seed;
    this.presetId = presetId;
    this.diversityStrength = diversityStrength;

    this.route = null;
    this.edgeCursor = 0;
    this.activeFlowField = null;
    this.nextRerouteTime = 0;
    this.rerouteCount = 0;
    this.lastRerouteSimTime = -Infinity;
    this.lastSavedSec = 0;
    this.offCorridor = false;
    this.goal = null;

    // Deterministic interval in [4.5, 6.5] derived from seed
    const u = (hashPairSigned(seed, 0x517cc1b7) + 1) * 0.5;
    this.rerouteIntervalBase = 4.5 + u * 2.0;
  }

  _staggerOffset() {
    const u = (hashPairSigned(this.seed, 0x2f6e2b1) + 1) * 0.5;
    return 1.5 + u * Math.max(0.5, this.rerouteIntervalBase - 1.5);
  }

  _rebuildFlowField() {
    if (!this.corridorCache || !this.route) return null;
    return this.corridorCache.getForRouteWindow(this.costmap, this.roadGraph, this.route, this.edgeCursor);
  }

  /**
   * Plan a new goal for this session.
   * @returns {boolean} true if a route was found
   */
  planGoal(vehicle, goal, edgeTravelTime, simTime = 0) {
    if (!this.roadGraph || !vehicle || !goal) return false;
    const goalRadius = goal.radius != null ? goal.radius : 5.0;
    const route = planTbtRoute(this.roadGraph, vehicle, goal, edgeTravelTime, {
      seed: this.seed,
      presetId: this.presetId,
      diversityStrength: this.diversityStrength,
      goalRadius,
    });
    if (!route) return false;

    this.route = route;
    this.goal = route.goal;
    this.edgeCursor = 0;
    this.offCorridor = false;
    this.nextRerouteTime = simTime + this._staggerOffset();
    this.activeFlowField = this._rebuildFlowField();
    return true;
  }

  /**
   * Advance route cursor, refresh corridor flow field window, and check dynamic congestion reroute.
   * @returns {{ flowField: object|null, rerouted: boolean, offCorridor: boolean, cursorAdvanced: boolean }}
   */
  update(vehicle, edgeTravelTime, edgeSpeedRatio, simTime = 0, opts = {}) {
    void edgeSpeedRatio;
    if (!this.route || !vehicle || !this.roadGraph) {
      return {
        flowField: this.activeFlowField,
        rerouted: false,
        offCorridor: this.offCorridor,
        cursorAdvanced: false,
      };
    }

    const rg = this.roadGraph;
    const edges = rg.edges;
    const edgeIds = this.route.edgeIds;
    const maxIdx = Math.min(edgeIds.length - 1, this.edgeCursor + 3);
    const vLevel = vehicle.level || 0;
    const cos = Math.cos(vehicle.theta || 0);
    const sin = Math.sin(vehicle.theta || 0);

    // 1. Advance edgeCursor forward (never backwards)
    let bestIdx = this.edgeCursor;
    let bestDist = Infinity;

    for (let idx = this.edgeCursor; idx <= maxIdx; idx++) {
      const eId = edgeIds[idx];
      const edge = edges[eId];
      if (!edge) continue;

      const lvl = edge.level || 0;
      const fromLvl = edge.fromLevel != null ? edge.fromLevel : lvl;
      const toLvl = edge.toLevel != null ? edge.toLevel : lvl;
      const isRampEdge = edge.kind === 'ramp' || fromLvl !== toLvl;
      const levelOk = isRampEdge
        ? (vLevel === fromLvl || vLevel === toLvl)
        : (vLevel === lvl);
      if (!levelOk) continue;

      const proj = rg.projectPointOnEdge(eId, vehicle.x, vehicle.y);
      if (!proj) continue;
      const hw = edge.halfWidth != null ? edge.halfWidth : (edge.width != null ? edge.width * 0.5 : 3.5);
      if (proj.dist > hw + 12.0) continue;

      const isTwoWay = Boolean(edge.isTwoWay && !edge.isOneWay);
      const dirDot = cos * proj.dx + sin * proj.dy;
      const projX = proj.projX != null ? proj.projX : vehicle.x;
      const projY = proj.projY != null ? proj.projY : vehicle.y;
      const lateral = (vehicle.x - projX) * (-proj.dy) + (vehicle.y - projY) * proj.dx;

      if (idx > this.edgeCursor) {
        if (isTwoWay && dirDot <= 0.35) continue;
        if (!isTwoWay && dirDot <= 0.25) continue;
        let crossesUturn = false;
        let skipsRamp = false;
        for (let t = this.edgeCursor; t < idx; t++) {
          const midE = edges[edgeIds[t]];
          if (t > this.edgeCursor && midE && (midE.kind === 'ramp' || midE.fromLevel !== midE.toLevel)) {
            skipsRamp = true;
            break;
          }
          const tr = findTurn(rg.outgoing, edgeIds[t], edgeIds[t + 1]);
          if (tr && tr.turnType === 'uturn') {
            crossesUturn = true;
            break;
          }
        }
        if (skipsRamp) continue;
        if (crossesUturn && (dirDot <= 0.45 || lateral < -1.0)) continue;
      }

      const allowMatch = (idx === this.edgeCursor && isTwoWay)
        ? (dirDot > 0.15)
        : (dirDot > 0.15 || proj.dist < hw + 3.0);

      if (allowMatch) {
        if (proj.dist < bestDist - 0.05) {
          bestDist = proj.dist;
          bestIdx = idx;
        }
      }
    }

    const cursorAdvanced = bestIdx > this.edgeCursor;
    if (cursorAdvanced) {
      this.edgeCursor = bestIdx;
    }

    // 2. Check off-corridor status
    const curEdgeId = edgeIds[this.edgeCursor];
    const curEdge = edges[curEdgeId];
    const curProj = rg.projectPointOnEdge(curEdgeId, vehicle.x, vehicle.y);
    const curHw = curEdge.halfWidth != null ? curEdge.halfWidth : (curEdge.width != null ? curEdge.width * 0.5 : 3.5);
    const outsideCorridor = (this.activeFlowField && typeof this.activeFlowField.isInsideCorridor === 'function')
      ? !this.activeFlowField.isInsideCorridor(vehicle.x, vehicle.y, vLevel)
      : false;

    if (outsideCorridor && curProj && curProj.dist > curHw + 8.0) {
      this.onOffCorridor(vehicle, simTime);
    } else {
      this.offCorridor = false;
    }

    // 3. Refresh rolling corridor flow field if needed
    if (cursorAdvanced || !this.activeFlowField) {
      this.activeFlowField = this._rebuildFlowField();
    }

    // 4. Dynamic congestion reroute with hysteresis
    let rerouted = false;
    if (simTime >= this.nextRerouteTime) {
      this.nextRerouteTime = simTime + this.rerouteIntervalBase;
      const remDist = computeRemainingDist(rg, this.route, this.edgeCursor, vehicle);
      const isSpecialEdge = curEdge.kind === 'ramp' || curEdge.kind === 'roundabout';

      if (!opts.inJunctionBox && !isSpecialEdge && remDist >= 28.0 && this.edgeCursor < edgeIds.length - 1) {
        const startLevel = curEdge.toLevel != null ? curEdge.toLevel : (curEdge.level || 0);
        const candRoute = planTbtRoute(
          rg,
          { x: vehicle.x, y: vehicle.y, theta: vehicle.theta, level: startLevel },
          this.route.goal,
          edgeTravelTime,
          {
            seed: this.seed,
            presetId: this.presetId,
            diversityStrength: this.diversityStrength,
            forcedStartEdgeId: curEdgeId,
            prevEdgeId: this.edgeCursor > 0 ? edgeIds[this.edgeCursor - 1] : -1,
            goalRadius: this.route.goal.radius != null ? this.route.goal.radius : 5.0,
          }
        );

        if (candRoute) {
          const curEta = estimateRouteEta(rg, this.route, this.edgeCursor, vehicle, edgeTravelTime);
          const newEta = estimateRouteEta(rg, candRoute, 0, vehicle, edgeTravelTime);
          if (
            Number.isFinite(curEta) &&
            Number.isFinite(newEta) &&
            newEta < curEta * 0.82 &&
            (curEta - newEta) >= 3.0 &&
            routesDiffer(candRoute, this.route, this.edgeCursor)
          ) {
            this.route = candRoute;
            this.edgeCursor = 0;
            this.activeFlowField = this._rebuildFlowField();
            this.rerouteCount++;
            this.lastSavedSec = curEta - newEta;
            this.lastRerouteSimTime = simTime;
            this.offCorridor = false;
            rerouted = true;
          }
        }
      }
    }

    return {
      flowField: this.activeFlowField,
      rerouted,
      offCorridor: this.offCorridor,
      cursorAdvanced,
    };
  }

  /**
   * Reserved hook when vehicle drifts outside the active corridor.
   * Intentionally does NOT trigger rerouting.
   */
  onOffCorridor(vehicle, simTime) {
    void vehicle;
    void simTime;
    this.offCorridor = true;
  }

  /**
   * Return lightweight JSON / structured-cloneable summary for UI & Worker overlay.
   */
  getSummary(vehicle, edgeTravelTime, edgeSpeedRatio, simTime = 0) {
    void edgeSpeedRatio;
    if (!this.route || !this.roadGraph) {
      return {
        active: false,
        edgeIds: [],
        edgeCursor: 0,
        corridorEdgeIds: [],
        corridorBBox: null,
        goal: this.goal ? { ...this.goal } : null,
        etaSec: 0,
        remainingDist: 0,
        nextManeuver: null,
        rerouteCount: this.rerouteCount,
        lastSavedSec: this.lastSavedSec,
        rerouteHighlight: false,
        offCorridor: false,
        polyline: [],
      };
    }

    const rg = this.roadGraph;
    const edgeIds = this.route.edgeIds;
    const cursor = this.edgeCursor;
    const etaSec = estimateRouteEta(rg, this.route, cursor, vehicle, edgeTravelTime);
    const remainingDist = computeRemainingDist(rg, this.route, cursor, vehicle);

    let nextManeuver = null;
    const maneuvers = this.route.maneuvers;
    if (maneuvers && maneuvers.length > 0) {
      let chosen = maneuvers[maneuvers.length - 1];
      for (let i = 0; i < maneuvers.length; i++) {
        if (maneuvers[i].index >= cursor) {
          chosen = maneuvers[i];
          break;
        }
      }
      const curEdge = rg.edges[edgeIds[cursor]];
      const fallbackS = (cursor === 0 && this.route.startS != null) ? this.route.startS : 0;
      const curS = getVehicleSOnEdge(rg, edgeIds[cursor], vehicle, fallbackS);
      let distM = 0;
      if (chosen.turnType === 'arrive') {
        distM = remainingDist;
      } else if (chosen.index === cursor) {
        distM = Math.max(0, (curEdge.length || 0) - curS);
      } else {
        distM = Math.max(0, (curEdge.length || 0) - curS);
        for (let k = cursor + 1; k <= chosen.index && k < edgeIds.length; k++) {
          distM += rg.edges[edgeIds[k]].length || 0;
        }
      }
      nextManeuver = {
        turnType: chosen.turnType,
        label: chosen.label,
        distM,
        x: chosen.x,
        y: chosen.y,
        level: chosen.level,
      };
    }

    let corridorEdgeIds = [];
    let corridorBBox = null;
    if (this.activeFlowField) {
      const cids = this.activeFlowField.corridorEdgeIds;
      if (Array.isArray(cids)) corridorEdgeIds = cids.slice();
      else if (cids && typeof cids[Symbol.iterator] === 'function') corridorEdgeIds = Array.from(cids);
      const bb = this.activeFlowField.bboxWorld;
      if (bb) corridorBBox = Array.isArray(bb) ? bb.slice() : { ...bb };
    }

    return {
      active: true,
      edgeIds: edgeIds.slice(),
      edgeCursor: cursor,
      corridorEdgeIds,
      corridorBBox,
      goal: this.route.goal ? { ...this.route.goal } : null,
      etaSec: Number.isFinite(etaSec) ? etaSec : 0,
      remainingDist,
      nextManeuver,
      rerouteCount: this.rerouteCount,
      lastSavedSec: this.lastSavedSec,
      rerouteHighlight: (simTime - this.lastRerouteSimTime < 4.0) && this.rerouteCount > 0,
      offCorridor: this.offCorridor,
      polyline: this.route.polyline ? this.route.polyline.map(p => [p[0], p[1], p[2]]) : [],
    };
  }

  /**
   * Lightweight read-only next turn hint for early lane pre-selection.
   */
  getNextTurnHint(vehicle) {
    if (!this.route || !this.route.maneuvers || this.route.maneuvers.length === 0) return null;
    const rg = this.roadGraph;
    const edgeIds = this.route.edgeIds;
    if (!rg || !edgeIds || edgeIds.length === 0) return null;
    const cursor = this.edgeCursor;
    const maneuvers = this.route.maneuvers;
    let chosen = null;
    for (let i = 0; i < maneuvers.length; i++) {
      const m = maneuvers[i];
      if (m.index < cursor) continue;
      if (m.turnType === 'ramp_exit') continue;
      chosen = m;
      break;
    }
    if (!chosen || chosen.turnType === 'arrive') return null;
    const curEdge = rg.edges[edgeIds[cursor]];
    if (!curEdge) return null;
    const fallbackS = (cursor === 0 && this.route.startS != null) ? this.route.startS : 0;
    const curS = getVehicleSOnEdge(rg, edgeIds[cursor], vehicle, fallbackS);
    let distM = Math.max(0, (curEdge.length || 0) - curS);
    if (chosen.index > cursor) {
      for (let k = cursor + 1; k <= chosen.index && k < edgeIds.length; k++) {
        distM += rg.edges[edgeIds[k]].length || 0;
      }
    }
    return {
      turnType: chosen.turnType,
      distM,
      x: chosen.x,
      y: chosen.y,
      level: chosen.level || 0,
    };
  }

  /**
   * Export full deterministic state snapshot.
   */
  exportState() {
    return {
      seed: this.seed,
      presetId: this.presetId,
      diversityStrength: this.diversityStrength,
      rerouteIntervalBase: this.rerouteIntervalBase,
      edgeCursor: this.edgeCursor,
      nextRerouteTime: this.nextRerouteTime,
      rerouteCount: this.rerouteCount,
      lastRerouteSimTime: this.lastRerouteSimTime,
      lastSavedSec: this.lastSavedSec,
      offCorridor: this.offCorridor,
      goal: this.goal ? { ...this.goal } : null,
      route: this.route ? {
        edgeIds: this.route.edgeIds.slice(),
        startS: this.route.startS != null ? this.route.startS : 0,
        goalEdgeId: this.route.goalEdgeId,
        goalS: this.route.goalS,
        goal: this.route.goal ? { ...this.route.goal } : null,
        totalLength: this.route.totalLength,
        etaSec: this.route.etaSec,
        tailDistByIndex: this.route.tailDistByIndex ? Array.from(this.route.tailDistByIndex) : [],
        maneuvers: this.route.maneuvers ? this.route.maneuvers.map(m => ({ ...m })) : [],
        polyline: this.route.polyline ? this.route.polyline.map(p => [p[0], p[1], p[2]]) : [],
      } : null,
    };
  }

  /**
   * Restore full deterministic state snapshot and rebuild activeFlowField.
   */
  importState(snap, edgeTravelTime = null) {
    void edgeTravelTime;
    if (!snap) return;
    this.seed = snap.seed != null ? snap.seed : this.seed;
    this.presetId = snap.presetId || this.presetId;
    this.diversityStrength = snap.diversityStrength != null ? snap.diversityStrength : this.diversityStrength;
    if (snap.rerouteIntervalBase != null) this.rerouteIntervalBase = snap.rerouteIntervalBase;
    this.edgeCursor = snap.edgeCursor | 0;
    this.nextRerouteTime = snap.nextRerouteTime != null ? snap.nextRerouteTime : 0;
    this.rerouteCount = snap.rerouteCount | 0;
    this.lastRerouteSimTime = snap.lastRerouteSimTime != null ? snap.lastRerouteSimTime : -Infinity;
    this.lastSavedSec = snap.lastSavedSec != null ? snap.lastSavedSec : 0;
    this.offCorridor = Boolean(snap.offCorridor);
    this.goal = snap.goal ? { ...snap.goal } : null;

    if (snap.route) {
      this.route = {
        edgeIds: snap.route.edgeIds.slice(),
        startS: snap.route.startS != null ? snap.route.startS : 0,
        goalEdgeId: snap.route.goalEdgeId,
        goalS: snap.route.goalS,
        goal: snap.route.goal ? { ...snap.route.goal } : null,
        totalLength: snap.route.totalLength,
        etaSec: snap.route.etaSec,
        tailDistByIndex: Float32Array.from(snap.route.tailDistByIndex || []),
        maneuvers: snap.route.maneuvers ? snap.route.maneuvers.map(m => ({ ...m })) : [],
        polyline: snap.route.polyline ? snap.route.polyline.map(p => [p[0], p[1], p[2]]) : [],
      };
      this.activeFlowField = this._rebuildFlowField();
    } else {
      this.route = null;
      this.activeFlowField = null;
    }
  }
}
