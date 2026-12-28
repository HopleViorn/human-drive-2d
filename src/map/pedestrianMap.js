const SIDEWALK_CENTER_OFFSET = 1.65;
const SIDEWALK_HALF_WIDTH = 1.05;
const CROSSWALK_WIDTH = 2.2;
const CURB_WAIT_SETBACK = 0.78;
const SIDEWALK_PAVE_PAD = 3.2;

function expandSegmentPoly(x1, y1, x2, y2, width, pad = SIDEWALK_PAVE_PAD) {
  const dx = x2 - x1;
  const dy = y2 - y1;
  const len = Math.hypot(dx, dy) || 1;
  const rx = -dy / len;
  const ry = dx / len;
  const hw = width * 0.5 + pad;
  return [
    [x1 + rx * hw, y1 + ry * hw],
    [x2 + rx * hw, y2 + ry * hw],
    [x2 - rx * hw, y2 - ry * hw],
    [x1 - rx * hw, y1 - ry * hw],
  ];
}

function makeCirclePoly(cx, cy, radius, steps = 32) {
  const pts = [];
  for (let i = 0; i < steps; i++) {
    const a = (i * Math.PI * 2) / steps;
    pts.push([cx + Math.cos(a) * radius, cy + Math.sin(a) * radius]);
  }
  return pts;
}

function findMatchingLight(lights, jx, jy) {
  if (!lights || lights.length === 0) return -1;
  for (let i = 0; i < lights.length; i++) {
    const l = lights[i];
    if (Math.hypot(l.x - jx, l.y - jy) <= 3.5) return i;
  }
  return -1;
}

function findMatchingJunction(junctions, jx, jy) {
  if (!junctions || junctions.length === 0) return -1;
  for (let i = 0; i < junctions.length; i++) {
    const j = junctions[i];
    if (Math.hypot(j.x - jx, j.y - jy) <= 4.0) return i;
  }
  return -1;
}

function createGraphBuilder(trafficLights = [], junctions = []) {
  const nodes = [];
  const edges = [];
  const crosswalks = [];

  const addNode = (x, y, meta = {}) => {
    const id = nodes.length;
    nodes.push({
      id,
      x,
      y,
      isCorner: Boolean(meta.isCorner),
      isBoundary: Boolean(meta.isBoundary),
      adj: [],
    });
    return id;
  };

  const addSidewalkEdge = (a, b, halfWidth = SIDEWALK_HALF_WIDTH) => {
    if (a === b) return -1;
    const na = nodes[a];
    const nb = nodes[b];
    const dx = nb.x - na.x;
    const dy = nb.y - na.y;
    const len = Math.hypot(dx, dy);
    if (len < 0.2) return -1;
    const ux = dx / len;
    const uy = dy / len;
    const id = edges.length;
    edges.push({
      id,
      a,
      b,
      kind: 'sidewalk',
      len,
      halfWidth,
      crosswalkId: -1,
      ux,
      uy,
      nx: -uy,
      ny: ux,
    });
    na.adj.push({ to: b, edgeId: id, len, kind: 'sidewalk' });
    nb.adj.push({ to: a, edgeId: id, len, kind: 'sidewalk' });
    return id;
  };

  const addCrosswalk = (nodeA, nodeB, opts = {}) => {
    const na = nodes[nodeA];
    const nb = nodes[nodeB];
    const dx = nb.x - na.x;
    const dy = nb.y - na.y;
    const length = Math.hypot(dx, dy);
    if (length < 2.0) return -1;
    const ux = dx / length;
    const uy = dy / length;
    const nx = -uy;
    const ny = ux;
    const roadHalfWidth = opts.roadHalfWidth !== undefined ? opts.roadHalfWidth : Math.max(2.0, length * 0.5 - SIDEWALK_CENTER_OFFSET);
    const curbOff = Math.max(0.5, (length - roadHalfWidth * 2) * 0.5);
    const curbA = { x: na.x + ux * curbOff, y: na.y + uy * curbOff };
    const curbB = { x: nb.x - ux * curbOff, y: nb.y - uy * curbOff };
    const waitA = { x: curbA.x - ux * CURB_WAIT_SETBACK, y: curbA.y - uy * CURB_WAIT_SETBACK };
    const waitB = { x: curbB.x + ux * CURB_WAIT_SETBACK, y: curbB.y + uy * CURB_WAIT_SETBACK };
    const cx = (na.x + nb.x) * 0.5;
    const cy = (na.y + nb.y) * 0.5;
    const junctionX = opts.junctionX !== undefined ? opts.junctionX : cx;
    const junctionY = opts.junctionY !== undefined ? opts.junctionY : cy;
    const lightIdx = opts.allowSignal === false ? -1 : findMatchingLight(trafficLights, junctionX, junctionY);
    const junctionIdx = findMatchingJunction(junctions, junctionX, junctionY);
    const signalized = lightIdx >= 0;
    const walkAxis = Math.abs(ux) >= Math.abs(uy) ? 'ew' : 'ns';
    const width = opts.width || CROSSWALK_WIDTH;

    const cwId = crosswalks.length;
    crosswalks.push({
      id: cwId,
      nodeA,
      nodeB,
      x1: na.x,
      y1: na.y,
      x2: nb.x,
      y2: nb.y,
      cx,
      cy,
      ux,
      uy,
      nx,
      ny,
      length,
      roadLength: roadHalfWidth * 2,
      roadHalfWidth,
      width,
      curbA,
      curbB,
      waitA,
      waitB,
      junctionX,
      junctionY,
      junctionIdx,
      lightIdx,
      walkAxis,
      signalized,
    });

    const edgeId = edges.length;
    edges.push({
      id: edgeId,
      a: nodeA,
      b: nodeB,
      kind: 'crosswalk',
      len: length,
      halfWidth: width * 0.48,
      crosswalkId: cwId,
      ux,
      uy,
      nx,
      ny,
    });
    na.adj.push({ to: nodeB, edgeId, len: length, kind: 'crosswalk' });
    nb.adj.push({ to: nodeA, edgeId, len: length, kind: 'crosswalk' });
    return cwId;
  };

  return {
    addNode,
    addSidewalkEdge,
    addCrosswalk,
    build: () => ({ nodes, edges }),
    crosswalks,
  };
}

export function buildGridPedestrianMap({
  worldWidth,
  worldHeight,
  xs,
  ys,
  vWidths,
  hWidths,
  trafficLights = [],
  junctions = [],
}) {
  const rows = ys.length;
  const cols = xs.length;
  const b = createGraphBuilder(trafficLights, junctions);
  const corners = Array.from({ length: rows }, () => new Array(cols));

  for (let r = 0; r < rows; r++) {
    const hOff = hWidths[r] * 0.5 + SIDEWALK_CENTER_OFFSET;
    for (let c = 0; c < cols; c++) {
      const vOff = vWidths[c] * 0.5 + SIDEWALK_CENTER_OFFSET;
      const cx = xs[c];
      const cy = ys[r];
      const nw = b.addNode(cx - vOff, cy - hOff, { isCorner: true });
      const ne = b.addNode(cx + vOff, cy - hOff, { isCorner: true });
      const sw = b.addNode(cx - vOff, cy + hOff, { isCorner: true });
      const se = b.addNode(cx + vOff, cy + hOff, { isCorner: true });
      corners[r][c] = { nw, ne, sw, se };

      b.addCrosswalk(nw, ne, { roadHalfWidth: vWidths[c] * 0.5, junctionX: cx, junctionY: cy });
      b.addCrosswalk(sw, se, { roadHalfWidth: vWidths[c] * 0.5, junctionX: cx, junctionY: cy });
      b.addCrosswalk(nw, sw, { roadHalfWidth: hWidths[r] * 0.5, junctionX: cx, junctionY: cy });
      b.addCrosswalk(ne, se, { roadHalfWidth: hWidths[r] * 0.5, junctionX: cx, junctionY: cy });
    }
  }

  // Horizontal sidewalks + outer stubs
  for (let r = 0; r < rows; r++) {
    const hOff = hWidths[r] * 0.5 + SIDEWALK_CENTER_OFFSET;
    const cy = ys[r];
    for (let c = 0; c < cols - 1; c++) {
      b.addSidewalkEdge(corners[r][c].ne, corners[r][c + 1].nw);
      b.addSidewalkEdge(corners[r][c].se, corners[r][c + 1].sw);
    }
    const wN = b.addNode(4, cy - hOff, { isBoundary: true });
    const wS = b.addNode(4, cy + hOff, { isBoundary: true });
    b.addSidewalkEdge(wN, corners[r][0].nw);
    b.addSidewalkEdge(wS, corners[r][0].sw);
    const eN = b.addNode(worldWidth - 4, cy - hOff, { isBoundary: true });
    const eS = b.addNode(worldWidth - 4, cy + hOff, { isBoundary: true });
    b.addSidewalkEdge(corners[r][cols - 1].ne, eN);
    b.addSidewalkEdge(corners[r][cols - 1].se, eS);
  }

  // Vertical sidewalks + outer stubs
  for (let c = 0; c < cols; c++) {
    const vOff = vWidths[c] * 0.5 + SIDEWALK_CENTER_OFFSET;
    const cx = xs[c];
    for (let r = 0; r < rows - 1; r++) {
      b.addSidewalkEdge(corners[r][c].sw, corners[r + 1][c].nw);
      b.addSidewalkEdge(corners[r][c].se, corners[r + 1][c].ne);
    }
    const nW = b.addNode(cx - vOff, 4, { isBoundary: true });
    const nE = b.addNode(cx + vOff, 4, { isBoundary: true });
    b.addSidewalkEdge(nW, corners[0][c].nw);
    b.addSidewalkEdge(nE, corners[0][c].ne);
    const sW = b.addNode(cx - vOff, worldHeight - 4, { isBoundary: true });
    const sE = b.addNode(cx + vOff, worldHeight - 4, { isBoundary: true });
    b.addSidewalkEdge(corners[rows - 1][c].sw, sW);
    b.addSidewalkEdge(corners[rows - 1][c].se, sE);
  }

  const sidewalkPolygons = [];
  for (let r = 0; r < rows; r++) {
    sidewalkPolygons.push(expandSegmentPoly(-6, ys[r], worldWidth + 6, ys[r], hWidths[r]));
  }
  for (let c = 0; c < cols; c++) {
    sidewalkPolygons.push(expandSegmentPoly(xs[c], -6, xs[c], worldHeight + 6, vWidths[c]));
  }

  return {
    sidewalkPolygons,
    sidewalkGraph: b.build(),
    crosswalks: b.crosswalks,
  };
}

function lineIntersect(p1x, p1y, d1x, d1y, p2x, p2y, d2x, d2y) {
  const denom = d1x * d2y - d1y * d2x;
  const t = ((p2x - p1x) * d2y - (p2y - p1y) * d2x) / denom;
  return { x: p1x + d1x * t, y: p1y + d1y * t };
}

export function buildUrbanGridPedestrianMap({
  worldWidth,
  worldHeight,
  hYs,
  hWidths,
  v1X,
  vXs,
  vWidths,
  roundabout,
  diagonal,
  trafficLights = [],
  junctions = [],
}) {
  const b = createGraphBuilder(trafficLights, junctions);
  const rows = hYs.length;
  const cols = 4;
  const corners = Array.from({ length: rows }, () => new Array(cols));

  const v1Len = Math.hypot(v1X(worldHeight + 6) - v1X(-6), worldHeight + 12);
  const v1Dx = (v1X(worldHeight + 6) - v1X(-6)) / v1Len;
  const v1Dy = (worldHeight + 12) / v1Len;
  // Right normal of downward V1: (-v1Dy, v1Dx) points West; negate for East normal (v1Dy, -v1Dx)
  const v1EastNx = v1Dy;
  const v1EastNy = -v1Dx;

  const diagDxRaw = diagonal.x2 - diagonal.x1;
  const diagDyRaw = diagonal.y2 - diagonal.y1;
  const diagLen = Math.hypot(diagDxRaw, diagDyRaw);
  const diagUx = diagDxRaw / diagLen;
  const diagUy = diagDyRaw / diagLen;
  // Points NW (left of NE-bound vector)
  const diagNwNx = diagUy;
  const diagNwNy = -diagUx;
  // Points SE (right of NE-bound vector)
  const diagSeNx = -diagUy;
  const diagSeNy = diagUx;
  const diagOff = diagonal.width * 0.5 + SIDEWALK_CENTER_OFFSET;

  const makeOrthoCorners = (cx, cy, vW, hW) => {
    const vOff = vW * 0.5 + SIDEWALK_CENTER_OFFSET;
    const hOff = hW * 0.5 + SIDEWALK_CENTER_OFFSET;
    const nw = b.addNode(cx - vOff, cy - hOff, { isCorner: true });
    const ne = b.addNode(cx + vOff, cy - hOff, { isCorner: true });
    const sw = b.addNode(cx - vOff, cy + hOff, { isCorner: true });
    const se = b.addNode(cx + vOff, cy + hOff, { isCorner: true });
    b.addCrosswalk(nw, ne, { roadHalfWidth: vW * 0.5, junctionX: cx, junctionY: cy });
    b.addCrosswalk(sw, se, { roadHalfWidth: vW * 0.5, junctionX: cx, junctionY: cy });
    b.addCrosswalk(nw, sw, { roadHalfWidth: hW * 0.5, junctionX: cx, junctionY: cy });
    b.addCrosswalk(ne, se, { roadHalfWidth: hW * 0.5, junctionX: cx, junctionY: cy });
    return { nw, ne, sw, se };
  };

  const makeSkewedV1Corners = (cy, hW, vW) => {
    const cx = v1X(cy);
    const vOff = vW * 0.5 + SIDEWALK_CENTER_OFFSET;
    const hOff = hW * 0.5 + SIDEWALK_CENTER_OFFSET;
    const pNW = lineIntersect(cx - v1EastNx * vOff, cy - v1EastNy * vOff, v1Dx, v1Dy, 0, cy - hOff, 1, 0);
    const pNE = lineIntersect(cx + v1EastNx * vOff, cy + v1EastNy * vOff, v1Dx, v1Dy, 0, cy - hOff, 1, 0);
    const pSW = lineIntersect(cx - v1EastNx * vOff, cy - v1EastNy * vOff, v1Dx, v1Dy, 0, cy + hOff, 1, 0);
    const pSE = lineIntersect(cx + v1EastNx * vOff, cy + v1EastNy * vOff, v1Dx, v1Dy, 0, cy + hOff, 1, 0);
    const nw = b.addNode(pNW.x, pNW.y, { isCorner: true });
    const ne = b.addNode(pNE.x, pNE.y, { isCorner: true });
    const sw = b.addNode(pSW.x, pSW.y, { isCorner: true });
    const se = b.addNode(pSE.x, pSE.y, { isCorner: true });
    b.addCrosswalk(nw, ne, { roadHalfWidth: vW * 0.5, junctionX: cx, junctionY: cy });
    b.addCrosswalk(sw, se, { roadHalfWidth: vW * 0.5, junctionX: cx, junctionY: cy });
    b.addCrosswalk(nw, sw, { roadHalfWidth: hW * 0.5, junctionX: cx, junctionY: cy });
    b.addCrosswalk(ne, se, { roadHalfWidth: hW * 0.5, junctionX: cx, junctionY: cy });
    return { nw, ne, sw, se };
  };

  // Standard 4-way intersections
  for (let r = 0; r < rows; r++) {
    for (let c = 0; c < cols; c++) {
      // Skip central roundabout (1,1) and the two 5-way diagonal intersections (0,3) & (1,2)
      if ((r === 1 && c === 1) || (r === 0 && c === 3) || (r === 1 && c === 2)) continue;
      if (c === 1) {
        corners[r][c] = makeSkewedV1Corners(hYs[r], hWidths[r], vWidths[c]);
      } else {
        corners[r][c] = makeOrthoCorners(vXs[c], hYs[r], vWidths[c], hWidths[r]);
      }
    }
  }

  // 5-way signalized hub (1, 2) at (246, 120) — diagonal departs NE cleanly between shifted North & East crosswalks
  {
    const cx = vXs[2];
    const cy = hYs[1];
    const vOff = vWidths[2] * 0.5 + SIDEWALK_CENTER_OFFSET;
    const hOff = hWidths[1] * 0.5 + SIDEWALK_CENTER_OFFSET;
    const pDiagNw = lineIntersect(
      diagonal.x1 + diagNwNx * diagOff,
      diagonal.y1 + diagNwNy * diagOff,
      diagUx,
      diagUy,
      cx + vOff,
      0,
      0,
      1
    );
    const pDiagSe = lineIntersect(
      diagonal.x1 + diagSeNx * diagOff,
      diagonal.y1 + diagSeNy * diagOff,
      diagUx,
      diagUy,
      0,
      cy - hOff,
      1,
      0
    );
    const northY = Math.min(cy - hOff, pDiagNw.y);
    const eastX = Math.max(cx + vOff, pDiagSe.x);

    const nw = b.addNode(cx - vOff, cy - hOff, { isCorner: true });
    const nwN = b.addNode(cx - vOff, northY, { isCorner: true });
    const neN = b.addNode(cx + vOff, northY, { isCorner: true });
    const neE = b.addNode(eastX, cy - hOff, { isCorner: true });
    const sw = b.addNode(cx - vOff, cy + hOff, { isCorner: true });
    const se = b.addNode(cx + vOff, cy + hOff, { isCorner: true });
    const seE = b.addNode(eastX, cy + hOff, { isCorner: true });

    b.addSidewalkEdge(nw, nwN);
    b.addSidewalkEdge(se, seE);

    b.addCrosswalk(nw, sw, { roadHalfWidth: hWidths[1] * 0.5, junctionX: cx, junctionY: cy });
    b.addCrosswalk(sw, se, { roadHalfWidth: vWidths[2] * 0.5, junctionX: cx, junctionY: cy });
    b.addCrosswalk(nwN, neN, { roadHalfWidth: vWidths[2] * 0.5, junctionX: cx, junctionY: cy });
    b.addCrosswalk(neE, seE, { roadHalfWidth: hWidths[1] * 0.5, junctionX: cx, junctionY: cy });

    corners[1][2] = { nw, nwN, ne: neN, neE, sw, se, seE, diagNw: neN, diagSe: neE };
  }

  // 5-way unsignalized junction (0, 3) at (318, 36) — diagonal arrives at SW corner
  {
    const cx = vXs[3];
    const cy = hYs[0];
    const vOff = vWidths[3] * 0.5 + SIDEWALK_CENTER_OFFSET;
    const hOff = hWidths[0] * 0.5 + SIDEWALK_CENTER_OFFSET;
    const pDiagNw = lineIntersect(
      diagonal.x1 + diagNwNx * diagOff,
      diagonal.y1 + diagNwNy * diagOff,
      diagUx,
      diagUy,
      0,
      cy + hOff,
      1,
      0
    );
    const pDiagSe = lineIntersect(
      diagonal.x1 + diagSeNx * diagOff,
      diagonal.y1 + diagSeNy * diagOff,
      diagUx,
      diagUy,
      cx - vOff,
      0,
      0,
      1
    );
    const westX = Math.min(cx - vOff, pDiagNw.x);
    const southY = Math.max(cy + hOff, pDiagSe.y);

    const nw = b.addNode(cx - vOff, cy - hOff, { isCorner: true });
    const nwW = b.addNode(westX, cy - hOff, { isCorner: true });
    const swW = b.addNode(westX, cy + hOff, { isCorner: true });
    const ne = b.addNode(cx + vOff, cy - hOff, { isCorner: true });
    const se = b.addNode(cx + vOff, cy + hOff, { isCorner: true });
    const seS = b.addNode(cx + vOff, southY, { isCorner: true });
    const swS = b.addNode(cx - vOff, southY, { isCorner: true });

    b.addSidewalkEdge(nw, nwW);
    b.addSidewalkEdge(se, seS);

    b.addCrosswalk(nw, ne, { roadHalfWidth: vWidths[3] * 0.5, junctionX: cx, junctionY: cy });
    b.addCrosswalk(ne, se, { roadHalfWidth: hWidths[0] * 0.5, junctionX: cx, junctionY: cy });
    b.addCrosswalk(nwW, swW, { roadHalfWidth: hWidths[0] * 0.5, junctionX: cx, junctionY: cy });
    b.addCrosswalk(swS, seS, { roadHalfWidth: vWidths[3] * 0.5, junctionX: cx, junctionY: cy });

    corners[0][3] = { nw: nwW, northW: nw, ne, sw: swW, swS, se, seS, diagNw: swW, diagSe: swS };
  }

  // Diagonal sidewalks + 1 unsignalized perpendicular crosswalk at t = 24.5m from (246,120)
  {
    const tCw = 24.5;
    const cwx = diagonal.x1 + diagUx * tCw;
    const cwy = diagonal.y1 + diagUy * tCw;
    const dCwNw = b.addNode(cwx + diagNwNx * diagOff, cwy + diagNwNy * diagOff, { isCorner: true });
    const dCwSe = b.addNode(cwx + diagSeNx * diagOff, cwy + diagSeNy * diagOff, { isCorner: true });
    b.addCrosswalk(dCwNw, dCwSe, {
      roadHalfWidth: diagonal.width * 0.5,
      junctionX: cwx,
      junctionY: cwy,
      allowSignal: false,
    });
    b.addSidewalkEdge(corners[1][2].diagNw, dCwNw);
    b.addSidewalkEdge(dCwNw, corners[0][3].diagNw);
    b.addSidewalkEdge(corners[1][2].diagSe, dCwSe);
    b.addSidewalkEdge(dCwSe, corners[0][3].diagSe);
  }

  // Central roundabout (1, 1) sidewalk ring at r = outerRadius + 1.7m + 4 unsignalized arm crosswalks
  {
    const rx = roundabout.x;
    const ry = roundabout.y;
    const rbR = roundabout.outerRadius + 1.7;
    const hOff = hWidths[1] * 0.5 + SIDEWALK_CENTER_OFFSET;
    const vOff = vWidths[1] * 0.5 + SIDEWALK_CENTER_OFFSET;

    const wX = rx - rbR;
    const eX = rx + rbR;
    const wN = b.addNode(wX, ry - hOff, { isCorner: true });
    const wS = b.addNode(wX, ry + hOff, { isCorner: true });
    const eN = b.addNode(eX, ry - hOff, { isCorner: true });
    const eS = b.addNode(eX, ry + hOff, { isCorner: true });

    const nCx = rx - v1Dx * rbR;
    const nCy = ry - v1Dy * rbR;
    const nW = b.addNode(nCx - v1EastNx * vOff, nCy - v1EastNy * vOff, { isCorner: true });
    const nE = b.addNode(nCx + v1EastNx * vOff, nCy + v1EastNy * vOff, { isCorner: true });

    const sCx = rx + v1Dx * rbR;
    const sCy = ry + v1Dy * rbR;
    const sW = b.addNode(sCx - v1EastNx * vOff, sCy - v1EastNy * vOff, { isCorner: true });
    const sE = b.addNode(sCx + v1EastNx * vOff, sCy + v1EastNy * vOff, { isCorner: true });

    b.addCrosswalk(wN, wS, { roadHalfWidth: hWidths[1] * 0.5, junctionX: wX, junctionY: ry, allowSignal: false });
    b.addCrosswalk(eN, eS, { roadHalfWidth: hWidths[1] * 0.5, junctionX: eX, junctionY: ry, allowSignal: false });
    b.addCrosswalk(nW, nE, { roadHalfWidth: vWidths[1] * 0.5, junctionX: nCx, junctionY: nCy, allowSignal: false });
    b.addCrosswalk(sW, sE, { roadHalfWidth: vWidths[1] * 0.5, junctionX: sCx, junctionY: sCy, allowSignal: false });

    const quadMid = (aId, bId) => {
      const a = b.build().nodes[aId];
      const c = b.build().nodes[bId];
      let angA = Math.atan2(a.y - ry, a.x - rx);
      let angB = Math.atan2(c.y - ry, c.x - rx);
      let diff = angB - angA;
      while (diff > Math.PI) diff -= Math.PI * 2;
      while (diff < -Math.PI) diff += Math.PI * 2;
      const midAng = angA + diff * 0.5;
      const mId = b.addNode(rx + Math.cos(midAng) * rbR, ry + Math.sin(midAng) * rbR);
      b.addSidewalkEdge(aId, mId);
      b.addSidewalkEdge(mId, bId);
    };
    quadMid(wN, nW);
    quadMid(nE, eN);
    quadMid(eS, sE);
    quadMid(sW, wS);

    corners[1][1] = {
      nw: wN,
      sw: wS,
      ne: eN,
      se: eS,
      topW: nW,
      topE: nE,
      botW: sW,
      botE: sE,
    };
  }

  // Connect horizontal sidewalks across all 3 rows + outer boundary stubs
  for (let r = 0; r < rows; r++) {
    const hOff = hWidths[r] * 0.5 + SIDEWALK_CENTER_OFFSET;
    const cy = hYs[r];
    for (let c = 0; c < cols - 1; c++) {
      const left = corners[r][c];
      const right = corners[r][c + 1];
      const topR = r === 1 && c === 1 ? left.ne : r === 1 && c === 2 ? left.neE : left.ne;
      const botR = r === 1 && c === 1 ? left.se : r === 1 && c === 2 ? left.seE : left.se;
      b.addSidewalkEdge(topR, right.nw);
      b.addSidewalkEdge(botR, right.sw);
    }
    const wN = b.addNode(4, cy - hOff, { isBoundary: true });
    const wS = b.addNode(4, cy + hOff, { isBoundary: true });
    b.addSidewalkEdge(wN, corners[r][0].nw);
    b.addSidewalkEdge(wS, corners[r][0].sw);
    const eN = b.addNode(worldWidth - 4, cy - hOff, { isBoundary: true });
    const eS = b.addNode(worldWidth - 4, cy + hOff, { isBoundary: true });
    b.addSidewalkEdge(corners[r][cols - 1].ne, eN);
    b.addSidewalkEdge(corners[r][cols - 1].se, eS);
  }

  // Connect vertical sidewalks across all 4 columns + outer boundary stubs
  for (let c = 0; c < cols; c++) {
    for (let r = 0; r < rows - 1; r++) {
      const top = corners[r][c];
      const bot = corners[r + 1][c];
      const topL = r === 1 && c === 1 ? top.botW : r === 0 && c === 3 ? top.swS : top.sw;
      const topR = r === 1 && c === 1 ? top.botE : r === 0 && c === 3 ? top.seS : top.se;
      const botL = r === 0 && c === 1 ? bot.topW : r === 0 && c === 2 ? bot.nwN : bot.nw;
      const botR = r === 0 && c === 1 ? bot.topE : bot.ne;
      b.addSidewalkEdge(topL, botL);
      b.addSidewalkEdge(topR, botR);
    }

    if (c === 1) {
      const vOff = vWidths[1] * 0.5 + SIDEWALK_CENTER_OFFSET;
      const nCx = v1X(4);
      const sCx = v1X(worldHeight - 4);
      const nW = b.addNode(nCx - v1EastNx * vOff, 4 - v1EastNy * vOff, { isBoundary: true });
      const nE = b.addNode(nCx + v1EastNx * vOff, 4 + v1EastNy * vOff, { isBoundary: true });
      b.addSidewalkEdge(nW, corners[0][1].nw);
      b.addSidewalkEdge(nE, corners[0][1].ne);
      const sW = b.addNode(sCx - v1EastNx * vOff, worldHeight - 4 - v1EastNy * vOff, { isBoundary: true });
      const sE = b.addNode(sCx + v1EastNx * vOff, worldHeight - 4 + v1EastNy * vOff, { isBoundary: true });
      b.addSidewalkEdge(corners[rows - 1][1].sw, sW);
      b.addSidewalkEdge(corners[rows - 1][1].se, sE);
    } else {
      const vOff = vWidths[c] * 0.5 + SIDEWALK_CENTER_OFFSET;
      const cx = vXs[c];
      const nW = b.addNode(cx - vOff, 4, { isBoundary: true });
      const nE = b.addNode(cx + vOff, 4, { isBoundary: true });
      b.addSidewalkEdge(nW, corners[0][c].northW !== undefined ? corners[0][c].northW : corners[0][c].nw);
      b.addSidewalkEdge(nE, corners[0][c].ne);
      const sW = b.addNode(cx - vOff, worldHeight - 4, { isBoundary: true });
      const sE = b.addNode(cx + vOff, worldHeight - 4, { isBoundary: true });
      b.addSidewalkEdge(corners[rows - 1][c].sw, sW);
      b.addSidewalkEdge(corners[rows - 1][c].se, sE);
    }
  }

  const sidewalkPolygons = [
    expandSegmentPoly(-6, hYs[0], worldWidth + 6, hYs[0], hWidths[0]),
    expandSegmentPoly(-6, hYs[1], worldWidth + 6, hYs[1], hWidths[1]),
    expandSegmentPoly(-6, hYs[2], worldWidth + 6, hYs[2], hWidths[2]),
    expandSegmentPoly(vXs[0], -6, vXs[0], worldHeight + 6, vWidths[0]),
    expandSegmentPoly(v1X(-6), -6, v1X(worldHeight + 6), worldHeight + 6, vWidths[1]),
    expandSegmentPoly(vXs[2], -6, vXs[2], worldHeight + 6, vWidths[2]),
    expandSegmentPoly(vXs[3], -6, vXs[3], worldHeight + 6, vWidths[3]),
    expandSegmentPoly(diagonal.x1, diagonal.y1, diagonal.x2, diagonal.y2, diagonal.width),
    makeCirclePoly(roundabout.x, roundabout.y, roundabout.outerRadius + 3.0, 32),
  ];

  return {
    sidewalkPolygons,
    sidewalkGraph: b.build(),
    crosswalks: b.crosswalks,
  };
}
