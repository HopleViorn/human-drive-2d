import { ROAD_CLASS, ROAD_CLASS_META } from '../core/presets.js';
import { rectanglePolygon } from '../core/math.js';
import {
  sampleCubicBezier,
  sampleArc,
  resamplePolyline,
  buildRibbonPolygon,
  buildRampGeometry,
  buildRampTransition,
} from './overpassBuilder.js';

function makeSegmentPoly(x1, y1, x2, y2, width) {
  const dx = x2 - x1;
  const dy = y2 - y1;
  const len = Math.hypot(dx, dy) || 1;
  const rx = -dy / len;
  const ry = dx / len;
  const hw = width * 0.5;
  return [
    [x1 + rx * hw, y1 + ry * hw],
    [x2 + rx * hw, y2 + ry * hw],
    [x2 - rx * hw, y2 - ry * hw],
    [x1 - rx * hw, y1 - ry * hw],
  ];
}

function makeAsymSegmentPoly(x1, y1, x2, y2, leftHalfW, rightHalfW) {
  const dx = x2 - x1;
  const dy = y2 - y1;
  const len = Math.hypot(dx, dy) || 1;
  const rx = -dy / len;
  const ry = dx / len;
  return [
    [x1 + rx * rightHalfW, y1 + ry * rightHalfW],
    [x2 + rx * rightHalfW, y2 + ry * rightHalfW],
    [x2 - rx * leftHalfW, y2 - ry * leftHalfW],
    [x1 - rx * leftHalfW, y1 - ry * leftHalfW],
  ];
}

function buildAsymRibbonPolygon(pts, leftHalfW, rightHalfW) {
  const right = [];
  const left = [];
  for (let i = 0; i < pts.length; i++) {
    const p = pts[i];
    const rx = -p.dy;
    const ry = p.dx;
    right.push([p.x + rx * rightHalfW, p.y + ry * rightHalfW]);
    left.push([p.x - rx * leftHalfW, p.y - ry * leftHalfW]);
  }
  return [...right, ...left.reverse()];
}

const L1_OUTER_SHOULDER = 1.8;
const L1_INNER_SHOULDER = 0.8;

function makeCirclePoly(cx, cy, radius, steps = 40) {
  const poly = [];
  for (let i = 0; i < steps; i++) {
    const a = (i / steps) * Math.PI * 2;
    poly.push([cx + Math.cos(a) * radius, cy + Math.sin(a) * radius]);
  }
  return poly;
}

function rectPoly(x1, y1, x2, y2) {
  return [
    [x1, y1],
    [x2, y1],
    [x2, y2],
    [x1, y2],
  ];
}

function makeLane(x1, y1, x2, y2, width, opts = {}) {
  const dx = x2 - x1;
  const dy = y2 - y1;
  const len = Math.hypot(dx, dy) || 1;
  const isOneWay = Boolean(opts.isOneWay);
  const roadClass = opts.roadClass || ROAD_CLASS.COLLECTOR;
  const meta = ROAD_CLASS_META[roadClass] || ROAD_CLASS_META[ROAD_CLASS.COLLECTOR];
  const lpd = opts.lanesPerDir || 1;
  return {
    x1,
    y1,
    x2,
    y2,
    width,
    dirX: dx / len,
    dirY: dy / len,
    isTwoWay: !isOneWay,
    isOneWay,
    isDividerSolid: !isOneWay && (opts.isDividerSolid !== undefined ? opts.isDividerSolid : lpd >= 2),
    lanesPerDir: lpd,
    level: opts.level || 0,
    roadClass,
    lanePriority: opts.lanePriority !== undefined ? opts.lanePriority : meta.lanePriority,
  };
}

function makeSignal(cx, cy, ewHalf, nsHalf, ewLpd, nsLpd, phaseOffset = 0, label = '', opts = {}) {
  const stopBack = 3.2;
  const apps = [];
  if (opts.allowEast !== false) {
    apps.push({ x: cx - nsHalf - stopBack, y: cy + ewHalf * 0.5, nx: 1, ny: 0, halfWidth: ewHalf * 0.5, axis: 'ew' });
  }
  if (opts.allowWest !== false) {
    apps.push({ x: cx + nsHalf + stopBack, y: cy - ewHalf * 0.5, nx: -1, ny: 0, halfWidth: ewHalf * 0.5, axis: 'ew' });
  }
  if (opts.allowSouth !== false) {
    apps.push({ x: cx - nsHalf * 0.5, y: cy - ewHalf - stopBack, nx: 0, ny: 1, halfWidth: nsHalf * 0.5, axis: 'ns' });
  }
  if (opts.allowNorth !== false) {
    apps.push({ x: cx + nsHalf * 0.5, y: cy + ewHalf + stopBack, nx: 0, ny: -1, halfWidth: nsHalf * 0.5, axis: 'ns' });
  }
  if (opts.customApproaches) {
    apps.push(...opts.customApproaches);
  }
  return {
    x: cx,
    y: cy,
    level: opts.level || 0,
    ewHalfRoad: ewHalf,
    nsHalfRoad: nsHalf,
    ewLanesPerDir: ewLpd,
    nsLanesPerDir: nsLpd,
    phaseOffset,
    label,
    approaches: apps,
  };
}

function make4Legs(ewHalf, nsHalf, ewLpd, nsLpd, ewCls, nsCls) {
  return [
    { dirX: 1, dirY: 0, halfRoad: ewHalf, lanesPerDir: ewLpd, mouthDist: nsHalf + 1.6, roadClass: ewCls },
    { dirX: -1, dirY: 0, halfRoad: ewHalf, lanesPerDir: ewLpd, mouthDist: nsHalf + 1.6, roadClass: ewCls },
    { dirX: 0, dirY: 1, halfRoad: nsHalf, lanesPerDir: nsLpd, mouthDist: ewHalf + 1.6, roadClass: nsCls },
    { dirX: 0, dirY: -1, halfRoad: nsHalf, lanesPerDir: nsLpd, mouthDist: ewHalf + 1.6, roadClass: nsCls },
  ];
}

function addArcViaduct(elevPolys, elevCenterlines, lanes, cx, cy, radius, startRad, endRad, width, lpd = 3, steps = 30, solidLines = null) {
  const rawPts = sampleArc(cx, cy, radius, startRad, endRad, steps);
  const resampled = resamplePolyline(rawPts, 2.4);
  const hw = width * 0.5;
  elevPolys.push(buildAsymRibbonPolygon(resampled, hw + L1_INNER_SHOULDER, hw + L1_OUTER_SHOULDER));

  // Emit dashed white interior lane dividers + solid yellow inner & crisp white outer edge arcs
  const offsetCurve = (off) =>
    resampled.map((p) => [p.x + -p.dy * off, p.y + p.dx * off]);

  elevCenterlines.push({
    points: offsetCurve(-(hw - 0.35)),
    color: 'rgba(250, 204, 21, 0.76)',
    lineWidth: 0.26,
    dashed: false,
  });
  elevCenterlines.push({
    points: offsetCurve(hw - 0.35),
    color: 'rgba(248, 250, 252, 0.88)',
    lineWidth: 0.30,
    dashed: false,
  });
  const laneW = width / lpd;
  for (let k = 1; k < lpd; k++) {
    elevCenterlines.push({
      points: offsetCurve(-hw + k * laneW),
      color: 'rgba(241, 245, 249, 0.72)',
      lineWidth: 0.24,
      dashed: true,
    });
  }

  for (let i = 0; i < resampled.length - 1; i++) {
    const a = resampled[i];
    const b = resampled[i + 1];
    lanes.push(
      makeLane(a.x, a.y, b.x, b.y, width, {
        level: 1,
        isOneWay: true,
        lanesPerDir: lpd,
        roadClass: ROAD_CLASS.EXPRESSWAY,
      })
    );
    if (solidLines) {
      solidLines.push({
        x1: a.x - a.dy * hw,
        y1: a.y + a.dx * hw,
        x2: b.x - b.dy * hw,
        y2: b.y + b.dx * hw,
        level: 1,
        kind: 'white',
        cost: 50.0,
      });
    }
  }
}

function buildMetropolisPedestrianMap(layout, trafficLights, junctions) {
  const {
    W, H, W_ART8, W_ART6, W_COL4, W_COL2, W_LOC,
    H_N, H_NW_NE, H_CBD_N, H_MID, H_CBD_S, H_SW_SE, H_S,
    V_W, LV_W, LV_NW, V_C1, LV_CBD_W, V_MID, LV_CBD_E, V_C2, LV_NE, LV_E, V_E,
  } = layout;

  const SIDE_OFF = 1.65;
  const SIDE_HW = 1.05;
  const CW_W = 2.2;
  const SETBACK = 0.78;
  const PAVE_PAD = 3.2;

  const nodes = [];
  const edges = [];
  const crosswalks = [];

  const addNode = (x, y, meta = {}) => {
    const id = nodes.length;
    nodes.push({ id, x, y, isCorner: Boolean(meta.isCorner), isBoundary: Boolean(meta.isBoundary), adj: [] });
    return id;
  };
  const addEdge = (a, b) => {
    const na = nodes[a];
    const nb = nodes[b];
    const dx = nb.x - na.x;
    const dy = nb.y - na.y;
    const len = Math.hypot(dx, dy);
    if (len < 0.2) return -1;
    const id = edges.length;
    edges.push({ id, a, b, kind: 'sidewalk', len, halfWidth: SIDE_HW, crosswalkId: -1, ux: dx / len, uy: dy / len, nx: -dy / len, ny: dx / len });
    na.adj.push({ to: b, edgeId: id, len, kind: 'sidewalk' });
    nb.adj.push({ to: a, edgeId: id, len, kind: 'sidewalk' });
    return id;
  };
  const addCw = (a, b, roadHalfWidth, jx, jy, allowSig = true) => {
    const na = nodes[a];
    const nb = nodes[b];
    const dx = nb.x - na.x;
    const dy = nb.y - na.y;
    const length = Math.hypot(dx, dy);
    const ux = dx / length;
    const uy = dy / length;
    const nx = -uy;
    const ny = ux;
    const curbOff = Math.max(0.5, (length - roadHalfWidth * 2) * 0.5);
    const curbA = { x: na.x + ux * curbOff, y: na.y + uy * curbOff };
    const curbB = { x: nb.x - ux * curbOff, y: nb.y - uy * curbOff };
    const waitA = { x: curbA.x - ux * SETBACK, y: curbA.y - uy * SETBACK };
    const waitB = { x: curbB.x + ux * SETBACK, y: curbB.y + uy * SETBACK };

    let lightIdx = -1;
    if (allowSig) {
      for (let i = 0; i < trafficLights.length; i++) {
        if (Math.hypot(trafficLights[i].x - jx, trafficLights[i].y - jy) <= 3.5) {
          lightIdx = i;
          break;
        }
      }
    }
    let junctionIdx = -1;
    for (let i = 0; i < junctions.length; i++) {
      if ((junctions[i].level || 0) === 0 && Math.hypot(junctions[i].x - jx, junctions[i].y - jy) <= 4.0) {
        junctionIdx = i;
        break;
      }
    }
    const cwId = crosswalks.length;
    crosswalks.push({
      id: cwId,
      nodeA: a,
      nodeB: b,
      x1: na.x,
      y1: na.y,
      x2: nb.x,
      y2: nb.y,
      cx: (na.x + nb.x) * 0.5,
      cy: (na.y + nb.y) * 0.5,
      ux,
      uy,
      nx,
      ny,
      length,
      roadLength: roadHalfWidth * 2,
      roadHalfWidth,
      width: CW_W,
      curbA,
      curbB,
      waitA,
      waitB,
      junctionX: jx,
      junctionY: jy,
      junctionIdx,
      lightIdx,
      walkAxis: Math.abs(ux) >= Math.abs(uy) ? 'ew' : 'ns',
      signalized: lightIdx >= 0,
    });
    const edgeId = edges.length;
    edges.push({ id: edgeId, a, b, kind: 'crosswalk', len: length, halfWidth: CW_W * 0.48, crosswalkId: cwId, ux, uy, nx, ny });
    na.adj.push({ to: b, edgeId, len: length, kind: 'crosswalk' });
    nb.adj.push({ to: a, edgeId, len: length, kind: 'crosswalk' });
  };

  const makeBox = (cx, cy, vw, hw, opts = {}) => {
    const vOff = vw * 0.5 + SIDE_OFF;
    const hOff = hw * 0.5 + SIDE_OFF;
    const nw = addNode(cx - vOff, cy - hOff, { isCorner: true });
    const ne = addNode(cx + vOff, cy - hOff, { isCorner: true });
    const sw = addNode(cx - vOff, cy + hOff, { isCorner: true });
    const se = addNode(cx + vOff, cy + hOff, { isCorner: true });
    if (opts.north !== false) addCw(nw, ne, vw * 0.5, cx, cy, opts.sig !== false);
    if (opts.south !== false) addCw(sw, se, vw * 0.5, cx, cy, opts.sig !== false);
    if (opts.west !== false) addCw(nw, sw, hw * 0.5, cx, cy, opts.sig !== false);
    if (opts.east !== false) addCw(ne, se, hw * 0.5, cx, cy, opts.sig !== false);
    if (opts.north === false) addEdge(nw, ne);
    if (opts.south === false) addEdge(sw, se);
    if (opts.west === false) addEdge(nw, sw);
    if (opts.east === false) addEdge(ne, se);
    return { nw, ne, sw, se };
  };

  const linkH = (L, R) => { addEdge(L.ne, R.nw); addEdge(L.se, R.sw); };
  const linkV = (T, B) => { addEdge(T.sw, B.nw); addEdge(T.se, B.ne); };

  // Top 6-lane arterial H_N (y=46)
  const bN = [
    makeBox(V_W, H_N, W_ART6, W_ART6),
    makeBox(LV_W, H_N, W_LOC, W_ART6, { north: false, sig: false }),
    makeBox(LV_NW, H_N, W_LOC, W_ART6, { north: false, sig: false }),
    makeBox(V_C1, H_N, W_COL4, W_ART6),
    makeBox(V_MID, H_N, W_ART8, W_ART6),
    makeBox(V_C2, H_N, W_COL4, W_ART6),
    makeBox(LV_NE, H_N, W_LOC, W_ART6, { north: false, sig: false }),
    makeBox(LV_E, H_N, W_LOC, W_ART6, { north: false, sig: false }),
    makeBox(V_E, H_N, W_ART6, W_ART6),
  ];
  for (let i = 0; i < bN.length - 1; i++) linkH(bN[i], bN[i + 1]);

  // Bottom 6-lane arterial H_S (y=594)
  const bS = [
    makeBox(V_W, H_S, W_ART6, W_ART6),
    makeBox(LV_W, H_S, W_LOC, W_ART6, { south: false, sig: false }),
    makeBox(LV_NW, H_S, W_LOC, W_ART6, { south: false, sig: false }),
    makeBox(V_C1, H_S, W_COL4, W_ART6),
    makeBox(V_MID, H_S, W_ART8, W_ART6),
    makeBox(V_C2, H_S, W_COL4, W_ART6),
    makeBox(LV_NE, H_S, W_LOC, W_ART6, { south: false, sig: false }),
    makeBox(LV_E, H_S, W_LOC, W_ART6, { south: false, sig: false }),
    makeBox(V_E, H_S, W_ART6, W_ART6),
  ];
  for (let i = 0; i < bS.length - 1; i++) linkH(bS[i], bS[i + 1]);

  // Outer NW/NE collector row (y=108)
  const nwW = makeBox(V_W, H_NW_NE, W_ART6, W_COL2, { west: false });
  const nw1 = makeBox(LV_W, H_NW_NE, W_LOC, W_COL2, { south: false, sig: false });
  const nw2 = makeBox(LV_NW, H_NW_NE, W_LOC, W_COL2, { south: false, sig: false });
  const nwC = makeBox(V_C1, H_NW_NE, W_COL4, W_COL2, { east: false });
  linkH(nwW, nw1); linkH(nw1, nw2); linkH(nw2, nwC);

  const neC = makeBox(V_C2, H_NW_NE, W_COL4, W_COL2, { west: false });
  const ne1 = makeBox(LV_NE, H_NW_NE, W_LOC, W_COL2, { south: false, sig: false });
  const ne2 = makeBox(LV_E, H_NW_NE, W_LOC, W_COL2, { south: false, sig: false });
  const neE = makeBox(V_E, H_NW_NE, W_ART6, W_COL2, { east: false });
  linkH(neC, ne1); linkH(ne1, ne2); linkH(ne2, neE);

  // Outer SW/SE collector row (y=532)
  const swW = makeBox(V_W, H_SW_SE, W_ART6, W_COL2, { west: false });
  const sw1 = makeBox(LV_W, H_SW_SE, W_LOC, W_COL2, { north: false, sig: false });
  const sw2 = makeBox(LV_NW, H_SW_SE, W_LOC, W_COL2, { north: false, sig: false });
  const swC = makeBox(V_C1, H_SW_SE, W_COL4, W_COL2, { east: false });
  linkH(swW, sw1); linkH(sw1, sw2); linkH(sw2, swC);

  const seC = makeBox(V_C2, H_SW_SE, W_COL4, W_COL2, { west: false });
  const se1 = makeBox(LV_NE, H_SW_SE, W_LOC, W_COL2, { north: false, sig: false });
  const se2 = makeBox(LV_E, H_SW_SE, W_LOC, W_COL2, { north: false, sig: false });
  const seE = makeBox(V_E, H_SW_SE, W_ART6, W_COL2, { east: false });
  linkH(seC, se1); linkH(se1, se2); linkH(se2, seE);

  // Outer H_MID crossings at V_W & V_E (outside West Diamond & East Cloverleaf)
  const midW = makeBox(V_W, H_MID, W_ART6, W_ART8);
  const midE = makeBox(V_E, H_MID, W_ART6, W_ART8);

  // CBD collector rows (y=256 & y=384)
  const cnC1 = makeBox(V_C1, H_CBD_N, W_COL4, W_COL2, { west: false });
  const cnLW = makeBox(LV_CBD_W, H_CBD_N, W_LOC, W_COL2, { north: false, sig: false });
  const cnM = makeBox(V_MID, H_CBD_N, W_ART8, W_COL2);
  const cnLE = makeBox(LV_CBD_E, H_CBD_N, W_LOC, W_COL2, { north: false, sig: false });
  const cnC2 = makeBox(V_C2, H_CBD_N, W_COL4, W_COL2, { east: false });
  linkH(cnC1, cnLW); linkH(cnLW, cnM); linkH(cnM, cnLE); linkH(cnLE, cnC2);

  const csC1 = makeBox(V_C1, H_CBD_S, W_COL4, W_COL2, { west: false });
  const csLW = makeBox(LV_CBD_W, H_CBD_S, W_LOC, W_COL2, { south: false, sig: false });
  const csM = makeBox(V_MID, H_CBD_S, W_ART8, W_COL2);
  const csLE = makeBox(LV_CBD_E, H_CBD_S, W_LOC, W_COL2, { south: false, sig: false });
  const csC2 = makeBox(V_C2, H_CBD_S, W_COL4, W_COL2, { east: false });
  linkH(csC1, csLW); linkH(csLW, csM); linkH(csM, csLE); linkH(csLE, csC2);

  // CBD H_MID nodes (no crosswalks into West Diamond / Roundabout / East Cloverleaf)
  const cmC1 = makeBox(V_C1, H_MID, W_COL4, W_ART8);
  const cmLW = makeBox(LV_CBD_W, H_MID, W_LOC, W_ART8, { sig: false });
  const cmLE = makeBox(LV_CBD_E, H_MID, W_LOC, W_ART8, { sig: false });
  const cmC2 = makeBox(V_C2, H_MID, W_COL4, W_ART8);
  linkH(cmC1, cmLW);
  linkH(cmLE, cmC2);

  // Vertical links connecting all rows into 1 fully connected pedestrian network
  linkV(bN[0], nwW); linkV(nwW, midW); linkV(midW, swW); linkV(swW, bS[0]);
  linkV(bN[1], nw1); linkV(bN[2], nw2);
  linkV(sw1, bS[1]); linkV(sw2, bS[2]);
  linkV(bN[3], nwC); linkV(nwC, cnC1); linkV(cnC1, cmC1); linkV(cmC1, csC1); linkV(csC1, swC); linkV(swC, bS[3]);
  linkV(cnLW, cmLW); linkV(cmLW, csLW);
  linkV(cnLE, cmLE); linkV(cmLE, csLE);
  linkV(bN[5], neC); linkV(neC, cnC2); linkV(cnC2, cmC2); linkV(cmC2, csC2); linkV(csC2, seC); linkV(seC, bS[5]);
  linkV(bN[6], ne1); linkV(bN[7], ne2);
  linkV(se1, bS[6]); linkV(se2, bS[7]);
  linkV(bN[8], neE); linkV(neE, midE); linkV(midE, seE); linkV(seE, bS[8]);

  const art6Off = W_ART6 * 0.5 + SIDE_OFF;
  addEdge(addNode(6, H_N - art6Off, { isBoundary: true }), bN[0].nw);
  addEdge(addNode(6, H_N + art6Off, { isBoundary: true }), bN[0].sw);
  addEdge(bN[8].ne, addNode(W - 6, H_N - art6Off, { isBoundary: true }));
  addEdge(bN[8].se, addNode(W - 6, H_N + art6Off, { isBoundary: true }));

  addEdge(addNode(6, H_S - art6Off, { isBoundary: true }), bS[0].nw);
  addEdge(addNode(6, H_S + art6Off, { isBoundary: true }), bS[0].sw);
  addEdge(bS[8].ne, addNode(W - 6, H_S - art6Off, { isBoundary: true }));
  addEdge(bS[8].se, addNode(W - 6, H_S + art6Off, { isBoundary: true }));

  const expand = (x1, y1, x2, y2, w) => {
    const dx = x2 - x1;
    const dy = y2 - y1;
    const len = Math.hypot(dx, dy) || 1;
    const rx = -dy / len;
    const ry = dx / len;
    const hw = w * 0.5 + PAVE_PAD;
    return [
      [x1 + rx * hw, y1 + ry * hw],
      [x2 + rx * hw, y2 + ry * hw],
      [x2 - rx * hw, y2 - ry * hw],
      [x1 - rx * hw, y1 - ry * hw],
    ];
  };

  const sidewalkPolygons = [
    expand(-6, H_N, W + 6, H_N, W_ART6),
    expand(-6, H_S, W + 6, H_S, W_ART6),
    expand(V_W, -6, V_W, H + 6, W_ART6),
    expand(V_E, -6, V_E, H + 6, W_ART6),
    expand(V_C1, H_N, V_C1, H_S, W_COL4),
    expand(V_C2, H_N, V_C2, H_S, W_COL4),
    expand(V_W, H_NW_NE, V_C1, H_NW_NE, W_COL2),
    expand(V_C2, H_NW_NE, V_E, H_NW_NE, W_COL2),
    expand(V_W, H_SW_SE, V_C1, H_SW_SE, W_COL2),
    expand(V_C2, H_SW_SE, V_E, H_SW_SE, W_COL2),
    expand(V_C1, H_CBD_N, V_C2, H_CBD_N, W_COL2),
    expand(V_C1, H_CBD_S, V_C2, H_CBD_S, W_COL2),
    expand(V_C1, H_MID, LV_CBD_W + 18, H_MID, W_ART8),
    expand(LV_CBD_E - 18, H_MID, V_C2, H_MID, W_ART8),
    expand(LV_CBD_W, H_CBD_N, LV_CBD_W, H_CBD_S, W_LOC),
    expand(LV_CBD_E, H_CBD_N, LV_CBD_E, H_CBD_S, W_LOC),
    expand(LV_W, H_N, LV_W, H_NW_NE, W_LOC),
    expand(LV_NW, H_N, LV_NW, H_NW_NE, W_LOC),
    expand(LV_NE, H_N, LV_NE, H_NW_NE, W_LOC),
    expand(LV_E, H_N, LV_E, H_NW_NE, W_LOC),
    expand(LV_W, H_SW_SE, LV_W, H_S, W_LOC),
    expand(LV_NW, H_SW_SE, LV_NW, H_S, W_LOC),
    expand(LV_NE, H_SW_SE, LV_NE, H_S, W_LOC),
    expand(LV_E, H_SW_SE, LV_E, H_S, W_LOC),
    expand(-6, H_MID, V_W + 16, H_MID, W_ART8),
    expand(V_E - 16, H_MID, W + 6, H_MID, W_ART8),
  ];

  return { sidewalkPolygons, sidewalkGraph: { nodes, edges }, crosswalks };
}

export function buildMetropolisRingScenario() {
  const W = 960;
  const H = 640;

  // Complete urban lane spectrum: 2 / 4 / 6 / 8 lanes + 3-lane one-way elevated expressway
  const W_EXP = 10.8;  // one-way 3-lane carriageway (x2 decks = 6 lanes total, laneW=3.6m)
  const W_ART8 = 28.0; // two-way 8-lane super arterial (4 lanes/dir, laneW=3.5m)
  const W_ART6 = 21.6; // two-way 6-lane arterial (3 lanes/dir, laneW=3.6m)
  const W_COL4 = 14.4; // two-way 4-lane collector (2 lanes/dir, laneW=3.6m)
  const W_COL2 = 11.4; // two-way 2-lane collector (1 lane/dir)
  const W_LOC = 9.2;   // two-way 2-lane local street
  const W_RAMP = 6.2;  // one-way 1-lane ramp

  // Ground grid axes
  const H_N = 46;
  const H_NW_NE = 108;
  const H_CBD_N = 256;
  const H_MID = 320;
  const H_CBD_S = 384;
  const H_SW_SE = 532;
  const H_S = 594;

  const V_W = 50;
  const LV_W = 118;
  const LV_NW = 268;
  const V_C1 = 330;
  const LV_CBD_W = 405;
  const V_MID = 480;
  const LV_CBD_E = 555;
  const V_C2 = 630;
  const LV_NE = 692;
  const LV_E = 842;
  const V_E = 910;

  // L1 Closed Elevated Inner Ring Expressway (dual 3-lane decks, 15.0m center separation, 4.2m median)
  const R_OUT = 45;
  const R_IN = 30;
  const ARC_X_W = 225;
  const ARC_X_E = 735;
  const ARC_Y_N = 193;
  const ARC_Y_S = 447;

  // Outer Loop (CCW, 3 lanes: outer lane at ±3.6m from deck center)
  const OUT_N_Y = 148; // outer WB = 144.4, mid = 148.0, inner = 151.6
  const OUT_W_X = 180; // outer SB = 176.4, mid = 180.0, inner = 183.6
  const OUT_S_Y = 492; // outer EB = 495.6, mid = 492.0, inner = 488.4
  const OUT_E_X = 780; // outer NB = 783.6, mid = 780.0, inner = 776.4
  // Inner Loop (CW, 3 lanes: outer lane at ±3.6m from deck center)
  const IN_N_Y = 163;  // inner = 159.4, mid = 163.0, outer EB = 166.6
  const IN_E_X = 765;  // inner = 768.6, mid = 765.0, outer SB = 761.4
  const IN_S_Y = 477;  // inner = 480.6, mid = 477.0, outer WB = 473.4
  const IN_W_X = 195;  // inner = 191.4, mid = 195.0, outer NB = 198.6

  // Central CBD Roundabout on L0 (480, 320), sized cleanly for 8-lane cross arterials
  const RB_X = V_MID;
  const RB_Y = H_MID;
  const RB_ISLAND_R = 13.5;
  const RB_OUTER_R = 26.5;

  // Ground road polygons (level = 0)
  const roadPolygons = [
    // Outer 6-lane ring arterials
    makeSegmentPoly(-6, H_N, W + 6, H_N, W_ART6),
    makeSegmentPoly(-6, H_S, W + 6, H_S, W_ART6),
    makeSegmentPoly(V_W, -6, V_W, H + 6, W_ART6),
    makeSegmentPoly(V_E, -6, V_E, H + 6, W_ART6),
    // Central 8-lane super arterials + CBD roundabout
    makeSegmentPoly(-6, H_MID, W + 6, H_MID, W_ART8),
    makeSegmentPoly(V_MID, -6, V_MID, H + 6, W_ART8),
    makeCirclePoly(RB_X, RB_Y, RB_OUTER_R, 44),
    // 4-lane vertical collectors & 2-lane horizontal collectors
    makeSegmentPoly(V_C1, H_N, V_C1, H_S, W_COL4),
    makeSegmentPoly(V_C2, H_N, V_C2, H_S, W_COL4),
    makeSegmentPoly(V_W, H_NW_NE, V_C1, H_NW_NE, W_COL2),
    makeSegmentPoly(V_C2, H_NW_NE, V_E, H_NW_NE, W_COL2),
    makeSegmentPoly(V_W, H_SW_SE, V_C1, H_SW_SE, W_COL2),
    makeSegmentPoly(V_C2, H_SW_SE, V_E, H_SW_SE, W_COL2),
    makeSegmentPoly(V_C1, H_CBD_N, V_C2, H_CBD_N, W_COL2),
    makeSegmentPoly(V_C1, H_CBD_S, V_C2, H_CBD_S, W_COL2),
    // 2-lane local streets
    makeSegmentPoly(LV_CBD_W, H_CBD_N, LV_CBD_W, H_CBD_S, W_LOC),
    makeSegmentPoly(LV_CBD_E, H_CBD_N, LV_CBD_E, H_CBD_S, W_LOC),
    makeSegmentPoly(LV_W, H_N, LV_W, H_NW_NE, W_LOC),
    makeSegmentPoly(LV_NW, H_N, LV_NW, H_NW_NE, W_LOC),
    makeSegmentPoly(LV_NE, H_N, LV_NE, H_NW_NE, W_LOC),
    makeSegmentPoly(LV_E, H_N, LV_E, H_NW_NE, W_LOC),
    makeSegmentPoly(LV_W, H_SW_SE, LV_W, H_S, W_LOC),
    makeSegmentPoly(LV_NW, H_SW_SE, LV_NW, H_S, W_LOC),
    makeSegmentPoly(LV_NE, H_SW_SE, LV_NE, H_S, W_LOC),
    makeSegmentPoly(LV_E, H_SW_SE, LV_E, H_S, W_LOC),
  ];

  // Elevated L1 Ring Road Polygons (widened with paved outer shoulder) & 3-Lane One-Way Lanes
  const l1LeftW = W_EXP * 0.5 + L1_INNER_SHOULDER;
  const l1RightW = W_EXP * 0.5 + L1_OUTER_SHOULDER;
  const elevatedRoadPolygons = [
    // Outer Loop (CCW) straights
    makeAsymSegmentPoly(ARC_X_E + 1, OUT_N_Y, ARC_X_W - 1, OUT_N_Y, l1LeftW, l1RightW),
    makeAsymSegmentPoly(OUT_W_X, ARC_Y_N - 1, OUT_W_X, ARC_Y_S + 1, l1LeftW, l1RightW),
    makeAsymSegmentPoly(ARC_X_W - 1, OUT_S_Y, ARC_X_E + 1, OUT_S_Y, l1LeftW, l1RightW),
    makeAsymSegmentPoly(OUT_E_X, ARC_Y_S + 1, OUT_E_X, ARC_Y_N - 1, l1LeftW, l1RightW),
    // Inner Loop (CW) straights
    makeAsymSegmentPoly(ARC_X_W - 1, IN_N_Y, ARC_X_E + 1, IN_N_Y, l1LeftW, l1RightW),
    makeAsymSegmentPoly(IN_E_X, ARC_Y_N - 1, IN_E_X, ARC_Y_S + 1, l1LeftW, l1RightW),
    makeAsymSegmentPoly(ARC_X_E + 1, IN_S_Y, ARC_X_W - 1, IN_S_Y, l1LeftW, l1RightW),
    makeAsymSegmentPoly(IN_W_X, ARC_Y_S + 1, IN_W_X, ARC_Y_N - 1, l1LeftW, l1RightW),
  ];
  const elevatedCenterlines = [];
  const solidLines = [];

  const lanes = [
    // Outer Loop (CCW) 3-lane straight carriageways
    makeLane(ARC_X_E + 1, OUT_N_Y, ARC_X_W - 1, OUT_N_Y, W_EXP, { level: 1, isOneWay: true, lanesPerDir: 3, roadClass: ROAD_CLASS.EXPRESSWAY }),
    makeLane(OUT_W_X, ARC_Y_N - 1, OUT_W_X, ARC_Y_S + 1, W_EXP, { level: 1, isOneWay: true, lanesPerDir: 3, roadClass: ROAD_CLASS.EXPRESSWAY }),
    makeLane(ARC_X_W - 1, OUT_S_Y, ARC_X_E + 1, OUT_S_Y, W_EXP, { level: 1, isOneWay: true, lanesPerDir: 3, roadClass: ROAD_CLASS.EXPRESSWAY }),
    makeLane(OUT_E_X, ARC_Y_S + 1, OUT_E_X, ARC_Y_N - 1, W_EXP, { level: 1, isOneWay: true, lanesPerDir: 3, roadClass: ROAD_CLASS.EXPRESSWAY }),
    // Inner Loop (CW) 3-lane straight carriageways
    makeLane(ARC_X_W - 1, IN_N_Y, ARC_X_E + 1, IN_N_Y, W_EXP, { level: 1, isOneWay: true, lanesPerDir: 3, roadClass: ROAD_CLASS.EXPRESSWAY }),
    makeLane(IN_E_X, ARC_Y_N - 1, IN_E_X, ARC_Y_S + 1, W_EXP, { level: 1, isOneWay: true, lanesPerDir: 3, roadClass: ROAD_CLASS.EXPRESSWAY }),
    makeLane(ARC_X_E + 1, IN_S_Y, ARC_X_W - 1, IN_S_Y, W_EXP, { level: 1, isOneWay: true, lanesPerDir: 3, roadClass: ROAD_CLASS.EXPRESSWAY }),
    makeLane(IN_W_X, ARC_Y_S + 1, IN_W_X, ARC_Y_N - 1, W_EXP, { level: 1, isOneWay: true, lanesPerDir: 3, roadClass: ROAD_CLASS.EXPRESSWAY }),
  ];

  // Outer Loop (CCW) 4 corner arcs (3 lanes + white shoulder edge line)
  addArcViaduct(elevatedRoadPolygons, elevatedCenterlines, lanes, ARC_X_W, ARC_Y_N, R_OUT, -Math.PI * 0.5, -Math.PI, W_EXP, 3, 30, solidLines);
  addArcViaduct(elevatedRoadPolygons, elevatedCenterlines, lanes, ARC_X_W, ARC_Y_S, R_OUT, Math.PI, Math.PI * 0.5, W_EXP, 3, 30, solidLines);
  addArcViaduct(elevatedRoadPolygons, elevatedCenterlines, lanes, ARC_X_E, ARC_Y_S, R_OUT, Math.PI * 0.5, 0, W_EXP, 3, 30, solidLines);
  addArcViaduct(elevatedRoadPolygons, elevatedCenterlines, lanes, ARC_X_E, ARC_Y_N, R_OUT, 0, -Math.PI * 0.5, W_EXP, 3, 30, solidLines);
  // Inner Loop (CW) 4 corner arcs (3 lanes + white shoulder edge line)
  addArcViaduct(elevatedRoadPolygons, elevatedCenterlines, lanes, ARC_X_E, ARC_Y_N, R_IN, -Math.PI * 0.5, 0, W_EXP, 3, 30, solidLines);
  addArcViaduct(elevatedRoadPolygons, elevatedCenterlines, lanes, ARC_X_E, ARC_Y_S, R_IN, 0, Math.PI * 0.5, W_EXP, 3, 30, solidLines);
  addArcViaduct(elevatedRoadPolygons, elevatedCenterlines, lanes, ARC_X_W, ARC_Y_S, R_IN, Math.PI * 0.5, Math.PI, W_EXP, 3, 30, solidLines);
  addArcViaduct(elevatedRoadPolygons, elevatedCenterlines, lanes, ARC_X_W, ARC_Y_N, R_IN, Math.PI, Math.PI * 1.5, W_EXP, 3, 30, solidLines);

  // 4 Coordinated Interchanges (20 ramps total) matching 3-lane L1 outer lanes & 8-lane L0 outer lanes
  const rampDefs = [
    // 1. North Diamond Interchange (8-lane V_MID x 3-lane North Ring)
    { id: 'n-wb-off', fromLevel: 1, toLevel: 0, points: [[578, 144.4], ...sampleCubicBezier([574, 144.4], [546, 144.4], [528, 102], [500, 102], 28), [480, 102]] },
    { id: 'n-wb-on',  fromLevel: 0, toLevel: 1, points: [[480, 102], ...sampleCubicBezier([460, 102], [432, 102], [414, 144.4], [386, 144.4], 28), [382, 144.4]] },
    { id: 'n-eb-off', fromLevel: 1, toLevel: 0, points: [[382, 166.6], ...sampleCubicBezier([386, 166.6], [414, 166.6], [432, 214], [460, 214], 28), [480, 214]] },
    { id: 'n-eb-on',  fromLevel: 0, toLevel: 1, points: [[480, 214], ...sampleCubicBezier([500, 214], [528, 214], [546, 166.6], [574, 166.6], 28), [578, 166.6]] },

    // 2. South Diamond Interchange (8-lane V_MID x 3-lane South Ring)
    { id: 's-wb-off', fromLevel: 1, toLevel: 0, points: [[578, 473.4], ...sampleCubicBezier([574, 473.4], [546, 473.4], [528, 426], [500, 426], 28), [480, 426]] },
    { id: 's-wb-on',  fromLevel: 0, toLevel: 1, points: [[480, 426], ...sampleCubicBezier([460, 426], [432, 426], [414, 473.4], [386, 473.4], 28), [382, 473.4]] },
    { id: 's-eb-off', fromLevel: 1, toLevel: 0, points: [[382, 495.6], ...sampleCubicBezier([386, 495.6], [414, 495.6], [432, 538], [460, 538], 28), [480, 538]] },
    { id: 's-eb-on',  fromLevel: 0, toLevel: 1, points: [[480, 538], ...sampleCubicBezier([500, 538], [528, 538], [546, 495.6], [574, 495.6], 28), [578, 495.6]] },

    // 3. West Diamond Interchange (8-lane H_MID x 3-lane West Ring)
    { id: 'w-sb-off', fromLevel: 1, toLevel: 0, points: [[176.4, 224], ...sampleCubicBezier([176.4, 228], [176.4, 254], [132, 272], [132, 300], 28), [132, 320]] },
    { id: 'w-sb-on',  fromLevel: 0, toLevel: 1, points: [[132, 320], ...sampleCubicBezier([132, 340], [132, 368], [176.4, 386], [176.4, 412], 28), [176.4, 416]] },
    { id: 'w-nb-off', fromLevel: 1, toLevel: 0, points: [[198.6, 416], ...sampleCubicBezier([198.6, 412], [198.6, 386], [248, 368], [248, 340], 28), [248, 320]] },
    { id: 'w-nb-on',  fromLevel: 0, toLevel: 1, points: [[248, 320], ...sampleCubicBezier([248, 300], [248, 272], [198.6, 254], [198.6, 228], 28), [198.6, 224]] },

    // 4. East Full Cloverleaf Interchange (Free-flow 0 signals: 3-lane East Ring x 8-lane H_MID)
    { id: 'e-ne-loop', fromLevel: 1, toLevel: 0, points: sampleArc(803.6, 287.75, 20.0, Math.PI, Math.PI * 2.5, 44) },
    { id: 'e-nw-loop', fromLevel: 0, toLevel: 1, points: sampleArc(741.4, 287.75, 20.0, Math.PI * 0.5, Math.PI * 2.0, 44) },
    { id: 'e-sw-loop', fromLevel: 1, toLevel: 0, points: sampleArc(741.4, 352.25, 20.0, 0, Math.PI * 1.5, 44) },
    { id: 'e-se-loop', fromLevel: 0, toLevel: 1, points: sampleArc(803.6, 352.25, 20.0, -Math.PI * 0.5, Math.PI, 44) },

    {
      id: 'e-ne-outer', fromLevel: 0, toLevel: 1,
      points: [
        [876, 307.75],
        ...sampleCubicBezier([868, 307.75], [848, 307.75], [848, 268], [828, 252], 22),
        ...sampleCubicBezier([828, 252], [808, 236], [783.6, 236], [783.6, 220], 22),
        [783.6, 214],
      ],
    },
    {
      id: 'e-nw-outer', fromLevel: 1, toLevel: 0,
      points: [
        [761.4, 214],
        ...sampleCubicBezier([761.4, 220], [761.4, 236], [737, 236], [717, 252], 22),
        ...sampleCubicBezier([717, 252], [697, 268], [697, 307.75], [676, 307.75], 22),
        [668, 307.75],
      ],
    },
    {
      id: 'e-sw-outer', fromLevel: 0, toLevel: 1,
      points: [
        [668, 332.25],
        ...sampleCubicBezier([676, 332.25], [697, 332.25], [697, 372], [717, 388], 22),
        ...sampleCubicBezier([717, 388], [737, 404], [761.4, 404], [761.4, 420], 22),
        [761.4, 426],
      ],
    },
    {
      id: 'e-se-outer', fromLevel: 1, toLevel: 0,
      points: [
        [783.6, 426],
        ...sampleCubicBezier([783.6, 420], [783.6, 404], [808, 404], [828, 388], 22),
        ...sampleCubicBezier([828, 388], [848, 372], [848, 332.25], [868, 332.25], 22),
        [876, 332.25],
      ],
    },
  ];
  const ramps = rampDefs.map((rd) => buildRampGeometry({ ...rd, width: W_RAMP }));

  // Natural flared acceleration/deceleration transitions, dashed merge/diverge lines & gore zones
  const goreZones = [];
  const mergeLines = [];
  const rampTransitions = [];
  const addTransition = (rampIdx, kind, level, mx, my, dir, mainHalfW, tLen = 20, pLen = 10) => {
    const tr = buildRampTransition({
      kind,
      level,
      mainlineCenter: [mx, my],
      dir,
      mainlineHalfWidth: mainHalfW,
      rampSide: 1,
      rampWidth: W_RAMP,
      taperLen: tLen,
      parallelLen: pLen,
      ramp: ramps[rampIdx],
      edgeInset: level === 1 ? 0.35 : 0.65,
      goreCost: 9.0,
    });
    rampTransitions.push(tr);
    if (tr.mergeLine) mergeLines.push(tr.mergeLine);
    if (tr.goreZone) goreZones.push(tr.goreZone);
  };

  // North Diamond L1 transitions
  addTransition(0, 'diverge', 1, 578, OUT_N_Y, [-1, 0], W_EXP * 0.5, 22, 10, 3.8);
  addTransition(1, 'merge',   1, 382, OUT_N_Y, [-1, 0], W_EXP * 0.5, 22, 10, 3.8);
  addTransition(2, 'diverge', 1, 382, IN_N_Y,  [1, 0],  W_EXP * 0.5, 22, 10, 3.8);
  addTransition(3, 'merge',   1, 578, IN_N_Y,  [1, 0],  W_EXP * 0.5, 22, 10, 3.8);

  // South Diamond L1 transitions
  addTransition(4, 'diverge', 1, 578, IN_S_Y,  [-1, 0], W_EXP * 0.5, 22, 10, 3.8);
  addTransition(5, 'merge',   1, 382, IN_S_Y,  [-1, 0], W_EXP * 0.5, 22, 10, 3.8);
  addTransition(6, 'diverge', 1, 382, OUT_S_Y, [1, 0],  W_EXP * 0.5, 22, 10, 3.8);
  addTransition(7, 'merge',   1, 578, OUT_S_Y, [1, 0],  W_EXP * 0.5, 22, 10, 3.8);

  // West Diamond L1 transitions
  addTransition(8,  'diverge', 1, OUT_W_X, 224, [0, 1],  W_EXP * 0.5, 18, 8, 3.6);
  addTransition(9,  'merge',   1, OUT_W_X, 416, [0, 1],  W_EXP * 0.5, 18, 8, 3.6);
  addTransition(10, 'diverge', 1, IN_W_X,  416, [0, -1], W_EXP * 0.5, 18, 8, 3.6);
  addTransition(11, 'merge',   1, IN_W_X,  224, [0, -1], W_EXP * 0.5, 18, 8, 3.6);

  // East Full Cloverleaf inner loop transitions (L1 & L0)
  addTransition(12, 'diverge', 1, OUT_E_X, 287.75, [0, -1], W_EXP * 0.5,  12, 4, 3.2);
  addTransition(12, 'merge',   0, 803.6,   H_MID,  [-1, 0], W_ART8 * 0.5, 12, 4, 3.2);
  addTransition(13, 'diverge', 0, 741.4,   H_MID,  [-1, 0], W_ART8 * 0.5, 12, 4, 3.2);
  addTransition(13, 'merge',   1, IN_E_X,  287.75, [0, 1],  W_EXP * 0.5,  12, 4, 3.2);
  addTransition(14, 'diverge', 1, IN_E_X,  352.25, [0, 1],  W_EXP * 0.5,  12, 4, 3.2);
  addTransition(14, 'merge',   0, 741.4,   H_MID,  [1, 0],  W_ART8 * 0.5, 12, 4, 3.2);
  addTransition(15, 'diverge', 0, 803.6,   H_MID,  [1, 0],  W_ART8 * 0.5, 12, 4, 3.2);
  addTransition(15, 'merge',   1, OUT_E_X, 352.25, [0, -1], W_EXP * 0.5,  12, 4, 3.2);

  // East Full Cloverleaf outer directional ramp transitions (L1 & L0)
  addTransition(16, 'diverge', 0, 876,     H_MID, [-1, 0], W_ART8 * 0.5, 14, 6, 3.4);
  addTransition(16, 'merge',   1, OUT_E_X, 214,   [0, -1], W_EXP * 0.5,  14, 6, 3.4);
  addTransition(17, 'diverge', 1, IN_E_X,  214,   [0, 1],  W_EXP * 0.5,  14, 6, 3.4);
  addTransition(17, 'merge',   0, 668,     H_MID, [-1, 0], W_ART8 * 0.5, 14, 6, 3.4);
  addTransition(18, 'diverge', 0, 668,     H_MID, [1, 0],  W_ART8 * 0.5, 14, 6, 3.4);
  addTransition(18, 'merge',   1, IN_E_X,  426,   [0, 1],  W_EXP * 0.5,  14, 6, 3.4);
  addTransition(19, 'diverge', 1, OUT_E_X, 426,   [0, -1], W_EXP * 0.5,  14, 6, 3.4);
  addTransition(19, 'merge',   0, 876,     H_MID, [1, 0],  W_ART8 * 0.5, 14, 6, 3.4);

  // Upstream 20m white solid channelization lines before diverge gore zones
  solidLines.push(
    // L1 3-lane expressway diverges (divider between lane 1 and outermost exit lane 2 at +1.8m right of travel dir)
    { x1: 616, y1: OUT_N_Y - 1.8, x2: 596, y2: OUT_N_Y - 1.8, level: 1, kind: 'white', cost: 75.0 },
    { x1: 344, y1: IN_N_Y + 1.8, x2: 364, y2: IN_N_Y + 1.8, level: 1, kind: 'white', cost: 75.0 },
    { x1: 616, y1: IN_S_Y - 1.8, x2: 596, y2: IN_S_Y - 1.8, level: 1, kind: 'white', cost: 75.0 },
    { x1: 344, y1: OUT_S_Y + 1.8, x2: 364, y2: OUT_S_Y + 1.8, level: 1, kind: 'white', cost: 75.0 },
    // L0 8-lane H_MID cloverleaf outer diverges (divider between lane 2 and outermost exit lane 3 at ±10.5m)
    { x1: 646, y1: H_MID + 10.5, x2: 666, y2: H_MID + 10.5, level: 0, kind: 'white', cost: 75.0 },
    { x1: 892, y1: H_MID - 10.5, x2: 876, y2: H_MID - 10.5, level: 0, kind: 'white', cost: 75.0 }
  );

  // Mid-block 36m white no-lane-change solid lines
  for (const off of [-7.2, -3.6, 3.6, 7.2]) {
    solidLines.push({ x1: 382, y1: H_N + off, x2: 418, y2: H_N + off, level: 0, kind: 'white', cost: 75.0 });
    solidLines.push({ x1: 542, y1: H_S + off, x2: 578, y2: H_S + off, level: 0, kind: 'white', cost: 75.0 });
  }
  for (const off of [-1.8, 1.8]) {
    solidLines.push({ x1: 455, y1: OUT_N_Y + off, x2: 491, y2: OUT_N_Y + off, level: 1, kind: 'white', cost: 75.0 });
    solidLines.push({ x1: 455, y1: IN_N_Y + off, x2: 491, y2: IN_N_Y + off, level: 1, kind: 'white', cost: 75.0 });
  }

  // Ground intersection openZones & junctions (with exact 2/4/6/8-lane channelization)
  const openZones = [makeCirclePoly(RB_X, RB_Y, RB_OUTER_R + 0.6, 40)];
  const junctions = [];
  const addJ = (x, y, ewW, nsW, ewLpd, nsLpd, ewCls, nsCls, opts = {}) => {
    const padX = opts.padX ?? 4.8;
    const padY = opts.padY ?? 4.8;
    openZones.push(rectanglePolygon(x, y, nsW + padX, ewW + padY, 0));
    const legs = opts.legs || make4Legs(ewW * 0.5, nsW * 0.5, ewLpd, nsLpd, ewCls, nsCls);
    junctions.push({
      x,
      y,
      level: 0,
      boxRadius: Math.max(ewW, nsW) * 0.5 + 4.2,
      legs,
    });
  };

  // Top & bottom 6-lane arterial rows (H_N, H_S)
  for (const hy of [H_N, H_S]) {
    const isTop = hy === H_N;
    addJ(V_W, hy, W_ART6, W_ART6, 3, 3, ROAD_CLASS.ARTERIAL, ROAD_CLASS.ARTERIAL);
    for (const lx of [LV_W, LV_NW, LV_NE, LV_E]) {
      addJ(lx, hy, W_ART6, W_LOC, 3, 1, ROAD_CLASS.ARTERIAL, ROAD_CLASS.LOCAL, {
        legs: [
          { dirX: 1, dirY: 0, halfRoad: W_ART6 * 0.5, lanesPerDir: 3, mouthDist: W_LOC * 0.5 + 1.6, roadClass: ROAD_CLASS.ARTERIAL },
          { dirX: -1, dirY: 0, halfRoad: W_ART6 * 0.5, lanesPerDir: 3, mouthDist: W_LOC * 0.5 + 1.6, roadClass: ROAD_CLASS.ARTERIAL },
          { dirX: 0, dirY: isTop ? 1 : -1, halfRoad: W_LOC * 0.5, lanesPerDir: 1, mouthDist: W_ART6 * 0.5 + 1.6, roadClass: ROAD_CLASS.LOCAL },
        ],
      });
    }
    addJ(V_C1, hy, W_ART6, W_COL4, 3, 2, ROAD_CLASS.ARTERIAL, ROAD_CLASS.COLLECTOR);
    addJ(V_MID, hy, W_ART6, W_ART8, 3, 4, ROAD_CLASS.ARTERIAL, ROAD_CLASS.ARTERIAL);
    addJ(V_C2, hy, W_ART6, W_COL4, 3, 2, ROAD_CLASS.ARTERIAL, ROAD_CLASS.COLLECTOR);
    addJ(V_E, hy, W_ART6, W_ART6, 3, 3, ROAD_CLASS.ARTERIAL, ROAD_CLASS.ARTERIAL);
  }

  // Outer collector rows (H_NW_NE, H_SW_SE)
  for (const hy of [H_NW_NE, H_SW_SE]) {
    const vDir = hy === H_NW_NE ? -1 : 1;
    addJ(V_W, hy, W_COL2, W_ART6, 1, 3, ROAD_CLASS.COLLECTOR, ROAD_CLASS.ARTERIAL, {
      legs: [
        { dirX: 1, dirY: 0, halfRoad: W_COL2 * 0.5, lanesPerDir: 1, mouthDist: W_ART6 * 0.5 + 1.6, roadClass: ROAD_CLASS.COLLECTOR },
        { dirX: 0, dirY: 1, halfRoad: W_ART6 * 0.5, lanesPerDir: 3, mouthDist: W_COL2 * 0.5 + 1.6, roadClass: ROAD_CLASS.ARTERIAL },
        { dirX: 0, dirY: -1, halfRoad: W_ART6 * 0.5, lanesPerDir: 3, mouthDist: W_COL2 * 0.5 + 1.6, roadClass: ROAD_CLASS.ARTERIAL },
      ],
    });
    for (const lx of [LV_W, LV_NW, LV_NE, LV_E]) {
      addJ(lx, hy, W_COL2, W_LOC, 1, 1, ROAD_CLASS.COLLECTOR, ROAD_CLASS.LOCAL, {
        legs: [
          { dirX: 1, dirY: 0, halfRoad: W_COL2 * 0.5, lanesPerDir: 1, mouthDist: W_LOC * 0.5 + 1.6, roadClass: ROAD_CLASS.COLLECTOR },
          { dirX: -1, dirY: 0, halfRoad: W_COL2 * 0.5, lanesPerDir: 1, mouthDist: W_LOC * 0.5 + 1.6, roadClass: ROAD_CLASS.COLLECTOR },
          { dirX: 0, dirY: vDir, halfRoad: W_LOC * 0.5, lanesPerDir: 1, mouthDist: W_COL2 * 0.5 + 1.6, roadClass: ROAD_CLASS.LOCAL },
        ],
      });
    }
    addJ(V_C1, hy, W_COL2, W_COL4, 1, 2, ROAD_CLASS.COLLECTOR, ROAD_CLASS.COLLECTOR, {
      legs: [
        { dirX: -1, dirY: 0, halfRoad: W_COL2 * 0.5, lanesPerDir: 1, mouthDist: W_COL4 * 0.5 + 1.6, roadClass: ROAD_CLASS.COLLECTOR },
        { dirX: 0, dirY: 1, halfRoad: W_COL4 * 0.5, lanesPerDir: 2, mouthDist: W_COL2 * 0.5 + 1.6, roadClass: ROAD_CLASS.COLLECTOR },
        { dirX: 0, dirY: -1, halfRoad: W_COL4 * 0.5, lanesPerDir: 2, mouthDist: W_COL2 * 0.5 + 1.6, roadClass: ROAD_CLASS.COLLECTOR },
      ],
    });
    addJ(V_C2, hy, W_COL2, W_COL4, 1, 2, ROAD_CLASS.COLLECTOR, ROAD_CLASS.COLLECTOR, {
      legs: [
        { dirX: 1, dirY: 0, halfRoad: W_COL2 * 0.5, lanesPerDir: 1, mouthDist: W_COL4 * 0.5 + 1.6, roadClass: ROAD_CLASS.COLLECTOR },
        { dirX: 0, dirY: 1, halfRoad: W_COL4 * 0.5, lanesPerDir: 2, mouthDist: W_COL2 * 0.5 + 1.6, roadClass: ROAD_CLASS.COLLECTOR },
        { dirX: 0, dirY: -1, halfRoad: W_COL4 * 0.5, lanesPerDir: 2, mouthDist: W_COL2 * 0.5 + 1.6, roadClass: ROAD_CLASS.COLLECTOR },
      ],
    });
    addJ(V_E, hy, W_COL2, W_ART6, 1, 3, ROAD_CLASS.COLLECTOR, ROAD_CLASS.ARTERIAL, {
      legs: [
        { dirX: -1, dirY: 0, halfRoad: W_COL2 * 0.5, lanesPerDir: 1, mouthDist: W_ART6 * 0.5 + 1.6, roadClass: ROAD_CLASS.COLLECTOR },
        { dirX: 0, dirY: 1, halfRoad: W_ART6 * 0.5, lanesPerDir: 3, mouthDist: W_COL2 * 0.5 + 1.6, roadClass: ROAD_CLASS.ARTERIAL },
        { dirX: 0, dirY: -1, halfRoad: W_ART6 * 0.5, lanesPerDir: 3, mouthDist: W_COL2 * 0.5 + 1.6, roadClass: ROAD_CLASS.ARTERIAL },
      ],
    });
  }

  // CBD collector rows (H_CBD_N, H_CBD_S)
  for (const hy of [H_CBD_N, H_CBD_S]) {
    const vDir = hy === H_CBD_N ? 1 : -1;
    addJ(V_C1, hy, W_COL2, W_COL4, 1, 2, ROAD_CLASS.COLLECTOR, ROAD_CLASS.COLLECTOR, {
      legs: [
        { dirX: 1, dirY: 0, halfRoad: W_COL2 * 0.5, lanesPerDir: 1, mouthDist: W_COL4 * 0.5 + 1.6, roadClass: ROAD_CLASS.COLLECTOR },
        { dirX: 0, dirY: 1, halfRoad: W_COL4 * 0.5, lanesPerDir: 2, mouthDist: W_COL2 * 0.5 + 1.6, roadClass: ROAD_CLASS.COLLECTOR },
        { dirX: 0, dirY: -1, halfRoad: W_COL4 * 0.5, lanesPerDir: 2, mouthDist: W_COL2 * 0.5 + 1.6, roadClass: ROAD_CLASS.COLLECTOR },
      ],
    });
    for (const lx of [LV_CBD_W, LV_CBD_E]) {
      addJ(lx, hy, W_COL2, W_LOC, 1, 1, ROAD_CLASS.COLLECTOR, ROAD_CLASS.LOCAL, {
        legs: [
          { dirX: 1, dirY: 0, halfRoad: W_COL2 * 0.5, lanesPerDir: 1, mouthDist: W_LOC * 0.5 + 1.6, roadClass: ROAD_CLASS.COLLECTOR },
          { dirX: -1, dirY: 0, halfRoad: W_COL2 * 0.5, lanesPerDir: 1, mouthDist: W_LOC * 0.5 + 1.6, roadClass: ROAD_CLASS.COLLECTOR },
          { dirX: 0, dirY: vDir, halfRoad: W_LOC * 0.5, lanesPerDir: 1, mouthDist: W_COL2 * 0.5 + 1.6, roadClass: ROAD_CLASS.LOCAL },
        ],
      });
    }
    addJ(V_MID, hy, W_COL2, W_ART8, 1, 4, ROAD_CLASS.COLLECTOR, ROAD_CLASS.ARTERIAL);
    addJ(V_C2, hy, W_COL2, W_COL4, 1, 2, ROAD_CLASS.COLLECTOR, ROAD_CLASS.COLLECTOR, {
      legs: [
        { dirX: -1, dirY: 0, halfRoad: W_COL2 * 0.5, lanesPerDir: 1, mouthDist: W_COL4 * 0.5 + 1.6, roadClass: ROAD_CLASS.COLLECTOR },
        { dirX: 0, dirY: 1, halfRoad: W_COL4 * 0.5, lanesPerDir: 2, mouthDist: W_COL2 * 0.5 + 1.6, roadClass: ROAD_CLASS.COLLECTOR },
        { dirX: 0, dirY: -1, halfRoad: W_COL4 * 0.5, lanesPerDir: 2, mouthDist: W_COL2 * 0.5 + 1.6, roadClass: ROAD_CLASS.COLLECTOR },
      ],
    });
  }

  // H_MID (8-lane) intersections
  addJ(V_W, H_MID, W_ART8, W_ART6, 4, 3, ROAD_CLASS.ARTERIAL, ROAD_CLASS.ARTERIAL);
  addJ(V_C1, H_MID, W_ART8, W_COL4, 4, 2, ROAD_CLASS.ARTERIAL, ROAD_CLASS.COLLECTOR);
  addJ(LV_CBD_W, H_MID, W_ART8, W_LOC, 4, 1, ROAD_CLASS.ARTERIAL, ROAD_CLASS.LOCAL);
  addJ(LV_CBD_E, H_MID, W_ART8, W_LOC, 4, 1, ROAD_CLASS.ARTERIAL, ROAD_CLASS.LOCAL);
  addJ(V_C2, H_MID, W_ART8, W_COL4, 4, 2, ROAD_CLASS.ARTERIAL, ROAD_CLASS.COLLECTOR);
  addJ(V_E, H_MID, W_ART8, W_ART6, 4, 3, ROAD_CLASS.ARTERIAL, ROAD_CLASS.ARTERIAL);

  // 6 Signalized Diamond Ramp Terminals on 8-lane V_MID & H_MID
  const addNSRampTerm = (cx, cy, offFromEast) => {
    addJ(cx, cy, W_RAMP, W_ART8, 1, 4, ROAD_CLASS.RAMP, ROAD_CLASS.ARTERIAL, {
      padX: 5.2,
      padY: 7.4,
      legs: [
        { dirX: 1, dirY: 0, halfRoad: W_RAMP * 0.5, lanesPerDir: 1, mouthDist: W_ART8 * 0.5 + 1.6, roadClass: ROAD_CLASS.RAMP, isOneWay: true, allowIn: offFromEast, allowOut: !offFromEast },
        { dirX: -1, dirY: 0, halfRoad: W_RAMP * 0.5, lanesPerDir: 1, mouthDist: W_ART8 * 0.5 + 1.6, roadClass: ROAD_CLASS.RAMP, isOneWay: true, allowIn: !offFromEast, allowOut: offFromEast },
        { dirX: 0, dirY: 1, halfRoad: W_ART8 * 0.5, lanesPerDir: 4, mouthDist: W_RAMP * 0.5 + 1.6, roadClass: ROAD_CLASS.ARTERIAL },
        { dirX: 0, dirY: -1, halfRoad: W_ART8 * 0.5, lanesPerDir: 4, mouthDist: W_RAMP * 0.5 + 1.6, roadClass: ROAD_CLASS.ARTERIAL },
      ],
    });
  };
  addNSRampTerm(V_MID, 102, true);
  addNSRampTerm(V_MID, 214, false);
  addNSRampTerm(V_MID, 426, true);
  addNSRampTerm(V_MID, 538, false);

  const addEWRampTerm = (cx, cy, offFromNorth) => {
    addJ(cx, cy, W_ART8, W_RAMP, 4, 1, ROAD_CLASS.ARTERIAL, ROAD_CLASS.RAMP, {
      padX: 7.4,
      padY: 5.2,
      legs: [
        { dirX: 1, dirY: 0, halfRoad: W_ART8 * 0.5, lanesPerDir: 4, mouthDist: W_RAMP * 0.5 + 1.6, roadClass: ROAD_CLASS.ARTERIAL },
        { dirX: -1, dirY: 0, halfRoad: W_ART8 * 0.5, lanesPerDir: 4, mouthDist: W_RAMP * 0.5 + 1.6, roadClass: ROAD_CLASS.ARTERIAL },
        { dirX: 0, dirY: -1, halfRoad: W_RAMP * 0.5, lanesPerDir: 1, mouthDist: W_ART8 * 0.5 + 1.6, roadClass: ROAD_CLASS.RAMP, isOneWay: true, allowIn: offFromNorth, allowOut: !offFromNorth },
        { dirX: 0, dirY: 1, halfRoad: W_RAMP * 0.5, lanesPerDir: 1, mouthDist: W_ART8 * 0.5 + 1.6, roadClass: ROAD_CLASS.RAMP, isOneWay: true, allowIn: !offFromNorth, allowOut: offFromNorth },
      ],
    });
  };
  addEWRampTerm(132, H_MID, true);
  addEWRampTerm(248, H_MID, false);

  // Ground lane segments trimmed cleanly outside every openZone & roundabout
  const trimHorizontal = (y, xStart, xEnd, width, lpd, roadClass, breaks) => {
    const sorted = [...breaks].sort((a, b) => a[0] - b[0]);
    let cur = xStart;
    for (const [b0, b1] of sorted) {
      if (b0 - cur >= 4.0) lanes.push(makeLane(cur, y, b0, y, width, { lanesPerDir: lpd, roadClass }));
      cur = Math.max(cur, b1);
    }
    if (xEnd - cur >= 4.0) lanes.push(makeLane(cur, y, xEnd, y, width, { lanesPerDir: lpd, roadClass }));
  };
  const trimVertical = (x, yStart, yEnd, width, lpd, roadClass, breaks) => {
    const sorted = [...breaks].sort((a, b) => a[0] - b[0]);
    let cur = yStart;
    for (const [b0, b1] of sorted) {
      if (b0 - cur >= 4.0) lanes.push(makeLane(x, cur, x, b0, width, { lanesPerDir: lpd, roadClass }));
      cur = Math.max(cur, b1);
    }
    if (yEnd - cur >= 4.0) lanes.push(makeLane(x, cur, x, yEnd, width, { lanesPerDir: lpd, roadClass }));
  };

  const bArt8 = (c) => [c - (W_ART8 * 0.5 + 2.6), c + (W_ART8 * 0.5 + 2.6)];
  const bArt6 = (c) => [c - (W_ART6 * 0.5 + 2.6), c + (W_ART6 * 0.5 + 2.6)];
  const bCol4 = (c) => [c - (W_COL4 * 0.5 + 2.6), c + (W_COL4 * 0.5 + 2.6)];
  const bCol2 = (c) => [c - (W_COL2 * 0.5 + 2.6), c + (W_COL2 * 0.5 + 2.6)];
  const bLoc = (c) => [c - (W_LOC * 0.5 + 2.6), c + (W_LOC * 0.5 + 2.6)];
  const bRamp = (c) => [c - (W_RAMP * 0.5 + 3.9), c + (W_RAMP * 0.5 + 3.9)];

  trimHorizontal(H_N, 0, W, W_ART6, 3, ROAD_CLASS.ARTERIAL, [bArt6(V_W), bLoc(LV_W), bLoc(LV_NW), bCol4(V_C1), bArt8(V_MID), bCol4(V_C2), bLoc(LV_NE), bLoc(LV_E), bArt6(V_E)]);
  trimHorizontal(H_S, 0, W, W_ART6, 3, ROAD_CLASS.ARTERIAL, [bArt6(V_W), bLoc(LV_W), bLoc(LV_NW), bCol4(V_C1), bArt8(V_MID), bCol4(V_C2), bLoc(LV_NE), bLoc(LV_E), bArt6(V_E)]);
  trimHorizontal(H_MID, 0, W, W_ART8, 4, ROAD_CLASS.ARTERIAL, [
    bArt6(V_W), bRamp(132), bRamp(248), bCol4(V_C1), bLoc(LV_CBD_W),
    [RB_X - RB_OUTER_R - 0.8, RB_X + RB_OUTER_R + 0.8],
    bLoc(LV_CBD_E), bCol4(V_C2), bArt6(V_E),
  ]);

  trimVertical(V_W, 0, H, W_ART6, 3, ROAD_CLASS.ARTERIAL, [bArt6(H_N), bCol2(H_NW_NE), bArt8(H_MID), bCol2(H_SW_SE), bArt6(H_S)]);
  trimVertical(V_E, 0, H, W_ART6, 3, ROAD_CLASS.ARTERIAL, [bArt6(H_N), bCol2(H_NW_NE), bArt8(H_MID), bCol2(H_SW_SE), bArt6(H_S)]);
  trimVertical(V_MID, 0, H, W_ART8, 4, ROAD_CLASS.ARTERIAL, [
    bArt6(H_N), bRamp(102), bRamp(214), bCol2(H_CBD_N),
    [RB_Y - RB_OUTER_R - 0.8, RB_Y + RB_OUTER_R + 0.8],
    bCol2(H_CBD_S), bRamp(426), bRamp(538), bArt6(H_S),
  ]);

  trimVertical(V_C1, H_N + 13, H_S - 13, W_COL4, 2, ROAD_CLASS.COLLECTOR, [bCol2(H_NW_NE), bCol2(H_CBD_N), bArt8(H_MID), bCol2(H_CBD_S), bCol2(H_SW_SE)]);
  trimVertical(V_C2, H_N + 13, H_S - 13, W_COL4, 2, ROAD_CLASS.COLLECTOR, [bCol2(H_NW_NE), bCol2(H_CBD_N), bArt8(H_MID), bCol2(H_CBD_S), bCol2(H_SW_SE)]);
  trimHorizontal(H_NW_NE, V_W + 13, V_C1 - 10, W_COL2, 1, ROAD_CLASS.COLLECTOR, [bLoc(LV_W), bLoc(LV_NW)]);
  trimHorizontal(H_NW_NE, V_C2 + 10, V_E - 13, W_COL2, 1, ROAD_CLASS.COLLECTOR, [bLoc(LV_NE), bLoc(LV_E)]);
  trimHorizontal(H_SW_SE, V_W + 13, V_C1 - 10, W_COL2, 1, ROAD_CLASS.COLLECTOR, [bLoc(LV_W), bLoc(LV_NW)]);
  trimHorizontal(H_SW_SE, V_C2 + 10, V_E - 13, W_COL2, 1, ROAD_CLASS.COLLECTOR, [bLoc(LV_NE), bLoc(LV_E)]);
  trimHorizontal(H_CBD_N, V_C1 + 10, V_C2 - 10, W_COL2, 1, ROAD_CLASS.COLLECTOR, [bLoc(LV_CBD_W), bArt8(V_MID), bLoc(LV_CBD_E)]);
  trimHorizontal(H_CBD_S, V_C1 + 10, V_C2 - 10, W_COL2, 1, ROAD_CLASS.COLLECTOR, [bLoc(LV_CBD_W), bArt8(V_MID), bLoc(LV_CBD_E)]);

  for (const lx of [LV_CBD_W, LV_CBD_E]) {
    trimVertical(lx, H_CBD_N + 8.5, H_CBD_S - 8.5, W_LOC, 1, ROAD_CLASS.LOCAL, [bArt8(H_MID)]);
  }
  for (const lx of [LV_W, LV_NW, LV_NE, LV_E]) {
    trimVertical(lx, H_N + 13.5, H_NW_NE - 8.5, W_LOC, 1, ROAD_CLASS.LOCAL, []);
    trimVertical(lx, H_SW_SE + 8.5, H_S - 13.5, W_LOC, 1, ROAD_CLASS.LOCAL, []);
  }

  // Coordinated green-wave traffic lights (22 signals; 0 on L1, 0 on Roundabout, 0 on Cloverleaf, 0 on Locals)
  const trafficLights = [
    makeSignal(V_W, H_N, W_ART6 * 0.5, W_ART6 * 0.5, 3, 3, 0.0, '西北主干'),
    makeSignal(V_C1, H_N, W_ART6 * 0.5, W_COL4 * 0.5, 3, 2, 3.0, '北西次干'),
    makeSignal(V_MID, H_N, W_ART6 * 0.5, W_ART8 * 0.5, 3, 4, 6.0, '北中主干'),
    makeSignal(V_C2, H_N, W_ART6 * 0.5, W_COL4 * 0.5, 3, 2, 9.0, '北东次干'),
    makeSignal(V_E, H_N, W_ART6 * 0.5, W_ART6 * 0.5, 3, 3, 12.0, '东北主干'),

    makeSignal(V_W, H_S, W_ART6 * 0.5, W_ART6 * 0.5, 3, 3, 4.0, '西南主干'),
    makeSignal(V_C1, H_S, W_ART6 * 0.5, W_COL4 * 0.5, 3, 2, 7.0, '南西次干'),
    makeSignal(V_MID, H_S, W_ART6 * 0.5, W_ART8 * 0.5, 3, 4, 10.0, '南中主干'),
    makeSignal(V_C2, H_S, W_ART6 * 0.5, W_COL4 * 0.5, 3, 2, 13.0, '南东次干'),
    makeSignal(V_E, H_S, W_ART6 * 0.5, W_ART6 * 0.5, 3, 3, 2.0, '东南主干'),

    makeSignal(V_W, H_MID, W_ART8 * 0.5, W_ART6 * 0.5, 4, 3, 8.0, '西中主干'),
    makeSignal(V_C1, H_MID, W_ART8 * 0.5, W_COL4 * 0.5, 4, 2, 1.0, 'CBD西口'),
    makeSignal(V_C2, H_MID, W_ART8 * 0.5, W_COL4 * 0.5, 4, 2, 5.0, 'CBD东口'),
    makeSignal(V_E, H_MID, W_ART8 * 0.5, W_ART6 * 0.5, 4, 3, 14.0, '东中主干'),

    makeSignal(V_MID, H_CBD_N, W_COL2 * 0.5, W_ART8 * 0.5, 1, 4, 11.0, 'CBD北口'),
    makeSignal(V_MID, H_CBD_S, W_COL2 * 0.5, W_ART8 * 0.5, 1, 4, 11.0, 'CBD南口'),

    // 6 Diamond Ramp Terminals on 8-lane arterials
    makeSignal(V_MID, 102, W_RAMP * 0.5, W_ART8 * 0.5, 1, 4, 0.0, '北上匝道', {
      allowEast: false, allowWest: false,
      customApproaches: [{ x: V_MID + W_ART8 * 0.5 + 3.2, y: 102, nx: -1, ny: 0, halfWidth: W_RAMP * 0.5, axis: 'ew' }],
    }),
    makeSignal(V_MID, 214, W_RAMP * 0.5, W_ART8 * 0.5, 1, 4, 9.0, '北下匝道', {
      allowEast: false, allowWest: false,
      customApproaches: [{ x: V_MID - W_ART8 * 0.5 - 3.2, y: 214, nx: 1, ny: 0, halfWidth: W_RAMP * 0.5, axis: 'ew' }],
    }),
    makeSignal(V_MID, 426, W_RAMP * 0.5, W_ART8 * 0.5, 1, 4, 3.0, '南上匝道', {
      allowEast: false, allowWest: false,
      customApproaches: [{ x: V_MID + W_ART8 * 0.5 + 3.2, y: 426, nx: -1, ny: 0, halfWidth: W_RAMP * 0.5, axis: 'ew' }],
    }),
    makeSignal(V_MID, 538, W_RAMP * 0.5, W_ART8 * 0.5, 1, 4, 12.0, '南下匝道', {
      allowEast: false, allowWest: false,
      customApproaches: [{ x: V_MID - W_ART8 * 0.5 - 3.2, y: 538, nx: 1, ny: 0, halfWidth: W_RAMP * 0.5, axis: 'ew' }],
    }),
    makeSignal(132, H_MID, W_ART8 * 0.5, W_RAMP * 0.5, 4, 1, 2.0, '西外匝道', {
      allowNorth: false, allowSouth: false,
      customApproaches: [{ x: 132, y: H_MID - W_ART8 * 0.5 - 3.2, nx: 0, ny: 1, halfWidth: W_RAMP * 0.5, axis: 'ns' }],
    }),
    makeSignal(248, H_MID, W_ART8 * 0.5, W_RAMP * 0.5, 4, 1, 11.0, '西内匝道', {
      allowNorth: false, allowSouth: false,
      customApproaches: [{ x: 248, y: H_MID + W_ART8 * 0.5 + 3.2, nx: 0, ny: -1, halfWidth: W_RAMP * 0.5, axis: 'ns' }],
    }),
  ];

  // Bridge piers cleanly in the elevated deck median & flanking every ground underpass
  const bridgePiers = [];
  const MED_N = (OUT_N_Y + IN_N_Y) * 0.5; // 155.5
  const MED_S = (OUT_S_Y + IN_S_Y) * 0.5; // 484.5
  const MED_W = (OUT_W_X + IN_W_X) * 0.5; // 187.5
  const MED_E = (OUT_E_X + IN_E_X) * 0.5; // 772.5

  for (const [cx, hw] of [[V_C1, W_COL4 * 0.5], [V_MID, W_ART8 * 0.5], [V_C2, W_COL4 * 0.5]]) {
    bridgePiers.push({ x: cx - hw - 4.0, y: MED_N, r: 1.5 });
    bridgePiers.push({ x: cx + hw + 4.0, y: MED_N, r: 1.5 });
    bridgePiers.push({ x: cx - hw - 4.0, y: MED_S, r: 1.5 });
    bridgePiers.push({ x: cx + hw + 4.0, y: MED_S, r: 1.5 });
  }
  for (const x of [268, 405, 555, 692]) {
    bridgePiers.push({ x, y: MED_N, r: 1.4 });
    bridgePiers.push({ x, y: MED_S, r: 1.4 });
  }
  bridgePiers.push({ x: MED_W, y: H_MID - W_ART8 * 0.5 - 4.0, r: 1.5 });
  bridgePiers.push({ x: MED_W, y: H_MID + W_ART8 * 0.5 + 4.0, r: 1.5 });
  bridgePiers.push({ x: MED_E, y: H_MID - W_ART8 * 0.5 - 4.0, r: 1.5 });
  bridgePiers.push({ x: MED_E, y: H_MID + W_ART8 * 0.5 + 4.0, r: 1.5 });
  for (const y of [224, 416]) {
    bridgePiers.push({ x: MED_W, y, r: 1.4 });
    bridgePiers.push({ x: MED_E, y, r: 1.4 });
  }

  // City blocks strictly inset >= 4.5m from all 6/8-lane curbs, sidewalks, ramps & flared tapers
  const buildings = [
    // Outer North band (y: 3..30)
    rectPoly(4, 3, 34, 30),
    rectPoly(66, 3, 316, 30),
    rectPoly(344, 3, 460, 30),
    rectPoly(500, 3, 616, 30),
    rectPoly(644, 3, 894, 30),
    rectPoly(926, 3, 956, 30),
    // Outer South band (y: 610..637)
    rectPoly(4, 610, 34, 637),
    rectPoly(66, 610, 316, 637),
    rectPoly(344, 610, 460, 637),
    rectPoly(500, 610, 616, 637),
    rectPoly(644, 610, 894, 637),
    rectPoly(926, 610, 956, 637),
    // Outer West & East bands
    rectPoly(4, 62, 34, 300),
    rectPoly(4, 340, 34, 578),
    rectPoly(926, 62, 956, 300),
    rectPoly(926, 340, 956, 578),
    // NW/NE neighborhood blocks (between H_N=46 south curb 56.8 & H_NW_NE=108 north curb 102.3)
    rectPoly(66, 62, 108, 96),
    rectPoly(128, 62, 258, 96),
    rectPoly(278, 62, 316, 96),
    rectPoly(644, 62, 682, 96),
    rectPoly(702, 62, 832, 96),
    rectPoly(852, 62, 894, 96),
    // SW/SE neighborhood blocks
    rectPoly(66, 544, 108, 578),
    rectPoly(128, 544, 258, 578),
    rectPoly(278, 544, 316, 578),
    rectPoly(644, 544, 682, 578),
    rectPoly(702, 544, 832, 578),
    rectPoly(852, 544, 894, 578),
    // North & South middle blocks cleanly outside V_MID diamond ramp envelopes
    rectPoly(344, 62, 404, 98),
    rectPoly(556, 62, 616, 98),
    rectPoly(344, 542, 404, 578),
    rectPoly(556, 542, 616, 578),
    // CBD interior quadrant blocks (cleanly clear of 8-lane H_MID/V_MID & enlarged CBD roundabout)
    rectPoly(344, 268, 394, 300),
    rectPoly(344, 340, 394, 372),
    rectPoly(416, 268, 456, 288),
    rectPoly(504, 268, 544, 288),
    rectPoly(416, 352, 456, 372),
    rectPoly(504, 352, 544, 372),
    rectPoly(566, 268, 616, 300),
    rectPoly(566, 340, 616, 372),
    // Inner buffer blocks between ring expressway and CBD collectors
    rectPoly(344, 186, 412, 244),
    rectPoly(548, 186, 616, 244),
    rectPoly(344, 396, 412, 454),
    rectPoly(548, 396, 616, 454),
    // Outer ring buffer blocks (west of West Ring & east of East Ring, clear of ramps)
    rectPoly(66, 122, 146, 224),
    rectPoly(66, 416, 146, 518),
    rectPoly(818, 122, 894, 206),
    rectPoly(818, 434, 894, 518),
  ];

  const pedMap = buildMetropolisPedestrianMap(
    {
      W, H, W_ART8, W_ART6, W_COL4, W_COL2, W_LOC,
      H_N, H_NW_NE, H_CBD_N, H_MID, H_CBD_S, H_SW_SE, H_S,
      V_W, LV_W, LV_NW, V_C1, LV_CBD_W, V_MID, LV_CBD_E, V_C2, LV_NE, LV_E, V_E,
    },
    trafficLights,
    junctions
  );

  // Perimeter arterial entry portals across all 6-lane and 8-lane arterials
  const entryPortals = [];
  for (const [label, y] of [['北', H_N], ['南', H_S]]) {
    for (const [k, off] of [[0, 1.8], [1, 5.4], [2, 9.0]]) {
      entryPortals.push({ label: `${label}西入${k}`, x: 18, y: y + off, theta: 0, level: 0 });
      entryPortals.push({ label: `${label}东入${k}`, x: W - 18, y: y - off, theta: Math.PI, level: 0 });
    }
  }
  for (const [k, off] of [[0, 1.75], [1, 5.25], [2, 8.75], [3, 12.25]]) {
    entryPortals.push({ label: `中西入${k}`, x: 18, y: H_MID + off, theta: 0, level: 0 });
    entryPortals.push({ label: `中东入${k}`, x: W - 18, y: H_MID - off, theta: Math.PI, level: 0 });
    entryPortals.push({ label: `中北入${k}`, x: V_MID - off, y: 18, theta: Math.PI * 0.5, level: 0 });
    entryPortals.push({ label: `中南入${k}`, x: V_MID + off, y: H - 18, theta: -Math.PI * 0.5, level: 0 });
  }
  for (const [label, x] of [['西', V_W], ['东', V_E]]) {
    for (const [k, off] of [[0, 1.8], [1, 5.4], [2, 9.0]]) {
      entryPortals.push({ label: `${label}北入${k}`, x: x - off, y: 18, theta: Math.PI * 0.5, level: 0 });
      entryPortals.push({ label: `${label}南入${k}`, x: x + off, y: H - 18, theta: -Math.PI * 0.5, level: 0 });
    }
  }

  // 16 Exit portals: 12 perimeter arterial exits + 4 L1 Elevated Ring continueLoop checkpoints
  const exitPortals = [
    { label: '北东出', x: W - 16, y: H_N + 5.4, theta: 0, level: 0 },
    { label: '北西出', x: 16, y: H_N - 5.4, theta: Math.PI, level: 0 },
    { label: '中东出', x: W - 16, y: H_MID + 5.25, theta: 0, level: 0 },
    { label: '中西出', x: 16, y: H_MID - 5.25, theta: Math.PI, level: 0 },
    { label: '南东出', x: W - 16, y: H_S + 5.4, theta: 0, level: 0 },
    { label: '南西出', x: 16, y: H_S - 5.4, theta: Math.PI, level: 0 },
    { label: '西南出', x: V_W - 5.4, y: H - 16, theta: Math.PI * 0.5, level: 0 },
    { label: '西北出', x: V_W + 5.4, y: 16, theta: -Math.PI * 0.5, level: 0 },
    { label: '中南出', x: V_MID - 5.25, y: H - 16, theta: Math.PI * 0.5, level: 0 },
    { label: '中北出', x: V_MID + 5.25, y: 16, theta: -Math.PI * 0.5, level: 0 },
    { label: '东南出', x: V_E - 5.4, y: H - 16, theta: Math.PI * 0.5, level: 0 },
    { label: '东北出', x: V_E + 5.4, y: 16, theta: -Math.PI * 0.5, level: 0 },
    // 4 L1 Ring expressway transit checkpoints (continueLoop: keep circulating smoothly!)
    { label: '北环高架东', x: 605, y: IN_N_Y, theta: 0, level: 1, continueLoop: true },
    { label: '南环高架西', x: 355, y: IN_S_Y, theta: Math.PI, level: 1, continueLoop: true },
    { label: '西环高架南', x: OUT_W_X, y: 428, theta: Math.PI * 0.5, level: 1, continueLoop: true },
    { label: '东环高架北', x: OUT_E_X, y: 204, theta: -Math.PI * 0.5, level: 1, continueLoop: true },
  ];

  // Rich interior spawns across 3-lane L1 Ring + 8-lane/6-lane Arterials + 4-lane/2-lane Collectors + Locals
  const expLanes = [-3.6, 0, 3.6];
  const interiorSpawns = [
    // L1 3-lane Ring — North Outer WB & Inner EB
    ...([260, 340, 420, 520, 620, 700].map((x, i) => ({ label: `L1N_WB_${i}`, x, y: OUT_N_Y + expLanes[i % 3], theta: Math.PI, level: 1 }))),
    ...([260, 340, 420, 520, 620, 700].map((x, i) => ({ label: `L1N_EB_${i}`, x, y: IN_N_Y + expLanes[i % 3], theta: 0, level: 1 }))),
    // L1 3-lane Ring — South Outer EB & Inner WB
    ...([260, 340, 420, 520, 620, 700].map((x, i) => ({ label: `L1S_EB_${i}`, x, y: OUT_S_Y + expLanes[i % 3], theta: 0, level: 1 }))),
    ...([260, 340, 420, 520, 620, 700].map((x, i) => ({ label: `L1S_WB_${i}`, x, y: IN_S_Y + expLanes[i % 3], theta: Math.PI, level: 1 }))),
    // L1 3-lane Ring — West Outer SB & Inner NB
    ...([230, 290, 350, 410].map((y, i) => ({ label: `L1W_SB_${i}`, x: OUT_W_X + expLanes[i % 3], y, theta: Math.PI * 0.5, level: 1 }))),
    ...([230, 290, 350, 410].map((y, i) => ({ label: `L1W_NB_${i}`, x: IN_W_X + expLanes[i % 3], y, theta: -Math.PI * 0.5, level: 1 }))),
    // L1 3-lane Ring — East Outer NB & Inner SB
    ...([208, 430].map((y, i) => ({ label: `L1E_NB_${i}`, x: OUT_E_X + expLanes[i % 3], y, theta: -Math.PI * 0.5, level: 1 }))),
    ...([208, 430].map((y, i) => ({ label: `L1E_SB_${i}`, x: IN_E_X + expLanes[i % 3], y, theta: Math.PI * 0.5, level: 1 }))),
    // L0 6-lane Perimeter Arterials (H_N, H_S, V_W, V_E)
    ...([180, 390, 570, 780].map((x, i) => ({ label: `HN_EB_${i}`, x, y: H_N + [1.8, 5.4, 9.0][i % 3], theta: 0, level: 0 }))),
    ...([200, 410, 590, 760].map((x, i) => ({ label: `HN_WB_${i}`, x, y: H_N - [1.8, 5.4, 9.0][i % 3], theta: Math.PI, level: 0 }))),
    ...([180, 390, 570, 780].map((x, i) => ({ label: `HS_EB_${i}`, x, y: H_S + [1.8, 5.4, 9.0][i % 3], theta: 0, level: 0 }))),
    ...([200, 410, 590, 760].map((x, i) => ({ label: `HS_WB_${i}`, x, y: H_S - [1.8, 5.4, 9.0][i % 3], theta: Math.PI, level: 0 }))),
    ...([170, 250, 390, 470].map((y, i) => ({ label: `VW_SB_${i}`, x: V_W - [1.8, 5.4, 9.0][i % 3], y, theta: Math.PI * 0.5, level: 0 }))),
    ...([190, 270, 410, 490].map((y, i) => ({ label: `VW_NB_${i}`, x: V_W + [1.8, 5.4, 9.0][i % 3], y, theta: -Math.PI * 0.5, level: 0 }))),
    ...([170, 250, 390, 470].map((y, i) => ({ label: `VE_SB_${i}`, x: V_E - [1.8, 5.4, 9.0][i % 3], y, theta: Math.PI * 0.5, level: 0 }))),
    ...([190, 270, 410, 490].map((y, i) => ({ label: `VE_NB_${i}`, x: V_E + [1.8, 5.4, 9.0][i % 3], y, theta: -Math.PI * 0.5, level: 0 }))),
    // L0 8-lane Central Super Arterials (H_MID, V_MID)
    { label: 'HM_W1', x: 94,  y: H_MID + 8.75,  theta: 0, level: 0 },
    { label: 'HM_W2', x: 288, y: H_MID + 5.25,  theta: 0, level: 0 },
    { label: 'HM_W3', x: 288, y: H_MID + 12.25, theta: 0, level: 0 },
    { label: 'HM_E1', x: 654, y: H_MID - 5.25,  theta: Math.PI, level: 0 },
    { label: 'HM_E2', x: 882, y: H_MID - 8.75,  theta: Math.PI, level: 0 },
    { label: 'HM_CW', x: 368, y: H_MID + 5.25,  theta: 0, level: 0 },
    { label: 'HM_CE', x: 592, y: H_MID - 5.25,  theta: Math.PI, level: 0 },
    { label: 'VM_N1', x: V_MID - 5.25,  y: 78,  theta: Math.PI * 0.5, level: 0 },
    { label: 'VM_N2', x: V_MID - 12.25, y: 158, theta: Math.PI * 0.5, level: 0 },
    { label: 'VM_N3', x: V_MID + 5.25,  y: 236, theta: -Math.PI * 0.5, level: 0 },
    { label: 'VM_S1', x: V_MID - 5.25,  y: 404, theta: Math.PI * 0.5, level: 0 },
    { label: 'VM_S2', x: V_MID + 8.75,  y: 484, theta: -Math.PI * 0.5, level: 0 },
    { label: 'VM_S3', x: V_MID + 12.25, y: 564, theta: -Math.PI * 0.5, level: 0 },
    // L0 4-lane & 2-lane Collectors
    ...([160, 215, 425, 480].map((y, i) => ({ label: `VC1_S_${i}`, x: V_C1 - (i % 2 === 0 ? 1.8 : 5.4), y, theta: Math.PI * 0.5, level: 0 }))),
    ...([160, 215, 425, 480].map((y, i) => ({ label: `VC1_N_${i}`, x: V_C1 + (i % 2 === 0 ? 1.8 : 5.4), y, theta: -Math.PI * 0.5, level: 0 }))),
    ...([160, 215, 425, 480].map((y, i) => ({ label: `VC2_S_${i}`, x: V_C2 - (i % 2 === 0 ? 1.8 : 5.4), y, theta: Math.PI * 0.5, level: 0 }))),
    ...([160, 215, 425, 480].map((y, i) => ({ label: `VC2_N_${i}`, x: V_C2 + (i % 2 === 0 ? 1.8 : 5.4), y, theta: -Math.PI * 0.5, level: 0 }))),
    { label: 'HNW_E', x: 194, y: H_NW_NE + 2.85, theta: 0, level: 0 },
    { label: 'HNE_W', x: 766, y: H_NW_NE - 2.85, theta: Math.PI, level: 0 },
    { label: 'HSW_E', x: 194, y: H_SW_SE + 2.85, theta: 0, level: 0 },
    { label: 'HSE_W', x: 766, y: H_SW_SE - 2.85, theta: Math.PI, level: 0 },
    { label: 'HCBDN_E', x: 440, y: H_CBD_N + 2.85, theta: 0, level: 0 },
    { label: 'HCBDS_W', x: 520, y: H_CBD_S - 2.85, theta: Math.PI, level: 0 },
    // L0 Local streets
    { label: 'LOC_CBDW_N', x: LV_CBD_W + 2.3, y: 288, theta: -Math.PI * 0.5, level: 0 },
    { label: 'LOC_CBDE_S', x: LV_CBD_E - 2.3, y: 352, theta: Math.PI * 0.5, level: 0 },
    { label: 'LOC_WN', x: LV_W - 2.3, y: 78, theta: Math.PI * 0.5, level: 0 },
    { label: 'LOC_EN', x: LV_E + 2.3, y: 78, theta: -Math.PI * 0.5, level: 0 },
    { label: 'LOC_WS', x: LV_W + 2.3, y: 562, theta: -Math.PI * 0.5, level: 0 },
    { label: 'LOC_ES', x: LV_E - 2.3, y: 562, theta: Math.PI * 0.5, level: 0 },
  ];

  // Interior Ego autoRotateGoal checkpoints (4 L1 ring sides + CBD + 4 quadrants)
  const exitPoints = [
    { label: '东环高架北', x: OUT_E_X + 3.6, y: 204, theta: -Math.PI * 0.5, level: 1 },
    { label: '北环高架西', x: 420, y: OUT_N_Y - 3.6, theta: Math.PI, level: 1 },
    { label: '西环高架南', x: OUT_W_X - 3.6, y: 380, theta: Math.PI * 0.5, level: 1 },
    { label: '南环高架东', x: 540, y: OUT_S_Y + 3.6, theta: 0, level: 1 },
    { label: '北环高架东', x: 605, y: IN_N_Y + 3.6, theta: 0, level: 1 },
    { label: '南环高架西', x: 355, y: IN_S_Y - 3.6, theta: Math.PI, level: 1 },
    { label: 'CBD西大道', x: 368, y: H_MID + 5.25, theta: 0, level: 0 },
    { label: 'CBD东大道', x: 592, y: H_MID - 5.25, theta: Math.PI, level: 0 },
    { label: '北外主干', x: 580, y: H_N + 5.4, theta: 0, level: 0 },
    { label: '南外主干', x: 380, y: H_S - 5.4, theta: Math.PI, level: 0 },
    { label: '西外主干', x: V_W - 5.4, y: 240, theta: Math.PI * 0.5, level: 0 },
    { label: '东外主干', x: V_E + 5.4, y: 400, theta: -Math.PI * 0.5, level: 0 },
  ];

  // Ego starts in right-turn lane (Lane 3) of 8-lane V_MID NB → climbs South Diamond → 3-lane L1 Ring SE curve → East Ring NB!
  const egoStart = { x: V_MID + 12.25, y: 564, theta: -Math.PI * 0.5, level: 0 };
  const goal = { x: OUT_E_X + 3.6, y: 204, radius: 6.5, level: 1 };

  return {
    id: 'metropolis_ring',
    name: '环城立体都会 (960×640m)',
    shortName: '环城都会',
    description: '960×640m 真实尺度体系化立体城市：双幅 6 车道高架内环快速路 (L1 无灯) + 3 菱形立交 + 东四叶草全互通（含渐变变速车道与白色导流线）+ 双向 8 车道中轴 / 6 车道外环 / 4 车道次干道 + 路口分车道转向标线与全网循环。',
    worldWidth: W,
    worldHeight: H,
    cellSize: 1.25,
    numLevels: 2,
    enableRoadHierarchy: true,
    balancedExitWeights: true,
    defaultAgentCount: 90,
    maxAgentCount: 240,
    defaultPedestrianCount: 60,
    maxPedestrianCount: 200,
    roadPolygons,
    elevatedRoadPolygons,
    elevatedCenterlines,
    ramps,
    rampTransitions,
    goreZones,
    mergeLines,
    solidLines,
    bridgePiers,
    openZones,
    islands: [{ x: RB_X, y: RB_Y, radius: RB_ISLAND_R, level: 0 }],
    roundabouts: [{ x: RB_X, y: RB_Y, islandRadius: RB_ISLAND_R, outerRadius: RB_OUTER_R, level: 0 }],
    junctionCenters: [],
    junctions,
    trafficLights,
    buildings,
    lanes,
    stalledCars: [],
    sidewalkPolygons: pedMap.sidewalkPolygons,
    sidewalkGraph: pedMap.sidewalkGraph,
    crosswalks: pedMap.crosswalks,
    egoStart,
    goal,
    exitPoints,
    entryPortals,
    exitPortals,
    interiorSpawns,
    extraSpawns: [],
    networkNodes: [],
    npcRoutes: [],
    cornerCheckZone: null,
  };
}
