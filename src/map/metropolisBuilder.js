import { ROAD_CLASS, ROAD_CLASS_META } from '../core/presets.js';
import { rectanglePolygon } from '../core/math.js';
import {
  sampleCubicBezier,
  sampleArc,
  resamplePolyline,
  buildRibbonPolygon,
  buildRampGeometry,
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

function makeCirclePoly(cx, cy, radius, steps = 36) {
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

function addArcViaduct(elevPolys, elevCenterlines, lanes, cx, cy, radius, startRad, endRad, width, steps = 28) {
  const rawPts = sampleArc(cx, cy, radius, startRad, endRad, steps);
  const resampled = resamplePolyline(rawPts, 2.4);
  elevPolys.push(buildRibbonPolygon(resampled, width));
  elevCenterlines.push({ points: resampled.map((p) => [p.x, p.y]) });
  for (let i = 0; i < resampled.length - 1; i++) {
    const a = resampled[i];
    const b = resampled[i + 1];
    lanes.push(
      makeLane(a.x, a.y, b.x, b.y, width, {
        level: 1,
        isOneWay: true,
        lanesPerDir: 2,
        roadClass: ROAD_CLASS.EXPRESSWAY,
      })
    );
  }
}

function buildMetropolisPedestrianMap(layout, trafficLights, junctions) {
  const {
    W, H, W_ART, W_COL, W_LOC,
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

  // Top arterial H_N (y=52)
  const bN = [
    makeBox(V_W, H_N, W_ART, W_ART),
    makeBox(LV_W, H_N, W_LOC, W_ART, { north: false, sig: false }),
    makeBox(LV_NW, H_N, W_LOC, W_ART, { north: false, sig: false }),
    makeBox(V_C1, H_N, W_COL, W_ART),
    makeBox(V_MID, H_N, W_ART, W_ART),
    makeBox(V_C2, H_N, W_COL, W_ART),
    makeBox(LV_NE, H_N, W_LOC, W_ART, { north: false, sig: false }),
    makeBox(LV_E, H_N, W_LOC, W_ART, { north: false, sig: false }),
    makeBox(V_E, H_N, W_ART, W_ART),
  ];
  for (let i = 0; i < bN.length - 1; i++) linkH(bN[i], bN[i + 1]);

  // Bottom arterial H_S (y=588)
  const bS = [
    makeBox(V_W, H_S, W_ART, W_ART),
    makeBox(LV_W, H_S, W_LOC, W_ART, { south: false, sig: false }),
    makeBox(LV_NW, H_S, W_LOC, W_ART, { south: false, sig: false }),
    makeBox(V_C1, H_S, W_COL, W_ART),
    makeBox(V_MID, H_S, W_ART, W_ART),
    makeBox(V_C2, H_S, W_COL, W_ART),
    makeBox(LV_NE, H_S, W_LOC, W_ART, { south: false, sig: false }),
    makeBox(LV_E, H_S, W_LOC, W_ART, { south: false, sig: false }),
    makeBox(V_E, H_S, W_ART, W_ART),
  ];
  for (let i = 0; i < bS.length - 1; i++) linkH(bS[i], bS[i + 1]);

  // Outer NW/NE collector row (y=112)
  const nwW = makeBox(V_W, H_NW_NE, W_ART, W_COL, { west: false });
  const nw1 = makeBox(LV_W, H_NW_NE, W_LOC, W_COL, { south: false, sig: false });
  const nw2 = makeBox(LV_NW, H_NW_NE, W_LOC, W_COL, { south: false, sig: false });
  const nwC = makeBox(V_C1, H_NW_NE, W_COL, W_COL, { east: false });
  linkH(nwW, nw1); linkH(nw1, nw2); linkH(nw2, nwC);

  const neC = makeBox(V_C2, H_NW_NE, W_COL, W_COL, { west: false });
  const ne1 = makeBox(LV_NE, H_NW_NE, W_LOC, W_COL, { south: false, sig: false });
  const ne2 = makeBox(LV_E, H_NW_NE, W_LOC, W_COL, { south: false, sig: false });
  const neE = makeBox(V_E, H_NW_NE, W_ART, W_COL, { east: false });
  linkH(neC, ne1); linkH(ne1, ne2); linkH(ne2, neE);

  // Outer SW/SE collector row (y=528)
  const swW = makeBox(V_W, H_SW_SE, W_ART, W_COL, { west: false });
  const sw1 = makeBox(LV_W, H_SW_SE, W_LOC, W_COL, { north: false, sig: false });
  const sw2 = makeBox(LV_NW, H_SW_SE, W_LOC, W_COL, { north: false, sig: false });
  const swC = makeBox(V_C1, H_SW_SE, W_COL, W_COL, { east: false });
  linkH(swW, sw1); linkH(sw1, sw2); linkH(sw2, swC);

  const seC = makeBox(V_C2, H_SW_SE, W_COL, W_COL, { west: false });
  const se1 = makeBox(LV_NE, H_SW_SE, W_LOC, W_COL, { north: false, sig: false });
  const se2 = makeBox(LV_E, H_SW_SE, W_LOC, W_COL, { north: false, sig: false });
  const seE = makeBox(V_E, H_SW_SE, W_ART, W_COL, { east: false });
  linkH(seC, se1); linkH(se1, se2); linkH(se2, seE);

  // Outer H_MID crossings at V_W & V_E (strictly outside West Diamond & East Cloverleaf!)
  const midW = makeBox(V_W, H_MID, W_ART, W_ART);
  const midE = makeBox(V_E, H_MID, W_ART, W_ART);

  // CBD collector rows (y=264 & y=376) — pedestrians stay cleanly outside Central Roundabout & ramps!
  const cnC1 = makeBox(V_C1, H_CBD_N, W_COL, W_COL, { west: false });
  const cnLW = makeBox(LV_CBD_W, H_CBD_N, W_LOC, W_COL, { north: false, sig: false });
  const cnM = makeBox(V_MID, H_CBD_N, W_ART, W_COL);
  const cnLE = makeBox(LV_CBD_E, H_CBD_N, W_LOC, W_COL, { north: false, sig: false });
  const cnC2 = makeBox(V_C2, H_CBD_N, W_COL, W_COL, { east: false });
  linkH(cnC1, cnLW); linkH(cnLW, cnM); linkH(cnM, cnLE); linkH(cnLE, cnC2);

  const csC1 = makeBox(V_C1, H_CBD_S, W_COL, W_COL, { west: false });
  const csLW = makeBox(LV_CBD_W, H_CBD_S, W_LOC, W_COL, { south: false, sig: false });
  const csM = makeBox(V_MID, H_CBD_S, W_ART, W_COL);
  const csLE = makeBox(LV_CBD_E, H_CBD_S, W_LOC, W_COL, { south: false, sig: false });
  const csC2 = makeBox(V_C2, H_CBD_S, W_COL, W_COL, { east: false });
  linkH(csC1, csLW); linkH(csLW, csM); linkH(csM, csLE); linkH(csLE, csC2);

  // CBD H_MID nodes (no crosswalks into West Diamond / Roundabout / East Cloverleaf)
  const cmC1 = makeBox(V_C1, H_MID, W_COL, W_ART);
  const cmLW = makeBox(LV_CBD_W, H_MID, W_LOC, W_ART, { sig: false });
  const cmLE = makeBox(LV_CBD_E, H_MID, W_LOC, W_ART, { sig: false });
  const cmC2 = makeBox(V_C2, H_MID, W_COL, W_ART);
  linkH(cmC1, cmLW);
  linkH(cmLE, cmC2);

  // Vertical links connecting every row into ONE fully connected citywide pedestrian graph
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

  // Subtle boundary stubs along perimeter arterials (strictly off roads)
  const artOff = W_ART * 0.5 + SIDE_OFF;
  addEdge(addNode(6, H_N - artOff, { isBoundary: true }), bN[0].nw);
  addEdge(addNode(6, H_N + artOff, { isBoundary: true }), bN[0].sw);
  addEdge(bN[8].ne, addNode(W - 6, H_N - artOff, { isBoundary: true }));
  addEdge(bN[8].se, addNode(W - 6, H_N + artOff, { isBoundary: true }));

  addEdge(addNode(6, H_S - artOff, { isBoundary: true }), bS[0].nw);
  addEdge(addNode(6, H_S + artOff, { isBoundary: true }), bS[0].sw);
  addEdge(bS[8].ne, addNode(W - 6, H_S - artOff, { isBoundary: true }));
  addEdge(bS[8].se, addNode(W - 6, H_S + artOff, { isBoundary: true }));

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
    expand(-6, H_N, W + 6, H_N, W_ART),
    expand(-6, H_S, W + 6, H_S, W_ART),
    expand(V_W, -6, V_W, H + 6, W_ART),
    expand(V_E, -6, V_E, H + 6, W_ART),
    expand(V_C1, H_N, V_C1, H_S, W_COL),
    expand(V_C2, H_N, V_C2, H_S, W_COL),
    expand(V_W, H_NW_NE, V_C1, H_NW_NE, W_COL),
    expand(V_C2, H_NW_NE, V_E, H_NW_NE, W_COL),
    expand(V_W, H_SW_SE, V_C1, H_SW_SE, W_COL),
    expand(V_C2, H_SW_SE, V_E, H_SW_SE, W_COL),
    expand(V_C1, H_CBD_N, V_C2, H_CBD_N, W_COL),
    expand(V_C1, H_CBD_S, V_C2, H_CBD_S, W_COL),
    expand(V_C1, H_MID, LV_CBD_W + 18, H_MID, W_ART),
    expand(LV_CBD_E - 18, H_MID, V_C2, H_MID, W_ART),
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
    expand(-6, H_MID, V_W + 14, H_MID, W_ART),
    expand(V_E - 14, H_MID, W + 6, H_MID, W_ART),
  ];

  return { sidewalkPolygons, sidewalkGraph: { nodes, edges }, crosswalks };
}

export function buildMetropolisRingScenario() {
  const W = 960;
  const H = 640;

  const W_EXP = 7.6;   // one-way 2-lane carriageway (x2 decks = 4 lanes total)
  const W_ART = 15.2;  // two-way 4-lane arterial
  const W_COL = 11.4;  // two-way 2-lane collector
  const W_LOC = 9.2;   // two-way local street
  const W_RAMP = 6.2;  // one-way 1-lane ramp

  // Ground grid axes
  const H_N = 52;
  const H_NW_NE = 112;
  const H_CBD_N = 264;
  const H_MID = 320;
  const H_CBD_S = 376;
  const H_SW_SE = 528;
  const H_S = 588;

  const V_W = 56;
  const LV_W = 118;
  const LV_NW = 268;
  const V_C1 = 326;
  const LV_CBD_W = 403;
  const V_MID = 480;
  const LV_CBD_E = 557;
  const V_C2 = 634;
  const LV_NE = 692;
  const LV_E = 842;
  const V_E = 904;

  // L1 Closed Elevated Inner Ring Expressway (dual concentric loops, 12m center separation)
  const R_OUT = 42;
  const R_IN = 30;
  const ARC_X_W = 226;
  const ARC_X_E = 734;
  const ARC_Y_N = 194;
  const ARC_Y_S = 446;

  // Outer loop (CCW): North WB y=152, West SB x=184, South EB y=488, East NB x=776
  const OUT_N_Y = 152;
  const OUT_W_X = 184;
  const OUT_S_Y = 488;
  const OUT_E_X = 776;
  // Inner loop (CW): North EB y=164, East SB x=764, South WB y=476, West NB x=196
  const IN_N_Y = 164;
  const IN_E_X = 764;
  const IN_S_Y = 476;
  const IN_W_X = 196;

  // Central CBD Roundabout on L0 (480, 320)
  const RB_X = V_MID;
  const RB_Y = H_MID;
  const RB_ISLAND_R = 11.5;
  const RB_OUTER_R = 21.5;

  // Ground road polygons (level = 0)
  const roadPolygons = [
    // Perimeter & central arterials
    makeSegmentPoly(-6, H_N, W + 6, H_N, W_ART),
    makeSegmentPoly(-6, H_S, W + 6, H_S, W_ART),
    makeSegmentPoly(V_W, -6, V_W, H + 6, W_ART),
    makeSegmentPoly(V_E, -6, V_E, H + 6, W_ART),
    makeSegmentPoly(-6, H_MID, W + 6, H_MID, W_ART),
    makeSegmentPoly(V_MID, -6, V_MID, H + 6, W_ART),
    makeCirclePoly(RB_X, RB_Y, RB_OUTER_R, 40),
    // Collectors
    makeSegmentPoly(V_C1, H_N, V_C1, H_S, W_COL),
    makeSegmentPoly(V_C2, H_N, V_C2, H_S, W_COL),
    makeSegmentPoly(V_W, H_NW_NE, V_C1, H_NW_NE, W_COL),
    makeSegmentPoly(V_C2, H_NW_NE, V_E, H_NW_NE, W_COL),
    makeSegmentPoly(V_W, H_SW_SE, V_C1, H_SW_SE, W_COL),
    makeSegmentPoly(V_C2, H_SW_SE, V_E, H_SW_SE, W_COL),
    makeSegmentPoly(V_C1, H_CBD_N, V_C2, H_CBD_N, W_COL),
    makeSegmentPoly(V_C1, H_CBD_S, V_C2, H_CBD_S, W_COL),
    // Local streets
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

  // Elevated L1 Ring Road Polygons & Lanes (zero pinhole overlaps at tangent joins)
  const elevatedRoadPolygons = [
    // Outer Loop (CCW) straights
    makeSegmentPoly(ARC_X_E + 1, OUT_N_Y, ARC_X_W - 1, OUT_N_Y, W_EXP),
    makeSegmentPoly(OUT_W_X, ARC_Y_N - 1, OUT_W_X, ARC_Y_S + 1, W_EXP),
    makeSegmentPoly(ARC_X_W - 1, OUT_S_Y, ARC_X_E + 1, OUT_S_Y, W_EXP),
    makeSegmentPoly(OUT_E_X, ARC_Y_S + 1, OUT_E_X, ARC_Y_N - 1, W_EXP),
    // Inner Loop (CW) straights
    makeSegmentPoly(ARC_X_W - 1, IN_N_Y, ARC_X_E + 1, IN_N_Y, W_EXP),
    makeSegmentPoly(IN_E_X, ARC_Y_N - 1, IN_E_X, ARC_Y_S + 1, W_EXP),
    makeSegmentPoly(ARC_X_E + 1, IN_S_Y, ARC_X_W - 1, IN_S_Y, W_EXP),
    makeSegmentPoly(IN_W_X, ARC_Y_S + 1, IN_W_X, ARC_Y_N - 1, W_EXP),
  ];
  const elevatedCenterlines = [];

  const lanes = [
    // Outer Loop (CCW) straight lanes
    makeLane(ARC_X_E + 1, OUT_N_Y, ARC_X_W - 1, OUT_N_Y, W_EXP, { level: 1, isOneWay: true, lanesPerDir: 2, roadClass: ROAD_CLASS.EXPRESSWAY }),
    makeLane(OUT_W_X, ARC_Y_N - 1, OUT_W_X, ARC_Y_S + 1, W_EXP, { level: 1, isOneWay: true, lanesPerDir: 2, roadClass: ROAD_CLASS.EXPRESSWAY }),
    makeLane(ARC_X_W - 1, OUT_S_Y, ARC_X_E + 1, OUT_S_Y, W_EXP, { level: 1, isOneWay: true, lanesPerDir: 2, roadClass: ROAD_CLASS.EXPRESSWAY }),
    makeLane(OUT_E_X, ARC_Y_S + 1, OUT_E_X, ARC_Y_N - 1, W_EXP, { level: 1, isOneWay: true, lanesPerDir: 2, roadClass: ROAD_CLASS.EXPRESSWAY }),
    // Inner Loop (CW) straight lanes
    makeLane(ARC_X_W - 1, IN_N_Y, ARC_X_E + 1, IN_N_Y, W_EXP, { level: 1, isOneWay: true, lanesPerDir: 2, roadClass: ROAD_CLASS.EXPRESSWAY }),
    makeLane(IN_E_X, ARC_Y_N - 1, IN_E_X, ARC_Y_S + 1, W_EXP, { level: 1, isOneWay: true, lanesPerDir: 2, roadClass: ROAD_CLASS.EXPRESSWAY }),
    makeLane(ARC_X_E + 1, IN_S_Y, ARC_X_W - 1, IN_S_Y, W_EXP, { level: 1, isOneWay: true, lanesPerDir: 2, roadClass: ROAD_CLASS.EXPRESSWAY }),
    makeLane(IN_W_X, ARC_Y_S + 1, IN_W_X, ARC_Y_N - 1, W_EXP, { level: 1, isOneWay: true, lanesPerDir: 2, roadClass: ROAD_CLASS.EXPRESSWAY }),
  ];

  // Outer Loop (CCW) 4 corner arcs
  addArcViaduct(elevatedRoadPolygons, elevatedCenterlines, lanes, ARC_X_W, ARC_Y_N, R_OUT, -Math.PI * 0.5, -Math.PI, W_EXP);
  addArcViaduct(elevatedRoadPolygons, elevatedCenterlines, lanes, ARC_X_W, ARC_Y_S, R_OUT, Math.PI, Math.PI * 0.5, W_EXP);
  addArcViaduct(elevatedRoadPolygons, elevatedCenterlines, lanes, ARC_X_E, ARC_Y_S, R_OUT, Math.PI * 0.5, 0, W_EXP);
  addArcViaduct(elevatedRoadPolygons, elevatedCenterlines, lanes, ARC_X_E, ARC_Y_N, R_OUT, 0, -Math.PI * 0.5, W_EXP);
  // Inner Loop (CW) 4 corner arcs
  addArcViaduct(elevatedRoadPolygons, elevatedCenterlines, lanes, ARC_X_E, ARC_Y_N, R_IN, -Math.PI * 0.5, 0, W_EXP);
  addArcViaduct(elevatedRoadPolygons, elevatedCenterlines, lanes, ARC_X_E, ARC_Y_S, R_IN, 0, Math.PI * 0.5, W_EXP);
  addArcViaduct(elevatedRoadPolygons, elevatedCenterlines, lanes, ARC_X_W, ARC_Y_S, R_IN, Math.PI * 0.5, Math.PI, W_EXP);
  addArcViaduct(elevatedRoadPolygons, elevatedCenterlines, lanes, ARC_X_W, ARC_Y_N, R_IN, Math.PI, Math.PI * 1.5, W_EXP);

  // 4 Coordinated Interchanges (20 ramps total)
  const rampDefs = [
    // 1. North Diamond Interchange (V_MID x North Ring)
    { id: 'n-wb-off', fromLevel: 1, toLevel: 0, points: [[574, 150.1], ...sampleCubicBezier([570, 150.1], [544, 150.1], [526, 104], [498, 104], 28), [480, 104]] },
    { id: 'n-wb-on',  fromLevel: 0, toLevel: 1, points: [[480, 104], ...sampleCubicBezier([462, 104], [434, 104], [416, 150.1], [390, 150.1], 28), [386, 150.1]] },
    { id: 'n-eb-off', fromLevel: 1, toLevel: 0, points: [[386, 165.9], ...sampleCubicBezier([390, 165.9], [416, 165.9], [434, 212], [462, 212], 28), [480, 212]] },
    { id: 'n-eb-on',  fromLevel: 0, toLevel: 1, points: [[480, 212], ...sampleCubicBezier([498, 212], [526, 212], [544, 165.9], [570, 165.9], 28), [574, 165.9]] },

    // 2. South Diamond Interchange (V_MID x South Ring)
    { id: 's-wb-off', fromLevel: 1, toLevel: 0, points: [[574, 474.1], ...sampleCubicBezier([570, 474.1], [544, 474.1], [526, 428], [498, 428], 28), [480, 428]] },
    { id: 's-wb-on',  fromLevel: 0, toLevel: 1, points: [[480, 428], ...sampleCubicBezier([462, 428], [434, 428], [416, 474.1], [390, 474.1], 28), [386, 474.1]] },
    { id: 's-eb-off', fromLevel: 1, toLevel: 0, points: [[386, 489.9], ...sampleCubicBezier([390, 489.9], [416, 489.9], [434, 536], [462, 536], 28), [480, 536]] },
    { id: 's-eb-on',  fromLevel: 0, toLevel: 1, points: [[480, 536], ...sampleCubicBezier([498, 536], [526, 536], [544, 489.9], [570, 489.9], 28), [574, 489.9]] },

    // 3. West Diamond Interchange (H_MID x West Ring)
    { id: 'w-sb-off', fromLevel: 1, toLevel: 0, points: [[182.1, 226], ...sampleCubicBezier([182.1, 230], [182.1, 256], [136, 274], [136, 302], 28), [136, 320]] },
    { id: 'w-sb-on',  fromLevel: 0, toLevel: 1, points: [[136, 320], ...sampleCubicBezier([136, 338], [136, 366], [182.1, 384], [182.1, 410], 28), [182.1, 414]] },
    { id: 'w-nb-off', fromLevel: 1, toLevel: 0, points: [[197.9, 414], ...sampleCubicBezier([197.9, 410], [197.9, 384], [244, 366], [244, 338], 28), [244, 320]] },
    { id: 'w-nb-on',  fromLevel: 0, toLevel: 1, points: [[244, 320], ...sampleCubicBezier([244, 302], [244, 274], [197.9, 256], [197.9, 230], 28), [197.9, 226]] },

    // 4. East Full Cloverleaf Interchange (Free-flow, 0 signals — 4 inner 270° loops + 4 outer directional)
    { id: 'e-ne-loop', fromLevel: 1, toLevel: 0, points: sampleArc(797.9, 294.3, 20.0, Math.PI, Math.PI * 2.5, 44) },
    { id: 'e-nw-loop', fromLevel: 0, toLevel: 1, points: sampleArc(742.1, 294.3, 20.0, Math.PI * 0.5, Math.PI * 2.0, 44) },
    { id: 'e-sw-loop', fromLevel: 1, toLevel: 0, points: sampleArc(742.1, 345.7, 20.0, 0, Math.PI * 1.5, 44) },
    { id: 'e-se-loop', fromLevel: 0, toLevel: 1, points: sampleArc(797.9, 345.7, 20.0, -Math.PI * 0.5, Math.PI, 44) },

    {
      id: 'e-ne-outer', fromLevel: 0, toLevel: 1,
      points: [
        [868, 314.3],
        ...sampleCubicBezier([860, 314.3], [842, 314.3], [842, 276], [822, 260], 22),
        ...sampleCubicBezier([822, 260], [802, 244], [777.9, 244], [777.9, 226], 22),
        [777.9, 220],
      ],
    },
    {
      id: 'e-nw-outer', fromLevel: 1, toLevel: 0,
      points: [
        [762.1, 220],
        ...sampleCubicBezier([762.1, 226], [762.1, 244], [738, 244], [718, 260], 22),
        ...sampleCubicBezier([718, 260], [698, 276], [698, 314.3], [680, 314.3], 22),
        [672, 314.3],
      ],
    },
    {
      id: 'e-sw-outer', fromLevel: 0, toLevel: 1,
      points: [
        [672, 325.7],
        ...sampleCubicBezier([680, 325.7], [698, 325.7], [698, 364], [718, 380], 22),
        ...sampleCubicBezier([718, 380], [738, 396], [762.1, 396], [762.1, 414], 22),
        [762.1, 420],
      ],
    },
    {
      id: 'e-se-outer', fromLevel: 1, toLevel: 0,
      points: [
        [777.9, 420],
        ...sampleCubicBezier([777.9, 414], [777.9, 396], [802, 396], [822, 380], 22),
        ...sampleCubicBezier([822, 380], [842, 364], [842, 325.7], [860, 325.7], 22),
        [868, 325.7],
      ],
    },
  ];
  const ramps = rampDefs.map((rd) => buildRampGeometry({ ...rd, width: W_RAMP }));

  // Ground intersection openZones & junctions
  const openZones = [makeCirclePoly(RB_X, RB_Y, RB_OUTER_R + 0.6, 36)];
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
      boxRadius: Math.max(ewW, nsW) * 0.5 + 4.0,
      legs,
    });
  };

  // Top & bottom arterial rows (H_N, H_S)
  for (const hy of [H_N, H_S]) {
    const isTop = hy === H_N;
    addJ(V_W, hy, W_ART, W_ART, 2, 2, ROAD_CLASS.ARTERIAL, ROAD_CLASS.ARTERIAL);
    addJ(LV_W, hy, W_ART, W_LOC, 2, 1, ROAD_CLASS.ARTERIAL, ROAD_CLASS.LOCAL, {
      legs: [
        { dirX: 1, dirY: 0, halfRoad: W_ART * 0.5, lanesPerDir: 2, mouthDist: W_LOC * 0.5 + 1.6, roadClass: ROAD_CLASS.ARTERIAL },
        { dirX: -1, dirY: 0, halfRoad: W_ART * 0.5, lanesPerDir: 2, mouthDist: W_LOC * 0.5 + 1.6, roadClass: ROAD_CLASS.ARTERIAL },
        { dirX: 0, dirY: isTop ? 1 : -1, halfRoad: W_LOC * 0.5, lanesPerDir: 1, mouthDist: W_ART * 0.5 + 1.6, roadClass: ROAD_CLASS.LOCAL },
      ],
    });
    addJ(LV_NW, hy, W_ART, W_LOC, 2, 1, ROAD_CLASS.ARTERIAL, ROAD_CLASS.LOCAL, {
      legs: [
        { dirX: 1, dirY: 0, halfRoad: W_ART * 0.5, lanesPerDir: 2, mouthDist: W_LOC * 0.5 + 1.6, roadClass: ROAD_CLASS.ARTERIAL },
        { dirX: -1, dirY: 0, halfRoad: W_ART * 0.5, lanesPerDir: 2, mouthDist: W_LOC * 0.5 + 1.6, roadClass: ROAD_CLASS.ARTERIAL },
        { dirX: 0, dirY: isTop ? 1 : -1, halfRoad: W_LOC * 0.5, lanesPerDir: 1, mouthDist: W_ART * 0.5 + 1.6, roadClass: ROAD_CLASS.LOCAL },
      ],
    });
    addJ(V_C1, hy, W_ART, W_COL, 2, 1, ROAD_CLASS.ARTERIAL, ROAD_CLASS.COLLECTOR);
    addJ(V_MID, hy, W_ART, W_ART, 2, 2, ROAD_CLASS.ARTERIAL, ROAD_CLASS.ARTERIAL);
    addJ(V_C2, hy, W_ART, W_COL, 2, 1, ROAD_CLASS.ARTERIAL, ROAD_CLASS.COLLECTOR);
    addJ(LV_NE, hy, W_ART, W_LOC, 2, 1, ROAD_CLASS.ARTERIAL, ROAD_CLASS.LOCAL, {
      legs: [
        { dirX: 1, dirY: 0, halfRoad: W_ART * 0.5, lanesPerDir: 2, mouthDist: W_LOC * 0.5 + 1.6, roadClass: ROAD_CLASS.ARTERIAL },
        { dirX: -1, dirY: 0, halfRoad: W_ART * 0.5, lanesPerDir: 2, mouthDist: W_LOC * 0.5 + 1.6, roadClass: ROAD_CLASS.ARTERIAL },
        { dirX: 0, dirY: isTop ? 1 : -1, halfRoad: W_LOC * 0.5, lanesPerDir: 1, mouthDist: W_ART * 0.5 + 1.6, roadClass: ROAD_CLASS.LOCAL },
      ],
    });
    addJ(LV_E, hy, W_ART, W_LOC, 2, 1, ROAD_CLASS.ARTERIAL, ROAD_CLASS.LOCAL, {
      legs: [
        { dirX: 1, dirY: 0, halfRoad: W_ART * 0.5, lanesPerDir: 2, mouthDist: W_LOC * 0.5 + 1.6, roadClass: ROAD_CLASS.ARTERIAL },
        { dirX: -1, dirY: 0, halfRoad: W_ART * 0.5, lanesPerDir: 2, mouthDist: W_LOC * 0.5 + 1.6, roadClass: ROAD_CLASS.ARTERIAL },
        { dirX: 0, dirY: isTop ? 1 : -1, halfRoad: W_LOC * 0.5, lanesPerDir: 1, mouthDist: W_ART * 0.5 + 1.6, roadClass: ROAD_CLASS.LOCAL },
      ],
    });
    addJ(V_E, hy, W_ART, W_ART, 2, 2, ROAD_CLASS.ARTERIAL, ROAD_CLASS.ARTERIAL);
  }

  // Outer collector rows (H_NW_NE, H_SW_SE)
  for (const hy of [H_NW_NE, H_SW_SE]) {
    const fromTop = hy === H_NW_NE;
    const vDir = fromTop ? -1 : 1;
    addJ(V_W, hy, W_COL, W_ART, 1, 2, ROAD_CLASS.COLLECTOR, ROAD_CLASS.ARTERIAL, {
      legs: [
        { dirX: 1, dirY: 0, halfRoad: W_COL * 0.5, lanesPerDir: 1, mouthDist: W_ART * 0.5 + 1.6, roadClass: ROAD_CLASS.COLLECTOR },
        { dirX: 0, dirY: 1, halfRoad: W_ART * 0.5, lanesPerDir: 2, mouthDist: W_COL * 0.5 + 1.6, roadClass: ROAD_CLASS.ARTERIAL },
        { dirX: 0, dirY: -1, halfRoad: W_ART * 0.5, lanesPerDir: 2, mouthDist: W_COL * 0.5 + 1.6, roadClass: ROAD_CLASS.ARTERIAL },
      ],
    });
    for (const lx of [LV_W, LV_NW]) {
      addJ(lx, hy, W_COL, W_LOC, 1, 1, ROAD_CLASS.COLLECTOR, ROAD_CLASS.LOCAL, {
        legs: [
          { dirX: 1, dirY: 0, halfRoad: W_COL * 0.5, lanesPerDir: 1, mouthDist: W_LOC * 0.5 + 1.6, roadClass: ROAD_CLASS.COLLECTOR },
          { dirX: -1, dirY: 0, halfRoad: W_COL * 0.5, lanesPerDir: 1, mouthDist: W_LOC * 0.5 + 1.6, roadClass: ROAD_CLASS.COLLECTOR },
          { dirX: 0, dirY: vDir, halfRoad: W_LOC * 0.5, lanesPerDir: 1, mouthDist: W_COL * 0.5 + 1.6, roadClass: ROAD_CLASS.LOCAL },
        ],
      });
    }
    addJ(V_C1, hy, W_COL, W_COL, 1, 1, ROAD_CLASS.COLLECTOR, ROAD_CLASS.COLLECTOR, {
      legs: [
        { dirX: -1, dirY: 0, halfRoad: W_COL * 0.5, lanesPerDir: 1, mouthDist: W_COL * 0.5 + 1.6, roadClass: ROAD_CLASS.COLLECTOR },
        { dirX: 0, dirY: 1, halfRoad: W_COL * 0.5, lanesPerDir: 1, mouthDist: W_COL * 0.5 + 1.6, roadClass: ROAD_CLASS.COLLECTOR },
        { dirX: 0, dirY: -1, halfRoad: W_COL * 0.5, lanesPerDir: 1, mouthDist: W_COL * 0.5 + 1.6, roadClass: ROAD_CLASS.COLLECTOR },
      ],
    });
    addJ(V_C2, hy, W_COL, W_COL, 1, 1, ROAD_CLASS.COLLECTOR, ROAD_CLASS.COLLECTOR, {
      legs: [
        { dirX: 1, dirY: 0, halfRoad: W_COL * 0.5, lanesPerDir: 1, mouthDist: W_COL * 0.5 + 1.6, roadClass: ROAD_CLASS.COLLECTOR },
        { dirX: 0, dirY: 1, halfRoad: W_COL * 0.5, lanesPerDir: 1, mouthDist: W_COL * 0.5 + 1.6, roadClass: ROAD_CLASS.COLLECTOR },
        { dirX: 0, dirY: -1, halfRoad: W_COL * 0.5, lanesPerDir: 1, mouthDist: W_COL * 0.5 + 1.6, roadClass: ROAD_CLASS.COLLECTOR },
      ],
    });
    for (const lx of [LV_NE, LV_E]) {
      addJ(lx, hy, W_COL, W_LOC, 1, 1, ROAD_CLASS.COLLECTOR, ROAD_CLASS.LOCAL, {
        legs: [
          { dirX: 1, dirY: 0, halfRoad: W_COL * 0.5, lanesPerDir: 1, mouthDist: W_LOC * 0.5 + 1.6, roadClass: ROAD_CLASS.COLLECTOR },
          { dirX: -1, dirY: 0, halfRoad: W_COL * 0.5, lanesPerDir: 1, mouthDist: W_LOC * 0.5 + 1.6, roadClass: ROAD_CLASS.COLLECTOR },
          { dirX: 0, dirY: vDir, halfRoad: W_LOC * 0.5, lanesPerDir: 1, mouthDist: W_COL * 0.5 + 1.6, roadClass: ROAD_CLASS.LOCAL },
        ],
      });
    }
    addJ(V_E, hy, W_COL, W_ART, 1, 2, ROAD_CLASS.COLLECTOR, ROAD_CLASS.ARTERIAL, {
      legs: [
        { dirX: -1, dirY: 0, halfRoad: W_COL * 0.5, lanesPerDir: 1, mouthDist: W_ART * 0.5 + 1.6, roadClass: ROAD_CLASS.COLLECTOR },
        { dirX: 0, dirY: 1, halfRoad: W_ART * 0.5, lanesPerDir: 2, mouthDist: W_COL * 0.5 + 1.6, roadClass: ROAD_CLASS.ARTERIAL },
        { dirX: 0, dirY: -1, halfRoad: W_ART * 0.5, lanesPerDir: 2, mouthDist: W_COL * 0.5 + 1.6, roadClass: ROAD_CLASS.ARTERIAL },
      ],
    });
  }

  // CBD collector rows (H_CBD_N, H_CBD_S)
  for (const hy of [H_CBD_N, H_CBD_S]) {
    const vDir = hy === H_CBD_N ? 1 : -1;
    addJ(V_C1, hy, W_COL, W_COL, 1, 1, ROAD_CLASS.COLLECTOR, ROAD_CLASS.COLLECTOR, {
      legs: [
        { dirX: 1, dirY: 0, halfRoad: W_COL * 0.5, lanesPerDir: 1, mouthDist: W_COL * 0.5 + 1.6, roadClass: ROAD_CLASS.COLLECTOR },
        { dirX: 0, dirY: 1, halfRoad: W_COL * 0.5, lanesPerDir: 1, mouthDist: W_COL * 0.5 + 1.6, roadClass: ROAD_CLASS.COLLECTOR },
        { dirX: 0, dirY: -1, halfRoad: W_COL * 0.5, lanesPerDir: 1, mouthDist: W_COL * 0.5 + 1.6, roadClass: ROAD_CLASS.COLLECTOR },
      ],
    });
    for (const lx of [LV_CBD_W, LV_CBD_E]) {
      addJ(lx, hy, W_COL, W_LOC, 1, 1, ROAD_CLASS.COLLECTOR, ROAD_CLASS.LOCAL, {
        legs: [
          { dirX: 1, dirY: 0, halfRoad: W_COL * 0.5, lanesPerDir: 1, mouthDist: W_LOC * 0.5 + 1.6, roadClass: ROAD_CLASS.COLLECTOR },
          { dirX: -1, dirY: 0, halfRoad: W_COL * 0.5, lanesPerDir: 1, mouthDist: W_LOC * 0.5 + 1.6, roadClass: ROAD_CLASS.COLLECTOR },
          { dirX: 0, dirY: vDir, halfRoad: W_LOC * 0.5, lanesPerDir: 1, mouthDist: W_COL * 0.5 + 1.6, roadClass: ROAD_CLASS.LOCAL },
        ],
      });
    }
    addJ(V_MID, hy, W_COL, W_ART, 1, 2, ROAD_CLASS.COLLECTOR, ROAD_CLASS.ARTERIAL);
    addJ(V_C2, hy, W_COL, W_COL, 1, 1, ROAD_CLASS.COLLECTOR, ROAD_CLASS.COLLECTOR, {
      legs: [
        { dirX: -1, dirY: 0, halfRoad: W_COL * 0.5, lanesPerDir: 1, mouthDist: W_COL * 0.5 + 1.6, roadClass: ROAD_CLASS.COLLECTOR },
        { dirX: 0, dirY: 1, halfRoad: W_COL * 0.5, lanesPerDir: 1, mouthDist: W_COL * 0.5 + 1.6, roadClass: ROAD_CLASS.COLLECTOR },
        { dirX: 0, dirY: -1, halfRoad: W_COL * 0.5, lanesPerDir: 1, mouthDist: W_COL * 0.5 + 1.6, roadClass: ROAD_CLASS.COLLECTOR },
      ],
    });
  }

  // H_MID intersections (V_W, V_C1, LV_CBD_W, LV_CBD_E, V_C2, V_E)
  addJ(V_W, H_MID, W_ART, W_ART, 2, 2, ROAD_CLASS.ARTERIAL, ROAD_CLASS.ARTERIAL);
  addJ(V_C1, H_MID, W_ART, W_COL, 2, 1, ROAD_CLASS.ARTERIAL, ROAD_CLASS.COLLECTOR);
  addJ(LV_CBD_W, H_MID, W_ART, W_LOC, 2, 1, ROAD_CLASS.ARTERIAL, ROAD_CLASS.LOCAL);
  addJ(LV_CBD_E, H_MID, W_ART, W_LOC, 2, 1, ROAD_CLASS.ARTERIAL, ROAD_CLASS.LOCAL);
  addJ(V_C2, H_MID, W_ART, W_COL, 2, 1, ROAD_CLASS.ARTERIAL, ROAD_CLASS.COLLECTOR);
  addJ(V_E, H_MID, W_ART, W_ART, 2, 2, ROAD_CLASS.ARTERIAL, ROAD_CLASS.ARTERIAL);

  // 6 Signalized Diamond Ramp Terminals
  const addNSRampTerm = (cx, cy, offFromEast) => {
    addJ(cx, cy, W_RAMP, W_ART, 1, 2, ROAD_CLASS.RAMP, ROAD_CLASS.ARTERIAL, {
      padX: 5.2,
      padY: 7.4,
      legs: [
        { dirX: 1, dirY: 0, halfRoad: W_RAMP * 0.5, lanesPerDir: 1, mouthDist: W_ART * 0.5 + 1.6, roadClass: ROAD_CLASS.RAMP, isOneWay: true, allowIn: offFromEast, allowOut: !offFromEast },
        { dirX: -1, dirY: 0, halfRoad: W_RAMP * 0.5, lanesPerDir: 1, mouthDist: W_ART * 0.5 + 1.6, roadClass: ROAD_CLASS.RAMP, isOneWay: true, allowIn: !offFromEast, allowOut: offFromEast },
        { dirX: 0, dirY: 1, halfRoad: W_ART * 0.5, lanesPerDir: 2, mouthDist: W_RAMP * 0.5 + 1.6, roadClass: ROAD_CLASS.ARTERIAL },
        { dirX: 0, dirY: -1, halfRoad: W_ART * 0.5, lanesPerDir: 2, mouthDist: W_RAMP * 0.5 + 1.6, roadClass: ROAD_CLASS.ARTERIAL },
      ],
    });
  };
  addNSRampTerm(V_MID, 104, true);
  addNSRampTerm(V_MID, 212, false);
  addNSRampTerm(V_MID, 428, true);
  addNSRampTerm(V_MID, 536, false);

  const addEWRampTerm = (cx, cy, offFromNorth) => {
    addJ(cx, cy, W_ART, W_RAMP, 2, 1, ROAD_CLASS.ARTERIAL, ROAD_CLASS.RAMP, {
      padX: 7.4,
      padY: 5.2,
      legs: [
        { dirX: 1, dirY: 0, halfRoad: W_ART * 0.5, lanesPerDir: 2, mouthDist: W_RAMP * 0.5 + 1.6, roadClass: ROAD_CLASS.ARTERIAL },
        { dirX: -1, dirY: 0, halfRoad: W_ART * 0.5, lanesPerDir: 2, mouthDist: W_RAMP * 0.5 + 1.6, roadClass: ROAD_CLASS.ARTERIAL },
        { dirX: 0, dirY: -1, halfRoad: W_RAMP * 0.5, lanesPerDir: 1, mouthDist: W_ART * 0.5 + 1.6, roadClass: ROAD_CLASS.RAMP, isOneWay: true, allowIn: offFromNorth, allowOut: !offFromNorth },
        { dirX: 0, dirY: 1, halfRoad: W_RAMP * 0.5, lanesPerDir: 1, mouthDist: W_ART * 0.5 + 1.6, roadClass: ROAD_CLASS.RAMP, isOneWay: true, allowIn: !offFromNorth, allowOut: offFromNorth },
      ],
    });
  };
  addEWRampTerm(136, H_MID, true);
  addEWRampTerm(244, H_MID, false);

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

  const bArt = (c) => [c - 10.2, c + 10.2];
  const bCol = (c) => [c - 8.2, c + 8.2];
  const bLoc = (c) => [c - 7.1, c + 7.1];
  const bRamp = (c) => [c - 7.0, c + 7.0];

  trimHorizontal(H_N, 0, W, W_ART, 2, ROAD_CLASS.ARTERIAL, [bArt(V_W), bLoc(LV_W), bLoc(LV_NW), bCol(V_C1), bArt(V_MID), bCol(V_C2), bLoc(LV_NE), bLoc(LV_E), bArt(V_E)]);
  trimHorizontal(H_S, 0, W, W_ART, 2, ROAD_CLASS.ARTERIAL, [bArt(V_W), bLoc(LV_W), bLoc(LV_NW), bCol(V_C1), bArt(V_MID), bCol(V_C2), bLoc(LV_NE), bLoc(LV_E), bArt(V_E)]);
  trimHorizontal(H_MID, 0, W, W_ART, 2, ROAD_CLASS.ARTERIAL, [
    bArt(V_W), bRamp(136), bRamp(244), bCol(V_C1), bLoc(LV_CBD_W),
    [RB_X - RB_OUTER_R - 0.8, RB_X + RB_OUTER_R + 0.8],
    bLoc(LV_CBD_E), bCol(V_C2), bArt(V_E),
  ]);

  trimVertical(V_W, 0, H, W_ART, 2, ROAD_CLASS.ARTERIAL, [bArt(H_N), bCol(H_NW_NE), bArt(H_MID), bCol(H_SW_SE), bArt(H_S)]);
  trimVertical(V_E, 0, H, W_ART, 2, ROAD_CLASS.ARTERIAL, [bArt(H_N), bCol(H_NW_NE), bArt(H_MID), bCol(H_SW_SE), bArt(H_S)]);
  trimVertical(V_MID, 0, H, W_ART, 2, ROAD_CLASS.ARTERIAL, [
    bArt(H_N), bRamp(104), bRamp(212), bCol(H_CBD_N),
    [RB_Y - RB_OUTER_R - 0.8, RB_Y + RB_OUTER_R + 0.8],
    bCol(H_CBD_S), bRamp(428), bRamp(536), bArt(H_S),
  ]);

  trimVertical(V_C1, H_N + 10, H_S - 10, W_COL, 1, ROAD_CLASS.COLLECTOR, [bCol(H_NW_NE), bCol(H_CBD_N), bArt(H_MID), bCol(H_CBD_S), bCol(H_SW_SE)]);
  trimVertical(V_C2, H_N + 10, H_S - 10, W_COL, 1, ROAD_CLASS.COLLECTOR, [bCol(H_NW_NE), bCol(H_CBD_N), bArt(H_MID), bCol(H_CBD_S), bCol(H_SW_SE)]);
  trimHorizontal(H_NW_NE, V_W + 10, V_C1 - 8, W_COL, 1, ROAD_CLASS.COLLECTOR, [bLoc(LV_W), bLoc(LV_NW)]);
  trimHorizontal(H_NW_NE, V_C2 + 8, V_E - 10, W_COL, 1, ROAD_CLASS.COLLECTOR, [bLoc(LV_NE), bLoc(LV_E)]);
  trimHorizontal(H_SW_SE, V_W + 10, V_C1 - 8, W_COL, 1, ROAD_CLASS.COLLECTOR, [bLoc(LV_W), bLoc(LV_NW)]);
  trimHorizontal(H_SW_SE, V_C2 + 8, V_E - 10, W_COL, 1, ROAD_CLASS.COLLECTOR, [bLoc(LV_NE), bLoc(LV_E)]);
  trimHorizontal(H_CBD_N, V_C1 + 8, V_C2 - 8, W_COL, 1, ROAD_CLASS.COLLECTOR, [bLoc(LV_CBD_W), bArt(V_MID), bLoc(LV_CBD_E)]);
  trimHorizontal(H_CBD_S, V_C1 + 8, V_C2 - 8, W_COL, 1, ROAD_CLASS.COLLECTOR, [bLoc(LV_CBD_W), bArt(V_MID), bLoc(LV_CBD_E)]);

  for (const lx of [LV_CBD_W, LV_CBD_E]) {
    trimVertical(lx, H_CBD_N + 8, H_CBD_S - 8, W_LOC, 1, ROAD_CLASS.LOCAL, [bArt(H_MID)]);
  }
  for (const lx of [LV_W, LV_NW, LV_NE, LV_E]) {
    trimVertical(lx, H_N + 10, H_NW_NE - 8, W_LOC, 1, ROAD_CLASS.LOCAL, []);
    trimVertical(lx, H_SW_SE + 8, H_S - 10, W_LOC, 1, ROAD_CLASS.LOCAL, []);
  }

  // Coordinated green-wave traffic lights (18 signals; 0 on L1, 0 on Roundabout, 0 on Cloverleaf, 0 on Local streets!)
  const trafficLights = [
    // Perimeter & CBD Arterial/Collector junctions
    makeSignal(V_W, H_N, W_ART * 0.5, W_ART * 0.5, 2, 2, 0.0, '西北主干'),
    makeSignal(V_C1, H_N, W_ART * 0.5, W_COL * 0.5, 2, 1, 3.0, '北西次干'),
    makeSignal(V_MID, H_N, W_ART * 0.5, W_ART * 0.5, 2, 2, 6.0, '北中主干'),
    makeSignal(V_C2, H_N, W_ART * 0.5, W_COL * 0.5, 2, 1, 9.0, '北东次干'),
    makeSignal(V_E, H_N, W_ART * 0.5, W_ART * 0.5, 2, 2, 12.0, '东北主干'),

    makeSignal(V_W, H_S, W_ART * 0.5, W_ART * 0.5, 2, 2, 4.0, '西南主干'),
    makeSignal(V_C1, H_S, W_ART * 0.5, W_COL * 0.5, 2, 1, 7.0, '南西次干'),
    makeSignal(V_MID, H_S, W_ART * 0.5, W_ART * 0.5, 2, 2, 10.0, '南中主干'),
    makeSignal(V_C2, H_S, W_ART * 0.5, W_COL * 0.5, 2, 1, 13.0, '南东次干'),
    makeSignal(V_E, H_S, W_ART * 0.5, W_ART * 0.5, 2, 2, 2.0, '东南主干'),

    makeSignal(V_W, H_MID, W_ART * 0.5, W_ART * 0.5, 2, 2, 8.0, '西中主干'),
    makeSignal(V_C1, H_MID, W_ART * 0.5, W_COL * 0.5, 2, 1, 1.0, 'CBD西口'),
    makeSignal(V_C2, H_MID, W_ART * 0.5, W_COL * 0.5, 2, 1, 5.0, 'CBD东口'),
    makeSignal(V_E, H_MID, W_ART * 0.5, W_ART * 0.5, 2, 2, 14.0, '东中主干'),

    makeSignal(V_MID, H_CBD_N, W_COL * 0.5, W_ART * 0.5, 1, 2, 11.0, 'CBD北口'),
    makeSignal(V_MID, H_CBD_S, W_COL * 0.5, W_ART * 0.5, 1, 2, 11.0, 'CBD南口'),

    // 6 Diamond Ramp Terminals
    makeSignal(V_MID, 104, W_RAMP * 0.5, W_ART * 0.5, 1, 2, 0.0, '北上匝道', {
      allowEast: false, allowWest: false,
      customApproaches: [{ x: V_MID + W_ART * 0.5 + 3.2, y: 104, nx: -1, ny: 0, halfWidth: W_RAMP * 0.5, axis: 'ew' }],
    }),
    makeSignal(V_MID, 212, W_RAMP * 0.5, W_ART * 0.5, 1, 2, 9.0, '北下匝道', {
      allowEast: false, allowWest: false,
      customApproaches: [{ x: V_MID - W_ART * 0.5 - 3.2, y: 212, nx: 1, ny: 0, halfWidth: W_RAMP * 0.5, axis: 'ew' }],
    }),
    makeSignal(V_MID, 428, W_RAMP * 0.5, W_ART * 0.5, 1, 2, 3.0, '南上匝道', {
      allowEast: false, allowWest: false,
      customApproaches: [{ x: V_MID + W_ART * 0.5 + 3.2, y: 428, nx: -1, ny: 0, halfWidth: W_RAMP * 0.5, axis: 'ew' }],
    }),
    makeSignal(V_MID, 536, W_RAMP * 0.5, W_ART * 0.5, 1, 2, 12.0, '南下匝道', {
      allowEast: false, allowWest: false,
      customApproaches: [{ x: V_MID - W_ART * 0.5 - 3.2, y: 536, nx: 1, ny: 0, halfWidth: W_RAMP * 0.5, axis: 'ew' }],
    }),
    makeSignal(136, H_MID, W_ART * 0.5, W_RAMP * 0.5, 2, 1, 2.0, '西外匝道', {
      allowNorth: false, allowSouth: false,
      customApproaches: [{ x: 136, y: H_MID - W_ART * 0.5 - 3.2, nx: 0, ny: 1, halfWidth: W_RAMP * 0.5, axis: 'ns' }],
    }),
    makeSignal(244, H_MID, W_ART * 0.5, W_RAMP * 0.5, 2, 1, 11.0, '西内匝道', {
      allowNorth: false, allowSouth: false,
      customApproaches: [{ x: 244, y: H_MID + W_ART * 0.5 + 3.2, nx: 0, ny: -1, halfWidth: W_RAMP * 0.5, axis: 'ns' }],
    }),
  ];

  // Bridge piers flanking every ground cross street + clean median piers along viaducts
  const bridgePiers = [];
  for (const [cx, hw] of [[V_C1, W_COL * 0.5], [V_MID, W_ART * 0.5], [V_C2, W_COL * 0.5]]) {
    bridgePiers.push({ x: cx - hw - 4.0, y: 158, r: 1.5 });
    bridgePiers.push({ x: cx + hw + 4.0, y: 158, r: 1.5 });
    bridgePiers.push({ x: cx - hw - 4.0, y: 482, r: 1.5 });
    bridgePiers.push({ x: cx + hw + 4.0, y: 482, r: 1.5 });
  }
  for (const x of [268, 402, 558, 692]) {
    bridgePiers.push({ x, y: 158, r: 1.4 });
    bridgePiers.push({ x, y: 482, r: 1.4 });
  }
  bridgePiers.push({ x: 190, y: H_MID - W_ART * 0.5 - 4.0, r: 1.5 });
  bridgePiers.push({ x: 190, y: H_MID + W_ART * 0.5 + 4.0, r: 1.5 });
  bridgePiers.push({ x: 770, y: H_MID - W_ART * 0.5 - 4.0, r: 1.5 });
  bridgePiers.push({ x: 770, y: H_MID + W_ART * 0.5 + 4.0, r: 1.5 });
  for (const y of [224, 416]) {
    bridgePiers.push({ x: 190, y, r: 1.4 });
    bridgePiers.push({ x: 770, y, r: 1.4 });
  }

  // City blocks / buildings strictly inset >= 4.0m from all roads, sidewalks, ramps & elevated decks
  const buildings = [
    // Outer North band (y: 4..38)
    rectPoly(4, 4, 42, 38),
    rectPoly(70, 4, 312, 38),
    rectPoly(340, 4, 464, 38),
    rectPoly(496, 4, 620, 38),
    rectPoly(648, 4, 888, 38),
    rectPoly(918, 4, 956, 38),
    // Outer South band (y: 602..636)
    rectPoly(4, 602, 42, 636),
    rectPoly(70, 602, 312, 636),
    rectPoly(340, 602, 464, 636),
    rectPoly(496, 602, 620, 636),
    rectPoly(648, 602, 888, 636),
    rectPoly(918, 602, 956, 636),
    // Outer West & East edge blocks
    rectPoly(4, 66, 42, 306),
    rectPoly(4, 334, 42, 574),
    rectPoly(918, 66, 956, 306),
    rectPoly(918, 334, 956, 574),
    // NW/NE neighborhood blocks (between H_N=52 & H_NW_NE=112)
    rectPoly(70, 66, 108, 100),
    rectPoly(128, 66, 258, 100),
    rectPoly(278, 66, 314, 100),
    rectPoly(646, 66, 682, 100),
    rectPoly(702, 66, 832, 100),
    rectPoly(852, 66, 888, 100),
    // SW/SE neighborhood blocks (between H_SW_SE=528 & H_S=588)
    rectPoly(70, 540, 108, 574),
    rectPoly(128, 540, 258, 574),
    rectPoly(278, 540, 314, 574),
    rectPoly(646, 540, 682, 574),
    rectPoly(702, 540, 832, 574),
    rectPoly(852, 540, 888, 574),
    // North & South middle blocks cleanly outside V_MID diamond ramp envelopes
    rectPoly(340, 66, 404, 102),
    rectPoly(556, 66, 620, 102),
    rectPoly(340, 538, 404, 574),
    rectPoly(556, 538, 620, 574),
    // CBD interior quadrant buildings (clear of Central Roundabout & CBD collectors/locals)
    rectPoly(340, 276, 392, 306),
    rectPoly(340, 334, 392, 364),
    rectPoly(414, 276, 464, 294),
    rectPoly(496, 276, 546, 294),
    rectPoly(414, 346, 464, 364),
    rectPoly(496, 346, 546, 364),
    rectPoly(568, 276, 620, 306),
    rectPoly(568, 334, 620, 364),
    // Inner buffer blocks between ring expressway and CBD collectors
    rectPoly(340, 184, 412, 252),
    rectPoly(548, 184, 620, 252),
    rectPoly(340, 388, 412, 456),
    rectPoly(548, 388, 620, 456),
    // Outer ring buffer parks/blocks (west of West Ring & east of East Ring, clear of ramps)
    rectPoly(70, 126, 152, 232),
    rectPoly(70, 408, 152, 514),
    rectPoly(808, 126, 888, 212),
    rectPoly(808, 428, 888, 514),
  ];

  const pedMap = buildMetropolisPedestrianMap(
    {
      W, H, W_ART, W_COL, W_LOC,
      H_N, H_NW_NE, H_CBD_N, H_MID, H_CBD_S, H_SW_SE, H_S,
      V_W, LV_W, LV_NW, V_C1, LV_CBD_W, V_MID, LV_CBD_E, V_C2, LV_NE, LV_E, V_E,
    },
    trafficLights,
    junctions
  );

  // 24 Perimeter arterial entry portals (both inner & outer lanes across all 6 arterials)
  const entryPortals = [];
  for (const [label, y] of [['北', H_N], ['中', H_MID], ['南', H_S]]) {
    entryPortals.push({ label: `${label}西入(外)`, x: 18, y: y + 5.7, theta: 0, level: 0 });
    entryPortals.push({ label: `${label}西入(内)`, x: 18, y: y + 1.9, theta: 0, level: 0 });
    entryPortals.push({ label: `${label}东入(外)`, x: W - 18, y: y - 5.7, theta: Math.PI, level: 0 });
    entryPortals.push({ label: `${label}东入(内)`, x: W - 18, y: y - 1.9, theta: Math.PI, level: 0 });
  }
  for (const [label, x] of [['西', V_W], ['中', V_MID], ['东', V_E]]) {
    entryPortals.push({ label: `${label}北入(外)`, x: x - 5.7, y: 18, theta: Math.PI * 0.5, level: 0 });
    entryPortals.push({ label: `${label}北入(内)`, x: x - 1.9, y: 18, theta: Math.PI * 0.5, level: 0 });
    entryPortals.push({ label: `${label}南入(外)`, x: x + 5.7, y: H - 18, theta: -Math.PI * 0.5, level: 0 });
    entryPortals.push({ label: `${label}南入(内)`, x: x + 1.9, y: H - 18, theta: -Math.PI * 0.5, level: 0 });
  }

  // 16 Exit portals: 12 perimeter arterial exits + 4 L1 Elevated Ring continueLoop checkpoints
  const exitPortals = [
    // Perimeter arterials (despawn cleanly on exit)
    { label: '北东出', x: W - 16, y: H_N + 3.8, theta: 0, level: 0 },
    { label: '北西出', x: 16, y: H_N - 3.8, theta: Math.PI, level: 0 },
    { label: '中东出', x: W - 16, y: H_MID + 3.8, theta: 0, level: 0 },
    { label: '中西出', x: 16, y: H_MID - 3.8, theta: Math.PI, level: 0 },
    { label: '南东出', x: W - 16, y: H_S + 3.8, theta: 0, level: 0 },
    { label: '南西出', x: 16, y: H_S - 3.8, theta: Math.PI, level: 0 },
    { label: '西南出', x: V_W - 3.8, y: H - 16, theta: Math.PI * 0.5, level: 0 },
    { label: '西北出', x: V_W + 3.8, y: 16, theta: -Math.PI * 0.5, level: 0 },
    { label: '中南出', x: V_MID - 3.8, y: H - 16, theta: Math.PI * 0.5, level: 0 },
    { label: '中北出', x: V_MID + 3.8, y: 16, theta: -Math.PI * 0.5, level: 0 },
    { label: '东南出', x: V_E - 3.8, y: H - 16, theta: Math.PI * 0.5, level: 0 },
    { label: '东北出', x: V_E + 3.8, y: 16, theta: -Math.PI * 0.5, level: 0 },
    // 4 L1 Ring expressway transit checkpoints (continueLoop: keep circulating smoothly!)
    { label: '北环高架东', x: 590, y: IN_N_Y + 1.9, theta: 0, level: 1, continueLoop: true },
    { label: '南环高架西', x: 370, y: IN_S_Y - 1.9, theta: Math.PI, level: 1, continueLoop: true },
    { label: '西环高架南', x: OUT_W_X - 1.9, y: 428, theta: Math.PI * 0.5, level: 1, continueLoop: true },
    { label: '东环高架北', x: OUT_E_X + 1.9, y: 214, theta: -Math.PI * 0.5, level: 1, continueLoop: true },
  ];

  // Rich initial interior spawns across all 5 tiers (L1 Ring CW/CCW + L0 Arterials + Collectors + Locals)
  const interiorSpawns = [
    // L1 Ring — North Outer WB & Inner EB
    ...([260, 340, 420, 520, 620, 700].map((x, i) => ({ label: `L1N_WB_${i}`, x, y: OUT_N_Y - (i % 2 === 0 ? 1.9 : -1.9), theta: Math.PI, level: 1 }))),
    ...([260, 340, 420, 520, 620, 700].map((x, i) => ({ label: `L1N_EB_${i}`, x, y: IN_N_Y + (i % 2 === 0 ? 1.9 : -1.9), theta: 0, level: 1 }))),
    // L1 Ring — South Outer EB & Inner WB
    ...([260, 340, 420, 520, 620, 700].map((x, i) => ({ label: `L1S_EB_${i}`, x, y: OUT_S_Y + (i % 2 === 0 ? 1.9 : -1.9), theta: 0, level: 1 }))),
    ...([260, 340, 420, 520, 620, 700].map((x, i) => ({ label: `L1S_WB_${i}`, x, y: IN_S_Y - (i % 2 === 0 ? 1.9 : -1.9), theta: Math.PI, level: 1 }))),
    // L1 Ring — West Outer SB & Inner NB
    ...([220, 290, 350, 420].map((y, i) => ({ label: `L1W_SB_${i}`, x: OUT_W_X - (i % 2 === 0 ? 1.9 : -1.9), y, theta: Math.PI * 0.5, level: 1 }))),
    ...([220, 290, 350, 420].map((y, i) => ({ label: `L1W_NB_${i}`, x: IN_W_X + (i % 2 === 0 ? 1.9 : -1.9), y, theta: -Math.PI * 0.5, level: 1 }))),
    // L1 Ring — East Outer NB & Inner SB
    ...([216, 424].map((y, i) => ({ label: `L1E_NB_${i}`, x: OUT_E_X + 1.9, y, theta: -Math.PI * 0.5, level: 1 }))),
    ...([216, 424].map((y, i) => ({ label: `L1E_SB_${i}`, x: IN_E_X - 1.9, y, theta: Math.PI * 0.5, level: 1 }))),
    // L0 Perimeter Arterials (H_N, H_S)
    ...([180, 390, 570, 780].map((x, i) => ({ label: `HN_EB_${i}`, x, y: H_N + 5.7, theta: 0, level: 0 }))),
    ...([200, 410, 590, 760].map((x, i) => ({ label: `HN_WB_${i}`, x, y: H_N - 5.7, theta: Math.PI, level: 0 }))),
    ...([180, 390, 570, 780].map((x, i) => ({ label: `HS_EB_${i}`, x, y: H_S + 5.7, theta: 0, level: 0 }))),
    ...([200, 410, 590, 760].map((x, i) => ({ label: `HS_WB_${i}`, x, y: H_S - 5.7, theta: Math.PI, level: 0 }))),
    // L0 Perimeter Vertical Arterials (V_W, V_E)
    ...([170, 250, 390, 470].map((y, i) => ({ label: `VW_SB_${i}`, x: V_W - 5.7, y, theta: Math.PI * 0.5, level: 0 }))),
    ...([190, 270, 410, 490].map((y, i) => ({ label: `VW_NB_${i}`, x: V_W + 5.7, y, theta: -Math.PI * 0.5, level: 0 }))),
    ...([170, 250, 390, 470].map((y, i) => ({ label: `VE_SB_${i}`, x: V_E - 5.7, y, theta: Math.PI * 0.5, level: 0 }))),
    ...([190, 270, 410, 490].map((y, i) => ({ label: `VE_NB_${i}`, x: V_E + 5.7, y, theta: -Math.PI * 0.5, level: 0 }))),
    // L0 Central Cross Arterials (H_MID, V_MID)
    { label: 'HM_W1', x: 96, y: H_MID + 5.7, theta: 0, level: 0 },
    { label: 'HM_W2', x: 286, y: H_MID + 1.9, theta: 0, level: 0 },
    { label: 'HM_E1', x: 660, y: H_MID - 5.7, theta: Math.PI, level: 0 },
    { label: 'HM_E2', x: 874, y: H_MID - 1.9, theta: Math.PI, level: 0 },
    { label: 'HM_CW', x: 364, y: H_MID + 5.7, theta: 0, level: 0 },
    { label: 'HM_CE', x: 596, y: H_MID - 5.7, theta: Math.PI, level: 0 },
    { label: 'VM_N1', x: V_MID - 5.7, y: 78, theta: Math.PI * 0.5, level: 0 },
    { label: 'VM_N2', x: V_MID + 5.7, y: 238, theta: -Math.PI * 0.5, level: 0 },
    { label: 'VM_S1', x: V_MID - 5.7, y: 400, theta: Math.PI * 0.5, level: 0 },
    { label: 'VM_S2', x: V_MID + 5.7, y: 562, theta: -Math.PI * 0.5, level: 0 },
    // L0 Collectors (V_C1, V_C2, H_NW/NE/SW/SE, H_CBD_N/S)
    ...([160, 220, 420, 480].map((y, i) => ({ label: `VC1_S_${i}`, x: V_C1 - 2.85, y, theta: Math.PI * 0.5, level: 0 }))),
    ...([160, 220, 420, 480].map((y, i) => ({ label: `VC1_N_${i}`, x: V_C1 + 2.85, y, theta: -Math.PI * 0.5, level: 0 }))),
    ...([160, 220, 420, 480].map((y, i) => ({ label: `VC2_S_${i}`, x: V_C2 - 2.85, y, theta: Math.PI * 0.5, level: 0 }))),
    ...([160, 220, 420, 480].map((y, i) => ({ label: `VC2_N_${i}`, x: V_C2 + 2.85, y, theta: -Math.PI * 0.5, level: 0 }))),
    { label: 'HNW_E', x: 194, y: H_NW_NE + 2.85, theta: 0, level: 0 },
    { label: 'HNE_W', x: 766, y: H_NW_NE - 2.85, theta: Math.PI, level: 0 },
    { label: 'HSW_E', x: 194, y: H_SW_SE + 2.85, theta: 0, level: 0 },
    { label: 'HSE_W', x: 766, y: H_SW_SE - 2.85, theta: Math.PI, level: 0 },
    { label: 'HCBDN_E', x: 442, y: H_CBD_N + 2.85, theta: 0, level: 0 },
    { label: 'HCBDS_W', x: 518, y: H_CBD_S - 2.85, theta: Math.PI, level: 0 },
    // L0 Local streets
    { label: 'LOC_CBDW_N', x: LV_CBD_W + 2.3, y: 292, theta: -Math.PI * 0.5, level: 0 },
    { label: 'LOC_CBDE_S', x: LV_CBD_E - 2.3, y: 348, theta: Math.PI * 0.5, level: 0 },
    { label: 'LOC_WN', x: LV_W - 2.3, y: 82, theta: Math.PI * 0.5, level: 0 },
    { label: 'LOC_EN', x: LV_E + 2.3, y: 82, theta: -Math.PI * 0.5, level: 0 },
    { label: 'LOC_WS', x: LV_W + 2.3, y: 558, theta: -Math.PI * 0.5, level: 0 },
    { label: 'LOC_ES', x: LV_E - 2.3, y: 558, theta: Math.PI * 0.5, level: 0 },
  ];

  // Interior Ego autoRotateGoal checkpoints (4 L1 ring sides + CBD + 4 quadrants)
  const exitPoints = [
    { label: '东环高架北', x: OUT_E_X + 1.9, y: 214, theta: -Math.PI * 0.5, level: 1 },
    { label: '北环高架西', x: 420, y: OUT_N_Y - 1.9, theta: Math.PI, level: 1 },
    { label: '西环高架南', x: OUT_W_X - 1.9, y: 380, theta: Math.PI * 0.5, level: 1 },
    { label: '南环高架东', x: 540, y: OUT_S_Y + 1.9, theta: 0, level: 1 },
    { label: '北环高架东', x: 590, y: IN_N_Y + 1.9, theta: 0, level: 1 },
    { label: '南环高架西', x: 370, y: IN_S_Y - 1.9, theta: Math.PI, level: 1 },
    { label: 'CBD西大道', x: 364, y: H_MID + 5.7, theta: 0, level: 0 },
    { label: 'CBD东大道', x: 596, y: H_MID - 5.7, theta: Math.PI, level: 0 },
    { label: '北外主干', x: 580, y: H_N + 5.7, theta: 0, level: 0 },
    { label: '南外主干', x: 380, y: H_S - 5.7, theta: Math.PI, level: 0 },
    { label: '西外主干', x: V_W - 5.7, y: 240, theta: Math.PI * 0.5, level: 0 },
    { label: '东外主干', x: V_E + 5.7, y: 400, theta: -Math.PI * 0.5, level: 0 },
  ];

  // Ego starts northbound on V_MID approaching South Diamond → climbs L1 Ring → SE curve → East Ring NB!
  const egoStart = { x: V_MID + 5.7, y: 560, theta: -Math.PI * 0.5, level: 0 };
  const goal = { x: OUT_E_X + 1.9, y: 214, radius: 6.5, level: 1 };

  return {
    id: 'metropolis_ring',
    name: '环城立体都会 (960×640m)',
    shortName: '环城都会',
    description: '960×640m 真实尺度体系化立体城市：闭合双幅高架内环快速路 (L1 零红灯高速) + 3 座菱形立交 + 1 座东四叶草全互通立交 + 中心 CBD 环岛 + 5 级道路网络与循环出入口。',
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
