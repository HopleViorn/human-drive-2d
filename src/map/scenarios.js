import { rectanglePolygon } from '../core/math.js';
import { buildGridPedestrianMap, buildUrbanGridPedestrianMap } from './pedestrianMap.js';
import { buildHierarchicalCityScenario, buildCloverleafScenario } from './overpassBuilder.js';
import { buildMetropolisRingScenario } from './metropolisBuilder.js';

export const WORLD_WIDTH = 120;
export const WORLD_HEIGHT = 80;
export const CELL_SIZE = 1.0;

function makeBranch(cx, cy, angleDeg, innerDist, outerDist, width, isDividerSolid = false) {
  const rad = (angleDeg * Math.PI) / 180;
  const dx = Math.cos(rad);
  const dy = Math.sin(rad);
  const rx = -dy;
  const ry = dx;
  const hw = width * 0.5;

  const x1 = cx + dx * innerDist;
  const y1 = cy + dy * innerDist;
  const x2 = cx + dx * outerDist;
  const y2 = cy + dy * outerDist;

  const polygon = [
    [x1 + rx * hw, y1 + ry * hw],
    [x2 + rx * hw, y2 + ry * hw],
    [x2 - rx * hw, y2 - ry * hw],
    [x1 - rx * hw, y1 - ry * hw],
  ];

  const pt = (d, lat = 0) => ({
    x: cx + dx * d + rx * lat,
    y: cy + dy * d + ry * lat,
  });

  const laneOff = width * 0.25;
  return {
    angleDeg,
    rad,
    dx,
    dy,
    rx,
    ry,
    width,
    hw,
    innerDist,
    outerDist,
    polygon,
    lane: {
      x1,
      y1,
      x2,
      y2,
      width,
      dirX: dx,
      dirY: dy,
      isTwoWay: true,
      isDividerSolid,
    },
    inboundSpawn: (d = outerDist - 8) => ({
      ...pt(d, -laneOff),
      theta: Math.atan2(-dy, -dx),
    }),
    outboundGoal: (d = outerDist - 9) => ({
      ...pt(d, laneOff),
      theta: rad,
    }),
    pt,
  };
}

function makeSegmentRoad(x1, y1, x2, y2, width) {
  const dx = x2 - x1;
  const dy = y2 - y1;
  const len = Math.hypot(dx, dy) || 1;
  const ux = dx / len;
  const uy = dy / len;
  const rx = -uy;
  const ry = ux;
  const hw = width * 0.5;
  return {
    polygon: [
      [x1 + rx * hw, y1 + ry * hw],
      [x2 + rx * hw, y2 + ry * hw],
      [x2 - rx * hw, y2 - ry * hw],
      [x1 - rx * hw, y1 - ry * hw],
    ],
    ux,
    uy,
    rx,
    ry,
    len,
  };
}

function makeLaneSeg(x1, y1, x2, y2, width, isDividerSolid = false, lanesPerDir = 1) {
  const dx = x2 - x1;
  const dy = y2 - y1;
  const len = Math.hypot(dx, dy) || 1;
  return {
    x1,
    y1,
    x2,
    y2,
    width,
    dirX: dx / len,
    dirY: dy / len,
    isTwoWay: true,
    isDividerSolid,
    lanesPerDir,
  };
}

function make4Legs(ewHalf, nsHalf, ewLpd, nsLpd, vDx = 0, vDy = 1) {
  return [
    { dirX: 1, dirY: 0, halfRoad: ewHalf, lanesPerDir: ewLpd, mouthDist: nsHalf + 1.6 },
    { dirX: -1, dirY: 0, halfRoad: ewHalf, lanesPerDir: ewLpd, mouthDist: nsHalf + 1.6 },
    { dirX: vDx, dirY: vDy, halfRoad: nsHalf, lanesPerDir: nsLpd, mouthDist: ewHalf + 1.6 },
    { dirX: -vDx, dirY: -vDy, halfRoad: nsHalf, lanesPerDir: nsLpd, mouthDist: ewHalf + 1.6 },
  ];
}

function generateLaneSpawns(lanes, stalledCars = [], egoStart = null, spacing = 14.0, endMargin = 8.0) {
  const spawns = [];
  for (let i = 0; i < lanes.length; i++) {
    const lane = lanes[i];
    const dx = lane.x2 - lane.x1;
    const dy = lane.y2 - lane.y1;
    const len = Math.hypot(dx, dy);
    if (len < 12.0) continue;

    const ux = dx / len;
    const uy = dy / len;
    const rx = -lane.dirY;
    const ry = lane.dirX;
    const hw = lane.width * 0.5;
    const lpd = lane.lanesPerDir || 1;
    const offs = lpd >= 2 ? [hw * 0.25, hw * 0.75] : [hw * 0.5];
    const fwdTheta = Math.atan2(lane.dirY, lane.dirX);
    const revTheta = Math.atan2(-lane.dirY, -lane.dirX);

    const sPositions = [];
    if (len < endMargin * 2) {
      sPositions.push(len * 0.5);
    } else {
      for (let s = endMargin; s <= len - endMargin + 1e-3; s += spacing) {
        sPositions.push(s);
      }
    }

    for (let si = 0; si < sPositions.length; si++) {
      const s = sPositions[si];
      const cx = lane.x1 + ux * s;
      const cy = lane.y1 + uy * s;
      for (let oi = 0; oi < offs.length; oi++) {
        const off = offs[oi];
        const fx = cx + rx * off;
        const fy = cy + ry * off;
        const bx = cx - rx * off;
        const by = cy - ry * off;

        let okF = !egoStart || (fx - egoStart.x) ** 2 + (fy - egoStart.y) ** 2 >= 81.0;
        let okB = !egoStart || (bx - egoStart.x) ** 2 + (by - egoStart.y) ** 2 >= 81.0;
        for (let k = 0; k < stalledCars.length && (okF || okB); k++) {
          const sc = stalledCars[k];
          if (okF && (fx - sc.x) ** 2 + (fy - sc.y) ** 2 < 81.0) okF = false;
          if (okB && (bx - sc.x) ** 2 + (by - sc.y) ** 2 < 81.0) okB = false;
        }
        if (okF) spawns.push({ label: `L${i}F${si}_${oi}`, x: fx, y: fy, theta: fwdTheta });
        if (okB) spawns.push({ label: `L${i}B${si}_${oi}`, x: bx, y: by, theta: revTheta });
      }
    }
  }
  return spawns;
}

function makeSignal(cx, cy, ewHalfRoad, nsHalfRoad, ewLanesPerDir, nsLanesPerDir, phaseOffset = 0, label = '') {
  const stopBack = 3.2;
  return {
    x: cx,
    y: cy,
    ewHalfRoad,
    nsHalfRoad,
    ewLanesPerDir,
    nsLanesPerDir,
    phaseOffset,
    label,
    approaches: [
      // Eastbound (from West, right-hand = South +y)
      { x: cx - nsHalfRoad - stopBack, y: cy + ewHalfRoad * 0.5, nx: 1, ny: 0, halfWidth: ewHalfRoad * 0.5, axis: 'ew' },
      // Westbound (from East, right-hand = North -y)
      { x: cx + nsHalfRoad + stopBack, y: cy - ewHalfRoad * 0.5, nx: -1, ny: 0, halfWidth: ewHalfRoad * 0.5, axis: 'ew' },
      // Southbound (from North, right-hand = West -x)
      { x: cx - nsHalfRoad * 0.5, y: cy - ewHalfRoad - stopBack, nx: 0, ny: 1, halfWidth: nsHalfRoad * 0.5, axis: 'ns' },
      // Northbound (from South, right-hand = East +x)
      { x: cx + nsHalfRoad * 0.5, y: cy + ewHalfRoad + stopBack, nx: 0, ny: -1, halfWidth: nsHalfRoad * 0.5, axis: 'ns' },
    ],
  };
}

function makeRegularPolygon(cx, cy, radii, startAnglesDeg) {
  const pts = [];
  for (let i = 0; i < startAnglesDeg.length; i++) {
    const a = (startAnglesDeg[i] * Math.PI) / 180;
    const r = Array.isArray(radii) ? radii[i] : radii;
    pts.push([cx + Math.cos(a) * r, cy + Math.sin(a) * r]);
  }
  return pts;
}

function makeWedgeBuilding(cx, cy, degA, degB, innerR, outerR, padDeg = 9) {
  const a1 = ((degA + padDeg) * Math.PI) / 180;
  let bDeg = degB;
  if (bDeg <= degA) bDeg += 360;
  const a2 = ((bDeg - padDeg) * Math.PI) / 180;
  const mid = (a1 + a2) * 0.5;
  return [
    [cx + Math.cos(a1) * innerR, cy + Math.sin(a1) * innerR],
    [cx + Math.cos(mid) * (innerR - 1.0), cy + Math.sin(mid) * (innerR - 1.0)],
    [cx + Math.cos(a2) * innerR, cy + Math.sin(a2) * innerR],
    [cx + Math.cos(a2) * outerR, cy + Math.sin(a2) * outerR],
    [cx + Math.cos(a1) * outerR, cy + Math.sin(a1) * outerR],
  ];
}

function makeCurvedRoad(samples, width, isDividerSolid = false) {
  const hw = width * 0.5;
  const left = [];
  const right = [];
  const lanes = [];

  for (let i = 0; i < samples.length; i++) {
    const p = samples[i];
    const pPrev = samples[Math.max(0, i - 1)];
    const pNext = samples[Math.min(samples.length - 1, i + 1)];
    const tx = pNext[0] - pPrev[0];
    const ty = pNext[1] - pPrev[1];
    const len = Math.hypot(tx, ty) || 1;
    const dx = tx / len;
    const dy = ty / len;
    const rx = -dy;
    const ry = dx;
    right.push([p[0] + rx * hw, p[1] + ry * hw]);
    left.push([p[0] - rx * hw, p[1] - ry * hw]);
    if (i < samples.length - 1) {
      const n = samples[i + 1];
      const sdx = n[0] - p[0];
      const sdy = n[1] - p[1];
      const slen = Math.hypot(sdx, sdy) || 1;
      lanes.push({
        x1: p[0],
        y1: p[1],
        x2: n[0],
        y2: n[1],
        width,
        dirX: sdx / slen,
        dirY: sdy / slen,
        isTwoWay: true,
        isDividerSolid: typeof isDividerSolid === 'function' ? isDividerSolid(i, p[0]) : isDividerSolid,
      });
    }
  }
  const polygon = [...right, ...left.reverse()];
  return { polygon, lanes };
}

function rectPolyFromBounds(x1, y1, x2, y2) {
  return [
    [x1, y1],
    [x2, y1],
    [x2, y2],
    [x1, y2],
  ];
}

function buildUrbanGridScenario() {
  const W = 360;
  const H = 240;
  const H_SIDE_W = 11.4; // 2-lane side horizontal avenues (H0, H2)
  const H_MAIN_W = 15.2; // 4-lane Central Blvd (H1)
  const V_SIDE_W = 11.4; // 2-lane vertical streets (V0, V1, V3)
  const V_MAIN_W = 15.2; // 4-lane Mid-East Ave (V2)
  const DW = 11.4;       // 2-lane diagonal bypass

  // Skewed V1 helper: connects (140, -6) to (156, 246); passes through (148, 120)
  const v1X = (y) => 140 + (16 * (y + 6)) / 252;
  const v1Len = Math.hypot(16, 252);
  const v1Dx = 16 / v1Len;
  const v1Dy = 252 / v1Len;
  const diagLen = Math.hypot(72, -84);
  const diagDx = 72 / diagLen;
  const diagDy = -84 / diagLen;

  // Road corridor polygons (real-scale ~60-85m clear blocks between intersections)
  const roadPolygons = [
    // 3 horizontal avenues (H1 is 4-lane arterial)
    makeSegmentRoad(-6, 36, W + 6, 36, H_SIDE_W).polygon,
    makeSegmentRoad(-6, 120, W + 6, 120, H_MAIN_W).polygon,
    makeSegmentRoad(-6, 204, W + 6, 204, H_SIDE_W).polygon,
    // 4 vertical / skewed cross streets (V2 is 4-lane arterial)
    makeSegmentRoad(46, -6, 46, H + 6, V_SIDE_W).polygon,
    makeSegmentRoad(v1X(-6), -6, v1X(H + 6), H + 6, V_SIDE_W).polygon,
    makeSegmentRoad(246, -6, 246, H + 6, V_MAIN_W).polygon,
    makeSegmentRoad(318, -6, 318, H + 6, V_SIDE_W).polygon,
    // Diagonal bypass (246,120) -> (318,36)
    makeSegmentRoad(246, 120, 318, 36, DW).polygon,
  ];

  // Central circular roundabout centered at (148, 120) with physical curbed central island
  const rbX = 148;
  const rbY = 120;
  const rbOuterR = 21.5;
  const rbIslandR = 9.5;
  const rbOuterAngles = [];
  for (let i = 0; i < 32; i++) rbOuterAngles.push((i * 360) / 32);
  const roundaboutOuterPoly = makeRegularPolygon(rbX, rbY, rbOuterR, rbOuterAngles);
  roadPolygons.push(roundaboutOuterPoly);

  const rbIslandAngles = [];
  for (let i = 0; i < 24; i++) rbIslandAngles.push((i * 360) / 24);
  const roundaboutIslandPoly = makeRegularPolygon(rbX, rbY, rbIslandR, rbIslandAngles);

  const islands = [{ x: rbX, y: rbY, radius: rbIslandR, polygon: roundaboutIslandPoly }];
  const roundabouts = [{ x: rbX, y: rbY, islandRadius: rbIslandR, outerRadius: rbOuterR, lanes: 2 }];

  // ALL intersections + roundabout roadway are rail-free openZones (zero conflicting lane bias)
  const openZones = [roundaboutOuterPoly];
  const intersections = [
    { x: 46, y: 36, w: 16.4, h: 16.4 },
    { x: v1X(36), y: 36, w: 16.4, h: 16.4 },
    { x: 246, y: 36, w: 19.6, h: 16.4 },
    { x: 318, y: 36, w: 16.4, h: 16.4 },
    { x: 46, y: 120, w: 16.4, h: 19.6 },
    { x: 246, y: 120, w: 20.0, h: 20.0 },
    { x: 318, y: 120, w: 16.4, h: 19.6 },
    { x: 46, y: 204, w: 16.4, h: 16.4 },
    { x: v1X(204), y: 204, w: 16.4, h: 16.4 },
    { x: 246, y: 204, w: 19.6, h: 16.4 },
    { x: 318, y: 204, w: 16.4, h: 16.4 },
  ];
  for (const it of intersections) {
    openZones.push(rectanglePolygon(it.x, it.y, it.w, it.h, 0));
  }

  // Gentle keep-right mounds + counterclockwise keep-right bias at ALL 11 intersections (roundabout handled via roundabouts[])
  const junctionCenters = [
    { x: 46, y: 36, radius: 2.8, cost: 9.5, flowMul: 1.8, ccwRadius: 7.5, ccwGain: 3.0 },
    { x: v1X(36), y: 36, radius: 2.8, cost: 9.5, flowMul: 1.8, ccwRadius: 7.5, ccwGain: 3.0 },
    { x: 246, y: 36, radius: 2.8, cost: 9.5, flowMul: 1.8, ccwRadius: 8.0, ccwGain: 3.0 },
    { x: 318, y: 36, radius: 2.8, cost: 9.5, flowMul: 1.8, ccwRadius: 7.5, ccwGain: 3.0 },
    { x: 46, y: 120, radius: 2.8, cost: 9.5, flowMul: 1.8, ccwRadius: 8.0, ccwGain: 3.0 },
    { x: 246, y: 120, radius: 2.8, cost: 9.5, flowMul: 1.8, ccwRadius: 8.8, ccwGain: 3.0 },
    { x: 318, y: 120, radius: 2.8, cost: 9.5, flowMul: 1.8, ccwRadius: 8.0, ccwGain: 3.0 },
    { x: 46, y: 204, radius: 2.8, cost: 9.5, flowMul: 1.8, ccwRadius: 7.5, ccwGain: 3.0 },
    { x: v1X(204), y: 204, radius: 2.8, cost: 9.5, flowMul: 1.8, ccwRadius: 7.5, ccwGain: 3.0 },
    { x: 246, y: 204, radius: 2.8, cost: 9.5, flowMul: 1.8, ccwRadius: 8.0, ccwGain: 3.0 },
    { x: 318, y: 204, radius: 2.8, cost: 9.5, flowMul: 1.8, ccwRadius: 7.5, ccwGain: 3.0 },
  ];

  // Soft turning-path guide metadata for ALL 11 urban intersections (zero rails — soft reward only!)
  const j3Legs = make4Legs(H_SIDE_W * 0.5, V_SIDE_W * 0.5, 1, 1);
  j3Legs[1].stopExtraBack = 2.8;

  const junctions = [
    { x: 46, y: 36, boxRadius: 8.8, legs: make4Legs(H_SIDE_W * 0.5, V_SIDE_W * 0.5, 1, 1) },
    { x: v1X(36), y: 36, boxRadius: 8.8, legs: make4Legs(H_SIDE_W * 0.5, V_SIDE_W * 0.5, 1, 1, v1Dx, v1Dy) },
    { x: 246, y: 36, boxRadius: 10.6, legs: make4Legs(H_SIDE_W * 0.5, V_MAIN_W * 0.5, 1, 2) },
    {
      x: 318, y: 36, boxRadius: 9.2,
      legs: [
        ...j3Legs,
        { dirX: -diagDx, dirY: -diagDy, halfRoad: DW * 0.5, lanesPerDir: 1, mouthDist: 9.5 },
      ],
    },
    { x: 46, y: 120, boxRadius: 10.6, legs: make4Legs(H_MAIN_W * 0.5, V_SIDE_W * 0.5, 2, 1) },
    {
      x: 246, y: 120, boxRadius: 11.4,
      legs: [
        ...make4Legs(H_MAIN_W * 0.5, V_MAIN_W * 0.5, 2, 2),
        { dirX: diagDx, dirY: diagDy, halfRoad: DW * 0.5, lanesPerDir: 1, mouthDist: 11.2 },
      ],
    },
    { x: 318, y: 120, boxRadius: 10.6, legs: make4Legs(H_MAIN_W * 0.5, V_SIDE_W * 0.5, 2, 1) },
    { x: 46, y: 204, boxRadius: 8.8, legs: make4Legs(H_SIDE_W * 0.5, V_SIDE_W * 0.5, 1, 1) },
    { x: v1X(204), y: 204, boxRadius: 8.8, legs: make4Legs(H_SIDE_W * 0.5, V_SIDE_W * 0.5, 1, 1, v1Dx, v1Dy) },
    { x: 246, y: 204, boxRadius: 10.6, legs: make4Legs(H_SIDE_W * 0.5, V_MAIN_W * 0.5, 1, 2) },
    { x: 318, y: 204, boxRadius: 8.8, legs: make4Legs(H_SIDE_W * 0.5, V_SIDE_W * 0.5, 1, 1) },
  ];

  // Hybrid Signalized City: 5 major arterial intersections with green-wave offsets
  const trafficLights = [
    makeSignal(46, 120, H_MAIN_W * 0.5, V_SIDE_W * 0.5, 2, 1, 0.0, '西中十字'),
    makeSignal(246, 120, H_MAIN_W * 0.5, V_MAIN_W * 0.5, 2, 2, 10.4, '主干道枢纽'),
    makeSignal(318, 120, H_MAIN_W * 0.5, V_SIDE_W * 0.5, 2, 1, 1.4, '东中十字'),
    makeSignal(246, 36, H_SIDE_W * 0.5, V_MAIN_W * 0.5, 1, 2, 4.0, '北东二街口'),
    makeSignal(246, 204, H_SIDE_W * 0.5, V_MAIN_W * 0.5, 1, 2, 4.0, '南东二街口'),
  ];

  // Align hub (246,120) WB & SB stop lines upstream of crosswalks shifted outside the diagonal mouth
  {
    const hub = trafficLights[1];
    const diagOff = DW * 0.5 + 1.65;
    const nwDiagX = 246 + diagDy * diagOff;
    const nwDiagY = 120 - diagDx * diagOff;
    const seDiagX = 246 - diagDy * diagOff;
    const seDiagY = 120 + diagDx * diagOff;
    const v2EastSw = 246 + V_MAIN_W * 0.5 + 1.65;
    const h1NorthSw = 120 - H_MAIN_W * 0.5 - 1.65;
    const diagNwMeetV2Y = nwDiagY + ((v2EastSw - nwDiagX) / diagDx) * diagDy;
    const diagSeMeetH1X = seDiagX + ((h1NorthSw - seDiagY) / diagDy) * diagDx;
    hub.approaches[1].x = Math.max(hub.approaches[1].x, diagSeMeetH1X + 1.55); // Westbound
    hub.approaches[2].y = Math.min(hub.approaches[2].y, diagNwMeetV2Y - 1.55); // Southbound
  }

  // Split lane metadata strictly between intersections & outside the roundabout (soft cost ONLY, never rails!)
  const lanes = [
    // H0 (y = 36, 2-lane)
    makeLaneSeg(0, 36, 36, 36, H_SIDE_W),
    makeLaneSeg(56, 36, 132, 36, H_SIDE_W),
    makeLaneSeg(153, 36, 234, 36, H_SIDE_W),
    makeLaneSeg(258, 36, 308, 36, H_SIDE_W),
    makeLaneSeg(328, 36, W, 36, H_SIDE_W),
    // H1 (y = 120, 4-lane Central Blvd, trimmed outside roundabout r > 22.5!)
    makeLaneSeg(0, 120, 36, 120, H_MAIN_W, true, 2),
    makeLaneSeg(56, 120, 125, 120, H_MAIN_W, true, 2),
    makeLaneSeg(171, 120, 235, 120, H_MAIN_W, true, 2),
    makeLaneSeg(257, 120, 308, 120, H_MAIN_W, true, 2),
    makeLaneSeg(328, 120, W, 120, H_MAIN_W, true, 2),
    // H2 (y = 204, 2-lane)
    makeLaneSeg(0, 204, 36, 204, H_SIDE_W),
    makeLaneSeg(56, 204, 143, 204, H_SIDE_W),
    makeLaneSeg(164, 204, 234, 204, H_SIDE_W),
    makeLaneSeg(258, 204, 308, 204, H_SIDE_W),
    makeLaneSeg(328, 204, W, 204, H_SIDE_W),
    // V0 (x = 46, 2-lane)
    makeLaneSeg(46, 0, 46, 26, V_SIDE_W),
    makeLaneSeg(46, 46, 46, 108, V_SIDE_W),
    makeLaneSeg(46, 132, 46, 194, V_SIDE_W),
    makeLaneSeg(46, 214, 46, H, V_SIDE_W),
    // V1 (skewed, 2-lane, trimmed outside roundabout r > 22.5!)
    makeLaneSeg(v1X(0), 0, v1X(26), 26, V_SIDE_W),
    makeLaneSeg(v1X(46), 46, v1X(97), 97, V_SIDE_W),
    makeLaneSeg(v1X(143), 143, v1X(194), 194, V_SIDE_W),
    makeLaneSeg(v1X(214), 214, v1X(H), H, V_SIDE_W),
    // V2 (x = 246, 4-lane Mid-East Ave!)
    makeLaneSeg(246, 0, 246, 26, V_MAIN_W, true, 2),
    makeLaneSeg(246, 46, 246, 108, V_MAIN_W, true, 2),
    makeLaneSeg(246, 132, 246, 194, V_MAIN_W, true, 2),
    makeLaneSeg(246, 214, 246, H, V_MAIN_W, true, 2),
    // V3 (x = 318, 2-lane)
    makeLaneSeg(318, 0, 318, 26, V_SIDE_W),
    makeLaneSeg(318, 46, 318, 108, V_SIDE_W),
    makeLaneSeg(318, 132, 318, 194, V_SIDE_W),
    makeLaneSeg(318, 214, 318, H, V_SIDE_W),
    // Diagonal link trimmed safely outside intersections
    makeLaneSeg(257.5, 106.6, 309.5, 45.9, DW),
  ];

  // City blocks inset >= 3.0m from all road curbs & chamfered outside the 21.5m roundabout
  const buildings = [
    // Inner row N-M
    [
      [55, 45],
      [134, 45],
      [136.5, 95.5],
      [122.5, 109],
      [55, 109],
    ],
    [
      [152, 45],
      [235, 45],
      [235, 109],
      [173.5, 109],
      [156, 95],
    ],
    // Triangular blocks flanking diagonal bypass
    [
      [257, 45],
      [297, 45],
      [257, 92],
    ],
    [
      [309, 62],
      [309, 109],
      [269, 109],
    ],
    // Inner row M-S
    [
      [55, 131],
      [122.5, 131],
      [139, 145.5],
      [144, 195],
      [55, 195],
    ],
    [
      [173.5, 131],
      [235, 131],
      [235, 195],
      [162, 195],
      [159, 145.5],
    ],
    rectPolyFromBounds(257, 131, 309, 195),
    // Outer north strip (y: 3 .. 27)
    rectPolyFromBounds(3, 3, 37, 27),
    rectPolyFromBounds(55, 3, 133, 27),
    rectPolyFromBounds(151, 3, 235, 27),
    rectPolyFromBounds(257, 3, 309, 27),
    // Outer south strip (y: 213 .. 237)
    rectPolyFromBounds(3, 213, 37, 237),
    rectPolyFromBounds(55, 213, 144, 237),
    rectPolyFromBounds(163, 213, 235, 237),
    rectPolyFromBounds(257, 213, 309, 237),
    // Outer west & east strips
    rectPolyFromBounds(3, 45, 37, 109),
    rectPolyFromBounds(3, 131, 37, 195),
    rectPolyFromBounds(327, 45, 357, 109),
    rectPolyFromBounds(327, 131, 357, 195),
  ];

  // stall-net-1 blocks outer Eastbound lane on 4-lane H1 -> same-dir lane change!
  // stall-net-2 blocks Westbound lane on 2-lane H2 -> legal oncoming-lane borrow when clear!
  const stalledCars = [
    { id: 'stall-net-1', x: 88.0, y: 125.6, theta: 0, length: 4.5, width: 1.95 },
    { id: 'stall-net-2', x: 198.0, y: 201.15, theta: Math.PI, length: 4.5, width: 1.95 },
  ];

  const networkNodes = [
    { label: '西中入口(外)', x: 14, y: 125.7, theta: 0 },
    { label: '西北大道', x: 94, y: 33.15, theta: Math.PI },
    { label: '北中大道', x: 195, y: 38.85, theta: 0 },
    { label: '东北出口', x: 350, y: 38.85, theta: 0 },
    { label: '东中出口(内)', x: 350, y: 118.1, theta: Math.PI },
    { label: '东南出口', x: 350, y: 201.15, theta: Math.PI },
    { label: '西南出口', x: 14, y: 201.15, theta: Math.PI },
    { label: '西北出口', x: 14, y: 38.85, theta: 0 },
    { label: '西街北', x: 43.15, y: 76, theta: Math.PI * 0.5 },
    { label: '西街南', x: 48.85, y: 162, theta: -Math.PI * 0.5 },
    { label: '中街北', x: v1X(72) - 2.85, y: 72, theta: Math.atan2(252, 16) },
    { label: '中街南', x: v1X(168) + 2.85, y: 168, theta: Math.atan2(-252, -16) },
    { label: '东二街北(内)', x: 244.1, y: 76, theta: Math.PI * 0.5 },
    { label: '东二街南(外)', x: 251.7, y: 162, theta: -Math.PI * 0.5 },
    { label: '东环南', x: 315.15, y: 162, theta: Math.PI * 0.5 },
    { label: '南中段', x: 100, y: 206.85, theta: 0 },
    { label: '中东大道(外)', x: 205, y: 114.3, theta: Math.PI },
    { label: '北东短街', x: 282, y: 33.15, theta: Math.PI },
  ];

  const entryPortals = [
    // H0 (y = 36, 2-lane)
    { label: '西上入口', x: 12, y: 38.85, theta: 0 },
    { label: '东上入口', x: 348, y: 33.15, theta: Math.PI },
    // H1 (y = 120, 4-lane)
    { label: '西中入口(外)', x: 12, y: 125.7, theta: 0 },
    { label: '西中入口(内)', x: 12, y: 121.9, theta: 0 },
    { label: '东中入口(外)', x: 348, y: 114.3, theta: Math.PI },
    { label: '东中入口(内)', x: 348, y: 118.1, theta: Math.PI },
    // H2 (y = 204, 2-lane)
    { label: '西下入口', x: 12, y: 206.85, theta: 0 },
    { label: '东下入口', x: 348, y: 201.15, theta: Math.PI },
    // V0 (x = 46, 2-lane)
    { label: '北西入口', x: 43.15, y: 10, theta: Math.PI * 0.5 },
    { label: '南西入口', x: 48.85, y: 230, theta: -Math.PI * 0.5 },
    // V1 (skewed, 2-lane)
    { label: '北中入口', x: v1X(10) - 2.85, y: 10, theta: Math.atan2(252, 16) },
    { label: '南中入口', x: v1X(230) + 2.85, y: 230, theta: Math.atan2(-252, -16) },
    // V2 (x = 246, 4-lane)
    { label: '北东二入口(外)', x: 240.3, y: 10, theta: Math.PI * 0.5 },
    { label: '北东二入口(内)', x: 244.1, y: 10, theta: Math.PI * 0.5 },
    { label: '南东二入口(内)', x: 247.9, y: 230, theta: -Math.PI * 0.5 },
    { label: '南东二入口(外)', x: 251.7, y: 230, theta: -Math.PI * 0.5 },
    // V3 (x = 318, 2-lane)
    { label: '北东环入口', x: 315.15, y: 10, theta: Math.PI * 0.5 },
    { label: '南东环入口', x: 320.85, y: 230, theta: -Math.PI * 0.5 },
  ];

  const exitPortals = [
    // H0
    { label: '东上出口', x: 348, y: 38.85, theta: 0 },
    { label: '西上出口', x: 12, y: 33.15, theta: Math.PI },
    // H1 (centered per outbound half-road so both inner & outer lanes reach cleanly)
    { label: '东中出口', x: 348, y: 123.8, theta: 0 },
    { label: '西中出口', x: 12, y: 116.2, theta: Math.PI },
    // H2
    { label: '东下出口', x: 348, y: 206.85, theta: 0 },
    { label: '西下出口', x: 12, y: 201.15, theta: Math.PI },
    // V0
    { label: '南西出口', x: 43.15, y: 230, theta: Math.PI * 0.5 },
    { label: '北西出口', x: 48.85, y: 10, theta: -Math.PI * 0.5 },
    // V1
    { label: '南中出口', x: v1X(230) - 2.85, y: 230, theta: Math.atan2(252, 16) },
    { label: '北中出口', x: v1X(10) + 2.85, y: 10, theta: Math.atan2(-252, -16) },
    // V2 (centered per outbound half-road)
    { label: '南东二出口', x: 242.2, y: 230, theta: Math.PI * 0.5 },
    { label: '北东二出口', x: 249.8, y: 10, theta: -Math.PI * 0.5 },
    // V3
    { label: '南东环出口', x: 315.15, y: 230, theta: Math.PI * 0.5 },
    { label: '北东环出口', x: 320.85, y: 10, theta: -Math.PI * 0.5 },
  ];

  const interiorSpawns = [
    // H0
    { label: 'H0西东行', x: 90, y: 38.85, theta: 0 },
    { label: 'H0中东行', x: 192, y: 38.85, theta: 0 },
    { label: 'H0东东行', x: 282, y: 38.85, theta: 0 },
    { label: 'H0中西行', x: 192, y: 33.15, theta: Math.PI },
    { label: 'H0西西行', x: 90, y: 33.15, theta: Math.PI },
    // H1 (avoiding stall-net-1 at (88,125.6) and egoStart at (14,125.7))
    { label: 'H1西西行', x: 92, y: 114.3, theta: Math.PI },
    { label: 'H1西内东行', x: 106, y: 121.9, theta: 0 },
    { label: 'H1中东行', x: 202, y: 125.7, theta: 0 },
    { label: 'H1中西行', x: 202, y: 114.3, theta: Math.PI },
    { label: 'H1东东行', x: 282, y: 121.9, theta: 0 },
    { label: 'H1东西行', x: 282, y: 118.1, theta: Math.PI },
    // H2 (avoiding stall-net-2 at (198,201.15))
    { label: 'H2西东行', x: 94, y: 206.85, theta: 0 },
    { label: 'H2西西行', x: 94, y: 201.15, theta: Math.PI },
    { label: 'H2中东行', x: 196, y: 206.85, theta: 0 },
    { label: 'H2东东行', x: 282, y: 206.85, theta: 0 },
    { label: 'H2东西行', x: 282, y: 201.15, theta: Math.PI },
    // V0
    { label: 'V0北南行', x: 43.15, y: 76, theta: Math.PI * 0.5 },
    { label: 'V0南北行', x: 48.85, y: 162, theta: -Math.PI * 0.5 },
    // V1
    { label: 'V1北南行', x: v1X(70) - 2.85, y: 70, theta: Math.atan2(252, 16) },
    { label: 'V1南北行', x: v1X(168) + 2.85, y: 168, theta: Math.atan2(-252, -16) },
    // V2
    { label: 'V2北南行', x: 240.3, y: 76, theta: Math.PI * 0.5 },
    { label: 'V2南北行', x: 251.7, y: 162, theta: -Math.PI * 0.5 },
    // V3
    { label: 'V3南南行', x: 315.15, y: 162, theta: Math.PI * 0.5 },
    { label: 'V3北北行', x: 320.85, y: 76, theta: -Math.PI * 0.5 },
  ];

  // Interior forward-looping checkpoints for Ego autoRotateGoal (avoids dead-end U-turns)
  const exitPoints = [
    { label: '东二街北上', x: 251.7, y: 78, theta: -Math.PI * 0.5 },
    { label: '北东大道西', x: 282, y: 33.15, theta: Math.PI },
    { label: '东环南下段', x: 315.15, y: 164, theta: Math.PI * 0.5 },
    { label: '南中段西行', x: 96, y: 201.15, theta: Math.PI },
    { label: '西街北上段', x: 48.85, y: 72, theta: -Math.PI * 0.5 },
    { label: '中东大道东', x: 206, y: 125.7, theta: 0 },
    { label: '北中大道西', x: 194, y: 33.15, theta: Math.PI },
    { label: '东二街南下', x: 240.3, y: 166, theta: Math.PI * 0.5 },
    { label: '中大道西行', x: 94, y: 114.3, theta: Math.PI },
  ];

  const egoStart = { x: 14, y: 125.7, theta: 0 };
  const goal = { x: 251.7, y: 78.0, radius: 5.5 };

  const pedMap = buildUrbanGridPedestrianMap({
    worldWidth: W,
    worldHeight: H,
    hYs: [36, 120, 204],
    hWidths: [H_SIDE_W, H_MAIN_W, H_SIDE_W],
    v1X,
    vXs: [46, 148, 246, 318],
    vWidths: [V_SIDE_W, V_SIDE_W, V_MAIN_W, V_SIDE_W],
    roundabout: { x: rbX, y: rbY, outerRadius: rbOuterR },
    diagonal: { x1: 246, y1: 120, x2: 318, y2: 36, width: DW },
    trafficLights,
    junctions,
  });

  return {
    id: 'urban_grid',
    name: '城市互联路网',
    shortName: '城市路网',
    description: '360×240m 真实比例尺城市路网：5 处主干道绿波红绿灯 + 双向四车道主干道（允许同向变道与并排排队）+ 中心逆时针双车道标准环岛（含实体中心岛）+ 人行道与斑马线守规矩行人。',
    worldWidth: W,
    worldHeight: H,
    cellSize: CELL_SIZE,
    defaultAgentCount: 22,
    maxAgentCount: 200,
    defaultPedestrianCount: 28,
    maxPedestrianCount: 120,
    sidewalkPolygons: pedMap.sidewalkPolygons,
    sidewalkGraph: pedMap.sidewalkGraph,
    crosswalks: pedMap.crosswalks,
    roadPolygons,
    openZones,
    islands,
    roundabouts,
    junctionCenters,
    junctions,
    trafficLights,
    buildings,
    lanes,
    stalledCars,
    egoStart,
    goal,
    exitPoints,
    entryPortals,
    exitPortals,
    interiorSpawns,
    extraSpawns: generateLaneSpawns(lanes, stalledCars, egoStart, 12.5, 6.0),
    networkNodes,
    npcRoutes: [],
    cornerCheckZone: null,
  };
}

export function buildParametricCityScenario(opts = {}) {
  const id = opts.id || 'mega_city';
  const name = opts.name || '大型城市路网 (200+)';
  const shortName = opts.shortName || '大型城市';
  const cols = Math.max(2, Math.round(opts.cols || 5));
  const rows = Math.max(2, Math.round(opts.rows || 4));
  const spacingX = opts.spacingX || 100;
  const spacingY = opts.spacingY || 96;
  const marginX = opts.marginX || 40;
  const marginY = opts.marginY || 36;
  const defaultAgentCount = opts.defaultAgentCount || 120;
  const maxAgentCount = opts.maxAgentCount || 250;
  const cellSize = opts.cellSize || 1.0;

  const H_SIDE_W = 11.4;
  const H_MAIN_W = 15.2;
  const V_SIDE_W = 11.4;
  const V_MAIN_W = 15.2;

  const W = marginX * 2 + (cols - 1) * spacingX;
  const H = marginY * 2 + (rows - 1) * spacingY;

  const xs = [];
  const vWidths = [];
  const vLpds = [];
  for (let c = 0; c < cols; c++) {
    xs.push(marginX + c * spacingX);
    const isMain = cols >= 3 ? (c === 1 || c === cols - 2) : c === 0;
    vWidths.push(isMain ? V_MAIN_W : V_SIDE_W);
    vLpds.push(isMain ? 2 : 1);
  }

  const ys = [];
  const hWidths = [];
  const hLpds = [];
  for (let r = 0; r < rows; r++) {
    ys.push(marginY + r * spacingY);
    const isMain = rows >= 3 ? (r === 1 || r === rows - 2) : r === 0;
    hWidths.push(isMain ? H_MAIN_W : H_SIDE_W);
    hLpds.push(isMain ? 2 : 1);
  }

  const roadPolygons = [];
  for (let r = 0; r < rows; r++) {
    roadPolygons.push(makeSegmentRoad(-6, ys[r], W + 6, ys[r], hWidths[r]).polygon);
  }
  for (let c = 0; c < cols; c++) {
    roadPolygons.push(makeSegmentRoad(xs[c], -6, xs[c], H + 6, vWidths[c]).polygon);
  }

  const openZones = [];
  const junctionCenters = [];
  const junctions = [];
  const trafficLights = [];
  const lanes = [];

  for (let r = 0; r < rows; r++) {
    const ewW = hWidths[r];
    const ewHalf = ewW * 0.5;
    const ewLpd = hLpds[r];
    const isHMain = ewLpd >= 2;
    for (let c = 0; c < cols; c++) {
      const nsW = vWidths[c];
      const nsHalf = nsW * 0.5;
      const nsLpd = vLpds[c];
      const isVMain = nsLpd >= 2;
      const cx = xs[c];
      const cy = ys[r];

      openZones.push(rectanglePolygon(cx, cy, nsW + 4.8, ewW + 4.8, 0));
      junctionCenters.push({
        x: cx,
        y: cy,
        radius: 2.8,
        cost: 9.5,
        flowMul: 1.8,
        ccwRadius: isHMain || isVMain ? 8.4 : 7.5,
        ccwGain: 3.0,
      });
      junctions.push({
        x: cx,
        y: cy,
        boxRadius: Math.max(ewHalf, nsHalf) + (isHMain || isVMain ? 3.4 : 3.1),
        legs: make4Legs(ewHalf, nsHalf, ewLpd, nsLpd),
      });

      if ((isHMain && isVMain) || ((isHMain || isVMain) && (r + c) % 2 === 0)) {
        const phaseOffset = (c * 2.6 + r * 4.0) % 18.0;
        trafficLights.push(makeSignal(cx, cy, ewHalf, nsHalf, ewLpd, nsLpd, phaseOffset, `J${r}_${c}`));
      }
    }
  }

  // Horizontal lanes trimmed cleanly outside intersections
  for (let r = 0; r < rows; r++) {
    const y = ys[r];
    const w = hWidths[r];
    const lpd = hLpds[r];
    const isSolid = lpd >= 2;
    let xStart = 0;
    for (let c = 0; c < cols; c++) {
      const pad = vWidths[c] * 0.5 + 4.3;
      const xEnd = xs[c] - pad;
      if (xEnd - xStart >= 4) lanes.push(makeLaneSeg(xStart, y, xEnd, y, w, isSolid, lpd));
      xStart = xs[c] + pad;
    }
    if (W - xStart >= 4) lanes.push(makeLaneSeg(xStart, y, W, y, w, isSolid, lpd));
  }

  // Vertical lanes trimmed cleanly outside intersections
  for (let c = 0; c < cols; c++) {
    const x = xs[c];
    const w = vWidths[c];
    const lpd = vLpds[c];
    const isSolid = lpd >= 2;
    let yStart = 0;
    for (let r = 0; r < rows; r++) {
      const pad = hWidths[r] * 0.5 + 4.3;
      const yEnd = ys[r] - pad;
      if (yEnd - yStart >= 4) lanes.push(makeLaneSeg(x, yStart, x, yEnd, w, isSolid, lpd));
      yStart = ys[r] + pad;
    }
    if (H - yStart >= 4) lanes.push(makeLaneSeg(x, yStart, x, H, w, isSolid, lpd));
  }

  // Buildings inset >= 3.3m from every road curb
  const xBands = [[3, xs[0] - vWidths[0] * 0.5 - 3.3]];
  for (let c = 0; c < cols - 1; c++) {
    xBands.push([xs[c] + vWidths[c] * 0.5 + 3.3, xs[c + 1] - vWidths[c + 1] * 0.5 - 3.3]);
  }
  xBands.push([xs[cols - 1] + vWidths[cols - 1] * 0.5 + 3.3, W - 3]);

  const yBands = [[3, ys[0] - hWidths[0] * 0.5 - 3.3]];
  for (let r = 0; r < rows - 1; r++) {
    yBands.push([ys[r] + hWidths[r] * 0.5 + 3.3, ys[r + 1] - hWidths[r + 1] * 0.5 - 3.3]);
  }
  yBands.push([ys[rows - 1] + hWidths[rows - 1] * 0.5 + 3.3, H - 3]);

  const buildings = [];
  for (let yi = 0; yi < yBands.length; yi++) {
    const [y1, y2] = yBands[yi];
    if (y2 - y1 < 8) continue;
    for (let xi = 0; xi < xBands.length; xi++) {
      const [x1, x2] = xBands[xi];
      if (x2 - x1 < 8) continue;
      buildings.push(rectPolyFromBounds(x1, y1, x2, y2));
    }
  }

  // Boundary entry & exit portals across all rows and cols
  const entryPortals = [];
  const exitPortals = [];
  for (let r = 0; r < rows; r++) {
    const y = ys[r];
    const hw = hWidths[r] * 0.5;
    const lpd = hLpds[r];
    const offs = lpd >= 2 ? [hw * 0.25, hw * 0.75] : [hw * 0.5];
    for (let oi = 0; oi < offs.length; oi++) {
      const off = offs[oi];
      entryPortals.push({ label: `W${r}_${oi}`, x: 12, y: y + off, theta: 0 });
      entryPortals.push({ label: `E${r}_${oi}`, x: W - 12, y: y - off, theta: Math.PI });
    }
    exitPortals.push({ label: `EX_E${r}`, x: W - 12, y: y + hw * 0.5, theta: 0 });
    exitPortals.push({ label: `EX_W${r}`, x: 12, y: y - hw * 0.5, theta: Math.PI });
  }
  for (let c = 0; c < cols; c++) {
    const x = xs[c];
    const hw = vWidths[c] * 0.5;
    const lpd = vLpds[c];
    const offs = lpd >= 2 ? [hw * 0.25, hw * 0.75] : [hw * 0.5];
    for (let oi = 0; oi < offs.length; oi++) {
      const off = offs[oi];
      entryPortals.push({ label: `N${c}_${oi}`, x: x - off, y: 10, theta: Math.PI * 0.5 });
      entryPortals.push({ label: `S${c}_${oi}`, x: x + off, y: H - 10, theta: -Math.PI * 0.5 });
    }
    exitPortals.push({ label: `EX_S${c}`, x: x - hw * 0.5, y: H - 10, theta: Math.PI * 0.5 });
    exitPortals.push({ label: `EX_N${c}`, x: x + hw * 0.5, y: 10, theta: -Math.PI * 0.5 });
  }

  const egoRow = Math.min(1, rows - 1);
  const egoHw = hWidths[egoRow] * 0.5;
  const egoOff = hLpds[egoRow] >= 2 ? egoHw * 0.75 : egoHw * 0.5;
  const egoStart = { x: 14, y: ys[egoRow] + egoOff, theta: 0 };
  const goal = { x: xs[cols - 1] - Math.min(45, spacingX * 0.45), y: ys[egoRow] + egoOff, radius: 5.5 };

  const stalledCars = [];
  if (cols >= 3 && rows >= 3) {
    const sr = Math.min(1, rows - 1);
    const sHw = hWidths[sr] * 0.5;
    const sOff = hLpds[sr] >= 2 ? sHw * 0.75 : sHw * 0.5;
    stalledCars.push({
      id: 'stall-mega-1',
      x: (xs[0] + xs[1]) * 0.5,
      y: ys[sr] + sOff,
      theta: 0,
      length: 4.5,
      width: 1.95,
    });
    const sr2 = Math.max(0, rows - 2);
    const s2Hw = hWidths[sr2] * 0.5;
    const s2Off = hLpds[sr2] >= 2 ? s2Hw * 0.75 : s2Hw * 0.5;
    stalledCars.push({
      id: 'stall-mega-2',
      x: (xs[cols - 2] + xs[cols - 1]) * 0.5,
      y: ys[sr2] - s2Off,
      theta: Math.PI,
      length: 4.5,
      width: 1.95,
    });
  }

  const interiorSpawns = generateLaneSpawns(lanes, stalledCars, egoStart, 13.0, 7.0);

  const exitPoints = [];
  for (let r = 0; r < rows; r++) {
    const hw = hWidths[r] * 0.5;
    const off = hLpds[r] >= 2 ? hw * 0.75 : hw * 0.5;
    for (let c = 0; c < cols - 1; c++) {
      const mx = (xs[c] + xs[c + 1]) * 0.5;
      exitPoints.push({ label: `H${r}_${c}_E`, x: mx, y: ys[r] + off, theta: 0 });
      exitPoints.push({ label: `H${r}_${c}_W`, x: mx, y: ys[r] - off, theta: Math.PI });
    }
  }

  const pedMap = buildGridPedestrianMap({
    worldWidth: W,
    worldHeight: H,
    xs,
    ys,
    vWidths,
    hWidths,
    trafficLights,
    junctions,
  });

  return {
    id,
    name,
    shortName,
    description: `${W}×${H}m 参数化网格城市（${cols}×${rows} 路口、${trafficLights.length} 处红绿灯、${entryPortals.length} 入口/${exitPortals.length} 出口）：支持 200+ 辆全栈统一算法车与守规矩行人并行运行。`,
    worldWidth: W,
    worldHeight: H,
    cellSize,
    defaultAgentCount,
    maxAgentCount,
    defaultPedestrianCount: opts.defaultPedestrianCount !== undefined ? opts.defaultPedestrianCount : 80,
    maxPedestrianCount: opts.maxPedestrianCount !== undefined ? opts.maxPedestrianCount : 250,
    sidewalkPolygons: pedMap.sidewalkPolygons,
    sidewalkGraph: pedMap.sidewalkGraph,
    crosswalks: pedMap.crosswalks,
    roadPolygons,
    openZones,
    islands: [],
    roundabouts: [],
    junctionCenters,
    junctions,
    trafficLights,
    buildings,
    lanes,
    stalledCars,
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

function buildFiveWayScenario() {
  const cx = 60;
  const cy = 40;
  const angles = [180, 258, 332, 46, 118];
  const branches = angles.map((ang) => makeBranch(cx, cy, ang, 10, 74, 11.4, false));

  const plazaAngles = [180, 219, 258, 295, 332, 9, 46, 82, 118, 149];
  const plazaRadii = [18.5, 16.5, 18.0, 17.5, 19.0, 16.5, 18.2, 16.8, 17.8, 17.0];
  const plazaPoly = makeRegularPolygon(cx, cy, plazaRadii, plazaAngles);

  const buildings = [];
  for (let i = 0; i < angles.length; i++) {
    const a = angles[i];
    const b = angles[(i + 1) % angles.length];
    buildings.push(makeWedgeBuilding(cx, cy, a, b, 23.5, 44.0, 16));
  }

  const egoStart = branches[0].inboundSpawn(50);
  const goal = branches[2].outboundGoal(50);

  const exitPoints = branches.map((b, i) => ({
    label: ['西出口', '北偏西出口', '东北出口', '东南出口', '西南出口'][i],
    ...b.outboundGoal(49),
    branchIndex: i,
  }));

  const npcRoutes = [
    { spawn: branches[1].inboundSpawn(46), goal: branches[3].outboundGoal(46), speed: 6.4 },
    { spawn: branches[2].inboundSpawn(48), goal: branches[4].outboundGoal(45), speed: 6.6 },
    { spawn: branches[3].inboundSpawn(44), goal: branches[0].outboundGoal(48), speed: 6.4 },
    { spawn: branches[4].inboundSpawn(44), goal: branches[1].outboundGoal(45), speed: 6.2 },
    { spawn: branches[1].inboundSpawn(58), goal: branches[0].outboundGoal(48), speed: 6.0 },
    { spawn: branches[3].inboundSpawn(56), goal: branches[2].outboundGoal(48), speed: 6.5 },
    { spawn: branches[4].inboundSpawn(58), goal: branches[2].outboundGoal(48), speed: 6.3 },
    { spawn: branches[2].inboundSpawn(60), goal: branches[0].outboundGoal(48), speed: 6.2 },
    { spawn: branches[0].inboundSpawn(62), goal: branches[3].outboundGoal(46), speed: 6.4 },
    { spawn: branches[1].inboundSpawn(64), goal: branches[4].outboundGoal(45), speed: 6.1 },
  ];

  return {
    id: 'five_way',
    name: '歪斜五岔广场',
    shortName: '五岔路口',
    description: '五条斜角道路汇入无信号灯不规则开放广场，路口内部零轨道，全部车辆共享同一套视野 + DSF + MPPI 博弈穿梭。',
    worldWidth: WORLD_WIDTH,
    worldHeight: WORLD_HEIGHT,
    cellSize: CELL_SIZE,
    defaultAgentCount: 6,
    maxAgentCount: 16,
    roadPolygons: [...branches.map((b) => b.polygon), plazaPoly],
    openZones: [plazaPoly],
    buildings,
    lanes: branches.map((b) => b.lane),
    stalledCars: [],
    egoStart,
    goal: { x: goal.x, y: goal.y, radius: 4.5 },
    exitPoints,
    npcRoutes,
    cornerCheckZone: null,
  };
}

function buildStalledOvertakeScenario() {
  const samples = [];
  const steps = 24;
  for (let i = 0; i <= steps; i++) {
    const x = -4 + (128 * i) / steps;
    const y = 40 + 4.4 * Math.sin(((x - 60) / 60) * Math.PI);
    samples.push([x, y]);
  }
  const roadWidth = 12.6;
  const { polygon, lanes } = makeCurvedRoad(samples, roadWidth, (_i, x) => x > 32 && x < 84);

  const sampleAtX = (x) => {
    const y = 40 + 4.4 * Math.sin(((x - 60) / 60) * Math.PI);
    const dy = (4.4 * Math.PI) / 60 * Math.cos(((x - 60) / 60) * Math.PI);
    const theta = Math.atan2(dy, 1);
    const rx = -Math.sin(theta);
    const ry = Math.cos(theta);
    return { x, y, theta, rx, ry };
  };

  const laneOff = roadWidth * 0.25;
  const pStart = sampleAtX(10);
  const pGoal = sampleAtX(108);
  const stall1 = sampleAtX(44);
  const stall2 = sampleAtX(52.5);
  const npc1Start = sampleAtX(88);
  const npc1Goal = sampleAtX(8);
  const npc2Start = sampleAtX(116);
  const npc2Goal = sampleAtX(8);

  const buildings = [
    rectanglePolygon(30, 18, 28, 12, 0.05),
    rectanglePolygon(88, 20, 26, 12, -0.06),
    rectanglePolygon(32, 62, 30, 12, -0.04),
    rectanglePolygon(86, 61, 28, 11, 0.05),
  ];

  return {
    id: 'stalled_overtake',
    name: '违停借道博弈',
    shortName: '借道绕行',
    description: '双向两车道弯道内有两辆故障车完全堵死右车道。交规为软代价：先观察对向来车，时机合适平滑借道绕行并归位。',
    worldWidth: WORLD_WIDTH,
    worldHeight: WORLD_HEIGHT,
    cellSize: CELL_SIZE,
    defaultAgentCount: 3,
    maxAgentCount: 10,
    roadPolygons: [polygon],
    openZones: [],
    buildings,
    lanes,
    stalledCars: [
      {
        id: 'stall-1',
        x: stall1.x + stall1.rx * (laneOff + 0.15),
        y: stall1.y + stall1.ry * (laneOff + 0.15),
        theta: stall1.theta + 0.08,
        length: 4.5,
        width: 1.95,
      },
      {
        id: 'stall-2',
        x: stall2.x + stall2.rx * (laneOff - 0.1),
        y: stall2.y + stall2.ry * (laneOff - 0.1),
        theta: stall2.theta - 0.06,
        length: 4.4,
        width: 1.95,
      },
    ],
    egoStart: {
      x: pStart.x + pStart.rx * laneOff,
      y: pStart.y + pStart.ry * laneOff,
      theta: pStart.theta,
    },
    goal: {
      x: pGoal.x + pGoal.rx * laneOff,
      y: pGoal.y + pGoal.ry * laneOff,
      radius: 4.5,
    },
    exitPoints: [
      {
        label: '东出口',
        x: pGoal.x + pGoal.rx * laneOff,
        y: pGoal.y + pGoal.ry * laneOff,
        theta: pGoal.theta,
      },
      {
        label: '西出口',
        x: pStart.x - pStart.rx * laneOff,
        y: pStart.y - pStart.ry * laneOff,
        theta: pStart.theta + Math.PI,
      },
    ],
    npcRoutes: [
      {
        spawn: {
          x: npc1Start.x - npc1Start.rx * laneOff,
          y: npc1Start.y - npc1Start.ry * laneOff,
          theta: npc1Start.theta + Math.PI,
        },
        goal: {
          x: npc1Goal.x - npc1Goal.rx * laneOff,
          y: npc1Goal.y - npc1Goal.ry * laneOff,
        },
        speed: 7.2,
      },
      {
        spawn: {
          x: npc2Start.x - npc2Start.rx * laneOff,
          y: npc2Start.y - npc2Start.ry * laneOff,
          theta: npc2Start.theta + Math.PI,
        },
        goal: {
          x: npc2Goal.x - npc2Goal.rx * laneOff,
          y: npc2Goal.y - npc2Goal.ry * laneOff,
        },
        speed: 6.8,
      },
    ],
    cornerCheckZone: null,
  };
}

function buildBlindIntersectionScenario() {
  const cx = 56;
  const cy = 42;
  const bWest = makeBranch(cx, cy, 180, 5, 64, 11.2, false);
  const bEast = makeBranch(cx, cy, 0, 5, 70, 11.2, false);
  const bNorth = makeBranch(cx, cy, 260, 5, 48, 10.8, false);
  const bSouth = makeBranch(cx, cy, 98, 5, 46, 10.8, false);
  const branches = [bWest, bNorth, bEast, bSouth];

  const junctionPoly = rectanglePolygon(cx, cy, 16, 16, 0.08);

  const buildings = [
    [
      [14, 10],
      [46.5, 10],
      [49.5, 34.4],
      [14, 34.4],
    ],
    [
      [14, 49.6],
      [49.2, 49.6],
      [46.2, 72],
      [14, 72],
    ],
    [
      [62.2, 10],
      [104, 10],
      [104, 34.4],
      [65.5, 34.4],
    ],
    [
      [64.5, 49.6],
      [104, 49.6],
      [104, 72],
      [60.8, 72],
    ],
  ];

  const egoStart = bWest.inboundSpawn(46);
  const goal = bEast.outboundGoal(50);

  return {
    id: 'blind_intersection',
    name: '建筑遮挡盲区路口',
    shortName: '盲区路口',
    description: '拐角大楼紧贴车道形成严重视野遮挡。所有车辆在盲区边缘投放虚拟「幽灵风险场」，本能收油减速探头确认后再通过。',
    worldWidth: WORLD_WIDTH,
    worldHeight: WORLD_HEIGHT,
    cellSize: CELL_SIZE,
    defaultAgentCount: 4,
    maxAgentCount: 12,
    roadPolygons: [...branches.map((b) => b.polygon), junctionPoly],
    openZones: [junctionPoly],
    buildings,
    lanes: branches.map((b) => b.lane),
    stalledCars: [],
    egoStart,
    goal: { x: goal.x, y: goal.y, radius: 4.5 },
    exitPoints: branches.map((b, i) => ({
      label: ['西出口', '北出口', '东出口', '南出口'][i],
      ...b.outboundGoal(40),
    })),
    npcRoutes: [
      { spawn: bNorth.inboundSpawn(33), goal: bSouth.outboundGoal(34), speed: 6.4 },
      { spawn: bSouth.inboundSpawn(34), goal: bNorth.outboundGoal(34), speed: 6.2 },
      { spawn: bEast.inboundSpawn(48), goal: bWest.outboundGoal(44), speed: 6.6 },
      { spawn: bWest.inboundSpawn(46), goal: bNorth.outboundGoal(34), speed: 6.2 },
      { spawn: bEast.inboundSpawn(56), goal: bSouth.outboundGoal(34), speed: 6.0 },
    ],
    cornerCheckZone: { x1: 35, x2: 53, y1: 35, y2: 50 },
  };
}

function buildPlazaChaosScenario() {
  const plaza = [
    [22, 16],
    [98, 16],
    [104, 40],
    [98, 64],
    [22, 64],
    [16, 40],
  ];
  const westRoad = rectanglePolygon(11, 40, 28, 13, 0);
  const eastRoad = rectanglePolygon(109, 40, 28, 13, 0);
  const northRoad = rectanglePolygon(60, 9, 22, 12, Math.PI * 0.5);
  const southRoad = rectanglePolygon(60, 71, 22, 12, Math.PI * 0.5);

  const buildings = [
    rectanglePolygon(10, 12, 24, 18, 0),
    rectanglePolygon(110, 12, 24, 18, 0),
    rectanglePolygon(10, 68, 24, 18, 0),
    rectanglePolygon(110, 68, 24, 18, 0),
    rectanglePolygon(44, 34, 4.2, 15, 0.24),
    rectanglePolygon(63, 47, 4.2, 16, -0.28),
    rectanglePolygon(80, 32, 4.2, 14, 0.32),
  ];

  const westLane = { x1: 0, y1: 40, x2: 20, y2: 40, width: 13, dirX: 1, dirY: 0, isTwoWay: true, isDividerSolid: false };
  const eastLane = { x1: 100, y1: 40, x2: 120, y2: 40, width: 13, dirX: 1, dirY: 0, isTwoWay: true, isDividerSolid: false };

  return {
    id: 'plaza_chaos',
    name: '施工自由绕行广场',
    shortName: '施工广场',
    description: '宽阔广场中分布斜置施工围挡与故障车，完全无车道线引导。所有车辆共享完整规划栈，支持点击任意车辆观察其内部决策。',
    worldWidth: WORLD_WIDTH,
    worldHeight: WORLD_HEIGHT,
    cellSize: CELL_SIZE,
    defaultAgentCount: 4,
    maxAgentCount: 14,
    roadPolygons: [plaza, westRoad, eastRoad, northRoad, southRoad],
    openZones: [plaza],
    buildings,
    lanes: [westLane, eastLane],
    stalledCars: [
      { id: 'stall-p1', x: 52, y: 24, theta: 0.12, length: 4.5, width: 2.0 },
      { id: 'stall-p2', x: 73, y: 55, theta: -0.2, length: 4.5, width: 2.0 },
    ],
    egoStart: { x: 10, y: 43.2, theta: 0 },
    goal: { x: 108, y: 43.2, radius: 4.8 },
    exitPoints: [
      { label: '东出口', x: 108, y: 43.2, theta: 0 },
      { label: '西出口', x: 10, y: 36.8, theta: Math.PI },
      { label: '北出口', x: 63, y: 10, theta: -Math.PI * 0.5 },
      { label: '南出口', x: 57, y: 70, theta: Math.PI * 0.5 },
    ],
    npcRoutes: [
      { spawn: { x: 60 - 3, y: 10, theta: Math.PI * 0.5 }, goal: { x: 60 - 3, y: 71 }, speed: 5.8 },
      { spawn: { x: 60 + 3, y: 70, theta: -Math.PI * 0.5 }, goal: { x: 60 + 3, y: 9 }, speed: 5.9 },
      { spawn: { x: 109, y: 36.8, theta: Math.PI }, goal: { x: 10, y: 36.8 }, speed: 6.2 },
      { spawn: { x: 10, y: 43.2, theta: 0 }, goal: { x: 108, y: 43.2 }, speed: 6.2 },
      { spawn: { x: 109, y: 36.8, theta: Math.PI }, goal: { x: 57, y: 70 }, speed: 5.9 },
    ],
    cornerCheckZone: null,
  };
}

export const SCENARIO_LIST = [
  buildMetropolisRingScenario,
  buildHierarchicalCityScenario,
  buildCloverleafScenario,
  buildUrbanGridScenario,
  buildParametricCityScenario,
  buildFiveWayScenario,
  buildStalledOvertakeScenario,
  buildBlindIntersectionScenario,
  buildPlazaChaosScenario,
];

export function createScenario(id = 'five_way') {
  let s;
  switch (id) {
    case 'metropolis_ring':
      s = buildMetropolisRingScenario();
      break;
    case 'hierarchical_city':
      s = buildHierarchicalCityScenario();
      break;
    case 'cloverleaf_interchange':
      s = buildCloverleafScenario();
      break;
    case 'urban_grid':
      s = buildUrbanGridScenario();
      break;
    case 'mega_city':
      s = buildParametricCityScenario();
      break;
    case 'stalled_overtake':
      s = buildStalledOvertakeScenario();
      break;
    case 'blind_intersection':
      s = buildBlindIntersectionScenario();
      break;
    case 'plaza_chaos':
      s = buildPlazaChaosScenario();
      break;
    case 'five_way':
    default:
      s = buildFiveWayScenario();
      break;
  }
  if (s.defaultPedestrianCount === undefined) s.defaultPedestrianCount = 0;
  if (s.maxPedestrianCount === undefined) s.maxPedestrianCount = 0;
  if (!s.crosswalks) s.crosswalks = [];
  if (!s.sidewalkPolygons) s.sidewalkPolygons = [];
  if (s.sidewalkGraph === undefined) s.sidewalkGraph = null;
  if (!s.numLevels) s.numLevels = 1;
  if (!s.elevatedRoadPolygons) s.elevatedRoadPolygons = [];
  if (!s.ramps) s.ramps = [];
  if (!s.bridgePiers) s.bridgePiers = [];
  if (!s.goreZones) s.goreZones = [];
  if (!s.mergeLines) s.mergeLines = [];
  if (!s.solidLines) s.solidLines = [];
  if (s.enableRoadHierarchy === undefined) s.enableRoadHierarchy = false;
  return s;
}

export function getScenarioMeta() {
  return SCENARIO_LIST.map((fn) => {
    const s = fn();
    return {
      id: s.id,
      name: s.name,
      shortName: s.shortName,
      description: s.description,
      defaultAgentCount: s.defaultAgentCount,
      maxAgentCount: s.maxAgentCount,
    };
  });
}
