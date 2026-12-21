import { rectanglePolygon } from '../core/math.js';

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

function makeSignal(cx, cy, ewHalfRoad, nsHalfRoad, ewLanesPerDir, nsLanesPerDir, phaseOffset = 0, label = '') {
  const stopBack = 1.8;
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
  const make4Legs = (ewHalf, nsHalf, ewLpd, nsLpd, vDx = 0, vDy = 1) => [
    { dirX: 1, dirY: 0, halfRoad: ewHalf, lanesPerDir: ewLpd, mouthDist: nsHalf + 1.6 },
    { dirX: -1, dirY: 0, halfRoad: ewHalf, lanesPerDir: ewLpd, mouthDist: nsHalf + 1.6 },
    { dirX: vDx, dirY: vDy, halfRoad: nsHalf, lanesPerDir: nsLpd, mouthDist: ewHalf + 1.6 },
    { dirX: -vDx, dirY: -vDy, halfRoad: nsHalf, lanesPerDir: nsLpd, mouthDist: ewHalf + 1.6 },
  ];
  const junctions = [
    { x: 46, y: 36, boxRadius: 8.8, legs: make4Legs(H_SIDE_W * 0.5, V_SIDE_W * 0.5, 1, 1) },
    { x: v1X(36), y: 36, boxRadius: 8.8, legs: make4Legs(H_SIDE_W * 0.5, V_SIDE_W * 0.5, 1, 1, v1Dx, v1Dy) },
    { x: 246, y: 36, boxRadius: 10.6, legs: make4Legs(H_SIDE_W * 0.5, V_MAIN_W * 0.5, 1, 2) },
    {
      x: 318, y: 36, boxRadius: 9.2,
      legs: [
        ...make4Legs(H_SIDE_W * 0.5, V_SIDE_W * 0.5, 1, 1),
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
      [137, 97],
      [124, 109],
      [55, 109],
    ],
    [
      [152, 45],
      [235, 45],
      [235, 109],
      [172, 109],
      [155, 96],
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
      [124, 131],
      [140, 144],
      [144, 195],
      [55, 195],
    ],
    [
      [172, 131],
      [235, 131],
      [235, 195],
      [162, 195],
      [158, 144],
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

  return {
    id: 'urban_grid',
    name: '城市互联路网',
    shortName: '城市路网',
    description: '360×240m 真实比例尺城市路网：5 处主干道绿波红绿灯 + 双向四车道主干道（允许同向变道与并排排队）+ 中心逆时针双车道标准环岛（含实体中心岛）。全车共享统一非轨道算法栈。',
    worldWidth: W,
    worldHeight: H,
    cellSize: CELL_SIZE,
    defaultAgentCount: 22,
    maxAgentCount: 36,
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
    networkNodes,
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
  const northRoad = rectanglePolygon(60, 9, 12, 22, Math.PI * 0.5);
  const southRoad = rectanglePolygon(60, 71, 12, 22, Math.PI * 0.5);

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
  buildUrbanGridScenario,
  buildFiveWayScenario,
  buildStalledOvertakeScenario,
  buildBlindIntersectionScenario,
  buildPlazaChaosScenario,
];

export function createScenario(id = 'five_way') {
  switch (id) {
    case 'urban_grid':
      return buildUrbanGridScenario();
    case 'stalled_overtake':
      return buildStalledOvertakeScenario();
    case 'blind_intersection':
      return buildBlindIntersectionScenario();
    case 'plaza_chaos':
      return buildPlazaChaosScenario();
    case 'five_way':
    default:
      return buildFiveWayScenario();
  }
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
