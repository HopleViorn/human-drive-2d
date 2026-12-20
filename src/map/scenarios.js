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
  const W = 180;
  const H = 120;
  const H_SIDE_W = 11.4; // 2-lane side horizontal avenues (H0, H2)
  const H_MAIN_W = 15.2; // 4-lane Central Blvd (H1)
  const V_SIDE_W = 11.4; // 2-lane vertical streets (V0, V1, V3)
  const V_MAIN_W = 15.2; // 4-lane Mid-East Ave (V2)
  const DW = 11.4;       // 2-lane diagonal bypass

  // Skewed V1 helper: connects (72, -4) to (80, 124)
  const v1X = (y) => 72 + (8 * (y + 4)) / 128;

  // Road corridor polygons
  const roadPolygons = [
    // 3 horizontal avenues (H1 is 4-lane arterial)
    makeSegmentRoad(-4, 20, W + 4, 20, H_SIDE_W).polygon,
    makeSegmentRoad(-4, 60, W + 4, 60, H_MAIN_W).polygon,
    makeSegmentRoad(-4, 100, W + 4, 100, H_SIDE_W).polygon,
    // 4 vertical / skewed cross streets (V2 is 4-lane arterial)
    makeSegmentRoad(24, -4, 24, H + 4, V_SIDE_W).polygon,
    makeSegmentRoad(v1X(-4), -4, v1X(H + 4), H + 4, V_SIDE_W).polygon,
    makeSegmentRoad(124, -4, 124, H + 4, V_MAIN_W).polygon,
    makeSegmentRoad(160, -4, 160, H + 4, V_SIDE_W).polygon,
    // Diagonal bypass (124,60) -> (160,20)
    makeSegmentRoad(124, 60, 160, 20, DW).polygon,
  ];

  // Central octagonal plaza centered at (76, 60)
  const plazaAngles = [0, 45, 90, 135, 180, 225, 270, 315];
  const plazaPoly = makeRegularPolygon(76, 60, 14.2, plazaAngles);
  roadPolygons.push(plazaPoly);

  // ALL intersections are rail-free openZones (zero conflicting directional lane bias)
  const openZones = [plazaPoly];
  const intersections = [
    { x: 24, y: 20, w: 16.4, h: 16.4 },
    { x: v1X(20), y: 20, w: 16.4, h: 16.4 },
    { x: 124, y: 20, w: 19.6, h: 16.4 },
    { x: 160, y: 20, w: 16.4, h: 16.4 },
    { x: 24, y: 60, w: 16.4, h: 19.6 },
    { x: 124, y: 60, w: 20.0, h: 20.0 },
    { x: 160, y: 60, w: 16.4, h: 19.6 },
    { x: 24, y: 100, w: 16.4, h: 16.4 },
    { x: v1X(100), y: 100, w: 16.4, h: 16.4 },
    { x: 124, y: 100, w: 19.6, h: 16.4 },
    { x: 160, y: 100, w: 16.4, h: 16.4 },
  ];
  for (const it of intersections) {
    openZones.push(rectanglePolygon(it.x, it.y, it.w, it.h, 0));
  }

  // Gentle keep-right mounds at exact centers of 4-way intersections + central octagonal plaza roundabout mound
  const junctionCenters = [
    { x: 24, y: 20, radius: 2.5, cost: 8.0, flowMul: 1.4 },
    { x: 124, y: 20, radius: 2.5, cost: 8.0, flowMul: 1.4 },
    { x: 24, y: 60, radius: 2.5, cost: 8.0, flowMul: 1.4 },
    { x: 124, y: 60, radius: 2.5, cost: 8.0, flowMul: 1.4 },
    { x: 160, y: 60, radius: 2.5, cost: 8.0, flowMul: 1.4 },
    { x: 24, y: 100, radius: 2.5, cost: 8.0, flowMul: 1.4 },
    { x: 124, y: 100, radius: 2.5, cost: 8.0, flowMul: 1.4 },
    { x: 160, y: 100, radius: 2.5, cost: 8.0, flowMul: 1.4 },
    { x: 76, y: 60, radius: 4.2, cost: 11.0, flowMul: 1.9 },
  ];

  // Hybrid Signalized City: 5 major arterial intersections with green-wave offsets
  const trafficLights = [
    makeSignal(24, 60, H_MAIN_W * 0.5, V_SIDE_W * 0.5, 2, 1, 0.0, '西中十字'),
    makeSignal(124, 60, H_MAIN_W * 0.5, V_MAIN_W * 0.5, 2, 2, 5.0, '主干道枢纽'),
    makeSignal(160, 60, H_MAIN_W * 0.5, V_SIDE_W * 0.5, 2, 1, 0.8, '东中十字'),
    makeSignal(124, 20, H_SIDE_W * 0.5, V_MAIN_W * 0.5, 1, 2, 2.0, '北东二街口'),
    makeSignal(124, 100, H_SIDE_W * 0.5, V_MAIN_W * 0.5, 1, 2, 2.0, '南东二街口'),
  ];

  // Split lane metadata strictly between intersections (soft cost ONLY, never rails!)
  const lanes = [
    // H0 (y = 20, 2-lane)
    makeLaneSeg(0, 20, 15, 20, H_SIDE_W),
    makeLaneSeg(33, 20, 64, 20, H_SIDE_W),
    makeLaneSeg(83, 20, 113, 20, H_SIDE_W),
    makeLaneSeg(135, 20, 151, 20, H_SIDE_W),
    makeLaneSeg(169, 20, 180, 20, H_SIDE_W),
    // H1 (y = 60, 4-lane Central Blvd!)
    makeLaneSeg(0, 60, 15, 60, H_MAIN_W, true, 2),
    makeLaneSeg(33, 60, 61, 60, H_MAIN_W, true, 2),
    makeLaneSeg(91, 60, 113, 60, H_MAIN_W, true, 2),
    makeLaneSeg(135, 60, 151, 60, H_MAIN_W, true, 2),
    makeLaneSeg(169, 60, 180, 60, H_MAIN_W, true, 2),
    // H2 (y = 100, 2-lane)
    makeLaneSeg(0, 100, 15, 100, H_SIDE_W),
    makeLaneSeg(33, 100, 69, 100, H_SIDE_W),
    makeLaneSeg(88, 100, 113, 100, H_SIDE_W),
    makeLaneSeg(135, 100, 151, 100, H_SIDE_W),
    makeLaneSeg(169, 100, 180, 100, H_SIDE_W),
    // V0 (x = 24, 2-lane)
    makeLaneSeg(24, 0, 24, 11, V_SIDE_W),
    makeLaneSeg(24, 29, 24, 49, V_SIDE_W),
    makeLaneSeg(24, 71, 24, 91, V_SIDE_W),
    makeLaneSeg(24, 109, 24, 120, V_SIDE_W),
    // V1 (skewed, 2-lane)
    makeLaneSeg(v1X(0), 0, v1X(11), 11, V_SIDE_W),
    makeLaneSeg(v1X(29), 29, v1X(45), 45, V_SIDE_W),
    makeLaneSeg(v1X(75), 75, v1X(91), 91, V_SIDE_W),
    makeLaneSeg(v1X(109), 109, v1X(120), 120, V_SIDE_W),
    // V2 (x = 124, 4-lane Mid-East Ave!)
    makeLaneSeg(124, 0, 124, 11, V_MAIN_W, true, 2),
    makeLaneSeg(124, 29, 124, 49, V_MAIN_W, true, 2),
    makeLaneSeg(124, 71, 124, 91, V_MAIN_W, true, 2),
    makeLaneSeg(124, 109, 124, 120, V_MAIN_W, true, 2),
    // V3 (x = 160, 2-lane)
    makeLaneSeg(160, 0, 160, 11, V_SIDE_W),
    makeLaneSeg(160, 29, 160, 49, V_SIDE_W),
    makeLaneSeg(160, 71, 160, 91, V_SIDE_W),
    makeLaneSeg(160, 109, 160, 120, V_SIDE_W),
    // Diagonal link trimmed safely outside intersections
    makeLaneSeg(133.5, 49.4, 152.5, 28.3, DW),
  ];

  // City blocks inset >= 2.2m from all road curbs (including widened 4-lane H1 & V2)
  const buildings = [
    // Inner row N-M (y: 28.2 .. 50.0)
    [
      [32.2, 28.2],
      [65.5, 28.2],
      [66.5, 44.0],
      [60.8, 50.0],
      [32.2, 50.0],
    ],
    [
      [82.8, 28.2],
      [114.0, 28.2],
      [114.0, 50.0],
      [90.5, 50.0],
      [83.8, 44.0],
    ],
    // Triangular blocks flanking diagonal bypass
    [
      [134.0, 28.2],
      [140.2, 28.2],
      [134.0, 35.4],
    ],
    [
      [151.6, 42.5],
      [151.6, 50.0],
      [144.6, 50.0],
    ],
    // Inner row M-S (y: 70.0 .. 91.8)
    [
      [32.2, 70.0],
      [60.8, 70.0],
      [67.5, 76.0],
      [69.0, 91.8],
      [32.2, 91.8],
    ],
    [
      [90.5, 70.0],
      [114.0, 70.0],
      [114.0, 91.8],
      [85.2, 91.8],
      [84.2, 76.0],
    ],
    rectPolyFromBounds(134.0, 70.0, 151.6, 91.8),
    // Outer north strip (y: 2 .. 11.4)
    rectPolyFromBounds(2.0, 2.0, 15.6, 11.4),
    rectPolyFromBounds(32.2, 2.0, 63.8, 11.4),
    rectPolyFromBounds(82.0, 2.0, 114.0, 11.4),
    rectPolyFromBounds(134.0, 2.0, 151.5, 11.4),
    // Outer south strip (y: 108.6 .. 118)
    rectPolyFromBounds(2.0, 108.6, 15.6, 118.0),
    rectPolyFromBounds(32.2, 108.6, 69.5, 118.0),
    rectPolyFromBounds(88.5, 108.6, 114.0, 118.0),
    rectPolyFromBounds(134.0, 108.6, 151.5, 118.0),
    // Outer west & east strips
    rectPolyFromBounds(2.0, 28.2, 15.6, 50.0),
    rectPolyFromBounds(2.0, 70.0, 15.6, 91.8),
    rectPolyFromBounds(168.4, 28.2, 178.0, 50.0),
    rectPolyFromBounds(168.4, 70.0, 178.0, 91.8),
  ];

  // stall-net-1 blocks outer Eastbound lane on 4-lane H1 -> same-dir lane change!
  // stall-net-2 blocks Westbound lane on 2-lane H2 -> legal oncoming-lane borrow when clear!
  const stalledCars = [
    { id: 'stall-net-1', x: 47.0, y: 65.6, theta: 0, length: 4.5, width: 1.95 },
    { id: 'stall-net-2', x: 102.0, y: 97.1, theta: Math.PI, length: 4.5, width: 1.95 },
  ];

  const networkNodes = [
    { label: '西中入口(外)', x: 8, y: 65.6, theta: 0 },
    { label: '西北大道', x: 48, y: 17.2, theta: Math.PI },
    { label: '北中大道', x: 99, y: 22.8, theta: 0 },
    { label: '东北出口', x: 172, y: 22.8, theta: 0 },
    { label: '东中出口(内)', x: 172, y: 58.1, theta: Math.PI },
    { label: '东南出口', x: 172, y: 97.2, theta: Math.PI },
    { label: '西南出口', x: 8, y: 97.2, theta: Math.PI },
    { label: '西北出口', x: 8, y: 22.8, theta: 0 },
    { label: '西街北', x: 21.2, y: 40, theta: Math.PI * 0.5 },
    { label: '西街南', x: 26.8, y: 80, theta: -Math.PI * 0.5 },
    { label: '中街北', x: v1X(38) - 2.8, y: 38, theta: Math.atan2(128, 8) },
    { label: '中街南', x: v1X(82) + 2.8, y: 82, theta: Math.atan2(-128, -8) },
    { label: '东二街北(内)', x: 122.1, y: 40, theta: Math.PI * 0.5 },
    { label: '东二街南(外)', x: 129.6, y: 80, theta: -Math.PI * 0.5 },
    { label: '东环南', x: 157.2, y: 80, theta: Math.PI * 0.5 },
    { label: '南中段', x: 50, y: 102.8, theta: 0 },
    { label: '中东大道(外)', x: 103, y: 54.4, theta: Math.PI },
    { label: '北东短街', x: 142, y: 17.2, theta: Math.PI },
  ];

  const entryPortals = [
    // H0 (y = 20, 2-lane)
    { label: '西上入口', x: 7, y: 22.85, theta: 0 },
    { label: '东上入口', x: 173, y: 17.15, theta: Math.PI },
    // H1 (y = 60, 4-lane)
    { label: '西中入口(外)', x: 7, y: 65.7, theta: 0 },
    { label: '西中入口(内)', x: 7, y: 61.9, theta: 0 },
    { label: '东中入口(外)', x: 173, y: 54.3, theta: Math.PI },
    { label: '东中入口(内)', x: 173, y: 58.1, theta: Math.PI },
    // H2 (y = 100, 2-lane)
    { label: '西下入口', x: 7, y: 102.85, theta: 0 },
    { label: '东下入口', x: 173, y: 97.15, theta: Math.PI },
    // V0 (x = 24, 2-lane)
    { label: '北西入口', x: 21.15, y: 6, theta: Math.PI * 0.5 },
    { label: '南西入口', x: 26.85, y: 114, theta: -Math.PI * 0.5 },
    // V1 (skewed, 2-lane)
    { label: '北中入口', x: v1X(6) - 2.85, y: 6, theta: Math.atan2(128, 8) },
    { label: '南中入口', x: v1X(114) + 2.85, y: 114, theta: Math.atan2(-128, -8) },
    // V2 (x = 124, 4-lane)
    { label: '北东二入口(外)', x: 118.3, y: 6, theta: Math.PI * 0.5 },
    { label: '北东二入口(内)', x: 122.1, y: 6, theta: Math.PI * 0.5 },
    { label: '南东二入口(内)', x: 125.9, y: 114, theta: -Math.PI * 0.5 },
    { label: '南东二入口(外)', x: 129.7, y: 114, theta: -Math.PI * 0.5 },
    // V3 (x = 160, 2-lane)
    { label: '北东环入口', x: 157.15, y: 6, theta: Math.PI * 0.5 },
    { label: '南东环入口', x: 162.85, y: 114, theta: -Math.PI * 0.5 },
  ];

  const exitPortals = [
    // H0
    { label: '东上出口', x: 173, y: 22.85, theta: 0 },
    { label: '西上出口', x: 7, y: 17.15, theta: Math.PI },
    // H1 (centered per outbound half-road so both inner & outer lanes reach cleanly)
    { label: '东中出口', x: 173, y: 63.8, theta: 0 },
    { label: '西中出口', x: 7, y: 56.2, theta: Math.PI },
    // H2
    { label: '东下出口', x: 173, y: 102.85, theta: 0 },
    { label: '西下出口', x: 7, y: 97.15, theta: Math.PI },
    // V0
    { label: '南西出口', x: 21.15, y: 114, theta: Math.PI * 0.5 },
    { label: '北西出口', x: 26.85, y: 6, theta: -Math.PI * 0.5 },
    // V1
    { label: '南中出口', x: v1X(114) - 2.85, y: 114, theta: Math.atan2(128, 8) },
    { label: '北中出口', x: v1X(6) + 2.85, y: 6, theta: Math.atan2(-128, -8) },
    // V2 (centered per outbound half-road)
    { label: '南东二出口', x: 120.2, y: 114, theta: Math.PI * 0.5 },
    { label: '北东二出口', x: 127.8, y: 6, theta: -Math.PI * 0.5 },
    // V3
    { label: '南东环出口', x: 157.15, y: 114, theta: Math.PI * 0.5 },
    { label: '北东环出口', x: 162.85, y: 6, theta: -Math.PI * 0.5 },
  ];

  const interiorSpawns = [
    // H0
    { label: 'H0西东行', x: 48, y: 22.85, theta: 0 },
    { label: 'H0中东行', x: 98, y: 22.85, theta: 0 },
    { label: 'H0中西行', x: 98, y: 17.15, theta: Math.PI },
    { label: 'H0西西行', x: 48, y: 17.15, theta: Math.PI },
    // H1 (avoiding stall-net-1 at (47,65.6) and egoStart at (10,65.6))
    { label: 'H1西西行', x: 48, y: 54.3, theta: Math.PI },
    { label: 'H1中东行', x: 102, y: 65.7, theta: 0 },
    { label: 'H1中西行', x: 102, y: 54.3, theta: Math.PI },
    { label: 'H1东东行', x: 142, y: 61.9, theta: 0 },
    // H2 (avoiding stall-net-2 at (102,97.1))
    { label: 'H2西东行', x: 50, y: 102.85, theta: 0 },
    { label: 'H2西西行', x: 50, y: 97.15, theta: Math.PI },
    { label: 'H2东东行', x: 142, y: 102.85, theta: 0 },
    // V0
    { label: 'V0北南行', x: 21.15, y: 40, theta: Math.PI * 0.5 },
    { label: 'V0南北行', x: 26.85, y: 80, theta: -Math.PI * 0.5 },
    // V1
    { label: 'V1北南行', x: v1X(38) - 2.85, y: 38, theta: Math.atan2(128, 8) },
    // V2
    { label: 'V2北南行', x: 118.3, y: 40, theta: Math.PI * 0.5 },
    { label: 'V2南北行', x: 129.7, y: 80, theta: -Math.PI * 0.5 },
    // V3
    { label: 'V3南南行', x: 157.15, y: 80, theta: Math.PI * 0.5 },
    { label: 'V3北北行', x: 162.85, y: 40, theta: -Math.PI * 0.5 },
  ];

  // Interior forward-looping checkpoints for Ego autoRotateGoal (avoids dead-end U-turns)
  const exitPoints = [
    { label: '东北大道前', x: 146, y: 22.85, theta: 0 },
    { label: '东环南下段', x: 157.15, y: 84, theta: Math.PI * 0.5 },
    { label: '南中段西行', x: 46, y: 97.15, theta: Math.PI },
    { label: '西街北上段', x: 26.85, y: 36, theta: -Math.PI * 0.5 },
    { label: '中东大道东', x: 105, y: 65.7, theta: 0 },
    { label: '北中大道西', x: 98, y: 17.15, theta: Math.PI },
    { label: '东二街南下', x: 118.3, y: 84, theta: Math.PI * 0.5 },
    { label: '中大道西行', x: 46, y: 54.3, theta: Math.PI },
  ];

  const egoStart = { x: 10, y: 65.6, theta: 0 };
  const goal = { x: 146, y: 22.85, radius: 5.0 };

  return {
    id: 'urban_grid',
    name: '城市互联路网',
    shortName: '城市路网',
    description: '180×120m 混合控灯路网：5 处主干道十字红绿灯绿波 + 双向四车道主干道（允许同向变道）+ 无灯中心八角广场与斜交口。有向流场引导严格靠右与左转大弯，遇故障车自动破例借道。',
    worldWidth: W,
    worldHeight: H,
    cellSize: CELL_SIZE,
    defaultAgentCount: 16,
    maxAgentCount: 28,
    roadPolygons,
    openZones,
    junctionCenters,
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
