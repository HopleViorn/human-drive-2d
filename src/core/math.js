export function clamp(v, min, max) {
  return v < min ? min : v > max ? max : v;
}

export function lerp(a, b, t) {
  return a + (b - a) * t;
}

export function wrapAngle(rad) {
  let a = rad;
  while (a > Math.PI) a -= Math.PI * 2;
  while (a < -Math.PI) a += Math.PI * 2;
  return a;
}

export function angleDiff(target, source) {
  return wrapAngle(target - source);
}

export function hypot2(dx, dy) {
  return Math.hypot(dx, dy);
}

export function distSq(ax, ay, bx, by) {
  const dx = ax - bx;
  const dy = ay - by;
  return dx * dx + dy * dy;
}

export function dot(ax, ay, bx, by) {
  return ax * bx + ay * by;
}

export function pointToSegmentDist(px, py, x1, y1, x2, y2) {
  const dx = x2 - x1;
  const dy = y2 - y1;
  const lenSq = dx * dx + dy * dy;
  if (lenSq < 1e-12) return Math.hypot(px - x1, py - y1);
  const t = clamp(((px - x1) * dx + (py - y1) * dy) / lenSq, 0, 1);
  const cx = x1 + t * dx;
  const cy = y1 + t * dy;
  return Math.hypot(px - cx, py - cy);
}

function orient2d(ax, ay, bx, by, cx, cy) {
  return (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);
}

function onSegment2d(ax, ay, bx, by, px, py) {
  return (
    px >= Math.min(ax, bx) - 1e-9 &&
    px <= Math.max(ax, bx) + 1e-9 &&
    py >= Math.min(ay, by) - 1e-9 &&
    py <= Math.max(ay, by) + 1e-9
  );
}

export function segmentsIntersect(ax, ay, bx, by, cx, cy, dx, dy) {
  if (
    Math.max(ax, bx) < Math.min(cx, dx) - 1e-9 ||
    Math.max(cx, dx) < Math.min(ax, bx) - 1e-9 ||
    Math.max(ay, by) < Math.min(cy, dy) - 1e-9 ||
    Math.max(cy, dy) < Math.min(ay, by) - 1e-9
  ) {
    return false;
  }
  const o1 = orient2d(ax, ay, bx, by, cx, cy);
  const o2 = orient2d(ax, ay, bx, by, dx, dy);
  const o3 = orient2d(cx, cy, dx, dy, ax, ay);
  const o4 = orient2d(cx, cy, dx, dy, bx, by);
  const eps = 1e-9;

  if (((o1 > eps && o2 < -eps) || (o1 < -eps && o2 > eps)) && ((o3 > eps && o4 < -eps) || (o3 < -eps && o4 > eps))) {
    return true;
  }
  if (Math.abs(o1) <= eps && onSegment2d(ax, ay, bx, by, cx, cy)) return true;
  if (Math.abs(o2) <= eps && onSegment2d(ax, ay, bx, by, dx, dy)) return true;
  if (Math.abs(o3) <= eps && onSegment2d(cx, cy, dx, dy, ax, ay)) return true;
  if (Math.abs(o4) <= eps && onSegment2d(cx, cy, dx, dy, bx, by)) return true;
  return false;
}

export function pointInPolygon(px, py, polygon) {
  let inside = false;
  for (let i = 0, j = polygon.length - 1; i < polygon.length; j = i++) {
    const xi = polygon[i][0];
    const yi = polygon[i][1];
    const xj = polygon[j][0];
    const yj = polygon[j][1];
    const intersect =
      yi > py !== yj > py && px < ((xj - xi) * (py - yi)) / (yj - yi + 1e-12) + xi;
    if (intersect) inside = !inside;
  }
  return inside;
}

export function raySegmentIntersect(ox, oy, dx, dy, x1, y1, x2, y2) {
  const sx = x2 - x1;
  const sy = y2 - y1;
  const denom = dx * sy - dy * sx;
  if (Math.abs(denom) < 1e-9) return Infinity;
  const qpx = x1 - ox;
  const qpy = y1 - oy;
  const t = (qpx * sy - qpy * sx) / denom;
  const u = (qpx * dy - qpy * dx) / denom;
  if (t >= 0 && u >= 0 && u <= 1) return t;
  return Infinity;
}

export function createRng(seed = 1337) {
  let a = seed >>> 0;
  function rng() {
    a |= 0;
    a = (a + 0x6d2b79f5) | 0;
    let t = Math.imul(a ^ (a >>> 15), 1 | a);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  }
  rng.getState = () => a >>> 0;
  return rng;
}

export function randn(rng) {
  let u = 0;
  let v = 0;
  while (u < 1e-7) u = rng();
  v = rng();
  return Math.sqrt(-2.0 * Math.log(u)) * Math.cos(2.0 * Math.PI * v);
}

export function getObbCorners(box) {
  const cos = Math.cos(box.theta);
  const sin = Math.sin(box.theta);
  const hl = box.length * 0.5;
  const hw = box.width * 0.5;
  // Right-hand normal in y-down coords: (-sin, cos)
  const fx = cos * hl;
  const fy = sin * hl;
  const rx = -sin * hw;
  const ry = cos * hw;
  return [
    [box.x + fx + rx, box.y + fy + ry],
    [box.x + fx - rx, box.y + fy - ry],
    [box.x - fx - rx, box.y - fy - ry],
    [box.x - fx + rx, box.y - fy + ry],
  ];
}

export function getObbAxes(box) {
  const cos = Math.cos(box.theta);
  const sin = Math.sin(box.theta);
  return [
    [cos, sin],
    [-sin, cos],
  ];
}

export function obbIntersect(a, b, padding = 0) {
  const ac = Math.cos(a.theta);
  const as = Math.sin(a.theta);
  const bc = Math.cos(b.theta);
  const bs = Math.sin(b.theta);
  const dx = b.x - a.x;
  const dy = b.y - a.y;
  const al = a.length * 0.5 + Math.max(0, padding);
  const aw = a.width * 0.5 + Math.max(0, padding);
  const bl = b.length * 0.5;
  const bw = b.width * 0.5;
  const c = Math.abs(ac * bc + as * bs);
  const s = Math.abs(ac * bs - as * bc);
  return Math.abs(dx * ac + dy * as) <= al + bl * c + bw * s &&
    Math.abs(dy * ac - dx * as) <= aw + bl * s + bw * c &&
    Math.abs(dx * bc + dy * bs) <= bl + al * c + aw * s &&
    Math.abs(dy * bc - dx * bs) <= bw + al * s + aw * c;
}

export function twoCircleMinDist(a, b, offset = 1.15, radius = 1.0) {
  const ca = Math.cos(a.theta);
  const sa = Math.sin(a.theta);
  const cb = Math.cos(b.theta);
  const sb = Math.sin(b.theta);
  const aOff = a.circleOffset !== undefined ? a.circleOffset : offset;
  const aRad = a.circleRadius !== undefined ? a.circleRadius : radius;
  const bOff = b.circleOffset !== undefined ? b.circleOffset : offset;
  const bRad = b.circleRadius !== undefined ? b.circleRadius : radius;

  const ax1 = a.x + ca * aOff;
  const ay1 = a.y + sa * aOff;
  const ax2 = a.x - ca * aOff;
  const ay2 = a.y - sa * aOff;

  const bx1 = b.x + cb * bOff;
  const by1 = b.y + sb * bOff;
  const bx2 = b.x - cb * bOff;
  const by2 = b.y - sb * bOff;

  const d1 = distSq(ax1, ay1, bx1, by1);
  const d2 = distSq(ax1, ay1, bx2, by2);
  const d3 = distSq(ax2, ay2, bx1, by1);
  const d4 = distSq(ax2, ay2, bx2, by2);
  const minCenterDist = Math.sqrt(Math.min(d1, d2, d3, d4));
  return minCenterDist - (aRad + bRad);
}

export function obbCircleIntersect(box, cx, cy, radius) {
  const cos = Math.cos(box.theta);
  const sin = Math.sin(box.theta);
  const dx = cx - box.x;
  const dy = cy - box.y;
  const lx = dx * cos + dy * sin;
  const ly = -dx * sin + dy * cos;
  const hl = box.length * 0.5;
  const hw = box.width * 0.5;
  const clampedX = clamp(lx, -hl, hl);
  const clampedY = clamp(ly, -hw, hw);
  const ex = lx - clampedX;
  const ey = ly - clampedY;
  return ex * ex + ey * ey <= radius * radius;
}

export const MAX_VEHICLE_CIRCLES = 6;

export function getHitchPoint(veh, out = {}) {
  const p = veh.vehicleParams;
  if (!p?.trailer || veh.hasTrailer === false) return null;
  out.x = veh.x + p.hitchOffset * Math.cos(veh.theta);
  out.y = veh.y + p.hitchOffset * Math.sin(veh.theta);
  return out;
}

export function getTrailerPose(veh, out = {}) {
  if (!getHitchPoint(veh, out)) return null;
  const p = veh.vehicleParams;
  const theta = veh.trailerTheta ?? veh.theta;
  out.x -= p.trailerCenterOffset * Math.cos(theta);
  out.y -= p.trailerCenterOffset * Math.sin(theta);
  out.theta = theta;
  out.length = p.trailer.length;
  out.width = p.trailer.width;
  return out;
}

export function getVehicleObbParts(veh, out = []) {
  out[0] = veh;
  const trailer = getTrailerPose(veh, out[1]);
  if (trailer) out[1] = trailer;
  out.length = trailer ? 2 : 1;
  return out;
}

export function getVehicleEnvelopeRadius(veh) {
  const length = veh.length ?? 4.4;
  const width = veh.width ?? 1.9;
  const hw = width * 0.5;
  const hl = length * 0.5;
  const radius = Math.sqrt(hw * hw + hl * hl);
  const p = veh.vehicleParams;
  if (!p?.trailer || veh.hasTrailer === false) return radius;
  const reach = p.trailerCenterOffset + p.trailer.length * 0.5;
  return Math.max(radius, Math.abs(p.hitchOffset) + Math.sqrt(reach * reach + (p.trailer.width * 0.5) ** 2));
}

const trailerA = {};
const trailerB = {};

export function vehicleObbIntersect(a, b, padding = 0) {
  if (obbIntersect(a, b, padding)) return true;
  const at = getTrailerPose(a, trailerA);
  const bt = getTrailerPose(b, trailerB);
  return Boolean(
    (at && obbIntersect(at, b, padding)) || (bt && obbIntersect(a, bt, padding)) ||
    (at && bt && obbIntersect(at, bt, padding))
  );
}

export function vehicleObbCircleIntersect(v, cx, cy, r) {
  if (obbCircleIntersect(v, cx, cy, r)) return true;
  const trailer = getTrailerPose(v, trailerA);
  return trailer !== null && obbCircleIntersect(trailer, cx, cy, r);
}

export function getVehicleProjection(veh, axisX, axisY, out = {}) {
  const center = veh.x * axisX + veh.y * axisY;
  const c = Math.cos(veh.theta);
  const s = Math.sin(veh.theta);
  const extent = Math.abs(c * axisX + s * axisY) * (veh.length ?? 4.4) * 0.5 +
    Math.abs(c * axisY - s * axisX) * (veh.width ?? 1.9) * 0.5;
  out.min = center - extent;
  out.max = center + extent;
  const trailer = getTrailerPose(veh, trailerA);
  if (trailer) {
    const tc = Math.cos(trailer.theta);
    const ts = Math.sin(trailer.theta);
    const mid = trailer.x * axisX + trailer.y * axisY;
    const span = Math.abs(tc * axisX + ts * axisY) * trailer.length * 0.5 +
      Math.abs(tc * axisY - ts * axisX) * trailer.width * 0.5;
    out.min = Math.min(out.min, mid - span);
    out.max = Math.max(out.max, mid + span);
  }
  return out;
}

function writeBodyCircles(out, start, x, y, cos, sin, count, offset, radius) {
  for (let i = 0; i < count; i++) {
    const longitudinal = count === 1 ? 0 : offset * (1 - 2 * i / (count - 1));
    const j = (start + i) * 3;
    out[j] = x + cos * longitudinal;
    out[j + 1] = y + sin * longitudinal;
    out[j + 2] = radius;
  }
}

export function writeVehicleCircles(veh, out, cos = Math.cos(veh.theta), sin = Math.sin(veh.theta), x = veh.x, y = veh.y, heading = veh.theta) {
  const p = veh.vehicleParams ?? veh;
  const trailer = veh.hasTrailer === false ? null : (p.trailer ?? veh.trailerSpec);
  const trailerCount = trailer ? (trailer.circleCount ?? 1) : 0;
  const count = veh.bodyCircleCount ?? p.bodyCircleCount ?? (veh.circleCount != null ? veh.circleCount - trailerCount : veh.isPedestrian ? 1 : 2);
  writeBodyCircles(out, 0, x, y, cos, sin, count,
    veh.circleOffset ?? p.circleOffset ?? 1.15, veh.circleRadius ?? p.circleRadius ?? 1);
  if (!trailer) return count;
  const theta = veh.trailerTheta ?? heading;
  const tc = Math.cos(theta);
  const ts = Math.sin(theta);
  writeBodyCircles(out, count,
    x + (p.hitchOffset ?? 0) * cos - (p.trailerCenterOffset ?? 0) * tc,
    y + (p.hitchOffset ?? 0) * sin - (p.trailerCenterOffset ?? 0) * ts,
    tc, ts, trailerCount, trailer.circleOffset ?? 1.15, trailer.circleRadius ?? 1);
  return count + trailerCount;
}

export function circleSetsMinDist(a, countA, b, countB) {
  let min = Infinity;
  for (let i = 0; i < countA * 3; i += 3) {
    for (let j = 0; j < countB * 3; j += 3) {
      const d = Math.sqrt(distSq(a[i], a[i + 1], b[j], b[j + 1])) - a[i + 2] - b[j + 2];
      if (d < min) min = d;
    }
  }
  return min;
}

const circlesA = new Float64Array(MAX_VEHICLE_CIRCLES * 3);
const circlesB = new Float64Array(MAX_VEHICLE_CIRCLES * 3);

export function vehicleCircleMinDist(a, b, aBuf = circlesA, bBuf = circlesB) {
  return circleSetsMinDist(aBuf, writeVehicleCircles(a, aBuf), bBuf, writeVehicleCircles(b, bBuf));
}

function sampleWallEdge(costmap, x, y, level) {
  const distance = costmap.sampleWallDist(x, y, level);
  return distance < (costmap.cellSize ?? 1.25) && !costmap.isWalkableWorld(x, y, level) ? -0.2 : distance;
}

export function sampleBodyWallClearance(costmap, x, y, cos, sin, halfLength, halfWidth, level, center = costmap.sampleWallDist(x, y, level)) {
  const reach = Math.hypot(halfLength, halfWidth);
  if (center > reach + 1.1) return center - reach;
  const fx = cos * halfLength;
  const fy = sin * halfLength;
  const sx = -sin * halfWidth;
  const sy = cos * halfWidth;
  return Math.min(center,
    sampleWallEdge(costmap, x + fx + sx, y + fy + sy, level),
    sampleWallEdge(costmap, x + fx - sx, y + fy - sy, level),
    sampleWallEdge(costmap, x - fx + sx, y - fy + sy, level),
    sampleWallEdge(costmap, x - fx - sx, y - fy - sy, level),
    sampleWallEdge(costmap, x + sx, y + sy, level),
    sampleWallEdge(costmap, x - sx, y - sy, level));
}

function bodyTouchesWall(box, costmap, level) {
  const cos = Math.cos(box.theta);
  const sin = Math.sin(box.theta);
  const hw = box.width * 0.5;
  const hl = box.length * 0.5;
  const sx = -sin * hw;
  const sy = cos * hw;
  for (let i = -1; i <= 1; i++) {
    const x = box.x + cos * hl * i;
    const y = box.y + sin * hl * i;
    if (!costmap.isWalkableWorld(x + sx, y + sy, level) || !costmap.isWalkableWorld(x - sx, y - sy, level)) return true;
  }
  return false;
}

export function vehicleTouchesWall(veh, costmap, level = veh.level || 0) {
  if (costmap.sampleWallDist(veh.x, veh.y, level) < 0.55) return true;
  if ((veh.vehicleTypeId || 0) === 0 && !veh.hasTrailer) return false;
  if (bodyTouchesWall(veh, costmap, level)) return true;
  const trailer = getTrailerPose(veh, trailerA);
  return trailer !== null && bodyTouchesWall(trailer, costmap, level);
}

export function rectanglePolygon(cx, cy, length, width, theta = 0) {
  return getObbCorners({ x: cx, y: cy, length, width, theta });
}

export function polygonEdges(polygon) {
  const edges = [];
  for (let i = 0; i < polygon.length; i++) {
    const a = polygon[i];
    const b = polygon[(i + 1) % polygon.length];
    edges.push([a[0], a[1], b[0], b[1]]);
  }
  return edges;
}
