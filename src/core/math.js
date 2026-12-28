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
  const pa = padding > 0 ? { ...a, length: a.length + padding * 2, width: a.width + padding * 2 } : a;
  const ca = getObbCorners(pa);
  const cb = getObbCorners(b);
  const axes = [...getObbAxes(pa), ...getObbAxes(b)];

  for (let i = 0; i < axes.length; i++) {
    const ax = axes[i][0];
    const ay = axes[i][1];
    let minA = Infinity;
    let maxA = -Infinity;
    for (let j = 0; j < 4; j++) {
      const p = ca[j][0] * ax + ca[j][1] * ay;
      if (p < minA) minA = p;
      if (p > maxA) maxA = p;
    }
    let minB = Infinity;
    let maxB = -Infinity;
    for (let j = 0; j < 4; j++) {
      const p = cb[j][0] * ax + cb[j][1] * ay;
      if (p < minB) minB = p;
      if (p > maxB) maxB = p;
    }
    if (maxA < minB || maxB < minA) return false;
  }
  return true;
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
