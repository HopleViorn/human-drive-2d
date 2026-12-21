import { clamp } from '../core/math.js';

const GUIDE_SAMPLES = 13;

function buildPolylinePoints(rawPts) {
  const cumS = new Float32Array(rawPts.length);
  for (let i = 1; i < rawPts.length; i++) {
    cumS[i] = cumS[i - 1] + Math.hypot(rawPts[i][0] - rawPts[i - 1][0], rawPts[i][1] - rawPts[i - 1][1]);
  }
  const totalLen = cumS[rawPts.length - 1];
  const points = new Array(GUIDE_SAMPLES);

  if (totalLen < 1e-4) {
    for (let i = 0; i < GUIDE_SAMPLES; i++) {
      points[i] = { x: rawPts[0][0], y: rawPts[0][1], tx: 1, ty: 0, s: 0 };
    }
    return { points, totalLen: 0 };
  }

  let seg = 0;
  for (let i = 0; i < GUIDE_SAMPLES; i++) {
    const targetS = (totalLen * i) / (GUIDE_SAMPLES - 1);
    while (seg < rawPts.length - 2 && cumS[seg + 1] < targetS) {
      seg++;
    }
    const s0 = cumS[seg];
    const s1 = cumS[seg + 1];
    const t = s1 > s0 ? clamp((targetS - s0) / (s1 - s0), 0, 1) : 0;
    const x = rawPts[seg][0] + (rawPts[seg + 1][0] - rawPts[seg][0]) * t;
    const y = rawPts[seg][1] + (rawPts[seg + 1][1] - rawPts[seg][1]) * t;
    points[i] = { x, y, tx: 1, ty: 0, s: targetS };
  }

  for (let i = 0; i < GUIDE_SAMPLES; i++) {
    const a = points[Math.max(0, i - 1)];
    const b = points[Math.min(GUIDE_SAMPLES - 1, i + 1)];
    const dx = b.x - a.x;
    const dy = b.y - a.y;
    const len = Math.hypot(dx, dy) || 1;
    points[i].tx = dx / len;
    points[i].ty = dy / len;
  }

  return { points, totalLen };
}

export function buildJunctionTurnGuide(junction, inLeg, outLeg, laneSlot = 0) {
  const jx = junction.x;
  const jy = junction.y;
  const boxRadius = junction.boxRadius || 10.0;

  // Incoming travel direction points toward the junction center; outgoing points away
  const inDirX = -inLeg.dirX;
  const inDirY = -inLeg.dirY;
  const outDirX = outLeg.dirX;
  const outDirY = outLeg.dirY;

  // Right-hand normals in y-down screen coordinates: (-dy, dx)
  const rInX = -inDirY;
  const rInY = inDirX;
  const rOutX = -outDirY;
  const rOutY = outDirX;

  const cross = inDirX * outDirY - inDirY * outDirX;
  const dot = inDirX * outDirX + inDirY * outDirY;
  const turnType = dot > 0.82 ? 'straight' : cross < 0 ? 'left' : 'right';

  const pickOff = (leg, slot) => {
    if ((leg.lanesPerDir || 1) >= 2) {
      return leg.halfRoad * (slot === 0 ? 0.28 : 0.72);
    }
    return leg.halfRoad * 0.5;
  };

  let inOff;
  let outOff;
  if (turnType === 'left') {
    inOff = (inLeg.lanesPerDir || 1) >= 2 ? inLeg.halfRoad * 0.38 : inLeg.halfRoad * 0.5;
    outOff = (outLeg.lanesPerDir || 1) >= 2 ? outLeg.halfRoad * 0.38 : outLeg.halfRoad * 0.5;
  } else if (turnType === 'right') {
    inOff = pickOff(inLeg, 1);
    outOff = pickOff(outLeg, 1);
  } else {
    const s = laneSlot === 1 ? 1 : 0;
    inOff = (inLeg.lanesPerDir || 1) >= 2 ? inLeg.halfRoad * (s === 0 ? 0.25 : 0.75) : inLeg.halfRoad * 0.5;
    outOff = (outLeg.lanesPerDir || 1) >= 2 ? outLeg.halfRoad * (s === 0 ? 0.25 : 0.75) : outLeg.halfRoad * 0.5;
  }

  const pInX = jx + inLeg.dirX * inLeg.mouthDist + rInX * inOff;
  const pInY = jy + inLeg.dirY * inLeg.mouthDist + rInY * inOff;
  const pOutX = jx + outLeg.dirX * outLeg.mouthDist + rOutX * outOff;
  const pOutY = jy + outLeg.dirY * outLeg.mouthDist + rOutY * outOff;

  if (turnType === 'straight') {
    const raw = [];
    for (let i = 0; i < GUIDE_SAMPLES; i++) {
      const t = i / (GUIDE_SAMPLES - 1);
      raw.push([pInX + (pOutX - pInX) * t, pInY + (pOutY - pInY) * t]);
    }
    const built = buildPolylinePoints(raw);
    return {
      points: built.points,
      totalLen: built.totalLen,
      junctionX: jx,
      junctionY: jy,
      boxRadius,
      turnType,
      laneSlot: laneSlot === 1 ? 1 : 0,
    };
  }

  // Solve 2x2 intersection: P_in + s * inDir = P_out - u * outDir
  const det = -(inDirX * outDirY - inDirY * outDirX);
  const dx = pOutX - pInX;
  const dy = pOutY - pInY;
  const ext = turnType === 'right' ? 2.2 : 0.0;
  const raw = [];

  if (Math.abs(det) < 0.15) {
    // Fallback quadratic Bezier
    const mx = (pInX + pOutX) * 0.5 + inDirX * 2.5 - outDirX * 2.5;
    const my = (pInY + pOutY) * 0.5 + inDirY * 2.5 - outDirY * 2.5;
    for (let i = 0; i < GUIDE_SAMPLES; i++) {
      const t = i / (GUIDE_SAMPLES - 1);
      const it = 1 - t;
      raw.push([
        it * it * pInX + 2 * it * t * mx + t * t * pOutX,
        it * it * pInY + 2 * it * t * my + t * t * pOutY,
      ]);
    }
  } else {
    const sLine = (dx * -outDirY - dy * -outDirX) / det;
    const cx = pInX + sLine * inDirX;
    const cy = pInY + sLine * inDirY;
    const dIn = (cx - pInX) * inDirX + (cy - pInY) * inDirY;
    const dOut = (pOutX - cx) * outDirX + (pOutY - cy) * outDirY;

    if (dIn <= 1.0 || dOut <= 1.0) {
      for (let i = 0; i < GUIDE_SAMPLES; i++) {
        const t = i / (GUIDE_SAMPLES - 1);
        const it = 1 - t;
        raw.push([
          it * it * pInX + 2 * it * t * cx + t * t * pOutX,
          it * it * pInY + 2 * it * t * cy + t * t * pOutY,
        ]);
      }
    } else {
      const turnAng = Math.acos(clamp(dot, -1, 1));
      const tanHalf = Math.tan(turnAng * 0.5);
      let dFillet;
      if (turnType === 'left') {
        const rTarget = Math.max(inLeg.halfRoad, outLeg.halfRoad) >= 7.0 ? 6.6 : 6.4;
        dFillet = clamp(rTarget * tanHalf, 3.0, Math.min(dIn - 0.6, dOut - 0.6, 7.2));
      } else {
        const rTarget = 5.4;
        dFillet = clamp(rTarget * tanHalf, 2.5, Math.min(dIn + ext - 0.4, dOut + ext - 0.4, 6.4));
      }

      const startX = pInX - inDirX * ext;
      const startY = pInY - inDirY * ext;
      const endX = pOutX + outDirX * ext;
      const endY = pOutY + outDirY * ext;

      const t1X = cx - inDirX * dFillet;
      const t1Y = cy - inDirY * dFillet;
      const t2X = cx + outDirX * dFillet;
      const t2Y = cy + outDirY * dFillet;

      const radius = dFillet / Math.max(1e-4, tanHalf);
      // Normal pointing from T1 toward arc center (left for left turn, right for right turn)
      const sideSign = turnType === 'left' ? -1 : 1;
      const nX = -inDirY * sideSign;
      const nY = inDirX * sideSign;
      const ox = t1X + nX * radius;
      const oy = t1Y + nY * radius;

      const aStart = Math.atan2(t1Y - oy, t1X - ox);
      const aSweep = turnAng * sideSign;

      if (Math.hypot(t1X - startX, t1Y - startY) > 0.2) {
        raw.push([startX, startY]);
      }
      const arcSteps = 16;
      for (let i = 0; i <= arcSteps; i++) {
        const ang = aStart + (aSweep * i) / arcSteps;
        raw.push([ox + Math.cos(ang) * radius, oy + Math.sin(ang) * radius]);
      }
      if (Math.hypot(endX - t2X, endY - t2Y) > 0.2) {
        raw.push([endX, endY]);
      }
    }
  }

  const built = buildPolylinePoints(raw);
  return {
    points: built.points,
    totalLen: built.totalLen,
    junctionX: jx,
    junctionY: jy,
    boxRadius,
    turnType,
    laneSlot: turnType === 'left' ? 0 : turnType === 'right' ? 1 : laneSlot === 1 ? 1 : 0,
  };
}

export function queryTurnGuide(guide, x, y, out) {
  const pts = guide.points;
  let bestD2 = Infinity;
  let bestTx = 1;
  let bestTy = 0;
  let bestS = 0;

  for (let i = 0; i < pts.length - 1; i++) {
    const a = pts[i];
    const b = pts[i + 1];
    const vx = b.x - a.x;
    const vy = b.y - a.y;
    const lenSq = vx * vx + vy * vy;
    const t = lenSq > 1e-8 ? clamp(((x - a.x) * vx + (y - a.y) * vy) / lenSq, 0, 1) : 0;
    const px = a.x + vx * t;
    const py = a.y + vy * t;
    const dx = x - px;
    const dy = y - py;
    const d2 = dx * dx + dy * dy;
    if (d2 < bestD2) {
      bestD2 = d2;
      const len = Math.sqrt(lenSq) || 1;
      bestTx = vx / len;
      bestTy = vy / len;
      bestS = a.s + (b.s - a.s) * t;
    }
  }

  out.distSq = bestD2;
  out.dist = Math.sqrt(bestD2);
  out.tx = bestTx;
  out.ty = bestTy;
  out.s = bestS;
  return out;
}

export function sampleTurnGuideAtS(guide, sTarget, out) {
  const pts = guide.points;
  const s = clamp(sTarget, 0, guide.totalLen);
  for (let i = 0; i < pts.length - 1; i++) {
    const a = pts[i];
    const b = pts[i + 1];
    if (s <= b.s || i === pts.length - 2) {
      const span = b.s - a.s;
      const t = span > 1e-6 ? clamp((s - a.s) / span, 0, 1) : 0;
      out.x = a.x + (b.x - a.x) * t;
      out.y = a.y + (b.y - a.y) * t;
      out.tx = a.tx + (b.tx - a.tx) * t;
      out.ty = a.ty + (b.ty - a.ty) * t;
      const len = Math.hypot(out.tx, out.ty) || 1;
      out.tx /= len;
      out.ty /= len;
      return out;
    }
  }
  const last = pts[pts.length - 1];
  out.x = last.x;
  out.y = last.y;
  out.tx = last.tx;
  out.ty = last.ty;
  return out;
}

export class JunctionGuideResolver {
  constructor(junctions = []) {
    this.junctions = junctions;
    this.cache = new Map();
    this._qOut = { distSq: 0, dist: 0, tx: 1, ty: 0, s: 0 };
  }

  getGuide(jIdx, inLegIdx, outLegIdx, laneSlot) {
    const key = `${jIdx}:${inLegIdx}:${outLegIdx}:${laneSlot}`;
    let g = this.cache.get(key);
    if (!g) {
      const j = this.junctions[jIdx];
      g = buildJunctionTurnGuide(j, j.legs[inLegIdx], j.legs[outLegIdx], laneSlot);
      this.cache.set(key, g);
    }
    return g;
  }

  pickStraightSlot(j, inLeg, vehicle) {
    if ((inLeg.lanesPerDir || 1) < 2) return 0;
    const inDirX = -inLeg.dirX;
    const inDirY = -inLeg.dirY;
    const rInX = -inDirY;
    const rInY = inDirX;
    const lat = (vehicle.x - j.x) * rInX + (vehicle.y - j.y) * rInY;
    const cInner = inLeg.halfRoad * 0.25;
    const cOuter = inLeg.halfRoad * 0.75;
    return Math.abs(lat - cInner) <= Math.abs(lat - cOuter) ? 0 : 1;
  }

  resolveForAgent(vehicle, flowField, prevState) {
    if (!this.junctions || this.junctions.length === 0) return null;

    // Maintain locked guide while traversing intersection, unlock cleanly once past exit mouth
    if (prevState) {
      const j = this.junctions[prevState.junctionIdx];
      const boxRadius = j.boxRadius || 10.0;
      const dist = Math.hypot(vehicle.x - j.x, vehicle.y - j.y);
      const q = queryTurnGuide(prevState.guide, vehicle.x, vehicle.y, this._qOut);
      if (dist <= boxRadius + 4.5 && q.s < prevState.guide.totalLen - 0.5) {
        // Dynamically allow straight lane selection on 4-lane roads before entering the box
        if (prevState.guide.turnType === 'straight' && dist > boxRadius + 0.5) {
          const inLeg = j.legs[prevState.inLegIdx];
          const slot = this.pickStraightSlot(j, inLeg, vehicle);
          if (slot !== prevState.guide.laneSlot) {
            return {
              junctionIdx: prevState.junctionIdx,
              inLegIdx: prevState.inLegIdx,
              outLegIdx: prevState.outLegIdx,
              guide: this.getGuide(prevState.junctionIdx, prevState.inLegIdx, prevState.outLegIdx, slot),
            };
          }
        }
        return prevState;
      }
    }

    const fx = Math.cos(vehicle.theta);
    const fy = Math.sin(vehicle.theta);

    let bestJ = -1;
    let bestIn = -1;
    let bestDist = 24.0;
    for (let jIdx = 0; jIdx < this.junctions.length; jIdx++) {
      const j = this.junctions[jIdx];
      const dx = j.x - vehicle.x;
      const dy = j.y - vehicle.y;
      const dist = Math.hypot(dx, dy);
      if (dist >= bestDist) continue;
      const along = dx * fx + dy * fy;
      if (along <= -2.0) continue;

      let matchedIn = -1;
      let bestDot = 0.62;
      for (let li = 0; li < j.legs.length; li++) {
        const leg = j.legs[li];
        const inDirX = -leg.dirX;
        const inDirY = -leg.dirY;
        const dot = fx * inDirX + fy * inDirY;
        if (dot <= bestDot) continue;
        // Ensure vehicle is on this leg's approach side
        const approachProj = (vehicle.x - j.x) * leg.dirX + (vehicle.y - j.y) * leg.dirY;
        if (approachProj <= 3.5) continue;
        // Also ensure vehicle is laterally aligned with the approach leg corridor
        const lat = Math.abs((vehicle.x - j.x) * -leg.dirY + (vehicle.y - j.y) * leg.dirX);
        if (lat > leg.halfRoad + 3.0) continue;
        bestDot = dot;
        matchedIn = li;
      }
      if (matchedIn >= 0) {
        bestDist = dist;
        bestJ = jIdx;
        bestIn = matchedIn;
      }
    }

    if (bestJ < 0) return null;
    const j = this.junctions[bestJ];
    const inLeg = j.legs[bestIn];
    const inDirX = -inLeg.dirX;
    const inDirY = -inLeg.dirY;

    let bestOut = -1;
    let bestScore = Infinity;
    for (let li = 0; li < j.legs.length; li++) {
      if (li === bestIn) continue;
      const leg = j.legs[li];
      const dot = inDirX * leg.dirX + inDirY * leg.dirY;
      if (dot <= -0.35) continue;
      const rOutX = -leg.dirY;
      const rOutY = leg.dirX;
      const rightOff = leg.halfRoad * 0.5;
      const testDist = leg.mouthDist + 5.0;
      const tx = j.x + leg.dirX * testDist + rOutX * rightOff;
      const ty = j.y + leg.dirY * testDist + rOutY * rightOff;
      const score = flowField.sampleDist(tx, ty);
      if (score < bestScore) {
        bestScore = score;
        bestOut = li;
      }
    }

    if (bestOut < 0) return null;
    const outLeg = j.legs[bestOut];
    const dotTurn = inDirX * outLeg.dirX + inDirY * outLeg.dirY;
    const slot = dotTurn > 0.82 ? this.pickStraightSlot(j, inLeg, vehicle) : 0;
    const guide = this.getGuide(bestJ, bestIn, bestOut, slot);
    return {
      junctionIdx: bestJ,
      inLegIdx: bestIn,
      outLegIdx: bestOut,
      guide,
    };
  }
}
