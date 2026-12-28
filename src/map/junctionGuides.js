import { clamp } from '../core/math.js';
import { getVehicleTurningMetrics, isHeavyVehicle } from '../core/presets.js';

const GUIDE_SAMPLES = 13;
const PARALLEL_LEFT_RADIUS = 15.0;
const HEAVY_KEEP_RIGHT_WEIGHT = 0.85;
const _junctionGuideCache = new WeakMap();

export { isHeavyVehicle };

function resolveGuideHeavy(opts) {
  if (!opts) return false;
  if (opts.heavy !== undefined) return Boolean(opts.heavy);
  if (opts.turnClass === 'B' || opts.turnClass === 'T') return true;
  if (opts.vehicle) return isHeavyVehicle(opts.vehicle);
  if (Number.isFinite(opts.keepRightWeight)) return opts.keepRightWeight >= HEAVY_KEEP_RIGHT_WEIGHT;
  return false;
}

function resolveGuideTurnClass(opts) {
  if (!opts) return 'N';
  if (opts.turnClass === 'T' || opts.turnClass === 'B' || opts.turnClass === 'N') {
    return opts.turnClass;
  }
  if (opts.vehicle && opts.vehicle.vehicleParams) {
    return getVehicleTurningMetrics(opts.vehicle.vehicleParams).turnClass;
  }
  if (opts.heavy) return 'B';
  if (Number.isFinite(opts.keepRightWeight) && opts.keepRightWeight >= HEAVY_KEEP_RIGHT_WEIGHT) return 'B';
  return 'N';
}

function pickLaneOff(leg, laneIdx) {
  const lpd = Math.max(1, leg.lanesPerDir || 1);
  const idx = clamp(laneIdx, 0, lpd - 1);
  if (leg.isOneWay) {
    return -leg.halfRoad + ((idx + 0.5) / lpd) * (2 * leg.halfRoad);
  }
  return leg.halfRoad * ((idx + 0.5) / lpd);
}

export function getLegLaneTurns(junction, legIdx) {
  if (!junction || !junction.legs || legIdx < 0 || legIdx >= junction.legs.length) {
    return ['LSR'];
  }
  const inLeg = junction.legs[legIdx];
  const lpd = Math.max(1, inLeg.lanesPerDir || 1);
  if (Array.isArray(inLeg.laneTurns) && inLeg.laneTurns.length === lpd) {
    return inLeg.laneTurns;
  }

  const inDirX = -inLeg.dirX;
  const inDirY = -inLeg.dirY;
  let canL = false;
  let canS = false;
  let canR = false;
  for (let li = 0; li < junction.legs.length; li++) {
    if (li === legIdx) continue;
    const out = junction.legs[li];
    if (out.allowOut === false) continue;
    const dot = inDirX * out.dirX + inDirY * out.dirY;
    if (dot <= -0.35) continue;
    const cross = inDirX * out.dirY - inDirY * out.dirX;
    if (dot > 0.82) canS = true;
    else if (cross < 0) canL = true;
    else canR = true;
  }

  const combo = `${canL ? 'L' : ''}${canS ? 'S' : ''}${canR ? 'R' : ''}` || 'S';
  if (lpd === 1) return [combo];
  if (lpd === 2) {
    if (canL && canS && canR) return ['LS', 'SR'];
    if (canL && canS) return ['LS', 'S'];
    if (canS && canR) return ['S', 'SR'];
    if (canL && canR) return ['L', 'R'];
    return [combo, combo];
  }
  if (lpd === 3) {
    if (canL && canS && canR) return ['L', 'S', 'SR'];
    if (canL && canS) return ['L', 'S', 'S'];
    if (canS && canR) return ['S', 'S', 'SR'];
    if (canL && canR) return ['L', 'LR', 'R'];
    return [combo, combo, combo];
  }
  // lpd >= 4 (8-lane or wider two-way arterials)
  const out = new Array(lpd);
  if (canL && canS && canR) {
    out[0] = 'L';
    for (let k = 1; k < lpd - 1; k++) out[k] = 'S';
    out[lpd - 1] = 'R';
    return out;
  }
  if (canL && canS) {
    out[0] = 'L';
    for (let k = 1; k < lpd; k++) out[k] = 'S';
    return out;
  }
  if (canS && canR) {
    for (let k = 0; k < lpd - 1; k++) out[k] = 'S';
    out[lpd - 1] = 'R';
    return out;
  }
  if (canL && canR) {
    const mid = Math.floor(lpd * 0.5);
    for (let k = 0; k < lpd; k++) out[k] = k < mid ? 'L' : 'R';
    return out;
  }
  out.fill(combo);
  return out;
}

export function getAllowedLanesForTurn(junction, legIdx, turnType) {
  const turns = getLegLaneTurns(junction, legIdx);
  const code = turnType === 'left' ? 'L' : turnType === 'right' ? 'R' : 'S';
  const allowed = [];
  for (let i = 0; i < turns.length; i++) {
    if (turns[i].includes(code)) allowed.push(i);
  }
  if (allowed.length === 0) {
    if (turnType === 'left') return [0];
    if (turnType === 'right') return [turns.length - 1];
    for (let i = 0; i < turns.length; i++) allowed.push(i);
  }
  return allowed;
}

export function isPointInJunctionBox(junction, x, y, margin = -0.2) {
  if (!junction || !junction.legs || junction.legs.length === 0) return false;
  const dx = x - junction.x;
  const dy = y - junction.y;
  const r = (junction.boxRadius || 10.0) + Math.max(0, margin) + 2.0;
  if (dx * dx + dy * dy > r * r) return false;
  const legs = junction.legs;
  for (let i = 0; i < legs.length; i++) {
    const leg = legs[i];
    if (dx * leg.dirX + dy * leg.dirY >= leg.mouthDist + margin) {
      return false;
    }
  }
  return true;
}

export function classifyVehicleAtJunction(junction, veh, out = {}) {
  const jx = junction.x;
  const jy = junction.y;
  const dx = veh.x - jx;
  const dy = veh.y - jy;
  const inBox = isPointInJunctionBox(junction, veh.x, veh.y, 0.3);
  const fx = Math.cos(veh.theta);
  const fy = Math.sin(veh.theta);
  const legs = junction.legs || [];

  let bestIdx = -1;
  let bestDot = 0.55;
  let bestDistToEntry = Infinity;

  for (let i = 0; i < legs.length; i++) {
    const leg = legs[i];
    const dot = fx * -leg.dirX + fy * -leg.dirY;
    if (dot <= bestDot) continue;
    const approachProj = dx * leg.dirX + dy * leg.dirY;
    if (approachProj <= leg.mouthDist - 0.5) continue;
    const lat = Math.abs(dx * -leg.dirY + dy * leg.dirX);
    if (lat > leg.halfRoad + 2.2) continue;
    bestDot = dot;
    bestIdx = i;
    bestDistToEntry = approachProj - leg.mouthDist;
  }

  out.inBox = inBox;
  out.approachLegIdx = bestIdx;
  out.distToEntry = bestIdx >= 0 ? bestDistToEntry : Infinity;
  out.approachLeg = bestIdx >= 0 ? legs[bestIdx] : null;
  return out;
}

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

export function buildJunctionTurnGuide(junction, inLeg, outLeg, laneSlot = 0, opts = {}) {
  const turnClass = resolveGuideTurnClass(opts);
  const isHeavy = resolveGuideHeavy(opts) || turnClass !== 'N';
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

  const inLpd = Math.max(1, inLeg.lanesPerDir || 1);
  const outLpd = Math.max(1, outLeg.lanesPerDir || 1);
  const slot = clamp(laneSlot | 0, 0, inLpd - 1);

  // Pure road-geometry rule: opposing single-lane orthogonal lefts use separate near-side arcs.
  const nearSideLeft =
    turnType === 'left' && !inLeg.isOneWay && !outLeg.isOneWay &&
    inLpd === 1 && outLpd === 1 && Math.abs(dot) < 0.25 &&
    junction.legs.every((leg) => !leg.isOneWay && (leg.lanesPerDir || 1) === 1);

  let inOff;
  let outOff;
  const leftLaneOff = (leg, idx) => {
    const lpd = Math.max(1, leg.lanesPerDir || 1);
    if (lpd === 2 && idx === 0) return leg.halfRoad * 0.38;
    return pickLaneOff(leg, idx);
  };
  if (inLeg.isOneWay || outLeg.isOneWay) {
    inOff = inLeg.isOneWay
      ? pickLaneOff(inLeg, slot)
      : turnType === 'left'
        ? leftLaneOff(inLeg, slot)
        : pickLaneOff(inLeg, slot);
    outOff = outLeg.isOneWay
      ? pickLaneOff(outLeg, Math.min(slot, outLpd - 1))
      : turnType === 'left'
        ? leftLaneOff(outLeg, 0)
        : turnType === 'right'
          ? (outLpd >= 2 ? pickLaneOff(outLeg, outLpd - 1) : outLeg.halfRoad * 0.5)
          : pickLaneOff(outLeg, Math.min(slot, outLpd - 1));
  } else if (turnType === 'left') {
    inOff = leftLaneOff(inLeg, slot);
    outOff = leftLaneOff(outLeg, 0);
  } else if (turnType === 'right') {
    // Start in the lane the vehicle actually occupies, even when too close to change lanes.
    inOff = pickLaneOff(inLeg, slot);
    outOff = outLpd >= 2 ? pickLaneOff(outLeg, outLpd - 1) : outLeg.halfRoad * 0.5;
  } else {
    inOff = pickLaneOff(inLeg, slot);
    outOff = pickLaneOff(outLeg, Math.min(slot, outLpd - 1));
  }

  const pInX = jx + inLeg.dirX * inLeg.mouthDist + rInX * inOff;
  const pInY = jy + inLeg.dirY * inLeg.mouthDist + rInY * inOff;
  const pOutX = jx + outLeg.dirX * outLeg.mouthDist + rOutX * outOff;
  const pOutY = jy + outLeg.dirY * outLeg.mouthDist + rOutY * outOff;

  const inLegIdx = junction.legs ? junction.legs.indexOf(inLeg) : -1;
  const allowedLaneIndices =
    inLegIdx >= 0 ? getAllowedLanesForTurn(junction, inLegIdx, turnType) : null;
  let preferredLaneIdx = null;
  if (inLpd >= 2 && allowedLaneIndices && allowedLaneIndices.length > 0) {
    if (inLpd === 2 && turnType === 'straight' && allowedLaneIndices.length === 2) {
      preferredLaneIdx = null;
    } else if (allowedLaneIndices.includes(slot)) {
      preferredLaneIdx = turnType === 'straight' ? null : slot;
    } else {
      let best = allowedLaneIndices[0];
      let bestD = Math.abs(best - slot);
      for (let i = 1; i < allowedLaneIndices.length; i++) {
        const d = Math.abs(allowedLaneIndices[i] - slot);
        if (d < bestD) {
          bestD = d;
          best = allowedLaneIndices[i];
        }
      }
      preferredLaneIdx = best;
    }
  } else if (inLpd >= 2) {
    preferredLaneIdx = turnType === 'left' ? 0 : turnType === 'right' ? inLpd - 1 : null;
  }
  const preferredLaneOff = preferredLaneIdx !== null ? pickLaneOff(inLeg, preferredLaneIdx) : null;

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
      nearSideLeft: false,
      insideLeft: false,
      laneSlot: slot,
      junction,
      inLeg,
      outLeg,
      inDirX,
      inDirY,
      outDirX,
      outDirY,
      entryLineDist: inLeg.mouthDist,
      exitLineDist: outLeg.mouthDist,
      preferredLaneIdx,
      preferredLaneOff,
      allowedLaneIndices,
      heavy: isHeavy,
      turnClass,
      narrowHeavyRight: false,
      requiredTurnRadius: 0,
    };
  }

  // Solve 2x2 intersection: P_in + s * inDir = P_out - u * outDir
  const det = -(inDirX * outDirY - inDirY * outDirX);
  const dx = pOutX - pInX;
  const dy = pOutY - pInY;
  const ext = turnType === 'right' ? 2.2 : nearSideLeft ? 5.0 : 0.0;
  const raw = [];
  let narrowHeavyRight = false;
  let requiredTurnRadius = 0;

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
    const heavyRight = turnType === 'right' && (turnClass === 'B' || turnClass === 'T');
    if (heavyRight) {
      requiredTurnRadius = opts.vehicle?.vehicleParams
        ? getVehicleTurningMetrics(opts.vehicle.vehicleParams).requiredRightTurnRadius
        : turnClass === 'T'
          ? 8.6
          : 7.4;
    }
    const isNarrowHeavyRight =
      heavyRight && (inLeg.halfRoad <= 6.2 || outLeg.halfRoad <= 6.2 || dIn < requiredTurnRadius || dOut < requiredTurnRadius);

    if (isNarrowHeavyRight) {
      // Buttonhook / deep-entry wide-arc right turn for heavy/semi vehicles in small junctions
      narrowHeavyRight = true;
      const veryNarrowOut = outLeg.halfRoad <= 5.2;
      const swingMax = turnClass === 'T' ? (veryNarrowOut ? 1.15 : 0.85) : 0.48;
      const minOwnOff = inLeg.isOneWay ? -inLeg.halfRoad + 1.35 : 1.35;
      const swingLeft = clamp(inOff - minOwnOff, 0, swingMax);
      const pEntryX = pInX - rInX * swingLeft;
      const pEntryY = pInY - rInY * swingLeft;
      const startX = pEntryX - inDirX * 2.5;
      const startY = pEntryY - inDirY * 2.5;

      const pushScale = veryNarrowOut ? 0.55 : 0.50;
      const pushIn = clamp(outLeg.halfRoad * pushScale, 1.6, turnClass === 'T' ? 2.8 : 2.4);
      const pPushX = pEntryX + inDirX * pushIn;
      const pPushY = pEntryY + inDirY * pushIn;

      const wideOutArterial = outLpd >= 2 && outLeg.halfRoad >= 7.0;
      const exitRecOff = wideOutArterial ? pickLaneOff(outLeg, Math.max(0, outLpd - 2)) : outOff;
      const exitWideOff =
        outLpd === 1
          ? outLeg.isOneWay
            ? outOff - 0.9
            : -(turnClass === 'T' ? (veryNarrowOut ? Math.min(2.0, outLeg.halfRoad * 0.42) : 1.15) : 0.5)
          : wideOutArterial
            ? exitRecOff
            : Math.max(outLeg.isOneWay ? -outLeg.halfRoad + 1.4 : 1.3, outOff - 1.8);
      const pExitMouthX = jx + outLeg.dirX * outLeg.mouthDist + rOutX * exitWideOff;
      const pExitMouthY = jy + outLeg.dirY * outLeg.mouthDist + rOutY * exitWideOff;
      const recoverDist = wideOutArterial ? 8.0 : veryNarrowOut && turnClass === 'T' ? 7.5 : 5.5;
      const pExitRecX = jx + outLeg.dirX * (outLeg.mouthDist + recoverDist) + rOutX * exitRecOff;
      const pExitRecY = jy + outLeg.dirY * (outLeg.mouthDist + recoverDist) + rOutY * exitRecOff;

      const span = Math.hypot(pExitMouthX - pPushX, pExitMouthY - pPushY);
      const ctrlLen = Math.max(2.0, span * 0.48);
      const c1X = pPushX + inDirX * ctrlLen;
      const c1Y = pPushY + inDirY * ctrlLen;
      const c2X = pExitMouthX - outDirX * ctrlLen;
      const c2Y = pExitMouthY - outDirY * ctrlLen;

      raw.push([startX, startY]);
      raw.push([pEntryX, pEntryY]);
      const bezSteps = 16;
      for (let i = 0; i <= bezSteps; i++) {
        const t = i / bezSteps;
        const it = 1 - t;
        const it2 = it * it;
        const t2 = t * t;
        raw.push([
          it2 * it * pPushX + 3 * it2 * t * c1X + 3 * it * t2 * c2X + t2 * t * pExitMouthX,
          it2 * it * pPushY + 3 * it2 * t * c1Y + 3 * it * t2 * c2Y + t2 * t * pExitMouthY,
        ]);
      }
      raw.push([pExitRecX, pExitRecY]);
    } else if (dIn <= 1.0 || dOut <= 1.0) {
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
      if (nearSideLeft) {
        dFillet = Math.min(PARALLEL_LEFT_RADIUS * tanHalf, dIn + ext, dOut + ext);
      } else if (turnType === 'left') {
        const maxHalf = Math.max(inLeg.halfRoad, outLeg.halfRoad);
        if (maxHalf >= 10.0) {
          const rTarget = Math.min(9.5, maxHalf * 0.68);
          dFillet = clamp(rTarget * tanHalf, 3.0, Math.min(dIn - 0.6, dOut - 0.6, 10.5));
        } else {
          const rTarget = maxHalf >= 7.0 ? 4.9 : 4.5;
          dFillet = clamp(rTarget * tanHalf, 3.0, Math.min(dIn - 0.6, dOut - 0.6, 5.6));
        }
      } else if (heavyRight) {
        const rTarget = Math.min(requiredTurnRadius, Math.max(5.4, Math.min(dIn, dOut) + ext - 0.5));
        dFillet = clamp(rTarget * tanHalf, 2.5, Math.min(dIn + ext - 0.4, dOut + ext - 0.4, requiredTurnRadius + 1.2));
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
    nearSideLeft,
    insideLeft: nearSideLeft,
    laneSlot: slot,
    junction,
    inLeg,
    outLeg,
    inDirX,
    inDirY,
    outDirX,
    outDirY,
    entryLineDist: inLeg.mouthDist,
    exitLineDist: outLeg.mouthDist,
    preferredLaneIdx,
    preferredLaneOff,
    allowedLaneIndices,
    heavy: isHeavy,
    turnClass,
    narrowHeavyRight,
    requiredTurnRadius,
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
    let cache = _junctionGuideCache.get(junctions);
    if (!cache) {
      cache = new Map();
      _junctionGuideCache.set(junctions, cache);
    }
    this.cache = cache;
  }

  getGuide(jIdx, inLegIdx, outLegIdx, laneSlot, opts = {}) {
    const turnClass = resolveGuideTurnClass(opts);
    const heavy = resolveGuideHeavy(opts) || turnClass !== 'N';
    const key = `${jIdx}:${inLegIdx}:${outLegIdx}:${laneSlot}:${turnClass}`;
    let g = this.cache.get(key);
    if (!g) {
      const j = this.junctions[jIdx];
      g = buildJunctionTurnGuide(j, j.legs[inLegIdx], j.legs[outLegIdx], laneSlot, { heavy, turnClass, vehicle: opts.vehicle });
      g.inLegIdx = inLegIdx;
      g.outLegIdx = outLegIdx;
      g.heavy = heavy;
      g.turnClass = turnClass;
      this.cache.set(key, g);
    }
    return g;
  }

  pickLaneIndex(j, inLeg, vehicle) {
    const lpd = Math.max(1, inLeg.lanesPerDir || 1);
    if (lpd < 2) return 0;
    const inDirX = -inLeg.dirX;
    const inDirY = -inLeg.dirY;
    const rInX = -inDirY;
    const rInY = inDirX;
    const lat = (vehicle.x - j.x) * rInX + (vehicle.y - j.y) * rInY;
    if (inLeg.isOneWay) {
      return clamp(Math.floor((lat + inLeg.halfRoad) / ((2 * inLeg.halfRoad) / lpd)), 0, lpd - 1);
    }
    return clamp(Math.floor(lat / (inLeg.halfRoad / lpd)), 0, lpd - 1);
  }

  pickStraightSlot(j, inLeg, vehicle) {
    return this.pickLaneIndex(j, inLeg, vehicle);
  }

  resolveForAgent(vehicle, flowField, prevState, opts = {}) {
    if (!this.junctions || this.junctions.length === 0) return null;
    const qOut = opts.qOut || { distSq: 0, dist: 0, tx: 1, ty: 0, s: 0 };
    const committedLaneIdx =
      opts.committedLaneIdx !== undefined && opts.committedLaneIdx !== null
        ? opts.committedLaneIdx
        : null;
    const guideIsHeavy =
      opts.heavy !== undefined ? Boolean(opts.heavy) : isHeavyVehicle(vehicle);
    const guideTurnClass = resolveGuideTurnClass({
      turnClass: opts.turnClass,
      vehicle,
      heavy: guideIsHeavy,
    });

    const vehLevel = vehicle.level || 0;
    // Maintain locked guide while traversing intersection, unlock cleanly once past exit mouth
    if (prevState) {
      const j = this.junctions[prevState.junctionIdx];
      if ((j.level || 0) === vehLevel) {
        const boxRadius = j.boxRadius || 10.0;
        const dist = Math.hypot(vehicle.x - j.x, vehicle.y - j.y);
        const q = queryTurnGuide(prevState.guide, vehicle.x, vehicle.y, qOut);
        const outLeg = j.legs[prevState.outLegIdx];
        const outProj = outLeg
          ? (vehicle.x - j.x) * outLeg.dirX + (vehicle.y - j.y) * outLeg.dirY
          : -Infinity;
        const headingOutDot = outLeg
          ? Math.cos(vehicle.theta) * outLeg.dirX + Math.sin(vehicle.theta) * outLeg.dirY
          : -1;
        const exitExtra = prevState.guide.narrowHeavyRight ? 3.5 : 0.4;
        const exitedOut =
          !isPointInJunctionBox(j, vehicle.x, vehicle.y, 0.4) &&
          outLeg &&
          headingOutDot > 0.35 &&
          outProj >= outLeg.mouthDist + exitExtra;
        const inBoxPrev = isPointInJunctionBox(j, vehicle.x, vehicle.y, 0.5);
        const maxStayDist = prevState.guide.narrowHeavyRight ? boxRadius + 7.5 : boxRadius + 4.5;
        const maxGuideDist = prevState.guide.narrowHeavyRight ? 6.0 : 4.2;
        if (!exitedOut && !(inBoxPrev && q.dist > maxGuideDist) && dist <= maxStayDist && q.s < prevState.guide.totalLen - 0.5) {
          // Lock lane slot while committed to a lane change; otherwise sync before entering the box.
          if (!inBoxPrev) {
            const inLeg = j.legs[prevState.inLegIdx];
            const lpd = Math.max(1, inLeg.lanesPerDir || 1);
            const slot =
              committedLaneIdx !== null
                ? clamp(committedLaneIdx, 0, lpd - 1)
                : this.pickLaneIndex(j, inLeg, vehicle);
            const classChanged = (prevState.guide.turnClass || (prevState.guide.heavy ? 'B' : 'N')) !== guideTurnClass;
            if (slot !== prevState.guide.laneSlot || classChanged) {
              return {
                junctionIdx: prevState.junctionIdx,
                inLegIdx: prevState.inLegIdx,
                outLegIdx: prevState.outLegIdx,
                guide: this.getGuide(prevState.junctionIdx, prevState.inLegIdx, prevState.outLegIdx, slot, {
                  heavy: guideIsHeavy,
                  turnClass: guideTurnClass,
                  vehicle,
                }),
              };
            }
          }
          return prevState;
        }
      }
    }

    const fx = Math.cos(vehicle.theta);
    const fy = Math.sin(vehicle.theta);

    let bestJ = -1;
    let bestIn = -1;
    let bestUsedFallback = false;
    let bestDist = 120.0;
    for (let jIdx = 0; jIdx < this.junctions.length; jIdx++) {
      const j = this.junctions[jIdx];
      if ((j.level || 0) !== vehLevel) continue;
      const dx = j.x - vehicle.x;
      const dy = j.y - vehicle.y;
      const dist = Math.hypot(dx, dy);
      let maxLpd = 1;
      for (let li = 0; li < j.legs.length; li++) {
        if (j.legs[li].allowIn !== false) {
          const lpd = Math.max(1, j.legs[li].lanesPerDir || 1);
          if (lpd > maxLpd) maxLpd = lpd;
        }
      }
      const maxRange = Math.max(62.0, 34.0 + (maxLpd - 1) * 26.0);
      if (dist >= Math.min(bestDist, maxRange)) continue;
      const along = dx * fx + dy * fy;
      const inBoxFallback = isPointInJunctionBox(j, vehicle.x, vehicle.y, 0.5);
      if (along <= -2.0 && !inBoxFallback) continue;

      let matchedIn = -1;
      let bestDot = 0.62;
      for (let li = 0; li < j.legs.length; li++) {
        const leg = j.legs[li];
        if (leg.allowIn === false) continue;
        const inDirX = -leg.dirX;
        const inDirY = -leg.dirY;
        const dot = fx * inDirX + fy * inDirY;
        if (dot <= bestDot) continue;
        // Ensure vehicle is on this leg's approach side
        const approachProj = (vehicle.x - j.x) * leg.dirX + (vehicle.y - j.y) * leg.dirY;
        if (approachProj <= 3.5) continue;
        // Also ensure vehicle is laterally aligned with the approach lane corridor
        const approachLat = (vehicle.x - j.x) * leg.dirY + (vehicle.y - j.y) * -leg.dirX;
        if (leg.isOneWay) {
          if (Math.abs(approachLat) > leg.halfRoad + 2.5) continue;
        } else if (approachLat < -1.5 || approachLat > leg.halfRoad + 2.5) {
          continue;
        }
        bestDot = dot;
        matchedIn = li;
      }
      let usedFallback = false;
      if (matchedIn < 0 && inBoxFallback) {
        let fbDot = 0.45;
        for (let li = 0; li < j.legs.length; li++) {
          const leg = j.legs[li];
          if (leg.allowIn === false) continue;
          const dot = fx * -leg.dirX + fy * -leg.dirY;
          if (dot > fbDot) {
            fbDot = dot;
            matchedIn = li;
          }
        }
        if (matchedIn >= 0) usedFallback = true;
      }
      if (matchedIn >= 0) {
        bestDist = dist;
        bestJ = jIdx;
        bestIn = matchedIn;
        bestUsedFallback = usedFallback;
      }
    }

    if (bestJ < 0) return null;
    const j = this.junctions[bestJ];
    const jLevel = j.level || 0;
    const inLeg = j.legs[bestIn];
    const inDirX = -inLeg.dirX;
    const inDirY = -inLeg.dirY;

    let bestOut = -1;
    let bestScore = Infinity;
    for (let li = 0; li < j.legs.length; li++) {
      if (li === bestIn) continue;
      const leg = j.legs[li];
      if (leg.allowOut === false) continue;
      const dot = inDirX * leg.dirX + inDirY * leg.dirY;
      if (dot <= -0.35) continue;
      const rOutX = -leg.dirY;
      const rOutY = leg.dirX;
      const rightOff = leg.isOneWay ? 0 : leg.halfRoad * 0.5;
      const testDist = leg.mouthDist + 5.0;
      const tx = j.x + leg.dirX * testDist + rOutX * rightOff;
      const ty = j.y + leg.dirY * testDist + rOutY * rightOff;
      const score = flowField.sampleDist(tx, ty, jLevel);
      if (score < bestScore) {
        bestScore = score;
        bestOut = li;
      }
    }

    if (bestOut < 0) return null;
    if (inLeg.allowOut !== false) {
      const rUOutX = -inLeg.dirY;
      const rUOutY = inLeg.dirX;
      const uDist = inLeg.mouthDist + 5.0;
      const ux = j.x + inLeg.dirX * uDist + rUOutX * (inLeg.isOneWay ? 0 : inLeg.halfRoad * 0.5);
      const uy = j.y + inLeg.dirY * uDist + rUOutY * (inLeg.isOneWay ? 0 : inLeg.halfRoad * 0.5);
      const uTurnScore = flowField.sampleDist(ux, uy, jLevel);
      if (uTurnScore + 2.0 < bestScore) return null;
    }
    const lpd = Math.max(1, inLeg.lanesPerDir || 1);
    const slot =
      committedLaneIdx !== null
        ? clamp(committedLaneIdx, 0, lpd - 1)
        : this.pickLaneIndex(j, inLeg, vehicle);
    const guide = this.getGuide(bestJ, bestIn, bestOut, slot, {
      heavy: guideIsHeavy,
      turnClass: guideTurnClass,
      vehicle,
    });
    if (bestUsedFallback && queryTurnGuide(guide, vehicle.x, vehicle.y, qOut).dist >= 3.6) {
      return null;
    }
    return {
      junctionIdx: bestJ,
      inLegIdx: bestIn,
      outLegIdx: bestOut,
      guide,
    };
  }
}
