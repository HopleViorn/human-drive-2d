import { ROAD_CLASS, ROAD_CLASS_META } from '../core/presets.js';
import { rectanglePolygon } from '../core/math.js';

export function sampleCubicBezier(p0, p1, p2, p3, steps = 28) {
  const pts = [];
  for (let i = 0; i <= steps; i++) {
    const t = i / steps;
    const it = 1 - t;
    const x =
      it * it * it * p0[0] +
      3 * it * it * t * p1[0] +
      3 * it * t * t * p2[0] +
      t * t * t * p3[0];
    const y =
      it * it * it * p0[1] +
      3 * it * it * t * p1[1] +
      3 * it * t * t * p2[1] +
      t * t * t * p3[1];
    pts.push([x, y]);
  }
  return pts;
}

export function sampleArc(cx, cy, radius, startRad, endRad, steps = 36) {
  const pts = [];
  for (let i = 0; i <= steps; i++) {
    const a = startRad + ((endRad - startRad) * i) / steps;
    pts.push([cx + Math.cos(a) * radius, cy + Math.sin(a) * radius]);
  }
  return pts;
}

export function resamplePolyline(rawPts, stepLen = 2.2) {
  const cumS = new Float64Array(rawPts.length);
  for (let i = 1; i < rawPts.length; i++) {
    cumS[i] = cumS[i - 1] + Math.hypot(rawPts[i][0] - rawPts[i - 1][0], rawPts[i][1] - rawPts[i - 1][1]);
  }
  const totalLen = cumS[rawPts.length - 1];
  const n = Math.max(2, Math.round(totalLen / stepLen) + 1);
  const out = [];
  let seg = 0;
  for (let i = 0; i < n; i++) {
    const s = (totalLen * i) / (n - 1);
    while (seg < rawPts.length - 2 && cumS[seg + 1] < s) seg++;
    const s0 = cumS[seg];
    const s1 = cumS[seg + 1];
    const t = s1 > s0 ? (s - s0) / (s1 - s0) : 0;
    const x = rawPts[seg][0] + (rawPts[seg + 1][0] - rawPts[seg][0]) * t;
    const y = rawPts[seg][1] + (rawPts[seg + 1][1] - rawPts[seg][1]) * t;
    out.push({ x, y, dx: 1, dy: 0, s, u: totalLen > 1e-6 ? s / totalLen : 0 });
  }
  for (let i = 0; i < out.length; i++) {
    const a = out[Math.max(0, i - 1)];
    const b = out[Math.min(out.length - 1, i + 1)];
    const dx = b.x - a.x;
    const dy = b.y - a.y;
    const len = Math.hypot(dx, dy) || 1;
    out[i].dx = dx / len;
    out[i].dy = dy / len;
  }
  return out;
}

function buildRibbonEdges(pts, width) {
  const hw = width * 0.5;
  const right = [];
  const left = [];
  for (let i = 0; i < pts.length; i++) {
    const p = pts[i];
    const rx = -p.dy;
    const ry = p.dx;
    right.push([p.x + rx * hw, p.y + ry * hw]);
    left.push([p.x - rx * hw, p.y - ry * hw]);
  }
  return [right, left];
}

export function buildRibbonPolygon(pts, width) {
  const [right, left] = buildRibbonEdges(pts, width);
  return [...right, ...left.reverse()];
}

function sliceByUElev(pts, fromLevel, uMin, uMax) {
  const out = [];
  for (let i = 0; i < pts.length; i++) {
    const uElev = fromLevel === 0 ? pts[i].u : 1 - pts[i].u;
    if (uElev >= uMin - 1e-4 && uElev <= uMax + 1e-4) {
      out.push(pts[i]);
    }
  }
  if (out.length < 2 && pts.length >= 2) {
    return pts.slice(0, 2);
  }
  return out;
}

function sliceIndicesByUElev(pts, fromLevel, iStart, iEnd, uMin, uMax) {
  const indices = [];
  const a = Math.max(0, iStart);
  const b = Math.min(pts.length - 1, iEnd);
  for (let i = a; i <= b; i++) {
    const uElev = fromLevel === 0 ? pts[i].u : 1 - pts[i].u;
    if (uElev >= uMin - 1e-4 && uElev <= uMax + 1e-4) {
      indices.push(i);
    }
  }
  return indices;
}

export function finalizeRampVisuals(ramp) {
  const pts = ramp._pts;
  if (!pts || pts.length < 2) return;
  const n = pts.length;
  const [rightAll, leftAll] = buildRibbonEdges(pts, ramp.width);

  const sRight = ramp.startSide === -1 ? (ramp.startInnerTrim || 0) : (ramp.startOuterTrim || 0);
  const sLeft = ramp.startSide === -1 ? (ramp.startOuterTrim || 0) : (ramp.startInnerTrim || 0);
  const eRight = n - 1 - (ramp.endSide === -1 ? (ramp.endInnerTrim || 0) : (ramp.endOuterTrim || 0));
  const eLeft = n - 1 - (ramp.endSide === -1 ? (ramp.endOuterTrim || 0) : (ramp.endInnerTrim || 0));

  const fillStart = Math.max(0, ramp.startOuterTrim || 0);
  const fillEnd = Math.min(n - 1, n - 1 - (ramp.endOuterTrim || 0));

  const buildStripPoly = (indices) => {
    if (indices.length < 2) return null;
    const rSide = [];
    const lSide = [];
    for (let k = 0; k < indices.length; k++) {
      const i = indices[k];
      rSide.push(i >= sRight && i <= eRight ? rightAll[i] : [pts[i].x, pts[i].y]);
      lSide.push(i >= sLeft && i <= eLeft ? leftAll[i] : [pts[i].x, pts[i].y]);
    }
    return [...rSide, ...lSide.reverse()];
  };

  const buildFineStrips = (uMin, uMax) => {
    const strips = [];
    // Step in overlapping 2-segment chunks for continuous smooth gradient with zero AA hairline cracks
    const idx = sliceIndicesByUElev(pts, ramp.fromLevel, fillStart, fillEnd, uMin, uMax);
    for (let k = 0; k < idx.length - 1; k++) {
      const i0 = idx[k];
      const i1 = idx[k + 1];
      const u0 = ramp.fromLevel === 0 ? pts[i0].u : 1 - pts[i0].u;
      const u1 = ramp.fromLevel === 0 ? pts[i1].u : 1 - pts[i1].u;
      // Extend forward slightly by 0.25m along tangent to eliminate sub-pixel anti-aliasing seams
      const r0 = i0 >= sRight && i0 <= eRight ? rightAll[i0] : [pts[i0].x, pts[i0].y];
      const l0 = i0 >= sLeft && i0 <= eLeft ? leftAll[i0] : [pts[i0].x, pts[i0].y];
      const r1Raw = i1 >= sRight && i1 <= eRight ? rightAll[i1] : [pts[i1].x, pts[i1].y];
      const l1Raw = i1 >= sLeft && i1 <= eLeft ? leftAll[i1] : [pts[i1].x, pts[i1].y];
      const pad = k < idx.length - 2 ? 0.28 : 0.0;
      const r1 = pad > 0 ? [r1Raw[0] + pts[i1].dx * pad, r1Raw[1] + pts[i1].dy * pad] : r1Raw;
      const l1 = pad > 0 ? [l1Raw[0] + pts[i1].dx * pad, l1Raw[1] + pts[i1].dy * pad] : l1Raw;
      strips.push({
        poly: [r0, r1, l1, l0],
        uMid: (u0 + u1) * 0.5,
      });
    }
    return strips;
  };

  const buildFineEdgeSegments = (isElevated) => {
    const segs = [];
    const emitSide = (edgeArr, iA, iB) => {
      const a = Math.max(0, iA);
      const b = Math.min(n - 1, iB);
      for (let i = a; i < b; i++) {
        const u0 = ramp.fromLevel === 0 ? pts[i].u : 1 - pts[i].u;
        const u1 = ramp.fromLevel === 0 ? pts[i + 1].u : 1 - pts[i + 1].u;
        const uMid = (u0 + u1) * 0.5;
        if (isElevated ? uMid >= 0.5 : uMid < 0.5) {
          segs.push({
            points: [edgeArr[i], edgeArr[i + 1]],
            uMid,
          });
        }
      }
    };
    emitSide(rightAll, sRight, eRight);
    emitSide(leftAll, sLeft, eLeft);
    return segs;
  };

  // Continuous per-segment strips & guardrails for butter-smooth L0<->L1 grade, shadow & parapet blending.
  // Edge segments partition cleanly by uMid (<0.5 vs >=0.5) so zero segment is ever skipped; asphalt strips overlap ±0.04 past 0.50!
  ramp.groundVisualStrips = buildFineStrips(0.0, 0.54);
  ramp.elevatedVisualStrips = buildFineStrips(0.46, 1.0);
  ramp.groundEdgeSegments = buildFineEdgeSegments(false);
  ramp.elevatedEdgeSegments = buildFineEdgeSegments(true);

  // Single continuous smoothly-lifted shadow polygon (zero staircase steps!)
  const shadowIdx = sliceIndicesByUElev(pts, ramp.fromLevel, fillStart, fillEnd, 0.49, 1.0);
  if (shadowIdx.length >= 2) {
    const sr = [];
    const sl = [];
    for (let k = 0; k < shadowIdx.length; k++) {
      const i = shadowIdx[k];
      const u = ramp.fromLevel === 0 ? pts[i].u : 1 - pts[i].u;
      const lift = Math.max(0, Math.min(1, (u - 0.50) / 0.36));
      const sx = 2.6 * lift;
      const sy = 3.4 * lift;
      const rp = i >= sRight && i <= eRight ? rightAll[i] : [pts[i].x, pts[i].y];
      const lp = i >= sLeft && i <= eLeft ? leftAll[i] : [pts[i].x, pts[i].y];
      sr.push([rp[0] + sx, rp[1] + sy]);
      sl.push([lp[0] + sx, lp[1] + sy]);
    }
    ramp.elevatedShadowPolygon = [...sr, ...sl.reverse()];
  } else {
    ramp.elevatedShadowPolygon = null;
  }

  // Backwards-compatible summary polygons & polylines
  const gVisIdx = sliceIndicesByUElev(pts, ramp.fromLevel, fillStart, fillEnd, 0.0, 0.52);
  const eVisIdx = sliceIndicesByUElev(pts, ramp.fromLevel, fillStart, fillEnd, 0.48, 1.0);
  ramp.groundVisualPolygon = buildStripPoly(gVisIdx) || ramp.groundPolygon;
  ramp.elevatedVisualPolygon = buildStripPoly(eVisIdx) || ramp.elevatedPolygon;

  const gR = sliceIndicesByUElev(pts, ramp.fromLevel, sRight, eRight, 0.0, 0.52).map((i) => rightAll[i]);
  const gL = sliceIndicesByUElev(pts, ramp.fromLevel, sLeft, eLeft, 0.0, 0.52).map((i) => leftAll[i]);
  const eR = sliceIndicesByUElev(pts, ramp.fromLevel, sRight, eRight, 0.48, 1.0).map((i) => rightAll[i]);
  const eL = sliceIndicesByUElev(pts, ramp.fromLevel, sLeft, eLeft, 0.48, 1.0).map((i) => leftAll[i]);
  ramp.groundEdgePolylines = [gR, gL];
  ramp.elevatedEdgePolylines = [eR, eL];
}

export function buildRampGeometry(opts) {
  const {
    id,
    points,
    width = 6.4,
    fromLevel,
    toLevel,
    lanesPerDir = 1,
    isOneWay = true,
    roadClass = ROAD_CLASS.RAMP,
  } = opts;
  const pts = resamplePolyline(points, 2.2);
  const gPts = sliceByUElev(pts, fromLevel, 0.0, 0.70);
  const ePts = sliceByUElev(pts, fromLevel, 0.30, 1.0);

  const groundPolygon = buildRibbonPolygon(gPts, width);
  const elevatedPolygon = buildRibbonPolygon(ePts, width);

  const meta = ROAD_CLASS_META[roadClass] || ROAD_CLASS_META[ROAD_CLASS.RAMP];
  const lanes = [];
  const elevationSegments = [];
  for (let i = 0; i < pts.length - 1; i++) {
    const a = pts[i];
    const b = pts[i + 1];
    const dx = b.x - a.x;
    const dy = b.y - a.y;
    const len = Math.hypot(dx, dy) || 1;
    const dirX = dx / len;
    const dirY = dy / len;
    const uElev1 = fromLevel === 0 ? a.u : 1 - a.u;
    const uElev2 = fromLevel === 0 ? b.u : 1 - b.u;
    const uMid = (uElev1 + uElev2) * 0.5;

    elevationSegments.push({
      x1: a.x,
      y1: a.y,
      x2: b.x,
      y2: b.y,
      uElev1,
      uElev2,
      width,
      dirX,
      dirY,
    });

    if (uMid <= 0.70) {
      lanes.push({
        x1: a.x,
        y1: a.y,
        x2: b.x,
        y2: b.y,
        width,
        dirX,
        dirY,
        isTwoWay: !isOneWay,
        isOneWay,
        isDividerSolid: false,
        lanesPerDir,
        level: 0,
        roadClass,
        lanePriority: meta.lanePriority,
      });
    }
    if (uMid >= 0.30) {
      lanes.push({
        x1: a.x,
        y1: a.y,
        x2: b.x,
        y2: b.y,
        width,
        dirX,
        dirY,
        isTwoWay: !isOneWay,
        isOneWay,
        isDividerSolid: false,
        lanesPerDir,
        level: 1,
        roadClass,
        lanePriority: meta.lanePriority,
      });
    }
  }

  const portalDir =
    fromLevel === 0 && toLevel === 1 ? 1 : fromLevel === 1 && toLevel === 0 ? -1 : 2;

  const ramp = {
    id,
    width,
    fromLevel,
    toLevel,
    portalDir,
    roadClass,
    groundPolygon,
    elevatedPolygon,
    groundVisualPolygon: groundPolygon,
    elevatedVisualPolygon: elevatedPolygon,
    groundVisualStrips: [],
    elevatedVisualStrips: [],
    groundEdgePolylines: [[], []],
    elevatedEdgePolylines: [[], []],
    groundEdgeSegments: [],
    elevatedEdgeSegments: [],
    startOuterTrim: 0,
    startInnerTrim: 0,
    endOuterTrim: 0,
    endInnerTrim: 0,
    startSide: 1,
    endSide: 1,
    arrowStartIdx: Math.min(pts.length - 2, 10),
    arrowEndIdx: Math.max(2, pts.length - 11),
    _pts: pts,
    lanes,
    elevationSegments,
    centerline: pts.map((p) => ({
      x: p.x,
      y: p.y,
      dx: p.dx,
      dy: p.dy,
      uElev: fromLevel === 0 ? p.u : 1 - p.u,
    })),
  };
  finalizeRampVisuals(ramp);
  return ramp;
}

/**
 * Build natural C1-continuous highway ramp-to-mainline transition geometry:
 *  - Monotonic C1 cubic-Bezier flare outer parapet (open polyline) + seamless asphalt fill
 *  - Smooth tangential concave U-fillet concrete gore bullnose parapet + paved gore deck
 *  - Collinear white dashed merge/diverge line aligned to mainline outer white edge line
 *  - Crisp V-shaped chevron gore zone sitting 100% inside the paved gore deck
 *  - Trims attached ramp's visual edges/ribbons cleanly to kJoin (outer) & kSplit (inner)
 */
export function buildRampTransition(opts) {
  const {
    kind = 'diverge', // 'diverge' (off-ramp) | 'merge' (on-ramp)
    level = 1,
    mainlineCenter,
    dir,
    mainlineHalfWidth,
    rampSide = 1, // +1 right of travel direction, -1 left
    rampWidth = 6.2,
    taperLen = 24,
    parallelLen = 10,
    ramp = null,
    rampCenterline: optCenterline = null,
    edgeInset = 0.35,
    goreCost = 9.0,
  } = opts;

  const rampCenterline = optCenterline || (ramp ? ramp.centerline : []);
  const mx = mainlineCenter[0];
  const my = mainlineCenter[1];
  const dLen = Math.hypot(dir[0], dir[1]) || 1;
  const dx = dir[0] / dLen;
  const dy = dir[1] / dLen;
  const rx = -dy;
  const ry = dx;
  const ox = rx * rampSide;
  const oy = ry * rampSide;

  const pt = (s, off) => [mx + dx * s + ox * off, my + dy * s + oy * off];
  const hw = mainlineHalfWidth;
  const rhw = rampWidth * 0.5;
  const innerLap = Math.max(0.4, hw - 1.8);
  const flareSpan = Math.max(14, taperLen + parallelLen * 0.45);
  const dirSign = kind === 'diverge' ? 1 : -1;

  const empty = {
    level,
    kind,
    auxiliaryPolygon: null,
    flareOuterEdge: null,
    goreDeckPolygon: null,
    goreBullnoseEdge: null,
    mergeLine: null,
    goreZone: null,
  };
  if (!rampCenterline || rampCenterline.length < 6) return empty;

  const n = rampCenterline.length;
  const samples = [];
  for (let step = 0; step < n; step++) {
    const idx = kind === 'diverge' ? step : n - 1 - step;
    const p = rampCenterline[idx];
    const outX = -p.dy * rampSide;
    const outY = p.dx * rampSide;
    const exOut = p.x + outX * rhw;
    const eyOut = p.y + outY * rhw;
    const exIn = p.x - outX * rhw;
    const eyIn = p.y - outY * rhw;
    const inWhiteX = p.x - outX * (rhw - 0.35);
    const inWhiteY = p.y - outY * (rhw - 0.35);
    const sOut = (exOut - mx) * dx + (eyOut - my) * dy;
    const latOut = (exOut - mx) * ox + (eyOut - my) * oy;
    const sIn = (exIn - mx) * dx + (eyIn - my) * dy;
    const gapIn = (exIn - mx) * ox + (eyIn - my) * oy - hw;
    const sWhite = (inWhiteX - mx) * dx + (inWhiteY - my) * dy;
    const gapWhite = (inWhiteX - mx) * ox + (inWhiteY - my) * oy - (hw - edgeInset);
    samples.push({
      p,
      exOut,
      eyOut,
      exIn,
      eyIn,
      inWhiteX,
      inWhiteY,
      sOut,
      latOut,
      sIn,
      gapIn,
      sWhite,
      gapWhite,
    });
  }

  // 1. Exact physical nose kNose (first sample where ramp inner curb clears mainline curb)
  let kNose = -1;
  for (let k = 1; k < samples.length - 2; k++) {
    if (samples[k].gapIn >= 0.0) {
      kNose = k;
      break;
    }
  }
  if (kNose < 1) kNose = Math.min(samples.length - 3, 4);

  // Interpolated exact crossing point where ramp inner curb meets lat = hw
  const prevN = samples[kNose - 1];
  const curN = samples[kNose];
  const fracN =
    curN.gapIn > prevN.gapIn + 1e-6
      ? Math.max(0, Math.min(1, (0 - prevN.gapIn) / (curN.gapIn - prevN.gapIn)))
      : 0;
  const sNose = prevN.sIn + (curN.sIn - prevN.sIn) * fracN;

  // Interpolated painted gore tip where ramp inner white edge line crosses mainline white edge line
  let kTip = kNose;
  for (let k = 1; k < samples.length - 2; k++) {
    if (samples[k].gapWhite >= 0.0) {
      kTip = k;
      break;
    }
  }
  const prevT = samples[kTip - 1];
  const curT = samples[kTip];
  const fracT =
    curT.gapWhite > prevT.gapWhite + 1e-6
      ? Math.max(0, Math.min(1, (0 - prevT.gapWhite) / (curT.gapWhite - prevT.gapWhite)))
      : 0;
  const sPaintedTip = prevT.sWhite + (curT.sWhite - prevT.sWhite) * fracT;

  // 2. Outer flare join station kJoin (where ramp outer guardrail picks up C1-tangentially from Bezier flare)
  const kJoin = Math.min(samples.length - 3, kNose + 1);
  const join = samples[kJoin];
  const tJoinX = join.p.dx * dirSign;
  const tJoinY = join.p.dy * dirSign;
  const tJoinLat = tJoinX * ox + tJoinY * oy;
  const extraLat = Math.max(0.5, join.latOut - hw);

  // Monotonic C1 cubic Bezier from mainline outer curb (sTaper, hw) smoothly into (join.exOut, join.eyOut)
  const sTaper = join.sOut - dirSign * flareSpan;
  const d2 = Math.min(flareSpan * 0.45, Math.max(2.6, (extraLat / Math.max(0.28, tJoinLat)) * 0.72));
  let flareOuterEdge;
  if (kind === 'diverge') {
    const p0 = pt(sTaper, hw);
    const p1 = pt(sTaper + flareSpan * 0.48, hw);
    const p2 = [join.exOut - tJoinX * d2, join.eyOut - tJoinY * d2];
    const p3 = [join.exOut, join.eyOut];
    flareOuterEdge = sampleCubicBezier(p0, p1, p2, p3, 20);
  } else {
    const p0 = [join.exOut, join.eyOut];
    const p1 = [join.exOut - tJoinX * d2, join.eyOut - tJoinY * d2];
    const p2 = pt(sTaper - flareSpan * 0.48, hw);
    const p3 = pt(sTaper, hw);
    flareOuterEdge = sampleCubicBezier(p0, p1, p2, p3, 20);
  }

  // Tuck Pass B asphalt fill 1 step into ramp body past kJoin to prevent sub-pixel cracks
  const joinNext = samples[Math.min(samples.length - 1, kJoin + 1)];
  let auxiliaryPolygon;
  if (kind === 'diverge') {
    auxiliaryPolygon = [
      ...flareOuterEdge,
      [joinNext.exOut, joinNext.eyOut],
      [joinNext.p.x, joinNext.p.y],
      [join.p.x, join.p.y],
      pt(sNose, innerLap),
      pt(sTaper, innerLap),
    ];
  } else {
    auxiliaryPolygon = [
      [join.p.x, join.p.y],
      [joinNext.p.x, joinNext.p.y],
      [joinNext.exOut, joinNext.eyOut],
      ...flareOuterEdge,
      pt(sTaper, innerLap),
      pt(sNose, innerLap),
    ];
  }

  // 3. Physical gore split station kSplit + smooth tangential concave U-fillet concrete parapet
  const targetSplitGap = taperLen >= 16 ? 3.5 : 2.9;
  let kSplit = Math.min(samples.length - 3, kNose + 3);
  for (let k = kNose + 2; k < samples.length - 2; k++) {
    kSplit = k;
    if (samples[k].gapIn >= targetSplitGap || Math.abs(samples[k].sIn - sNose) >= 16.0) break;
  }
  const split = samples[kSplit];
  const tSplitX = split.p.dx * dirSign;
  const tSplitY = split.p.dy * dirSign;
  const sSplit = split.sIn;
  const ptMainSplit = pt(sSplit, hw);
  const ptRampSplit = [split.exIn, split.eyIn];
  const splitGap = Math.hypot(ptRampSplit[0] - ptMainSplit[0], ptRampSplit[1] - ptMainSplit[1]);
  const rFillet = Math.max(1.0, Math.min(splitGap * 0.62, Math.abs(sSplit - sNose) * 0.44));

  // Tangential concave U-fillet: enters mainline at ptMainSplit tangent to -dir*dirSign, leaves ramp at ptRampSplit tangent to +tSplit
  const c1 = [ptMainSplit[0] - dx * dirSign * rFillet, ptMainSplit[1] - dy * dirSign * rFillet];
  const c2 = [ptRampSplit[0] - tSplitX * rFillet, ptRampSplit[1] - tSplitY * rFillet];
  const goreBullnoseEdge = sampleCubicBezier(ptMainSplit, c1, c2, ptRampSplit, 14);

  // Paved gore crotch deck polygon bounded strictly on exterior by goreBullnoseEdge (zero overhang!)
  const rampCenterArc = [];
  for (let k = kNose; k <= kSplit; k++) {
    rampCenterArc.push([samples[k].p.x, samples[k].p.y]);
  }
  const goreDeckPolygon = [
    pt(sNose, innerLap),
    ...rampCenterArc,
    ...goreBullnoseEdge.slice().reverse(),
    pt(sSplit, innerLap),
  ];

  // 4. Collinear white dashed merge/diverge line aligned to mainline white outer edge (hw - edgeInset)
  const sMergeOuter = sTaper + dirSign * 1.2;
  const mA = pt(sMergeOuter, hw - edgeInset);
  const mB = pt(sPaintedTip, hw - edgeInset);
  const mergeLine =
    kind === 'diverge'
      ? { x1: mA[0], y1: mA[1], x2: mB[0], y2: mB[1], level, kind }
      : { x1: mB[0], y1: mB[1], x2: mA[0], y2: mA[1], level, kind };

  // 5. Painted white chevron gore V-wedge sitting 100% INSIDE the paved gore deck (clear of concrete U-fillet!)
  // Compute apex projection of goreBullnoseEdge along mainline so painted markings stop ~0.85m safely before parapet
  const apexPt = goreBullnoseEdge[Math.floor(goreBullnoseEdge.length * 0.5)];
  const sApex = (apexPt[0] - mx) * dx + (apexPt[1] - my) * dy;
  const sGoreMaxDist = Math.max(2.2, Math.abs(sApex - sPaintedTip) - 0.85);

  const goreRampPts = [];
  let sGoreLast = sPaintedTip;
  for (let k = kTip; k <= kSplit; k++) {
    const smp = samples[k];
    const distFromTip = (smp.sWhite - sPaintedTip) * dirSign;
    if (distFromTip < 0.25) continue;
    if (distFromTip > sGoreMaxDist) {
      // Interpolate exact cutoff at sGoreMaxDist along [k-1 -> k]
      const prev = samples[k - 1];
      const dPrev = (prev.sWhite - sPaintedTip) * dirSign;
      const frac = distFromTip > dPrev + 1e-6 ? Math.max(0, Math.min(1, (sGoreMaxDist - dPrev) / (distFromTip - dPrev))) : 0;
      goreRampPts.push([
        prev.inWhiteX + (smp.inWhiteX - prev.inWhiteX) * frac,
        prev.inWhiteY + (smp.inWhiteY - prev.inWhiteY) * frac,
      ]);
      sGoreLast = sPaintedTip + dirSign * sGoreMaxDist;
      break;
    }
    goreRampPts.push([smp.inWhiteX, smp.inWhiteY]);
    sGoreLast = smp.sWhite;
  }

  let goreZone = null;
  if (goreRampPts.length >= 1 && Math.abs(sGoreLast - sPaintedTip) >= 1.8) {
    const gorePoly = [pt(sPaintedTip, hw - edgeInset), ...goreRampPts, pt(sGoreLast, hw - edgeInset)];
    goreZone = {
      polygon: gorePoly,
      level,
      cost: goreCost,
      dirX: dx,
      dirY: dy,
      ox,
      oy,
      kind,
    };
  }

  // 6. Automatically trim attached ramp visual edges & arrow range cleanly to kJoin / kSplit
  if (ramp && ramp._pts) {
    if (kind === 'diverge') {
      ramp.startOuterTrim = Math.max(ramp.startOuterTrim || 0, kJoin);
      ramp.startInnerTrim = Math.max(ramp.startInnerTrim || 0, kSplit);
      ramp.startSide = rampSide;
      ramp.arrowStartIdx = Math.max(ramp.arrowStartIdx || 2, kSplit + 2);
    } else {
      ramp.endOuterTrim = Math.max(ramp.endOuterTrim || 0, kJoin);
      ramp.endInnerTrim = Math.max(ramp.endInnerTrim || 0, kSplit);
      ramp.endSide = rampSide;
      ramp.arrowEndIdx = Math.min(ramp.arrowEndIdx ?? (n - 3), n - 1 - kSplit - 2);
    }
    finalizeRampVisuals(ramp);
  }

  return {
    level,
    kind,
    auxiliaryPolygon,
    flareOuterEdge,
    goreDeckPolygon,
    goreBullnoseEdge,
    mergeLine,
    goreZone,
  };
}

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

function makeLane(x1, y1, x2, y2, width, opts = {}) {
  const dx = x2 - x1;
  const dy = y2 - y1;
  const len = Math.hypot(dx, dy) || 1;
  const isOneWay = Boolean(opts.isOneWay);
  const roadClass = opts.roadClass || ROAD_CLASS.COLLECTOR;
  const meta = ROAD_CLASS_META[roadClass] || ROAD_CLASS_META[ROAD_CLASS.COLLECTOR];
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
    isDividerSolid: !isOneWay && (opts.isDividerSolid !== undefined ? opts.isDividerSolid : (opts.lanesPerDir || 1) >= 2),
    lanesPerDir: opts.lanesPerDir || 1,
    level: opts.level || 0,
    roadClass,
    lanePriority: opts.lanePriority !== undefined ? opts.lanePriority : meta.lanePriority,
  };
}

function rectPoly(x1, y1, x2, y2) {
  return [
    [x1, y1],
    [x2, y1],
    [x2, y2],
    [x1, y2],
  ];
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

function buildDiamondPedestrianMap(W, H, V0_X, LV_W_X, V1_X, LV_E_X, V2_X, H0_Y, H2_Y, R_N_Y, R_S_Y, W_ART, W_COL, W_LOC, W_RAMP, trafficLights, junctions) {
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
    return { nw, ne, sw, se };
  };

  // Top row (H0)
  const c00 = makeBox(V0_X, H0_Y, W_COL, W_ART);
  const c01 = makeBox(LV_W_X, H0_Y, W_LOC, W_ART, { north: false, sig: false });
  const c02 = makeBox(V1_X, H0_Y, W_ART, W_ART);
  const c03 = makeBox(LV_E_X, H0_Y, W_LOC, W_ART, { north: false, sig: false });
  const c04 = makeBox(V2_X, H0_Y, W_COL, W_ART);
  addEdge(c01.nw, c01.ne);
  addEdge(c03.nw, c03.ne);

  // Bottom row (H2)
  const c20 = makeBox(V0_X, H2_Y, W_COL, W_ART);
  const c21 = makeBox(LV_W_X, H2_Y, W_LOC, W_ART, { south: false, sig: false });
  const c22 = makeBox(V1_X, H2_Y, W_ART, W_ART);
  const c23 = makeBox(LV_E_X, H2_Y, W_LOC, W_ART, { south: false, sig: false });
  const c24 = makeBox(V2_X, H2_Y, W_COL, W_ART);
  addEdge(c21.sw, c21.se);
  addEdge(c23.sw, c23.se);

  // Mid row (R_N_Y & R_S_Y): west/east local T-junctions + V1 diamond ramp intersections
  const mwN0 = makeBox(V0_X, R_N_Y, W_COL, W_LOC, { west: false, sig: false });
  const mwN1 = makeBox(LV_W_X, R_N_Y, W_LOC, W_LOC, { east: false, sig: false });
  addEdge(mwN0.nw, mwN0.sw);
  addEdge(mwN1.ne, mwN1.se);
  const mwS0 = makeBox(V0_X, R_S_Y, W_COL, W_LOC, { west: false, sig: false });
  const mwS1 = makeBox(LV_W_X, R_S_Y, W_LOC, W_LOC, { east: false, sig: false });
  addEdge(mwS0.nw, mwS0.sw);
  addEdge(mwS1.ne, mwS1.se);

  const meN3 = makeBox(LV_E_X, R_N_Y, W_LOC, W_LOC, { west: false, sig: false });
  const meN4 = makeBox(V2_X, R_N_Y, W_COL, W_LOC, { east: false, sig: false });
  addEdge(meN3.nw, meN3.sw);
  addEdge(meN4.ne, meN4.se);
  const meS3 = makeBox(LV_E_X, R_S_Y, W_LOC, W_LOC, { west: false, sig: false });
  const meS4 = makeBox(V2_X, R_S_Y, W_COL, W_LOC, { east: false, sig: false });
  addEdge(meS3.nw, meS3.sw);
  addEdge(meS4.ne, meS4.se);

  // Diamond ramp junctions on V1: crosswalks across V1 only on outer sides (no ramp crossing, no isolated island)
  const vOffV1 = W_ART * 0.5 + SIDE_OFF;
  const hOffRamp = W_RAMP * 0.5 + SIDE_OFF;
  const rnNW = addNode(V1_X - vOffV1, R_N_Y - hOffRamp, { isCorner: true });
  const rnNE = addNode(V1_X + vOffV1, R_N_Y - hOffRamp, { isCorner: true });
  addCw(rnNW, rnNE, W_ART * 0.5, V1_X, R_N_Y, true);
  const rsSW = addNode(V1_X - vOffV1, R_S_Y + hOffRamp, { isCorner: true });
  const rsSE = addNode(V1_X + vOffV1, R_S_Y + hOffRamp, { isCorner: true });
  addCw(rsSW, rsSE, W_ART * 0.5, V1_X, R_S_Y, true);

  // Horizontal links H0 & H2
  for (const [L, R] of [
    [c00, c01], [c01, c02], [c02, c03], [c03, c04],
    [c20, c21], [c21, c22], [c22, c23], [c23, c24],
    [mwN0, mwN1], [mwS0, mwS1], [meN3, meN4], [meS3, meS4],
  ]) {
    addEdge(L.ne, R.nw);
    addEdge(L.se, R.sw);
  }

  // Vertical links
  for (const col of [
    [c00, mwN0, mwS0, c20],
    [c01, mwN1, mwS1, c21],
    [c03, meN3, meS3, c23],
    [c04, meN4, meS4, c24],
  ]) {
    for (let i = 0; i < col.length - 1; i++) {
      addEdge(col[i].sw, col[i + 1].nw);
      addEdge(col[i].se, col[i + 1].ne);
    }
  }
  addEdge(c02.sw, rnNW);
  addEdge(c02.se, rnNE);
  addEdge(rsSW, c22.nw);
  addEdge(rsSE, c22.ne);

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
    expand(-6, H0_Y, W + 6, H0_Y, W_ART),
    expand(-6, H2_Y, W + 6, H2_Y, W_ART),
    expand(V0_X, -6, V0_X, H + 6, W_COL),
    expand(V1_X, -6, V1_X, H + 6, W_ART),
    expand(V2_X, -6, V2_X, H + 6, W_COL),
    expand(LV_W_X, H0_Y, LV_W_X, H2_Y, W_LOC),
    expand(LV_E_X, H0_Y, LV_E_X, H2_Y, W_LOC),
    expand(V0_X, R_N_Y, LV_W_X, R_N_Y, W_LOC),
    expand(V0_X, R_S_Y, LV_W_X, R_S_Y, W_LOC),
    expand(LV_E_X, R_N_Y, V2_X, R_N_Y, W_LOC),
    expand(LV_E_X, R_S_Y, V2_X, R_S_Y, W_LOC),
  ];

  // Outer boundary stubs so pedestrians stroll along edge avenues too
  for (const [y, row] of [[H0_Y, [c00, c04]], [H2_Y, [c20, c24]]]) {
    const hOff = W_ART * 0.5 + SIDE_OFF;
    addEdge(addNode(6, y - hOff, { isBoundary: true }), row[0].nw);
    addEdge(addNode(6, y + hOff, { isBoundary: true }), row[0].sw);
    addEdge(row[1].ne, addNode(W - 6, y - hOff, { isBoundary: true }));
    addEdge(row[1].se, addNode(W - 6, y + hOff, { isBoundary: true }));
  }

  return { sidewalkPolygons, sidewalkGraph: { nodes, edges }, crosswalks };
}

export function buildHierarchicalCityScenario() {
  const W = 460;
  const H = 320;
  const W_EXP = 7.6;   // one-way 2-lane carriageway (x2)
  const W_ART = 15.2;  // two-way 4-lane arterial
  const W_COL = 11.4;  // two-way 2-lane collector
  const W_LOC = 9.2;   // two-way narrow local street
  const W_RAMP = 6.4;  // one-way 1-lane ramp

  const H0_Y = 50;
  const H2_Y = 270;
  const EXP_WB_Y = 154.0; // outer WB = 152.1, inner WB = 155.9
  const EXP_EB_Y = 166.0; // inner EB = 164.1, outer EB = 167.9
  const R_N_Y = 112;
  const R_S_Y = 208;

  const V0_X = 56;
  const LV_W_X = 112;
  const V1_X = 230;
  const LV_E_X = 348;
  const V2_X = 404;

  // Ground road polygons (level = 0)
  const roadPolygons = [
    makeSegmentPoly(-6, H0_Y, W + 6, H0_Y, W_ART),
    makeSegmentPoly(-6, H2_Y, W + 6, H2_Y, W_ART),
    makeSegmentPoly(V0_X, -6, V0_X, H + 6, W_COL),
    makeSegmentPoly(V1_X, -6, V1_X, H + 6, W_ART),
    makeSegmentPoly(V2_X, -6, V2_X, H + 6, W_COL),
    makeSegmentPoly(LV_W_X, H0_Y, LV_W_X, H2_Y, W_LOC),
    makeSegmentPoly(LV_E_X, H0_Y, LV_E_X, H2_Y, W_LOC),
    makeSegmentPoly(V0_X, R_N_Y, LV_W_X, R_N_Y, W_LOC),
    makeSegmentPoly(V0_X, R_S_Y, LV_W_X, R_S_Y, W_LOC),
    makeSegmentPoly(LV_E_X, R_N_Y, V2_X, R_N_Y, W_LOC),
    makeSegmentPoly(LV_E_X, R_S_Y, V2_X, R_S_Y, W_LOC),
  ];

  // Elevated expressway dual carriageway (level = 1)
  const elevatedRoadPolygons = [
    makeSegmentPoly(-6, EXP_WB_Y, W + 6, EXP_WB_Y, W_EXP),
    makeSegmentPoly(-6, EXP_EB_Y, W + 6, EXP_EB_Y, W_EXP),
  ];

  // 4 diamond interchange ramps on V1 (x = 230)
  const wbOffPts = [
    [322, 152.1],
    ...sampleCubicBezier([318, 152.1], [292, 152.1], [276, R_N_Y], [250, R_N_Y], 28),
    [230, R_N_Y],
  ];
  const wbOnPts = [
    [230, R_N_Y],
    ...sampleCubicBezier([210, R_N_Y], [184, R_N_Y], [168, 152.1], [142, 152.1], 28),
    [138, 152.1],
  ];
  const ebOffPts = [
    [138, 167.9],
    ...sampleCubicBezier([142, 167.9], [168, 167.9], [184, R_S_Y], [210, R_S_Y], 28),
    [230, R_S_Y],
  ];
  const ebOnPts = [
    [230, R_S_Y],
    ...sampleCubicBezier([250, R_S_Y], [276, R_S_Y], [292, 167.9], [318, 167.9], 28),
    [322, 167.9],
  ];

  const ramps = [
    buildRampGeometry({ id: 'wb-off', points: wbOffPts, width: W_RAMP, fromLevel: 1, toLevel: 0 }),
    buildRampGeometry({ id: 'wb-on', points: wbOnPts, width: W_RAMP, fromLevel: 0, toLevel: 1 }),
    buildRampGeometry({ id: 'eb-off', points: ebOffPts, width: W_RAMP, fromLevel: 1, toLevel: 0 }),
    buildRampGeometry({ id: 'eb-on', points: ebOnPts, width: W_RAMP, fromLevel: 0, toLevel: 1 }),
  ];

  // Natural flared acceleration/deceleration transitions & gore markings on L1 expressway
  const goreZones = [];
  const mergeLines = [];
  const rampTransitions = [];
  const addExpTransition = (ramp, kind, mx, my, dir) => {
    const tr = buildRampTransition({
      kind,
      level: 1,
      mainlineCenter: [mx, my],
      dir,
      mainlineHalfWidth: W_EXP * 0.5,
      rampSide: 1,
      rampWidth: W_RAMP,
      taperLen: 20,
      parallelLen: 10,
      ramp,
      edgeInset: 0.35,
      goreCost: 8.0,
    });
    rampTransitions.push(tr);
    if (tr.mergeLine) mergeLines.push(tr.mergeLine);
    if (tr.goreZone) goreZones.push(tr.goreZone);
  };
  addExpTransition(ramps[0], 'diverge', 322, EXP_WB_Y, [-1, 0]);
  addExpTransition(ramps[1], 'merge', 138, EXP_WB_Y, [-1, 0]);
  addExpTransition(ramps[2], 'diverge', 138, EXP_EB_Y, [1, 0]);
  addExpTransition(ramps[3], 'merge', 322, EXP_EB_Y, [1, 0]);

  // Ground intersections open zones
  const openZones = [
    rectanglePolygon(V0_X, H0_Y, 16.4, 20.0, 0),
    rectanglePolygon(LV_W_X, H0_Y, 14.0, 20.0, 0),
    rectanglePolygon(V1_X, H0_Y, 20.4, 20.4, 0),
    rectanglePolygon(LV_E_X, H0_Y, 14.0, 20.0, 0),
    rectanglePolygon(V2_X, H0_Y, 16.4, 20.0, 0),

    rectanglePolygon(V0_X, H2_Y, 16.4, 20.0, 0),
    rectanglePolygon(LV_W_X, H2_Y, 14.0, 20.0, 0),
    rectanglePolygon(V1_X, H2_Y, 20.4, 20.4, 0),
    rectanglePolygon(LV_E_X, H2_Y, 14.0, 20.0, 0),
    rectanglePolygon(V2_X, H2_Y, 16.4, 20.0, 0),

    rectanglePolygon(V0_X, R_N_Y, 16.4, 14.0, 0),
    rectanglePolygon(LV_W_X, R_N_Y, 14.0, 14.0, 0),
    rectanglePolygon(V1_X, R_N_Y, 20.4, 13.6, 0),
    rectanglePolygon(LV_E_X, R_N_Y, 14.0, 14.0, 0),
    rectanglePolygon(V2_X, R_N_Y, 16.4, 14.0, 0),

    rectanglePolygon(V0_X, R_S_Y, 16.4, 14.0, 0),
    rectanglePolygon(LV_W_X, R_S_Y, 14.0, 14.0, 0),
    rectanglePolygon(V1_X, R_S_Y, 20.4, 13.6, 0),
    rectanglePolygon(LV_E_X, R_S_Y, 14.0, 14.0, 0),
    rectanglePolygon(V2_X, R_S_Y, 16.4, 14.0, 0),
  ];

  // Ground lane metadata (trimmed cleanly outside open zones)
  const lanes = [
    // L4 Expressway (level 1, one-way 2 lanes per deck)
    makeLane(W + 6, EXP_WB_Y, -6, EXP_WB_Y, W_EXP, { level: 1, isOneWay: true, lanesPerDir: 2, roadClass: ROAD_CLASS.EXPRESSWAY }),
    makeLane(-6, EXP_EB_Y, W + 6, EXP_EB_Y, W_EXP, { level: 1, isOneWay: true, lanesPerDir: 2, roadClass: ROAD_CLASS.EXPRESSWAY }),

    // L3 H0 (y=50) & H2 (y=270)
    makeLane(0, H0_Y, V0_X - 9, H0_Y, W_ART, { lanesPerDir: 2, roadClass: ROAD_CLASS.ARTERIAL }),
    makeLane(V0_X + 9, H0_Y, LV_W_X - 7, H0_Y, W_ART, { lanesPerDir: 2, roadClass: ROAD_CLASS.ARTERIAL }),
    makeLane(LV_W_X + 7, H0_Y, V1_X - 10, H0_Y, W_ART, { lanesPerDir: 2, roadClass: ROAD_CLASS.ARTERIAL }),
    makeLane(V1_X + 10, H0_Y, LV_E_X - 7, H0_Y, W_ART, { lanesPerDir: 2, roadClass: ROAD_CLASS.ARTERIAL }),
    makeLane(LV_E_X + 7, H0_Y, V2_X - 9, H0_Y, W_ART, { lanesPerDir: 2, roadClass: ROAD_CLASS.ARTERIAL }),
    makeLane(V2_X + 9, H0_Y, W, H0_Y, W_ART, { lanesPerDir: 2, roadClass: ROAD_CLASS.ARTERIAL }),

    makeLane(0, H2_Y, V0_X - 9, H2_Y, W_ART, { lanesPerDir: 2, roadClass: ROAD_CLASS.ARTERIAL }),
    makeLane(V0_X + 9, H2_Y, LV_W_X - 7, H2_Y, W_ART, { lanesPerDir: 2, roadClass: ROAD_CLASS.ARTERIAL }),
    makeLane(LV_W_X + 7, H2_Y, V1_X - 10, H2_Y, W_ART, { lanesPerDir: 2, roadClass: ROAD_CLASS.ARTERIAL }),
    makeLane(V1_X + 10, H2_Y, LV_E_X - 7, H2_Y, W_ART, { lanesPerDir: 2, roadClass: ROAD_CLASS.ARTERIAL }),
    makeLane(LV_E_X + 7, H2_Y, V2_X - 9, H2_Y, W_ART, { lanesPerDir: 2, roadClass: ROAD_CLASS.ARTERIAL }),
    makeLane(V2_X + 9, H2_Y, W, H2_Y, W_ART, { lanesPerDir: 2, roadClass: ROAD_CLASS.ARTERIAL }),

    // L3 V1 (x=230, passes beneath expressway)
    makeLane(V1_X, 0, V1_X, H0_Y - 10, W_ART, { lanesPerDir: 2, roadClass: ROAD_CLASS.ARTERIAL }),
    makeLane(V1_X, H0_Y + 10, V1_X, R_N_Y - 7, W_ART, { lanesPerDir: 2, roadClass: ROAD_CLASS.ARTERIAL }),
    makeLane(V1_X, R_N_Y + 7, V1_X, R_S_Y - 7, W_ART, { lanesPerDir: 2, roadClass: ROAD_CLASS.ARTERIAL }),
    makeLane(V1_X, R_S_Y + 7, V1_X, H2_Y - 10, W_ART, { lanesPerDir: 2, roadClass: ROAD_CLASS.ARTERIAL }),
    makeLane(V1_X, H2_Y + 10, V1_X, H, W_ART, { lanesPerDir: 2, roadClass: ROAD_CLASS.ARTERIAL }),

    // L2 Collectors V0 & V2
    makeLane(V0_X, 0, V0_X, H0_Y - 10, W_COL, { roadClass: ROAD_CLASS.COLLECTOR }),
    makeLane(V0_X, H0_Y + 10, V0_X, R_N_Y - 7, W_COL, { roadClass: ROAD_CLASS.COLLECTOR }),
    makeLane(V0_X, R_N_Y + 7, V0_X, R_S_Y - 7, W_COL, { roadClass: ROAD_CLASS.COLLECTOR }),
    makeLane(V0_X, R_S_Y + 7, V0_X, H2_Y - 10, W_COL, { roadClass: ROAD_CLASS.COLLECTOR }),
    makeLane(V0_X, H2_Y + 10, V0_X, H, W_COL, { roadClass: ROAD_CLASS.COLLECTOR }),

    makeLane(V2_X, 0, V2_X, H0_Y - 10, W_COL, { roadClass: ROAD_CLASS.COLLECTOR }),
    makeLane(V2_X, H0_Y + 10, V2_X, R_N_Y - 7, W_COL, { roadClass: ROAD_CLASS.COLLECTOR }),
    makeLane(V2_X, R_N_Y + 7, V2_X, R_S_Y - 7, W_COL, { roadClass: ROAD_CLASS.COLLECTOR }),
    makeLane(V2_X, R_S_Y + 7, V2_X, H2_Y - 10, W_COL, { roadClass: ROAD_CLASS.COLLECTOR }),
    makeLane(V2_X, H2_Y + 10, V2_X, H, W_COL, { roadClass: ROAD_CLASS.COLLECTOR }),

    // L1 Local streets LV_W, LV_E & short horizontal spurs
    makeLane(LV_W_X, H0_Y + 10, LV_W_X, R_N_Y - 7, W_LOC, { roadClass: ROAD_CLASS.LOCAL }),
    makeLane(LV_W_X, R_N_Y + 7, LV_W_X, R_S_Y - 7, W_LOC, { roadClass: ROAD_CLASS.LOCAL }),
    makeLane(LV_W_X, R_S_Y + 7, LV_W_X, H2_Y - 10, W_LOC, { roadClass: ROAD_CLASS.LOCAL }),
    makeLane(LV_E_X, H0_Y + 10, LV_E_X, R_N_Y - 7, W_LOC, { roadClass: ROAD_CLASS.LOCAL }),
    makeLane(LV_E_X, R_N_Y + 7, LV_E_X, R_S_Y - 7, W_LOC, { roadClass: ROAD_CLASS.LOCAL }),
    makeLane(LV_E_X, R_S_Y + 7, LV_E_X, H2_Y - 10, W_LOC, { roadClass: ROAD_CLASS.LOCAL }),

    makeLane(V0_X + 8, R_N_Y, LV_W_X - 7, R_N_Y, W_LOC, { roadClass: ROAD_CLASS.LOCAL }),
    makeLane(V0_X + 8, R_S_Y, LV_W_X - 7, R_S_Y, W_LOC, { roadClass: ROAD_CLASS.LOCAL }),
    makeLane(LV_E_X + 7, R_N_Y, V2_X - 8, R_N_Y, W_LOC, { roadClass: ROAD_CLASS.LOCAL }),
    makeLane(LV_E_X + 7, R_S_Y, V2_X - 8, R_S_Y, W_LOC, { roadClass: ROAD_CLASS.LOCAL }),
  ];

  // Junction definitions with exact roadClass & one-way ramp leg permissions
  const make4 = (ewHalf, nsHalf, ewLpd, nsLpd, ewCls, nsCls) => [
    { dirX: 1, dirY: 0, halfRoad: ewHalf, lanesPerDir: ewLpd, mouthDist: nsHalf + 1.6, roadClass: ewCls },
    { dirX: -1, dirY: 0, halfRoad: ewHalf, lanesPerDir: ewLpd, mouthDist: nsHalf + 1.6, roadClass: ewCls },
    { dirX: 0, dirY: 1, halfRoad: nsHalf, lanesPerDir: nsLpd, mouthDist: ewHalf + 1.6, roadClass: nsCls },
    { dirX: 0, dirY: -1, halfRoad: nsHalf, lanesPerDir: nsLpd, mouthDist: ewHalf + 1.6, roadClass: nsCls },
  ];

  const junctions = [
    // Signalized arterial/collector junctions
    { x: V0_X, y: H0_Y, level: 0, boxRadius: 11.2, legs: make4(W_ART * 0.5, W_COL * 0.5, 2, 1, ROAD_CLASS.ARTERIAL, ROAD_CLASS.COLLECTOR) },
    { x: V1_X, y: H0_Y, level: 0, boxRadius: 11.8, legs: make4(W_ART * 0.5, W_ART * 0.5, 2, 2, ROAD_CLASS.ARTERIAL, ROAD_CLASS.ARTERIAL) },
    { x: V2_X, y: H0_Y, level: 0, boxRadius: 11.2, legs: make4(W_ART * 0.5, W_COL * 0.5, 2, 1, ROAD_CLASS.ARTERIAL, ROAD_CLASS.COLLECTOR) },
    { x: V0_X, y: H2_Y, level: 0, boxRadius: 11.2, legs: make4(W_ART * 0.5, W_COL * 0.5, 2, 1, ROAD_CLASS.ARTERIAL, ROAD_CLASS.COLLECTOR) },
    { x: V1_X, y: H2_Y, level: 0, boxRadius: 11.8, legs: make4(W_ART * 0.5, W_ART * 0.5, 2, 2, ROAD_CLASS.ARTERIAL, ROAD_CLASS.ARTERIAL) },
    { x: V2_X, y: H2_Y, level: 0, boxRadius: 11.2, legs: make4(W_ART * 0.5, W_COL * 0.5, 2, 1, ROAD_CLASS.ARTERIAL, ROAD_CLASS.COLLECTOR) },

    // Signalized Diamond Ramp Terminals on V1
    {
      x: V1_X, y: R_N_Y, level: 0, boxRadius: 11.2,
      legs: [
        { dirX: 1, dirY: 0, halfRoad: W_RAMP * 0.5, lanesPerDir: 1, mouthDist: W_ART * 0.5 + 1.6, roadClass: ROAD_CLASS.RAMP, isOneWay: true, allowIn: true, allowOut: false },
        { dirX: -1, dirY: 0, halfRoad: W_RAMP * 0.5, lanesPerDir: 1, mouthDist: W_ART * 0.5 + 1.6, roadClass: ROAD_CLASS.RAMP, isOneWay: true, allowIn: false, allowOut: true },
        { dirX: 0, dirY: 1, halfRoad: W_ART * 0.5, lanesPerDir: 2, mouthDist: W_RAMP * 0.5 + 1.6, roadClass: ROAD_CLASS.ARTERIAL },
        { dirX: 0, dirY: -1, halfRoad: W_ART * 0.5, lanesPerDir: 2, mouthDist: W_RAMP * 0.5 + 1.6, roadClass: ROAD_CLASS.ARTERIAL },
      ],
    },
    {
      x: V1_X, y: R_S_Y, level: 0, boxRadius: 11.2,
      legs: [
        { dirX: 1, dirY: 0, halfRoad: W_RAMP * 0.5, lanesPerDir: 1, mouthDist: W_ART * 0.5 + 1.6, roadClass: ROAD_CLASS.RAMP, isOneWay: true, allowIn: false, allowOut: true },
        { dirX: -1, dirY: 0, halfRoad: W_RAMP * 0.5, lanesPerDir: 1, mouthDist: W_ART * 0.5 + 1.6, roadClass: ROAD_CLASS.RAMP, isOneWay: true, allowIn: true, allowOut: false },
        { dirX: 0, dirY: 1, halfRoad: W_ART * 0.5, lanesPerDir: 2, mouthDist: W_RAMP * 0.5 + 1.6, roadClass: ROAD_CLASS.ARTERIAL },
        { dirX: 0, dirY: -1, halfRoad: W_ART * 0.5, lanesPerDir: 2, mouthDist: W_RAMP * 0.5 + 1.6, roadClass: ROAD_CLASS.ARTERIAL },
      ],
    },

    // Unsignalized hierarchical junctions (Local yields to Arterial/Collector)
    {
      x: LV_W_X, y: H0_Y, level: 0, boxRadius: 10.6,
      legs: [
        { dirX: 1, dirY: 0, halfRoad: W_ART * 0.5, lanesPerDir: 2, mouthDist: W_LOC * 0.5 + 1.6, roadClass: ROAD_CLASS.ARTERIAL },
        { dirX: -1, dirY: 0, halfRoad: W_ART * 0.5, lanesPerDir: 2, mouthDist: W_LOC * 0.5 + 1.6, roadClass: ROAD_CLASS.ARTERIAL },
        { dirX: 0, dirY: 1, halfRoad: W_LOC * 0.5, lanesPerDir: 1, mouthDist: W_ART * 0.5 + 1.6, roadClass: ROAD_CLASS.LOCAL },
      ],
    },
    {
      x: LV_E_X, y: H0_Y, level: 0, boxRadius: 10.6,
      legs: [
        { dirX: 1, dirY: 0, halfRoad: W_ART * 0.5, lanesPerDir: 2, mouthDist: W_LOC * 0.5 + 1.6, roadClass: ROAD_CLASS.ARTERIAL },
        { dirX: -1, dirY: 0, halfRoad: W_ART * 0.5, lanesPerDir: 2, mouthDist: W_LOC * 0.5 + 1.6, roadClass: ROAD_CLASS.ARTERIAL },
        { dirX: 0, dirY: 1, halfRoad: W_LOC * 0.5, lanesPerDir: 1, mouthDist: W_ART * 0.5 + 1.6, roadClass: ROAD_CLASS.LOCAL },
      ],
    },
    {
      x: LV_W_X, y: H2_Y, level: 0, boxRadius: 10.6,
      legs: [
        { dirX: 1, dirY: 0, halfRoad: W_ART * 0.5, lanesPerDir: 2, mouthDist: W_LOC * 0.5 + 1.6, roadClass: ROAD_CLASS.ARTERIAL },
        { dirX: -1, dirY: 0, halfRoad: W_ART * 0.5, lanesPerDir: 2, mouthDist: W_LOC * 0.5 + 1.6, roadClass: ROAD_CLASS.ARTERIAL },
        { dirX: 0, dirY: -1, halfRoad: W_LOC * 0.5, lanesPerDir: 1, mouthDist: W_ART * 0.5 + 1.6, roadClass: ROAD_CLASS.LOCAL },
      ],
    },
    {
      x: LV_E_X, y: H2_Y, level: 0, boxRadius: 10.6,
      legs: [
        { dirX: 1, dirY: 0, halfRoad: W_ART * 0.5, lanesPerDir: 2, mouthDist: W_LOC * 0.5 + 1.6, roadClass: ROAD_CLASS.ARTERIAL },
        { dirX: -1, dirY: 0, halfRoad: W_ART * 0.5, lanesPerDir: 2, mouthDist: W_LOC * 0.5 + 1.6, roadClass: ROAD_CLASS.ARTERIAL },
        { dirX: 0, dirY: -1, halfRoad: W_LOC * 0.5, lanesPerDir: 1, mouthDist: W_ART * 0.5 + 1.6, roadClass: ROAD_CLASS.LOCAL },
      ],
    },
    {
      x: V0_X, y: R_N_Y, level: 0, boxRadius: 9.0,
      legs: [
        { dirX: 1, dirY: 0, halfRoad: W_LOC * 0.5, lanesPerDir: 1, mouthDist: W_COL * 0.5 + 1.6, roadClass: ROAD_CLASS.LOCAL },
        { dirX: 0, dirY: 1, halfRoad: W_COL * 0.5, lanesPerDir: 1, mouthDist: W_LOC * 0.5 + 1.6, roadClass: ROAD_CLASS.COLLECTOR },
        { dirX: 0, dirY: -1, halfRoad: W_COL * 0.5, lanesPerDir: 1, mouthDist: W_LOC * 0.5 + 1.6, roadClass: ROAD_CLASS.COLLECTOR },
      ],
    },
    {
      x: V0_X, y: R_S_Y, level: 0, boxRadius: 9.0,
      legs: [
        { dirX: 1, dirY: 0, halfRoad: W_LOC * 0.5, lanesPerDir: 1, mouthDist: W_COL * 0.5 + 1.6, roadClass: ROAD_CLASS.LOCAL },
        { dirX: 0, dirY: 1, halfRoad: W_COL * 0.5, lanesPerDir: 1, mouthDist: W_LOC * 0.5 + 1.6, roadClass: ROAD_CLASS.COLLECTOR },
        { dirX: 0, dirY: -1, halfRoad: W_COL * 0.5, lanesPerDir: 1, mouthDist: W_LOC * 0.5 + 1.6, roadClass: ROAD_CLASS.COLLECTOR },
      ],
    },
    {
      x: V2_X, y: R_N_Y, level: 0, boxRadius: 9.0,
      legs: [
        { dirX: -1, dirY: 0, halfRoad: W_LOC * 0.5, lanesPerDir: 1, mouthDist: W_COL * 0.5 + 1.6, roadClass: ROAD_CLASS.LOCAL },
        { dirX: 0, dirY: 1, halfRoad: W_COL * 0.5, lanesPerDir: 1, mouthDist: W_LOC * 0.5 + 1.6, roadClass: ROAD_CLASS.COLLECTOR },
        { dirX: 0, dirY: -1, halfRoad: W_COL * 0.5, lanesPerDir: 1, mouthDist: W_LOC * 0.5 + 1.6, roadClass: ROAD_CLASS.COLLECTOR },
      ],
    },
    {
      x: V2_X, y: R_S_Y, level: 0, boxRadius: 9.0,
      legs: [
        { dirX: -1, dirY: 0, halfRoad: W_LOC * 0.5, lanesPerDir: 1, mouthDist: W_COL * 0.5 + 1.6, roadClass: ROAD_CLASS.LOCAL },
        { dirX: 0, dirY: 1, halfRoad: W_COL * 0.5, lanesPerDir: 1, mouthDist: W_LOC * 0.5 + 1.6, roadClass: ROAD_CLASS.COLLECTOR },
        { dirX: 0, dirY: -1, halfRoad: W_COL * 0.5, lanesPerDir: 1, mouthDist: W_LOC * 0.5 + 1.6, roadClass: ROAD_CLASS.COLLECTOR },
      ],
    },
    // Same-rank local T-junctions
    {
      x: LV_W_X, y: R_N_Y, level: 0, boxRadius: 8.2,
      legs: [
        { dirX: -1, dirY: 0, halfRoad: W_LOC * 0.5, lanesPerDir: 1, mouthDist: W_LOC * 0.5 + 1.6, roadClass: ROAD_CLASS.LOCAL },
        { dirX: 0, dirY: 1, halfRoad: W_LOC * 0.5, lanesPerDir: 1, mouthDist: W_LOC * 0.5 + 1.6, roadClass: ROAD_CLASS.LOCAL },
        { dirX: 0, dirY: -1, halfRoad: W_LOC * 0.5, lanesPerDir: 1, mouthDist: W_LOC * 0.5 + 1.6, roadClass: ROAD_CLASS.LOCAL },
      ],
    },
    {
      x: LV_W_X, y: R_S_Y, level: 0, boxRadius: 8.2,
      legs: [
        { dirX: -1, dirY: 0, halfRoad: W_LOC * 0.5, lanesPerDir: 1, mouthDist: W_LOC * 0.5 + 1.6, roadClass: ROAD_CLASS.LOCAL },
        { dirX: 0, dirY: 1, halfRoad: W_LOC * 0.5, lanesPerDir: 1, mouthDist: W_LOC * 0.5 + 1.6, roadClass: ROAD_CLASS.LOCAL },
        { dirX: 0, dirY: -1, halfRoad: W_LOC * 0.5, lanesPerDir: 1, mouthDist: W_LOC * 0.5 + 1.6, roadClass: ROAD_CLASS.LOCAL },
      ],
    },
    {
      x: LV_E_X, y: R_N_Y, level: 0, boxRadius: 8.2,
      legs: [
        { dirX: 1, dirY: 0, halfRoad: W_LOC * 0.5, lanesPerDir: 1, mouthDist: W_LOC * 0.5 + 1.6, roadClass: ROAD_CLASS.LOCAL },
        { dirX: 0, dirY: 1, halfRoad: W_LOC * 0.5, lanesPerDir: 1, mouthDist: W_LOC * 0.5 + 1.6, roadClass: ROAD_CLASS.LOCAL },
        { dirX: 0, dirY: -1, halfRoad: W_LOC * 0.5, lanesPerDir: 1, mouthDist: W_LOC * 0.5 + 1.6, roadClass: ROAD_CLASS.LOCAL },
      ],
    },
    {
      x: LV_E_X, y: R_S_Y, level: 0, boxRadius: 8.2,
      legs: [
        { dirX: 1, dirY: 0, halfRoad: W_LOC * 0.5, lanesPerDir: 1, mouthDist: W_LOC * 0.5 + 1.6, roadClass: ROAD_CLASS.LOCAL },
        { dirX: 0, dirY: 1, halfRoad: W_LOC * 0.5, lanesPerDir: 1, mouthDist: W_LOC * 0.5 + 1.6, roadClass: ROAD_CLASS.LOCAL },
        { dirX: 0, dirY: -1, halfRoad: W_LOC * 0.5, lanesPerDir: 1, mouthDist: W_LOC * 0.5 + 1.6, roadClass: ROAD_CLASS.LOCAL },
      ],
    },
  ];

  // Traffic lights: 6 arterial/collector + 2 diamond ramp terminals (zero signals on expressway!)
  const trafficLights = [
    makeSignal(V0_X, H0_Y, W_ART * 0.5, W_COL * 0.5, 2, 1, 0.0, '西上十字'),
    makeSignal(V1_X, H0_Y, W_ART * 0.5, W_ART * 0.5, 2, 2, 9.0, '中上十字'),
    makeSignal(V2_X, H0_Y, W_ART * 0.5, W_COL * 0.5, 2, 1, 2.0, '东上十字'),
    makeSignal(V0_X, H2_Y, W_ART * 0.5, W_COL * 0.5, 2, 1, 3.0, '西下十字'),
    makeSignal(V1_X, H2_Y, W_ART * 0.5, W_ART * 0.5, 2, 2, 12.0, '中下十字'),
    makeSignal(V2_X, H2_Y, W_ART * 0.5, W_COL * 0.5, 2, 1, 5.0, '东下十字'),
    // North diamond ramp terminal: only WB off-ramp enters from East (centered at y = R_N_Y)
    makeSignal(V1_X, R_N_Y, W_RAMP * 0.5, W_ART * 0.5, 1, 2, 0.0, '北匝道口', {
      allowEast: false,
      allowWest: false,
      customApproaches: [
        { x: V1_X + W_ART * 0.5 + 3.2, y: R_N_Y, nx: -1, ny: 0, halfWidth: W_RAMP * 0.5, axis: 'ew' },
      ],
    }),
    // South diamond ramp terminal: only EB off-ramp enters from West (centered at y = R_S_Y)
    makeSignal(V1_X, R_S_Y, W_RAMP * 0.5, W_ART * 0.5, 1, 2, 9.0, '南匝道口', {
      allowEast: false,
      allowWest: false,
      customApproaches: [
        { x: V1_X - W_ART * 0.5 - 3.2, y: R_S_Y, nx: 1, ny: 0, halfWidth: W_RAMP * 0.5, axis: 'ew' },
      ],
    }),
  ];

  // Buildings strictly inset >= 4.0m from all ground roads & clear of elevated corridor/ramps
  const buildings = [
    // Outer north row (y: 4..38)
    rectPoly(4, 4, 44, 38),
    rectPoly(68, 4, 218, 38),
    rectPoly(242, 4, 392, 38),
    rectPoly(416, 4, 456, 38),
    // Outer south row (y: 282..316)
    rectPoly(4, 282, 44, 316),
    rectPoly(68, 282, 218, 316),
    rectPoly(242, 282, 392, 316),
    rectPoly(416, 282, 456, 316),
    // Inner north blocks (y: 62..102)
    rectPoly(68, 62, 102, 102),
    rectPoly(122, 62, 218, 100),
    rectPoly(242, 62, 338, 100),
    rectPoly(358, 62, 392, 102),
    // Inner south blocks (y: 218..258)
    rectPoly(68, 218, 102, 258),
    rectPoly(122, 220, 218, 258),
    rectPoly(242, 220, 338, 258),
    rectPoly(358, 218, 392, 258),
    // West & east side blocks (outside expressway shadow y: 145..175)
    rectPoly(4, 62, 44, 142),
    rectPoly(4, 178, 44, 258),
    rectPoly(416, 62, 456, 142),
    rectPoly(416, 178, 456, 258),
    // Small inner corner blocks between V0/LV_W and LV_E/V2
    rectPoly(68, 122, 102, 142),
    rectPoly(68, 178, 102, 198),
    rectPoly(358, 122, 392, 142),
    rectPoly(358, 178, 392, 198),
  ];

  // Bridge piers flanking each ground cross street outside curb & sidewalk
  const bridgePiers = [];
  for (const [x, hw] of [
    [V0_X, W_COL * 0.5],
    [LV_W_X, W_LOC * 0.5],
    [V1_X, W_ART * 0.5],
    [LV_E_X, W_LOC * 0.5],
    [V2_X, W_COL * 0.5],
  ]) {
    bridgePiers.push({ x: x - hw - 3.6, y: 160, r: 1.4 });
    bridgePiers.push({ x: x + hw + 3.6, y: 160, r: 1.4 });
  }

  const pedMap = buildDiamondPedestrianMap(
    W, H, V0_X, LV_W_X, V1_X, LV_E_X, V2_X, H0_Y, H2_Y, R_N_Y, R_S_Y,
    W_ART, W_COL, W_LOC, W_RAMP, trafficLights, junctions
  );

  // Portals covering L1 Expressway + L0 Arterials & Collectors
  const entryPortals = [
    // L1 Expressway
    { label: '高架西入(外)', x: 18, y: 167.9, theta: 0, level: 1 },
    { label: '高架西入(内)', x: 18, y: 164.1, theta: 0, level: 1 },
    { label: '高架东入(外)', x: W - 18, y: 152.1, theta: Math.PI, level: 1 },
    { label: '高架东入(内)', x: W - 18, y: 155.9, theta: Math.PI, level: 1 },
    // L0 H0 / H2
    { label: '北西入(外)', x: 16, y: H0_Y + 5.7, theta: 0, level: 0 },
    { label: '北西入(内)', x: 16, y: H0_Y + 1.9, theta: 0, level: 0 },
    { label: '北东入(外)', x: W - 16, y: H0_Y - 5.7, theta: Math.PI, level: 0 },
    { label: '北东入(内)', x: W - 16, y: H0_Y - 1.9, theta: Math.PI, level: 0 },
    { label: '南西入(外)', x: 16, y: H2_Y + 5.7, theta: 0, level: 0 },
    { label: '南西入(内)', x: 16, y: H2_Y + 1.9, theta: 0, level: 0 },
    { label: '南东入(外)', x: W - 16, y: H2_Y - 5.7, theta: Math.PI, level: 0 },
    { label: '南东入(内)', x: W - 16, y: H2_Y - 1.9, theta: Math.PI, level: 0 },
    // L0 V0 / V1 / V2
    { label: 'V0北入', x: V0_X - 2.85, y: 14, theta: Math.PI * 0.5, level: 0 },
    { label: 'V0南入', x: V0_X + 2.85, y: H - 14, theta: -Math.PI * 0.5, level: 0 },
    { label: 'V1北入(外)', x: V1_X - 5.7, y: 14, theta: Math.PI * 0.5, level: 0 },
    { label: 'V1北入(内)', x: V1_X - 1.9, y: 14, theta: Math.PI * 0.5, level: 0 },
    { label: 'V1南入(内)', x: V1_X + 1.9, y: H - 14, theta: -Math.PI * 0.5, level: 0 },
    { label: 'V1南入(外)', x: V1_X + 5.7, y: H - 14, theta: -Math.PI * 0.5, level: 0 },
    { label: 'V2北入', x: V2_X - 2.85, y: 14, theta: Math.PI * 0.5, level: 0 },
    { label: 'V2南入', x: V2_X + 2.85, y: H - 14, theta: -Math.PI * 0.5, level: 0 },
  ];

  const exitPortals = [
    // L1 Expressway
    { label: '高架东出', x: W - 16, y: EXP_EB_Y, theta: 0, level: 1 },
    { label: '高架西出', x: 16, y: EXP_WB_Y, theta: Math.PI, level: 1 },
    // L0 H0 / H2
    { label: '北东出', x: W - 16, y: H0_Y + 3.8, theta: 0, level: 0 },
    { label: '北西出', x: 16, y: H0_Y - 3.8, theta: Math.PI, level: 0 },
    { label: '南东出', x: W - 16, y: H2_Y + 3.8, theta: 0, level: 0 },
    { label: '南西出', x: 16, y: H2_Y - 3.8, theta: Math.PI, level: 0 },
    // L0 V0 / V1 / V2
    { label: 'V0南出', x: V0_X - 2.85, y: H - 14, theta: Math.PI * 0.5, level: 0 },
    { label: 'V0北出', x: V0_X + 2.85, y: 14, theta: -Math.PI * 0.5, level: 0 },
    { label: 'V1南出', x: V1_X - 3.8, y: H - 14, theta: Math.PI * 0.5, level: 0 },
    { label: 'V1北出', x: V1_X + 3.8, y: 14, theta: -Math.PI * 0.5, level: 0 },
    { label: 'V2南出', x: V2_X - 2.85, y: H - 14, theta: Math.PI * 0.5, level: 0 },
    { label: 'V2北出', x: V2_X + 2.85, y: 14, theta: -Math.PI * 0.5, level: 0 },
  ];

  const interiorSpawns = [
    // Expressway L1
    { label: '高架EB西', x: 82, y: 167.9, theta: 0, level: 1 },
    { label: '高架EB中1', x: 185, y: 164.1, theta: 0, level: 1 },
    { label: '高架EB中2', x: 265, y: 164.1, theta: 0, level: 1 },
    { label: '高架EB东', x: 376, y: 167.9, theta: 0, level: 1 },
    { label: '高架WB东', x: 376, y: 152.1, theta: Math.PI, level: 1 },
    { label: '高架WB中1', x: 270, y: 155.9, theta: Math.PI, level: 1 },
    { label: '高架WB中2', x: 185, y: 155.9, theta: Math.PI, level: 1 },
    { label: '高架WB西', x: 82, y: 152.1, theta: Math.PI, level: 1 },
    // Arterials L0
    { label: 'H0东1', x: 170, y: H0_Y + 5.7, theta: 0, level: 0 },
    { label: 'H0东2', x: 290, y: H0_Y + 1.9, theta: 0, level: 0 },
    { label: 'H0西1', x: 290, y: H0_Y - 5.7, theta: Math.PI, level: 0 },
    { label: 'H0西2', x: 170, y: H0_Y - 1.9, theta: Math.PI, level: 0 },
    { label: 'H2东1', x: 170, y: H2_Y + 5.7, theta: 0, level: 0 },
    { label: 'H2东2', x: 290, y: H2_Y + 1.9, theta: 0, level: 0 },
    { label: 'H2西1', x: 290, y: H2_Y - 5.7, theta: Math.PI, level: 0 },
    { label: 'H2西2', x: 170, y: H2_Y - 1.9, theta: Math.PI, level: 0 },
    { label: 'V1北段南', x: V1_X - 5.7, y: 80, theta: Math.PI * 0.5, level: 0 },
    { label: 'V1中段南', x: V1_X - 1.9, y: 160, theta: Math.PI * 0.5, level: 0 },
    { label: 'V1中段北', x: V1_X + 1.9, y: 160, theta: -Math.PI * 0.5, level: 0 },
    // Collectors L0
    { label: 'V0南', x: V0_X - 2.85, y: 160, theta: Math.PI * 0.5, level: 0 },
    { label: 'V0北', x: V0_X + 2.85, y: 160, theta: -Math.PI * 0.5, level: 0 },
    { label: 'V2南', x: V2_X - 2.85, y: 160, theta: Math.PI * 0.5, level: 0 },
    { label: 'V2北', x: V2_X + 2.85, y: 160, theta: -Math.PI * 0.5, level: 0 },
    // Locals L0
    { label: 'LV_W南', x: LV_W_X - 2.3, y: 160, theta: Math.PI * 0.5, level: 0 },
    { label: 'LV_W北', x: LV_W_X + 2.3, y: 160, theta: -Math.PI * 0.5, level: 0 },
    { label: 'LV_E南', x: LV_E_X - 2.3, y: 160, theta: Math.PI * 0.5, level: 0 },
    { label: 'LV_E北', x: LV_E_X + 2.3, y: 160, theta: -Math.PI * 0.5, level: 0 },
  ];

  const exitPoints = [
    { label: '高架东端', x: 420, y: 167.9, theta: 0, level: 1 },
    { label: '高架西端', x: 40, y: 152.1, theta: Math.PI, level: 1 },
    { label: '北东主干', x: 300, y: H0_Y + 3.8, theta: 0, level: 0 },
    { label: '北西主干', x: 160, y: H0_Y - 3.8, theta: Math.PI, level: 0 },
    { label: '南东主干', x: 300, y: H2_Y + 3.8, theta: 0, level: 0 },
    { label: '南西主干', x: 160, y: H2_Y - 3.8, theta: Math.PI, level: 0 },
    { label: '西次干道', x: V0_X + 2.85, y: 160, theta: -Math.PI * 0.5, level: 0 },
    { label: '东次干道', x: V2_X - 2.85, y: 160, theta: Math.PI * 0.5, level: 0 },
    { label: '西支路', x: LV_W_X + 2.3, y: 160, theta: -Math.PI * 0.5, level: 0 },
    { label: '东支路', x: LV_E_X - 2.3, y: 160, theta: Math.PI * 0.5, level: 0 },
  ];

  const egoStart = { x: V1_X + 5.7, y: 244, theta: -Math.PI * 0.5, level: 0 };
  const goal = { x: 420, y: 167.9, radius: 6.0, level: 1 };

  return {
    id: 'hierarchical_city',
    name: '分级立交城市',
    shortName: '分级立交',
    description: '460×320m 完整 5 级道路网络：高架快速路 (L1 无灯高速) + 菱形立交 4 条单向匝道 + 双向 4 车道主干道 + 次干道 + 社区支路（无灯分级路权：支路让干道）+ 地面守规矩行人。',
    worldWidth: W,
    worldHeight: H,
    cellSize: 1.0,
    numLevels: 2,
    enableRoadHierarchy: true,
    balancedExitWeights: true,
    defaultAgentCount: 30,
    maxAgentCount: 160,
    defaultPedestrianCount: 24,
    maxPedestrianCount: 120,
    roadPolygons,
    elevatedRoadPolygons,
    ramps,
    rampTransitions,
    goreZones,
    mergeLines,
    bridgePiers,
    openZones,
    islands: [],
    roundabouts: [],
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

export function buildCloverleafScenario() {
  const W = 380;
  const H = 260;
  const cx = 190;
  const cy = 130;
  const W_MAIN = 7.6; // one-way 2-lane carriageway
  const W_RAMP = 6.2; // one-way 1-lane loop / directional ramp
  const R_LOOP = 20.0;

  // EW Elevated Expressway (level = 1)
  const WB_Y = cy - 6.0; // 124.0 (outer = 122.1, inner = 125.9)
  const EB_Y = cy + 6.0; // 136.0 (inner = 134.1, outer = 137.9)
  // NS Ground Arterial (level = 0)
  const SB_X = cx - 6.0; // 184.0 (outer = 182.1, inner = 185.9)
  const NB_X = cx + 6.0; // 196.0 (inner = 194.1, outer = 197.9)

  const roadPolygons = [
    makeSegmentPoly(SB_X, -6, SB_X, H + 6, W_MAIN),
    makeSegmentPoly(NB_X, -6, NB_X, H + 6, W_MAIN),
  ];

  const elevatedRoadPolygons = [
    makeSegmentPoly(-6, WB_Y, W + 6, WB_Y, W_MAIN),
    makeSegmentPoly(-6, EB_Y, W + 6, EB_Y, W_MAIN),
  ];

  const lanes = [
    makeLane(-6, EB_Y, W + 6, EB_Y, W_MAIN, { level: 1, isOneWay: true, lanesPerDir: 2, roadClass: ROAD_CLASS.EXPRESSWAY }),
    makeLane(W + 6, WB_Y, -6, WB_Y, W_MAIN, { level: 1, isOneWay: true, lanesPerDir: 2, roadClass: ROAD_CLASS.EXPRESSWAY }),
    makeLane(SB_X, -6, SB_X, H + 6, W_MAIN, { level: 0, isOneWay: true, lanesPerDir: 2, roadClass: ROAD_CLASS.ARTERIAL }),
    makeLane(NB_X, H + 6, NB_X, -6, W_MAIN, { level: 0, isOneWay: true, lanesPerDir: 2, roadClass: ROAD_CLASS.ARTERIAL }),
  ];

  // 4 inner 270° cloverleaf loop ramps (all clockwise in y-down screen coords)
  const seLoopPts = sampleArc(217.9, 157.9, R_LOOP, -Math.PI * 0.5, Math.PI, 44);
  const neLoopPts = sampleArc(217.9, 102.1, R_LOOP, Math.PI, Math.PI * 2.5, 44);
  const nwLoopPts = sampleArc(162.1, 102.1, R_LOOP, Math.PI * 0.5, Math.PI * 2.0, 44);
  const swLoopPts = sampleArc(162.1, 157.9, R_LOOP, 0, Math.PI * 1.5, 44);

  // 4 outer directional right-turn ramps (4-fold symmetric, wide clearance around inner 270° loops)
  const seOuterWide = [
    [197.9, 232],
    ...sampleCubicBezier([197.9, 226], [197.9, 210], [234, 210], [250, 190], 22),
    ...sampleCubicBezier([250, 190], [266, 170], [266, 137.9], [286, 137.9], 22),
    [294, 137.9],
  ];
  const neOuterWide = [
    [294, 122.1],
    ...sampleCubicBezier([286, 122.1], [266, 122.1], [266, 90], [250, 70], 22),
    ...sampleCubicBezier([250, 70], [234, 50], [197.9, 50], [197.9, 34], 22),
    [197.9, 28],
  ];
  const nwOuterWide = [
    [182.1, 28],
    ...sampleCubicBezier([182.1, 34], [182.1, 50], [146, 50], [130, 70], 22),
    ...sampleCubicBezier([130, 70], [114, 90], [114, 122.1], [94, 122.1], 22),
    [86, 122.1],
  ];
  const swOuterWide = [
    [86, 137.9],
    ...sampleCubicBezier([94, 137.9], [114, 137.9], [114, 170], [130, 190], 22),
    ...sampleCubicBezier([130, 190], [146, 210], [182.1, 210], [182.1, 226], 22),
    [182.1, 232],
  ];

  const ramps = [
    buildRampGeometry({ id: 'se-loop', points: seLoopPts, width: W_RAMP, fromLevel: 1, toLevel: 0 }),
    buildRampGeometry({ id: 'ne-loop', points: neLoopPts, width: W_RAMP, fromLevel: 0, toLevel: 1 }),
    buildRampGeometry({ id: 'nw-loop', points: nwLoopPts, width: W_RAMP, fromLevel: 1, toLevel: 0 }),
    buildRampGeometry({ id: 'sw-loop', points: swLoopPts, width: W_RAMP, fromLevel: 0, toLevel: 1 }),
    buildRampGeometry({ id: 'se-outer', points: seOuterWide, width: W_RAMP, fromLevel: 0, toLevel: 1 }),
    buildRampGeometry({ id: 'ne-outer', points: neOuterWide, width: W_RAMP, fromLevel: 1, toLevel: 0 }),
    buildRampGeometry({ id: 'nw-outer', points: nwOuterWide, width: W_RAMP, fromLevel: 0, toLevel: 1 }),
    buildRampGeometry({ id: 'sw-outer', points: swOuterWide, width: W_RAMP, fromLevel: 1, toLevel: 0 }),
  ];

  // Natural flared transitions, dashed merge/diverge lines & gore chevron islands
  const goreZones = [];
  const mergeLines = [];
  const rampTransitions = [];
  const addCloverTr = (ramp, kind, level, mx, my, dir, tLen = 16, pLen = 8) => {
    const tr = buildRampTransition({
      kind,
      level,
      mainlineCenter: [mx, my],
      dir,
      mainlineHalfWidth: W_MAIN * 0.5,
      rampSide: 1,
      rampWidth: W_RAMP,
      taperLen: tLen,
      parallelLen: pLen,
      ramp,
      edgeInset: level === 1 ? 0.35 : 0.28,
      goreCost: 8.0,
    });
    rampTransitions.push(tr);
    if (tr.mergeLine) mergeLines.push(tr.mergeLine);
    if (tr.goreZone) goreZones.push(tr.goreZone);
  };
  // Outer right-turn ramp tapers & gore zones (both ends)
  addCloverTr(ramps[4], 'diverge', 0, NB_X, 232, [0, -1], 18, 8);
  addCloverTr(ramps[4], 'merge', 1, 294, EB_Y, [1, 0], 18, 8);
  addCloverTr(ramps[5], 'diverge', 1, 294, WB_Y, [-1, 0], 18, 8);
  addCloverTr(ramps[5], 'merge', 0, NB_X, 28, [0, -1], 18, 8);
  addCloverTr(ramps[6], 'diverge', 0, SB_X, 28, [0, 1], 18, 8);
  addCloverTr(ramps[6], 'merge', 1, 86, WB_Y, [-1, 0], 18, 8);
  addCloverTr(ramps[7], 'diverge', 1, 86, EB_Y, [1, 0], 18, 8);
  addCloverTr(ramps[7], 'merge', 0, SB_X, 232, [0, 1], 18, 8);
  // Inner 270° loop gore markings (compact tapers so weaving stays spacious)
  addCloverTr(ramps[0], 'diverge', 1, 217.9, EB_Y, [1, 0], 12, 4);
  addCloverTr(ramps[0], 'merge', 0, NB_X, 157.9, [0, -1], 12, 4);
  addCloverTr(ramps[1], 'diverge', 0, NB_X, 102.1, [0, -1], 12, 4);
  addCloverTr(ramps[1], 'merge', 1, 217.9, WB_Y, [-1, 0], 12, 4);
  addCloverTr(ramps[2], 'diverge', 1, 162.1, WB_Y, [-1, 0], 12, 4);
  addCloverTr(ramps[2], 'merge', 0, SB_X, 102.1, [0, 1], 12, 4);
  addCloverTr(ramps[3], 'diverge', 0, SB_X, 157.9, [0, 1], 12, 4);
  addCloverTr(ramps[3], 'merge', 1, 162.1, EB_Y, [1, 0], 12, 4);

  const bridgePiers = [
    { x: SB_X - W_MAIN * 0.5 - 3.6, y: cy, r: 1.4 },
    { x: NB_X + W_MAIN * 0.5 + 3.6, y: cy, r: 1.4 },
  ];

  const entryPortals = [
    { label: '高架西入(外)', x: 24, y: 137.9, theta: 0, level: 1 },
    { label: '高架西入(内)', x: 24, y: 134.1, theta: 0, level: 1 },
    { label: '高架东入(外)', x: W - 24, y: 122.1, theta: Math.PI, level: 1 },
    { label: '高架东入(内)', x: W - 24, y: 125.9, theta: Math.PI, level: 1 },
    { label: '北入(外)', x: 182.1, y: 18, theta: Math.PI * 0.5, level: 0 },
    { label: '北入(内)', x: 185.9, y: 18, theta: Math.PI * 0.5, level: 0 },
    { label: '南入(外)', x: 197.9, y: H - 18, theta: -Math.PI * 0.5, level: 0 },
    { label: '南入(内)', x: 194.1, y: H - 18, theta: -Math.PI * 0.5, level: 0 },
  ];

  const exitPortals = [
    { label: '高架东出', x: W - 18, y: EB_Y, theta: 0, level: 1 },
    { label: '高架西出', x: 18, y: WB_Y, theta: Math.PI, level: 1 },
    { label: '北出', x: NB_X, y: 16, theta: -Math.PI * 0.5, level: 0 },
    { label: '南出', x: SB_X, y: H - 16, theta: Math.PI * 0.5, level: 0 },
  ];

  const interiorSpawns = [
    { label: 'EB-W1', x: 56, y: 137.9, theta: 0, level: 1 },
    { label: 'EB-W2', x: 112, y: 134.1, theta: 0, level: 1 },
    { label: 'EB-E1', x: 262, y: 134.1, theta: 0, level: 1 },
    { label: 'EB-E2', x: 326, y: 137.9, theta: 0, level: 1 },
    { label: 'WB-E1', x: 326, y: 122.1, theta: Math.PI, level: 1 },
    { label: 'WB-E2', x: 262, y: 125.9, theta: Math.PI, level: 1 },
    { label: 'WB-W1', x: 112, y: 125.9, theta: Math.PI, level: 1 },
    { label: 'WB-W2', x: 56, y: 122.1, theta: Math.PI, level: 1 },
    { label: 'SB-N1', x: 182.1, y: 54, theta: Math.PI * 0.5, level: 0 },
    { label: 'SB-N2', x: 185.9, y: 92, theta: Math.PI * 0.5, level: 0 },
    { label: 'SB-S1', x: 185.9, y: 180, theta: Math.PI * 0.5, level: 0 },
    { label: 'SB-S2', x: 182.1, y: 214, theta: Math.PI * 0.5, level: 0 },
    { label: 'NB-S1', x: 197.9, y: 214, theta: -Math.PI * 0.5, level: 0 },
    { label: 'NB-S2', x: 194.1, y: 180, theta: -Math.PI * 0.5, level: 0 },
    { label: 'NB-N1', x: 194.1, y: 92, theta: -Math.PI * 0.5, level: 0 },
    { label: 'NB-N2', x: 197.9, y: 54, theta: -Math.PI * 0.5, level: 0 },
  ];

  const exitPoints = [
    { label: '北出', x: NB_X, y: 16, theta: -Math.PI * 0.5, level: 0 },
    { label: '高架东出', x: W - 18, y: EB_Y, theta: 0, level: 1 },
    { label: '南出', x: SB_X, y: H - 16, theta: Math.PI * 0.5, level: 0 },
    { label: '高架西出', x: 18, y: WB_Y, theta: Math.PI, level: 1 },
  ];

  const egoStart = { x: 28, y: 137.9, theta: 0, level: 1 };
  const goal = { x: NB_X, y: 16.0, radius: 6.0, level: 0 };

  return {
    id: 'cloverleaf_interchange',
    name: '四叶草全互通立交',
    shortName: '四叶草立交',
    description: '380×260m 零红绿灯自由流全互通立交：东西向双幅高架快速路 (L1) × 南北向地面主干道 (L0) + 4 条 270° 四叶草内环左转匝道 + 4 条外环右转定向匝道。',
    worldWidth: W,
    worldHeight: H,
    cellSize: 1.0,
    numLevels: 2,
    enableRoadHierarchy: true,
    balancedExitWeights: true,
    defaultAgentCount: 28,
    maxAgentCount: 120,
    defaultPedestrianCount: 0,
    maxPedestrianCount: 0,
    roadPolygons,
    elevatedRoadPolygons,
    ramps,
    rampTransitions,
    goreZones,
    mergeLines,
    bridgePiers,
    openZones: [],
    islands: [],
    roundabouts: [],
    junctionCenters: [],
    junctions: [],
    trafficLights: [],
    buildings: [],
    lanes,
    stalledCars: [],
    sidewalkPolygons: [],
    sidewalkGraph: null,
    crosswalks: [],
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
