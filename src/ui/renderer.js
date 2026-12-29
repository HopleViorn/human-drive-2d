import { computeDsfGridForRender } from '../ai/dsf.js';
import { ROAD_CLASS, ROAD_CLASS_META, getVehicleType } from '../core/presets.js';
import { getLegLaneTurns } from '../map/junctionGuides.js';
import * as mathGeo from '../core/math.js';

export class SimulationRenderer {
  constructor(canvas) {
    this.canvas = canvas;
    this.ctx = canvas.getContext('2d');
    this.worldWidth = 360;
    this.worldHeight = 240;
    this.scale = 1;
    this.baseScale = 1;
    this.zoom = 1.0;
    this.minZoom = 1.0;
    this.maxZoom = 6.0;
    this.camX = 180;
    this.camY = 120;
    this.followInspected = false;
    this.viewW = 0;
    this.viewH = 0;
    this.offsetX = 0;
    this.offsetY = 0;
    this.dpr = 1;
    this.layers = {
      flowField: false,
      dsf: true,
      perception: true,
      mppi: true,
      allPlans: true,
      trail: true,
      pedestrians: true,
      roadHierarchy: true,
      transparentOverpass: false,
      trafficHeatmap: true,
      tbtRoute: true,
    };
    this.bgCanvas = null;
    this.bgElevatedCanvas = null;
    this.cachedScenarioId = null;
    this.cachedCamKey = '';
    this.cachedW = 0;
    this.cachedH = 0;
  }

  resetCamera(world = null) {
    if (world) {
      this.worldWidth = world.costmap.worldWidth;
      this.worldHeight = world.costmap.worldHeight;
    }
    this.maxZoom = Math.max(6.0, this.worldWidth / 75);
    this.zoom = 1.0;
    this.camX = this.worldWidth * 0.5;
    this.camY = this.worldHeight * 0.5;
    this.followInspected = false;
    this.cachedCamKey = '';
    this.syncViewport(world);
  }

  clampCamera() {
    this.zoom = Math.max(this.minZoom, Math.min(this.maxZoom, this.zoom));
    if (this.zoom <= 1.001) {
      this.zoom = 1.0;
      this.camX = this.worldWidth * 0.5;
      this.camY = this.worldHeight * 0.5;
      return;
    }
    const halfVisW = this.viewW > 0 ? (this.viewW / (this.baseScale * this.zoom)) * 0.5 : this.worldWidth * 0.5;
    const halfVisH = this.viewH > 0 ? (this.viewH / (this.baseScale * this.zoom)) * 0.5 : this.worldHeight * 0.5;
    if (halfVisW >= this.worldWidth * 0.5) {
      this.camX = this.worldWidth * 0.5;
    } else {
      this.camX = Math.max(halfVisW, Math.min(this.worldWidth - halfVisW, this.camX));
    }
    if (halfVisH >= this.worldHeight * 0.5) {
      this.camY = this.worldHeight * 0.5;
    } else {
      this.camY = Math.max(halfVisH, Math.min(this.worldHeight - halfVisH, this.camY));
    }
  }

  panByScreen(dxScreen, dyScreen) {
    if (this.scale <= 1e-4) return;
    this.followInspected = false;
    this.camX -= dxScreen / this.scale;
    this.camY -= dyScreen / this.scale;
    this.clampCamera();
  }

  zoomAtScreen(factor, sx, sy) {
    if (this.baseScale <= 1e-4 || this.viewW < 10) return;
    const prevScale = this.baseScale * this.zoom;
    const wx = (sx - (this.viewW * 0.5 - this.camX * prevScale)) / prevScale;
    const wy = (sy - (this.viewH * 0.5 - this.camY * prevScale)) / prevScale;
    this.zoom = Math.max(this.minZoom, Math.min(this.maxZoom, this.zoom * factor));
    const nextScale = this.baseScale * this.zoom;
    this.camX = wx - (sx - this.viewW * 0.5) / nextScale;
    this.camY = wy - (sy - this.viewH * 0.5) / nextScale;
    this.clampCamera();
  }

  getVisibleWorldBounds(pad = 10) {
    if (this.scale <= 1e-4 || this.viewW < 10) {
      return { minX: 0, maxX: this.worldWidth, minY: 0, maxY: this.worldHeight };
    }
    const minX = Math.max(0, (0 - this.offsetX) / this.scale - pad);
    const maxX = Math.min(this.worldWidth, (this.viewW - this.offsetX) / this.scale + pad);
    const minY = Math.max(0, (0 - this.offsetY) / this.scale - pad);
    const maxY = Math.min(this.worldHeight, (this.viewH - this.offsetY) / this.scale + pad);
    return { minX, maxX, minY, maxY };
  }

  syncViewport(world = null) {
    if (world) {
      const wChanged = world.costmap.worldWidth !== this.worldWidth || world.costmap.worldHeight !== this.worldHeight;
      this.worldWidth = world.costmap.worldWidth;
      this.worldHeight = world.costmap.worldHeight;
      if (wChanged || (this.camX === 0 && this.camY === 0)) {
        this.camX = this.worldWidth * 0.5;
        this.camY = this.worldHeight * 0.5;
        this.zoom = 1.0;
        this.followInspected = false;
      }
      this.maxZoom = Math.max(6.0, this.worldWidth / 75);
    }
    const rect = this.canvas.getBoundingClientRect();
    if (rect.width < 10 || rect.height < 10) return;
    this.viewW = rect.width;
    this.viewH = rect.height;
    this.dpr = Math.min(window.devicePixelRatio || 1, 2);
    const pw = Math.round(rect.width * this.dpr);
    const ph = Math.round(rect.height * this.dpr);
    if (this.canvas.width !== pw || this.canvas.height !== ph) {
      this.canvas.width = pw;
      this.canvas.height = ph;
      this.cachedScenarioId = null;
      this.cachedCamKey = '';
    }
    const sx = rect.width / this.worldWidth;
    const sy = rect.height / this.worldHeight;
    this.baseScale = Math.min(sx, sy);

    if (this.followInspected && world) {
      const target = world.getInspectedAgent().vehicle;
      this.camX += (target.x - this.camX) * 0.14;
      this.camY += (target.y - this.camY) * 0.14;
    }

    this.clampCamera();
    this.scale = this.baseScale * this.zoom;
    this.offsetX = rect.width * 0.5 - this.camX * this.scale;
    this.offsetY = rect.height * 0.5 - this.camY * this.scale;
  }

  resize(world = null) {
    this.cachedScenarioId = null;
    this.cachedCamKey = '';
    this.syncViewport(world);
  }

  worldToScreen(wx, wy) {
    return {
      x: this.offsetX + wx * this.scale,
      y: this.offsetY + wy * this.scale,
    };
  }

  screenToWorld(clientX, clientY) {
    const rect = this.canvas.getBoundingClientRect();
    const sx = clientX - rect.left;
    const sy = clientY - rect.top;
    return {
      x: (sx - this.offsetX) / this.scale,
      y: (sy - this.offsetY) / this.scale,
    };
  }

  buildStaticLayer(world) {
    this.syncViewport(world);
    if (this.viewW < 10 || this.viewH < 10) return;

    if (!this.bgCanvas || this.bgCanvas.width !== this.canvas.width || this.bgCanvas.height !== this.canvas.height) {
      this.bgCanvas = document.createElement('canvas');
      this.bgCanvas.width = this.canvas.width;
      this.bgCanvas.height = this.canvas.height;
    }
    const ctx = this.bgCanvas.getContext('2d');
    ctx.setTransform(this.dpr, 0, 0, this.dpr, 0, 0);

    ctx.fillStyle = '#0f172a';
    ctx.fillRect(0, 0, this.viewW, this.viewH);

    ctx.save();
    ctx.translate(this.offsetX, this.offsetY);
    ctx.scale(this.scale, this.scale);
    this.drawStaticWorld(ctx, world);
    ctx.restore();

    if ((world.scenario.numLevels || 1) > 1) {
      if (!this.bgElevatedCanvas || this.bgElevatedCanvas.width !== this.canvas.width || this.bgElevatedCanvas.height !== this.canvas.height) {
        this.bgElevatedCanvas = document.createElement('canvas');
        this.bgElevatedCanvas.width = this.canvas.width;
        this.bgElevatedCanvas.height = this.canvas.height;
      }
      const ectx = this.bgElevatedCanvas.getContext('2d');
      ectx.setTransform(1, 0, 0, 1, 0, 0);
      ectx.clearRect(0, 0, this.bgElevatedCanvas.width, this.bgElevatedCanvas.height);
      ectx.setTransform(this.dpr, 0, 0, this.dpr, 0, 0);
      ectx.save();
      ectx.translate(this.offsetX, this.offsetY);
      ectx.scale(this.scale, this.scale);
      this.drawElevatedWorld(ectx, world);
      ectx.restore();
    } else if (this.bgElevatedCanvas) {
      const ectx = this.bgElevatedCanvas.getContext('2d');
      ectx.setTransform(1, 0, 0, 1, 0, 0);
      ectx.clearRect(0, 0, this.bgElevatedCanvas.width, this.bgElevatedCanvas.height);
    }

    this.cachedScenarioId = world.scenario.id;
    this.cachedW = world.costmap.worldWidth;
    this.cachedH = world.costmap.worldHeight;
    this.cachedCamKey = `${world.scenario.id}|${this.canvas.width}x${this.canvas.height}|${this.zoom.toFixed(3)}|${this.camX.toFixed(2)}|${this.camY.toFixed(2)}|${this.layers.roadHierarchy ? 1 : 0}`;
  }

  drawStaticWorld(ctx, world) {
    ctx.fillStyle = '#132033';
    ctx.fillRect(0, 0, this.worldWidth, this.worldHeight);
    ctx.strokeStyle = 'rgba(148, 163, 184, 0.06)';
    ctx.lineWidth = 0.25;
    const gridStep = this.worldWidth > 600 ? 40 : this.worldWidth > 200 ? 20 : 15;
    for (let x = 0; x <= this.worldWidth; x += gridStep) {
      ctx.beginPath();
      ctx.moveTo(x, 0);
      ctx.lineTo(x, this.worldHeight);
      ctx.stroke();
    }
    for (let y = 0; y <= this.worldHeight; y += gridStep) {
      ctx.beginPath();
      ctx.moveTo(0, y);
      ctx.lineTo(this.worldWidth, y);
      ctx.stroke();
    }

    const { roadPolygons, sidewalkPolygons, openZones, lanes, buildings, crosswalks } = world.scenario;

    // 0. Sidewalk concrete aprons (drawn under roads & buildings to carve clean 3.2m walkways)
    if (sidewalkPolygons && sidewalkPolygons.length > 0) {
      ctx.fillStyle = '#263447';
      ctx.strokeStyle = '#3b4b63';
      ctx.lineWidth = 0.35;
      for (let i = 0; i < sidewalkPolygons.length; i++) {
        this.fillPolygon(ctx, sidewalkPolygons[i]);
        ctx.stroke();
      }
    }

    // 1. Unified ground curbs/borders (roads + L0 transition open edges + elevation-graded L0 ramp guardrails)
    const ramps = world.scenario.ramps || [];
    const rampTransitions = world.scenario.rampTransitions || [];
    const goreZones = world.scenario.goreZones || [];
    ctx.lineJoin = 'round';
    ctx.lineCap = 'round';
    ctx.fillStyle = '#334155';
    ctx.strokeStyle = '#475569';
    ctx.lineWidth = 0.72;
    for (let i = 0; i < roadPolygons.length; i++) {
      this.fillPolygon(ctx, roadPolygons[i]);
      ctx.stroke();
    }
    for (let i = 0; i < rampTransitions.length; i++) {
      const tr = rampTransitions[i];
      if (!tr || (tr.level || 0) !== 0) continue;
      if (tr.flareOuterEdge) this.strokePolyline(ctx, tr.flareOuterEdge);
      if (tr.goreBullnoseEdge) this.strokePolyline(ctx, tr.goreBullnoseEdge);
    }
    for (let i = 0; i < ramps.length; i++) {
      const segs = ramps[i].groundEdgeSegments;
      if (segs && segs.length > 0) {
        for (let s = 0; s < segs.length; s++) {
          const st = this.getRampParapetStyle(segs[s].uMid);
          ctx.strokeStyle = st.color;
          ctx.lineWidth = st.width;
          this.strokePolyline(ctx, segs[s].points);
        }
      } else if (ramps[i].groundEdgePolylines) {
        ctx.strokeStyle = this.layers.roadHierarchy ? 'rgba(129, 140, 248, 0.72)' : '#64748b';
        ctx.lineWidth = 0.72;
        this.strokePolyline(ctx, ramps[i].groundEdgePolylines[0]);
        this.strokePolyline(ctx, ramps[i].groundEdgePolylines[1]);
      }
    }

    // 2. Unified ground asphalt surface (roads + L0 flares/gore decks + elevation-graded L0 ramp strips)
    ctx.fillStyle = '#1e293b';
    for (let i = 0; i < roadPolygons.length; i++) {
      this.fillPolygon(ctx, roadPolygons[i]);
    }
    for (let i = 0; i < rampTransitions.length; i++) {
      const tr = rampTransitions[i];
      if (!tr || (tr.level || 0) !== 0) continue;
      if (tr.auxiliaryPolygon) this.fillPolygon(ctx, tr.auxiliaryPolygon);
      if (tr.goreDeckPolygon) this.fillPolygon(ctx, tr.goreDeckPolygon);
    }
    for (let i = 0; i < ramps.length; i++) {
      const strips = ramps[i].groundVisualStrips;
      if (strips && strips.length > 0) {
        for (let s = 0; s < strips.length; s++) {
          ctx.fillStyle = this.getRampAsphaltColor(strips[s].uMid);
          this.fillPolygon(ctx, strips[s].poly);
        }
      } else if (ramps[i].groundVisualPolygon || ramps[i].groundPolygon) {
        ctx.fillStyle = '#202d42';
        this.fillPolygon(ctx, ramps[i].groundVisualPolygon || ramps[i].groundPolygon);
      }
    }

    // Open intersections / plazas / roundabout ring
    if (openZones) {
      ctx.fillStyle = '#233044';
      for (let i = 0; i < openZones.length; i++) {
        this.fillPolygon(ctx, openZones[i]);
        ctx.strokeStyle = 'rgba(148, 163, 184, 0.14)';
        ctx.setLineDash([1.2, 1.2]);
        ctx.lineWidth = 0.22;
        ctx.stroke();
        ctx.setLineDash([]);
      }
    }

    // True circular roundabouts: dashed 2-lane separator, counterclockwise arrows, yield arcs & landscaped central island
    const roundabouts = world.scenario.roundabouts || [];
    for (let i = 0; i < roundabouts.length; i++) {
      const rb = roundabouts[i];
      const rMid = (rb.islandRadius + rb.outerRadius) * 0.5;

      // Dashed circular lane divider
      ctx.save();
      ctx.strokeStyle = 'rgba(226, 232, 240, 0.45)';
      ctx.lineWidth = 0.26;
      ctx.setLineDash([2.2, 2.2]);
      ctx.beginPath();
      ctx.arc(rb.x, rb.y, rMid, 0, Math.PI * 2);
      ctx.stroke();
      ctx.setLineDash([]);

      // 4 subtle counterclockwise directional arrows on the asphalt ring
      ctx.fillStyle = 'rgba(226, 232, 240, 0.48)';
      for (const deg of [45, 135, 225, 315]) {
        const rad = (deg * Math.PI) / 180;
        const ax = rb.x + Math.cos(rad) * rMid;
        const ay = rb.y + Math.sin(rad) * rMid;
        // Unit CCW tangent in y-down coords: (sin(rad), -cos(rad))
        const tx = Math.sin(rad);
        const ty = -Math.cos(rad);
        ctx.save();
        ctx.translate(ax, ay);
        ctx.rotate(Math.atan2(ty, tx));
        ctx.beginPath();
        ctx.moveTo(1.9, 0);
        ctx.lineTo(-0.7, -1.15);
        ctx.lineTo(-0.2, -0.38);
        ctx.lineTo(-1.8, -0.38);
        ctx.lineTo(-1.8, 0.38);
        ctx.lineTo(-0.2, 0.38);
        ctx.lineTo(-0.7, 1.15);
        ctx.closePath();
        ctx.fill();
        ctx.restore();
      }

      // Dashed yield arcs & inverted yield triangles at the 4 road mouths
      ctx.strokeStyle = 'rgba(248, 250, 252, 0.78)';
      ctx.lineWidth = 0.42;
      ctx.setLineDash([1.1, 0.9]);
      for (const deg of [0, 90, 180, 270]) {
        const center = (deg * Math.PI) / 180;
        ctx.beginPath();
        ctx.arc(rb.x, rb.y, rb.outerRadius + 0.4, center - 0.32, center + 0.32);
        ctx.stroke();
      }
      ctx.setLineDash([]);
      for (const [dx, dy] of [[1, 0], [-1, 0], [0, 1], [0, -1]]) {
        // Incoming right-hand approach center toward roundabout
        const inX = -dx;
        const inY = -dy;
        const rInX = -inY;
        const rInY = inX;
        const baseD = rb.outerRadius + 3.2;
        const tx = rb.x + dx * baseD + rInX * 3.8;
        const ty = rb.y + dy * baseD + rInY * 3.8;
        this.drawYieldTriangle(ctx, tx, ty, inX, inY);
      }

      // Curbed landscaped central island (shadow -> stone curb -> emerald park -> inner ring)
      ctx.save();
      ctx.translate(0.9, 1.1);
      ctx.fillStyle = 'rgba(2, 6, 23, 0.48)';
      ctx.beginPath();
      ctx.arc(rb.x, rb.y, rb.islandRadius, 0, Math.PI * 2);
      ctx.fill();
      ctx.restore();

      ctx.fillStyle = '#475569';
      ctx.strokeStyle = '#64748b';
      ctx.lineWidth = 0.48;
      ctx.beginPath();
      ctx.arc(rb.x, rb.y, rb.islandRadius, 0, Math.PI * 2);
      ctx.fill();
      ctx.stroke();

      ctx.fillStyle = '#133629';
      ctx.beginPath();
      ctx.arc(rb.x, rb.y, rb.islandRadius - 0.9, 0, Math.PI * 2);
      ctx.fill();

      ctx.fillStyle = '#1a4a38';
      ctx.strokeStyle = 'rgba(52, 211, 153, 0.35)';
      ctx.lineWidth = 0.3;
      ctx.beginPath();
      ctx.arc(rb.x, rb.y, rb.islandRadius * 0.52, 0, Math.PI * 2);
      ctx.fill();
      ctx.stroke();
      ctx.restore();
    }

    // Subtle roundabout keep-right island marking at large non-island plazas (radius >= 3.5)
    if (roundabouts.length === 0) {
      const jcList = world.scenario.junctionCenters || [];
      for (let i = 0; i < jcList.length; i++) {
        const jc = jcList[i];
        if ((jc.radius || 0) >= 3.5) {
          const rInner = jc.radius * 0.68;
          ctx.save();
          ctx.fillStyle = 'rgba(30, 41, 59, 0.72)';
          ctx.beginPath();
          ctx.arc(jc.x, jc.y, rInner, 0, Math.PI * 2);
          ctx.fill();
          ctx.strokeStyle = 'rgba(226, 232, 240, 0.28)';
          ctx.lineWidth = 0.24;
          ctx.setLineDash([1.1, 1.0]);
          ctx.beginPath();
          ctx.arc(jc.x, jc.y, jc.radius + 0.5, 0, Math.PI * 2);
          ctx.stroke();
          ctx.setLineDash([]);
          ctx.restore();
        }
      }
    }

    // 3. Complete road markings (outside open zones): yellow/white solid & dashed, generic N-lane
    const allMergeLines = world.scenario.mergeLines || [];
    for (let i = 0; i < lanes.length; i++) {
      const l = lanes[i];
      if ((l.level || 0) !== 0) continue;
      const rx = -l.dirY;
      const ry = l.dirX;
      const cls = l.roadClass || 0;
      const meta = this.layers.roadHierarchy && cls ? ROAD_CLASS_META[cls] : null;
      const hw = l.width * 0.5;
      const lpd = Math.max(1, l.lanesPerDir || 1);
      const len = Math.hypot(l.x2 - l.x1, l.y2 - l.y1);

      // Curbside edge stripes: break cleanly across L0 ramp merge/diverge openings & gore wedges
      if (cls !== ROAD_CLASS.RAMP) {
        ctx.strokeStyle = meta ? meta.color : 'rgba(241, 245, 249, 0.55)';
        ctx.globalAlpha = meta
          ? (cls === ROAD_CLASS.ARTERIAL ? 0.58 : cls === ROAD_CLASS.LOCAL ? 0.30 : 0.40)
          : 0.45;
        ctx.lineWidth = cls === ROAD_CLASS.ARTERIAL ? 0.34 : 0.24;
        ctx.setLineDash([]);
        for (const side of [-1, 1]) {
          const eOff = side * (hw - 0.24);
          const curbGaps = this.collectEdgeGaps(l, len, rx, ry, side * hw, allMergeLines, goreZones, 0, true);
          this.strokeOffsetLineWithGaps(ctx, l, len, rx, ry, eOff, curbGaps);
        }
        ctx.globalAlpha = 1.0;
        // Inner crisp white edge line on multi-lane arterials (breaks across L0 mergeLines so dashed merge takes over!)
        if (meta && cls === ROAD_CLASS.ARTERIAL && lpd >= 2) {
          ctx.strokeStyle = 'rgba(248, 250, 252, 0.48)';
          ctx.lineWidth = 0.22;
          for (const side of [-1, 1]) {
            const eOff = side * (hw - 0.65);
            const wGaps = this.collectEdgeGaps(l, len, rx, ry, side * hw, allMergeLines, null, 0, false);
            this.strokeOffsetLineWithGaps(ctx, l, len, rx, ry, eOff, wGaps);
          }
        }
      }

      if (l.isOneWay) {
        // Solid yellow inner (left) edge & white outer (right) edge on one-way multi-lane roads
        ctx.setLineDash([]);
        ctx.strokeStyle = 'rgba(250, 204, 21, 0.72)';
        ctx.lineWidth = 0.24;
        ctx.beginPath();
        ctx.moveTo(l.x1 - rx * (hw - 0.28), l.y1 - ry * (hw - 0.28));
        ctx.lineTo(l.x2 - rx * (hw - 0.28), l.y2 - ry * (hw - 0.28));
        ctx.stroke();
        ctx.strokeStyle = 'rgba(248, 250, 252, 0.62)';
        const owGaps = this.collectEdgeGaps(l, len, rx, ry, hw, allMergeLines, null, 0, false);
        this.strokeOffsetLineWithGaps(ctx, l, len, rx, ry, hw - 0.28, owGaps);

        if (lpd >= 2) {
          const laneW = l.width / lpd;
          ctx.strokeStyle = 'rgba(241, 245, 249, 0.62)';
          ctx.lineWidth = 0.22;
          ctx.setLineDash([2.0, 2.0]);
          for (let k = 1; k < lpd; k++) {
            const off = -hw + k * laneW;
            ctx.beginPath();
            ctx.moveTo(l.x1 + rx * off, l.y1 + ry * off);
            ctx.lineTo(l.x2 + rx * off, l.y2 + ry * off);
            ctx.stroke();
          }
          ctx.setLineDash([]);
        }
      } else if (lpd >= 2) {
        // Double solid yellow centerline separating opposing traffic (4 / 6 / 8 lanes)
        ctx.strokeStyle = 'rgba(250, 204, 21, 0.86)';
        ctx.lineWidth = 0.24;
        ctx.setLineDash([]);
        for (const off of [-0.26, 0.26]) {
          ctx.beginPath();
          ctx.moveTo(l.x1 + rx * off, l.y1 + ry * off);
          ctx.lineTo(l.x2 + rx * off, l.y2 + ry * off);
          ctx.stroke();
        }
        // Generic N-lane dashed white separators between same-direction lanes
        const laneW = hw / lpd;
        ctx.strokeStyle = 'rgba(241, 245, 249, 0.58)';
        ctx.lineWidth = 0.22;
        ctx.setLineDash([1.8, 2.0]);
        for (let k = 1; k < lpd; k++) {
          const sepOff = k * laneW;
          for (const off of [-sepOff, sepOff]) {
            ctx.beginPath();
            ctx.moveTo(l.x1 + rx * off, l.y1 + ry * off);
            ctx.lineTo(l.x2 + rx * off, l.y2 + ry * off);
            ctx.stroke();
          }
        }
        ctx.setLineDash([]);
      } else {
        // 2-lane two-way centerline: yellow solid or yellow dashed (GB 5768 standard)
        ctx.beginPath();
        ctx.moveTo(l.x1, l.y1);
        ctx.lineTo(l.x2, l.y2);
        if (l.isDividerSolid) {
          ctx.strokeStyle = 'rgba(250, 204, 21, 0.82)';
          ctx.lineWidth = 0.32;
          ctx.setLineDash([]);
        } else {
          ctx.strokeStyle = cls === ROAD_CLASS.LOCAL ? 'rgba(250, 204, 21, 0.45)' : 'rgba(250, 204, 21, 0.65)';
          ctx.lineWidth = cls === ROAD_CLASS.LOCAL ? 0.20 : 0.26;
          ctx.setLineDash([1.8, 2.0]);
        }
        ctx.stroke();
        ctx.setLineDash([]);
      }
    }

    // Ground ramp merge/diverge dashed lines, chevron gore hatching & ramp arrows
    this.drawGoreZonesAndMergeLines(ctx, world.scenario, 0);
    for (let i = 0; i < ramps.length; i++) {
      this.drawRampArrows(ctx, ramps[i], 0.0, 0.44, 'rgba(224, 231, 255, 0.62)');
    }

    // 3a. Junction approach channelization (solid white lines, unsignalized stop/yield lines, turn arrows)
    this.drawJunctionMarkings(ctx, world);

    // 3b. Crosswalk zebra stripes (from structured crosswalks when available) & white stop lines
    const hasStructuredCrosswalks = Boolean(crosswalks && crosswalks.length > 0);
    if (hasStructuredCrosswalks) {
      for (let i = 0; i < crosswalks.length; i++) {
        const cw = crosswalks[i];
        const stripeHalf = (cw.width || 2.2) * 0.5 - 0.18;
        ctx.strokeStyle = cw.signalized ? 'rgba(226, 232, 240, 0.52)' : 'rgba(226, 232, 240, 0.38)';
        ctx.lineWidth = 0.52;
        const span = cw.roadHalfWidth - 0.55;
        for (let off = -span; off <= span + 1e-3; off += 1.35) {
          const sx = cw.cx + cw.ux * off;
          const sy = cw.cy + cw.uy * off;
          ctx.beginPath();
          ctx.moveTo(sx - cw.nx * stripeHalf, sy - cw.ny * stripeHalf);
          ctx.lineTo(sx + cw.nx * stripeHalf, sy + cw.ny * stripeHalf);
          ctx.stroke();
        }
      }
    }

    const lights = world.scenario.trafficLights || [];
    for (let i = 0; i < lights.length; i++) {
      const light = lights[i];
      for (let j = 0; j < light.approaches.length; j++) {
        const app = light.approaches[j];
        const rx = -app.ny;
        const ry = app.nx;
        const hw = app.halfWidth;
        // White stop line
        ctx.strokeStyle = 'rgba(248, 250, 252, 0.85)';
        ctx.lineWidth = 0.42;
        ctx.beginPath();
        ctx.moveTo(app.x - rx * (hw - 0.2), app.y - ry * (hw - 0.2));
        ctx.lineTo(app.x + rx * (hw - 0.2), app.y + ry * (hw - 0.2));
        ctx.stroke();

        // Legacy zebra stripes for non-city scenarios without structured crosswalks
        if (!hasStructuredCrosswalks) {
          ctx.strokeStyle = 'rgba(226, 232, 240, 0.32)';
          ctx.lineWidth = 0.55;
          const zx = app.x + app.nx * 1.1;
          const zy = app.y + app.ny * 1.1;
          for (let off = -hw + 0.8; off <= hw - 0.6; off += 1.45) {
            ctx.beginPath();
            ctx.moveTo(zx + rx * off - app.nx * 0.5, zy + ry * off - app.ny * 0.5);
            ctx.lineTo(zx + rx * off + app.nx * 0.5, zy + ry * off + app.ny * 0.5);
            ctx.stroke();
          }
        }
      }
    }

    // 4. Buildings / construction barriers
    for (let i = 0; i < buildings.length; i++) {
      const poly = buildings[i];
      const isBarrier =
        world.scenario.id === 'plaza_chaos' &&
        poly.length === 4 &&
        Math.abs(poly[0][0] - poly[2][0]) < 16 &&
        poly[0][0] > 28 &&
        poly[0][0] < 92;

      ctx.save();
      ctx.translate(1.0, 1.2);
      ctx.fillStyle = 'rgba(2, 6, 23, 0.45)';
      this.fillPolygon(ctx, poly);
      ctx.restore();

      ctx.fillStyle = isBarrier ? '#7c2d12' : '#0b1220';
      this.fillPolygon(ctx, poly);
      ctx.strokeStyle = isBarrier ? '#f97316' : '#334155';
      ctx.lineWidth = isBarrier ? 0.38 : 0.44;
      ctx.stroke();

      if (isBarrier) {
        ctx.save();
        ctx.strokeStyle = 'rgba(251, 191, 36, 0.55)';
        ctx.lineWidth = 0.25;
        ctx.setLineDash([0.9, 0.9]);
        this.strokePolygon(ctx, poly);
        ctx.restore();
      }
    }
  }

  mixRgb(c0, c1, t) {
    const k = Math.max(0, Math.min(1, t));
    const r = Math.round(c0[0] + (c1[0] - c0[0]) * k);
    const g = Math.round(c0[1] + (c1[1] - c0[1]) * k);
    const b = Math.round(c0[2] + (c1[2] - c0[2]) * k);
    return `rgb(${r}, ${g}, ${b})`;
  }

  getRampAsphaltColor(uElev) {
    // Smooth continuous tone from L0 road (#1e293b) through midpoint to L1 viaduct (#24344d)
    const t = Math.max(0, Math.min(1, uElev / 0.88));
    return this.mixRgb([30, 41, 59], [36, 52, 77], t);
  }

  getRampParapetStyle(uElev) {
    const u = Math.max(0, Math.min(1, uElev));
    if (!this.layers.roadHierarchy) {
      if (u <= 0.5) {
        const t = u / 0.5;
        return { color: this.mixRgb([71, 85, 105], [148, 163, 184], t), width: 0.72 + 0.36 * t };
      }
      const t = Math.min(1, (u - 0.5) / 0.38);
      return { color: this.mixRgb([148, 163, 184], [203, 213, 225], t), width: 1.08 + 0.37 * t };
    }
    // Hierarchy ON: L0 curb #475569 (0.72m) -> midpoint #818cf8 (1.08m) -> L1 parapet #38bdf8 (1.45m)
    if (u <= 0.5) {
      const t = u / 0.5;
      return {
        color: this.mixRgb([71, 85, 105], [129, 140, 248], t),
        width: 0.72 + 0.36 * t,
      };
    }
    const t = Math.min(1, (u - 0.5) / 0.36);
    return {
      color: this.mixRgb([129, 140, 248], [56, 189, 248], t),
      width: 1.08 + 0.37 * t,
    };
  }

  collectEdgeGaps(lane, len, rx, ry, edgeLat, mergeLines, goreZones, level, includeGore = false) {
    const gaps = [];
    if (mergeLines) {
      for (let mi = 0; mi < mergeLines.length; mi++) {
        const ml = mergeLines[mi];
        if ((ml.level || 0) !== level) continue;
        const mdx = ml.x2 - ml.x1;
        const mdy = ml.y2 - ml.y1;
        const mLen = Math.hypot(mdx, mdy) || 1;
        if (Math.abs((mdx / mLen) * lane.dirX + (mdy / mLen) * lane.dirY) < 0.92) continue;
        const midX = (ml.x1 + ml.x2) * 0.5;
        const midY = (ml.y1 + ml.y2) * 0.5;
        const lat = (midX - lane.x1) * rx + (midY - lane.y1) * ry;
        if (Math.abs(lat - edgeLat) > 1.8) continue;
        const s0 = (ml.x1 - lane.x1) * lane.dirX + (ml.y1 - lane.y1) * lane.dirY;
        const s1 = (ml.x2 - lane.x1) * lane.dirX + (ml.y2 - lane.y1) * lane.dirY;
        const pad = includeGore ? 1.8 : 0.45;
        const gA = Math.max(0, Math.min(s0, s1) - pad);
        const gB = Math.min(len, Math.max(s0, s1) + pad);
        if (gB > gA) gaps.push([gA, gB]);
      }
    }
    if (includeGore && goreZones) {
      for (let gi = 0; gi < goreZones.length; gi++) {
        const gz = goreZones[gi];
        if (!gz || (gz.level || 0) !== level || !gz.polygon || gz.polygon.length < 3) continue;
        if (Math.abs((gz.dirX ?? 0) * lane.dirX + (gz.dirY ?? 0) * lane.dirY) < 0.92) continue;
        let minS = Infinity;
        let maxS = -Infinity;
        let minLatDist = Infinity;
        for (let k = 0; k < gz.polygon.length; k++) {
          const px = gz.polygon[k][0];
          const py = gz.polygon[k][1];
          const s = (px - lane.x1) * lane.dirX + (py - lane.y1) * lane.dirY;
          const lat = (px - lane.x1) * rx + (py - lane.y1) * ry;
          if (s < minS) minS = s;
          if (s > maxS) maxS = s;
          const ld = Math.abs(lat - edgeLat);
          if (ld < minLatDist) minLatDist = ld;
        }
        if (minLatDist > 2.0) continue;
        const gA = Math.max(0, minS - 1.5);
        const gB = Math.min(len, maxS + 3.2);
        if (gB > gA) gaps.push([gA, gB]);
      }
    }
    gaps.sort((a, b) => a[0] - b[0]);
    return gaps;
  }

  strokeOffsetLineWithGaps(ctx, lane, len, rx, ry, off, gaps) {
    if (!gaps || gaps.length === 0) {
      ctx.beginPath();
      ctx.moveTo(lane.x1 + rx * off, lane.y1 + ry * off);
      ctx.lineTo(lane.x2 + rx * off, lane.y2 + ry * off);
      ctx.stroke();
      return;
    }
    let segS = 0;
    for (let gi = 0; gi < gaps.length; gi++) {
      const [gA, gB] = gaps[gi];
      if (gA > segS + 0.4) {
        ctx.beginPath();
        ctx.moveTo(lane.x1 + lane.dirX * segS + rx * off, lane.y1 + lane.dirY * segS + ry * off);
        ctx.lineTo(lane.x1 + lane.dirX * gA + rx * off, lane.y1 + lane.dirY * gA + ry * off);
        ctx.stroke();
      }
      segS = Math.max(segS, gB);
    }
    if (len > segS + 0.4) {
      ctx.beginPath();
      ctx.moveTo(lane.x1 + lane.dirX * segS + rx * off, lane.y1 + lane.dirY * segS + ry * off);
      ctx.lineTo(lane.x1 + lane.dirX * len + rx * off, lane.y1 + lane.dirY * len + ry * off);
      ctx.stroke();
    }
  }

  drawRampArrows(ctx, ramp, uMin, uMax, color) {
    const cl = ramp.centerline;
    if (!cl || cl.length < 4) return;
    const iStart = Math.max(1, ramp.arrowStartIdx ?? 2);
    const iEnd = Math.min(cl.length - 2, ramp.arrowEndIdx ?? (cl.length - 3));
    ctx.fillStyle = color;
    let lastDrawnS = -999;
    let accumS = 0;
    for (let i = 1; i <= iEnd; i++) {
      accumS += Math.hypot(cl[i].x - cl[i - 1].x, cl[i].y - cl[i - 1].y);
      if (i < iStart) continue;
      if (cl[i].uElev < uMin || cl[i].uElev > uMax) continue;
      if (accumS - lastDrawnS < 22.0) continue;
      lastDrawnS = accumS;
      ctx.save();
      ctx.translate(cl[i].x, cl[i].y);
      ctx.rotate(Math.atan2(cl[i].dy, cl[i].dx));
      ctx.beginPath();
      ctx.moveTo(1.7, 0);
      ctx.lineTo(-0.8, -1.0);
      ctx.lineTo(-0.2, 0);
      ctx.lineTo(-0.8, 1.0);
      ctx.closePath();
      ctx.fill();
      ctx.restore();
    }
  }

  drawElevatedWorld(ctx, world) {
    const elevPolys = world.scenario.elevatedRoadPolygons || [];
    const ramps = world.scenario.ramps || [];
    const rampTransitions = world.scenario.rampTransitions || [];
    const piers = world.scenario.bridgePiers || [];
    const lanes = world.scenario.lanes || [];
    const goreZones = world.scenario.goreZones || [];
    const mergeLines = world.scenario.mergeLines || [];

    // 1. Concrete piers supporting elevated deck
    for (let i = 0; i < piers.length; i++) {
      const p = piers[i];
      ctx.fillStyle = 'rgba(2, 6, 23, 0.52)';
      ctx.beginPath();
      ctx.arc(p.x + 1.0, p.y + 1.3, p.r || 1.4, 0, Math.PI * 2);
      ctx.fill();
      ctx.fillStyle = '#475569';
      ctx.strokeStyle = '#64748b';
      ctx.lineWidth = 0.25;
      ctx.beginPath();
      ctx.arc(p.x, p.y, p.r || 1.4, 0, Math.PI * 2);
      ctx.fill();
      ctx.stroke();
    }

    // 2. Ground cast shadows: continuous smoothly-lifted ramp shadow polygons (zero seam or staircase!)
    ctx.fillStyle = 'rgba(2, 6, 23, 0.50)';
    for (let i = 0; i < ramps.length; i++) {
      if (ramps[i].elevatedShadowPolygon) {
        this.fillPolygon(ctx, ramps[i].elevatedShadowPolygon);
      } else if (ramps[i].elevatedVisualPolygon || ramps[i].elevatedPolygon) {
        ctx.save();
        ctx.translate(2.6, 3.4);
        this.fillPolygon(ctx, ramps[i].elevatedVisualPolygon || ramps[i].elevatedPolygon);
        ctx.restore();
      }
    }
    ctx.save();
    ctx.translate(2.6, 3.4);
    ctx.fillStyle = 'rgba(2, 6, 23, 0.52)';
    for (let i = 0; i < elevPolys.length; i++) {
      this.fillPolygon(ctx, elevPolys[i]);
    }
    for (let i = 0; i < rampTransitions.length; i++) {
      const tr = rampTransitions[i];
      if (!tr || (tr.level || 0) !== 1) continue;
      if (tr.auxiliaryPolygon) this.fillPolygon(ctx, tr.auxiliaryPolygon);
      if (tr.goreDeckPolygon) this.fillPolygon(ctx, tr.goreDeckPolygon);
    }
    ctx.restore();

    // 3 & 4. Unified seamless 2-pass elevated bridge deck:
    // Pass A: unbroken exterior parapets (mainline decks + open C1 flare & U-fillet bullnose + elevation-graded ramp guardrails)
    ctx.lineJoin = 'round';
    ctx.lineCap = 'round';
    const mainParapetColor = this.layers.roadHierarchy ? '#38bdf8' : '#cbd5e1';
    ctx.strokeStyle = mainParapetColor;
    ctx.lineWidth = 1.45;
    ctx.fillStyle = '#64748b';
    for (let i = 0; i < elevPolys.length; i++) {
      this.fillPolygon(ctx, elevPolys[i]);
      ctx.stroke();
    }
    ctx.strokeStyle = mainParapetColor;
    ctx.lineWidth = 1.45;
    for (let i = 0; i < rampTransitions.length; i++) {
      const tr = rampTransitions[i];
      if (!tr || (tr.level || 0) !== 1) continue;
      if (tr.flareOuterEdge) this.strokePolyline(ctx, tr.flareOuterEdge);
      if (tr.goreBullnoseEdge) this.strokePolyline(ctx, tr.goreBullnoseEdge);
    }
    for (let i = 0; i < ramps.length; i++) {
      const segs = ramps[i].elevatedEdgeSegments;
      if (segs && segs.length > 0) {
        for (let s = 0; s < segs.length; s++) {
          const st = this.getRampParapetStyle(segs[s].uMid);
          ctx.strokeStyle = st.color;
          ctx.lineWidth = st.width;
          this.strokePolyline(ctx, segs[s].points);
        }
      } else if (ramps[i].elevatedEdgePolylines) {
        ctx.strokeStyle = this.layers.roadHierarchy ? '#818cf8' : '#94a3b8';
        ctx.lineWidth = 1.2;
        this.strokePolyline(ctx, ramps[i].elevatedEdgePolylines[0]);
        this.strokePolyline(ctx, ramps[i].elevatedEdgePolylines[1]);
      }
    }

    // Pass B: unified asphalt deck fill erases every internal seam across straights, curves, flares, gore decks & ramps!
    ctx.fillStyle = '#24344d';
    for (let i = 0; i < elevPolys.length; i++) {
      this.fillPolygon(ctx, elevPolys[i]);
    }
    for (let i = 0; i < rampTransitions.length; i++) {
      const tr = rampTransitions[i];
      if (!tr || (tr.level || 0) !== 1) continue;
      if (tr.auxiliaryPolygon) this.fillPolygon(ctx, tr.auxiliaryPolygon);
      if (tr.goreDeckPolygon) this.fillPolygon(ctx, tr.goreDeckPolygon);
    }
    for (let i = 0; i < ramps.length; i++) {
      const strips = ramps[i].elevatedVisualStrips;
      if (strips && strips.length > 0) {
        for (let s = 0; s < strips.length; s++) {
          ctx.fillStyle = this.getRampAsphaltColor(strips[s].uMid);
          this.fillPolygon(ctx, strips[s].poly);
        }
      } else if (ramps[i].elevatedVisualPolygon || ramps[i].elevatedPolygon) {
        ctx.fillStyle = '#24344d';
        this.fillPolygon(ctx, ramps[i].elevatedVisualPolygon || ramps[i].elevatedPolygon);
      }
    }

    // 5. Expansion joints & lane markings on elevated deck
    const elevCenterlines = world.scenario.elevatedCenterlines || [];
    if (elevCenterlines.length > 0) {
      for (let i = 0; i < elevCenterlines.length; i++) {
        const cl = elevCenterlines[i];
        const pts = cl.points;
        if (!pts || pts.length < 2) continue;
        ctx.strokeStyle = cl.color || 'rgba(241, 245, 249, 0.70)';
        ctx.lineWidth = cl.lineWidth || 0.24;
        if (cl.dashed === false) ctx.setLineDash([]);
        else ctx.setLineDash([2.4, 2.2]);
        ctx.beginPath();
        ctx.moveTo(pts[0][0], pts[0][1]);
        for (let j = 1; j < pts.length; j++) {
          ctx.lineTo(pts[j][0], pts[j][1]);
        }
        ctx.stroke();
      }
      ctx.setLineDash([]);
    }

    for (let i = 0; i < lanes.length; i++) {
      const l = lanes[i];
      if ((l.level || 0) !== 1) continue;
      const rx = -l.dirY;
      const ry = l.dirX;
      const hw = l.width * 0.5;
      const len = Math.hypot(l.x2 - l.x1, l.y2 - l.y1);
      if (len < 12) continue;

      // Subtle concrete expansion joints every 26m
      ctx.strokeStyle = 'rgba(148, 163, 184, 0.16)';
      ctx.lineWidth = 0.22;
      for (let s = 18; s < len; s += 26) {
        const px = l.x1 + l.dirX * s;
        const py = l.y1 + l.dirY * s;
        ctx.beginPath();
        ctx.moveTo(px - rx * hw, py - ry * hw);
        ctx.lineTo(px + rx * hw, py + ry * hw);
        ctx.stroke();
      }

      // Express carriageway edge lines: yellow solid inner (median) edge + white solid outer edge
      // Outer white edge breaks collinearly across L1 mergeLines so dashed merge/diverge & gore V-frame flow seamlessly!
      ctx.setLineDash([]);
      ctx.strokeStyle = 'rgba(250, 204, 21, 0.76)';
      ctx.lineWidth = 0.26;
      ctx.beginPath();
      ctx.moveTo(l.x1 - rx * (hw - 0.35), l.y1 - ry * (hw - 0.35));
      ctx.lineTo(l.x2 - rx * (hw - 0.35), l.y2 - ry * (hw - 0.35));
      ctx.stroke();

      const gaps = this.collectEdgeGaps(l, len, rx, ry, hw, mergeLines, null, 1, false);
      ctx.strokeStyle = 'rgba(248, 250, 252, 0.88)';
      ctx.lineWidth = 0.30;
      this.strokeOffsetLineWithGaps(ctx, l, len, rx, ry, hw - 0.35, gaps);

      // Dashed white lane dividers for 2-lane / 3-lane one-way deck
      const lpd = Math.max(1, l.lanesPerDir || 1);
      if (lpd >= 2) {
        const laneW = l.width / lpd;
        ctx.strokeStyle = 'rgba(241, 245, 249, 0.72)';
        ctx.lineWidth = 0.24;
        ctx.setLineDash([2.4, 2.2]);
        for (let k = 1; k < lpd; k++) {
          const off = -hw + k * laneW;
          ctx.beginPath();
          ctx.moveTo(l.x1 + rx * off, l.y1 + ry * off);
          ctx.lineTo(l.x2 + rx * off, l.y2 + ry * off);
          ctx.stroke();
        }
        ctx.setLineDash([]);
      }

      // One-way directional arrows across lanes every 48m
      const laneW = l.width / lpd;
      for (let s = 28; s < len - 14; s += 48) {
        const px = l.x1 + l.dirX * s;
        const py = l.y1 + l.dirY * s;
        const ang = Math.atan2(l.dirY, l.dirX);
        for (let k = 0; k < lpd; k++) {
          const off = -hw + (k + 0.5) * laneW;
          this.drawTurnArrowGlyph(ctx, px + rx * off, py + ry * off, ang, 'S', 0.92, 'rgba(224, 242, 254, 0.52)');
        }
      }
    }

    // 6. Elevated gore chevron hatching, dashed merge/diverge lines & ramp arrows (cleanly clear of mainline & midpoint seam)
    this.drawGoreZonesAndMergeLines(ctx, world.scenario, 1);
    for (let i = 0; i < ramps.length; i++) {
      this.drawRampArrows(ctx, ramps[i], 0.56, 1.0, 'rgba(224, 231, 255, 0.72)');
    }
  }

  drawTurnArrowGlyph(ctx, x, y, angle, turnCode, scale = 1.0, color = 'rgba(241, 245, 249, 0.76)') {
    if (!turnCode) return;
    const hasS = turnCode.includes('S');
    const hasL = turnCode.includes('L');
    const hasR = turnCode.includes('R');
    ctx.save();
    ctx.translate(x, y);
    ctx.rotate(angle);
    ctx.scale(scale, scale);
    ctx.strokeStyle = color;
    ctx.fillStyle = color;
    ctx.lineCap = 'butt';
    ctx.lineJoin = 'round';
    ctx.setLineDash([]);

    const drawHead = (hx, hy, dirAng, sz = 0.62) => {
      ctx.save();
      ctx.translate(hx, hy);
      ctx.rotate(dirAng);
      ctx.beginPath();
      ctx.moveTo(sz * 1.15, 0);
      ctx.lineTo(-sz * 0.55, -sz * 0.72);
      ctx.lineTo(-sz * 0.25, 0);
      ctx.lineTo(-sz * 0.55, sz * 0.72);
      ctx.closePath();
      ctx.fill();
      ctx.restore();
    };

    ctx.lineWidth = 0.34;
    if (hasS) {
      // Main straight stem
      ctx.beginPath();
      ctx.moveTo(-1.75, 0);
      ctx.lineTo(1.05, 0);
      ctx.stroke();
      drawHead(1.45, 0, 0, 0.66);
      if (hasL) {
        // Left branch (-y in y-down coords)
        ctx.lineWidth = 0.30;
        ctx.beginPath();
        ctx.moveTo(-0.35, 0);
        ctx.quadraticCurveTo(0.25, 0, 0.25, -0.82);
        ctx.stroke();
        drawHead(0.25, -1.08, -Math.PI * 0.5, 0.56);
      }
      if (hasR) {
        // Right branch (+y in y-down coords)
        ctx.lineWidth = 0.30;
        ctx.beginPath();
        ctx.moveTo(-0.35, 0);
        ctx.quadraticCurveTo(0.25, 0, 0.25, 0.82);
        ctx.stroke();
        drawHead(0.25, 1.08, Math.PI * 0.5, 0.56);
      }
    } else if (hasL && hasR) {
      // Forking left + right
      ctx.beginPath();
      ctx.moveTo(-1.55, 0);
      ctx.lineTo(-0.15, 0);
      ctx.stroke();
      ctx.lineWidth = 0.30;
      ctx.beginPath();
      ctx.moveTo(-0.15, 0);
      ctx.quadraticCurveTo(0.45, 0, 0.45, -0.82);
      ctx.stroke();
      drawHead(0.45, -1.08, -Math.PI * 0.5, 0.58);
      ctx.beginPath();
      ctx.moveTo(-0.15, 0);
      ctx.quadraticCurveTo(0.45, 0, 0.45, 0.82);
      ctx.stroke();
      drawHead(0.45, 1.08, Math.PI * 0.5, 0.58);
    } else if (hasL) {
      // Dedicated left-turn arrow
      ctx.beginPath();
      ctx.moveTo(-1.55, 0.25);
      ctx.lineTo(0.05, 0.25);
      ctx.quadraticCurveTo(0.65, 0.25, 0.65, -0.58);
      ctx.stroke();
      drawHead(0.65, -0.95, -Math.PI * 0.5, 0.66);
    } else if (hasR) {
      // Dedicated right-turn arrow
      ctx.beginPath();
      ctx.moveTo(-1.55, -0.25);
      ctx.lineTo(0.05, -0.25);
      ctx.quadraticCurveTo(0.65, -0.25, 0.65, 0.58);
      ctx.stroke();
      drawHead(0.65, 0.95, Math.PI * 0.5, 0.66);
    }
    ctx.restore();
  }

  drawYieldTriangle(ctx, x, y, dirX, dirY) {
    ctx.save();
    ctx.translate(x, y);
    ctx.rotate(Math.atan2(dirY, dirX));
    ctx.strokeStyle = 'rgba(248, 250, 252, 0.82)';
    ctx.lineWidth = 0.26;
    ctx.setLineDash([]);
    // Hollow inverted triangle pointing back toward approaching traffic (-x)
    ctx.beginPath();
    ctx.moveTo(-1.15, 0);
    ctx.lineTo(0.75, -0.85);
    ctx.lineTo(0.75, 0.85);
    ctx.closePath();
    ctx.stroke();
    ctx.restore();
  }

  drawGoreZonesAndMergeLines(ctx, scenario, level) {
    const mergeLines = scenario.mergeLines || [];
    if (mergeLines.length > 0) {
      ctx.save();
      ctx.strokeStyle = 'rgba(248, 250, 252, 0.88)';
      ctx.lineWidth = 0.30;
      ctx.setLineDash([1.6, 1.4]);
      for (let i = 0; i < mergeLines.length; i++) {
        const ml = mergeLines[i];
        if ((ml.level || 0) !== level) continue;
        ctx.beginPath();
        ctx.moveTo(ml.x1, ml.y1);
        ctx.lineTo(ml.x2, ml.y2);
        ctx.stroke();
      }
      ctx.setLineDash([]);
      ctx.restore();
    }

    const goreZones = scenario.goreZones || [];
    for (let i = 0; i < goreZones.length; i++) {
      const gz = goreZones[i];
      if (!gz || (gz.level || 0) !== level || !gz.polygon || gz.polygon.length < 3) continue;
      const poly = gz.polygon;
      let minX = Infinity, maxX = -Infinity, minY = Infinity, maxY = -Infinity;
      for (let k = 0; k < poly.length; k++) {
        if (poly[k][0] < minX) minX = poly[k][0];
        if (poly[k][0] > maxX) maxX = poly[k][0];
        if (poly[k][1] < minY) minY = poly[k][1];
        if (poly[k][1] > maxY) maxY = poly[k][1];
      }
      const cx = (minX + maxX) * 0.5;
      const cy = (minY + maxY) * 0.5;
      const span = Math.hypot(maxX - minX, maxY - minY) + 4;

      ctx.save();
      ctx.beginPath();
      ctx.moveTo(poly[0][0], poly[0][1]);
      for (let k = 1; k < poly.length; k++) ctx.lineTo(poly[k][0], poly[k][1]);
      ctx.closePath();
      ctx.fillStyle = 'rgba(15, 23, 42, 0.34)';
      ctx.fill();

      // Clipped diagonal white chevron hatching (斑马导流线 — cuts cleanly across the V-wedge!)
      ctx.save();
      ctx.clip();
      const baseAng = Math.atan2(gz.dirY ?? 0, gz.dirX ?? 1);
      const hatchAng = baseAng + (gz.kind === 'merge' ? Math.PI * 0.25 : -Math.PI * 0.25);
      const hx = Math.cos(hatchAng);
      const hy = Math.sin(hatchAng);
      const nx = -hy;
      const ny = hx;
      ctx.strokeStyle = 'rgba(248, 250, 252, 0.82)';
      ctx.lineWidth = 0.34;
      ctx.setLineDash([]);
      for (let s = -span * 0.6; s <= span * 0.6; s += 1.15) {
        const px = cx + nx * s;
        const py = cy + ny * s;
        ctx.beginPath();
        ctx.moveTo(px - hx * span, py - hy * span);
        ctx.lineTo(px + hx * span, py + hy * span);
        ctx.stroke();
      }
      ctx.restore();

      // Rebuild V-frame outline path (ctx.restore does NOT restore current path!)
      ctx.beginPath();
      ctx.moveTo(poly[0][0], poly[0][1]);
      for (let k = 1; k < poly.length; k++) ctx.lineTo(poly[k][0], poly[k][1]);
      ctx.closePath();
      ctx.strokeStyle = 'rgba(248, 250, 252, 0.92)';
      ctx.lineWidth = 0.28;
      ctx.setLineDash([]);
      ctx.lineJoin = 'round';
      ctx.stroke();
      ctx.restore();
    }

    const solidLines = scenario.solidLines || [];
    if (solidLines.length > 0) {
      ctx.save();
      ctx.setLineDash([]);
      ctx.lineCap = 'round';
      ctx.lineJoin = 'round';
      for (let i = 0; i < solidLines.length; i++) {
        const sl = solidLines[i];
        if (!sl || (sl.level || 0) !== level) continue;
        if (sl.kind === 'yellow') {
          ctx.strokeStyle = 'rgba(250, 204, 21, 0.88)';
          ctx.lineWidth = 0.28;
        } else {
          ctx.strokeStyle = 'rgba(248, 250, 252, 0.90)';
          ctx.lineWidth = 0.26;
        }
        if (Array.isArray(sl.points) && sl.points.length >= 2) {
          ctx.beginPath();
          ctx.moveTo(sl.points[0][0], sl.points[0][1]);
          for (let k = 1; k < sl.points.length; k++) {
            ctx.lineTo(sl.points[k][0], sl.points[k][1]);
          }
          ctx.stroke();
        } else if (
          Number.isFinite(sl.x1) &&
          Number.isFinite(sl.y1) &&
          Number.isFinite(sl.x2) &&
          Number.isFinite(sl.y2)
        ) {
          ctx.beginPath();
          ctx.moveTo(sl.x1, sl.y1);
          ctx.lineTo(sl.x2, sl.y2);
          ctx.stroke();
        }
      }
      ctx.restore();
    }
  }

  drawJunctionMarkings(ctx, world) {
    const junctions = world.scenario.junctions || [];
    if (junctions.length === 0) return;
    const lights = world.scenario.trafficLights || [];
    const costmap = world.costmap;
    const hasHierarchy = Boolean(costmap && costmap.hasRoadHierarchy);

    for (let ji = 0; ji < junctions.length; ji++) {
      const j = junctions[ji];
      if ((j.level || 0) !== 0 || !j.legs || j.legs.length === 0) continue;

      let signalized = false;
      for (let li = 0; li < lights.length; li++) {
        if ((lights[li].level || 0) === 0 && Math.hypot(lights[li].x - j.x, lights[li].y - j.y) <= 4.0) {
          signalized = true;
          break;
        }
      }

      let maxLegPrio = 0;
      if (hasHierarchy) {
        for (let li = 0; li < j.legs.length; li++) {
          const p = ROAD_CLASS_META[j.legs[li].roadClass]?.priority ?? 2;
          if (p > maxLegPrio) maxLegPrio = p;
        }
      }

      for (let li = 0; li < j.legs.length; li++) {
        const leg = j.legs[li];
        if (leg.allowIn === false) continue;

        const inDirX = -leg.dirX;
        const inDirY = -leg.dirY;
        const rInX = -inDirY;
        const rInY = inDirX;
        const lpd = Math.max(1, leg.lanesPerDir || 1);
        const hw = leg.halfRoad || 5.7;
        const stopD = (leg.mouthDist || 8.0) + 1.6;
        const laneW = leg.isOneWay ? (2 * hw) / lpd : hw / lpd;

        const pt = (s, off) => [j.x + leg.dirX * s + rInX * off, j.y + leg.dirY * s + rInY * off];

        // 1. Solid white approach channelization lines (路口实线导向车道线, 14m before stop line)
        if (lpd >= 2) {
          const solidEnd = stopD + 14.0;
          const midCheck = pt(stopD + 7.0, leg.isOneWay ? 0 : hw * 0.5);
          if (!costmap || costmap.isWalkableWorld(midCheck[0], midCheck[1], 0)) {
            ctx.save();
            ctx.strokeStyle = 'rgba(248, 250, 252, 0.78)';
            ctx.lineWidth = 0.24;
            ctx.setLineDash([]);
            for (let k = 1; k < lpd; k++) {
              const off = leg.isOneWay ? -hw + k * laneW : k * laneW;
              const p0 = pt(stopD + 0.3, off);
              const p1 = pt(solidEnd, off);
              ctx.beginPath();
              ctx.moveTo(p0[0], p0[1]);
              ctx.lineTo(p1[0], p1[1]);
              ctx.stroke();
            }
            ctx.restore();
          }
        }

        // 2. Unsignalized junction stop line / hierarchical yield double-dashed line + triangles
        if (!signalized) {
          const legPrio = hasHierarchy ? (ROAD_CLASS_META[leg.roadClass]?.priority ?? 2) : 2;
          const isMinorYield = hasHierarchy && legPrio < maxLegPrio;
          const offA = leg.isOneWay ? -hw + 0.3 : 0.35;
          const offB = hw - 0.3;
          ctx.save();
          if (isMinorYield) {
            // Double white dashed yield line (双白虚线减速让行线)
            ctx.strokeStyle = 'rgba(248, 250, 252, 0.85)';
            ctx.lineWidth = 0.34;
            ctx.setLineDash([0.85, 0.7]);
            for (const ds of [0, 0.65]) {
              const a = pt(stopD + ds, offA);
              const b = pt(stopD + ds, offB);
              ctx.beginPath();
              ctx.moveTo(a[0], a[1]);
              ctx.lineTo(b[0], b[1]);
              ctx.stroke();
            }
            ctx.setLineDash([]);
            // Inverted yield triangles centered in each lane
            for (let k = 0; k < lpd; k++) {
              const laneOff = leg.isOneWay ? -hw + (k + 0.5) * laneW : (k + 0.5) * laneW;
              const tp = pt(stopD + 2.8, laneOff);
              if (!costmap || costmap.isWalkableWorld(tp[0], tp[1], 0)) {
                this.drawYieldTriangle(ctx, tp[0], tp[1], inDirX, inDirY);
              }
            }
          } else {
            // Equal-rank unsignalized white stop/limit line
            const a = pt(stopD, offA);
            const b = pt(stopD, offB);
            ctx.strokeStyle = 'rgba(248, 250, 252, 0.64)';
            ctx.lineWidth = 0.38;
            ctx.setLineDash([]);
            ctx.beginPath();
            ctx.moveTo(a[0], a[1]);
            ctx.lineTo(b[0], b[1]);
            ctx.stroke();
          }
          ctx.restore();
        }

        // 3. Per-lane directional arrow markings (路口按车道转向箭头标线)
        const laneTurns = getLegLaneTurns(j, li);
        const arrowAng = Math.atan2(inDirY, inDirX);
        const arrowDists = lpd >= 2 ? [stopD + 6.6, stopD + 19.5] : [stopD + 6.4];
        const arrowScale = laneW >= 3.2 ? 0.96 : 0.80;
        for (let di = 0; di < arrowDists.length; di++) {
          const s = arrowDists[di];
          for (let k = 0; k < lpd; k++) {
            const laneOff = leg.isOneWay ? -hw + (k + 0.5) * laneW : (k + 0.5) * laneW;
            const ap = pt(s, laneOff);
            if (costmap) {
              if (!costmap.isWalkableWorld(ap[0], ap[1], 0)) continue;
              const gx = Math.floor(ap[0] / costmap.cellSize);
              const gy = Math.floor(ap[1] / costmap.cellSize);
              if (costmap.inBounds(gx, gy) && costmap.isOpenZone[costmap.idx(gx, gy, 0)] === 1) continue;
            }
            this.drawTurnArrowGlyph(ctx, ap[0], ap[1], arrowAng, laneTurns[k], arrowScale);
          }
        }
      }
    }
  }

  strokePolyline(ctx, pts) {
    if (!pts || pts.length < 2) return;
    ctx.beginPath();
    ctx.moveTo(pts[0][0], pts[0][1]);
    for (let i = 1; i < pts.length; i++) {
      ctx.lineTo(pts[i][0], pts[i][1]);
    }
    ctx.stroke();
  }

  fillPolygon(ctx, poly) {
    if (!poly || poly.length < 3) return;
    ctx.beginPath();
    ctx.moveTo(poly[0][0], poly[0][1]);
    for (let i = 1; i < poly.length; i++) {
      ctx.lineTo(poly[i][0], poly[i][1]);
    }
    ctx.closePath();
    ctx.fill();
  }

  strokePolygon(ctx, poly) {
    if (!poly || poly.length < 3) return;
    ctx.beginPath();
    ctx.moveTo(poly[0][0], poly[0][1]);
    for (let i = 1; i < poly.length; i++) {
      ctx.lineTo(poly[i][0], poly[i][1]);
    }
    ctx.closePath();
    ctx.stroke();
  }

  render(world) {
    this.syncViewport(world);
    if (this.viewW < 10 || this.viewH < 10) return;

    const camKey = `${world.scenario.id}|${this.canvas.width}x${this.canvas.height}|${this.zoom.toFixed(3)}|${this.camX.toFixed(2)}|${this.camY.toFixed(2)}|${this.layers.roadHierarchy ? 1 : 0}`;
    if (
      this.cachedScenarioId !== world.scenario.id ||
      this.cachedW !== world.costmap.worldWidth ||
      this.cachedH !== world.costmap.worldHeight ||
      this.cachedCamKey !== camKey ||
      !this.bgCanvas
    ) {
      this.buildStaticLayer(world);
    }

    const ctx = this.ctx;
    // Pass 1: Ground static layer
    ctx.setTransform(1, 0, 0, 1, 0, 0);
    ctx.drawImage(this.bgCanvas, 0, 0);

    const inspected = world.getInspectedAgent();
    const inspectedZ = inspected.vehicle.z !== undefined ? inspected.vehicle.z : (inspected.vehicle.level || 0);
    const inspectedElevated = inspectedZ >= 0.35;
    const allAgents = world.getAllAgents();
    const vb = this.getVisibleWorldBounds(12);
    const fastMode = allAgents.length > 60;
    const multiLevel = (world.scenario.numLevels || 1) > 1;
    const visIds = inspected.lastPerception.visibleIds;
    const goalLv = inspected.flowField.goalLevel || 0;

    // Pass 2: Ground dynamic layer (underneath overpass!)
    ctx.setTransform(this.dpr, 0, 0, this.dpr, 0, 0);
    ctx.save();
    ctx.translate(this.offsetX, this.offsetY);
    ctx.scale(this.scale, this.scale);

    this.drawTrafficHeatmap(ctx, world, 0, vb);
    this.drawTbtRouteAndCorridor(ctx, world, inspected, 0);

    if (!inspectedElevated) {
      if (this.layers.flowField) this.drawFlowField(ctx, inspected.flowField, world.costmap, 0);
      if (this.layers.dsf) this.drawDsfHeatmap(ctx, world, inspected, 0);
      if (this.layers.perception) this.drawPerception(ctx, inspected.lastPerception);
    }

    if (!multiLevel || goalLv === 0) {
      this.drawGoal(ctx, inspected.flowField, world.simTime, inspected.isEgo, multiLevel ? 'L0' : '');
    }

    if (world.trafficLights && world.trafficLights.enabled) {
      this.drawTrafficLights(ctx, world.trafficLights, world.simTime);
      if (world.scenario.crosswalks && world.scenario.crosswalks.length > 0) {
        this.drawPedSignals(ctx, world.scenario.crosswalks, world.trafficLights, world.simTime, vb);
      }
    }

    if (this.layers.trail && !inspectedElevated) {
      this.drawTrail(ctx, inspected.vehicle.trail, inspected.isEgo ? '#38bdf8' : inspected.vehicle.color);
    }
    if (this.layers.allPlans) {
      this.drawAllAgentPlans(ctx, allAgents, inspected.vehicle.id, vb, 0);
    }
    if (this.layers.mppi && !inspectedElevated) {
      this.drawMppiTrajectories(ctx, inspected);
    }
    this.drawNegotiationTargets(ctx, world, inspected, 0);

    if (!inspected.isEgo && !inspectedElevated) {
      const v = inspected.vehicle;
      ctx.save();
      ctx.strokeStyle = '#fef08a';
      ctx.lineWidth = 0.42;
      ctx.beginPath();
      ctx.arc(v.x, v.y, 3.6 + 0.35 * Math.sin(world.simTime * 6), 0, Math.PI * 2);
      ctx.stroke();
      ctx.restore();
    }

    for (let i = 0; i < world.stalledCars.length; i++) {
      const sc = world.stalledCars[i];
      if (multiLevel && (sc.z !== undefined ? sc.z : (sc.level || 0)) >= 0.35) continue;
      this.drawVehicle(ctx, sc, world.simTime, true, 1.0, fastMode);
    }
    for (let i = 0; i < allAgents.length; i++) {
      const a = allAgents[i];
      if (a.isEgo) continue;
      const v = a.vehicle;
      const vz = v.z !== undefined ? v.z : (v.level || 0);
      if (multiLevel && vz >= 0.35) continue;
      if (v.x < vb.minX || v.x > vb.maxX || v.y < vb.minY || v.y > vb.maxY) continue;
      const isSelf = v.id === inspected.vehicle.id;
      const alpha = !this.layers.perception || isSelf || visIds.has(v.id) ? 1.0 : 0.46;
      this.drawVehicle(ctx, v, world.simTime, false, alpha, fastMode);
    }
    if (this.layers.pedestrians && world.pedestrians && world.pedestrians.length > 0) {
      this.drawPedestrians(ctx, world.pedestrians, inspected.lastPerception.visiblePedIds, vb);
    }
    if (!multiLevel || (world.ego.z !== undefined ? world.ego.z : (world.ego.level || 0)) < 0.35) {
      const egoAlpha = !this.layers.perception || inspected.isEgo || visIds.has('ego') ? 1.0 : 0.55;
      this.drawVehicle(ctx, world.ego, world.simTime, false, egoAlpha, fastMode);
    }
    ctx.restore();

    // Pass 3 & 4: Elevated bridge deck + elevated dynamic vehicles
    if (multiLevel && this.bgElevatedCanvas) {
      ctx.setTransform(1, 0, 0, 1, 0, 0);
      ctx.save();
      ctx.globalAlpha = this.layers.transparentOverpass ? 0.58 : 1.0;
      ctx.drawImage(this.bgElevatedCanvas, 0, 0);
      ctx.restore();

      ctx.setTransform(this.dpr, 0, 0, this.dpr, 0, 0);
      ctx.save();
      ctx.translate(this.offsetX, this.offsetY);
      ctx.scale(this.scale, this.scale);

      this.drawTrafficHeatmap(ctx, world, 1, vb);
      this.drawTbtRouteAndCorridor(ctx, world, inspected, 1);

      if (inspectedElevated) {
        if (this.layers.flowField) this.drawFlowField(ctx, inspected.flowField, world.costmap, 1);
        if (this.layers.dsf) this.drawDsfHeatmap(ctx, world, inspected, 1);
        if (this.layers.perception) this.drawPerception(ctx, inspected.lastPerception);
      }

      if (goalLv === 1) {
        this.drawGoal(ctx, inspected.flowField, world.simTime, inspected.isEgo, 'L1');
      }

      if (this.layers.trail && inspectedElevated) {
        this.drawTrail(ctx, inspected.vehicle.trail, inspected.isEgo ? '#38bdf8' : inspected.vehicle.color);
      }
      if (this.layers.allPlans) {
        this.drawAllAgentPlans(ctx, allAgents, inspected.vehicle.id, vb, 1);
      }
      if (this.layers.mppi && inspectedElevated) {
        this.drawMppiTrajectories(ctx, inspected);
      }
      this.drawNegotiationTargets(ctx, world, inspected, 1);

      if (!inspected.isEgo && inspectedElevated) {
        const v = inspected.vehicle;
        ctx.save();
        ctx.strokeStyle = '#fef08a';
        ctx.lineWidth = 0.42;
        ctx.beginPath();
        ctx.arc(v.x, v.y, 3.8 + 0.35 * Math.sin(world.simTime * 6), 0, Math.PI * 2);
        ctx.stroke();
        ctx.restore();
      }

      for (let i = 0; i < world.stalledCars.length; i++) {
        const sc = world.stalledCars[i];
        if ((sc.z !== undefined ? sc.z : (sc.level || 0)) < 0.35) continue;
        this.drawVehicle(ctx, sc, world.simTime, true, 1.0, fastMode);
      }
      for (let i = 0; i < allAgents.length; i++) {
        const a = allAgents[i];
        if (a.isEgo) continue;
        const v = a.vehicle;
        const vz = v.z !== undefined ? v.z : (v.level || 0);
        if (vz < 0.35) continue;
        if (v.x < vb.minX || v.x > vb.maxX || v.y < vb.minY || v.y > vb.maxY) continue;
        const isSelf = v.id === inspected.vehicle.id;
        const alpha = !this.layers.perception || isSelf || visIds.has(v.id) ? 1.0 : 0.46;
        this.drawVehicle(ctx, v, world.simTime, false, alpha, fastMode);
      }
      if ((world.ego.z !== undefined ? world.ego.z : (world.ego.level || 0)) >= 0.35) {
        const egoAlpha = !this.layers.perception || inspected.isEgo || visIds.has('ego') ? 1.0 : 0.55;
        this.drawVehicle(ctx, world.ego, world.simTime, false, egoAlpha, fastMode);
      }

      ctx.restore();
    }
  }

  getNavSummary(world, inspected) {
    if (!inspected) return null;
    if (inspected.navSummary) return inspected.navSummary;
    if (inspected.getNavSummary) {
      return inspected.getNavSummary(
        world.trafficState?.edgeTravelTime,
        world.edgeSpeedRatio,
        world.simTime
      );
    }
    return null;
  }

  edgePointMatchesLevel(edge, pt, level) {
    if (edge.kind === 'ramp') {
      const u = pt.uElev !== undefined ? pt.uElev : (edge.level || 0);
      return level === 0 ? u <= 0.65 : u >= 0.35;
    }
    return (edge.level || 0) === level;
  }

  strokeEdgeLevelRuns(ctx, edge, level, lateralOffset = 0) {
    const pts = edge.points;
    if (!pts || pts.length < 2) return;
    let inRun = false;
    let runLen = 0;
    for (let i = 0; i < pts.length; i++) {
      const p = pts[i];
      if (!this.edgePointMatchesLevel(edge, p, level)) {
        if (inRun && runLen >= 2) ctx.stroke();
        inRun = false;
        runLen = 0;
        continue;
      }
      const ox = lateralOffset !== 0 ? (-p.dy || 0) * lateralOffset : 0;
      const oy = lateralOffset !== 0 ? (p.dx || 0) * lateralOffset : 0;
      const px = p.x + ox;
      const py = p.y + oy;
      if (!inRun) {
        ctx.beginPath();
        ctx.moveTo(px, py);
        inRun = true;
        runLen = 1;
      } else {
        ctx.lineTo(px, py);
        runLen++;
      }
    }
    if (inRun && runLen >= 2) ctx.stroke();
  }

  drawTrafficHeatmap(ctx, world, level, vb) {
    if (!this.layers.trafficHeatmap || !world.roadGraph?.enabled || !world.edgeSpeedRatio) return;
    const edges = world.roadGraph.edges;
    const ratios = world.edgeSpeedRatio;
    if (!edges || edges.length === 0) return;

    ctx.save();
    ctx.lineCap = 'round';
    ctx.lineJoin = 'round';
    for (let i = 0; i < edges.length; i++) {
      const e = edges[i];
      if (!e || !e.points || e.points.length < 2) continue;
      if (e.kind !== 'ramp' && (e.level || 0) !== level) continue;
      if (e.bbox) {
        if (e.bbox.maxX < vb.minX || e.bbox.minX > vb.maxX || e.bbox.maxY < vb.minY || e.bbox.minY > vb.maxY) {
          continue;
        }
      }
      const ratio = ratios[e.id];
      if (ratio === undefined || Number.isNaN(ratio)) continue;

      let color;
      if (ratio >= 0.70) {
        color = 'rgba(34, 197, 94, 0.20)';
      } else if (ratio >= 0.45) {
        color = 'rgba(245, 158, 11, 0.44)';
      } else if (ratio >= 0.25) {
        color = 'rgba(239, 68, 68, 0.58)';
      } else {
        color = 'rgba(185, 28, 28, 0.72)';
      }

      const hw = e.halfWidth || (e.width ? e.width * 0.5 : 3.5);
      const latOff = e.isTwoWay && !e.isOneWay ? hw * 0.52 : 0;
      ctx.strokeStyle = color;
      ctx.lineWidth = Math.max(1.0, Math.min(3.4, hw * 0.45));
      this.strokeEdgeLevelRuns(ctx, e, level, latOff);
    }
    ctx.restore();
  }

  drawTbtRouteAndCorridor(ctx, world, inspected, level) {
    if (!this.layers.tbtRoute) return;
    const summary = this.getNavSummary(world, inspected);
    if (!summary || !summary.active) return;

    // 1. Active corridor edges covering full road width
    const graph = world.roadGraph;
    if (graph?.enabled && graph.edges && summary.corridorEdgeIds && summary.corridorEdgeIds.length > 0) {
      const edges = graph.edges;
      let edgeMap = null;
      ctx.save();
      ctx.strokeStyle = 'rgba(56, 189, 248, 0.11)';
      ctx.lineCap = 'round';
      ctx.lineJoin = 'round';
      for (let i = 0; i < summary.corridorEdgeIds.length; i++) {
        const id = summary.corridorEdgeIds[i];
        let e = edges[id];
        if (!e || e.id !== id) {
          if (!edgeMap) {
            edgeMap = new Map();
            for (let k = 0; k < edges.length; k++) edgeMap.set(edges[k].id, edges[k]);
          }
          e = edgeMap.get(id);
        }
        if (!e || !e.points || e.points.length < 2) continue;
        if (e.kind !== 'ramp' && (e.level || 0) !== level) continue;
        const hw = e.halfWidth || (e.width ? e.width * 0.5 : 3.5);
        if (e.isTwoWay && !e.isOneWay) {
          ctx.lineWidth = hw + 0.8;
          this.strokeEdgeLevelRuns(ctx, e, level, hw * 0.5);
        } else {
          const w = e.width || hw * 2;
          ctx.lineWidth = w + 1.0;
          this.strokeEdgeLevelRuns(ctx, e, level, 0);
        }
      }
      ctx.restore();
    }

    // 2. Subtle dashed cyan bounding box for local corridor FlowField window
    const inspectedZ = inspected.vehicle.z !== undefined ? inspected.vehicle.z : (inspected.vehicle.level || 0);
    const inspectedLv = inspectedZ >= 0.35 ? 1 : 0;
    if (summary.corridorBBox && level === inspectedLv) {
      const b = summary.corridorBBox;
      ctx.save();
      ctx.strokeStyle = 'rgba(56, 189, 248, 0.42)';
      ctx.lineWidth = Math.max(0.32, 0.48 / Math.max(1, this.zoom * 0.6));
      ctx.setLineDash([2.4, 1.8]);
      ctx.strokeRect(b.minX, b.minY, b.maxX - b.minX, b.maxY - b.minY);
      ctx.setLineDash([]);
      ctx.restore();
    }

    // 3. Remaining TBT navigation ribbon filtered to current level
    const poly = summary.polyline;
    if (poly && poly.length >= 2) {
      const strokePolyRuns = () => {
        let inRun = false;
        let runLen = 0;
        for (let i = 0; i < poly.length; i++) {
          const pt = poly[i];
          const lv = pt[2] ?? 0;
          const onLevel = level === 0 ? lv <= 0.65 : lv >= 0.35;
          if (!onLevel) {
            if (inRun && runLen >= 2) ctx.stroke();
            inRun = false;
            runLen = 0;
            continue;
          }
          if (!inRun) {
            ctx.beginPath();
            ctx.moveTo(pt[0], pt[1]);
            inRun = true;
            runLen = 1;
          } else {
            ctx.lineTo(pt[0], pt[1]);
            runLen++;
          }
        }
        if (inRun && runLen >= 2) ctx.stroke();
      };

      ctx.save();
      ctx.lineCap = 'round';
      ctx.lineJoin = 'round';

      // Outer dark halo
      ctx.strokeStyle = 'rgba(15, 23, 42, 0.78)';
      ctx.lineWidth = 2.6;
      strokePolyRuns();

      // Glowing navigation blue core
      ctx.strokeStyle = '#38bdf8';
      ctx.lineWidth = 1.45;
      strokePolyRuns();

      // Subtle dashed white direction ticks
      ctx.strokeStyle = 'rgba(240, 249, 255, 0.75)';
      ctx.lineWidth = 0.52;
      ctx.setLineDash([1.6, 3.4]);
      strokePolyRuns();
      ctx.setLineDash([]);
      ctx.restore();
    }

    // 4. Pulsing ring at next maneuver when on this level
    const nm = summary.nextManeuver;
    if (nm && nm.turnType !== 'arrive' && (nm.level ?? 0) === level) {
      const pulse = 1 + 0.18 * Math.sin(world.simTime * 5.2);
      ctx.save();
      ctx.strokeStyle = summary.rerouteHighlight ? 'rgba(251, 191, 36, 0.92)' : 'rgba(56, 189, 248, 0.92)';
      ctx.fillStyle = summary.rerouteHighlight ? 'rgba(245, 158, 11, 0.18)' : 'rgba(56, 189, 248, 0.18)';
      ctx.lineWidth = 0.45;
      ctx.beginPath();
      ctx.arc(nm.x, nm.y, 2.8 * pulse, 0, Math.PI * 2);
      ctx.fill();
      ctx.stroke();

      ctx.fillStyle = '#f8fafc';
      ctx.beginPath();
      ctx.arc(nm.x, nm.y, 0.72, 0, Math.PI * 2);
      ctx.fill();
      ctx.restore();
    }
  }

  drawFlowField(ctx, ff, costmap, level = 0) {
    const step = costmap.worldWidth > 260 ? (this.zoom > 2.0 ? 6 : 10) : costmap.worldWidth > 140 ? 6 : 4;
    const vb = this.getVisibleWorldBounds(step);
    let minX = vb.minX;
    let maxX = vb.maxX;
    let minY = vb.minY;
    let maxY = vb.maxY;
    const isCorridor = Boolean(ff.isCorridorField && ff.bboxWorld);
    if (isCorridor) {
      minX = Math.max(minX, ff.bboxWorld.minX);
      maxX = Math.min(maxX, ff.bboxWorld.maxX);
      minY = Math.max(minY, ff.bboxWorld.minY);
      maxY = Math.min(maxY, ff.bboxWorld.maxY);
      if (minX > maxX || minY > maxY) return;
    }
    const startX = Math.max(3, Math.floor(minX / step) * step);
    const startY = Math.max(3, Math.floor(minY / step) * step);
    ctx.strokeStyle = 'rgba(56, 189, 248, 0.36)';
    ctx.fillStyle = 'rgba(56, 189, 248, 0.42)';
    ctx.lineWidth = Math.max(0.18, 0.24 / Math.max(1, this.zoom * 0.65));
    for (let y = startY; y <= maxY; y += step) {
      for (let x = startX; x <= maxX; x += step) {
        if (isCorridor && ff.isInsideCorridor && !ff.isInsideCorridor(x, y, level)) continue;
        if (!costmap.isWalkableWorld(x, y, level)) continue;
        const g = ff.sampleGradient(x, y, false, level);
        const len = step >= 10 ? 3.2 : costmap.worldWidth > 140 ? 2.1 : 1.65;
        const ex = x + g.x * len;
        const ey = y + g.y * len;
        ctx.beginPath();
        ctx.moveTo(x, y);
        ctx.lineTo(ex, ey);
        ctx.stroke();

        const ang = Math.atan2(g.y, g.x);
        const head = len * 0.36;
        ctx.beginPath();
        ctx.moveTo(ex, ey);
        ctx.lineTo(ex - Math.cos(ang - 0.55) * head, ey - Math.sin(ang - 0.55) * head);
        ctx.lineTo(ex - Math.cos(ang + 0.55) * head, ey - Math.sin(ang + 0.55) * head);
        ctx.closePath();
        ctx.fill();
      }
    }
  }

  drawDsfHeatmap(ctx, world, inspected, level = 0) {
    const step = world.costmap.worldWidth > 260 ? (this.zoom > 1.8 ? 2.5 : 3.5) : world.costmap.worldWidth > 140 ? 2.5 : 2.0;
    const vb = this.getVisibleWorldBounds(6);
    const gxMin = Math.max(0, Math.floor(vb.minX / step));
    const gxMax = Math.min(Math.floor(world.costmap.worldWidth / step) - 1, Math.ceil(vb.maxX / step));
    const gyMin = Math.max(0, Math.floor(vb.minY / step));
    const gyMax = Math.min(Math.floor(world.costmap.worldHeight / step) - 1, Math.ceil(vb.maxY / step));
    const grid = computeDsfGridForRender(
      world.costmap.worldWidth,
      world.costmap.worldHeight,
      step,
      inspected.lastPerception.allObstacles,
      inspected.driverParams.safetyScale
    );
    for (let gy = gyMin; gy <= gyMax; gy++) {
      for (let gx = gxMin; gx <= gxMax; gx++) {
        const val = grid.values[gy * grid.cols + gx];
        if (val < 0.14) continue;
        const wx = gx * step;
        const wy = gy * step;
        if (!world.costmap.isWalkableWorld(wx + step * 0.5, wy + step * 0.5, level)) continue;
        const alpha = Math.min(0.45, val * 0.34);
        if (val > 0.72) {
          ctx.fillStyle = `rgba(244, 63, 94, ${alpha.toFixed(3)})`;
        } else if (val > 0.38) {
          ctx.fillStyle = `rgba(251, 146, 60, ${alpha.toFixed(3)})`;
        } else {
          ctx.fillStyle = `rgba(250, 204, 21, ${(alpha * 0.75).toFixed(3)})`;
        }
        ctx.fillRect(wx, wy, step + 0.1, step + 0.1);
      }
    }
  }

  drawPerception(ctx, perception) {
    if (!perception || !perception.polygon || perception.polygon.length < 3) return;
    const { eye, polygon, phantoms } = perception;

    ctx.save();
    ctx.beginPath();
    ctx.moveTo(eye.x, eye.y);
    for (let i = 0; i < polygon.length; i++) {
      ctx.lineTo(polygon[i][0], polygon[i][1]);
    }
    ctx.closePath();
    ctx.fillStyle = 'rgba(56, 189, 248, 0.08)';
    ctx.fill();
    ctx.strokeStyle = 'rgba(56, 189, 248, 0.3)';
    ctx.lineWidth = 0.24;
    ctx.stroke();

    for (let i = 0; i < phantoms.length; i++) {
      const p = phantoms[i];
      ctx.save();
      ctx.strokeStyle = 'rgba(244, 63, 94, 0.76)';
      ctx.fillStyle = 'rgba(244, 63, 94, 0.22)';
      ctx.lineWidth = 0.3;
      ctx.setLineDash([0.65, 0.5]);
      ctx.beginPath();
      ctx.arc(p.x, p.y, 1.9, 0, Math.PI * 2);
      ctx.fill();
      ctx.stroke();
      ctx.setLineDash([]);

      ctx.strokeStyle = 'rgba(244, 63, 94, 0.38)';
      ctx.beginPath();
      ctx.moveTo(p.cornerX, p.cornerY);
      ctx.lineTo(p.x, p.y);
      ctx.stroke();

      const ax = p.x + Math.cos(p.theta) * 3.0;
      const ay = p.y + Math.sin(p.theta) * 3.0;
      ctx.strokeStyle = 'rgba(251, 113, 133, 0.88)';
      ctx.beginPath();
      ctx.moveTo(p.x, p.y);
      ctx.lineTo(ax, ay);
      ctx.stroke();
      ctx.restore();
    }
    ctx.restore();
  }

  drawTrafficLights(ctx, trafficLights, simTime) {
    const colorHex = (c) => (c === 'green' ? '#22c55e' : c === 'yellow' ? '#facc15' : '#ef4444');
    const drawMiniArrow = (x, y, kind, hex) => {
      ctx.save();
      ctx.translate(x, y);
      if (kind === 'left') ctx.rotate(-Math.PI * 0.5);
      else if (kind === 'right') ctx.rotate(Math.PI * 0.5);
      ctx.strokeStyle = hex;
      ctx.fillStyle = hex;
      ctx.shadowColor = hex;
      ctx.shadowBlur = 5;
      ctx.lineWidth = 0.28;
      ctx.lineCap = 'round';
      ctx.lineJoin = 'round';
      // Shaft pointing toward -y (forward into junction)
      ctx.beginPath();
      ctx.moveTo(0, 0.42);
      ctx.lineTo(0, -0.18);
      ctx.stroke();
      ctx.beginPath();
      ctx.moveTo(0, -0.52);
      ctx.lineTo(-0.34, -0.05);
      ctx.lineTo(0.34, -0.05);
      ctx.closePath();
      ctx.fill();
      ctx.restore();
    };

    const lights = trafficLights.lights;
    for (let i = 0; i < lights.length; i++) {
      const light = lights[i];
      const state = trafficLights.getLightState(light, simTime);
      for (let j = 0; j < light.approaches.length; j++) {
        const app = light.approaches[j];
        const fallbackColor = app.axis === 'ew' ? state.ew : state.ns;
        const dir =
          (app.axis === 'ew' ? state.ewDir : state.nsDir) || {
            left: fallbackColor,
            straight: fallbackColor,
            right: fallbackColor,
          };
        const axisProtected = Boolean(app.axis === 'ew' ? state.ewProtected : state.nsProtected);
        const sigType =
          (app.axis === 'ew' ? state.ewType : state.nsType) ||
          (axisProtected ? 'triple' : 'single');
        const lpd = Math.max(
          1,
          app.axis === 'ew' ? (light.ewLanesPerDir || 1) : (light.nsLanesPerDir || 1)
        );
        const isDual = sigType === 'dual';
        const isTriple = sigType === 'triple';
        const isSegmented = isDual || isTriple;

        const rx = -app.ny;
        const ry = app.nx;
        const hw = app.halfWidth;

        // Tinted stop-line glow strip (single / dual [← ↑] / triple [← ↑ →])
        if (isSegmented) {
          let segs;
          if (isTriple) {
            if (lpd >= 4) {
              segs = [
                [0, 1 / lpd, dir.left],
                [1 / lpd, (lpd - 1) / lpd, dir.straight],
                [(lpd - 1) / lpd, 1, dir.right],
              ];
            } else if (lpd === 3) {
              segs = [
                [0, 1 / 3, dir.left],
                [1 / 3, 5 / 6, dir.straight],
                [5 / 6, 1, dir.right],
              ];
            } else {
              segs = [
                [0, 1 / 3, dir.left],
                [1 / 3, 2 / 3, dir.straight],
                [2 / 3, 1, dir.right],
              ];
            }
          } else {
            // Dual (left + straight arrows; right turn is uncontrolled so outer lane shares straight color)
            const split = lpd >= 2 ? 1 / lpd : 0.5;
            segs = [
              [0, split, dir.left],
              [split, 1, dir.straight],
            ];
          }
          const inset = 0.15;
          const span = Math.max(0.5, 2 * hw - inset * 2);
          const gap = segs.length > 1 ? 0.1 : 0;
          for (let k = 0; k < segs.length; k++) {
            const [t0, t1, segColor] = segs[k];
            const hex = colorHex(segColor);
            const off0 = -hw + inset + t0 * span + (k > 0 ? gap : 0);
            const off1 = -hw + inset + t1 * span - (k < segs.length - 1 ? gap : 0);
            if (off1 <= off0 + 0.05) continue;
            ctx.save();
            ctx.strokeStyle = hex;
            ctx.globalAlpha = segColor === 'green' ? 0.62 : 0.9;
            ctx.lineWidth = segColor === 'green' ? 0.34 : 0.54;
            ctx.shadowColor = hex;
            ctx.shadowBlur = segColor === 'green' ? 4 : 7;
            ctx.beginPath();
            ctx.moveTo(app.x + rx * off0, app.y + ry * off0);
            ctx.lineTo(app.x + rx * off1, app.y + ry * off1);
            ctx.stroke();
            ctx.restore();
          }
        } else {
          const colorName = dir.straight;
          const hex = colorHex(colorName);
          ctx.save();
          ctx.strokeStyle = hex;
          ctx.globalAlpha = colorName === 'green' ? 0.55 : 0.88;
          ctx.lineWidth = colorName === 'green' ? 0.3 : 0.52;
          ctx.shadowColor = hex;
          ctx.shadowBlur = colorName === 'green' ? 3 : 7;
          ctx.beginPath();
          ctx.moveTo(app.x - rx * (hw - 0.15), app.y - ry * (hw - 0.15));
          ctx.lineTo(app.x + rx * (hw - 0.15), app.y + ry * (hw - 0.15));
          ctx.stroke();
          ctx.restore();
        }

        // Lamp pole: single round lamp / dual (← ↑) box / triple (← ↑ →) box
        if (isTriple) {
          const lx = app.x + rx * (hw + 2.45);
          const ly = app.y + ry * (hw + 2.45);
          ctx.save();
          ctx.translate(lx, ly);
          ctx.rotate(Math.atan2(ry, rx));
          ctx.fillStyle = '#0f172a';
          ctx.strokeStyle = '#475569';
          ctx.lineWidth = 0.2;
          this.roundRect(ctx, -2.15, -0.92, 4.3, 1.84, 0.55);
          ctx.fill();
          ctx.stroke();

          drawMiniArrow(-1.3, 0, 'left', colorHex(dir.left));
          drawMiniArrow(0, 0, 'straight', colorHex(dir.straight));
          drawMiniArrow(1.3, 0, 'right', colorHex(dir.right));
          ctx.restore();
        } else if (isDual) {
          const lx = app.x + rx * (hw + 1.85);
          const ly = app.y + ry * (hw + 1.85);
          ctx.save();
          ctx.translate(lx, ly);
          ctx.rotate(Math.atan2(ry, rx));
          ctx.fillStyle = '#0f172a';
          ctx.strokeStyle = '#475569';
          ctx.lineWidth = 0.2;
          this.roundRect(ctx, -1.5, -0.92, 3.0, 1.84, 0.55);
          ctx.fill();
          ctx.stroke();

          drawMiniArrow(-0.68, 0, 'left', colorHex(dir.left));
          drawMiniArrow(0.68, 0, 'straight', colorHex(dir.straight));
          ctx.restore();
        } else {
          const colorName = dir.straight;
          const hex = colorHex(colorName);
          const lx = app.x + rx * (hw + 1.05);
          const ly = app.y + ry * (hw + 1.05);
          ctx.save();
          ctx.fillStyle = '#0f172a';
          ctx.strokeStyle = '#475569';
          ctx.lineWidth = 0.2;
          ctx.beginPath();
          ctx.arc(lx, ly, 1.05, 0, Math.PI * 2);
          ctx.fill();
          ctx.stroke();

          ctx.fillStyle = hex;
          ctx.shadowColor = hex;
          ctx.shadowBlur = 8;
          ctx.beginPath();
          ctx.arc(lx, ly, 0.62, 0, Math.PI * 2);
          ctx.fill();
          ctx.restore();
        }
      }
    }
  }

  drawGoal(ctx, ff, simTime, isEgo = true, badge = '') {
    const gx = ff.goalX;
    const gy = ff.goalY;
    const pulse = 1 + 0.14 * Math.sin(simTime * 4.5);
    const color = isEgo ? '16, 185, 129' : '250, 204, 21';
    const solid = isEgo ? '#34d399' : '#facc15';

    ctx.save();
    ctx.strokeStyle = `rgba(${color}, 0.45)`;
    ctx.fillStyle = `rgba(${color}, 0.12)`;
    ctx.lineWidth = 0.38;
    ctx.beginPath();
    ctx.arc(gx, gy, 4.4 * pulse, 0, Math.PI * 2);
    ctx.fill();
    ctx.stroke();

    ctx.strokeStyle = solid;
    ctx.lineWidth = 0.48;
    ctx.beginPath();
    ctx.arc(gx, gy, 2.0, 0, Math.PI * 2);
    ctx.stroke();

    ctx.fillStyle = solid;
    ctx.beginPath();
    ctx.arc(gx, gy, 0.78, 0, Math.PI * 2);
    ctx.fill();

    if (badge) {
      ctx.font = 'bold 2.8px sans-serif';
      ctx.textAlign = 'center';
      ctx.fillStyle = '#0f172a';
      ctx.fillText(badge, gx + 0.15, gy - 5.2 + 0.15);
      ctx.fillStyle = solid;
      ctx.fillText(badge, gx, gy - 5.2);
    }
    ctx.restore();
  }

  drawTrail(ctx, trail, baseColor = '#38bdf8') {
    if (!trail || trail.length < 2) return;
    ctx.save();
    ctx.lineCap = 'round';
    ctx.lineWidth = 0.52;
    for (let i = 1; i < trail.length; i++) {
      const a = trail[i - 1];
      const b = trail[i];
      const alpha = 0.14 + 0.65 * (i / trail.length);
      ctx.globalAlpha = alpha;
      ctx.strokeStyle = b.wrongWay ? '#fb923c' : baseColor;
      ctx.beginPath();
      ctx.moveTo(a.x, a.y);
      ctx.lineTo(b.x, b.y);
      ctx.stroke();
    }
    ctx.restore();
  }

  drawAllAgentPlans(ctx, allAgents, inspectedId, vb = null, levelFilter = null) {
    ctx.save();
    ctx.lineWidth = 0.28;
    ctx.lineCap = 'round';
    ctx.globalAlpha = 0.42;
    for (let i = 0; i < allAgents.length; i++) {
      const agent = allAgents[i];
      if (agent.vehicle.id === inspectedId) continue;
      if (levelFilter !== null) {
        const vz = agent.vehicle.z !== undefined ? agent.vehicle.z : (agent.vehicle.level || 0);
        if (levelFilter === 0 && vz >= 0.35) continue;
        if (levelFilter === 1 && vz < 0.35) continue;
      }
      const best = agent.mppi && agent.mppi.lastBestTraj;
      if (!best || best.length < 2) continue;
      if (vb) {
        const p0 = best[0];
        const p1 = best[best.length - 1];
        const out0 = p0[0] < vb.minX || p0[0] > vb.maxX || p0[1] < vb.minY || p0[1] > vb.maxY;
        const out1 = p1[0] < vb.minX || p1[0] > vb.maxX || p1[1] < vb.minY || p1[1] > vb.maxY;
        if (out0 && out1) continue;
      }
      ctx.strokeStyle = agent.vehicle.color;
      ctx.beginPath();
      ctx.moveTo(best[0][0], best[0][1]);
      for (let j = 1; j < best.length; j += 2) {
        ctx.lineTo(best[j][0], best[j][1]);
      }
      ctx.lineTo(best[best.length - 1][0], best[best.length - 1][1]);
      ctx.stroke();
    }
    ctx.restore();
  }

  drawMppiTrajectories(ctx, agent) {
    const samples = agent.mppi.lastSamples;
    if (samples && samples.length > 0) {
      ctx.save();
      ctx.lineWidth = 0.18;
      for (let i = 0; i < samples.length; i++) {
        const s = samples[i];
        const pts = s.pts;
        if (pts.length < 2) continue;
        const c = s.normCost;
        const r = Math.round(56 + c * 185);
        const g = Math.round(189 - c * 120);
        const b = Math.round(248 - c * 180);
        const alpha = 0.14 + (1 - c) * 0.28;
        ctx.strokeStyle = `rgba(${r}, ${g}, ${b}, ${alpha.toFixed(3)})`;
        ctx.beginPath();
        ctx.moveTo(pts[0][0], pts[0][1]);
        for (let j = 1; j < pts.length; j++) {
          ctx.lineTo(pts[j][0], pts[j][1]);
        }
        ctx.stroke();
      }
      ctx.restore();
    }

    if (agent.hybridPath && agent.hybridPath.length > 1) {
      ctx.save();
      ctx.strokeStyle = '#c084fc';
      ctx.lineWidth = 0.56;
      ctx.setLineDash([1.1, 0.7]);
      ctx.beginPath();
      ctx.moveTo(agent.hybridPath[0].x, agent.hybridPath[0].y);
      for (let i = 1; i < agent.hybridPath.length; i++) {
        ctx.lineTo(agent.hybridPath[i].x, agent.hybridPath[i].y);
      }
      ctx.stroke();
      ctx.setLineDash([]);
      ctx.restore();
    }

    const best = agent.mppi.lastBestTraj;
    if (best && best.length > 1) {
      ctx.save();
      ctx.strokeStyle = agent.isEgo ? '#22d3ee' : '#fde047';
      ctx.lineWidth = 0.56;
      ctx.lineCap = 'round';
      ctx.shadowColor = agent.isEgo ? 'rgba(34, 211, 238, 0.65)' : 'rgba(253, 224, 71, 0.55)';
      ctx.shadowBlur = 6;
      ctx.beginPath();
      ctx.moveTo(best[0][0], best[0][1]);
      for (let i = 1; i < best.length; i++) {
        ctx.lineTo(best[i][0], best[i][1]);
      }
      ctx.stroke();
      ctx.restore();
    }
  }

  drawNegotiationTargets(ctx, world, inspected, level) {
    if (!inspected || !inspected.lastInteractions || inspected.lastInteractions.length === 0) return;
    const interactions = inspected.lastInteractions;
    const agents = world.getAllAgents ? world.getAllAgents() : [];
    const peds = world.pedestrians || [];
    const multiLevel = (world.scenario?.numLevels || 1) > 1;
    const simTime = world.simTime || 0;
    const severityColors = {
      yield: '#fb7185',
      social: '#38bdf8',
      standoff: '#fbbf24',
      priority: '#34d399',
    };
    const sx = inspected.vehicle.x;
    const sy = inspected.vehicle.y;
    const fontPx = Math.max(1.6, Math.min(3.2, 11 / Math.max(this.scale, 1)));
    const pulse = 0.22 * Math.sin(simTime * 7);

    ctx.save();
    for (let i = 0; i < interactions.length; i++) {
      const item = interactions[i];
      if (!item) continue;
      let tx = item.x;
      let ty = item.y;
      let tLv = item.level || 0;
      if (item.kind === 'pedestrian') {
        for (let j = 0; j < peds.length; j++) {
          const p = peds[j];
          if (p.id === item.id) {
            tx = p.x;
            ty = p.y;
            tLv = p.z !== undefined ? p.z : (p.level || 0);
            break;
          }
        }
      } else {
        for (let j = 0; j < agents.length; j++) {
          const v = agents[j].vehicle;
          if (v && v.id === item.id) {
            tx = v.x;
            ty = v.y;
            tLv = v.z !== undefined ? v.z : (v.level || 0);
            break;
          }
        }
      }
      if (!Number.isFinite(tx) || !Number.isFinite(ty)) continue;
      if (multiLevel && Math.abs(tLv - level) >= 0.5) continue;

      const color = severityColors[item.severity] || '#38bdf8';

      // Animated dashed connector line from inspected vehicle to target
      ctx.save();
      ctx.strokeStyle = color;
      ctx.lineWidth = 0.28;
      ctx.globalAlpha = 0.85;
      ctx.setLineDash([1.1, 0.85]);
      ctx.lineDashOffset = -simTime * 8;
      ctx.beginPath();
      ctx.moveTo(sx, sy);
      ctx.lineTo(tx, ty);
      ctx.stroke();
      ctx.restore();

      // Pulsing solid highlight ring around target
      const r = (item.kind === 'pedestrian' ? 1.35 : 2.95) + pulse;
      ctx.save();
      ctx.strokeStyle = color;
      ctx.lineWidth = 0.34;
      ctx.setLineDash([]);
      ctx.globalAlpha = 0.95;
      ctx.beginPath();
      ctx.arc(tx, ty, r, 0, Math.PI * 2);
      ctx.stroke();
      ctx.restore();

      // Crisp pill label above target
      const idTag = item.id === 'ego' ? '主车' : item.id;
      const text = `${item.label} · ${idTag}`;
      const ly = ty - (item.kind === 'pedestrian' ? 2.4 : 4.2);
      ctx.save();
      ctx.font = `600 ${fontPx.toFixed(2)}px system-ui, sans-serif`;
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      const tw = ctx.measureText(text).width;
      const padX = fontPx * 0.55;
      const padY = fontPx * 0.35;
      const pw = tw + padX * 2;
      const ph = fontPx + padY * 2;
      const px = tx - pw * 0.5;
      const py = ly - ph * 0.5;
      const rad = Math.min(ph * 0.5, fontPx * 0.45);

      ctx.beginPath();
      ctx.moveTo(px + rad, py);
      ctx.lineTo(px + pw - rad, py);
      ctx.quadraticCurveTo(px + pw, py, px + pw, py + rad);
      ctx.lineTo(px + pw, py + ph - rad);
      ctx.quadraticCurveTo(px + pw, py + ph, px + pw - rad, py + ph);
      ctx.lineTo(px + rad, py + ph);
      ctx.quadraticCurveTo(px, py + ph, px, py + ph - rad);
      ctx.lineTo(px, py + rad);
      ctx.quadraticCurveTo(px, py, px + rad, py);
      ctx.closePath();

      ctx.fillStyle = 'rgba(15, 23, 42, 0.88)';
      ctx.fill();
      ctx.strokeStyle = color;
      ctx.lineWidth = 0.18;
      ctx.stroke();

      ctx.fillStyle = '#f8fafc';
      ctx.fillText(text, tx, ly);
      ctx.restore();
    }
    ctx.restore();
  }

  drawPedSignals(ctx, crosswalks, trafficLights, simTime, vb) {
    const blinkOn = Math.floor(simTime * 3.5) % 2 === 0;
    for (let i = 0; i < crosswalks.length; i++) {
      const cw = crosswalks[i];
      if (cw.cx < vb.minX - 16 || cw.cx > vb.maxX + 16 || cw.cy < vb.minY - 16 || cw.cy > vb.maxY + 16) continue;
      const sig = trafficLights.getCrosswalkPedSignal(cw, simTime);
      if (sig === 'unsignalized') continue;
      const hex = sig === 'walk' ? '#22c55e' : sig === 'clear' ? (blinkOn ? '#f97316' : '#7c2d12') : '#ef4444';
      ctx.fillStyle = hex;
      for (const end of [cw.waitA, cw.waitB]) {
        const px = end.x + cw.nx * (cw.width * 0.5 + 0.55);
        const py = end.y + cw.ny * (cw.width * 0.5 + 0.55);
        ctx.beginPath();
        ctx.arc(px, py, 0.46, 0, Math.PI * 2);
        ctx.fill();
      }
    }
  }

  drawPedestrians(ctx, pedestrians, visiblePedIds, vb) {
    const showVis = this.layers.perception && visiblePedIds;
    for (let i = 0; i < pedestrians.length; i++) {
      const p = pedestrians[i];
      if (p.x < vb.minX || p.x > vb.maxX || p.y < vb.minY || p.y > vb.maxY) continue;
      const seen = !showVis || visiblePedIds.has(p.id);
      const r = 0.48;
      ctx.save();
      ctx.globalAlpha = seen ? 1.0 : 0.4;
      ctx.translate(p.x, p.y);

      if (p.state === 2 && seen) {
        ctx.strokeStyle = 'rgba(56, 189, 248, 0.65)';
        ctx.lineWidth = 0.16;
        ctx.beginPath();
        ctx.arc(0, 0, r + 0.36, 0, Math.PI * 2);
        ctx.stroke();
      }

      ctx.fillStyle = 'rgba(2, 6, 23, 0.45)';
      ctx.beginPath();
      ctx.arc(0.12, 0.14, r, 0, Math.PI * 2);
      ctx.fill();

      ctx.fillStyle = p.color || '#f472b6';
      ctx.strokeStyle = '#0f172a';
      ctx.lineWidth = 0.14;
      ctx.beginPath();
      ctx.arc(0, 0, r, 0, Math.PI * 2);
      ctx.fill();
      ctx.stroke();

      const th = p.theta !== undefined ? p.theta : Math.atan2(p.vy || 0, p.vx || 0);
      ctx.fillStyle = '#f8fafc';
      ctx.beginPath();
      ctx.arc(Math.cos(th) * r * 0.42, Math.sin(th) * r * 0.42, 0.16, 0, Math.PI * 2);
      ctx.fill();
      ctx.restore();
    }
  }

  resolveVehicleType(v) {
    let key = v ? (v.vehicleType ?? (v.vehicleParams && v.vehicleParams.key)) : null;
    if (key === undefined || key === null) {
      key = v && v.vehicleTypeId !== undefined && v.vehicleTypeId !== null ? v.vehicleTypeId : 'car';
    }
    let spec = null;
    try {
      spec = getVehicleType(key);
    } catch {
      spec = null;
    }
    if (!spec) {
      try {
        spec = getVehicleType('car');
      } catch {
        spec = null;
      }
    }
    return spec || {
      key: 'car',
      label: '小轿车',
      typeId: 0,
      length: v ? v.length : 4.4,
      width: v ? v.width : 1.9,
      wheelbase: 2.7,
      trailer: null,
    };
  }

  getTrailerRenderPose(v, spec) {
    if (!spec || !spec.trailer) return null;
    if (v.hasTrailer === false) return null;
    const tSpec = spec.trailer;
    const tLen = tSpec.length || 5.0;
    const tWidth = tSpec.width || 2.3;
    let pose = null;
    if (typeof v.getTrailerPose === 'function') {
      try {
        pose = v.getTrailerPose();
      } catch {
        pose = null;
      }
    }
    if ((!pose || pose.x === undefined || pose.y === undefined) && typeof mathGeo.getTrailerPose === 'function') {
      try {
        pose = mathGeo.getTrailerPose(v);
      } catch {
        pose = null;
      }
    }
    let tx;
    let ty;
    let tTheta;
    let hitch = null;
    const vTheta = v.theta || 0;
    if (typeof v.getHitchPoint === 'function') {
      try {
        hitch = v.getHitchPoint();
      } catch {
        hitch = null;
      }
    }
    if (pose && pose.x !== undefined && pose.y !== undefined) {
      tx = pose.x;
      ty = pose.y;
      tTheta = pose.theta !== undefined ? pose.theta : (v.trailerTheta !== undefined ? v.trailerTheta : vTheta);
    } else {
      const hitchOffset =
        spec.hitchOffset !== undefined
          ? spec.hitchOffset
          : tSpec.hitchOffset !== undefined
            ? tSpec.hitchOffset
            : spec.key === 'semi_truck'
              ? -(v.length * 0.5 - 0.95)
              : -(v.length * 0.5 - 0.35);
      const hx = hitch ? hitch.x : v.x + hitchOffset * Math.cos(vTheta);
      const hy = hitch ? hitch.y : v.y + hitchOffset * Math.sin(vTheta);
      if (!hitch) hitch = { x: hx, y: hy };
      tTheta = v.trailerTheta !== undefined ? v.trailerTheta : vTheta;
      const centerOff =
        spec.trailerCenterOffset !== undefined
          ? spec.trailerCenterOffset
          : tSpec.trailerCenterOffset !== undefined
            ? tSpec.trailerCenterOffset
            : Math.max(0.6, tLen * 0.5 - (spec.key === 'semi_truck' ? 0.9 : 0.1));
      tx = hx - centerOff * Math.cos(tTheta);
      ty = hy - centerOff * Math.sin(tTheta);
    }
    return {
      x: tx,
      y: ty,
      theta: tTheta,
      length: (pose && pose.length) || tLen,
      width: (pose && pose.width) || tWidth,
      hitch,
    };
  }

  drawVehicleWheels(ctx, v, layout = {}) {
    const hw = v.width * 0.5;
    const wheelLen = layout.wheelLen || 0.78;
    const wheelW = layout.wheelW || 0.28;
    const wheelY = hw + 0.04;
    const rearXs = layout.rearXs || [layout.rearX !== undefined ? layout.rearX : -v.length * 0.5 + 0.85];
    const frontXs = layout.frontXs || [layout.frontX !== undefined ? layout.frontX : v.length * 0.5 - 0.85];
    ctx.fillStyle = '#0f172a';
    for (const rx of rearXs) {
      ctx.fillRect(rx - wheelLen * 0.5, -wheelY - wheelW * 0.5, wheelLen, wheelW);
      ctx.fillRect(rx - wheelLen * 0.5, wheelY - wheelW * 0.5, wheelLen, wheelW);
    }
    for (const fx of frontXs) {
      for (const side of [-1, 1]) {
        ctx.save();
        ctx.translate(fx, side * wheelY);
        ctx.rotate(v.delta || 0);
        ctx.fillRect(-wheelLen * 0.5, -wheelW * 0.5, wheelLen, wheelW);
        ctx.restore();
      }
    }
  }

  drawVehicleShadow(ctx, v, vz) {
    ctx.fillStyle = vz > 0.25 ? 'rgba(2, 6, 23, 0.58)' : 'rgba(2, 6, 23, 0.5)';
    this.roundRect(ctx, -v.length * 0.5 + 0.25 + vz * 0.35, -v.width * 0.5 + 0.3 + vz * 0.45, v.length, v.width, 0.55);
    ctx.fill();
  }

  drawEgoHeadlightBeam(ctx, hl, hw) {
    const grad = ctx.createLinearGradient(hl, 0, hl + 9.0, 0);
    grad.addColorStop(0, 'rgba(224, 242, 254, 0.32)');
    grad.addColorStop(1, 'rgba(224, 242, 254, 0)');
    ctx.fillStyle = grad;
    ctx.beginPath();
    ctx.moveTo(hl, -hw + 0.2);
    ctx.lineTo(hl + 9.0, -hw - 2.3);
    ctx.lineTo(hl + 9.0, hw + 2.3);
    ctx.lineTo(hl, hw - 0.2);
    ctx.closePath();
    ctx.fill();
  }

  drawVehicleLights(ctx, v, simTime, isStalled, fastMode, hl, hw) {
    ctx.fillStyle = '#fef9c3';
    ctx.fillRect(hl - 0.16, -hw + 0.25, 0.18, 0.36);
    ctx.fillRect(hl - 0.16, hw - 0.61, 0.18, 0.36);

    const braking = !isStalled && v.a < -0.55;
    ctx.fillStyle = braking ? '#ff2d55' : 'rgba(185, 28, 28, 0.55)';
    if (braking && !fastMode) {
      ctx.shadowColor = '#ff2d55';
      ctx.shadowBlur = 5;
    }
    ctx.fillRect(-hl - 0.04, -hw + 0.26, 0.2, 0.38);
    ctx.fillRect(-hl - 0.04, hw - 0.64, 0.2, 0.38);
    if (braking && !fastMode) ctx.shadowBlur = 0;

    if (isStalled && Math.floor(simTime * 2.8) % 2 === 0) {
      ctx.fillStyle = '#fde047';
      if (!fastMode) {
        ctx.shadowColor = '#f59e0b';
        ctx.shadowBlur = 7;
      }
      for (const sx of [-hl + 0.12, hl - 0.12]) {
        for (const sy of [-hw + 0.15, hw - 0.15]) {
          ctx.beginPath();
          ctx.arc(sx, sy, 0.22, 0, Math.PI * 2);
          ctx.fill();
        }
      }
      if (!fastMode) ctx.shadowBlur = 0;
    }

    if (!isStalled && v.turnSignal !== 0 && Math.floor(simTime * 3.5) % 2 === 0) {
      const sy = v.turnSignal < 0 ? -hw + 0.12 : hw - 0.12;
      ctx.fillStyle = '#fbbf24';
      ctx.beginPath();
      ctx.arc(hl - 0.1, sy, 0.2, 0, Math.PI * 2);
      ctx.fill();
      ctx.beginPath();
      ctx.arc(-hl + 0.1, sy, 0.2, 0, Math.PI * 2);
      ctx.fill();
    }
  }

  drawCarBody(ctx, v, simTime, isStalled, fastMode, fill, stroke) {
    const hl = v.length * 0.5;
    const hw = v.width * 0.5;
    this.drawVehicleWheels(ctx, v, { rearX: -hl + 0.85, frontX: hl - 0.85, wheelLen: 0.78, wheelW: 0.28 });

    ctx.fillStyle = fill;
    ctx.strokeStyle = stroke;
    ctx.lineWidth = v.isEgo ? 0.24 : 0.16;
    this.roundRect(ctx, -hl, -hw, v.length, v.width, 0.52);
    ctx.fill();
    ctx.stroke();

    // Cabin / windshield
    ctx.fillStyle = v.isEgo ? '#0c4a6e' : 'rgba(15, 23, 42, 0.74)';
    this.roundRect(ctx, -hl + 0.85, -hw + 0.28, v.length - 1.85, v.width - 0.56, 0.34);
    ctx.fill();
    ctx.fillStyle = v.isEgo ? '#38bdf8' : isStalled ? '#f59e0b' : 'rgba(226, 232, 240, 0.32)';
    this.roundRect(ctx, -hl + 1.45, -hw + 0.42, v.length - 3.1, v.width - 0.84, 0.2);
    ctx.fill();

    if (v.isEgo) this.drawEgoHeadlightBeam(ctx, hl, hw);
  }

  drawVanBody(ctx, v, simTime, isStalled, fastMode, fill, stroke) {
    const hl = v.length * 0.5;
    const hw = v.width * 0.5;
    this.drawVehicleWheels(ctx, v, {
      rearXs: [-hl + 1.05],
      frontXs: [hl - 1.05],
      wheelLen: 0.8,
      wheelW: 0.3,
    });

    ctx.fillStyle = fill;
    ctx.strokeStyle = stroke;
    ctx.lineWidth = v.isEgo ? 0.24 : 0.16;
    this.roundRect(ctx, -hl, -hw, v.length, v.width, 0.4);
    ctx.fill();
    ctx.stroke();

    // Box cargo roof panel with ribs
    const cargoX0 = -hl + 0.3;
    const cargoX1 = hl - 1.3;
    ctx.fillStyle = v.isEgo ? '#075985' : 'rgba(15, 23, 42, 0.22)';
    this.roundRect(ctx, cargoX0, -hw + 0.24, cargoX1 - cargoX0, v.width - 0.48, 0.22);
    ctx.fill();
    if (!fastMode) {
      ctx.strokeStyle = v.isEgo ? 'rgba(186, 230, 253, 0.32)' : 'rgba(226, 232, 240, 0.22)';
      ctx.lineWidth = 0.11;
      for (let x = cargoX0 + 0.62; x < cargoX1 - 0.2; x += 0.58) {
        ctx.beginPath();
        ctx.moveTo(x, -hw + 0.34);
        ctx.lineTo(x, hw - 0.34);
        ctx.stroke();
      }
    }

    // Short hood windshield + side cab windows
    ctx.fillStyle = v.isEgo ? '#38bdf8' : isStalled ? '#f59e0b' : 'rgba(226, 232, 240, 0.34)';
    this.roundRect(ctx, hl - 1.12, -hw + 0.36, 0.62, v.width - 0.72, 0.18);
    ctx.fill();
    ctx.fillStyle = v.isEgo ? '#0c4a6e' : 'rgba(15, 23, 42, 0.62)';
    this.roundRect(ctx, hl - 0.46, -hw + 0.16, 0.58, 0.34, 0.1);
    ctx.fill();
    this.roundRect(ctx, hl - 0.46, hw - 0.5, 0.58, 0.34, 0.1);
    ctx.fill();

    if (!fastMode) {
      // Rear roll-up door seam
      ctx.strokeStyle = 'rgba(15, 23, 42, 0.45)';
      ctx.lineWidth = 0.09;
      ctx.beginPath();
      ctx.moveTo(-hl + 0.52, -hw + 0.18);
      ctx.lineTo(-hl + 0.52, hw - 0.18);
      ctx.stroke();
    }
    if (v.isEgo) this.drawEgoHeadlightBeam(ctx, hl, hw);
  }

  drawBusBody(ctx, v, simTime, isStalled, fastMode, fill, stroke) {
    const hl = v.length * 0.5;
    const hw = v.width * 0.5;
    this.drawVehicleWheels(ctx, v, {
      rearXs: [hl - v.wheelbase - 0.85],
      frontXs: [hl - 0.95],
      wheelLen: 0.9,
      wheelW: 0.32,
    });

    ctx.fillStyle = fill;
    ctx.strokeStyle = stroke;
    ctx.lineWidth = v.isEgo ? 0.24 : 0.16;
    this.roundRect(ctx, -hl, -hw, v.length, v.width, 0.72);
    ctx.fill();
    ctx.stroke();

    // Panoramic windshield
    ctx.fillStyle = v.isEgo ? '#38bdf8' : isStalled ? '#f59e0b' : 'rgba(226, 232, 240, 0.38)';
    this.roundRect(ctx, hl - 0.6, -hw + 0.24, 0.42, v.width - 0.48, 0.16);
    ctx.fill();

    // Continuous side window bands
    const bandX = -hl + 0.85;
    const bandW = v.length - 1.85;
    ctx.fillStyle = v.isEgo ? '#0c4a6e' : 'rgba(15, 23, 42, 0.72)';
    this.roundRect(ctx, bandX, -hw + 0.15, bandW, 0.34, 0.14);
    ctx.fill();
    this.roundRect(ctx, bandX, hw - 0.49, bandW, 0.34, 0.14);
    ctx.fill();
    if (!fastMode) {
      ctx.strokeStyle = 'rgba(226, 232, 240, 0.28)';
      ctx.lineWidth = 0.09;
      for (let x = bandX + 1.05; x < bandX + bandW - 0.3; x += 1.05) {
        ctx.beginPath();
        ctx.moveTo(x, -hw + 0.2);
        ctx.lineTo(x, -hw + 0.44);
        ctx.moveTo(x, hw - 0.44);
        ctx.lineTo(x, hw - 0.2);
        ctx.stroke();
      }
    }

    // Destination board + roof twin AC units
    ctx.fillStyle = '#fbbf24';
    ctx.fillRect(hl - 0.28, -hw + 0.58, 0.14, v.width - 1.16);
    if (!fastMode) {
      ctx.fillStyle = v.isEgo ? '#e0f2fe' : 'rgba(226, 232, 240, 0.55)';
      this.roundRect(ctx, -hl + 1.4, -0.5, 1.9, 1.0, 0.24);
      ctx.fill();
      this.roundRect(ctx, -hl + 3.7, -0.5, 1.9, 1.0, 0.24);
      ctx.fill();
    }
    if (v.isEgo) this.drawEgoHeadlightBeam(ctx, hl, hw);
  }

  drawTrailerTailLights(ctx, v, simTime, isStalled, fastMode, hl, hw, { linkedSignal = false } = {}) {
    const braking = !isStalled && v.a < -0.55;
    ctx.fillStyle = braking ? '#ff2d55' : 'rgba(185, 28, 28, 0.6)';
    if (braking && !fastMode) {
      ctx.shadowColor = '#ff2d55';
      ctx.shadowBlur = 5;
    }
    ctx.fillRect(-hl - 0.04, -hw + 0.2, 0.2, 0.42);
    ctx.fillRect(-hl - 0.04, hw - 0.62, 0.2, 0.42);
    if (braking && !fastMode) ctx.shadowBlur = 0;
    if (linkedSignal && !isStalled && v.turnSignal !== 0 && Math.floor(simTime * 3.5) % 2 === 0) {
      const sy = v.turnSignal < 0 ? -hw + 0.12 : hw - 0.12;
      ctx.fillStyle = '#fbbf24';
      ctx.beginPath();
      ctx.arc(-hl + 0.12, sy, 0.2, 0, Math.PI * 2);
      ctx.fill();
    }
  }

  drawArticulatedRearBody(ctx, v, tp, simTime, isStalled, fastMode, fill, stroke) {
    const hl = tp.length * 0.5;
    const hw = tp.width * 0.5;
    this.drawVehicleWheels(ctx, { width: tp.width, length: tp.length, delta: 0, isEgo: v.isEgo }, {
      rearXs: [-hl + 1.0],
      frontXs: [],
      wheelLen: 0.86,
      wheelW: 0.3,
    });

    ctx.fillStyle = fill;
    ctx.strokeStyle = stroke;
    ctx.lineWidth = v.isEgo ? 0.24 : 0.16;
    this.roundRect(ctx, -hl, -hw, tp.length, tp.width, 0.5);
    ctx.fill();
    ctx.stroke();

    // Side window bands
    ctx.fillStyle = v.isEgo ? '#0c4a6e' : 'rgba(15, 23, 42, 0.72)';
    this.roundRect(ctx, -hl + 0.55, -hw + 0.15, tp.length - 1.0, 0.32, 0.13);
    ctx.fill();
    this.roundRect(ctx, -hl + 0.55, hw - 0.47, tp.length - 1.0, 0.32, 0.13);
    ctx.fill();
    if (!fastMode) {
      ctx.strokeStyle = 'rgba(226, 232, 240, 0.28)';
      ctx.lineWidth = 0.09;
      for (let x = -hl + 1.45; x < hl - 0.5; x += 1.0) {
        ctx.beginPath();
        ctx.moveTo(x, -hw + 0.2);
        ctx.lineTo(x, -hw + 0.42);
        ctx.moveTo(x, hw - 0.42);
        ctx.lineTo(x, hw - 0.2);
        ctx.stroke();
      }
      ctx.fillStyle = v.isEgo ? '#e0f2fe' : 'rgba(226, 232, 240, 0.55)';
      this.roundRect(ctx, -1.2, -0.45, 1.8, 0.9, 0.22);
      ctx.fill();
    }
    this.drawTrailerTailLights(ctx, v, simTime, isStalled, fastMode, hl, hw, { linkedSignal: false });
  }

  drawSemiTrailerBody(ctx, v, tp, simTime, isStalled, fastMode, fill, stroke) {
    const hl = tp.length * 0.5;
    const hw = tp.width * 0.5;
    this.drawVehicleWheels(ctx, { width: tp.width, length: tp.length, delta: 0, isEgo: v.isEgo }, {
      rearXs: [-hl + 1.15, -hl + 2.35],
      frontXs: [],
      wheelLen: 0.86,
      wheelW: 0.3,
    });

    // Container body
    ctx.fillStyle = fill;
    ctx.strokeStyle = stroke;
    ctx.lineWidth = v.isEgo ? 0.24 : 0.16;
    this.roundRect(ctx, -hl, -hw, tp.length, tp.width, 0.22);
    ctx.fill();
    ctx.stroke();

    // Roof corrugation ribs
    if (!fastMode) {
      ctx.strokeStyle = v.isEgo ? 'rgba(224, 242, 254, 0.3)' : 'rgba(15, 23, 42, 0.32)';
      ctx.lineWidth = 0.1;
      for (let x = -hl + 0.55; x < hl - 0.45; x += 0.58) {
        ctx.beginPath();
        ctx.moveTo(x, -hw + 0.28);
        ctx.lineTo(x, hw - 0.28);
        ctx.stroke();
      }
      ctx.strokeStyle = 'rgba(226, 232, 240, 0.2)';
      this.roundRect(ctx, -hl + 0.35, -hw + 0.24, tp.length - 0.7, tp.width - 0.48, 0.12);
      ctx.stroke();
    } else {
      ctx.fillStyle = v.isEgo ? 'rgba(7, 89, 133, 0.6)' : 'rgba(15, 23, 42, 0.22)';
      this.roundRect(ctx, -hl + 0.5, -hw + 0.3, tp.length - 1.0, tp.width - 0.6, 0.1);
      ctx.fill();
    }

    // Rear red/white reflective strip + bumper
    if (!fastMode) {
      const stripX = -hl + 0.08;
      const y0 = -hw + 0.24;
      const span = tp.width - 0.48;
      const seg = span / 8;
      for (let i = 0; i < 8; i++) {
        ctx.fillStyle = i % 2 === 0 ? '#f8fafc' : '#ef4444';
        ctx.fillRect(stripX, y0 + i * seg + 0.03, 0.15, seg - 0.06);
      }
    } else {
      ctx.fillStyle = '#ef4444';
      ctx.fillRect(-hl + 0.06, -hw + 0.3, 0.15, tp.width * 0.5 - 0.3);
      ctx.fillStyle = '#f8fafc';
      ctx.fillRect(-hl + 0.06, 0.02, 0.15, tp.width * 0.5 - 0.32);
    }
    ctx.fillStyle = '#1e293b';
    ctx.fillRect(-hl + 0.02, -hw + 0.16, 0.16, tp.width - 0.32);

    this.drawTrailerTailLights(ctx, v, simTime, isStalled, fastMode, hl, hw, { linkedSignal: true });
  }

  drawArticulatedFrontBody(ctx, v, simTime, isStalled, fastMode, fill, stroke) {
    const hl = v.length * 0.5;
    const hw = v.width * 0.5;
    this.drawVehicleWheels(ctx, v, {
      rearXs: [-hl + 1.15],
      frontXs: [hl - 1.3],
      wheelLen: 0.88,
      wheelW: 0.32,
    });

    ctx.fillStyle = fill;
    ctx.strokeStyle = stroke;
    ctx.lineWidth = v.isEgo ? 0.24 : 0.16;
    this.roundRect(ctx, -hl, -hw, v.length, v.width, 0.62);
    ctx.fill();
    ctx.stroke();

    // Panoramic windshield
    ctx.fillStyle = v.isEgo ? '#38bdf8' : isStalled ? '#f59e0b' : 'rgba(226, 232, 240, 0.38)';
    this.roundRect(ctx, hl - 0.58, -hw + 0.24, 0.42, v.width - 0.48, 0.16);
    ctx.fill();
    // Side windows
    ctx.fillStyle = v.isEgo ? '#0c4a6e' : 'rgba(15, 23, 42, 0.72)';
    this.roundRect(ctx, -hl + 0.7, -hw + 0.15, v.length - 1.55, 0.32, 0.13);
    ctx.fill();
    this.roundRect(ctx, -hl + 0.7, hw - 0.47, v.length - 1.55, 0.32, 0.13);
    ctx.fill();
    if (!fastMode) {
      ctx.strokeStyle = 'rgba(226, 232, 240, 0.28)';
      ctx.lineWidth = 0.09;
      for (let x = -hl + 1.6; x < hl - 0.95; x += 1.0) {
        ctx.beginPath();
        ctx.moveTo(x, -hw + 0.2);
        ctx.lineTo(x, -hw + 0.42);
        ctx.moveTo(x, hw - 0.42);
        ctx.lineTo(x, hw - 0.2);
        ctx.stroke();
      }
      ctx.fillStyle = v.isEgo ? '#e0f2fe' : 'rgba(226, 232, 240, 0.55)';
      this.roundRect(ctx, -1.1, -0.45, 1.8, 0.9, 0.22);
      ctx.fill();
    }
    ctx.fillStyle = '#fbbf24';
    ctx.fillRect(hl - 0.26, -hw + 0.58, 0.14, v.width - 1.16);
    if (v.isEgo) this.drawEgoHeadlightBeam(ctx, hl, hw);
  }

  drawSemiTractorBody(ctx, v, simTime, isStalled, fastMode, fill, stroke) {
    const hl = v.length * 0.5;
    const hw = v.width * 0.5;
    this.drawVehicleWheels(ctx, v, {
      rearXs: [-hl + 1.15, -hl + 2.05],
      frontXs: [hl - 1.0],
      wheelLen: 0.82,
      wheelW: 0.3,
    });

    // Chassis rear deck
    ctx.fillStyle = '#1e293b';
    ctx.strokeStyle = '#0f172a';
    ctx.lineWidth = 0.12;
    this.roundRect(ctx, -hl + 0.1, -hw + 0.42, 2.35, v.width - 0.84, 0.18);
    ctx.fill();
    ctx.stroke();

    // High-roof cab
    ctx.fillStyle = fill;
    ctx.strokeStyle = stroke;
    ctx.lineWidth = v.isEgo ? 0.24 : 0.16;
    const cabX0 = -0.35;
    this.roundRect(ctx, cabX0, -hw, hl - cabX0, v.width, 0.42);
    ctx.fill();
    ctx.stroke();

    // Windshield + side cab windows
    ctx.fillStyle = v.isEgo ? '#38bdf8' : isStalled ? '#f59e0b' : 'rgba(226, 232, 240, 0.38)';
    this.roundRect(ctx, hl - 0.72, -hw + 0.28, 0.44, v.width - 0.56, 0.14);
    ctx.fill();
    ctx.fillStyle = v.isEgo ? '#0c4a6e' : 'rgba(15, 23, 42, 0.72)';
    this.roundRect(ctx, cabX0 + 0.45, -hw + 0.2, 0.95, 0.34, 0.1);
    ctx.fill();
    this.roundRect(ctx, cabX0 + 0.45, hw - 0.54, 0.95, 0.34, 0.1);
    ctx.fill();

    // Roof deflector + marker lights
    if (!fastMode) {
      ctx.fillStyle = v.isEgo ? '#075985' : 'rgba(15, 23, 42, 0.24)';
      this.roundRect(ctx, cabX0 + 0.3, -hw + 0.36, hl - cabX0 - 1.15, v.width - 0.72, 0.2);
      ctx.fill();
      ctx.fillStyle = '#fbbf24';
      for (const my of [-0.7, 0, 0.7]) {
        ctx.beginPath();
        ctx.arc(hl - 0.78, my, 0.11, 0, Math.PI * 2);
        ctx.fill();
      }
    }

    // Fifth-wheel saddle near rear axle
    const hitchX = -(v.length * 0.5 - 0.95);
    ctx.fillStyle = '#020617';
    ctx.strokeStyle = '#64748b';
    ctx.lineWidth = 0.14;
    ctx.beginPath();
    ctx.ellipse(hitchX, 0, 0.62, 0.46, 0, 0, Math.PI * 2);
    ctx.fill();
    ctx.stroke();
    if (v.isEgo) this.drawEgoHeadlightBeam(ctx, hl, hw);
  }

  drawArticulationJoint(ctx, v, tp, simTime, spec, fastMode, vz) {
    const typeKey = spec.key;
    const vTheta = v.theta || 0;
    const hitch =
      (tp && tp.hitch) ||
      (typeof v.getHitchPoint === 'function'
        ? (() => {
            try {
              return v.getHitchPoint();
            } catch {
              return null;
            }
          })()
        : null) ||
      (() => {
        const off =
          spec.hitchOffset !== undefined
            ? spec.hitchOffset
            : typeKey === 'semi_truck'
              ? -(v.length * 0.5 - 0.95)
              : -(v.length * 0.5 - 0.35);
        return { x: v.x + off * Math.cos(vTheta), y: v.y + off * Math.sin(vTheta) };
      })();

    if (typeKey === 'semi_truck') {
      const tTheta = tp ? tp.theta : vTheta;
      const frontX = tp ? tp.x + tp.length * 0.5 * Math.cos(tTheta) : hitch.x;
      const frontY = tp ? tp.y + tp.length * 0.5 * Math.sin(tTheta) : hitch.y;
      ctx.save();
      ctx.lineCap = 'round';
      ctx.strokeStyle = '#0f172a';
      ctx.lineWidth = 0.58;
      ctx.beginPath();
      ctx.moveTo(hitch.x, hitch.y);
      ctx.lineTo(frontX, frontY);
      ctx.stroke();
      ctx.strokeStyle = '#64748b';
      ctx.lineWidth = 0.2;
      ctx.beginPath();
      ctx.moveTo(hitch.x, hitch.y);
      ctx.lineTo(frontX, frontY);
      ctx.stroke();
      // Kingpin cap
      ctx.fillStyle = '#020617';
      ctx.strokeStyle = '#94a3b8';
      ctx.lineWidth = 0.14;
      ctx.beginPath();
      ctx.arc(hitch.x, hitch.y, 0.46, 0, Math.PI * 2);
      ctx.fill();
      ctx.stroke();
      ctx.fillStyle = '#cbd5e1';
      ctx.beginPath();
      ctx.arc(hitch.x, hitch.y, 0.16, 0, Math.PI * 2);
      ctx.fill();
      ctx.restore();
      return;
    }

    // Articulated bus accordion bellows between front section tail and rear section front
    if (!tp) return;
    const tTheta = tp.theta;
    const backX = v.x - (v.length * 0.5 - 0.16) * Math.cos(vTheta);
    const backY = v.y - (v.length * 0.5 - 0.16) * Math.sin(vTheta);
    const frontX = tp.x + (tp.length * 0.5 - 0.12) * Math.cos(tTheta);
    const frontY = tp.y + (tp.length * 0.5 - 0.12) * Math.sin(tTheta);
    const halfW = Math.max(0.6, Math.min(v.width, tp.width) * 0.5 - 0.2);
    const vnX = -Math.sin(vTheta);
    const vnY = Math.cos(vTheta);
    const tnX = -Math.sin(tTheta);
    const tnY = Math.cos(tTheta);

    ctx.save();
    ctx.fillStyle = '#1e293b';
    ctx.strokeStyle = '#0f172a';
    ctx.lineWidth = 0.16;
    ctx.beginPath();
    ctx.moveTo(backX + vnX * halfW, backY + vnY * halfW);
    ctx.lineTo(backX - vnX * halfW, backY - vnY * halfW);
    ctx.lineTo(frontX - tnX * halfW, frontY - tnY * halfW);
    ctx.lineTo(frontX + tnX * halfW, frontY + tnY * halfW);
    ctx.closePath();
    ctx.fill();
    ctx.stroke();

    if (!fastMode) {
      const pleats = 5;
      for (let i = 1; i < pleats; i++) {
        const t = i / pleats;
        const ax = backX + (frontX - backX) * t;
        const ay = backY + (frontY - backY) * t;
        const nx = vnX + (tnX - vnX) * t;
        const ny = vnY + (tnY - vnY) * t;
        const nLen = Math.hypot(nx, ny) || 1;
        const ux = (nx / nLen) * halfW * 0.94;
        const uy = (ny / nLen) * halfW * 0.94;
        ctx.strokeStyle = i % 2 === 0 ? '#475569' : '#334155';
        ctx.lineWidth = 0.17;
        ctx.beginPath();
        ctx.moveTo(ax + ux, ay + uy);
        ctx.lineTo(ax - ux, ay - uy);
        ctx.stroke();
      }
    }
    ctx.restore();
  }

  drawArticulatedVehicle(ctx, v, simTime, isStalled, alpha, fastMode, spec) {
    const tp = this.getTrailerRenderPose(v, spec);
    const vz = v.z !== undefined ? v.z : (v.level || 0);
    const elevScale = vz > 0.05 ? 1 + 0.055 * vz : 1.0;
    const bodyFill = v.isEgo ? '#0ea5e9' : isStalled ? '#d97706' : v.color;
    const bodyStroke = v.isEgo ? '#e0f2fe' : isStalled ? '#fef3c7' : '#0f172a';
    const typeKey = spec.key;

    ctx.save();
    ctx.globalAlpha = alpha;

    // Trailer first (underneath junction/tractor)
    if (tp) {
      ctx.save();
      ctx.translate(tp.x, tp.y);
      ctx.rotate(tp.theta);
      if (elevScale > 1.001) ctx.scale(elevScale, elevScale);
      ctx.fillStyle = vz > 0.25 ? 'rgba(2, 6, 23, 0.58)' : 'rgba(2, 6, 23, 0.5)';
      this.roundRect(ctx, -tp.length * 0.5 + 0.25 + vz * 0.35, -tp.width * 0.5 + 0.3 + vz * 0.45, tp.length, tp.width, 0.55);
      ctx.fill();
      if (typeKey === 'semi_truck') {
        this.drawSemiTrailerBody(ctx, v, tp, simTime, isStalled, fastMode, bodyFill, bodyStroke);
      } else {
        this.drawArticulatedRearBody(ctx, v, tp, simTime, isStalled, fastMode, bodyFill, bodyStroke);
      }
      ctx.restore();
    }

    this.drawArticulationJoint(ctx, v, tp, simTime, spec, fastMode, vz);

    // Tractor
    ctx.save();
    ctx.translate(v.x, v.y);
    ctx.rotate(v.theta);
    if (elevScale > 1.001) ctx.scale(elevScale, elevScale);
    ctx.fillStyle = vz > 0.25 ? 'rgba(2, 6, 23, 0.58)' : 'rgba(2, 6, 23, 0.5)';
    this.roundRect(ctx, -v.length * 0.5 + 0.25 + vz * 0.35, -v.width * 0.5 + 0.3 + vz * 0.45, v.length, v.width, 0.55);
    ctx.fill();
    if (typeKey === 'semi_truck') {
      this.drawSemiTractorBody(ctx, v, simTime, isStalled, fastMode, bodyFill, bodyStroke);
    } else {
      this.drawArticulatedFrontBody(ctx, v, simTime, isStalled, fastMode, bodyFill, bodyStroke);
    }
    this.drawVehicleLights(ctx, v, simTime, isStalled, fastMode, v.length * 0.5, v.width * 0.5);
    ctx.restore();

    ctx.restore();
  }

  drawVehicle(ctx, v, simTime, isStalled = false, alpha = 1.0, fastMode = false) {
    const spec = this.resolveVehicleType(v);
    if (spec && spec.trailer && v.hasTrailer !== false) {
      this.drawArticulatedVehicle(ctx, v, simTime, isStalled, alpha, fastMode, spec);
      return;
    }
    const typeKey = spec ? spec.key : 'car';
    const hl = v.length * 0.5;
    const hw = v.width * 0.5;
    const vz = v.z !== undefined ? v.z : (v.level || 0);
    const elevScale = vz > 0.05 ? 1 + 0.055 * vz : 1.0;
    const bodyFill = v.isEgo ? '#0ea5e9' : isStalled ? '#d97706' : v.color;
    const bodyStroke = v.isEgo ? '#e0f2fe' : isStalled ? '#fef3c7' : '#0f172a';

    ctx.save();
    ctx.globalAlpha = alpha;
    ctx.translate(v.x, v.y);
    ctx.rotate(v.theta);
    if (elevScale > 1.001) ctx.scale(elevScale, elevScale);

    this.drawVehicleShadow(ctx, v, vz);
    if (typeKey === 'van') {
      this.drawVanBody(ctx, v, simTime, isStalled, fastMode, bodyFill, bodyStroke);
    } else if (typeKey === 'bus') {
      this.drawBusBody(ctx, v, simTime, isStalled, fastMode, bodyFill, bodyStroke);
    } else {
      this.drawCarBody(ctx, v, simTime, isStalled, fastMode, bodyFill, bodyStroke);
    }
    this.drawVehicleLights(ctx, v, simTime, isStalled, fastMode, hl, hw);

    ctx.restore();
  }

  roundRect(ctx, x, y, w, h, r) {
    const rr = Math.min(r, w * 0.5, h * 0.5);
    ctx.beginPath();
    ctx.moveTo(x + rr, y);
    ctx.arcTo(x + w, y, x + w, y + h, rr);
    ctx.arcTo(x + w, y + h, x, y + h, rr);
    ctx.arcTo(x, y + h, x, y, rr);
    ctx.arcTo(x, y, x + w, y, rr);
    ctx.closePath();
  }
}
