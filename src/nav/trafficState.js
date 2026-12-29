/**
 * Signal-aware, noise-resistant dynamic per-edge traffic state estimator for TBT routing.
 * - Filters normal single-cycle red-light stops near stop lines.
 * - Downweights cars accelerating out of upstream junctions/entries.
 * - Uses lane-scaled Bayesian free-flow prior shrinkage + longer EMA window so a single
 *   slow or turning vehicle never turns an uncongested road yellow/red.
 *
 * Zero external dependencies outside trafficLights helper; deterministic input-order
 * aggregation; optional SharedArrayBuffer backing for Worker <-> Main zero-copy sharing.
 */

import { getSignalColorForTurn } from '../sim/trafficLights.js';

function clamp(v, lo, hi) {
  return v < lo ? lo : v > hi ? hi : v;
}

function allocFloat32(len, useSharedBuffer) {
  if (useSharedBuffer && typeof SharedArrayBuffer !== 'undefined') {
    return new Float32Array(new SharedArrayBuffer(len * 4));
  }
  return new Float32Array(len);
}

const RED_QUEUE_DIST_M = 22.0;
const FREE_CRUISE_FACTOR = 0.86;
const ENTRY_ACCEL_DIST_M = 10.0;
const ENTRY_ACCEL_WEIGHT = 0.25;

export class TrafficStateEstimator {
  /**
   * @param {object} roadGraph
   * @param {object} [options]
   * @param {boolean} [options.useSharedBuffer=false]
   * @param {Float32Array|null} [options.edgeTravelTime=null]
   * @param {Float32Array|null} [options.edgeSpeedRatio=null]
   */
  constructor(roadGraph, options = {}) {
    this.roadGraph = roadGraph || null;
    const edges = (roadGraph && roadGraph.edges) ? roadGraph.edges : [];
    const edgeCount = (roadGraph && roadGraph.edgeCount != null) ? roadGraph.edgeCount : edges.length;
    this.edgeCount = edgeCount;

    const useSharedBuffer = Boolean(options.useSharedBuffer);

    if (options.edgeTravelTime && options.edgeTravelTime.length === edgeCount) {
      this.edgeTravelTime = options.edgeTravelTime;
    } else {
      this.edgeTravelTime = allocFloat32(edgeCount, useSharedBuffer);
    }

    if (options.edgeSpeedRatio && options.edgeSpeedRatio.length === edgeCount) {
      this.edgeSpeedRatio = options.edgeSpeedRatio;
    } else {
      this.edgeSpeedRatio = allocFloat32(edgeCount, useSharedBuffer);
    }

    this.congestionAware = true;
    this.trafficLightsEnabled = true;
    this.version = 1;

    // Pre-allocated zero-GC per-edge scratch buffers
    this._emaSpeed = new Float32Array(edgeCount);
    this._sumSpeed = new Float32Array(edgeCount);
    this._sumWeight = new Float32Array(edgeCount);
    this._vehCount = new Int32Array(edgeCount);
    this._slowCount = new Int32Array(edgeCount);
    this._redWaitCount = new Int32Array(edgeCount);
    this._overflowCount = new Int32Array(edgeCount);
    this._stallCount = new Int32Array(edgeCount);

    this._initFreeFlow();
  }

  _getRefSpeed(edge) {
    const vFree = (edge && edge.speedLimit) ? edge.speedLimit : 8.2;
    return Math.min(vFree, Math.max(3.5, vFree * FREE_CRUISE_FACTOR));
  }

  _initFreeFlow() {
    const edges = (this.roadGraph && this.roadGraph.edges) ? this.roadGraph.edges : [];
    const n = this.edgeCount;
    for (let e = 0; e < n; e++) {
      const edge = edges[e];
      const vRef = this._getRefSpeed(edge);
      const effSig = (this.trafficLightsEnabled && edge && edge.signalDelaySec > 0)
        ? Math.min(edge.signalDelaySec, 2.2)
        : 0;
      const freeBase = (edge ? (edge.freeTime || 0) : 0) + effSig;
      this._emaSpeed[e] = vRef;
      this._sumSpeed[e] = 0;
      this._sumWeight[e] = 0;
      this._vehCount[e] = 0;
      this._slowCount[e] = 0;
      this._redWaitCount[e] = 0;
      this._overflowCount[e] = 0;
      this._stallCount[e] = 0;
      this.edgeTravelTime[e] = freeBase;
      this.edgeSpeedRatio[e] = 1.0;
    }
  }

  _recomputeEdgeMetrics() {
    const edges = (this.roadGraph && this.roadGraph.edges) ? this.roadGraph.edges : [];
    const n = this.edgeCount;
    const emaSpeed = this._emaSpeed;
    const vehCount = this._vehCount;
    const slowCount = this._slowCount;
    const overflowCount = this._overflowCount;
    const stallCount = this._stallCount;
    const edgeTravelTime = this.edgeTravelTime;
    const edgeSpeedRatio = this.edgeSpeedRatio;
    const congestionAware = this.congestionAware;
    const lightsOn = this.trafficLightsEnabled;

    for (let e = 0; e < n; e++) {
      const edge = edges[e];
      const vFree = (edge && edge.speedLimit) ? edge.speedLimit : 8.2;
      const vRef = this._getRefSpeed(edge);
      const freeTime = edge ? (edge.freeTime || 0) : 0;
      const effSignalDelay = (lightsOn && edge && edge.signalDelaySec > 0)
        ? Math.min(edge.signalDelaySec, 2.2)
        : 0;
      const lanes = (edge && edge.lanesPerDir != null) ? edge.lanesPerDir : 1;
      const normalRedCap = Math.max(2, Math.round(lanes * 2.8));

      const vc = vehCount[e];
      const slowC = slowCount[e];
      const sc = stallCount[e];
      const ov = overflowCount[e];

      const queueActive = vc >= Math.max(2, lanes) && slowC >= 2;
      const queueFactor = queueActive ? 1.0 - 0.30 * (slowC / vc) : 1.0;

      const overflowRatio = ov > 0 ? ov / normalRedCap : 0;
      const overflowSpeedMul = overflowRatio > 0
        ? clamp(1.0 / (1.0 + 0.75 * overflowRatio), 0.25, 1.0)
        : 1.0;
      const overflowDelaySec = overflowRatio * 4.5;

      let vEff = clamp(emaSpeed[e] * queueFactor * overflowSpeedMul, 0.8, vRef);

      let stallPenaltySec = 0;
      if (sc > 0) {
        stallPenaltySec = lanes <= 1 ? 18.0 * sc : (6.0 / lanes) * sc;
        if (lanes <= 1) {
          vEff = Math.min(vEff, Math.max(0.5, vFree * 0.22));
        }
      }

      edgeSpeedRatio[e] = clamp(vEff / Math.max(1.0, vRef), 0.08, 1.0);

      if (congestionAware) {
        const baseDriveTime = vEff >= vRef * 0.96
          ? freeTime
          : freeTime * (vRef / vEff);
        const dynTime = baseDriveTime + effSignalDelay + overflowDelaySec + stallPenaltySec;
        edgeTravelTime[e] = Math.min(dynTime, freeTime * 8.0 + 45.0);
      } else {
        edgeTravelTime[e] = freeTime + effSignalDelay;
      }
    }
  }

  /**
   * Toggle congestion-aware travel time computation.
   * When disabled, edgeTravelTime resets to free-flow + signal delay while
   * edgeSpeedRatio continues reflecting observed congestion for heatmap display.
   * @param {boolean} enabled
   */
  setCongestionAware(enabled) {
    this.congestionAware = Boolean(enabled);
    if (this.edgeCount > 0 && this.roadGraph && this.roadGraph.enabled !== false) {
      this._recomputeEdgeMetrics();
    }
    this.version++;
  }

  /**
   * Sync traffic-light enabled state so disabling signals immediately clears
   * static signal delay penalties from routing weights.
   * @param {boolean} enabled
   */
  setTrafficLightsEnabled(enabled) {
    const next = Boolean(enabled);
    if (this.trafficLightsEnabled === next) return;
    this.trafficLightsEnabled = next;
    if (this.edgeCount > 0 && this.roadGraph && this.roadGraph.enabled !== false) {
      this._recomputeEdgeMetrics();
    }
    this.version++;
  }

  _isEdgeApproachRed(edge, vehicle, trafficLights, simTime) {
    if (!trafficLights || !trafficLights.enabled || !edge) return false;
    const jIdx = edge.junctionToIdx;
    const rg = this.roadGraph;
    if (jIdx == null || jIdx < 0 || !rg || !rg.junctions || jIdx >= rg.junctions.length) {
      return false;
    }
    const j = rg.junctions[jIdx];
    const sig = trafficLights.getLightAtJunction(j.x, j.y, simTime, j.level || 0);
    if (!sig || !sig.state) return false;
    const pts = edge.points;
    const endPt = (pts && pts.length > 0) ? pts[pts.length - 1] : null;
    const dx = endPt ? endPt.dx : Math.cos(vehicle.theta || 0);
    const dy = endPt ? endPt.dy : Math.sin(vehicle.theta || 0);
    const axis = Math.abs(dx) >= Math.abs(dy) ? 'ew' : 'ns';
    const turnType = vehicle.turnSignal === -1 ? 'left' : vehicle.turnSignal === 1 ? 'right' : 'straight';
    return getSignalColorForTurn(sig.state, axis, turnType) !== 'green';
  }

  /**
   * Aggregate vehicle speeds and stalled-car incidents deterministically.
   * @param {Array<object>} vehicles
   * @param {Array<object>} stalledCars
   * @param {number} [dtSec=0.5]
   * @param {number} [simTime=0]
   * @param {object} [opts]
   * @param {object|null} [opts.trafficLights=null]
   * @param {Array<object>|null} [opts.agents=null]
   */
  update(vehicles, stalledCars, dtSec = 0.5, simTime = 0, opts = {}) {
    void dtSec;
    const rg = this.roadGraph;
    if (!rg || rg.enabled === false || this.edgeCount === 0) return;

    const trafficLights = opts && opts.trafficLights ? opts.trafficLights : null;
    const agents = opts && opts.agents ? opts.agents : null;
    if (trafficLights) {
      this.trafficLightsEnabled = Boolean(trafficLights.enabled);
    }

    const edges = rg.edges;
    const n = this.edgeCount;
    const sumSpeed = this._sumSpeed;
    const sumWeight = this._sumWeight;
    const vehCount = this._vehCount;
    const slowCount = this._slowCount;
    const redWaitCount = this._redWaitCount;
    const overflowCount = this._overflowCount;
    const stallCount = this._stallCount;
    const emaSpeed = this._emaSpeed;
    const lightsOn = this.trafficLightsEnabled;

    sumSpeed.fill(0);
    sumWeight.fill(0);
    vehCount.fill(0);
    slowCount.fill(0);
    redWaitCount.fill(0);
    overflowCount.fill(0);
    stallCount.fill(0);

    // 1. Vehicles — strictly in input array order
    if (vehicles && vehicles.length > 0) {
      for (let i = 0; i < vehicles.length; i++) {
        const v = vehicles[i];
        if (!v) continue;
        const match = rg.matchPose(v.x, v.y, v.theta, v.level || 0);
        if (!match) continue;
        const e = match.edgeId;
        if (e < 0 || e >= n) continue;

        const edge = edges[e];
        const spd = Math.max(0, v.v || 0);
        const edgeLen = edge.length || 0;
        const distToEnd = Math.max(0, edgeLen - match.s);
        const isSignalized = lightsOn && (edge.signalDelaySec || 0) > 0;

        if (isSignalized && spd < 2.2 && distToEnd <= RED_QUEUE_DIST_M) {
          const agentWaitingRed = Boolean(
            agents && agents[i] && (agents[i].waitingAtRedLight === true || agents[i].queuedBehindRedLight === true)
          );
          if (agentWaitingRed || this._isEdgeApproachRed(edge, v, trafficLights, simTime)) {
            redWaitCount[e]++;
            continue;
          }
        }

        // Downweight vehicles still accelerating out of upstream junctions/entries
        const isEntryAccel = edgeLen > 26.0 && match.s < ENTRY_ACCEL_DIST_M && ((v.a || 0) > 0.35 || spd > 2.2);
        const w = isEntryAccel ? ENTRY_ACCEL_WEIGHT : 1.0;

        sumSpeed[e] += spd * w;
        sumWeight[e] += w;
        vehCount[e]++;

        if (!isEntryAccel) {
          const vFree = edge.speedLimit || 8.2;
          if (spd < Math.max(1.5, vFree * 0.30)) {
            slowCount[e]++;
          }
        }
      }
    }

    // 2. Stalled cars — strictly in input array order
    if (stalledCars && stalledCars.length > 0) {
      for (let i = 0; i < stalledCars.length; i++) {
        const sc = stalledCars[i];
        if (!sc) continue;
        const cands = rg.findCandidateEdgesForPoint(sc.x, sc.y, sc.level || 0, 14);
        if (!cands || cands.length === 0) continue;

        for (let j = 0; j < cands.length; j++) {
          const cand = cands[j];
          const e = cand.edgeId;
          if (e < 0 || e >= n) continue;
          const edge = edges[e];
          const hw = edge.halfWidth != null
            ? edge.halfWidth
            : (edge.width != null ? edge.width * 0.5 : 3.5);
          if (cand.dist > hw + 1.5) continue;

          if (edge.isOneWay) {
            stallCount[e]++;
          } else {
            const proj = rg.projectPointOnEdge(e, sc.x, sc.y);
            if (!proj) continue;
            // Right-hand normal (-dy, dx) in y-down screen/world coordinates
            const lat = (sc.x - proj.projX) * (-proj.dy) + (sc.y - proj.projY) * proj.dx;
            const lanes = edge.lanesPerDir != null ? edge.lanesPerDir : 1;
            if (lat >= -0.6 || (lanes === 1 && lat >= -1.4)) {
              stallCount[e]++;
            }
          }
        }
      }
    }

    // 3. Bayesian free-flow prior shrinkage + slow rolling EMA + oversaturated queue overflow
    for (let e = 0; e < n; e++) {
      const edge = edges[e];
      const vRef = this._getRefSpeed(edge);
      const lanes = (edge && edge.lanesPerDir != null) ? edge.lanesPerDir : 1;
      const normalRedCap = Math.max(2, Math.round(lanes * 2.8));
      const priorW = Math.max(1.6, lanes * 1.4);

      if (redWaitCount[e] > normalRedCap) {
        overflowCount[e] = redWaitCount[e] - normalRedCap;
      }

      if (sumWeight[e] > 0) {
        const shrunkSampleV = (sumSpeed[e] + priorW * vRef) / (sumWeight[e] + priorW);
        const severe = stallCount[e] > 0 || slowCount[e] >= Math.max(2, lanes * 2);
        const alpha = severe ? 0.14 : 0.08;
        emaSpeed[e] = emaSpeed[e] * (1.0 - alpha) + shrunkSampleV * alpha;
      } else if (overflowCount[e] === 0 && stallCount[e] === 0) {
        emaSpeed[e] = emaSpeed[e] + (vRef - emaSpeed[e]) * 0.08;
      } else if (overflowCount[e] > 0) {
        const overflowRatio = overflowCount[e] / normalRedCap;
        const targetV = Math.max(1.2, vRef / (1.0 + 0.9 * overflowRatio));
        emaSpeed[e] = emaSpeed[e] * 0.88 + targetV * 0.12;
      }
    }

    // 4. Queue factor, overflow penalty, stall penalty, speed ratio, travel time
    this._recomputeEdgeMetrics();
    this.version++;
  }

  /**
   * @returns {{ edgeTravelTime: Float32Array, edgeSpeedRatio: Float32Array }}
   */
  getSharedBuffers() {
    return {
      edgeTravelTime: this.edgeTravelTime,
      edgeSpeedRatio: this.edgeSpeedRatio,
    };
  }

  /**
   * Reset EMA speeds and published travel-time buffers back to free flow.
   */
  reset() {
    this._initFreeFlow();
    this.version++;
  }
}
