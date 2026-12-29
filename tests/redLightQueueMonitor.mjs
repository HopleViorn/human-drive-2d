import { vehicleStopLineBuffer } from '../src/core/presets.js';
import { getLegLaneTurns } from '../src/map/junctionGuides.js';

/**
 * Monitors signalized approaches during red phases for prolonged empty gaps
 * between the stop line and the first waiting non-merging car.
 */
export class RedLightQueueMonitor {
  constructor(scenario, trafficLights, costmap) {
    this.scenario = scenario;
    this.trafficLights = trafficLights;
    this.costmap = costmap;
    this.laneGapTimers = new Map();
    this.prolongedGaps = [];
    this.wrongTurnEntries = 0;
    this.seenInside = new Set();
  }

  sample(agents, dtSample, simTime) {
    if (!this.trafficLights || !this.trafficLights.enabled) return;
    const lanes = this.costmap;
    const tmpLane = {};
    const junctionMap = new Map();
    for (const j of this.scenario.junctions || []) {
      junctionMap.set(`${j.x.toFixed(1)},${j.y.toFixed(1)},${j.level || 0}`, j);
    }

    for (let li = 0; li < this.trafficLights.lights.length; li++) {
      const light = this.trafficLights.lights[li];
      const st = this.trafficLights.getLightState(light, simTime);
      const j = junctionMap.get(`${light.x.toFixed(1)},${light.y.toFixed(1)},${light.level || 0}`);
      if (!j || !j.legs) continue;
      for (let ai = 0; ai < light.approaches.length; ai++) {
        const app = light.approaches[ai];
        const dirColors = app.axis === 'ew' ? st.ewDir : st.nsDir;
        if (!dirColors || dirColors.straight !== 'red') {
          for (const k of this.laneGapTimers.keys()) {
            if (k.startsWith(`${li}:${ai}:`)) this.laneGapTimers.delete(k);
          }
          continue;
        }
        const legIdx = j.legs.findIndex(
          (leg) => Math.abs(-leg.dirX - app.nx) < 0.25 && Math.abs(-leg.dirY - app.ny) < 0.25
        );
        if (legIdx < 0) continue;
        const leg = j.legs[legIdx];
        const lpd = Math.max(1, leg.lanesPerDir || 1);
        const turns = getLegLaneTurns(j, legIdx);
        const rx = -app.ny;
        const ry = app.nx;
        const hw = app.halfWidth;
        const laneW = (hw * 2) / lpd;

        for (let laneIdx = 0; laneIdx < lpd; laneIdx++) {
          const tStr = turns[laneIdx] || 'S';
          const isRedLane =
            (tStr.includes('L') && dirColors.left === 'red') ||
            (tStr.includes('S') && dirColors.straight === 'red');
          const key = `${li}:${ai}:${laneIdx}`;
          if (!isRedLane) {
            this.laneGapTimers.delete(key);
            continue;
          }
          const laneCenterLat = -hw + laneW * (laneIdx + 0.5);
          let nearestDist = Infinity;
          let nearestAgent = null;
          for (let i = 0; i < agents.length; i++) {
            const a = agents[i];
            const v = a.vehicle || a;
            if (!v || v.isStalled || (v.level || 0) !== (light.level || 0)) continue;
            const dx = v.x - app.x;
            const dy = v.y - app.y;
            const s0 = dx * app.nx + dy * app.ny;
            if (s0 > 0.5 || s0 < -32.0) continue;
            const lat = -dx * app.ny + dy * app.nx;
            if (Math.abs(lat - laneCenterLat) > laneW * 0.52) continue;
            const hDot = Math.cos(v.theta) * app.nx + Math.sin(v.theta) * app.ny;
            if (hDot < 0.5) continue;
            const dFromLine = -s0;
            if (dFromLine < nearestDist) {
              nearestDist = dFromLine;
              nearestAgent = a;
            }
          }
          if (!nearestAgent) {
            this.laneGapTimers.delete(key);
            continue;
          }
          const v = nearestAgent.vehicle || nearestAgent;
          const stopBuf = vehicleStopLineBuffer(v);
          const gapBeforeStop = nearestDist - stopBuf;
          const isStopped = Math.abs(v.v) < 0.35;
          const isMergingOut =
            (v.turnSignal && v.turnSignal !== 0 && nearestAgent.lastLaneDirective?.reason === 'junction_cut_in') ||
            nearestAgent.mode === '变道加塞' ||
            (nearestAgent.lastLaneDirective && nearestAgent.lastLaneDirective.state === 'COMMITTED');
          if (isStopped && !isMergingOut && gapBeforeStop > 5.0 && gapBeforeStop < 22.0) {
            const prev = this.laneGapTimers.get(key) || 0;
            const next = prev + dtSample;
            this.laneGapTimers.set(key, next);
            if (next >= 4.5 && prev < 4.5) {
              this.prolongedGaps.push({
                t: Number(simTime.toFixed(1)),
                lightIdx: li,
                approachIdx: ai,
                laneIdx,
                agentId: v.id,
                vehicleType: v.vehicleType,
                mode: nearestAgent.mode,
                gapM: Number(gapBeforeStop.toFixed(1)),
              });
            }
          } else {
            this.laneGapTimers.delete(key);
          }
        }
      }
    }

    for (let i = 0; i < agents.length; i++) {
      const a = agents[i];
      const v = a.vehicle || a;
      if (!v || a.activeJunctionState?.guide?.allowedLaneIndices == null) continue;
      lanes.sampleLaneInfo(v.x, v.y, v.theta, tmpLane, undefined, undefined, v.level || 0);
      void rx;
      void ry;
    }
  }
}
