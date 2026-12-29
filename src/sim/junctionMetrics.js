import { isPointInJunctionBox } from '../map/junctionGuides.js';

export class JunctionFlowMonitor {
  constructor(scenario, opts = {}) {
    this.lightsEnabled = opts.lightsEnabled !== false;
    const lights = (scenario && scenario.trafficLights) || [];
    const rawZones =
      opts.customZones && opts.customZones.length > 0
        ? opts.customZones
        : (scenario && scenario.junctions) || [];

    this.entries = rawZones.map((j, idx) => {
      let matchedLight = null;
      for (let i = 0; i < lights.length; i++) {
        if (Math.hypot(j.x - lights[i].x, j.y - lights[i].y) <= 3.0) {
          matchedLight = lights[i];
          break;
        }
      }
      const baseHasLight = Boolean(matchedLight);
      const legCount = j.legs ? j.legs.length : 4;
      return {
        idx,
        x: j.x,
        y: j.y,
        level: j.level || 0,
        boxRadius: j.boxRadius || j.radius || 10.0,
        legs: j.legs || null,
        legCount,
        isFiveWay: legCount > 4,
        light: matchedLight,
        baseHasLight,
        hasLight: this.lightsEnabled && baseHasLight,
        maxInBox: 0,
        maxStoppedInBox: 0,
        currentJamStreakSec: 0,
        maxJamStreakSec: 0,
        totalJamSec: 0,
        maxSingleCarDwellSec: 0,
        maxSingleCarStopSec: 0,
        throughput: 0,
        prevInside: new Set(),
        carDwell: new Map(),
        carStopDwell: new Map(),
        greenApproachSamples: 0,
        greenStoppedSamples: 0,
        maxSingleGreenFrontStallSec: 0,
        maxCumulativeGreenFrontStallSec: 0,
        queuedGreenPhases: 0,
        stalledGreenPhases: 0,
        greenAxisThroughput: 0,
        prevGreenAxis: '',
        currentGreenElapsedSec: 0,
        curPhaseHadQueue: false,
        curPhaseEnteredIds: new Set(),
        singleGreenFrontStall: new Map(),
        cumGreenFrontStall: new Map(),
      };
    });
  }

  sample(agents, dtSample = 0.25, lightsEnabled = null, simTime = null, trafficLights = null) {
    if (lightsEnabled !== null) {
      this.lightsEnabled = Boolean(lightsEnabled);
    }
    for (let j = 0; j < this.entries.length; j++) {
      const entry = this.entries[j];
      if (lightsEnabled !== null) {
        entry.hasLight = this.lightsEnabled && entry.baseHasLight;
      }

      const nowInside = new Set();
      const newlyEnteredIds = [];
      let stoppedInBox = 0;
      for (let i = 0; i < agents.length; i++) {
        const v = agents[i].vehicle || agents[i];
        if ((v.level || 0) !== (entry.level || 0)) continue;
        const inside = entry.legs
          ? isPointInJunctionBox(entry, v.x, v.y, -0.35)
          : Math.hypot(v.x - entry.x, v.y - entry.y) <= entry.boxRadius;
        if (!inside) continue;

        nowInside.add(v.id);
        if (!entry.prevInside.has(v.id)) {
          newlyEnteredIds.push(v.id);
        }
        const speed = Math.abs(v.v);
        const waitingRed = Boolean(agents[i].waitingAtRedLight || agents[i].queuedBehindRedLight);
        if (speed < 0.8 && !waitingRed) {
          stoppedInBox++;
          const stopDwell = (entry.carStopDwell.get(v.id) || 0) + dtSample;
          entry.carStopDwell.set(v.id, stopDwell);
          if (stopDwell > entry.maxSingleCarStopSec) {
            entry.maxSingleCarStopSec = stopDwell;
          }
        } else if (speed >= 1.0 || waitingRed) {
          entry.carStopDwell.delete(v.id);
        }
        const dwell = (entry.carDwell.get(v.id) || 0) + dtSample;
        entry.carDwell.set(v.id, dwell);
        if (dwell > entry.maxSingleCarDwellSec) {
          entry.maxSingleCarDwellSec = dwell;
        }
      }

      for (const id of entry.prevInside) {
        if (!nowInside.has(id)) {
          entry.throughput++;
          entry.carDwell.delete(id);
          entry.carStopDwell.delete(id);
        }
      }
      entry.prevInside = nowInside;

      if (nowInside.size > entry.maxInBox) entry.maxInBox = nowInside.size;
      if (stoppedInBox > entry.maxStoppedInBox) entry.maxStoppedInBox = stoppedInBox;

      if (stoppedInBox >= 2) {
        entry.totalJamSec += dtSample;
        entry.currentJamStreakSec += dtSample;
        if (entry.currentJamStreakSec > entry.maxJamStreakSec) {
          entry.maxJamStreakSec = entry.currentJamStreakSec;
        }
      } else {
        entry.currentJamStreakSec = 0;
      }

      if (this.lightsEnabled && simTime !== null && trafficLights) {
        if (!entry.light && trafficLights.lights) {
          for (let i = 0; i < trafficLights.lights.length; i++) {
            const candidate = trafficLights.lights[i];
            if (Math.hypot(entry.x - candidate.x, entry.y - candidate.y) <= 3.0) {
              entry.light = candidate;
              entry.baseHasLight = true;
              entry.hasLight = true;
              break;
            }
          }
        }

        if (entry.light) {
          const state = trafficLights.getLightState(entry.light, simTime);
          const greenAxis = state.ew === 'green' ? 'ew' : state.ns === 'green' ? 'ns' : '';

          if (greenAxis !== entry.prevGreenAxis) {
            if (entry.prevGreenAxis !== '' && entry.currentGreenElapsedSec >= 2.0) {
              if (entry.curPhaseHadQueue) {
                entry.queuedGreenPhases++;
                entry.greenAxisThroughput += entry.curPhaseEnteredIds.size;
                if (entry.curPhaseEnteredIds.size === 0) {
                  entry.stalledGreenPhases++;
                }
              }
            }
            entry.prevGreenAxis = greenAxis;
            entry.currentGreenElapsedSec = 0;
            entry.curPhaseHadQueue = false;
            entry.curPhaseEnteredIds.clear();
            entry.singleGreenFrontStall.clear();
          }

          const apps = entry.light.approaches || [];
          const stillAtAnyFront = new Set();
          for (let i = 0; i < agents.length; i++) {
            const v = agents[i].vehicle || agents[i];
            const fx = Math.cos(v.theta);
            const fy = Math.sin(v.theta);
            for (let ai = 0; ai < apps.length; ai++) {
              const app = apps[ai];
              const headingDot = fx * app.nx + fy * app.ny;
              if (headingDot < 0.55) continue;
              const dx = v.x - app.x;
              const dy = v.y - app.y;
              const s0 = dx * app.nx + dy * app.ny;
              const lat = Math.abs(-dx * app.ny + dy * app.nx);
              if (s0 > -6.5 && s0 < 0.8 && lat <= app.halfWidth + 1.5) {
                stillAtAnyFront.add(v.id);
                break;
              }
            }
          }

          if (greenAxis !== '') {
            entry.currentGreenElapsedSec += dtSample;
            for (let i = 0; i < newlyEnteredIds.length; i++) {
              entry.curPhaseEnteredIds.add(newlyEnteredIds[i]);
            }

            for (let i = 0; i < agents.length; i++) {
              if (agents[i].waitingAtRedLight === true || agents[i].queuedBehindRedLight === true) continue;
              const v = agents[i].vehicle || agents[i];
              const speed = Math.abs(v.v);
              const fx = Math.cos(v.theta);
              const fy = Math.sin(v.theta);
              for (let ai = 0; ai < apps.length; ai++) {
                const app = apps[ai];
                if (app.axis !== greenAxis) continue;
                const headingDot = fx * app.nx + fy * app.ny;
                if (headingDot < 0.6) continue;
                const dx = v.x - app.x;
                const dy = v.y - app.y;
                const s0 = dx * app.nx + dy * app.ny;
                const lat = Math.abs(-dx * app.ny + dy * app.nx);
                if (s0 > -14.0 && s0 < 0.5 && lat <= app.halfWidth + 1.0) {
                  if (speed < 2.5) entry.curPhaseHadQueue = true;
                  if (entry.currentGreenElapsedSec >= 0.75) {
                    entry.greenApproachSamples++;
                    if (speed < 0.8) entry.greenStoppedSamples++;
                  }
                  if (s0 > -5.5 && s0 < 0.5) {
                    if (entry.currentGreenElapsedSec >= 0.75 && speed < 0.6) {
                      const sStall = (entry.singleGreenFrontStall.get(v.id) || 0) + dtSample;
                      entry.singleGreenFrontStall.set(v.id, sStall);
                      if (sStall > entry.maxSingleGreenFrontStallSec) {
                        entry.maxSingleGreenFrontStallSec = sStall;
                      }
                      const cStall = (entry.cumGreenFrontStall.get(v.id) || 0) + dtSample;
                      entry.cumGreenFrontStall.set(v.id, cStall);
                      if (cStall > entry.maxCumulativeGreenFrontStallSec) {
                        entry.maxCumulativeGreenFrontStallSec = cStall;
                      }
                    } else if (speed >= 1.2) {
                      entry.singleGreenFrontStall.delete(v.id);
                      entry.cumGreenFrontStall.delete(v.id);
                    }
                  }
                  break;
                }
              }
            }
          }

          for (const id of entry.cumGreenFrontStall.keys()) {
            if (!stillAtAnyFront.has(id)) {
              entry.cumGreenFrontStall.delete(id);
            }
          }
        }
      }
    }
  }

  getSummary({
    jamThresholdSec = 7.0,
    stopDwellThresholdSec = 11.0,
    dwellThresholdSec = null,
    excludeFiveWay = false,
  } = {}) {
    const stopLimit = dwellThresholdSec !== null ? dwellThresholdSec : stopDwellThresholdSec;
    const targetEntries = excludeFiveWay
      ? this.entries.filter((e) => !e.isFiveWay)
      : this.entries;

    let deadlockedCount = 0;
    let signalizedDeadlocked = 0;
    let unsignalizedDeadlocked = 0;
    let worstJamStreakSec = 0;
    let worstSingleDwellSec = 0;
    let worstSingleStopSec = 0;
    let worstMaxStoppedInBox = 0;
    let worstMaxInBox = 0;
    let totalThroughput = 0;
    let greenApproachSamples = 0;
    let greenStoppedSamples = 0;
    let maxSingleGreenFrontStallSec = 0;
    let maxCumulativeGreenFrontStallSec = 0;
    let queuedGreenPhases = 0;
    let stalledGreenPhases = 0;
    let greenAxisThroughput = 0;

    const junctions = targetEntries.map((e) => {
      const deadlocked =
        e.maxJamStreakSec >= jamThresholdSec || e.maxSingleCarStopSec >= stopLimit;
      if (deadlocked) {
        deadlockedCount++;
        if (e.hasLight) signalizedDeadlocked++;
        else unsignalizedDeadlocked++;
      }
      if (e.maxJamStreakSec > worstJamStreakSec) worstJamStreakSec = e.maxJamStreakSec;
      if (e.maxSingleCarDwellSec > worstSingleDwellSec) worstSingleDwellSec = e.maxSingleCarDwellSec;
      if (e.maxSingleCarStopSec > worstSingleStopSec) worstSingleStopSec = e.maxSingleCarStopSec;
      if (e.maxStoppedInBox > worstMaxStoppedInBox) worstMaxStoppedInBox = e.maxStoppedInBox;
      if (e.maxInBox > worstMaxInBox) worstMaxInBox = e.maxInBox;
      totalThroughput += e.throughput;

      greenApproachSamples += e.greenApproachSamples;
      greenStoppedSamples += e.greenStoppedSamples;
      if (e.maxSingleGreenFrontStallSec > maxSingleGreenFrontStallSec) {
        maxSingleGreenFrontStallSec = e.maxSingleGreenFrontStallSec;
      }
      if (e.maxCumulativeGreenFrontStallSec > maxCumulativeGreenFrontStallSec) {
        maxCumulativeGreenFrontStallSec = e.maxCumulativeGreenFrontStallSec;
      }
      queuedGreenPhases += e.queuedGreenPhases;
      stalledGreenPhases += e.stalledGreenPhases;
      greenAxisThroughput += e.greenAxisThroughput;

      const greenStoppedPct =
        e.greenApproachSamples > 0 ? (100 * e.greenStoppedSamples) / e.greenApproachSamples : 0;

      return {
        idx: e.idx,
        x: e.x,
        y: e.y,
        legCount: e.legCount,
        isFiveWay: e.isFiveWay,
        hasLight: e.hasLight,
        deadlocked,
        maxInBox: e.maxInBox,
        maxStoppedInBox: e.maxStoppedInBox,
        maxJamStreakSec: e.maxJamStreakSec,
        totalJamSec: e.totalJamSec,
        maxSingleCarDwellSec: e.maxSingleCarDwellSec,
        maxSingleCarStopSec: e.maxSingleCarStopSec,
        throughput: e.throughput,
        greenApproachSamples: e.greenApproachSamples,
        greenStoppedSamples: e.greenStoppedSamples,
        greenStoppedPct,
        maxSingleGreenFrontStallSec: e.maxSingleGreenFrontStallSec,
        maxCumulativeGreenFrontStallSec: e.maxCumulativeGreenFrontStallSec,
        queuedGreenPhases: e.queuedGreenPhases,
        stalledGreenPhases: e.stalledGreenPhases,
        greenAxisThroughput: e.greenAxisThroughput,
      };
    });

    return {
      totalJunctions: targetEntries.length,
      deadlockedCount,
      signalizedDeadlocked,
      unsignalizedDeadlocked,
      worstJamStreakSec,
      worstSingleDwellSec,
      worstSingleStopSec,
      worstMaxStoppedInBox,
      worstMaxInBox,
      totalThroughput,
      greenApproachSamples,
      greenStoppedSamples,
      greenStoppedPct:
        greenApproachSamples > 0 ? (100 * greenStoppedSamples) / greenApproachSamples : 0,
      maxSingleGreenFrontStallSec,
      maxCumulativeGreenFrontStallSec,
      queuedGreenPhases,
      stalledGreenPhases,
      stalledGreenPct:
        queuedGreenPhases > 0 ? (100 * stalledGreenPhases) / queuedGreenPhases : 0,
      greenAxisThroughput,
      avgPerQueuedGreen:
        queuedGreenPhases > 0 ? greenAxisThroughput / queuedGreenPhases : 0,
      junctions,
    };
  }
}
