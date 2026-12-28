import { RULE_GEOMETRY } from '../core/presets.js';

export const SIGNAL_CYCLE_SEC = 18.0;

export class TrafficLightManager {
  constructor(scenario) {
    this.lights = (scenario.trafficLights || []).map((l) => ({ ...l }));
    this.enabled = true;
  }

  setEnabled(enabled) {
    this.enabled = Boolean(enabled);
  }

  getLightState(light, simTime) {
    const raw = (simTime + (light.phaseOffset || 0)) % SIGNAL_CYCLE_SEC;
    const phaseSec = raw < 0 ? raw + SIGNAL_CYCLE_SEC : raw;
    let ew = 'red';
    let ns = 'red';
    if (phaseSec < 6.0) {
      ew = 'green';
      ns = 'red';
    } else if (phaseSec < 7.3) {
      ew = 'yellow';
      ns = 'red';
    } else if (phaseSec < 9.0) {
      ew = 'red';
      ns = 'red';
    } else if (phaseSec < 15.0) {
      ew = 'red';
      ns = 'green';
    } else if (phaseSec < 16.3) {
      ew = 'red';
      ns = 'yellow';
    } else {
      ew = 'red';
      ns = 'red';
    }
    return { ew, ns, phaseSec };
  }

  getPedLightState(light, walkAxis, roadLength, simTime) {
    if (!this.enabled || !light) return 'unsignalized';
    const raw = (simTime + (light.phaseOffset || 0)) % SIGNAL_CYCLE_SEC;
    const phaseSec = raw < 0 ? raw + SIGNAL_CYCLE_SEC : raw;
    let localT = -1;
    if (walkAxis === 'ew') {
      localT = phaseSec < 9.0 ? phaseSec : -1;
    } else if (walkAxis === 'ns') {
      localT = phaseSec >= 9.0 ? phaseSec - 9.0 : -1;
    } else {
      return 'dont_walk';
    }
    if (localT < 0) return 'dont_walk';
    const clearSec = (roadLength || 11.4) / 2.1 + 0.45;
    const walkEnd = Math.max(1.8, Math.min(4.2, 9.0 - clearSec));
    if (localT < walkEnd) return 'walk';
    if (localT < 7.3) return 'clear';
    return 'dont_walk';
  }

  getCrosswalkPedSignal(crosswalk, simTime) {
    if (!this.enabled || !crosswalk) return 'unsignalized';
    let light = null;
    if (crosswalk.lightIdx >= 0 && crosswalk.lightIdx < this.lights.length) {
      const cand = this.lights[crosswalk.lightIdx];
      if (Math.hypot(cand.x - crosswalk.junctionX, cand.y - crosswalk.junctionY) <= 3.5) {
        light = cand;
      }
    }
    if (!light) {
      for (let i = 0; i < this.lights.length; i++) {
        const cand = this.lights[i];
        if (Math.hypot(cand.x - crosswalk.junctionX, cand.y - crosswalk.junctionY) <= 3.5) {
          light = cand;
          break;
        }
      }
    }
    if (!light) return 'unsignalized';
    return this.getPedLightState(light, crosswalk.walkAxis, crosswalk.roadLength || crosswalk.length, simTime);
  }

  getActiveStopLinesForAgent(vehicle, simTime) {
    if (!this.enabled || this.lights.length === 0) return [];
    const active = [];
    const vx = vehicle.x;
    const vy = vehicle.y;
    const vz = vehicle.z !== undefined ? vehicle.z : (vehicle.level || 0);
    const fx = Math.cos(vehicle.theta);
    const fy = Math.sin(vehicle.theta);

    for (let i = 0; i < this.lights.length; i++) {
      const light = this.lights[i];
      if (Math.abs(vz - (light.level || 0)) >= RULE_GEOMETRY.elevationSep) continue;
      // Fast reject outside intersection influence radius (scales up for 6/8-lane arterials)
      const ldx = vx - light.x;
      const ldy = vy - light.y;
      const maxHalf = Math.max(light.ewHalfRoad || 0, light.nsHalfRoad || 0);
      const maxR = maxHalf >= 10.0 ? maxHalf + 36 : 42;
      if (ldx * ldx + ldy * ldy > maxR * maxR) continue;

      const state = this.getLightState(light, simTime);
      const apps = light.approaches;
      for (let j = 0; j < apps.length; j++) {
        const app = apps[j];
        const color = app.axis === 'ew' ? state.ew : state.ns;
        if (color === 'green') continue;

        const headingDot = fx * app.nx + fy * app.ny;
        if (headingDot < 0.45) continue;

        const dx = vx - app.x;
        const dy = vy - app.y;
        const s0 = dx * app.nx + dy * app.ny;
        // Exempt if already past stop line into junction, or far away
        if (s0 > 0.5 || s0 < -32.0) continue;

        const lat0 = Math.abs(-dx * app.ny + dy * app.nx);
        if (lat0 > app.halfWidth + 1.2) continue;

        // Yellow-light dilemma zone exemption: clear junction smoothly only if genuinely too close to stop
        if (color === 'yellow' && s0 > -5.5 && vehicle.v > 4.5 && -s0 < vehicle.v * 0.95) continue;

        active.push({
          x: app.x,
          y: app.y,
          nx: app.nx,
          ny: app.ny,
          halfWidth: app.halfWidth,
          axis: app.axis,
          color,
          s0,
        });
      }
    }
    return active;
  }

  evaluateStopLinesAtStep(x, y, v, activeStopLines, ruleWeight, theta = null) {
    if (!activeStopLines || activeStopLines.length === 0 || ruleWeight <= 0.05) return 0;
    let total = 0;
    for (let i = 0; i < activeStopLines.length; i++) {
      const sl = activeStopLines[i];
      const dx = x - sl.x;
      const dy = y - sl.y;
      const lat = Math.abs(-dx * sl.ny + dy * sl.nx);
      if (lat > sl.halfWidth + 1.4) continue;

      const s = dx * sl.nx + dy * sl.ny;
      const stopBuf = RULE_GEOMETRY.stopLineBuffer;
      if (s > -(stopBuf - 0.2)) {
        const base = sl.color === 'red' ? 1100.0 : 420.0;
        total += ruleWeight * base * (1.0 + Math.max(0, s + (stopBuf - 0.2)) * 0.5);
      } else if (s > -18.5) {
        const distToStop = Math.max(0, -(stopBuf - 0.1) - s);
        const vAllow = Math.sqrt(2.0 * 2.0 * distToStop);
        if (v > vAllow + 0.25) {
          const ex = v - (vAllow + 0.25);
          total += ruleWeight * 8.0 * ex * ex;
        }
      }

      if (theta !== null && s > -22.0 && s <= 0.5) {
        const hDot = Math.cos(theta) * sl.nx + Math.sin(theta) * sl.ny;
        const mis = 1.0 - Math.max(-1, Math.min(1, hDot));
        const alignW = s > -11.0 ? 460.0 : 220.0;
        total += ruleWeight * alignW * mis;
      }
    }
    return total;
  }

  getLightAtJunction(jx, jy, simTime, level = 0) {
    if (!this.enabled || this.lights.length === 0) return null;
    for (let i = 0; i < this.lights.length; i++) {
      const light = this.lights[i];
      if ((light.level || 0) !== level) continue;
      const dx = light.x - jx;
      const dy = light.y - jy;
      if (dx * dx + dy * dy <= 9.0) {
        return { light, state: this.getLightState(light, simTime) };
      }
    }
    return null;
  }

  isPointAtGreenIntersection(x, y, ego, simTime) {
    if (!this.enabled || this.lights.length === 0) return false;
    const egoZ = ego.z !== undefined ? ego.z : (ego.level || 0);
    const fx = Math.cos(ego.theta);
    const fy = Math.sin(ego.theta);
    for (let i = 0; i < this.lights.length; i++) {
      const light = this.lights[i];
      if (Math.abs(egoZ - (light.level || 0)) >= RULE_GEOMETRY.elevationSep) continue;
      const pdx = x - light.x;
      const pdy = y - light.y;
      const boxR = Math.max(17, Math.max(light.ewHalfRoad || 8, light.nsHalfRoad || 8) + 8.5);
      if (pdx * pdx + pdy * pdy > boxR * boxR) continue;
      const edx = ego.x - light.x;
      const edy = ego.y - light.y;
      const egoR = Math.max(34, boxR * 2);
      if (edx * edx + edy * edy > egoR * egoR) continue;
      const state = this.getLightState(light, simTime);
      const apps = light.approaches;
      if (apps && apps.length > 0) {
        let bestDot = 0.55;
        let bestApp = null;
        for (let j = 0; j < apps.length; j++) {
          const app = apps[j];
          const dot = fx * app.nx + fy * app.ny;
          if (dot > bestDot) {
            bestDot = dot;
            bestApp = app;
          }
        }
        if (bestApp) {
          return (bestApp.axis === 'ew' ? state.ew : state.ns) === 'green';
        }
        continue;
      }
      if (Math.abs(fx) > 0.65 && state.ew === 'green') return true;
      if (Math.abs(fy) > 0.65 && state.ns === 'green') return true;
    }
    return false;
  }
}
