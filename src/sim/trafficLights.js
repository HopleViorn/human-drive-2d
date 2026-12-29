import { RULE_GEOMETRY, vehicleStopLineBuffer } from '../core/presets.js';

export const SIGNAL_CYCLE_SEC = 18.0;

export const SIGNAL_TYPE = Object.freeze({
  SINGLE: 'single',
  DUAL: 'dual',
  TRIPLE: 'triple',
});

export function getSignalColorForTurn(state, axis, turnType = 'straight') {
  if (!state) return 'red';
  const dir = axis === 'ew' ? state.ewDir : state.nsDir;
  if (dir) {
    return dir[turnType] || dir.straight || 'red';
  }
  return axis === 'ew' ? state.ew : state.ns;
}

function resolveTurnType(vehicle, turnType = null) {
  if (turnType) return turnType;
  if (vehicle && vehicle.turnSignal === -1) return 'left';
  if (vehicle && vehicle.turnSignal === 1) return 'right';
  return 'straight';
}

function fillProtectedPhase(phaseSec, protDir, otherDir, start = 0) {
  if (phaseSec < start + 5.5) {
    protDir.left = 'red';
    protDir.straight = 'green';
    protDir.right = 'green';
    otherDir.left = 'red';
    otherDir.straight = 'red';
    otherDir.right = 'red';
  } else if (phaseSec < start + 6.7) {
    protDir.left = 'red';
    protDir.straight = 'yellow';
    protDir.right = 'yellow';
    otherDir.left = 'red';
    otherDir.straight = 'red';
    otherDir.right = 'red';
  } else if (phaseSec < start + 7.6) {
    protDir.left = 'red';
    protDir.straight = 'red';
    protDir.right = 'red';
    otherDir.left = 'red';
    otherDir.straight = 'red';
    otherDir.right = 'red';
  } else if (phaseSec < start + 11.0) {
    protDir.left = 'green';
    protDir.straight = 'red';
    protDir.right = 'red';
    otherDir.left = 'red';
    otherDir.straight = 'red';
    otherDir.right = 'green';
  } else if (phaseSec < start + 12.1) {
    protDir.left = 'yellow';
    protDir.straight = 'red';
    protDir.right = 'red';
    otherDir.left = 'red';
    otherDir.straight = 'red';
    otherDir.right = 'yellow';
  } else {
    protDir.left = 'red';
    protDir.straight = 'red';
    protDir.right = 'red';
    otherDir.left = 'red';
    otherDir.straight = 'red';
    otherDir.right = 'red';
  }
}

export class TrafficLightManager {
  constructor(scenario) {
    this.lights = (scenario.trafficLights || []).map((l) => ({ ...l }));
    this.enabled = true;
  }

  setEnabled(enabled) {
    this.enabled = Boolean(enabled);
  }

  getLightSignalTypes(light) {
    const resolveAxisType = (explicitAxis, explicitGlobal, explicitProt, lpd) => {
      const raw = explicitAxis !== undefined ? explicitAxis : explicitGlobal;
      if (raw === SIGNAL_TYPE.SINGLE || raw === SIGNAL_TYPE.DUAL || raw === SIGNAL_TYPE.TRIPLE) {
        return raw;
      }
      if (explicitProt !== undefined) {
        if (!explicitProt) return SIGNAL_TYPE.SINGLE;
        return lpd >= 4 ? SIGNAL_TYPE.TRIPLE : SIGNAL_TYPE.DUAL;
      }
      if (lpd >= 4) return SIGNAL_TYPE.TRIPLE;
      if (lpd === 3) return SIGNAL_TYPE.DUAL;
      return SIGNAL_TYPE.SINGLE;
    };
    const ewType = resolveAxisType(
      light.ewSignalType,
      light.signalType,
      light.ewProtectedLeft,
      light.ewLanesPerDir || 1
    );
    const nsType = resolveAxisType(
      light.nsSignalType,
      light.signalType,
      light.nsProtectedLeft,
      light.nsLanesPerDir || 1
    );
    return { ewType, nsType };
  }

  getLightProtectedFlags(light) {
    const { ewType, nsType } = this.getLightSignalTypes(light);
    return {
      ewProtected: ewType !== SIGNAL_TYPE.SINGLE,
      nsProtected: nsType !== SIGNAL_TYPE.SINGLE,
      ewType,
      nsType,
    };
  }

  getLightState(light, simTime) {
    const { ewProtected, nsProtected, ewType, nsType } = this.getLightProtectedFlags(light);
    const ewDir = { left: 'red', straight: 'red', right: 'red' };
    const nsDir = { left: 'red', straight: 'red', right: 'red' };

    const finalize = (cycleSec, phaseSec) => {
      if (ewType === SIGNAL_TYPE.SINGLE || ewType === SIGNAL_TYPE.DUAL) {
        ewDir.right = ewDir.straight === 'green' ? 'green' : 'uncontrolled';
      }
      if (nsType === SIGNAL_TYPE.SINGLE || nsType === SIGNAL_TYPE.DUAL) {
        nsDir.right = nsDir.straight === 'green' ? 'green' : 'uncontrolled';
      }
      return {
        ew: ewDir.straight,
        ns: nsDir.straight,
        ewDir,
        nsDir,
        ewType,
        nsType,
        ewProtected,
        nsProtected,
        cycleSec,
        phaseSec,
      };
    };

    if (!ewProtected && !nsProtected) {
      const cycleSec = SIGNAL_CYCLE_SEC;
      const raw = (simTime + (light.phaseOffset || 0)) % cycleSec;
      const phaseSec = raw < 0 ? raw + cycleSec : raw;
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
      ewDir.left = ew;
      ewDir.straight = ew;
      ewDir.right = ew;
      nsDir.left = ns;
      nsDir.straight = ns;
      nsDir.right = ns;
      return finalize(cycleSec, phaseSec);
    }

    if (ewProtected && nsProtected) {
      const cycleSec = 26.0;
      const raw = (simTime + (light.phaseOffset || 0)) % cycleSec;
      const phaseSec = raw < 0 ? raw + cycleSec : raw;
      if (phaseSec < 13.0) {
        fillProtectedPhase(phaseSec, ewDir, nsDir, 0);
      } else {
        fillProtectedPhase(phaseSec, nsDir, ewDir, 13.0);
      }
      return finalize(cycleSec, phaseSec);
    }

    const cycleSec = 22.0;
    const raw = (simTime + (light.phaseOffset || 0)) % cycleSec;
    const phaseSec = raw < 0 ? raw + cycleSec : raw;
    const protDir = ewProtected ? ewDir : nsDir;
    const otherDir = ewProtected ? nsDir : ewDir;
    if (phaseSec < 13.0) {
      fillProtectedPhase(phaseSec, protDir, otherDir);
    } else if (phaseSec < 19.0) {
      otherDir.left = 'green';
      otherDir.straight = 'green';
      otherDir.right = 'green';
    } else if (phaseSec < 20.3) {
      otherDir.left = 'yellow';
      otherDir.straight = 'yellow';
      otherDir.right = 'yellow';
    }
    return finalize(cycleSec, phaseSec);
  }

  getPedLightState(light, walkAxis, roadLength, simTime) {
    if (!this.enabled || !light) return 'unsignalized';
    if (walkAxis !== 'ew' && walkAxis !== 'ns') return 'dont_walk';

    const { ewProtected, nsProtected } = this.getLightProtectedFlags(light);
    if (!ewProtected && !nsProtected) {
      const raw = (simTime + (light.phaseOffset || 0)) % SIGNAL_CYCLE_SEC;
      const phaseSec = raw < 0 ? raw + SIGNAL_CYCLE_SEC : raw;
      const localT = walkAxis === 'ew' ? (phaseSec < 9.0 ? phaseSec : -1) : phaseSec >= 9.0 ? phaseSec - 9.0 : -1;
      if (localT < 0) return 'dont_walk';
      const clearSec = (roadLength || 11.4) / 2.1 + 0.45;
      const walkEnd = Math.max(1.8, Math.min(4.2, 9.0 - clearSec));
      if (localT < walkEnd) return 'walk';
      if (localT < 7.3) return 'clear';
      return 'dont_walk';
    }

    const cycleSec = ewProtected && nsProtected ? 26.0 : 22.0;
    const raw = (simTime + (light.phaseOffset || 0)) % cycleSec;
    const phaseSec = raw < 0 ? raw + cycleSec : raw;

    let winStart = 0.0;
    let winEnd = 7.6;
    let winGreen = 5.5;
    let clearEnd = 6.7;
    if (ewProtected && nsProtected) {
      winStart = walkAxis === 'ew' ? 0.0 : 13.0;
      winEnd = winStart + 7.6;
      winGreen = 5.5;
      clearEnd = 6.7;
    } else {
      const axisProtected = (walkAxis === 'ew' && ewProtected) || (walkAxis === 'ns' && nsProtected);
      if (axisProtected) {
        winStart = 0.0;
        winEnd = 7.6;
        winGreen = 5.5;
        clearEnd = 6.7;
      } else {
        winStart = 13.0;
        winEnd = 22.0;
        winGreen = 6.0;
        clearEnd = 7.3;
      }
    }

    if (phaseSec < winStart || phaseSec >= winEnd) return 'dont_walk';
    const clearSec = (roadLength || 11.4) / 2.1 + 0.45;
    const walkEnd =
      winGreen <= 5.5
        ? Math.max(1.5, Math.min(3.5, winGreen - 1.2))
        : Math.max(1.8, Math.min(4.2, winEnd - winStart - clearSec));
    if (phaseSec < winStart + walkEnd) return 'walk';
    if (phaseSec < winStart + clearEnd) return 'clear';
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

  getActiveStopLinesForAgent(vehicle, simTime, turnType = null) {
    if (!this.enabled || this.lights.length === 0) return [];
    const active = [];
    const vx = vehicle.x;
    const vy = vehicle.y;
    const vz = vehicle.z !== undefined ? vehicle.z : (vehicle.level || 0);
    const fx = Math.cos(vehicle.theta);
    const fy = Math.sin(vehicle.theta);
    const resolvedTurn = resolveTurnType(vehicle, turnType);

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
        const color = getSignalColorForTurn(state, app.axis, resolvedTurn);
        if (color === 'green' || color === 'uncontrolled') continue;

        const dx = vx - app.x;
        const dy = vy - app.y;
        const s0 = dx * app.nx + dy * app.ny;
        // Exempt if already past stop line into junction, or far away
        if (s0 > 0.5 || s0 < -32.0) continue;

        const headingDot = fx * app.nx + fy * app.ny;
        if (headingDot < (s0 > -14.0 ? 0.32 : 0.45)) continue;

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
          turnType: resolvedTurn,
          dirColors: app.axis === 'ew' ? state.ewDir : state.nsDir,
          stopBuffer: vehicleStopLineBuffer(vehicle),
          s0,
        });
      }
    }
    return active;
  }

  evaluateStopLinesAtStep(x, y, v, activeStopLines, ruleWeight, theta = null, allowLaneDev = false) {
    if (!activeStopLines || activeStopLines.length === 0 || ruleWeight <= 0.05) return 0;
    let total = 0;
    for (let i = 0; i < activeStopLines.length; i++) {
      const sl = activeStopLines[i];
      const dx = x - sl.x;
      const dy = y - sl.y;
      const lat = Math.abs(-dx * sl.ny + dy * sl.nx);
      if (lat > sl.halfWidth + 1.4) continue;

      const s = dx * sl.nx + dy * sl.ny;
      const stopBuf = sl.stopBuffer ?? RULE_GEOMETRY.stopLineBuffer;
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
        const alignW = (s > -11.0 ? 460.0 : 220.0) * (allowLaneDev ? 0.10 : 1.0);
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

  isPointAtGreenIntersection(x, y, ego, simTime, turnType = null) {
    if (!this.enabled || this.lights.length === 0) return false;
    const egoZ = ego.z !== undefined ? ego.z : (ego.level || 0);
    const fx = Math.cos(ego.theta);
    const fy = Math.sin(ego.theta);
    const resolvedTurn = resolveTurnType(ego, turnType);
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
          return getSignalColorForTurn(state, bestApp.axis, resolvedTurn) === 'green';
        }
        continue;
      }
      if (Math.abs(fx) > 0.65 && getSignalColorForTurn(state, 'ew', resolvedTurn) === 'green') return true;
      if (Math.abs(fy) > 0.65 && getSignalColorForTurn(state, 'ns', resolvedTurn) === 'green') return true;
    }
    return false;
  }
}
