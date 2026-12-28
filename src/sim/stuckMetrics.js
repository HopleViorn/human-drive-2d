import { ROAD_CLASS } from '../core/presets.js';
import { isPointInJunctionBox } from '../map/junctionGuides.js';

const PROGRESS_RESET_DIST = 2.0;
const TELEPORT_DIST = 12.0;
const PED_YIELD_GRACE_SEC = 12.0;
const RED_QUEUE_SCAN_DIST = 9.5;
const RED_QUEUE_LAT_DIST = 2.4;

export class StuckVehicleMonitor {
  constructor(scenario = {}, costmap = null, opts = {}) {
    this.scenario = scenario || {};
    this.costmap = costmap || null;
    this.junctions = this.scenario.junctions || [];
    this.stuckThresholdSec = opts.stuckThresholdSec !== undefined ? opts.stuckThresholdSec : 8.0;
    this.isAgentHoldingAtGoal = typeof opts.isAgentHoldingAtGoal === 'function' ? opts.isAgentHoldingAtGoal : null;

    this._agents = new Map();
    this._eventsByAgent = new Map();
    this.stuckAgentIds = new Set();
    this.elapsedSec = 0;
  }

  _classifyZone(x, y, level) {
    if (this.costmap) {
      const cls = typeof this.costmap.sampleRoadClass === 'function'
        ? this.costmap.sampleRoadClass(x, y, level)
        : 0;
      if (cls === ROAD_CLASS.RAMP) return 'ramp';
      if (this.costmap.rampProgress && typeof this.costmap.idx === 'function') {
        const cs = this.costmap.cellSize || 1.0;
        const gx = Math.max(0, Math.min(this.costmap.gridW - 1, Math.floor(x / cs)));
        const gy = Math.max(0, Math.min(this.costmap.gridH - 1, Math.floor(y / cs)));
        if (this.costmap.rampProgress[this.costmap.idx(gx, gy, level)] >= 0) {
          return 'ramp';
        }
      }
    }
    for (let i = 0; i < this.junctions.length; i++) {
      const j = this.junctions[i];
      if ((j.level || 0) !== level) continue;
      if (isPointInJunctionBox(j, x, y, 0.35)) return 'junction';
    }
    if (level > 0) return 'elevated';
    return 'road';
  }

  _isQueuedBehindRedLight(agent, v, agents) {
    const lv = v.level || 0;
    const fx = Math.cos(v.theta);
    const fy = Math.sin(v.theta);
    for (let i = 0; i < agents.length; i++) {
      const other = agents[i];
      if (other === agent || !other.waitingAtRedLight) continue;
      const ov = other.vehicle || other;
      if (!ov || (ov.level || 0) !== lv) continue;
      const dx = ov.x - v.x;
      const dy = ov.y - v.y;
      const along = dx * fx + dy * fy;
      if (along <= 0.5 || along >= RED_QUEUE_SCAN_DIST) continue;
      const lat = Math.abs(-dx * fy + dy * fx);
      if (lat > RED_QUEUE_LAT_DIST) continue;
      const headingDot = fx * Math.cos(ov.theta) + fy * Math.sin(ov.theta);
      if (headingDot > 0.6) return true;
    }
    return false;
  }

  sample(agents, dtSample = 0.2, simTime = null) {
    const dt = Math.max(0, dtSample);
    this.elapsedSec += dt;
    const nowT = simTime !== null ? simTime : this.elapsedSec;
    const seen = new Set();

    for (let i = 0; i < agents.length; i++) {
      const a = agents[i];
      const v = a.vehicle || a;
      if (!v || v.isStalled) continue;
      const id = v.id;
      seen.add(id);
      const lv = v.level || 0;

      let st = this._agents.get(id);
      if (!st) {
        st = {
          anchorX: v.x,
          anchorY: v.y,
          prevX: v.x,
          prevY: v.y,
          prevLevel: lv,
          noProgressSec: 0,
          pedYieldSec: 0,
          stuckStartT: null,
          activeEvent: null,
          isCurrentlyStuck: false,
        };
        this._agents.set(id, st);
      }

      const stepDist = Math.hypot(v.x - st.prevX, v.y - st.prevY);
      const dispFromAnchor = Math.hypot(v.x - st.anchorX, v.y - st.anchorY);
      st.prevX = v.x;
      st.prevY = v.y;

      if (lv !== st.prevLevel || stepDist > TELEPORT_DIST || dispFromAnchor >= PROGRESS_RESET_DIST) {
        st.prevLevel = lv;
        st.anchorX = v.x;
        st.anchorY = v.y;
        st.noProgressSec = 0;
        st.pedYieldSec = 0;
        st.stuckStartT = null;
        st.activeEvent = null;
        st.isCurrentlyStuck = false;
        continue;
      }

      // Legal stop exemptions
      const waitingRed = Boolean(a.waitingAtRedLight);
      const holdingGoal =
        a.mode === '到达目标' ||
        (this.isAgentHoldingAtGoal !== null && this.isAgentHoldingAtGoal(a));
      const pedYielding =
        (a.lastRuleCtx?.yieldReason === 'pedestrian_yield' || a.lastRuleCtx?.yieldReason === 'box_blocked') &&
        st.pedYieldSec < PED_YIELD_GRACE_SEC;

      if (pedYielding) {
        st.pedYieldSec += dt;
      } else if (
        a.lastRuleCtx?.yieldReason !== 'pedestrian_yield' &&
        a.lastRuleCtx?.yieldReason !== 'box_blocked'
      ) {
        st.pedYieldSec = 0;
      }

      if (waitingRed || holdingGoal || pedYielding || this._isQueuedBehindRedLight(a, v, agents)) {
        st.isCurrentlyStuck = false;
        continue;
      }

      st.noProgressSec += dt;
      if (st.stuckStartT === null) st.stuckStartT = nowT;

      if (st.noProgressSec >= this.stuckThresholdSec) {
        st.isCurrentlyStuck = true;
        this.stuckAgentIds.add(id);
        const vehicleType = v.vehicleType || v.vehicleParams?.key || 'car';
        const zone = this._classifyZone(v.x, v.y, lv);
        if (!st.activeEvent) {
          const ev = {
            id,
            vehicleType,
            startT: st.stuckStartT,
            x: v.x,
            y: v.y,
            level: lv,
            zone,
            mode: a.mode || 'unknown',
            maxDurationSec: st.noProgressSec,
          };
          st.activeEvent = ev;
          let list = this._eventsByAgent.get(id);
          if (!list) {
            list = [];
            this._eventsByAgent.set(id, list);
          }
          list.push(ev);
        } else {
          st.activeEvent.maxDurationSec = Math.max(st.activeEvent.maxDurationSec, st.noProgressSec);
          st.activeEvent.x = v.x;
          st.activeEvent.y = v.y;
          st.activeEvent.level = lv;
          st.activeEvent.zone = zone;
          st.activeEvent.mode = a.mode || st.activeEvent.mode;
        }
      }
    }

    // Mark vanished agents not actively stuck at end
    for (const [id, st] of this._agents) {
      if (!seen.has(id)) {
        st.isCurrentlyStuck = false;
      }
    }
  }

  getSummary({ stuckThresholdSec = this.stuckThresholdSec } = {}) {
    const threshold = stuckThresholdSec;
    const allEvents = [];
    for (const list of this._eventsByAgent.values()) {
      for (let i = 0; i < list.length; i++) {
        if (list[i].maxDurationSec >= threshold) {
          allEvents.push(list[i]);
        }
      }
    }
    allEvents.sort((a, b) => b.maxDurationSec - a.maxDurationSec);

    const uniqueIds = new Set();
    const stuckByVehicleType = {};
    const stuckByZone = {};
    let totalStuckSec = 0;
    let worstStuckSec = 0;

    for (let i = 0; i < allEvents.length; i++) {
      const ev = allEvents[i];
      uniqueIds.add(ev.id);
      totalStuckSec += ev.maxDurationSec;
      if (ev.maxDurationSec > worstStuckSec) worstStuckSec = ev.maxDurationSec;
      stuckByVehicleType[ev.vehicleType] = (stuckByVehicleType[ev.vehicleType] || 0) + 1;
      stuckByZone[ev.zone] = (stuckByZone[ev.zone] || 0) + 1;
    }

    let activeStuckAtEnd = 0;
    for (const st of this._agents.values()) {
      if (st.isCurrentlyStuck && st.noProgressSec >= threshold) {
        activeStuckAtEnd++;
      }
    }

    return {
      stuckVehicleCount: uniqueIds.size,
      activeStuckAtEnd,
      worstStuckSec,
      totalStuckSec,
      stuckByVehicleType,
      stuckByZone,
      stuckEvents: allEvents,
    };
  }
}
