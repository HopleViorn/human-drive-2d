import { clamp, pointInPolygon } from '../core/math.js';
import {
  SOLID_BIT_WHITE,
  SOLID_BIT_YELLOW,
  SOLID_BIT_GORE,
  SOLID_BIT_JUNCTION,
} from '../map/costmap.js';
import { getAllowedLanesForTurn, isPointInJunctionBox } from '../map/junctionGuides.js';

const DIR_RESET_COS = Math.cos((25 * Math.PI) / 180);
const SETTLE_SEC = 0.25;
const WEAVE_WINDOW_SEC = 8.0;
const WEAVE_WINDOW_DIST = 65.0;
const SEVERE_WINDOW_SEC = 12.0;
const STRADDLE_WINDOW_SEC = 4.0;
const SOLID_CROSS_COOLDOWN_SEC = 1.0;

function pickLaneIndexForLeg(j, leg, x, y) {
  const lpd = Math.max(1, leg.lanesPerDir || 1);
  if (lpd < 2) return 0;
  const inDirX = -leg.dirX;
  const inDirY = -leg.dirY;
  const rInX = -inDirY;
  const rInY = inDirX;
  const lat = (x - j.x) * rInX + (y - j.y) * rInY;
  if (leg.isOneWay) {
    return clamp(Math.floor((lat + leg.halfRoad) / ((2 * leg.halfRoad) / lpd)), 0, lpd - 1);
  }
  return clamp(Math.floor(lat / (leg.halfRoad / lpd)), 0, lpd - 1);
}

function classifyTurnType(inLeg, outLeg) {
  const inDirX = -inLeg.dirX;
  const inDirY = -inLeg.dirY;
  const dot = inDirX * outLeg.dirX + inDirY * outLeg.dirY;
  const cross = inDirX * outLeg.dirY - inDirY * outLeg.dirX;
  if (dot > 0.82) return 'straight';
  return cross < 0 ? 'left' : 'right';
}

export class LaneDisciplineMonitor {
  constructor(scenario = {}, costmap = null, opts = {}) {
    this.scenario = scenario || {};
    this.costmap = costmap || null;
    this.junctions = this.scenario.junctions || [];
    this.goreZones = this.scenario.goreZones || [];
    this.opts = opts;

    this._agents = new Map();
    this._laneScratch = {
      onRoad: false,
      dirX: 1,
      dirY: 0,
      absProj: 0,
      signedOff: 0,
      halfWidth: 5.7,
      laneCount: 1,
      laneWidth: 5.7,
      laneIndex: 0,
      lanesPerDir: 1,
      desiredSign: 1,
      isSolid: false,
      isOneWay: false,
      laneErr: 0,
      innerOff: 0,
      outerOff: 0,
    };

    this.elapsedSec = 0;
    this.agentSec = 0;
    this.totalLaneChanges = 0;
    this.weavingEvents = 0;
    this.severeWeavingEvents = 0;
    this.straddleOscillations = 0;
    this.weavingByReason = {};
    this.solidWhiteCrossings = 0;
    this.solidYellowCrossings = 0;
    this.goreZoneIntrusions = 0;
    this.goreZoneTimeSec = 0;
    this.totalJunctionTurns = 0;
    this.wrongTurnLaneEntries = 0;
    this.wrongTurnLaneDetails = [];
    this.weavingDetails = [];
  }

  _getAgentState(id, x, y, level) {
    let st = this._agents.get(id);
    if (!st) {
      st = {
        prevX: x,
        prevY: y,
        prevLevel: level,
        confirmedLaneIdx: -1,
        pendingLaneIdx: -1,
        settleSec: 0,
        segDirX: 0,
        segDirY: 0,
        segDist: 0,
        segChanges: [],
        severeCooldownUntil: -1,
        straddleDivKey: '',
        straddleSide: 0,
        straddleFlips: [],
        straddleCooldownUntil: -1,
        lastWhiteCrossTime: -10,
        lastYellowCrossTime: -10,
        inGore: false,
        inJunctionIdx: -1,
        approachInfo: null,
        pendingTurnInfo: null,
        lastDirectiveReason: 'keep',
        lastDirectiveState: 'KEEP',
      };
      this._agents.set(id, st);
    }
    return st;
  }

  _resetSegment(st) {
    st.confirmedLaneIdx = -1;
    st.pendingLaneIdx = -1;
    st.settleSec = 0;
    st.segDirX = 0;
    st.segDirY = 0;
    st.segDist = 0;
    st.segChanges.length = 0;
    st.straddleDivKey = '';
    st.straddleSide = 0;
    st.straddleFlips.length = 0;
  }

  _isInGore(x, y, level) {
    if (this.costmap && typeof this.costmap.sampleSolidMask === 'function') {
      if ((this.costmap.sampleSolidMask(x, y, level) & SOLID_BIT_GORE) !== 0) {
        return true;
      }
    }
    for (let i = 0; i < this.goreZones.length; i++) {
      const gz = this.goreZones[i];
      if (!gz || (gz.level || 0) !== level || !gz.polygon || gz.polygon.length < 3) continue;
      if (pointInPolygon(x, y, gz.polygon)) return true;
    }
    return false;
  }

  _findJunctionBox(x, y, level, margin = 0.2) {
    for (let i = 0; i < this.junctions.length; i++) {
      const j = this.junctions[i];
      if ((j.level || 0) !== level) continue;
      if (isPointInJunctionBox(j, x, y, margin)) return i;
    }
    return -1;
  }

  _findApproachInfo(v, level) {
    const fx = Math.cos(v.theta);
    const fy = Math.sin(v.theta);
    let best = null;
    let bestDist = 8.0;
    for (let ji = 0; ji < this.junctions.length; ji++) {
      const j = this.junctions[ji];
      if ((j.level || 0) !== level || !j.legs) continue;
      const dx = v.x - j.x;
      const dy = v.y - j.y;
      const rMax = (j.boxRadius || 10.0) + 12.0;
      if (dx * dx + dy * dy > rMax * rMax) continue;
      for (let li = 0; li < j.legs.length; li++) {
        const leg = j.legs[li];
        if (leg.allowIn === false) continue;
        const dot = fx * -leg.dirX + fy * -leg.dirY;
        if (dot <= 0.55) continue;
        const approachProj = dx * leg.dirX + dy * leg.dirY;
        const distToMouth = approachProj - leg.mouthDist;
        if (distToMouth < -0.5 || distToMouth > bestDist) continue;
        const lat = Math.abs(dx * -leg.dirY + dy * leg.dirX);
        if (lat > leg.halfRoad + 1.5) continue;
        bestDist = distToMouth;
        best = {
          junctionIdx: ji,
          inLegIdx: li,
          entryLaneIdx: pickLaneIndexForLeg(j, leg, v.x, v.y),
          lpd: Math.max(1, leg.lanesPerDir || 1),
        };
      }
    }
    return best;
  }

  _findExitedLeg(j, v) {
    if (!j || !j.legs) return -1;
    const fx = Math.cos(v.theta);
    const fy = Math.sin(v.theta);
    const dx = v.x - j.x;
    const dy = v.y - j.y;
    let bestIdx = -1;
    let bestDot = 0.45;
    for (let li = 0; li < j.legs.length; li++) {
      const leg = j.legs[li];
      const dot = fx * leg.dirX + fy * leg.dirY;
      if (dot <= bestDot) continue;
      const outProj = dx * leg.dirX + dy * leg.dirY;
      if (outProj < leg.mouthDist - 0.5) continue;
      const lat = Math.abs(dx * -leg.dirY + dy * leg.dirX);
      if (lat > leg.halfRoad + 3.0) continue;
      bestDot = dot;
      bestIdx = li;
    }
    return bestIdx;
  }

  sample(agents, dtSample = 0.1, simTime = null) {
    const dt = Math.max(0, dtSample);
    this.elapsedSec += dt;
    const nowT = simTime !== null ? simTime : this.elapsedSec;
    const laneInfo = this._laneScratch;

    for (let i = 0; i < agents.length; i++) {
      const a = agents[i];
      const v = a.vehicle || a;
      if (!v || v.isStalled) continue;
      const id = v.id;
      const lv = v.level || 0;
      const st = this._getAgentState(id, v.x, v.y, lv);

      this.agentSec += dt;

      const stepDist = Math.hypot(v.x - st.prevX, v.y - st.prevY);
      const teleported = stepDist > 8.0 || lv !== st.prevLevel;

      const directive = a.lastLaneDirective || null;
      const blockageAhead = Boolean(directive && directive.blockageAhead);
      const allowOncomingBorrow = Boolean(directive && directive.allowOncomingBorrow);
      const dirState = directive ? directive.state : 'KEEP';
      const dirReason = directive && directive.reason ? directive.reason : 'keep';

      if (dirState !== 'KEEP' && dirReason && dirReason !== 'keep') {
        st.lastDirectiveReason = dirReason;
        st.lastDirectiveState = dirState;
      }

      // 1. Solid-line crossings (exact geometric intersection against CostMap buckets)
      if (
        !teleported &&
        stepDist > 0.05 &&
        this.costmap &&
        typeof this.costmap.findSolidLineCrossing === 'function'
      ) {
        const hitMask = this.costmap.findSolidLineCrossing(st.prevX, st.prevY, v.x, v.y, lv);
        if (hitMask !== 0) {
          const hitWhite = (hitMask & (SOLID_BIT_WHITE | SOLID_BIT_JUNCTION)) !== 0;
          const hitYellow = (hitMask & SOLID_BIT_YELLOW) !== 0;
          if (hitWhite && !blockageAhead && nowT - st.lastWhiteCrossTime >= SOLID_CROSS_COOLDOWN_SEC) {
            this.solidWhiteCrossings++;
            st.lastWhiteCrossTime = nowT;
          }
          if (
            hitYellow &&
            !blockageAhead &&
            !allowOncomingBorrow &&
            nowT - st.lastYellowCrossTime >= SOLID_CROSS_COOLDOWN_SEC
          ) {
            this.solidYellowCrossings++;
            st.lastYellowCrossTime = nowT;
          }
        }
      }

      // 2. Gore-zone intrusions
      const inGore = this._isInGore(v.x, v.y, lv);
      if (inGore) {
        this.goreZoneTimeSec += dt;
        if (!st.inGore) {
          this.goreZoneIntrusions++;
        }
      }
      st.inGore = inGore;

      // 3. Junction turn-lane discipline tracking
      const jBoxIdx = this._findJunctionBox(v.x, v.y, lv, 0.2);
      if (jBoxIdx >= 0) {
        if (st.inJunctionIdx !== jBoxIdx) {
          st.inJunctionIdx = jBoxIdx;
          if (st.approachInfo && st.approachInfo.junctionIdx === jBoxIdx) {
            st.pendingTurnInfo = st.approachInfo;
          } else {
            st.pendingTurnInfo = null;
          }
          st.approachInfo = null;
          this._resetSegment(st);
        }
      } else {
        if (st.inJunctionIdx >= 0) {
          const j = this.junctions[st.inJunctionIdx];
          if (st.pendingTurnInfo && j && j.legs) {
            const outLegIdx = this._findExitedLeg(j, v);
            if (outLegIdx >= 0 && outLegIdx !== st.pendingTurnInfo.inLegIdx) {
              const inLeg = j.legs[st.pendingTurnInfo.inLegIdx];
              const outLeg = j.legs[outLegIdx];
              const turnType = classifyTurnType(inLeg, outLeg);
              this.totalJunctionTurns++;
              if (st.pendingTurnInfo.lpd >= 2) {
                const allowed = getAllowedLanesForTurn(j, st.pendingTurnInfo.inLegIdx, turnType);
                if (!allowed.includes(st.pendingTurnInfo.entryLaneIdx)) {
                  this.wrongTurnLaneEntries++;
                  if (this.wrongTurnLaneDetails.length < 40) {
                    this.wrongTurnLaneDetails.push({
                      id,
                      t: nowT,
                      junctionIdx: st.pendingTurnInfo.junctionIdx,
                      inLegIdx: st.pendingTurnInfo.inLegIdx,
                      outLegIdx,
                      turnType,
                      entryLaneIdx: st.pendingTurnInfo.entryLaneIdx,
                      allowed,
                    });
                  }
                }
              }
              st.pendingTurnInfo = null;
              st.inJunctionIdx = -1;
            } else if (Math.hypot(v.x - j.x, v.y - j.y) > (j.boxRadius || 10) + 12) {
              st.pendingTurnInfo = null;
              st.inJunctionIdx = -1;
            }
          } else {
            st.inJunctionIdx = -1;
          }
        }
        const app = this._findApproachInfo(v, lv);
        if (app) st.approachInfo = app;
      }

      // 4. Lane weaving & straddle oscillation on multi-lane continuous segments
      if (teleported || jBoxIdx >= 0) {
        this._resetSegment(st);
      } else if (this.costmap && typeof this.costmap.sampleLaneInfo === 'function') {
        this.costmap.sampleLaneInfo(v.x, v.y, v.theta, laneInfo, undefined, undefined, lv);
        const speed = Math.abs(v.v);
        if (!laneInfo.onRoad || laneInfo.laneCount < 2 || speed <= 0.8) {
          if (!laneInfo.onRoad || laneInfo.laneCount < 2) {
            this._resetSegment(st);
          }
        } else {
          // Check continuous road direction (< 25 deg)
          if (st.segDirX === 0 && st.segDirY === 0) {
            st.segDirX = laneInfo.dirX;
            st.segDirY = laneInfo.dirY;
            st.segDist = 0;
          } else {
            const dot = st.segDirX * laneInfo.dirX + st.segDirY * laneInfo.dirY;
            if (dot < DIR_RESET_COS) {
              this._resetSegment(st);
              st.segDirX = laneInfo.dirX;
              st.segDirY = laneInfo.dirY;
            } else {
              st.segDist += stepDist;
            }
          }

          const curIdx = clamp(laneInfo.laneIndex, 0, laneInfo.laneCount - 1);
          const lw = laneInfo.laneWidth || 3.5;

          // Straddle oscillation detection (near adjacent lane divider within 0.85m)
          let nearDiv = -1;
          let nearDivSigned = 0;
          for (let k = 1; k < laneInfo.laneCount; k++) {
            const divOff = laneInfo.isOneWay
              ? -laneInfo.halfWidth + k * lw
              : laneInfo.desiredSign * k * lw;
            const dSigned = laneInfo.signedOff - divOff;
            if (Math.abs(dSigned) < 0.85) {
              nearDiv = k;
              nearDivSigned = dSigned;
              break;
            }
          }
          if (nearDiv >= 0 && !blockageAhead) {
            const divKey = `${lv}:${laneInfo.desiredSign}:${nearDiv}`;
            const side = nearDivSigned >= 0 ? 1 : -1;
            if (st.straddleDivKey !== divKey) {
              st.straddleDivKey = divKey;
              st.straddleSide = side;
              st.straddleFlips.length = 0;
            } else if (Math.abs(nearDivSigned) > 0.08 && side !== st.straddleSide) {
              st.straddleSide = side;
              st.straddleFlips.push(nowT);
              while (st.straddleFlips.length > 0 && nowT - st.straddleFlips[0] > STRADDLE_WINDOW_SEC) {
                st.straddleFlips.shift();
              }
              if (st.straddleFlips.length >= 2 && nowT >= st.straddleCooldownUntil) {
                this.straddleOscillations++;
                st.straddleCooldownUntil = nowT + STRADDLE_WINDOW_SEC;
                st.straddleFlips.length = 0;
              }
            }
          } else if (Math.abs(laneInfo.laneErr) < lw * 0.25) {
            st.straddleFlips.length = 0;
            st.straddleDivKey = '';
          }

          // Anti-jitter lane confirmation
          if (st.confirmedLaneIdx < 0) {
            if (Math.abs(laneInfo.laneErr) < lw * 0.35) {
              st.confirmedLaneIdx = curIdx;
              st.pendingLaneIdx = -1;
              st.settleSec = 0;
            }
          } else if (curIdx === st.confirmedLaneIdx) {
            st.pendingLaneIdx = -1;
            st.settleSec = 0;
          } else if (Math.abs(laneInfo.laneErr) < lw * 0.35) {
            if (st.pendingLaneIdx !== curIdx) {
              st.pendingLaneIdx = curIdx;
              st.settleSec = dt;
            } else {
              st.settleSec += dt;
            }
            if (st.settleSec >= SETTLE_SEC) {
              const fromIdx = st.confirmedLaneIdx;
              const toIdx = curIdx;
              const dirTarget = directive ? directive.targetLaneIdx : -1;
              const movingTowardTarget =
                dirState === 'COMMITTED' &&
                dirTarget >= 0 &&
                Math.abs(toIdx - dirTarget) < Math.abs(fromIdx - dirTarget);
              let reason = movingTowardTarget && dirReason && dirReason !== 'keep'
                ? dirReason
                : dirState === 'PREPARE' && dirReason && dirReason !== 'keep' && dirTarget === toIdx
                  ? dirReason
                  : st.lastDirectiveReason && st.lastDirectiveReason !== 'keep' && st.lastDirectiveState === 'COMMITTED' && Math.abs(toIdx - fromIdx) === 1 && dirState === 'KEEP'
                    ? st.lastDirectiveReason
                    : 'keep(mppi_drift)';
              if (blockageAhead && reason === 'keep(mppi_drift)') reason = 'blockage';

              const change = {
                t: nowT,
                fromIdx,
                toIdx,
                dir: toIdx > fromIdx ? 1 : -1,
                dist: st.segDist,
                reason,
                blockageAhead,
              };
              this.totalLaneChanges++;

              // Ping-pong weaving: A -> B -> A within 8.0s or 65m (non-blockage)
              if (st.segChanges.length > 0) {
                const prev = st.segChanges[st.segChanges.length - 1];
                const isPingPong = prev.fromIdx === change.toIdx && prev.toIdx === change.fromIdx;
                const inWindow =
                  change.t - prev.t <= WEAVE_WINDOW_SEC || change.dist - prev.dist <= WEAVE_WINDOW_DIST;
                if (isPingPong && inWindow && change.reason !== 'blockage' && !change.blockageAhead) {
                  this.weavingEvents++;
                  const attrKey = `${prev.reason} -> ${change.reason}`;
                  this.weavingByReason[attrKey] = (this.weavingByReason[attrKey] || 0) + 1;
                  if (this.weavingDetails.length < 40) {
                    this.weavingDetails.push({ id, t: nowT, key: attrKey, fromIdx: prev.fromIdx, midIdx: prev.toIdx, toIdx: change.toIdx });
                  }
                }
              }

              st.segChanges.push(change);
              // Keep only changes within severe window (12s)
              while (st.segChanges.length > 0 && nowT - st.segChanges[0].t > SEVERE_WINDOW_SEC) {
                st.segChanges.shift();
              }
              let nonBlockCount = 0;
              for (let k = 0; k < st.segChanges.length; k++) {
                if (st.segChanges[k].reason !== 'blockage' && !st.segChanges[k].blockageAhead) {
                  nonBlockCount++;
                }
              }
              if (nonBlockCount >= 3 && nowT >= st.severeCooldownUntil) {
                this.severeWeavingEvents++;
                st.severeCooldownUntil = nowT + SEVERE_WINDOW_SEC;
              }

              st.confirmedLaneIdx = curIdx;
              st.pendingLaneIdx = -1;
              st.settleSec = 0;
              st.lastDirectiveReason = 'keep';
              st.lastDirectiveState = 'KEEP';
            }
          } else {
            st.settleSec = 0;
          }
        }
      }

      st.prevX = v.x;
      st.prevY = v.y;
      st.prevLevel = lv;
    }
  }

  getSummary() {
    const agentMinutes = this.agentSec / 60;
    const weavingRate = this.totalLaneChanges > 0 ? this.weavingEvents / this.totalLaneChanges : 0;
    const weavingPerAgentMin = agentMinutes > 1e-6 ? this.weavingEvents / agentMinutes : 0;
    const wrongTurnLanePct =
      this.totalJunctionTurns > 0 ? (this.wrongTurnLaneEntries / this.totalJunctionTurns) * 100 : 0;
    const disciplinePenalty =
      this.weavingEvents * 25 +
      this.severeWeavingEvents * 60 +
      this.straddleOscillations * 15 +
      this.solidWhiteCrossings * 20 +
      this.goreZoneIntrusions * 30 +
      this.wrongTurnLaneEntries * 25;

    return {
      totalLaneChanges: this.totalLaneChanges,
      weavingEvents: this.weavingEvents,
      severeWeavingEvents: this.severeWeavingEvents,
      straddleOscillations: this.straddleOscillations,
      weavingRate,
      weavingPerAgentMin,
      weavingByReason: { ...this.weavingByReason },
      solidWhiteCrossings: this.solidWhiteCrossings,
      solidYellowCrossings: this.solidYellowCrossings,
      goreZoneIntrusions: this.goreZoneIntrusions,
      goreZoneTimeSec: this.goreZoneTimeSec,
      totalJunctionTurns: this.totalJunctionTurns,
      wrongTurnLaneEntries: this.wrongTurnLaneEntries,
      wrongTurnLanePct,
      agentMinutes,
      disciplinePenalty,
    };
  }
}
