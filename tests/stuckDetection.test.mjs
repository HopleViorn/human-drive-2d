import test from 'node:test';
import assert from 'node:assert/strict';
import { SimulationWorld } from '../src/sim/world.js';
import { StuckVehicleMonitor } from '../src/sim/stuckMetrics.js';
import { ROAD_CLASS } from '../src/core/presets.js';

function makeMockCostMap(rampBox = null) {
  return {
    cellSize: 1,
    gridW: 200,
    gridH: 200,
    idx(gx, gy) {
      return gy * 200 + gx;
    },
    sampleRoadClass(x, y) {
      if (rampBox && x >= rampBox.x1 && x <= rampBox.x2 && y >= rampBox.y1 && y <= rampBox.y2) {
        return ROAD_CLASS.RAMP;
      }
      return ROAD_CLASS.ARTERIAL;
    },
  };
}

function makeAgent(id, x, y, opts = {}) {
  return {
    vehicle: {
      id,
      x,
      y,
      theta: opts.theta || 0,
      v: opts.v || 0,
      level: opts.level || 0,
      vehicleType: opts.vehicleType || 'car',
      isStalled: Boolean(opts.isStalled),
    },
    waitingAtRedLight: Boolean(opts.waitingAtRedLight),
    mode: opts.mode || 'MPPI 巡航',
    lastRuleCtx: opts.yieldReason ? { yieldReason: opts.yieldReason } : null,
  };
}

test('StuckVehicleMonitor catches dead stops and oscillation traps while exempting legal stops', () => {
  const mon = new StuckVehicleMonitor(
    { junctions: [] },
    makeMockCostMap({ x1: 40, x2: 60, y1: 0, y2: 20 }),
    { stuckThresholdSec: 8.0 }
  );

  // 1. Dead stop on ramp (semi_truck) for 9s -> must be flagged
  // 2. Forward/reverse oscillation ±0.8m (bus) for 9s -> must be flagged
  // 3. Red light stop, goal hold, ped yield, stalled car -> must NOT be flagged
  let t = 0;
  const dt = 0.2;
  for (let i = 0; i < 46; i++) {
    t += dt;
    const osc = Math.sin(i * 0.6) * 0.8;
    const agents = [
      makeAgent('semi-1', 50, 10, { v: 0, vehicleType: 'semi_truck', mode: 'MPPI 巡航' }),
      makeAgent('bus-osc', 100 + osc, 50, { v: 1.5, vehicleType: 'bus', mode: 'Hybrid A* 脱困' }),
      makeAgent('red-car', 20, 50, { waitingAtRedLight: true, mode: '红灯排队' }),
      makeAgent('goal-car', 140, 50, { mode: '到达目标' }),
      makeAgent('ped-car', 160, 50, { yieldReason: 'pedestrian_yield', mode: '礼让行人' }),
      makeAgent('stall-car', 180, 50, { isStalled: true }),
    ];
    mon.sample(agents, dt, t);
  }

  const sum = mon.getSummary({ stuckThresholdSec: 8.0 });
  assert.equal(sum.stuckVehicleCount, 2, `Expected 2 stuck vehicles (semi-1, bus-osc), got ${JSON.stringify(sum)}`);
  assert.equal(sum.activeStuckAtEnd, 2);
  assert.equal(sum.stuckByVehicleType.semi_truck, 1);
  assert.equal(sum.stuckByVehicleType.bus, 1);
  assert.equal(sum.stuckByZone.ramp, 1);
  assert.equal(sum.stuckByZone.road, 1);
  assert.ok(sum.worstStuckSec >= 8.0);
});

test('Heavy vehicles descend diamond and cloverleaf off-ramps cleanly without stalling or hitting walls', () => {
  const cases = [
    { scen: 'metropolis_ring', type: 'bus', start: { x: 635, y: 144.4, theta: Math.PI, level: 1 }, goal: { x: 480 + 12.25, y: 78, level: 0 }, label: 'ring bus n-wb-off -> V_MID NB' },
    { scen: 'metropolis_ring', type: 'articulated_bus', start: { x: 635, y: 144.4, theta: Math.PI, level: 1 }, goal: { x: 480 + 12.25, y: 78, level: 0 }, label: 'ring artbus n-wb-off -> V_MID NB' },
    { scen: 'metropolis_ring', type: 'semi_truck', start: { x: 635, y: 144.4, theta: Math.PI, level: 1 }, goal: { x: 480 + 12.25, y: 78, level: 0 }, label: 'ring semi n-wb-off -> V_MID NB' },
    { scen: 'metropolis_ring', type: 'semi_truck', start: { x: 325, y: 166.6, theta: 0, level: 1 }, goal: { x: 480 - 12.25, y: 242, level: 0 }, label: 'ring semi n-eb-off -> V_MID SB' },
    { scen: 'metropolis_ring', type: 'semi_truck', start: { x: 783.6, y: 335, theta: -Math.PI / 2, level: 1 }, goal: { x: 640, y: 307.75, level: 0 }, label: 'ring semi e-ne-loop' },
    { scen: 'metropolis_ring', type: 'bus', start: { x: 783.6, y: 335, theta: -Math.PI / 2, level: 1 }, goal: { x: 640, y: 307.75, level: 0 }, label: 'ring bus e-ne-loop' },
    { scen: 'metropolis_ring', type: 'semi_truck', start: { x: 783.6, y: 440, theta: -Math.PI / 2, level: 1 }, goal: { x: 895, y: 332.25, level: 0 }, label: 'ring semi e-se-outer' },
    { scen: 'metropolis_ring', type: 'semi_truck', start: { x: 761.4, y: 185, theta: Math.PI / 2, level: 1 }, goal: { x: 640, y: 307.75, level: 0 }, label: 'ring semi e-nw-outer' },
    { scen: 'cloverleaf_interchange', type: 'semi_truck', start: null, goal: null, label: 'cloverleaf default semi' },
  ];

  for (const c of cases) {
    const w = new SimulationWorld({
      scenarioId: c.scen,
      agentCount: 1,
      pedestrianCount: 0,
      presetId: 'balanced',
      egoVehicleType: c.type,
      autoRotateGoal: false,
      seed: 2026,
    });
    w.setTrafficLightsEnabled(false);
    if (c.start) {
      Object.assign(w.ego, { x: c.start.x, y: c.start.y, theta: c.start.theta, v: 6.0, level: c.start.level, z: c.start.level });
      w.ego.trailerTheta = c.start.theta;
      w.setGoal(c.goal.x, c.goal.y, 6.5, c.goal.level);
    }
    const mon = w.createStuckMonitor({ stuckThresholdSec: 6.0 });
    const maxSec = c.scen === 'cloverleaf_interchange' ? 50 : 40;
    for (let i = 0; i < maxSec * 60; i++) {
      w.step();
      if (i % 12 === 11) mon.sample(w.getAllAgents(), 0.2, w.simTime);
      if (w.stats.goalReached) break;
    }
    const sum = mon.getSummary({ stuckThresholdSec: 6.0 });
    assert.equal(sum.stuckVehicleCount, 0, `${c.label}: stuck detected ${JSON.stringify(sum.stuckEvents)}`);
    assert.ok(sum.worstStuckSec < 6.0, `${c.label}: worstStuckSec=${sum.worstStuckSec.toFixed(1)}s`);
    assert.equal(w.stats.wallContacts, 0, `${c.label}: wallContacts=${w.stats.wallContacts} pos=(${w.ego.x.toFixed(1)},${w.ego.y.toFixed(1)},L${w.ego.level})`);
    assert.equal(w.stats.allAgentCollisions, 0, `${c.label}: allAgentCollisions=${w.stats.allAgentCollisions}`);
    assert.equal(w.stats.goalReached, true, `${c.label}: goal not reached in ${maxSec}s, ended at (${w.ego.x.toFixed(1)},${w.ego.y.toFixed(1)},L${w.ego.level})`);
  }
});

test('Multi-scenario mixed-fleet general stuck-detection gate', () => {
  for (const cfg of [
    { id: 'urban_grid', n: 16, sec: 35 },
    { id: 'hierarchical_city', n: 20, sec: 35 },
    { id: 'metropolis_ring', n: 40, sec: 40 },
  ]) {
    const w = new SimulationWorld({
      scenarioId: cfg.id,
      agentCount: cfg.n,
      pedestrianCount: 0,
      presetId: 'balanced',
      mixedFleetEnabled: true,
      seed: 2026,
    });
    w.setTrafficLightsEnabled(true);
    const mon = w.createStuckMonitor({ stuckThresholdSec: 10.0 });
    const steps = cfg.sec * 60;
    for (let i = 0; i < steps; i++) {
      w.step();
      if (i % 12 === 11) mon.sample(w.getAllAgents(), 0.2, w.simTime);
    }
    const sum = mon.getSummary({ stuckThresholdSec: 10.0 });
    console.log(`[StuckCheck ${cfg.id}]`, JSON.stringify({
      stuck: sum.stuckVehicleCount,
      activeEnd: sum.activeStuckAtEnd,
      worstSec: Number(sum.worstStuckSec.toFixed(1)),
      byType: sum.stuckByVehicleType,
      byZone: sum.stuckByZone,
      events: sum.stuckEvents.slice(0, 6),
    }));
    assert.equal(sum.stuckVehicleCount, 0, `${cfg.id}: stuck vehicles detected ${JSON.stringify(sum.stuckEvents)}`);
    assert.equal(sum.activeStuckAtEnd, 0, `${cfg.id}: vehicles still stuck at end`);
  }
});
