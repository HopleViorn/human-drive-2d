import test, { describe } from 'node:test';
import assert from 'node:assert/strict';
import { SimulationWorld } from '../src/sim/world.js';
import { ParallelSimulationWorld } from '../src/parallel/parallelWorld.js';
import { Vehicle } from '../src/sim/vehicle.js';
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
  // 3. Short 1.0s Hybrid A* recovery trigger (car) -> must be listed in recoveryEvents & counted as stuck
  // 4. Red light stop, goal hold, ped yield, stalled car -> must NOT be flagged
  let t = 0;
  const dt = 0.2;
  for (let i = 0; i < 46; i++) {
    t += dt;
    const osc = Math.sin(i * 0.6) * 0.8;
    const agents = [
      makeAgent('semi-1', 50, 10, { v: 0, vehicleType: 'semi_truck', mode: 'MPPI 巡航' }),
      makeAgent('bus-osc', 100 + osc, 50, { v: 1.5, vehicleType: 'bus', mode: 'Hybrid A* 脱困' }),
      ...(i >= 10 && i < 15
        ? [{ ...makeAgent('short-rec', 120 + i * 0.5, 50, { v: 1.2, vehicleType: 'car', mode: 'Hybrid A* 脱困' }), hybridTriggers: 1 }]
        : [makeAgent('short-rec', 120 + i * 0.5, 50, { v: 4.0, vehicleType: 'car', mode: 'MPPI 巡航' })]),
      makeAgent('red-car', 20, 50, { waitingAtRedLight: true, mode: '红灯等待' }),
      makeAgent('goal-car', 140, 50, { mode: '到达目标' }),
      makeAgent('ped-car', 160, 50, { yieldReason: 'pedestrian_yield', mode: '礼让行人' }),
      makeAgent('stall-car', 180, 50, { isStalled: true }),
    ];
    mon.sample(agents, dt, t);
  }

  const sum = mon.getSummary({ stuckThresholdSec: 8.0 });
  assert.equal(sum.stuckVehicleCount, 3, `Expected 3 stuck vehicles (semi-1, bus-osc, short-rec), got ${JSON.stringify(sum)}`);
  assert.equal(sum.activeStuckAtEnd, 2);
  assert.equal(sum.recoveryCount, 2, `Expected 2 Hybrid A* recovery triggers (bus-osc, short-rec), got ${sum.recoveryCount}`);
  assert.ok(sum.recoveryEvents.some((e) => e.id === 'short-rec'), 'Expected short-rec in recoveryEvents');
  assert.equal(sum.stuckByVehicleType.semi_truck, 1);
  assert.equal(sum.stuckByVehicleType.bus, 1);
  assert.equal(sum.stuckByVehicleType.car, 1);
  assert.equal(sum.stuckByZone.ramp, 1);
  assert.equal(sum.stuckByZone.road, 2);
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

describe('Multi-scenario mixed-fleet general stuck-detection gate', { concurrency: true }, () => {
  for (const cfg of [
    { id: 'hierarchical_city', n: 20, sec: 35 },
    { id: 'metropolis_ring', n: 40, sec: 40 },
  ]) {
    test(`mixed-fleet stuck-detection gate: ${cfg.id} (${cfg.n} cars, ${cfg.sec}s)`, async () => {
      const w = await ParallelSimulationWorld.create({
        scenarioId: cfg.id,
        agentCount: cfg.n,
        pedestrianCount: 0,
        workerCount: 4,
        useSharedBuffer: true,
        presetId: 'balanced',
        mixedFleetEnabled: true,
        seed: 2026,
        exportAllPlans: false,
        exportInspectedOverlay: false,
      });
      try {
        w.setTrafficLightsEnabled(true);
        const mon = new StuckVehicleMonitor(w.scenario, w.costmap, { stuckThresholdSec: 10.0 });
        const steps = cfg.sec * 60;
        for (let i = 0; i < steps; i++) {
          await w.step();
          if (i % 12 === 11) mon.sample(w.getAllAgents(), 0.2, w.simTime);
        }
        const sum = mon.getSummary({ stuckThresholdSec: 10.0 });
        console.log(`[StuckCheck ${cfg.id}]`, JSON.stringify({
          stuck: sum.stuckVehicleCount,
          recoveries: sum.recoveryCount,
          hardStuck: sum.hardStuckCount,
          activeEnd: sum.activeStuckAtEnd,
          worstSec: Number(sum.worstStuckSec.toFixed(1)),
          byType: sum.stuckByVehicleType,
          byZone: sum.stuckByZone,
          events: sum.stuckEvents.slice(0, 6),
          recoveryEvents: sum.recoveryEvents,
        }));
        assert.equal(sum.stuckVehicleCount, 0, `${cfg.id}: stuck vehicles detected ${JSON.stringify(sum.stuckEvents)}`);
        assert.equal(sum.activeStuckAtEnd, 0, `${cfg.id}: vehicles still stuck at end`);
      } finally {
        await w.destroy();
      }
    });
  }
});

test('semi_truck navigates metropolis_ring L1 SE outer-lane curve smoothly without stalling or wall contact', () => {
  const w = new SimulationWorld({
    scenarioId: 'metropolis_ring',
    agentCount: 1,
    pedestrianCount: 0,
    egoVehicleType: 'semi_truck',
    autoRotateGoal: false,
    seed: 2026,
  });
  w.setTrafficLightsEnabled(false);
  // Approach from x=700 on L1 SE outer lane so the articulated trailer enters the curve naturally through (738.9, 495.6)
  Object.assign(w.ego, {
    x: 700,
    y: 495.6,
    level: 1,
    z: 1,
    theta: 0,
    v: 7.0,
    delta: 0,
    trailerTheta: 0,
  });
  w.setGoal(783.6, 400, 8.0, 1);

  const mon = w.createStuckMonitor({ stuckThresholdSec: 4.0 });
  for (let i = 0; i < 20 * 60; i++) {
    w.step();
    if (i % 12 === 11) mon.sample(w.getAllAgents(), 0.2, w.simTime);
    if (w.stats.goalReached) break;
  }
  const sum = mon.getSummary({ stuckThresholdSec: 4.0 });
  const moved = Math.hypot(w.ego.x - 700, w.ego.y - 495.6);
  assert.ok(moved > 25, `Expected semi_truck to advance > 25m past SE curve, moved ${moved.toFixed(1)}m to (${w.ego.x.toFixed(1)}, ${w.ego.y.toFixed(1)})`);
  assert.equal(w.stats.wallContacts, 0, `Expected 0 wall contacts on L1 SE curve, got ${w.stats.wallContacts}`);
  assert.ok(sum.worstStuckSec < 4.0, `Expected worstStuckSec < 4.0s, got ${sum.worstStuckSec.toFixed(2)}s`);
});

test('Vehicle waiting behind a multi-car red-light queue on a curve does not trigger Hybrid A* recovery', () => {
  const w = new SimulationWorld({
    scenarioId: 'metropolis_ring',
    agentCount: 1,
    pedestrianCount: 0,
    presetId: 'balanced',
    autoRotateGoal: false,
    seed: 2026,
  });
  w.stalledCars = [];
  w.setTrafficLightsEnabled(true);
  const light = w.trafficLights.lights.find((l) => l.label === '北中主干');
  assert.ok(light, 'Expected 北中主干 signal in metropolis_ring');
  const app = light.approaches.find((a) => a.nx > 0.5 && Math.abs(a.ny) < 0.1);
  assert.ok(app, 'Expected EB approach on 北中主干');

  // Place 5 stopped queue cars ahead along a gently curving arc behind the red stop line,
  // putting ego ~41m back so it relies on multi-hop queue detection rather than its own stop line.
  const queueCars = [];
  const spacing = 7.5;
  for (let k = 0; k < 5; k++) {
    const t = k / 5;
    const x = app.x - 3.5 - k * spacing;
    const y = app.y + 0.5 * t * t;
    const theta = -0.04 * (k + 1);
    queueCars.push(new Vehicle({
      id: `q-lead-${k}`,
      x,
      y,
      theta,
      v: 0,
      level: 0,
      z: 0,
      vehicleType: 'car',
    }));
  }
  const ego = w.ego;
  Object.assign(ego, {
    x: app.x - 3.5 - 5 * spacing,
    y: app.y + 0.5,
    theta: -0.04 * 5,
    v: 0,
    delta: 0,
    level: 0,
    z: 0,
  });
  w.setGoal(light.x + 80, app.y, 6.0, 0);

  const ctrl = w.egoController;
  const allVehicles = [ego, ...queueCars];
  // Northbound/southbound green window on 北中主干 keeps EB straight red across t = 2..12s.
  const planDt = 0.1;
  let t = 2.0;
  for (let i = 0; i < 100; i++) {
    t += planDt;
    ctrl.planStep(t, planDt, w.costmap, allVehicles, [], {
      trafficLights: w.trafficLights,
      perceivedPedestrians: [],
    });
    assert.equal(
      ctrl.hybridTriggers,
      0,
      `Hybrid A* must not trigger while waiting behind 5-car red-light queue (step ${i}, t=${t.toFixed(1)}s)`
    );
  }
  assert.equal(
    Boolean(ctrl.waitingAtRedLight || ctrl.waitingInQueue),
    true,
    `Expected waitingAtRedLight or waitingInQueue to be true behind red-light queue (waitingAtRedLight=${ctrl.waitingAtRedLight}, waitingInQueue=${ctrl.waitingInQueue})`
  );
});

test('StuckVehicleMonitor hard-stuck check catches stationary non-waiting vehicle while exempting legal waits', () => {
  const mon = new StuckVehicleMonitor(
    { junctions: [] },
    makeMockCostMap(),
    { stuckThresholdSec: 10.0, hardStuckThresholdSec: 5.0 }
  );
  let t = 0;
  const dt = 0.2;
  for (let i = 0; i < 28; i++) {
    t += dt; // total 5.6s
    const agents = [
      makeAgent('cruise-stall', 60, 50, { v: 0, mode: 'MPPI 巡航' }),
      makeAgent('red-wait', 80, 50, { v: 0, waitingAtRedLight: true, mode: '红灯等待' }),
      makeAgent('queue-wait', 100, 50, { v: 0, mode: '排队等待' }),
      makeAgent('ped-wait', 120, 50, { v: 0, yieldReason: 'pedestrian_yield', mode: '礼让行人' }),
      makeAgent('goal-wait', 140, 50, { v: 0, mode: '到达目标' }),
    ];
    mon.sample(agents, dt, t);
  }
  const sum = mon.getSummary();
  assert.equal(sum.hardStuckCount, 1, `Expected 1 hard stuck vehicle, got ${JSON.stringify(sum)}`);
  assert.equal(sum.stuckVehicleCount, 1);
  assert.equal(sum.hardStuckEvents[0].id, 'cruise-stall');
  assert.equal(sum.stuckEvents[0].reason, 'hard_stuck');
  assert.equal(sum.activeStuckAtEnd, 1);
});
