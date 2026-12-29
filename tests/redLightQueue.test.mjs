import test from 'node:test';
import assert from 'node:assert/strict';

import { vehicleStopLineBuffer } from '../src/core/presets.js';
import { createScenario } from '../src/map/scenarios.js';
import { CostMap, getLaneCenterOffset } from '../src/map/costmap.js';
import { TrafficLightManager } from '../src/sim/trafficLights.js';
import { Vehicle } from '../src/sim/vehicle.js';
import { AgentController } from '../src/ai/agentController.js';
import { SimulationWorld } from '../src/sim/world.js';
import { ParallelSimulationWorld } from '../src/parallel/parallelWorld.js';
import { getLegLaneTurns } from '../src/map/junctionGuides.js';

function makeAgent(id, x, y, theta, v, gx, gy, costmap, opts = {}) {
  const veh = new Vehicle({
    id,
    x,
    y,
    theta,
    v,
    level: opts.level || 0,
    z: opts.level || 0,
    vehicleType: opts.vehicleType || 'car',
  });
  return new AgentController({
    vehicle: veh,
    isEgo: Boolean(opts.isEgo),
    presetId: opts.presetId || 'balanced',
    costmap,
    goal: { x: gx, y: gy, radius: 5.2, level: opts.level || 0 },
    seed: opts.seed || 2026,
    driverParams: opts.driverParams || undefined,
  });
}

function findRedTime(tlm, light, axis, turn = 'straight') {
  const cycleSec = tlm.getLightState(light, 0).cycleSec;
  for (let t = 0; t < cycleSec; t += 0.25) {
    const st = tlm.getLightState(light, t);
    const dir = axis === 'ew' ? st.ewDir : st.nsDir;
    if (dir && dir[turn] === 'red') return t + 0.15;
  }
  return 0;
}

function findLeftRedStraightGreenTime(tlm, light, axis) {
  const cycleSec = tlm.getLightState(light, 0).cycleSec;
  for (let t = 0; t < cycleSec; t += 0.25) {
    const st = tlm.getLightState(light, t);
    const dir = axis === 'ew' ? st.ewDir : st.nsDir;
    if (dir && dir.left === 'red' && dir.straight === 'green') return t + 0.15;
  }
  return -1;
}

/**
 * Monitors signalized approaches during red phases for prolonged empty gaps
 * between the stop line and the first waiting non-merging car.
 */
class RedLightQueueMonitor {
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
          // Reset gap timers when phase is not red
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
          // Only audit lanes whose primary movement is currently red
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
          // Exempt vehicles actively signaling / cutting into another turn lane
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

    // Also count vehicles just entering junction boxes from a wrong turn lane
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

test('1. Waiting state splits 红灯等待 (1st car at stop line) vs 排队等待 (tight follower) and exits when fill-in gap opens', () => {
  const scenario = createScenario('metropolis_ring');
  const costmap = new CostMap(scenario);
  const tlm = new TrafficLightManager(scenario);
  const light = scenario.trafficLights.find((l) => l.ewLanesPerDir >= 2 && l.nsLanesPerDir >= 2);
  assert.ok(light, 'Expected a signalized junction');
  const eastApp = light.approaches.find((a) => a.axis === 'ew' && a.nx > 0.9);
  const redT = findRedTime(tlm, light, 'ew', 'straight');
  const stopX = eastApp.x;
  const laneY = eastApp.y - eastApp.halfWidth + (eastApp.halfWidth * 2) / light.ewLanesPerDir * 1.5;
  const goalX = light.x + 100;

  // Car 1 right at stop line, Car 2 tightly queued behind, Car 3 far back with big fill-in gap
  const c1 = makeAgent('c1', stopX - 2.6, laneY, 0, 0.0, goalX, laneY, costmap, { isEgo: true, seed: 11 });
  const c2 = makeAgent('c2', stopX - 9.2, laneY, 0, 0.0, goalX, laneY, costmap, { seed: 22 });
  const c3 = makeAgent('c3', stopX - 26.5, laneY, 0, 0.0, goalX, laneY, costmap, { seed: 33 });
  const agents = [c1, c2, c3];
  const vehicles = agents.map((a) => a.vehicle);

  for (let k = 0; k < 5; k++) {
    const t = redT + k * 0.1;
    for (const a of agents) a.planStep(t, 0.1, costmap, vehicles, [], { trafficLights: tlm });
  }

  assert.equal(c1.waitingAtRedLight, true, '1st car at red stop line must be waitingAtRedLight');
  assert.equal(c1.queuedBehindRedLight, false, '1st car must not be queuedBehindRedLight');
  assert.equal(c1.mode, '红灯等待');

  assert.equal(c2.waitingAtRedLight, false, '2nd car must NOT be waitingAtRedLight');
  assert.equal(c2.queuedBehindRedLight, true, '2nd car tightly behind red car must be queuedBehindRedLight');
  assert.equal(c2.waitingInQueue, true);
  assert.equal(c2.mode, '排队等待');

  assert.equal(c3.waitingAtRedLight, false, '3rd car with large gap ahead must NOT be waitingAtRedLight');
  assert.equal(c3.queuedBehindRedLight, false, '3rd car with >5m forward fill-in gap must NOT be queuedBehindRedLight');
  assert.equal(c3.waitingInQueue, false, '3rd car must exit waiting state to fill the gap ahead');

  // Now simulate 1st car clearing out: 2nd car has open space ahead -> exits 排队等待 immediately
  c1.vehicle.x = light.x + 25;
  c1.vehicle.v = 6.0;
  for (let k = 0; k < 3; k++) {
    c2.planStep(redT + 0.5 + k * 0.1, 0.1, costmap, vehicles, [], { trafficLights: tlm });
  }
  assert.equal(c2.queuedBehindRedLight, false, 'Once leader clears, 2nd car must exit queuedBehindRedLight');
  assert.equal(c2.waitingInQueue, false, 'Once leader clears, 2nd car must exit waitingInQueue to advance');
});

test('2. Front-row vehicles (car, bus, semi_truck) pull up close to red stop line without leaving a 10m empty gap', () => {
  const scenario = createScenario('metropolis_ring');
  const light = scenario.trafficLights.find((l) => (l.nsLanesPerDir || 0) === 3);
  assert.ok(light, 'Expected a 6-lane signalized junction');
  const app = light.approaches.find((a) => a.axis === 'ns' && a.ny < -0.5);
  assert.ok(app, 'Expected NB approach');
  const tlm = new TrafficLightManager(scenario);
  const redT = findRedTime(tlm, light, 'ns', 'straight');
  const laneW = (app.halfWidth * 2) / 3;
  const xMid = app.x; // straight lane 1

  for (const vType of ['car', 'bus', 'semi_truck']) {
    const w = new SimulationWorld({
      scenarioId: 'metropolis_ring',
      agentCount: 1,
      pedestrianCount: 0,
      egoVehicleType: vType,
      autoRotateGoal: false,
      seed: 2026,
    });
    w.stalledCars = [];
    w.setTrafficLightsEnabled(true);
    w.simTime = redT;
    Object.assign(w.ego, {
      x: xMid,
      y: app.y + 28.0,
      theta: -Math.PI / 2,
      trailerTheta: -Math.PI / 2,
      v: 5.5,
      delta: 0,
      level: 0,
      z: 0,
    });
    w.setGoal(light.x, light.y - 80, 5.2, 0);

    for (let i = 0; i < 6 * 60; i++) {
      w.step();
      // Keep light red for this check if cycle flips early
      if (w.trafficLights.getLightState(light, w.simTime).nsDir.straight !== 'red') {
        w.simTime = redT;
      }
    }

    const s0 = (w.ego.x - app.x) * app.nx + (w.ego.y - app.y) * app.ny;
    const stopBuf = vehicleStopLineBuffer(w.ego);
    const gapToStopBuf = -stopBuf - s0;
    assert.ok(s0 <= 0.35, `${vType}: must not overshoot red stop line (s0=${s0.toFixed(2)})`);
    assert.ok(
      gapToStopBuf <= 3.0,
      `${vType}: stopped too far short of stop line (gap=${gapToStopBuf.toFixed(2)}m, s0=${s0.toFixed(2)}, stopBuf=${stopBuf.toFixed(2)})`
    );
    assert.equal(w.egoController.waitingAtRedLight, true, `${vType}: front car must be in waitingAtRedLight`);
    assert.equal(w.egoController.mode, '红灯等待', `${vType}: mode should be 红灯等待, got ${w.egoController.mode}`);
  }
  void laneW;
});

test('3. Screenshot 1 regression: left-turning bus stopped 17m before red left light merges into empty left lane instead of stalling', () => {
  const scenario = createScenario('metropolis_ring');
  const light = scenario.trafficLights.find((l) => (l.nsLanesPerDir || 0) === 3);
  const app = light.approaches.find((a) => a.axis === 'ns' && a.ny < -0.5);
  const tlm = new TrafficLightManager(scenario);
  const tTest = findLeftRedStraightGreenTime(tlm, light, 'ns');
  assert.ok(tTest >= 0, 'Expected protected-left phase where left=red and straight=green');

  const w = new SimulationWorld({
    scenarioId: 'metropolis_ring',
    agentCount: 1,
    pedestrianCount: 0,
    egoVehicleType: 'bus',
    autoRotateGoal: false,
    seed: 2026,
  });
  w.stalledCars = [];
  w.setTrafficLightsEnabled(true);
  w.simTime = tTest;
  Object.assign(w.ego, {
    x: app.x,
    y: app.y + 17.0,
    theta: -Math.PI / 2,
    v: 0,
    delta: 0,
    level: 0,
    z: 0,
  });
  w.setGoal(light.x - 80, light.y - 3.6, 5.2, 0);

  const laneTmp = {};
  let mergedLeft = false;
  let movedForward = false;
  for (let i = 0; i < 6 * 60; i++) {
    w.step();
    w.costmap.sampleLaneInfo(w.ego.x, w.ego.y, w.ego.theta, laneTmp, undefined, undefined, 0);
    if (laneTmp.onRoad && laneTmp.laneIndex === 0) mergedLeft = true;
    if (w.ego.y < app.y + 14.0) movedForward = true;
    if (mergedLeft && movedForward) break;
  }

  assert.equal(w.stats.allAgentCollisions, 0, 'Merging bus must have 0 collisions');
  assert.ok(
    mergedLeft,
    `Expected left-turning bus to merge into lane 0 instead of stalling in straight lane (ended at x=${w.ego.x.toFixed(1)}, y=${w.ego.y.toFixed(1)}, lane=${laneTmp.laneIndex}, mode=${w.egoController.mode})`
  );
  assert.ok(
    movedForward,
    `Expected merging bus to advance toward stop line (ended at y=${w.ego.y.toFixed(1)}, app.y=${app.y.toFixed(1)})`
  );
});

test('4. Multi-lane sightline-emptiest lane balance and faster-driver cruise overtake', () => {
  const scenario = createScenario('metropolis_ring');
  const costmap = new CostMap(scenario);

  // 4a. Straight junction approach with 2 allowed lanes [1, 2]: car in blocked lane 1 chooses emptier lane 2
  const wBal = new SimulationWorld({
    scenarioId: 'metropolis_ring',
    agentCount: 1,
    pedestrianCount: 0,
    autoRotateGoal: false,
    seed: 2026,
  });
  wBal.setTrafficLightsEnabled(false);
  // H_MID EB (4 lanes/dir, y=320, hw=14.0, long straight segment x=640..896)
  const roadY = 320;
  const hw = 14.0; // 4 lanes * 3.5m
  const lane1Y = roadY + getLaneCenterOffset(1, 1, hw, 4, false);
  const lane2Y = roadY + getLaneCenterOffset(2, 1, hw, 4, false);
  const leadCar = {
    id: 'slow-lead-bal',
    x: 716,
    y: lane1Y,
    theta: 0,
    v: 0.2,
    level: 0,
    length: 4.4,
    width: 1.9,
    observedStationarySec: 0,
  };
  const lc = wBal.egoController.laneChanger;
  lc.reset();
  let balDir = null;
  for (let i = 0; i < 12; i++) {
    balDir = lc.update(
      { ...wBal.ego, x: 700, y: lane1Y, theta: 0, v: 6.5, level: 0 },
      costmap,
      [leadCar],
      {
        dt: 0.1,
        driverParams: wBal.driverParams,
        allowedLaneIndices: [1, 2],
        targetLanePreference: null,
        distToJunctionEntry: 65.0,
      }
    );
  }
  assert.ok(
    balDir && balDir.targetLaneIdx === 2 && (balDir.reason === 'lane_balance' || balDir.reason === 'overtake'),
    `Expected car to shift to emptier allowed lane 2, got ${JSON.stringify(balDir)}`
  );
  void lane2Y;

  // 4b. Faster cruise driver (targetSpeed 10.5) overtakes a 5.5 m/s leader cleanly on multi-lane H_N EB
  const wOv = new SimulationWorld({
    scenarioId: 'metropolis_ring',
    agentCount: 1,
    pedestrianCount: 0,
    autoRotateGoal: false,
    seed: 2026,
  });
  wOv.setTrafficLightsEnabled(false);
  wOv.driverParams.targetSpeed = 10.5;
  wOv.egoController.driverParams.targetSpeed = 10.5;
  const ovLaneY = 46 + 5.4; // lane 1 EB on 6-lane H_N (y=46, hw=10.8, 3 lanes)
  const slowMover = {
    id: 'cruise-slow',
    x: 248,
    y: ovLaneY,
    theta: 0,
    v: 5.5,
    level: 0,
    length: 4.4,
    width: 1.9,
    observedStationarySec: 0,
  };
  const lcOv = wOv.egoController.laneChanger;
  lcOv.reset();
  let ovDir = null;
  for (let i = 0; i < 40; i++) {
    ovDir = lcOv.update(
      { ...wOv.ego, x: 230, y: ovLaneY, theta: 0, v: 6.5, level: 0 },
      costmap,
      [slowMover],
      {
        dt: 0.1,
        driverParams: { ...wOv.driverParams, targetSpeed: 10.5 },
        targetLanePreference: null,
        distToJunctionEntry: 120.0,
      }
    );
    if (ovDir.state === 'COMMITTED') break;
  }
  assert.equal(ovDir.state, 'COMMITTED', `Faster driver (10.5 m/s) should commit overtake past 5.5 m/s leader, got ${JSON.stringify(ovDir)}`);
  assert.equal(ovDir.reason, 'overtake');
});

test('5. metropolis_ring (240 cars + 80 peds) red-light queue audit: no prolonged empty front-of-lane gaps', async () => {
  const world = await ParallelSimulationWorld.create({
    scenarioId: 'metropolis_ring',
    agentCount: 240,
    pedestrianCount: 80,
    workerCount: 4,
    useSharedBuffer: true,
    seed: 2026,
    exportAllPlans: false,
    exportInspectedOverlay: false,
  });
  try {
    world.setTrafficLightsEnabled(true);
    const monitor = new RedLightQueueMonitor(world.scenario, world.trafficLights, world.costmap);
    const durationSec = 40;
    for (let step = 0; step < durationSec * 60; step++) {
      await world.step();
      if (step % 15 === 14) {
        monitor.sample(world.getAllAgents(), 0.25, world.simTime);
      }
    }
    const agents = world.getAllAgents();
    const frontRedCount = agents.filter((a) => a.waitingAtRedLight).length;
    const queuedRedCount = agents.filter((a) => a.queuedBehindRedLight).length;
    console.log('[RedLightAudit]', JSON.stringify({
      active: agents.length,
      frontRedCount,
      queuedRedCount,
      prolongedGaps: monitor.prolongedGaps.length,
      gapDetails: monitor.prolongedGaps.slice(0, 6),
      collisions: world.stats.allAgentCollisions,
    }));
    assert.equal(
      monitor.prolongedGaps.length,
      0,
      `Expected 0 prolonged (>4.5s) empty front-of-lane red-light gaps, got ${JSON.stringify(monitor.prolongedGaps.slice(0, 6))}`
    );
    assert.ok(world.stats.allAgentCollisions <= 6, `Expected <= 6 collisions, got ${world.stats.allAgentCollisions}`);
  } finally {
    await world.destroy();
  }
});

test('6. Left-turning car starting in rightmost lane 2 merges to lane 0 and laneSummary syncs via inspectedOverlay', async () => {
  const scenario = createScenario('metropolis_ring');
  const light = scenario.trafficLights.find((l) => (l.nsLanesPerDir || 0) === 3);
  assert.ok(light, 'Expected a 6-lane signalized junction');
  const app = light.approaches.find((a) => a.axis === 'ns' && a.ny < -0.5);
  assert.ok(app, 'Expected NB approach');
  const jIdx = scenario.junctions.findIndex(
    (j) => (j.level || 0) === 0 && Math.hypot(j.x - light.x, j.y - light.y) < 4.0
  );
  const j = scenario.junctions[jIdx];
  const legIdx = j.legs.findIndex(
    (leg) => Math.abs(-leg.dirX - app.nx) < 0.25 && Math.abs(-leg.dirY - app.ny) < 0.25
  );
  assert.ok(legIdx >= 0, 'Expected matching NB leg');
  const expectedTurns = getLegLaneTurns(j, legIdx);
  assert.equal(expectedTurns[0], 'L', `Expected lane 0 to be L, got ${JSON.stringify(expectedTurns)}`);

  const laneW = (app.halfWidth * 2) / 3;
  const lane2X = app.x + laneW; // rightmost lane (index 2)

  // 6a. Single-thread test: merges from lane 2 -> lane 0 without stalling sideways
  const w = new SimulationWorld({
    scenarioId: 'metropolis_ring',
    agentCount: 1,
    pedestrianCount: 0,
    egoVehicleType: 'car',
    autoRotateGoal: false,
    seed: 2026,
  });
  w.stalledCars = [];
  w.setTrafficLightsEnabled(false);
  Object.assign(w.ego, {
    x: lane2X,
    y: app.y + 85.0,
    theta: -Math.PI / 2,
    v: 6.5,
    delta: 0,
    level: 0,
    z: 0,
  });
  w.setGoal(light.x - 80, light.y - 3.6, 5.2, 0);

  let sawSummary = null;
  let entryLane = -1;
  const laneTmp = {};
  for (let i = 0; i < 16 * 60; i++) {
    w.step();
    const s = w.egoController.lastLaneSummary;
    if (!sawSummary && w.ego.y < 100 && s && s.onRoad && s.laneTurns && s.allowedLanes) {
      sawSummary = s;
    }
    if (entryLane < 0 && w.ego.y <= app.y + 4.0) {
      w.costmap.sampleLaneInfo(w.ego.x, w.ego.y, w.ego.theta, laneTmp, undefined, undefined, 0);
      if (laneTmp.onRoad) entryLane = laneTmp.laneIndex;
      break;
    }
  }
  assert.ok(sawSummary, 'Expected egoController.lastLaneSummary to populate with laneTurns and allowedLanes');
  assert.deepEqual(sawSummary.laneTurns, expectedTurns);
  assert.deepEqual(sawSummary.allowedLanes, [0]);
  assert.equal(
    entryLane,
    0,
    `Expected left-turning car starting in lane 2 to reach stop line in lane 0 (L), got lane ${entryLane}`
  );
  assert.equal(w.stats.allAgentCollisions, 0);

  // 6b. Parallel world inspectedOverlay sync check
  const pw = await ParallelSimulationWorld.create({
    scenarioId: 'metropolis_ring',
    agentCount: 4,
    pedestrianCount: 0,
    workerCount: 2,
    useSharedBuffer: true,
    seed: 2026,
    exportInspectedOverlay: true,
  });
  try {
    for (let i = 0; i < 8; i++) await pw.step();
    const inspected = pw.getInspectedAgent();
    assert.ok(inspected.lastLaneSummary, 'Expected inspected parallel mirror to receive lastLaneSummary');
    assert.equal(typeof inspected.lastLaneSummary.onRoad, 'boolean');
    assert.equal(typeof inspected.lastLaneSummary.currentLane, 'number');
    assert.equal(typeof inspected.lastLaneSummary.laneCount, 'number');
  } finally {
    await pw.destroy();
  }
});

test('7. Single left-turn lane queues stay disciplined without spurious recovery, cut-in, or oncoming borrow', () => {
  // 7a. 8-lane arterial single dedicated left-turn lane (lane 0) with bus + cars across red / straight-green / left-green phases
  const wA = new SimulationWorld({
    scenarioId: 'metropolis_ring',
    agentCount: 1,
    pedestrianCount: 0,
    autoRotateGoal: false,
    seed: 2026,
  });
  wA.stalledCars = [];
  wA.setTrafficLightsEnabled(true);
  const light = wA.scenario.trafficLights.find(
    (l) => (l.ewLanesPerDir || 0) === 4 && l.x > 250 && l.x < 700
  );
  assert.ok(light, 'Expected an interior 8-lane signalized junction');
  const app = light.approaches.find((a) => a.axis === 'ew' && a.nx < -0.5);
  assert.ok(app, 'Expected WB approach');
  let tStart = 0;
  for (let t = 0; t < 30; t += 0.2) {
    const st = wA.trafficLights.getLightState(light, t);
    if (st.ewDir.left === 'red' && st.ewDir.straight === 'green') {
      tStart = t + 0.1;
      break;
    }
  }
  wA.simTime = tStart;
  const roadY = light.y;
  const hw = app.halfWidth * 2;
  const lY = (idx) => roadY + getLaneCenterOffset(idx, -1, hw, 4, false);
  const goalL = { x: light.x - 5.4, y: light.y + 80, radius: 5.2, level: 0 };
  const goalS = { x: light.x - 100, y: lY(1), radius: 5.2, level: 0 };
  const specsA = [
    { id: 'Q1', x: app.x + 5, y: lY(0), v: 0, type: 'car', goal: goalL },
    { id: 'Q2', x: app.x + 12, y: lY(0), v: 0, type: 'car', goal: goalL },
    { id: 'Q3', x: app.x + 19, y: lY(0), v: 0, type: 'car', goal: goalL },
    { id: 'Q4', x: app.x + 28, y: lY(0), v: 0, type: 'bus', goal: goalL },
    { id: 'In1-car', x: app.x + 58, y: lY(1), v: 7.0, type: 'car', goal: goalL },
    { id: 'In2-bus', x: app.x + 76, y: lY(1), v: 6.5, type: 'bus', goal: goalL },
    { id: 'In3-car', x: app.x + 92, y: lY(2), v: 7.5, type: 'car', goal: goalL },
    { id: 'In4-semi', x: app.x + 112, y: lY(1), v: 6.5, type: 'semi_truck', goal: goalL },
    { id: 'S1', x: app.x + 42, y: lY(1), v: 7.0, type: 'car', goal: goalS },
  ];
  const agentsA = specsA.map((sp, i) =>
    makeAgent(sp.id, sp.x, sp.y, Math.PI, sp.v, sp.goal.x, sp.goal.y, wA.costmap, {
      isEgo: i === 0,
      vehicleType: sp.type,
      seed: 300 + i,
    })
  );
  const vehsA = agentsA.map((a) => a.vehicle);
  let blkA = 0;
  let cutInA = 0;
  let hybridA = 0;
  let wrongSideA = 0;
  let borrowA = 0;
  for (let step = 0; step < 30 * 60; step++) {
    const dt = 1 / 60;
    wA.simTime += dt;
    if (step % 4 === 0) {
      for (const a of agentsA) {
        a.planStep(wA.simTime, dt * 4, wA.costmap, vehsA, [], { trafficLights: wA.trafficLights });
        const ld = a.lastLaneDirective;
        if (ld?.blockageAhead) blkA++;
        if (ld?.reason === 'junction_cut_in' && ld?.state === 'COMMITTED') cutInA++;
        if (a.mode === 'Hybrid A* 脱困') hybridA++;
        if (a.vehicle.y > roadY + 0.15 && a.vehicle.x > app.x) wrongSideA++;
        if (a.mode === '借道绕行') borrowA++;
      }
    }
    for (const a of agentsA) {
      a.physicsStep(dt, wA.costmap, vehsA, [], null, {
        trafficLights: wA.trafficLights,
        simTime: wA.simTime,
        costmap: wA.costmap,
      });
    }
  }
  assert.equal(blkA, 0, `Single left-turn queue must not trigger blockageAhead, got ${blkA}`);
  assert.equal(cutInA, 0, `Must not force tight junction_cut_in into queued left lane, got ${cutInA}`);
  assert.equal(hybridA, 0, `Must not trigger Hybrid A* recovery while queuing, got ${hybridA}`);
  assert.equal(wrongSideA, 0, `Must not cross double-yellow into oncoming lanes, got ${wrongSideA}`);
  assert.equal(borrowA, 0, `Must not trigger oncoming borrow in left-turn queue, got ${borrowA}`);
  assert.ok(agentsA[0].vehicle.y > roadY + 40, 'Front left-turning car should discharge on green');

  // 7b. Single-lane-per-direction two-way road left-turn queue yielding to oncoming traffic
  const wB = new SimulationWorld({
    scenarioId: 'metropolis_ring',
    agentCount: 1,
    pedestrianCount: 0,
    autoRotateGoal: false,
    seed: 2026,
  });
  wB.stalledCars = [];
  wB.setTrafficLightsEnabled(false);
  const jB = wB.scenario.junctions.find(
    (j) => !j.level && j.legs.length === 4 && j.legs.some((l) => l.dirX > 0.9 && l.lanesPerDir === 1) && j.legs.some((l) => l.dirY > 0.9)
  );
  assert.ok(jB, 'Expected a 4-way junction with 1-lane-per-dir east leg');
  const eastLeg = jB.legs.find((l) => l.dirX > 0.9);
  const southLeg = jB.legs.find((l) => l.dirY > 0.9);
  const yOwn = jB.y - eastLeg.halfRoad * 0.5;
  const yOpp = jB.y + eastLeg.halfRoad * 0.5;
  const goalLB = { x: jB.x - southLeg.halfRoad * 0.5, y: jB.y + 45 };
  const goalOpp = { x: jB.x + 70, y: yOpp };
  const specsB = [
    { id: 'B1', x: jB.x + 12, y: yOwn, th: Math.PI, v: 0, type: 'car', goal: goalLB },
    { id: 'B2', x: jB.x + 20, y: yOwn, th: Math.PI, v: 0, type: 'car', goal: goalLB },
    { id: 'B3', x: jB.x + 30, y: yOwn, th: Math.PI, v: 2, type: 'bus', goal: goalLB },
    { id: 'B4', x: jB.x + 44, y: yOwn, th: Math.PI, v: 4, type: 'car', goal: goalLB },
    { id: 'Opp1', x: jB.x - 18, y: yOpp, th: 0, v: 6, type: 'car', goal: goalOpp },
    { id: 'Opp2', x: jB.x - 35, y: yOpp, th: 0, v: 6, type: 'car', goal: goalOpp },
    { id: 'Opp3', x: jB.x - 52, y: yOpp, th: 0, v: 6, type: 'car', goal: goalOpp },
  ];
  const agentsB = specsB.map((sp, i) =>
    makeAgent(sp.id, sp.x, sp.y, sp.th, sp.v, sp.goal.x, sp.goal.y, wB.costmap, {
      isEgo: i === 0,
      vehicleType: sp.type,
      seed: 400 + i,
    })
  );
  const vehsB = agentsB.map((a) => a.vehicle);
  let blkB = 0;
  let borrowB = 0;
  let hybridB = 0;
  let wrongSideB = 0;
  for (let step = 0; step < 18 * 60; step++) {
    const dt = 1 / 60;
    wB.simTime += dt;
    if (step % 4 === 0) {
      for (const a of agentsB) {
        a.planStep(wB.simTime, dt * 4, wB.costmap, vehsB, [], { trafficLights: wB.trafficLights });
        if (a.vehicle.id.startsWith('B')) {
          const ld = a.lastLaneDirective;
          if (ld?.blockageAhead) blkB++;
          if (ld?.allowOncomingBorrow || a.mode === '借道绕行') borrowB++;
          if (a.mode === 'Hybrid A* 脱困') hybridB++;
          if (a.vehicle.y > jB.y + 0.25 && a.vehicle.x > jB.x + eastLeg.mouthDist) wrongSideB++;
        }
      }
    }
    for (const a of agentsB) {
      a.physicsStep(dt, wB.costmap, vehsB, [], null, {
        trafficLights: wB.trafficLights,
        simTime: wB.simTime,
        costmap: wB.costmap,
      });
    }
  }
  assert.equal(blkB, 0, `Single-lane left-turn queue must not trigger blockageAhead, got ${blkB}`);
  assert.equal(borrowB, 0, `Single-lane left-turn queue must not borrow oncoming lane, got ${borrowB}`);
  assert.equal(hybridB, 0, `Single-lane left-turn queue must not trigger Hybrid A* recovery, got ${hybridB}`);
  assert.equal(wrongSideB, 0, `Single-lane left-turn queue must stay on own side before junction, got ${wrongSideB}`);
  assert.ok(agentsB[0].vehicle.y > jB.y + 30, 'Front left-turning car should complete left turn after oncoming clears');
});
