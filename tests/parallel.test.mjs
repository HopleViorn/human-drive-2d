import test, { describe } from 'node:test';
import assert from 'node:assert/strict';

import { createRng, vehicleObbIntersect, wrapAngle } from '../src/core/math.js';
import { heavyTestOptions } from './testConfig.mjs';
import { RULE_GEOMETRY, VEHICLE_TYPES } from '../src/core/presets.js';
import { SpatialGrid } from '../src/core/spatialGrid.js';
import { CostMap } from '../src/map/costmap.js';
import { FlowField } from '../src/map/flowfield.js';
import { createScenario } from '../src/map/scenarios.js';
import { Vehicle } from '../src/sim/vehicle.js';
import { SimulationWorld } from '../src/sim/world.js';
import { ParallelSimulationWorld } from '../src/parallel/parallelWorld.js';
import {
  VEH_STRIDE, STALL_STRIDE,
  VEH_OFF_VEHICLE_TYPE_ID, VEH_OFF_CIRCLE_COUNT, VEH_OFF_TRAILER_THETA,
  STALL_OFF_VEHICLE_TYPE_ID, STALL_OFF_CIRCLE_COUNT, STALL_OFF_TRAILER_THETA,
  FLAG_ACTIVE, FLAG_EGO, writeVehicleToBuf, readVehicleFromBuf,
} from '../src/parallel/protocol.js';
import { getDefaultWorkerCount } from '../src/parallel/workerBridge.js';
import { RING_AGENT_COUNT, RING_PEDESTRIAN_COUNT, runRingTraffic } from './ringTrafficHelper.mjs';

test('SpatialGrid.queryRadius matches brute-force across 300 random points', () => {
  const W = 480;
  const H = 360;
  const rng = createRng(12345);
  const items = [];
  for (let i = 0; i < 240; i++) {
    items.push({ id: `v-${i}`, x: rng() * W, y: rng() * H });
  }
  const grid = new SpatialGrid(W, H, 16, 64);
  grid.rebuild(items);

  const buf = [];
  const radii = [5.5, 12.0, 47.0];
  for (let q = 0; q < 300; q++) {
    const cx = rng() * W;
    const cy = rng() * H;
    const r = radii[q % radii.length];
    const r2 = r * r;

    const got = grid.queryRadius(cx, cy, r, buf).map((x) => x.id).sort();
    const expected = [];
    for (let i = 0; i < items.length; i++) {
      const dx = items[i].x - cx;
      const dy = items[i].y - cy;
      if (dx * dx + dy * dy <= r2) expected.push(items[i].id);
    }
    expected.sort();
    assert.deepEqual(got, expected, `Mismatch at query ${q} (r=${r})`);
  }
});

test('CostMap and FlowField SharedArrayBuffer serialize/fromSerialized preserve exact samples', () => {
  const scenario = createScenario('hierarchical_city');
  const cm = new CostMap(scenario, { useSharedBuffer: true });
  const cmHydrated = CostMap.fromSerialized(cm.serialize());
  assert.ok(cm.walkable.buffer instanceof SharedArrayBuffer, 'CostMap should allocate SharedArrayBuffer');
  assert.equal(cm.walkable.buffer, cmHydrated.walkable.buffer, 'Hydrated CostMap should share the same SAB');

  const ff = new FlowField(cm, scenario.goal.x, scenario.goal.y, scenario.goal.radius, { useSharedBuffer: true });
  const ffHydrated = FlowField.fromSerialized(cmHydrated, ff.serialize('test-key'));
  assert.ok(ff.dist.buffer instanceof SharedArrayBuffer, 'FlowField should allocate SharedArrayBuffer');
  assert.equal(ff.dist.buffer, ffHydrated.dist.buffer, 'Hydrated FlowField should share the same SAB');

  const rng = createRng(777);
  for (let i = 0; i < 60; i++) {
    const x = rng() * cm.worldWidth;
    const y = rng() * cm.worldHeight;
    assert.equal(cm.sampleWallDist(x, y), cmHydrated.sampleWallDist(x, y));
    assert.equal(cm.sampleSoftCost(x, y, 0.3), cmHydrated.sampleSoftCost(x, y, 0.3));
    assert.equal(ff.sampleDist(x, y), ffHydrated.sampleDist(x, y));
    const g1 = ff.sampleGradient(x, y);
    const g2 = ffHydrated.sampleGradient(x, y);
    assert.equal(g1.x, g2.x);
    assert.equal(g1.y, g2.y);
  }
});

test(`metropolis_ring spawns ${RING_AGENT_COUNT}-car target with connected routes and no same-level overlap`, () => {
  const world = new SimulationWorld({
    scenarioId: 'metropolis_ring',
    agentCount: RING_AGENT_COUNT,
    pedestrianCount: RING_PEDESTRIAN_COUNT,
    presetId: 'balanced',
    seed: 2026,
  });
  const agents = world.getAllAgents();
  assert.ok(
    agents.length >= 100 && agents.length <= RING_AGENT_COUNT,
    `Expected between 100 and ${RING_AGENT_COUNT} initial spawns, got ${agents.length}`
  );
  assert.equal(world.pedestrians.length, RING_PEDESTRIAN_COUNT);
  assert.deepEqual(new Set(agents.map(({ vehicle }) => vehicle.level)), new Set([0, 1]));
  assert.deepEqual(new Set(agents.map(({ vehicle }) => vehicle.vehicleType)), new Set(Object.keys(VEHICLE_TYPES)));

  for (const { vehicle: v, flowField, navSession } of agents) {
    assert.ok(world.costmap.isWalkableWorld(v.x, v.y, v.level), `${v.id} must spawn on a walkable surface`);
    assert.ok(navSession?.route?.edgeIds.length, `${v.id} must have a road-graph route`);
    const d = flowField.sampleDist(v.x, v.y, v.level);
    assert.ok(Number.isFinite(d) && d < 2000, `${v.id} must have a finite FlowField path`);
  }

  for (let i = 0; i < agents.length; i++) {
    const a = agents[i].vehicle;
    for (let j = i + 1; j < agents.length; j++) {
      const b = agents[j].vehicle;
      if (Math.abs(a.z - b.z) >= RULE_GEOMETRY.elevationSep) continue;
      const distance = Math.hypot(a.x - b.x, a.y - b.y);
      assert.ok(distance >= 6.5, `Spawn centers of ${a.id} and ${b.id} are only ${distance.toFixed(2)} m apart`);
      assert.ok(!vehicleObbIntersect(a, b), `Spawn footprints of ${a.id} and ${b.id} overlap`);
    }
  }
});

test(`ParallelSimulationWorld (SAB, 4 workers) switches from hierarchical_city to metropolis_ring with ${RING_AGENT_COUNT} cars`, async () => {
  const world = await ParallelSimulationWorld.create({
    scenarioId: 'hierarchical_city',
    agentCount: 16,
    workerCount: 4,
    useSharedBuffer: true,
    seed: 2026,
  });
  try {
    assert.equal(world.stats.totalAgents, 16);
    assert.equal(world.stats.useSharedBuffer, true);
    for (let i = 0; i < 60; i++) await world.step();
    for (const a of world.getAllAgents()) {
      assert.ok(Number.isFinite(a.vehicle.x) && Number.isFinite(a.vehicle.y) && Number.isFinite(a.vehicle.v));
    }

    // Exercise control mutations
    const okGoal = await world.setGoal(280, 55.7, 5.5);
    assert.equal(okGoal, true);
    const stalled = world.addStalledCar(150, 55.7, 0);
    assert.ok(stalled !== null);
    world.setParam('targetSpeed', 9.0);
    world.setTrafficLightsEnabled(false);
    world.setTrafficLightsEnabled(true);
    const countAfter = await world.setAgentCount(20);
    assert.equal(countAfter, 20);

    await world.loadScenario('metropolis_ring', 2026, RING_AGENT_COUNT);
    assert.ok(
      world.stats.totalAgents >= 100 && world.stats.totalAgents <= RING_AGENT_COUNT,
      `Expected initial spawns between 100 and ${RING_AGENT_COUNT}, got ${world.stats.totalAgents}`
    );
    const { x: startX, y: startY } = world.ego;
    for (let i = 0; i < 120; i++) await world.step();

    const agents = world.getAllAgents();
    assert.deepEqual(new Set(agents.map(({ vehicle }) => vehicle.level)), new Set([0, 1]));
    let movedCount = 0;
    for (const { vehicle: v } of agents) {
      assert.ok([v.x, v.y, v.v, v.trailerTheta].every(Number.isFinite), `${v.id} must have a finite pose and speed`);
      if (Math.abs(v.v) > 0.5) movedCount++;
    }
    assert.ok(Math.hypot(world.ego.x - startX, world.ego.y - startY) > 2, 'Expected ego to advance after switching maps');
    assert.ok(agents.length >= 150, `Expected roster to ramp up to >= 150 active vehicles, got ${agents.length}`);
    assert.ok(movedCount >= Math.ceil(agents.length * 0.75), `Expected at least 75% moving vehicles, got ${movedCount}/${agents.length}`);
  } finally {
    await world.destroy();
  }
});

test('ParallelSimulationWorld non-SAB fallback (useSharedBuffer: false, 2 workers) works cleanly', async () => {
  const world = await ParallelSimulationWorld.create({
    scenarioId: 'hierarchical_city',
    agentCount: 16,
    workerCount: 2,
    useSharedBuffer: false,
    seed: 2026,
  });
  try {
    assert.equal(world.stats.useSharedBuffer, false);
    assert.equal(world.stats.totalAgents, 16);
    const startX = world.ego.x;
    const startY = world.ego.y;
    for (let i = 0; i < 45; i++) await world.step();
    const moved = Math.hypot(world.ego.x - startX, world.ego.y - startY);
    assert.ok(moved > 1.0, `Expected Ego to move in non-SAB mode, moved ${moved.toFixed(2)}m from (${startX.toFixed(1)}, ${startY.toFixed(1)}) to (${world.ego.x.toFixed(1)}, ${world.ego.y.toFixed(1)})`);
    for (const a of world.getAllAgents()) {
      assert.ok(Number.isFinite(a.vehicle.x) && Number.isFinite(a.vehicle.y) && Number.isFinite(a.vehicle.v));
    }
  } finally {
    await world.destroy();
  }
});

test(`metropolis_ring (${RING_AGENT_COUNT} cars + ${RING_PEDESTRIAN_COUNT} peds) clears signalized and unsignalized junctions (incl. red-light & SAB entity audits)`, heavyTestOptions(), async () => {
  const res = await runRingTraffic(createScenario('metropolis_ring'), 45, {
    auditRedLightUntilSec: 40,
    auditEntityBoundsAtSec: 15,
  });
  const { summary, stuckSummary, redLightAudit } = res;
  console.log('[Ring240]', JSON.stringify({
    initial: res.initialCount,
    final: res.activeCount,
    l0: res.l0Count,
    l1: res.l1Count,
    collisions: res.collisions,
    pedCollisions: res.pedCollisions,
    wrongWayPct: Number(res.wrongWayPct.toFixed(2)),
    throughput: summary.totalThroughput,
    deadlocks: res.deadlocks,
    stuckCount: stuckSummary.stuckVehicleCount,
    hardStuckCount: stuckSummary.hardStuckCount,
    recoveryCount: stuckSummary.recoveryCount,
    worstStuckSec: Number(stuckSummary.worstStuckSec.toFixed(1)),
    recoveryEvents: stuckSummary.recoveryEvents,
    completedTrips: res.completedTrips,
  }));
  console.log('[RedLightAudit]', JSON.stringify(redLightAudit));
  assert.ok(summary.junctions.some((j) => j.hasLight && j.throughput > 0), 'Expected traffic through signalized junctions');
  assert.ok(summary.junctions.some((j) => !j.hasLight && j.throughput > 0), 'Expected traffic through unsignalized junctions');
  assert.ok(summary.totalThroughput >= 120, `Expected at least 120 junction exits, got ${summary.totalThroughput}`);
  assert.equal(
    redLightAudit.prolongedGaps,
    0,
    `Expected 0 prolonged (>4.5s) empty front-of-lane red-light gaps, got ${JSON.stringify(redLightAudit.gapDetails)}`
  );
  assert.ok(
    stuckSummary.stuckVehicleCount <= 2,
    `Expected <= 2 stuck vehicles (>12s), got ${stuckSummary.stuckVehicleCount}: ${JSON.stringify(stuckSummary.stuckEvents.slice(0, 6))}`
  );
});

describe('ParallelSimulationWorld manual worker scaling', { concurrency: true }, () => {
  for (const useSharedBuffer of [true, false]) {
    const mode = useSharedBuffer ? 'SAB' : 'Msg';
    test(`ParallelSimulationWorld manually scales ${mode} workers without resetting trajectories`, async (t) => {
      const options = { scenarioId: 'hierarchical_city', agentCount: 16, workerCount: 2, useSharedBuffer, seed: 2026 };
      const world = await ParallelSimulationWorld.create(options);
      t.after(() => world.destroy());
      const reference = await ParallelSimulationWorld.create(options);
      t.after(() => reference.destroy());
      const trajectory = (w) => w.getAllAgents().map(({ vehicle: v, planSlot }) => [v.id, planSlot, v.x, v.y, v.theta, v.v, v.delta]);
      const compareSteps = async (count) => {
        for (let step = 0; step < count; step++) {
          await Promise.all([world.step(), reference.step()]);
          assert.deepEqual(trajectory(world), trajectory(reference));
        }
      };
      const assertWorkerCount = (count) => {
        assert.equal(world.workers.length, count);
        assert.equal(world.workerCount, count);
        assert.equal(world.stats.workerCount, count);
        assert.equal(world.stats.engineLabel, `${count}T·${mode}`);
        for (const agent of world.getAllAgents()) assert.ok(agent.workerId >= 0 && agent.workerId < count);
        assert.equal(world.workerLoads.reduce((sum, n) => sum + n, 0), world.stats.totalAgents);
      };

      await compareSteps(12);
      const inspectedId = world.getAllAgents().find((a) => a.workerId === 1).vehicle.id;
      for (const w of [world, reference]) {
        assert.equal(await w.setGoal(280, 55.7, 5.0), true);
        assert.ok(w.addStalledCar(150, 55.7, 0));
        assert.equal(w.setInspectedAgent(inspectedId), true);
        w.setParam('ruleWeight', 1.3);
        w.setTrafficLightsEnabled(false);
      }
      for (const bad of [0, -1, 1.5, NaN, Infinity, 1000]) {
        await assert.rejects(world.setWorkerCount(bad), RangeError);
      }
      assertWorkerCount(2);

      const { scenario, costmap, trafficManager, simTime, frameCount } = world;
      const previous = trajectory(world);
      const { workerCount, engineLabel, ...stats } = world.stats;
      const { goal } = world.egoController;
      const stalled = world.stalledCars[world.stalledCars.length - 1];
      const observed = world.getInspectedAgent();
      assert.equal(await world.setWorkerCount(4), 4);
      assertWorkerCount(4);
      assert.ok(world.workerLoads[3] > 0);
      assert.equal(world.scenario, scenario);
      assert.equal(world.costmap, costmap);
      assert.equal(world.trafficManager, trafficManager);
      assert.equal(world.simTime, simTime);
      assert.equal(world.frameCount, frameCount);
      assert.equal(world.getInspectedAgent(), observed);
      assert.equal(world.egoController.goal, goal);
      assert.ok(world.stalledCars.includes(stalled));
      assert.equal(world.trafficLights.enabled, false);
      assert.equal(world.driverParams.ruleWeight, 1.3);
      assert.deepEqual(world.stats, { ...stats, workerCount: 4, engineLabel: `4T·${mode}` });
      assert.deepEqual(trajectory(world), previous);
      await compareSteps(12);

      const nextFrame = world.frameCount + 1;
      const [, shrunkTo] = await Promise.all([world.step(), world.setWorkerCount(1), reference.step()]);
      assert.equal(shrunkTo, 1);
      assertWorkerCount(1);
      assert.equal(world.frameCount, nextFrame);
      assert.deepEqual(trajectory(world), trajectory(reference));
      await compareSteps(8);
      assert.deepEqual(world.getInspectedAgent().mppi.lastBestTraj, reference.getInspectedAgent().mppi.lastBestTraj);

      const automatic = await getDefaultWorkerCount(useSharedBuffer);
      assert.equal(await world.setWorkerCount(), automatic);
      assertWorkerCount(automatic);
      await compareSteps(8);
    });
  }
});

test('Protocol stride 21/13 round-trips vehicle type, circle count and trailer pose', () => {
  assert.equal(VEH_STRIDE, 21);
  assert.equal(STALL_STRIDE, 13);
  assert.equal(VEH_OFF_VEHICLE_TYPE_ID, 18);
  assert.equal(VEH_OFF_CIRCLE_COUNT, 19);
  assert.equal(VEH_OFF_TRAILER_THETA, 20);
  assert.equal(STALL_OFF_VEHICLE_TYPE_ID, 10);
  assert.equal(STALL_OFF_CIRCLE_COUNT, 11);
  assert.equal(STALL_OFF_TRAILER_THETA, 12);

  const buf = new Float32Array(VEH_STRIDE * 2);
  const truck = new Vehicle({
    id: 'truck',
    x: 12.5,
    y: -3.25,
    theta: 0.75,
    v: 5.5,
    delta: -0.1,
    vehicleType: 'semi_truck',
    trailerTheta: 0.42,
    level: 1,
    z: 1.2,
    turnSignal: -1,
  });
  truck.a = 1.1;
  truck.prevA = 0.4;
  truck.jerk = 0.3;
  truck.latAcc = 0.2;
  writeVehicleToBuf(buf, 1, truck, FLAG_ACTIVE | FLAG_EGO);
  const base = VEH_STRIDE;
  assert.equal(buf[base + VEH_OFF_VEHICLE_TYPE_ID], 4);
  assert.equal(buf[base + VEH_OFF_CIRCLE_COUNT], 5);
  assert.ok(Math.abs(buf[base + VEH_OFF_TRAILER_THETA] - 0.42) < 1e-6);

  const proxy = new Vehicle({ id: 'proxy', vehicleType: 'car' });
  const flags = readVehicleFromBuf(buf, 1, proxy);
  assert.equal(flags, FLAG_ACTIVE | FLAG_EGO);
  assert.ok(Math.abs(proxy.x - 12.5) < 1e-4 && Math.abs(proxy.y + 3.25) < 1e-4);
  assert.ok(Math.abs(proxy.theta - 0.75) < 1e-5 && Math.abs(proxy.v - 5.5) < 1e-4);
  assert.ok(Math.abs(proxy.delta + 0.1) < 1e-5);
  assert.equal(proxy.vehicleType, 'semi_truck');
  assert.equal(proxy.vehicleTypeId, 4);
  assert.equal(proxy.hasTrailer, true);
  assert.equal(proxy.circleCount, 5);
  assert.ok(Math.abs(proxy.length - 4.6) < 1e-5 && Math.abs(proxy.width - 2.35) < 1e-5);
  assert.ok(Math.abs(proxy.trailerTheta - 0.42) < 1e-5);
  const trailer = proxy.getTrailerPose();
  const expectedTrailer = truck.getTrailerPose();
  assert.ok(Math.abs(trailer.x - expectedTrailer.x) < 2e-3);
  assert.ok(Math.abs(trailer.y - expectedTrailer.y) < 2e-3);
  assert.ok(Math.abs(trailer.theta - expectedTrailer.theta) < 1e-5);

  // Every type round-trips, and reusing a heavy proxy for a car clears trailer geometry.
  for (const [idx, key] of Object.keys(VEHICLE_TYPES_FOR_TEST).entries()) {
    const src = new Vehicle({ x: idx * 3, y: idx, theta: idx * 0.3, v: 5, vehicleType: key, trailerTheta: idx * 0.2 });
    writeVehicleToBuf(buf, 0, src, FLAG_ACTIVE);
    const dst = new Vehicle({ vehicleType: 'car' });
    readVehicleFromBuf(buf, 0, dst);
    assert.equal(dst.vehicleType, key);
    assert.equal(dst.vehicleTypeId, VEHICLE_TYPES_FOR_TEST[key].typeId);
    assert.equal(dst.circleCount, VEHICLE_TYPES_FOR_TEST[key].circleCount);
    assert.equal(dst.hasTrailer, Boolean(VEHICLE_TYPES_FOR_TEST[key].trailer));
    assert.ok(Math.abs(dst.trailerTheta - src.trailerTheta) < 1e-5);
    if (VEHICLE_TYPES_FOR_TEST[key].trailer) {
      assert.ok(Math.abs(dst.trailerTheta - idx * 0.2) < 1e-5);
    }
  }
  const car = new Vehicle({ x: 1, y: 2, theta: 0, v: 3, vehicleType: 'car' });
  writeVehicleToBuf(buf, 0, car, FLAG_ACTIVE);
  readVehicleFromBuf(buf, 0, proxy);
  assert.equal(proxy.vehicleType, 'car');
  assert.equal(proxy.vehicleTypeId, 0);
  assert.equal(proxy.hasTrailer, false);
  assert.equal(proxy.circleCount, 2);
  assert.ok(Math.abs(proxy.length - 4.4) < 1e-5);
});

const VEHICLE_TYPES_FOR_TEST = {
  car: { typeId: 0, circleCount: 2, trailer: null },
  van: { typeId: 1, circleCount: 3, trailer: null },
  bus: { typeId: 2, circleCount: 4, trailer: null },
  articulated_bus: { typeId: 3, circleCount: 6, trailer: {} },
  semi_truck: { typeId: 4, circleCount: 5, trailer: {} },
};

test('Parallel world syncs ego type, keep-right flag, typed stalls and preserves them across worker hot-switch', async () => {
  for (const useSharedBuffer of [true, false]) {
    const mode = useSharedBuffer ? 'SAB' : 'Msg';
    const world = await ParallelSimulationWorld.create({
      scenarioId: 'hierarchical_city',
      agentCount: 4,
      workerCount: 2,
      useSharedBuffer,
      seed: 2026,
      egoVehicleType: 'semi_truck',
      heavyKeepRightEnabled: false,
      mixedFleetEnabled: false,
      exportAllPlans: false,
      exportInspectedOverlay: false,
    });
    try {
      assert.equal(world.ego.vehicleType, 'semi_truck', `${mode}: ego type should follow option`);
      assert.equal(world.ego.vehicleTypeId, 4);
      assert.equal(world.ego.hasTrailer, true);
      assert.equal(world.ego.circleCount, 5);
      assert.equal(world.heavyKeepRightEnabled, false);
      assert.equal(world.mixedFleetEnabled, false);
      for (const a of world.getAllAgents()) {
        if (!a.isEgo) assert.equal(a.vehicle.vehicleType, 'car', `${mode}: mixedFleetEnabled=false should force cars`);
      }

      for (let i = 0; i < 12; i++) await world.step();
      const ego = world.ego;
      assert.equal(ego.vehicleType, 'semi_truck');
      assert.ok(Number.isFinite(ego.x) && Number.isFinite(ego.y) && Number.isFinite(ego.v));
      assert.ok(Number.isFinite(ego.trailerTheta));

      const stallBus = world.addStalledCar(150, 55.7, 0, 0, 'bus');
      assert.ok(stallBus, `${mode}: typed bus stall should be created`);
      assert.equal(stallBus.vehicleType, 'bus');
      assert.equal(stallBus.vehicleTypeId, 2);
      assert.equal(stallBus.circleCount, 4);
      assert.equal(stallBus.hasTrailer, false);
      const stallSemi = world.addStalledCar(170, 55.7, 0, 0, 'semi_truck');
      assert.ok(stallSemi, `${mode}: typed semi stall should be created`);
      assert.equal(stallSemi.vehicleType, 'semi_truck');
      assert.equal(stallSemi.vehicleTypeId, 4);
      assert.equal(stallSemi.circleCount, 5);
      assert.equal(stallSemi.hasTrailer, true);
      stallSemi.trailerTheta = 0.37;
      await world.step();
      const idx = world.stalledCars.indexOf(stallSemi);
      assert.ok(idx >= 0);
      const sb = world.buffers.stalled;
      const so = idx * STALL_STRIDE;
      assert.equal(sb[so + STALL_OFF_VEHICLE_TYPE_ID], 4);
      assert.equal(sb[so + STALL_OFF_CIRCLE_COUNT], 5);
      assert.ok(Math.abs(sb[so + STALL_OFF_TRAILER_THETA] - 0.37) < 1e-5);
      assert.equal(sb[so + STALL_OFF_VEHICLE_TYPE_ID - 10], stallSemi.x);

      assert.equal(Boolean(world.setEgoVehicleType('articulated_bus')), true);
      assert.equal(world.ego.vehicleType, 'articulated_bus');
      assert.equal(world.ego.vehicleTypeId, 3);
      assert.equal(world.ego.hasTrailer, true);
      assert.equal(world.ego.circleCount, 6);
      assert.ok(Math.abs(world.ego.length - 6.0) < 1e-5);
      assert.equal(world.setHeavyKeepRightEnabled(true), true);
      assert.equal(world.heavyKeepRightEnabled, true);
      await world.step();
      assert.equal(world.ego.vehicleType, 'articulated_bus');

      assert.equal(Boolean(world.setEgoVehicleType('semi_truck')), true);
      assert.equal(world.ego.vehicleType, 'semi_truck');
      assert.equal(world.setHeavyKeepRightEnabled(false), false);
      await world.step();

      const snapshot = (w) => w.getAllAgents().map(({ slotIdx, planSlot, vehicle: v }) => [
        v.id, slotIdx, planSlot, v.x, v.y, v.theta, v.v, v.vehicleType, v.vehicleTypeId,
        v.hasTrailer, v.circleCount, v.trailerTheta,
      ]);
      const before = snapshot(world);
      assert.equal(await world.setWorkerCount(3), 3);
      assert.equal(world.workerCount, 3);
      assert.deepEqual(snapshot(world), before, `${mode}: worker hot-switch must preserve type/trailer pose`);
      assert.ok(world.stalledCars.includes(stallSemi));
      assert.equal(stallSemi.vehicleType, 'semi_truck');
      assert.ok(Math.abs(wrapAngle(stallSemi.trailerTheta - 0.37)) < 1e-6);

      for (let i = 0; i < 6; i++) await world.step();
      assert.equal(world.ego.vehicleType, 'semi_truck');
      assert.equal(world.ego.hasTrailer, true);
      for (const a of world.getAllAgents()) {
        assert.ok(Number.isFinite(a.vehicle.x) && Number.isFinite(a.vehicle.y) && Number.isFinite(a.vehicle.trailerTheta));
      }
    } finally {
      await world.destroy();
    }
  }
});

test('Single-thread world typed stalls and vehicle switches keep trailer geometry consistent', () => {
  const world = new SimulationWorld({
    scenarioId: 'hierarchical_city',
    agentCount: 4,
    seed: 2026,
    egoVehicleType: 'car',
    mixedFleetEnabled: false,
  });
  assert.equal(world.ego.vehicleType, 'car');
  assert.equal(world.setEgoVehicleType('articulated_bus'), 'articulated_bus');
  assert.equal(world.ego.vehicleTypeId, 3);
  assert.equal(world.ego.hasTrailer, true);
  assert.equal(world.ego.circleCount, 6);
  assert.ok(Math.abs(world.ego.length - 6.0) < 1e-6);
  assert.equal(world.setHeavyKeepRightEnabled(false), false);
  assert.equal(world.heavyKeepRightEnabled, false);
  const stall = world.addStalledCar(150, 51.9, 0, 0, 'semi_truck');
  assert.ok(stall);
  assert.equal(stall.vehicleType, 'semi_truck');
  assert.equal(stall.circleCount, 5);
  assert.equal(stall.hasTrailer, true);
});
