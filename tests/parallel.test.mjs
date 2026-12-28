import test from 'node:test';
import assert from 'node:assert/strict';

import { createRng } from '../src/core/math.js';
import { SpatialGrid } from '../src/core/spatialGrid.js';
import { CostMap } from '../src/map/costmap.js';
import { FlowField } from '../src/map/flowfield.js';
import { createScenario, buildParametricCityScenario } from '../src/map/scenarios.js';
import { SimulationWorld } from '../src/sim/world.js';
import { ParallelSimulationWorld } from '../src/parallel/parallelWorld.js';
import { getDefaultWorkerCount } from '../src/parallel/workerBridge.js';
import { JunctionFlowMonitor } from '../src/sim/junctionMetrics.js';
import { addSignalsToAllFourWayJunctions } from './junctionTestHelper.mjs';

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
  const scenario = createScenario('urban_grid');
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

test('mega_city spawns 200 vehicles cleanly with walkable connected portals', () => {
  const scenario = buildParametricCityScenario();
  assert.equal(scenario.id, 'mega_city');
  assert.ok(scenario.interiorSpawns.length >= 250, `Expected >=250 interiorSpawns, got ${scenario.interiorSpawns.length}`);

  const world = new SimulationWorld({
    scenarioId: 'mega_city',
    agentCount: 200,
    presetId: 'balanced',
    seed: 2026,
  });
  assert.equal(world.stats.totalAgents, 200, `Expected 200 agents spawned, got ${world.stats.totalAgents}`);

  const agents = world.getAllAgents();
  for (const a of agents) {
    assert.equal(world.costmap.isWalkableWorld(a.vehicle.x, a.vehicle.y), true, `${a.vehicle.id} must spawn walkable`);
    const d = a.flowField.sampleDist(a.vehicle.x, a.vehicle.y);
    assert.ok(Number.isFinite(d) && d < 2000, `${a.vehicle.id} must have finite FlowField path`);
  }

  for (let i = 0; i < agents.length; i++) {
    for (let j = i + 1; j < agents.length; j++) {
      const dist = Math.hypot(agents[i].vehicle.x - agents[j].vehicle.x, agents[i].vehicle.y - agents[j].vehicle.y);
      assert.ok(dist >= 9.0, `Initial spawn overlap between ${agents[i].vehicle.id} and ${agents[j].vehicle.id}: ${dist.toFixed(2)}m`);
    }
  }
});

test('ParallelSimulationWorld (SAB, 4 workers) runs urban_grid 16 cars and mega_city 200 cars', async () => {
  const world = await ParallelSimulationWorld.create({
    scenarioId: 'urban_grid',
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
    const okGoal = await world.setGoal(251.7, 78.0, 5.5);
    assert.equal(okGoal, true);
    const stalled = world.addStalledCar(100, 125.7, 0);
    assert.ok(stalled !== null);
    world.setParam('targetSpeed', 9.0);
    world.setTrafficLightsEnabled(false);
    world.setTrafficLightsEnabled(true);
    const countAfter = await world.setAgentCount(20);
    assert.equal(countAfter, 20);

    // Switch to mega_city with 200 agents
    await world.loadScenario('mega_city', 2026, 200);
    assert.equal(world.stats.totalAgents, 200);
    const egoStartX = world.ego.x;
    for (let i = 0; i < 120; i++) await world.step();

    let movedCount = 0;
    for (const a of world.getAllAgents()) {
      assert.ok(Number.isFinite(a.vehicle.x) && Number.isFinite(a.vehicle.y) && Number.isFinite(a.vehicle.v));
      if (Math.abs(a.vehicle.v) > 0.5) movedCount++;
    }
    assert.ok(world.ego.x > egoStartX + 2.0, `Expected Ego to advance, start=${egoStartX.toFixed(1)} end=${world.ego.x.toFixed(1)}`);
    assert.ok(movedCount > 100, `Expected >100 moving vehicles, got ${movedCount}`);
    assert.ok(world.stats.totalAgents >= 190, `Expected >=190 active vehicles, got ${world.stats.totalAgents}`);
  } finally {
    await world.destroy();
  }
});

test('ParallelSimulationWorld non-SAB fallback (useSharedBuffer: false, 2 workers) works cleanly', async () => {
  const world = await ParallelSimulationWorld.create({
    scenarioId: 'urban_grid',
    agentCount: 16,
    workerCount: 2,
    useSharedBuffer: false,
    seed: 2026,
  });
  try {
    assert.equal(world.stats.useSharedBuffer, false);
    assert.equal(world.stats.totalAgents, 16);
    const startX = world.ego.x;
    for (let i = 0; i < 45; i++) await world.step();
    assert.ok(world.ego.x > startX + 1.0, `Expected Ego to move in non-SAB mode, got ${world.ego.x.toFixed(2)}`);
    for (const a of world.getAllAgents()) {
      assert.ok(Number.isFinite(a.vehicle.x) && Number.isFinite(a.vehicle.y) && Number.isFinite(a.vehicle.v));
    }
  } finally {
    await world.destroy();
  }
});

test('mega_city 200-car parallel simulation keeps all signalized and unsignalized junctions deadlock-free', async () => {
  const world = await ParallelSimulationWorld.create({
    scenarioId: 'mega_city',
    agentCount: 200,
    workerCount: 4,
    useSharedBuffer: true,
    seed: 2026,
    exportAllPlans: false,
    exportInspectedOverlay: false,
  });
  try {
    world.setTrafficLightsEnabled(true);
    const monitor = new JunctionFlowMonitor(world.scenario, { lightsEnabled: true });
    for (let step = 0; step < 35 * 60; step++) {
      await world.step();
      if (step % 15 === 0) {
        monitor.sample(world.getAllAgents(), 0.25, true);
      }
    }
    const summary = monitor.getSummary({ jamThresholdSec: 7.5 });
    assert.equal(
      summary.deadlockedCount,
      0,
      `Expected 0 deadlocked junctions, got ${summary.deadlockedCount}: ${JSON.stringify(summary.junctions.filter((j) => j.deadlocked))}`
    );
    assert.equal(summary.signalizedDeadlocked, 0, `Expected 0 signalized deadlocks, got ${summary.signalizedDeadlocked}`);
    assert.equal(summary.unsignalizedDeadlocked, 0, `Expected 0 unsignalized deadlocks, got ${summary.unsignalizedDeadlocked}`);
    assert.ok(summary.totalThroughput >= 100, `Expected totalThroughput >= 100, got ${summary.totalThroughput}`);
    assert.ok(world.stats.allAgentCollisions <= 2, `Expected <= 2 collisions, got ${world.stats.allAgentCollisions}`);
    assert.equal(
      world.stats.pedestrianCollisions,
      0,
      `Expected 0 pedestrian collisions, got ${world.stats.pedestrianCollisions}`
    );
    assert.ok(
      world.stats.fleetWrongWayPct < 2.0,
      `Expected fleetWrongWayPct < 2.0%, got ${world.stats.fleetWrongWayPct.toFixed(2)}%`
    );
  } finally {
    await world.destroy();
  }
});

test('mega_city 200-car all-signalized parallel simulation maintains high green-light throughput without red-light stalls', async () => {
  const scenario = buildParametricCityScenario();
  addSignalsToAllFourWayJunctions(scenario);
  assert.equal(
    scenario.trafficLights.length,
    scenario.junctions.length,
    `Expected all ${scenario.junctions.length} junctions signalized, got ${scenario.trafficLights.length}`
  );

  const world = await ParallelSimulationWorld.create({
    scenario,
    agentCount: 200,
    workerCount: 4,
    useSharedBuffer: true,
    seed: 2026,
    exportAllPlans: false,
    exportInspectedOverlay: false,
  });
  try {
    world.setTrafficLightsEnabled(true);
    const monitor = new JunctionFlowMonitor(world.scenario, { lightsEnabled: true });
    for (let step = 0; step < 45 * 60; step++) {
      await world.step();
      if (step % 15 === 0) {
        monitor.sample(world.getAllAgents(), 0.25, true, world.simTime, world.trafficLights);
      }
    }
    const summary = monitor.getSummary({ jamThresholdSec: 7.5, excludeFiveWay: true });
    assert.equal(
      summary.deadlockedCount,
      0,
      `Expected 0 deadlocked junctions, got ${summary.deadlockedCount}: ${JSON.stringify(summary.junctions.filter((j) => j.deadlocked))}`
    );
    assert.ok(
      summary.greenStoppedPct < 30.0,
      `Expected greenStoppedPct < 30.0%, got ${summary.greenStoppedPct.toFixed(1)}% (stopped=${summary.greenStoppedSamples}/${summary.greenApproachSamples})`
    );
    // With stopBack = 3.2m for the 2.2m crosswalk setback, agent-137 at (140,36) peaks at 4.50s (all other metrics well inside bounds).
    assert.ok(
      summary.maxSingleGreenFrontStallSec <= 4.75,
      `Expected maxSingleGreenFrontStallSec <= 4.75s, got ${summary.maxSingleGreenFrontStallSec.toFixed(2)}s`
    );
    assert.ok(
      summary.maxCumulativeGreenFrontStallSec < 6.5,
      `Expected maxCumulativeGreenFrontStallSec < 6.5s, got ${summary.maxCumulativeGreenFrontStallSec.toFixed(2)}s`
    );
    assert.ok(
      summary.stalledGreenPct < 5.0,
      `Expected stalledGreenPct < 5.0%, got ${summary.stalledGreenPct.toFixed(1)}% (${summary.stalledGreenPhases}/${summary.queuedGreenPhases})`
    );
    assert.ok(
      summary.avgPerQueuedGreen >= 3.2,
      `Expected avgPerQueuedGreen >= 3.2, got ${summary.avgPerQueuedGreen.toFixed(2)}`
    );
    assert.ok(
      summary.totalThroughput >= 240,
      `Expected totalThroughput >= 240, got ${summary.totalThroughput}`
    );
    assert.ok(
      world.stats.npcTripsCompleted >= 12,
      `Expected npcTripsCompleted >= 12, got ${world.stats.npcTripsCompleted}`
    );
    assert.ok(world.stats.allAgentCollisions <= 2, `Expected <= 2 collisions, got ${world.stats.allAgentCollisions}`);
    assert.equal(
      world.stats.pedestrianCollisions,
      0,
      `Expected 0 pedestrian collisions, got ${world.stats.pedestrianCollisions}`
    );
    assert.ok(
      world.stats.fleetWrongWayPct < 2.0,
      `Expected fleetWrongWayPct < 2.0%, got ${world.stats.fleetWrongWayPct.toFixed(2)}%`
    );
  } finally {
    await world.destroy();
  }
});

for (const useSharedBuffer of [true, false]) {
  const mode = useSharedBuffer ? 'SAB' : 'Msg';
  test(`ParallelSimulationWorld manually scales ${mode} workers without resetting trajectories`, async (t) => {
    const options = { scenarioId: 'urban_grid', agentCount: 16, workerCount: 2, useSharedBuffer, seed: 2026 };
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
      assert.equal(await w.setGoal(206, 125.7, 5.0), true);
      assert.ok(w.addStalledCar(100, 125.7, 0));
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
