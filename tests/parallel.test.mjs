import test from 'node:test';
import assert from 'node:assert/strict';

import { createRng } from '../src/core/math.js';
import { SpatialGrid } from '../src/core/spatialGrid.js';
import { CostMap } from '../src/map/costmap.js';
import { FlowField } from '../src/map/flowfield.js';
import { createScenario, buildParametricCityScenario } from '../src/map/scenarios.js';
import { SimulationWorld } from '../src/sim/world.js';
import { ParallelSimulationWorld } from '../src/parallel/parallelWorld.js';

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
