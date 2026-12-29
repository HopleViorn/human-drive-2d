import test, { describe } from 'node:test';
import assert from 'node:assert/strict';

import { DRIVER_PRESETS } from '../src/core/presets.js';
import { heavyTestOptions } from './testConfig.mjs';
import { createScenario } from '../src/map/scenarios.js';
import { CostMap } from '../src/map/costmap.js';
import { Vehicle } from '../src/sim/vehicle.js';
import { TrafficLightManager } from '../src/sim/trafficLights.js';
import { SimulationWorld } from '../src/sim/world.js';
import { JunctionFlowMonitor } from '../src/sim/junctionMetrics.js';
import { HumanPerception } from '../src/ai/perception.js';
import { Pedestrian } from '../src/ped/pedestrian.js';
import { ParallelSimulationWorld } from '../src/parallel/parallelWorld.js';
import {
  PED_STATE_SIDEWALK,
  PED_STATE_WAIT,
  PED_STATE_CROSSING,
} from '../src/parallel/protocol.js';

function isInsideAnyCrosswalk(crosswalks, x, y, pad = 0.6) {
  for (let i = 0; i < crosswalks.length; i++) {
    const cw = crosswalks[i];
    const dx = x - cw.cx;
    const dy = y - cw.cy;
    const along = Math.abs(dx * cw.ux + dy * cw.uy);
    const lat = Math.abs(dx * cw.nx + dy * cw.ny);
    if (along <= cw.length * 0.5 + pad && lat <= cw.width * 0.5 + pad) {
      return true;
    }
  }
  return false;
}

test('Map & graph invariants for metropolis_ring pedestrian networks', () => {
  for (const id of ['metropolis_ring']) {
    const scenario = createScenario(id);
    const cm = new CostMap(scenario);
    const g = scenario.sidewalkGraph;
    assert.ok(g && g.nodes.length > 50, `${id} must have a populated sidewalkGraph`);
    assert.ok(scenario.crosswalks.length >= 40, `${id} must have crosswalks`);

    if (id === 'metropolis_ring') {
      assert.equal(scenario.crosswalks.length, 168, 'metropolis_ring must have 168 crosswalks');
    }

    // Single connected component
    const visited = new Set([0]);
    const queue = [0];
    while (queue.length > 0) {
      const u = queue.shift();
      for (const adj of g.nodes[u].adj) {
        if (!visited.has(adj.to)) {
          visited.add(adj.to);
          queue.push(adj.to);
        }
      }
    }
    assert.equal(visited.size, g.nodes.length, `${id} sidewalkGraph must be fully connected`);

    // No sidewalk node inside roadway or building
    for (const n of g.nodes) {
      const idx = cm.idx(Math.floor(n.x / cm.cellSize), Math.floor(n.y / cm.cellSize));
      assert.equal(cm.walkable[idx], 0, `${id} node ${n.id} (${n.x},${n.y}) must not be on roadway`);
      assert.equal(cm.isBuilding[idx], 0, `${id} node ${n.id} (${n.x},${n.y}) must not be inside building`);
    }

    // All crosswalk wait points outside roadway & buildings
    for (const cw of scenario.crosswalks) {
      for (const [label, pt] of [['waitA', cw.waitA], ['waitB', cw.waitB]]) {
        const idx = cm.idx(Math.floor(pt.x / cm.cellSize), Math.floor(pt.y / cm.cellSize));
        assert.equal(cm.walkable[idx], 0, `${id} cw ${cw.id} ${label} must be off roadway`);
        assert.equal(cm.isBuilding[idx], 0, `${id} cw ${cw.id} ${label} must be off building`);
      }
    }
  }
});

test('Law-abiding pedestrians stay on sidewalks/crosswalks and obey pedestrian signals', () => {
  const world = new SimulationWorld({
    scenarioId: 'metropolis_ring',
    agentCount: 12,
    pedestrianCount: 28,
    seed: 2026,
  });
  const cm = world.costmap;
  const cws = world.scenario.crosswalks;

  let sidewalkViolations = 0;
  let signalViolations = 0;
  let waitSamples = 0;
  let crossSamples = 0;

  for (let step = 0; step < 20 * 60; step++) {
    world.step();
    for (const p of world.pedestrians) {
      if (p.state === PED_STATE_WAIT) waitSamples++;
      if (p.state === PED_STATE_CROSSING) crossSamples++;

      if (cm.isWalkableWorld(p.x, p.y) && !isInsideAnyCrosswalk(cws, p.x, p.y, 0.85)) {
        sidewalkViolations++;
      }

      if (p.state === PED_STATE_WAIT && p.activeCrosswalkId >= 0) {
        const cw = cws[p.activeCrosswalkId];
        if (cw && cm.isWalkableWorld(p.x, p.y)) {
          signalViolations++;
        }
      }
    }
  }

  assert.equal(sidewalkViolations, 0, `Expected 0 off-crosswalk roadway violations, got ${sidewalkViolations}`);
  assert.equal(signalViolations, 0, `Expected 0 waiting pedestrians stepping onto roadway, got ${signalViolations}`);
  assert.ok(waitSamples > 0 || crossSamples > 0, 'Expected pedestrians to interact with crosswalks');

  // Direct signal obedience check on a signalized crosswalk during dont_walk / clear
  const sigCw = world.scenario.crosswalks.find((cw) => cw.signalized);
  assert.ok(sigCw, 'Expected at least one signalized crosswalk in metropolis_ring');
  const light = world.trafficLights.lights[sigCw.lightIdx];
  const cycleSec = world.trafficLights.getLightState(light, 0).cycleSec;
  // Force exact dont_walk time for sigCw
  let dontWalkT = -1;
  for (let t = 0; t < cycleSec; t += 0.25) {
    if (world.trafficLights.getCrosswalkPedSignal(sigCw, t) === 'dont_walk') {
      dontWalkT = t;
      break;
    }
  }
  assert.ok(dontWalkT >= 0, `Expected a dont_walk phase inside ${cycleSec}s cycle`);
  const canCrossDontWalk = world.pedestrianManager.canStartCrossing(
    sigCw,
    dontWalkT,
    world.trafficLights,
    world.spatialGrid,
    [],
    []
  );
  assert.equal(canCrossDontWalk, false, 'Pedestrian must not start crossing during dont_walk');

  let clearT = -1;
  for (let t = 0; t < cycleSec; t += 0.25) {
    if (world.trafficLights.getCrosswalkPedSignal(sigCw, t) === 'clear') {
      clearT = t;
      break;
    }
  }
  assert.ok(clearT >= 0, `Expected a clear phase inside ${cycleSec}s cycle`);
  assert.equal(
    world.pedestrianManager.canStartCrossing(sigCw, clearT, world.trafficLights, world.spatialGrid, [], []),
    false,
    'Pedestrian must not start crossing during clear phase'
  );

  let walkT = -1;
  for (let t = 0; t < cycleSec; t += 0.25) {
    if (world.trafficLights.getCrosswalkPedSignal(sigCw, t) === 'walk') {
      walkT = t;
      break;
    }
  }
  assert.ok(walkT >= 0 && light, `Expected a walk phase inside ${cycleSec}s cycle`);
  assert.equal(
    world.pedestrianManager.canStartCrossing(sigCw, walkT, world.trafficLights, world.spatialGrid, [], []),
    true,
    'Pedestrian should cross on empty walk phase'
  );
});

test('Vehicle perception sees unoccluded pedestrians with delay, occludes behind buildings, and excludes them from stationaryMemory', () => {
  const scenario = createScenario('metropolis_ring');
  const cm = new CostMap(scenario);
  const perception = new HumanPerception(cm, 42);
  const driver = { ...DRIVER_PRESETS.balanced, reactionDelay: 0.3 };

  // Dynamically pick a signalized 4-way intersection crosswalk and its adjacent building/outer lane
  const sigCw = scenario.crosswalks.find((cw) => cw.signalized && cw.walkAxis === 'ew' && cw.cy < scenario.trafficLights[cw.lightIdx].y);
  assert.ok(sigCw, 'Expected a signalized EW crosswalk on metropolis_ring');
  const light = scenario.trafficLights[sigCw.lightIdx];
  const laneW = light.ewHalfRoad / light.ewLanesPerDir;
  const egoY = light.y + light.ewHalfRoad - laneW * 0.5;
  const egoX = light.x - light.nsHalfRoad - 18.0;
  const ego = new Vehicle({ x: egoX, y: egoY, theta: 0, v: 6.0 });

  // Hidden pedestrian inside/behind nearest building north of Ego (guaranteed blocked by building wall)
  const nearBld = scenario.buildings
    .map((poly) => {
      const xs = poly.map((p) => p[0]);
      const ys = poly.map((p) => p[1]);
      return { minX: Math.min(...xs), maxX: Math.max(...xs), minY: Math.min(...ys), maxY: Math.max(...ys) };
    })
    .find((b) => b.minX < egoX && b.maxX > egoX - 4 && b.maxY < light.y - light.ewHalfRoad);
  assert.ok(nearBld, 'Expected a building north of the eastbound approach');
  const hiddenPed = new Pedestrian({
    id: 'ped-h',
    idNum: 1,
    x: (nearBld.minX + nearBld.maxX) * 0.5,
    y: nearBld.minY + (nearBld.maxY - nearBld.minY) * 0.5,
    vx: 0,
    vy: 0,
    state: PED_STATE_SIDEWALK,
  });
  // Visible pedestrian waiting at curb of the signalized crosswalk
  const waitPed = new Pedestrian({
    id: 'ped-w',
    idNum: 2,
    x: sigCw.waitA.x,
    y: sigCw.waitA.y,
    vx: 0,
    vy: 0,
    state: PED_STATE_WAIT,
    activeCrosswalkId: sigCw.id,
  });

  const p0 = perception.update(0.0, 0.05, ego, [], [], driver, null, null, [hiddenPed, waitPed], null);
  assert.equal(p0.visiblePedIds.has('ped-h'), false, 'Building must occlude hidden pedestrian');
  assert.equal(p0.visiblePedIds.has('ped-w'), true, 'Unoccluded curb pedestrian must be visible');
  assert.equal(perception.stationaryMemory.has('ped-w'), false, 'Waiting pedestrian must never enter stationaryMemory');

  // Verify reaction delay on a >10m pedestrian ahead in the same lane
  const farStartX = egoX + 18.0;
  const farPed = new Pedestrian({ id: 'ped-f', idNum: 3, x: farStartX, y: egoY, vx: 1.5, vy: 0, state: PED_STATE_CROSSING });
  perception.update(0.1, 0.1, ego, [], [], driver, null, null, [farPed], null);
  farPed.x = farStartX + 5.0;
  const pLater = perception.update(0.45, 0.15, ego, [], [], driver, null, null, [farPed], null);
  const seen = pLater.pedestrians.find((p) => p.id === 'ped-f');
  assert.ok(seen, 'Visible crossing pedestrian should be in perceived pedestrians');
  assert.ok(
    seen.x < farStartX + 2.5,
    `Expected delayed pedestrian position near ${farStartX.toFixed(1)}m rather than ${(farStartX + 5.0).toFixed(1)}m, got ${seen.x}`
  );
  assert.equal(perception.stationaryMemory.size, 0, 'Pedestrians must never pollute stationaryMemory');
});

test('Outer-lane vehicle cruising past sidewalk walkers does not phantom-brake', () => {
  const world = new SimulationWorld({
    scenarioId: 'metropolis_ring',
    agentCount: 1,
    pedestrianCount: 0,
    autoRotateGoal: false,
    seed: 2026,
  });
  world.stalledCars = [];
  world.setTrafficLightsEnabled(false);
  const lane = (world.scenario.lanes || []).find(
    (l) => !l.level && l.isTwoWay && Math.abs(l.dirY) < 1e-6 && l.dirX > 0 && Math.hypot(l.x2 - l.x1, l.y2 - l.y1) >= 100
  );
  assert.ok(lane, 'Expected a straight >=100m horizontal two-way L0 road on metropolis_ring');
  const halfRoad = lane.width * 0.5;
  const laneW = halfRoad / lane.lanesPerDir;
  const egoY = lane.y1 + halfRoad - laneW * 0.5;
  const sidewalkY = lane.y1 + halfRoad + 1.65;
  const startX = lane.x1 + 20.0;
  const goalX = lane.x1 + 85.0;

  world.ego.x = startX;
  world.ego.y = egoY;
  world.ego.theta = 0;
  world.ego.v = 7.5;
  world.setGoal(goalX, egoY, 5.2);

  // Place 6 sidewalk walkers strictly on the south sidewalk
  const walkers = [];
  for (let i = 0; i < 6; i++) {
    walkers.push(
      new Pedestrian({
        id: `ped-sw-${i}`,
        idNum: i + 1,
        x: startX + 12.0 + i * 6.5,
        y: sidewalkY,
        vx: 1.35,
        vy: 0,
        v: 1.35,
        theta: 0,
        state: PED_STATE_SIDEWALK,
        routeNodes: [],
      })
    );
  }
  world.pedestrianManager.pedestrians = walkers;
  world.pedestrianManager.step = () => {};

  let minV = Infinity;
  let pedYieldModeFrames = 0;
  for (let i = 0; i < 60 * 6; i++) {
    world.step();
    if (world.ego.v < minV) minV = world.ego.v;
    if (world.egoController.mode === '礼让行人') pedYieldModeFrames++;
    if (world.ego.x >= goalX - 8.0) break;
  }

  assert.ok(minV > 5.0, `Expected steady outer-lane cruise past sidewalk walkers (minV > 5.0), got ${minV.toFixed(2)}`);
  assert.equal(pedYieldModeFrames, 0, `Expected 0 pedestrian yield frames for sidewalk walkers, got ${pedYieldModeFrames}`);
  assert.equal(world.stats.pedestrianCollisions, 0);
});

test('Vehicle yields smoothly at crosswalk for crossing pedestrian without swerving or colliding', () => {
  // Part A: straight approach
  {
    const world = new SimulationWorld({
      scenarioId: 'metropolis_ring',
      agentCount: 1,
      pedestrianCount: 0,
      autoRotateGoal: false,
      seed: 2026,
    });
    world.stalledCars = [];
    world.setTrafficLightsEnabled(false);
    const cw = world.scenario.crosswalks.find((c) => {
      if (c.walkAxis !== 'ns' || c.lightIdx < 0) return false;
      const light = world.trafficLights.lights[c.lightIdx];
      return light && light.ewLanesPerDir >= 2 && c.cx < light.x;
    });
    assert.ok(cw, 'Expected a west-arm NS crosswalk at a signalized intersection on metropolis_ring');
    const light = world.trafficLights.lights[cw.lightIdx];
    const laneW = light.ewHalfRoad / light.ewLanesPerDir;
    const egoY = light.y + light.ewHalfRoad - laneW * 0.5;
    world.ego.x = cw.cx - 21.0;
    world.ego.y = egoY;
    world.ego.theta = 0;
    world.ego.v = 7.0;
    world.setGoal(cw.cx + 62.0, egoY, 5.2);

    const ped = new Pedestrian({
      id: 'ped-cross-1',
      idNum: 1,
      x: cw.cx,
      y: light.y + light.ewHalfRoad + 0.4,
      vx: 0,
      vy: -1.6,
      v: 1.6,
      theta: -Math.PI * 0.5,
      state: PED_STATE_CROSSING,
      activeCrosswalkId: cw.id,
    });
    const pedDoneY = light.y - light.ewHalfRoad - 1.5;
    world.pedestrianManager.pedestrians = [ped];
    world.pedestrianManager.step = (dt) => {
      if (ped.y > pedDoneY) {
        ped.y += ped.vy * dt;
      } else {
        ped.vx = 0;
        ped.vy = 0;
        ped.v = 0;
        ped.state = PED_STATE_SIDEWALK;
        ped.activeCrosswalkId = -1;
      }
    };

    let minV = Infinity;
    let wrongFrames = 0;
    for (let i = 0; i < 60 * 16; i++) {
      world.step();
      if (world.ego.v < minV) minV = world.ego.v;
      if (world.costmap.isWrongWay(world.ego.x, world.ego.y, world.ego.theta)) wrongFrames++;
    }
    assert.equal(world.stats.pedestrianCollisions, 0, 'Straight crosswalk yield must have 0 pedestrian collisions');
    assert.equal(wrongFrames, 0, `Expected 0 wrong-way frames during pedestrian yield, got ${wrongFrames}`);
    assert.ok(minV < 3.5, `Expected vehicle to slow/stop for crossing pedestrian, got minV=${minV.toFixed(2)}`);
    assert.ok(world.ego.x > cw.cx + 10.0, `Expected vehicle to resume after pedestrian cleared, ended at x=${world.ego.x.toFixed(1)}`);
  }

  // Part B: green left turn across exit crosswalk
  {
    const world = new SimulationWorld({
      scenarioId: 'metropolis_ring',
      agentCount: 1,
      pedestrianCount: 0,
      autoRotateGoal: false,
      seed: 2026,
    });
    world.stalledCars = [];
    world.setTrafficLightsEnabled(true);
    const lightIdx = world.trafficLights.lights.findIndex((l) => l.ewLanesPerDir >= 3 && l.nsLanesPerDir >= 3);
    assert.ok(lightIdx >= 0, 'Expected a 3x3+ signalized intersection on metropolis_ring');
    const light = world.trafficLights.lights[lightIdx];
    const eastApp = light.approaches.find((a) => a.axis === 'ew' && a.nx > 0.9);
    const cw = world.scenario.crosswalks.find((c) => c.lightIdx === lightIdx && c.walkAxis === 'ew' && c.cy < light.y);
    assert.ok(eastApp && cw, 'Expected eastbound approach and north exit crosswalk');

    const cycleSec = world.trafficLights.getLightState(light, 0).cycleSec;
    let leftGreenT = -1;
    for (let t = 0; t < cycleSec; t += 0.25) {
      if (world.trafficLights.getLightState(light, t).ewDir.left === 'green') {
        leftGreenT = t + 0.1;
        break;
      }
    }
    assert.ok(leftGreenT >= 0, 'Expected an EW left-turn green phase');
    world.simTime = leftGreenT;

    const ewLaneW = light.ewHalfRoad / light.ewLanesPerDir;
    const nsLaneW = light.nsHalfRoad / light.nsLanesPerDir;
    world.ego.x = eastApp.x - 14.0;
    world.ego.y = light.y + ewLaneW * 0.5;
    world.ego.theta = 0;
    world.ego.v = 6.0;
    world.setGoal(light.x + nsLaneW * 0.5, cw.cy - 45.0, 5.2);

    const ped = new Pedestrian({
      id: 'ped-turn-1',
      idNum: 2,
      x: light.x + light.nsHalfRoad + 0.8,
      y: cw.cy,
      vx: -1.5,
      vy: 0,
      v: 1.5,
      theta: Math.PI,
      state: PED_STATE_CROSSING,
      activeCrosswalkId: cw.id,
    });
    const pedDoneX = light.x - light.nsHalfRoad - 1.2;
    world.pedestrianManager.pedestrians = [ped];
    world.pedestrianManager.step = (dt) => {
      if (ped.x > pedDoneX) {
        ped.x += ped.vx * dt;
      } else {
        ped.vx = 0;
        ped.vy = 0;
        ped.v = 0;
        ped.state = PED_STATE_SIDEWALK;
        ped.activeCrosswalkId = -1;
      }
    };

    for (let i = 0; i < 60 * 18; i++) {
      world.step();
    }
    assert.equal(world.stats.pedestrianCollisions, 0, 'Green-turn exit crosswalk yield must have 0 pedestrian collisions');
    assert.ok(world.ego.y < cw.cy - 4.0, `Expected turning car to clear north crosswalk after ped passed, ended at y=${world.ego.y.toFixed(1)}`);
  }
});

// Note: the SAB 240-car + 80-ped bounds/pedestrian audit runs inside tests/parallel.test.mjs's
// identical 45s metropolis_ring (seed=2026, 4 workers SAB) run; keep the non-SAB (Msg) transport test here.
describe('metropolis_ring 240-car pedestrian stress tests', { concurrency: true }, () => {
  for (const useSharedBuffer of [false]) {
    const mode = useSharedBuffer ? 'SAB' : 'Msg';
    test(`metropolis_ring (240 cars + 80 peds, 4 workers ${mode}) reaches requested scale and stays valid, finite, and deadlock-free`, heavyTestOptions(), async () => {
      const world = await ParallelSimulationWorld.create({
        scenarioId: 'metropolis_ring',
        agentCount: 240,
        pedestrianCount: 80,
        workerCount: 4,
        useSharedBuffer,
        seed: 2026,
        exportAllPlans: false,
        exportInspectedOverlay: false,
      });
      try {
        world.setTrafficLightsEnabled(true);
        const initialCount = world.getAllAgents().length;
        assert.ok(initialCount >= 100 && initialCount <= 240, `Expected 100..240 spawned agents (${mode}), got ${initialCount}`);
        assert.equal(world.pedestrians.length, 80, `Expected 80 spawned pedestrians (${mode}), got ${world.pedestrians.length}`);
        assert.equal(world.stats.totalAgents, initialCount, `Expected stats.totalAgents === initialCount (${mode})`);
        assert.equal(world.stats.totalPedestrians, 80, `Expected stats.totalPedestrians === 80 (${mode})`);

        const monitor = new JunctionFlowMonitor(world.scenario, { lightsEnabled: true });
        for (let step = 0; step < 15 * 60; step++) {
          await world.step();
          if (step % 15 === 0) {
            monitor.sample(world.getAllAgents(), 0.25, true, world.simTime, world.trafficLights);
          }
        }
        const { worldWidth, worldHeight, numLevels, crosswalks } = world.scenario;
        const agents = world.getAllAgents();
        assert.ok(agents.length >= 180 && agents.length <= 240, `Expected 180..240 agents after simulation (${mode}), got ${agents.length}`);
        for (const a of agents) {
          const v = a.vehicle;
          assert.ok(
            Number.isFinite(v.x) && Number.isFinite(v.y) && Number.isFinite(v.theta) &&
              Number.isFinite(v.v) && Number.isFinite(v.delta) && Number.isFinite(v.level),
            `Invalid vehicle state for ${v.id} (${mode})`
          );
          assert.ok(
            v.level >= 0 && v.level < Math.max(1, numLevels) &&
              v.x >= 0 && v.x <= worldWidth && v.y >= 0 && v.y <= worldHeight,
            `Out-of-range vehicle state for ${v.id} (${mode}): level=${v.level}, x=${v.x}, y=${v.y}`
          );
        }
        const pedestrians = world.pedestrians;
        assert.equal(pedestrians.length, 80, `Expected 80 pedestrians after simulation (${mode})`);
        const validPedStates = [PED_STATE_SIDEWALK, PED_STATE_WAIT, PED_STATE_CROSSING];
        for (const p of pedestrians) {
          assert.ok(
            Number.isFinite(p.x) && Number.isFinite(p.y) && Number.isFinite(p.vx) && Number.isFinite(p.vy),
            `Invalid pedestrian state for ${p.id} (${mode})`
          );
          assert.ok(
            validPedStates.includes(p.state) &&
              p.activeCrosswalkId >= -1 && p.activeCrosswalkId < crosswalks.length &&
              p.x >= 0 && p.x <= worldWidth && p.y >= 0 && p.y <= worldHeight,
            `Out-of-range pedestrian state for ${p.id} (${mode}): state=${p.state}, cw=${p.activeCrosswalkId}, x=${p.x}, y=${p.y}`
          );
        }
        const summary = monitor.getSummary({ jamThresholdSec: 7.5 });
        assert.equal(world.stats.pedestrianCollisions, 0, `Expected 0 pedestrian collisions (${mode}), got ${world.stats.pedestrianCollisions}`);
        assert.equal(summary.deadlockedCount, 0, `Expected 0 deadlocked junctions (${mode}), got ${summary.deadlockedCount}`);
      } finally {
        await world.destroy();
      }
    });
  }
});

test('ParallelSimulationWorld dynamic worker scaling (2 -> 4 -> 1) stays bit-exact with active pedestrians', async (t) => {
  const opts = {
    scenarioId: 'metropolis_ring',
    agentCount: 16,
    pedestrianCount: 28,
    workerCount: 2,
    useSharedBuffer: true,
    seed: 2026,
  };
  const world = await ParallelSimulationWorld.create(opts);
  t.after(() => world.destroy());
  const ref = await ParallelSimulationWorld.create(opts);
  t.after(() => ref.destroy());

  const snap = (w) => ({
    cars: w.getAllAgents().map(({ vehicle: v }) => [v.id, v.x, v.y, v.theta, v.v, v.delta]),
    peds: w.pedestrians.map((p) => [p.id, p.x, p.y, p.vx, p.vy, p.state]),
  });

  for (let i = 0; i < 20; i++) {
    await Promise.all([world.step(), ref.step()]);
    assert.deepEqual(snap(world), snap(ref));
  }
  await world.setWorkerCount(4);
  for (let i = 0; i < 20; i++) {
    await Promise.all([world.step(), ref.step()]);
    assert.deepEqual(snap(world), snap(ref));
  }
  await world.setWorkerCount(1);
  for (let i = 0; i < 20; i++) {
    await Promise.all([world.step(), ref.step()]);
    assert.deepEqual(snap(world), snap(ref));
  }
});
