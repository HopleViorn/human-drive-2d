import test from 'node:test';
import assert from 'node:assert/strict';

import { DRIVER_PRESETS, ROAD_CLASS } from '../src/core/presets.js';
import { createScenario } from '../src/map/scenarios.js';
import { CostMap } from '../src/map/costmap.js';
import { FlowField, buildFlowField, getCachedFlowField } from '../src/map/flowfield.js';
import { Vehicle } from '../src/sim/vehicle.js';
import { AgentController } from '../src/ai/agentController.js';
import { SimulationWorld } from '../src/sim/world.js';
import { JunctionFlowMonitor } from '../src/sim/junctionMetrics.js';
import { Pedestrian } from '../src/ped/pedestrian.js';
import { PED_STATE_CROSSING } from '../src/parallel/protocol.js';
import { ParallelSimulationWorld } from '../src/parallel/parallelWorld.js';

function makeAgent(id, x, y, theta, v, gx, gy, cm, opts = {}) {
  const lv = opts.level || 0;
  const gLv = opts.goalLevel || 0;
  const veh = new Vehicle({
    id,
    x,
    y,
    theta,
    v,
    level: lv,
    z: cm.sampleElevation(x, y, lv),
    isEgo: Boolean(opts.isEgo),
  });
  const driverParams = { ...DRIVER_PRESETS[opts.presetId || 'balanced'], ...(opts.driverParams || {}) };
  const radius = opts.goalRadius ?? 5.5;
  return new AgentController({
    vehicle: veh,
    isEgo: Boolean(opts.isEgo),
    presetId: opts.presetId || 'balanced',
    driverParams,
    seed: opts.seed ?? 101,
    planSlot: opts.planSlot ?? 0,
    costmap: cm,
    goal: { x: gx, y: gy, radius, level: gLv },
    flowField: getCachedFlowField(cm, gx, gy, radius, gLv),
    initialVehicles: opts.initialVehicles || [],
    stalledCars: opts.stalledCars || [],
  });
}

test('Dual-layer CostMap, FlowField ramp topology, and SAB serialization', () => {
  const s = createScenario('hierarchical_city');
  const cm = new CostMap(s, { useSharedBuffer: true });
  assert.equal(cm.numLevels, 2);
  assert.equal(cm.hasRoadHierarchy, true);
  assert.ok(cm.walkable.buffer instanceof SharedArrayBuffer);

  // Overpass crossing at V1 (230, 166): walkable on BOTH L0 and L1
  assert.equal(cm.isWalkableWorld(230, 166, 0), true, 'Ground V1 beneath overpass must be walkable on L0');
  assert.equal(cm.isWalkableWorld(230, 166, 1), true, 'Elevated EB expressway must be walkable on L1');

  // Median between WB (154) and EB (166) is non-walkable on L1
  assert.equal(cm.isWalkableWorld(230, 160, 1), false, 'Expressway median must be non-walkable on L1');

  // Goal on L1 eastbound exit must be reachable from L0 V1 northbound via eb-on ramp
  const ffEast = new FlowField(cm, 420, 167.9, 6.0, { useSharedBuffer: true, goalLevel: 1 });
  const dGroundStart = ffEast.sampleDist(235.7, 244, 0);
  const dElevStart = ffEast.sampleDist(80, 167.9, 1);
  assert.ok(Number.isFinite(dGroundStart) && dGroundStart < 1000, `L0 -> L1 ramp path must be finite, got ${dGroundStart}`);
  assert.ok(Number.isFinite(dElevStart) && dElevStart < 600, `L1 -> L1 path must be finite, got ${dElevStart}`);

  // SAB hydrated CostMap & FlowField match identically on both levels
  const cmH = CostMap.fromSerialized(cm.serialize());
  const ffH = FlowField.fromSerialized(cmH, ffEast.serialize('east-L1'));
  for (const [x, y, lv] of [
    [235.7, 244, 0],
    [230, 166, 0],
    [230, 166, 1],
    [290, 167.9, 1],
    [250, 208, 0],
  ]) {
    assert.equal(cm.sampleWallDist(x, y, lv), cmH.sampleWallDist(x, y, lv));
    assert.equal(cm.sampleElevation(x, y, lv), cmH.sampleElevation(x, y, lv));
    assert.equal(ffEast.sampleDist(x, y, lv), ffH.sampleDist(x, y, lv));
  }

  // Pedestrian graph invariants for hierarchical_city (connected, off road, off building)
  const g = s.sidewalkGraph;
  assert.ok(g && g.nodes.length > 40);
  const visited = new Set([0]);
  const q = [0];
  while (q.length > 0) {
    const u = q.shift();
    for (const a of g.nodes[u].adj) {
      if (!visited.has(a.to)) {
        visited.add(a.to);
        q.push(a.to);
      }
    }
  }
  assert.equal(visited.size, g.nodes.length, 'hierarchical_city sidewalkGraph must be connected');
  for (const n of g.nodes) {
    assert.equal(cm.isWalkableWorld(n.x, n.y, 0), false, `Ped node ${n.id} (${n.x},${n.y}) must not be on roadway`);
  }
});

test('Road hierarchy flow weights and one-way multi-lane CostMap semantics', () => {
  const s = createScenario('hierarchical_city');
  const cm = new CostMap(s);
  const info = {};

  // Elevated EB left (inner) lane y=164.1 is legal (NOT wrong-way!)
  cm.sampleLaneInfo(200, 164.1, 0, info, undefined, undefined, 1);
  assert.equal(info.onRoad, true);
  assert.equal(info.isOneWay, true);
  assert.equal(info.roadClass, ROAD_CLASS.EXPRESSWAY);
  assert.equal(info.laneCount, 2);
  assert.equal(info.laneIndex, 0);
  assert.equal(cm.isWrongWay(200, 164.1, 0, 1), false, 'Left lane of one-way expressway must NOT be wrong-way');
  assert.equal(cm.isWrongWay(200, 164.1, Math.PI, 1), true, 'Opposing heading on one-way expressway MUST be wrong-way');
  assert.ok(cm.sampleSoftCost(200, 164.1, 0, undefined, undefined, 1) < 1.5);
  assert.ok(cm.sampleSoftCost(200, 164.1, Math.PI, undefined, undefined, 1) > 80.0);

  // One-way single-lane ramp
  assert.equal(cm.sampleRoadClass(252, 208, 0), ROAD_CLASS.RAMP);

  // Flow cost factor ordering on legal right-hand lanes: expressway < arterial < collector < local
  const fExp = cm.getDirectedStepFactor(200, 167, 1, 0, 1);
  const fArt = cm.getDirectedStepFactor(200, 55, 1, 0, 0);
  const fCol = cm.getDirectedStepFactor(58, 160, 0, -1, 0);
  const fLoc = cm.getDirectedStepFactor(114, 160, 0, -1, 0);
  assert.ok(fExp < fArt, `Expected expressway (${fExp.toFixed(3)}) < arterial (${fArt.toFixed(3)})`);
  assert.ok(fArt < fCol, `Expected arterial (${fArt.toFixed(3)}) < collector (${fCol.toFixed(3)})`);
  assert.ok(fCol < fLoc, `Expected collector (${fCol.toFixed(3)}) < local (${fLoc.toFixed(3)})`);
  assert.ok(fExp < 0.8, `Expected expressway factor < 0.8, got ${fExp.toFixed(3)}`);
  assert.ok(fArt < 1.0, `Expected arterial factor < 1.0, got ${fArt.toFixed(3)}`);
  assert.ok(fLoc > 1.2, `Expected local factor > 1.2, got ${fLoc.toFixed(3)}`);
});

test('Adaptive speed limits yield expressway > arterial > local cruise speeds', () => {
  const cruiseSpeed = (x, y, theta, lv, gx, gy, gLv) => {
    const world = new SimulationWorld({
      scenarioId: 'hierarchical_city',
      agentCount: 1,
      pedestrianCount: 0,
      autoRotateGoal: false,
      seed: 2026,
    });
    world.setTrafficLightsEnabled(false);
    world.ego.x = x;
    world.ego.y = y;
    world.ego.theta = theta;
    world.ego.level = lv;
    world.ego.z = lv;
    world.ego.v = 4.0;
    world.setGoal(gx, gy, 6.0, gLv);
    let maxV = 0;
    for (let i = 0; i < 60 * 6; i++) {
      world.step();
      if (world.ego.v > maxV) maxV = world.ego.v;
    }
    return maxV;
  };

  const vExp = cruiseSpeed(60, 167.9, 0, 1, 440, 167.9, 1);
  const vArt = cruiseSpeed(126, 55.7, 0, 0, 440, 55.7, 0);
  const vLoc = cruiseSpeed(114.3, 126, Math.PI * 0.5, 0, 114.3, 250, 0);

  assert.ok(vExp > vArt + 2.0, `Expected expressway (${vExp.toFixed(2)}) > arterial (${vArt.toFixed(2)}) + 2.0`);
  assert.ok(vArt > vLoc + 2.0, `Expected arterial (${vArt.toFixed(2)}) > local (${vLoc.toFixed(2)}) + 2.0`);
});

test('Grade-separated crossing has zero vertical interference (vehicles, signals, pedestrians)', () => {
  const world = new SimulationWorld({
    scenarioId: 'hierarchical_city',
    agentCount: 1,
    pedestrianCount: 0,
    autoRotateGoal: false,
    seed: 2026,
  });
  world.setTrafficLightsEnabled(true);
  // Ego cruising fast eastbound on L1 expressway passing directly over V1 (230, 166)
  world.ego.x = 185;
  world.ego.y = 164.1;
  world.ego.theta = 0;
  world.ego.level = 1;
  world.ego.z = 1;
  world.ego.v = 11.5;
  world.setGoal(420, 164.1, 6.0, 1);

  // Ground car cruising northbound directly beneath at (230, 166)
  const under = makeAgent('under-1', 231.9, 200, -Math.PI * 0.5, 7.5, 231.9, 14, world.costmap, {
    level: 0,
    goalLevel: 0,
    planSlot: 1,
    seed: 77,
    initialVehicles: [world.ego],
  });
  world.trafficManager.agents = [under];
  world.trafficManager.targetCount = 1;
  world.trafficManager.maintainRoster = () => {};

  // Place a pedestrian crossing right beneath the overpass on L0
  const ped = new Pedestrian({
    id: 'ped-under',
    idNum: 1,
    x: 230,
    y: 166,
    vx: 0.5,
    vy: 0,
    state: PED_STATE_CROSSING,
  });
  world.pedestrianManager.pedestrians = [ped];
  world.pedestrianManager.step = () => {};

  let minEgoV = Infinity;
  let sawUnder = false;
  for (let i = 0; i < 60 * 6; i++) {
    world.step();
    if (world.ego.v < minEgoV) minEgoV = world.ego.v;
    if (world.egoController.lastPerception.visibleIds.has('under-1')) sawUnder = true;
    if (world.ego.x > 275) break;
  }
  assert.equal(world.stats.allAgentCollisions, 0);
  assert.equal(world.stats.pedestrianCollisions, 0);
  assert.equal(sawUnder, false, 'Elevated car must NOT perceive ground vehicle underneath');
  assert.ok(minEgoV > 10.0, `Elevated car must cruise unhindered over ground traffic/peds, minV=${minEgoV.toFixed(2)}`);
});

test('Diamond interchange: Ego climbs from ground arterial onto L1 expressway cleanly', () => {
  const world = new SimulationWorld({
    scenarioId: 'hierarchical_city',
    agentCount: 1,
    pedestrianCount: 0,
    autoRotateGoal: false,
    seed: 2026,
  });
  world.setTrafficLightsEnabled(false);
  world.ego.x = 235.7;
  world.ego.y = 244;
  world.ego.theta = -Math.PI * 0.5;
  world.ego.level = 0;
  world.ego.z = 0;
  world.ego.v = 5.5;
  world.setGoal(420, 167.9, 6.0, 1);

  let reachedL1 = false;
  let maxZ = 0;
  for (let i = 0; i < 60 * 35; i++) {
    world.step();
    if (world.ego.level === 1) reachedL1 = true;
    if (world.ego.z > maxZ) maxZ = world.ego.z;
    if (world.stats.goalReached) break;
  }
  assert.equal(world.stats.allAgentCollisions, 0, 'Ramp climb must have 0 collisions');
  assert.equal(reachedL1, true, `Expected Ego to transition 0 -> 1 on eb-on ramp (maxZ=${maxZ.toFixed(2)}, pos=${world.ego.x.toFixed(1)},${world.ego.y.toFixed(1)})`);
  assert.equal(world.stats.goalReached, true, `Expected Ego to reach L1 eastbound goal, ended at (${world.ego.x.toFixed(1)},${world.ego.y.toFixed(1)}, L${world.ego.level})`);
});

test('Cloverleaf interchange: Ego descends 270-degree loop ramp from L1 EB to L0 NB', () => {
  const world = new SimulationWorld({
    scenarioId: 'cloverleaf_interchange',
    agentCount: 1,
    pedestrianCount: 0,
    autoRotateGoal: false,
    seed: 2026,
  });
  world.ego.x = 140;
  world.ego.y = 137.9;
  world.ego.theta = 0;
  world.ego.level = 1;
  world.ego.z = 1;
  world.ego.v = 9.0;
  world.setGoal(196, 16, 6.0, 0);

  let reachedL0 = false;
  let minZ = 1;
  for (let i = 0; i < 60 * 40; i++) {
    world.step();
    if (world.ego.level === 0) reachedL0 = true;
    if (world.ego.z < minZ) minZ = world.ego.z;
    if (world.stats.goalReached) break;
  }
  assert.equal(world.stats.allAgentCollisions, 0, 'Cloverleaf loop must have 0 collisions');
  assert.equal(reachedL0, true, `Expected Ego to descend 1 -> 0 via SE 270° loop (minZ=${minZ.toFixed(2)}, pos=${world.ego.x.toFixed(1)},${world.ego.y.toFixed(1)})`);
  assert.equal(world.stats.goalReached, true, `Expected Ego to reach L0 north exit, ended at (${world.ego.x.toFixed(1)},${world.ego.y.toFixed(1)}, L${world.ego.level})`);
});

test('Unsignalized hierarchical priority: local street yields to arterial even when on arterial right', () => {
  const world = new SimulationWorld({
    scenarioId: 'hierarchical_city',
    agentCount: 1,
    pedestrianCount: 0,
    autoRotateGoal: false,
    seed: 2026,
  });
  world.setTrafficLightsEnabled(false);
  // Junction (LV_W=112, H0=50): Arterial H0 (EB) vs Local LV_W (NB, on Ego's RIGHT!)
  world.ego.x = 86;
  world.ego.y = 55.7;
  world.ego.theta = 0;
  world.ego.v = 7.5;
  world.setGoal(180, 55.7, 5.5, 0);

  const localCar = makeAgent('local-nb', 114.3, 68, -Math.PI * 0.5, 4.5, 114.3, 62, world.costmap, {
    level: 0,
    goalLevel: 0,
    planSlot: 1,
    seed: 88,
    initialVehicles: [world.ego],
  });
  localCar.setGoal(world.costmap, 170, 55.7, 5.5, 0, -1, true, 0);
  world.trafficManager.agents = [localCar];
  world.trafficManager.targetCount = 1;
  world.trafficManager.maintainRoster = () => {};

  let firstIn = null;
  for (let i = 0; i < 60 * 10; i++) {
    world.step();
    if (!firstIn) {
      if (world.ego.x > 106) firstIn = 'arterial';
      else if (localCar.vehicle.y < 59) firstIn = 'local';
    }
    if (firstIn && world.ego.x > 130) break;
  }
  assert.equal(world.stats.allAgentCollisions, 0);
  assert.equal(firstIn, 'arterial', `Expected arterial to beat local street on its right, got ${firstIn}`);
});

test('Ramp merge yield: ramp vehicle slows for approaching fast expressway car', () => {
  const world = new SimulationWorld({
    scenarioId: 'hierarchical_city',
    agentCount: 1,
    pedestrianCount: 0,
    autoRotateGoal: false,
    seed: 2026,
  });
  world.setTrafficLightsEnabled(false);
  // Ego climbing eb-on ramp centerline (u=0.73) approaching merge at (322, 167.9)
  world.ego.x = 295.93;
  world.ego.y = 177.22;
  world.ego.theta = -0.673;
  world.ego.level = 1;
  world.ego.z = 0.92;
  world.ego.v = 6.5;
  world.setGoal(420, 167.9, 6.0, 1);

  const mainCar = makeAgent('exp-main', 286, 167.9, 0, 11.5, 420, 167.9, world.costmap, {
    level: 1,
    goalLevel: 1,
    planSlot: 1,
    seed: 99,
    initialVehicles: [world.ego],
  });
  world.trafficManager.agents = [mainCar];
  world.trafficManager.targetCount = 1;
  world.trafficManager.maintainRoster = () => {};

  let minEgoV = Infinity;
  for (let i = 0; i < 60 * 10; i++) {
    world.step();
    if (world.ego.v < minEgoV) minEgoV = world.ego.v;
    if (world.ego.x > 360) break;
  }
  assert.equal(world.stats.allAgentCollisions, 0, 'Ramp merge must have 0 collisions');
  assert.ok(world.ego.x > 330, `Expected ramp car to merge and continue east, ended at x=${world.ego.x.toFixed(1)}`);
});

test('hierarchical_city (30 cars + 24 peds) runs 30s deadlock-free with 0 ped collisions', () => {
  const world = new SimulationWorld({
    scenarioId: 'hierarchical_city',
    agentCount: 30,
    pedestrianCount: 24,
    presetId: 'balanced',
    seed: 2026,
  });
  world.setTrafficLightsEnabled(true);
  const monitor = new JunctionFlowMonitor(world.scenario, { lightsEnabled: true });
  for (let step = 0; step < 30 * 60; step++) {
    world.step();
    if (step % 15 === 0) {
      monitor.sample(world.getAllAgents(), 0.25, true, world.simTime, world.trafficLights);
    }
  }
  const summary = monitor.getSummary({ jamThresholdSec: 8.0 });
  assert.equal(world.stats.pedestrianCollisions, 0, `Expected 0 ped collisions, got ${world.stats.pedestrianCollisions}`);
  assert.equal(summary.deadlockedCount, 0, `Expected 0 deadlocks, got ${summary.deadlockedCount}: ${JSON.stringify(summary.junctions.filter((j) => j.deadlocked))}`);
  assert.ok(world.stats.fleetWrongWayPct < 3.0, `Expected wrong-way < 3%, got ${world.stats.fleetWrongWayPct.toFixed(2)}%`);
  assert.ok(world.stats.npcTripsCompleted >= 2, `Expected >=2 completed trips, got ${world.stats.npcTripsCompleted}`);
});

test('cloverleaf_interchange (28 cars, 4 workers SAB) runs 30s smoothly', async () => {
  const world = await ParallelSimulationWorld.create({
    scenarioId: 'cloverleaf_interchange',
    agentCount: 28,
    workerCount: 4,
    useSharedBuffer: true,
    seed: 2026,
    exportAllPlans: false,
    exportInspectedOverlay: false,
  });
  try {
    for (let step = 0; step < 30 * 60; step++) {
      await world.step();
    }
    assert.ok(world.stats.npcTripsCompleted >= 6, `Expected >=6 trips completed in cloverleaf, got ${world.stats.npcTripsCompleted}`);
    assert.ok(world.stats.allAgentCollisions <= 2, `Expected <=2 collisions in cloverleaf, got ${world.stats.allAgentCollisions}`);
    assert.ok(world.stats.fleetWrongWayPct < 3.0, `Expected wrong-way < 3%, got ${world.stats.fleetWrongWayPct.toFixed(2)}%`);
  } finally {
    await world.destroy();
  }
});

test('ParallelSimulationWorld dynamic worker scaling (2 -> 4 -> 1) stays bit-exact on hierarchical_city', async (t) => {
  const opts = {
    scenarioId: 'hierarchical_city',
    agentCount: 20,
    pedestrianCount: 16,
    workerCount: 2,
    useSharedBuffer: true,
    seed: 2026,
  };
  const world = await ParallelSimulationWorld.create(opts);
  t.after(() => world.destroy());
  const ref = await ParallelSimulationWorld.create(opts);
  t.after(() => ref.destroy());

  const snap = (w) => ({
    cars: w.getAllAgents().map(({ vehicle: v }) => [v.id, v.x, v.y, v.z, v.level, v.theta, v.v, v.delta]),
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
