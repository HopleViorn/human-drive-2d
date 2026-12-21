import test from 'node:test';
import assert from 'node:assert/strict';

import { obbIntersect, twoCircleMinDist, wrapAngle, angleDiff } from '../src/core/math.js';
import { DRIVER_PRESETS, VEHICLE_PARAMS } from '../src/core/presets.js';
import { createScenario } from '../src/map/scenarios.js';
import { CostMap } from '../src/map/costmap.js';
import { buildFlowField } from '../src/map/flowfield.js';
import { Vehicle } from '../src/sim/vehicle.js';
import { HumanPerception } from '../src/ai/perception.js';
import { preparePredictedObstacles, evaluateDsfAtStep } from '../src/ai/dsf.js';
import { MPPIPlanner } from '../src/ai/mppi.js';
import { planHybridAStar } from '../src/ai/hybridAStar.js';
import { AgentController } from '../src/ai/agentController.js';
import { TrafficLightManager } from '../src/sim/trafficLights.js';
import { getCachedFlowField } from '../src/map/flowfield.js';
import { SimulationWorld } from '../src/sim/world.js';

test('OBB SAT collision detects overlap and separation', () => {
  const a = { x: 10, y: 10, theta: 0, length: 4.4, width: 1.9 };
  const b = { x: 13.0, y: 10.5, theta: 0.1, length: 4.4, width: 1.9 };
  const c = { x: 16.0, y: 10.5, theta: 0, length: 4.4, width: 1.9 };
  assert.equal(obbIntersect(a, b), true);
  assert.equal(obbIntersect(a, c), false);
  assert.ok(twoCircleMinDist(a, b) < 0);
  assert.ok(twoCircleMinDist(a, c) > 0);
});

test('Ackermann kinematics produces expected turn radius and smooth lag', () => {
  const v = new Vehicle({ x: 0, y: 0, theta: 0, v: 6.0, delta: 0.25 });
  const initTheta = v.theta;
  for (let i = 0; i < 60; i++) {
    v.step(0, 0, 1 / 60, VEHICLE_PARAMS);
  }
  const dTheta = wrapAngle(v.theta - initTheta);
  assert.ok(dTheta > 0.4, `expected positive heading turn in y-down coords, got ${dTheta}`);
  // First-order accel lag should prevent instantaneous jump from 0 to 3.4
  const v2 = new Vehicle({ x: 0, y: 0, theta: 0, v: 0, delta: 0 });
  v2.step(3.4, 0, 1 / 60, VEHICLE_PARAMS);
  assert.ok(v2.a > 0 && v2.a < 1.0, `expected lagged acceleration, got ${v2.a}`);
});

test('FlowField reaches goal with finite distances in all 4 scenarios', () => {
  const ids = ['five_way', 'stalled_overtake', 'blind_intersection', 'plaza_chaos'];
  for (const id of ids) {
    const scenario = createScenario(id);
    const cm = new CostMap(scenario);
    const ff = buildFlowField(cm, scenario.goal.x, scenario.goal.y, scenario.goal.radius);
    const dStart = ff.sampleDist(scenario.egoStart.x, scenario.egoStart.y);
    const dGoal = ff.sampleDist(scenario.goal.x, scenario.goal.y);
    assert.ok(Number.isFinite(dStart), `${id} start distance should be finite`);
    assert.ok(Number.isFinite(dGoal), `${id} goal distance should be finite`);
    assert.ok(dStart > dGoal + 20, `${id} start should be farther than goal (${dStart} vs ${dGoal})`);
    // Check neighbor near unwalkable curb never returns NaN/Infinity
    const g = ff.sampleGradient(scenario.egoStart.x, scenario.egoStart.y);
    assert.ok(Number.isFinite(g.x) && Number.isFinite(g.y));
    assert.ok(Math.abs(Math.hypot(g.x, g.y) - 1) < 0.05);
  }
});

test('Perception occlusion, reaction delay buffer, and phantom corner emitter', () => {
  const scenario = createScenario('blind_intersection');
  const cm = new CostMap(scenario);
  const perception = new HumanPerception(cm, 99);
  const driver = { ...DRIVER_PRESETS.balanced, reactionDelay: 0.3, phantomWeight: 1.2 };

  // Approach the blind corner from West
  const ego = new Vehicle({ x: 41.0, y: 44.8, theta: 0, v: 6.5 });
  // Place an NPC hidden behind the NW building corner
  const hiddenNpc = new Vehicle({ id: 'hidden-n', x: 54.0, y: 24.0, theta: Math.PI * 0.5, v: 6.0 });
  const p0 = perception.update(0, 0.06, ego, [hiddenNpc], [], driver);
  assert.equal(p0.visibleIds.has('hidden-n'), false, 'NPC behind NW building should be occluded');
  assert.ok(p0.phantoms.length >= 1, 'Blind corner should produce at least one phantom risk emitter');

  // Test reaction delay buffer with a visible car moving forward
  const visibleNpc = new Vehicle({ id: 'vis-1', x: 52.0, y: 44.8, theta: 0, v: 5.0 });
  perception.update(0.1, 0.1, ego, [visibleNpc], [], driver);
  visibleNpc.x = 60.0; // jumped ahead later
  const pLater = perception.update(0.45, 0.15, ego, [visibleNpc], [], driver);
  const seen = pLater.vehicles.find((v) => v.id === 'vis-1');
  assert.ok(seen, 'Visible car should appear in perceived vehicles');
  assert.ok(seen.x < 57.0, `Expected delayed position near 52m rather than instantaneous 60m, got ${seen.x}`);
});

test('DSF exhibits anisotropic front/rear/lateral asymmetry', () => {
  const obs = [{
    id: 'fast',
    x: 50,
    y: 40,
    theta: 0,
    v: 10.0,
    vx: 10.0,
    vy: 0,
    circleOffset: 1.15,
    circleRadius: 1.0,
    isStalled: false,
    isPhantom: false,
  }];
  const prep = preparePredictedObstacles(obs, 0);
  const front = evaluateDsfAtStep(56, 40, 0, 8, prep, 0, 1.0);
  const rear = evaluateDsfAtStep(44, 40, 0, 8, prep, 0, 1.0);
  const side = evaluateDsfAtStep(50, 44, 0, 8, prep, 0, 1.0);
  assert.ok(front.cost > rear.cost, `front risk (${front.cost}) should exceed rear risk (${rear.cost})`);
  assert.ok(front.cost > side.cost, `front risk (${front.cost}) should exceed side risk (${side.cost})`);
});

test('MPPI steers around an obstacle directly ahead without colliding', () => {
  const scenario = createScenario('stalled_overtake');
  const cm = new CostMap(scenario);
  const ff = buildFlowField(cm, scenario.goal.x, scenario.goal.y, scenario.goal.radius);
  const planner = new MPPIPlanner(77);
  const ego = new Vehicle({ x: 30, y: 40 + 4.4 * Math.sin(((30 - 60) / 60) * Math.PI) + 3.1, theta: 0, v: 6.5 });
  const obstacle = [{
    id: 'blk',
    x: ego.x + 11.0,
    y: ego.y,
    theta: 0,
    v: 0,
    vx: 0,
    vy: 0,
    circleOffset: 1.15,
    circleRadius: 1.0,
    isStalled: true,
    isPhantom: false,
  }];

  let minD = Infinity;
  for (let i = 0; i < 70; i++) {
    const res = planner.plan(ego, ff, cm, obstacle, DRIVER_PRESETS.balanced, { stalledAhead: true });
    for (let s = 0; s < 4; s++) {
      ego.step(res.accelCmd, res.steerRateCmd, 1 / 60, VEHICLE_PARAMS);
      minD = Math.min(minD, twoCircleMinDist(ego, obstacle[0]));
    }
  }
  assert.ok(minD > 0.15, `Expected clean clearance around stalled car, got minD=${minD.toFixed(2)}`);
  assert.ok(ego.x > 40, `Expected forward progress past obstacle, got x=${ego.x.toFixed(2)}`);
});

test('Hybrid A* escapes a dead-end trap using reverse-and-turn', () => {
  const scenario = createScenario('plaza_chaos');
  const cm = new CostMap(scenario);
  // Put Ego facing straight into a stalled car wall with room to back up and turn
  const blocker = new Vehicle({
    id: 'wall-car',
    x: 34,
    y: 43,
    theta: Math.PI * 0.5,
    length: 4.5,
    width: 2.0,
    isStalled: true,
  });
  const path = planHybridAStar(
    { x: 28.5, y: 43, theta: 0 },
    { x: 48, y: 26 },
    cm,
    [blocker],
    1800,
    VEHICLE_PARAMS.wheelbase
  );
  assert.ok(path.length >= 4, `Expected valid escape path, got length ${path.length}`);
  const end = path[path.length - 1];
  assert.ok(Math.hypot(end.x - 48, end.y - 26) < 6.0, `Expected path to reach near goal, ended at (${end.x.toFixed(1)}, ${end.y.toFixed(1)})`);
});

test('urban_grid FlowField connects all network nodes and AABB culling matches full scan', () => {
  const scenario = createScenario('urban_grid');
  const cm = new CostMap(scenario);
  const nodes = scenario.networkNodes;
  assert.ok(nodes.length >= 16, `Expected >= 16 network nodes, got ${nodes.length}`);

  const ff = buildFlowField(cm, scenario.goal.x, scenario.goal.y, scenario.goal.radius);
  for (const n of nodes) {
    assert.equal(cm.isWalkableWorld(n.x, n.y), true, `Node ${n.label} (${n.x}, ${n.y}) must be walkable`);
    const d = ff.sampleDist(n.x, n.y);
    assert.ok(Number.isFinite(d) && d < 700, `Node ${n.label} disconnected from goal (d=${d})`);
  }

  // Compare AABB-culled raycast vs full occlusion segment scan on roundabout roadway
  const perception = new HumanPerception(cm, 12);
  const ego = new Vehicle({ x: 148, y: 136, theta: 0, v: 6.0 });
  const eye = perception.getEyePosition(ego);
  const culled = perception.collectLocalBuildingSegments(eye.x, eye.y, perception.maxRange);
  for (let i = 0; i < 16; i++) {
    const a = (i * Math.PI * 2) / 16;
    const dx = Math.cos(a);
    const dy = Math.sin(a);
    const h1 = perception.castRay(eye.x, eye.y, dx, dy, perception.maxRange, culled);
    const h2 = perception.castRay(eye.x, eye.y, dx, dy, perception.maxRange, cm.occlusionSegments);
    assert.ok(Math.abs(h1.dist - h2.dist) < 1e-6, `AABB culling mismatch at ray ${i}: ${h1.dist} vs ${h2.dist}`);
  }
});

test('Ego and all background vehicles share the exact same AgentController stack', () => {
  const world = new SimulationWorld({ scenarioId: 'urban_grid', agentCount: 16, seed: 2026 });
  const all = world.getAllAgents();
  assert.equal(all.length, 16);
  for (const agent of all) {
    assert.ok(agent instanceof AgentController);
    assert.ok(agent.perception instanceof HumanPerception);
    assert.ok(agent.mppi instanceof MPPIPlanner);
  }
});

test('urban_grid 16 unified agents run 10s cleanly without NaN states', () => {
  const world = new SimulationWorld({ scenarioId: 'urban_grid', agentCount: 16, seed: 2026 });
  for (let i = 0; i < 600; i++) {
    world.step();
  }
  const all = world.getAllAgents();
  assert.ok(all.length >= 14, `Expected most agents active, got ${all.length}`);
  for (const a of all) {
    assert.ok(Number.isFinite(a.vehicle.x) && Number.isFinite(a.vehicle.y) && Number.isFinite(a.vehicle.v));
  }
  assert.ok(world.stats.avgPlanMs < 4.0, `Expected fast per-agent planning, got ${world.stats.avgPlanMs.toFixed(2)} ms`);
});

test('Directed FlowField favors legal right-hand lane over wrong-way lane', () => {
  const scenario = createScenario('urban_grid');
  const cm = new CostMap(scenario);
  // Goal straight East at H0 (350, 38.85)
  const ff = buildFlowField(cm, 350, 38.85, 5.0);
  const dRight = ff.sampleDist(195, 38.85); // legal Eastbound right-hand side of H0
  const dWrong = ff.sampleDist(195, 33.15); // wrong-way Westbound side of H0
  assert.ok(dRight < dWrong, `Expected legal lane distance (${dRight.toFixed(1)}) < wrong-way (${dWrong.toFixed(1)})`);
});

test('Multi-lane CostMap models 4-lane H1 inner/outer centers and high wrong-way cost', () => {
  const scenario = createScenario('urban_grid');
  const cm = new CostMap(scenario);
  const cOuter = cm.sampleSoftCost(80, 125.7, 0); // outer Eastbound lane center
  const cInner = cm.sampleSoftCost(80, 121.9, 0); // inner Eastbound lane center
  const cDivider = cm.sampleSoftCost(80, 120.0, 0); // double-yellow centerline
  const cOncoming = cm.sampleSoftCost(80, 116.2, 0); // oncoming Westbound side
  assert.ok(cOuter < 1.2, `Expected low outer lane cost, got ${cOuter.toFixed(2)}`);
  assert.ok(cInner < 1.2, `Expected low inner lane cost, got ${cInner.toFixed(2)}`);
  assert.ok(cDivider > 18.0, `Expected high double-yellow divider cost, got ${cDivider.toFixed(2)}`);
  assert.ok(cOncoming > 40.0, `Expected high oncoming wrong-way cost, got ${cOncoming.toFixed(2)}`);
});

test('TrafficLightManager cycles phases and exempts vehicles already inside junction', () => {
  const scenario = createScenario('urban_grid');
  const tlm = new TrafficLightManager(scenario);
  const light = tlm.lights[0]; // phaseOffset = 0.0
  assert.equal(tlm.getLightState(light, 2.0).ew, 'green');
  assert.equal(tlm.getLightState(light, 2.0).ns, 'red');
  assert.equal(tlm.getLightState(light, 7.0).ew, 'yellow');
  assert.equal(tlm.getLightState(light, 8.6).ew, 'red');
  assert.equal(tlm.getLightState(light, 8.6).ns, 'red');
  assert.equal(tlm.getLightState(light, 11.0).ns, 'green');
  assert.equal(tlm.getLightState(light, 11.0).ew, 'red');

  const app = light.approaches[0]; // Eastbound stop line on EW axis
  const behindVeh = { x: app.x - 8.0, y: app.y, theta: 0, v: 5.0 };
  const insideVeh = { x: app.x + 2.5, y: app.y, theta: 0, v: 5.0 };
  // At t=11.0 EW is RED
  const actBehind = tlm.getActiveStopLinesForAgent(behindVeh, 11.0);
  const actInside = tlm.getActiveStopLinesForAgent(insideVeh, 11.0);
  assert.equal(actBehind.length, 1, 'Vehicle behind red stop line must see active barrier');
  assert.equal(actInside.length, 0, 'Vehicle already inside junction must be exempted');
  const costOver = tlm.evaluateStopLinesAtStep(app.x + 0.2, app.y, 3.0, actBehind, 1.0);
  assert.ok(costOver > 900, `Expected high red-light violation cost, got ${costOver}`);
});

test('Same-direction car-following DSF increases cost smoothly when closing behind slower lead', () => {
  const ego = { x: 40, y: 40, theta: 0, v: 9.0, delta: 0 };
  const lead = [{
    id: 'lead',
    x: 49.5,
    y: 40,
    theta: 0,
    v: 2.0,
    vx: 2.0,
    vy: 0,
    circleOffset: 1.15,
    circleRadius: 1.0,
    isStalled: false,
    isPhantom: false,
  }];
  const prep = preparePredictedObstacles(lead, 0, ego);
  const fastClose = evaluateDsfAtStep(40, 40, 0, 9.0, prep, 0, 1.0);
  const matchSpeed = evaluateDsfAtStep(40, 40, 0, 2.0, prep, 0, 1.0);
  assert.ok(
    fastClose.cost > matchSpeed.cost + 100,
    `Expected fast closing (${fastClose.cost.toFixed(1)}) >> speed-matched (${matchSpeed.cost.toFixed(1)})`
  );
});

test('urban_grid portal spawning aligns headings forward and maintains orderly lane flow', () => {
  const world = new SimulationWorld({ scenarioId: 'urban_grid', presetId: 'balanced', agentCount: 16, seed: 2026 });
  for (const a of world.getAllAgents()) {
    const v = a.vehicle;
    const g = a.flowField.sampleGradient(v.x, v.y);
    const dot = g.x * Math.cos(v.theta) + g.y * Math.sin(v.theta);
    assert.ok(dot > 0.1, `Expected forward-aligned initial heading for ${v.id}, dot=${dot.toFixed(2)}`);
  }

  let errSum = 0;
  let errCount = 0;
  const cm = world.costmap;
  const tmp = {};
  for (let i = 0; i < 60 * 35; i++) {
    world.step();
    for (const a of world.getAllAgents()) {
      const v = a.vehicle;
      if (v.v <= 0.8) continue;
      cm.sampleLaneInfo(v.x, v.y, v.theta, tmp);
      if (tmp.onRoad) {
        errSum += Math.abs(tmp.laneErr);
        errCount++;
      }
    }
  }
  const meanErr = errSum / Math.max(1, errCount);
  assert.ok(meanErr < 0.55, `Expected low mean lane-center error (<0.55m), got ${meanErr.toFixed(3)}m`);
  assert.ok(world.stats.fleetWrongWayPct < 2.0, `Expected low wrong-way % (<2.0%), got ${world.stats.fleetWrongWayPct.toFixed(2)}%`);
  assert.ok(world.stats.npcTripsCompleted >= 2, `Expected portal exits completed, got ${world.stats.npcTripsCompleted}`);
});

test('Straight-road H1 cruise drives laser-straight without snaking', () => {
  const world = new SimulationWorld({ scenarioId: 'urban_grid', presetId: 'balanced', agentCount: 1, autoRotateGoal: false, seed: 2026 });
  world.stalledCars = [];
  world.egoController.perception.reset(42);
  world.setTrafficLightsEnabled(false);
  world.ego.x = 60;
  world.ego.y = 125.7;
  world.ego.theta = 0;
  world.ego.v = 7.0;
  world.setGoal(348, 125.7, 5.0);

  let deltaSq = 0;
  let errSum = 0;
  let samples = 0;
  const tmp = {};
  for (let i = 0; i < 60 * 10; i++) {
    world.step();
    if (world.ego.x >= 120) break;
    world.costmap.sampleLaneInfo(world.ego.x, world.ego.y, world.ego.theta, tmp);
    if (tmp.onRoad) {
      deltaSq += world.ego.delta * world.ego.delta;
      errSum += Math.abs(tmp.laneErr);
      samples++;
    }
  }
  const rmsDeltaDeg = (Math.sqrt(deltaSq / Math.max(1, samples)) * 180) / Math.PI;
  const meanErr = errSum / Math.max(1, samples);
  assert.ok(rmsDeltaDeg < 2.5, `Expected RMS delta < 2.5 deg on straight H1, got ${rmsDeltaDeg.toFixed(2)} deg`);
  assert.ok(meanErr < 0.2, `Expected mean lane err < 0.20m on straight H1, got ${meanErr.toFixed(3)}m`);
});

test('Left turn at (246,120) sweeps wide around center instead of cutting corner', () => {
  const world = new SimulationWorld({ scenarioId: 'urban_grid', presetId: 'balanced', agentCount: 1, autoRotateGoal: false, seed: 2026 });
  world.stalledCars = [];
  world.setTrafficLightsEnabled(false);
  // Approach West->East in inner Eastbound H1 lane, turn left (North) onto V2
  world.ego.x = 205;
  world.ego.y = 121.9;
  world.ego.theta = 0;
  world.ego.v = 6.5;
  world.setGoal(249.8, 10.0, 5.2);

  let maxCross = -Infinity;
  let enteredJunction = false;
  for (let i = 0; i < 60 * 12; i++) {
    world.step();
    const rx = world.ego.x - 246;
    const ry = world.ego.y - 120;
    const d = Math.hypot(rx, ry);
    if (d > 1.0 && d < 8.5) {
      enteredJunction = true;
      const cross = (rx * Math.sin(world.ego.theta) - ry * Math.cos(world.ego.theta)) / d;
      if (cross > maxCross) maxCross = cross;
    }
    if (world.ego.y < 85) break;
  }
  assert.equal(enteredJunction, true, 'Expected Ego to traverse (246,120) junction');
  assert.ok(maxCross <= 0.15, `Expected wide sweeping left turn (maxCross <= 0.15), got ${maxCross.toFixed(3)}`);
});

test('Two cars queue cleanly side-by-side at a 4-lane red light with straight headings', () => {
  const world = new SimulationWorld({ scenarioId: 'urban_grid', presetId: 'balanced', agentCount: 1, autoRotateGoal: false, seed: 2026 });
  world.simTime = 0.0; // EW is RED at (246,120) (phaseOffset 10.4 => phase 10.4..15.5)
  world.stalledCars = [];
  world.ego.x = 234.4;
  world.ego.y = 125.7;
  world.ego.theta = 0;
  world.ego.v = 0;
  world.setGoal(348, 123.8, 5.2);

  const v2 = new Vehicle({ id: 'car2', x: 210, y: 121.9, theta: 0, v: 6.0 });
  const c2 = new AgentController({
    vehicle: v2,
    isEgo: false,
    presetId: 'balanced',
    driverParams: { ...DRIVER_PRESETS.balanced },
    seed: 99,
    planSlot: 1,
    costmap: world.costmap,
    goal: { x: 348, y: 123.8, radius: 5.2 },
    flowField: getCachedFlowField(world.costmap, 348, 123.8, 5.2),
    initialVehicles: [world.ego],
    stalledCars: [],
  });
  world.trafficManager.agents = [c2];
  world.trafficManager.targetCount = 1;

  for (let i = 0; i < 60 * 6; i++) {
    world.step();
  }
  const dx = Math.abs(world.ego.x - v2.x);
  const deltaDeg = Math.abs((v2.delta * 180) / Math.PI);
  const headingErrDeg = Math.abs((angleDiff(v2.theta, 0) * 180) / Math.PI);
  assert.equal(world.stats.allAgentCollisions, 0, 'Side-by-side red light stop must have zero collisions');
  assert.ok(dx < 2.0, `Expected side-by-side alignment (|x1-x2| < 2.0m), got ${dx.toFixed(2)}m (x1=${world.ego.x.toFixed(1)}, x2=${v2.x.toFixed(1)})`);
  assert.ok(deltaDeg < 8.0, `Expected straight wheels when stopped (|delta| < 8 deg), got ${deltaDeg.toFixed(1)} deg`);
  assert.ok(headingErrDeg < 4.0, `Expected straight heading when stopped (|headingErr| < 4 deg), got ${headingErrDeg.toFixed(1)} deg`);
});

test('Roundabout central island is non-walkable and traffic circulates counterclockwise', () => {
  const world = new SimulationWorld({ scenarioId: 'urban_grid', presetId: 'balanced', agentCount: 1, autoRotateGoal: false, seed: 2026 });
  const cm = world.costmap;
  assert.equal(cm.isWalkableWorld(148, 120), false, 'Roundabout central island must be non-walkable');
  assert.equal(cm.isWalkableWorld(148, 136), true, 'Roundabout circular roadway must be walkable');

  world.stalledCars = [];
  world.egoController.perception.reset(42);
  world.setTrafficLightsEnabled(false);
  world.ego.x = 112;
  world.ego.y = 121.9;
  world.ego.theta = 0;
  world.ego.v = 6.0;
  world.setGoal(145.6, 55, 5.5);

  let minIslandDist = Infinity;
  let cwFrames = 0;
  let ringFrames = 0;
  for (let i = 0; i < 60 * 20; i++) {
    world.step();
    const rx = world.ego.x - 148;
    const ry = world.ego.y - 120;
    const d = Math.hypot(rx, ry);
    if (d < minIslandDist) minIslandDist = d;
    if (d > 9.5 && d < 20.0 && world.ego.v > 0.8) {
      ringFrames++;
      const tangDot = Math.cos(world.ego.theta) * (ry / d) + Math.sin(world.ego.theta) * (-rx / d);
      if (tangDot < -0.35) cwFrames++;
    }
    if (world.ego.y < 80) break;
  }
  assert.ok(ringFrames > 20, `Expected Ego to circulate in roundabout ring, got ${ringFrames} frames`);
  assert.ok(minIslandDist > 9.5, `Expected Ego to never enter central island (r>9.5m), got minDist=${minIslandDist.toFixed(2)}m`);
  assert.equal(cwFrames, 0, `Expected 0 clockwise wrong-way frames inside roundabout, got ${cwFrames}`);
});

test('Red-light stopped vehicles maintain straight headings in urban_grid', () => {
  const world = new SimulationWorld({ scenarioId: 'urban_grid', presetId: 'balanced', agentCount: 20, autoRotateGoal: true, seed: 2026 });
  const tmp = {};
  let redStopped = 0;
  let errSum = 0;
  let over10 = 0;
  for (let step = 0; step < 60 * 35; step++) {
    world.step();
    if (step % 10 !== 0) continue;
    for (const a of world.getAllAgents()) {
      const v = a.vehicle;
      if (!a.waitingAtRedLight || v.v >= 0.5) continue;
      world.costmap.sampleLaneInfo(v.x, v.y, v.theta, tmp);
      if (!tmp.onRoad) continue;
      const errDeg = Math.abs((angleDiff(v.theta, Math.atan2(tmp.dirY, tmp.dirX)) * 180) / Math.PI);
      redStopped++;
      errSum += errDeg;
      if (errDeg > 10) over10++;
    }
  }
  assert.ok(redStopped > 20, `Expected red-light stopped samples, got ${redStopped}`);
  const meanErr = errSum / redStopped;
  const pctOver10 = (100 * over10) / redStopped;
  assert.ok(meanErr < 3.5, `Expected mean red-light heading error < 3.5 deg, got ${meanErr.toFixed(2)} deg`);
  assert.ok(pctOver10 < 5.0, `Expected < 5% red-light stops > 10 deg crooked, got ${pctOver10.toFixed(1)}%`);
});

test('Oncoming car waits in its own lane when facing a borrowing car', () => {
  const world = new SimulationWorld({ scenarioId: 'urban_grid', presetId: 'balanced', agentCount: 1, autoRotateGoal: false, seed: 2026 });
  world.setTrafficLightsEnabled(false);
  // Ego (WB) already mid-borrow in EB lane passing stall-net-2 at (198,201.15)
  world.ego.x = 204;
  world.ego.y = 206.8;
  world.ego.theta = Math.PI;
  world.ego.v = 6.0;
  world.setGoal(12, 201.15, 5.2);

  // Oncoming EB car in its own legal lane (y=206.85)
  const onc = new Vehicle({ id: 'oncoming', x: 182, y: 206.85, theta: 0, v: 7.5 });
  const cOnc = new AgentController({
    vehicle: onc,
    isEgo: false,
    presetId: 'balanced',
    driverParams: { ...DRIVER_PRESETS.balanced },
    seed: 99,
    planSlot: 1,
    costmap: world.costmap,
    goal: { x: 348, y: 206.85, radius: 5.2 },
    flowField: getCachedFlowField(world.costmap, 348, 206.85, 5.2),
    initialVehicles: [world.ego],
    stalledCars: world.stalledCars,
  });
  world.trafficManager.agents = [cOnc];
  world.trafficManager.targetCount = 1;

  let oncWrongFrames = 0;
  let minOncY = Infinity;
  let minOncV = Infinity;
  for (let i = 0; i < 60 * 6; i++) {
    world.step();
    if (world.costmap.isWrongWay(onc.x, onc.y, onc.theta)) oncWrongFrames++;
    if (onc.y < minOncY) minOncY = onc.y;
    if (onc.v < minOncV) minOncV = onc.v;
  }
  assert.equal(world.stats.allAgentCollisions, 0, 'Head-on borrow yield must have zero collisions');
  assert.equal(oncWrongFrames, 0, `Expected oncoming car to never swerve into wrong-way lane, got ${oncWrongFrames} frames`);
  assert.ok(minOncY > 204.2, `Expected oncoming car to stay in EB lane (y > 204.2), got minY=${minOncY.toFixed(2)}`);
  assert.ok(minOncV < 4.5, `Expected oncoming car to slow down in-lane for borrower, got minV=${minOncV.toFixed(2)}`);
});

test('Borrowing car waits in its own lane for oncoming traffic before overtaking', () => {
  const world = new SimulationWorld({ scenarioId: 'urban_grid', presetId: 'balanced', agentCount: 1, autoRotateGoal: false, seed: 2026 });
  world.setTrafficLightsEnabled(false);
  // Ego (WB) approaching stall-net-2 at (198, 201.15)
  world.ego.x = 222;
  world.ego.y = 201.15;
  world.ego.theta = Math.PI;
  world.ego.v = 7.0;
  world.setGoal(12, 201.15, 5.2);

  const onc = new Vehicle({ id: 'oncoming', x: 168, y: 206.85, theta: 0, v: 7.0 });
  const cOnc = new AgentController({
    vehicle: onc,
    isEgo: false,
    presetId: 'balanced',
    driverParams: { ...DRIVER_PRESETS.balanced },
    seed: 99,
    planSlot: 1,
    costmap: world.costmap,
    goal: { x: 348, y: 206.85, radius: 5.2 },
    flowField: getCachedFlowField(world.costmap, 348, 206.85, 5.2),
    initialVehicles: [world.ego],
    stalledCars: world.stalledCars,
  });
  world.trafficManager.agents = [cOnc];
  world.trafficManager.targetCount = 1;

  let oncWrongFrames = 0;
  let borrowedTooEarly = false;
  for (let i = 0; i < 60 * 16; i++) {
    world.step();
    if (world.costmap.isWrongWay(onc.x, onc.y, onc.theta)) oncWrongFrames++;
    if (onc.x < world.ego.x && world.ego.y > 203.8) {
      borrowedTooEarly = true;
    }
  }
  assert.equal(world.stats.allAgentCollisions, 0, 'Pre-borrow yield and overtake must have zero collisions');
  assert.equal(oncWrongFrames, 0, `Expected oncoming car to stay in own lane, got ${oncWrongFrames} wrong-way frames`);
  assert.equal(borrowedTooEarly, false, 'Expected WB car to wait in own lane until EB oncoming car passed');
  assert.ok(world.ego.x < 190, `Expected WB car to smoothly borrow and pass stall-net-2 after oncoming cleared, ended at x=${world.ego.x.toFixed(1)}`);
});

test('Yield speed, not lane when encountering a crossing vehicle at intersection', () => {
  const world = new SimulationWorld({ scenarioId: 'urban_grid', presetId: 'balanced', agentCount: 1, autoRotateGoal: false, seed: 2026 });
  world.setTrafficLightsEnabled(false);
  world.stalledCars = [];
  world.ego.x = 32;
  world.ego.y = 38.85;
  world.ego.theta = 0;
  world.ego.v = 7.5;
  world.setGoal(348, 38.85, 5.2);

  const cr = new Vehicle({ id: 'crosser', x: 43.15, y: 35.0, theta: Math.PI * 0.5, v: 4.5 });
  const cCr = new AgentController({
    vehicle: cr,
    isEgo: false,
    presetId: 'aggressive',
    driverParams: { ...DRIVER_PRESETS.aggressive },
    seed: 77,
    planSlot: 1,
    costmap: world.costmap,
    goal: { x: 43.15, y: 230, radius: 5.2 },
    flowField: getCachedFlowField(world.costmap, 43.15, 230, 5.2),
    initialVehicles: [world.ego],
    stalledCars: [],
  });
  world.trafficManager.agents = [cCr];
  world.trafficManager.targetCount = 1;

  let wrongFrames = 0;
  let maxAbsLaneErr = 0;
  let minEgoV = Infinity;
  const tmp = {};
  for (let i = 0; i < 60 * 5; i++) {
    world.step();
    if (world.costmap.isWrongWay(world.ego.x, world.ego.y, world.ego.theta)) wrongFrames++;
    world.costmap.sampleLaneInfo(world.ego.x, world.ego.y, world.ego.theta, tmp);
    if (tmp.onRoad) maxAbsLaneErr = Math.max(maxAbsLaneErr, Math.abs(tmp.laneErr));
    if (world.ego.v < minEgoV) minEgoV = world.ego.v;
  }
  assert.equal(world.stats.allAgentCollisions, 0, 'Crossing yield must have zero collisions');
  assert.equal(wrongFrames, 0, `Expected 0 wrong-way frames during crossing yield, got ${wrongFrames}`);
  assert.ok(maxAbsLaneErr < 0.75, `Expected Ego to stay in lane (max |laneErr| < 0.75m), got ${maxAbsLaneErr.toFixed(3)}m`);
  assert.ok(minEgoV < 5.0, `Expected Ego to slow down for crossing car, got minV=${minEgoV.toFixed(2)}`);
});

test('Yield speed, not lane behind a slow lead vehicle on a 2-lane road', () => {
  const world = new SimulationWorld({ scenarioId: 'urban_grid', presetId: 'balanced', agentCount: 1, autoRotateGoal: false, seed: 2026 });
  world.setTrafficLightsEnabled(false);
  world.stalledCars = [];
  world.ego.x = 70;
  world.ego.y = 38.85;
  world.ego.theta = 0;
  world.ego.v = 8.0;
  world.setGoal(348, 38.85, 5.2);

  const slowCar = new Vehicle({ id: 'slow', x: 92, y: 38.85, theta: 0, v: 0.2 });
  const cSlow = new AgentController({
    vehicle: slowCar,
    isEgo: false,
    presetId: 'cautious',
    driverParams: { ...DRIVER_PRESETS.cautious, targetSpeed: 1.0 },
    seed: 55,
    planSlot: 1,
    costmap: world.costmap,
    goal: { x: 348, y: 38.85, radius: 5.2 },
    flowField: getCachedFlowField(world.costmap, 348, 38.85, 5.2),
    initialVehicles: [world.ego],
    stalledCars: [],
  });
  world.trafficManager.agents = [cSlow];
  world.trafficManager.targetCount = 1;

  let wrongFrames = 0;
  for (let i = 0; i < 60 * 6; i++) {
    world.step();
    if (world.costmap.isWrongWay(world.ego.x, world.ego.y, world.ego.theta)) wrongFrames++;
  }
  assert.equal(world.stats.allAgentCollisions, 0, 'Slow-lead following must have zero collisions');
  assert.equal(wrongFrames, 0, `Expected Ego to stay in own lane without crossing centerline, got ${wrongFrames} wrong-way frames`);
});

test('Roundabout entry yields to circulating vehicle before entering', () => {
  const world = new SimulationWorld({ scenarioId: 'urban_grid', presetId: 'balanced', agentCount: 1, autoRotateGoal: false, seed: 2026 });
  world.setTrafficLightsEnabled(false);
  world.stalledCars = [];
  // Ego approaching roundabout (148,120, outerR=21.5) from West on H1
  world.ego.x = 114;
  world.ego.y = 121.9;
  world.ego.theta = 0;
  world.ego.v = 6.0;
  world.setGoal(348, 123.8, 5.2);

  // Circulating car inside NW quadrant moving CCW toward West entry
  const ang = -Math.PI * 0.78;
  const rCirc = 16.5;
  const cx = 148 + Math.cos(ang) * rCirc;
  const cy = 120 + Math.sin(ang) * rCirc;
  const cTheta = Math.atan2(-(cx - 148), cy - 120);
  const circ = new Vehicle({ id: 'circ', x: cx, y: cy, theta: cTheta, v: 6.0 });
  const cCirc = new AgentController({
    vehicle: circ,
    isEgo: false,
    presetId: 'balanced',
    driverParams: { ...DRIVER_PRESETS.balanced },
    seed: 88,
    planSlot: 1,
    costmap: world.costmap,
    goal: { x: 145.6, y: 230, radius: 5.2 },
    flowField: getCachedFlowField(world.costmap, 145.6, 230, 5.2),
    initialVehicles: [world.ego],
    stalledCars: [],
  });
  world.trafficManager.agents = [cCirc];
  world.trafficManager.targetCount = 1;

  let enteredWhileBlocked = false;
  for (let i = 0; i < 60 * 14; i++) {
    world.step();
    const dEgo = Math.hypot(world.ego.x - 148, world.ego.y - 120);
    const dCirc = Math.hypot(circ.x - 148, circ.y - 120);
    if (dEgo < 20.5 && dCirc < 21.5 && circ.y < 126 && circ.x < 142 && Math.hypot(world.ego.x - circ.x, world.ego.y - circ.y) < 10.0) {
      enteredWhileBlocked = true;
    }
  }
  assert.equal(world.stats.allAgentCollisions, 0, 'Roundabout yield must have zero collisions');
  assert.equal(enteredWhileBlocked, false, 'Expected Ego to wait outside r>=20.5m while NW circulating car passed');
  assert.ok(world.ego.x > 148, `Expected Ego to enter and cross roundabout after yield, ended at x=${world.ego.x.toFixed(1)}`);
});

test('Left turn at (246,120) yields to oncoming straight vehicle', () => {
  const world = new SimulationWorld({ scenarioId: 'urban_grid', presetId: 'balanced', agentCount: 1, autoRotateGoal: false, seed: 2026 });
  world.setTrafficLightsEnabled(false);
  world.stalledCars = [];
  // Ego (EB) turning left (North) onto V2 at (246,120)
  world.ego.x = 224;
  world.ego.y = 121.9;
  world.ego.theta = 0;
  world.ego.v = 6.5;
  world.setGoal(249.8, 10.0, 5.2);

  // Oncoming straight WB car on H1
  const onc = new Vehicle({ id: 'wb-straight', x: 266, y: 118.1, theta: Math.PI, v: 7.5 });
  const cOnc = new AgentController({
    vehicle: onc,
    isEgo: false,
    presetId: 'balanced',
    driverParams: { ...DRIVER_PRESETS.balanced },
    seed: 66,
    planSlot: 1,
    costmap: world.costmap,
    goal: { x: 12, y: 116.2, radius: 5.2 },
    flowField: getCachedFlowField(world.costmap, 12, 116.2, 5.2),
    initialVehicles: [world.ego],
    stalledCars: [],
  });
  world.trafficManager.agents = [cOnc];
  world.trafficManager.targetCount = 1;

  let minEgoV = Infinity;
  let cutInFront = false;
  for (let i = 0; i < 60 * 12; i++) {
    world.step();
    if (world.ego.v < minEgoV) minEgoV = world.ego.v;
    if (world.ego.y < 119.5 && onc.x > 246 && onc.x < 262) {
      cutInFront = true;
    }
  }
  assert.equal(world.stats.allAgentCollisions, 0, 'Left-turn yield must have zero collisions');
  assert.equal(cutInFront, false, 'Expected left-turning Ego to wait until oncoming WB straight car cleared');
  assert.ok(minEgoV < 4.5, `Expected left-turning Ego to slow/yield for oncoming straight traffic, got minV=${minEgoV.toFixed(2)}`);
  assert.ok(world.ego.y < 108, `Expected left-turning Ego to finish turning North after yielding, ended at y=${world.ego.y.toFixed(1)}`);
});
