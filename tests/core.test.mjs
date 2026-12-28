import test from 'node:test';
import assert from 'node:assert/strict';

import {
  obbIntersect, twoCircleMinDist, wrapAngle, angleDiff, createRng,
  getVehicleObbParts, vehicleObbIntersect, vehicleObbCircleIntersect,
  getVehicleEnvelopeRadius, writeVehicleCircles, vehicleCircleMinDist, MAX_VEHICLE_CIRCLES,
} from '../src/core/math.js';
import {
  DRIVER_PRESETS, VEHICLE_PARAMS, VEHICLE_TYPES, getVehicleType, vehicleStopLineBuffer,
  SLIDER_META, ROAD_CLASS,
} from '../src/core/presets.js';
import {
  SPEED_UNITS, DEFAULT_SPEED_UNIT, mpsToDisplay, displayToMps, formatSpeed,
  cycleSpeedUnit, getSliderDisplaySpec, loadSpeedUnit, saveSpeedUnit,
} from '../src/core/units.js';
import { createScenario } from '../src/map/scenarios.js';
import { CostMap } from '../src/map/costmap.js';
import { buildFlowField } from '../src/map/flowfield.js';
import { Vehicle, stepKinematics } from '../src/sim/vehicle.js';
import { HumanPerception } from '../src/ai/perception.js';
import { preparePredictedObstacles, evaluateDsfAtStep } from '../src/ai/dsf.js';
import { MPPIPlanner } from '../src/ai/mppi.js';
import { planHybridAStar } from '../src/ai/hybridAStar.js';
import { AgentController } from '../src/ai/agentController.js';
import { LaneChangeManager } from '../src/ai/laneChange.js';
import { pickVehicleType } from '../src/sim/traffic.js';
import { TrafficLightManager } from '../src/sim/trafficLights.js';
import { getCachedFlowField } from '../src/map/flowfield.js';
import { SimulationWorld } from '../src/sim/world.js';
import { JunctionFlowMonitor } from '../src/sim/junctionMetrics.js';
import { addSignalsToAllFourWayJunctions } from './junctionTestHelper.mjs';
import { getLegLaneTurns } from '../src/map/junctionGuides.js';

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

function runConvergent4WayTest(lightsOn, durationSec = 50) {
  const world = new SimulationWorld({ scenarioId: 'urban_grid', agentCount: 1, presetId: 'balanced', seed: 2026 });
  world.stalledCars = [];
  world.setTrafficLightsEnabled(lightsOn);
  const jx = 246;
  const jy = 120;
  const setups = [
    { x: 224, y: 121.9, th: 0, gx: 249.8, gy: 10 },
    { x: 224, y: 125.7, th: 0, gx: 348, gy: 123.8 },
    { x: 210, y: 121.9, th: 0, gx: 348, gy: 123.8 },
    { x: 210, y: 125.7, th: 0, gx: 242.2, gy: 230 },
    { x: 268, y: 118.1, th: Math.PI, gx: 242.2, gy: 230 },
    { x: 268, y: 114.3, th: Math.PI, gx: 12, gy: 116.2 },
    { x: 282, y: 118.1, th: Math.PI, gx: 12, gy: 116.2 },
    { x: 282, y: 114.3, th: Math.PI, gx: 249.8, gy: 10 },
    { x: 244.1, y: 98, th: Math.PI * 0.5, gx: 348, gy: 123.8 },
    { x: 240.3, y: 98, th: Math.PI * 0.5, gx: 242.2, gy: 230 },
    { x: 244.1, y: 84, th: Math.PI * 0.5, gx: 242.2, gy: 230 },
    { x: 240.3, y: 84, th: Math.PI * 0.5, gx: 12, gy: 116.2 },
    { x: 247.9, y: 142, th: -Math.PI * 0.5, gx: 12, gy: 116.2 },
    { x: 251.7, y: 142, th: -Math.PI * 0.5, gx: 249.8, gy: 10 },
    { x: 247.9, y: 156, th: -Math.PI * 0.5, gx: 249.8, gy: 10 },
    { x: 251.7, y: 156, th: -Math.PI * 0.5, gx: 348, gy: 123.8 },
  ];
  world.ego.x = setups[0].x;
  world.ego.y = setups[0].y;
  world.ego.theta = setups[0].th;
  world.ego.v = 6.0;
  world.setGoal(setups[0].gx, setups[0].gy, 5.2);
  world.trafficManager.agents = [];
  world.trafficManager.targetCount = setups.length - 1;
  for (let i = 1; i < setups.length; i++) {
    const s = setups[i];
    const v = new Vehicle({ id: `c${i}`, x: s.x, y: s.y, theta: s.th, v: 6.0 });
    const c = new AgentController({
      vehicle: v,
      isEgo: false,
      presetId: 'balanced',
      driverParams: { ...DRIVER_PRESETS.balanced },
      seed: 100 + i * 17,
      planSlot: i % 4,
      costmap: world.costmap,
      goal: { x: s.gx, y: s.gy, radius: 5.2 },
      roadGraph: world.roadGraph,
      corridorCache: world.corridorCache,
      flowField: world.roadGraph?.enabled ? null : getCachedFlowField(world.costmap, s.gx, s.gy, 5.2),
      initialVehicles: [world.ego],
      stalledCars: [],
    });
    world.trafficManager.agents.push(c);
  }
  world.trafficManager.maintainRoster = () => {};

  const targetJ = world.scenario.junctions.find((j) => j.x === jx && j.y === jy);
  const monitor = new JunctionFlowMonitor(world.scenario, {
    lightsEnabled: lightsOn,
    customZones: [targetJ],
  });
  const cleared = new Set();
  for (let step = 0; step < durationSec * 60; step++) {
    world.step();
    if (step % 15 === 0) {
      const all = world.getAllAgents();
      monitor.sample(all, 0.25, lightsOn);
      for (const a of all) {
        const v = a.vehicle;
        const start = a.vehicle.id === 'ego' ? setups[0] : setups[Number(a.vehicle.id.slice(1))];
        const dJ = Math.hypot(v.x - jx, v.y - jy);
        const dStart = Math.hypot(v.x - start.x, v.y - start.y);
        const dGoalNow = Math.hypot(v.x - a.goal.x, v.y - a.goal.y);
        const dGoalStart = Math.hypot(start.x - a.goal.x, start.y - a.goal.y);
        if (dJ > 14.0 && dStart > 22.0 && dGoalNow < dGoalStart - 16.0) {
          cleared.add(v.id);
        }
      }
    }
  }
  const jStat = monitor.getSummary().junctions[0];
  return { collisions: world.stats.allAgentCollisions, cleared: cleared.size, jStat };
}

test('Signalized 4-way junction handles 16 converging vehicles without deadlock', () => {
  const { collisions, cleared, jStat } = runConvergent4WayTest(true, 50);
  assert.equal(collisions, 0, `Expected 0 collisions, got ${collisions}`);
  assert.ok(cleared >= 14, `Expected >= 14/16 cleared, got ${cleared} (jStat=${JSON.stringify(jStat)})`);
  assert.ok(jStat.maxJamStreakSec < 5.5, `Expected maxJamStreakSec < 5.5s, got ${jStat.maxJamStreakSec.toFixed(2)}s`);
  assert.ok(
    jStat.maxSingleCarDwellSec < 9.5,
    `Expected maxSingleCarDwellSec < 9.5s, got ${jStat.maxSingleCarDwellSec.toFixed(2)}s`
  );
  assert.ok(jStat.maxStoppedInBox <= 2, `Expected maxStoppedInBox <= 2, got ${jStat.maxStoppedInBox}`);
});

test('Unsignalized 4-way junction handles 16 converging vehicles without deadlock', () => {
  const { collisions, cleared, jStat } = runConvergent4WayTest(false, 50);
  assert.equal(collisions, 0, `Expected 0 collisions, got ${collisions}`);
  assert.ok(cleared >= 14, `Expected >= 14/16 cleared, got ${cleared} (jStat=${JSON.stringify(jStat)})`);
  assert.ok(jStat.maxJamStreakSec < 5.5, `Expected maxJamStreakSec < 5.5s, got ${jStat.maxJamStreakSec.toFixed(2)}s`);
  assert.ok(
    jStat.maxSingleCarDwellSec < 9.5,
    `Expected maxSingleCarDwellSec < 9.5s, got ${jStat.maxSingleCarDwellSec.toFixed(2)}s`
  );
  assert.ok(jStat.maxStoppedInBox <= 2, `Expected maxStoppedInBox <= 2, got ${jStat.maxStoppedInBox}`);
});

test('Tight 2-lane unsignalized junction clears 8 simultaneous arrivals including opposite left turns', () => {
  const world = new SimulationWorld({ scenarioId: 'urban_grid', agentCount: 1, presetId: 'balanced', seed: 2026 });
  world.stalledCars = [];
  world.setTrafficLightsEnabled(false);
  const jx = 46;
  const jy = 36;
  const setups = [
    // Simultaneous opposite left turns + following straight arrivals
    { x: 26, y: 38.85, th: 0, gx: 48.85, gy: 10 },        // W->N left
    { x: 14, y: 38.85, th: 0, gx: 348, gy: 38.85 },       // W->E straight
    { x: 66, y: 33.15, th: Math.PI, gx: 43.15, gy: 230 }, // E->S left
    { x: 78, y: 33.15, th: Math.PI, gx: 12, gy: 33.15 },  // E->W straight
    { x: 43.15, y: 16, th: Math.PI * 0.5, gx: 348, gy: 38.85 }, // N->E left
    { x: 43.15, y: 4, th: Math.PI * 0.5, gx: 43.15, gy: 230 },  // N->S straight
    { x: 48.85, y: 56, th: -Math.PI * 0.5, gx: 12, gy: 33.15 }, // S->W left
    { x: 48.85, y: 68, th: -Math.PI * 0.5, gx: 48.85, gy: 10 }, // S->N straight
  ];
  world.ego.x = setups[0].x;
  world.ego.y = setups[0].y;
  world.ego.theta = setups[0].th;
  world.ego.v = 5.5;
  world.setGoal(setups[0].gx, setups[0].gy, 5.2);
  world.trafficManager.agents = [];
  world.trafficManager.targetCount = setups.length - 1;
  for (let i = 1; i < setups.length; i++) {
    const s = setups[i];
    const v = new Vehicle({ id: `t${i}`, x: s.x, y: s.y, theta: s.th, v: 5.5 });
    const c = new AgentController({
      vehicle: v,
      isEgo: false,
      presetId: 'balanced',
      driverParams: { ...DRIVER_PRESETS.balanced },
      seed: 200 + i * 19,
      planSlot: i % 4,
      costmap: world.costmap,
      goal: { x: s.gx, y: s.gy, radius: 5.2 },
      roadGraph: world.roadGraph,
      corridorCache: world.corridorCache,
      flowField: world.roadGraph?.enabled ? null : getCachedFlowField(world.costmap, s.gx, s.gy, 5.2),
      initialVehicles: [world.ego],
      stalledCars: [],
    });
    world.trafficManager.agents.push(c);
  }
  world.trafficManager.maintainRoster = () => {};

  const targetJ = world.scenario.junctions.find((j) => j.x === jx && j.y === jy);
  const monitor = new JunctionFlowMonitor(world.scenario, {
    lightsEnabled: false,
    customZones: [targetJ],
  });
  const cleared = new Set();
  for (let step = 0; step < 35 * 60; step++) {
    world.step();
    if (step % 15 === 0) {
      const all = world.getAllAgents();
      monitor.sample(all, 0.25, false);
      for (const a of all) {
        const v = a.vehicle;
        const dx = v.x - jx;
        const dy = v.y - jy;
        const dGoal = Math.hypot(v.x - a.goal.x, v.y - a.goal.y);
        const start = a.vehicle.id === 'ego' ? setups[0] : setups[Number(a.vehicle.id.slice(1))];
        const awayFromStart = Math.hypot(v.x - start.x, v.y - start.y) > 22.0;
        if (Math.hypot(dx, dy) > 10.5 && awayFromStart && dGoal < Math.hypot(start.x - a.goal.x, start.y - a.goal.y)) {
          cleared.add(v.id);
        }
      }
    }
  }
  const jStat = monitor.getSummary().junctions[0];
  assert.equal(world.stats.allAgentCollisions, 0, `Expected 0 collisions, got ${world.stats.allAgentCollisions}`);
  assert.equal(cleared.size, 8, `Expected 8/8 cleared, got ${cleared.size} (jStat=${JSON.stringify(jStat)})`);
  assert.ok(jStat.maxJamStreakSec < 4.5, `Expected maxJamStreakSec < 4.5s, got ${jStat.maxJamStreakSec.toFixed(2)}s`);
  assert.ok(jStat.maxStoppedInBox <= 2, `Expected maxStoppedInBox <= 2, got ${jStat.maxStoppedInBox}`);
});

test('urban_grid dense traffic maintains smooth flow at all signalized and unsignalized junctions', () => {
  const world = new SimulationWorld({ scenarioId: 'urban_grid', agentCount: 36, presetId: 'balanced', seed: 2026 });
  world.setTrafficLightsEnabled(true);
  const monitor = new JunctionFlowMonitor(world.scenario, { lightsEnabled: true });
  for (let step = 0; step < 45 * 60; step++) {
    world.step();
    if (step % 15 === 0) {
      monitor.sample(world.getAllAgents(), 0.25, true);
    }
  }
  const summary = monitor.getSummary({ jamThresholdSec: 7.0 });
  assert.equal(summary.deadlockedCount, 0, `Expected 0 deadlocked junctions, got ${summary.deadlockedCount}: ${JSON.stringify(summary.junctions.filter((j) => j.deadlocked))}`);
  assert.ok(summary.totalThroughput >= 35, `Expected totalThroughput >= 35, got ${summary.totalThroughput}`);
  assert.ok(world.stats.allAgentCollisions <= 1, `Expected <= 1 collisions, got ${world.stats.allAgentCollisions}`);
  assert.ok(world.stats.fleetWrongWayPct < 2.5, `Expected fleetWrongWayPct < 2.5%, got ${world.stats.fleetWrongWayPct.toFixed(2)}%`);
});

function runSignalizedQueueTest(scenarioId, jx, jy, setups, opts = {}) {
  const durationSec = opts.durationSec || 36;
  const world = new SimulationWorld({
    scenarioId,
    agentCount: 1,
    presetId: 'balanced',
    autoRotateGoal: false,
    seed: 2026,
  });
  world.stalledCars = [];
  if (opts.signalizeAllFourWay) {
    addSignalsToAllFourWayJunctions(world.scenario);
    world.trafficLights = new TrafficLightManager(world.scenario);
  }
  world.setTrafficLightsEnabled(true);

  const light = world.trafficLights.lights.find((l) => Math.hypot(l.x - jx, l.y - jy) <= 3.0);
  assert.ok(light, `Expected signal light at (${jx}, ${jy}) in ${scenarioId}`);
  world.simTime =
    opts.simTime !== undefined
      ? opts.simTime
      : (18.0 - (light.phaseOffset % 18.0)) % 18.0;

  world.ego.x = setups[0].x;
  world.ego.y = setups[0].y;
  world.ego.theta = setups[0].th;
  world.ego.v = 0;
  world.setGoal(setups[0].gx, setups[0].gy, 5.2);

  world.trafficManager.agents = [];
  world.trafficManager.targetCount = setups.length - 1;
  for (let i = 1; i < setups.length; i++) {
    const s = setups[i];
    const v = new Vehicle({ id: `q${i}`, x: s.x, y: s.y, theta: s.th, v: 0 });
    const c = new AgentController({
      vehicle: v,
      isEgo: false,
      presetId: 'balanced',
      driverParams: { ...DRIVER_PRESETS.balanced },
      seed: 100 + i * 17,
      planSlot: i % 4,
      costmap: world.costmap,
      goal: { x: s.gx, y: s.gy, radius: 5.2 },
      roadGraph: world.roadGraph,
      corridorCache: world.corridorCache,
      flowField: world.roadGraph?.enabled ? null : getCachedFlowField(world.costmap, s.gx, s.gy, 5.2),
      initialVehicles: [world.ego],
      stalledCars: [],
    });
    world.trafficManager.agents.push(c);
  }
  world.trafficManager.maintainRoster = () => {};

  const targetJ = world.scenario.junctions.find((j) => Math.hypot(j.x - jx, j.y - jy) <= 3.0);
  const monitor = new JunctionFlowMonitor(world.scenario, {
    lightsEnabled: true,
    customZones: [targetJ],
  });
  const cleared = new Set();
  const clearRadius = opts.clearRadius !== undefined ? opts.clearRadius : 16.0;
  for (let step = 0; step < durationSec * 60; step++) {
    world.step();
    if (step % 15 === 0) {
      const all = world.getAllAgents();
      monitor.sample(all, 0.25, true, world.simTime, world.trafficLights);
      for (const a of all) {
        const v = a.vehicle;
        const start = v.id === 'ego' ? setups[0] : setups[Number(v.id.slice(1))];
        const dJ = Math.hypot(v.x - jx, v.y - jy);
        const dStart = Math.hypot(v.x - start.x, v.y - start.y);
        const dGoalNow = Math.hypot(v.x - a.goal.x, v.y - a.goal.y);
        const dGoalStart = Math.hypot(start.x - a.goal.x, start.y - a.goal.y);
        if (dJ > clearRadius && dStart > 22.0 && dGoalNow < dGoalStart - 16.0) {
          cleared.add(v.id);
        }
      }
    }
  }
  const summary = monitor.getSummary({ jamThresholdSec: 7.0 });
  return { collisions: world.stats.allAgentCollisions, cleared: cleared.size, summary };
}

function pickDirectionalRingJunction(scenario) {
  const light = scenario.trafficLights
    .filter((l) => (l.level || 0) === 0 && l.ewLanesPerDir >= 4 && l.nsLanesPerDir >= 3)
    .sort((a, b) => b.x - a.x)[0];
  assert.ok(light, 'Expected 8x6 directional signal junction on metropolis_ring');
  const junction = scenario.junctions.find((j) => Math.hypot(j.x - light.x, j.y - light.y) <= 3.0);
  assert.ok(junction, `Expected junction matching signal at (${light.x}, ${light.y})`);
  return { light, junction };
}

// Build a lane-center point on a junction approach leg, `behind` metres before the stop line.
function ringApproachStopLane(light, junction, legIdx, laneIdx, behind) {
  const leg = junction.legs[legIdx];
  const lpd = Math.max(1, leg.lanesPerDir || 1);
  const laneW = leg.halfRoad / lpd;
  const inX = -leg.dirX;
  const inY = -leg.dirY;
  const rx = -inY;
  const ry = inX;
  const app = light.approaches.find((a) => Math.abs(a.nx - inX) < 0.1 && Math.abs(a.ny - inY) < 0.1);
  assert.ok(app, `Expected approach for leg ${legIdx} on ${light.label}`);
  const stopAlong = (app.x - junction.x) * leg.dirX + (app.y - junction.y) * leg.dirY;
  const off = laneW * (laneIdx + 0.5);
  return {
    x: junction.x + leg.dirX * (stopAlong + behind) + rx * off,
    y: junction.y + leg.dirY * (stopAlong + behind) + ry * off,
    theta: Math.atan2(inY, inX),
  };
}

function ringOutLegIndex(junction, legIdx, turnType) {
  const inLeg = junction.legs[legIdx];
  const inX = -inLeg.dirX;
  const inY = -inLeg.dirY;
  for (let k = 0; k < junction.legs.length; k++) {
    if (k === legIdx) continue;
    const out = junction.legs[k];
    if (out.allowOut === false) continue;
    const dot = inX * out.dirX + inY * out.dirY;
    if (dot <= -0.35) continue;
    const cross = inX * out.dirY - inY * out.dirX;
    const t = dot > 0.82 ? 'straight' : cross < 0 ? 'left' : 'right';
    if (t === turnType) return k;
  }
  throw new Error(`No ${turnType} exit for leg ${legIdx}`);
}

function ringOutboundGoal(scenario, junction, legIdx, turnType, laneIdx, dist = 60.0) {
  const outIdx = ringOutLegIndex(junction, legIdx, turnType);
  const leg = junction.legs[outIdx];
  const lpd = Math.max(1, leg.lanesPerDir || 1);
  let outLane = laneIdx;
  if (turnType === 'left') outLane = 0;
  else if (turnType === 'right') outLane = lpd - 1;
  outLane = Math.max(0, Math.min(lpd - 1, outLane));
  const laneW = leg.halfRoad / lpd;
  const off = laneW * (outLane + 0.5);
  const rx = -leg.dirY;
  const ry = leg.dirX;
  let maxDistance;
  if (leg.dirX > 0.5) maxDistance = scenario.worldWidth - 12.0 - junction.x;
  else if (leg.dirX < -0.5) maxDistance = junction.x - 12.0;
  else if (leg.dirY > 0.5) maxDistance = scenario.worldHeight - 12.0 - junction.y;
  else maxDistance = junction.y - 12.0;
  const d = Math.max(leg.mouthDist + 8.0, Math.min(dist, maxDistance));
  return {
    x: junction.x + leg.dirX * d + rx * off,
    y: junction.y + leg.dirY * d + ry * off,
    outLegIdx: outIdx,
    outLane,
  };
}

function buildRingQueueSetups(scenario, light, junction, perApproach = 6) {
  const setups = [];
  for (let legIdx = 0; legIdx < junction.legs.length; legIdx++) {
    const leg = junction.legs[legIdx];
    const lpd = Math.max(1, leg.lanesPerDir || 1);
    const laneTurns = getLegLaneTurns(junction, legIdx);
    const perLane = new Array(lpd).fill(0);
    for (let c = 0; c < perApproach; c++) perLane[c % lpd] += 1;
    for (let laneIdx = 0; laneIdx < lpd; laneIdx++) {
      const legalTurns = laneTurns[laneIdx]
        .split('')
        .map((ch) => (ch === 'L' ? 'left' : ch === 'S' ? 'straight' : 'right'));
      for (let carIdx = 0; carIdx < perLane[laneIdx]; carIdx++) {
        const turnType = legalTurns[(carIdx + laneIdx) % legalTurns.length];
        const start = ringApproachStopLane(light, junction, legIdx, laneIdx, 5.2 + carIdx * 11.0);
        const goal = ringOutboundGoal(scenario, junction, legIdx, turnType, laneIdx, 60.0);
        setups.push({
          x: start.x,
          y: start.y,
          th: start.theta,
          gx: goal.x,
          gy: goal.y,
          turnType,
          legIdx,
          laneIdx,
        });
      }
    }
  }
  return setups;
}

test('metropolis_ring 8x6 directional junction: inner-lane right turn promptly enters on empty green light', () => {
  const scenario = createScenario('metropolis_ring');
  const { light, junction } = pickDirectionalRingJunction(scenario);
  const cycleSec = 26.0;
  const phaseOffset = light.phaseOffset || 0;
  const greenStart = (cycleSec - (phaseOffset % cycleSec)) % cycleSec;
  const approachLegIdx = junction.legs.findIndex((leg) => leg.dirX < -0.5 && Math.abs(leg.dirY) < 0.5);
  assert.ok(approachLegIdx >= 0, 'Expected west corridor approach leg');
  const approachLeg = junction.legs[approachLegIdx];
  assert.equal(approachLeg.lanesPerDir, 4, 'Expected 4 lanes per direction on H_MID approach');
  const innerLaneIdx = 0;
  const start = ringApproachStopLane(light, junction, approachLegIdx, innerLaneIdx, 1.1);
  const goal = ringOutboundGoal(scenario, junction, approachLegIdx, 'right', innerLaneIdx, 60.0);

  const world = new SimulationWorld({
    scenarioId: 'metropolis_ring',
    agentCount: 1,
    presetId: 'balanced',
    autoRotateGoal: false,
    seed: 2026,
  });
  world.stalledCars = [];
  world.setTrafficLightsEnabled(true);
  // Ring 8x6 uses a 26s protected-left cycle; start just before EW straight/right green.
  world.simTime = (greenStart - 0.4 + cycleSec) % cycleSec;
  world.ego.x = start.x;
  world.ego.y = start.y;
  world.ego.theta = start.theta;
  world.ego.v = 0;
  world.ego.level = 0;
  world.ego.z = 0;
  world.setGoal(goal.x, goal.y, 5.2, 0);

  let maxSpeed = 0;
  for (let i = 0; i < 8 * 60; i++) {
    world.step();
    if (world.ego.v > maxSpeed) maxSpeed = world.ego.v;
  }

  const outLeg = junction.legs[goal.outLegIdx];
  const clearY = junction.y + outLeg.mouthDist + 10.0;
  assert.equal(world.stats.allAgentCollisions, 0, `Expected 0 collisions, got ${world.stats.allAgentCollisions}`);
  assert.ok(maxSpeed > 3.5, `Expected inner-lane right-turn car to accelerate on green (maxSpeed > 3.5), got ${maxSpeed.toFixed(2)}`);
  assert.ok(
    world.ego.y > clearY,
    `Expected inner-lane right-turn car to clear South exit mouth (y > ${clearY.toFixed(1)}), stayed at (${world.ego.x.toFixed(1)}, ${world.ego.y.toFixed(1)}), mode=${world.egoController.mode}`
  );
});

test('Signalized 8x6 directional junction discharges saturated 24-car queues efficiently without front-row green stalls', () => {
  const scenario = createScenario('metropolis_ring');
  const { light, junction } = pickDirectionalRingJunction(scenario);
  const setups = buildRingQueueSetups(scenario, light, junction, 6);
  assert.equal(setups.length, 24, `Expected 24 queued cars across 4 approaches, got ${setups.length}`);
  const cycleSec = 26.0;
  const greenStart = (cycleSec - ((light.phaseOffset || 0) % cycleSec)) % cycleSec;
  const { collisions, cleared, summary } = runSignalizedQueueTest('metropolis_ring', junction.x, junction.y, setups, {
    // 2 full cycles of the ring's 26s directional signal, not the old 18s grid cycle.
    durationSec: cycleSec * 2,
    simTime: greenStart,
    clearRadius: Math.max(16.0, (junction.boxRadius || 10.0) + 4.0),
  });
  assert.equal(collisions, 0, `Expected 0 collisions, got ${collisions}`);
  assert.ok(cleared >= 18, `Expected >= 18/24 cleared in 2 cycles, got ${cleared} (summary=${JSON.stringify(summary)})`);
  assert.equal(summary.deadlockedCount, 0, `Expected 0 deadlocks, got ${summary.deadlockedCount}`);
  assert.equal(summary.stalledGreenPhases, 0, `Expected 0 stalled green phases, got ${summary.stalledGreenPhases} (summary=${JSON.stringify(summary)})`);
  assert.ok(
    summary.maxCumulativeGreenFrontStallSec < 6.0,
    `Expected maxCumulativeGreenFrontStallSec < 6.0s, got ${summary.maxCumulativeGreenFrontStallSec.toFixed(2)}s`
  );
  assert.ok(
    summary.greenStoppedPct < 35.0,
    `Expected greenStoppedPct < 35.0%, got ${summary.greenStoppedPct.toFixed(1)}%`
  );
});

test('Signalized 2-lane 4-way junction discharges 12 queued cars without left-turn starvation', () => {
  const setups = [
    // EB (y=38.85, theta=0)
    { x: 35, y: 38.85, th: 0, gx: 48.85, gy: 10 },
    { x: 25, y: 38.85, th: 0, gx: 348, gy: 38.85 },
    { x: 15, y: 38.85, th: 0, gx: 43.15, gy: 230 },
    // WB (y=33.15, theta=PI)
    { x: 57, y: 33.15, th: Math.PI, gx: 43.15, gy: 230 },
    { x: 67, y: 33.15, th: Math.PI, gx: 12, gy: 33.15 },
    { x: 77, y: 33.15, th: Math.PI, gx: 48.85, gy: 10 },
    // SB (x=43.15, theta=PI/2)
    { x: 43.15, y: 25.5, th: Math.PI * 0.5, gx: 348, gy: 38.85 },
    { x: 43.15, y: 16.5, th: Math.PI * 0.5, gx: 43.15, gy: 230 },
    { x: 43.15, y: 7.5, th: Math.PI * 0.5, gx: 12, gy: 33.15 },
    // NB (x=48.85, theta=-PI/2)
    { x: 48.85, y: 46.5, th: -Math.PI * 0.5, gx: 12, gy: 33.15 },
    { x: 48.85, y: 55.5, th: -Math.PI * 0.5, gx: 48.85, gy: 10 },
    { x: 48.85, y: 64.5, th: -Math.PI * 0.5, gx: 348, gy: 38.85 },
  ];
  const { collisions, cleared, summary } = runSignalizedQueueTest('urban_grid', 46, 36, setups, {
    durationSec: 36,
    signalizeAllFourWay: true,
  });
  assert.equal(collisions, 0, `Expected 0 collisions, got ${collisions}`);
  assert.ok(cleared >= 10, `Expected >= 10/12 cleared in 2 cycles, got ${cleared} (summary=${JSON.stringify(summary)})`);
  assert.equal(summary.deadlockedCount, 0, `Expected 0 deadlocks, got ${summary.deadlockedCount}`);
  assert.equal(summary.stalledGreenPhases, 0, `Expected 0 stalled green phases, got ${summary.stalledGreenPhases} (summary=${JSON.stringify(summary)})`);
  assert.ok(
    summary.maxCumulativeGreenFrontStallSec < 6.0,
    `Expected maxCumulativeGreenFrontStallSec < 6.0s, got ${summary.maxCumulativeGreenFrontStallSec.toFixed(2)}s`
  );
  assert.ok(
    summary.greenStoppedPct < 35.0,
    `Expected greenStoppedPct < 35.0%, got ${summary.greenStoppedPct.toFixed(1)}%`
  );
});

test('urban_grid dense traffic (all 4-way junctions signalized, excluding 5-way) maintains high green-light efficiency', () => {
  const world = new SimulationWorld({
    scenarioId: 'urban_grid',
    agentCount: 36,
    presetId: 'balanced',
    seed: 2026,
  });
  addSignalsToAllFourWayJunctions(world.scenario);
  world.trafficLights = new TrafficLightManager(world.scenario);
  world.setTrafficLightsEnabled(true);
  const monitor = new JunctionFlowMonitor(world.scenario, { lightsEnabled: true });

  for (let step = 0; step < 45 * 60; step++) {
    world.step();
    if (step % 15 === 0) {
      monitor.sample(world.getAllAgents(), 0.25, true, world.simTime, world.trafficLights);
    }
  }
  const summary = monitor.getSummary({ jamThresholdSec: 7.0, excludeFiveWay: true });
  assert.equal(
    summary.deadlockedCount,
    0,
    `Expected 0 deadlocked 4-way junctions, got ${summary.deadlockedCount}: ${JSON.stringify(summary.junctions.filter((j) => j.deadlocked))}`
  );
  assert.ok(
    summary.greenStoppedPct < 30.0,
    `Expected greenStoppedPct < 30.0%, got ${summary.greenStoppedPct.toFixed(1)}% (stopped=${summary.greenStoppedSamples}/${summary.greenApproachSamples})`
  );
  assert.ok(
    summary.maxSingleGreenFrontStallSec < 4.5,
    `Expected maxSingleGreenFrontStallSec < 4.5s, got ${summary.maxSingleGreenFrontStallSec.toFixed(2)}s`
  );
  assert.ok(
    summary.maxCumulativeGreenFrontStallSec < 6.5,
    `Expected maxCumulativeGreenFrontStallSec < 6.5s, got ${summary.maxCumulativeGreenFrontStallSec.toFixed(2)}s`
  );
  assert.ok(
    summary.stalledGreenPct < 10.0,
    `Expected stalledGreenPct < 10.0%, got ${summary.stalledGreenPct.toFixed(1)}% (${summary.stalledGreenPhases}/${summary.queuedGreenPhases})`
  );
  assert.ok(
    summary.totalThroughput >= 45,
    `Expected totalThroughput >= 45, got ${summary.totalThroughput}`
  );
  assert.ok(world.stats.allAgentCollisions <= 1, `Expected <= 1 collisions, got ${world.stats.allAgentCollisions}`);
  assert.ok(
    world.stats.fleetWrongWayPct < 2.5,
    `Expected fleetWrongWayPct < 2.5%, got ${world.stats.fleetWrongWayPct.toFixed(2)}%`
  );
});

test('Speed unit conversions, cycling, slider specs and persistence stay consistent', () => {
  for (const [unit, factor] of Object.entries({ kmh: 3.6, mph: 2.236936, ms: 1.0 })) {
    assert.ok(SPEED_UNITS[unit], `Missing unit ${unit}`);
    assert.equal(SPEED_UNITS[unit].factor, factor);
    assert.ok(Math.abs(mpsToDisplay(10, unit) - 10 * factor) < 1e-9);
    assert.ok(Math.abs(displayToMps(mpsToDisplay(10, unit), unit) - 10) < 1e-9);
  }
  assert.equal(DEFAULT_SPEED_UNIT, 'kmh');
  assert.equal(formatSpeed(10, 'kmh'), '36.0');
  assert.equal(formatSpeed(10, 'kmh', 0), '36');
  assert.equal(formatSpeed(10, 'ms'), '10.0');
  assert.ok(Math.abs(Number(formatSpeed(10, 'mph')) - 22.4) < 0.06);
  assert.equal(cycleSpeedUnit('kmh'), 'mph');
  assert.equal(cycleSpeedUnit('mph'), 'ms');
  assert.equal(cycleSpeedUnit('ms'), 'kmh');
  assert.equal(cycleSpeedUnit('unknown'), 'mph');

  const meta = SLIDER_META.find((m) => m.key === 'targetSpeed');
  assert.ok(meta && meta.valueKind === 'speed');
  for (const unit of ['kmh', 'mph', 'ms']) {
    const spec = getSliderDisplaySpec(meta, unit);
    assert.equal(spec.isSpeed, true);
    assert.equal(spec.unitId, unit);
    assert.equal(spec.unitLabel, SPEED_UNITS[unit].label);
    assert.ok(Math.abs(spec.toDisplay(10) - mpsToDisplay(10, unit)) < 1e-9);
    assert.ok(Math.abs(spec.fromDisplay(spec.toDisplay(10)) - 10) < 1e-9);
    assert.equal(spec.fromDisplay(-100), meta.min);
    assert.equal(spec.fromDisplay(1e6), meta.max);
    assert.ok(spec.formatDisplay(spec.toDisplay(meta.min)).includes(SPEED_UNITS[unit].label));
    assert.ok(spec.formatInternal(meta.min).includes(SPEED_UNITS[unit].label));
    assert.ok(spec.min <= mpsToDisplay(meta.min, unit) + 1e-6);
    assert.ok(spec.max >= mpsToDisplay(meta.max, unit) - 1e-6);
  }
  const delaySpec = getSliderDisplaySpec(SLIDER_META.find((m) => m.key === 'reactionDelay'), 'kmh');
  assert.equal(delaySpec.isSpeed, false);
  assert.equal(delaySpec.toDisplay(0.3), 0.3);
  assert.equal(delaySpec.fromDisplay(0.3), 0.3);

  const prevDesc = Object.getOwnPropertyDescriptor(globalThis, 'localStorage');
  const store = {
    data: {},
    getItem(k) { return Object.hasOwn(this.data, k) ? this.data[k] : null; },
    setItem(k, v) { this.data[k] = String(v); },
  };
  Object.defineProperty(globalThis, 'localStorage', { value: store, configurable: true, writable: true });
  try {
    assert.equal(saveSpeedUnit('mph'), 'mph');
    assert.equal(loadSpeedUnit(), 'mph');
    assert.equal(saveSpeedUnit('not-a-unit'), 'kmh');
    assert.equal(loadSpeedUnit(), 'kmh');
  } finally {
    if (prevDesc) Object.defineProperty(globalThis, 'localStorage', prevDesc);
    else delete globalThis.localStorage;
  }
});

test('Vehicle type presets cover fleet, geometry metadata and stop-line buffer', () => {
  const expectedKeys = ['articulated_bus', 'bus', 'car', 'semi_truck', 'van'];
  assert.deepEqual(Object.keys(VEHICLE_TYPES).sort(), expectedKeys);
  const shareSum = Object.values(VEHICLE_TYPES).reduce((s, t) => s + t.fleetShare, 0);
  assert.ok(Math.abs(shareSum - 1) < 1e-6, `fleet shares should sum to 1, got ${shareSum}`);
  const ids = new Set();
  for (const key of expectedKeys) {
    const spec = VEHICLE_TYPES[key];
    ids.add(spec.typeId);
    assert.equal(getVehicleType(key), spec);
    assert.equal(getVehicleType(spec.typeId), spec);
    assert.equal(spec.circleCount, spec.bodyCircleCount + (spec.trailer ? spec.trailer.circleCount : 0));
    assert.ok(spec.circleCount <= MAX_VEHICLE_CIRCLES);
    const v = new Vehicle({ vehicleType: key });
    assert.equal(v.vehicleType, key);
    assert.equal(v.vehicleTypeId, spec.typeId);
    assert.equal(v.hasTrailer, Boolean(spec.trailer));
    assert.equal(v.circleCount, spec.circleCount);
    assert.ok(Number.isFinite(v.trailerTheta));
  }
  assert.equal(ids.size, 5);
  assert.equal(getVehicleType('missing'), VEHICLE_TYPES.car);
  assert.equal(getVehicleType(999), VEHICLE_TYPES.car);
  assert.equal(VEHICLE_TYPES.car.trailer, null);
  assert.equal(VEHICLE_TYPES.articulated_bus.trailer.length, 4.8);
  assert.equal(VEHICLE_TYPES.semi_truck.trailer.length, 7.0);
  assert.equal(VEHICLE_TYPES.semi_truck.totalLength, 11.0);
  assert.equal(VEHICLE_TYPES.articulated_bus.totalLength, 11.1);

  const byId = new Vehicle({ vehicleTypeId: 4 });
  assert.equal(byId.vehicleType, 'semi_truck');
  assert.equal(byId.vehicleTypeId, 4);
  assert.equal(byId.hasTrailer, true);
  assert.equal(byId.length, 4.6);
  assert.equal(byId.width, 2.35);

  const car = new Vehicle({ vehicleType: 'car' });
  const bus = new Vehicle({ vehicleType: 'bus' });
  const semi = new Vehicle({ vehicleType: 'semi_truck' });
  assert.ok(Math.abs(vehicleStopLineBuffer(car) - (4.4 * 0.5 + 0.35)) < 1e-6);
  assert.ok(vehicleStopLineBuffer(car) >= 2.2);
  assert.ok(Math.abs(vehicleStopLineBuffer(bus) - (8.8 * 0.5 + 0.35)) < 1e-6);
  assert.ok(vehicleStopLineBuffer(bus) > vehicleStopLineBuffer(semi));
  assert.ok(vehicleStopLineBuffer(semi) > vehicleStopLineBuffer(car));
});

test('Articulated trailer follows straight, lags in turns and reverse jackknife guard bounds articulation', () => {
  const semi = new Vehicle({ x: 0, y: 0, theta: 0, v: 5, vehicleType: 'semi_truck' });
  const params = semi.vehicleParams;
  for (let i = 0; i < 120; i++) semi.step(0, 0, 1 / 60);
  assert.ok(semi.x > 8, `Expected forward travel, got x=${semi.x}`);
  assert.ok(Math.abs(wrapAngle(semi.theta)) < 1e-6);
  assert.ok(Math.abs(wrapAngle(semi.trailerTheta)) < 1e-6);
  const hitch = semi.getHitchPoint();
  const trailer = semi.getTrailerPose();
  assert.ok(Math.abs(hitch.x - (semi.x + params.hitchOffset)) < 1e-9);
  assert.ok(Math.abs(hitch.y - semi.y) < 1e-9);
  assert.ok(Math.abs(trailer.x - (hitch.x - params.trailerCenterOffset)) < 1e-9);
  assert.ok(Math.abs(trailer.y - hitch.y) < 1e-9);
  assert.equal(trailer.length, params.trailer.length);
  assert.equal(trailer.width, params.trailer.width);
  assert.equal(new Vehicle({ vehicleType: 'car' }).getHitchPoint(), null);
  assert.equal(new Vehicle({ vehicleType: 'car' }).getTrailerPose(), null);

  // Turning: trailer yaw lags tractor heading but stays within articulation limits.
  const turning = new Vehicle({ x: 0, y: 0, theta: 0, v: 6, vehicleType: 'articulated_bus' });
  let maxGamma = 0;
  for (let i = 0; i < 180; i++) {
    turning.step(0, 0.4, 1 / 60);
    maxGamma = Math.max(maxGamma, Math.abs(wrapAngle(turning.theta - turning.trailerTheta)));
  }
  const tp = turning.getTrailerPose();
  const hp = turning.getHitchPoint();
  assert.ok(Math.abs(Math.hypot(tp.x - hp.x, tp.y - hp.y) - turning.vehicleParams.trailerCenterOffset) < 1e-6);
  assert.ok(wrapAngle(turning.theta) > 0.5, `Expected tractor to turn, theta=${turning.theta}`);
  assert.ok(maxGamma > 0.15, `Expected trailer lag during turn, maxGamma=${maxGamma}`);
  assert.ok(maxGamma <= turning.vehicleParams.maxArticulation + 1e-6);

  // Reverse full-lock: guard clamps relative articulation and vehicle stays finite.
  for (const typeKey of ['articulated_bus', 'semi_truck']) {
    const v = new Vehicle({ x: 0, y: 0, theta: 0, v: 0, vehicleType: typeKey });
    const maxArtic = v.vehicleParams.maxArticulation;
    let peak = 0;
    for (let i = 0; i < 60 * 12; i++) {
      v.step(-3, 2.0, 1 / 60, v.vehicleParams, null, true);
      const gamma = Math.abs(wrapAngle(v.theta - v.trailerTheta));
      peak = Math.max(peak, gamma);
      assert.ok(Number.isFinite(v.x) && Number.isFinite(v.y) && Number.isFinite(v.trailerTheta));
    }
    assert.ok(v.v < -1.5, `${typeKey} should reverse, got v=${v.v}`);
    assert.ok(peak <= maxArtic + 1e-6, `${typeKey} exceeded max articulation: ${peak} > ${maxArtic}`);
    assert.ok(peak >= maxArtic - 0.02, `${typeKey} expected guard to engage near limit, peak=${peak}`);
  }

  // stepKinematics falls back to state.vehicleParams, then to default VEHICLE_PARAMS.
  const st = { x: 0, y: 0, theta: 0, v: 0, a: 0, delta: 0, trailerTheta: 0, vehicleParams: VEHICLE_TYPES.semi_truck };
  stepKinematics(st, 10, 0, 1 / 60);
  assert.ok(Math.abs(st.v - VEHICLE_TYPES.semi_truck.maxAccel / 60) < 1e-9);
  assert.equal(st.vehicleParams.key, 'semi_truck');
  const plain = { x: 0, y: 0, theta: 0, v: 0, a: 0, delta: 0 };
  stepKinematics(plain, 10, 0, 1 / 60);
  assert.ok(Math.abs(plain.v - VEHICLE_PARAMS.maxAccel / 60) < 1e-9);
  assert.equal(plain.hasTrailer, undefined);
});

test('Trailer tail collides with vehicles and circles while tractor OBB stays clear', () => {
  const semi = new Vehicle({ x: 100, y: 50, theta: 0, v: 0, vehicleType: 'semi_truck' });
  const tailCar = new Vehicle({ x: 91.5, y: 50, theta: 0, v: 0, vehicleType: 'car' });
  const farCar = new Vehicle({ x: 70, y: 50, theta: 0, v: 0, vehicleType: 'car' });
  assert.equal(obbIntersect(semi, tailCar), false, 'tractor OBB alone should not touch car at trailer tail');
  assert.equal(vehicleObbIntersect(semi, tailCar), true, 'trailer OBB should detect tail contact');
  assert.equal(vehicleObbIntersect(semi, farCar), false);
  assert.equal(vehicleObbCircleIntersect(semi, 92.0, 50.0, 0.4), true);
  assert.equal(vehicleObbCircleIntersect(semi, 92.0, 54.0, 0.4), false);
  assert.ok(vehicleCircleMinDist(semi, tailCar) < 0, 'circle envelope should detect trailer tail overlap');
  assert.ok(vehicleCircleMinDist(semi, farCar) > 0);

  const parts = [];
  const car = new Vehicle({ x: 10, y: 10, theta: 0, vehicleType: 'car' });
  assert.equal(getVehicleObbParts(car, parts).length, 1);
  assert.equal(parts[0], car);
  assert.equal(getVehicleObbParts(semi, parts).length, 2);
  const tp = semi.getTrailerPose();
  assert.ok(Math.abs(parts[1].x - tp.x) < 1e-9 && Math.abs(parts[1].y - tp.y) < 1e-9);
  assert.ok(getVehicleEnvelopeRadius(semi) > getVehicleEnvelopeRadius(car) * 2);
  assert.ok(getVehicleEnvelopeRadius(new Vehicle({ vehicleType: 'bus' })) > getVehicleEnvelopeRadius(car));

  const buf = new Float64Array(MAX_VEHICLE_CIRCLES * 3);
  for (const key of Object.keys(VEHICLE_TYPES)) {
    const v = new Vehicle({ vehicleType: key });
    const n = writeVehicleCircles(v, buf);
    assert.equal(n, VEHICLE_TYPES[key].circleCount);
    assert.ok(n <= MAX_VEHICLE_CIRCLES);
    for (let i = 0; i < n; i++) {
      assert.ok(Number.isFinite(buf[i * 3]) && Number.isFinite(buf[i * 3 + 1]) && buf[i * 3 + 2] > 0);
    }
  }
  const nSemi = writeVehicleCircles(semi, buf);
  assert.equal(nSemi, 5);
  const p = semi.vehicleParams;
  const trailerX = semi.x + p.hitchOffset - p.trailerCenterOffset;
  const close = (a, b) => Math.abs(a - b) < 1e-6;
  assert.ok(close(buf[0], 100 + p.circleOffset) && close(buf[1], 50) && close(buf[2], p.circleRadius));
  assert.ok(close(buf[3], 100 - p.circleOffset) && close(buf[4], 50) && close(buf[5], p.circleRadius));
  for (let i = 0; i < p.trailer.circleCount; i++) {
    const j = (p.bodyCircleCount + i) * 3;
    const longitudinal = p.trailer.circleOffset * (1 - (2 * i) / (p.trailer.circleCount - 1));
    assert.ok(close(buf[j], trailerX + longitudinal));
    assert.ok(close(buf[j + 1], 50));
    assert.ok(close(buf[j + 2], p.trailer.circleRadius));
  }
});

test('DSF refines a trailer near-miss in a junction without ignoring a real overlap', () => {
  const truck = new Vehicle({ id: 'truck', x: 100, y: 50, vehicleType: 'semi_truck', isStalled: true });
  const car = new Vehicle({ id: 'ego', x: 93, y: 52.5, v: 0.8 });
  const evaluate = (ruleCtx) => evaluateDsfAtStep(car.x, car.y, car.theta, car.v,
    preparePredictedObstacles([truck], 0, car, null, ruleCtx), 0, 1, null, undefined, undefined, car);
  assert.equal(evaluate(null).hardCollision, true);
  assert.equal(evaluate({ egoInConflictBox: true }).hardCollision, false);
  car.y = 52.1;
  assert.equal(evaluate({ egoInConflictBox: true }).hardCollision, true);
});

test('AEB brakes for a trailer tail in front and guards a trailer backing towards traffic', () => {
  const world = new SimulationWorld({ scenarioId: 'urban_grid', agentCount: 1, pedestrianCount: 0 });
  const ctrl = world.egoController;
  const ego = world.ego;
  Object.assign(ego, { x: 90, y: 125.7, theta: 0, v: 5, delta: 0 });
  const truck = new Vehicle({ id: 'truck', x: 102, y: ego.y, vehicleType: 'semi_truck', isStalled: true });
  assert.equal(ctrl.applySafetyShield(1, [ego], [truck]), ego.vehicleParams.maxBrake);

  world.setEgoVehicleType('semi_truck');
  Object.assign(ego, { v: -1, delta: 0 });
  ctrl.allowReverse = true;
  const rearCar = new Vehicle({ id: 'rear', x: ego.x - 12, y: ego.y, v: 2 });
  assert.ok(ctrl.applySafetyShield(-1, [ego, rearCar], []) > 0);
});

test('Heavy vehicles auto-return right only when safe, with switch, turn guidance and lane-0 exceptions', () => {
  const dp = { ...DRIVER_PRESETS.balanced };
  const runLane = (costmap, vehicle, perceived, opts = {}) => {
    const lc = new LaneChangeManager();
    let d;
    const frames = opts.frames || 40;
    for (let i = 0; i < frames; i++) {
      const callOpts = { dt: 1 / 60, driverParams: dp, heavyKeepRightEnabled: opts.keepRight !== false, ...(opts.extra || {}) };
      if (opts.keepRight === false) callOpts.heavyKeepRightEnabled = false;
      d = lc.update(vehicle, costmap, perceived, callOpts);
    }
    return { d, lc };
  };
  const baseY = 100;
  const laneW = 3.5;
  const hw = 10.5;
  const lpd = 3;
  const mock = {
    hasRoadHierarchy: true,
    junctions: [],
    sampleLaneInfo(x, y, heading, out) {
      const s = y - baseY;
      out.onRoad = s >= 0 && s <= hw;
      out.isOneWay = false;
      out.roadClass = ROAD_CLASS.ARTERIAL;
      out.speedLimit = 13.2;
      out.dirX = 1;
      out.dirY = 0;
      out.desiredSign = 1;
      out.signedOff = s;
      out.halfWidth = hw;
      out.laneCount = lpd;
      out.laneWidth = laneW;
      out.laneIndex = Math.max(0, Math.min(lpd - 1, Math.floor(s / laneW)));
      out.lanesPerDir = lpd;
      out.isSolid = false;
      out.laneErr = 0;
      out.proj = 1;
      out.absProj = 1;
      return out;
    },
  };

  // 1. Safe empty lane: heavy bus in lane 0 merges right; disabled switch or car stays put.
  const bus = new Vehicle({ x: 90, y: baseY + 1.75, theta: 0, v: 7, vehicleType: 'bus' });
  const safeRes = runLane(mock, bus, []);
  assert.equal(safeRes.d.state, 'COMMITTED');
  assert.equal(safeRes.d.targetLaneIdx, 1);
  assert.equal(safeRes.d.desiredTurnSignal, 1);
  const offRes = runLane(mock, new Vehicle({ x: 90, y: baseY + 1.75, theta: 0, v: 7, vehicleType: 'bus' }), [], { keepRight: false });
  assert.equal(offRes.d.state, 'KEEP');
  assert.equal(offRes.d.targetLaneIdx, 0);
  const carRes = runLane(mock, new Vehicle({ x: 90, y: baseY + 1.75, theta: 0, v: 7, vehicleType: 'car' }), []);
  assert.equal(carRes.d.state, 'KEEP');

  // 2. Left-turn preference overrides keep-right; junction allowed lanes protect current lane.
  const leftTurn = runLane(mock, new Vehicle({ x: 90, y: baseY + 5.25, theta: 0, v: 7, vehicleType: 'bus' }), [], {
    extra: { targetLanePreference: 0 },
  });
  assert.equal(leftTurn.d.state, 'COMMITTED');
  assert.equal(leftTurn.d.targetLaneIdx, 0);
  assert.equal(leftTurn.d.desiredTurnSignal, -1);
  const guided = runLane(mock, new Vehicle({ x: 90, y: baseY + 1.75, theta: 0, v: 7, vehicleType: 'bus' }), [], {
    extra: { allowedLaneIndices: [0], distToJunctionEntry: 20 },
  });
  assert.equal(guided.d.state, 'KEEP');
  assert.equal(guided.d.targetLaneIdx, 0);

  // 3. Lane-0 protection: with right lane blocked and a slow lead, heavy stays out of inner lane 0; car may use it.
  const slow = { id: 'slow', x: 99, y: baseY + 5.25, theta: 0, v: 1.0, observedStationarySec: 0 };
  const blockRight = { id: 'blk2', x: 96, y: baseY + 8.75, theta: 0, v: 0, observedStationarySec: 3 };
  const heavyBlocked = runLane(mock, new Vehicle({ x: 90, y: baseY + 5.25, theta: 0, v: 7, vehicleType: 'bus' }), [slow, blockRight], { frames: 200 });
  assert.equal(heavyBlocked.d.state, 'KEEP');
  assert.equal(heavyBlocked.d.slowLeadInLane, true);
  const carBlocked = runLane(mock, new Vehicle({ x: 90, y: baseY + 5.25, theta: 0, v: 7, vehicleType: 'car' }), [slow, blockRight], { frames: 200 });
  assert.equal(carBlocked.d.state, 'COMMITTED');
  assert.equal(carBlocked.d.targetLaneIdx, 0);

  // 4. Stationary blockage in leftmost lane still forces heavy to leave lane 0 rightward.
  const blockOwn = { id: 'blk0', x: 98, y: baseY + 1.75, theta: 0, v: 0, observedStationarySec: 3 };
  const blockedOwn = runLane(mock, new Vehicle({ x: 90, y: baseY + 1.75, theta: 0, v: 7, vehicleType: 'bus' }), [blockOwn], { frames: 60 });
  assert.equal(blockedOwn.d.state, 'COMMITTED');
  assert.equal(blockedOwn.d.targetLaneIdx, 1);

  // 5. Rear clearance scales with trailer size: fast close rear blocks semi merge, far rear allows it.
  const semiBlocked = runLane(
    mock,
    new Vehicle({ x: 90, y: baseY + 1.75, theta: 0, v: 7, vehicleType: 'semi_truck' }),
    [{ id: 'rear', x: 70, y: baseY + 5.25, theta: 0, v: 12, observedStationarySec: 0 }]
  );
  assert.equal(semiBlocked.d.state, 'KEEP');
  const semiSafe = runLane(
    mock,
    new Vehicle({ x: 90, y: baseY + 1.75, theta: 0, v: 7, vehicleType: 'semi_truck' }),
    [{ id: 'rear', x: 55, y: baseY + 5.25, theta: 0, v: 12, observedStationarySec: 0 }]
  );
  assert.equal(semiSafe.d.state, 'COMMITTED');
  assert.equal(semiSafe.d.targetLaneIdx, 1);

  // 6. Real urban_grid multi-lane H1 integration check.
  const cm = new CostMap(createScenario('urban_grid'));
  const realBus = new Vehicle({ x: 90, y: 121.9, theta: 0, v: 7, vehicleType: 'bus' });
  const realRes = runLane(cm, realBus, []);
  assert.equal(realRes.d.state, 'COMMITTED');
  assert.equal(realRes.d.targetLaneIdx, 1);
  const realOff = runLane(cm, new Vehicle({ x: 90, y: 121.9, theta: 0, v: 7, vehicleType: 'bus' }), [], { keepRight: false });
  assert.equal(realOff.d.state, 'KEEP');
});

test('Perception occlusion is widened by trailer OBB and carries heavy vehicle metadata', () => {
  const cm = new CostMap(createScenario('urban_grid'));
  const driver = { ...DRIVER_PRESETS.balanced, reactionDelay: 0, noiseLevel: 0 };
  const ego = new Vehicle({ x: 60, y: 125.7, theta: 0, v: 5 });
  const target = new Vehicle({ id: 'target', x: 85, y: 125.7, theta: 0, v: 0 });

  const clearP = new HumanPerception(cm, 7);
  const clearRes = clearP.update(0, 0.1, ego, [target], [], driver);
  assert.equal(clearRes.visibleIds.has('target'), true, 'Target ahead should be visible without blocker');

  const semi = new Vehicle({ id: 'semi', x: 75, y: 118, theta: -Math.PI / 2, v: 0, vehicleType: 'semi_truck' });
  const blockedP = new HumanPerception(cm, 7);
  const blockedRes = blockedP.update(0, 0.1, ego, [target, semi], [], driver);
  assert.equal(blockedRes.visibleIds.has('semi'), true);
  assert.equal(blockedRes.visibleIds.has('target'), false, 'Trailer OBB should occlude target beyond it');
  const seen = blockedRes.vehicles.find((v) => v.id === 'semi');
  assert.ok(seen);
  assert.equal(seen.vehicleTypeId, 4);
  assert.equal(seen.circleCount, 5);
  assert.equal(seen.hasTrailer, true);
  assert.ok(Math.abs(wrapAngle(seen.trailerTheta - semi.trailerTheta)) < 1e-6);

  const carBlocker = new Vehicle({ id: 'carblock', x: 75, y: 118, theta: -Math.PI / 2, v: 0, vehicleType: 'car' });
  const carP = new HumanPerception(cm, 7);
  const carRes = carP.update(0, 0.1, ego, [target, carBlocker], [], driver);
  assert.equal(carRes.visibleIds.has('target'), true, 'Small car at same pose should not block target');
});

test('Deterministic vehicle type sampling covers fleet shares and narrow/compact constraints', () => {
  const arterial = { onRoad: true, laneWidth: 3.8, roadClass: ROAD_CLASS.ARTERIAL };
  const rng = createRng(2026);
  const keys = [];
  for (let i = 0; i < 400; i++) keys.push(pickVehicleType(rng, undefined, arterial, 'urban_grid'));
  const counts = {};
  for (const k of keys) counts[k] = (counts[k] || 0) + 1;
  for (const key of Object.keys(VEHICLE_TYPES)) {
    assert.ok((counts[key] || 0) > 0, `Expected ${key} to appear in arterial fleet sample, got ${JSON.stringify(counts)}`);
  }
  assert.ok(counts.car > counts.semi_truck, `Expected car more frequent than semi_truck, got ${JSON.stringify(counts)}`);

  const rng2 = createRng(2026);
  const replay = [];
  for (let i = 0; i < 400; i++) replay.push(pickVehicleType(rng2, undefined, arterial, 'urban_grid'));
  assert.deepEqual(replay, keys);

  const rngCompact = createRng(11);
  for (let i = 0; i < 200; i++) {
    const k = pickVehicleType(rngCompact, ROAD_CLASS.ARTERIAL, arterial, 'five_way');
    assert.ok(k !== 'semi_truck' && k !== 'articulated_bus', `Compact scenario must not spawn ${k}`);
  }
  const rngLocal = createRng(12);
  for (let i = 0; i < 200; i++) {
    const k = pickVehicleType(rngLocal, ROAD_CLASS.LOCAL, { onRoad: true, laneWidth: 2.5 }, 'urban_grid');
    assert.ok(k === 'car' || k === 'van', `Narrow local road must only spawn car/van, got ${k}`);
  }
});

test('Single-thread world exposes ego vehicle type switching, heavy keep-right flag and typed stalls', () => {
  const world = new SimulationWorld({
    scenarioId: 'urban_grid',
    agentCount: 8,
    seed: 2026,
    egoVehicleType: 'semi_truck',
    heavyKeepRightEnabled: false,
    mixedFleetEnabled: false,
  });
  assert.equal(world.ego.vehicleType, 'semi_truck');
  assert.equal(world.ego.vehicleTypeId, 4);
  assert.equal(world.ego.hasTrailer, true);
  assert.equal(world.heavyKeepRightEnabled, false);
  for (const a of world.getAllAgents()) {
    if (a.vehicle.id !== 'ego') assert.equal(a.vehicle.vehicleType, 'car');
  }
  assert.equal(world.setEgoVehicleType('bus'), 'bus');
  assert.equal(world.ego.vehicleType, 'bus');
  assert.equal(world.ego.vehicleTypeId, 2);
  assert.equal(world.ego.hasTrailer, false);
  assert.equal(world.ego.length, 8.8);
  assert.equal(world.setEgoVehicleType(4), 'semi_truck');
  assert.equal(world.ego.hasTrailer, true);

  assert.equal(world.setHeavyKeepRightEnabled(false), false);
  assert.equal(world.heavyKeepRightEnabled, false);
  assert.equal(world.trafficManager.heavyKeepRightEnabled, false);
  assert.equal(world.setHeavyKeepRightEnabled(true), true);
  assert.equal(world.trafficManager.heavyKeepRightEnabled, true);

  const stalled = world.addStalledCar(100, 121.9, 0, 0, 'bus');
  assert.ok(stalled);
  assert.equal(stalled.vehicleType, 'bus');
  assert.equal(stalled.vehicleTypeId, 2);
  assert.equal(stalled.circleCount, 4);
  assert.equal(stalled.hasTrailer, false);
  const stalledSemi = world.addStalledCar(120, 121.9, 0, 0, 'semi_truck');
  assert.ok(stalledSemi);
  assert.equal(stalledSemi.vehicleType, 'semi_truck');
  assert.equal(stalledSemi.vehicleTypeId, 4);
  assert.equal(stalledSemi.hasTrailer, true);
  assert.equal(stalledSemi.circleCount, 5);
  assert.ok(Math.abs(wrapAngle(stalledSemi.trailerTheta)) < 1e-6);
});
