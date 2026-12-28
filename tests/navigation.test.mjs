import test from 'node:test';
import assert from 'node:assert/strict';

import { createScenario } from '../src/map/scenarios.js';
import { CostMap } from '../src/map/costmap.js';
import { JunctionGuideResolver } from '../src/map/junctionGuides.js';
import { RoadGraph, buildRoadGraph } from '../src/nav/roadGraph.js';
import { TrafficStateEstimator } from '../src/nav/trafficState.js';
import { planTbtRoute, NavSession } from '../src/nav/tbtRouter.js';
import { CorridorFlowFieldCache } from '../src/nav/corridorFlowField.js';
import { SimulationWorld } from '../src/sim/world.js';
import { Vehicle } from '../src/sim/vehicle.js';
import { TrafficLightManager, getSignalColorForTurn } from '../src/sim/trafficLights.js';
import { ParallelSimulationWorld } from '../src/parallel/parallelWorld.js';
import { getDefaultWorkerCount } from '../src/parallel/workerBridge.js';

const ENABLED_SCENARIOS = [
  'urban_grid',
  'hierarchical_city',
  'cloverleaf_interchange',
  'metropolis_ring',
];

const DISABLED_SCENARIOS = [
  'five_way',
  'stalled_overtake',
  'blind_intersection',
  'plaza_chaos',
];

function assertFiniteRoute(route, label) {
  assert.ok(route, `${label}: expected non-null route`);
  assert.ok(Array.isArray(route.edgeIds) && route.edgeIds.length >= 1, `${label}: expected >= 1 edge`);
  assert.ok(Number.isFinite(route.totalLength) && route.totalLength > 0, `${label}: expected finite positive totalLength`);
  assert.ok(Number.isFinite(route.etaSec) && route.etaSec > 0, `${label}: expected finite positive etaSec`);
  assert.ok(Array.isArray(route.polyline) && route.polyline.length >= 2, `${label}: expected polyline with >= 2 points`);
  assert.ok(Array.isArray(route.maneuvers) && route.maneuvers.length >= 1, `${label}: expected maneuvers`);
  assert.equal(route.maneuvers[route.maneuvers.length - 1].turnType, 'arrive', `${label}: last maneuver should be arrive`);
}

// ---------------------------------------------------------------------------
// 1. RoadGraph across all enabled network scenarios
// ---------------------------------------------------------------------------

test('RoadGraph builds cleanly for all enabled network scenarios and routes key portal->exit pairs', () => {
  for (const id of ENABLED_SCENARIOS) {
    const scenario = createScenario(id);
    const rg = buildRoadGraph(scenario);
    assert.equal(rg.enabled, true, `${id}: expected roadGraph.enabled === true`);
    assert.ok(rg.edgeCount >= 4, `${id}: expected >= 4 edges`);
    assert.ok(rg.nodes.length >= 4, `${id}: expected >= 4 nodes`);

    // Default ego -> goal route
    const egoRoute = planTbtRoute(rg, scenario.egoStart, scenario.goal, null, { seed: 2026 });
    assertFiniteRoute(egoRoute, `${id} ego->goal`);

    const entries = scenario.entryPortals || [];
    const exits = scenario.exitPortals || [];
    assert.ok(entries.length > 0 && exits.length > 0, `${id}: expected entryPortals and exitPortals`);

    // Sample several portal->exit pairs across the graph
    const l0Entry = entries.find((p) => (p.level || 0) === 0);
    const l1Entry = entries.find((p) => (p.level || 0) === 1);
    const l0Exit = exits.find((p) => (p.level || 0) === 0);
    const l1Exit = exits.find((p) => (p.level || 0) === 1);

    if (l0Entry && l0Exit) {
      const r = planTbtRoute(rg, l0Entry, l0Exit, null, { seed: 101 });
      assertFiniteRoute(r, `${id} L0->L0`);
    }

    if (id === 'hierarchical_city' || id === 'cloverleaf_interchange' || id === 'metropolis_ring') {
      // L0 -> L1 ramp transition
      assert.ok(l0Entry && l1Exit, `${id}: expected L0 entry and L1 exit`);
      const r01 = planTbtRoute(rg, l0Entry, l1Exit, null, { seed: 202 });
      assertFiniteRoute(r01, `${id} L0->L1`);
      assert.ok(
        r01.edgeIds.some((eid) => rg.edges[eid].kind === 'ramp'),
        `${id} L0->L1 route must traverse a ramp edge`
      );

      // L1 -> L0 ramp transition
      let startL1 = l1Entry;
      if (!startL1) {
        const l1RoadEdge = rg.edges.find((e) => e.level === 1 && e.kind === 'road');
        assert.ok(l1RoadEdge, `${id}: expected at least one L1 road edge`);
        const mid = rg.getEdgePointAtS(l1RoadEdge.id, l1RoadEdge.length * 0.5);
        startL1 = { x: mid.x, y: mid.y, theta: Math.atan2(mid.dy, mid.dx), level: 1 };
      }
      assert.ok(l0Exit, `${id}: expected L0 exit`);
      const r10 = planTbtRoute(rg, startL1, l0Exit, null, { seed: 303 });
      assertFiniteRoute(r10, `${id} L1->L0`);
      assert.ok(
        r10.edgeIds.some((eid) => rg.edges[eid].kind === 'ramp'),
        `${id} L1->L0 route must traverse a ramp edge`
      );
    }
  }
});

test('RoadGraph roundabouts on urban_grid and metropolis_ring have CCW tangents', () => {
  for (const id of ['urban_grid', 'metropolis_ring']) {
    const scenario = createScenario(id);
    const rg = buildRoadGraph(scenario);
    assert.ok(rg.roundabouts.length >= 1, `${id}: expected >= 1 roundabout`);
    const rbEdges = rg.edges.filter((e) => e.kind === 'roundabout');
    assert.ok(rbEdges.length >= 4, `${id}: expected >= 4 roundabout edges`);

    for (const edge of rbEdges) {
      const rb = rg.roundabouts[edge.roundaboutIdx >= 0 ? edge.roundaboutIdx : 0];
      assert.ok(rb, `${id}: expected roundabout metadata for edge ${edge.id}`);
      for (const p of edge.points) {
        const rx = p.x - rb.x;
        const ry = p.y - rb.y;
        const d = Math.hypot(rx, ry);
        assert.ok(d > 1.0, `${id}: roundabout edge point too close to center`);
        // CCW tangent in y-down coordinates: (ry/d, -rx/d)
        const dot = (ry / d) * p.dx + (-rx / d) * p.dy;
        assert.ok(dot > 0.9, `${id}: expected CCW tangent dot > 0.9, got ${dot.toFixed(4)} on edge ${edge.id}`);
      }
    }
  }
});

test('RoadGraph is disabled on the 4 small non-network scenarios', () => {
  for (const id of DISABLED_SCENARIOS) {
    const scenario = createScenario(id);
    const rg = buildRoadGraph(scenario);
    assert.equal(rg.enabled, false, `${id}: expected roadGraph.enabled === false`);
  }
});

test('RoadGraph serialize() and RoadGraph.fromSerialized() round-trip cleanly', () => {
  for (const id of ['urban_grid', 'metropolis_ring']) {
    const scenario = createScenario(id);
    const rg = buildRoadGraph(scenario);
    const hydrated = RoadGraph.fromSerialized(rg.serialize());

    assert.equal(hydrated.enabled, rg.enabled);
    assert.equal(hydrated.edgeCount, rg.edgeCount);
    assert.equal(hydrated.nodes.length, rg.nodes.length);
    assert.equal(hydrated.junctions.length, rg.junctions.length);
    assert.equal(hydrated.roundabouts.length, rg.roundabouts.length);
    assert.equal(hydrated.numLevels, rg.numLevels);
    assert.equal(hydrated.maxSpeedLimit, rg.maxSpeedLimit);

    const r1 = planTbtRoute(rg, scenario.egoStart, scenario.goal, null, { seed: 2026 });
    const r2 = planTbtRoute(hydrated, scenario.egoStart, scenario.goal, null, { seed: 2026 });
    assertFiniteRoute(r1, `${id} original`);
    assertFiniteRoute(r2, `${id} hydrated`);
    assert.deepEqual(r2.edgeIds, r1.edgeIds);
    assert.equal(r2.totalLength, r1.totalLength);
    assert.equal(r2.etaSec, r1.etaSec);

    const p1 = rg.matchPose(scenario.egoStart.x, scenario.egoStart.y, scenario.egoStart.theta, scenario.egoStart.level || 0);
    const p2 = hydrated.matchPose(scenario.egoStart.x, scenario.egoStart.y, scenario.egoStart.theta, scenario.egoStart.level || 0);
    assert.deepEqual(p2, p1);
  }
});

// ---------------------------------------------------------------------------
// 2. Real-time congestion perception & dynamic rerouting
// ---------------------------------------------------------------------------

test('TrafficStateEstimator detects congestion, NavSession reroutes, and setCongestionAware(false) resets travelTime', () => {
  const scenario = createScenario('urban_grid');
  const costmap = new CostMap(scenario);
  const rg = buildRoadGraph(scenario, costmap);
  const estimator = new TrafficStateEstimator(rg);
  const corridorCache = new CorridorFlowFieldCache(128);

  const session = new NavSession({
    roadGraph: rg,
    costmap,
    corridorCache,
    seed: 2026,
    presetId: 'balanced',
  });

  const ego = {
    x: scenario.egoStart.x,
    y: scenario.egoStart.y,
    theta: scenario.egoStart.theta,
    v: 5.0,
    level: 0,
  };
  assert.equal(session.planGoal(ego, scenario.goal, estimator.edgeTravelTime, 0), true);
  assert.ok(session.route.edgeIds.length >= 3, 'Expected multi-edge route on urban_grid');

  // Choose the mainline arterial segment right after start edge (jam 2 consecutive edges on the corridor)
  const jamEdgeId = session.route.edgeIds[1];
  const jamEdge2Id = session.route.edgeIds[2];
  const jamEdge = rg.edges[jamEdgeId];
  const freeTravelTime = estimator.edgeTravelTime[jamEdgeId];

  // Inject stationary/slow vehicles and a stalled car on the jammed arterial corridor
  const jamVehicles = [];
  const stalledCars = [];
  for (const eId of [jamEdgeId, jamEdge2Id]) {
    if (eId === undefined) continue;
    const e = rg.edges[eId];
    for (let i = 0; i < 6; i++) {
      const s = e.length * (0.18 + i * 0.12);
      const pt = rg.getEdgePointAtS(eId, s);
      const rx = -pt.dy;
      const ry = pt.dx;
      const lat = i % 2 === 0 ? 1.9 : 5.2;
      jamVehicles.push({
        x: pt.x + rx * lat,
        y: pt.y + ry * lat,
        theta: Math.atan2(pt.dy, pt.dx),
        v: i < 4 ? 0.1 : 0.4,
        level: pt.level || 0,
      });
    }
    const stallPt = rg.getEdgePointAtS(eId, e.length * 0.52);
    stalledCars.push({
      x: stallPt.x + (-stallPt.dy) * 2.0,
      y: stallPt.y + stallPt.dx * 2.0,
      theta: Math.atan2(stallPt.dy, stallPt.dx),
      level: stallPt.level || 0,
    });
  }

  for (let tick = 0; tick < 16; tick++) {
    estimator.update(jamVehicles, stalledCars, 0.5, tick * 0.5);
  }

  assert.ok(
    estimator.edgeSpeedRatio[jamEdgeId] < 0.6,
    `Expected edgeSpeedRatio < 0.6 on jammed edge ${jamEdgeId}, got ${estimator.edgeSpeedRatio[jamEdgeId].toFixed(3)}`
  );
  assert.ok(
    estimator.edgeTravelTime[jamEdgeId] > freeTravelTime * 1.8,
    `Expected edgeTravelTime (${estimator.edgeTravelTime[jamEdgeId].toFixed(2)}) >> freeFlow (${freeTravelTime.toFixed(2)})`
  );

  // Confirm NavSession dynamically reroutes around the jammed arterial edge
  const simTimePastStagger = session.nextRerouteTime + 0.1;
  const upd = session.update(ego, estimator.edgeTravelTime, estimator.edgeSpeedRatio, simTimePastStagger);
  assert.equal(upd.rerouted, true, 'Expected NavSession to dynamically reroute around jam');
  assert.ok(session.rerouteCount >= 1, `Expected rerouteCount >= 1, got ${session.rerouteCount}`);
  assert.ok(session.lastSavedSec >= 3.0, `Expected lastSavedSec >= 3.0, got ${session.lastSavedSec.toFixed(2)}`);
  assert.ok(!session.route.edgeIds.includes(jamEdgeId), 'Expected rerouted path to bypass jammed edge');

  // Verify disabling congestion-awareness resets edgeTravelTime while keeping edgeSpeedRatio live
  const ratioWhileJammed = estimator.edgeSpeedRatio[jamEdgeId];
  estimator.setCongestionAware(false);
  const expectedStatic = (jamEdge.freeTime || 0) + (jamEdge.signalDelaySec || 0);
  assert.ok(
    Math.abs(estimator.edgeTravelTime[jamEdgeId] - expectedStatic) < 1e-4,
    `Expected edgeTravelTime reset to static ${expectedStatic.toFixed(3)}, got ${estimator.edgeTravelTime[jamEdgeId].toFixed(3)}`
  );
  assert.ok(
    estimator.edgeSpeedRatio[jamEdgeId] < 0.6 &&
      Math.abs(estimator.edgeSpeedRatio[jamEdgeId] - ratioWhileJammed) < 1e-5,
    'Expected edgeSpeedRatio to remain reflecting live jam when congestionAware=false'
  );
});

// ---------------------------------------------------------------------------
// 3. Route diversity
// ---------------------------------------------------------------------------

test('planTbtRoute diversifies comparable O-D routes across seeds and is deterministic per seed', () => {
  const cases = [
    {
      id: 'urban_grid',
      start: createScenario('urban_grid').entryPortals[1], // 东上入口
      goal: createScenario('urban_grid').exitPortals[8],   // 南中出口
    },
    {
      id: 'metropolis_ring',
      start: createScenario('metropolis_ring').entryPortals.find((p) => p.label === '北西入0'),
      goal: createScenario('metropolis_ring').exitPortals.find((p) => p.label === '南东出'),
    },
  ];

  for (const { id, start, goal } of cases) {
    assert.ok(start && goal, `${id}: expected long cross-city portal pair`);
    const rg = buildRoadGraph(createScenario(id));
    const unique = new Set();
    const firstRoutes = new Map();

    for (let seed = 1; seed <= 24; seed++) {
      const r = planTbtRoute(rg, start, goal, null, { seed, diversityStrength: 0.14 });
      assertFiniteRoute(r, `${id} seed=${seed}`);
      const key = r.edgeIds.join(',');
      unique.add(key);
      firstRoutes.set(seed, key);
    }

    assert.ok(unique.size >= 2, `${id}: expected >= 2 unique routes across 24 seeds, got ${unique.size}`);

    // Determinism check for identical seed
    for (const seed of [1, 7, 19]) {
      const again = planTbtRoute(rg, start, goal, null, { seed, diversityStrength: 0.14 });
      assert.equal(again.edgeIds.join(','), firstRoutes.get(seed), `${id}: seed=${seed} must be deterministic`);
    }
  }
});

// ---------------------------------------------------------------------------
// 4. Plan B whole-road CorridorFlowField invariants
// ---------------------------------------------------------------------------

test('CorridorFlowField whole-road mask, junction steering, undirected bypass, caching, and out-of-bbox fallback', () => {
  const scenario = createScenario('metropolis_ring');
  const costmap = new CostMap(scenario);
  const rg = buildRoadGraph(scenario, costmap);
  const cache = new CorridorFlowFieldCache(64);

  // Use a multi-lane 6-lane/8-lane route on metropolis_ring
  const start = scenario.entryPortals.find((p) => (p.level || 0) === 0);
  const goal = scenario.exitPortals.find((p) => (p.level || 0) === 0 && Math.hypot(p.x - start.x, p.y - start.y) > 400);
  assert.ok(start && goal);
  const route = planTbtRoute(rg, start, goal, null, { seed: 2026 });
  assertFiniteRoute(route, 'metropolis_ring corridor');

  const view = cache.getForRouteWindow(costmap, rg, route, 0);
  assert.equal(view.isCorridorField, true);

  // (a) Side-separated two-way corridor: ALL same-direction lanes are inside; opposing lanes are outside
  const multiLaneEdgeId = route.edgeIds.find((eid) => {
    const e = rg.edges[eid];
    return e.kind === 'road' && e.level === 0 && e.lanesPerDir >= 3 && e.length >= 40;
  });
  assert.ok(multiLaneEdgeId !== undefined, 'Expected a >=3-lane-per-dir road edge in corridor');
  const mEdge = rg.edges[multiLaneEdgeId];
  const midPt = rg.getEdgePointAtS(multiLaneEdgeId, mEdge.length * 0.5);
  const rx = -midPt.dy;
  const ry = midPt.dx;
  if (mEdge.isOneWay) {
    const laneW = mEdge.width / mEdge.lanesPerDir;
    for (let lane = 0; lane < mEdge.lanesPerDir; lane++) {
      const lat = -mEdge.halfWidth + (lane + 0.5) * laneW;
      assert.equal(view.isInsideCorridor(midPt.x + rx * lat, midPt.y + ry * lat, mEdge.level), true);
    }
  } else {
    const laneW = mEdge.halfWidth / mEdge.lanesPerDir;
    for (let lane = 0; lane < mEdge.lanesPerDir; lane++) {
      const latSame = (lane + 0.5) * laneW;
      assert.equal(
        view.isInsideCorridor(midPt.x + rx * latSame, midPt.y + ry * latSame, mEdge.level),
        true,
        `Expected same-direction lane ${lane}/${mEdge.lanesPerDir} center inside corridor`
      );
      const latOpp = -(lane + 0.5) * laneW;
      if (latOpp < -1.0) {
        assert.equal(
          view.isInsideCorridor(midPt.x + rx * latOpp, midPt.y + ry * latOpp, mEdge.level),
          false,
          `Expected opposing lane ${lane}/${mEdge.lanesPerDir} center (${latOpp.toFixed(1)}m) outside corridor`
        );
      }
    }
  }

  // (b) At a junction on the route, target exit arm has strictly lower sampleDist than non-target exit arm
  //     and JunctionGuideResolver selects the TBT target exit leg naturally.
  const ugScenario = createScenario('urban_grid');
  const ugCm = new CostMap(ugScenario);
  const ugRg = buildRoadGraph(ugScenario, ugCm);
  const ugCache = new CorridorFlowFieldCache(64);
  const ugRoute = planTbtRoute(ugRg, ugScenario.egoStart, ugScenario.goal, null, { seed: 2026 });
  assertFiniteRoute(ugRoute, 'urban_grid junction');

  let jTurnIdx = -1;
  for (let i = 0; i < ugRoute.edgeIds.length - 1; i++) {
    const eA = ugRg.edges[ugRoute.edgeIds[i]];
    const eB = ugRg.edges[ugRoute.edgeIds[i + 1]];
    if (eA.junctionToIdx >= 0 && eA.junctionToIdx === eB.junctionFromIdx) {
      const j = ugRg.junctions[eA.junctionToIdx];
      if (j && j.legs.length >= 3) {
        jTurnIdx = i;
        break;
      }
    }
  }
  assert.ok(jTurnIdx >= 0, 'Expected a junction transition on urban_grid route');
  const inEdge = ugRg.edges[ugRoute.edgeIds[jTurnIdx]];
  const outEdge = ugRg.edges[ugRoute.edgeIds[jTurnIdx + 1]];
  const jIdx = inEdge.junctionToIdx;
  const junction = ugRg.junctions[jIdx];
  const ugView = ugCache.getForRouteWindow(ugCm, ugRg, ugRoute, jTurnIdx);

  const targetLeg = junction.legs[outEdge.outLegIdx];
  const targetProbeX = junction.x + targetLeg.dirX * (targetLeg.mouthDist + 10.0) + (-targetLeg.dirY) * (targetLeg.halfRoad * 0.5);
  const targetProbeY = junction.y + targetLeg.dirY * (targetLeg.mouthDist + 10.0) + targetLeg.dirX * (targetLeg.halfRoad * 0.5);
  const targetDist = ugView.sampleDist(targetProbeX, targetProbeY, junction.level);

  const nonTargetLegs = junction.legs.filter((_, li) => li !== outEdge.outLegIdx && li !== inEdge.inLegIdx);
  assert.ok(nonTargetLegs.length >= 1, 'Expected at least one non-target exit leg');
  for (const ntLeg of nonTargetLegs) {
    const ntX = junction.x + ntLeg.dirX * (ntLeg.mouthDist + 10.0) + (-ntLeg.dirY) * (ntLeg.halfRoad * 0.5);
    const ntY = junction.y + ntLeg.dirY * (ntLeg.mouthDist + 10.0) + ntLeg.dirX * (ntLeg.halfRoad * 0.5);
    const ntDist = ugView.sampleDist(ntX, ntY, junction.level);
    assert.ok(
      targetDist < ntDist,
      `Expected target exit dist (${targetDist.toFixed(2)}) < non-target exit dist (${ntDist.toFixed(2)})`
    );
  }

  // Verify JunctionGuideResolver naturally picks the TBT exit leg
  const resolver = new JunctionGuideResolver(ugCm.junctions);
  const inEnd = ugRg.getEdgePointAtS(inEdge.id, Math.max(0, inEdge.length - 4.0));
  const approachVeh = {
    x: inEnd.x + (-inEnd.dy) * (inEdge.halfWidth * 0.5),
    y: inEnd.y + inEnd.dx * (inEdge.halfWidth * 0.5),
    theta: Math.atan2(inEnd.dy, inEnd.dx),
    v: 5.0,
    level: junction.level,
  };
  const resolved = resolver.resolveForAgent(approachVeh, ugView, null);
  assert.ok(resolved, 'Expected JunctionGuideResolver to resolve a turn guide');
  assert.equal(resolved.outLegIdx, outEdge.outLegIdx, 'Expected JunctionGuideResolver to pick TBT target exit leg');

  // (c) Undirected bypass has strictly lower penalty than directed wrong-way inside a two-way road
  const wrongWayLat = -mEdge.halfWidth * 0.5;
  const wx = midPt.x + rx * wrongWayLat;
  const wy = midPt.y + ry * wrongWayLat;
  if (!mEdge.isOneWay) {
    const dDir = view.sampleDist(wx, wy, mEdge.level);
    const dUndir = view.sampleUndirectedDist(wx, wy, mEdge.level);
    assert.ok(
      dUndir < dDir,
      `Expected undirected dist (${dUndir.toFixed(2)}) < directed wrong-way dist (${dDir.toFixed(2)})`
    );
  }

  // (d) Intermediate window keeps goalX/goalY/goalLevel equal to TRUE final goal
  assert.equal(view.core.isTerminal, false, 'Expected metropolis_ring long route window 0 to be intermediate');
  assert.equal(view.goalX, route.goal.x);
  assert.equal(view.goalY, route.goal.y);
  assert.equal(view.goalLevel, route.goal.level || 0);

  // (e) Two routes with DIFFERENT final goals sharing the same local window return the SAME view.core object
  const farGoalA = { x: route.goal.x, y: route.goal.y, level: route.goal.level || 0, radius: 5.0 };
  const routeA = { ...route, goal: farGoalA };
  const routeB = {
    ...route,
    goal: { x: farGoalA.x + 123, y: farGoalA.y - 45, level: farGoalA.level, radius: 5.0 },
  };
  const viewA = cache.getForRouteWindow(costmap, rg, routeA, 0);
  const viewB = cache.getForRouteWindow(costmap, rg, routeB, 0);
  assert.equal(viewA.core, viewB.core, 'Expected shared CorridorFlowFieldCore for identical intermediate window');
  assert.notEqual(viewA.goalX, viewB.goalX, 'Expected each view to keep its own true final goal');

  // (f) Out-of-bbox queries return finite numbers and unit gradients pointing back toward corridor
  const bb = view.bboxWorld;
  const outX = bb.maxX + 60.0;
  const outY = (bb.minY + bb.maxY) * 0.5;
  const outD = view.sampleDist(outX, outY, 0);
  const outUD = view.sampleUndirectedDist(outX, outY, 0);
  const outG = view.sampleGradient(outX, outY, false, 0);
  assert.ok(Number.isFinite(outD) && outD > 0, 'Expected finite positive out-of-bbox sampleDist');
  assert.ok(Number.isFinite(outUD) && outUD > 0, 'Expected finite positive out-of-bbox sampleUndirectedDist');
  assert.ok(Number.isFinite(outG.x) && Number.isFinite(outG.y), 'Expected finite out-of-bbox gradient');
  const gLen = Math.hypot(outG.x, outG.y);
  assert.ok(Math.abs(gLen - 1.0) < 1e-3, `Expected unit gradient outside bbox, got |g|=${gLen.toFixed(4)}`);
  assert.ok(outG.x < -0.5, `Expected out-of-bbox gradient to point left back toward corridor, got gx=${outG.x.toFixed(3)}`);
});

// ---------------------------------------------------------------------------
// 5. Single-thread & Parallel worker integration + bit-exact scaling determinism
// ---------------------------------------------------------------------------

test('SimulationWorld reaches goal cleanly via TBT NavSession on urban_grid and hierarchical_city, and falls back on five_way', () => {
  for (const id of ['urban_grid', 'hierarchical_city']) {
    const world = new SimulationWorld({
      scenarioId: id,
      agentCount: 1,
      presetId: 'balanced',
      seed: 2026,
    });
    world.autoRotateGoal = false;

    assert.ok(world.roadGraph && world.roadGraph.enabled, `${id}: expected enabled roadGraph`);
    assert.ok(world.egoController.navSession, `${id}: expected egoController.navSession`);
    assert.equal(world.egoController.flowField?.isCorridorField, true, `${id}: expected corridor flow field`);

    const summary0 = world.egoController.getNavSummary(
      world.trafficState?.edgeTravelTime,
      world.edgeSpeedRatio,
      world.simTime
    );
    assert.ok(summary0 && summary0.active === true, `${id}: expected active navSummary`);
    assert.ok(Number.isFinite(summary0.etaSec) && summary0.etaSec > 0, `${id}: expected positive etaSec`);
    assert.ok(Number.isFinite(summary0.remainingDist) && summary0.remainingDist > 0, `${id}: expected positive remainingDist`);
    assert.ok(summary0.nextManeuver && typeof summary0.nextManeuver.turnType === 'string', `${id}: expected nextManeuver`);
    assert.ok(Array.isArray(summary0.polyline) && summary0.polyline.length >= 2, `${id}: expected polyline`);

    const maxSteps = id === 'hierarchical_city' ? 120 * 60 : 90 * 60;
    for (let s = 0; s < maxSteps; s++) {
      world.step();
      if (world.stats.goalReached) break;
    }

    assert.equal(world.stats.goalReached, true, `${id}: expected Ego to reach goal cleanly (dist=${world.stats.distToGoal.toFixed(1)}m)`);
    assert.equal(world.stats.collisions, 0, `${id}: expected 0 ego collisions, got ${world.stats.collisions}`);
  }

  // five_way fallback
  const fiveWay = new SimulationWorld({
    scenarioId: 'five_way',
    agentCount: 4,
    presetId: 'balanced',
    seed: 2026,
  });
  assert.equal(fiveWay.roadGraph.enabled, false, 'five_way: expected roadGraph disabled');
  assert.equal(fiveWay.egoController.navSession, null, 'five_way: expected navSession === null');
  assert.equal(fiveWay.egoController.getNavSummary(), null, 'five_way: expected getNavSummary() === null');
});

for (const useSharedBuffer of [true, false]) {
  const mode = useSharedBuffer ? 'SAB' : 'Msg';
  test(`ParallelSimulationWorld (${mode}) keeps bit-exact trajectories across 2->4->1 scaling and exports navSummary`, async (t) => {
    const options = {
      scenarioId: 'urban_grid',
      agentCount: 16,
      workerCount: 2,
      useSharedBuffer,
      seed: 2026,
    };
    const world = await ParallelSimulationWorld.create(options);
    t.after(() => world.destroy());
    const reference = await ParallelSimulationWorld.create(options);
    t.after(() => reference.destroy());

    const trajectory = (w) =>
      w.getAllAgents().map(({ vehicle: v, planSlot }) => [v.id, planSlot, v.x, v.y, v.theta, v.v, v.delta]);

    const compareSteps = async (count) => {
      for (let i = 0; i < count; i++) {
        await Promise.all([world.step(), reference.step()]);
        assert.deepEqual(trajectory(world), trajectory(reference));
      }
    };

    await compareSteps(10);
    const inspected = world.getInspectedAgent();
    assert.ok(inspected.navSummary && inspected.navSummary.active === true, `${mode}: expected inspected.navSummary.active === true`);
    assert.ok(inspected.navSummary.polyline.length >= 2, `${mode}: expected navSummary polyline`);
    assert.ok(Number.isFinite(inspected.navSummary.etaSec) && inspected.navSummary.etaSec > 0);

    // Scale 2 -> 4
    assert.equal(await world.setWorkerCount(4), 4);
    assert.deepEqual(trajectory(world), trajectory(reference));
    await compareSteps(10);

    // Scale 4 -> 1
    assert.equal(await world.setWorkerCount(1), 1);
    assert.deepEqual(trajectory(world), trajectory(reference));
    await compareSteps(10);

    const inspectedAfter = world.getInspectedAgent();
    assert.ok(inspectedAfter.navSummary && inspectedAfter.navSummary.active === true, `${mode}: expected navSummary active after resize`);

    const automatic = await getDefaultWorkerCount(useSharedBuffer);
    assert.equal(await world.setWorkerCount(), automatic);
    await compareSteps(4);
  });
}

// ---------------------------------------------------------------------------
// 6. Directional traffic lights (protected left-turn + overlap right-turn)
// ---------------------------------------------------------------------------

test('Directional traffic lights: urban_grid keeps 18s shared-left cycle; metropolis_ring 6x8 uses 26s protected-left + overlap-right cycle', () => {
  // urban_grid 2-lane light
  const ug = createScenario('urban_grid');
  const ugTlm = new TrafficLightManager(ug);
  const ugLight = ug.trafficLights.find((l) => l.ewLanesPerDir === 2 && l.nsLanesPerDir === 2);
  assert.ok(ugLight, 'Expected 2-lane x 2-lane light on urban_grid');
  const ugState2 = ugTlm.getLightState({ ...ugLight, phaseOffset: 0 }, 2.0);
  assert.equal(ugState2.cycleSec, 18.0, 'Expected urban_grid 2-lane light cycleSec === 18.0');
  assert.equal(ugState2.ew, 'green');
  assert.equal(ugState2.ns, 'red');
  assert.equal(ugState2.ewType, 'single');
  assert.equal(ugState2.nsType, 'single');
  assert.equal(ugState2.ewDir.left, 'green', 'Expected shared-left green on urban_grid');
  assert.equal(ugState2.ewDir.straight, 'green');
  assert.equal(ugState2.ewDir.right, 'green');
  assert.equal(ugState2.nsDir.left, 'red');
  assert.equal(ugState2.nsDir.straight, 'red');
  assert.equal(ugState2.nsDir.right, 'uncontrolled', 'Single light must NOT control right turn on red');

  const ugApp = ug.trafficLights[0].approaches.find((a) => a.axis === 'ns' && a.ny > 0.9);
  if (ugApp) {
    const ugRightVeh = { x: ugApp.x, y: ugApp.y - 10.0, theta: Math.PI * 0.5, v: 4.0, level: 0 };
    assert.equal(
      ugTlm.getActiveStopLinesForAgent(ugRightVeh, 2.0, 'right').length,
      0,
      'Single light must NOT block right turn with a red stop line'
    );
    assert.equal(
      ugTlm.isPointAtGreenIntersection(ug.trafficLights[0].x, ug.trafficLights[0].y, ugRightVeh, 2.0, 'right'),
      false,
      'Uncontrolled right turn on red must NOT report green priority'
    );
    assert.ok(
      ugTlm.getActiveStopLinesForAgent(ugRightVeh, 2.0, 'straight').length > 0,
      'Single light must still block straight traffic on red'
    );
  }

  // metropolis_ring 6x8 light: EW is 3-lane (dual: left+straight, uncontrolled right), NS is 4-lane (triple: left+straight+right)
  const mr = createScenario('metropolis_ring');
  const mrTlm = new TrafficLightManager(mr);
  const mrLight = {
    ...mr.trafficLights.find((l) => l.ewLanesPerDir === 3 && l.nsLanesPerDir >= 4),
    phaseOffset: 0,
  };
  assert.ok(mrLight && mrLight.x !== undefined, 'Expected 6x8 directional light (EW=3 dual, NS=4 triple) on metropolis_ring');

  const s2 = mrTlm.getLightState(mrLight, 2.0);
  assert.equal(s2.cycleSec, 26.0, 'Expected metropolis_ring 6x8 light cycleSec === 26.0');
  assert.equal(s2.ewType, 'dual');
  assert.equal(s2.nsType, 'triple');
  assert.equal(getSignalColorForTurn(s2, 'ew', 'straight'), 'green');
  assert.equal(getSignalColorForTurn(s2, 'ew', 'right'), 'green');
  assert.equal(getSignalColorForTurn(s2, 'ew', 'left'), 'red');
  assert.equal(getSignalColorForTurn(s2, 'ns', 'straight'), 'red');
  assert.equal(getSignalColorForTurn(s2, 'ns', 'right'), 'red', 'Triple light strictly controls right turn on red');
  assert.equal(getSignalColorForTurn(s2, 'ns', 'left'), 'red');

  const s9 = mrTlm.getLightState(mrLight, 9.0);
  assert.equal(getSignalColorForTurn(s9, 'ew', 'left'), 'green');
  assert.equal(getSignalColorForTurn(s9, 'ew', 'straight'), 'red');
  assert.equal(getSignalColorForTurn(s9, 'ew', 'right'), 'uncontrolled', 'Dual light must NOT control right turn on red');
  assert.equal(getSignalColorForTurn(s9, 'ns', 'right'), 'green', 'Triple light overlap right green during EW protected left');
  assert.equal(mrTlm.getPedLightState(mrLight, 'ew', 20, 9.0), 'dont_walk');
  assert.equal(mrTlm.getPedLightState(mrLight, 'ns', 20, 9.0), 'dont_walk');

  const s15 = mrTlm.getLightState(mrLight, 15.0);
  assert.equal(getSignalColorForTurn(s15, 'ns', 'straight'), 'green');
  assert.equal(getSignalColorForTurn(s15, 'ns', 'right'), 'green');
  assert.equal(getSignalColorForTurn(s15, 'ns', 'left'), 'red');
  assert.equal(getSignalColorForTurn(s15, 'ew', 'straight'), 'red');
  assert.equal(getSignalColorForTurn(s15, 'ew', 'right'), 'uncontrolled', 'Dual light right turn uncontrolled during NS straight');
  assert.equal(getSignalColorForTurn(s15, 'ew', 'left'), 'red');

  const s22 = mrTlm.getLightState(mrLight, 22.0);
  assert.equal(getSignalColorForTurn(s22, 'ns', 'left'), 'green');
  assert.equal(getSignalColorForTurn(s22, 'ns', 'straight'), 'red');
  assert.equal(getSignalColorForTurn(s22, 'ew', 'right'), 'uncontrolled', 'Dual light right turn uncontrolled during NS protected left');
  assert.equal(mrTlm.getPedLightState(mrLight, 'ew', 20, 22.0), 'dont_walk');
  assert.equal(mrTlm.getPedLightState(mrLight, 'ns', 20, 22.0), 'dont_walk');

  // Verify getActiveStopLinesForAgent honors per-movement arrows across dual & triple
  const origLight = mrTlm.lights.find((l) => l.x === mrLight.x && l.y === mrLight.y);
  const eastApp = origLight.approaches.find((a) => a.axis === 'ew' && a.nx > 0.9);
  const southApp = origLight.approaches.find((a) => a.axis === 'ns' && a.ny > 0.9);
  assert.ok(eastApp && southApp);
  const tOffset = -(origLight.phaseOffset || 0);

  const ebVeh = { x: eastApp.x - 10.0, y: eastApp.y, theta: 0, v: 4.0, level: 0 };
  const sbVeh = { x: southApp.x, y: southApp.y - 10.0, theta: Math.PI * 0.5, v: 4.0, level: 0 };

  // At phase t=2.0: EW (dual) straight & right green, EW left red; NS (triple) all red including right
  assert.equal(mrTlm.getActiveStopLinesForAgent(ebVeh, tOffset + 2.0, 'straight').length, 0);
  assert.equal(mrTlm.getActiveStopLinesForAgent(ebVeh, tOffset + 2.0, 'right').length, 0);
  assert.ok(mrTlm.getActiveStopLinesForAgent(ebVeh, tOffset + 2.0, 'left').length > 0);
  assert.ok(mrTlm.getActiveStopLinesForAgent(sbVeh, tOffset + 2.0, 'right').length > 0);

  // At phase t=9.0: EW (dual) left green, straight red, right uncontrolled; NS (triple) right green (overlap!), straight red
  assert.equal(mrTlm.getActiveStopLinesForAgent(ebVeh, tOffset + 9.0, 'left').length, 0);
  assert.ok(mrTlm.getActiveStopLinesForAgent(ebVeh, tOffset + 9.0, 'straight').length > 0);
  assert.equal(mrTlm.getActiveStopLinesForAgent(ebVeh, tOffset + 9.0, 'right').length, 0);
  assert.equal(
    mrTlm.isPointAtGreenIntersection(origLight.x, origLight.y, ebVeh, tOffset + 9.0, 'right'),
    false
  );
  assert.equal(mrTlm.getActiveStopLinesForAgent(sbVeh, tOffset + 9.0, 'right').length, 0);
  assert.ok(mrTlm.getActiveStopLinesForAgent(sbVeh, tOffset + 9.0, 'straight').length > 0);
});

test('Live metropolis_ring simulation: left-turn car stops during left-red and clears on protected-left green', () => {
  const world = new SimulationWorld({
    scenarioId: 'metropolis_ring',
    agentCount: 1,
    presetId: 'balanced',
    seed: 2026,
  });
  world.autoRotateGoal = false;
  world.setTrafficLightsEnabled(true);

  const targetLight = world.trafficLights.lights.find((l) => l.ewLanesPerDir >= 3 && l.nsLanesPerDir >= 3);
  assert.ok(targetLight, 'Expected 6x8+ directional light on metropolis_ring');
  const eastApp = targetLight.approaches.find((a) => a.axis === 'ew' && a.nx > 0.9);
  assert.ok(eastApp, 'Expected eastbound approach');

  // Place Ego in dedicated left-turn Lane 0 (innermost lane closest to centerline) approaching eastbound
  const laneW = targetLight.ewHalfRoad / targetLight.ewLanesPerDir;
  const lane0Y = targetLight.y + laneW * 0.5;
  const startX = eastApp.x - 16.0;
  world.egoController.vehicle = new Vehicle({
    id: 'ego',
    x: startX,
    y: lane0Y,
    theta: 0,
    v: 0,
    level: 0,
  });
  world.egoController.resetControllerState?.();

  // Set goal north of the intersection so Ego must execute a left turn
  const goalX = targetLight.x + laneW * 0.5;
  const goalY = targetLight.y - targetLight.ewHalfRoad - 45.0;
  assert.equal(world.setGoal(goalX, goalY, 6.0, 0), true);

  // Start during EW straight-green / left-red (local phase = 1.0s)
  const phaseShift = ((1.0 - (targetLight.phaseOffset || 0)) % 26.0 + 26.0) % 26.0;
  world.simTime = phaseShift;

  // Step through EW straight-green / left-red window (local phase 1.0 -> 6.0s)
  for (let i = 0; i < 5 * 60; i++) {
    world.step();
  }
  assert.ok(
    world.ego.x <= eastApp.x + 1.0,
    `Expected left-turning car in Lane 0 to stop/hold before stop line (x=${world.ego.x.toFixed(2)}, stopX=${eastApp.x.toFixed(2)})`
  );

  // Advance into & through protected EW left-green window (local phase 6.0 -> 16.0s)
  for (let i = 0; i < 10 * 60; i++) {
    world.step();
  }
  assert.ok(
    world.ego.x > eastApp.x + 4.0 && world.ego.y < targetLight.y,
    `Expected left-turning car to clear intersection on protected-left green (x=${world.ego.x.toFixed(2)}, y=${world.ego.y.toFixed(2)}, stopX=${eastApp.x.toFixed(2)})`
  );
  assert.equal(world.stats.collisions, 0, 'Expected 0 collisions during protected left turn');
});

test('TrafficStateEstimator ignores normal red-light queues, flags overflow/stalls, and clears delay when lights disabled', () => {
  const scenario = createScenario('urban_grid');
  const cm = new CostMap(scenario);
  const rg = buildRoadGraph(scenario, cm);
  const tlm = new TrafficLightManager(scenario);
  tlm.setEnabled(true);
  const ts = new TrafficStateEstimator(rg);

  // Pick a signalized incoming edge with sufficient length (> 35m)
  const sigEdge = rg.edges.find((e) => e.signalDelaySec > 0 && e.length > 35 && e.lanesPerDir >= 1);
  assert.ok(sigEdge, 'Expected a signalized edge longer than 35m');
  const freeBase = sigEdge.freeTime + Math.min(sigEdge.signalDelaySec, 2.2);
  const normalCap = Math.max(2, Math.round(sigEdge.lanesPerDir * 2.8));

  // 1. Place normal red-light waiting cars (<= normalCap) within 22m of stop line -> NO false congestion
  const waitVehicles = [];
  const waitAgents = [];
  const count = Math.min(normalCap, 3);
  for (let i = 0; i < count; i++) {
    const s = Math.max(2, sigEdge.length - 6.0 - i * 5.2);
    const pt = rg.getEdgePointAtS(sigEdge.id, s);
    const v = new Vehicle({ id: `red-${i}`, x: pt.x, y: pt.y, theta: Math.atan2(pt.dy, pt.dx), v: 0, level: pt.level });
    waitVehicles.push(v);
    waitAgents.push({ vehicle: v, waitingAtRedLight: true });
  }
  for (let tick = 0; tick < 20; tick++) {
    ts.update(waitVehicles, [], 0.5, tick * 0.5, { trafficLights: tlm, agents: waitAgents });
  }
  assert.ok(
    ts.edgeSpeedRatio[sigEdge.id] >= 0.82,
    `Normal red-light queue must NOT trigger congestion color (ratio=${ts.edgeSpeedRatio[sigEdge.id].toFixed(2)})`
  );
  assert.ok(
    ts.edgeTravelTime[sigEdge.id] < freeBase * 1.15,
    `Normal red-light queue must NOT spike travel time (t=${ts.edgeTravelTime[sigEdge.id].toFixed(2)}, free=${freeBase.toFixed(2)})`
  );

  // 2. Oversaturated queue spillover (> normalCap + mid-block stopped cars) -> MUST show congestion
  const spillVehicles = [...waitVehicles];
  const spillAgents = [...waitAgents];
  for (let i = count; i < normalCap + 3; i++) {
    const s = Math.max(2, sigEdge.length - 6.0 - (i % 4) * 4.5);
    const pt = rg.getEdgePointAtS(sigEdge.id, s);
    const v = new Vehicle({ id: `spill-${i}`, x: pt.x, y: pt.y, theta: Math.atan2(pt.dy, pt.dx), v: 0, level: pt.level });
    spillVehicles.push(v);
    spillAgents.push({ vehicle: v, waitingAtRedLight: true });
  }
  // Add mid-block stopped car beyond 22m queue zone
  const midPt = rg.getEdgePointAtS(sigEdge.id, Math.max(2, sigEdge.length - 28.0));
  const midCar = new Vehicle({ id: 'mid-jam', x: midPt.x, y: midPt.y, theta: Math.atan2(midPt.dy, midPt.dx), v: 0.2, level: midPt.level });
  spillVehicles.push(midCar);
  spillAgents.push({ vehicle: midCar, waitingAtRedLight: false });
  for (let tick = 0; tick < 20; tick++) {
    ts.update(spillVehicles, [], 0.5, tick * 0.5, { trafficLights: tlm, agents: spillAgents });
  }
  assert.ok(
    ts.edgeSpeedRatio[sigEdge.id] < 0.6,
    `Oversaturated spillover + mid-block stall MUST lower speed ratio (got ${ts.edgeSpeedRatio[sigEdge.id].toFixed(2)})`
  );
  assert.ok(
    ts.edgeTravelTime[sigEdge.id] > freeBase * 1.5,
    `Oversaturated spillover MUST raise travel time (got ${ts.edgeTravelTime[sigEdge.id].toFixed(2)}, free=${freeBase.toFixed(2)})`
  );

  // 3. Disabling traffic lights clears static signal delay immediately
  ts.reset();
  assert.ok(Math.abs(ts.edgeTravelTime[sigEdge.id] - freeBase) < 0.05);
  ts.setTrafficLightsEnabled(false);
  assert.ok(
    Math.abs(ts.edgeTravelTime[sigEdge.id] - sigEdge.freeTime) < 0.05,
    `Disabling lights must clear static signal delay (got ${ts.edgeTravelTime[sigEdge.id].toFixed(2)}, freeTime=${sigEdge.freeTime.toFixed(2)})`
  );
});

test('Opposite-side goal on two-way road plans next-junction U-turn and completes it in metropolis_ring', () => {
  // 1. Check urban_grid routing & corridor isolation
  const ug = createScenario('urban_grid');
  const ugCm = new CostMap(ug);
  const ugRg = buildRoadGraph(ug, ugCm);
  const ugCache = new CorridorFlowFieldCache(64);
  const ebEdge = ugRg.edges.find((e) => e.isTwoWay && e.kind === 'road' && e.junctionToIdx >= 0 && e.length >= 45 && e.lanesPerDir >= 2);
  assert.ok(ebEdge, 'Expected a two-way 4-lane road entering a junction on urban_grid');
  const startPt = ugRg.getEdgePointAtS(ebEdge.id, ebEdge.length * 0.35);
  const goalPt = ugRg.getEdgePointAtS(ebEdge.id, ebEdge.length * 0.45);
  const rStart = { x: startPt.x + (-startPt.dy) * (ebEdge.halfWidth * 0.5), y: startPt.y + startPt.dx * (ebEdge.halfWidth * 0.5), theta: Math.atan2(startPt.dy, startPt.dx), level: 0 };
  const oppGoal = { x: goalPt.x + startPt.dy * (ebEdge.halfWidth * 0.5), y: goalPt.y - startPt.dx * (ebEdge.halfWidth * 0.5), level: 0 };
  const ugUturnRoute = planTbtRoute(ugRg, rStart, oppGoal, null, { seed: 2026 });
  assertFiniteRoute(ugUturnRoute, 'urban_grid opposite-side uturn');
  assert.ok(
    ugUturnRoute.maneuvers.some((m) => m.turnType === 'uturn'),
    `Expected U-turn maneuver for opposite-side goal, got ${JSON.stringify(ugUturnRoute.maneuvers.map((m) => m.turnType))}`
  );
  const uView = ugCache.getForRouteWindow(ugCm, ugRg, ugUturnRoute, 0);
  assert.equal(uView.isInsideCorridor(rStart.x, rStart.y, 0), true);
  assert.equal(uView.isInsideCorridor(oppGoal.x, oppGoal.y, 0), false, 'Opposite side must be outside outbound corridor');
  // Forward gradient along outbound lane should point toward the next junction, NOT across the centerline
  const gOut = uView.sampleGradient(rStart.x, rStart.y, false, 0);
  assert.ok(
    gOut.x * startPt.dx + gOut.y * startPt.dy > 0.5,
    `Expected forward gradient toward next junction (dot=${(gOut.x * startPt.dx + gOut.y * startPt.dy).toFixed(2)})`
  );

  // 2. Live simulation on metropolis_ring (wide 8-lane arterial -> clean physical U-turn!)
  const world = new SimulationWorld({
    scenarioId: 'metropolis_ring',
    agentCount: 1,
    presetId: 'balanced',
    seed: 2026,
  });
  world.autoRotateGoal = false;
  world.setTrafficLightsEnabled(false);
  const wideEdge = world.roadGraph.edges.find(
    (e) => e.isTwoWay && e.kind === 'road' && e.level === 0 && e.junctionToIdx >= 0 && e.lanesPerDir >= 4 && e.length >= 60
  );
  assert.ok(wideEdge, 'Expected wide 8-lane arterial entering a junction on metropolis_ring');
  const wStartPt = world.roadGraph.getEdgePointAtS(wideEdge.id, wideEdge.length * 0.45);
  const wGoalPt = world.roadGraph.getEdgePointAtS(wideEdge.id, wideEdge.length * 0.55);
  const sx = wStartPt.x + (-wStartPt.dy) * (wideEdge.halfWidth * 0.55);
  const sy = wStartPt.y + wStartPt.dx * (wideEdge.halfWidth * 0.55);
  const gx = wGoalPt.x + wStartPt.dy * (wideEdge.halfWidth * 0.55);
  const gy = wGoalPt.y - wStartPt.dx * (wideEdge.halfWidth * 0.55);

  world.egoController.vehicle = new Vehicle({
    id: 'ego',
    x: sx,
    y: sy,
    theta: Math.atan2(wStartPt.dy, wStartPt.dx),
    v: 5.5,
    level: 0,
  });
  assert.equal(world.setGoal(gx, gy, 6.0, 0), true);
  assert.ok(
    world.egoController.navSession.route.maneuvers.some((m) => m.turnType === 'uturn'),
    'Expected metropolis_ring opposite-side route to include uturn maneuver'
  );

  for (let i = 0; i < 60 * 35; i++) {
    world.step();
    if (world.stats.goalReached) break;
  }
  assert.equal(world.stats.collisions, 0, 'Expected 0 collisions during physical U-turn');
  assert.equal(
    world.stats.goalReached,
    true,
    `Expected Ego to complete U-turn and reach opposite-side goal (ended at ${world.ego.x.toFixed(1)},${world.ego.y.toFixed(1)}, goal ${gx.toFixed(1)},${gy.toFixed(1)})`
  );
});

test('TrafficStateEstimator resists single-vehicle noise (entry accel or lone cautious car stays green)', () => {
  const scenario = createScenario('metropolis_ring');
  const cm = new CostMap(scenario);
  const rg = buildRoadGraph(scenario, cm);
  const ts = new TrafficStateEstimator(rg);

  const edge = rg.edges.find((e) => e.kind === 'road' && e.level === 0 && e.lanesPerDir >= 2 && e.length >= 40);
  assert.ok(edge, 'Expected a multi-lane road edge on metropolis_ring');
  const freeBase = edge.freeTime + Math.min(edge.signalDelaySec || 0, 2.2);

  // Case A: 1 car accelerating out of upstream junction at s = 5m
  const pEntry = rg.getEdgePointAtS(edge.id, 5.0);
  const accelCar = {
    x: pEntry.x + (-pEntry.dy) * 2.0,
    y: pEntry.y + pEntry.dx * 2.0,
    theta: Math.atan2(pEntry.dy, pEntry.dx),
    v: 4.0,
    a: 1.2,
    level: 0,
  };
  for (let tick = 0; tick < 20; tick++) {
    ts.update([accelCar], [], 0.5, tick * 0.5);
  }
  assert.ok(
    ts.edgeSpeedRatio[edge.id] >= 0.85,
    `Single entry-accelerating car must NOT trigger yellow (ratio=${ts.edgeSpeedRatio[edge.id].toFixed(3)})`
  );
  assert.ok(
    ts.edgeTravelTime[edge.id] < freeBase * 1.15,
    `Single entry-accelerating car must NOT inflate travelTime (t=${ts.edgeTravelTime[edge.id].toFixed(2)}, free=${freeBase.toFixed(2)})`
  );

  // Case B: 1 lone cautious car cruising mid-block at 4.5 m/s
  ts.reset();
  const pMid = rg.getEdgePointAtS(edge.id, edge.length * 0.5);
  const loneSlow = {
    x: pMid.x + (-pMid.dy) * 2.0,
    y: pMid.y + pMid.dx * 2.0,
    theta: Math.atan2(pMid.dy, pMid.dx),
    v: 4.5,
    a: 0,
    level: 0,
  };
  for (let tick = 0; tick < 20; tick++) {
    ts.update([loneSlow], [], 0.5, tick * 0.5);
  }
  assert.ok(
    ts.edgeSpeedRatio[edge.id] >= 0.80,
    `Single cautious mid-block car must NOT trigger yellow (ratio=${ts.edgeSpeedRatio[edge.id].toFixed(3)})`
  );
  assert.ok(
    ts.edgeTravelTime[edge.id] < freeBase * 1.15,
    `Single cautious mid-block car must NOT inflate travelTime (t=${ts.edgeTravelTime[edge.id].toFixed(2)}, free=${freeBase.toFixed(2)})`
  );
});
