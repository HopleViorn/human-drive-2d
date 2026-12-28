import test from 'node:test';
import assert from 'node:assert/strict';
import { SimulationWorld } from '../src/sim/world.js';
import { LaneDisciplineMonitor } from '../src/sim/laneDisciplineMetrics.js';
import { createScenario } from '../src/map/scenarios.js';
import {
  CostMap,
  SOLID_BIT_WHITE,
  SOLID_BIT_GORE,
  SOLID_BIT_JUNCTION,
} from '../src/map/costmap.js';
import { getVehicleTurningMetrics, VEHICLE_TYPES, DRIVER_PRESETS, ROAD_CLASS } from '../src/core/presets.js';
import { Vehicle } from '../src/sim/vehicle.js';
import { LaneChangeManager } from '../src/ai/laneChange.js';
import { buildJunctionTurnGuide } from '../src/map/junctionGuides.js';
import { planTbtRoute } from '../src/nav/tbtRouter.js';

function makeLaneMockCostMap(laneW = 3.5, laneCount = 3, opts = {}) {
  const hw = laneW * laneCount;
  return {
    solidSegments: opts.solidSegments || [],
    sampleLaneInfo(x, y, heading, out) {
      const idx = Math.max(0, Math.min(laneCount - 1, Math.floor(y / laneW)));
      const center = (idx + 0.5) * laneW;
      out.onRoad = y >= 0 && y <= hw;
      out.isOneWay = false;
      out.dirX = 1;
      out.dirY = 0;
      out.desiredSign = 1;
      out.signedOff = y;
      out.halfWidth = hw;
      out.laneCount = laneCount;
      out.laneWidth = laneW;
      out.laneIndex = idx;
      out.lanesPerDir = laneCount;
      out.laneErr = y - center;
      return out;
    },
    sampleSolidMask(x, y) {
      if (opts.goreRect && x >= opts.goreRect.x1 && x <= opts.goreRect.x2 && y >= opts.goreRect.y1 && y <= opts.goreRect.y2) {
        return SOLID_BIT_GORE;
      }
      return 0;
    },
    findSolidLineCrossing(x1, y1, x2, y2) {
      if (opts.whiteLineY !== undefined) {
        const ly = opts.whiteLineY;
        if ((y1 < ly && y2 >= ly) || (y1 > ly && y2 <= ly)) return SOLID_BIT_WHITE;
      }
      return 0;
    },
  };
}

function makeAgent(id, x, y, theta, v, reason = 'keep', state = 'KEEP', blockageAhead = false, targetLaneIdx = -1) {
  return {
    vehicle: { id, x, y, theta, v, level: 0, isStalled: false },
    lastLaneDirective: { reason, state, blockageAhead, allowOncomingBorrow: false, targetLaneIdx },
  };
}

test('LaneDisciplineMonitor detects ping-pong weaving, severe weaving, straddling, solid crossing, gore, and wrong turn lane', () => {
  const cm = makeLaneMockCostMap(3.5, 3, {
    whiteLineY: 3.5,
    goreRect: { x1: 60, x2: 70, y1: 7.5, y2: 10.0 },
  });
  const mon = new LaneDisciplineMonitor(
    {
      junctions: [
        {
          x: 120,
          y: 0,
          boxRadius: 10,
          level: 0,
          legs: [
            { dirX: -1, dirY: 0, halfRoad: 10.5, lanesPerDir: 3, mouthDist: 8, laneTurns: ['L', 'S', 'R'] },
            { dirX: 1, dirY: 0, halfRoad: 10.5, lanesPerDir: 3, mouthDist: 8 },
            { dirX: 0, dirY: 1, halfRoad: 6, lanesPerDir: 1, mouthDist: 10.5 },
            { dirX: 0, dirY: -1, halfRoad: 6, lanesPerDir: 1, mouthDist: 10.5 },
          ],
        },
      ],
      goreZones: [],
    },
    cm
  );

  // 1. A -> B -> A ping-pong weaving within 8s
  let t = 0;
  const dt = 0.1;
  const stepA = (x, y, reason, state, block = false, theta = 0, targetLaneIdx = -1) => {
    t += dt;
    mon.sample([makeAgent('a1', x, y, theta, 8, reason, state, block, targetLaneIdx)], dt, t);
  };
  for (let i = 0; i < 4; i++) stepA(10 + i, 1.75, 'keep', 'KEEP', false, 0, 0); // settle in lane 0
  for (let i = 0; i < 4; i++) stepA(15 + i, 5.25, 'overtake', 'COMMITTED', false, 0, 1); // lane 1 (0->1)
  for (let i = 0; i < 4; i++) stepA(20 + i, 1.75, 'heavy_keep_right', 'COMMITTED', false, 0, 0); // lane 0 (1->0) => ping-pong!
  for (let i = 0; i < 4; i++) stepA(25 + i, 5.25, 'overtake', 'COMMITTED', false, 0, 1); // 3rd change => severe!

  let sum = mon.getSummary();
  assert.equal(sum.weavingEvents, 2, `Expected 2 ping-pong events (0->1->0 and 1->0->1), got ${sum.weavingEvents}`);
  assert.equal(sum.severeWeavingEvents, 1, `Expected 1 severe weaving event, got ${sum.severeWeavingEvents}`);
  assert.equal(sum.weavingByReason['overtake -> heavy_keep_right'], 1);
  assert.equal(sum.weavingByReason['heavy_keep_right -> overtake'], 1);
  assert.ok(sum.solidWhiteCrossings >= 1, 'Expected white solid line crossing detected');

  // 2. Straddle oscillation near divider y=7.0 without settling
  for (let i = 0; i < 2; i++) stepA(35 + i, 6.7, 'keep', 'KEEP');
  stepA(38, 7.3, 'keep', 'KEEP');
  stepA(39, 6.7, 'keep', 'KEEP');
  stepA(40, 7.3, 'keep', 'KEEP');

  // 3. Gore zone intrusion
  stepA(62, 8.5, 'keep', 'KEEP');
  stepA(64, 8.5, 'keep', 'KEEP');
  stepA(72, 5.25, 'keep', 'KEEP');

  // 4. Wrong turn-lane entry: approach in lane 0 ('L' only) at mouth (x=108..112), enter box, exit straight east (x=132)
  stepA(108, 1.75, 'keep', 'KEEP', false, 0);
  stepA(115, 1.75, 'keep', 'KEEP', false, 0);
  stepA(122, 1.75, 'keep', 'KEEP', false, 0);
  stepA(132, 1.75, 'keep', 'KEEP', false, 0);

  sum = mon.getSummary();
  assert.ok(sum.straddleOscillations >= 1, `Expected straddle oscillation, got ${sum.straddleOscillations}`);
  assert.equal(sum.goreZoneIntrusions, 1, `Expected 1 gore intrusion, got ${sum.goreZoneIntrusions}`);
  assert.equal(sum.wrongTurnLaneEntries, 1, `Expected 1 wrong turn lane entry, got ${sum.wrongTurnLaneEntries}`);
  assert.ok(sum.disciplinePenalty > 0);

  // 5. Blockage bypass should NOT be counted as weaving
  const monBlock = new LaneDisciplineMonitor({ junctions: [], goreZones: [] }, makeLaneMockCostMap(3.5, 3));
  let tb = 0;
  for (let i = 0; i < 4; i++) monBlock.sample([makeAgent('b1', 10 + i, 1.75, 0, 6, 'keep', 'KEEP', false)], 0.1, (tb += 0.1));
  for (let i = 0; i < 4; i++) monBlock.sample([makeAgent('b1', 15 + i, 5.25, 0, 6, 'blockage', 'COMMITTED', true)], 0.1, (tb += 0.1));
  for (let i = 0; i < 4; i++) monBlock.sample([makeAgent('b1', 20 + i, 1.75, 0, 6, 'blockage', 'COMMITTED', true)], 0.1, (tb += 0.1));
  assert.equal(monBlock.getSummary().weavingEvents, 0, 'Blockage bypass must not count as weaving');

  // 6. Post-junction normal lane change should NOT ping-pong across junction
  const monJ = new LaneDisciplineMonitor(
    { junctions: [{ x: 50, y: 5, boxRadius: 8, level: 0, legs: [{ dirX: -1, dirY: 0, halfRoad: 10.5, lanesPerDir: 3, mouthDist: 6 }, { dirX: 1, dirY: 0, halfRoad: 10.5, lanesPerDir: 3, mouthDist: 6 }] }], goreZones: [] },
    makeLaneMockCostMap(3.5, 3)
  );
  let tj = 0;
  for (let i = 0; i < 4; i++) monJ.sample([makeAgent('j1', 20 + i, 1.75, 0, 8, 'keep', 'KEEP')], 0.1, (tj += 0.1));
  for (let i = 0; i < 4; i++) monJ.sample([makeAgent('j1', 26 + i, 5.25, 0, 8, 'junction_turn', 'COMMITTED')], 0.1, (tj += 0.1));
  monJ.sample([makeAgent('j1', 50, 5.25, 0, 8, 'keep', 'KEEP')], 0.1, (tj += 0.1)); // inside junction box
  for (let i = 0; i < 4; i++) monJ.sample([makeAgent('j1', 64 + i, 5.25, 0, 8, 'keep', 'KEEP')], 0.1, (tj += 0.1));
  for (let i = 0; i < 4; i++) monJ.sample([makeAgent('j1', 70 + i, 1.75, 0, 8, 'overtake', 'COMMITTED')], 0.1, (tj += 0.1));
  assert.equal(monJ.getSummary().weavingEvents, 0, 'Post-junction lane change must not trigger weaving');
});

test('CostMap solid barrier field serializes cleanly and metropolis_ring enforces solidLines & gore zones', () => {
  const s = createScenario('metropolis_ring');
  assert.ok(s.solidLines.length >= 16, `Expected metropolis_ring solidLines >= 16, got ${s.solidLines.length}`);

  const cm = new CostMap(s, { useSharedBuffer: true });
  const hydrated = CostMap.fromSerialized(cm.serialize());
  assert.equal(hydrated.solidBarrierMask.length, cm.solidBarrierMask.length);
  assert.equal(hydrated.solidBarrierCost.length, cm.solidBarrierCost.length);
  assert.equal(hydrated.solidSegments.length, cm.solidSegments.length);
  assert.equal(hydrated.sampleSolidCost(400, 46 + 3.6, 0), cm.sampleSolidCost(400, 46 + 3.6, 0));

  // Mid-block white solid line on H_N (y=46+3.6, x=382..418) has high cost; lane center has 0
  assert.ok(cm.sampleSolidCost(400, 46 + 3.6, 0) > 30, 'Solid line center should have high barrier cost');
  assert.ok((cm.sampleSolidMask(400, 46 + 3.6, 0) & SOLID_BIT_WHITE) !== 0);
  assert.equal(cm.sampleSolidCost(400, 46 + 5.4, 0), 0, 'Lane center must have 0 solid barrier cost');
  assert.equal(cm.hasSolidLineBetween(400, 46 + 1.8, 400, 46 + 5.4, 0), true);
  assert.equal(cm.findSolidLineCrossing(400, 46 + 1.8, 400, 46 + 5.4, 0) & SOLID_BIT_WHITE, SOLID_BIT_WHITE);

  // Upstream 20m solid line on L1 North Outer WB before diverge gore (y=148-1.8, x=596..616)
  assert.ok(cm.sampleSolidCost(606, 148 - 1.8, 1) > 30, 'L1 diverge upstream solid line must have high barrier cost');
  assert.ok((cm.sampleSolidMask(606, 148 - 1.8, 1) & SOLID_BIT_WHITE) !== 0);

  // Junction approach 14m white solid lines exist on 6-lane H_N
  const jLineX = 480 + 14 + 1.6 + 5.0; // east leg of V_MID x H_N
  assert.ok((cm.sampleSolidMask(jLineX, 46 - 3.6, 0) & SOLID_BIT_JUNCTION) !== 0, 'Expected junction approach solid line bit');

  // Targeted Ego drive 1: L1 straight past diverge gore & upstream solid line
  const w1 = new SimulationWorld({ scenarioId: 'metropolis_ring', agentCount: 1, pedestrianCount: 0, autoRotateGoal: false, seed: 2026 });
  w1.setTrafficLightsEnabled(false);
  Object.assign(w1.ego, { x: 645, y: 148.0, theta: Math.PI, v: 9.0, level: 1, z: 1.0 });
  w1.setGoal(470, 148.0, 6.0, 1);
  const mon1 = w1.createLaneDisciplineMonitor();
  for (let i = 0; i < 24 * 60; i++) {
    w1.step();
    if (i % 6 === 5) mon1.sample(w1.getAllAgents(), 0.1, w1.simTime);
    if (w1.stats.goalReached) break;
  }
  const sum1 = mon1.getSummary();
  assert.equal(w1.stats.allAgentCollisions, 0);
  assert.equal(sum1.goreZoneIntrusions, 0, `Expected 0 gore intrusions past L1 diverge, got ${sum1.goreZoneIntrusions}`);
  assert.equal(sum1.solidWhiteCrossings, 0, `Expected 0 white solid crossings past L1 diverge, got ${sum1.solidWhiteCrossings}`);

  // Targeted Ego drive 2: 6-lane H_N WB starting in dedicated left-turn Lane 0 ~94m upstream, going straight
  const w2 = new SimulationWorld({ scenarioId: 'metropolis_ring', agentCount: 1, pedestrianCount: 0, autoRotateGoal: false, seed: 2026 });
  w2.setTrafficLightsEnabled(false);
  Object.assign(w2.ego, { x: 590, y: 46 - 1.8, theta: Math.PI, v: 7.0, level: 0, z: 0 });
  w2.setGoal(415, 46 - 5.4, 5.5, 0);
  const mon2 = w2.createLaneDisciplineMonitor();
  for (let i = 0; i < 30 * 60; i++) {
    w2.step();
    if (i % 6 === 5) mon2.sample(w2.getAllAgents(), 0.1, w2.simTime);
    if (w2.stats.goalReached) break;
  }
  const sum2 = mon2.getSummary();
  assert.equal(w2.stats.allAgentCollisions, 0);
  assert.equal(sum2.solidWhiteCrossings, 0, `Expected 0 solid white crossings while aligning early, got ${sum2.solidWhiteCrossings}`);
  assert.equal(sum2.wrongTurnLaneEntries, 0, `Expected 0 wrong turn lane entries when starting 94m out, got ${sum2.wrongTurnLaneEntries}`);

  // Targeted Ego drive 3: Mid-block solidLines on H_N EB (moving slow leader must not induce solid white crossing)
  const w3 = new SimulationWorld({ scenarioId: 'metropolis_ring', agentCount: 1, pedestrianCount: 0, autoRotateGoal: false, seed: 2026 });
  w3.setTrafficLightsEnabled(false);
  Object.assign(w3.ego, { x: 374, y: 46 + 5.4, theta: 0, v: 7.0, level: 0, z: 0 });
  w3.setGoal(450, 46 + 5.4, 5.5, 0);
  const slowLead = {
    id: 'slow-mid',
    x: 392,
    y: 46 + 5.4,
    theta: 0,
    v: 1.5,
    level: 0,
    observedStationarySec: 0,
    length: 4.4,
    width: 1.9,
  };
  const lcMid = w3.egoController.laneChanger;
  lcMid.reset();
  let midDir = null;
  for (let i = 0; i < 60; i++) {
    slowLead.x += slowLead.v / 60;
    midDir = lcMid.update(
      { ...w3.ego, x: 386, y: 46 + 5.4, theta: 0, v: 6.5, level: 0 },
      w3.costmap,
      [slowLead],
      { dt: 1 / 60, driverParams: w3.driverParams, patienceRelief: 1.0 }
    );
  }
  assert.equal(midDir.state, 'KEEP', 'Slow leader inside mid-block solidLines zone must not initiate a lane change');
  const mon3 = w3.createLaneDisciplineMonitor();
  for (let i = 0; i < 16 * 60; i++) {
    w3.step();
    if (i % 6 === 5) mon3.sample(w3.getAllAgents(), 0.1, w3.simTime);
    if (w3.stats.goalReached) break;
  }
  assert.equal(mon3.getSummary().solidWhiteCrossings, 0);
});

test('Heavy vehicles and semi-truck complete narrow-junction right turns without curb collision', () => {
  const mSemi = getVehicleTurningMetrics(VEHICLE_TYPES.semi_truck);
  const mBus = getVehicleTurningMetrics(VEHICLE_TYPES.bus);
  const mArt = getVehicleTurningMetrics(VEHICLE_TYPES.articulated_bus);
  const mCar = getVehicleTurningMetrics(VEHICLE_TYPES.car);
  assert.equal(mSemi.turnClass, 'T');
  assert.equal(mArt.turnClass, 'T');
  assert.equal(mBus.turnClass, 'B');
  assert.equal(mCar.turnClass, 'N');
  assert.ok(mSemi.requiredRightTurnRadius > mBus.requiredRightTurnRadius);
  assert.ok(mSemi.offTrackingAt(8.0) > mBus.offTrackingAt(8.0));

  const cases = [
    { scenario: 'urban_grid', type: 'semi_truck', start: { x: 18, y: 38.85, theta: 0 }, goal: { x: 43.15, y: 74, r: 5.5 }, label: 'urban_grid semi_truck' },
    { scenario: 'urban_grid', type: 'articulated_bus', start: { x: 18, y: 38.85, theta: 0 }, goal: { x: 43.15, y: 74, r: 5.5 }, label: 'urban_grid articulated_bus' },
    { scenario: 'urban_grid', type: 'bus', start: { x: 18, y: 38.85, theta: 0 }, goal: { x: 43.15, y: 74, r: 5.5 }, label: 'urban_grid bus' },
    { scenario: 'metropolis_ring', type: 'semi_truck', start: { x: 368, y: 258.85, theta: 0 }, goal: { x: 402.7, y: 292, r: 5.5 }, label: 'ring CBD narrow semi_truck' },
    { scenario: 'metropolis_ring', type: 'bus', start: { x: 368, y: 258.85, theta: 0 }, goal: { x: 402.7, y: 292, r: 5.5 }, label: 'ring CBD narrow bus' },
    { scenario: 'metropolis_ring', type: 'semi_truck', start: { x: 85, y: 55.0, theta: 0 }, goal: { x: 115.7, y: 86, r: 5.5 }, label: 'ring H_N->LV_W semi_truck' },
  ];

  for (const c of cases) {
    const w = new SimulationWorld({
      scenarioId: c.scenario,
      agentCount: 1,
      pedestrianCount: 0,
      presetId: 'balanced',
      egoVehicleType: c.type,
      autoRotateGoal: false,
      seed: 2026,
    });
    w.setTrafficLightsEnabled(false);
    Object.assign(w.ego, { x: c.start.x, y: c.start.y, theta: c.start.theta, v: 3.0, level: 0, z: 0 });
    w.ego.trailerTheta = c.start.theta;
    w.setGoal(c.goal.x, c.goal.y, c.goal.r, 0);

    for (let i = 0; i < 24 * 60; i++) {
      w.step();
      if (w.stats.goalReached) break;
    }

    assert.equal(w.stats.wallContacts, 0, `${c.label}: expected 0 wall contacts, got ${w.stats.wallContacts} (ended at ${w.ego.x.toFixed(1)},${w.ego.y.toFixed(1)})`);
    assert.equal(w.stats.allAgentCollisions, 0, `${c.label}: expected 0 collisions, got ${w.stats.allAgentCollisions}`);
    assert.equal(
      w.stats.goalReached,
      true,
      `${c.label}: expected goal reached in 24s, ended at (${w.ego.x.toFixed(1)},${w.ego.y.toFixed(1)}, theta=${w.ego.theta.toFixed(2)}, v=${w.ego.v.toFixed(2)})`
    );
  }
});

test('Urban network weaving and lane discipline gates (urban_grid + metropolis_ring)', () => {
  for (const cfg of [
    { id: 'urban_grid', n: 16, sec: 35, maxWeaveRate: 1.2, maxWrongPct: 10.0, maxGore: 2 },
    { id: 'metropolis_ring', n: 40, sec: 35, maxWeaveRate: 1.2, maxWrongPct: 10.0, maxGore: 2 },
  ]) {
    const w = new SimulationWorld({
      scenarioId: cfg.id,
      agentCount: cfg.n,
      pedestrianCount: 0,
      presetId: 'balanced',
      seed: 2026,
    });
    w.setTrafficLightsEnabled(true);
    const mon = w.createLaneDisciplineMonitor();
    const steps = cfg.sec * 60;
    for (let i = 0; i < steps; i++) {
      w.step();
      if (i % 6 === 5) mon.sample(w.getAllAgents(), 0.1, w.simTime);
    }
    const sum = mon.getSummary();
    console.log(`[LaneDiscipline ${cfg.id}]`, JSON.stringify({
      changes: sum.totalLaneChanges,
      weave: sum.weavingEvents,
      severe: sum.severeWeavingEvents,
      straddle: sum.straddleOscillations,
      weavePerAgentMin: Number(sum.weavingPerAgentMin.toFixed(2)),
      byReason: sum.weavingByReason,
      details: mon.weavingDetails.slice(0, 12),
      solidW: sum.solidWhiteCrossings,
      solidY: sum.solidYellowCrossings,
      gore: sum.goreZoneIntrusions,
      wrongLn: `${sum.wrongTurnLaneEntries}/${sum.totalJunctionTurns} (${sum.wrongTurnLanePct.toFixed(1)}%)`,
      penalty: sum.disciplinePenalty,
    }));
    assert.ok(sum.weavingPerAgentMin <= cfg.maxWeaveRate, `${cfg.id}: weavingPerAgentMin=${sum.weavingPerAgentMin.toFixed(2)} > ${cfg.maxWeaveRate}`);
    assert.ok(sum.wrongTurnLanePct <= cfg.maxWrongPct, `${cfg.id}: wrongTurnLanePct=${sum.wrongTurnLanePct.toFixed(1)}% > ${cfg.maxWrongPct}%`);
    assert.ok(sum.goreZoneIntrusions <= cfg.maxGore, `${cfg.id}: goreZoneIntrusions=${sum.goreZoneIntrusions} > ${cfg.maxGore}`);
  }
});

test('Left-turn lane selection works on desiredSign=-1 roads and after off-ramp merge', () => {
  // 1. Unit test: Westbound (desiredSign=-1) 3-lane road with yellow centerline at y=0 and right solid line at y=-10.5
  const laneW = 3.5;
  const hw = 10.5;
  const lpd = 3;
  const wbMock = {
    hasRoadHierarchy: true,
    junctions: [],
    sampleLaneInfo(x, y, heading, out) {
      const s = -y;
      out.onRoad = s >= 0 && s <= hw;
      out.isOneWay = false;
      out.roadClass = ROAD_CLASS.ARTERIAL;
      out.speedLimit = 9.4;
      out.dirX = -1;
      out.dirY = 0;
      out.desiredSign = -1;
      out.signedOff = y;
      out.halfWidth = hw;
      out.laneCount = lpd;
      out.laneWidth = laneW;
      out.laneIndex = Math.max(0, Math.min(lpd - 1, Math.floor(s / laneW)));
      out.lanesPerDir = lpd;
      out.isSolid = true;
      out.laneErr = 0;
      out.proj = -1;
      out.absProj = 1;
      return out;
    },
    hasSolidLineBetween(x1, y1, x2, y2) {
      const minY = Math.min(y1, y2);
      const maxY = Math.max(y1, y2);
      // Yellow centerline at y=0, outer right solid line at y=-10.5 (within +/-0.5m)
      return (minY <= 0.25 && maxY >= -0.25) || (minY <= -10.25 && maxY >= -10.75);
    },
  };
  const dp = { ...DRIVER_PRESETS.balanced };
  // Rightmost lane (idx 2, y=-8.75) requesting left turn (pref 0) must step left to idx 1
  const lcLeft = new LaneChangeManager();
  const carRight = new Vehicle({ x: 100, y: -8.75, theta: Math.PI, v: 7, vehicleType: 'car' });
  let dLeft;
  for (let i = 0; i < 40; i++) {
    dLeft = lcLeft.update(carRight, wbMock, [], { dt: 1 / 60, driverParams: dp, targetLanePreference: 0 });
  }
  assert.equal(dLeft.state, 'COMMITTED', 'WB car in lane 2 must commit leftward without false right-curb hit');
  assert.equal(dLeft.targetLaneIdx, 1);

  // Innermost lane (idx 0, y=-1.75) requesting lane 1 must step right to idx 1 without false centerline hit
  const lcRight = new LaneChangeManager();
  const carLeft = new Vehicle({ x: 100, y: -1.75, theta: Math.PI, v: 7, vehicleType: 'car' });
  let dRight;
  for (let i = 0; i < 40; i++) {
    dRight = lcRight.update(carLeft, wbMock, [], { dt: 1 / 60, driverParams: dp, targetLanePreference: 1 });
  }
  assert.equal(dRight.state, 'COMMITTED', 'WB car in lane 0 must commit rightward without false yellow-line hit');
  assert.equal(dRight.targetLaneIdx, 1);

  // 2. Integration test: metropolis_ring 4-lane H_MID WB arterial -> left turn at j45 (330, 320)
  const w = new SimulationWorld({ scenarioId: 'metropolis_ring', agentCount: 1, presetId: 'balanced', seed: 42 });
  w.stalledCars = [];
  w.setTrafficLightsEnabled(false);
  w.ego.x = 395;
  w.ego.y = 307.5;
  w.ego.theta = Math.PI;
  w.ego.v = 7.5;
  w.setGoal(326, 385, 6.5);
  let minLaneSeen = 3;
  let reached = false;
  const li = {};
  for (let i = 0; i < 60 * 24; i++) {
    w.step();
    w.costmap.sampleLaneInfo(w.ego.x, w.ego.y, w.ego.theta, li, undefined, undefined, 0);
    if (li.onRoad && li.laneCount === 4 && w.ego.x > 345 && w.ego.x < 395) {
      if (li.laneIndex < minLaneSeen) minLaneSeen = li.laneIndex;
    }
    if (Math.hypot(w.ego.x - 326, w.ego.y - 385) < 8.0) {
      reached = true;
      break;
    }
  }
  assert.equal(w.stats.allAgentCollisions, 0, 'WB 4-lane arterial left turn must have 0 collisions');
  assert.ok(minLaneSeen < 3, `Expected Ego to leave rightmost lane 3 before left turn at j45, stayed in lane ${minLaneSeen}`);
  assert.ok(reached, `Expected Ego to complete left turn and reach goal, ended at (${w.ego.x.toFixed(1)}, ${w.ego.y.toFixed(1)})`);
});

test('Heavy keep-right is soft on urban roads and prefers outer lanes on expressways', () => {
  const dp = { ...DRIVER_PRESETS.balanced };
  const laneW = 3.5;
  const hw = 10.5;
  const lpd = 3;
  const makeRoadMock = (roadClass) => ({
    hasRoadHierarchy: true,
    junctions: [],
    sampleLaneInfo(x, y, heading, out) {
      const isOw = roadClass === ROAD_CLASS.EXPRESSWAY;
      const effHw = isOw ? hw * 0.5 : hw;
      const s = y - 100;
      out.onRoad = s >= 0 && s <= hw;
      out.isOneWay = isOw;
      out.roadClass = roadClass;
      out.speedLimit = isOw ? 13.2 : 9.4;
      out.dirX = 1;
      out.dirY = 0;
      out.desiredSign = 1;
      out.signedOff = isOw ? s - effHw : s;
      out.halfWidth = effHw;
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
  });
  const runBus = (cm, y, extra = {}) => {
    const lc = new LaneChangeManager();
    const bus = new Vehicle({ x: 90, y, theta: 0, v: 7, vehicleType: 'bus' });
    let d;
    for (let i = 0; i < 45; i++) {
      d = lc.update(bus, cm, [], { dt: 1 / 60, driverParams: dp, heavyKeepRightEnabled: true, ...extra });
    }
    return d;
  };

  const artMock = makeRoadMock(ROAD_CLASS.ARTERIAL);
  // Middle lane on 3-lane urban arterial: must NOT force rightmost lane 2
  const artMid = runBus(artMock, 105.25);
  assert.equal(artMid.state, 'KEEP', 'Bus in middle urban arterial lane must not be forced to lane 2');
  // Short urban block (60m): must NOT force shift right from lane 0
  const artShort = runBus(artMock, 101.75, { clearSegmentAhead: 60 });
  assert.equal(artShort.state, 'KEEP', 'Bus on short urban block must not be forced right');
  // Upcoming left turn: must stay in lane 0
  const artLeft = runBus(artMock, 101.75, { upcomingLeftTurn: true });
  assert.equal(artLeft.state, 'KEEP', 'Bus with upcoming left turn must not drift right');
  // Expressway: lane 1 gently shifts right to lane 2 when unobstructed
  const expMock = makeRoadMock(ROAD_CLASS.EXPRESSWAY);
  const expMid = runBus(expMock, 105.25);
  assert.equal(expMid.state, 'COMMITTED', 'Bus on clear expressway should gently shift right');
  assert.equal(expMid.targetLaneIdx, 2);

  // buildJunctionTurnGuide must not force a bus going straight from lane 1 into rightmost lane 2
  const j = {
    x: 0,
    y: 0,
    boxRadius: 12,
    legs: [
      { dirX: -1, dirY: 0, halfRoad: 10.5, lanesPerDir: 3, mouthDist: 10, laneTurns: ['L', 'S', 'SR'] },
      { dirX: 1, dirY: 0, halfRoad: 10.5, lanesPerDir: 3, mouthDist: 10, laneTurns: ['L', 'S', 'SR'] },
      { dirX: 0, dirY: -1, halfRoad: 7, lanesPerDir: 2, mouthDist: 12 },
      { dirX: 0, dirY: 1, halfRoad: 7, lanesPerDir: 2, mouthDist: 12 },
    ],
  };
  const guide = buildJunctionTurnGuide(j, j.legs[0], j.legs[1], 1, {
    heavy: true,
    turnClass: 'B',
  });
  assert.equal(guide.preferredLaneIdx, null, 'Heavy straight guide must not force rightmost lane');
});

test('TBT router avoids illegal short-weave left turns immediately after metropolis_ring off-ramps', () => {
  const w = new SimulationWorld({ scenarioId: 'metropolis_ring', agentCount: 1, seed: 42 });
  const rg = w.roadGraph;
  const hasShortRampLeftWeave = (route) => {
    const ids = route.edgeIds;
    for (let i = 0; i < ids.length - 2; i++) {
      const ePrev = rg.edges[ids[i]];
      const eMid = rg.edges[ids[i + 1]];
      if (!ePrev || !eMid || ePrev.kind !== 'ramp') continue;
      const lpd = Math.max(1, eMid.lanesPerDir || 1);
      if (lpd < 2 || (eMid.length || 0) >= 40.0) continue;
      const out = (rg.outgoing[ids[i + 1]] || []).find((t) => t.toEdge === ids[i + 2]);
      if (out && (out.turnType === 'left' || out.turnType === 'uturn')) {
        return `${ids[i]} -> ${ids[i + 1]} (${eMid.length.toFixed(1)}m, lpd=${lpd}) -> ${out.turnType}@j${out.junctionIdx}`;
      }
    }
    return null;
  };

  // 1. East Cloverleaf screenshot case: L1 Inner Ring SB -> V_OUT_E NB north of j49
  const r1 = planTbtRoute(
    rg,
    { x: 765, y: 270, theta: Math.PI * 0.5, level: 1 },
    { x: 916, y: 240, level: 0 },
    null,
    { seed: 42 }
  );
  assert.ok(r1, 'Route 1 (East Cloverleaf -> V_OUT_E NB) should exist');
  assert.equal(hasShortRampLeftWeave(r1), null, `Route 1 must not take short post-ramp left weave: ${hasShortRampLeftWeave(r1)}`);

  // 2. Mirror case: L1 Outer Ring NB -> V_E SB south of j48
  const r2 = planTbtRoute(
    rg,
    { x: 780, y: 370, theta: -Math.PI * 0.5, level: 1 },
    { x: 626, y: 390, level: 0 },
    null,
    { seed: 42 }
  );
  assert.ok(r2, 'Route 2 (Outer Ring NB -> V_E SB) should exist');
  assert.equal(hasShortRampLeftWeave(r2), null, `Route 2 must not take short post-ramp left weave: ${hasShortRampLeftWeave(r2)}`);
});
