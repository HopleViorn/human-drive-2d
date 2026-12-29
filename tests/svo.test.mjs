import { describe, test } from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

import {
  SVO_RANGE,
  getSvoMetrics,
  DRIVER_PRESETS,
  SLIDER_META,
} from '../src/core/presets.js';
import { createRng } from '../src/core/math.js';
import { CostMap } from '../src/map/costmap.js';
import { buildJunctionTurnGuide } from '../src/map/junctionGuides.js';
import { Vehicle } from '../src/sim/vehicle.js';
import { TrafficLightManager } from '../src/sim/trafficLights.js';
import { SimulationWorld } from '../src/sim/world.js';
import { LaneChangeManager } from '../src/ai/laneChange.js';
import { preparePredictedObstacles, evaluateDsfAtStep } from '../src/ai/dsf.js';
import { evaluateTrafficRules } from '../src/ai/trafficRules.js';
import { ParallelSimulationWorld } from '../src/parallel/parallelWorld.js';
import { VEH_STRIDE, MODE_NAMES } from '../src/parallel/protocol.js';

const ROOT_DIR = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');

function readSrc(relPath) {
  return fs.readFileSync(path.join(ROOT_DIR, relPath), 'utf8');
}

function createSyntheticTwoLaneCostMap() {
  const width = 15.2; // half-width 7.6m => 2 lanes per dir * 3.8m
  return new CostMap({
    id: 'synthetic_2lane_svo',
    worldWidth: 180,
    worldHeight: 80,
    cellSize: 1.0,
    roadPolygons: [
      [
        [0, 40 - width * 0.5],
        [180, 40 - width * 0.5],
        [180, 40 + width * 0.5],
        [0, 40 + width * 0.5],
      ],
    ],
    openZones: [],
    buildings: [],
    lanes: [
      {
        x1: 0,
        y1: 40,
        x2: 180,
        y2: 40,
        width,
        dirX: 1,
        dirY: 0,
        isTwoWay: true,
        isDividerSolid: true,
        lanesPerDir: 2,
      },
    ],
    stalledCars: [],
    junctions: [],
    trafficLights: [],
  });
}

function createSyntheticFourWayUnsignalized() {
  const cx = 60;
  const cy = 60;
  const width = 11.2;
  const halfRoad = width * 0.5;
  const mouthDist = 6.0;
  const junction = {
    x: cx,
    y: cy,
    boxRadius: mouthDist,
    level: 0,
    legs: [
      { dirX: -1, dirY: 0, halfRoad, lanesPerDir: 1, mouthDist, laneTurns: ['L', 'S', 'R'] },
      { dirX: 0, dirY: -1, halfRoad, lanesPerDir: 1, mouthDist, laneTurns: ['L', 'S', 'R'] },
      { dirX: 1, dirY: 0, halfRoad, lanesPerDir: 1, mouthDist, laneTurns: ['L', 'S', 'R'] },
      { dirX: 0, dirY: 1, halfRoad, lanesPerDir: 1, mouthDist, laneTurns: ['L', 'S', 'R'] },
    ],
  };

  const costmap = new CostMap({
    id: 'synthetic_4way_unsignalized_svo',
    worldWidth: 120,
    worldHeight: 120,
    cellSize: 1.0,
    roadPolygons: [
      [
        [0, cy - halfRoad],
        [120, cy - halfRoad],
        [120, cy + halfRoad],
        [0, cy + halfRoad],
      ],
      [
        [cx - halfRoad, 0],
        [cx + halfRoad, 0],
        [cx + halfRoad, 120],
        [cx - halfRoad, 120],
      ],
    ],
    openZones: [
      [
        [cx - mouthDist, cy - mouthDist],
        [cx + mouthDist, cy - mouthDist],
        [cx + mouthDist, cy + mouthDist],
        [cx - mouthDist, cy + mouthDist],
      ],
    ],
    buildings: [],
    lanes: [
      {
        x1: 0,
        y1: cy,
        x2: 120,
        y2: cy,
        width,
        dirX: 1,
        dirY: 0,
        isTwoWay: true,
        isDividerSolid: false,
        lanesPerDir: 1,
      },
      {
        x1: cx,
        y1: 0,
        x2: cx,
        y2: 120,
        width,
        dirX: 0,
        dirY: 1,
        isTwoWay: true,
        isDividerSolid: false,
        lanesPerDir: 1,
      },
    ],
    stalledCars: [],
    junctions: [junction],
    trafficLights: [],
  });

  return { costmap, junction };
}

function makeArbiterState(rng) {
  return {
    standoffSec: 0,
    creepThreshold: 0.25 + rng() * 0.75,
    creepTimer: 0,
    backoffTimer: 0,
  };
}

describe('SVO contract, decoupling, and safety invariants', () => {
  test('1. getSvoMetrics contract, clamping, safety invariants, presets, and slider metadata', () => {
    assert.deepEqual(SVO_RANGE, { min: -0.25, max: 1.0, default: 0.45 });

    // Defaults to 0.45 when omitted / invalid
    assert.equal(getSvoMetrics(undefined).svo, 0.45);
    assert.equal(getSvoMetrics(null).svo, 0.45);
    assert.equal(getSvoMetrics({}).svo, 0.45);

    // Clamping
    assert.equal(getSvoMetrics(-2).svo, -0.25);
    assert.equal(getSvoMetrics(5).svo, 1.0);

    // Negative SVO never rewards hurting others (svoPos === 0) and raises egoScale strictly above 1.0
    for (const val of [-0.25, -0.1, 0]) {
      const m = getSvoMetrics(val);
      assert.equal(m.svoPos, 0, `svoPos must be 0 for svo=${val}`);
      assert.ok(m.egoScale >= 1.0, `egoScale must be >= 1.0 for svo=${val}`);
      if (val < 0) {
        assert.ok(m.egoScale > 1.0, `egoScale must be > 1.0 for svo=${val}`);
      } else {
        assert.equal(m.egoScale, 1.0, 'egoScale must equal 1.0 for svo=0');
      }
    }

    for (const val of [0, 0.45, 0.75, 1.0]) {
      const m = getSvoMetrics(val);
      assert.equal(m.egoScale, 1.0, `egoScale must equal 1.0 for svo=${val}`);
    }

    // Monotonicity across [-0.25, 0, 0.45, 0.75, 1.0]
    const samples = [-0.25, 0, 0.45, 0.75, 1.0].map((v) => getSvoMetrics(v));
    for (let i = 1; i < samples.length; i++) {
      const prev = samples[i - 1];
      const cur = samples[i];
      assert.ok(cur.svoPos >= prev.svoPos, `svoPos must be non-decreasing at index ${i}`);
      assert.ok(cur.gapScale > prev.gapScale, `gapScale must be strictly increasing at index ${i}`);
      assert.ok(cur.creepScale > prev.creepScale, `creepScale must be strictly increasing at index ${i}`);
      assert.ok(cur.backoffScale > prev.backoffScale, `backoffScale must be strictly increasing at index ${i}`);
    }
    assert.ok(samples[samples.length - 1].svoPos > 0);

    // Preset SVO defaults
    assert.equal(DRIVER_PRESETS.cautious.svo, 0.75);
    assert.equal(DRIVER_PRESETS.balanced.svo, 0.45);
    assert.equal(DRIVER_PRESETS.aggressive.svo, 0.05);

    // UI slider metadata includes SVO
    assert.ok(SLIDER_META.some((item) => item.key === 'svo'), 'SLIDER_META must include key "svo"');
  });

  test('2a. Orthogonal 4-quadrant: LaneChangeManager gap acceptance splits low-SVO vs high-SVO at high ruleWeight', () => {
    const cm = createSyntheticTwoLaneCostMap();
    // Lane 0 (inner): y = 41.9; Lane 1 (outer): y = 45.7 (desiredSign = +1, halfWidth = 7.6, laneWidth = 3.8)
    const ego = new Vehicle({ id: 'ego', x: 60, y: 45.7, theta: 0, v: 6.0 });
    // Exact geometry: egoMin = 57.8, obsMax = rearX + 2.2.
    // Pick gap = 12.0 => rearX = 43.6. vClose = 11.0 - 6.0 = 5.0 => ttc = 12.0 / 5.0 = 2.4s.
    // Centered at balanced (svo=0.45 => gapScale=1.0):
    //   low svo=-0.2 => gapScale=0.7075 => 2.2*0.7075=1.5565 < 2.4, (4.5+7.0)*0.7075=8.136 <= 12.0
    //   high svo=0.9 => gapScale=1.2025 => 2.4 < 2.2*1.2025=2.6455, 12.0 < (4.5+7.0)*1.2025=13.829
    const rear = {
      id: 'rear',
      x: 43.6,
      y: 41.9,
      theta: 0,
      v: 11.0,
      vx: 11.0,
      vy: 0,
      observedStationarySec: 0,
    };

    const lcLow = new LaneChangeManager();
    const lcHigh = new LaneChangeManager();
    const paramsLow = { ...DRIVER_PRESETS.balanced, ruleWeight: 1.4, svo: -0.2 };
    const paramsHigh = { ...DRIVER_PRESETS.balanced, ruleWeight: 1.4, svo: 0.9 };

    let dirLow = null;
    let dirHigh = null;
    for (let step = 0; step < 5; step++) {
      dirLow = lcLow.update(ego, cm, [rear], {
        dt: 0.1,
        driverParams: paramsLow,
        targetLanePreference: 0,
      });
      dirHigh = lcHigh.update(ego, cm, [rear], {
        dt: 0.1,
        driverParams: paramsHigh,
        targetLanePreference: 0,
      });
    }

    assert.equal(dirLow.state, 'COMMITTED', 'Low-SVO (-0.2) should commit lane change into 2.4s TTC gap');
    assert.equal(dirLow.targetLaneIdx, 0);
    assert.equal(dirHigh.state, 'KEEP', 'High-SVO (0.9) should hold back from 2.4s TTC gap');
  });

  test('2b. Orthogonal 4-quadrant: evaluateDsfAtStep isolates socialCost from dynamicRisk', () => {
    const cm = createSyntheticTwoLaneCostMap();
    const ego = new Vehicle({ id: 'ego', x: 60, y: 45.7, theta: 0, v: 6.0 });
    ego.turnSignal = -1;
    const adj = {
      id: 'adj',
      x: 50,
      y: 41.9,
      theta: 0,
      v: 11.0,
      vx: 11.0,
      vy: 0,
      observedStationarySec: 0,
    };

    const prepared = preparePredictedObstacles([adj], 0, ego, cm, {
      isActivelyChangingLane: true,
      hasActiveRedStop: false,
      hasYieldStop: false,
    });
    assert.equal(prepared[0].evalSocialDisruption, true);

    const lowSvoPos = getSvoMetrics(-0.2).svoPos;
    const highSvoPos = getSvoMetrics(0.9).svoPos;
    assert.equal(lowSvoPos, 0);
    assert.ok(highSvoPos > 0);

    // Evaluate mid-cut-in trajectory point (y = 43.8 => |lat| = 1.9 < 3.2)
    const evalLow = evaluateDsfAtStep(60, 43.8, 0, 6.0, prepared, 0, 1.0, null, undefined, undefined, ego, -1, lowSvoPos);
    const evalHigh = evaluateDsfAtStep(60, 43.8, 0, 6.0, prepared, 0, 1.0, null, undefined, undefined, ego, -1, highSvoPos);

    assert.equal(evalLow.socialCost, 0, 'socialCost must be 0 when svoPos === 0');
    assert.ok(evalHigh.socialCost > 0, `expected positive socialCost for high SVO, got ${evalHigh.socialCost}`);
    assert.equal(evalHigh.dynamicRisk, evalLow.dynamicRisk, 'socialCost must not pollute dynamicRisk');
  });

  test('2c. Orthogonal 4-quadrant: courtesyYield depends on SVO even when ruleWeight is low (0.4)', () => {
    const cm = createSyntheticTwoLaneCostMap();
    const ego = new Vehicle({ id: 'ego', x: 50, y: 45.7, theta: 0, v: 7.5 });
    const merger = {
      id: 'merger',
      x: 59,
      y: 41.9,
      theta: 0,
      v: 6.0,
      vx: 6.0,
      vy: 0,
      turnSignal: 1, // signaling right into ego's lane (y = 45.7)
      observedStationarySec: 0,
    };

    const ctxHighRwHighSvo = evaluateTrafficRules(ego, cm, [merger], {
      ...DRIVER_PRESETS.balanced,
      ruleWeight: 1.4,
      svo: 0.9,
    });
    assert.equal(ctxHighRwHighSvo.courtesyYield, true);
    assert.ok(Number.isFinite(ctxHighRwHighSvo.courtesyTargetSpeed));
    assert.ok(ctxHighRwHighSvo.courtesyTargetSpeed < ego.v);
    const prHigh = ctxHighRwHighSvo.obstaclePriorities.get('merger');
    assert.ok(prHigh && prHigh.priorityMul > 1.0);
    assert.equal(prHigh.relation, 'courtesy_merge');

    const ctxHighRwLowSvo = evaluateTrafficRules(ego, cm, [merger], {
      ...DRIVER_PRESETS.balanced,
      ruleWeight: 1.4,
      svo: -0.2,
    });
    assert.equal(ctxHighRwLowSvo.courtesyYield, false);

    // Low ruleWeight (0.4) + High SVO (0.9) must still trigger courtesy yield
    const ctxLowRwHighSvo = evaluateTrafficRules(ego, cm, [merger], {
      ...DRIVER_PRESETS.balanced,
      ruleWeight: 0.4,
      svo: 0.9,
    });
    assert.equal(ctxLowRwHighSvo.courtesyYield, true);
    assert.ok(Number.isFinite(ctxLowRwHighSvo.courtesyTargetSpeed));
    assert.ok(ctxLowRwHighSvo.courtesyTargetSpeed < ego.v);
  });

  test('2d. High ruleWeight (1.4) + low SVO (-0.2) still obeys red lights strictly', () => {
    const tlm = new TrafficLightManager({ trafficLights: [] });
    const stopLine = {
      x: 60,
      y: 45.7,
      nx: 1,
      ny: 0,
      halfWidth: 7.6,
      color: 'red',
      stopBuffer: 2.2,
    };
    const lowSvoParams = { ...DRIVER_PRESETS.balanced, ruleWeight: 1.4, svo: -0.2 };
    const highSvoParams = { ...DRIVER_PRESETS.balanced, ruleWeight: 1.4, svo: 0.9 };

    const penLow = tlm.evaluateStopLinesAtStep(60, 45.7, 7.0, [stopLine], lowSvoParams.ruleWeight, 0);
    const penHigh = tlm.evaluateStopLinesAtStep(60, 45.7, 7.0, [stopLine], highSvoParams.ruleWeight, 0);

    assert.ok(penLow > 1000, `red-light penalty must exceed 1000, got ${penLow}`);
    assert.equal(penLow, penHigh, 'red-light penalty must be independent of SVO');
  });

  test('3. Red-light, yield-stop, and lane-keeping rear-follower exemptions suppress socialCost', () => {
    const cm = createSyntheticTwoLaneCostMap();
    const ego = new Vehicle({ id: 'ego', x: 60, y: 45.7, theta: 0, v: 6.0 });
    const rearSameLane = {
      id: 'rear_same',
      x: 53,
      y: 45.7,
      theta: 0,
      v: 10.0,
      vx: 10.0,
      vy: 0,
      observedStationarySec: 0,
    };
    const maxSvoPos = getSvoMetrics(1.0).svoPos;

    const cases = [
      { label: 'KEEP (not changing lanes)', ruleCtx: { isActivelyChangingLane: false, hasActiveRedStop: false, hasYieldStop: false } },
      { label: 'hasActiveRedStop: true', ruleCtx: { isActivelyChangingLane: true, hasActiveRedStop: true, hasYieldStop: false } },
      { label: 'hasYieldStop: true', ruleCtx: { isActivelyChangingLane: true, hasActiveRedStop: false, hasYieldStop: true } },
    ];

    for (const c of cases) {
      const prepared = preparePredictedObstacles([rearSameLane], 0, ego, cm, c.ruleCtx);
      assert.equal(prepared[0].isRearFollower, true, `${c.label}: expected rear follower flag`);
      assert.equal(prepared[0].evalSocialDisruption, false, `${c.label}: evalSocialDisruption must be false`);
      const res = evaluateDsfAtStep(60, 45.7, 0, 6.0, prepared, 0, 1.0, null, undefined, undefined, ego, -1, maxSvoPos);
      assert.equal(res.socialCost, 0, `${c.label}: socialCost must be 0 even at svo=1.0`);
    }
  });

  test('4. Canadian Standoff immunity: two svo=1.0 vehicles break symmetric unsignalized standoff < 4.0s', () => {
    const { costmap, junction } = createSyntheticFourWayUnsignalized();
    // Leg 0 = West (dirX=-1, dirY=0), Leg 2 = East, Leg 3 = South (dirX=0, dirY=1), Leg 1 = North
    const guideA = buildJunctionTurnGuide(junction, junction.legs[0], junction.legs[2], 0);
    guideA.inLegIdx = 0;
    const guideB = buildJunctionTurnGuide(junction, junction.legs[3], junction.legs[1], 0);
    guideB.inLegIdx = 3;

    // Symmetric placement: mouthDist = 6.0, both at distance 10.0 from center => dEgo = dObs = 4.0 <= 6.5
    const vehA = new Vehicle({ id: 'vehA', x: 50, y: 62.8, theta: 0, v: 0.0 });
    const vehB = new Vehicle({ id: 'vehB', x: 62.8, y: 70, theta: -Math.PI * 0.5, v: 0.0 });

    const rngA = createRng(101);
    const rngB = createRng(202);
    const arbA = makeArbiterState(rngA);
    const arbB = makeArbiterState(rngB);
    const params = { ...DRIVER_PRESETS.balanced, svo: 1.0 };

    const planDt = 0.1;
    let brokeStandoff = false;
    let breakTime = Infinity;

    for (let step = 1; step <= 40; step++) {
      const obsForA = [{
        id: vehB.id,
        x: vehB.x,
        y: vehB.y,
        theta: vehB.theta,
        v: vehB.v,
        vx: 0,
        vy: 0,
        observedStationarySec: 0,
      }];
      const obsForB = [{
        id: vehA.id,
        x: vehA.x,
        y: vehA.y,
        theta: vehA.theta,
        v: vehA.v,
        vx: 0,
        vy: 0,
        observedStationarySec: 0,
      }];

      const ctxA = evaluateTrafficRules(vehA, costmap, obsForA, params, {
        turnGuide: guideA,
        planDt,
        arbiterState: arbA,
        ruleRng: rngA,
      });
      const ctxB = evaluateTrafficRules(vehB, costmap, obsForB, params, {
        turnGuide: guideB,
        planDt,
        arbiterState: arbB,
        ruleRng: rngB,
      });

      if (arbA.creepTimer > 0 || arbB.creepTimer > 0) {
        brokeStandoff = true;
        breakTime = step * planDt;
        if (arbA.creepTimer > 0) assert.equal(ctxA.hasYieldStop, false, 'creeping agent A must suppress yield stop');
        if (arbB.creepTimer > 0) assert.equal(ctxB.hasYieldStop, false, 'creeping agent B must suppress yield stop');
        break;
      }
    }

    assert.equal(brokeStandoff, true, 'At least one svo=1.0 agent must enter creepTimer > 0 within 4.0s');
    assert.ok(breakTime < 4.0, `Expected standoff broken in < 4.0s, got ${breakTime.toFixed(2)}s`);
  });

  test('5a. SimulationWorld fleet SVO sync is additive, clamped, and orthogonal to ruleWeight', () => {
    const world = new SimulationWorld({
      scenarioId: 'hierarchical_city',
      agentCount: 6,
      presetId: 'balanced',
      seed: 2026,
    });
    const baseSvo = DRIVER_PRESETS.balanced.svo; // 0.45
    const npcs = world.trafficManager.agents;
    assert.ok(npcs.length > 0, 'Expected NPC agents in hierarchical_city');
    const initialNpcBaseSvo = npcs.map((a) => (a.baseSvo !== undefined ? a.baseSvo : a.driverParams.svo));
    const initialRwEgo = world.egoController.driverParams.ruleWeight;
    const initialRwNpcs = npcs.map((a) => a.driverParams.ruleWeight);

    // Shift SVO by +0.25 => 0.70
    world.setParam('svo', baseSvo + 0.25);
    assert.ok(Math.abs(world.egoController.driverParams.svo - 0.70) < 1e-6);
    assert.equal(world.egoController.driverParams.ruleWeight, initialRwEgo, 'setParam("svo") must not touch ego ruleWeight');
    for (let i = 0; i < npcs.length; i++) {
      const expected = Math.max(-0.25, Math.min(1.0, initialNpcBaseSvo[i] + 0.25));
      assert.ok(Math.abs(npcs[i].driverParams.svo - expected) < 1e-6);
      assert.equal(npcs[i].driverParams.ruleWeight, initialRwNpcs[i], 'setParam("svo") must not touch NPC ruleWeight');
    }

    // Clamp at bounds via setFleetSvo (additive delta relative to preset base)
    world.setFleetSvo(-1.5);
    assert.equal(world.egoController.driverParams.svo, -0.25);
    const lowDelta = -0.25 - baseSvo;
    for (let i = 0; i < npcs.length; i++) {
      const expected = Math.max(-0.25, Math.min(1.0, initialNpcBaseSvo[i] + lowDelta));
      assert.ok(Math.abs(npcs[i].driverParams.svo - expected) < 1e-6);
    }

    world.setFleetSvo(2.5);
    assert.equal(world.egoController.driverParams.svo, 1.0);
    const highDelta = 1.0 - baseSvo;
    for (let i = 0; i < npcs.length; i++) {
      const expected = Math.max(-0.25, Math.min(1.0, initialNpcBaseSvo[i] + highDelta));
      assert.ok(Math.abs(npcs[i].driverParams.svo - expected) < 1e-6);
    }

    // Changing ruleWeight must NOT alter SVO
    const svoBeforeRw = world.egoController.driverParams.svo;
    const npcSvoBeforeRw = npcs.map((a) => a.driverParams.svo);
    world.setParam('ruleWeight', 0.5);
    assert.equal(world.egoController.driverParams.svo, svoBeforeRw);
    for (let i = 0; i < npcs.length; i++) {
      assert.equal(npcs[i].driverParams.svo, npcSvoBeforeRw[i]);
    }
  });

  test('5b. ParallelSimulationWorld fleet SVO sync updates ego and mirrors additively & clamped', async () => {
    const world = await ParallelSimulationWorld.create({
      scenarioId: 'hierarchical_city',
      agentCount: 8,
      workerCount: 2,
      useSharedBuffer: true,
      presetId: 'balanced',
      seed: 2026,
    });
    try {
      const baseSvo = DRIVER_PRESETS.balanced.svo;
      const mirrors = [...world._mirrorBySlot.values()].filter((m) => !m.isEgo);
      assert.ok(mirrors.length > 0, 'Expected mirror NPCs');
      const initialMirrorBase = mirrors.map((m) => (m.baseSvo !== undefined ? m.baseSvo : m.driverParams.svo));
      const initialRw = world.egoController.driverParams.ruleWeight;

      world.setParam('svo', baseSvo - 0.3);
      assert.ok(Math.abs(world.egoController.driverParams.svo - (baseSvo - 0.3)) < 1e-6);
      assert.equal(world.egoController.driverParams.ruleWeight, initialRw);
      for (let i = 0; i < mirrors.length; i++) {
        const expected = Math.max(-0.25, Math.min(1.0, initialMirrorBase[i] - 0.3));
        assert.ok(Math.abs(mirrors[i].driverParams.svo - expected) < 1e-6);
      }

      // Clamp low & high (additive delta relative to preset base)
      world.setParam('svo', -9);
      assert.equal(world.egoController.driverParams.svo, -0.25);
      const lowDelta = -0.25 - baseSvo;
      for (let i = 0; i < mirrors.length; i++) {
        const expected = Math.max(-0.25, Math.min(1.0, initialMirrorBase[i] + lowDelta));
        assert.ok(Math.abs(mirrors[i].driverParams.svo - expected) < 1e-6);
      }

      world.setParam('svo', 9);
      assert.equal(world.egoController.driverParams.svo, 1.0);
      const highDelta = 1.0 - baseSvo;
      for (let i = 0; i < mirrors.length; i++) {
        const expected = Math.max(-0.25, Math.min(1.0, initialMirrorBase[i] + highDelta));
        assert.ok(Math.abs(mirrors[i].driverParams.svo - expected) < 1e-6);
      }
    } finally {
      await world.destroy();
    }
  });

  test('5c. Protocol parity & static SVO privacy decoupling guard', () => {
    assert.equal(VEH_STRIDE, 21);
    assert.ok(MODE_NAMES.includes('礼让并线'), 'MODE_NAMES must include "礼让并线"');

    const rulesSrc = readSrc('src/ai/trafficRules.js');
    const dsfSrc = readSrc('src/ai/dsf.js');
    const forbidden = /\b(o|obs|lead|other|c|veh)\.(svo|driverParams)\b/;
    assert.equal(forbidden.test(rulesSrc), false, 'trafficRules.js must never read SVO or driverParams off other vehicles');
    assert.equal(forbidden.test(dsfSrc), false, 'dsf.js must never read SVO or driverParams off other vehicles');
  });

  test('6. lastInteractions records courtesy/conflict yield in AgentController and syncs via inspectedOverlay', async () => {
    // 6a. Single-thread AgentController.planStep populates lastInteractions on courtesy merge yield
    const world = new SimulationWorld({
      scenarioId: 'hierarchical_city',
      agentCount: 1,
      pedestrianCount: 0,
      presetId: 'balanced',
      autoRotateGoal: false,
      seed: 2026,
    });
    world.stalledCars = [];
    world.setTrafficLightsEnabled(false);
    world.setParam('svo', 0.9);
    Object.assign(world.ego, { x: 140, y: 55.7, theta: 0, v: 7.5, delta: 0, level: 0, z: 0 });
    world.setGoal(210, 55.7, 5.5, 0);
    const merger = new Vehicle({
      id: 'merger-svo',
      x: 149,
      y: 51.9,
      theta: 0,
      v: 6.0,
      level: 0,
      z: 0,
    });
    merger.turnSignal = 1;
    const ctrl = world.egoController;
    ctrl.perception.reset(7);
    ctrl.planStep(0.1, 0.1, world.costmap, [world.ego, merger], [], {
      trafficLights: world.trafficLights,
      perceivedPedestrians: [],
      exportSamples: true,
    });
    assert.ok(Array.isArray(ctrl.lastInteractions), 'AgentController.lastInteractions must be an array');
    assert.ok(ctrl.lastInteractions.length > 0, 'Expected courtesy yield to populate lastInteractions');
    const courtesyItem = ctrl.lastInteractions.find((it) => it && it.id === 'merger-svo');
    assert.ok(courtesyItem, `Expected merger-svo in lastInteractions, got ${JSON.stringify(ctrl.lastInteractions)}`);
    assert.equal(typeof courtesyItem.kind, 'string', 'Interaction item must include string kind');
    assert.ok(Number.isFinite(courtesyItem.x) && Number.isFinite(courtesyItem.y), 'Interaction item must include finite x/y');

    // 6b. ParallelSimulationWorld transports lastInteractions through inspectedOverlay
    const pWorld = await ParallelSimulationWorld.create({
      scenarioId: 'hierarchical_city',
      agentCount: 8,
      workerCount: 2,
      useSharedBuffer: true,
      exportInspectedOverlay: true,
      seed: 2026,
    });
    try {
      pWorld.setInspectedAgent(pWorld.ego.id);
      for (let i = 0; i < 12; i++) await pWorld.step();
      const inspected = pWorld.getInspectedAgent();
      assert.ok(inspected, 'Expected inspected agent');
      assert.ok(Array.isArray(inspected.lastInteractions), 'inspected.lastInteractions must be transported as an array');
      for (const item of inspected.lastInteractions) {
        assert.ok(item && typeof item === 'object', 'Interaction item must be an object');
        assert.equal(typeof item.kind, 'string', 'Transported interaction item must have string kind');
        assert.ok(Number.isFinite(item.x) && Number.isFinite(item.y), 'Transported interaction item must have finite x/y');
      }
    } finally {
      await pWorld.destroy();
    }
  });

  test('7. Wrong-lane junction queue cut-in signals when blocked and commits junction_cut_in when gap opens', () => {
    const cm = createSyntheticTwoLaneCostMap();
    // Ego trapped in lane 1 (outer, y=45.7) needing lane 0 (inner/left, y=41.9) at distToJunctionEntry=14m, stopped at red light
    const ego = new Vehicle({ id: 'ego', x: 60, y: 45.7, theta: 0, v: 0.0 });
    const blocker = {
      id: 'adj-block',
      x: 60.5,
      y: 41.9,
      theta: 0,
      v: 0.0,
      vx: 0,
      vy: 0,
      observedStationarySec: 2.0,
    };
    const redStop = [{ x: 74, y: 45.7, nx: 1, ny: 0, halfWidth: 7.6, color: 'red', s0: -14.0 }];
    const lc = new LaneChangeManager();
    const params = { ...DRIVER_PRESETS.balanced, ruleWeight: 1.15, svo: 0.45 };

    // Blocked side-by-side: must stay KEEP but signal left toward allowed lane 0
    const blockedDir = lc.update(ego, cm, [blocker], {
      dt: 0.1,
      driverParams: params,
      targetLanePreference: 0,
      allowedLaneIndices: [0],
      activeStopLines: redStop,
      waitingAtRedLight: true,
      distToJunctionEntry: 14.0,
    });
    assert.equal(blockedDir.state, 'KEEP');
    assert.equal(blockedDir.desiredTurnSignal, -1, 'Blocked wrong-lane vehicle must signal toward target turn lane');

    // Gap opens in lane 0: commits junction_cut_in even past solid line start (14m < 15.6m) and with red stop active
    let openDir = null;
    for (let step = 0; step < 3; step++) {
      openDir = lc.update(ego, cm, [], {
        dt: 0.05,
        driverParams: params,
        targetLanePreference: 0,
        allowedLaneIndices: [0],
        activeStopLines: redStop,
        waitingAtRedLight: true,
        distToJunctionEntry: 14.0,
      });
    }
    assert.equal(openDir.state, 'COMMITTED', 'Expected wrong-lane car to commit cut-in when gap opens');
    assert.equal(openDir.targetLaneIdx, 0);
    assert.equal(openDir.reason, 'junction_cut_in');
    assert.equal(openDir.desiredTurnSignal, -1);
  });
});
