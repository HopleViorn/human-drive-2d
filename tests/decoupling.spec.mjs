import { describe, test } from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

import * as presets from '../src/core/presets.js';
import { DRIVER_PRESETS } from '../src/core/presets.js';
import { createScenario } from '../src/map/scenarios.js';
import { CostMap } from '../src/map/costmap.js';
import { getCachedFlowField } from '../src/map/flowfield.js';
import { buildJunctionTurnGuide } from '../src/map/junctionGuides.js';
import { Vehicle } from '../src/sim/vehicle.js';
import { TrafficLightManager } from '../src/sim/trafficLights.js';
import { SimulationWorld } from '../src/sim/world.js';
import { HumanPerception } from '../src/ai/perception.js';
import { preparePredictedObstacles } from '../src/ai/dsf.js';
import { evaluateTrafficRules } from '../src/ai/trafficRules.js';
import { AgentController } from '../src/ai/agentController.js';
import { ParallelSimulationWorld } from '../src/parallel/parallelWorld.js';

const ROOT_DIR = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');

function readSrc(relPath) {
  return fs.readFileSync(path.join(ROOT_DIR, relPath), 'utf8');
}

function makeAgent(id, x, y, theta, v, goalX, goalY, costmap, opts = {}) {
  const veh = new Vehicle({
    id,
    x,
    y,
    theta,
    v,
    isEgo: Boolean(opts.isEgo),
    isStalled: Boolean(opts.isStalled),
  });
  const driverParams = { ...DRIVER_PRESETS[opts.presetId || 'balanced'], ...(opts.driverParams || {}) };
  const radius = opts.goalRadius ?? 5.2;
  const ctrl = new AgentController({
    vehicle: veh,
    isEgo: Boolean(opts.isEgo),
    presetId: opts.presetId || 'balanced',
    driverParams,
    seed: opts.seed ?? 101,
    planSlot: opts.planSlot ?? 0,
    costmap,
    goal: { x: goalX, y: goalY, radius },
    flowField: getCachedFlowField(costmap, goalX, goalY, radius),
    initialVehicles: opts.initialVehicles || [],
    stalledCars: opts.stalledCars || [],
  });
  return ctrl;
}

function createSyntheticThreeLaneCostMap() {
  const width = 22.8; // 11.4m half-road => 3 lanes per dir * 3.8m
  const scenario = {
    id: 'synthetic_3lane',
    worldWidth: 160,
    worldHeight: 80,
    cellSize: 1.0,
    roadPolygons: [
      [
        [0, 40 - width * 0.5],
        [160, 40 - width * 0.5],
        [160, 40 + width * 0.5],
        [0, 40 + width * 0.5],
      ],
    ],
    openZones: [],
    buildings: [],
    lanes: [
      {
        x1: 0,
        y1: 40,
        x2: 160,
        y2: 40,
        width,
        dirX: 1,
        dirY: 0,
        isTwoWay: true,
        isDividerSolid: true,
        lanesPerDir: 3,
      },
    ],
    stalledCars: [],
    junctions: [],
    trafficLights: [],
  };
  return new CostMap(scenario);
}

describe('Phase 1: 全局去耦合与感知边界', () => {
  test('P1.1: 单车无需 World redLightWaitSet 注入即可本地识别红灯排队并冻结卡滞计时', () => {
    const worldSrc = readSrc('src/sim/world.js');
    const parallelSrc = readSrc('src/parallel/parallelWorld.js');
    assert.equal(
      worldSrc.includes('redLightWaitSet'),
      false,
      'src/sim/world.js 不应再集中式传播或注入 redLightWaitSet'
    );
    assert.equal(
      parallelSrc.includes('redLightWaitSet'),
      false,
      'src/parallel/parallelWorld.js 不应再集中式传播或注入 redLightWaitSet'
    );

    const scenario = createScenario('hierarchical_city');
    const costmap = new CostMap(scenario);
    const tlm = new TrafficLightManager(scenario);
    const light = scenario.trafficLights.find((l) => l.ewLanesPerDir === 2 && l.nsLanesPerDir === 2);
    assert.ok(light, 'Expected a 2x2 signalized intersection in hierarchical_city');
    const eastApp = light.approaches.find((a) => a.axis === 'ew' && a.nx > 0.9);
    assert.ok(eastApp, 'Expected eastbound approach on selected signalized intersection');
    const cycleSec = tlm.getLightState(light, 0).cycleSec;
    let simTimeRed = -1;
    let simTimeGreen = -1;
    for (let t = 0; t < cycleSec; t += 0.25) {
      const st = tlm.getLightState(light, t);
      if (simTimeRed < 0 && st.ewDir.straight === 'red') simTimeRed = t + 0.2;
      if (simTimeGreen < 0 && st.ewDir.straight === 'green') simTimeGreen = t + 0.2;
    }
    assert.ok(simTimeRed >= 0 && simTimeGreen >= 0, 'Expected both EW red and green phases');
    const stopX = eastApp.x;
    const laneY = eastApp.y;
    const goalX = light.x + 110;
    const ego = makeAgent('ego', stopX - 2.6, laneY, 0, 0.0, goalX, laneY, costmap, { isEgo: true, seed: 11 });
    const q1 = makeAgent('agent-1', stopX - 9.2, laneY, 0, 0.0, goalX, laneY, costmap, { seed: 22 });
    const q2 = makeAgent('agent-2', stopX - 15.8, laneY, 0, 0.0, goalX, laneY, costmap, { seed: 33 });
    const agents = [ego, q1, q2];
    const vehicles = agents.map((a) => a.vehicle);

    for (let k = 0; k < 4; k++) {
      const t = simTimeRed + k * 0.1;
      for (const a of agents) {
        a.planStep(t, 0.1, costmap, vehicles, [], { trafficLights: tlm });
      }
    }

    assert.equal(
      ego.waitingAtRedLight,
      true,
      '首车应在无 World redLightWaitSet 注入时本地识别红灯等待'
    );
    assert.equal(ego.queuedBehindRedLight, false, '首车不应被标记为排队等待');
    assert.equal(ego.mode, '红灯等待', '首车模式应为 红灯等待');
    assert.equal(ego.stuckTotalSec, 0, '首车红灯等待期间 stuckTotalSec 应保持冻结为 0');

    for (const a of [q1, q2]) {
      assert.equal(
        a.waitingAtRedLight,
        false,
        `${a.vehicle.id} 作为后车不应判定为 红灯等待`
      );
      assert.equal(
        a.queuedBehindRedLight,
        true,
        `${a.vehicle.id} 紧跟红灯车队时应识别为 queuedBehindRedLight`
      );
      assert.equal(
        a.waitingInQueue,
        true,
        `${a.vehicle.id} 紧跟红灯车队时应处于 waitingInQueue`
      );
      assert.equal(a.mode, '排队等待', `${a.vehicle.id} 后车模式应为 排队等待`);
      assert.equal(
        a.stuckTotalSec,
        0,
        `${a.vehicle.id} 排队等待期间 stuckTotalSec 应保持冻结为 0`
      );
    }

    for (const a of agents) {
      a.planStep(simTimeGreen, 0.1, costmap, vehicles, [], { trafficLights: tlm });
    }
    for (const a of agents) {
      assert.equal(
        a.waitingAtRedLight,
        false,
        `${a.vehicle.id} 绿灯后应自行解除 waitingAtRedLight`
      );
      assert.equal(
        a.queuedBehindRedLight,
        false,
        `${a.vehicle.id} 绿灯后应自行解除 queuedBehindRedLight`
      );
    }
  });

  test('P1.2: 去除全局时钟哈希、ID 字典序偏置与地理朝向硬编码（主车与背景车对称）', () => {
    const src = readSrc('src/ai/trafficRules.js');
    const forbidden = [
      'o.id < ego.id',
      'o.id > ego.id',
      'jPhaseOff',
      'courtesyPhase',
      'openCourtesyPhase',
      'approachLegIdx <',
      'inLeg.dirX < 0',
    ];
    for (const token of forbidden) {
      assert.equal(
        src.includes(token),
        false,
        `src/ai/trafficRules.js 不应再包含全局协议/偏置代码: ${token}`
      );
    }

    // Test A: Perpendicular right-hand priority is ID-independent (swapping positions flips winner)
    const runPerpendicular = (egoOnWest) => {
      const world = new SimulationWorld({
        scenarioId: 'hierarchical_city',
        agentCount: 1,
        presetId: 'balanced',
        autoRotateGoal: false,
        seed: 101,
      });
      world.stalledCars = [];
      world.setTrafficLightsEnabled(false);

      const j = world.scenario.junctions.find(
        (it) => !it.level && it.legs.length === 4 && it.legs.every((g) => g.lanesPerDir === it.legs[0].lanesPerDir)
      );
      assert.ok(j, 'Expected a symmetric 4-way L0 junction in hierarchical_city');
      const hr = j.legs[0].halfRoad;
      const laneW = hr / j.legs[0].lanesPerDir;
      const approachOff = j.legs[0].mouthDist + 10.0;
      const laneOff = laneW * 0.5;
      const west = { x: j.x - approachOff, y: j.y + laneOff, theta: 0, gx: j.x + 110, gy: j.y + laneOff };
      const north = { x: j.x - laneOff, y: j.y - approachOff, theta: Math.PI * 0.5, gx: j.x - laneOff, gy: j.y + 110 };
      const eStart = egoOnWest ? west : north;
      const oStart = egoOnWest ? north : west;

      world.ego.x = eStart.x;
      world.ego.y = eStart.y;
      world.ego.theta = eStart.theta;
      world.ego.v = 3.5;
      world.setGoal(eStart.gx, eStart.gy, 5.2);

      const other = makeAgent('agent-1', oStart.x, oStart.y, oStart.theta, 3.5, oStart.gx, oStart.gy, world.costmap, {
        seed: 101,
        planSlot: 1,
        initialVehicles: [world.ego],
      });
      world.trafficManager.agents = [other];
      world.trafficManager.targetCount = 1;
      world.trafficManager.maintainRoster = () => {};

      let firstEntered = null;
      for (let i = 0; i < 60 * 10; i++) {
        world.step();
        if (!firstEntered) {
          if (Math.hypot(world.ego.x - j.x, world.ego.y - j.y) < j.boxRadius) firstEntered = 'ego';
          else if (Math.hypot(other.vehicle.x - j.x, other.vehicle.y - j.y) < j.boxRadius) firstEntered = 'agent-1';
        }
        if (firstEntered && world.ego.x > j.x + j.boxRadius + 2 && other.vehicle.y > j.y + j.boxRadius + 2) break;
      }
      assert.equal(world.stats.allAgentCollisions, 0, '直角无灯让行必须零碰撞');
      return firstEntered;
    };

    assert.equal(runPerpendicular(false), 'agent-1', 'West 车在 North 车右侧，agent-1 在西侧应先行');
    assert.equal(runPerpendicular(true), 'ego', '互换位置后 ego 在西侧应先行（与 ID 字典序无关）');

    // Test B: 180° mirror-symmetric opposing left turns at unsignalized symmetric 4-lane junction
    const runOpposingLeft = (seedEgo, seedAgent) => {
      const world = new SimulationWorld({
        scenarioId: 'hierarchical_city',
        agentCount: 1,
        presetId: 'balanced',
        autoRotateGoal: false,
        seed: seedEgo,
      });
      world.stalledCars = [];
      world.setTrafficLightsEnabled(false);

      const j = world.scenario.junctions.find(
        (it) => !it.level && it.legs.length === 4 && it.legs.every((g) => g.lanesPerDir === 2)
      );
      assert.ok(j, 'Expected a symmetric 4-way 2-lane-per-dir junction in hierarchical_city');
      const hr = j.legs[0].halfRoad;
      const laneW = hr / j.legs[0].lanesPerDir;
      const innerOff = laneW * 0.5;
      const startOff = j.legs[0].mouthDist + 1.8;

      world.ego.x = j.x - startOff;
      world.ego.y = j.y + innerOff;
      world.ego.theta = 0;
      world.ego.v = 0.0;
      world.setGoal(j.x + innerOff, j.y - 40.0, 5.2);

      const other = makeAgent('agent-1', j.x + startOff, j.y - innerOff, Math.PI, 0.0, j.x - innerOff, j.y + 110.0, world.costmap, {
        seed: seedAgent,
        planSlot: 1,
        initialVehicles: [world.ego],
      });
      world.trafficManager.agents = [other];
      world.trafficManager.targetCount = 1;
      world.trafficManager.maintainRoster = () => {};

      let firstEntered = null;
      for (let i = 0; i < 60 * 12; i++) {
        world.step();
        if (!firstEntered) {
          if (Math.hypot(world.ego.x - j.x, world.ego.y - j.y) < j.boxRadius - 2.0) firstEntered = 'ego';
          else if (Math.hypot(other.vehicle.x - j.x, other.vehicle.y - j.y) < j.boxRadius - 2.0) firstEntered = 'agent-1';
        }
        if (world.ego.y < j.y - 18.0 && other.vehicle.y > j.y + 18.0) break;
      }
      assert.equal(world.stats.allAgentCollisions, 0, '对向左转僵持必须零碰撞');
      return firstEntered;
    };

    const winners = new Set();
    for (const [sA, sB] of [
      [101, 202],
      [202, 101],
      [7, 999],
      [999, 7],
    ]) {
      const w = runOpposingLeft(sA, sB);
      assert.ok(w === 'ego' || w === 'agent-1', `应有一方先行通过路口，得到 ${w}`);
      winners.add(w);
    }
    assert.ok(
      winners.has('ego') && winners.has('agent-1'),
      `互换种子后 ego 与 agent-1 均应有机会先行（当前胜出集合: ${Array.from(winners).join(', ')}）`
    );
  });

  test('P1.3: 去除 isStalled 语义偷读，单车通过静止观测计时自主借道绕行', () => {
    const scenario = createScenario('metropolis_ring');
    const costmap = new CostMap(scenario);
    const lane = (scenario.lanes || []).find(
      (l) => !l.level && l.isTwoWay && l.lanesPerDir === 1 && Math.abs(l.dirY) < 1e-6 && l.dirX > 0 && Math.hypot(l.x2 - l.x1, l.y2 - l.y1) >= 80
    );
    assert.ok(lane, 'Expected a straight horizontal 1-lane-per-dir two-way L0 road segment in metropolis_ring');
    const halfRoad = lane.width * 0.5;
    const laneW = halfRoad / lane.lanesPerDir;
    const wbY = lane.y1 - laneW * 0.5;
    const egoStartX = lane.x2 - 20.0;
    const blkX = egoStartX - 26.0;
    const perception = new HumanPerception(costmap, 77);
    const egoVeh = new Vehicle({ id: 'ego', x: egoStartX, y: wbY, theta: Math.PI, v: 6.5, isEgo: true });
    // Regular vehicle with isStalled=false and v=0
    const blocker = new Vehicle({ id: 'parked-normal', x: blkX, y: wbY, theta: Math.PI, v: 0, isStalled: false });

    let snap = null;
    for (let i = 0; i < 16; i++) {
      snap = perception.update(i * 0.1, 0.1, egoVeh, [blocker], [], DRIVER_PRESETS.balanced);
    }
    const seen = snap.vehicles.find((v) => v.id === 'parked-normal');
    assert.ok(seen, '感知应看到前方静止车辆');
    assert.ok(
      typeof seen.observedStationarySec === 'number' && seen.observedStationarySec >= 1.2,
      `感知结果应提供 observedStationarySec >= 1.2s，得到 ${seen.observedStationarySec}`
    );
    assert.equal(Boolean(seen.isStalled), false, '感知层不应向决策透传仿真器内部 isStalled 标记');

    // End-to-end borrow around a regular non-isStalled stationary car
    const world = new SimulationWorld({
      scenarioId: 'metropolis_ring',
      agentCount: 1,
      presetId: 'balanced',
      autoRotateGoal: false,
      seed: 2026,
    });
    world.stalledCars = [];
    world.setTrafficLightsEnabled(false);
    world.ego.x = egoStartX;
    world.ego.y = wbY;
    world.ego.theta = Math.PI;
    world.ego.v = 6.5;
    world.setGoal(Math.max(12, lane.x1 - 20.0), wbY, 5.2);

    const normalBlocker = makeAgent('agent-blk', blkX, wbY, Math.PI, 0, blkX, wbY, world.costmap, {
      isStalled: false,
      driverParams: { targetSpeed: 0.0 },
      planSlot: 1,
      seed: 55,
    });
    normalBlocker.planStep = () => ({ computeMs: 0, mode: '到达目标', phantomActive: false, borrowedLane: false, waitingRed: false });
    normalBlocker.currentCmd = { accel: -5, steerRate: 0 };
    world.trafficManager.agents = [normalBlocker];
    world.trafficManager.targetCount = 1;
    world.trafficManager.maintainRoster = () => {};

    let maxY = world.ego.y;
    for (let i = 0; i < 60 * 14; i++) {
      world.step();
      if (world.ego.y > maxY) maxY = world.ego.y;
      if (world.ego.x < blkX - 10.0) break;
    }
    assert.equal(world.stats.allAgentCollisions, 0, '绕行普通静止车必须零碰撞');
    assert.ok(maxY > lane.y1 + 0.5, `期望自主借用对向车道 (y > ${(lane.y1 + 0.5).toFixed(2)})，得到 maxY=${maxY.toFixed(2)}`);
    assert.ok(world.ego.x < blkX - 8.0, `期望完成绕行并驶过 x < ${(blkX - 8.0).toFixed(1)}，停在 x=${world.ego.x.toFixed(2)}`);
  });

  test('P1.4: 60Hz AEB 遵循感知遮挡边界与 <6m 近距盲区雷达', () => {
    const scenario = createScenario('blind_intersection');
    const costmap = new CostMap(scenario);
    const ego = makeAgent('ego', 45.0, 37.5, 0, 6.5, 106, 44.8, costmap, { isEgo: true, seed: 42 });

    // Hidden vehicle ~9.1m ahead-north behind NW building corner (no LOS, 6m < dist < 11.5m)
    const hiddenVeh = new Vehicle({ id: 'hidden-10m', x: 50.2, y: 30.0, theta: Math.PI * 0.5, v: 8.0 });
    ego.planStep(0, 0.066, costmap, [ego.vehicle, hiddenVeh], []);
    assert.equal(ego.lastPerception.visibleIds.has('hidden-10m'), false, '测试前置：hidden-10m 必须被建筑遮挡');

    const safeHidden = ego.applySafetyShield(1.5, [ego.vehicle, hiddenVeh], []);
    assert.ok(
      safeHidden >= 1.4,
      `遮挡且距离 > 6m 的不可见车不应触发 60Hz AEB 上帝视角急刹（expected >= 1.4, got ${safeHidden.toFixed(2)}）`
    );

    // Close-range vehicle 4.2m directly ahead (< 6.0m blind-spot radar)
    const closeVeh = new Vehicle({ id: 'close-4m', x: 49.2, y: 37.5, theta: 0, v: 0.0 });
    const safeClose = ego.applySafetyShield(1.5, [ego.vehicle, closeVeh], []);
    assert.ok(
      safeClose < -2.0,
      `距离 4.2m 的近距盲区障碍应触发 <6m 盲区雷达制动（expected < -2.0, got ${safeClose.toFixed(2)}）`
    );
  });

  test('P1.5: 统一 RULE_GEOMETRY 常量且 trafficRules 无模块级可变全局状态', () => {
    assert.ok(presets.RULE_GEOMETRY, 'src/core/presets.js 应导出 RULE_GEOMETRY');
    assert.equal(typeof presets.RULE_GEOMETRY.stopLineBuffer, 'number');
    assert.equal(typeof presets.RULE_GEOMETRY.blindSpotRadius, 'number');
    assert.equal(typeof presets.RULE_GEOMETRY.stationaryBlockSec, 'number');

    const src = readSrc('src/ai/trafficRules.js');
    const mutableGlobals = [
      'const _obsJClass',
      'const _egoLane',
      'const _obsLane',
      'const _obsGuideQ',
      'const _egoGuideQ',
      'const _predictedGuidePt',
    ];
    for (const decl of mutableGlobals) {
      assert.equal(
        src.includes(decl),
        false,
        `src/ai/trafficRules.js 不应再保留模块级可变共享对象: ${decl}`
      );
    }
  });
});

describe('Phase 2: 独立变道状态机与通用 N 车道抽象', () => {
  test('P2.1: CostMap 支持通用 N 车道（3 车道场景验证）', () => {
    const cm = createSyntheticThreeLaneCostMap();
    const out = {};
    // Eastbound (desiredSign = +1), halfWidth = 11.4, lane centers at +1.9, +5.7, +9.5
    const expectedCenters = [1.9, 5.7, 9.5];
    for (let idx = 0; idx < 3; idx++) {
      const y = 40 + expectedCenters[idx];
      cm.sampleLaneInfo(80, y, 0, out);
      assert.equal(out.onRoad, true);
      assert.equal(out.laneCount, 3, `应识别同向 3 车道，得到 ${out.laneCount}`);
      assert.ok(Math.abs(out.laneWidth - 3.8) < 0.05, `单车道宽应约 3.8m，得到 ${out.laneWidth}`);
      assert.equal(out.laneIndex, idx, `y=${y} 处 laneIndex 应为 ${idx}，得到 ${out.laneIndex}`);

      const soft = cm.sampleSoftCost(80, y, 0);
      assert.ok(soft < 1.5, `第 ${idx} 车道中心软代价应较低 (<1.5)，得到 ${soft.toFixed(2)}`);
    }
  });

  test('P2.2: LaneChangeManager 模块契约（状态流转、预打转向灯、迟滞承诺与 TTC 间隙校验）', async () => {
    const mod = await import('../src/ai/laneChange.js');
    assert.equal(typeof mod.LaneChangeManager, 'function', '应导出 LaneChangeManager 类');

    const cm = createSyntheticThreeLaneCostMap();
    const lc = new mod.LaneChangeManager();
    const ego = new Vehicle({ id: 'ego', x: 40, y: 49.5, theta: 0, v: 6.0 }); // outer lane idx=2
    const slowLead = {
      id: 'slow',
      x: 52,
      y: 49.5,
      theta: 0,
      v: 0.8,
      vx: 0.8,
      vy: 0,
      observedStationarySec: 0,
    };

    // Unsafe fast rear vehicle in middle lane (y=45.7, closing TTC ~1.5s) -> must reject
    const fastRear = {
      id: 'rear',
      x: 31,
      y: 45.7,
      theta: 0,
      v: 12.0,
      vx: 12.0,
      vy: 0,
      observedStationarySec: 0,
    };
    const dBlocked = lc.update(ego, cm, [slowLead, fastRear], {
      dt: 0.1,
      driverParams: DRIVER_PRESETS.balanced,
      patienceRelief: 0.8,
      targetLanePreference: 1,
    });
    assert.notEqual(dBlocked.state, 'COMMITTED', '目标车道后车 TTC 过短时不应进入 COMMITTED');

    // Clear target lane -> PREPARE (turn signal on!) -> COMMITTED (holdLaneWeight=0, allowLaneDeviation=true)
    const dPrep = lc.update(ego, cm, [slowLead], {
      dt: 0.1,
      driverParams: DRIVER_PRESETS.balanced,
      patienceRelief: 0.8,
      targetLanePreference: 1,
    });
    assert.ok(dPrep.state === 'PREPARE' || dPrep.state === 'COMMITTED');
    assert.equal(dPrep.desiredTurnSignal, -1, '向左变道准备/执行期间应提前亮左转向灯 (-1)');

    let dCommit = dPrep;
    for (let i = 0; i < 8 && dCommit.state !== 'COMMITTED'; i++) {
      dCommit = lc.update(ego, cm, [slowLead], {
        dt: 0.1,
        driverParams: DRIVER_PRESETS.balanced,
        patienceRelief: 0.8,
        targetLanePreference: 1,
      });
    }
    assert.equal(dCommit.state, 'COMMITTED', '目标车道清空后应进入 COMMITTED 状态');
    assert.equal(dCommit.holdLaneWeight, 0, 'COMMITTED 期间 holdLaneWeight 必须为 0');
    assert.equal(dCommit.allowLaneDeviation, true, 'COMMITTED 期间必须允许偏离原车道航向');

    // Hysteresis: mid-crossing boundary should remain COMMITTED to targetLaneIdx=1
    ego.y = 47.55;
    const dMid = lc.update(ego, cm, [slowLead], {
      dt: 0.1,
      driverParams: DRIVER_PRESETS.balanced,
      patienceRelief: 0.8,
    });
    assert.equal(dMid.state, 'COMMITTED', '跨越车道线中途不应抖动撤回');
    assert.equal(dMid.targetLaneIdx, 1, '中途应保持锁定目标车道 1');

    // Centered in target lane -> KEEP
    ego.y = 45.7;
    const dDone = lc.update(ego, cm, [], {
      dt: 0.1,
      driverParams: DRIVER_PRESETS.balanced,
      patienceRelief: 0,
    });
    assert.equal(dDone.state, 'KEEP', '抵达目标车道中心后应收敛回 KEEP');
  });

  test('P2.3: 4 车道低速慢车场景允许变道超车，不被 yieldSpeedNotLane 或 1e 航向锁压制', () => {
    const world = new SimulationWorld({
      scenarioId: 'metropolis_ring',
      agentCount: 1,
      presetId: 'balanced',
      autoRotateGoal: false,
      seed: 2026,
    });
    world.stalledCars = [];
    world.setTrafficLightsEnabled(false);
    const lane = (world.scenario.lanes || []).find(
      (l) => !l.level && l.isTwoWay && l.lanesPerDir >= 2 && Math.abs(l.dirY) < 1e-6 && l.dirX > 0 && Math.hypot(l.x2 - l.x1, l.y2 - l.y1) >= 80
    );
    assert.ok(lane, 'Expected a >=80m horizontal multi-lane L0 road in metropolis_ring');
    const halfRoad = lane.width * 0.5;
    const laneW = halfRoad / lane.lanesPerDir;
    const outerY = lane.y1 + halfRoad - laneW * 0.5;
    const innerY = lane.y1 + laneW * 0.5;
    const startX = lane.x1 + 12.0;
    const goalX = lane.x2 + 120.0;
    world.ego.x = startX;
    world.ego.y = outerY;
    world.ego.theta = 0;
    world.ego.v = 2.0;
    world.setGoal(goalX, innerY + laneW * 0.5, 5.2);

    const slowCar = makeAgent('agent-slow', startX + 14.0, outerY, 0, 0.8, goalX, outerY, world.costmap, {
      presetId: 'cautious',
      driverParams: { targetSpeed: 0.8 },
      planSlot: 1,
      seed: 55,
    });
    world.trafficManager.agents = [slowCar];
    world.trafficManager.targetCount = 1;
    world.trafficManager.maintainRoster = () => {};

    let sawLeftSignal = false;
    let minY = world.ego.y;
    let wrongFrames = 0;
    for (let i = 0; i < 60 * 14; i++) {
      world.step();
      if (world.ego.turnSignal === -1) sawLeftSignal = true;
      if (world.ego.y < minY) minY = world.ego.y;
      if (world.costmap.isWrongWay(world.ego.x, world.ego.y, world.ego.theta)) wrongFrames++;
      if (world.ego.x > slowCar.vehicle.x + 8.0) break;
    }

    assert.equal(world.stats.allAgentCollisions, 0, '4 车道超车必须零碰撞');
    assert.equal(wrongFrames, 0, '同向 4 车道超车绝不能进入对向逆行车道');
    assert.equal(sawLeftSignal, true, '变道超车前/中应亮起左转向灯');
    const adjLaneThreshold = outerY - laneW * 0.6;
    assert.ok(minY < adjLaneThreshold, `期望切入内侧同向车道 (y < ${adjLaneThreshold.toFixed(2)})，得到 minY=${minY.toFixed(2)}`);
    assert.ok(
      world.ego.x > slowCar.vehicle.x + 5.0,
      `期望成功超越慢车 (ego.x > slow.x + 5)，得到 ego=${world.ego.x.toFixed(1)}, slow=${slowCar.vehicle.x.toFixed(1)}`
    );
  });

  test('P2.4: DSF 并行邻车道横向包络平滑过渡（无 2 倍阶跃跳变）', () => {
    const ego = { x: 40, y: 40, theta: 0, v: 6.0, delta: 0 };
    let prevW = null;
    let maxJump = 0;
    for (let lat = 1.8; lat <= 2.8 + 1e-6; lat += 0.05) {
      const obs = [
        {
          id: 'par',
          x: 41.0,
          y: 40 + lat,
          theta: 0,
          v: 1.0,
          vx: 1.0,
          vy: 0,
          circleOffset: 1.15,
          circleRadius: 1.0,
          isPhantom: false,
        },
      ];
      const prep = preparePredictedObstacles(obs, 0, ego);
      const wLat = prep[0].wLat;
      if (prevW !== null) {
        const jump = Math.abs(wLat - prevW);
        if (jump > maxJump) maxJump = jump;
      }
      prevW = wLat;
    }
    assert.ok(
      maxJump < 0.15,
      `并行邻车道 wLat 过渡必须平滑无阶跃（0.05m 步长最大跳变应 < 0.15，得到 ${maxJump.toFixed(3)}）`
    );
  });
});

describe('Phase 3: 路口单一真相源与多层收敛', () => {
  test('P3.1: junctionGuides 纯几何无信号灯依赖、无 costmap._junctionResolver 单例挂载、支持通用 laneIndex', () => {
    const world = new SimulationWorld({ scenarioId: 'hierarchical_city', agentCount: 4, seed: 2026 });
    for (let i = 0; i < 20; i++) world.step();
    assert.ok(
      world.costmap._junctionResolver === null || world.costmap._junctionResolver === undefined,
      'CostMap 不应再挂载共享可变单例 _junctionResolver'
    );

    const src = readSrc('src/map/junctionGuides.js');
    assert.equal(src.includes('trafficLights'), false, 'junctionGuides.js 不应依赖 trafficLights');
    assert.equal(src.includes('signalized'), false, 'junctionGuides.js 不应再包含 signalized 特判参数');

    const j3 = {
      x: 100,
      y: 100,
      boxRadius: 15,
      legs: [
        { dirX: 1, dirY: 0, halfRoad: 11.4, lanesPerDir: 3, mouthDist: 13 },
        { dirX: -1, dirY: 0, halfRoad: 11.4, lanesPerDir: 3, mouthDist: 13 },
        { dirX: 0, dirY: 1, halfRoad: 11.4, lanesPerDir: 3, mouthDist: 13 },
        { dirX: 0, dirY: -1, halfRoad: 11.4, lanesPerDir: 3, mouthDist: 13 },
      ],
    };
    const gLeft = buildJunctionTurnGuide(j3, j3.legs[1], j3.legs[3], 0);
    const gRight = buildJunctionTurnGuide(j3, j3.legs[1], j3.legs[2], 2);
    const gStraight = buildJunctionTurnGuide(j3, j3.legs[1], j3.legs[0], 1);
    assert.equal(gLeft.preferredLaneIdx, 0, '左转 preferredLaneIdx 应为最内侧 0');
    assert.equal(gRight.preferredLaneIdx, 2, '3 车道右转 preferredLaneIdx 应为最外侧 2');
    assert.equal(gStraight.preferredLaneIdx, null, '直行 preferredLaneIdx 应为 null');
  });

  test('P3.2: TrafficLightManager.isPointAtGreenIntersection 支持斜交路口（无世界正交轴硬编码）', () => {
    const d = Math.SQRT1_2;
    const tlm = new TrafficLightManager({
      trafficLights: [
        {
          x: 100,
          y: 100,
          phaseOffset: 0, // at t=11.0 => ew='red', ns='green'
          approaches: [
            { x: 92, y: 92, nx: d, ny: d, halfWidth: 5.7, axis: 'ns' },
            { x: 108, y: 92, nx: -d, ny: d, halfWidth: 5.7, axis: 'ew' },
          ],
        },
      ],
    });
    const egoGreen = { x: 86, y: 86, theta: Math.PI / 4 };
    const egoRed = { x: 114, y: 86, theta: (3 * Math.PI) / 4 };
    assert.equal(
      tlm.isPointAtGreenIntersection(100, 100, egoGreen, 11.0),
      true,
      '45° 斜交绿灯来向应返回 true'
    );
    assert.equal(
      tlm.isPointAtGreenIntersection(100, 100, egoRed, 11.0),
      false,
      '斜交红灯方向应返回 false'
    );
  });

  test('P3.3: 通行权单一真相源（stopDirective 含世界坐标 stopPoint + DSF 消费 obstaclePriorities）', () => {
    const scenario = createScenario('hierarchical_city');
    const costmap = new CostMap(scenario);
    const j = scenario.junctions.find(
      (it) => !it.level && it.legs.length === 4 && it.legs.every((g) => g.lanesPerDir >= 2)
    );
    assert.ok(j, 'Expected a 4-way >=2-lane junction in hierarchical_city');
    const eastLegIdx = j.legs.findIndex((g) => g.dirX > 0.9);
    const westLegIdx = j.legs.findIndex((g) => g.dirX < -0.9);
    const northLegIdx = j.legs.findIndex((g) => g.dirY < -0.9);
    assert.ok(eastLegIdx >= 0 && westLegIdx >= 0 && northLegIdx >= 0);
    const hr = j.legs[westLegIdx].halfRoad;
    const laneW = hr / j.legs[westLegIdx].lanesPerDir;
    const innerOff = laneW * 0.5;

    const ego = new Vehicle({ id: 'ego', x: j.x - 20.0, y: j.y + innerOff, theta: 0, v: 6.0, isEgo: true });
    const oncoming = {
      id: 'onc-straight',
      x: j.x + 16.0,
      y: j.y - innerOff,
      theta: Math.PI,
      v: 7.5,
      vx: -7.5,
      vy: 0,
      circleOffset: 1.15,
      circleRadius: 1.0,
      observedStationarySec: 0,
      isPhantom: false,
      turnSignal: 0,
    };
    const guide = buildJunctionTurnGuide(j, j.legs[westLegIdx], j.legs[northLegIdx], 0);
    guide.inLegIdx = westLegIdx;
    guide.outLegIdx = northLegIdx;

    const ruleCtx = evaluateTrafficRules(ego, costmap, [oncoming], DRIVER_PRESETS.balanced, {
      turnGuide: guide,
      simTime: 2.0,
    });
    assert.ok(ruleCtx.stopDirective, 'ruleCtx 应输出统一 stopDirective');
    assert.equal(ruleCtx.stopDirective.active, true, '左转冲突时 stopDirective.active 应为 true');
    assert.ok(ruleCtx.stopDirective.stopPoint && Number.isFinite(ruleCtx.stopDirective.stopPoint.x));
    assert.ok(ruleCtx.stopDirective.stopDir && Number.isFinite(ruleCtx.stopDirective.stopDir.x));
    assert.ok(ruleCtx.obstaclePriorities, 'ruleCtx 应输出统一 obstaclePriorities');

    // Verify DSF consumes obstaclePriorities directly instead of re-deriving conflicting priority
    const customPriorities = new Map([['onc-straight', { priorityMul: 1.77, extraFront: 2.4, relation: 'yield' }]]);
    const prep = preparePredictedObstacles([oncoming], 0, ego, costmap, {
      obstaclePriorities: customPriorities,
    });
    assert.ok(
      Math.abs(prep[0].priorityMul - 1.77) < 1e-4,
      `DSF 应直接消费 ruleCtx.obstaclePriorities.priorityMul (expected 1.77, got ${prep[0].priorityMul})`
    );
  });

  test('P3.4: 60Hz applySafetyShield 按实时 stopPoint 更新剩余刹车距离，绿灯瞬间立刻释放', () => {
    const scenario = createScenario('hierarchical_city');
    const costmap = new CostMap(scenario);
    const tlm = new TrafficLightManager(scenario);
    const light = scenario.trafficLights.find((l) => l.ewLanesPerDir === 2 && l.nsLanesPerDir === 2);
    assert.ok(light, 'Expected a 2x2 signalized light in hierarchical_city');
    const eastApp = light.approaches.find((a) => a.axis === 'ew' && a.nx > 0.9);
    assert.ok(eastApp, 'Expected eastbound approach');
    const cycleSec = tlm.getLightState(light, 0).cycleSec;
    let simTimeRed = -1;
    let simTimeGreen = -1;
    for (let t = 0; t < cycleSec; t += 0.25) {
      const st = tlm.getLightState(light, t);
      if (simTimeRed < 0 && st.ewDir.straight === 'red') simTimeRed = t + 0.2;
      if (simTimeGreen < 0 && st.ewDir.straight === 'green') simTimeGreen = t + 0.2;
    }
    assert.ok(simTimeRed >= 0 && simTimeGreen >= 0);

    const stopX = eastApp.x - 1.6;
    const laneY = eastApp.y;
    const ego = makeAgent('ego', stopX - 4.0, laneY, 0, 5.0, light.x + 110, laneY, costmap, { isEgo: true, seed: 42 });

    // Inject stopDirective at stopX; moving ego closer must strictly increase required braking
    ego.lastRuleCtx = {
      stopDirective: {
        active: true,
        stopDist: 10.0, // stale 15Hz value should NOT override live stopPoint distance
        stopPoint: { x: stopX, y: laneY },
        stopDir: { x: 1, y: 0 },
        clearTime: 2.0,
        barrierGain: 460,
        reason: 'crossing',
      },
      egoApproachingJunction: true,
      hasYieldStop: true,
      yieldReason: 'crossing',
      yieldStopDist: 10.0,
    };
    const farBrake = ego.applySafetyShield(1.5, [ego.vehicle], [], null, { trafficLights: tlm, simTime: simTimeGreen });
    ego.vehicle.x = stopX - 1.4; // only 1.4m left to stopPoint
    const nearBrake = ego.applySafetyShield(1.5, [ego.vehicle], [], null, { trafficLights: tlm, simTime: simTimeGreen });
    assert.ok(
      nearBrake < farBrake - 1.0,
      `60Hz 护盾应按实时 stopPoint 距离加大刹车（far=${farBrake.toFixed(2)}, near=${nearBrake.toFixed(2)}）`
    );

    // Red-to-green release without calling planStep again
    ego.lastRuleCtx = null;
    ego.vehicle.x = eastApp.x - 4.6;
    ego.planStep(simTimeRed, 0.1, costmap, [ego.vehicle], [], { trafficLights: tlm });
    const redAccel = ego.applySafetyShield(1.5, [ego.vehicle], [], null, { trafficLights: tlm, simTime: simTimeRed });
    const greenAccel = ego.applySafetyShield(1.5, [ego.vehicle], [], null, { trafficLights: tlm, simTime: simTimeGreen });
    assert.ok(redAccel < -1.0, `红灯期间应制动，得到 ${redAccel.toFixed(2)}`);
    assert.ok(greenAccel >= 1.4, `红变绿瞬间 60Hz 护盾应立即释放制动，得到 ${greenAccel.toFixed(2)}`);
  });

  test('P3.5: 扩缩容 Worker 池在变道/路口状态活跃时保持逐帧轨迹完全一致', async () => {
    const workerSrc = readSrc('src/parallel/simWorker.js');
    for (const key of ['arbiterState', 'ruleRngState', 'laneChangerState', 'stationaryMemory']) {
      assert.equal(
        workerSrc.includes(key),
        true,
        `src/parallel/simWorker.js 必须序列化/恢复新增单车状态: ${key}`
      );
    }

    const opts = {
      scenarioId: 'hierarchical_city',
      agentCount: 8,
      workerCount: 2,
      useSharedBuffer: false,
      seed: 2026,
    };
    const world = await ParallelSimulationWorld.create(opts);
    const ref = await ParallelSimulationWorld.create(opts);
    try {
      const snap = (w) => w.getAllAgents().map(({ vehicle: v, planSlot }) => [v.id, planSlot, v.x, v.y, v.theta, v.v, v.delta]);
      for (let i = 0; i < 20; i++) {
        await Promise.all([world.step(), ref.step()]);
        assert.deepEqual(snap(world), snap(ref));
      }
      await world.setWorkerCount(4);
      for (let i = 0; i < 10; i++) {
        await Promise.all([world.step(), ref.step()]);
        assert.deepEqual(snap(world), snap(ref));
      }
      await world.setWorkerCount(1);
      for (let i = 0; i < 10; i++) {
        await Promise.all([world.step(), ref.step()]);
        assert.deepEqual(snap(world), snap(ref));
      }
    } finally {
      await Promise.allSettled([world.destroy(), ref.destroy()]);
    }
  });
});
