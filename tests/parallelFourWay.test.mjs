import test from 'node:test';
import assert from 'node:assert/strict';

import { createScenario } from '../src/map/scenarios.js';
import { addSignalsToAllFourWayJunctions } from './junctionTestHelper.mjs';
import { heavyTestOptions } from './testConfig.mjs';
import { RING_AGENT_COUNT, RING_PEDESTRIAN_COUNT, runRingTraffic } from './ringTrafficHelper.mjs';

test(`metropolis_ring (${RING_AGENT_COUNT} cars + ${RING_PEDESTRIAN_COUNT} peds) drains green queues at signalized four-way junctions`, heavyTestOptions(), async () => {
  const scenario = createScenario('metropolis_ring');
  addSignalsToAllFourWayJunctions(scenario);
  const fourWayJunctions = scenario.junctions.filter((junction) => (junction.level || 0) === 0 && junction.legs.length === 4);
  assert.ok(fourWayJunctions.length > 0);
  for (const j of fourWayJunctions) {
    assert.ok(scenario.trafficLights.some((light) => (light.level || 0) === 0 && Math.hypot(light.x - j.x, light.y - j.y) <= 3),
      `Expected a signal at (${j.x}, ${j.y})`);
  }

  // Observe two full 26 s protected-turn cycles. Ring traffic is spread over both levels and trips are longer.
  const { summary, completedTrips, stuckSummary } = await runRingTraffic(scenario, 52);
  console.log('[Ring240-4Way]', JSON.stringify({
    queuedGreenPhases: summary.queuedGreenPhases,
    greenStoppedPct: Number(summary.greenStoppedPct.toFixed(1)),
    maxSingleGreenFrontStallSec: summary.maxSingleGreenFrontStallSec,
    maxCumulativeGreenFrontStallSec: summary.maxCumulativeGreenFrontStallSec,
    stalledGreenPct: Number(summary.stalledGreenPct.toFixed(1)),
    avgPerQueuedGreen: Number(summary.avgPerQueuedGreen.toFixed(2)),
    totalThroughput: summary.totalThroughput,
    completedTrips,
    stuckCount: stuckSummary.stuckVehicleCount,
    hardStuckCount: stuckSummary.hardStuckCount,
    recoveryCount: stuckSummary.recoveryCount,
    recoveryEvents: stuckSummary.recoveryEvents,
  }));
  assert.ok(summary.queuedGreenPhases >= 20, `Expected at least 20 queued green phases, got ${summary.queuedGreenPhases}`);
  assert.ok(summary.greenApproachSamples > 0 && summary.greenStoppedPct < 30, `Expected less than 30% stopped on green, got ${summary.greenStoppedPct.toFixed(1)}%`);
  assert.ok(summary.maxSingleGreenFrontStallSec <= 4.75, `Expected front-row waits of at most 4.75 s, got ${summary.maxSingleGreenFrontStallSec} s`);
  assert.ok(summary.maxCumulativeGreenFrontStallSec < 6.5, `Expected cumulative front-row waits below 6.5 s, got ${summary.maxCumulativeGreenFrontStallSec} s`);
  assert.ok(summary.stalledGreenPct < 5, `Expected less than 5% stalled green phases, got ${summary.stalledGreenPct.toFixed(1)}%`);
  assert.ok(summary.avgPerQueuedGreen >= 1.4, `Expected at least 1.4 exits per queued green, got ${summary.avgPerQueuedGreen.toFixed(2)}`);
  assert.ok(summary.totalThroughput >= 200, `Expected at least 200 junction exits, got ${summary.totalThroughput}`);
  assert.ok(completedTrips >= 4, `Expected at least 4 completed trips, got ${completedTrips}`);
});
