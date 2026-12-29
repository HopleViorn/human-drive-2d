import assert from 'node:assert/strict';

import { ParallelSimulationWorld } from '../src/parallel/parallelWorld.js';
import {
  PED_STATE_SIDEWALK,
  PED_STATE_WAIT,
  PED_STATE_CROSSING,
} from '../src/parallel/protocol.js';
import { JunctionFlowMonitor } from '../src/sim/junctionMetrics.js';
import { StuckVehicleMonitor } from '../src/sim/stuckMetrics.js';
import { RedLightQueueMonitor } from './redLightQueueMonitor.mjs';

export const RING_AGENT_COUNT = 240;
export const RING_PEDESTRIAN_COUNT = 80;

function assertEntitiesValid(world, modeLabel) {
  const { worldWidth, worldHeight, numLevels, crosswalks } = world.scenario;
  const agents = world.getAllAgents();
  assert.ok(
    agents.length >= 180 && agents.length <= RING_AGENT_COUNT,
    `Expected 180..${RING_AGENT_COUNT} agents (${modeLabel}), got ${agents.length}`
  );
  for (const a of agents) {
    const v = a.vehicle;
    assert.ok(
      Number.isFinite(v.x) && Number.isFinite(v.y) && Number.isFinite(v.theta) &&
        Number.isFinite(v.v) && Number.isFinite(v.delta) && Number.isFinite(v.level),
      `Invalid vehicle state for ${v.id} (${modeLabel})`
    );
    assert.ok(
      v.level >= 0 && v.level < Math.max(1, numLevels) &&
        v.x >= 0 && v.x <= worldWidth && v.y >= 0 && v.y <= worldHeight,
      `Out-of-range vehicle state for ${v.id} (${modeLabel}): level=${v.level}, x=${v.x}, y=${v.y}`
    );
  }
  const pedestrians = world.pedestrians;
  assert.equal(pedestrians.length, RING_PEDESTRIAN_COUNT, `Expected ${RING_PEDESTRIAN_COUNT} pedestrians (${modeLabel})`);
  const validPedStates = [PED_STATE_SIDEWALK, PED_STATE_WAIT, PED_STATE_CROSSING];
  for (const p of pedestrians) {
    assert.ok(
      Number.isFinite(p.x) && Number.isFinite(p.y) && Number.isFinite(p.vx) && Number.isFinite(p.vy),
      `Invalid pedestrian state for ${p.id} (${modeLabel})`
    );
    assert.ok(
      validPedStates.includes(p.state) &&
        p.activeCrosswalkId >= -1 && p.activeCrosswalkId < crosswalks.length &&
        p.x >= 0 && p.x <= worldWidth && p.y >= 0 && p.y <= worldHeight,
      `Out-of-range pedestrian state for ${p.id} (${modeLabel}): state=${p.state}, cw=${p.activeCrosswalkId}, x=${p.x}, y=${p.y}`
    );
  }
}

export async function runRingTraffic(scenario, durationSec, opts = {}) {
  const auditRedLightUntilSec = opts.auditRedLightUntilSec || 0;
  const auditEntityBoundsAtSec = opts.auditEntityBoundsAtSec || 0;
  const world = await ParallelSimulationWorld.create({
    scenario,
    agentCount: RING_AGENT_COUNT,
    pedestrianCount: RING_PEDESTRIAN_COUNT,
    workerCount: 4,
    useSharedBuffer: true,
    seed: 2026,
    exportAllPlans: false,
    exportInspectedOverlay: false,
  });
  try {
    const initialCount = world.getAllAgents().length;
    assert.ok(initialCount >= 100 && initialCount <= RING_AGENT_COUNT, `Expected initial spawns between 100 and ${RING_AGENT_COUNT}, got ${initialCount}`);
    assert.equal(world.pedestrians.length, RING_PEDESTRIAN_COUNT);
    assert.equal(world.stats.totalAgents, initialCount, 'Expected stats.totalAgents === initialCount');
    assert.equal(world.stats.totalPedestrians, RING_PEDESTRIAN_COUNT, 'Expected stats.totalPedestrians === 80');
    world.setTrafficLightsEnabled(true);
    const monitor = new JunctionFlowMonitor(world.scenario);
    const stuckMonitor = new StuckVehicleMonitor(world.scenario, world.costmap, { stuckThresholdSec: 12.0 });
    const redMonitor = auditRedLightUntilSec > 0
      ? new RedLightQueueMonitor(world.scenario, world.trafficLights, world.costmap)
      : null;
    const redLimitStep = auditRedLightUntilSec * 60;
    const boundsStep = auditEntityBoundsAtSec > 0 ? auditEntityBoundsAtSec * 60 - 1 : -1;
    let redLightAudit = null;

    for (let step = 0; step < durationSec * 60; step++) {
      await world.step();
      if (step % 15 === 0) {
        monitor.sample(world.getAllAgents(), 0.25, true, world.simTime, world.trafficLights);
      }
      if (step % 12 === 11) {
        stuckMonitor.sample(world.getAllAgents(), 0.2, world.simTime);
      }
      if (redMonitor && step < redLimitStep && step % 15 === 14) {
        redMonitor.sample(world.getAllAgents(), 0.25, world.simTime);
        if (step === redLimitStep - 1) {
          const agentsAtRedEnd = world.getAllAgents();
          redLightAudit = {
            active: agentsAtRedEnd.length,
            frontRedCount: agentsAtRedEnd.filter((a) => a.waitingAtRedLight).length,
            queuedRedCount: agentsAtRedEnd.filter((a) => a.queuedBehindRedLight).length,
            prolongedGaps: redMonitor.prolongedGaps.length,
            gapDetails: redMonitor.prolongedGaps.slice(0, 6),
            collisions: world.stats.allAgentCollisions,
          };
        }
      }
      if (step === boundsStep) {
        assertEntitiesValid(world, `SAB@${auditEntityBoundsAtSec}s`);
        assert.equal(world.stats.pedestrianCollisions, 0, `Expected 0 pedestrian collisions at ${auditEntityBoundsAtSec}s`);
      }
    }

    if (auditEntityBoundsAtSec > 0) {
      assertEntitiesValid(world, `SAB@${durationSec}s`);
    }

    const summary = monitor.getSummary({ jamThresholdSec: 7.5 });
    const stuckSummary = stuckMonitor.getSummary({ stuckThresholdSec: 12.0 });
    const active = world.getAllAgents();
    const l0Count = active.filter(({ vehicle }) => vehicle.level === 0).length;
    const l1Count = active.filter(({ vehicle }) => vehicle.level === 1).length;
    assert.ok(active.length >= 200, `Expected at least 200 active vehicles after ${durationSec}s, got ${active.length}`);
    assert.ok(l0Count >= 40, `Ground-level traffic must remain active (L0 >= 40), got ${l0Count}`);
    assert.ok(l1Count >= 20, `Elevated ring traffic must remain active (L1 >= 20), got ${l1Count}`);
    assert.equal(world.stats.pedestrianCollisions, 0);
    assert.ok(world.stats.allAgentCollisions <= 6, `Expected at most 6 vehicle collisions, got ${world.stats.allAgentCollisions}`);
    assert.ok(world.stats.fleetWrongWayPct < 2.5, `Expected less than 2.5% wrong-way travel, got ${world.stats.fleetWrongWayPct.toFixed(2)}%`);
    const deadlocks = summary.junctions.filter((junction) => junction.deadlocked);
    assert.equal(deadlocks.length, 0, `Expected no deadlocked junctions, got ${JSON.stringify(deadlocks)}`);
    return {
      summary,
      stuckSummary,
      redLightAudit,
      completedTrips: world.stats.npcTripsCompleted,
      activeCount: active.length,
      initialCount,
      l0Count,
      l1Count,
      collisions: world.stats.allAgentCollisions,
      pedCollisions: world.stats.pedestrianCollisions,
      wrongWayPct: world.stats.fleetWrongWayPct,
      deadlocks: deadlocks.length,
    };
  } finally {
    await world.destroy();
  }
}
