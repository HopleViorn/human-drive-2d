import { SimulationWorld } from '../src/sim/world.js';
import { JunctionFlowMonitor } from '../src/sim/junctionMetrics.js';

const BENCHMARKS = [
  { scenarioId: 'five_way', agentCount: 6, maxSec: 40, label: 'five_way (6)' },
  { scenarioId: 'stalled_overtake', agentCount: 3, maxSec: 40, label: 'stalled_overtake (3)' },
  { scenarioId: 'blind_intersection', agentCount: 4, maxSec: 40, label: 'blind_inter (4)' },
  { scenarioId: 'plaza_chaos', agentCount: 4, maxSec: 40, label: 'plaza_chaos (4)' },
  { scenarioId: 'urban_grid', agentCount: 16, maxSec: 80, label: 'urban_grid (16)', lightsOn: true },
  { scenarioId: 'urban_grid', agentCount: 24, maxSec: 35, label: 'urban_grid (24)', scaleTest: true, lightsOn: true },
  { scenarioId: 'urban_grid', agentCount: 24, maxSec: 45, label: 'urban_grid (24,NL)', scaleTest: true, lightsOn: false },
];

const results = [];
let allPassed = true;

for (const cfg of BENCHMARKS) {
  const world = new SimulationWorld({
    scenarioId: cfg.scenarioId,
    presetId: 'balanced',
    agentCount: cfg.agentCount,
    autoRotateGoal: false,
    seed: 2026,
  });

  const lightsOn = cfg.lightsOn !== false;
  world.setTrafficLightsEnabled(lightsOn);
  const jMonitor =
    cfg.scenarioId === 'urban_grid'
      ? new JunctionFlowMonitor(world.scenario, { lightsEnabled: lightsOn })
      : null;
  const dMonitor = world.createLaneDisciplineMonitor();
  const sMonitor = world.createStuckMonitor({ stuckThresholdSec: 10.0 });

  const steps = Math.round(cfg.maxSec * 60);
  for (let i = 0; i < steps; i++) {
    world.step();
    if (i % 6 === 5) {
      dMonitor.sample(world.getAllAgents(), 0.1, world.simTime);
    }
    if (i % 12 === 11) {
      sMonitor.sample(world.getAllAgents(), 0.2, world.simTime);
    }
    if (jMonitor && i % 15 === 0) {
      jMonitor.sample(world.getAllAgents(), 0.25, lightsOn);
    }
    if (!cfg.scaleTest && world.stats.goalReached && i > 60) {
      if (cfg.scenarioId === 'urban_grid' && (world.stats.npcTripsCompleted < 4 || world.stats.redLightStops < 2) && i < steps - 1) {
        continue;
      }
      break;
    }
  }

  const jSummary = jMonitor ? jMonitor.getSummary({ jamThresholdSec: 7.0 }) : null;
  const dSummary = dMonitor.getSummary();
  const sSummary = sMonitor.getSummary({ stuckThresholdSec: 10.0 });
  const s = world.stats;
  const checks = {
    egoNoCollision: s.collisions === 0,
    fastPlan: s.avgPlanMs < (cfg.scaleTest ? 3.0 : 2.5),
  };

  if (cfg.scaleTest) {
    checks.fastFrame = s.framePlanMs < 10.0;
    checks.activeAgents = s.totalAgents >= 20;
    if (lightsOn) checks.redLightStops = s.redLightStops >= 2;
    checks.lawfulness = s.fleetWrongWayPct < 15.0;
  } else {
    checks.reachedGoal = s.goalReached;
    if (cfg.scenarioId === 'stalled_overtake') {
      checks.laneBorrow = s.laneBorrowDetected;
    }
    if (cfg.scenarioId === 'blind_intersection') {
      checks.cornerSlowdown = s.minCornerSpeed < world.driverParams.targetSpeed * 0.78;
    }
    if (cfg.scenarioId === 'urban_grid') {
      checks.activeAgents = s.totalAgents >= 14;
      checks.npcCirculation = s.npcTripsCompleted >= 4;
      checks.fastFrame = s.framePlanMs < 6.0;
      checks.fleetSafety = s.allAgentCollisions <= 1;
      if (lightsOn) checks.redLightStops = s.redLightStops >= 2;
      checks.lawfulness = s.fleetWrongWayPct < 12.0;
    }
  }
  if (jSummary) {
    checks.junctionFlow = jSummary.deadlockedCount === 0 && jSummary.worstJamStreakSec < 7.0;
  }
  if (cfg.scenarioId === 'urban_grid') {
    checks.laneDiscipline = dSummary.weavingPerAgentMin <= 1.5 && dSummary.wrongTurnLanePct <= 15.0;
  }
  checks.noStuck =
    cfg.scenarioId === 'five_way'
      ? sSummary.activeStuckAtEnd === 0 && sSummary.worstStuckSec < 20.0
      : sSummary.stuckVehicleCount === 0;

  const passed = Object.values(checks).every(Boolean);
  if (!passed) allPassed = false;

  results.push({
    label: cfg.label,
    passed,
    timeSec: Number(s.elapsedSec.toFixed(1)),
    agents: s.totalAgents,
    egoCol: s.collisions,
    allCol: s.allAgentCollisions,
    goal: s.goalReached,
    trips: s.npcTripsCompleted,
    wrongPct: Number(s.fleetWrongWayPct.toFixed(1)),
    redStops: s.redLightStops,
    avgMs: Number(s.avgPlanMs.toFixed(2)),
    frameMs: Number(s.framePlanMs.toFixed(2)),
    borrow: s.laneBorrowDetected,
    cornerV: Number.isFinite(s.minCornerSpeed) ? Number(s.minCornerSpeed.toFixed(2)) : null,
    jamS: jSummary ? Number(jSummary.worstJamStreakSec.toFixed(1)) : null,
    jDead: jSummary ? jSummary.deadlockedCount : null,
    weave: dSummary.weavingEvents,
    solidX: dSummary.solidWhiteCrossings,
    gore: dSummary.goreZoneIntrusions,
    wrongLn: dSummary.wrongTurnLaneEntries,
    stuck: sSummary.stuckVehicleCount,
    maxStK: Number(sSummary.worstStuckSec.toFixed(1)),
    checks,
  });
}

console.log('\n=== HumanDrive 2D Orderly Urban Traffic Verification ===');
console.log(
  'Scenario'.padEnd(22),
  'Pass'.padEnd(6),
  'Time'.padEnd(7),
  'Cars'.padEnd(5),
  'EgoC'.padEnd(5),
  'AllC'.padEnd(5),
  'Goal'.padEnd(6),
  'Trips'.padEnd(6),
  'Wrong%'.padEnd(7),
  'RedSt'.padEnd(6),
  'AvgMs'.padEnd(7),
  'FrmMs'.padEnd(7),
  'JamS'.padEnd(6),
  'JDead'.padEnd(6),
  'Weave'.padEnd(6),
  'SolidX'.padEnd(7),
  'Gore'.padEnd(5),
  'WrongLn'.padEnd(8),
  'Stuck'.padEnd(6),
  'MaxStK'.padEnd(7),
  'Borrow'.padEnd(7),
  'CrnrV'
);
for (const r of results) {
  console.log(
    r.label.padEnd(22),
    (r.passed ? 'OK' : 'FAIL').padEnd(6),
    `${r.timeSec}s`.padEnd(7),
    String(r.agents).padEnd(5),
    String(r.egoCol).padEnd(5),
    String(r.allCol).padEnd(5),
    String(r.goal).padEnd(6),
    String(r.trips).padEnd(6),
    `${r.wrongPct}%`.padEnd(7),
    String(r.redStops).padEnd(6),
    String(r.avgMs).padEnd(7),
    String(r.frameMs).padEnd(7),
    (r.jamS === null ? '-' : `${r.jamS}s`).padEnd(6),
    (r.jDead === null ? '-' : String(r.jDead)).padEnd(6),
    String(r.weave).padEnd(6),
    String(r.solidX).padEnd(7),
    String(r.gore).padEnd(5),
    String(r.wrongLn).padEnd(8),
    String(r.stuck).padEnd(6),
    `${r.maxStK}s`.padEnd(7),
    String(r.borrow).padEnd(7),
    r.cornerV === null ? '-' : String(r.cornerV)
  );
}
console.log('');

if (!allPassed) {
  console.error('Verification FAILED:', JSON.stringify(results.filter((r) => !r.passed), null, 2));
  process.exit(1);
}
console.log('All orderly urban traffic benchmarks passed!');
