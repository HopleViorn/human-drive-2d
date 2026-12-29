import fs from 'fs';
import { performance } from 'perf_hooks';
import { SimulationWorld } from '../src/sim/world.js';
import { ParallelSimulationWorld } from '../src/parallel/parallelWorld.js';
import { getDefaultWorkerCount } from '../src/parallel/workerBridge.js';

const SCENARIO = process.env.SCENARIO || 'metropolis_ring';
const AGENT_COUNT = Number(process.env.AGENTS || 240);
const WARMUP_STEPS = 25;
const MAX_WARMUP_STEPS = 360;
const BENCH_STEPS = 60;

function readCpuFreqs() {
  const parts = [];
  for (const p of ['policy0', 'policy4', 'policy6']) {
    try {
      const cur = Number(fs.readFileSync(`/sys/devices/system/cpu/cpufreq/${p}/scaling_cur_freq`, 'utf8').trim());
      const max = Number(fs.readFileSync(`/sys/devices/system/cpu/cpufreq/${p}/scaling_max_freq`, 'utf8').trim());
      parts.push(`${p}=${(cur / 1e6).toFixed(2)}/${(max / 1e6).toFixed(2)}GHz`);
    } catch {
      // ignore on non-Linux/non-sysfs hosts
    }
  }
  return parts.length > 0 ? parts.join(' ') : 'unavailable';
}

async function runSingleThread(label = '1T (sync)') {
  const t0 = performance.now();
  const world = new SimulationWorld({
    scenarioId: SCENARIO,
    presetId: 'balanced',
    agentCount: AGENT_COUNT,
    seed: 2026,
  });
  const loadMs = performance.now() - t0;

  for (let i = 0; i < MAX_WARMUP_STEPS; i++) {
    world.step();
    if (i + 1 >= WARMUP_STEPS && world.stats.totalAgents >= AGENT_COUNT) break;
  }
  const c0 = process.cpuUsage();
  const b0 = performance.now();
  for (let i = 0; i < BENCH_STEPS; i++) world.step();
  const dt = performance.now() - b0;
  const c = process.cpuUsage(c0);
  const stepWallMs = dt / BENCH_STEPS;
  const procCores = ((c.user + c.system) / 1000) / dt;

  return {
    label,
    loadMs,
    stepWallMs,
    fps: 1000 / stepWallMs,
    procCores,
    avgPlanMs: world.stats.avgPlanMs,
    wMin: stepWallMs,
    wMax: stepWallMs,
    agents: world.stats.totalAgents,
    col: world.stats.allAgentCollisions,
    wrongPct: world.stats.fleetWrongWayPct,
  };
}

async function runParallel(workerCount, useSharedBuffer, label) {
  const t0 = performance.now();
  const world = await ParallelSimulationWorld.create({
    scenarioId: SCENARIO,
    presetId: 'balanced',
    agentCount: AGENT_COUNT,
    workerCount,
    useSharedBuffer,
    exportAllPlans: false,
    exportInspectedOverlay: false,
    seed: 2026,
  });
  const loadMs = performance.now() - t0;

  try {
    for (let i = 0; i < MAX_WARMUP_STEPS; i++) {
      await world.step();
      if (i + 1 >= WARMUP_STEPS && world.stats.totalAgents >= AGENT_COUNT) break;
    }
    let wMinSum = 0;
    let wMaxSum = 0;
    const c0 = process.cpuUsage();
    const b0 = performance.now();
    for (let i = 0; i < BENCH_STEPS; i++) {
      await world.step();
      wMinSum += world.stats.workerMinMs;
      wMaxSum += world.stats.workerMaxMs;
    }
    const dt = performance.now() - b0;
    const c = process.cpuUsage(c0);
    const stepWallMs = dt / BENCH_STEPS;
    const procCores = ((c.user + c.system) / 1000) / dt;
    return {
      label,
      loadMs,
      stepWallMs,
      fps: 1000 / stepWallMs,
      procCores,
      avgPlanMs: world.stats.avgPlanMs,
      wMin: wMinSum / BENCH_STEPS,
      wMax: wMaxSum / BENCH_STEPS,
      agents: world.stats.totalAgents,
      col: world.stats.allAgentCollisions,
      wrongPct: world.stats.fleetWrongWayPct,
    };
  } finally {
    await world.destroy();
  }
}

const autoW = await getDefaultWorkerCount(true);
console.log(`\n=== HumanDrive 2D Parallel Scaling Benchmark (${SCENARIO}, ${AGENT_COUNT} agents, ${BENCH_STEPS} steps) ===`);
console.log(`CPU freqs (start): ${readCpuFreqs()}`);

const rows = [];
const baseStart = await runSingleThread('1T (sync-start)');
rows.push(baseStart);
for (const w of [1, 2, 4]) {
  rows.push(await runParallel(w, true, `${w}T SAB`));
}
if (![1, 2, 4].includes(autoW)) {
  rows.push(await runParallel(autoW, true, `${autoW}T SAB (auto)`));
}
rows.push(await runParallel(2, false, '2T Msg'));
const baseEnd = await runSingleThread('1T (sync-end)');
rows.push(baseEnd);

console.log(`CPU freqs (end)  : ${readCpuFreqs()}\n`);

const baseStep = (baseStart.stepWallMs + baseEnd.stepWallMs) * 0.5;
const baseLoad = (baseStart.loadMs + baseEnd.loadMs) * 0.5;

console.log(
  'Engine'.padEnd(16),
  'LoadMs'.padEnd(8),
  'LoadSpd'.padEnd(8),
  'StepMs'.padEnd(8),
  'Speedup'.padEnd(8),
  'Cores'.padEnd(7),
  'Eff%'.padEnd(6),
  'SimFPS'.padEnd(7),
  'PlanMs'.padEnd(7),
  'WMin/WMax'.padEnd(12),
  'Cars'.padEnd(5),
  'Col'.padEnd(4),
  'Wrong%'
);
for (const r of rows) {
  const spd = baseStep / r.stepWallMs;
  const eff = r.procCores > 0.05 ? (spd / r.procCores) * 100 : 0;
  console.log(
    r.label.padEnd(16),
    r.loadMs.toFixed(0).padEnd(8),
    `${(baseLoad / r.loadMs).toFixed(2)}x`.padEnd(8),
    r.stepWallMs.toFixed(2).padEnd(8),
    `${spd.toFixed(2)}x`.padEnd(8),
    `${r.procCores.toFixed(2)}x`.padEnd(7),
    `${eff.toFixed(0)}%`.padEnd(6),
    r.fps.toFixed(1).padEnd(7),
    r.avgPlanMs.toFixed(2).padEnd(7),
    `${r.wMin.toFixed(1)}/${r.wMax.toFixed(1)}`.padEnd(12),
    String(r.agents).padEnd(5),
    String(r.col).padEnd(4),
    `${r.wrongPct.toFixed(1)}%`
  );
}
console.log('');
