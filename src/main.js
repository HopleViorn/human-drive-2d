import { DRIVER_PRESETS, SLIDER_META, ROAD_CLASS, getRoadClassMeta, VEHICLE_TYPES, getVehicleType } from './core/presets.js';
import {
  SPEED_UNITS,
  loadSpeedUnit,
  saveSpeedUnit,
  normalizeSpeedUnit,
  cycleSpeedUnit,
  getSliderDisplaySpec,
  formatSpeed,
} from './core/units.js';
import { getScenarioMeta } from './map/scenarios.js';
import { SimulationWorld } from './sim/world.js';
import { MAX_MANUAL_WORKERS, ParallelSimulationWorld } from './parallel/parallelWorld.js';
import { getHardwareConcurrency } from './parallel/workerBridge.js';
import { SimulationRenderer } from './ui/renderer.js';

const canvas = document.getElementById('simCanvas');
const toastEl = document.getElementById('toast');
const hintEl = document.getElementById('canvasHint');
const descEl = document.getElementById('scenarioDesc');

const telMode = document.getElementById('telMode');
const telTarget = document.getElementById('telTarget');
const telVehicleType = document.getElementById('telVehicleType');
const telNegotiation = document.getElementById('telNegotiation');
const telLaneChip = document.getElementById('telLaneChip');
const telLane = document.getElementById('telLane');
const telRoadClass = document.getElementById('telRoadClass');
const telEngine = document.getElementById('telEngine');
const telAgents = document.getElementById('telAgents');
const telPeds = document.getElementById('telPeds');
const telSpeed = document.getElementById('telSpeed');
const telSpeedUnit = document.getElementById('telSpeedUnit');
const telSpeedChip = document.getElementById('telSpeedChip');
const btnSpeedUnit = document.getElementById('btnSpeedUnit');
const telSteer = document.getElementById('telSteer');
const telPlanMs = document.getElementById('telPlanMs');
const telCollisions = document.getElementById('telCollisions');
const telPedCol = document.getElementById('telPedCol');
const telWrongWay = document.getElementById('telWrongWay');
const telRedStops = document.getElementById('telRedStops');
const telGoals = document.getElementById('telGoals');
const chkTrafficLights = document.getElementById('chkTrafficLights');
const chkCongestionAware = document.getElementById('chkCongestionAware');
const tbtHud = document.getElementById('tbtHud');
const tbtIcon = document.getElementById('tbtIcon');
const tbtText = document.getElementById('tbtText');
const tbtMeta = document.getElementById('tbtMeta');
const tbtRerouteBadge = document.getElementById('tbtRerouteBadge');

const btnFullscreen = document.getElementById('btnFullscreen');
const btnCanvasFullscreen = document.getElementById('btnCanvasFullscreen');
const btnHudPlayPause = document.getElementById('btnHudPlayPause');
const btnZoomIn = document.getElementById('btnZoomIn');
const btnZoomOut = document.getElementById('btnZoomOut');
const btnZoomReset = document.getElementById('btnZoomReset');
const btnFollow = document.getElementById('btnFollow');
const btnFocusEgo = document.getElementById('btnFocusEgo');
const btnPlayPause = document.getElementById('btnPlayPause');
const btnReset = document.getElementById('btnReset');
const btnClearStalls = document.getElementById('btnClearStalls');

const scenarioTabsEl = document.getElementById('scenarioTabs');
const workerCountSelect = document.getElementById('workerCountSelect');
const workerCountStatus = document.getElementById('workerCountStatus');
const agentCountSlider = document.getElementById('agentCountSlider');
const agentCountVal = document.getElementById('agentCountVal');
const pedCountSlider = document.getElementById('pedCountSlider');
const pedCountVal = document.getElementById('pedCountVal');
const toolButtonsEl = document.getElementById('toolButtons');
const editLevelSelect = document.getElementById('editLevelSelect');
const layerTogglesEl = document.getElementById('layerToggles');
const presetButtonsEl = document.getElementById('presetButtons');
const presetNoteEl = document.getElementById('presetNote');
const slidersEl = document.getElementById('sliders');
const vehicleTypeTabsEl = document.getElementById('vehicleTypeTabs');
const vehicleTypeLegendEl = document.getElementById('vehicleTypeLegend');
const chkHeavyKeepRight = document.getElementById('chkHeavyKeepRight');

const VEHICLE_TYPE_SWATCH = {
  car: '#38bdf8',
  van: '#34d399',
  bus: '#f59e0b',
  articulated_bus: '#c084fc',
  semi_truck: '#fb7185',
};

let world = null;
const renderer = new SimulationRenderer(canvas);

let running = true;
let activeTool = 'goal';
let draggingStallId = null;
let dragMoved = false;
let toastTimer = null;
let loadingScenario = false;
let resizingWorkers = false;
let workerCountSetting = '';
const WORKER_COUNT_KEY = 'human-drive-2d.workerCount';
let stepping = false;
let speedUnit = loadSpeedUnit();
let egoVehicleType = 'car';
let heavyKeepRightEnabled = true;
const sliderInputs = new Map();
const sliderValues = new Map();
const sliderSpecs = new Map();

// Unified pointer state for tap vs drag-to-pan vs 2-finger pinch-to-zoom
const activePointers = new Map();
let panPointerId = null;
let panStartX = 0;
let panStartY = 0;
let panLastX = 0;
let panLastY = 0;
let panMoved = false;
let pinchedDuringGesture = false;
let pinchLastDist = 0;
let pinchLastMidX = 0;
let pinchLastMidY = 0;

const TOOL_HINTS = {
  goal: '点选道路设目标 · 拖动平移地图 · 滚轮/双指缩放',
  inspect: '点选车辆观察规划 · 拖动平移 · 滚轮/双指缩放',
  place: '点选道路放故障车 · 拖动平移 · 滚轮/双指缩放',
  drag: '拖动/点击障碍车 · 空白处拖动平移 · 滚轮/双指缩放',
};

function showToast(msg) {
  toastEl.textContent = msg;
  toastEl.classList.add('show');
  if (toastTimer) clearTimeout(toastTimer);
  toastTimer = setTimeout(() => {
    toastEl.classList.remove('show');
  }, 1900);
}

function syncWorkerCountUi(message) {
  const count = world.stats.workerCount;
  workerCountSelect.disabled = !count || loadingScenario || resizingWorkers;
  workerCountStatus.textContent = message || (count
    ? `当前：${count} 个 Worker · ${world.stats.useSharedBuffer ? '共享内存' : '消息传递'}`
    : '并行 Worker 不可用，正在使用单线程引擎');
}

workerCountSelect.addEventListener('change', async () => {
  if (!world?.setWorkerCount || loadingScenario || resizingWorkers) return;
  const selection = workerCountSelect.value;
  resizingWorkers = true;
  syncWorkerCountUi('正在调整 Worker 数量，仿真将从当前帧继续…');
  let message;
  try {
    await world.setWorkerCount(selection === '' ? null : Number(selection));
    workerCountSetting = selection;
    try {
      localStorage.setItem(WORKER_COUNT_KEY, selection);
    } catch {
      // The setting still applies when browser storage is unavailable.
    }
    updateTelemetry();
  } catch (err) {
    console.warn('Could not resize simulation worker pool:', err);
    workerCountSelect.value = workerCountSetting;
    message = `调整失败，仍使用 ${world.stats.workerCount} 个 Worker`;
  } finally {
    resizingWorkers = false;
    syncWorkerCountUi(message);
  }
});

function buildScenarioTabs() {
  const metas = getScenarioMeta();
  scenarioTabsEl.innerHTML = '';
  for (const m of metas) {
    const btn = document.createElement('button');
    btn.className = `seg-btn${m.id === world.scenarioId ? ' active' : ''}`;
    btn.dataset.scenario = m.id;
    btn.textContent = m.shortName;
    btn.title = m.name;
    btn.addEventListener('click', async () => {
      if (!world || loadingScenario || resizingWorkers) return;
      loadingScenario = true;
      syncWorkerCountUi();
      showToast(`正在并行加载：${m.name}…`);
      try {
        await world.loadScenario(m.id, world.seed);
        applyWorldRuntimeSettings();
        renderer.resetCamera(world);
        syncFollowUi();
        syncScenarioUi();
        showToast(`已切换：${m.name}（${world.stats.totalAgents} 辆 · ${world.stats.loadMs ? world.stats.loadMs.toFixed(0) + 'ms' : '就绪'}）`);
      } finally {
        loadingScenario = false;
        syncWorkerCountUi();
      }
    });
    scenarioTabsEl.appendChild(btn);
  }
}

function syncScenarioUi() {
  scenarioTabsEl.querySelectorAll('.seg-btn').forEach((btn) => {
    btn.classList.toggle('active', btn.dataset.scenario === world.scenarioId);
  });
  descEl.textContent = world.scenario.description;
  const maxC = world.scenario.maxAgentCount || 16;
  const curC = world.stats.totalAgents;
  agentCountSlider.max = String(maxC);
  agentCountSlider.value = String(curC);
  agentCountVal.textContent = String(curC);
  if (pedCountSlider && pedCountVal) {
    const maxP = world.scenario.maxPedestrianCount || 0;
    const curP = world.stats.totalPedestrians || 0;
    pedCountSlider.max = String(maxP);
    pedCountSlider.value = String(curP);
    pedCountSlider.disabled = maxP <= 0;
    pedCountVal.textContent = maxP <= 0 ? '0 (非城市)' : String(curP);
  }
  if (editLevelSelect) {
    const isMulti = (world.scenario.numLevels || 1) > 1;
    editLevelSelect.disabled = !isMulti;
    if (!isMulti) editLevelSelect.value = '0';
  }
}

function buildPresetButtons() {
  presetButtonsEl.innerHTML = '';
  for (const preset of Object.values(DRIVER_PRESETS)) {
    const btn = document.createElement('button');
    btn.className = `seg-btn${preset.id === world.presetId ? ' active' : ''}`;
    btn.dataset.preset = preset.id;
    btn.textContent = preset.label;
    btn.addEventListener('click', () => {
      world.applyPreset(preset.id);
      syncPresetUi();
      syncSlidersFromWorld();
      showToast(`主车性格：${preset.label}`);
    });
    presetButtonsEl.appendChild(btn);
  }
  syncPresetUi();
}

function syncPresetUi() {
  presetButtonsEl.querySelectorAll('.seg-btn').forEach((btn) => {
    btn.classList.toggle('active', btn.dataset.preset === world.presetId);
  });
  presetNoteEl.textContent = DRIVER_PRESETS[world.presetId].description;
}

function buildSliders() {
  slidersEl.innerHTML = '';
  sliderInputs.clear();
  sliderValues.clear();
  sliderSpecs.clear();
  for (const meta of SLIDER_META) {
    const item = document.createElement('div');
    item.className = 'slider-item';

    const head = document.createElement('div');
    head.className = 'slider-head';
    const label = document.createElement('span');
    label.textContent = meta.label;
    const valEl = document.createElement('b');
    head.appendChild(label);
    head.appendChild(valEl);

    const input = document.createElement('input');
    input.type = 'range';
    const spec = getSliderDisplaySpec(meta, speedUnit);
    sliderSpecs.set(meta.key, spec);
    input.min = String(spec.min);
    input.max = String(spec.max);
    input.step = String(spec.step);
    input.addEventListener('input', () => {
      const raw = Number(input.value);
      const activeSpec = sliderSpecs.get(meta.key) || getSliderDisplaySpec(meta, speedUnit);
      if (activeSpec.isSpeed) {
        const mps = activeSpec.fromDisplay(raw);
        world.setParam(meta.key, mps);
        valEl.textContent = activeSpec.formatDisplay(raw);
        return;
      }
      world.setParam(meta.key, raw);
      valEl.textContent = activeSpec.formatDisplay(raw);
      if (meta.key === 'ruleWeight') {
        world.setFleetLawfulness(raw);
      } else if (meta.key === 'svo') {
        world.setFleetSvo(raw);
      }
    });

    item.appendChild(head);
    item.appendChild(input);
    slidersEl.appendChild(item);
    sliderInputs.set(meta.key, input);
    sliderValues.set(meta.key, { el: valEl, meta, spec });
  }
  syncSlidersFromWorld();
}

function syncSlidersFromWorld() {
  for (const meta of SLIDER_META) {
    const v = world.driverParams[meta.key];
    const input = sliderInputs.get(meta.key);
    const info = sliderValues.get(meta.key);
    if (meta.valueKind === 'speed') {
      const spec = getSliderDisplaySpec(meta, speedUnit);
      sliderSpecs.set(meta.key, spec);
      if (info) info.spec = spec;
      if (input) {
        input.min = String(spec.min);
        input.max = String(spec.max);
        input.step = String(spec.step);
        input.value = String(spec.toDisplay(v));
        input.setAttribute('data-unit-id', speedUnit);
      }
      if (info) info.el.textContent = spec.formatInternal(v);
      continue;
    }
    if (input) input.value = String(v);
    if (info) info.el.textContent = `${Number(v).toFixed(meta.step < 0.1 ? 2 : 1)}${meta.unit}`;
  }
}

// ---- Speed unit switching ----

function syncSpeedUnitUi() {
  const info = SPEED_UNITS[speedUnit] || SPEED_UNITS.kmh;
  if (telSpeedUnit) telSpeedUnit.textContent = info.label;
  if (btnSpeedUnit) btnSpeedUnit.textContent = info.label;
  if (telSpeedChip) telSpeedChip.title = `点击切换速度单位（当前 ${info.label}：km/h · mph · m/s）`;
}

function applySpeedUnit(unit, { persist = true, notify = false } = {}) {
  const next = normalizeSpeedUnit(unit);
  speedUnit = next;
  if (persist) saveSpeedUnit(next);
  syncSpeedUnitUi();
  if (world && !loadingScenario) {
    syncSlidersFromWorld();
    updateTelemetry();
  }
  if (notify) showToast(`速度单位已切换为 ${SPEED_UNITS[speedUnit].label}`);
}

function toggleSpeedUnit() {
  applySpeedUnit(cycleSpeedUnit(speedUnit), { persist: true, notify: true });
}

if (btnSpeedUnit) btnSpeedUnit.addEventListener('click', toggleSpeedUnit);
if (telSpeedChip) {
  telSpeedChip.addEventListener('click', toggleSpeedUnit);
  telSpeedChip.addEventListener('keydown', (e) => {
    if (e.key === 'Enter' || e.key === ' ') {
      e.preventDefault();
      toggleSpeedUnit();
    }
  });
}

// ---- Ego vehicle type & heavy keep-right rule ----

function buildVehicleTypeUi() {
  const types = Object.values(VEHICLE_TYPES || {});
  if (vehicleTypeTabsEl) {
    vehicleTypeTabsEl.innerHTML = '';
    for (const vt of types) {
      const btn = document.createElement('button');
      btn.className = `seg-btn${vt.key === egoVehicleType ? ' active' : ''}`;
      btn.dataset.vehicleType = vt.key;
      btn.textContent = vt.label;
      btn.title = `${vt.label}（${vt.length.toFixed(1)}×${vt.width.toFixed(2)} m${vt.trailer ? ` + 挂车 ${vt.trailer.length.toFixed(1)} m` : ''}）`;
      btn.addEventListener('click', () => selectEgoVehicleType(vt.key, { notify: true }));
      vehicleTypeTabsEl.appendChild(btn);
    }
  }
  if (vehicleTypeLegendEl) {
    vehicleTypeLegendEl.innerHTML = '';
    for (const vt of types) {
      const span = document.createElement('span');
      const swatch = document.createElement('i');
      swatch.style.background = VEHICLE_TYPE_SWATCH[vt.key] || '#94a3b8';
      span.appendChild(swatch);
      span.appendChild(document.createTextNode(vt.trailer ? `${vt.label}（带挂）` : vt.label));
      vehicleTypeLegendEl.appendChild(span);
    }
  }
  syncVehicleTypeUi();
}

function syncVehicleTypeUi() {
  if (vehicleTypeTabsEl) {
    vehicleTypeTabsEl.querySelectorAll('.seg-btn').forEach((btn) => {
      btn.classList.toggle('active', btn.dataset.vehicleType === egoVehicleType);
    });
  }
  if (chkHeavyKeepRight) chkHeavyKeepRight.checked = Boolean(heavyKeepRightEnabled);
}

function applyWorldRuntimeSettings() {
  if (!world) return;
  if (typeof world.setEgoVehicleType === 'function') {
    world.setEgoVehicleType(egoVehicleType);
  } else {
    world.egoVehicleType = egoVehicleType;
  }
  if (typeof world.setHeavyKeepRightEnabled === 'function') {
    world.setHeavyKeepRightEnabled(heavyKeepRightEnabled);
  } else {
    world.heavyKeepRightEnabled = Boolean(heavyKeepRightEnabled);
  }
}

function selectEgoVehicleType(key, { notify = false } = {}) {
  const vt = getVehicleType ? getVehicleType(key) : null;
  const resolvedKey = vt ? vt.key : key;
  egoVehicleType = resolvedKey;
  applyWorldRuntimeSettings();
  syncVehicleTypeUi();
  if (world) updateTelemetry();
  if (notify) showToast(`主车车型已切换为 ${vt ? vt.label : resolvedKey}`);
}

if (chkHeavyKeepRight) {
  chkHeavyKeepRight.addEventListener('change', () => {
    heavyKeepRightEnabled = chkHeavyKeepRight.checked;
    applyWorldRuntimeSettings();
    showToast(heavyKeepRightEnabled ? '已开启大车靠右行驶规则' : '已关闭大车靠右行驶（大型车自由选道）');
  });
}

agentCountSlider.addEventListener('input', async () => {
  if (!world || loadingScenario) return;
  const target = Number(agentCountSlider.value);
  agentCountVal.textContent = String(target);
  const actual = await world.setAgentCount(target);
  showToast(`已调整目标车数：${target}（当前在场 ${actual} 辆）`);
});

if (pedCountSlider) {
  pedCountSlider.addEventListener('input', () => {
    if (!world || loadingScenario || pedCountSlider.disabled) return;
    const target = Number(pedCountSlider.value);
    const actual = world.setPedestrianCount ? world.setPedestrianCount(target) : 0;
    pedCountVal.textContent = String(actual);
    showToast(`已调整行人数量：${actual} 人`);
  });
}

toolButtonsEl.querySelectorAll('.seg-btn').forEach((btn) => {
  btn.addEventListener('click', () => {
    activeTool = btn.dataset.tool;
    toolButtonsEl.querySelectorAll('.seg-btn').forEach((b) => {
      b.classList.toggle('active', b === btn);
    });
    hintEl.textContent = TOOL_HINTS[activeTool];
    draggingStallId = null;
  });
});

layerTogglesEl.querySelectorAll('input[data-layer]').forEach((chk) => {
  chk.addEventListener('change', () => {
    renderer.layers[chk.dataset.layer] = chk.checked;
    if (chk.dataset.layer === 'roadHierarchy') {
      renderer.cachedCamKey = '';
    }
  });
});

if (chkTrafficLights) {
  chkTrafficLights.addEventListener('change', () => {
    world.setTrafficLightsEnabled(chkTrafficLights.checked);
    showToast(chkTrafficLights.checked ? '已开启主干道红绿灯绿波控流' : '已关闭红绿灯（全图自由博弈）');
  });
}

if (chkCongestionAware) {
  chkCongestionAware.addEventListener('change', () => {
    world?.setCongestionAware?.(chkCongestionAware.checked);
    showToast(chkCongestionAware.checked ? '已开启实时拥堵避让重规划' : '已关闭拥堵避让（静态最短时间）');
  });
}

function syncFollowUi() {
  if (btnFollow) btnFollow.classList.toggle('active', renderer.followInspected);
}

function syncPlayPauseUi() {
  const txt = running ? '暂停' : '继续';
  btnPlayPause.textContent = txt;
  if (btnHudPlayPause) btnHudPlayPause.textContent = txt;
}

function syncFullscreenUi(isFs) {
  const txt = isFs ? '退出全屏' : '全屏';
  if (btnFullscreen) btnFullscreen.textContent = txt;
  if (btnCanvasFullscreen) btnCanvasFullscreen.textContent = isFs ? '退出' : '全屏';
}

function setFullscreen(next) {
  document.body.classList.toggle('is-fullscreen', next);
  syncFullscreenUi(next);
  if (next) {
    if (!document.fullscreenElement && document.documentElement.requestFullscreen) {
      document.documentElement.requestFullscreen().catch(() => {});
    }
  } else if (document.fullscreenElement && document.exitFullscreen) {
    document.exitFullscreen().catch(() => {});
  }
  requestAnimationFrame(() => renderer.resize(world));
}

function toggleFullscreen() {
  setFullscreen(!document.body.classList.contains('is-fullscreen'));
}

if (btnFullscreen) btnFullscreen.addEventListener('click', toggleFullscreen);
if (btnCanvasFullscreen) btnCanvasFullscreen.addEventListener('click', toggleFullscreen);

document.addEventListener('fullscreenchange', () => {
  if (!document.fullscreenElement && document.body.classList.contains('is-fullscreen')) {
    // Allow CSS fullscreen to remain clean unless user exited browser fullscreen explicitly
    document.body.classList.remove('is-fullscreen');
    syncFullscreenUi(false);
    requestAnimationFrame(() => renderer.resize(world));
  }
});

window.addEventListener('keydown', (e) => {
  if (e.key === 'Escape' && document.body.classList.contains('is-fullscreen')) {
    setFullscreen(false);
  }
});

if (btnZoomIn) {
  btnZoomIn.addEventListener('click', () => {
    const rect = canvas.getBoundingClientRect();
    renderer.zoomAtScreen(1.35, rect.width * 0.5, rect.height * 0.5);
  });
}

if (btnZoomOut) {
  btnZoomOut.addEventListener('click', () => {
    const rect = canvas.getBoundingClientRect();
    renderer.zoomAtScreen(1 / 1.35, rect.width * 0.5, rect.height * 0.5);
  });
}

if (btnZoomReset) {
  btnZoomReset.addEventListener('click', () => {
    renderer.resetCamera(world);
    syncFollowUi();
    showToast('已重置地图视角 (1:1)');
  });
}

if (btnFollow) {
  btnFollow.addEventListener('click', () => {
    renderer.followInspected = !renderer.followInspected;
    if (renderer.followInspected && renderer.zoom < 1.8) {
      const rect = canvas.getBoundingClientRect();
      renderer.zoomAtScreen(2.2 / renderer.zoom, rect.width * 0.5, rect.height * 0.5);
      renderer.followInspected = true;
    }
    syncFollowUi();
    showToast(renderer.followInspected ? '已开启跟随观察车辆' : '已取消跟随');
  });
}

btnFocusEgo.addEventListener('click', () => {
  world.setInspectedAgent('ego');
  showToast('已切换观察视角至主车');
});

const toggleRun = () => {
  running = !running;
  syncPlayPauseUi();
  showToast(running ? '继续仿真' : '已暂停');
};
btnPlayPause.addEventListener('click', toggleRun);
if (btnHudPlayPause) btnHudPlayPause.addEventListener('click', toggleRun);

btnReset.addEventListener('click', async () => {
  if (!world || loadingScenario || resizingWorkers) return;
  loadingScenario = true;
  syncWorkerCountUi();
  showToast('正在重置场景…');
  try {
    await world.loadScenario(world.scenarioId, world.seed, Number(agentCountSlider.value));
    applyWorldRuntimeSettings();
    renderer.resetCamera(world);
    syncFollowUi();
    syncScenarioUi();
    showToast('已重置当前场景');
  } finally {
    loadingScenario = false;
    syncWorkerCountUi();
  }
});

btnClearStalls.addEventListener('click', () => {
  if (!world) return;
  const n = world.clearStalledCars ? world.clearStalledCars() : world.stalledCars.length;
  if (!world.clearStalledCars) world.stalledCars = [];
  showToast(n > 0 ? `已清除 ${n} 辆障碍车` : '当前没有障碍车');
});

function resolveClickLevel(wx, wy) {
  if ((world.scenario.numLevels || 1) <= 1) return 0;
  const sel = editLevelSelect ? editLevelSelect.value : 'auto';
  if (sel === '0') return 0;
  if (sel === '1') return 1;
  if (world.costmap.isWalkableWorld(wx, wy, 1)) return 1;
  return 0;
}

async function handleTapAction(clientX, clientY) {
  if (!world || loadingScenario) return;
  const p = renderer.screenToWorld(clientX, clientY);
  if (p.x < 0 || p.y < 0 || p.x > world.costmap.worldWidth || p.y > world.costmap.worldHeight) return;

  if (activeTool === 'goal') {
    const lv = resolveClickLevel(p.x, p.y);
    const ok = await world.setGoal(p.x, p.y, world.scenario.networkNodes?.length ? 5.5 : 4.5, lv);
    showToast(ok ? `已更新目标 (L${lv}) 并规划导航路径` : `此处为障碍/非道路 (L${lv})`);
    return;
  }

  if (activeTool === 'inspect') {
    const agent = world.findAnyAgentAt(p.x, p.y, 6.0);
    if (agent) {
      world.setInspectedAgent(agent.vehicle.id);
      let vtLabel = '';
      if (getVehicleType) {
        const vKey = agent.vehicle.vehicleType || agent.vehicle.vehicleParams?.key || agent.vehicle.vehicleTypeId;
        const vt = getVehicleType(vKey === undefined || vKey === null ? 'car' : vKey);
        if (vt) vtLabel = ` · ${vt.label}`;
      }
      const label = agent.isEgo ? `主车${vtLabel}` : `${agent.vehicle.id} (${DRIVER_PRESETS[agent.presetId].label})${vtLabel}`;
      showToast(`正在观察：${label}`);
    } else {
      showToast('未点中车辆，请点击任意行驶中的车辆');
    }
    return;
  }

  if (activeTool === 'place') {
    const lv = resolveClickLevel(p.x, p.y);
    const car = world.addStalledCar(p.x, p.y, world.ego.theta, lv);
    showToast(car ? `已放置障碍故障车 (L${lv})` : '无法在此放置（离自车过近或非道路）');
    return;
  }

  if (activeTool === 'drag') {
    const hit = world.findStalledCarAt(p.x, p.y, 4.5);
    if (hit) {
      world.removeStalledCar(hit.id);
      showToast('已移除选中的障碍车');
    } else {
      showToast('未选中障碍车，请先在「放置障碍车」模式添加');
    }
  }
}

function handlePointerDown(e) {
  activePointers.set(e.pointerId, { x: e.clientX, y: e.clientY });
  canvas.setPointerCapture(e.pointerId);

  if (activePointers.size === 2) {
    pinchedDuringGesture = true;
    draggingStallId = null;
    panPointerId = null;
    canvas.classList.remove('is-panning');
    const pts = Array.from(activePointers.values());
    pinchLastDist = Math.hypot(pts[1].x - pts[0].x, pts[1].y - pts[0].y);
    pinchLastMidX = (pts[0].x + pts[1].x) * 0.5;
    pinchLastMidY = (pts[0].y + pts[1].y) * 0.5;
    return;
  }

  if (activePointers.size === 1) {
    pinchedDuringGesture = false;
    panMoved = false;
    panStartX = e.clientX;
    panStartY = e.clientY;
    panLastX = e.clientX;
    panLastY = e.clientY;

    if (activeTool === 'drag') {
      const p = renderer.screenToWorld(e.clientX, e.clientY);
      const hit = world.findStalledCarAt(p.x, p.y, 4.5);
      if (hit) {
        draggingStallId = hit.id;
        dragMoved = false;
        panPointerId = null;
        return;
      }
    }
    panPointerId = e.pointerId;
  }
}

function handlePointerMove(e) {
  if (!activePointers.has(e.pointerId)) return;
  activePointers.set(e.pointerId, { x: e.clientX, y: e.clientY });

  if (activePointers.size === 2) {
    const pts = Array.from(activePointers.values());
    const dist = Math.hypot(pts[1].x - pts[0].x, pts[1].y - pts[0].y);
    const midX = (pts[0].x + pts[1].x) * 0.5;
    const midY = (pts[0].y + pts[1].y) * 0.5;
    const rect = canvas.getBoundingClientRect();
    if (pinchLastDist > 8 && dist > 8) {
      renderer.panByScreen(midX - pinchLastMidX, midY - pinchLastMidY);
      renderer.zoomAtScreen(dist / pinchLastDist, midX - rect.left, midY - rect.top);
      syncFollowUi();
    }
    pinchLastDist = dist;
    pinchLastMidX = midX;
    pinchLastMidY = midY;
    return;
  }

  if (draggingStallId) {
    const p = renderer.screenToWorld(e.clientX, e.clientY);
    dragMoved = true;
    world.moveStalledCar(draggingStallId, p.x, p.y);
    return;
  }

  if (panPointerId === e.pointerId) {
    if (!panMoved && Math.hypot(e.clientX - panStartX, e.clientY - panStartY) >= 6) {
      panMoved = true;
      canvas.classList.add('is-panning');
    }
    if (panMoved) {
      renderer.panByScreen(e.clientX - panLastX, e.clientY - panLastY);
      syncFollowUi();
    }
    panLastX = e.clientX;
    panLastY = e.clientY;
  }
}

function handlePointerUp(e) {
  const wasPanId = panPointerId === e.pointerId;
  activePointers.delete(e.pointerId);
  if (canvas.hasPointerCapture(e.pointerId)) {
    canvas.releasePointerCapture(e.pointerId);
  }

  if (activePointers.size < 2) {
    pinchLastDist = 0;
  }

  if (draggingStallId) {
    const id = draggingStallId;
    draggingStallId = null;
    if (!dragMoved && !pinchedDuringGesture) {
      world.removeStalledCar(id);
      showToast('已移除选中的障碍车');
    }
    return;
  }

  if (wasPanId) {
    panPointerId = null;
    canvas.classList.remove('is-panning');
    if (!panMoved && !pinchedDuringGesture) {
      handleTapAction(e.clientX, e.clientY);
    }
  }
}

canvas.addEventListener('pointerdown', handlePointerDown);
canvas.addEventListener('pointermove', handlePointerMove);
canvas.addEventListener('pointerup', handlePointerUp);
canvas.addEventListener('pointercancel', handlePointerUp);

canvas.addEventListener(
  'wheel',
  (e) => {
    e.preventDefault();
    const rect = canvas.getBoundingClientRect();
    const factor = e.deltaY < 0 ? 1.18 : 1 / 1.18;
    renderer.zoomAtScreen(factor, e.clientX - rect.left, e.clientY - rect.top);
  },
  { passive: false }
);

canvas.addEventListener('dblclick', () => {
  renderer.resetCamera(world);
  syncFollowUi();
  showToast('已重置地图视角 (1:1)');
});

window.addEventListener('resize', () => {
  renderer.resize(world);
});

function updateTelemetry() {
  const s = world.stats;
  const inspected = world.getInspectedAgent();

  telMode.textContent = inspected.mode;
  telMode.className = 'chip mode';
  if (inspected.mode === '紧急避障' || inspected.mode === '红灯等待' || inspected.mode === '红灯排队') telMode.classList.add('danger');
  else if (
    inspected.mode === '盲区减速' ||
    inspected.mode === '借道绕行' ||
    inspected.mode === '礼让博弈' ||
    inspected.mode === '对向礼让' ||
    inspected.mode === '借道等待' ||
    inspected.mode === '环岛让行' ||
    inspected.mode === '转弯让直' ||
    inspected.mode === '让速等待' ||
    inspected.mode === '礼让行人' ||
    inspected.mode === '礼让并线' ||
    inspected.mode === '排队等待' ||
    inspected.mode === '变道加塞' ||
    inspected.mode === '匝道汇入' ||
    inspected.mode === '主路让行'
  ) telMode.classList.add('warn');
  else if (inspected.mode === '到达目标') telMode.classList.add('ok');

  telTarget.textContent = inspected.isEgo ? '主车' : inspected.vehicle.id;
  if (telVehicleType) {
    const vKey = inspected.vehicle.vehicleType || inspected.vehicle.vehicleParams?.key || inspected.vehicle.vehicleTypeId;
    const vt = getVehicleType ? getVehicleType(vKey === undefined || vKey === null ? 'car' : vKey) : null;
    const targetTag = inspected.isEgo ? '主车' : inspected.vehicle.id;
    telVehicleType.textContent = `${targetTag} · ${vt ? vt.label : '小轿车'}`;
  }
  if (telNegotiation) {
    const inter = inspected.lastInteractions || [];
    if (inter.length === 0) {
      telNegotiation.textContent = '无';
      telNegotiation.title = '';
    } else {
      const p = inter[0];
      const pid = p.id === 'ego' ? '主车' : p.id;
      const extra = inter.length > 1 ? ` (+${inter.length - 1})` : '';
      telNegotiation.textContent = `${p.label} · ${pid}${extra}`;
      const svoVal = inspected.driverParams?.svo;
      const lines = inter.map((it) => {
        const tid = it.id === 'ego' ? '主车' : it.id;
        const sc = it.socialCost > 0.5 ? ` SVO代价 ${it.socialCost.toFixed(0)}` : '';
        return `${it.label} · ${tid} (×${(it.priorityMul || 1).toFixed(2)}${sc})`;
      });
      if (Number.isFinite(svoVal)) lines.push(`观察车 SVO: ${svoVal.toFixed(2)}`);
      telNegotiation.title = lines.join('\n');
    }
  }
  if (telLane) {
    const LANE_TURN_MAP = {
      L: '左',
      S: '直',
      R: '右',
      LS: '左直',
      SR: '直右',
      LR: '左右',
      LSR: '全向',
    };
    const TURN_TYPE_MAP = {
      left: '左转',
      right: '右转',
      straight: '直行',
      uturn: '掉头',
    };
    const REASON_MAP = {
      keep: '保持',
      blockage: '绕障',
      junction_cut_in: '加塞',
      junction_turn: '转向选道',
      lane_balance: '选空道',
      overtake: '超车',
      heavy_keep_right: '大车靠右',
    };
    const ls = inspected.lastLaneSummary || (inspected.getLaneSummary ? inspected.getLaneSummary(world.costmap) : null);
    if (telLaneChip) telLaneChip.classList.remove('warn');
    if (!ls || (!ls.onRoad && !ls.inBox)) {
      telLane.textContent = '--';
      if (telLaneChip) telLaneChip.title = '';
    } else if (ls.inBox) {
      const tt = ls.turnType ? TURN_TYPE_MAP[ls.turnType] || '' : '';
      telLane.textContent = tt ? `路口内·${tt}` : '路口内';
      if (telLaneChip) telLaneChip.title = `位于路口内部${tt ? ` (${tt})` : ''}`;
    } else {
      const lc = ls.laneCount || 1;
      const cur1 = ls.currentLane + 1;
      const tgt1 = ls.targetLane + 1;
      const curTurnCode = ls.laneTurns && ls.laneTurns[ls.currentLane] ? ls.laneTurns[ls.currentLane] : '';
      const tgtTurnCode = ls.laneTurns && ls.laneTurns[ls.targetLane] ? ls.laneTurns[ls.targetLane] : '';
      const curTurnLabel = LANE_TURN_MAP[curTurnCode] || '';
      const tgtTurnLabel = LANE_TURN_MAP[tgtTurnCode] || '';
      if (ls.targetLane !== ls.currentLane && ls.targetLane >= 0) {
        telLane.textContent = `${cur1}→${tgt1}/${lc}道${tgtTurnLabel ? `(${tgtTurnLabel})` : ''}`;
      } else {
        telLane.textContent = `${cur1}/${lc}道${curTurnLabel ? `(${curTurnLabel})` : ''}`;
      }
      if (telLaneChip) {
        if (ls.inWrongLane) telLaneChip.classList.add('warn');
        const tip = [
          `当前车道: ${cur1}/${lc}${curTurnLabel ? ` (${curTurnLabel})` : ''}`,
          `目标车道: ${tgt1}/${lc}${tgtTurnLabel ? ` (${tgtTurnLabel})` : ''}`,
        ];
        if (ls.allowedLanes && ls.allowedLanes.length > 0) {
          tip.push(`允许车道: ${ls.allowedLanes.map((idx) => idx + 1).join(', ')}/${lc}`);
        }
        const reasonText = REASON_MAP[ls.reason] || ls.reason || '保持';
        tip.push(`变道状态: ${ls.state || 'KEEP'} · ${reasonText}`);
        if (ls.inWrongLane) tip.push('状态: 当前不在目标转向允许车道');
        telLaneChip.title = tip.join('\n');
      }
    }
  }
  if (telRoadClass) {
    const lv = inspected.vehicle.level || 0;
    const z = inspected.vehicle.z !== undefined ? inspected.vehicle.z : lv;
    const cls =
      inspected.roadClass !== undefined && inspected.roadClass > 0
        ? inspected.roadClass
        : world.costmap.sampleRoadClass(inspected.vehicle.x, inspected.vehicle.y, lv);
    const meta = getRoadClassMeta(cls);
    const lvTag = (world.scenario.numLevels || 1) > 1 ? `L${lv} ` : '';
    const rampArrow = cls === ROAD_CLASS.RAMP && z > 0.08 && z < 0.92 ? ` (${z.toFixed(1)})` : '';
    const unitInfo = SPEED_UNITS[speedUnit] || SPEED_UNITS.kmh;
    const limit = world.costmap.getEffectiveSpeedLimit(inspected.vehicle.x, inspected.vehicle.y, lv);
    const limitTag = limit > 0
      ? ` · ${formatSpeed(limit, speedUnit, speedUnit === 'ms' ? 1 : 0)} ${unitInfo.label}`
      : '';
    telRoadClass.textContent = `${lvTag}${meta ? meta.label : '路口'}${rampArrow}${limitTag}`;
  }
  if (telEngine) {
    const label = s.engineLabel || '1T';
    const stepMs = s.lastStepWallMs !== undefined ? s.lastStepWallMs : s.framePlanMs;
    telEngine.textContent = `${label} ${stepMs.toFixed(1)}ms`;
  }
  telAgents.textContent = String(s.totalAgents);
  if (telPeds) telPeds.textContent = String(s.totalPedestrians || 0);
  const unitInfo = SPEED_UNITS[speedUnit] || SPEED_UNITS.kmh;
  if (telSpeedUnit) telSpeedUnit.textContent = unitInfo.label;
  telSpeed.textContent = formatSpeed(inspected.vehicle.v, speedUnit);
  telSteer.textContent = `${((inspected.vehicle.delta * 180) / Math.PI).toFixed(1)}°`;
  telPlanMs.textContent = inspected.lastPlanMs.toFixed(2);
  telCollisions.textContent = `${s.collisions}/${s.allAgentCollisions}`;
  if (telPedCol) telPedCol.textContent = String(s.pedestrianCollisions || 0);
  if (telWrongWay) telWrongWay.textContent = `${s.fleetWrongWayPct.toFixed(1)}%`;
  if (telRedStops) telRedStops.textContent = String(s.redLightStops);
  telGoals.textContent = `${s.goalsReached + s.npcTripsCompleted}`;

  if (tbtHud && tbtIcon && tbtText && tbtMeta && tbtRerouteBadge) {
    const summary = inspected.navSummary
      || (inspected.getNavSummary
        ? inspected.getNavSummary(world.trafficState?.edgeTravelTime, world.edgeSpeedRatio, world.simTime)
        : null);
    const isActive = Boolean(summary && summary.active && renderer.layers.tbtRoute);
    tbtHud.classList.toggle('is-hidden', !isActive);
    if (isActive) {
      const TURN_ICONS = {
        left: '↰',
        right: '↱',
        uturn: '↶',
        ramp_enter: '↗',
        ramp_exit: '↘',
        roundabout_enter: '↻',
        roundabout_exit: '↷',
        arrive: '◎',
      };
      const nm = summary.nextManeuver;
      const turnType = nm ? nm.turnType : 'straight';
      tbtIcon.textContent = TURN_ICONS[turnType] || '↑';
      if (nm) {
        if (turnType === 'arrive') {
          tbtText.textContent = nm.label || '到达目标';
        } else {
          const distM = Math.max(0, Math.round(nm.distM ?? 0));
          tbtText.textContent = `前方 ${distM}m ${nm.label || '直行'}`;
        }
      } else {
        tbtText.textContent = '沿当前道路行驶';
      }
      const eta = Math.max(0, Math.round(summary.etaSec ?? 0));
      const rem = Math.max(0, Math.round(summary.remainingDist ?? 0));
      tbtMeta.textContent = `ETA ${eta}s · ${rem}m`;

      if (summary.rerouteHighlight) {
        const saved = Math.round(summary.lastSavedSec ?? 0);
        tbtRerouteBadge.textContent = saved > 0 ? `已避堵 -${saved}s` : '已避堵';
        tbtRerouteBadge.classList.remove('is-hidden', 'is-warn');
      } else if (summary.offCorridor) {
        tbtRerouteBadge.textContent = '偏离走廊';
        tbtRerouteBadge.classList.remove('is-hidden');
        tbtRerouteBadge.classList.add('is-warn');
      } else {
        tbtRerouteBadge.classList.add('is-hidden');
        tbtRerouteBadge.classList.remove('is-warn');
      }
    }
  }
}

let simAccum = 0;
let lastFrameTime = performance.now();
let telAccum = 0;

function pumpSimulation(frameDt) {
  if (!running || !world || loadingScenario || resizingWorkers || stepping) return;
  simAccum += frameDt;
  if (simAccum < world.fixedDt) return;
  stepping = true;
  (async () => {
    try {
      let steps = 0;
      const stepDt = world.fixedDt;
      while (running && !loadingScenario && !resizingWorkers && simAccum >= stepDt && steps < 2) {
        await world.step();
        simAccum -= stepDt;
        steps++;
      }
      if (simAccum > stepDt * 3) simAccum = stepDt;
    } catch (err) {
      console.error('Simulation step error:', err);
    } finally {
      stepping = false;
    }
  })();
}

function loop(now) {
  const frameDt = Math.min((now - lastFrameTime) / 1000, 0.06);
  lastFrameTime = now;

  if (world) {
    pumpSimulation(frameDt);
    renderer.render(world);

    telAccum += frameDt;
    if (telAccum >= 0.08) {
      telAccum = 0;
      updateTelemetry();
    }
  }

  requestAnimationFrame(loop);
}

async function initApp() {
  const maxWorkers = Math.min(MAX_MANUAL_WORKERS, await getHardwareConcurrency());
  for (let i = 1; i <= maxWorkers; i++) {
    const option = document.createElement('option');
    option.value = String(i);
    option.textContent = `${i} 个 Worker`;
    workerCountSelect.appendChild(option);
  }
  try {
    const stored = localStorage.getItem(WORKER_COUNT_KEY);
    if (Array.from(workerCountSelect.options).some((option) => option.value === stored)) workerCountSetting = stored;
  } catch {
    // Default to automatic selection when browser storage is unavailable.
  }

  const options = {
    scenarioId: 'metropolis_ring',
    presetId: 'balanced',
    autoRotateGoal: true,
    seed: 2026,
    egoVehicleType,
    heavyKeepRightEnabled,
  };
  if (workerCountSetting) {
    try {
      world = await ParallelSimulationWorld.create({ ...options, workerCount: Number(workerCountSetting) });
    } catch (err) {
      console.warn('Saved worker count unavailable, retrying with automatic selection:', err);
      workerCountSetting = '';
    }
  }
  if (!world) {
    try {
      world = await ParallelSimulationWorld.create(options);
    } catch (err) {
      console.warn('Parallel worker engine unavailable, falling back to single-thread SimulationWorld:', err);
      world = new SimulationWorld(options);
    }
  }
  workerCountSelect.value = workerCountSetting;
  syncWorkerCountUi();
  applyWorldRuntimeSettings();

  buildScenarioTabs();
  syncScenarioUi();
  buildPresetButtons();
  buildVehicleTypeUi();
  applySpeedUnit(speedUnit, { persist: false });
  buildSliders();
  renderer.resize(world);
  updateTelemetry();
  lastFrameTime = performance.now();
  requestAnimationFrame(loop);
  if (world.stats.engineLabel) {
    const modeNote = world.stats.useSharedBuffer ? '零拷贝 SAB' : 'postMessage 兼容';
    showToast(`已启动 ${world.stats.workerCount} 线程 (${modeNote})`);
  }
}

initApp();
