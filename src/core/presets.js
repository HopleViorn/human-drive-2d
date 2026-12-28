export const VEHICLE_PARAMS = Object.freeze({
  length: 4.4,
  width: 1.9,
  wheelbase: 2.7,
  maxSteer: 0.62,
  maxSteerRate: 1.15,
  maxAccel: 3.4,
  maxBrake: -7.5,
  maxSpeed: 18.0,
  maxReverseSpeed: -2.8,
  accelLagTau: 0.14,
  steerLagTau: 0.1,
  circleOffset: 1.15,
  circleRadius: 1.0,
});

export const RULE_GEOMETRY = Object.freeze({
  stopLineBuffer: 2.2,
  blindSpotRadius: 6.0,
  stationaryBlockSec: 1.2,
  stationarySpeedThresh: 0.25,
  stationaryMoveThresh: 0.35,
  pedRadius: 0.32,
  pedCrosswalkBuffer: 2.6,
  pedYieldMaxDecel: 2.6,
  elevationSep: 0.5,
});

export const ROAD_CLASS = Object.freeze({
  NONE: 0,
  LOCAL: 1,       // 社区支路
  COLLECTOR: 2,   // 次干道
  ARTERIAL: 3,    // 主干道
  EXPRESSWAY: 4,  // 快速路 / 高架主线
  RAMP: 5,        // 立交匝道
});

export const ROAD_CLASS_META = Object.freeze({
  [ROAD_CLASS.LOCAL]:      { id: 1, key: 'local',      label: '支路',     speedLimit: 5.4,  flowCostFactor: 1.38, priority: 1, lanePriority: 1, color: '#94a3b8' },
  [ROAD_CLASS.COLLECTOR]:  { id: 2, key: 'collector',  label: '次干道',   speedLimit: 7.6,  flowCostFactor: 1.00, priority: 2, lanePriority: 2, color: '#cbd5e1' },
  [ROAD_CLASS.ARTERIAL]:   { id: 3, key: 'arterial',   label: '主干道',   speedLimit: 9.4,  flowCostFactor: 0.85, priority: 3, lanePriority: 3, color: '#fbbf24' },
  [ROAD_CLASS.EXPRESSWAY]: { id: 4, key: 'expressway', label: '快速路',   speedLimit: 13.2, flowCostFactor: 0.62, priority: 4, lanePriority: 4, color: '#38bdf8' },
  [ROAD_CLASS.RAMP]:       { id: 5, key: 'ramp',       label: '立交匝道', speedLimit: 7.4,  flowCostFactor: 0.92, priority: 0, lanePriority: 0, color: '#818cf8' },
});

export function getRoadClassMeta(cls) {
  return ROAD_CLASS_META[cls] || null;
}

export const DRIVER_PRESETS = Object.freeze({
  cautious: {
    id: 'cautious',
    label: '谨慎新手',
    description: '车速平稳、安全裕度大、遇到盲区早早收油观察',
    targetSpeed: 6.8,
    reactionDelay: 0.34,
    safetyScale: 1.32,
    comfortWeight: 1.45,
    ruleWeight: 1.45,
    phantomWeight: 1.35,
    patienceSec: 3.4,
    noiseLevel: 0.24,
    maxLatAccel: 2.6,
  },
  balanced: {
    id: 'balanced',
    label: '稳健老司机',
    description: '丝滑控速与曲率预判，该让则让、遇堵果断借道',
    targetSpeed: 8.2,
    reactionDelay: 0.2,
    safetyScale: 1.12,
    comfortWeight: 1.0,
    ruleWeight: 1.15,
    phantomWeight: 1.0,
    patienceSec: 2.2,
    noiseLevel: 0.14,
    maxLatAccel: 3.4,
  },
  aggressive: {
    id: 'aggressive',
    label: '果断通勤派',
    description: '反应快、节奏紧凑，借道超车和路口通过更积极',
    targetSpeed: 9.6,
    reactionDelay: 0.12,
    safetyScale: 0.94,
    comfortWeight: 0.68,
    ruleWeight: 0.85,
    phantomWeight: 0.65,
    patienceSec: 1.3,
    noiseLevel: 0.08,
    maxLatAccel: 4.1,
  },
});

export const SLIDER_META = [
  { key: 'targetSpeed', label: '期望车速', unit: 'm/s', min: 5.0, max: 13.0, step: 0.2 },
  { key: 'reactionDelay', label: '反应延迟 τ', unit: 's', min: 0.0, max: 0.65, step: 0.02 },
  { key: 'safetyScale', label: '安全场缩放', unit: '×', min: 0.65, max: 1.6, step: 0.05 },
  { key: 'comfortWeight', label: '舒适度权重', unit: '×', min: 0.3, max: 2.2, step: 0.05 },
  { key: 'ruleWeight', label: '全城守法度', unit: '×', min: 0.15, max: 2.0, step: 0.05 },
  { key: 'phantomWeight', label: '盲区警惕度', unit: '×', min: 0.0, max: 2.0, step: 0.05 },
  { key: 'patienceSec', label: '耐心阈值', unit: 's', min: 0.6, max: 4.5, step: 0.1 },
  { key: 'noiseLevel', label: '感知噪声', unit: '', min: 0.0, max: 0.6, step: 0.02 },
];
