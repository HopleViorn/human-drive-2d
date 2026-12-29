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

function vehicleType(key, label, typeId, spec) {
  const p = { ...VEHICLE_PARAMS, ...spec };
  const trailer = spec.trailer ? Object.freeze(spec.trailer) : null;
  const bodyCircleCount = spec.bodyCircleCount ?? 2;
  return Object.freeze({
    key, label, typeId,
    length: p.length, width: p.width, wheelbase: p.wheelbase,
    maxSteer: p.maxSteer, maxSteerRate: p.maxSteerRate, maxAccel: p.maxAccel, maxBrake: p.maxBrake,
    maxSpeed: p.maxSpeed, maxReverseSpeed: p.maxReverseSpeed, accelLagTau: p.accelLagTau, steerLagTau: p.steerLagTau,
    circleOffset: p.circleOffset, circleRadius: p.circleRadius, bodyCircleCount,
    circleCount: bodyCircleCount + (trailer?.circleCount || 0),
    totalLength: spec.totalLength ?? p.length,
    keepRightWeight: spec.keepRightWeight, fleetShare: spec.fleetShare,
    trailer, hitchOffset: spec.hitchOffset, hitchRearOffset: spec.hitchRearOffset,
    trailerCenterOffset: spec.trailerCenterOffset, maxArticulation: spec.maxArticulation,
  });
}

export const VEHICLE_TYPES = Object.freeze({
  car: vehicleType('car', '小轿车', 0, { keepRightWeight: 0, fleetShare: 0.56 }),
  van: vehicleType('van', '轻型货车', 1, {
    length: 5.6, width: 2.05, wheelbase: 3.4, maxAccel: 2.5, maxBrake: -6.2, maxSpeed: 14.5,
    bodyCircleCount: 3, circleOffset: 1.73, circleRadius: 1.07, keepRightWeight: 0.25, fleetShare: 0.16,
  }),
  bus: vehicleType('bus', '城市客车', 2, {
    length: 8.8, width: 2.35, wheelbase: 4.6, maxSteer: 0.72, maxSteerRate: 0.95,
    maxAccel: 1.8, maxBrake: -5.2, maxSpeed: 12.5,
    bodyCircleCount: 4, circleOffset: 3.2, circleRadius: 1.2, keepRightWeight: 0.85, fleetShare: 0.11,
  }),
  articulated_bus: vehicleType('articulated_bus', '铰接公交', 3, {
    length: 6.0, width: 2.35, wheelbase: 3.7, maxSteer: 0.70, maxSteerRate: 0.95,
    maxAccel: 1.6, maxBrake: -5.0, maxSpeed: 11.8, maxReverseSpeed: -2.0,
    bodyCircleCount: 3, circleOffset: 1.8, circleRadius: 1.2, keepRightWeight: 0.95, fleetShare: 0.07,
    totalLength: 11.1, hitchOffset: -3.15, hitchRearOffset: -1.7, trailerCenterOffset: 2.55,
    maxArticulation: 48 * Math.PI / 180,
    trailer: { length: 4.8, width: 2.35, wheelbase: 3.6, circleCount: 3, circleOffset: 1.2, circleRadius: 1.2 },
  }),
  semi_truck: vehicleType('semi_truck', '半挂牵引车', 4, {
    length: 4.6, width: 2.35, wheelbase: 3.0, maxSteer: 0.72, maxSteerRate: 0.95,
    maxAccel: 1.4, maxBrake: -4.6, maxSpeed: 11.5, maxReverseSpeed: -2.0,
    bodyCircleCount: 2, circleOffset: 1.1, circleRadius: 1.2, keepRightWeight: 1, fleetShare: 0.10,
    totalLength: 11.0, hitchOffset: -1.1, hitchRearOffset: 0, trailerCenterOffset: 4.1,
    maxArticulation: 65 * Math.PI / 180,
    trailer: { length: 7.0, width: 2.4, wheelbase: 5.0, circleCount: 3, circleOffset: 2.3, circleRadius: 1.2 },
  }),
});

const VEHICLE_TYPES_BY_ID = Object.values(VEHICLE_TYPES);

export function getVehicleType(keyOrId) {
  if (typeof keyOrId === 'number') return VEHICLE_TYPES_BY_ID[keyOrId] || VEHICLE_TYPES.car;
  return Object.hasOwn(VEHICLE_TYPES, keyOrId) ? VEHICLE_TYPES[keyOrId] : VEHICLE_TYPES.car;
}

export function isHeavyVehicle(vehicle) {
  return (vehicle.vehicleParams?.keepRightWeight ?? 0) >= 0.85;
}

export function getVehicleTurningMetrics(vp) {
  const p = vp || VEHICLE_PARAMS;
  const wb = p.wheelbase ?? VEHICLE_PARAMS.wheelbase;
  const maxSteer = Math.max(0.05, p.maxSteer ?? VEHICLE_PARAMS.maxSteer);
  const minTurnRadius = wb / Math.tan(maxSteer);
  const trailerWheelbase = p.trailer ? (p.trailer.wheelbase ?? 0) : 0;
  const overhangMargin = Math.max(0, ((p.length ?? VEHICLE_PARAMS.length) - wb) * 0.12);
  const turnClass = p.trailer
    ? 'T'
    : (p.length ?? 4.4) >= 7.0 || (p.keepRightWeight ?? 0) >= 0.85
      ? 'B'
      : 'N';
  const offTrackingAt = (R) => {
    const r = Math.max(0.5, R);
    if (trailerWheelbase > 0) {
      return r - Math.sqrt(Math.max(0.25, r * r - trailerWheelbase * trailerWheelbase)) + overhangMargin * 0.5;
    }
    return overhangMargin;
  };
  let requiredRightTurnRadius;
  if (turnClass === 'T') {
    requiredRightTurnRadius = trailerWheelbase >= 4.5 ? 8.6 : 7.8;
  } else if (turnClass === 'B') {
    requiredRightTurnRadius = 7.4;
  } else {
    requiredRightTurnRadius = (p.length ?? 4.4) >= 5.2 ? 5.6 : 4.6;
  }
  return {
    minTurnRadius,
    trailerWheelbase,
    offTrackingAt,
    requiredRightTurnRadius,
    turnClass,
  };
}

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

export function vehicleStopLineBuffer(vehicle) {
  return Math.max(RULE_GEOMETRY.stopLineBuffer, (vehicle.length ?? VEHICLE_PARAMS.length) * 0.5 + 0.35);
}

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

export const SVO_RANGE = Object.freeze({ min: -0.25, max: 1.0, default: 0.45 });

export function getSvoMetrics(driverParamsOrSvo) {
  const raw =
    typeof driverParamsOrSvo === 'number'
      ? driverParamsOrSvo
      : driverParamsOrSvo?.svo;
  const svo = Math.max(
    SVO_RANGE.min,
    Math.min(SVO_RANGE.max, Number.isFinite(raw) ? raw : SVO_RANGE.default)
  );
  const angleRad = svo * (Math.PI / 3);
  const svoPos = Math.max(0, Math.sin(angleRad));
  const egoScale = 1.0 + 0.25 * Math.max(0, -svo);
  const gapScale = Math.max(0.68, Math.min(1.30, 1.0 + 0.45 * (svo - SVO_RANGE.default)));
  const creepScale = Math.max(0.55, Math.min(1.65, 1.0 + 0.65 * svo));
  const backoffScale = Math.max(0.60, Math.min(1.50, 1.0 + 0.50 * svo));
  return { svo, angleRad, svoPos, egoScale, gapScale, creepScale, backoffScale };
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
    svo: 0.75,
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
    svo: 0.45,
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
    svo: 0.05,
    phantomWeight: 0.65,
    patienceSec: 1.3,
    noiseLevel: 0.08,
    maxLatAccel: 4.1,
  },
});

export const SLIDER_META = [
  { key: 'targetSpeed', label: '期望车速', unit: 'm/s', valueKind: 'speed', min: 5.0, max: 13.0, step: 0.2 },
  { key: 'reactionDelay', label: '反应延迟 τ', unit: 's', min: 0.0, max: 0.65, step: 0.02 },
  { key: 'safetyScale', label: '安全场缩放', unit: '×', min: 0.65, max: 1.6, step: 0.05 },
  { key: 'comfortWeight', label: '舒适度权重', unit: '×', min: 0.3, max: 2.2, step: 0.05 },
  { key: 'ruleWeight', label: '全城守法度', unit: '×', min: 0.15, max: 2.0, step: 0.05 },
  { key: 'svo', label: '全城礼让度 SVO', unit: '', min: -0.25, max: 1.0, step: 0.05 },
  { key: 'phantomWeight', label: '盲区警惕度', unit: '×', min: 0.0, max: 2.0, step: 0.05 },
  { key: 'patienceSec', label: '耐心阈值', unit: 's', min: 0.6, max: 4.5, step: 0.1 },
  { key: 'noiseLevel', label: '感知噪声', unit: '', min: 0.0, max: 0.6, step: 0.02 },
];
