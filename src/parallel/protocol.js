import { getVehicleType } from '../core/presets.js';

export const VEH_STRIDE = 21;
export const RES_STRIDE = 16;
export const TRAJ_MAX_PTS = 10;
export const TRAJ_STRIDE = TRAJ_MAX_PTS * 2;
export const STALL_STRIDE = 13;
export const MAX_STALLED = 64;
export const PED_STRIDE = 8;
export const MAX_PEDESTRIANS = 256;
export const VEH_OFF_VEHICLE_TYPE_ID = 18;
export const VEH_OFF_CIRCLE_COUNT = 19;
export const VEH_OFF_TRAILER_THETA = 20;
export const STALL_OFF_VEHICLE_TYPE_ID = 10;
export const STALL_OFF_CIRCLE_COUNT = 11;
export const STALL_OFF_TRAILER_THETA = 12;

export function resolveVehicleType(keyOrId) {
  return getVehicleType(keyOrId);
}

// Apply a packed vehicle-type id to a Vehicle/proxy instance in place. Keeps vehicle
// geometry metadata (params, hasTrailer, circleCount) consistent on both sides of the
// shared buffer without allocating per frame.
export function applyVehicleTypeSpec(veh, typeId) {
  const spec = getVehicleType(typeId);
  const changed = veh.vehicleType !== undefined && veh.vehicleType !== spec.key;
  if (changed && typeof veh.setVehicleType === 'function') {
    veh.setVehicleType(spec.key);
  }
  if (veh.vehicleType === undefined || changed) veh.vehicleType = spec.key;
  if (veh.vehicleTypeId !== spec.typeId) veh.vehicleTypeId = spec.typeId;
  if (changed || veh.vehicleParams === undefined) veh.vehicleParams = spec;
  if (changed || veh.hasTrailer === undefined) veh.hasTrailer = Boolean(spec.trailer);
  if (changed || veh.circleCount === undefined) veh.circleCount = spec.circleCount || 2;
  return true;
}

export function getVehicleTypeId(veh) {
  if (veh.vehicleTypeId !== undefined && Number.isFinite(veh.vehicleTypeId)) return veh.vehicleTypeId | 0;
  return getVehicleType(veh.vehicleType).typeId | 0;
}

export function getVehicleCircleCount(veh) {
  if (veh.circleCount !== undefined && Number.isFinite(veh.circleCount)) return veh.circleCount | 0;
  return getVehicleType(veh.vehicleType).circleCount || 2;
}

export const PED_STATE_SIDEWALK = 0;
export const PED_STATE_WAIT = 1;
export const PED_STATE_CROSSING = 2;

export const FLAG_EGO = 1;
export const FLAG_STALLED = 2;
export const FLAG_WAITING_RED = 4;
export const FLAG_WRONG_WAY = 8;
export const FLAG_ACTIVE = 16;
export const FLAG_BORROWED_LANE = 32;
export const FLAG_PHANTOM_ACTIVE = 64;
export const FLAG_QUEUED_RED = 128;
export const FLAG_WAITING_QUEUE = 256;

export const MODE_NAMES = [
  'MPPI 巡航',
  '到达目标',
  '红灯等待',
  '紧急避障',
  '借道绕行',
  '盲区减速',
  '礼让博弈',
  '对向礼让',
  '借道等待',
  '环岛让行',
  '转弯让直',
  '让速等待',
  '礼让行人',
  'Hybrid A* 脱困',
  '匝道汇入',
  '主路让行',
  '礼让并线',
  '排队等待',
  '变道加塞',
];

const MODE_TO_ID = new Map();
for (let i = 0; i < MODE_NAMES.length; i++) {
  MODE_TO_ID.set(MODE_NAMES[i], i);
}

export function modeToId(name) {
  const id = MODE_TO_ID.get(name);
  return id !== undefined ? id : 0;
}

export function idToMode(id) {
  return MODE_NAMES[id] || MODE_NAMES[0];
}

function makeBuf(Ctor, len, useShared) {
  if (useShared && typeof SharedArrayBuffer !== 'undefined') {
    return new Ctor(new SharedArrayBuffer(len * Ctor.BYTES_PER_ELEMENT));
  }
  return new Ctor(len);
}

export function createDynamicBuffers(maxAgents, useShared, edgeCount = 0) {
  const cap = Math.max(16, maxAgents);
  const edges = Math.max(0, edgeCount | 0);
  return {
    maxAgents: cap,
    useShared: Boolean(useShared && typeof SharedArrayBuffer !== 'undefined'),
    inVeh: makeBuf(Float32Array, cap * VEH_STRIDE, useShared),
    outVeh: makeBuf(Float32Array, cap * VEH_STRIDE, useShared),
    idNums: makeBuf(Int32Array, cap, useShared),
    res: makeBuf(Float32Array, cap * RES_STRIDE, useShared),
    traj: makeBuf(Float32Array, cap * TRAJ_STRIDE, useShared),
    trajLen: makeBuf(Uint8Array, cap, useShared),
    stalled: makeBuf(Float32Array, MAX_STALLED * STALL_STRIDE, useShared),
    inPed: makeBuf(Float32Array, MAX_PEDESTRIANS * PED_STRIDE, useShared),
    edgeTravelTime: edges > 0 ? makeBuf(Float32Array, edges, useShared) : null,
    edgeSpeedRatio: edges > 0 ? makeBuf(Float32Array, edges, useShared) : null,
  };
}

export function parseAgentIdNum(id) {
  if (id === 'ego') return 0;
  if (typeof id === 'string' && id.startsWith('agent-')) {
    return Number(id.slice(6)) || 0;
  }
  return 0;
}

export function formatAgentIdFromNum(num) {
  return num === 0 ? 'ego' : `agent-${num}`;
}

export function writeVehicleToBuf(buf, slotIdx, veh, flags = 0) {
  const o = slotIdx * VEH_STRIDE;
  buf[o] = veh.x;
  buf[o + 1] = veh.y;
  buf[o + 2] = veh.theta;
  buf[o + 3] = veh.v;
  buf[o + 4] = veh.delta;
  buf[o + 5] = veh.a;
  buf[o + 6] = veh.prevA;
  buf[o + 7] = veh.jerk;
  buf[o + 8] = veh.latAcc;
  buf[o + 9] = veh.length;
  buf[o + 10] = veh.width;
  buf[o + 11] = veh.wheelbase;
  buf[o + 12] = veh.circleOffset;
  buf[o + 13] = veh.circleRadius;
  buf[o + 14] = veh.turnSignal || 0;
  buf[o + 15] = flags;
  buf[o + 16] = veh.z !== undefined ? veh.z : (veh.level || 0);
  buf[o + 17] = veh.level || 0;
  buf[o + VEH_OFF_VEHICLE_TYPE_ID] = getVehicleTypeId(veh);
  buf[o + VEH_OFF_CIRCLE_COUNT] = getVehicleCircleCount(veh);
  buf[o + VEH_OFF_TRAILER_THETA] =
    veh.trailerTheta !== undefined && Number.isFinite(veh.trailerTheta) ? veh.trailerTheta : (veh.theta || 0);
}

export function readVehicleFromBuf(buf, slotIdx, outObj) {
  const o = slotIdx * VEH_STRIDE;
  const typeId = buf[o + VEH_OFF_VEHICLE_TYPE_ID] | 0;
  applyVehicleTypeSpec(outObj, typeId);
  outObj.x = buf[o];
  outObj.y = buf[o + 1];
  outObj.theta = buf[o + 2];
  outObj.v = buf[o + 3];
  outObj.delta = buf[o + 4];
  outObj.a = buf[o + 5];
  outObj.prevA = buf[o + 6];
  outObj.jerk = buf[o + 7];
  outObj.latAcc = buf[o + 8];
  outObj.length = buf[o + 9];
  outObj.width = buf[o + 10];
  outObj.wheelbase = buf[o + 11];
  outObj.circleOffset = buf[o + 12];
  outObj.circleRadius = buf[o + 13];
  outObj.turnSignal = buf[o + 14];
  outObj.z = buf[o + 16];
  outObj.level = buf[o + 17] | 0;
  outObj.circleCount = buf[o + VEH_OFF_CIRCLE_COUNT] | 0;
  outObj.trailerTheta = buf[o + VEH_OFF_TRAILER_THETA];
  return buf[o + 15];
}

export function writePedestrianToBuf(buf, idx, ped) {
  const o = idx * PED_STRIDE;
  buf[o] = ped.x;
  buf[o + 1] = ped.y;
  buf[o + 2] = ped.vx;
  buf[o + 3] = ped.vy;
  buf[o + 4] = ped.radius;
  buf[o + 5] = ped.state;
  buf[o + 6] = ped.activeCrosswalkId;
  buf[o + 7] = ped.idNum;
}

export function readPedestrianFromBuf(buf, idx, outObj) {
  const o = idx * PED_STRIDE;
  outObj.x = buf[o];
  outObj.y = buf[o + 1];
  outObj.vx = buf[o + 2];
  outObj.vy = buf[o + 3];
  outObj.radius = buf[o + 4];
  outObj.state = buf[o + 5] | 0;
  outObj.activeCrosswalkId = buf[o + 6] | 0;
  outObj.idNum = buf[o + 7] | 0;
  outObj.id = `ped-${outObj.idNum}`;
  return outObj;
}
