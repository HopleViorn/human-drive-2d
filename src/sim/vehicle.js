import { clamp, getHitchPoint, getTrailerPose, wrapAngle } from '../core/math.js';
import { getVehicleType, VEHICLE_PARAMS } from '../core/presets.js';

export function getTrailerYawRate(params, theta, trailerTheta, v, omega) {
  if (!params.trailer) return 0;
  const gamma = wrapAngle(theta - trailerTheta);
  return (v * Math.sin(gamma) - params.hitchRearOffset * omega * Math.cos(gamma)) / params.trailer.wheelbase;
}

export function stepTrailerHeading(params, theta, thetaMid, thetaNext, trailerTheta, vMid, omega, dt, guard = true) {
  const mid = trailerTheta + getTrailerYawRate(params, theta, trailerTheta, vMid, omega) * dt * 0.5;
  const next = trailerTheta + getTrailerYawRate(params, thetaMid, mid, vMid, omega) * dt;
  if (!guard) return wrapAngle(next);
  const gamma = clamp(wrapAngle(thetaNext - next), -params.maxArticulation, params.maxArticulation);
  return wrapAngle(thetaNext - gamma);
}

export function stepKinematics(state, accelCmd, steerRateCmd, dt, params = state.vehicleParams || VEHICLE_PARAMS, useLag = false, maxSpeedOverride = null, allowReverse = true, rollout = false) {
  const maxAccel = params.maxAccel;
  const maxBrake = params.maxBrake;
  const maxSteer = params.maxSteer;
  const maxSteerRate = params.maxSteerRate;
  const wheelbase = state.wheelbase || params.wheelbase;
  const maxSpeed = maxSpeedOverride === null ? params.maxSpeed : Math.min(maxSpeedOverride, params.maxSpeed);
  const minSpeed = allowReverse ? params.maxReverseSpeed : 0.0;

  const targetA = clamp(accelCmd, maxBrake, maxAccel);
  const clampedRate = clamp(steerRateCmd, -maxSteerRate, maxSteerRate);

  const aBefore = state.a;
  state.a = useLag ? aBefore + (targetA - aBefore) * clamp(dt / (params.accelLagTau + dt), 0, 1) : targetA;
  state.delta = clamp(state.delta + clampedRate * dt, -maxSteer, maxSteer);
  if (!rollout) {
    state.prevA = aBefore;
    state.jerk = (state.a - aBefore) / Math.max(dt, 1e-4);
  }

  const vNext = clamp(state.v + state.a * dt, minSpeed, maxSpeed);
  const vMid = (state.v + vNext) * 0.5;
  const tanDelta = Math.tan(state.delta);
  const omega = (vMid / wheelbase) * tanDelta;
  const thetaMid = state.theta + omega * dt * 0.5;

  state.x += vMid * Math.cos(thetaMid) * dt;
  state.y += vMid * Math.sin(thetaMid) * dt;
  const thetaNext = wrapAngle(state.theta + omega * dt);
  if (rollout) state.curvature = Math.abs(tanDelta) / wheelbase;
  else state.yawRate = omega;
  if (params.trailer && state.hasTrailer !== false) {
    const prev = state.trailerTheta ?? state.theta;
    state.trailerTheta = stepTrailerHeading(params, state.theta, thetaMid, thetaNext, prev, vMid, omega, dt);
    state.trailerYawRate = dt > 0 ? wrapAngle(state.trailerTheta - prev) / dt : 0;
  }
  state.theta = thetaNext;
  state.v = vNext;
  state.latAcc = (vNext * vNext * tanDelta) / wheelbase;
}

export class Vehicle {
  constructor(opts = {}) {
    this.id = opts.id || 'veh';
    this.x = opts.x || 0;
    this.y = opts.y || 0;
    this.theta = opts.theta || 0;
    this.v = opts.v || 0;
    this.delta = opts.delta || 0;
    this.a = 0;
    this.prevA = 0;
    this.jerk = 0;
    this.latAcc = 0;
    this.setVehicleType(opts.vehicleType ?? opts.vehicleTypeId ?? 'car');
    this.length = opts.length ?? this.length;
    this.width = opts.width ?? this.width;
    this.wheelbase = opts.wheelbase ?? this.wheelbase;
    this.circleOffset = opts.circleOffset ?? this.circleOffset;
    this.circleRadius = opts.circleRadius ?? this.circleRadius;
    const articulation = this.vehicleParams.maxArticulation ?? 0;
    const gamma = clamp(wrapAngle(this.theta - (opts.trailerTheta ?? this.theta)), -articulation, articulation);
    this.trailerTheta = wrapAngle(this.theta - gamma);
    this.color = opts.color || '#38bdf8';
    this.isEgo = Boolean(opts.isEgo);
    this.isStalled = Boolean(opts.isStalled);
    this.routeIndex = opts.routeIndex !== undefined ? opts.routeIndex : -1;
    this.desiredSpeed = opts.desiredSpeed || 6.5;
    this.turnSignal = 0; // -1 left, 0 off, +1 right
    this.level = opts.level || 0;
    this.z = opts.z !== undefined ? opts.z : this.level;

    this.maxTrail = opts.maxTrail || 180;
    this.trail = [];
    this.trailAccum = 0;
  }

  setVehicleType(keyOrId) {
    const params = getVehicleType(keyOrId);
    if (this.vehicleParams === params) return false;
    this.vehicleParams = params;
    this.vehicleType = params.key;
    this.vehicleTypeId = params.typeId;
    this.length = params.length;
    this.width = params.width;
    this.wheelbase = params.wheelbase;
    this.circleOffset = params.circleOffset;
    this.circleRadius = params.circleRadius;
    this.bodyCircleCount = params.bodyCircleCount;
    this.circleCount = params.circleCount;
    this.hasTrailer = Boolean(params.trailer);
    this.trailerTheta = this.theta;
    this.yawRate = 0;
    this.trailerYawRate = 0;
    this.delta = clamp(this.delta, -params.maxSteer, params.maxSteer);
    this.v = clamp(this.v, params.maxReverseSpeed, params.maxSpeed);
    this.a = clamp(this.a, params.maxBrake, params.maxAccel);
    return true;
  }

  getHitchPoint(out) {
    return getHitchPoint(this, out);
  }

  getTrailerPose(out) {
    return getTrailerPose(this, out);
  }

  recordTrail(dt) {
    this.trailAccum += dt;
    if (this.trailAccum < 0.08) return;
    this.trailAccum = 0;
    const n = this.trail.length;
    if (n > 0) {
      const last = this.trail[n - 1];
      if ((last.x - this.x) ** 2 + (last.y - this.y) ** 2 < 0.16) return;
    }
    this.trail.push({ x: this.x, y: this.y, v: this.v, wrongWay: false, level: this.level, z: this.z });
    if (this.trail.length > this.maxTrail) {
      this.trail.shift();
    }
  }

  step(accelCmd, steerRateCmd, dt, params = this.vehicleParams, maxSpeedOverride = null, allowReverse = false) {
    stepKinematics(this, accelCmd, steerRateCmd, dt, params, true, maxSpeedOverride, allowReverse);
    this.recordTrail(dt);
  }
}
