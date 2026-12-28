import { clamp, wrapAngle } from '../core/math.js';
import { VEHICLE_PARAMS } from '../core/presets.js';

export function stepKinematics(state, accelCmd, steerRateCmd, dt, params = VEHICLE_PARAMS, useLag = false, maxSpeedOverride = null, allowReverse = true) {
  const maxAccel = params.maxAccel;
  const maxBrake = params.maxBrake;
  const maxSteer = params.maxSteer;
  const maxSteerRate = params.maxSteerRate;
  const wheelbase = state.wheelbase || params.wheelbase;
  const maxSpeed = maxSpeedOverride !== null ? maxSpeedOverride : params.maxSpeed;
  const minSpeed = allowReverse ? params.maxReverseSpeed : 0.0;

  const targetA = clamp(accelCmd, maxBrake, maxAccel);
  const clampedRate = clamp(steerRateCmd, -maxSteerRate, maxSteerRate);

  if (useLag) {
    const aAlpha = clamp(dt / (params.accelLagTau + dt), 0, 1);
    state.prevA = state.a;
    state.a = state.a + (targetA - state.a) * aAlpha;
    state.delta = clamp(state.delta + clampedRate * dt, -maxSteer, maxSteer);
    state.jerk = (state.a - state.prevA) / Math.max(dt, 1e-4);
  } else {
    state.prevA = state.a;
    state.a = targetA;
    state.delta = clamp(state.delta + clampedRate * dt, -maxSteer, maxSteer);
    state.jerk = (state.a - state.prevA) / Math.max(dt, 1e-4);
  }

  const vNext = clamp(state.v + state.a * dt, minSpeed, maxSpeed);
  const vMid = (state.v + vNext) * 0.5;
  const tanDelta = Math.tan(state.delta);
  const omega = (vMid / wheelbase) * tanDelta;
  const thetaMid = state.theta + omega * dt * 0.5;

  state.x += vMid * Math.cos(thetaMid) * dt;
  state.y += vMid * Math.sin(thetaMid) * dt;
  state.theta = wrapAngle(state.theta + omega * dt);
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
    this.length = opts.length || VEHICLE_PARAMS.length;
    this.width = opts.width || VEHICLE_PARAMS.width;
    this.wheelbase = opts.wheelbase || VEHICLE_PARAMS.wheelbase;
    this.circleOffset = opts.circleOffset !== undefined ? opts.circleOffset : VEHICLE_PARAMS.circleOffset;
    this.circleRadius = opts.circleRadius !== undefined ? opts.circleRadius : VEHICLE_PARAMS.circleRadius;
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

  step(accelCmd, steerRateCmd, dt, params = VEHICLE_PARAMS, maxSpeedOverride = null, allowReverse = false) {
    stepKinematics(this, accelCmd, steerRateCmd, dt, params, true, maxSpeedOverride, allowReverse);
    this.recordTrail(dt);
  }
}
