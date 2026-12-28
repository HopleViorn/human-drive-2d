import { RULE_GEOMETRY } from '../core/presets.js';
import { PED_STATE_SIDEWALK } from '../parallel/protocol.js';

export class Pedestrian {
  constructor(opts = {}) {
    this.id = opts.id || 'ped-1';
    this.idNum = opts.idNum || 1;
    this.x = opts.x || 0;
    this.y = opts.y || 0;
    this.vx = opts.vx || 0;
    this.vy = opts.vy || 0;
    this.theta = opts.theta || 0;
    this.v = opts.v || 0;
    this.radius = opts.radius !== undefined ? opts.radius : RULE_GEOMETRY.pedRadius;
    this.desiredSpeed = opts.desiredSpeed || 1.38;
    this.briskSpeed = opts.briskSpeed || 2.18;
    this.color = opts.color || '#f472b6';
    this.state = opts.state !== undefined ? opts.state : PED_STATE_SIDEWALK;
    this.activeCrosswalkId = opts.activeCrosswalkId !== undefined ? opts.activeCrosswalkId : -1;
    this.routeNodes = opts.routeNodes || [];
    this.routeCursor = opts.routeCursor || 0;
    this.sideBias = opts.sideBias !== undefined ? opts.sideBias : 0.28;
    this.waitOffset = opts.waitOffset || 0;
    this.crossingsCompleted = 0;
    this.waitTimer = 0;
  }
}
