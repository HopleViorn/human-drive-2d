import { getVehicleEnvelopeRadius } from './math.js';

export class SpatialGrid {
  constructor(worldWidth, worldHeight, cellSize = 16, initialCapacity = 256) {
    this.worldWidth = Math.max(1, worldWidth);
    this.worldHeight = Math.max(1, worldHeight);
    this.cellSize = Math.max(1, cellSize);
    this.invCellSize = 1 / this.cellSize;
    this.gridW = Math.max(1, Math.ceil(this.worldWidth / this.cellSize));
    this.gridH = Math.max(1, Math.ceil(this.worldHeight / this.cellSize));
    this.head = new Int32Array(this.gridW * this.gridH);
    this.head.fill(-1);

    const cap = Math.max(16, initialCapacity);
    this.capacity = cap;
    this.next = new Int32Array(cap);
    this.xs = new Float32Array(cap);
    this.ys = new Float32Array(cap);
    this.items = new Array(cap);
    this.count = 0;
    this.maxVehicleEnvelope = 0;
  }

  ensureCapacity(n) {
    if (n <= this.capacity) return;
    let nextCap = this.capacity;
    while (nextCap < n) nextCap *= 2;
    this.capacity = nextCap;
    this.next = new Int32Array(nextCap);
    this.xs = new Float32Array(nextCap);
    this.ys = new Float32Array(nextCap);
    this.items = new Array(nextCap);
  }

  clear() {
    this.head.fill(-1);
    this.count = 0;
    this.maxVehicleEnvelope = 0;
  }

  rebuild(list, length = list.length) {
    this.clear();
    if (length <= 0) return;
    this.ensureCapacity(length);

    const inv = this.invCellSize;
    const gw = this.gridW;
    const gh = this.gridH;
    const head = this.head;
    const next = this.next;
    const xs = this.xs;
    const ys = this.ys;
    const items = this.items;

    for (let i = 0; i < length; i++) {
      const item = list[i];
      const x = item.x;
      const y = item.y;
      let gx = Math.floor(x * inv);
      let gy = Math.floor(y * inv);
      if (!(gx >= 0)) gx = 0;
      else if (gx >= gw) gx = gw - 1;
      if (!(gy >= 0)) gy = 0;
      else if (gy >= gh) gy = gh - 1;

      const cell = gy * gw + gx;
      xs[i] = x;
      ys[i] = y;
      items[i] = item;
      if (item.length !== undefined) {
        this.maxVehicleEnvelope = Math.max(this.maxVehicleEnvelope, getVehicleEnvelopeRadius(item));
      }
      next[i] = head[cell];
      head[cell] = i;
    }
    this.count = length;
  }

  queryRadius(cx, cy, radius, out = []) {
    out.length = 0;
    if (this.count === 0) return out;

    const inv = this.invCellSize;
    const gw = this.gridW;
    const gh = this.gridH;
    const r2 = radius * radius;

    let minX = Math.floor((cx - radius) * inv);
    let maxX = Math.floor((cx + radius) * inv);
    let minY = Math.floor((cy - radius) * inv);
    let maxY = Math.floor((cy + radius) * inv);

    if (!(minX >= 0)) minX = 0;
    if (maxX >= gw) maxX = gw - 1;
    if (!(minY >= 0)) minY = 0;
    if (maxY >= gh) maxY = gh - 1;
    if (minX > maxX || minY > maxY) return out;

    const head = this.head;
    const next = this.next;
    const xs = this.xs;
    const ys = this.ys;
    const items = this.items;

    for (let gy = minY; gy <= maxY; gy++) {
      const row = gy * gw;
      for (let gx = minX; gx <= maxX; gx++) {
        let idx = head[row + gx];
        while (idx !== -1) {
          const dx = xs[idx] - cx;
          const dy = ys[idx] - cy;
          if (dx * dx + dy * dy <= r2) {
            out.push(items[idx]);
          }
          idx = next[idx];
        }
      }
    }
    return out;
  }
}
