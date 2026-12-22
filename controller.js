// xiaoyu-whale: an original battle.training Armor controller.
// Design: BFS distance fields from each objective (computed in hello),
// focus fire on the weakest visible contact with target leading,
// range-band kiting for direct-fire units, contact memory,
// artillery-shell dodging, APC-weighted objective capture.
const FP = 65536;
const FULL = 4096;

let R, MAP, SIDE, fields = [], memory = new Map(), tick0 = 0;

const dist = (ax, ay, bx, by) => Math.hypot(bx - ax, by - ay);
const angTo = (ax, ay, bx, by) => Math.round(Math.atan2(by - ay, bx - ax) / (2 * Math.PI) * FULL) & (FULL - 1);
const angDiff = (a, b) => { let d = (b - a) & (FULL - 1); return d > FULL / 2 ? d - FULL : d; };
const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v));

function passableTile(tx, ty) {
  if (tx < 0 || ty < 0 || tx >= MAP.width || ty >= MAP.height) return false;
  return (R.terrainSpeed[MAP.terrain[ty * MAP.width + tx]] ?? 0) > 0;
}

// BFS over passable tiles from a target point; returns Int32Array of tile distances.
function bfsField(tx, ty) {
  const W = MAP.width, H = MAP.height;
  const field = new Int32Array(W * H).fill(-1);
  // snap target to nearest passable tile (spiral out a few rings)
  let sx = clamp(tx, 0, W - 1), sy = clamp(ty, 0, H - 1);
  if (!passableTile(sx, sy)) {
    outer: for (let r = 1; r < 12; r++)
      for (let dy = -r; dy <= r; dy++) for (let dx = -r; dx <= r; dx++)
        if (passableTile(sx + dx, sy + dy)) { sx += dx; sy += dy; break outer; }
  }
  const queue = [sy * W + sx];
  field[sy * W + sx] = 0;
  for (let head = 0; head < queue.length; head++) {
    const cur = queue[head], cx = cur % W, cy = (cur / W) | 0, d = field[cur] + 1;
    const nb = [cur - 1, cur + 1, cur - W, cur + W];
    for (let i = 0; i < 4; i++) {
      const n = nb[i];
      if (n < 0 || n >= W * H || field[n] !== -1) continue;
      const nx = n % W, ny = (n / W) | 0;
      if (Math.abs(nx - cx) + Math.abs(ny - cy) !== 1) continue;
      if (!passableTile(nx, ny)) continue;
      field[n] = d;
      queue.push(n);
    }
  }
  return field;
}

// Steer a unit along the BFS gradient toward field's source; returns order fields.
function driveField(u, field, spec, arriveTiles) {
  const W = MAP.width;
  const tx = clamp(Math.floor(u.x / FP), 0, W - 1), ty = clamp(Math.floor(u.y / FP), 0, MAP.height - 1);
  const here = field[ty * W + tx];
  if (here === -1) return null;
  if (here <= arriveTiles) return { throttle: 0, steer: 0, arrived: true };
  // look at neighbours in a 5x5 window, pick lowest field value, prefer straight-ish
  let bestX = tx, bestY = ty, bestV = here;
  for (let dy = -2; dy <= 2; dy++) for (let dx = -2; dx <= 2; dx++) {
    const nx = tx + dx, ny = ty + dy;
    if (nx < 0 || ny < 0 || nx >= W || ny >= MAP.height) continue;
    const v = field[ny * W + nx];
    if (v !== -1 && v < bestV) { bestV = v; bestX = nx; bestY = ny; }
  }
  const want = angTo(u.x, u.y, bestX * FP + FP / 2, bestY * FP + FP / 2);
  const d = angDiff(u.heading, want);
  return {
    steer: clamp(Math.round(d / Math.max(1, spec.turnRate) * FP), -FP, FP),
    throttle: Math.abs(d) > 640 ? Math.round(FP * 0.25) : FP,
  };
}

function drivePoint(u, gx, gy, spec) {
  // local obstacle-aware steering toward a point (for kiting / dodging)
  let want = angTo(u.x, u.y, gx, gy);
  if (u.kind !== "drone") {
    for (const off of [0, 341, -341, 683, -683, 1024, -1024, 1365, -1365]) {
      const a = (want + off) & (FULL - 1), rad = a / FULL * 2 * Math.PI;
      const px = u.x + Math.cos(rad) * FP * 1.6, py = u.y + Math.sin(rad) * FP * 1.6;
      if (passableTile(Math.floor(px / FP), Math.floor(py / FP))) { want = a; break; }
    }
  }
  const d = angDiff(u.heading, want);
  return {
    steer: clamp(Math.round(d / Math.max(1, spec.turnRate) * FP), -FP, FP),
    throttle: Math.abs(d) > 640 ? Math.round(FP * 0.3) : FP,
  };
}

globalThis.controller = {
  draft(h) {
    const d = h.draft;
    if (!d) return undefined;
    const pick = ["mbt", "mbt", "apc"];
    const cost = pick.reduce((c, k) => c + (d.costs[k] ?? 99), 0);
    return cost <= d.budget && pick.every(k => d.roster.includes(k)) ? pick : undefined;
  },

  hello(h) {
    R = h.rules; MAP = h.map; SIDE = h.side;
    memory = new Map();
    fields = (h.objectives || []).map(o => bfsField(Math.floor(o.x / FP), Math.floor(o.y / FP)));
    if (!fields.length) fields = [bfsField(MAP.width >> 1, MAP.height >> 1)];
  },

  tick(o) {
    const orders = [];
    // update contact memory (keep 12 s)
    for (const c of o.contacts) memory.set(c.id, { ...c, seen: o.tick });
    for (const [id, m] of memory) if (o.tick - m.seen > 240) memory.delete(id);

    // objective choice per unit: weight per BFS distance, skip held-by-us unless APC
    const alive = o.units.filter(u => u.alive);
    const mbts = alive.filter(u => u.kind === "mbt");

    for (const u of alive) {
      const spec = R.units[u.kind];
      const order = { id: u.id };

      // weakest visible contact within 1.3x gun range (focus fire), else nearest
      let target = null, tDist = Infinity, tScore = -Infinity;
      for (const c of o.contacts) {
        const d = dist(u.x, u.y, c.x, c.y);
        const range = spec.gun && spec.gun.maxRange ? spec.gun.maxRange : 20 * FP;
        if (d > range * 1.35) continue;
        const score = (1 - c.hpFrac / FP) * 2 - d / (40 * FP) + (c.kind === "drone" ? 0.3 : 0);
        if (score > tScore) { tScore = score; target = c; tDist = d; }
      }
      if (!target && o.contacts.length) {
        for (const c of o.contacts) { const d = dist(u.x, u.y, c.x, c.y); if (d < tDist) { tDist = d; target = c; } }
      }

      // pick objective
      let objIdx = 0, objScore = -Infinity;
      const objs = o.objectives && o.objectives.length ? o.objectives : null;
      if (objs) {
        for (let i = 0; i < objs.length; i++) {
          const ob = objs[i];
          if (ob.owner === SIDE && ob.state === "held" && u.kind !== "apc") continue;
          const tx = clamp(Math.floor(u.x / FP), 0, MAP.width - 1), ty = clamp(Math.floor(u.y / FP), 0, MAP.height - 1);
          const fd = fields[i] ? fields[i][ty * MAP.width + tx] : 60;
          const s = ob.weight * 30 - (fd === -1 ? 90 : fd) + (ob.state === "contested" ? 25 : 0);
          if (s > objScore) { objScore = s; objIdx = i; }
        }
      }
      const field = fields[objIdx] || fields[0];

      // artillery dodge: shell landing near us within ~1.5 s -> sprint perpendicular
      let dodge = null;
      for (const s of o.incoming || []) {
        if (s.ticks <= 30 && dist(u.x, u.y, s.x, s.y) < 4.5 * FP) {
          const a = angTo(s.x, s.y, u.x, u.y) / FULL * 2 * Math.PI;
          dodge = [u.x + Math.cos(a) * FP * 7, u.y + Math.sin(a) * FP * 7];
          break;
        }
      }

      if (o.canMove) {
        if (dodge && u.kind !== "drone") {
          Object.assign(order, drivePoint(u, dodge[0], dodge[1], spec));
        } else if (u.kind === "drone") {
          // spotter: hover ahead of the MBT toward the objective, keep off enemy guns
          const anchor = mbts[0] || u;
          const ob = objs ? objs[objIdx] : { x: MAP.width * FP / 2, y: MAP.height * FP / 2 };
          let gx = anchor.x + (ob.x - anchor.x) * 0.45, gy = anchor.y + (ob.y - anchor.y) * 0.45;
          if (target && tDist < 16 * FP) { gx = u.x * 2 - target.x; gy = u.y * 2 - target.y; }
          if (dist(u.x, u.y, gx, gy) > 3 * FP) Object.assign(order, drivePoint(u, gx, gy, spec));
          else { order.throttle = 0; order.steer = 0; }
        } else if (target && spec.gun && spec.gun.mode === "direct" && tDist < spec.gun.maxRange * 1.05) {
          // range band: MBT holds ~20-26 tiles, scout ~13-16, APC ~11-13
          const band = u.kind === "mbt" ? [19, 26] : u.kind === "scout" ? [12, 16] : [10, 13];
          const td = tDist / FP;
          if (td < band[0]) {
            const a = angTo(target.x, target.y, u.x, u.y) / FULL * 2 * Math.PI;
            Object.assign(order, drivePoint(u, u.x + Math.cos(a) * FP * 6, u.y + Math.sin(a) * FP * 6, spec));
          } else if (td > band[1]) {
            Object.assign(order, drivePoint(u, target.x, target.y, spec));
          } else {
            order.throttle = 0; order.steer = 0; // hold still: moving hurts accuracy
          }
        } else if (u.kind === "missile") {
          // stay behind the MBT, inside lock range of remembered contacts
          const anchor = mbts[0];
          if (target && tDist < 10 * FP) {
            const a = angTo(target.x, target.y, u.x, u.y) / FULL * 2 * Math.PI;
            Object.assign(order, drivePoint(u, u.x + Math.cos(a) * FP * 8, u.y + Math.sin(a) * FP * 8, spec));
          } else if (anchor && dist(u.x, u.y, anchor.x, anchor.y) > 12 * FP) {
            Object.assign(order, drivePoint(u, anchor.x, anchor.y, spec));
          } else if (field) {
            const mv = driveField(u, field, spec, 14);
            if (mv && !mv.arrived) Object.assign(order, mv);
          }
        } else if (field) {
          const mv = driveField(u, field, spec, u.kind === "apc" ? 1 : 2);
          if (mv && !mv.arrived) Object.assign(order, mv);
          else { order.throttle = 0; order.steer = 0; }
          if (u.blocked) { order.throttle = -FP; order.steer = FP; }
        }
      }

      // weapons
      if (target && spec.gun) {
        // lead the target by shell flight time
        const shellSpeed = spec.gun.shellSpeed || (2.5 * FP);
        const flightTicks = tDist / Math.max(1, shellSpeed);
        const tvx = Math.cos(target.heading / FULL * 2 * Math.PI) * (target.speed || 0);
        const tvy = Math.sin(target.heading / FULL * 2 * Math.PI) * (target.speed || 0);
        const aimX = target.x + tvx * flightTicks * 0.85;
        const aimY = target.y + tvy * flightTicks * 0.85;
        if (spec.gun.lockTicks) {
          order.target = target.id;
          if (u.reload === 0 && u.ammo !== 0 && tDist >= spec.gun.minRange && tDist <= spec.gun.maxRange && (u.lockTicks || 0) >= spec.gun.lockTicks)
            order.fire = true;
        } else if (spec.gun.mode === "direct") {
          order.aimAt = [Math.round(aimX), Math.round(aimY)];
          const aimed = Math.abs(angDiff(u.turret, angTo(u.x, u.y, aimX, aimY))) <= spec.gun.aimTolerance;
          if (u.reload === 0 && u.ammo !== 0 && aimed && tDist <= spec.gun.maxRange) order.fire = true;
        } else if (spec.gun.mode === "lock" || u.kind === "missile") {
          order.target = target.id;
          if (u.reload === 0 && tDist >= spec.gun.minRange && tDist <= spec.gun.maxRange && (u.lockTicks || 0) >= (spec.gun.lockTicks || 40))
            order.fire = true;
        } else if (spec.gun.mode === "indirect") {
          if (u.reload === 0 && tDist >= spec.gun.minRange && tDist <= spec.gun.maxRange)
            order.fire = [Math.round(aimX), Math.round(aimY)];
        }
      }
      orders.push(order);
    }
    return { units: orders };
  },
};
