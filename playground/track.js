// The same filter as track/include/track/tracker.hpp, plus the two shapes the page draws.
// No drawing code in here, so Node can test it against the C++ program.

const TURN = 2 * Math.PI;
export const wrap = (a) => a - TURN * Math.round(a / TURN);

const times = (a, b) => a.map((row) => b[0].map((_, c) => row.reduce((sum, v, k) => sum + v * b[k][c], 0)));
const flip = (a) => a[0].map((_, c) => a.map((row) => row[c]));
const add = (a, b, sign = 1) => a.map((row, r) => row.map((v, c) => v + sign * b[r][c]));
const diagonal = (values) => values.map((v, r) => values.map((_, c) => (r === c ? v : 0)));

/** Solves a·x = b by elimination, always dividing by the largest number available. */
export function solve(a, b) {
  const rows = a.map((row, r) => [...row, ...b[r]]);
  const n = a.length;
  for (let i = 0; i < n; i++) {
    let best = i;
    for (let r = i + 1; r < n; r++) if (Math.abs(rows[r][i]) > Math.abs(rows[best][i])) best = r;
    [rows[i], rows[best]] = [rows[best], rows[i]];
    for (let r = 0; r < n; r++) {
      if (r === i) continue;
      const share = rows[r][i] / rows[i][i];
      for (let c = i; c < rows[r].length; c++) rows[r][c] -= share * rows[i][c];
    }
  }
  return rows.map((row, r) => row.slice(n).map((v) => v / row[r]));
}

export const ORDINARY = { push: 2, lidar: 0.1, radarRange: 0.25, radarAngle: 0.026, radarSpeed: 0.2, nearest: 0.5, wrapAngles: true };

export class Tracker {
  constructor(settings = {}) {
    this.with = { ...ORDINARY, ...settings };
    this.started = false;
  }

  start(x, y, positionError, speedError = 10) {
    this.mean = [x, y, 0, 0];
    this.spread = diagonal([positionError ** 2, positionError ** 2, speedError ** 2, speedError ** 2]);
    this.started = true;
  }

  predict(dt) {
    const [x, y, vx, vy] = this.mean;
    this.mean = [x + dt * vx, y + dt * vy, vx, vy];
    const step = [[1, 0, dt, 0], [0, 1, 0, dt], [0, 0, 1, 0], [0, 0, 0, 1]];
    const half = this.with.push * dt * dt / 2;
    const full = this.with.push * dt;
    const pushed = [[half, 0], [0, half], [full, 0], [0, full]];
    this.spread = add(times(times(step, this.spread), flip(step)), times(pushed, flip(pushed)));
  }

  lidar(x, y) {
    const e = this.with.lidar;
    this.#correct([[1, 0, 0, 0], [0, 1, 0, 0]], [x - this.mean[0], y - this.mean[1]], [e, e]);
  }

  radar(range, angle, speed) {
    const [x, y, vx, vy] = this.mean;
    const r = Math.hypot(x, y);
    if (r < this.with.nearest) return false;
    const ux = x / r;
    const uy = y / r;
    const across = ux * vy - uy * vx;
    let turn = angle - Math.atan2(y, x);
    if (this.with.wrapAngles) turn = wrap(turn);
    this.#correct(
      [[ux, uy, 0, 0], [-uy / r, ux / r, 0, 0], [-uy * across / r, ux * across / r, ux, uy]],
      [range - r, turn, speed - (ux * vx + uy * vy)],
      [this.with.radarRange, this.with.radarAngle, this.with.radarSpeed],
    );
    return true;
  }

  /** One reading: { radar, a, b, c } with x, y or range, angle, closing speed. */
  feed(z, dt) {
    const s = this.with;
    if (!this.started) {
      if (z.radar) this.start(z.a * Math.cos(z.b), z.a * Math.sin(z.b), Math.hypot(s.radarRange, z.a * s.radarAngle));
      else this.start(z.a, z.b, s.lidar);
      return;
    }
    this.predict(dt);
    if (z.radar) this.radar(z.a, z.b, z.c);
    else this.lidar(z.a, z.b);
  }

  /** Is (x, y) inside the region the filter is 95% sure of? */
  holds(x, y) {
    const off = [[x - this.mean[0]], [y - this.mean[1]]];
    const p = [this.spread[0].slice(0, 2), this.spread[1].slice(0, 2)];
    const [[a], [b]] = solve(p, off);
    return off[0][0] * a + off[1][0] * b < SURE ** 2;
  }

  #correct(slope, surprise, errors) {
    const noise = diagonal(errors.map((e) => e * e));
    const seen = times(slope, this.spread);
    const gain = flip(solve(add(times(seen, flip(slope)), noise), seen));
    this.mean = this.mean.map((v, i) => v + gain[i].reduce((sum, g, k) => sum + g * surprise[k], 0));
    const keep = add(diagonal([1, 1, 1, 1]), times(gain, slope), -1);
    this.spread = add(times(times(keep, this.spread), flip(keep)), times(times(gain, noise), flip(gain)));
  }
}

/** 95% of a two-dimensional bell curve lies within this many standard deviations. */
export const SURE = Math.sqrt(5.991464547107979);

/**
 * Where one radar reading says the target could be: `curve` is the true region, bent
 * around the sensor. `line` is the same region under the straight-line rule.
 * `miss` is the furthest the two outlines are apart, in metres.
 */
export function bend(range, angle, rangeError, angleError, points = 72) {
  const c = Math.cos(angle);
  const s = Math.sin(angle);
  const curve = [];
  const line = [];
  let miss = 0;
  for (let i = 0; i < points; i++) {
    const dr = SURE * rangeError * Math.cos(TURN * i / points);
    const da = SURE * angleError * Math.sin(TURN * i / points);
    const p = [(range + dr) * Math.cos(angle + da), (range + dr) * Math.sin(angle + da)];
    const q = [range * c + dr * c - range * da * s, range * s + dr * s + range * da * c];
    curve.push(p);
    line.push(q);
    miss = Math.max(miss, Math.hypot(p[0] - q[0], p[1] - q[1]));
  }
  return { curve, line, miss };
}

/** The outline of the region the filter is 95% sure of. */
export function region(tracker, points = 48) {
  const [[a, b], [, d]] = tracker.spread;
  const l = Math.sqrt(a);
  const m = b / l;
  const n = Math.sqrt(Math.max(d - m * m, 0));
  return Array.from({ length: points }, (_, i) => {
    const u = SURE * Math.cos(TURN * i / points);
    const v = SURE * Math.sin(TURN * i / points);
    return [tracker.mean[0] + l * u, tracker.mean[1] + m * u + n * v];
  });
}

/** A cyclist circling the parked car. The top side of the lap passes at distance `pass`. */
export class Cyclist {
  constructor(pass = 4) {
    this.pass = pass;
    this.x = -6;
    this.y = pass;
    this.heading = 0;
    this.speed = 5;
    this.vx = 5;
    this.vy = 0;
  }

  ride(dt) {
    const [tx, ty] = this.#ahead(3);
    const wanted = Math.atan2(ty - this.y, tx - this.x);
    this.heading += Math.max(-2 * dt, Math.min(2 * dt, wrap(wanted - this.heading)));
    this.vx = this.speed * Math.cos(this.heading);
    this.vy = this.speed * Math.sin(this.heading);
    this.x += this.vx * dt;
    this.y += this.vy * dt;
  }

  /** A point on the lap, a few metres further on than the closest one. */
  #ahead(metres) {
    const lap = this.lap();
    let best = 0;
    for (let i = 1; i < lap.length; i++) {
      if (Math.hypot(lap[i][0] - this.x, lap[i][1] - this.y) < Math.hypot(lap[best][0] - this.x, lap[best][1] - this.y)) best = i;
    }
    return lap[(best + Math.round(metres / 0.5)) % lap.length];
  }

  /** The lap, clockwise from the top left, a point every half metre or so. */
  lap() {
    if (this.drawn === this.pass) return this.points;
    const top = this.pass;
    const bottom = -8.5;
    const mid = (top + bottom) / 2;
    const r = (top - bottom) / 2;
    const flat = 10.5 - r;
    this.points = [];
    for (let x = -flat; x < flat; x += 0.5) this.points.push([x, top]);
    for (let a = Math.PI / 2; a > -Math.PI / 2; a -= 0.5 / r) this.points.push([flat + r * Math.cos(a), mid + r * Math.sin(a)]);
    for (let x = flat; x > -flat; x -= 0.5) this.points.push([x, bottom]);
    for (let a = -Math.PI / 2; a > -1.5 * Math.PI; a -= 0.5 / r) this.points.push([-flat + r * Math.cos(a), mid + r * Math.sin(a)]);
    this.drawn = this.pass;
    return this.points;
  }
}

/** What the sensors report. `bell` is any source of standard normal numbers. */
export function read(radar, target, s, bell) {
  const { x, y, vx, vy } = target;
  if (!radar) return { radar, a: x + s.lidar * bell(), b: y + s.lidar * bell(), c: 0 };
  const r = Math.max(Math.hypot(x, y), 1e-6);
  return {
    radar,
    a: r + s.radarRange * bell(),
    b: wrap(Math.atan2(y, x) + s.radarAngle * bell()),
    c: (x * vx + y * vy) / r + s.radarSpeed * bell(),
  };
}
