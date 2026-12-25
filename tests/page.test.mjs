// The browser module against the C++ program, reading by reading, and its shapes against radar itself.
import assert from 'node:assert/strict';
import { execFileSync } from 'node:child_process';
import test from 'node:test';
import { Cyclist, SURE, Tracker, bend, region, wrap } from '../playground/track.js';

const replay = (...args) => execFileSync(new URL('../build/replay', import.meta.url).pathname, args.map(String), { encoding: 'utf8' })
  .trim().split('\n').map((line) => line.split(' ').map(Number));
const close = (a, b, slack, note) => assert.ok(Math.abs(a - b) <= slack, `${note}: ${a} and ${b}`);

test('gives the same belief as the C++ filter', () => {
  for (const kind of ['ride', 'close', 'turn', 'model']) {
    for (const [options, settings] of [[[], {}], [['no-wrap'], { wrapAngles: false }], [[0.3], { radarAngle: 0.3 }]]) {
      for (let seed = 0; seed < 5; seed++) {
        const t = new Tracker(settings);
        replay(kind, seed, ...options).forEach((row, n) => {
          t.feed({ radar: row[0] === 1, a: row[1], b: row[2], c: row[3] }, 0.05);
          t.mean.forEach((v, i) => close(v, row[8 + i], 1e-6, `${kind} ${seed} reading ${n}`));
          t.spread.flat().forEach((v, i) => close(v, row[12 + i], 1e-6, `${kind} ${seed} spread ${n}`));
        });
      }
    }
  }
});

test('every point on the arc is a place radar could mean', () => {
  const { curve, line, miss } = bend(8, 3.0, 0.25, 0.17);
  for (const [x, y] of curve) {
    const dr = (Math.hypot(x, y) - 8) / 0.25;
    const da = wrap(Math.atan2(y, x) - 3.0) / 0.17;
    close(Math.hypot(dr, da), SURE, 1e-9, 'edge of the arc');
  }
  close(miss, Math.max(...curve.map((p, i) => Math.hypot(p[0] - line[i][0], p[1] - line[i][1]))), 1e-12, 'miss');
});

test('the straight line touches the arc: half the error, a quarter of the gap', () => {
  const gap = (k) => bend(8, 1, 0.02 * k, 0.02 * k).miss;
  close(gap(1) / gap(0.5), 4, 0.05, 'ratio');
});

test('the drawn region is where the filter says 95%', () => {
  const t = new Tracker();
  replay('ride', 1).slice(0, 60).forEach((r) => t.feed({ radar: r[0] === 1, a: r[1], b: r[2], c: r[3] }, 0.05));
  const [mx, my] = t.mean;
  for (const [x, y] of region(t)) {
    assert.ok(t.holds(mx + (x - mx) * 0.999, my + (y - my) * 0.999));
    assert.ok(!t.holds(mx + (x - mx) * 1.001, my + (y - my) * 1.001));
  }
});

test('the cyclist passes at the distance asked for', () => {
  for (const pass of [0.5, 1, 2, 4, 7]) {
    const c = new Cyclist(pass);
    let nearest = Infinity;
    for (let i = 0; i < 4000; i++) { c.ride(0.05); nearest = Math.min(nearest, Math.hypot(c.x, c.y)); }
    close(nearest, pass, 0.35, `pass ${pass}`);
    assert.ok(Math.abs(c.x) < 12.6 && Math.abs(c.y) < 10);
  }
});
