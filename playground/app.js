import { Cyclist, Tracker, bend, read, region } from './track.js';

const $ = (id) => document.getElementById(id);
const BLUR = [1.5, 3, 5, 10, 20];
const PASS = [0.5, 1, 2, 4, 7];
const STEP = 0.05;
const REACH = 12.6;  // metres from the car to the edge of the drawing

const scene = $('scene');
const chart = $('chart');
let world;
let held = null;
let paused = false;
let news = null;     // { text, until }
let last = performance.now();
let owed = 0;

function bell() {
  return Math.sqrt(-2 * Math.log(1 - Math.random())) * Math.cos(2 * Math.PI * Math.random());
}

function start() {
  const cyclist = new Cyclist(PASS[+$('pass').value]);
  world = { cyclist, tracker: new Tracker({ push: 4 }), clock: 0, tick: 0, trail: [], rides: [], history: [], reading: null, shapes: null, misses: 0 };
  settings();
  news = null;
  for (let i = 0; i < 30; i++) step();
}

function settings() {
  const s = world.tracker.with;
  s.radarAngle = BLUR[+$('blur').value] * Math.PI / 180;
  s.wrapAngles = on('wrap');
  world.cyclist.pass = PASS[+$('pass').value];
  $('blur-says').textContent = `${BLUR[+$('blur').value]}°`;
  $('pass-says').textContent = `${PASS[+$('pass').value]} m`;
}

const on = (id) => $(id).getAttribute('aria-checked') === 'true';
const tell = (text, seconds = 5) => { news = { text, until: world.clock + seconds }; };

function step() {
  const { cyclist: c, tracker: t } = world;
  world.clock += STEP;
  world.tick++;
  if (held) {
    // The cyclist follows the finger, but no faster than 12 m/s.
    const dx = held.x - c.x;
    const dy = held.y - c.y;
    const share = Math.min(1, 12 * STEP / Math.max(Math.hypot(dx, dy), 1e-9)) * 0.5;
    c.vx = dx * share / STEP;
    c.vy = dy * share / STEP;
    c.x += dx * share;
    c.y += dy * share;
    if (Math.hypot(c.vx, c.vy) > 0.5) c.heading = Math.atan2(c.vy, c.vx);
  } else {
    c.ride(STEP);
  }

  const radar = world.tick % 2 === 1;
  const before = t.started ? [...t.mean] : null;
  if (radar ? on('radar') : on('lidar')) {
    const z = read(radar, c, t.with, bell);
    t.feed(z, t.started ? world.clock - world.fed : 0);
    world.fed = world.clock;
    if (radar) {
      world.reading = z;
      world.shapes = bend(z.a, z.b, t.with.radarRange, t.with.radarAngle);
    }
  } else if (t.started && !on('radar') && !on('lidar')) {
    t.predict(world.clock - world.fed);
    world.fed = world.clock;
  }
  if (!on('radar')) world.shapes = null;
  if (!t.started) return;

  const off = Math.hypot(c.x - t.mean[0], c.y - t.mean[1]);
  const doubt = Math.sqrt(t.spread[0][0] + t.spread[1][1]);
  const inside = t.holds(c.x, c.y);
  world.history.push({ off, doubt, inside });
  if (world.history.length > 30 / STEP) world.history.shift();
  if (world.tick % 4 === 0) {
    world.trail.push([t.mean[0], t.mean[1]]);
    world.rides.push([c.x, c.y]);
    if (world.trail.length > 25) { world.trail.shift(); world.rides.shift(); }
  }
  if (!t.with.wrapAngles && before && radar && Math.hypot(t.mean[0] - before[0], t.mean[1] - before[1]) > 2) {
    tell('The angle went from 180° to −180°, a tiny step. The filter took it for a full turn and threw its guess across the yard.', 6);
  }
}

function explain() {
  if (news && news.until > world.clock) return news.text;
  const recent = world.history.slice(-10 / STEP);
  const share = recent.filter((h) => h.inside).length / Math.max(recent.length, 1);
  const { off } = world.history.at(-1) || { off: 0 };
  if (!on('radar') && !on('lidar')) return 'No sensors. The filter keeps rolling in the last direction it knew, less sure every second.';
  if (off > 8) return 'The filter has lost the cyclist. Start over, or turn lidar on to bring it back.';
  if (!on('radar')) return 'Lidar alone gives a plain x and y. No arc, nothing to straighten, and the filter is as good as it claims.';
  const miss = world.shapes ? world.shapes.miss : 0;
  if (on('lidar')) return 'With lidar on, a bent radar reading hardly matters. That is the point of using two sensors.';
  if (share < 0.75 && recent.length > 100) {
    return `It says 95% sure, but the cyclist was in the blue region only ${Math.round(100 * share)}% of the last ten seconds. The straight line did that.`;
  }
  if (miss > 1) return `The straight outline is up to ${miss.toFixed(1)} m away from the arc it stands in for. Further from the car, the gap grows.`;
  if (+$('blur').value <= 1) return 'A sharp radar sees an arc so short that it is nearly straight. The swap costs almost nothing.';
  return `The arc and its straight stand-in differ by ${(100 * miss).toFixed(0)} cm here. Raise the angle error to bend it.`;
}

// ---------------------------------------------------------------- drawing

function fit(canvas) {
  const box = canvas.getBoundingClientRect();
  const ratio = Math.min(window.devicePixelRatio || 1, 2);
  const w = Math.round(box.width * ratio);
  const h = Math.round(box.height * ratio);
  if (canvas.width !== w || canvas.height !== h) { canvas.width = w; canvas.height = h; }
  const g = canvas.getContext('2d');
  g.setTransform(ratio, 0, 0, ratio, 0, 0);
  g.clearRect(0, 0, box.width, box.height);
  return { g, w: box.width, h: box.height };
}

function view() {
  const box = scene.getBoundingClientRect();
  const scale = Math.min(box.width / 2 / REACH, box.height / 2 / 10.3);
  const cx = box.width / 2;
  const cy = box.height / 2 - 0.6 * scale;
  return { scale, cx, cy, to: ([x, y]) => [cx + x * scale, cy - y * scale], from: (px, py) => ({ x: (px - cx) / scale, y: (cy - py) / scale }) };
}

function outline(g, points, to, close = true) {
  g.beginPath();
  points.forEach((p, i) => (i ? g.lineTo(...to(p)) : g.moveTo(...to(p))));
  if (close) g.closePath();
}

function draw() {
  const { g } = fit(scene);
  const { scale, cx, cy, to } = view();
  const { cyclist: c, tracker: t } = world;

  g.strokeStyle = 'rgba(255,255,255,.07)';
  g.fillStyle = '#8b94a5';
  g.font = '500 11px "JetBrains Mono", monospace';
  g.lineWidth = 1;
  for (const r of [4, 8, 12, 16, 20]) {
    g.beginPath(); g.arc(cx, cy, r * scale, 0, 7); g.stroke();
    if (r <= 8) g.fillText(`${r} m`, cx + 4, cy + r * scale - 4);
  }
  g.setLineDash([2, 6]);
  g.strokeStyle = 'rgba(255,255,255,.16)';
  outline(g, c.lap(), to); g.stroke();
  // The line where the angle jumps.
  if (!t.with.wrapAngles) {
    g.strokeStyle = 'rgba(255,106,94,.6)';
    g.beginPath(); g.moveTo(cx, cy); g.lineTo(0, cy); g.stroke();
    g.fillStyle = '#ff6a5e';
    g.fillText('180° | −180°', 10, cy - 6);
  }
  g.setLineDash([]);

  // The parked car, facing right, with its sensors at (0, 0).
  g.fillStyle = '#39414f';
  g.beginPath(); g.roundRect(cx - 3.4 * scale, cy - 0.9 * scale, 4.2 * scale, 1.8 * scale, 0.45 * scale); g.fill();
  g.fillStyle = '#11161e';
  g.beginPath(); g.roundRect(cx - 1.15 * scale, cy - 0.72 * scale, 0.75 * scale, 1.44 * scale, 0.2 * scale); g.fill();
  g.beginPath(); g.roundRect(cx - 3.05 * scale, cy - 0.68 * scale, 0.45 * scale, 1.36 * scale, 0.15 * scale); g.fill();

  if (world.shapes) {
    const { curve, line } = world.shapes;
    g.fillStyle = 'rgba(255,180,0,.20)'; g.strokeStyle = '#ffb400'; g.lineWidth = 2;
    outline(g, curve, to); g.fill(); g.stroke();
    g.setLineDash([7, 5]); g.strokeStyle = '#6ea0ff'; g.lineWidth = 2;
    outline(g, line, to); g.stroke();
    g.setLineDash([]);
  }
  if (t.started) {
    g.fillStyle = 'rgba(110,160,255,.30)'; g.strokeStyle = '#6ea0ff'; g.lineWidth = 1.5;
    outline(g, region(t), to); g.fill(); g.stroke();
    g.globalAlpha = 0.6;
    outline(g, world.trail, to, false); g.stroke();
    g.strokeStyle = '#fff'; g.globalAlpha = 0.3;
    outline(g, world.rides, to, false); g.stroke();
    g.globalAlpha = 1;
    const [mx, my] = to(t.mean);
    g.fillStyle = '#6ea0ff';
    g.beginPath(); g.arc(mx, my, 5, 0, 7); g.fill();
  }

  // The cyclist: two wheels and a body.
  const [x, y] = to([c.x, c.y]);
  const size = Math.max(scale, 17);
  g.save();
  g.translate(x, y); g.rotate(-c.heading);
  g.strokeStyle = '#f1f3f7'; g.lineCap = 'round'; g.lineWidth = Math.max(2, size * 0.12);
  g.beginPath(); g.moveTo(-0.85 * size, 0); g.lineTo(0.85 * size, 0); g.moveTo(0.35 * size, -0.3 * size); g.lineTo(0.35 * size, 0.3 * size); g.stroke();
  g.fillStyle = '#f1f3f7';
  g.beginPath(); g.ellipse(-0.05 * size, 0, 0.26 * size, 0.4 * size, 0, 0, 7); g.fill();
  g.restore();
  if (!world.touched) {
    g.fillStyle = '#f1f3f7'; g.font = '700 14px "Nunito Sans", sans-serif'; g.textAlign = 'center';
    g.fillText('drag me', x, y < 70 ? y + size + 18 : y - size - 8);
    g.textAlign = 'left';
  }
}

function drawChart() {
  const { g, w, h } = fit(chart);
  const top = Math.max(2, ...world.history.map((p) => Math.max(p.off, p.doubt))) * 1.08;
  const line = (key) => {
    g.beginPath();
    world.history.forEach((p, i) => {
      const px = w - (world.history.length - i) * w / (30 / STEP);
      const py = h - 2 - Math.min(p[key] / top, 1) * (h - 6);
      if (i) g.lineTo(px, py); else g.moveTo(px, py);
    });
    g.stroke();
  };
  g.strokeStyle = 'rgba(255,255,255,.12)'; g.strokeRect(0.5, 0.5, w - 1, h - 1);
  g.lineWidth = 1.6; g.strokeStyle = '#f1f3f7'; line('off');
  g.setLineDash([4, 3]); g.strokeStyle = '#6ea0ff'; line('doubt'); g.setLineDash([]);
  g.fillStyle = '#8b94a5'; g.font = '500 10px "JetBrains Mono", monospace'; g.fillText(`${top.toFixed(1)} m`, 6, 13);
}

function words() {
  const h = world.history;
  if (!h.length) return;
  const { off, doubt } = h.at(-1);
  const recent = h.slice(-10 / STEP);
  const share = recent.filter((p) => p.inside).length / recent.length;
  const metres = (v) => (v > 99 ? '99+ m' : `${v.toFixed(v < 0.995 ? 2 : 1)} m`);
  if (world.tick % 4 === 0 || paused) {
    $('off').textContent = metres(off);
    $('doubt').textContent = metres(doubt);
    $('inside').textContent = `${Math.round(100 * share)}%`;
    $('inside').className = share < 0.8 ? 'wrong' : '';
  }
  if (world.tick % 40 === 0 || (news && news.until > world.clock) || !$('says').textContent) {
    const text = explain();
    if ($('says').textContent !== text) $('says').textContent = text;
  }
}

function frame(now) {
  owed = paused ? 0 : Math.min(owed + (now - last) / 1000, 0.25);
  last = now;
  while (owed >= STEP) { step(); owed -= STEP; }
  draw(); drawChart(); words();
  requestAnimationFrame(frame);
}

// ---------------------------------------------------------------- controls

const spot = (e) => {
  const box = scene.getBoundingClientRect();
  return view().from(e.clientX - box.left, e.clientY - box.top);
};
const near = (p) => Math.hypot(p.x - world.cyclist.x, p.y - world.cyclist.y) < Math.max(1.6, 30 / view().scale);

scene.addEventListener('pointerdown', (e) => {
  const p = spot(e);
  if (!near(p)) return;
  held = p; world.touched = true;
  scene.setPointerCapture(e.pointerId);
  scene.classList.add('held');
  if (paused) $('pause').click();
  e.preventDefault();
});
scene.addEventListener('touchstart', (e) => {
  const touch = e.changedTouches[0];
  if (near(spot(touch))) e.preventDefault();
}, { passive: false });
scene.addEventListener('pointermove', (e) => {
  if (held && held.key === undefined) held = spot(e);
  else scene.classList.toggle('near', near(spot(e)));
});
const release = () => { held = null; scene.classList.remove('held'); };
scene.addEventListener('pointerup', release);
scene.addEventListener('pointercancel', release);

const ARROWS = { ArrowLeft: [-1, 0], ArrowRight: [1, 0], ArrowUp: [0, 1], ArrowDown: [0, -1] };
scene.addEventListener('keydown', (e) => {
  if (ARROWS[e.key]) {
    const from = held || world.cyclist;
    held = {
      key: true,
      x: Math.max(-REACH, Math.min(REACH, from.x + ARROWS[e.key][0])),
      y: Math.max(-9.5, Math.min(9.5, from.y + ARROWS[e.key][1])),
    };
    world.touched = true;
    e.preventDefault();
  }
  if (e.key === 'Enter' || e.key === 'Escape') { held = null; e.preventDefault(); }
});
scene.addEventListener('blur', release);

for (const id of ['radar', 'lidar', 'wrap']) {
  $(id).addEventListener('click', () => {
    $(id).setAttribute('aria-checked', String(!on(id)));
    settings();
    world.history.length = 0;
    if (id === 'wrap' && !on('wrap')) tell('Now wait until the cyclist rides behind the car, across the red line.', 9);
    if (id === 'wrap' && on('wrap')) tell('Fixed. An angle difference now always goes the short way round.');
    if (id === 'lidar' && on('lidar')) tell('Lidar gives a small, round dot of a reading. Watch the blue region shrink.');
  });
}
$('blur').addEventListener('input', () => {
  settings(); world.history.length = 0;
  const e = BLUR[+$('blur').value];
  tell(e >= 10 ? `With a ${e}° error the arc is long, and a long arc is not straight.` : `With a ${e}° error the arc is short. Short arcs are nearly straight.`);
});
$('pass').addEventListener('input', () => {
  settings();
  const d = PASS[+$('pass').value];
  tell(d <= 1 ? `Passing at ${d} m. So close, even a poor angle pins the cyclist down.` : `The cyclist now passes ${d} m in front of the sensors.`);
});
$('pause').addEventListener('click', () => { paused = !paused; $('pause').textContent = paused ? 'Go on' : 'Pause'; });
$('again').addEventListener('click', () => {
  $('blur').value = 3; $('pass').value = 3;
  for (const [id, yes] of [['radar', true], ['lidar', false], ['wrap', true]]) $(id).setAttribute('aria-checked', String(yes));
  if (paused) $('pause').click();
  release(); start();
});

start();
if (window.matchMedia('(prefers-reduced-motion: reduce)').matches) $('pause').click();
requestAnimationFrame(frame);
