// Opens the page at phone and desktop size, presses every control and fails on any error.
//   node tests/browser.mjs          SHOTS=folder keeps the screenshots
import assert from 'node:assert/strict';
import { createReadStream, existsSync, mkdirSync } from 'node:fs';
import { createServer } from 'node:http';
import { extname, join } from 'node:path';
import { fileURLToPath } from 'node:url';
import { chromium } from 'playwright';

const ROOT = fileURLToPath(new URL('../playground/', import.meta.url));
const KINDS = { '.html': 'text/html', '.js': 'text/javascript', '.css': 'text/css', '.png': 'image/png', '.json': 'application/json' };
const server = createServer((request, answer) => {
  const file = join(ROOT, request.url === '/' ? 'index.html' : request.url.split('?')[0]);
  if (!existsSync(file)) return answer.writeHead(404).end();
  answer.writeHead(200, { 'content-type': KINDS[extname(file)] || 'text/plain' });
  createReadStream(file).pipe(answer);
}).listen(0);
const address = `http://127.0.0.1:${server.address().port}/`;
const shots = process.env.SHOTS;
if (shots) mkdirSync(shots, { recursive: true });

const browser = await chromium.launch(process.env.CHROME ? { executablePath: process.env.CHROME, args: ['--no-sandbox'] } : {});
for (const [name, width, height] of [['desktop', 1360, 820], ['phone', 390, 844]]) {
  const page = await browser.newPage({ viewport: { width, height }, hasTouch: name === 'phone', isMobile: name === 'phone' });
  const errors = [];
  page.on('pageerror', (e) => errors.push(String(e)));
  page.on('console', (m) => { if (m.type() === 'error') errors.push(m.text()); });
  await page.goto(address);
  await page.waitForTimeout(1500);
  if (shots) await page.screenshot({ path: join(shots, `${name}.png`) });

  assert.equal(await page.evaluate(() => document.documentElement.scrollWidth - innerWidth), 0, `${name}: scrolls sideways`);
  const small = await page.$$eval('button, input[type=range]', (all) => all.filter((b) => b.offsetHeight > 0 && b.offsetHeight < 44).map((b) => b.id));
  assert.deepEqual(small, [], `${name}: too small to touch`);

  const canvas = page.locator('canvas').first();
  const box = await canvas.boundingBox();
  await page.mouse.move(box.x + box.width / 2, box.y + box.height / 2);
  await page.mouse.down();
  await page.mouse.move(box.x + box.width * 0.7, box.y + box.height * 0.6, { steps: 8 });
  await page.mouse.up();
  await canvas.focus();
  for (const key of ['ArrowLeft', 'ArrowUp', 'ArrowRight', 'ArrowDown', 'Enter', 'Escape']) await page.keyboard.press(key);

  for (const slider of await page.locator('input[type=range]').all()) {
    for (const key of ['Home', 'End', 'ArrowLeft']) { await slider.press(key); await page.waitForTimeout(120); }
  }
  const buttons = await page.locator('button').count();
  for (const round of [1, 2]) {
    for (let i = 0; i < buttons; i++) {
      const button = page.locator('button').nth(i);
      if (await button.isVisible() && await button.isEnabled()) { await button.click(); await page.waitForTimeout(round * 80); }
    }
  }
  await page.waitForTimeout(500);
  if (shots) await page.screenshot({ path: join(shots, `${name}-after.png`), fullPage: true });
  assert.ok((await page.locator('[role=status]').first().textContent()).trim().length > 10, `${name}: no line of text`);
  assert.deepEqual(errors, [], `${name}: errors on the page`);
  console.log(`${name}: ${buttons} buttons and every slider pressed, no errors`);
  await page.close();
}
await browser.close();
server.close();
