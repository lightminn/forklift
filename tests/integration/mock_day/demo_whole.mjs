// TEST ONLY: a person's whole day on the console's page, against deploy/slurm/mock_demo.sbatch with MOCK_PAGE=whole through a
// tunnel (or a hub here): drive, make the map by itself with one STOP in it, mark the pallet and the drop place, move it with one
// STOP while it is carried, then move it again from there. Counts the presses and leaves a picture of each screen.
//   PLAYWRIGHT_CORE=<folder> PUT='<command that has the pallet put down>' node demo_whole.mjs PORT OUT ["x y deg" ...]
// The places, m m deg, each the pallet's front face and the way the forks go in: where it is, then each place it is moved to.
// PAGE_FROM=move: the map is there already. PAGE_KIND=aisle|trailer: what stands round the places, chosen on the last card, its
// numbers left as the page measured them. PAGE_STOP=0: no STOP on the way. PAGE_BY=operating: [정비] is told
// first that the operating run moves the pallets (deploy/slurm/mock_ops.sbatch MOCK_PAGE=1).
import { execSync } from 'child_process';
import fs from 'fs';
import { createRequire } from 'module';

const { chromium } = createRequire(import.meta.url)(process.env.PLAYWRIGHT_CORE);
const [port, out, ...given] = process.argv.slice(2);
const places = given.length > 1 ? given : ['4.19 -1.5 -25', '7.25 -0.8 20'];
const browser = await chromium.launch({ headless: true, executablePath: process.env.CHROME ?? '/usr/bin/google-chrome-stable' });
const page = await (await browser.newContext({ viewport: { width: 1600, height: 900 }, locale: 'ko-KR' })).newPage();
page.on('pageerror', (e) => console.log('PAGE ERROR', e.message));
const t0 = Date.now();
let presses = 0;
const say = (...a) => console.log(((Date.now() - t0) / 1000).toFixed(1), ...a);
const title = async () => (await page.locator('#card h2').innerText()).trim();
const shot = (what) => page.screenshot({ path: `${out}/${what}.png` }).catch((e) => say('  no picture', what, e.message.split('\n')[0]));
async function press(act) {
  await page.locator(`[data-act="${act}"]`).first().click({ timeout: 30000 });
  say(`press ${presses += 1}: ${act}`);
}
let was = '';
async function shows(words, waitS, goon = null) { // goon: the button that goes on where it stopped by itself on the way
  const end = Date.now() + waitS * 1000;
  for (;;) {
    const c = await title().catch(() => was);
    if (c !== was) say('  card:', was = c);
    if (words.some((w) => c.includes(w))) return;
    if (goon && await page.locator('#press .go[data-act="start_clear"]').count()) { // the operating run's first start: the forks are empty
      await press('start_clear');
      await page.waitForTimeout(3000);
    }
    if (goon && await page.locator(`#press .go[data-act="${goon}"]`).count()) {
      say('  STOPPED BY ITSELF:', (await page.locator('#card').innerText()).replace(/\s+/g, ' ').slice(0, 200));
      await shot(`by_itself_${presses}`);
      await press(goon);
      await page.waitForTimeout(3000);
    }
    if (Date.now() > end) throw new Error(`not ${JSON.stringify(words)} in ${waitS} s but: ${(await page.locator('#card').innerText()).replace(/\s+/g, ' ')}`);
    await page.waitForTimeout(200);
  }
}
async function stop(goon, what) {
  await page.keyboard.press('Escape');
  await page.locator(`#press .go[data-act="${goon}"]`).waitFor({ timeout: 30000 });
  say('STOP');
  await page.waitForTimeout(500);
  await shot(what);
  await press(goon);
}
async function mark(at) { // a press on the map at the front face, dragged the way the forks go in
  const [x, y, deg] = at.split(' ').map(Number), a = (deg * Math.PI) / 180;
  const to = await page.evaluate(async ([px, py, qx, qy]) => {
    const { worldToScreen } = await import('/js/mapview.js');
    const m = document.querySelector('#map'), r = m.getBoundingClientRect();
    return [[px, py], [qx, qy]].map(([u, v]) => { const [i, j] = worldToScreen(window.page.S.view, m.clientWidth, m.clientHeight, u, v); return [i + r.left, j + r.top]; });
  }, [x, y, x + Math.cos(a), y + Math.sin(a)]);
  await page.mouse.move(...to[0]);
  await page.mouse.down();
  await page.mouse.move(...to[1], { steps: 8 });
  await page.mouse.up();
  say(`press ${presses += 1}: the map at ${at}`);
}
async function drive() {
  await press('drive');
  await shows(['직접 몰고'], 90);
  for (const key of ['KeyW', 'KeyS']) {
    await page.keyboard.down(key);
    await page.waitForTimeout(1200);
    await page.keyboard.up(key);
    await page.waitForTimeout(1200);
  }
  await shot('2_drive');
  await press('home');
}
async function survey() {
  await press('map');
  await press('auto');
  await shows(['둘러보고 있습니다'], 120);
  await page.waitForTimeout(12000);
  await shot('3_survey');
  await stop('surveyon', '4_survey_stop');
  await shows(['둘러보고 있습니다'], 60);
  await shows(['그리고 있습니다', '다 됐습니다'], 1200, 'surveyon');
  await shot('5_drawing');
  await shows(['다 됐습니다'], 900);
  await page.waitForTimeout(1000);
  await shot('6_map_done');
}
async function move(from, to, k, stopIt) {
  await shows(['팔레트가 있는 자리'], 120);
  await page.waitForTimeout(1500);
  await mark(from);
  await shows(['내릴 곳을 누르세요'], 10);
  await mark(to);
  await shows(['이대로 옮길까요'], 10);
  await shot(`${k}_marked`);
  if (process.env.PAGE_KIND) {
    await page.locator(`[data-kind="${process.env.PAGE_KIND}"]`).click();
    await page.waitForTimeout(1000);
    say(`press ${presses += 1}: ${process.env.PAGE_KIND}, measured`, JSON.stringify(await page.locator('[data-gap]').evaluateAll((all) => all.map((e) => [e.dataset.gap, e.value]))), (await page.locator('[data-live="kind"]').allInnerTexts()).join(' '));
    await shot(`${k}_kind`);
  }
  await press('start');
  await shows(['맞추고 있습니다', '포크를 넣고', '팔레트를 들고'], 600, 'goon');
  await shot(`${k}_in`);
  await shows(['내릴 곳으로'], 600, 'goon');
  await page.waitForTimeout(6000);
  await shot(`${k}_carrying`);
  if (stopIt) await stop('goon', `${k}_carry_stop`);
  await shows(['다 옮겼습니다'], 900, 'goon');
  await shot(`${k}_done`);
}
let code = 0;
try {
  await page.goto(`http://127.0.0.1:${port}/?test`);
  await page.waitForTimeout(2000);
  await shot('1_home');
  if (process.env.PAGE_FROM !== 'move') {
    await drive();
    await survey();
  }
  if (process.env.PAGE_BY) {
    await press('care');
    await page.locator(`[data-by="${process.env.PAGE_BY}"]`).click();
    say(`press ${presses += 1}: moved by ${process.env.PAGE_BY}`);
    await page.waitForTimeout(500);
    await press('care');
  }
  if (process.env.PUT) execSync(process.env.PUT, { stdio: 'inherit' });
  await press(process.env.PAGE_FROM === 'move' ? 'move' : 'adopt');
  for (let k = 0; k + 1 < places.length; k += 1) {
    if (k) await press('anew');
    await move(places[k], places[k + 1], `7_${k + 1}`, k === 0 && process.env.PAGE_STOP !== '0');
  }
} catch (e) {
  say('STOPPED', e.message);
  await shot('stopped');
  code = 1;
}
say(`${presses} presses, exit ${code}`);
await browser.close();
process.exit(code);
