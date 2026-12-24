// TEST ONLY: the order sheet's presses on the console's own page (docs/plans/2026-12-23-final-demo-order.md), from
// [조사 모드] to '위치 잡힘': every wait is for the words the sheet says the screen shows. Each step prints its seconds.
//   PLAYWRIGHT_CORE=<folder> node demo_page.mjs PORT OUT [NAME]
import fs from 'fs';
import { createRequire } from 'module';

const { chromium } = createRequire(import.meta.url)(process.env.PLAYWRIGHT_CORE);
const [port, out, name = 'demo'] = process.argv.slice(2);
const browser = await chromium.launch({ headless: true, executablePath: process.env.CHROME ?? '/usr/bin/google-chrome-stable' });
const page = await (await browser.newContext({ viewport: { width: 1600, height: 900 }, locale: 'ko-KR' })).newPage();
page.on('pageerror', (e) => console.log('PAGE ERROR', e.message));
const steps = [];
let n = 0;
const text = async (sel) => (await page.locator(sel).isVisible()) ? (await page.locator(sel).innerText()).trim().replace(/\s+/g, ' ') : '';
const shot = (what) => page.screenshot({ path: `${out}/page_${String(++n).padStart(2, '0')}_${what}.png` });
async function shows(sel, words, waitS) { // words: a part of the text, or a list of which one is enough
  const any = [words].flat(), end = Date.now() + waitS * 1000;
  let got = '';
  for (;;) {
    got = await text(sel);
    if (any.some((w) => got.includes(w))) return got;
    if (Date.now() > end) {
      await shot('stopped');
      throw new Error(`${sel} did not show ${JSON.stringify(any)} in ${waitS} s but: ${got} | why: ${await text('#hub-why')} ${await text('#why-banner')} | hub: ${await text('#hub-line')} ${await text('#hub-msg')}`);
    }
    await page.waitForTimeout(100);
  }
}
async function step(what, fn) {
  const t0 = Date.now(), saw = await fn();
  steps.push({ what, s: (Date.now() - t0) / 1000, saw });
  console.log(new Date().toTimeString().slice(0, 8), what, `${steps.at(-1).s.toFixed(1)} s`, saw ?? '');
}
const press = (sel, waitS = 30) => page.locator(sel).click({ timeout: waitS * 1000 });
const surveyButton = (label) => `#survey-buttons button:text-is("${label}")`;
const lease = async (on) => {
  if ((await page.locator('#lease').getAttribute('aria-pressed') === 'true') !== on) await press('#lease');
  await page.waitForFunction((want) => document.querySelector('#lease').getAttribute('aria-pressed') === String(want), on, { timeout: 10000 });
};

const from = process.env.PAGE_FROM ?? 'survey'; // 'drive': the map is built already
let code = 0;
try {
  await page.goto(`http://127.0.0.1:${port}/old`);
  if (from === 'survey') {
  await step('조사 이름, 자동 탐사 체크, [조사 모드]', async () => {
    await page.locator('#hub-survey-name').fill(name);
    await page.locator('#hub-survey-explore').check();
    await press('#hub-survey-go');
    await page.locator('#tab-tele').click();
    return shows('#survey-explorer', '자동 탐사 준비됨', 120);
  });
  await shot('ready');
  await step('[조종 권한 받기]', () => lease(true));
  await step('[조사 시작]', async () => {
    await press(surveyButton('조사 시작'));
    return shows('#survey-explorer', '[자동 탐사] 를 누르면', 60);
  });
  await step('[자동 탐사]', async () => {
    await press(surveyButton('자동 탐사'));
    return shows('#survey-explorer', '자동 탐사 중', 60);
  });
  await page.waitForTimeout(8000);
  await shot('exploring');
  await step('자동 탐사가 끝나 돌아옴', async () => {
    const got = await shows('#survey-explorer', ['자동 탐사 끝', '자동 탐사가 멈췄습니다'], 1200);
    if (!got.includes('자동 탐사 끝')) throw new Error(got);
    return got;
  });
  await shot('explored');
  await step('[조종 권한 받기], 3 초, [조사 끝]', async () => {
    await lease(true);
    await page.waitForTimeout(3000);
    await press(surveyButton('조사 끝'));
    return shows('#survey-result', '기록 완료', 30);
  });
  await shot('recorded');
  await step('[지도 만들기]', async () => {
    await press(surveyButton('지도 만들기'));
    return shows('#hub-build-line', ['지도 완성', '지도를 만들지 못함'], 1200);
  });
  await shot('built');
  }
  await step('[이 지도로 이동 모드]', async () => {
    await press('#hub-build-drive');
    await page.locator('#tab-tele').click();
    await page.locator('#goto').waitFor({ state: 'visible', timeout: 120000 });
    return shows('#hub-line', '실행 중', 60);
  });
  await step('[조종 권한 받기], [수동 조종 시작], [조종 준비]', async () => {
    await lease(true);
    await press('#t-enter');
    for (let k = 0; k < 30 && await text('#t-arm') !== '조종 준비 풀기'; k += 1) {
      if (await page.locator('#t-arm').isEnabled()) await press('#t-arm'); // armed already, the same button lets go of it
      await page.waitForTimeout(1500);
    }
    return shows('#t-arm', '조종 준비 풀기', 1);
  });
  await step("'MCU 시계 확인 중' 이 사라짐", async () => {
    await page.waitForFunction(() => !document.body.innerText.includes('시계 확인 중'), null, { timeout: 90000 });
  });
  await step('W 1 초, S 1 초', async () => {
    for (const key of ['w', 's']) {
      await page.keyboard.down(key);
      await page.waitForTimeout(1000);
      await page.keyboard.up(key);
      await page.waitForTimeout(1500);
    }
  });
  await step('[수동 조종 끝내기], [조종 권한 반납], 위치 잡힘', async () => {
    await press('#t-exit');
    await lease(false);
    return shows('#goto-state', '위치 잡힘', 90);
  });
  await shot('placed');
} catch (e) {
  console.log('STOPPED', e.message);
  code = 1;
}
fs.writeFileSync(`${out}/page_steps.json`, JSON.stringify(steps, null, 1));
await browser.close();
process.exit(code);
