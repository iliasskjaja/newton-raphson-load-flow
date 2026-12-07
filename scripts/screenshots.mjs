// Regenerates the README screenshots of the web tool with headless Chrome.
//   npm i puppeteer-core && node scripts/screenshots.mjs /path/to/chrome
// (serves docs/ on a local port while it runs)
import puppeteer from 'puppeteer-core';
import http from 'node:http';
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const root = path.join(path.dirname(fileURLToPath(import.meta.url)), '..', 'docs');
const types = { '.html': 'text/html', '.js': 'text/javascript', '.css': 'text/css', '.json': 'application/json' };
const server = http.createServer((req, res) => {
  const f = path.join(root, req.url.split('?')[0] === '/' ? 'index.html' : decodeURIComponent(req.url.split('?')[0]));
  if (!f.startsWith(root) || !fs.existsSync(f)) { res.statusCode = 404; return res.end(); }
  res.setHeader('content-type', types[path.extname(f)] || 'application/octet-stream'); res.end(fs.readFileSync(f));
}).listen(8799);
const browser = await puppeteer.launch({ executablePath: process.argv[2] || '/usr/bin/google-chrome', args: ['--no-sandbox'], headless: 'new' });
const page = await browser.newPage();
await page.setViewport({ width: 1440, height: 900, deviceScaleFactor: 1.5 });
const wait = ms => new Promise(r => setTimeout(r, ms));
const out = n => path.join(root, 'figures', n);
async function open(q) { await page.goto('http://localhost:8799/index.html?' + q, { waitUntil: 'networkidle0' }); await wait(700); }
await open('lang=en&case=ieee14'); await page.screenshot({ path: out('studio_ieee14.png'), clip: { x: 0, y: 0, width: 1440, height: 900 } });
await open('lang=en&case=ieee14&tab=step');
await page.$eval('#st-range', e => { e.value = 1; e.dispatchEvent(new Event('input', { bubbles: true })); }); await wait(400);
const stepEl = await page.$('.panel'); await stepEl.screenshot({ path: out('studio_step.png'), captureBeyondViewport: true });
await open('lang=en&case=ieee14&tab=n1'); await (await page.$('.panel')).screenshot({ path: out('studio_n1.png') });
await open('lang=en&case=ieee14&tab=methods'); await (await page.$('.panel')).screenshot({ path: out('studio_methods.png') });
await open('lang=en&case=ieee30&tab=pv'); await page.screenshot({ path: out('studio_ieee30.png'), clip: { x: 0, y: 0, width: 1440, height: 900 } });
await (await page.$('.panel')).screenshot({ path: out('studio_pv.png') });
await open('lang=fr&case=ieee14&lam=1.8'); await page.screenshot({ path: out('studio_fr_load.png'), clip: { x: 0, y: 0, width: 1440, height: 900 } });
await browser.close(); server.close();
