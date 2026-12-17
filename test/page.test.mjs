import fs from 'fs'; import path from 'path';
import { JSDOM } from 'jsdom';
import * as THREE0 from 'three';
const dir = process.argv[2] || new URL('../public', import.meta.url).pathname;
const runFor = +(process.argv[3] || 60000);
const html = fs.readFileSync(path.join(dir, 'index.html'), 'utf8');
const dom = new JSDOM(html.replace(/<script[\s\S]*?<\/script>/g, ''), { runScripts: 'outside-only', url: 'https://example.test/', pretendToBeVisual: true });
const w = dom.window, errors = [];
w.addEventListener('error', (e) => errors.push('error: ' + (e.error && e.error.stack || e.message)));
const ctx = new Proxy({}, { get: (t, k) => (k in t ? t[k] : (k === 'createRadialGradient' || k === 'createLinearGradient') ? () => ({ addColorStop() {} }) : (k === 'measureText' ? () => ({ width: 10 }) : () => {})), set: (t, k, v) => { t[k] = v; return true; } });
w.HTMLCanvasElement.prototype.getContext = () => ctx;
w.HTMLDialogElement.prototype.showModal = function () { this.open = true; };
w.HTMLDialogElement.prototype.close = function () { if (!this.open) return; this.open = false; this.dispatchEvent(new w.Event('close')); };
w.matchMedia = () => ({ matches: false, addEventListener() {} });
w.fetch = async (u) => new Response(fs.readFileSync(path.join(dir, String(u).replace(/^\//, ''))));
w.createImageBitmap = async () => ({ width: 4096, height: 2731, close() {} });
Object.assign(w, { DecompressionStream, Response, Blob, TextDecoder, devicePixelRatio: 1 });
w.Element.prototype.setPointerCapture = () => {};
const THREE = { ...THREE0, WebGLRenderer: class { constructor() { this.domElement = w.document.createElement('canvas'); this.capabilities = { getMaxAnisotropy: () => 8 }; this.calls = 0; this.debug = {}; this.shadowMap = {}; } setPixelRatio() {} setSize() {} render() { this.calls++; } setClearColor() {} } };
w.__THREE = THREE;
const origErr = console.error; w.console.error = (...a) => errors.push('console: ' + a.map(String).join(' '));
w.eval(fs.readFileSync(path.join(dir, 'core.js'), 'utf8'));
const scripts = [...html.matchAll(/<script type="module">([\s\S]*?)<\/script>/g)].map((m) => m[1]);
const page = scripts[0].replace(/^import \* as THREE from .*$/m, 'const THREE = window.__THREE;');
try { w.eval(page); } catch (e) { errors.push('eval: ' + e.stack); }
const $ = (id) => w.document.getElementById(id);
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
for (let i = 0; i < 400 && $('load'); i++) await sleep(100); if ($('load')) { console.log('STUCK', errors); process.exit(1); }
console.log('loaded:', !$('load'), 'setup open:', $('setup').open, 'load text:', $('load') ? $('load-t').textContent : '');
console.log('aircraft options:', $('s-ac').options.length, 'routes:', $('s-rt').options.length, 'pred:', $('s-pred').textContent.slice(0, 160));
// choose a flight
const pick = (process.argv[4] || 'm400:dhi-hospital').split(':');
$('s-ac').value = pick[0]; $('s-ac').dispatchEvent(new w.Event('change')); $('s-hub').value = pick[1].split('-')[0]; $('s-hub').dispatchEvent(new w.Event('change')); $('s-rt').value = pick[1]; $('s-rt').dispatchEvent(new w.Event('change'));
if (process.argv[5]) { $('s-wx').value = process.argv[5]; $('s-wx').dispatchEvent(new w.Event('change')); }
if (process.argv[6]) { $('s-rules').checked = true; $('s-rules').dispatchEvent(new w.Event('change')); }
await sleep(50);
console.log('payload set to', $('s-pay').value, '| pred:', $('s-pred').textContent.slice(0, 200));
console.log('rules note:', $('s-rulenote').hidden ? '(none)' : $('s-rulenote').textContent);
$('setup-f').dispatchEvent(new w.Event('submit', { cancelable: true }));
$('speeds').querySelector('[data-v="64"]').click();
const t0 = Date.now(); let lastPh = '';
while (Date.now() - t0 < runFor) {
  await sleep(500);
  const ph = $('m-ph').textContent + ' | ' + $('h-mode').textContent;
  if (ph !== lastPh) { lastPh = ph; console.log(((Date.now() - t0) / 1000).toFixed(1) + 's', 'phase:', ph, '| alt', $('h-alt').textContent, '| batt', $('m-batt').textContent, '| t', $('m-t').textContent, '| warn:', $('warn').textContent.slice(0, 80)); }
  if ($('deb').open) break;
}
const debOk = $('deb').open;
console.log('debrief open:', $('deb').open, '|', $('deb-h').textContent, '|', $('deb-p').textContent);
console.log('stats:', $('deb-s').textContent.replace(/\s+/g, ' '));
console.log('compare:', $('deb-cmp').textContent);
console.log('events:', $('ev').textContent.slice(0, 300));
console.log('labels:', w.document.querySelectorAll('.lab').length, 'radio:', $('m-r1').textContent, $('m-r2').textContent);
console.log('rules:', $('deb-rules').textContent.replace(/\s+/g, ' ').slice(0, 600));
$('fl-acPrice').value = '20000'; $('fl-setPrice').value = '1500'; $('fl-crew').value = '120'; $('fl-acPrice').dispatchEvent(new w.Event('input'));
console.log('fleet:', $('fl-out').textContent.replace(/\s+/g, ' ').slice(0, 600));
// camera modes, manual keys
for (const b of $('cams').children) b.click();
$('d-again').click(); await sleep(300);
w.dispatchEvent(new w.KeyboardEvent('keydown', { code: 'KeyW' })); await sleep(1500);
console.log('manual after key:', $('b-man').getAttribute('aria-pressed'), 'mode:', $('h-mode').textContent, 'alt', $('h-alt').textContent);
w.dispatchEvent(new w.KeyboardEvent('keyup', { code: 'KeyW' }));
console.log('ERRORS:', errors.length ? errors.slice(0, 8).join('\n') : 'none'); if (errors.length || !debOk) process.exit(1);
process.exit(0);
