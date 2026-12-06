// Captures the screenshots for the student lab guide from the running web laboratory.
import { spawn } from 'node:child_process';
import { writeFileSync, mkdirSync } from 'node:fs';
const out = process.argv[2]; mkdirSync(out, { recursive: true });
const edge = 'C:/Program Files (x86)/Microsoft/Edge/Application/msedge.exe';
const proc = spawn(edge, ['--headless=new', '--remote-debugging-port=9335', `--user-data-dir=${out}/profile3`, '--window-size=1600,900', '--hide-scrollbars', 'about:blank'], { stdio: 'ignore' });
const sleep = ms => new Promise(r => setTimeout(r, ms));
let targets; for (let i = 0; i < 60; i++) { try { targets = await (await fetch('http://127.0.0.1:9335/json/list')).json(); break; } catch { await sleep(200); } }
const ws = new WebSocket(targets.find(t => t.type === 'page').webSocketDebuggerUrl); await new Promise(r => ws.addEventListener('open', r));
let id = 0; const pending = new Map(); ws.addEventListener('message', e => { const m = JSON.parse(e.data); if (m.id && pending.has(m.id)) { pending.get(m.id)(m); pending.delete(m.id); } });
const send = (method, params = {}) => new Promise(r => { const i = ++id; pending.set(i, r); ws.send(JSON.stringify({ id: i, method, params })); });
const js = async expr => { const r = await send('Runtime.evaluate', { expression: expr, awaitPromise: true, returnByValue: true }); if (r.result?.exceptionDetails) console.log('JS ERR', expr, JSON.stringify(r.result.exceptionDetails).slice(0, 300)); return r.result?.result?.value; };
const shot = async (name, clipExpr) => {
  const p = { format: 'png' };
  if (clipExpr) { const c = await js(`(()=>{const r=(${clipExpr}).getBoundingClientRect();return {x:r.left,y:r.top,width:r.width,height:r.height,scale:1}})()`); if (c) p.clip = c; }
  const r = await send('Page.captureScreenshot', p); writeFileSync(`${out}/${name}.png`, Buffer.from(r.result.data, 'base64')); console.log('saved', name);
};
const helpers = `
window.__btn = t => [...document.querySelectorAll('button')].find(b => b.textContent.trim().includes(t));
window.__click = t => { const b = __btn(t); if (!b) throw new Error('no button ' + t); b.click(); };
window.__sel = (i, v) => { const el = document.querySelectorAll('header select')[i]; Object.getOwnPropertyDescriptor(HTMLSelectElement.prototype,'value').set.call(el, v); el.dispatchEvent(new Event('change', {bubbles:true})); };
window.__tf = v => { const el=document.querySelector('header input[type=number]'); Object.getOwnPropertyDescriptor(HTMLInputElement.prototype,'value').set.call(el,String(v)); el.dispatchEvent(new Event('input',{bubbles:true})); };
window.__exact = t => { const b=[...document.querySelectorAll('button')].find(b=>b.textContent.trim()===t); if(!b) throw new Error('no exact '+t); b.click(); };
window.__hover = (i) => { const b = [...document.querySelectorAll('span.cursor-help')][i]; b.dispatchEvent(new MouseEvent('mouseover', {bubbles:true})); return b.parentElement.textContent; };
window.__unhover = (i) => { const b = [...document.querySelectorAll('span.cursor-help')][i]; b.dispatchEvent(new MouseEvent('mouseout', {bubbles:true, relatedTarget: document.body})); };
`;
await send('Page.enable'); await send('Runtime.enable');
await send('Emulation.setDeviceMetricsOverride', { width: 1600, height: 900, deviceScaleFactor: 1.5, mobile: false });
await send('Page.navigate', { url: 'http://localhost:5173' }); await sleep(5000);
await js(helpers);
// ---------- interface tour
await shot('g01_overview');
await shot('g02_header', `document.querySelector('header')`);
await shot('g03_tab_plant', `document.querySelector('aside')`);
await js(`__click('Controller')`); await sleep(500);
await shot('g04_tab_controller', `document.querySelector('aside')`);
await js(`__click('Initial State')`); await sleep(500);
await shot('g05_tab_initial', `document.querySelector('aside')`);
await js(`__click('Forces')`); await sleep(500);
await shot('g06_tab_forces', `document.querySelector('aside')`);
await js(`__click('Plant')`); await sleep(300);
console.log('help', await js(`__hover(1)`)); await sleep(400);
await shot('g07_help');
await js(`__unhover(1)`); await sleep(200);
await shot('g08_footer', `document.querySelector('footer')`);
// ---------- Experiment 1: open loop
await js(`__sel(1, '3')`); await sleep(800);
await js(`__tf(5)`); await sleep(400);
await js(`__click('Initial State')`); await sleep(400);
await js(`__click('Perturbed')`); await sleep(800);
await shot('e1_setup');
await js(`__click('Play')`); await sleep(1300);
await shot('e1_falling');
await sleep(2500);
await shot('e1_fallen');
await js(`__click('Reset')`); await sleep(1500);
// ---------- Experiment 2: LQR
await js(`__sel(1, '0')`); await sleep(800);
await js(`__tf(20)`); await sleep(400);
await js(`__click('Perturbed')`); await sleep(800);
await js(`__click('Play')`); await sleep(4000);
await shot('e2_balanced');
await js(`__click('Forces')`); await sleep(400);
await shot('e2_forces_running', `document.querySelector('aside')`);
await js(`__click('Push →')`); await sleep(600);
await shot('e2_push');
await sleep(4000);
await shot('e2_recovered');
await js(`__exact('+0.5 m')`);
await sleep(4500);
await shot('e2_reference');
await js(`__click('Pause')`); await sleep(800);
await shot('e2_paused');
await js(`__click('Reset')`); await sleep(1500);
await js(`__click('Forces')`); await sleep(300); await js(`__exact('0.0 m')`); await sleep(300);
// ---------- Experiment 3: cascade PID

await js(`__sel(1, '1')`); await sleep(800);
await js(`__tf(20)`); await sleep(400);
await js(`__click('Controller')`); await sleep(400);
await shot('e3_tab_pid', `document.querySelector('aside')`);
await js(`__click('Initial State')`); await sleep(300);
await js(`__click('Perturbed')`); await sleep(600);
await js(`__click('Play')`); await sleep(4000);
await js(`__click('Forces')`); await sleep(400);
await js(`(()=>{const b=[...document.querySelectorAll('aside button')].find(b=>/Cart\\s*→|→\\s*Cart|Right/.test(b.textContent) && !/Pulse/.test(b.textContent)); b.click(); return b.textContent})()`).then(v => console.log('cartforce', v));
await sleep(7000);
await shot('e3_offset');
await js(`__click('Stop')`); await sleep(300);
await js(`__click('Reset')`); await sleep(1500);
// ---------- Experiment 4: swing-up
await js(`__sel(1, '2')`); await sleep(800);
await js(`__tf(15)`); await sleep(400);
await js(`__click('Initial State')`); await sleep(300);
await js(`__click('Hanging')`); await sleep(1200);
await shot('e4_setup');
await js(`__click('Controller')`); await sleep(300);
await js(`__click('Play')`); await sleep(1500);
await shot('e4_swingup');
await sleep(2200);
await shot('e4_capture');
await sleep(8000);
await shot('e4_balance');
await js(`__click('Reset')`); await sleep(1200);
// ---------- error example: run longer than the server allows
await js(`__sel(1, '0')`); await sleep(500);
await js(`__click('Initial State')`); await sleep(300); await js(`__click('Perturbed')`); await sleep(500);
await js(`(()=>{const el=document.querySelector('header input[type=number]'); Object.getOwnPropertyDescriptor(HTMLInputElement.prototype,'value').set.call(el,'900'); el.dispatchEvent(new Event('input',{bubbles:true})); })()`); await sleep(500);
await js(`__click('Play')`); await sleep(1500);
await shot('g09_error');
ws.close(); proc.kill(); process.exit(0);
