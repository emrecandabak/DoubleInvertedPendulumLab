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
// ---------- help only
await js(`__click('Plant')`); await sleep(300);
console.log('help', await js(`__hover(0)`)); await sleep(500);
await shot('g07_help');
ws.close(); proc.kill(); process.exit(0);
