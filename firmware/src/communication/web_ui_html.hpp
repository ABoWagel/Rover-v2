#pragma once
// The control page served by the ESP32. Fully self-contained: no CDN, no fonts, no images,
// because the phone is on the ESP's own Wi-Fi and has no internet while connected.
static const char WEB_UI_HTML[] = R"HTML(<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1, user-scalable=no">
<title>Rover Gripper</title>
<style>
  :root { --bg:#f4f5f7; --card:#ffffff; --text:#14181f; --muted:#667085; --accent:#1769e0; --track:#d9dde4; --ok:#18a058; --bad:#d92d20; }
  @media (prefers-color-scheme: dark) {
    :root { --bg:#0f1115; --card:#181b21; --text:#f1f3f6; --muted:#98a2b3; --accent:#4c9bff; --track:#2b303a; --ok:#3ccb7f; --bad:#ff6b5e; }
  }
  * { box-sizing:border-box; }
  body { margin:0; font-family:system-ui,-apple-system,Segoe UI,Roboto,sans-serif; background:var(--bg); color:var(--text);
         min-height:100vh; display:flex; justify-content:center; padding:16px; }
  main { width:100%; max-width:440px; background:var(--card); border-radius:18px; padding:22px 20px 26px; align-self:flex-start; }
  header { display:flex; justify-content:space-between; align-items:center; }
  h1 { font-size:18px; margin:0; font-weight:650; }
  .conn { display:flex; align-items:center; gap:7px; font-size:13px; color:var(--muted); }
  #dot { width:10px; height:10px; border-radius:50%; background:var(--bad); }
  #dot.ok { background:var(--ok); }
  .readout { text-align:center; margin:26px 0 6px; }
  .big { font-size:64px; font-weight:700; font-variant-numeric:tabular-nums; line-height:1; }
  .big small { font-size:22px; font-weight:500; color:var(--muted); margin-left:4px; }
  .label { color:var(--muted); font-size:13px; margin-top:6px; }
  .jaws { position:relative; height:46px; margin:22px 0 28px; }
  .jaw { position:absolute; top:0; bottom:0; width:calc(50% - var(--half, 20px)); background:var(--accent); opacity:.85; transition:width .12s linear; }
  .jaw.left  { left:0;  border-radius:10px 4px 4px 10px; }
  .jaw.right { right:0; border-radius:4px 10px 10px 4px; }
  .row { display:flex; justify-content:space-between; align-items:baseline; font-size:14px; margin-bottom:8px; }
  .row b { font-variant-numeric:tabular-nums; }
  input[type=range] { -webkit-appearance:none; appearance:none; width:100%; height:44px; background:transparent; margin:0; touch-action:none; }
  input[type=range]::-webkit-slider-runnable-track { height:8px; border-radius:4px; background:var(--track); }
  input[type=range]::-moz-range-track { height:8px; border-radius:4px; background:var(--track); }
  input[type=range]::-webkit-slider-thumb { -webkit-appearance:none; width:34px; height:34px; border-radius:50%; background:var(--accent); margin-top:-13px; border:3px solid var(--card); box-shadow:0 1px 4px rgba(0,0,0,.35); }
  input[type=range]::-moz-range-thumb { width:28px; height:28px; border-radius:50%; background:var(--accent); border:3px solid var(--card); }
  input[type=range]:disabled { opacity:.4; }
  .ends { display:flex; justify-content:space-between; color:var(--muted); font-size:12px; margin-top:2px; }
</style>
</head>
<body>
<main>
  <header>
    <h1>Gripper</h1>
    <div class="conn"><span id="dot"></span><span id="connText">connecting...</span></div>
  </header>

  <div class="readout">
    <div class="big"><span id="cur">--</span><small>mm</small></div>
    <div class="label">current width</div>
  </div>

  <div class="jaws" id="jaws"><div class="jaw left"></div><div class="jaw right"></div></div>

  <div class="row"><span>Target width</span><b><span id="tgt">--</span> mm</b></div>
  <input id="slider" type="range" min="0" max="60" step="0.5" value="0" disabled>
  <div class="ends"><span><span id="lo">0</span> mm closed</span><span>open <span id="hi">60</span> mm</span></div>
</main>

<script>
const $ = id => document.getElementById(id);
const slider = $('slider');
let ready = false, busy = false, polling = false, failures = 0;
let pending = null, timer = null, lastSent = 0, holdUntil = 0;
let minMm = 0, maxMm = 60;

function setConn(ok) {
  failures = ok ? 0 : failures + 1;
  const up = failures < 2;
  $('dot').className = up ? 'ok' : '';
  $('connText').textContent = up ? 'connected' : 'connection lost';
}

async function api(path, opts) {
  const ctl = new AbortController();
  const t = setTimeout(() => ctl.abort(), 1500);
  try {
    const r = await fetch(path, Object.assign({ cache: 'no-store', signal: ctl.signal }, opts));
    if (!r.ok) throw new Error('http ' + r.status);
    return await r.json();
  } finally { clearTimeout(t); }
}

function render(s) {
  minMm = s.min; maxMm = s.max;
  $('cur').textContent = s.width.toFixed(1);
  const frac = Math.max(0, Math.min(1, (s.width - s.min) / ((s.max - s.min) || 1)));
  $('jaws').style.setProperty('--half', (8 + frac * 52) + 'px');   // gap between the jaws grows with the width
  if (!ready) {
    slider.min = s.min; slider.max = s.max; slider.disabled = false;
    $('lo').textContent = s.min; $('hi').textContent = s.max;
    ready = true;
  }
  // Follow the device unless the user is touching the slider (or just released it).
  if (Date.now() > holdUntil) { slider.value = s.target; $('tgt').textContent = Number(s.target).toFixed(1); }
}

async function poll() {
  if (polling || busy) return;
  polling = true;
  try { render(await api('/api/gripper/status')); setConn(true); }
  catch (e) { setConn(false); }
  polling = false;
}

function send(mm) {
  pending = mm;
  if (!timer) timer = setTimeout(flush, Math.max(0, 100 - (Date.now() - lastSent)));
}

async function flush() {
  timer = null;
  if (pending === null) return;
  if (busy) { timer = setTimeout(flush, 40); return; }
  busy = true;
  const mm = pending; pending = null; lastSent = Date.now();
  try { render(await api('/api/gripper/width?mm=' + mm, { method: 'POST' })); setConn(true); }
  catch (e) { setConn(false); }
  busy = false;
  if (pending !== null && !timer) timer = setTimeout(flush, 100);
}

slider.addEventListener('input', () => {
  holdUntil = Date.now() + 800;
  $('tgt').textContent = Number(slider.value).toFixed(1);
  send(slider.value);                       // throttled to ~10 requests per second
});
slider.addEventListener('change', () => {   // finger released: make sure the final value is sent
  holdUntil = Date.now() + 800;
  send(slider.value);
});

poll();
setInterval(poll, 250);
</script>
</body>
</html>
)HTML";
