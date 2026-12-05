# -*- coding: utf-8 -*-
"""HTML UI for the RC controller (single page)."""

HTML = r"""<!DOCTYPE html>
<html lang="ja">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0, user-scalable=no">
<title>Pico 2 W RC Controller</title>
<style>
  * { box-sizing: border-box; margin: 0; padding: 0; }
  html, body { touch-action: none; overscroll-behavior: none; }
  body { font-family: system-ui, -apple-system, "Segoe UI", Roboto, sans-serif; background: #1b1f27; color: #e8ecf3; min-height: 100vh; display: flex; flex-direction: column; align-items: center; padding: 12px; gap: 12px; user-select: none; -webkit-user-select: none; }
  h1 { font-size: 18px; letter-spacing: .5px; }
  #conn { font-size: 12px; padding: 3px 10px; border-radius: 999px; background: #333; }
  #conn.ok { background: #1e6b3a; }
  #conn.err { background: #7a2d2d; }
  #status { font-size: 13px; font-variant-numeric: tabular-nums; background: #10141b; border: 1px solid #2c3542; border-radius: 8px; padding: 6px 12px; min-width: 240px; text-align: center; }
  #stage { display: flex; gap: 24px; align-items: center; }
  .stickwrap { display: flex; flex-direction: column; align-items: center; gap: 6px; }
  .stick { position: relative; width: 160px; height: 160px; border-radius: 50%; background: radial-gradient(circle at 50% 35%, #2b3442, #171c25 70%); border: 2px solid #3a4554; touch-action: none; }
  .stick.active { border-color: #5b93e8; box-shadow: 0 0 14px rgba(91,147,232,.35); }
  .stick .knob { position: absolute; left: 50%; top: 50%; width: 64px; height: 64px; margin: -32px 0 0 -32px; border-radius: 50%; background: radial-gradient(circle at 40% 35%, #5b93e8, #2f6fd0 70%); box-shadow: 0 3px 8px rgba(0,0,0,.5); pointer-events: none; }
  .label { font-size: 12px; color: #8a97a8; }
  #speedwrap { display: flex; align-items: center; gap: 10px; border: 1px solid #2c3542; background: #10141b; border-radius: 8px; padding: 8px 14px; }
  #spd { width: 200px; accent-color: #2f6fd0; }
  #spdVal { min-width: 34px; text-align: right; }
  #stopBtn { border: 1px solid #b34; background: #7a1f1f; color: #fff; padding: 10px 26px; border-radius: 10px; font-size: 14px; font-weight: bold; cursor: pointer; }
  .note { font-size: 11px; color: #6d7989; text-align: center; }
</style>
</head>
<body>
  <h1>Pico 2 W RC Controller</h1>
  <div id="conn">接続待ち...</div>
  <div id="status">Vx: 0.00 | Vy: 0.00 | 旋回: 0.00</div>
  <div id="stage">
    <div class="stickwrap">
      <div id="Lstick" class="stick"><div class="knob"></div></div>
      <div class="label">並進</div>
    </div>
    <div class="stickwrap">
      <div id="Rstick" class="stick"><div class="knob"></div></div>
      <div class="label">旋回</div>
    </div>
  </div>
  <div id="speedwrap">
    <span class="label">速度</span>
    <input type="range" id="spd" min="0" max="1" step="0.01" value="0.5">
    <span class="label" id="spdVal">50%</span>
  </div>
  <button id="stopBtn">全停止</button>
  <button id="resetHeadingBtn">基準リセット</button>
  <button id="faceInitialBtn">初期向きへ</button>
  <p class="note">指/マウスでドラッグして操作。速度は全モード共通。初期向きへで起動時の向きに戻る。</p>
<script>
const THROTTLE = 16;
const FALLBACK_MS = 100;
const DEAD = 0.08;
let lastTime = 0, lastFetch = 0;
let ws = null;
const L = { active:false, x:0, y:0 };
const R = { active:false, x:0, y:0 };
const $ = id => document.getElementById(id);
function clamp(v,m,M){ return Math.max(m, Math.min(M, v)); }
function dead(v){ return Math.abs(v) < DEAD ? 0 : v; }
function setupStick(el, st){
  el.addEventListener('pointerdown', e => {
    st.active = true; el.classList.add('active');
    try { el.setPointerCapture(e.pointerId); } catch(_){}
    onDrag(e, el, st);
  });
  el.addEventListener('pointermove', e => { if (st.active) onDrag(e, el, st); });
  const end = () => {
    if (!st.active) return;
    st.active = false; st.x = 0; st.y = 0;
    el.classList.remove('active');
    el.querySelector('.knob').style.transform = 'translate(0,0)';
    send(0, 0, 0, true);
  };
  el.addEventListener('pointerup', end);
  el.addEventListener('pointercancel', end);
}
function onDrag(e, el, st){
  const r = el.getBoundingClientRect();
  const rad = r.width / 2;
  let dx = e.clientX - (r.left + rad);
  let dy = e.clientY - (r.top + rad);
  const d = Math.hypot(dx, dy);
  if (d > rad){ dx = dx * rad / d; dy = dy * rad / d; }
  el.querySelector('.knob').style.transform = 'translate(' + dx + 'px,' + dy + 'px)';
  st.x = clamp(dx / rad, -1, 1);
  st.y = clamp(-dy / rad, -1, 1);
}
const spdEl = $('spd'), spdValEl = $('spdVal');
spdEl.addEventListener('input', () => { spdValEl.textContent = Math.round(spdEl.value * 100) + '%'; });
function send(vx, vy, om, force){
  const now = performance.now();
  if (!force && now - lastTime < THROTTLE) return;
  lastTime = now;
  const spd = parseFloat(spdEl.value);
  const s = vx.toFixed(2) + ',' + vy.toFixed(2) + ',' + om.toFixed(2) + ',' + spd.toFixed(2);
  $('status').textContent = 'Vx: ' + vx.toFixed(2) + ' | Vy: ' + vy.toFixed(2) + ' | 旋回: ' + om.toFixed(2) + ' | 速度: ' + spd.toFixed(2);
  const viaWs = ws && ws.readyState === WebSocket.OPEN;
  if (viaWs){ ws.send(s); }
  if (location.protocol.indexOf('http') === 0){
    if (force || (!viaWs && now - lastFetch >= FALLBACK_MS)){
      lastFetch = now;
      fetch('/cmd?vx=' + vx.toFixed(2) + '&vy=' + vy.toFixed(2) + '&om=' + om.toFixed(2) + '&spd=' + spd.toFixed(2)).catch(()=>{});
    }
  }
}
function loop(){
  let vx = dead(L.active ? L.x : 0);
  let vy = dead(L.active ? L.y : 0);
  let om = dead(R.active ? R.x : 0);
  send(vx, vy, om);
  requestAnimationFrame(loop);
}
function setConn(cls, text){ $('conn').className = cls; $('conn').textContent = text; }
function connect(){
  if (location.protocol.indexOf('http') !== 0){ setConn('err', 'オフライン(プレビュー)'); return; }
  try { ws = new WebSocket((location.protocol === 'https:' ? 'wss://' : 'ws://') + location.host + '/ws'); }
  catch(_){ setConn('err', '接続不可'); return; }
  ws.onopen = () => setConn('ok', '接続OK');
  ws.onclose = () => { setConn('err', '接続断・再接続中'); setTimeout(connect, 500); };
  ws.onerror = () => { try{ ws.close(); }catch(_){} };
}
$('stopBtn').addEventListener('click', () => {
  L.active=false; R.active=false; L.x=0; L.y=0; R.x=0; R.y=0;
  document.querySelectorAll('.stick .knob').forEach(k => k.style.transform='translate(0,0)');
  send(0,0,0,true);
});
$('resetHeadingBtn').addEventListener('click', () => {
  fetch('/reset_heading').catch(()=>{});
});
$('faceInitialBtn').addEventListener('click', () => {
  fetch('/face_initial').catch(()=>{});
});
window.addEventListener('blur', () => send(0, 0, 0, true));
window.addEventListener('beforeunload', () => { try{ send(0,0,0,true); }catch(_){} });
setupStick($('Lstick'), L);
setupStick($('Rstick'), R);
connect();
requestAnimationFrame(loop);
</script>
</body>
</html>"""