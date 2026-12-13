#pragma once
#include <Arduino.h>

const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>LineBot-S3 Debug</title>
<style>
  body{font-family:sans-serif;background:#121212;color:#eee;margin:0;padding:12px}
  .card{background:#1e1e1e;border-radius:8px;padding:12px;margin-bottom:12px;border:1px solid #333}
  h3{margin:0 0 10px;font-size:16px;color:#4fc3f7}
  .row{display:flex;gap:8px;flex-wrap:wrap;margin-bottom:8px;align-items:center}
  .stat{background:#2a2a2a;padding:6px 10px;border-radius:4px;font-size:13px}
  .dot{display:inline-block;width:10px;height:10px;border-radius:50%;background:#555;margin-left:4px;vertical-align:middle}
  .dot.on{background:#00e676;box-shadow:0 0 6px #00e676}
  .bars{display:flex;gap:8px;height:80px;align-items:flex-end;background:#181818;padding:8px;border-radius:4px}
  .bar-wrap{flex:1;display:flex;flex-direction:column;align-items:center;height:100%;justify-content:flex-end}
  .bar{width:100%;background:#00e676;transition:height 0.06s}
  .bar-lbl{font-size:11px;margin-top:4px;color:#aaa}
  input,select{width:70px;background:#2a2a2a;color:#fff;border:1px solid #444;padding:5px;border-radius:4px}
  button{background:#0288d1;color:#fff;border:none;padding:7px 12px;border-radius:4px;cursor:pointer;font-weight:bold}
  button:active{opacity:0.8}
  .btn-warn{background:#f57c00} .btn-ok{background:#388e3c} .btn-del{background:#d32f2f}
  #logBox{height:120px;overflow-y:auto;background:#111;font-family:monospace;font-size:12px;padding:6px;border-radius:4px;color:#a5d6a7}
</style>
</head>
<body>
<div class="card">
  <h3>1. Live Telemetry <span id="wsBadge" style="font-size:12px;color:#ff5252">(Disconnected)</span></h3>
  <div class="row">
    <div class="stat">State: <b id="stVal">-</b></div>
    <div class="stat">Error: <b id="errVal">0</b></div>
    <div class="stat">PWM: <b id="pwmVal">0 / 0</b></div>
    <div class="stat">Dist: <b id="distVal">0</b> cm (hits:<b id="ohVal">0</b>, scale:<b id="scVal">1.0</b>)</div>
    <div class="stat">Side: L<span id="dotL" class="dot"></span> R<span id="dotR" class="dot"></span></div>
    <div class="stat">Junc: <b id="jcVal">0</b> (Route <b id="rtVal">0/0</b>)</div>
  </div>
  <div class="bars">
    <div class="bar-wrap"><div class="bar" id="b0" style="height:0%"></div><div class="bar-lbl" id="v0">0</div></div>
    <div class="bar-wrap"><div class="bar" id="b1" style="height:0%"></div><div class="bar-lbl" id="v1">0</div></div>
    <div class="bar-wrap"><div class="bar" id="b2" style="height:0%"></div><div class="bar-lbl" id="v2">0</div></div>
    <div class="bar-wrap"><div class="bar" id="b3" style="height:0%"></div><div class="bar-lbl" id="v3">0</div></div>
    <div class="bar-wrap"><div class="bar" id="b4" style="height:0%"></div><div class="bar-lbl" id="v4">0</div></div>
  </div>
  <div id="logBox" style="margin-top:8px"></div>
</div>

<div class="card">
  <h3>2. State, Route &amp; PID Tuning</h3>
  <div class="row">
    <button class="btn-warn" onclick="setState(0)">STANDBY</button>
    <button onclick="setState(1)">CALIBRATE</button>
    <button class="btn-ok" onclick="setState(2)">LINE FOLLOW</button>
    <label style="margin-left:8px">Route <input id="inRoute" type="text" style="width:90px;text-transform:uppercase" placeholder="SLRX"></label>
    <button onclick="applyRoute()">Set Route</button>
  </div>
  <div class="row">
    <label>Kp <input id="inKp" type="number" step="0.01"></label>
    <label>Ki <input id="inKi" type="number" step="0.001"></label>
    <label>Kd <input id="inKd" type="number" step="0.01"></label>
    <label>Base <input id="inBase" type="number"></label>
    <label>Obs(cm) <input id="inObs" type="number"></label>
    <label>Thresh <input id="inThr" type="number"></label>
    <label>Line <select id="inLineBlk" style="width:95px"><option value="1">Đen (Black)</option><option value="0">Trắng (White)</option></select></label>
  </div>
  <div class="row">
    <span style="font-size:12px;color:#4fc3f7;width:100%">Obstacle 90&deg; Bypass (ObsRoute: A=Auto, L=Trái, R=Phải, N=Không né):</span>
    <label>ObsRoute <input id="inObsRoute" type="text" style="width:75px;text-transform:uppercase" placeholder="ALRN"></label>
    <label>TurnPWM <input id="inObsTPwm" type="number"></label>
    <label>90&deg;L(ms) <input id="inObs90L" type="number"></label>
    <label>90&deg;R(ms) <input id="inObs90R" type="number"></label>
    <label>TurnPar(ms,0=auto) <input id="inObsTPar" type="number"></label>
    <label>TurnIn(ms,0=auto) <input id="inObsTIn" type="number"></label>
    <label>OutPWM <input id="inObsOPwm" type="number"></label>
    <label>Out(ms) <input id="inObsOut" type="number"></label>
    <label>PassPWM <input id="inObsPPwm" type="number"></label>
    <label>Pass(ms) <input id="inObsPass" type="number"></label>
    <label>RetPWM <input id="inObsRPwm" type="number"></label>
    <label>RetMax(ms) <input id="inObsRetMax" type="number"></label>
    <label>Cross(ms,0=auto) <input id="inObsCross" type="number"></label>
    <label>AlignMax(ms,0=auto) <input id="inObsAMax" type="number"></label>
    <input id="inObsDPwm" type="hidden">
  </div>
  <div class="row">
    <span style="font-size:12px;color:#4fc3f7;width:100%">U-Turn Jump:</span>
    <label>Creep(ms) <input id="inUCreep" type="number"></label>
    <label>SpinPWM <input id="inUSpin" type="number"></label>
    <label>Align(ms) <input id="inUAlign" type="number"></label>
    <label>JuncCreep(ms) <input id="inJCreep" type="number"></label>
  </div>
  <div class="row">
    <span style="font-size:12px;color:#4fc3f7;width:100%">Junction &amp; Turn:</span>
    <label>TurnPWM <input id="inJTurnSpd" type="number"></label>
    <label>TurnMin(ms) <input id="inJTurnMin" type="number"></label>
    <label>TurnMax(ms) <input id="inJTurnMax" type="number"></label>
    <label>Cooldown(ms) <input id="inJCooldown" type="number"></label>
    <label>Gap(ms) <input id="inGapStr" type="number"></label>
  </div>
  <div class="row">
    <button onclick="applyParams()">Apply (RAM)</button>
    <button class="btn-ok" onclick="saveParams()">Save NVS</button>
    <span id="msg" style="font-size:12px;color:#ffd54f"></span>
  </div>
</div>

<div class="card">
  <h3>3. Manual Control &amp; Quick Calibrate (Thay pin)</h3>
  <div class="row">
    <label>ManualPWM <input id="inManPwm" type="number" value="140"></label>
    <button onclick="manMove(1,1)">&#9650; Tiến</button>
    <button onclick="manMove(-1,-1)">&#9660; Lùi</button>
    <button onclick="manMove(-1,1)">&#9664; Trái</button>
    <button onclick="manMove(1,-1)">&#9654; Phải</button>
    <button class="btn-warn" onclick="manStop()">Dừng</button>
  </div>
  <div class="row">
    <button onclick="manCal('start')">1. Start Read Cal</button>
    <button class="btn-ok" onclick="manCal('save')">2. Save Cal (NVS)</button>
    <button class="btn-del" onclick="manCal('cancel')">Thoát Manual</button>
    <span id="calMsg" style="font-size:12px;color:#80cbc4"></span>
  </div>
</div>

<div class="card">
  <h3>4. Event Logs (RAM Ring Buffer)</h3>
  <div class="row">
    <button onclick="location.href='/api/logs/download'">Download CSV</button>
    <button class="btn-del" onclick="clearLogs()">Clear Logs</button>
  </div>
</div>

<script>
const STATES = ['STANDBY','CALIBRATE','LINE_FOLLOW','OBSTACLE_AVOID','MANUAL'];
const EVENTS = ['NONE','TURN_LEFT','TURN_RIGHT','JUNCTION_T','CROSSROAD','LINE_LOST','AVOID_START','AVOID_END','JUNC_DETECTED','ROUTE_STOP'];
let lastSeq = 0;

function connectWs(){
  const ws = new WebSocket('ws://' + location.host + '/ws');
  ws.onopen = () => { document.getElementById('wsBadge').textContent='(Connected)'; document.getElementById('wsBadge').style.color='#00e676'; };
  ws.onclose = () => { document.getElementById('wsBadge').textContent='(Disconnected)'; document.getElementById('wsBadge').style.color='#ff5252'; setTimeout(connectWs,1500); };
  ws.onmessage = (e) => {
    const d = JSON.parse(e.data);
    document.getElementById('stVal').textContent = STATES[d.st] ?? d.st;
    document.getElementById('errVal').textContent = d.err;
    document.getElementById('pwmVal').textContent = d.pL + ' / ' + d.pR;
    document.getElementById('distVal').textContent = (d.dist !== undefined) ? Number(d.dist).toFixed(1) : '-';
    document.getElementById('ohVal').textContent = d.oh ?? 0;
    document.getElementById('scVal').textContent = (d.sc !== undefined) ? Number(d.sc).toFixed(2) : '1.00';
    document.getElementById('dotL').className = 'dot' + (d.sL ? ' on' : '');
    document.getElementById('dotR').className = 'dot' + (d.sR ? ' on' : '');
    document.getElementById('jcVal').textContent = d.jc ?? 0;
    document.getElementById('rtVal').textContent = (d.ri ?? 0) + '/' + (d.rl ?? 0);
    if(d.s) d.s.forEach((v,i)=>{
      document.getElementById('b'+i).style.height = Math.min(100, Math.round(v/10))+'%';
      document.getElementById('v'+i).textContent = v;
    });
    if(d.ev && d.evSeq && d.evSeq !== lastSeq){
      lastSeq = d.evSeq;
      const box = document.getElementById('logBox');
      box.innerHTML += `[${(d.ts/1000).toFixed(2)}s] ${EVENTS[d.ev] || d.ev} (jc=${d.jc ?? 0}, err=${d.err})<br>`;
      box.scrollTop = box.scrollHeight;
    }
  };
}

function loadParams(){
  fetch('/api/params').then(r=>r.json()).then(d=>{
    document.getElementById('inKp').value = d.Kp;
    document.getElementById('inKi').value = d.Ki;
    document.getElementById('inKd').value = d.Kd;
    document.getElementById('inBase').value = d.baseSpeed;
    document.getElementById('inObs').value = d.obstacleCm;
    document.getElementById('inThr').value = d.lineThreshold;
    if(d.obsTurnPwm !== undefined) document.getElementById('inObsTPwm').value = d.obsTurnPwm;
    if(d.obsTurn90L !== undefined) document.getElementById('inObs90L').value = d.obsTurn90L;
    if(d.obsTurn90R !== undefined) document.getElementById('inObs90R').value = d.obsTurn90R;
    if(d.obsDrivePwm !== undefined) document.getElementById('inObsDPwm').value = d.obsDrivePwm;
    if(d.obsOutMs !== undefined) document.getElementById('inObsOut').value = d.obsOutMs;
    if(d.obsPassMs !== undefined) document.getElementById('inObsPass').value = d.obsPassMs;
    if(d.uCreepMs !== undefined) document.getElementById('inUCreep').value = d.uCreepMs;
    if(d.uSpinSpd !== undefined) document.getElementById('inUSpin').value = d.uSpinSpd;
    if(d.uAlignMs !== undefined) document.getElementById('inUAlign').value = d.uAlignMs;
    if(d.juncCreepMs !== undefined) document.getElementById('inJCreep').value = d.juncCreepMs;
    if(d.lineIsBlack !== undefined) document.getElementById('inLineBlk').value = String(d.lineIsBlack);
    if(d.obsRetMax !== undefined) document.getElementById('inObsRetMax').value = d.obsRetMax;
    if(d.obsCrossMs !== undefined) document.getElementById('inObsCross').value = d.obsCrossMs;
    if(d.juncTurnSpd !== undefined) document.getElementById('inJTurnSpd').value = d.juncTurnSpd;
    if(d.juncTurnMin !== undefined) document.getElementById('inJTurnMin').value = d.juncTurnMin;
    if(d.juncTurnMax !== undefined) document.getElementById('inJTurnMax').value = d.juncTurnMax;
    if(d.juncCooldown !== undefined) document.getElementById('inJCooldown').value = d.juncCooldown;
    if(d.gapStraight !== undefined) document.getElementById('inGapStr').value = d.gapStraight;
    if(d.obsOutPwm !== undefined) document.getElementById('inObsOPwm').value = d.obsOutPwm;
    if(d.obsPassPwm !== undefined) document.getElementById('inObsPPwm').value = d.obsPassPwm;
    if(d.obsRetPwm !== undefined) document.getElementById('inObsRPwm').value = d.obsRetPwm;
    if(d.obsTurnPar !== undefined) document.getElementById('inObsTPar').value = d.obsTurnPar;
    if(d.obsTurnIn !== undefined) document.getElementById('inObsTIn').value = d.obsTurnIn;
    if(d.obsAlignMax !== undefined) document.getElementById('inObsAMax').value = d.obsAlignMax;
    if(d.obsRoute !== undefined) document.getElementById('inObsRoute').value = d.obsRoute;
    if(d.route !== undefined) document.getElementById('inRoute').value = d.route;
  });
}

function applyParams(){
  const body = new URLSearchParams({
    Kp: document.getElementById('inKp').value,
    Ki: document.getElementById('inKi').value,
    Kd: document.getElementById('inKd').value,
    baseSpeed: document.getElementById('inBase').value,
    obstacleCm: document.getElementById('inObs').value,
    lineThreshold: document.getElementById('inThr').value,
    obsTurnPwm: document.getElementById('inObsTPwm').value,
    obsTurn90L: document.getElementById('inObs90L').value,
    obsTurn90R: document.getElementById('inObs90R').value,
    obsDrivePwm: document.getElementById('inObsOPwm').value,
    obsOutPwm: document.getElementById('inObsOPwm').value,
    obsPassPwm: document.getElementById('inObsPPwm').value,
    obsRetPwm: document.getElementById('inObsRPwm').value,
    obsTurnPar: document.getElementById('inObsTPar').value,
    obsTurnIn: document.getElementById('inObsTIn').value,
    obsAlignMax: document.getElementById('inObsAMax').value,
    obsRoute: document.getElementById('inObsRoute').value,
    obsOutMs: document.getElementById('inObsOut').value,
    obsPassMs: document.getElementById('inObsPass').value,
    uCreepMs: document.getElementById('inUCreep').value,
    uSpinSpd: document.getElementById('inUSpin').value,
    uAlignMs: document.getElementById('inUAlign').value,
    juncCreepMs: document.getElementById('inJCreep').value,
    lineIsBlack: document.getElementById('inLineBlk').value,
    obsRetMax: document.getElementById('inObsRetMax').value,
    obsCrossMs: document.getElementById('inObsCross').value,
    juncTurnSpd: document.getElementById('inJTurnSpd').value,
    juncTurnMin: document.getElementById('inJTurnMin').value,
    juncTurnMax: document.getElementById('inJTurnMax').value,
    juncCooldown: document.getElementById('inJCooldown').value,
    gapStraight: document.getElementById('inGapStr').value
  });
  return fetch('/api/params', {method:'POST', body}).then(r=>r.text()).then(t=>document.getElementById('msg').textContent=t);
}

function applyRoute(){
  const body = new URLSearchParams({ route: document.getElementById('inRoute').value });
  return fetch('/api/route', {method:'POST', body}).then(r=>r.text()).then(t=>document.getElementById('msg').textContent=t);
}

async function saveParams(){
  await applyParams();
  await applyRoute();
  const t = await fetch('/api/params/save', {method:'POST'}).then(r=>r.text());
  document.getElementById('msg').textContent = t;
}

function manMove(dl, dr){
  const p = parseInt(document.getElementById('inManPwm').value || '140', 10);
  fetch('/api/manual', {method:'POST', body: new URLSearchParams({l: dl*p, r: dr*p, dur: 450})});
}
function manStop(){
  fetch('/api/manual', {method:'POST', body: new URLSearchParams({l: 0, r: 0, dur: 0})});
}
function manCal(cmd){
  fetch('/api/manual/cal', {method:'POST', body: new URLSearchParams({cmd})}).then(r=>r.text()).then(t=>document.getElementById('calMsg').textContent=t);
}

function setState(st){
  fetch('/api/state', {method:'POST', body: new URLSearchParams({state: st})});
}

function clearLogs(){
  fetch('/api/logs/clear', {method:'POST'}).then(()=>{ document.getElementById('logBox').innerHTML=''; });
}

loadParams();
connectWs();
</script>
</body>
</html>
)rawliteral";
