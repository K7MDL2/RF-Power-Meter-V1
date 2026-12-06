#pragma once
#include <pgmspace.h>

// K7MDL Teensy 4.1 Azimuth Rotator Web UI (modeled on PyroRotator).
// 100% self-contained (no external fonts/CDNs) for offline shack LAN use.
// Endpoints:
//   GET /api/status
//   GET /api/goto?az=<deg>
//   GET /api/jog?delta=<deg>
//   GET /api/preset?n=<1..8>
//   GET /api/stop
const char ROTOR_INDEX_HTML[] PROGMEM = R"HTML(<!DOCTYPE html>
<html lang="en"><head>
<meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>K7MDL Rotator</title>
<style>
:root{--bg:#0a0a0c;--panel:#131318;--panel2:#17171e;--line:#2a2a32;--org:#ff4a1c;--txt:#e8e8ea;--dim:#7d7d88;--ok:#3ad17a;--warn:#f5b041;--scale:1}
*{box-sizing:border-box}
html,body{margin:0;height:100%}
body{background:var(--bg);background-image:linear-gradient(rgba(255,255,255,.018) 1px,transparent 1px),linear-gradient(90deg,rgba(255,255,255,.018) 1px,transparent 1px);background-size:26px 26px;color:var(--txt);font-family:ui-monospace,SFMono-Regular,Consolas,monospace;font-size:calc(14px * var(--scale))}
.wrap{width:min(100%,calc(540px * var(--scale)));min-width:240px;max-width:100%;margin:0 auto;padding:clamp(8px,2vw,16px);transition:opacity .25s;resize:horizontal;overflow:auto}
.wrap.stale .tele,.wrap.stale .scope{opacity:.45}
header{display:flex;align-items:center;flex-wrap:wrap;gap:8px;padding:4px 2px 12px}
h1{font-size:clamp(14px,calc(19px * var(--scale)),28px);margin:0;letter-spacing:2px;color:var(--org)}
.sub{color:var(--dim);font-size:clamp(9px,calc(11px * var(--scale)),14px);letter-spacing:1px}
.hgrp{margin-left:auto;display:flex;align-items:center;gap:6px}
.pill{font-size:clamp(9px,calc(11px * var(--scale)),14px);letter-spacing:1px;padding:4px 9px;border-radius:999px;border:1px solid var(--line);background:var(--panel);color:var(--dim);white-space:nowrap}
.pill b{color:var(--ok);font-weight:600}
.pill.warn b{color:var(--warn)}
.pill.lost b{color:var(--org)}
.tbtn{padding:4px 8px;border:1px solid var(--line);background:var(--panel);color:var(--dim);border-radius:8px;font-size:clamp(10px,calc(11px * var(--scale)),14px);cursor:pointer}
.tbtn:hover{color:var(--txt)}
.tele{display:grid;grid-template-columns:repeat(auto-fit,minmax(140px,1fr));gap:8px;margin-bottom:10px}
.card{background:var(--panel);border:1px solid var(--line);border-radius:12px;padding:10px 12px}
.lbl{color:var(--dim);font-size:clamp(9px,calc(10px * var(--scale)),13px);letter-spacing:2px}
.big{font-size:clamp(24px,calc(38px * var(--scale)),56px);font-weight:700;line-height:1.05;font-variant-numeric:tabular-nums;margin-top:2px}
.big .u{font-size:.46em;color:var(--dim);font-weight:500}
.meta{font-size:clamp(9px,calc(11px * var(--scale)),14px);color:var(--dim);margin-top:4px}
.meta b{color:var(--txt);font-weight:500}
.scope{position:relative;background:var(--panel);border:1px solid var(--line);border-radius:14px;padding:8px;margin-bottom:10px;resize:vertical;overflow:hidden;min-height:160px}
svg{display:block;width:min(100%,calc(340px * var(--scale)));margin:0 auto;height:auto;cursor:crosshair;touch-action:none}
.ring{fill:none;stroke:var(--line);stroke-width:1.2}
.ring.rim{stroke:#3a3a44;stroke-width:1.6}
.spoke{stroke:var(--line);stroke-width:1;opacity:.6}
.ct{fill:var(--dim);font:600 12px ui-monospace,monospace;text-anchor:middle;dominant-baseline:central}
.beam{stroke:var(--org);stroke-width:2.5;stroke-linecap:round}
.tgtl{stroke:var(--warn);stroke-width:1.6;stroke-dasharray:4 4}
.lim{stroke:#553030;stroke-width:2;stroke-dasharray:2 3}
.cur{fill:var(--org)}
.tgt{fill:none;stroke:var(--warn);stroke-width:1.8}
.stat{text-align:center;font-size:11px;letter-spacing:1px;color:var(--ok);min-height:16px;margin-top:4px}
.stat.mov{color:var(--org)}
.stat.err{color:var(--warn)}
.ctrl{display:flex;flex-direction:column;gap:10px}
.row{display:flex;gap:8px}
input,button{font-family:inherit;font-size:14px;border-radius:9px;border:1px solid var(--line);background:var(--panel2);color:var(--txt);padding:10px}
input{flex:1;text-align:center}
button{cursor:pointer}
button:hover{border-color:#444452}
.go{flex:0 0 84px;background:var(--org);color:#0a0a0c;border-color:var(--org);font-weight:700}
.jog{display:grid;grid-template-columns:repeat(4,1fr);gap:8px}
.pre{display:grid;grid-template-columns:repeat(4,1fr);gap:8px}
.pre button{font-size:12px;padding:8px 4px;color:var(--dim)}
.pre button:hover{color:var(--txt)}
.stop{background:#2a0d06;border-color:var(--org);color:var(--org);font-weight:700;letter-spacing:2px;padding:13px;width:100%}
.foot{margin-top:14px;border-top:1px solid var(--line);padding-top:10px;display:flex;flex-wrap:wrap;gap:6px 14px;font-size:11px;color:var(--dim)}
.foot b{color:var(--txt);font-weight:500}
body.kiosk .ctrl{display:none}
#toast{position:fixed;left:50%;bottom:16px;transform:translateX(-50%);background:var(--panel);border:1px solid var(--org);padding:8px 14px;border-radius:9px;font-size:12px;opacity:0;pointer-events:none;transition:.2s}
#toast.show{opacity:1}
.ov{position:fixed;inset:0;background:rgba(0,0,0,.78);display:none;align-items:center;justify-content:center;z-index:30;padding:16px}
.ov.show{display:flex}
.ovb{background:var(--panel);border:1px solid var(--org);border-radius:14px;padding:18px;max-width:340px;width:100%;display:flex;flex-direction:column;gap:8px}
.ovb h3{margin:0;color:var(--org);font-size:15px;letter-spacing:1px}
.ovb p{margin:0;color:var(--dim);font-size:12px}
.ovb button:disabled{opacity:.38;cursor:not-allowed;filter:grayscale(.6)}
.ovb .brow2{display:flex;gap:8px}
#pwdErr{color:var(--org);font-size:12px;min-height:15px}
</style></head><body>
<div class="wrap" id="wrap">
<header>
  <div><h1>K7MDL ROTATOR</h1><div class="sub">TEENSY 4.1 &bull; UDP + ROTCTLD</div></div>
  <div class="hgrp">
    <div class="pill" id="ctrlPill">CTRL <b id="ctrl">--</b></div>
    <button class="tbtn" id="szDn" title="Smaller UI">-</button>
    <button class="tbtn" id="szUp" title="Larger UI">+</button>
    <button class="tbtn" id="pwdBtn" title="Change login password">PWD</button>
    <button class="tbtn" id="kioskBtn" title="Toggle read-only monitor mode">MON</button>
  </div>
</header>

<div class="tele">
  <div class="card">
    <div class="lbl">AZIMUTH</div>
    <div class="big"><span id="az">---.-</span><span class="u">&deg;</span></div>
    <div class="meta">TARGET <b id="taz">---</b>&deg; &bull; RAW <b id="raw">---.-</b>&deg;</div>
  </div>
  <div class="card">
    <div class="lbl">STATUS</div>
    <div class="big" style="font-size:24px;margin-top:8px" id="dir">IDLE</div>
    <div class="meta">SPD <b id="spd">IDLE</b> &bull; ADC <b id="cnt">---</b> (<b id="vdc">-.--</b>V)</div>
  </div>
</div>

<div class="scope">
  <svg id="dial" viewBox="0 0 260 260" aria-label="Azimuth compass">
    <circle class="ring rim" cx="130" cy="130" r="106"/>
    <circle class="ring" cx="130" cy="130" r="70"/>
    <circle class="ring" cx="130" cy="130" r="35"/>
    <line class="spoke" x1="130" y1="24" x2="130" y2="236"/>
    <line class="spoke" x1="24" y1="130" x2="236" y2="130"/>
    <line class="spoke" x1="55" y1="55" x2="205" y2="205"/>
    <line class="spoke" x1="205" y1="55" x2="55" y2="205"/>
    <text class="ct" x="130" y="13">N</text><text class="ct" x="247" y="130">E</text>
    <text class="ct" x="130" y="247">S</text><text class="ct" x="13" y="130">W</text>
    <line class="lim" id="limCcw" x1="130" y1="130" x2="130" y2="24"/>
    <line class="lim" id="limCw" x1="130" y1="130" x2="130" y2="24"/>
    <line class="tgtl" id="tgtLine" x1="130" y1="130" x2="130" y2="24"/>
    <circle class="tgt" id="tgtDot" cx="130" cy="24" r="6"/>
    <line class="beam" id="curLine" x1="130" y1="130" x2="130" y2="24"/>
    <circle class="cur" id="curDot" cx="130" cy="24" r="5"/>
    <circle cx="130" cy="130" r="4" fill="#e8e8ea"/>
  </svg>
  <div class="stat" id="sstat">CONNECTING...</div>
</div>

<div class="ctrl">
  <div class="row">
    <input id="azIn" type="number" min="0" max="360" step="1" placeholder="Target Az (0-360)">
    <button class="go" id="goBtn">GO</button>
  </div>
  <div class="jog">
    <button onclick="jog(-15)">-15&deg;</button>
    <button onclick="jog(-5)">-5&deg;</button>
    <button onclick="jog(5)">+5&deg;</button>
    <button onclick="jog(15)">+15&deg;</button>
  </div>
  <div class="pre" id="preGrid"></div>
  <button class="stop" onclick="cmd('/api/stop','STOPPED')">STOP ROTOR</button>
</div>

<div class="foot">
  <span>IP <b id="ip">--</b></span>
  <span>LIMITS <b id="lims">--</b></span>
  <span>OFF <b id="off">0</b>&deg;</span>
  <span>UP <b id="up">--</b></span>
</div>
</div>
<div id="toast"></div>
<div class="ov" id="pwdOv"><div class="ovb">
  <h3 id="pwdTitle">SET NEW PASSWORD</h3>
  <p id="pwdSub">Default password (0000) must be changed on first login.</p>
  <label id="pCurLbl" style="display:none;font-size:11px;color:var(--dim)">CURRENT PASSWORD</label>
  <input id="pCur" type="password" maxlength="128" autocomplete="current-password" placeholder="Enter current password" style="display:none">
  <label style="font-size:11px;color:var(--dim)">NEW PASSWORD (4-24 chars, no spaces)</label>
  <input id="pNew" type="password" maxlength="128" autocomplete="new-password" placeholder="Enter new password">
  <label style="font-size:11px;color:var(--dim)">CONFIRM NEW PASSWORD</label>
  <input id="pCnf" type="password" maxlength="128" autocomplete="new-password" placeholder="Re-enter new password">
  <div id="pwdErr"></div>
  <div class="brow2">
    <button class="go" style="flex:1" id="pwdSave" disabled>SAVE PASSWORD</button>
    <button id="pwdCancel" style="display:none">CANCEL</button>
  </div>
</div></div>
<script>
const $=id=>document.getElementById(id);
let toastT,lastOk=0,kiosk=location.search.includes('kiosk=1');
let uiScale=parseFloat(localStorage.getItem('rotor_scale')||'1')||1;
function applyScale(s){uiScale=Math.min(1.8,Math.max(0.6,Math.round(s*10)/10));document.documentElement.style.setProperty('--scale',uiScale);try{localStorage.setItem('rotor_scale',uiScale);}catch(e){}}
applyScale(uiScale);
$('szDn').onclick=()=>applyScale(uiScale-0.1);
$('szUp').onclick=()=>applyScale(uiScale+0.1);
if(kiosk)document.body.classList.add('kiosk');
$('kioskBtn').onclick=()=>{kiosk=!kiosk;document.body.classList.toggle('kiosk',kiosk);$('kioskBtn').textContent=kiosk?'CTRL':'MON';};
if(kiosk)$('kioskBtn').textContent='CTRL';
function toast(m){const t=$('toast');t.textContent=m;t.classList.add('show');clearTimeout(toastT);toastT=setTimeout(()=>t.classList.remove('show'),2200);}
function pt(deg,r){const a=(deg-90)*Math.PI/180;return[130+r*Math.cos(a),130+r*Math.sin(a)];}
function setVec(lineId,dotId,deg,r){const[x,y]=pt(deg,r);$(lineId).setAttribute('x2',x.toFixed(1));$(lineId).setAttribute('y2',y.toFixed(1));if(dotId){$(dotId).setAttribute('cx',x.toFixed(1));$(dotId).setAttribute('cy',y.toFixed(1));}}
async function cmd(url,okMsg){try{const r=await fetch(url);const txt=await r.text();if(!r.ok)toast(txt||'REJECTED');else if(okMsg)toast(okMsg);}catch(e){toast('OFFLINE');}}
function jog(d){cmd('/api/jog?delta='+d,(d>0?'+':'')+d+' deg');}
$('goBtn').onclick=()=>{const v=parseFloat($('azIn').value);if(!isNaN(v))cmd('/api/goto?az='+v.toFixed(1),'GOTO '+v.toFixed(1));};
$('azIn').onkeydown=e=>{if(e.key==='Enter')$('goBtn').click();};
$('dial').onclick=e=>{if(kiosk)return;const rc=$('dial').getBoundingClientRect();const x=(e.clientX-rc.left)/rc.width*260-130,y=(e.clientY-rc.top)/rc.height*260-130;let a=(Math.atan2(y,x)*180/Math.PI+90+360)%360;$('azIn').value=Math.round(a);cmd('/api/goto?az='+a.toFixed(1),'GOTO '+Math.round(a));};
let presetsInit=false;
async function poll(){
  try{
    const r=await fetch('/api/status',{cache:'no-store'});
    if(!r.ok)throw 0;
    const d=await r.json();
    lastOk=Date.now();
    $('wrap').classList.remove('stale');
    $('az').textContent=d.az.toFixed(1);
    $('taz').textContent=d.taz.toFixed(0);
    $('raw').textContent=d.raw.toFixed(1);
    $('dir').textContent=d.dir;
    $('spd').textContent=d.speed;
    $('cnt').textContent=d.counts;
    $('vdc').textContent=d.volts.toFixed(2);
    $('ctrl').textContent=d.control;
    $('ctrlPill').className='pill'+(d.interlock?' lost':d.control!=='WEB'?' warn':'');
    $('ip').textContent=d.ip;
    $('lims').textContent=d.ccwLim+'..'+d.cwLim;
    $('off').textContent=d.offset;
    $('up').textContent=d.uptime;
    setVec('curLine','curDot',d.az,98);
    setVec('tgtLine','tgtDot',d.taz,98);
    setVec('limCcw',null,d.ccwLim,106);
    setVec('limCw',null,d.cwLim,106);
    const st=$('sstat');
    if(d.interlock){st.textContent='RECOVERY INTERLOCK ACTIVE';st.className='stat err';}
    else if(d.stalled){st.textContent='STALL TIMEOUT - MOTOR STOPPED';st.className='stat err';}
    else if(d.moving){st.textContent='MOVING '+d.dir+' ('+d.speed+')';st.className='stat mov';}
    else{st.textContent='READY'+(d.control!=='WEB'?' \u2022 '+d.control:'');st.className='stat';}
    if(d.mustChangePwd&&!$('pwdOv').classList.contains('show'))openPwdModal(true);
    if(!presetsInit&&Array.isArray(d.presets)){
      presetsInit=true;
      $('preGrid').innerHTML=d.presets.map((p,i)=>`<button onclick="cmd('/api/preset?n=${i+1}','P${i+1}: ${p}&deg;')">P${i+1} ${p}&deg;</button>`).join('');
    }
  }catch(e){
    if(Date.now()-lastOk>2500){$('wrap').classList.add('stale');$('sstat').textContent='CONNECTION LOST';$('sstat').className='stat err';$('ctrlPill').className='pill lost';}
  }
}
let pwdForced=false;
function openPwdModal(forced){
  pwdForced=!!forced;
  $('pwdTitle').textContent=pwdForced?'SET NEW PASSWORD':'CHANGE PASSWORD';
  $('pwdSub').textContent=pwdForced?'Default password (0000) must be changed on first login.':'Enter your current password and choose a new one (4-24 chars).';
  $('pCurLbl').style.display=pwdForced?'none':'block';
  $('pCur').style.display=pwdForced?'none':'block';
  $('pwdCancel').style.display=pwdForced?'none':'inline-block';
  $('pCur').value='';$('pNew').value='';$('pCnf').value='';$('pwdErr').textContent='';
  validatePwd();
  $('pwdOv').classList.add('show');
  (pwdForced?$('pNew'):$('pCur')).focus();
}
function validatePwd(){
  const c=pwdForced?'0000':$('pCur').value,n=$('pNew').value,f=$('pCnf').value;
  let err='',ok=true;
  if(!pwdForced&&c.length===0){ok=false;}
  else if(n.length===0&&f.length===0){ok=false;}
  else if(n.length<4||n.length>24){ok=false;err='Password must be 4-24 characters ('+n.length+' entered)';}
  else if(/\s/.test(n)){ok=false;err='No spaces allowed';}
  else if(n==='0000'){ok=false;err='Cannot reuse default password 0000';}
  else if(f.length===0){ok=false;}
  else if(n!==f){ok=false;err='Passwords do not match';}
  $('pwdErr').textContent=err;
  $('pwdSave').disabled=!ok;
  return ok;
}
async function savePwd(){
  if(!validatePwd())return;
  const c=pwdForced?'0000':$('pCur').value,n=$('pNew').value;
  $('pwdSave').disabled=true;
  try{
    const r=await fetch('/api/passwd?cur='+encodeURIComponent(c)+'&new='+encodeURIComponent(n));
    if(!r.ok){$('pwdErr').textContent=await r.text()||'Failed';validatePwd();return;}
    $('pwdOv').classList.remove('show');toast('Password saved — please sign in with new password');setTimeout(()=>location.reload(),800);
  }catch(e){$('pwdErr').textContent='Network error';validatePwd();}
}
$('pwdBtn').onclick=()=>openPwdModal(false);
$('pwdCancel').onclick=()=>$('pwdOv').classList.remove('show');
$('pwdSave').onclick=savePwd;
['pCur','pNew','pCnf'].forEach(id=>$(id).addEventListener('input',validatePwd));
$('pCur').onkeydown=e=>{if(e.key==='Enter')$('pNew').focus();};
$('pNew').onkeydown=e=>{if(e.key==='Enter')$('pCnf').focus();};
$('pCnf').onkeydown=e=>{if(e.key==='Enter')savePwd();};
poll();setInterval(poll,500);
</script></body></html>
)HTML";
