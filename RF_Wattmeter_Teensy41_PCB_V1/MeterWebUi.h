#pragma once
#include <pgmspace.h>

// K7MDL Teensy 4.1 RF Wattmeter & Band Decoder Web Monitor UI.
// 100% self-contained (no external fonts/CDNs) for offline shack LAN use.
// Endpoints:
//   GET /
//   GET /api/status
const char METER_INDEX_HTML[] PROGMEM = R"HTML(<!DOCTYPE html>
<html lang="en"><head>
<meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>K7MDL RF Wattmeter</title>
<style>
:root{--bg:#0a0a0c;--panel:#131318;--panel2:#17171e;--line:#2a2a32;--org:#ff4a1c;--txt:#e8e8ea;--dim:#7d7d88;--ok:#3ad17a;--warn:#f5b041;--bad:#ff3b30;--scale:1}
*{box-sizing:border-box}
html,body{margin:0;height:100%}
body{background:var(--bg);background-image:linear-gradient(rgba(255,255,255,.018) 1px,transparent 1px),linear-gradient(90deg,rgba(255,255,255,.018) 1px,transparent 1px);background-size:26px 26px;color:var(--txt);font-family:ui-monospace,SFMono-Regular,Consolas,monospace;font-size:calc(14px * var(--scale))}
.wrap{width:min(100%,calc(600px * var(--scale)));min-width:260px;max-width:100%;margin:0 auto;padding:clamp(8px,2vw,16px);transition:opacity .25s;resize:horizontal;overflow:auto}
.wrap.stale .grid,.wrap.stale .bars,.wrap.stale .aux{opacity:.45}
header{display:flex;align-items:center;flex-wrap:wrap;gap:8px;padding:4px 2px 12px}
h1{font-size:clamp(14px,calc(19px * var(--scale)),28px);margin:0;letter-spacing:2px;color:var(--org)}
.sub{color:var(--dim);font-size:clamp(9px,calc(11px * var(--scale)),14px);letter-spacing:1px}
.hgrp{margin-left:auto;display:flex;align-items:center;gap:6px}
.pill{font-size:clamp(9px,calc(11px * var(--scale)),14px);letter-spacing:1px;padding:4px 9px;border-radius:999px;border:1px solid var(--line);background:var(--panel);color:var(--dim);white-space:nowrap}
.pill b{color:var(--ok);font-weight:700}
.pill.tx{border-color:var(--bad);background:#2a0b0b}.pill.tx b{color:var(--bad)}
.pill.warn b{color:var(--warn)}
.pill.lost b{color:var(--org)}
.tbtn{padding:4px 8px;border:1px solid var(--line);background:var(--panel);color:var(--dim);border-radius:8px;font-size:clamp(10px,calc(11px * var(--scale)),14px);cursor:pointer}
.tbtn:hover{color:var(--txt)}
.banner{display:none;background:#2a0d06;border:1px solid var(--org);color:var(--org);border-radius:10px;padding:8px 12px;font-size:12px;letter-spacing:1px;text-align:center;margin-bottom:10px;font-weight:700}
.banner.show{display:block}
.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(130px,1fr));gap:8px;margin-bottom:10px}
.card{background:var(--panel);border:1px solid var(--line);border-radius:12px;padding:10px 12px}
.lbl{color:var(--dim);font-size:clamp(9px,calc(10px * var(--scale)),13px);letter-spacing:2px}
.big{font-size:clamp(22px,calc(34px * var(--scale)),52px);font-weight:700;line-height:1.08;font-variant-numeric:tabular-nums;margin-top:2px}
.big .u{font-size:.46em;color:var(--dim);font-weight:500;margin-left:2px}
.meta{font-size:clamp(9px,calc(11px * var(--scale)),14px);color:var(--dim);margin-top:4px}
.meta b{color:var(--txt);font-weight:500}
.bars{background:var(--panel);border:1px solid var(--line);border-radius:12px;padding:10px 12px;margin-bottom:10px;display:flex;flex-direction:column;gap:9px}
.brow{display:flex;flex-direction:column;gap:4px}
.bhdr{display:flex;justify-content:space-between;font-size:clamp(9px,calc(11px * var(--scale)),14px);color:var(--dim)}
.bhdr b{color:var(--txt);font-weight:600}
.track{height:12px;background:var(--panel2);border:1px solid var(--line);border-radius:999px;overflow:hidden}
.fill{height:100%;width:0%;background:var(--ok);transition:width .12s linear,background .2s}
.fill.warn{background:var(--warn)}
.fill.bad{background:var(--bad)}
.aux{display:grid;grid-template-columns:repeat(auto-fit,minmax(115px,1fr));gap:8px;margin-bottom:10px}
.aux .big{font-size:clamp(16px,calc(22px * var(--scale)),32px)}
.dec{background:var(--panel);border:1px solid var(--line);border-radius:12px;padding:9px 12px;margin-bottom:10px;display:flex;flex-wrap:wrap;gap:8px 16px;font-size:clamp(10px,calc(12px * var(--scale)),15px);color:var(--dim)}
.dec b{color:var(--txt);font-weight:600}
.foot{border-top:1px solid var(--line);padding-top:10px;display:flex;flex-wrap:wrap;gap:6px 14px;font-size:11px;color:var(--dim)}
.foot b{color:var(--txt);font-weight:500}
body.compact .aux,body.compact .dec{display:none}
.ov{position:fixed;inset:0;background:rgba(0,0,0,.78);display:none;align-items:center;justify-content:center;z-index:30;padding:16px}
.ov.show{display:flex}
.ovb{background:var(--panel);border:1px solid var(--org);border-radius:14px;padding:18px;max-width:340px;width:100%;display:flex;flex-direction:column;gap:8px}
.ovb h3{margin:0;color:var(--org);font-size:15px;letter-spacing:1px}
.ovb p{margin:0;color:var(--dim);font-size:12px}
.ovb input,.ovb button{font-family:inherit;font-size:14px;border-radius:9px;border:1px solid var(--line);background:var(--panel2);color:var(--txt);padding:10px}
.ovb .saveb{background:var(--org);color:#0a0a0c;border-color:var(--org);font-weight:700;cursor:pointer;flex:1}
.ovb button:disabled{opacity:.38;cursor:not-allowed;filter:grayscale(.6)}
.ovb .brow2{display:flex;gap:8px}
#pwdErr{color:var(--org);font-size:12px;min-height:15px}
</style></head><body>
<div class="wrap" id="wrap">
<header>
  <div><h1>K7MDL WATTMETER</h1><div class="sub">TEENSY 4.1 &bull; ID <span id="mid">---</span></div></div>
  <div class="hgrp">
    <div class="pill" id="bandPill">BAND <b id="band">---</b></div>
    <div class="pill" id="pttPill"><b id="ptt">RX</b></div>
    <button class="tbtn" id="szDn" title="Smaller UI">-</button>
    <button class="tbtn" id="szUp" title="Larger UI">+</button>
    <button class="tbtn" id="pwdBtn" title="Change login password">PWD</button>
    <button class="tbtn" id="cmpBtn" title="Toggle compact strip">CMP</button>
  </div>
</header>

<div class="banner" id="ilock">RECOVERY INTERLOCK ACTIVE &mdash; OUTPUTS INHIBITED</div>

<div class="grid">
  <div class="card">
    <div class="lbl">FORWARD</div>
    <div class="big"><span id="fwd">0.0</span><span class="u">W</span></div>
    <div class="meta"><b id="fdbm">0.00</b> dBm</div>
  </div>
  <div class="card">
    <div class="lbl">REFLECTED</div>
    <div class="big"><span id="ref">0.0</span><span class="u">W</span></div>
    <div class="meta"><b id="rdbm">0.00</b> dBm</div>
  </div>
  <div class="card">
    <div class="lbl">SWR</div>
    <div class="big"><span id="swr">1.0</span><span class="u">:1</span></div>
    <div class="meta" id="swrNote">IDLE</div>
  </div>
</div>

<div class="bars">
  <div class="brow">
    <div class="bhdr"><span>FWD POWER (0 &ndash; <span id="fmax">100</span> W)</span><b id="fwdLbl">0.0 W</b></div>
    <div class="track"><div class="fill" id="fwdBar"></div></div>
  </div>
  <div class="brow">
    <div class="bhdr"><span>SWR (1.0 &ndash; 4.0)</span><b id="swrLbl">1.0:1</b></div>
    <div class="track"><div class="fill" id="swrBar"></div></div>
  </div>
</div>

<div class="aux">
  <div class="card"><div class="lbl">HV SUPPLY</div><div class="big"><span id="hv">0.0</span><span class="u">V</span></div></div>
  <div class="card"><div class="lbl">14V RAIL</div><div class="big"><span id="v14">0.0</span><span class="u">V</span></div></div>
  <div class="card"><div class="lbl">CURRENT</div><div class="big"><span id="cur">0.0</span><span class="u">A</span></div></div>
  <div class="card"><div class="lbl">TEMP</div><div class="big"><span id="tmp">0.0</span><span class="u">&deg;C</span></div></div>
</div>

<div class="dec">
  <span>DECODER IN <b id="din">0x00</b></span>
  <span>PORT A <b id="pa">0x00</b></span>
  <span>PORT B <b id="pb">0x00</b></span>
  <span>PORT C <b id="pc">0x00</b></span>
</div>

<div class="foot">
  <span>IP <b id="ip">--</b></span>
  <span>UDP <b id="udp">--</b></span>
  <span>UP <b id="up">--</b></span>
</div>
</div>
<div class="ov" id="pwdOv"><div class="ovb">
  <h3 id="pwdTitle">SET NEW PASSWORD</h3>
  <p id="pwdSub">Default password (0000) must be changed on first login.</p>
  <label id="pCurLbl" style="display:none;font-size:11px;color:var(--dim)">CURRENT PASSWORD</label>
  <input id="pCur" type="password" maxlength="128" autocomplete="current-password" placeholder="Enter current password" style="display:none">
  <label style="font-size:11px;color:var(--dim)">NEW PASSWORD (4-24 chars, no spaces/colon)</label>
  <input id="pNew" type="password" maxlength="128" autocomplete="new-password" placeholder="Enter new password">
  <label style="font-size:11px;color:var(--dim)">CONFIRM NEW PASSWORD</label>
  <input id="pCnf" type="password" maxlength="128" autocomplete="new-password" placeholder="Re-enter new password">
  <div id="pwdErr"></div>
  <div class="brow2">
    <button class="saveb" id="pwdSave" disabled>SAVE PASSWORD</button>
    <button id="pwdCancel" style="display:none;cursor:pointer">CANCEL</button>
  </div>
</div></div>
<script>
const $=id=>document.getElementById(id);
let lastOk=0,compact=location.search.includes('compact=1');
let uiScale=parseFloat(localStorage.getItem('meter_scale')||'1')||1;
function applyScale(s){uiScale=Math.min(1.8,Math.max(0.6,Math.round(s*10)/10));document.documentElement.style.setProperty('--scale',uiScale);try{localStorage.setItem('meter_scale',uiScale);}catch(e){}}
applyScale(uiScale);
$('szDn').onclick=()=>applyScale(uiScale-0.1);
$('szUp').onclick=()=>applyScale(uiScale+0.1);
if(compact){document.body.classList.add('compact');$('cmpBtn').textContent='FULL';}
$('cmpBtn').onclick=()=>{compact=!compact;document.body.classList.toggle('compact',compact);$('cmpBtn').textContent=compact?'FULL':'CMP';};
function hex2(v){return '0x'+((v|0)&0xff).toString(16).toUpperCase().padStart(2,'0');}
async function poll(){
  try{
    const r=await fetch('/api/status',{cache:'no-store'});
    if(!r.ok)throw 0;
    const d=await r.json();
    lastOk=Date.now();
    $('wrap').classList.remove('stale');
    $('mid').textContent=d.id;
    $('band').textContent=d.band;
    $('ptt').textContent=d.ptt?'TX':'RX';
    $('pttPill').className='pill'+(d.ptt?' tx':'');
    $('ilock').classList.toggle('show',!!d.interlock);
    $('fwd').textContent=d.fwdW>=100?d.fwdW.toFixed(0):d.fwdW.toFixed(1);
    $('ref').textContent=d.refW>=100?d.refW.toFixed(0):d.refW.toFixed(1);
    $('fdbm').textContent=d.fwdDbm.toFixed(2);
    $('rdbm').textContent=d.refDbm.toFixed(2);
    const swrDisp=d.swr>=1.0?d.swr:1.0;
    $('swr').textContent=swrDisp.toFixed(1);
    $('swrNote').textContent=d.fwdW<1?'IDLE':(swrDisp<1.5?'GOOD':swrDisp<2.5?'ELEVATED':'HIGH SWR');
    const fmax=d.fwdW>1000?2000:(d.fwdW>200?1000:(d.fwdW>100?200:100));
    $('fmax').textContent=fmax;
    $('fwdLbl').textContent=d.fwdW.toFixed(1)+' W';
    $('fwdBar').style.width=Math.min(100,Math.max(0,(d.fwdW/fmax)*100)).toFixed(1)+'%';
    $('fwdBar').className='fill'+(d.fwdW>0.85*fmax?' warn':'');
    $('swrLbl').textContent=swrDisp.toFixed(1)+':1';
    const swrPct=d.fwdW<1?0:Math.min(100,Math.max(0,((swrDisp-1.0)/3.0)*100));
    $('swrBar').style.width=swrPct.toFixed(1)+'%';
    $('swrBar').className='fill'+(swrDisp>=2.5?' bad':swrDisp>=1.5?' warn':'');
    $('hv').textContent=d.hv.toFixed(1);
    $('v14').textContent=d.v14.toFixed(1);
    $('cur').textContent=d.curr.toFixed(1);
    $('tmp').textContent=d.temp.toFixed(1);
    $('din').textContent=hex2(d.decIn);
    $('pa').textContent=hex2(d.portA);
    $('pb').textContent=hex2(d.portB);
    $('pc').textContent=hex2(d.portC);
    $('ip').textContent=d.ip;
    $('udp').textContent=d.udpCaller?'ACTIVE':'IDLE';
    $('up').textContent=d.uptime;
    if(d.mustChangePwd&&!$('pwdOv').classList.contains('show'))openPwdModal(true);
  }catch(e){
    if(Date.now()-lastOk>2500){$('wrap').classList.add('stale');$('pttPill').className='pill lost';$('ptt').textContent='OFFLINE';}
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
  else if(/[\s:]/.test(n)){ok=false;err='No spaces or colons allowed';}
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
    $('pwdOv').classList.remove('show');setTimeout(()=>location.reload(),600);
  }catch(e){$('pwdErr').textContent='Network error';validatePwd();}
}
$('pwdBtn').onclick=()=>openPwdModal(false);
$('pwdCancel').onclick=()=>$('pwdOv').classList.remove('show');
$('pwdSave').onclick=savePwd;
['pCur','pNew','pCnf'].forEach(id=>$(id).addEventListener('input',validatePwd));
$('pCur').onkeydown=e=>{if(e.key==='Enter')$('pNew').focus();};
$('pNew').onkeydown=e=>{if(e.key==='Enter')$('pCnf').focus();};
$('pCnf').onkeydown=e=>{if(e.key==='Enter')savePwd();};
poll();setInterval(poll,250);
</script></body></html>
)HTML";
