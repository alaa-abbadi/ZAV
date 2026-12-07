#pragma once
// The phone control page, stored in flash. Plain HTML + JS, no internet needed.
#include <pgmspace.h>

static const char ZAV_PAGE[] PROGMEM = R"HTML(<!doctype html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">
<title>ZAV</title>
<style>
:root{--bg:#0d1410;--card:#15201a;--line:#24382c;--moss:#7fb069;--fern:#a8d5a2;--bark:#c9a66b;--warn:#e07a5f;--txt:#e6efe6;--dim:#8fa597}
*{box-sizing:border-box;-webkit-tap-highlight-color:transparent}
body{margin:0;background:var(--bg);color:var(--txt);font:15px/1.35 system-ui,-apple-system,sans-serif;touch-action:manipulation}
header{display:flex;justify-content:space-between;align-items:center;padding:10px 14px;border-bottom:1px solid var(--line)}
h1{font-size:18px;margin:0;letter-spacing:.2em;color:var(--fern)}
#st{font-weight:700}#st.BALANCING{color:var(--moss)}#st.FAULT,#st.FALLEN{color:var(--warn)}
nav{display:flex;gap:6px;padding:8px 10px}
nav button{flex:1}
button{background:var(--card);color:var(--txt);border:1px solid var(--line);border-radius:10px;padding:10px 8px;font:inherit}
button:active,button.on{background:var(--line)}
button.go{border-color:var(--moss);color:var(--moss)}button.stop{border-color:var(--warn);color:var(--warn)}
section{display:none;padding:0 10px 20px}section.show{display:block}
.card{background:var(--card);border:1px solid var(--line);border-radius:14px;padding:10px;margin:8px 0}
.row{display:flex;gap:8px;flex-wrap:wrap}.row>*{flex:1}
.kv{display:grid;grid-template-columns:repeat(3,1fr);gap:6px;font-size:13px}
.kv b{display:block;font-size:17px;color:var(--fern)}
canvas{width:100%;display:block;touch-action:none}
#joy,#ajoy{aspect-ratio:1;max-width:330px;margin:0 auto}
.p{display:grid;grid-template-columns:1fr 90px;gap:6px;align-items:center;margin:4px 0;font-size:13px}
.p input{width:100%;background:var(--bg);color:var(--txt);border:1px solid var(--line);border-radius:6px;padding:6px}
.p small{color:var(--dim);display:block}
h3{margin:10px 0 4px;color:var(--bark);font-size:13px;text-transform:uppercase;letter-spacing:.1em}
#log{white-space:pre-wrap;font:12px ui-monospace,monospace;max-height:220px;overflow:auto;color:var(--dim)}
#cmd{width:100%;background:var(--bg);color:var(--txt);border:1px solid var(--line);border-radius:8px;padding:8px;font:13px ui-monospace,monospace}
.f{color:var(--warn);font-size:13px;min-height:1em}
</style></head><body>
<header><h1>ZAV</h1><span id="st">connecting</span><span id="bat">-- V</span></header>
<nav><button data-t="drive" class="on">Drive</button><button data-t="arm">Arm</button><button data-t="plot">Plot</button><button data-t="tune">Tune</button></nav>
<section id="drive" class="show">
 <div class="f" id="flt"></div>
 <div class="row"><button class="go" onclick="tx('bal on')">Balance</button><button class="stop" onclick="tx('bal off')">Stop</button><button onclick="tx('clear')">Clear</button></div>
 <div class="card"><canvas id="joy" width="330" height="330"></canvas></div>
 <div class="card kv">
  <div>pitch<b id="vp">-</b></div><div>target<b id="vt">-</b></div><div>feedfwd<b id="vf">-</b></div>
  <div>speed<b id="vv">-</b></div><div>position<b id="vx">-</b></div><div>loop<b id="vh">-</b></div>
 </div>
</section>
<section id="arm">
 <div class="row"><button onclick="tx('arm home')">Home</button><button onclick="tx('arm ready')">Ready</button><button onclick="tx('arm reach')">Reach</button></div>
 <div class="row" style="margin-top:8px"><button class="go" onclick="tx('grip open')">Open</button><button onclick="tx('grip grab')">Grab</button><button onclick="tx('grip close')">Close</button></div>
 <div class="card"><canvas id="ajoy" width="330" height="330"></canvas><small style="color:var(--dim)">stick = forward/left, buttons = up/down and tilt</small></div>
 <div class="row"><button id="zu">Up</button><button id="zd">Down</button><button id="pu">Tilt up</button><button id="pd">Tilt down</button></div>
 <div class="card kv"><div>tip x<b id="ax">-</b></div><div>tip y<b id="ay">-</b></div><div>tip z<b id="az">-</b></div>
  <div>servos<b id="aon">-</b></div><div>grip<b id="ag">-</b></div><div>IK<b id="aik">-</b></div></div>
 <div class="row"><button onclick="tx('arm cycle 3')">FF test x3</button><button onclick="tx('arm stop')">Stop arm</button><button onclick="tx('arm limp')">Limp</button><button onclick="tx('arm hold')">Hold</button></div>
</section>
<section id="plot">
 <div class="card"><canvas id="pl" width="600" height="300"></canvas>
 <small><span style="color:#a8d5a2">pitch</span> · <span style="color:#c9a66b">lean target</span> · <span style="color:#6aa9d8">feedforward</span> · <span style="color:#e07a5f">speed x10</span> (deg, last 10 s)</small></div>
</section>
<section id="tune">
 <div class="row"><button class="go" onclick="tx('save')">Save to flash</button><button onclick="tx('load');setTimeout(loadP,400)">Reload</button><button onclick="tx('cal gyro')">Cal gyro</button></div>
 <div class="card"><input id="cmd" placeholder="console: type help" autocapitalize="off"><div id="log"></div></div>
 <div id="params"></div>
</section>
<script>
const $=id=>document.getElementById(id);let ws,T={},hist=[];
function con(){ws=new WebSocket('ws://'+location.hostname+':81/');
 ws.onmessage=e=>{if(e.data[0]=='{'){T=JSON.parse(e.data);show()}else log(e.data)};
 ws.onclose=()=>{$('st').textContent='offline';setTimeout(con,1000)}}
function tx(s){if(ws&&ws.readyState==1)ws.send(s)}
function log(s){if(!s)return;const l=$('log');l.textContent=s+'\n'+l.textContent.slice(0,4000)}
const f1=v=>v==null?'-':(+v).toFixed(1);
function show(){const s=$('st');s.textContent=T.s;s.className=T.s;$('bat').textContent=f1(T.b)+' V';
 $('flt').textContent=T.f=='none'?'':'⚠ '+T.f;$('vp').textContent=f1(T.p)+'°';$('vt').textContent=f1(T.t)+'°';
 $('vf').textContent=f1(T.ff)+'°';$('vv').textContent=(+T.v).toFixed(2);$('vx').textContent=(+T.x).toFixed(2);$('vh').textContent=Math.round(T.hz);
 if(T.tip){$('ax').textContent=Math.round(T.tip[0]);$('ay').textContent=Math.round(T.tip[1]);$('az').textContent=Math.round(T.tip[2])}
 $('aon').textContent=(T.on>>>0).toString(2).padStart(7,'0');$('ag').textContent=['?','open','closed','grabbing','holding'][T.g]||'-';$('aik').textContent=T.ik;
 hist.push([T.p,T.t,T.ff,T.v*10]);if(hist.length>200)hist.shift();if($('plot').classList.contains('show'))plot()}
function plot(){const c=$('pl'),x=c.getContext('2d'),W=c.width,H=c.height;x.fillStyle='#15201a';x.fillRect(0,0,W,H);
 let m=5;hist.forEach(h=>h.forEach(v=>m=Math.max(m,Math.abs(v))));x.strokeStyle='#24382c';x.beginPath();x.moveTo(0,H/2);x.lineTo(W,H/2);x.stroke();
 ['#a8d5a2','#c9a66b','#6aa9d8','#e07a5f'].forEach((col,k)=>{x.strokeStyle=col;x.lineWidth=2;x.beginPath();
 hist.forEach((h,i)=>{const px=i*W/199,py=H/2-h[k]/m*H*0.45;i?x.lineTo(px,py):x.moveTo(px,py)});x.stroke()});
 x.fillStyle='#8fa597';x.fillText('±'+m.toFixed(1),4,12)}
// Joystick: returns live {x,y} in -1..1 (y up = +)
function stick(id){const c=$(id),g=c.getContext('2d'),R=c.width/2,st={x:0,y:0,on:false};
 function draw(){g.clearRect(0,0,2*R,2*R);g.strokeStyle='#24382c';g.lineWidth=3;g.beginPath();g.arc(R,R,R-8,0,7);g.stroke();
  g.beginPath();g.moveTo(R,16);g.lineTo(R,2*R-16);g.moveTo(16,R);g.lineTo(2*R-16,R);g.stroke();
  g.fillStyle=st.on?'#7fb069':'#3d5a45';g.beginPath();g.arc(R+st.x*(R-40),R-st.y*(R-40),32,0,7);g.fill()}
 function mv(e){const r=c.getBoundingClientRect();let x=((e.clientX-r.left)/r.width*2-1),y=-((e.clientY-r.top)/r.height*2-1);
  const d=Math.hypot(x,y);if(d>1){x/=d;y/=d}st.x=x;st.y=y;draw()}
 c.onpointerdown=e=>{c.setPointerCapture(e.pointerId);st.on=true;mv(e)};c.onpointermove=e=>{if(st.on)mv(e)};
 c.onpointerup=c.onpointercancel=()=>{st.on=false;st.x=st.y=0;draw()};draw();return st}
const J=stick('joy'),A=stick('ajoy');let jWas=false,aWas=false,hold={zu:0,zd:0,pu:0,pd:0};
for(const k in hold){const b=$(k);b.onpointerdown=()=>hold[k]=1;b.onpointerup=b.onpointerleave=b.onpointercancel=()=>hold[k]=0}
setInterval(()=>{ // 10 Hz: the robot stops if these stop arriving (dead-man)
 if(J.on||jWas){tx('j '+J.y.toFixed(2)+' '+(-J.x).toFixed(2));jWas=J.on}
 const z=hold.zu-hold.zd,p=hold.pu-hold.pd,act=A.on||z||p;
 if(act||aWas){tx('jog '+A.y.toFixed(2)+' '+(-A.x).toFixed(2)+' '+z+' '+p);aWas=act}},100);
document.querySelectorAll('nav button').forEach(b=>b.onclick=()=>{document.querySelectorAll('nav button').forEach(o=>o.classList.toggle('on',o==b));
 document.querySelectorAll('section').forEach(s=>s.classList.toggle('show',s.id==b.dataset.t));if(b.dataset.t=='tune')loadP()});
$('cmd').onkeydown=e=>{if(e.key=='Enter'){log('> '+e.target.value);tx(e.target.value);e.target.value=''}};
function loadP(){fetch('/api/params').then(r=>r.json()).then(L=>{let h='',g='';L.forEach(p=>{if(p.g!=g){g=p.g;h+='<h3>'+g+'</h3>'}
 h+='<div class="p"><label>'+p.k+'<small>'+p.h+'</small></label><input type="number" step="any" min="'+p.lo+'" max="'+p.hi+'" value="'+p.v+'" onchange="tx(\'set '+p.k+' \'+this.value)"></div>'});
 $('params').innerHTML=h})}
con();
</script></body></html>)HTML";
