// Web page served at http://192.168.4.1 by web/main.cpp
#pragma once
static const char PAGE[] PROGMEM = R"HTML(<!doctype html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>Finger Angle</title><style>
body{font-family:system-ui,sans-serif;max-width:480px;margin:0 auto;padding:16px;background:#f4f4f6;color:#222}
h1{font-size:1.3em}.card{background:#fff;border-radius:10px;padding:14px;margin:12px 0;box-shadow:0 1px 3px #0002}
input[type=number]{font-size:1.4em;width:6em;padding:6px}
button{font-size:1.1em;padding:8px 16px;margin:4px 2px;border:0;border-radius:6px;background:#2563eb;color:#fff}
button.g{background:#6b7280}input[type=range]{width:100%}
.big{font-size:2.2em;font-weight:600}.row{display:flex;justify-content:space-between;margin:3px 0}.mut{color:#666;font-size:.9em}
</style></head><body><h1>Soft finger angle control</h1>
<div class="card"><div class="mut">Target angle (3 to 33 deg). NN feed-forward + trim on the ESP32.</div>
<input id="t" type="number" min="3" max="33" step="0.1" value="15"> <button onclick="go()">Go</button>
<input id="r" type="range" min="3" max="33" step="0.5" value="15" oninput="t.value=this.value" onchange="go()">
<div><button class="g" onclick="q(5)">5</button><button class="g" onclick="q(10)">10</button>
<button class="g" onclick="q(15)">15</button><button class="g" onclick="q(20)">20</button>
<button class="g" onclick="q(25)">25</button><button class="g" onclick="q(30)">30</button></div>
<button class="g" onclick="fetch('/servo?deg=0')">Release (servo 0)</button></div>
<div class="card"><div class="mut">Measured finger angle (MPU, 0.25 s average)</div><div class="big" id="a">-</div>
<div class="row"><span>Target</span><span id="tg">-</span></div>
<div class="row"><span>Servo</span><span id="sv">-</span></div>
<div class="row"><span>State</span><span id="st">-</span></div></div>
<div class="card"><div class="mut">Last move result</div>
<div class="row"><span>Target / measured</span><span id="dm">-</span></div>
<div class="row"><span>Error</span><span id="de">-</span></div>
<div class="row"><span>Trim iterations</span><span id="di">-</span></div>
<div class="row"><span>Time</span><span id="dt">-</span></div>
<div class="row"><span>End reason</span><span id="dr">-</span></div></div>
<script>
const S=['idle','settling (NN move)','trimming','dither'],R={0:'open loop',1:'in tolerance',2:'trim cap reached'};
const $=id=>document.getElementById(id);
function go(){let v=parseFloat($('t').value);if(isNaN(v))return;fetch('/set?deg='+v);$('r').value=v}
function q(v){$('t').value=v;go()}
async function poll(){try{const j=await (await fetch('/status')).json();
$('a').textContent=j.ang.toFixed(2)+' deg';$('tg').textContent=j.target.toFixed(2);$('sv').textContent=j.servo.toFixed(1);
$('st').textContent=j.mpu?S[j.state]+(j.state==2?' #'+j.iters:''):'MPU ERROR';
if(j.n){const d=j.d;$('dm').textContent=d.target.toFixed(2)+' / '+d.meas.toFixed(3);
$('de').textContent=d.err.toFixed(3)+' deg';$('di').textContent=d.iters;
$('dt').textContent=(d.ms/1000).toFixed(2)+' s';$('dr').textContent=R[d.mode]}}catch(e){}
setTimeout(poll,300)}
poll();
</script></body></html>)HTML";
