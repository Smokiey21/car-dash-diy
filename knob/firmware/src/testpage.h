// Phone page for the knob's Wi-Fi test mode (served from flash at http://192.168.4.1/). Plain HTML + JS, no outside files.
static const char TM_PAGE[] PROGMEM = R"HTML(<!doctype html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1">
<title>DashKnob Test</title><style>
:root{--a:#00e5ff;--b:#ff2bd6;--bg:#07080d;--c:#12141d;--m:#8a90a6}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:#fff;font:15px -apple-system,system-ui,sans-serif}
header{padding:10px 12px;background:linear-gradient(90deg,#0b1a22f0,#220b1ef0);position:sticky;top:0;z-index:2;backdrop-filter:blur(10px);display:flex;gap:12px;align-items:center;border-bottom:1px solid #2b3145}
#hd{flex:1;min-width:0}
h1{margin:0;font-size:17px;letter-spacing:.5px}#st{color:var(--m);font-size:12.5px;margin-top:3px}
section{background:var(--c);margin:12px;border-radius:16px;padding:14px}h2{margin:0 0 10px;font-size:13px;letter-spacing:1.5px;color:var(--a);text-transform:uppercase}
button{background:#1d2130;color:#fff;border:1px solid #2b3145;border-radius:12px;padding:11px 12px;font-size:14px;margin:3px 2px;min-width:52px}
button:active,button.on{background:linear-gradient(90deg,var(--a),var(--b));border-color:transparent;color:#000;font-weight:600}
.row{display:flex;align-items:center;gap:10px;margin:8px 0}.row label{width:78px;color:var(--m);font-size:13px}.row b{width:76px;text-align:right;font-variant-numeric:tabular-nums}
input[type=range]{flex:1;accent-color:var(--b)}input[type=text],input[type=password]{width:100%;padding:10px;border-radius:10px;border:1px solid #2b3145;background:#0d0f16;color:#fff;margin:4px 0;font-size:15px}
#shot{width:42vw;max-width:200px;flex:none;border-radius:50%;background:#000;aspect-ratio:1;border:2px solid #2b3145;transition:width .2s}#shot.big{width:62vw;max-width:300px}
#lv{padding:7px 10px;font-size:12.5px;margin:6px 0 0}
.note{color:var(--m);font-size:12.5px;margin:6px 2px}.g button{min-width:44px}
</style></head><body>
<header><img id="shot" alt="" onclick="this.classList.toggle('big')"><div id="hd"><h1>DashKnob &middot; Test</h1><div id="st">connecting&hellip;</div><button id="lv" onclick="live()">Live picture: on</button></div></header>

<section><h2>Drive simulation</h2>
<button onclick="api('sim?on=1')">&#9654; Start drive</button><button onclick="api('sim?on=0')">&#9632; Stop</button>
<div class="note">62 s loop: idle &rarr; full launch through the gears (0&ndash;60) &rarr; coast &rarr; cruise in 4th with directions &rarr; parked while the engine gets hot (warning) &rarr; cools down.</div></section>

<section><h2>Filming</h2>
<button onclick="demo(1)">&#9654; Film run</button><button onclick="demo(2)">&#9654; Screen tour</button><button onclick="demo(0)">&#9632; Stop demo</button>
<div class="note">Scripted takes for video, identical every time: film run (~1 min drive: start-up, launch, a turn, a warning, park, shutdown) or screen tour (~1.5 min, every screen with a caption). Nothing is saved; a touch on the knob or any other button here stops it and puts everything back.</div></section>

<section><h2>Fake car data</h2>
<button id="fd" onclick="feed()">Fake data: off</button>
<div class="row"><label>RPM</label><input type="range" id="rpm" min="0" max="7500" step="50" value="800" oninput="setv()"><b id="rpmv"></b></div>
<div class="row"><label>Speed</label><input type="range" id="kph" min="0" max="200" value="0" oninput="setv()"><b id="kphv"></b></div>
<div class="row"><label>Coolant</label><input type="range" id="cool" min="40" max="120" value="90" oninput="setv()"><b id="coolv"></b></div>
<div class="row"><label>Battery</label><input type="range" id="volt" min="100" max="160" value="141" oninput="setv()"><b id="voltv"></b></div>
<div class="g">Gear: <button onclick="gear(7)">N</button><button onclick="gear(1)">1</button><button onclick="gear(2)">2</button><button onclick="gear(3)">3</button><button onclick="gear(4)">4</button><button onclick="gear(5)">5</button><button onclick="gear(6)">6</button><button onclick="gear(0)">clutch</button></div>
<div><button id="eng" onclick="eng()">Engine: running</button></div>
<div class="note">The knob holds these values until you change them or turn fake data off. Gear here comes from RPM&divide;speed like Car Home; the lever's own motion gear is ignored while fake data is on.</div></section>

<section><h2>Faces</h2><div id="faces"></div></section>

<section><h2>Look</h2>
<button onclick="api('theme?next=1')">Next colour scheme</button>
<div class="row"><label>Primary</label><input type="color" id="pri" value="#00e5ff" onchange="theme()"></div>
<div class="row"><label>Secondary</label><input type="color" id="sec" value="#ff2bd6" onchange="theme()"></div>
<div><button id="ngt" onclick="night()">Night: off</button></div>
<div class="row"><label>Head unit</label><input type="range" id="br" min="0" max="255" value="0" onchange="api('bright?n='+this.value)"><b id="brv">unknown</b></div></section>

<section><h2>Start-up &amp; shutdown</h2>
<button onclick="api('anim?n=1')">Orbit</button><button onclick="api('anim?n=2')">System check</button><button onclick="api('anim?n=3')">Galaxy warp</button><button onclick="api('anim?n=7')">Rev sweep</button><br>
<button onclick="api('anim?n=4')">Implode</button><button onclick="api('anim?n=5')">System park</button><button onclick="api('anim?n=6')">Warp out</button>
<div class="note">Start-up on key-on:</div><div id="boots"></div></section>

<section><h2>Directions &amp; warnings</h2>
<button onclick="api('nav?step=1')">1.0 MI</button><button onclick="api('nav?step=2')">800 FT</button><button onclick="api('nav?step=3')">100 FT</button><button onclick="api('nav?step=0')">End route</button><br>
<button onclick="api('warn?w=hot')">Engine hot</button><button onclick="api('warn?w=low')">Low volts</button><button onclick="api('warn?w=high')">High volts</button><button onclick="api('warn?w=clear')">Clear</button>
<div class="note">A warning appears after the value has held for 5 s, like in the car.</div></section>

<section><h2>Climate screens</h2><div id="clim" class="note">none heard yet</div><div class="note">Press a climate screen's centre: the knob shows it. Colours, brightness, night and warnings go to the climate screens by themselves.</div></section>

<section><h2>Gear calibration</h2><button onclick="api('cal')">Start</button><button onclick="api('cal?cancel=1')">Cancel</button>
<div class="note" id="calst"></div></section>

<section><h2>Home Wi-Fi</h2><div class="note" id="home"></div>
<input type="text" id="ssid" placeholder="network name" autocapitalize="off"><input type="password" id="pass" placeholder="password">
<button onclick="api('wifi?ssid='+encodeURIComponent(v('ssid'))+'&pass='+encodeURIComponent(v('pass')))">Save &amp; join</button><button onclick="api('wifi?forget=1')">Forget</button></section>

<section><h2>Knob firmware</h2><input type="file" id="fw"><button onclick="upd()">Install</button><div class="note" id="up">Only a knob firmware file is accepted; the knob restarts on the new one.</div></section>

<section><button onclick="if(confirm('Turn test mode off?'))api('off')">Turn test mode off</button></section>

<script>
let K=localStorage.k||'',S={},liveOn=false,fdOn=false,engOn=true,ng=false,G=7,tm=0;
const $=i=>document.getElementById(i),v=i=>$(i).value;
function key(){K=(prompt('Code shown on the knob')||'').toUpperCase().trim();localStorage.k=K}
async function api(p){const r=await fetch('/api/'+p+(p.includes('?')?'&':'?')+'k='+encodeURIComponent(K));if(r.status==403){key();return null}const j=await r.json();setTimeout(poll,150);return j}
function lbl(){$('rpmv').textContent=v('rpm');$('kphv').textContent=Math.round(v('kph')*0.6214)+' mph';$('coolv').textContent=Math.round(v('cool')*1.8+32)+' °F ('+v('cool')+' °C)';$('voltv').textContent=(v('volt')/10).toFixed(1)+' V'}
function setv(){lbl();clearTimeout(tm);tm=setTimeout(()=>api(`set?rpm=${v('rpm')}&kph=${v('kph')}&cool=${v('cool')}&volt=${v('volt')}&gear=${G}&live=${engOn?1:0}`),120)}
function gear(g){G=g;setv()}
function feed(){api(fdOn?'feed?on=0':`set?rpm=${v('rpm')}&kph=${v('kph')}&cool=${v('cool')}&volt=${v('volt')}&gear=${G}&live=${engOn?1:0}`)}
function eng(){engOn=!engOn;$('eng').textContent='Engine: '+(engOn?'running':'off (no OBD)');setv()}
async function demo(n){const j=await api('demo?n='+n);if(j&&j.err)alert('Demo: '+j.err)}
function night(){api('night?on='+(ng?0:1))}
function theme(){api('theme?pri='+v('pri').slice(1)+'&sec='+v('sec').slice(1))}
function live(){liveOn=!liveOn;$('lv').textContent='Live picture: '+(liveOn?'on':'off');if(liveOn)shot()}
function shot(){if(!liveOn)return;const i=new Image();i.onload=()=>{$('shot').src=i.src;setTimeout(shot,250)};i.onerror=()=>setTimeout(shot,1500);i.src='/api/shot.bmp?half=1&k='+encodeURIComponent(K)+'&t='+Date.now()}
const BOOTS=['','Rev sweep','Orbit','System check','Take turns','Galaxy warp only'];
async function poll(){let j;try{const r=await fetch('/api/state?k='+encodeURIComponent(K));if(r.status==403){key();return}j=await r.json()}catch(e){$('st').textContent='not connected';return}
S=j;fdOn=!!j.feed;ng=!!j.night;
const gn=j.gear<0?'-':j.gear==0?'N':j.gear==8?'R':j.gear==7?'–':j.gear;
$('st').textContent=`fw ${j.fw} · ${j.demo?(j.demo==1?'FILM RUN':'SCREEN TOUR'):j.sim?'DRIVE SIM':j.feed?'fake data':'link '+j.link} · ${j.rpm} rpm · ${j.kph} km/h · gear ${gn} · chip ${j.chip}°C · off in ${j.left} min${j.safe?' \u00b7 SAFE MODE':''}${['POWER ON','RESTART','USB'].includes(j.reset)?'':' \u00b7 last start: '+j.reset}`;
$('fd').textContent='Fake data: '+(fdOn?'on':'off');$('fd').classList.toggle('on',fdOn);
$('ngt').textContent='Night: '+(ng?'on':'off');$('ngt').classList.toggle('on',ng);
$('brv').textContent=j.bright?j.bright:'unknown';
$('faces').innerHTML=j.faces.map((f,i)=>`<button class="${i==j.face?'on':''}" onclick="api('face?n=${i}')">${f}</button>`).join('');
$('boots').innerHTML=BOOTS.map((b,i)=>i?`<button class="${i==j.boot?'on':''}" onclick="api('boot?n=${i}')">${b}</button>`:'').join('');
const CN=['Fan (rear defrost)','Mode (recirc)','Temp (A/C)'];$('clim').innerHTML=j.clim.map((a,i)=>a<0?'':`${CN[i]}: ${j.climOn[i]==255?'pressed':j.climOn[i]?'<b style="color:#ff7a1a">ON</b>':'off'} \u00b7 heard ${a} s ago${a>4?' (lost)':''}`).filter(x=>x).join('<br>')||'none heard yet';
$('calst').textContent=j.cal>=0?`Calibrating: step ${j.cal} of 8 – follow the knob`:(j.calOk?'Calibrated':'Not calibrated');
$('home').textContent=j.home?(j.homeIp?`Joined "${j.home}" – http://${j.homeIp}  (also http://dashknob.local)`:`Saved "${j.home}", not connected`):'No home network saved';}
async function upd(){const f=$('fw').files[0];if(!f)return;$('up').textContent='Sending '+Math.round(f.size/1024)+' KB…';
const fd=new FormData();fd.append('f',f,f.name);try{const r=await fetch('/api/update?k='+encodeURIComponent(K),{method:'POST',body:fd});const j=await r.json();
$('up').textContent=j.ok?'Installed – the knob is restarting. Turn test mode on again to reconnect.':'Refused: '+j.err}catch(e){$('up').textContent='Failed: '+e}}
if(!K)key();lbl();poll();setInterval(poll,2000);liveOn=true;shot();
</script></body></html>)HTML";
