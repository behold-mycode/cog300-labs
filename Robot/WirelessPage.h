#pragma once
static const char wirelessPage[]=R"HTML(<!doctype html>
<html lang="en"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>COGS car · live control</title>
<style>
:root{color-scheme:light;--ink:#152a3a;--blue:#145ca0;--line:#b7c6d0;--paper:#fff;--muted:#536574}
*{box-sizing:border-box}body{margin:0;background:#edf2f5;color:var(--ink);font:16px system-ui,sans-serif}main{max-width:920px;margin:auto;padding:20px}h1{font-size:26px;margin:0}h2{font-size:19px;margin:0 0 12px}p{line-height:1.5;margin:8px 0 16px}header{display:flex;justify-content:space-between;align-items:center;gap:12px;margin:8px 0 20px}.tag{font-size:13px;color:var(--muted)}section{background:var(--paper);padding:20px;margin:16px 0;border:1px solid var(--line);border-radius:10px}button,input{font:inherit}button{padding:10px 14px;border-radius:6px;border:1px solid var(--blue);background:var(--blue);color:white;cursor:pointer;min-height:44px}button.secondary{background:white;color:var(--blue)}button:disabled{opacity:.45;cursor:default}.actions{display:flex;flex-wrap:wrap;gap:10px}.drive{position:sticky;top:0;z-index:1;border-bottom:1px solid var(--line);background:#edf2f5;padding:10px 0}.drive button{flex:1}#stop{background:#b52228;border-color:#b52228;font-weight:750}#message{min-height:24px;margin:8px 0;color:var(--ink)}small,.hint{color:var(--muted);font-size:13px;line-height:1.5}#status{white-space:pre-wrap;font:13px/1.6 ui-monospace,monospace;margin-top:12px}#path{display:block;width:100%;height:300px;background:#f8fafb;border:1px solid var(--line);border-radius:6px}#pathMeta{margin:10px 0;font-size:13px;font-variant-numeric:tabular-nums}#linkStatus{font-weight:650;color:var(--blue)}.sliderRow{margin:16px 0}.sliderRow label{display:flex;justify-content:space-between;gap:12px;font-weight:550}.sliderRow output{font-variant-numeric:tabular-nums;color:var(--blue);white-space:nowrap}input[type=text],select,textarea{display:block;width:100%;font:inherit;padding:9px;border:1px solid var(--line);border-radius:5px;margin:6px 0 14px}input[type=range]{width:100%;height:38px;margin:0;padding:0;accent-color:var(--blue);cursor:pointer}fieldset{border:0;padding:0;margin:0;min-width:0}fieldset:disabled{opacity:.55}summary{cursor:pointer;font-weight:650;min-height:36px}button:focus-visible,input:focus-visible,summary:focus-visible{outline:3px solid #af6500;outline-offset:3px}.split{display:grid;grid-template-columns:1fr 1fr;gap:24px}@media(max-width:650px){main{padding:12px}section{padding:14px}.split{grid-template-columns:1fr;gap:0}.drive button{padding:9px 7px;font-size:14px}header{align-items:start}#path{height:270px}}
.irReadings{display:grid;grid-template-columns:repeat(3,minmax(0,1fr));gap:8px;margin-top:8px}.irSensor{display:grid;text-align:center;gap:3px;padding:7px;border:1px solid var(--line);border-radius:6px;background:white;font-size:13px}.irSensor strong{font-size:17px}.irSensor[data-reading=tape]{background:var(--blue);border-color:var(--blue);color:white}.irSensor[data-reading=unknown]{background:#edf2f5;color:var(--muted)}
#radarPlot{display:block;width:100%;height:auto;background:#f8fafb;border:1px solid var(--line);border-radius:6px}
</style>
<main><header><div><h1>COGS car</h1><span class="tag">Tournament controller · v20</span></div><span id="linkStatus" role="status">Connecting…</span></header>
<div class="drive"><div class="actions"><button id="claim">Take Wi-Fi control</button><button id="tournamentArena" disabled>Test tournament arena</button><button type="button" id="arenaStart" disabled>Start object search</button><button id="tournament" disabled>Start tournament from line</button><button id="tournamentWall" disabled>Start tournament from wall</button><button type="button" id="straightTest" disabled>Drive straight · 1 second</button><button id="wallTest" disabled>Test wall following</button><button id="start" disabled>Start line following</button><button id="stop">STOP</button></div><fieldset disabled><legend>Line-following speed</legend><div class="actions"><button type="button" id="coursePreset">Course · 142 mm/s</button><button type="button" id="fastPreset">Faster · 170 mm/s</button></div></fieldset><div class="irReadings" role="group" aria-label="Live IR sensor readings"><div class="irSensor" data-reading="unknown"><span>Left IR</span><strong id="irLeft">—</strong></div><div class="irSensor" data-reading="unknown"><span>Centre IR</span><strong id="irCentre">—</strong></div><div class="irSensor" data-reading="unknown"><span>Right IR</span><strong id="irRight">—</strong></div></div><strong id="runStatus">Waiting for robot telemetry…</strong><div id="runReadings" class="hint"></div><div id="runExit" class="hint"></div><p id="message" role="status" aria-live="polite"></p></div>
<p class="hint" id="controlHint">Autonomous driving continues if the phone disconnects. STOP ends the run.</p>
<section><h2>Driving controls</h2><p class="hint">Each tournament stage has its own speed. Changing a slider saves that speed on the robot.</p><div id="speeds"></div><p class="hint" id="applied">Waiting for current settings…</p></section>
<section><h2>Object radar</h2>
<p id="arenaState" aria-live="polite"></p><p class="hint">The plot shows echoes relative to the car when it scanned.</p>
<canvas id="radarPlot" width="600" height="260" role="img" aria-label="Measured echo ranges at commanded servo bearings, forward at top" aria-describedby="radarMeta"></canvas>
<p id="radarMeta">Waiting for scanner setup.</p><p class="hint">Connected dots belong to one group of echoes. Orange marks the selected group. The square marks its estimated centre.</p>

<details><summary>Measured bearings and ranges</summary><table><thead><tr><th scope="col">Servo command (° left)</th><th scope="col">Range (mm)</th></tr></thead><tbody id="radarRows"></tbody></table></details>
<fieldset disabled><button id="radarScan" type="button" class="secondary">Scan in place</button></fieldset></section><section><h2>Live path</h2><canvas id="path" role="img" aria-label="Live estimated robot path and heading">Estimated path; numerical position is shown below.</canvas><div id="pathMeta">Waiting for encoder position…</div><div class="actions"><button class="secondary" id="record">Pause trail</button><button class="secondary" id="clear">Clear trail</button><button class="secondary" id="download" disabled>Download run</button><button class="secondary" id="mark" disabled>Mark missed turn</button></div><p class="hint">Updates during the run. Arrow = robot heading; the grid label shows the scale. This is an encoder estimate, not a map of the tape. Wheel slip causes drift. Recording stays in this page until downloaded.</p></section>
<section><details><summary>Run labels for later analysis</summary><label for="courseName">Course name</label><input id="courseName" type="text" maxlength="100" placeholder="e.g. Lab loop"><label for="runOutcome">Run result</label><select id="runOutcome"><option value="unlabelled">Not labelled</option><option value="completed">Completed successfully</option><option value="missed-turn">Missed a turn</option><option value="stopped">Stopped early</option></select><label for="runNotes">Run notes</label><textarea id="runNotes" maxlength="2000" rows="2" placeholder="Battery, floor, or where it failed"></textarea><p id="markers" class="hint" role="status">No missed turns marked.</p><p class="hint">Labels and button timestamps are observations, not proof of the correct driving action. Download the run before closing the page.</p></details></section>
<section><details><summary>Individual speeds and motor calibration</summary><p class="hint">Individual speed targets can be applied while driving. Applying motor calibration or PWM settings stops the car.</p><div id="advanced"></div></details></section>
<section><details><summary>Live readings</summary><div id="status">Connecting…</div></details><button class="secondary" id="release" disabled>Release control</button></section></main>
<script>
const el=id=>document.getElementById(id);let token=Number(sessionStorage.getItem("controlToken"))||0,busy=false,generation=0,snapshot=null,polling=false,queued=null;
const groups=[['LINESPEED',[['Straight target',30,600,1],['Recovery target',30,400,1],['Outside turn target',30,600,1],['Inside turn target',0,600,1]],0],['LINEMOTOR',[['Reference speed',30,1000,1],['Offset PWM',0,254,.01],['Proportional gain',0,5,.001],['Integral gain',0,10,.001],['Launch PWM',0,255,1]],4],['LINECFG',[['Reference PWM',1,255,1],['Minimum PWM',0,255,1]],9]];
const inputs=[],outputs=[];let basicsLoaded=false;
function showValue(i){outputs[i].value=inputs[i].value;inputs[i].setAttribute('aria-valuetext',inputs[i].value+(i===4?' mm/s':''))}
function resetTuning(){inputs.forEach(input=>delete input.dataset.loaded)}
const pace=document.createElement('input');
pace.id='drive0';pace.type='range';pace.min=30;pace.max=601;pace.step=1;
const basicForm=document.createElement('form'),basicSet=document.createElement('fieldset');
const paceLabel=document.createElement('label'),paceValue=document.createElement('output');
paceLabel.htmlFor=pace.id;paceLabel.textContent='Line speed';paceValue.htmlFor=pace.id;
function showPace(){paceValue.value=pace.value==='601'?'MAX · full motor power':pace.value+' mm/s';pace.setAttribute('aria-valuetext',paceValue.value)}
const storedPace=Number(localStorage.getItem('linePace'));
if(storedPace>=30 && storedPace<=601){pace.value=storedPace;basicsLoaded=true;showPace()}
function rememberPace(){localStorage.setItem('linePace',pace.value);basicsLoaded=true;showPace()}
pace.addEventListener('input',rememberPace);
pace.addEventListener('change',()=>act('LINESPEED '+(pace.value==='601'?'MAX':pace.value)));
const apply=document.createElement('button');apply.type='submit';apply.textContent='Apply line speed';
basicSet.disabled=true;basicSet.append(paceLabel,paceValue,pace,apply);basicForm.append(basicSet);
basicForm.onsubmit=e=>{e.preventDefault();act('LINESPEED '+(pace.value==='601'?'MAX':pace.value))};
const stageControls=[];
for(const [key,title,command,min,max,unit] of [['wallSpeed','Wall speed','WALLSPEED',142,601,'mm/s'],['wallDistanceCm','Wall distance','WALLDIST',8,20,'cm'],['arenaSpeed','Arena speed','ARENASPEED',30,601,'mm/s']]){
 const row=document.createElement('div'),label=document.createElement('label'),slider=document.createElement('input'),value=document.createElement('output');
 row.className='sliderRow';slider.type='range';slider.min=min;slider.max=max;slider.step=1;slider.id=key;label.htmlFor=key;label.textContent=title;value.htmlFor=key;
 const display=()=>{value.value=slider.value==='601'?'MAX':slider.value+' '+unit;slider.setAttribute('aria-valuetext',value.value)};
 slider.oninput=()=>{slider.dataset.editing='1';display()};
 slider.onchange=()=>act(command+' '+(slider.value==='601'?'MAX':slider.value));
 stageControls.push({key,slider,display,command});row.append(label,value,slider);basicSet.append(row);
}
el('speeds').append(basicForm);
for(const [command,fields,offset] of groups){const form=document.createElement('form'),set=document.createElement('fieldset');set.disabled=true;const send=()=>act(command+' '+fields.map((_,i)=>inputs[offset+i].value).join(' '));fields.forEach(([name,min,max,step],j)=>{const i=offset+j,row=document.createElement('div'),label=document.createElement('label'),input=document.createElement('input'),output=document.createElement('output');row.className='sliderRow';input.type='range';input.id='tune'+i;input.min=min;input.max=max;input.step=step;label.htmlFor=input.id;label.textContent=name;output.htmlFor=input.id;label.append(output);inputs[i]=input;outputs[i]=output;input.addEventListener('input',()=>showValue(i));row.append(label,input);set.append(row)});const button=document.createElement('button');button.textContent=command==='LINESPEED'?'Apply individual speeds':command==='LINEMOTOR'?'Apply motor calibration':'Apply PWM settings';set.append(button);form.append(set);form.addEventListener('submit',e=>{e.preventDefault();send()});el('advanced').append(form)}

function controls(){el('tournamentArena').disabled=busy||!token;el('straightTest').disabled=el('wallTest').disabled=el('tournamentWall').disabled=el('tournament').disabled=busy||(!token && snapshot?.owner!=='none');el('claim').disabled=busy||!!token;el('start').disabled=busy||!token;el('arenaStart').disabled=busy||!token;el('release').disabled=busy||!token;document.querySelectorAll('fieldset').forEach(f=>f.disabled=busy||!token);basicSet.disabled=busy||(!token && snapshot?.owner!=='none');sessionStorage.setItem('controlToken',String(token));el('controlHint').textContent=token?'Control is yours. STOP ends the run.':'Autonomous driving continues if the phone disconnects. STOP ends the run.'}
let runId=Date.now().toString(36)+Math.random().toString(36).slice(2,8),runEvents=[];
let traceRecords=[],recording=true,traceFrame=0,traceSegment=0,origin=null,lastPose=null,lastRobotMs=null,lastEpoch=null,lastArrival=0,disconnected=true;
const MAX_SAMPLES=20000,canvas=el('path'),ctx=canvas.getContext('2d');
function clearTrace(){traceRecords=[];runEvents=[];runId=Date.now().toString(36)+Math.random().toString(36).slice(2,8);el("runOutcome").value="unlabelled";el("runNotes").value="";el("markers").textContent="No missed turns marked.";traceSegment++;origin=lastPose?[lastPose.rawX,lastPose.rawY]:null;if(lastPose){lastPose.x=0;lastPose.y=0}el('download').disabled=true;drawPath();pathText()}
function pathText(){el('pathMeta').textContent=lastPose?`x ${lastPose.x.toFixed(0)} mm · y ${lastPose.y.toFixed(0)} mm · heading ${(lastPose.heading*180/Math.PI).toFixed(0)}° · ${traceRecords.length} samples · ${recording?'recording':'trail paused'}`:'Waiting for encoder position…'}
function trace(s){const now=Date.now();lastArrival=now;el('linkStatus').textContent='Live';
 if(!s.poseReady||!Array.isArray(s.pose)||!s.pose.every(Number.isFinite)){el('pathMeta').textContent='Encoder position unavailable';return}
 if(lastRobotMs!==null&&(s.ms<lastRobotMs||s.poseEpoch!==lastEpoch)){traceFrame++;traceSegment++;origin=null;resetTuning()}
 if(disconnected){traceSegment++;disconnected=false}
 lastRobotMs=s.ms;lastEpoch=s.poseEpoch;if(!origin)origin=s.pose.slice(0,2);
 lastPose={ms:s.ms,receivedAt:now,frame:traceFrame,segment:traceSegment,poseEpoch:s.poseEpoch,x:s.pose[0]-origin[0],y:s.pose[1]-origin[1],heading:s.pose[2],rawX:s.pose[0],rawY:s.pose[1],ir:s.ir,pwm:s.pwm,speed:s.speed,mode:s.mode,cm:s.cm,lastExit:s.lastExit,state:s.state,tune:s.tune};
 if(recording){if(traceRecords.length>=MAX_SAMPLES){recording=false;el('record').textContent='Resume trail';el('message').textContent='Recording is full. Download the run, then clear the trail.'}else traceRecords.push(lastPose)}
 el('download').disabled=!traceRecords.length;el('mark').disabled=false;pathText();drawPath()}
function drawPath(){const w=canvas.clientWidth,h=canvas.clientHeight,dpr=window.devicePixelRatio||1;if(!w||!h)return;canvas.width=Math.round(w*dpr);canvas.height=Math.round(h*dpr);ctx.setTransform(dpr,0,0,dpr,0,0);ctx.clearRect(0,0,w,h);
 const points=traceRecords.filter(p=>p.frame===traceFrame);const bounds=lastPose?[...points,lastPose]:points;let xmin=-200,xmax=200,ymin=-150,ymax=150;for(const p of bounds){xmin=Math.min(xmin,p.x);xmax=Math.max(xmax,p.x);ymin=Math.min(ymin,p.y);ymax=Math.max(ymax,p.y)}const scale=Math.min((w-40)/(xmax-xmin),(h-40)/(ymax-ymin)),cx=(xmin+xmax)/2,cy=(ymin+ymax)/2;const sx=x=>w/2+(x-cx)*scale,sy=y=>h/2-(y-cy)*scale;
 ctx.strokeStyle='#dce5eb';ctx.lineWidth=1;ctx.beginPath();const grid=Math.max(100,Math.ceil(12/scale/100)*100);for(let x=Math.ceil(xmin/grid)*grid;x<=xmax;x+=grid){ctx.moveTo(sx(x),20);ctx.lineTo(sx(x),h-20)}for(let y=Math.ceil(ymin/grid)*grid;y<=ymax;y+=grid){ctx.moveTo(20,sy(y));ctx.lineTo(w-20,sy(y))}ctx.stroke();
 ctx.strokeStyle='#145ca0';ctx.lineWidth=2.5;ctx.beginPath();let segment=-1;for(const p of points){if(p.segment!==segment){ctx.moveTo(sx(p.x),sy(p.y));segment=p.segment}else ctx.lineTo(sx(p.x),sy(p.y))}ctx.stroke();ctx.fillStyle='#536574';ctx.font='12px system-ui';ctx.fillText(`Grid ${grid/10} cm`,12,h-9);
 if(lastPose){ctx.save();ctx.translate(sx(lastPose.x),sy(lastPose.y));ctx.rotate(-lastPose.heading);ctx.fillStyle=disconnected?'#687780':'#b52228';ctx.beginPath();ctx.moveTo(12,0);ctx.lineTo(-8,-7);ctx.lineTo(-4,0);ctx.lineTo(-8,7);ctx.closePath();ctx.fill();ctx.restore()}}
el('mark').onclick=()=>{if(!lastPose)return;runEvents.push({kind:'missed-turn',ms:lastPose.ms,frame:lastPose.frame,receivedAt:Date.now()});el('markers').textContent=runEvents.length+' missed turn(s) marked.'};
el('clear').onclick=clearTrace;el('record').onclick=()=>{recording=!recording;traceSegment++;el('record').textContent=recording?'Pause trail':'Resume trail';pathText()};
el('download').onclick=()=>{const blob=new Blob([JSON.stringify({format:'cogs-robot-trace-v2',run:{id:runId,course:el('courseName').value,outcome:el('runOutcome').value,notes:el('runNotes').value},events:runEvents,units:{position:'mm',heading:'radians',robotTime:'ms'},note:'Encoder estimate; frames have separate origins; segments break on connection loss or paused recording.',samples:traceRecords},null,2)],{type:'application/json'}),url=URL.createObjectURL(blob),a=document.createElement('a');a.href=url;a.download='COGS-Robot-Run-'+new Date().toISOString().replace(/[:.]/g,'-')+'.json';a.click();setTimeout(()=>URL.revokeObjectURL(url),1000)};
new ResizeObserver(drawPath).observe(canvas);
function renderIR(mask){['irLeft','irCentre','irRight'].forEach((id,i)=>{const reading=mask==null?'unknown':mask&(4>>i)?'tape':'floor',value=reading==='unknown'?'—':reading==='tape'?'TAPE':'floor',node=el(id);if(node.textContent!==value)node.textContent=value;node.parentElement.dataset.reading=reading})}
const radarPlot=el('radarPlot'),radarCtx=radarPlot.getContext('2d');
let radarSweep=null,radarPoints=new Map(),radarBlocked=null;
function renderRadar(s){
 const packet=s?.radar,key=packet?[s.poseEpoch,packet.sweep].join('/'):null;
 const restarted=s&&snapshot&&s.ms<snapshot.ms;
 if(restarted)radarBlocked=null;
 const moved=s&&snapshot&&s.poseEpoch===snapshot.poseEpoch&&!restarted&&s.pose?.some((v,i)=>v!==snapshot.pose?.[i]);
 if(key&&(s.pwm?.some(v=>v!==0)||moved))radarBlocked=key;
 const active=(s?.mode==='ARENA_SEARCH' && s.state.startsWith('OBJECT_'))||s?.mode==='RADAR_SCAN';
 const fresh=packet&&((s.ms-packet.ms)>>>0)<=2000;
 const r=active&&fresh&&key!==radarBlocked&&packet.points?.length?packet:null;
 if(!r||key!==radarSweep||restarted){radarPoints.clear();radarSweep=key}
 if(r){
  const newest=r.points||[];
  for(const [angle,range,segment] of newest)radarPoints.set(angle,{angle,range,segment});
 }
 let points=[...radarPoints.values()].sort((a,b)=>a.angle-b.angle),lock=r?.lock||[],age=r?((s.ms-r.ms)>>>0):0;
 const last=packet?.last;
 if(last){
   const starts=new Set(last.starts);let segment=0;
   points=last.ranges.map((range,i)=>{
     if(starts.has(i))segment++;
     return {angle:-90+3*i,range,segment:range>0?segment:0,
             selected:last.rank>0 && i>=last.edges[0] && i<=last.edges[1]};
   });
   lock=last.rank?last.target:[];
 }
 const extent=Math.max(500,...points.map(p=>p.range),lock[1]||0);
 const w=radarPlot.width,h=radarPlot.height,x=w/2,y=h-25,k=Math.min((x-12)/extent,(y-15)/extent);
 const xy=(a,d)=>[x-Math.sin(a*Math.PI/180)*d*k,y-Math.cos(a*Math.PI/180)*d*k];
 const c=radarCtx;c.clearRect(0,0,w,h);c.strokeStyle='#bac9d2';c.lineWidth=1;
 c.beginPath();c.moveTo(x,y);c.lineTo(x,y-extent*k);c.stroke();
 for(const fraction of [.5,1]){const tick=y-extent*k*fraction;c.fillRect(x-3,tick,6,1)}
 c.font='15px system-ui';c.fillStyle='#536574';c.fillText('Forward',x+5,17);c.fillText('Left',10,y+15);c.fillText('Right',w-48,y+15);
 c.fillText(Math.round(extent)+' mm',x+6,y-extent*k+30);
 const colors=['#236393','#22746b','#635786'];
 let previous=null;
 for(const p of points){
  if(p.range<=0){previous=null;continue}
  const [px,py]=xy(p.angle,p.range);
  c.strokeStyle=c.fillStyle=p.selected?'#ad4209':colors[(p.segment+2)%colors.length];
  if(previous && previous.segment===p.segment && p.angle-previous.angle<=3){
    c.lineWidth=p.selected?5:2;c.beginPath();c.moveTo(...xy(previous.angle,previous.range));c.lineTo(px,py);c.stroke();
  }
  c.beginPath();c.arc(px,py,p.selected?4:3,0,2*Math.PI);c.fill();previous=p;
 }
 if(lock.length===3){
   const [px,py]=xy(lock[0],lock[1]);c.strokeStyle='#a3370b';c.lineWidth=3;c.strokeRect(px-8,py-8,16,16);
   c.fillStyle='#772605';c.font='bold 16px system-ui';c.fillText('Target',Math.min(w-57,px+12),Math.max(18,py-10));
 }
 const bearing=a=>a===0?'straight ahead':Math.abs(a)+'° '+(a>0?'left':'right');
 el('radarMeta').textContent=!s?'Scanner updates interrupted.':!packet?'Waiting for the first scan.':!r?'No current stationary sweep · '+s.state:
  'Sweep '+r.sweep+' · '+points.filter(p=>p.range>0).length+' returns · '+(age/1000).toFixed(1)+' s since sample · '+s.state+(r.sweepMs?' · Last sweep '+(r.sweepMs/1000).toFixed(2)+' s':'')+
  (lock.length===3?' · Target □ '+lock[0]+'°, '+lock[1]+' mm away, '+lock[2]+' mm wide':' · No target lock');
 if(last){
   const decision=last.rank?
     ['','Weak candidate','Clipped candidate','Foreground candidate'][last.rank]+' at '+bearing(lock[0])+', '+(lock[1]/10).toFixed(1)+' cm away, '+lock[2]+' mm wide':
     'No target selected';
   const action=last.bench?'Scan in place':last.rank?'Chosen drive heading: '+bearing(last.turn):'Chosen drive heading: straight ahead (fallback)';
   const delta=s.pose?.[2]-last.heading;
   const actual=!last.bench && s.poseReady && s.poseEpoch===last.epoch && Number.isFinite(delta)?
     ' · Encoder heading since scan: '+bearing(Math.round(Math.atan2(Math.sin(delta),Math.cos(delta))*180/Math.PI)):'';
   el('radarMeta').textContent='Last completed sweep '+last.id+' · '+points.filter(p=>p.range>0).length+' returns · '+last.groups+' foreground groups in range · '+decision+' · '+action+actual;
 }
 const rows=points.map(p=>{const tr=document.createElement('tr');for(const v of [p.angle,p.range>0?p.range:p.range===-1?'No return':'Invalid echo']){const td=document.createElement('td');td.textContent=v;tr.append(td)}return tr});el('radarRows').replaceChildren(...rows);
}
el('radarScan').onclick=()=>act('RADAR SCAN');
function displayRun(s,stale=false){
 if(!s)return;
 const state=s.state.replaceAll('_',' ').toLowerCase();
 const mode=(s.run||s.mode).replaceAll('_',' ').toLowerCase();
 const status=mode+' · '+state;
 el('runStatus').textContent=stale?'Last confirmed: '+status+' · current mode unknown':status;
 const range=v=>v>=0?v+' cm':'no echo';
 let readings='Wheel PWM L / R '+s.pwm.join(' / ')+' · measured '+s.speed.map(Math.round).join(' / ')+' mm/s';
 if(s.cm){
   const scanning=s.mode==='RADAR_SCAN'||s.state==='OBJECT_FRONT_SWEEP'||s.state==='OBJECT_EDGE_SWEEP';
   const entering=s.state==='TOURNAMENT_ARENA_ENTRY_LEFT'||s.state==='TOURNAMENT_ENTERING_ARENA';
   readings+=' · left sonar '+(s.mode==='ARENA_SEARCH'||scanning||entering?'paused':range(s.cm[0]));
   if(scanning){
     const point=s.radar?.points?.at(-1);
     const fresh=point&&((s.ms-s.radar.ms)>>>0)<=2000;
     readings+=fresh?' · scanner '+point[0]+'° · '+(point[1]>0?range(point[1]/10):point[1]===-1?'no return':'invalid echo'):' · waiting for scan sample';
   }else if(entering)readings+=' · scanner aimed right';
   else readings+=' · front '+range(s.cm[1]);
 }
 el('runReadings').textContent=(stale?'Last readings · ':'')+readings;
 el('runExit').textContent=s.mode==='MANUAL' && s.lastExit?s.lastExit:'';
}
function render(s){
 for(const {key,slider,display} of stageControls){
   if(s[key]!=null && (!slider.dataset.editing || Number(slider.value)===s[key])){
     delete slider.dataset.editing;slider.value=s[key];display();
   }
 }
 displayRun(s);snapshot=s;renderRadar(s);el('arenaState').textContent=s.mode==='ARENA_SEARCH'||s.state.startsWith('OBJECT_')||s.state==='ENCODER_STALL'?s.state:'';trace(s);renderIR(s.ir);el('status').textContent=`Control: ${s.owner}\n${s.mode} · ${s.state} · phase ${s.phase}\nTape L / C / R: ${[4,2,1].map(b=>s.ir&b?'TAPE':'floor').join(' / ')}\nWheel speed: ${s.speed.join(' / ')} mm/s\nMotor PWM: ${s.pwm.join(' / ')}\nLongest radio service: ${(s.radioMaxUs/1000).toFixed(2)} ms`;
 if(!basicsLoaded){pace.value=s.fullLinePower?601:s.tune[0];showPace();basicsLoaded=true}inputs.forEach((input,i)=>{if(!input.dataset.loaded){input.value=s.tune[i];input.dataset.loaded='1';showValue(i)}});el('applied').textContent=s.fullLinePower?'On robot: MAX · full line power': 'On robot: driving '+s.tune[0]+' mm/s · turn outside/inside '+s.tune[2]+'/'+s.tune[3]+' mm/s · recovery '+s.tune[1]+' mm/s.'}
async function request(command,ownedToken=token,keepalive=false){const response=await fetch(command?'/command':'/status',{method:command?'POST':'GET',headers:command?{'X-Robot-Control':'1','X-Robot-Token':String(ownedToken),'Content-Type':'text/plain'}:{},body:command||undefined,cache:'no-store',signal:AbortSignal.timeout(1100),keepalive});const s=await response.json();if(!response.ok||!s.ok)throw Object.assign(new Error(s.owner==='USB'?'USB owns control. Disconnect its controller first.':`Command rejected: ${s.state}. Take control again if the session expired.`),{robot:s});return s}
function markLost(){displayRun(snapshot,true);disconnected=true;renderRadar(null);renderIR(null);el('linkStatus').textContent='Connection lost';drawPath()}
async function act(command){if(polling){queued=command;el('message').textContent='Waiting to send '+command+'…';return}if(busy)return;busy=true;controls();const epoch=generation;try{if(!token && (command==='STRAIGHTTEST'||command==='TOURNAMENT'||command==='TOURNAMENT WALL'||command==='TOURNAMENT LEFT'||command.startsWith('WALLTEST')||command.startsWith('LINESPEED ')||command.startsWith('WALLDIST ')||command.startsWith('WALLSPEED ')||command.startsWith('ARENASPEED '))){
 const claim=await request('CLAIM');if(epoch!==generation)return;token=claim.token;
 }
 if(command!=='TOURNAMENT WALL' && (command.startsWith('TOURNAMENT')||command==='WALLTEST'||command==='ARENA'||command==='MODE LINE') && localStorage.getItem('linePace') &&
    Number(pace.value)!==(snapshot?.fullLinePower?601:snapshot?.tune[0])){
   await request('LINESPEED '+(pace.value==='601'?'MAX':pace.value));if(epoch!==generation)return;
 }
 const s=await request(command);if(epoch!==generation)return;token=s.token;if(command.startsWith('PROFILE ')||command.split(' ').length===5 && command.startsWith('LINESPEED ')){pace.value=s.fullLinePower?601:s.tune[0];rememberPace()}if(command.startsWith('PROFILE ')||command.startsWith('LINESPEED '))resetTuning();render(s);el('message').textContent=command==='STRAIGHTTEST'?'Equal power to both wheels for one second.':command.startsWith('WALLTEST')?'Wall test started.':command==='RADAR SCAN'?'Stationary scan started.':command.startsWith('TOURNAMENT')?'Tournament started.':command==='ARENA'?'Object search started.':command==='CLAIM'?'Wi-Fi control ready.':command.startsWith('MODE')?'Line following started.':/^(LINE|WALL|ARENA)SPEED /.test(command)?'Speeds applied.':command==='RELEASE'?'Control released.':'Settings applied.'}catch(e){if(epoch===generation){if(command.startsWith('WALLDIST '))delete el('wallDistanceCm').dataset.editing;if(e.robot){token=e.robot.token||0;render(e.robot);el('message').textContent=e.message}else{markLost();el('message').textContent=command+' unconfirmed. Waiting for robot status.'}}}finally{if(epoch===generation){busy=false;controls()}}}
async function stop(){const owned=!!token;generation++;queued=null;token=0;busy=false;controls();el('message').textContent='Sending Stop…';const epoch=generation;try{const s=await request('STOP',0,true);if(epoch===generation){render(s);el('message').textContent='Stopped.'}}catch(e){if(epoch===generation){markLost();el('message').textContent='STOP unconfirmed. Press STOP again or switch off motor power.'}}}
el('tournamentArena').onclick=()=>act('TOURNAMENT ARENA');
el('straightTest').onclick=()=>act('STRAIGHTTEST');
el('wallTest').onclick=()=>act('WALLTEST');
el('tournamentWall').onclick=()=>act('TOURNAMENT WALL');
el('tournament').onclick=()=>act('TOURNAMENT');
el('arenaStart').onclick=()=>act('ARENA');
el('coursePreset').onclick=()=>act('PROFILE COURSE');
el('fastPreset').onclick=()=>act('PROFILE FASTER');
el('claim').onclick=()=>act('CLAIM');el('start').onclick=()=>act('MODE LINE');el('release').onclick=()=>act('RELEASE');el('stop').onclick=stop;
async function poll(){
 if(!busy&&!document.hidden){
  polling=true;
  const epoch=generation,owned=token;
  let data;
  try{
   try{data=await request(owned?'HEARTBEAT':null)}
   catch(error){
    if(!owned||error.robot||epoch!==generation||document.hidden)throw error;
    // Only a heartbeat is safe to repeat after an unanswered request.
    data=await request('HEARTBEAT',owned);
   }
   if(epoch===generation){
    if(owned)token=data.token;
    const stopped=data.mode==='MANUAL' && data.state.startsWith('OBJECT_');
    const restored=disconnected,changed=data.state!==snapshot?.state;
    render(data);
    if(data.state==='STRAIGHT_TEST_DONE')el('message').textContent='Straight test finished.';
    else if(data.state==='ENCODER_STALL')el('message').textContent='Stopped: no encoder movement on '+(['a commanded wheel','the left wheel (D12)','the right wheel (A4)','both wheels'][data.stallWheels||0])+'.';
    else if(data.mode==='TOURNAMENT' || data.mode==='ARENA_SEARCH')el('message').textContent='';
    else if(changed && data.mode==='MANUAL' && data.state==='STOPPED')el('message').textContent='Stopped.';
    else if(data.state==='WALL_TEST_EXIT_TAPE')el('message').textContent='Wall test finished at exit tape.';
    else if(stopped&&(owned||changed||restored))el('message').textContent='Search stopped: '+data.state;
    else if(restored && el('message').textContent.startsWith('Connection lost.'))el('message').textContent='Connection restored. Robot state: '+data.state;
   }
  }catch(error){
   if(epoch===generation){
    const unsent=queued;queued=null;
    if(error.robot)token=error.robot.token||0;
    if(error.robot){
     if(owned && !token && error.robot.owner==='none'){
       try{const claim=await request('CLAIM',0);if(epoch===generation){token=claim.token;render(claim)}}catch{}
     }
     if(token){el('message').textContent='Control restored.'}else{
     render(error.robot);
     el('message').textContent='Control session expired. Robot state: '+error.robot.state+'.';}
    }else if(data){
     el('message').textContent='Received robot status but could not display it: '+error.message;
    }else{
     markLost();
     el('message').textContent=unsent?'Connection lost. '+unsent+' was not sent.':'Connection lost. Waiting for robot status.';
    }
   }
  }finally{
   polling=false;
   if(epoch===generation){
    controls();
    if(queued){const command=queued;queued=null;act(command)}
   }
  }
 }
 setTimeout(poll,250);
}
setInterval(()=>{if(lastArrival&&Date.now()-lastArrival>1500){displayRun(snapshot,true);disconnected=true;renderRadar(null);renderIR(null);el('linkStatus').textContent='Waiting for updates';drawPath()}},500);
document.addEventListener('visibilitychange',()=>{if(document.hidden){disconnected=true;}});controls();poll();
</script></html>)HTML";
