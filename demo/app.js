"use strict";

const $=id=>document.getElementById(id);
const {initial,aim,read,interrupt,advance,replay,wheelTargets,clamp}=RoverModel;
const map=$("map"), seek=$("seek"), modes=document.querySelectorAll("[data-mode]");
let mode="lab", sim, rows, cursor, playback, running=false, lastFrame, frame;
const pct=n=>(n*100).toFixed(1)+"%";
const signed=n=>(n>0?"+":"")+n.toFixed(2);
const label=s=>s.toLowerCase().replaceAll("_"," ").replace(/^./,a=>a.toUpperCase());
const labInfo={
  Approaching:"The beacon is in the sensor cone. The rover slows down as it gets closer.",
  Searching:"The beacon is off axis. The rover turns in place until the signal enters the lock band.",
  "Target reached":"The rover has stopped near the beacon. Move the target to try another approach.",
  "Last sample":"The feed is off. The model holds its last command for up to 300 ms.",
  "Sensor fault":"No fresh sensor data for 300 ms. Both commands stay at zero until you reset.",
};
function play(value) {
  running=value;
  cancelAnimationFrame(frame);
  $("run-label").textContent=value?"Pause":sim.fault?"Reset & run":mode==="lab"?"Run rover":cursor>=rows.at(-1)[0]?"Replay":"Play";
  $("play").setAttribute("d",value?"M5 4h5v16H5z M14 4h5v16h-5z":"M6 3v18l14-9z");
  if(value) { lastFrame=performance.now(); frame=requestAnimationFrame(tick); }
}
function tick(now) {
  const dt=clamp((now-lastFrame)/1000,0,.08);
  lastFrame=now;
  if(mode==="lab"){
    advance(sim,dt);
    if(sim.fault || (sim.lostAt===null && read(sim).distance<=116)) play(false);
  } else {
    cursor=Math.min(rows.at(-1)[0],cursor+dt*1000);
    if(cursor>=rows.at(-1)[0]) play(false);
  }
  render();
  if(running)frame=requestAnimationFrame(tick);
}

function render() {
  const lab=mode==="lab", photo=mode==="photo";
  let row, pose, max, state, tip;
  if(lab){
    pose=sim;
    const current=read(sim);
    row=[0,current.state,current.speed,current.turn,null,current.ratio];
    state=current.state;
    tip=labInfo[state];
    max=5000;
    const future={...sim,trail:[]};
    rows=[row];
    for(let ms=100;ms<=max;ms+=100) {
      advance(future,.1);
      const {speed,turn}=read(future);
      rows.push([ms,null,speed,turn]);
    }
    $("time").textContent=sim.seconds.toFixed(1)+" s";
    $("signal").textContent=sim.fault?"Reset sensors":"Cut sensor feed";
    $("signal").disabled=sim.lostAt!==null&&!sim.fault;
  } else {
    max=rows.at(-1)[0];
    const current=playback(cursor);
    row=current.row;
    pose=current.pose;
    state=label(row[1]);
    const event=current.event;
    tip=event[6]+".";
    if(pose.fault && pose.lastSignal!==undefined) {
      tip="The last reading arrived at "+(pose.lastSignal/1000).toFixed(1)+" s. After "+
        (event[0]-pose.lastSignal)+" ms both commands drop to zero.";
    }
    if(row[1]==="COOLDOWN")tip=pose.smiles+" smiling frames triggered one photo at "+(event[0]/1000).toFixed(1)+" s. Cooling down.";
    $("time").textContent=(row[0]/1000).toFixed(1)+" / "+(max/1000).toFixed(1)+" s";
    seek.value=row[0];
    seek.setAttribute("aria-valuetext",$("time").textContent);
  }
  if($("state").textContent!==state) $("state").textContent=state;
  $("why").textContent=tip;
  $("linear").textContent=signed(row[2]);
  $("angular").textContent=signed(row[3]);
  const wheels=wheelTargets(row[2],row[3]);
  $("left").textContent=signed(wheels.left);
  $("right").textContent=signed(wheels.right);
  $("field").textContent=photo?"Smiling frames":"IR ratio";
  $("reading").textContent=photo?pose.smiles+" / 8":row[5]===null?"No data":pct(row[5]);
  $("band").hidden=photo;
  $("marker").hidden=!photo&&row[5]===null;
  $("marker").style.left=(photo?pose.smiles/8:clamp(row[5]*2,0,1))*100+"%";
  $("detail").textContent=photo?"Synthetic input · 10 frames / s":"Lock band 27–32%  ·  scale 0–50%";
  Scene.paint(map,pose,mode,row);
  Scene.graph($("graph"),rows,max,lab?0:cursor);
}

function jump(ms) {
  cursor=Number(ms);play(false);render();
}

function select(next) {
  mode=next;cursor=0;sim=initial();
  const lab=mode==="lab",photo=mode==="photo";
  rows=lab?[]:window.roverTraces[mode];
  playback=lab?null:replay(rows,mode);
  modes.forEach(b=>b.setAttribute("aria-pressed",String(b.dataset.mode===mode)));
  $("title").textContent=lab?"Beacon tracking":photo?"Smile capture":"Navigation replay";
  $("hint").textContent=lab?"Drag the beacon or tap the map to change the target.":
    "Play the C++ trace or scrub the timeline to inspect each decision.";
  $("source").textContent=lab?"Interactive model":"C++ replay";
  $("bottom-title").textContent=lab?"Next 5 seconds":"Drive commands";
  $("note").textContent="Positive steering turns left. Wheel targets range from −1 to +1. "+
    (lab?"This model simulates IR strength from alignment.":
    "C++ commands from synthetic inputs. "+(photo?"Camera movements are enlarged for clarity.":"Motion is illustrative."));
  $("signal").hidden=!lab;
  $("timeline").hidden=$("events").hidden=lab;
  map.classList.toggle("recorded",!lab);
  map.tabIndex=lab?0:-1;
  map.setAttribute("aria-label",lab?"Beacon map. Arrow keys move the target.":"Illustration of recorded controller output.");
  $("events").replaceChildren();
  if(!lab){
    seek.max=rows.at(-1)[0];seek.step=100;
    const markers=photo?["Hand confirmed","Framing adjustment","Smile detected","Capture triggered"]:
      ["Light threshold confirmed","Bumper pressed","Beacon locked","Sensor timeout"];
    for(const [ms,,,,,,description] of rows){
      if(!markers.includes(description))continue;
      const b=document.createElement("button"), t=document.createElement("span");
      t.textContent=(ms/1000).toFixed(1)+" s";
      b.append(t,description);
      b.dataset.time=ms;b.onclick=()=>jump(ms);
      $("events").append(b);
    }
  }
  play(false);render();
}

function move(x,y) {
  if(mode!=="lab" || sim.lostAt!==null)return;
  aim(sim,x,y);render();
}
map.onpointerdown=e=>{
  if(mode!=="lab" || !e.isPrimary || e.button!==0)return;
  map.setPointerCapture(e.pointerId);move(...Scene.pointer(map,e));
};
map.onpointermove=e=>{if(map.hasPointerCapture(e.pointerId))move(...Scene.pointer(map,e));};
map.onkeydown=e=>{
  if(mode!=="lab") return;
  const directions={ArrowLeft:[-24,0],ArrowRight:[24,0],ArrowUp:[0,-24],ArrowDown:[0,24]};
  if(!Object.hasOwn(directions,e.key))return;
  e.preventDefault();
  const [dx,dy]=directions[e.key];move(sim.bx+dx,sim.by+dy);
};
$("signal").onclick=()=>{
  if(sim.fault) return select("lab");
  interrupt(sim);play(true);render();
};
$("reset").onclick=()=>select(mode);
$("run").onclick=()=>{
  if(sim.fault) select("lab");
  if(mode!=="lab" && cursor>=rows.at(-1)[0]) cursor=0;
  play(!running);
};
seek.oninput=()=>jump(seek.value);
modes.forEach(b=>b.onclick=()=>select(b.dataset.mode));
document.addEventListener("visibilitychange",()=>{ if(document.hidden)play(false); });
select("lab");
new ResizeObserver(render).observe(map);
document.fonts.ready.then(render);
