"use strict";

const $=id=>document.getElementById(id);
const {initial,aim,read,interrupt,advance,sample,clamp}=RoverModel;
const map=$("map"), seek=$("seek"), modes=document.querySelectorAll("[data-mode]");
let mode="lab", sim, rows, cursor, running=false, lastFrame, frame;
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

function replayPose(row) {
  // Illustrate the direction of the recorded velocity commands. The traces
  // have no odometry, so this view does not claim measured position.
  const p=initial();
  p.x=140;p.y=270;p.angle=-.1;p.bx=580;p.by=225;
  for(let i=0; i<rows.length && rows[i][0]<row[0]; i++) {
    const [, , speed,turn]=rows[i];
    p.angle+=turn*.048;
    p.x+=Math.cos(p.angle)*speed*2.2;
    p.y+=Math.sin(p.angle)*speed*2.2;
  }
  if(mode==="photo") {p.x=220;p.y=245;p.by=243;}
  p.fault=row[1]==="SENSOR_FAULT";
  return p;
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
    row=sample(rows,cursor);
    pose=replayPose(row);
    state=label(row[1]);
    const event=rows.filter(r=>r[0]<=cursor && r[6]).at(-1);
    tip=event[6]+".";
    if(row[1]==="SENSOR_FAULT")tip="The last reading arrived at 18.9 s. After 300 ms both commands drop to zero.";
    if(row[1]==="COOLDOWN")tip="Eight smiling frames triggered one photo at 6.2 s. The controller waits two seconds.";
    $("time").textContent=(row[0]/1000).toFixed(1)+" / "+(max/1000).toFixed(1)+" s";
    seek.value=row[0];
    seek.setAttribute("aria-valuetext",$("time").textContent);
  }
  if($("state").textContent!==state) $("state").textContent=state;
  $("why").textContent=tip;
  $("linear").textContent=signed(row[2]);
  $("angular").textContent=signed(row[3]);
  const frames=clamp(Math.floor((row[0]-5500)/100)+1,0,8);
  $("field").textContent=photo?"Smiling frames":"IR ratio";
  $("reading").textContent=photo?(row[0]>=8200?"0":frames)+" / 8":row[5]===null?"No data":pct(row[5]);
  $("band").hidden=photo;
  $("marker").hidden=!photo&&row[5]===null;
  $("marker").style.left=(photo?(row[0]>=8200?0:frames/8):clamp(row[5]*2,0,1))*100+"%";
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
  modes.forEach(b=>b.setAttribute("aria-pressed",String(b.dataset.mode===mode)));
  $("title").textContent=lab?"Beacon tracking":photo?"Smile capture":"Navigation replay";
  $("hint").textContent=lab?"Drag the beacon or tap the map to change the target.":
    "Play the C++ trace or scrub the timeline to inspect each decision.";
  $("source").textContent=lab?"Interactive model":"C++ replay";
  $("bottom-title").textContent=lab?"Next 5 seconds":"Drive commands";
  $("note").textContent=lab?"Simplified model · IR strength follows alignment. Switch to Navigation or Photography for recorded C++ output.":
    "Synthetic inputs · Recorded C++ commands, normalized from −1 to +1. The scene is an illustration.";
  $("signal").hidden=!lab;
  $("timeline").hidden=$("events").hidden=lab;
  map.classList.toggle("recorded",!lab);
  map.tabIndex=lab?0:-1;
  map.setAttribute("aria-label",lab?"Beacon map. Arrow keys move the target.":"Illustration of recorded controller output.");
  $("events").replaceChildren();
  if(!lab){
    seek.max=rows.at(-1)[0];seek.step=100;
    const markers=photo?[2300,4000,5500,6200]:[9500,11200,15600,19200];
    for(const ms of markers){
      const b=document.createElement("button"), t=document.createElement("span");
      t.textContent=(ms/1000).toFixed(1)+" s";
      b.append(t,sample(rows,ms)[6]);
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
