"use strict";

// A visual teaching model. World units and turn rates are illustrative.
// The ratio bands and dropout interval use the navigation profile defaults.
const RoverModel = (() => {
  const clamp = (n,min,max) => Math.min(max,Math.max(min,n));
  function initial() {
    return {x:204,y:307,angle:-0.36,bx:585,by:161,seconds:0,lostAt:null,fault:false,trail:[]};
  }
  function aim(s,x,y) {
    s.bx=clamp(x,70,710);
    s.by=clamp(y,104,399);
  }
  function read(s) {
    const dx=s.bx-s.x, dy=s.by-s.y;
    const distance=Math.hypot(dx,dy);
    const offset=Math.atan2(dy,dx)-s.angle;
    const error=Math.atan2(Math.sin(offset),Math.cos(offset));
    const ratio=0.295*Math.max(0,Math.cos(error))**3;
    const missing=s.lostAt!==null;
    const stopped=s.fault || distance<=116;
    const speed=stopped ? 0 : ratio>=0.27 ? Math.min(1,(distance-110)/90) : 0;
    // Screen Y points down. A target above a right-facing rover needs positive yaw.
    const turn=stopped ? 0 : clamp(-error*1.8,-1,1);
    const state=s.fault ? "Sensor fault" : missing ? "Last sample" :
      stopped ? "Target reached" : speed ? "Approaching" : "Searching";
    if(missing && !s.fault) {
      return {state,ratio:null,speed:s.last.speed,turn:s.last.turn,distance};
    }
    return {state,ratio:missing||s.fault ? null : ratio,speed,turn,distance};
  }
  function interrupt(s) {
    s.last=read(s);
    s.lostAt=s.seconds;
  }
  // Match the Uno mixer. These are normalized targets, not measured wheel speeds.
  function wheelTargets(linear,angular) {
    return {left:clamp(linear-angular,-1,1),right:clamp(linear+angular,-1,1)};
  }
  function travel(p,distance,yaw) {
    // Positive yaw is a left turn. Canvas angles increase clockwise.
    const half=-yaw/2;
    const chord=distance*(half ? Math.sin(half)/half : 1);
    p.x+=chord*Math.cos(p.angle+half);
    p.y+=chord*Math.sin(p.angle+half);
    p.angle+=2*half;
  }
  function advance(s,dt) {
    if(s.fault) return;
    const {speed,turn}=read(s);
    // A frame crossing the timeout still moves on the last command up to the deadline.
    const deadline=s.lostAt===null ? Infinity : s.lostAt+0.30;
    if(s.seconds+dt>=deadline-1e-9) {
      dt=deadline-s.seconds;
      s.seconds=deadline;
      s.fault=true;
    } else s.seconds+=dt;

    if(speed && dt) {
      const prev=s.trail.at(-1);
      if(!prev||Math.hypot(s.x-prev.x,s.y-prev.y)>4) s.trail.push({x:s.x,y:s.y});
      if(s.trail.length>500) s.trail.shift();
    }
    travel(s,speed*dt*88,turn*dt*1.75);
    s.x=clamp(s.x,70,710);
    s.y=clamp(s.y,90,406);
  }
  function sample(rows,ms) {
    let index=0;
    while(index+1<rows.length && rows[index+1][0]<=ms) index++;
    return rows[index];
  }
  function replay(rows,mode) {
    // The traces contain commands only. Magnify the short photography movements
    // so the framing adjustment is visible even on a small screen.
    const photo=mode==="photo";
    const pose=photo ? {x:200,y:245,angle:0.16,bx:580,by:243} :
      {x:140,y:270,angle:0.1,bx:580,by:225};
    function step(p,row,ms) {
      const dt=(ms-row[0])/1000;
      travel(p,row[2]*dt*(photo?1000:22),row[3]*dt*(photo?1.6:0.48));
    }
    let event=rows[0];
    // Cache poses at sample boundaries so seeking backwards and playing forward
    // show the same scene. A command applies until the next timestamp.
    const frames=rows.map((row,i)=>{
      if(i) step(pose,rows[i-1],row[0]);
      if(row[6]) event=row;
      if(photo) {
        // The synthetic trace supplies a smile on every sample from the
        // detection event through capture. Hold the result only during cooldown.
        const smiling=row[1]==="WAIT_SMILE" && event[6]==="Smile detected";
        if(row[6]==="Capture triggered" || smiling) pose.smiles=(pose.smiles||0)+1;
        else if(row[1]!=="COOLDOWN") pose.smiles=0;
        pose.hand=event[6]==="Hand detected";
        pose.face=["WAIT_SMILE","ADJUSTING","SETTLING","COOLDOWN"].includes(row[1]) &&
          event[6]!=="Hand confirmed";
      } else {
        if(row[1].startsWith("BEACON_")) pose.beacon=true;
        if(row[5]!==null) pose.lastSignal=row[0];
      }
      return [row[0],{...pose},row,event];
    });
    return ms=>{
      const time=clamp(ms,frames[0][0],frames.at(-1)[0]);
      const [,origin,row,event]=sample(frames,time);
      const p={...origin,trail:[],fault:row[1]==="SENSOR_FAULT"};
      p.lostAt=!photo && row[5]===null ? p.lastSignal : null;
      step(p,row,time);
      return {pose:p,row,event};
    };
  }
  return {initial,aim,read,interrupt,advance,sample,clamp,wheelTargets,replay};
})();
if (typeof module!=="undefined") module.exports=RoverModel;
