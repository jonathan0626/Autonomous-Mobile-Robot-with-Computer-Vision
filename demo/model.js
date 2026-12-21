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
    const turn=stopped ? 0 : clamp(error*1.8,-1,1);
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

    // Integrate the constant command along its arc, independent of frame size.
    const halfTurn=turn*dt*1.75/2;
    const heading=s.angle+halfTurn;
    const chord=speed*dt*88*(halfTurn ? Math.sin(halfTurn)/halfTurn : 1);
    s.angle+=2*halfTurn;
    if(chord) {
      const prev=s.trail.at(-1);
      if(!prev||Math.hypot(s.x-prev.x,s.y-prev.y)>4) s.trail.push({x:s.x,y:s.y});
      if(s.trail.length>500) s.trail.shift();
      s.x=clamp(s.x+chord*Math.cos(heading),70,710);
      s.y=clamp(s.y+chord*Math.sin(heading),90,406);
    }
  }
  function sample(rows,ms) {
    let index=0;
    while(index+1<rows.length && rows[index+1][0]<=ms) index++;
    return rows[index];
  }
  return {initial,aim,read,interrupt,advance,sample,clamp};
})();
if (typeof module!=="undefined") module.exports=RoverModel;
