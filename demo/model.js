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
    s.seconds+=dt;
    if(s.lostAt!==null && s.seconds-s.lostAt>=0.30-1e-9) s.fault=true;
    const {speed,turn}=read(s);
    s.angle+=turn*dt*1.75;
    const step=speed*dt*88;
    if(step) {
      const prev=s.trail.at(-1);
      if(!prev||Math.hypot(s.x-prev.x,s.y-prev.y)>4) s.trail.push({x:s.x,y:s.y});
      if(s.trail.length>500) s.trail.shift();
      s.x=clamp(s.x+step*Math.cos(s.angle),70,710);
      s.y=clamp(s.y+step*Math.sin(s.angle),90,406);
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
