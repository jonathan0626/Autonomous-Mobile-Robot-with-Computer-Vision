"use strict";

const Scene = (() => {
  const tau=Math.PI*2, yellow="#ffb447", blue="#55d9e5";
  function context(canvas) {
    const {width:w,height:h}=canvas.getBoundingClientRect();
    const dpi=Math.min(3,window.devicePixelRatio||1);
    const width=Math.round(w*dpi), height=Math.round(h*dpi);
    if(canvas.width!==width||canvas.height!==height) {
      canvas.width=width;
      canvas.height=height;
    }
    const c=canvas.getContext("2d");
    c.setTransform(dpi,0,0,dpi,0,0);
    c.clearRect(0,0,w,h);
    return {c,w,h};
  }
  function line(c,x,y,u,v,color,size=1) {
    c.beginPath(); c.moveTo(x,y); c.lineTo(u,v);
    c.strokeStyle=color; c.lineWidth=size; c.stroke();
  }
  function box(c,x,y,w,h,r,fill,stroke) {
    c.beginPath(); c.roundRect(x,y,w,h,r);
    if(fill) { c.fillStyle=fill;c.fill(); }
    if(stroke){ c.lineWidth=1.7;c.strokeStyle=stroke;c.stroke(); }
  }
  function ring(c,x,y,r,fill,stroke,weight=2) {
    c.beginPath(); c.arc(x,y,r,0,tau);
    if(fill){c.fillStyle=fill;c.fill();}
    if(stroke){c.lineWidth=weight;c.strokeStyle=stroke;c.stroke();}
  }
  function metal(c,top,bottom,...colors) {
    const g=c.createLinearGradient(0,top,0,bottom);
    colors.forEach((color,i)=>g.addColorStop(i/(colors.length-1),color));
    return g;
  }
  function glow(c,x,y,r,color) {
    const g=c.createRadialGradient(x,y,0,x,y,r);
    g.addColorStop(0,color); g.addColorStop(1,"transparent");
    ring(c,x,y,r,g);
  }
  function rover(c,s) {
    c.save();
    c.translate(s.x,s.y); c.rotate(s.angle);
    const steel=metal(c,-59,59,"#455b70","#bfd7e7","#537087","#293f55","#71889b");
    c.shadowColor="#01080fd9"; c.shadowBlur=16; c.shadowOffsetY=9;
    box(c,-84,-45,168,90,14,"#121f2b","#8a9fad");
    c.shadowBlur=0;c.shadowOffsetY=0;
    for (const side of [-1,1]) {
      for (const x of [-52,52]) {
        const y=side*56;
        const tire=metal(c,y-15,y+15,"#0a101c","#415569","#202f40","#0b1321");
        box(c,x-34,y-16,68,32,8,tire,"#020b14");
        for(let j=-28;j<=28;j+=7) {
          line(c,x+j-2,y-12,x+j+1,y,"#07111c",4);
          line(c,x+j+1,y,x+j-2,y+12,"#07111c",4);
          line(c,x+j,y-11,x+j+2,y-2,"#71849a",1);
        }
        box(c,x-17,side*39-5,34,10,3,steel,"#18293a");
        for(const d of [-10,10]) ring(c,x+d,side*39,2.4,"#243646","#b4c8da",1);
      }
      box(c,-91,side*26-8,8,16,3,"#ff612e","#fd9a5a");
      box(c,79,side*29-11,14,22,4,steel,"#43586b");
      ring(c,87,side*29,6,"#102842","#b1e5ee",2);
      ring(c,88,side*29,3,blue);
      glow(c,92,side*29,23,"#5ef5ff88");
    }
    box(c,-79,-36,150,72,9,steel,"#a7bfd0");
    box(c,-72,-31,134,62,6,"#101b29","#33495d");
    box(c,-63,-26,40,52,5,"#1d4150","#416c7d");
    for (const y of [-21,20]) {
      for (let i=0;i<7;i++) box(c,-59+5*i,y-2,3,4,0,"#d5c895");
    }
    for (let j=-14;j<=10;j+=6) line(c,-55,j,-34,j,"#182833",4);
    for (let j=0;j<3;j++) ring(c,-60,-11+j*10,2.3,j===0?yellow:blue);
    box(c,-16,-30,67,60,7,metal(c,-30,30,"#ffdb82","#ffa723","#ea780a"),"#ffca69");
    for(const x of [-9,44]) for (const y of [-23,23]) ring(c,x,y,2.3,"#6c4614","#ffe39e",1);
    for(let j=-12;j<=12;j+=6) line(c,-8,j,5,j,"#7d490b",3);
    box(c,14,-21,22,42,4,"#1f3240","#846342");
    ring(c,25,0,15,steel,"#122129");
    ring(c,25,0,11,"#101b29","#92aabd");
    ring(c,25,0,7,"#143f5f","#177f92");
    ring(c,28,-3,3,"#a9f8ff");
    box(c,57,-20,23,40,5,steel,"#273b48");
    box(c,64,-15,17,30,4,"#132637","#a7bfcc");
    box(c,77,-11,6,22,3,blue);
    line(c,-76,-17,-76,17,"#ffbc4d",3);
    c.restore();
  }

  function geometry(w,h) {
    const scale=Math.min(w/780,h/476);
    return {scale,x:(w-780*scale)/2,y:(h-490*scale)/2};
  }
  function pointer(canvas,event) {
    const rect=canvas.getBoundingClientRect();
    const g=geometry(rect.width,rect.height);
    return [(event.clientX-rect.left-g.x)/g.scale,(event.clientY-rect.top-g.y)/g.scale];
  }
  function paint(canvas,s,mode,row) {
    const {c,w,h}=context(canvas);
    const g=geometry(w,h);
    const step=50*g.scale;
    for(let x=w/2%step;x<w;x+=step) line(c,x,0,x,h,"#203548ab");
    for(let y=h/2%step;y<h;y+=step) line(c,0,y,w,y,"#203548ab");
    for (let x=w/2%(step*2);x<w;x+=step*2) {
      for(let y=h/2%(step*2);y<h;y+=step*2) {
        line(c,x-3,y,x+3,y,"#45637a");line(c,x,y-3,x,y+3,"#45637a");
      }
    }
    c.save();
    c.translate(g.x,g.y); c.scale(g.scale,g.scale);
    const beacon=mode==="lab" || s.beacon;
    const fault=s.fault || s.lostAt!==null;
    const ray=fault ? "#778797" : blue;
    const theta=s.angle;
    c.save();
    c.translate(s.x,s.y);c.rotate(theta);c.translate(81,0);
    const grad=c.createLinearGradient(0,0,350,0);
    grad.addColorStop(0,ray+"8a");grad.addColorStop(1,ray+"02");
    c.beginPath();c.moveTo(0,0);c.arc(0,0,424,-.42,.42);c.closePath();
    c.fillStyle=grad;c.fill();
    for(let r=60;r<390;r+=64) {
      c.beginPath();c.arc(0,0,r,-.42,.42);c.lineWidth=1.7;c.strokeStyle=ray+"70";c.stroke();
    }
    for (const k of [-1,1])line(c,0,0,372,k*166,ray+"61",1.4);
    c.restore();
    if(beacon){
      c.setLineDash([7,8]);
      line(c,s.x,s.y,s.bx,s.by,mode==="lab"&&!fault?yellow+"bb":ray+"99",2);
      c.setLineDash([]);
    }
    const path=s.trail;
    if(path.length) {
      c.beginPath();c.moveTo(path[0].x,path[0].y);
      for(const p of path)c.lineTo(p.x,p.y);
      c.lineTo(s.x,s.y);
      c.lineWidth=4;c.strokeStyle="#508691";c.stroke();
    }
    rover(c,s);
    const x=s.bx,y=s.by;
    const font=Math.max(17,12/g.scale);
    c.font="600 "+font+"px Geist, sans-serif";
    c.textAlign="center"; c.textBaseline="middle";
    if(mode==="photo") {
      const capture=row[1]==="COOLDOWN", smiled=s.smiles>0;
      const ink=capture?yellow:blue;
      box(c,x-94,y-102,188,204,18,"#122838",ink);
      let caption;
      if(s.face) {
        ring(c,x,y,63,"#254258");
        ring(c,x-21,y-13,6,ink); ring(c,x+21,y-13,6,ink);
        if(smiled) {
          c.beginPath();c.arc(x,y,34,.32,Math.PI-.32);c.lineWidth=5;c.strokeStyle=ink;c.stroke();
        } else line(c,x-22,y+21,x+22,y+21,ink,4);
        caption=capture?"Captured":smiled?"Smile":"Framing";
      } else {
        ring(c,x,y,54,s.hand?"#254258":null,ink,3);
        line(c,x-18,y,x+18,y,ink,3);
        line(c,x,y-18,x,y+18,ink,3);
        caption=s.hand?"Hand detected":row[1]==="WAIT_HAND"?"Waiting": "Scanning";
      }
      c.fillStyle=ink;c.fillText(caption,x,y+135);
    } else if(beacon) {
      const b=fault ? "#9daeba" : yellow;
      glow(c,x,y,112,b+"42");
      for(const r of [78,56,35])ring(c,x,y,r,null,b+(r===78?"30":r===56?"66":"b4"),2.5);
      ring(c,x,y,19,b,"#ffefc4",2.5);ring(c,x,y,7,"#5c3916");
      const label=mode==="lab"?"IR beacon":"Beacon";
      c.fillStyle=b;
      const above=y>315 || (s.y>y && Math.abs(s.x-x)<105 && y>170);
      c.fillText(label,x,above?y-99:y+99);
    } else {
      const bright=row[4]<=200;
      const contact=row[1]==="BACK";
      const lamp=bright?yellow:"#6f8ba4";
      glow(c,x,y,135,lamp+"52");
      ring(c,x,y,38,"#15293b",lamp,3);
      ring(c,x,y,22,lamp);
      for(let a=0;a<tau;a+=tau/8){
        line(c,x+47*Math.cos(a),y+47*Math.sin(a),x+61*Math.cos(a),y+61*Math.sin(a),lamp,4);
      }
      c.fillStyle=lamp;c.fillText("Light · "+row[4]+" ADC",x,y+90);
      if(contact) {
        for(let i=0;i<8;i++)line(c,423,123+i*28,441,136+i*28,yellow,10);
      }
    }
    c.restore();
    c.font="12px Geist, sans-serif"; c.fillStyle="#8ba5ba";c.textAlign="left";
    c.fillText(mode==="lab"?"Top view · simulated":mode==="photo"?"Illustrative framing":"Illustrative motion",18,h-17);
  }
  function graph(canvas,rows,max,cursor) {
    const {c,w,h}=context(canvas);
    const X=t=>42+(w-50)*t/max;
    const Y=n=>h/2-(h/2-10)*n;
    c.font="12px Geist, sans-serif";c.fillStyle="#91a8bf";
    for (const n of [-1,0,1]) {
      c.fillText((n===1?"+":"")+n,2,Y(n)+4);
      line(c,36,Y(n),w,Y(n),"#294151");
    }
    for (const i of [2,3]) {
      c.beginPath();
      rows.forEach((r,j)=>{
        if(j) c.lineTo(X(r[0]),Y(rows[j-1][i]));
        c.lineTo(X(r[0]),Y(r[i]));
      });
      c.strokeStyle=i===2?blue:yellow;c.lineWidth=2.3;c.stroke();
    }
    line(c,X(cursor),0,X(cursor),h,"#d5effa",1.4);
    for (const i of [2,3])ring(c,X(cursor),Y(RoverModel.sample(rows,cursor)[i]),4,i===2?blue:yellow);
  }
  return {paint,graph,pointer};
})();
