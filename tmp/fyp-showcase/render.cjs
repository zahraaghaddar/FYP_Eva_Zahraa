const {createCanvas,GlobalFonts}=require('C:/Users/lenovo/.cache/codex-runtimes/codex-primary-runtime/dependencies/node/node_modules/@napi-rs/canvas')
const fs=require('fs'),cp=require('child_process'),path=require('path'), {once}=require('events')
for(let [file,name] of [['segoeui','Regular'],['seguisb','Semi'],['segoeuib','Bold'],['consolab','Mono']]) GlobalFonts.registerFromPath('C:/Windows/Fonts/'+file+'.ttf','VS'+name)
let out=path.resolve('../../VisibleSim Demo - Zahraa and Eva'), data=require('./runs.json')
let fps=24, W=1280,H=720, canvas=createCanvas(W,H),c=canvas.getContext('2d')
const aqua='#4bebcb', white='#f3f7fc',sub='#a9bfd6',blue='#66b6ff',gold='#ffd164',red='#ff727c',orange='#ff9748',line='#2b435c'
const PI=Math.PI,D=PI/180,clamp=x=>Math.max(0,Math.min(x,1)),lerp=(a,b,t)=>a+(b-a)*t,u=(x,a,b)=>clamp((x-a)/(b-a)),sm=t=>t*t*(3-2*t),ramp=(x,a,b)=>sm(u(x,a,b)),mix=(a,b,t)=>a.map((v,i)=>lerp(v,b[i],t))
function rect(x,y,w,h,fill,r=0,stroke,width=1){c.beginPath();c.roundRect(x,y,w,h,r);if(fill){c.fillStyle=fill;c.fill()}if(stroke){c.lineWidth=width;c.strokeStyle=stroke;c.stroke()}}
function text(str,x,y,size,color=white,font='Semi',align='left',max=2000){
 c.font=size+'px VS'+font
 if(c.measureText(str).width>max)c.font=(Math.floor(size*max/c.measureText(str).width))+'px VS'+font
 c.fillStyle=color;c.textAlign=align;c.textBaseline='middle';c.fillText(str,x,y)
}
function pathline(pts,color,w=1,dash=[]){c.lineJoin='round';c.lineCap='round';c.beginPath();for(let [x,y] of pts)c.lineTo(x,y);c.setLineDash(dash);c.strokeStyle=color;c.lineWidth=w;c.stroke();if(dash.length)c.setLineDash([])}
function poly(pts,color,stroke,w){c.beginPath();for(let [x,y] of pts)c.lineTo(x,y);c.closePath();c.fillStyle=color;c.fill();if(stroke){c.lineWidth=w;c.strokeStyle=stroke;c.stroke()}}
function oval(x,y,r,s,col,stroke,width=2){c.beginPath();c.ellipse(x,y,r,s,0,0,2*PI);if(col){c.fillStyle=col;c.fill()}if(stroke){c.lineWidth=width;c.strokeStyle=stroke;c.stroke()}}
function tag(s,x,y,col=white,font=17){
 c.font=font+'px VSSemi';let w=c.measureText(s).width+26;x=Math.min(913-w/2,Math.max(37+w/2,x));y=Math.min(551,Math.max(124,y))
 rect(x-w/2,y-17,w,34,'#081523f5',9,col+'80');text(s,x,y-1,font,col,'Semi','center')
}
function arrow(a,b,col,w=3,dashed=false){
 let x=b[0],y=b[1],ag=Math.atan2(y-a[1],x-a[0]),v=Math.cos(ag),z=Math.sin(ag),k=w*3.6
 pathline([a,[x-.65*k*v,y-.65*k*z]],col,w,dashed?[7,7]:[])
 poly([[x,y],[x-k*v+k*.47*z,y-k*z-k*.47*v],[x-k*v-k*.47*z,y-k*z+k*.47*v]],col)
}
function arcArrow(a,b,bend,col,t){
 let m=mix(a,b,.5);m[1]+=bend
 let at=t=>mix(mix(a,m,t),mix(m,b,t),t)
 let points=Array.from({length:27},(_,i)=>at(i/26));pathline(points,col,3,[7,6])
 arrow(at(.92),at(1),col,3)
 let p=at(t%1);oval(...p,6,6,col,white,1)
}
const world=([x,y,z=0])=>[x+.5+.5*(z%2),y+.5+.5*(z%2),.5+z*Math.SQRT1_2]
function frameOf(run,n){
 const state={...run.start}
 for(let i=0;i<n;i++){const [m,p,to]=run.moves[i];state[m]=to}
 return state
}
for(let r of Object.values(data)){
 const states=[r.start]
 for(let [m,p,to] of r.moves)states.push({...states.at(-1),[m]:to})
 r.states=states
}
let ladder=data.city.states[2339], rungs=new Set()
for(let pos of Object.values(ladder)){
 const [x,y,z]=pos
 if([2,5,8,11].includes(z)&&x>53+Math.floor(z/2)&&x<57+Math.floor(z/2))rungs.add(pos.join())
}
if(rungs.size!==12)throw Error(rungs.size)
let origin,scale,az,el,co,si,ce,se
function camera(x,y,z,s,theta,phi){origin=[x,y,z];scale=s;az=theta*D;el=phi*D;co=Math.cos(az);si=Math.sin(az);ce=Math.cos(el);se=Math.sin(el)}
function proj([x,y,z=0]){x-=origin[0];y-=origin[1];z-=origin[2];return [475+scale*(x*co+y*si),338-scale*((-si*x+co*y)*se+z*ce)]}
const Zs=([x,y,z])=>-(y*co-x*si)*ce+z*se
function floorPlane(gap){
 let [x,y]=origin,step=scale<23?2:1
 for(let i=-60;i<=60;i+=step){
   let p=Math.floor(x/step)*step+i,q=Math.floor(y/step)*step+i
   pathline([[p,y-80],[p,y+80]].map(proj),'#4a769b3b',1)
   pathline([[x-80,q],[x+80,q]].map(proj),'#4a769b3b',1)
 }
 if(gap){
  let g=gap
  poly([[g,y-70],[g+2,y-70],[g+2,y+70],[g,y+70]].map(proj),'#105688')
  for(let i=0;i<2;i++)pathline([[g+2*i,y-70],[g+2*i,y+70]].map(proj),'#3ebdf3',2)
  for(let i=-60;i<60;i++){
    let q=i*.48+Math.floor(y),p=g+.12+(i*117%23+22)%23*.054
    pathline([[p,q],[p+.27,q+.13],[p+.47,q+.10]].map(proj),'#5ad0ff6b',1.6)
  }
 }
}
function house(x,y,w,d,h){
 let pt=(a,b,z)=>proj([x+a,y+b,z])
 poly([pt(-.5,-.7,0),pt(w,-.7,0),pt(w,d,0),pt(-.5,d,0)],'#0007156b')
 poly([pt(0,0,0),pt(0,d,0),pt(0,d,h),pt(0,0,h)],'#263e57','#536e88')
 poly([pt(0,0,0),pt(w,0,0),pt(w,0,h),pt(0,0,h)],'#38546f','#5e819d')
 if(h>4){
  for(let a of [.5,2,3.5])for(let z of [1.7,4.5,7.25]){
   poly([pt(a,0,z),pt(a+.87,0,z),pt(a+.87,0,z+1.4),pt(a,0,z+1.4)],'#162b41','#60839e')
   pathline([pt(a,0,z+.9),pt(a+.87,0,z+.9)],'#5e7d9a',1.3)
  }
  for(let b of [.8,2.42,4.2])for(let z of [1.7,4.5,7.25])poly([pt(0,b,z),pt(0,b+1, z),pt(0,b+1,z+1.4),pt(0,b,z+1.4)],'#162a40','#415d78')
 }
 poly([pt(0,0,h),pt(w,0,h),pt(w,d,h),pt(0,d,h)],'#526f87','#93adc1',1.5)
 if(h>4)pathline([pt(0,0,h),pt(w,0,h)],'#9ee8ff',3)
}
function ring(p,col,offset=4){let r=scale*.5+offset;oval(...proj(p),r,r,null,col,2.5)}
function goal(p,col=aqua){let [x,y]=proj(p),r=scale*.46;c.setLineDash([6,6]);oval(x,y,r,r,col+'13',col,2);c.setLineDash([])}
function globe(p,kind,spin=0){
 let [x,y]=proj(p),r=scale*.48
 if(x<0||x>960||y<60||y>620)return
 let [light,center,dark]=({blue:['#acdeff','#298cf9','#103578'],teal:['#d3fff1','#13d8b6','#025053'],yellow:['#fff3ae','#ffbe2b','#925408'],amber:['#ffe8a0','#ff862a','#933300'],red:['#ffb9af','#f64053','#730f32'],gray:['#c0d3e7','#7993ae','#324764'],green:['#d5ffcc','#63dc7e','#216242']})[kind]
 let gl=c.createRadialGradient(x-r*.4,y-r*.51,0,x-r*.1,y-r*.1,1.17*r)
 gl.addColorStop(0,light);gl.addColorStop(.36,center);gl.addColorStop(.95,dark);gl.addColorStop(1,center)
 oval(x,y,r,r,gl,'#05152ad9',Math.max(.95,r*.045))
 if(r>11){
  c.save();c.translate(x,y);c.rotate(spin+.25)
  for(let [dx,dy,ang,flat] of [[0,.04,0,1],[-.7,0,0,.65],[.7,0,0,.65],[0,-.7,PI*.5,.65],[0,.7,PI*.5,.65]]){
    c.save();c.translate(dx*r,dy*r);c.rotate(ang);c.scale(flat,1)
    let a=.15*r;rect(-a,-a,2*a,2*a,'#08172687',r*.043,'#f2fdff45',r*.025);c.restore()
  }
  c.restore()
 }
}
function frame(run,n){
 let idx=Math.floor(n),s=run.states[idx],points={}
 for(let k in s)points[k]=world(s[k])
 let frac=n-idx,move=run.moves[idx]
 if(move&&frac>1e-5){
  let [m,p,to]=move,from=points[m],center=points[p],target=world(to)
  let a=from.map((v,i)=>v-center[i]),b=target.map((v,i)=>v-center[i])
  let angle=Math.acos(Math.min(1,Math.max(-1,a.reduce((s,v,i)=>s+v*b[i],0))))
  if(Math.sin(angle)<1e-5)points[m]=mix(from,target,frac)
  else points[m]=center.map((v,i)=>v+(a[i]*Math.sin((1-frac)*angle)+b[i]*Math.sin(frac*angle))/Math.sin(angle))
 }
 return {s,points,move,frac}
}
function swarm(f,color){
 let ids=Object.keys(f.s).map(Number).sort((a,b)=>Zs(f.points[a])-Zs(f.points[b]))
 for(let i of ids){
  let [x,y,z]=f.points[i]
  oval(...proj([x+.05,y-.03,.03]),scale*.51,scale*se*.50,z>1?'#020e1a42':'#030e1fc9')
 }
 for(let i of ids)globe(f.points[i],color(i,f.s[i]),f.move&&i===f.move[0]?f.frac*PI/2:0)
}
function barrier(x,y){
 const r=scale*.46,p=proj([x,y,0]),q=proj([x,y,.85])
 oval(...p,r*1.25,r*se*1.25,'#101e2d',orange,2)
 let g=c.createLinearGradient(p[0]-r,0,p[0]+r,0);g.addColorStop(0,'#a94117');g.addColorStop(.3,'#ffaf3f');g.addColorStop(1,'#a43415')
 rect(q[0]-r,q[1],2*r,p[1]-q[1],g);oval(...p,r,r*se,g);oval(...q,r,r*se,'#ff7429','#ffd198',2)
 pathline([[q[0]-r*.48,q[1]],[q[0]+r*.48,q[1]]],white,5)
}
function building(){house(59,27,5,6,10);house(51,22,3,3,2.95)}
function ladderColor(i,p){return rungs.has(p.join())?'yellow':'blue'}
function labelAt(p,dx,dy,label,color){
 let [x,y]=proj(p),a=x+dx,b=y+dy
 pathline([[x,y],[a,b]],color+'c9',1.4);tag(label,a,b,color)
}
function panel(title,big,small,rows,barColor=aqua){
 let x=978
 text(title,x,142,17,sub,'Mono')
 text(big,x,191,43,barColor,'Bold','left',251)
 text(small,x,237,19,white,'Regular','left',250)
 pathline([[x,270],[1225,270]],line)
 rows.forEach(([name,value,col=white],i)=>{
   let y=310+i*58
   text(name,x,y,19,sub,'Regular','left',172)
   text(value,1226,y,18,col,'Bold','right',79)
   if(i<rows.length-1)pathline([[x,y+30],[1225,y+30]],'#26394f')
 })
}
function stageStart(title,idx){
 rect(0,0,W,H,'#08131f')
 text('0'+idx,36,43,22,aqua,'Mono')
 pathline([[84,28],[84,60]],'#4d647c',1.5)
 text(title,106,41,33,white,'Bold')
 text('VisibleSim',1242,32,21,white,'Bold','right')
 text('RECORDED MOVES',1242,60,14,sub,'Mono','right')
 let bg=c.createRadialGradient(495,327,20,495,327,585);bg.addColorStop(0,'#203e56');bg.addColorStop(1,'#0c1c2c')
 rect(32,92,889,485,bg,20,'#29425a');rect(942,92,306,485,'#101f30',20,'#263a50')
 c.save();c.beginPath();c.roundRect(33,93,887,483,19);c.clip()
}
function caption(s1,s2,t,dur,accent=aqua){
 rect(35,607,5,76,accent,2)
 text(s1,59,621,30,white,'Bold','left',1150)
 text(s2,59,665,22,sub,'Regular','left',1150)
 rect(0,714,1280,6,'#1a3044');rect(0,714,1280*clamp(t/dur),6,accent)
}
function choose(t,seq){return seq.find(r=>t<r[0])||seq.at(-1)}
function timed(t,seq){
 for(let i=1;i<seq.length;i++){let [b,y]=seq[i],[a,x]=seq[i-1];if(t<=b)return lerp(x,y,u(t,a,b))}
 return seq.at(-1)[1]
}
function pointTag(label,x,y,color){tag(label,x,y,color,17)}

function cityView(n,mode,zoom,back=false){
 const f=frame(data.city,n)
 if(mode==='close')camera(44.4,21.7,.45,64,-7,54)
 else if(mode==='wide')camera(lerp(28.7,41,clamp((n-18)/1380)),21.5,.55,16,0,39)
 else camera(...mix([54,21.5,3.7,20,-72,21],[57.7,23,5.12,34,-33,15],zoom))
 floorPlane(44)
 if(mode==='ladder')building()
 if(mode==='close'||mode==='wide'){
  if(!back||n>0)for(let x=43;x<47;x++)goal(world([x,21]),gold)
  swarm(f,i=>i<=4?'amber':'blue')
  if(mode==='close'){
    let [x,y]=proj([45,21.5,0])
    tag('River',x,509,'#b3e7ff')
    if(n>=18&&!back){arrow([x-162,y-91],[x+168,y-91],aqua,4);tag('Crossing open',x,y-124,aqua)}
    else tag(back?'Bridge recovery':'Bridge team',263,185,gold)
  }else{
    let [rx,ry]=proj([45,21.5,0])
    tag('River',rx-50,147,'#b3e7ff')
    if(back&&n===0){}else if(n<1398)arrow([rx+(back?33:-104),ry-46],[rx+(back?-104:33),ry-46],aqua,3,true)
    else tag(n===1415?'40 on the far bank':back?'Rebuilding the bridge':'Recovering the bridge',rx-160,ry+97,aqua)
  }
 }else{
  swarm(f,ladderColor)
  if(n===2339){let a=proj(world([59,26,13])),b=proj(world([63,26,13]))
    ring(world([59,26,13]),aqua);ring(world([63,26,13]),aqua)
    tag('Roof contact',b[0]+133,b[1]+2,aqua)
  }else tag('Building',782,139,sub)
 }
 return f
}
function crossing(t){
 const n=timed(t,[[0,0],[.65,0],[3.35,18],[4.65,18],[9.55,1398],[11.2,1415],[13,1415]])
 const f=cityView(n,t<4.4?'close':'wide',0)
 const count=Object.values(f.s).filter(x=>x[0]>=46).length
 c.restore()
 panel('FAR BANK',count+' / 40','Catoms across the river',[
   ['Bridge team','4',gold],['Bridge',n<18?'BUILD':n<1398?'OPEN':n<1415?'LIFT':'CLEAR',n<18?gold:aqua],['Rotations',Math.floor(n).toLocaleString('en-US')],['Far bank',n===1415?'PASS':'WAIT',n===1415?aqua:gold]])
 return choose(t,[[3.35,'Four Catoms build the bridge','The orange pairs rotate into a connected span between the two banks.'],[9.55,'The other 36 Catoms cross','Watch the blue Catoms move over the bridge and line up on the far bank.'],[11.2,'The bridge team follows','The four orange Catoms leave the span and rejoin the group.'],[13,'All 40 Catoms are across','The coordinator verifies the far bank before the ladder stage begins.']])
}
function climbing(t){
 let n=timed(t,[[0,1415],[.65,1415],[2.9,1590],[8.8,2271],[10.3,2339],[13,2339]])
 let f=cityView(n,'ladder',ramp(t,.6,6.1))
 const final=new Set(Object.values(ladder).map(v=>v.join()))
 let occupied=Object.values(f.s).map(v=>v.join()).filter(k=>final.has(k))
 let yellow=occupied.filter(k=>rungs.has(k)).length
 c.restore()
 panel('LADDER POSITIONS',occupied.length+' / 40','Target cells occupied',[
 ['Blue rails',String(occupied.length-yellow)+' / 28',blue],['Gold rungs',yellow+' / 12',gold],['Roof contacts',n===2339?'2 / 2':'WAIT',n===2339?aqua:gold],['Route check',t>=11?'PASS':'WAIT',t>=11?aqua:gold]])
 return choose(t,[[3.35,'The first pairs reach the building','Catoms leave the line and start the two rails at ground level.'],[8.8,'The ladder grows in stages','Blue Catoms form the rails. Groups of three gold Catoms make the rungs.'],[10.9,'The last pairs close the gap','The simulator checks the final cells, connectors and both points of roof contact.'],[13,'A 19-step route reaches the roof','A simulated route check confirms access. Physical load capacity is still untested.']])
}
function safety(t,stop){
 let run=stop?data.refused:data.safety,n=stop?0:ramp(t,4.6,6.1)
 let f=frame(run,n)
 camera(6.05,5.85,.48,95,-4,56);floorPlane(0)
 goal(world([8,6,0]),stop&&t>=4?red:aqua)
 swarm(f,i=>i===8?'teal':i===7?'green':'blue')
 let A=proj(f.points[7]),B=proj(f.points[8])
 ring(f.points[7],stop&&t>=4?red:'#83f598',3);ring(f.points[8],aqua,3)
 let p1=proj(f.points[1]),p6=proj(f.points[6])
 pathline([[p1[0]-24,p1[1]+69],[p1[0]-24,p1[1]+80],[p6[0]+25,p6[1]+80],[p6[0]+25,p6[1]+69]],blue,2)
 tag('Six stay connected',(p1[0]+p6[0])/2,p1[1]+120,blue)
 tag('C7',A[0],A[1]+89,'#8bfaa9')
 tag('C8',B[0]+(n>.2?55:15),B[1]-83,aqua)
 if(t<2.1)tag('Target cell',A[0]-105,A[1]-105,sub)
 if(t>=2.1&&t<4.6&&(!stop||t<4)){
   let aa=[A[0]+10,A[1]-53],bb=[B[0]-12,B[1]-53]
   let ask=t<2.9
   arcArrow(ask?bb:aa,ask?aa:bb,-51,gold,t*1.8)
   tag(ask?'Request':t<3.7?'Partner approved':stop?'No support reply':'Support approved',A[0]-94,165,gold)
 }
 if(!stop&&n===1){
   let p=[A[0]-47,A[1]-6],q=[B[0]-47,B[1]+6]
   arcArrow(p,q,-22,gold,t*2);tag(t<6.75?'Checking attachment':'Attachment confirmed',A[0]-165,A[1]-91,aqua)
 }
 if(stop&&t>=4){tag('No pivot approval',A[0]-98,196,red);pathline([[A[0]-19,A[1]-94],[A[0]+19,A[1]-56]],red,5);pathline([[A[0]+19,A[1]-94],[A[0]-19,A[1]-56]],red,5)}
 c.restore()
 let pass=(v)=>t>=v?['PASS',aqua]:['WAIT',gold]
 panel('C8  /  FIRST MOVE',stop&&t>=4?'BLOCKED':t<4.6?'WAIT':t<6.1?'MOVING':t<6.75?'ARRIVED':'PASS',stop?'Missing support test':'C7 is partner and pivot',[
 ['Collision',...pass(1.5)],['Connectivity',...pass(.7)],['Partner',...pass(2.9)],['Pivot support',...stop&&t>=4?['BLOCKED',red]:pass(stop?99:3.7)],['Attachment',...pass(stop?99:6.75)]],stop&&t>=4?red:t<4.6?gold:aqua)
 return stop?choose(t,[[2.75,'The destination is free','C8 checks clearance and confirms the remaining six Catoms stay connected.'],[4.2,'One approval is missing','C7 approves as a partner. This test deliberately withholds its separate pivot reply.'],[8,'The timer expires. No Catom moves.','C8 stays attached and the coordinator stops the attempt.',red]]):
 choose(t,[[2.3,'Can the pair leave safely?','C8 checks its path. The six blue Catoms must stay connected without C7 and C8.'],[4.6,'C7 sends two separate approvals','C7 is both the partner and the pivot. C8 needs approval for each role.'],[6.75,'C8 turns around C7','C8 keeps its partner link while rotating to the marked cell.'],[9,'Both ends confirm attachment','The coordinator checks the arrival position and orientation before accepting the move.']])
}
function obstruction(t,detour){
 const run=detour?data.detour:data.wait
 const n=detour?timed(t,[[0,0],[1.45,4],[5.85,4],[10.8,20],[13,20]]):timed(t,[[0,0],[5.45,0],[9.4,19],[11,19]])
 const f=frame(run,n),x=detour?6.5:8.5,y=.5+4*(detour?ramp(t,1.5,2.45):ramp(t,0,1.35)-ramp(t,3.1,4.25))
 camera(7.5,4,.5,69,-3,55);floorPlane(10)
 let xx=proj([x,.5,0]),yy=proj([x,4.5,0])
 pathline([xx,yy],'#fa9b5966',13,[14,12])
 for(let j=9;j<=12;j++)goal(world([j,5]),aqua)
 goal([x,4.5,.5],orange)
 let finished=detour?n>=20:n>=19
 if(detour&&t>=3.75&&n<20){
   let mid=[]
   for(let i=4;i<=20;i++){
     let s=run.states[i];mid.push(proj(mix(world(s[5]),world(s[6]),.5)))
   }
   pathline(mid,'#4cffcb',3,[7,5])
   for(let i of [1,5,8,12,16])arrow(mid[i-1],mid[i],aqua,3)
 }
 swarm(f,i=>detour&&[5,6].includes(i)?'teal':i>=5?'amber':'blue')
 barrier(x,y)
 tag('River',proj([11,4,0])[0],497,'#acdbff')
 if(detour&&t>=3.75&&!finished)tag('16-rotation detour',541,151,aqua)
 else if(finished)tag('Bridge verified',723,164,aqua)
 else tag('Next cell',proj([x,4.5,0])[0]-122,389,sub)
 if(y>3.6&&t<(detour?3.75:4.25))tag('Occupied',yy[0],yy[1]+84,orange)
 c.restore()
 if(detour){
  let amount=Math.max(0,Math.floor(n)-4)
  panel('PERMANENT BARRIER',t<1.5?'START':t<3.75?'BLOCKED':finished?'COMPLETE':'DETOUR','Pair C5 + C6',[
   ['Original move',t>=3.75?'STOP':'—',t>=3.75?red:sub],['New rotations',t>=3.75?amount+' / 16':'—',aqua],['Total rotations',String(Math.floor(n))],['Bridge',finished?'PASS':'WAIT',finished?aqua:gold]],t>=1.5&&t<3.75?red:aqua)
  return choose(t,[[1.8,'The first pair starts the bridge','The next pair, C5 and C6 in teal, prepares to move.'],[3.75,'The barrier blocks move five','C6 reports that its next cell is occupied. The coordinator cancels that move.'],[6,'The goal stays the same','The planner replaces 15 remaining moves with a 16-rotation detour.'],[10.8,'The pair goes around the barrier','Each rotation still requires clearance and approval. The barrier stays in place.'],[13,'The bridge is complete','Four original moves plus 16 new moves bring the total to 20.']])
 }else{
  let locked=t>=1.35&&t<4.45
  panel('TEMPORARY BARRIER',t<4.45?'WAIT':finished?'COMPLETE':t<5.45?'RECHECK':'RESUME','First mover C8',[
   ['Destination',locked?'BUSY':t<1.35?'WAIT':'FREE',locked||t<1.35?gold:aqua],['Fresh report',t>=4.45?'CLEAR':locked?'BUSY':'WAIT',t>=4.45?aqua:gold],['Rotations',Math.floor(n)+' / 19'],['Bridge',finished?'PASS':'WAIT',finished?aqua:gold]],t<4.45?gold:aqua)
  return choose(t,[[1.45,'A barrier crosses the planned route','The next move would take C8 into the marked cell.'],[3.4,'C8 waits for the path to clear','The destination is occupied. All eight Catoms stay still.'],[5.45,'The team checks the cell again','A fresh report confirms clearance before the pair can request approval.'],[9.4,'The original route resumes','The pairs now take turns rotating into their bridge positions.'],[11,'The bridge passes verification','All 19 rotations finished after the barrier moved away.']])
 }
}

function repair(t){
 const n=timed(t,[[0,0],[5.15,0],[10.65,42],[13,42]])
 let f=frame(data.repair,n)
 let z=ramp(t,3,6.1)
 camera(...mix([55,17.75,1.4,78,-28,37],[57.3,22.3,4.78,30,-28,18],z));floorPlane(0);building()
 const failed=t>=1.25,spare=t>=3.25,complete=n>=42
 if(!complete){goal(world([59,26,13]),aqua);goal(world([59,26,12]),aqua)}
 swarm(f,(i,p)=>i===26&&failed?'red':i===41&&spare?'teal':i===42||i===41?'gray':ladderColor(i,p))
 if(failed)ring(f.points[26],red)
 if(spare)ring(f.points[41],aqua)
 if(t<4.75){
   labelAt(f.points[25],-137,-56,'C25',blue)
   labelAt(f.points[26],-107,93,failed?'C26 failed':'C26',failed?red:blue)
   labelAt(f.points[41],122,-69,spare?'C41 selected':'C41',spare?aqua:sub)
   labelAt(f.points[42],124,59,'C42',sub)
 }else{
   labelAt(f.points[26],-97,26,'C26',red)
   labelAt(f.points[41],complete?-116:132,complete?24:-9,'C41',aqua)
 }
 c.restore()
 panel('LAST RAIL TEST',complete?'ATTACHED':spare?'REASSIGN':failed?'FAULT':'READY','38 installed at the start',[
 ['Motor C26',failed?'FAILED':'TEST',failed?red:gold],['Partner','C25',blue],['Replacement',spare?'C41':'—',spare?aqua:sub],['Rotations',spare?Math.floor(n)+' / 42':'—'],['Ladder',complete?'PASS':'WAIT',complete?aqua:gold]],failed&&!spare?red:aqua)
 return choose(t,[[1.25,'One pair remains to finish the rail','C25 and C26 have the assignment. C41 and C42 are in reserve.'],[3.25,'C26 reports a motor fault','The motor fails before departure. Its radio and connectors still work.',red],[5.6,'C41 takes over and keeps C25 as partner','The coordinator verifies the new links and finds a route before sending the pair.'],[10.65,'The replacement pair climbs','C26 stays on the ground. The teal ring follows C41 to the upper rail.'],[13,'C41 fills the missing position','After 42 rotations, all 40 ladder positions and both roof contacts are verified.']])
}
function returning(t){
 let done=timed(t,[[0,0],[1.2,0],[4.85,924],[5.35,924],[9.75,2321],[10.4,2321],[11.65,2339],[14,2339]])
 let n=2339-done,actual=frame(data.city,2339+done)
 let check=data.city.states[Math.round(n)]
 let mode=done<=924&&t<5?'ladder':t>=9.95&&t<11.7?'close':'wide'
 // Exact inverse postures were checked by the simulator. Display the corresponding forward checkpoint.
 cityView(n,mode,ramp(n,1415,2010),true)
 if(done===2339)tag('Original line restored',407,232,aqua)
 c.restore()
 panel('REVERSE ROTATIONS',Math.floor(done).toLocaleString('en-US'),'of 2,339 recorded moves',[
 ['Roof route','CLEAR',aqua],['Positions',done===2339?'PASS':'WAIT',done===2339?aqua:gold],['Orientations',done===2339?'PASS':'WAIT',done===2339?aqua:gold],['Connectors',done===2339?'PASS':'WAIT',done===2339?aqua:gold]])
 return choose(t,[[2.4,'Return begins after the route check','The test requests a return once the simulated traveler route has been verified.'],[5,'The ladder comes apart in reverse','Each pair retraces recorded moves with new safety checks.'],[9.95,'The team crosses back','The bridge is rebuilt so the Catoms can return to the starting bank.'],[11.7,'The bridge team returns last','The final four Catoms leave the river crossing.'],[14,'All 40 Catoms are back','Fresh reports confirm every original position, orientation and connector.']])
}
const scenes=[
 ['01 River crossing','Crossing the river',13,3.95,crossing],
 ['02 Ladder formation','Building the ladder',13,11.63,climbing],
 ['03 Safe detachment','Safe detachment and attachment',9,7.77,t=>safety(t,false)],
 ['04 Missing approval','When support approval is missing',8,6,t=>safety(t,true)],
 ['05 Moving barrier','Waiting for a moving barrier',11,2.62,t=>obstruction(t,false)],
 ['06 Automatic detour','Finding another route',13,5.3,t=>obstruction(t,true)],
 ['07 Catom replacement','Replacing a failed Catom',13,12.1,repair],
 ['08 Safe return','Returning to the starting line',14,12.5,returning]
]
function draw(i,t){
 let [name,title,dur,poster,render]=scenes[i];stageStart(title,i+1)
 let [,head,body,col]=render(t);caption(head,body,t,dur,col)
}
function snap(i,t,fn){draw(i,t);fs.writeFileSync(fn,canvas.toBuffer('image/png'))}
const ff=path.resolve('tools/imageio_ffmpeg/binaries/ffmpeg-win-x86_64-v7.1.exe')
async function renderFile(i){
 const [name,title,dur,poster]=scenes[i],dst=path.join(out,'Videos',name+'.mp4')
 const pr=cp.spawn(ff,['-nostdin','-loglevel','error','-y','-f','rawvideo','-pix_fmt','rgba','-s','1280x720','-r',String(fps),'-i','pipe:0','-an','-c:v','libx264','-threads','4','-preset','veryfast','-crf','17','-pix_fmt','yuv420p','-movflags','+faststart','-metadata','title='+title,dst],{windowsHide:true,stdio:['pipe','ignore','inherit']})
 const done=once(pr,'close')
 for(let j=0;j<dur*fps;j++){
    draw(i,j/fps)
    if(!pr.stdin.write(Buffer.from(canvas.data())))await once(pr.stdin,'drain')
 }
 pr.stdin.end()
 const [code]=await done
 if(code!==0)throw Error('ffmpeg '+code)
 console.log(name,fs.statSync(dst).size)
}
async function main(){
 for(let k=0;k<=2339;k++){
    let fw=data.city.states[2339-k],rev=data.city.states[2339+k]
    if(JSON.stringify(fw)!==JSON.stringify(rev))throw Error('Return mismatch '+k)
 }
 let args=process.argv.slice(3).map(x=>Number(x)-1);if(!args.length)args=scenes.map((_,i)=>i)
 for(let i of args){
  let [name,title,dur,poster]=scenes[i]
  if(process.argv[2]==='samples'){
   for(let t of [0.25,dur*.25,dur*.47,dur*.705,dur-.7])snap(i,t,'sample'+(i+1)+'-'+t.toFixed(2)+'.png')
  }
  snap(i,poster,path.join(out,'Images',name+'.png'))
  if(process.argv[2]==='video')await renderFile(i)
  console.log('OK',name)
 }
 fs.writeFileSync('catalog.json',JSON.stringify(scenes.map(([name,title,dur,poster])=>({name,title,dur,poster}))))
}
main().catch(e=>{console.error(e);process.exitCode=1})

