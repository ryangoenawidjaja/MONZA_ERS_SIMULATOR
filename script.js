'use strict';
// Port of MonzaERS_v19.m. Distances, efficiencies, corner envelopes and
// battery accounting intentionally follow the MATLAB educational model.
const N=360,L=5793,ds=L/(N-1),s=Array.from({length:N},(_,i)=>i*ds);
const original=[[337,373],[430,375],[540,374],[660,373],[707,367],[734,348],[743,329],[737,311],[720,302],[650,301],[555,300],[445,299],[424,286],[416,267],[401,263],[384,276],[361,250],[327,218],[290,183],[252,147],[224,108],[187,51],[155,51],[113,61],[91,76],[88,97],[99,128],[113,157],[126,175],[139,180],[145,235],[149,281],[162,329],[187,359],[215,372],[257,373],[285,369],[310,361],[332,354],[337,373]];
const turnPx=[[331,386],[330,345],[188,382],[158,181],[108,178],[74,68],[187,35],[378,298],[418,260],[432,316],[752,299]];
const norm=([x,y])=>[(x-50)/730,(445-y)/420];
const dist=(a,b)=>Math.hypot(a[0]-b[0],a[1]-b[1]);
const reverse=original.slice().reverse();reverse.pop();let start=0,best=Infinity;reverse.forEach((p,i)=>{const d=(p[0]-555)**2+(p[1]-374)**2;if(d<best){best=d;start=i;}});
const pts=[...reverse.slice(start),...reverse.slice(0,start),reverse[start]].map(norm);
const arc=[0];for(let i=1;i<pts.length;i++)arc.push(arc[i-1]+dist(pts[i],pts[i-1]));
function interpolate(t){const target=t*arc.at(-1);let lo=0,hi=arc.length-1;while(lo+1<hi){const mid=(lo+hi)>>1;if(arc[mid]<=target)lo=mid;else hi=mid;}const frac=(target-arc[lo])/Math.max(1e-12,arc[lo+1]-arc[lo]);return [pts[lo][0]+frac*(pts[lo+1][0]-pts[lo][0]),pts[lo][1]+frac*(pts[lo+1][1]-pts[lo][1])];}
const path=Array.from({length:N},(_,i)=>interpolate(i/(N-1)));const turns=turnPx.map(norm),brakeTurn=[1,4,6,7,8,11];
const cornerS=brakeTurn.map(t=>{let index=0,d=Infinity;path.forEach((p,i)=>{const z=dist(p,turns[t-1]);if(z<d){d=z;index=i;}});return s[index];});
const mod=(a,b)=>((a%b)+b)%b;
const brakeS=cornerS.map(x=>mod(x-160,L));
const zones=brakeS.map(x=>s.map(v=>mod(v-x,L)<=160));const braking=s.map((_,i)=>zones.some(z=>z[i]));
const base=Array(N).fill(320),cornerMin=[90,115,165,185,180,190];
for(let z=0;z<cornerS.length;z++)for(let i=0;i<N;i++){
 const delta=mod(s[i]-cornerS[z]+L/2,L)-L/2;
 if(delta>=-160&&delta<=0){const p=(delta+160)/160;base[i]=Math.min(base[i],320-(320-cornerMin[z])*p**1.15);}
 if(delta>0&&delta<450){const q=delta/450;base[i]=Math.min(base[i],cornerMin[z]+(320-cornerMin[z])*q**.70);}
}
const $=id=>document.getElementById(id);const strategies=['Aggressive','Balanced','Conservative','Low-Speed Priority'];
const defaults={mass:800,etaR:.75,etaD:.90,pmax:350,initial:2,deploy:.85,regen:1,reserve:.4,strategy:'Balanced',cap:4};
function params(){return {...defaults,strategy:$('strategy').value,deploy:+$('deploy').value/100,regen:+$('regen').value/100,reserve:+$('reserve').value};}
function simulate(P){
 const v=Array(N).fill(0),E=Array(N).fill(0),rec=Array(N).fill(0),dep=Array(N).fill(0),friction=Array(N).fill(0),conversion=Array(N).fill(0),deployLoss=Array(N).fill(0),power=Array(N).fill(0),dt=Array(N).fill(0),brakeEnergy=Array(N).fill(0);
 v[0]=Math.min(base[0]/3.6,88);E[0]=Math.min(P.initial,P.cap);
 const rho=1.20,CdA=1.15,Crr=.018,Pice=400e3,mu=1.7,g=9.81,axleShare=.60,m=P.mass;
 for(let j=1;j<N;j++){
  const prev=Math.max(5,v[j-1]),limit=base[j]/3.6,localDt=ds/Math.max(prev,15);
  const fDrag=.5*rho*CdA*prev**2,fRoll=Crr*m*g;
  const factor=P.strategy==='Aggressive'?1:P.strategy==='Balanced'?.66:P.strategy==='Conservative'?.28:prev*3.6<195?1:.12;
  if(!braking[j]&&limit>prev+.05){const requested=P.pmax*1000*P.deploy*factor;const pElec=Math.min(requested,P.pmax*1000,Math.max(0,E[j-1]-P.reserve)*1e6/localDt);dep[j]=pElec*localDt/1e6;deployLoss[j]=dep[j]*(1-P.etaD);power[j]=pElec/1000;}
  const pWheel=dep[j]*1e6*P.etaD/localDt,fDrive=Math.min(mu*m*g,(Pice+pWheel)/Math.max(prev,15));
  const nextFree=Math.sqrt(Math.max(25,prev**2+2*(fDrive-fDrag-fRoll)*ds/m));const next=Math.min(nextFree,limit);
  if(nextFree>next+1e-9){brakeEnergy[j]=.5*m*(nextFree**2-next**2)/1e6;
   if(braking[j]&&next<prev){const available=axleShare*brakeEnergy[j],potential=P.etaR*available*P.regen;
    rec[j]=Math.min(potential,P.pmax*localDt/1000,Math.max(0,P.cap-E[j-1]+dep[j]));
    const processed=rec[j]/Math.max(P.etaR,1e-9);conversion[j]=processed-rec[j];
   }
   friction[j]=brakeEnergy[j]-rec[j]-conversion[j];
  }
  friction[j]=Math.max(0,friction[j]);E[j]=Math.min(P.cap,Math.max(0,E[j-1]+rec[j]-dep[j]));if(rec[j]>0)power[j]=-rec[j]*1000/localDt;
  v[j]=next;dt[j]=2*ds/Math.max(1,prev+next);
 }
 const t=[0];for(let j=1;j<N;j++)t[j]=t[j-1]+dt[j];
 const sum=a=>a.reduce((x,y)=>x+y,0),totalRec=sum(rec),totalDep=sum(dep),totalConversion=sum(conversion),totalDeployLoss=sum(deployLoss),totalBrake=sum(brakeEnergy),totalFriction=sum(friction);
 return {s,v:v.map(x=>x*3.6),base,E,rec,dep,friction,conversion,deployLoss,power,t,lap:t.at(-1),maxSpeed:Math.max(...v)*3.6,totalRec,totalDep,totalConversion,totalDeployLoss,totalBrake,totalFriction,residual:E.at(-1)-E[0]-totalRec+totalDep,brakeResidual:totalBrake-totalRec-totalFriction-totalConversion,strategy:P.strategy,P};
}
let result=simulate(params()),currentIndex=0,carPosition=0,running=false,saved=[],challengeActive=false,challengeTarget=82,challengeLast=null;
function showTab(id){document.querySelectorAll('.tab').forEach(el=>el.classList.toggle('active',el.id===id));document.querySelectorAll('#nav button').forEach(el=>el.classList.toggle('active',el.dataset.tab===id));requestAnimationFrame(drawAll);}
document.querySelectorAll('#nav button').forEach(b=>b.addEventListener('click',()=>showTab(b.dataset.tab)));
$('enter').onclick=()=>showTab('race');$('how').onclick=()=>showTab('engineering');
for(const key of ['deploy','regen','reserve']){const slider=$(key),num=$(key+'Num');slider.addEventListener('input',()=>{num.value=slider.value;preview();});num.addEventListener('change',()=>{slider.value=Math.max(+slider.min,Math.min(+slider.max,+num.value));num.value=slider.value;preview();});}
$('strategy').onchange=preview;
function preview(){if(running)return;result=simulate(params());currentIndex=0;carPosition=0;$('status').textContent='PREVIEW READY';drawAll();}
$('reset').onclick=()=>{$('strategy').value='Balanced';for(const [k,v] of [['deploy',85],['regen',100],['reserve',.4]]){$(k).value=v;$(k+'Num').value=v;}preview();};
const colors={bg:'#0d131d',line:'#dce6f3',muted:'#8ca5bf',blue:'#4faaff',green:'#49e98b',red:'#f24d55',amber:'#ffb34d'};
function prepare(canvas){const rect=canvas.getBoundingClientRect(),w=Math.max(1,rect.width),h=Math.max(1,rect.height),dpr=Math.min(1.5,devicePixelRatio||1);const cw=Math.round(w*dpr),ch=Math.round(h*dpr);if(canvas.width!==cw||canvas.height!==ch){canvas.width=cw;canvas.height=ch;}const ctx=canvas.getContext('2d');ctx.setTransform(dpr,0,0,dpr,0,0);ctx.clearRect(0,0,w,h);return {ctx,w,h};}
function trackDraw(id,withCar){const canvas=$(id);if(!canvas||!canvas.getBoundingClientRect().width)return;const {ctx,w,h}=prepare(canvas);
 const xVals=path.map(p=>p[0]),yVals=path.map(p=>p[1]);const xmin=Math.min(...xVals)-.085,xmax=Math.max(...xVals)+.085,ymin=Math.min(...yVals)-.085,ymax=Math.max(...yVals)+.085;
 const X=x=>(x-xmin)/(xmax-xmin)*(w-22)+11,Y=y=>h-((y-ymin)/(ymax-ymin)*(h-20)+10);
 function strokePath(from,to,color,width){ctx.beginPath();for(let i=from;i<=to;i++){const p=path[i];if(i===from)ctx.moveTo(X(p[0]),Y(p[1]));else ctx.lineTo(X(p[0]),Y(p[1]));}ctx.strokeStyle=color;ctx.lineWidth=width;ctx.lineJoin='round';ctx.lineCap='round';ctx.stroke();}
 strokePath(0,N-1,'#20252d',20);strokePath(0,N-1,'#e1e5e9',14);strokePath(0,N-1,'#111b24',11);
 [[0,.29,'#f44b4f'],[.29,.63,'#36a0fb'],[.63,1,'#ffcf42']].forEach(([a,b,c])=>strokePath(Math.round(a*(N-1)),Math.round(b*(N-1)),c,3));
 ctx.font='bold 10px Arial';ctx.textAlign='center';ctx.textBaseline='middle';turns.forEach((p,i)=>{const x=X(p[0]),y=Y(p[1]);ctx.fillStyle='#1c2838';ctx.fillRect(x-11,y-9,22,18);ctx.fillStyle='#fff';ctx.fillText(String(i+1).padStart(2,'0'),x,y);});
 brakeS.forEach((b,z)=>{const ix=nearest(b);const active=withCar&&zones[z][currentIndex];ctx.fillStyle=active?'#38ff65':'#ffad32';for(let i=0;i<N;i++)if(zones[z][i]&&i%3===0){ctx.beginPath();ctx.arc(X(path[i][0]),Y(path[i][1]),2,0,2*Math.PI);ctx.fill();}
 ctx.beginPath();ctx.arc(X(path[ix][0]),Y(path[ix][1]),active?8:6,0,2*Math.PI);ctx.fill();ctx.lineWidth=1.2;ctx.strokeStyle='#fff';ctx.stroke();
 const dx=brakeTurn[z]===7?-.065:.018,dy=brakeTurn[z]===7?.060:.025;
 ctx.textAlign='left';ctx.font='bold 9px Arial';ctx.fillStyle='#ffcf62';ctx.fillText('BRAKE → T'+String(brakeTurn[z]).padStart(2,'0'),X(path[ix][0]+dx),Y(path[ix][1]+dy));});
 if(withCar){const p=Math.max(0,Math.min(N-1,carPosition)),i=Math.min(N-2,Math.floor(p)),f=p-i;const a=path[i],b=path[i+1];const angle=Math.atan2(b[1]-a[1],b[0]-a[0]);drawCar(ctx,X(a[0]+(b[0]-a[0])*f),Y(a[1]+(b[1]-a[1])*f),-angle,w,h);}
 if(id==='trackMap')$('regenBanner').style.display=withCar&&braking[currentIndex]&&result.rec[currentIndex]>0?'block':'none';
}
function nearest(distance){let i=Math.round(distance/ds);return Math.max(0,Math.min(N-1,i));}
// Pure Canvas vector car: detailed F1 body, wings, wheels, cockpit, halo.
// No external images, fonts or libraries.
function drawCar(ctx,x,y,angle,w,h){const scale=.82*Math.min((w-22)/1.13,(h-20)/1.04);ctx.save();ctx.translate(x,y);ctx.rotate(angle);ctx.scale(scale,scale);
 function poly(p,color,line='#12161b'){ctx.beginPath();p.forEach(([a,b],i)=>i?ctx.lineTo(a,-b):ctx.moveTo(a,-b));ctx.closePath();ctx.fillStyle=color;ctx.fill();ctx.strokeStyle=line;ctx.lineWidth=.0012;ctx.stroke();}
 function rect(x1,y1,x2,y2,color){poly([[x1,y1],[x2,y1],[x2,y2],[x1,y2]],color);}
 ctx.beginPath();ctx.ellipse(.002,0,.066,.029,0,0,Math.PI*2);ctx.fillStyle='rgba(0,0,0,.3)';ctx.fill();
 rect(-.071,-.054,-.059,.054,'#20252c');rect(-.068,-.052,-.061,.052,'#11161d');rect(-.066,-.045,-.062,.045,'#555d68');
 for(const wx of [-.038,.037])for(const side of [-1,1]){const wy=side*.034;rect(wx-.016,wy-.013,wx+.016,wy+.013,'#080b10');rect(wx-.010,wy-.008,wx+.010,wy+.008,'#20242b');rect(wx-.003,wy-.004,wx+.003,wy+.004,'#69737e');}
 for(const wx of [-.038,.037])for(const side of [-1,1]){poly([[wx-.012,side*.029],[wx-.006,side*.009],[wx-.003,side*.009],[wx+.008,side*.029]],'#252a31');poly([[wx+.008,side*.029],[wx+.002,side*.009],[wx+.006,side*.009],[wx+.013,side*.029]],'#414952');}
 poly([[-.052,-.015],[-.040,-.023],[.011,-.024],[.038,-.012],[.066,-.006],[.066,.006],[.038,.012],[.011,.024],[-.040,.023],[-.052,.015]],'#252a32');
 poly([[-.049,-.011],[-.030,-.018],[-.005,-.019],[.017,-.011],[.043,-.006],[.070,-.003],[.070,.003],[.043,.006],[.017,.011],[-.005,.019],[-.030,.018],[-.049,.011]],'#e40e21');
 for(const side of [-1,1]){poly([[-.032,side*.013],[-.012,side*.024],[.014,side*.021],[.028,side*.010],[.003,side*.011]],'#ff3b37');poly([[-.019,side*.018],[.003,side*.021],[.012,side*.016],[-.009,side*.014]],'#151a20');for(let k=0;k<3;k++){const xx=-.013+k*.005;poly([[xx,side*.016],[xx+.002,side*.018],[xx+.003,side*.016],[xx+.001,side*.014]],'#252a32');}}
 poly([[.009,-.009],[.046,-.006],[.072,-.003],[.077,0],[.072,.003],[.046,.006],[.009,.009]],'#ff3935');rect(.058,-.045,.074,.045,'#20252c');rect(.061,-.043,.069,.043,'#10151b');rect(.068,-.041,.073,.041,'#dd1423');
 for(const side of [-1,1])poly([[.057,side*.025],[.068,side*.041],[.074,side*.041],[.074,side*.026]],'#ff3935');
 poly([[-.027,-.010],[-.013,-.013],[.010,-.008],[.015,0],[.010,.008],[-.013,.013],[-.027,.010]],'#11161c');
 poly([[-.018,-.008],[-.006,-.009],[.005,0],[-.006,.009],[-.018,.008]],'#142e45');
 ctx.beginPath();ctx.arc(-.014,0,.006,0,2*Math.PI);ctx.fillStyle='#ffcb33';ctx.fill();rect(-.027,-.002,.016,.002,'#222831');
 for(const side of [-1,1])poly([[-.021,side*.010],[-.005,side*.013],[.013,side*.003],[.013,side*.001],[-.007,side*.009],[-.021,side*.007]],'#505762');
 poly([[.019,-.0012],[.068,-.0012],[.071,0],[.068,.0012],[.019,.0012]],'#fff');poly([[-.047,-.003],[-.033,-.004],[-.033,.004],[-.047,.003]],'#fff');ctx.restore();}
function chart(id,lines,options={}){const canvas=$(id);if(!canvas||!canvas.getBoundingClientRect().width)return;const {ctx,w,h}=prepare(canvas);const l=52,r=options.right?55:18,t=16,b=31,pw=w-l-r,ph=h-t-b;const minX=options.minX??0,maxX=options.maxX??L,minY=options.minY??0,maxY=options.maxY??Math.max(1,...lines.flatMap(z=>z.values));
 const X=x=>l+(x-minX)/(maxX-minX)*pw,Y=y=>t+ph-(y-minY)/(maxY-minY)*ph;
 ctx.strokeStyle='#2b4053';ctx.lineWidth=1;ctx.fillStyle='#9eb3c8';ctx.font='11px Arial';ctx.textAlign='right';for(let j=0;j<=4;j++){const y=t+j*ph/4;ctx.beginPath();ctx.moveTo(l,y);ctx.lineTo(w-r,y);ctx.stroke();ctx.fillText((maxY-j*(maxY-minY)/4).toFixed(options.yDigits??0),l-7,y+4);}
 ctx.textAlign='center';for(let j=0;j<=4;j++){const x=l+j*pw/4;ctx.fillText((minX+j*(maxX-minX)/4).toFixed(0),x,h-9);}
 for(const line of lines){ctx.beginPath();line.values.forEach((v,i)=>{const xVal=line.x?.[i]??s[i],yy=line.right? t+ph-(v-(options.rightMin??-370))/((options.rightMax??370)-(options.rightMin??-370))*ph:Y(v);if(i===0)ctx.moveTo(X(xVal),yy);else ctx.lineTo(X(xVal),yy);});ctx.strokeStyle=line.color;ctx.lineWidth=line.width??2;ctx.setLineDash(line.dashed?[5,5]:[]);ctx.stroke();ctx.setLineDash([]);}
 if(options.cursor!==undefined){const i=options.cursor;ctx.beginPath();ctx.arc(X(s[i]),Y(lines[0].values[i]),5,0,Math.PI*2);ctx.fillStyle=colors.red;ctx.fill();}
 if(options.right){ctx.fillStyle='#6ba9fa';ctx.textAlign='right';for(let j=0;j<=4;j++)ctx.fillText((370-j*185).toFixed(0),w-2,t+j*ph/4+4);}
}
function updateMetrics(){const i=currentIndex,R=result;const sum=(arr)=>arr.slice(0,i+1).reduce((a,b)=>a+b,0);const data=[['ELAPSED LAP TIME',R.t[i].toFixed(2)+' s'],['CURRENT LAP DISTANCE',Math.round(R.s[i])+' / '+L+' m'],['CURRENT SPEED',Math.round(R.v[i])+' km/h'],['MAX SPEED',Math.round(R.maxSpeed)+' km/h'],['ENERGY RECOVERED',sum(R.rec).toFixed(3)+' MJ'],['ENERGY DEPLOYED',sum(R.dep).toFixed(3)+' MJ'],['BATTERY ENERGY',R.E[i].toFixed(3)+' / 4.0 MJ'],['ENERGY BALANCE RESIDUAL',R.residual.toExponential(1)+' / '+R.brakeResidual.toExponential(1)+' MJ']];$('metrics').innerHTML=data.map(([a,b])=>`<div class="metric">${a}<b>${b}</b></div>`).join('');}
function drawAll(){trackDraw('trackMap',true);trackDraw('homeMap',false);chart('speedChart',[{values:result.v,color:colors.blue,width:2.3},{values:result.base,color:'#778899',dashed:true}],{maxY:350,cursor:currentIndex});chart('energyChart',[{values:result.E,color:colors.green},{values:result.power,color:colors.blue,right:true,width:1.4}],{maxY:4.2,right:true});updateMetrics();renderCompareChart();renderChallengeChart();renderStudyChart();}
$('speedChart').addEventListener('click',e=>{if(running)return;const rect=e.currentTarget.getBoundingClientRect(),x=e.clientX-rect.left;currentIndex=nearest(Math.max(0,Math.min(L,(x-52)/(rect.width-52-18)*L)));carPosition=currentIndex;drawAll();});
// Smooth, time-based playback: 14.4 seconds per lap, independent of display refresh rate.
// Physics results and simulated lap times remain unchanged.
const playbackDurationMs=14400;
// Resilient, time-based animation. Draw at a fixed 30 Hz without recursively
// scheduling expensive canvas work via requestAnimationFrame.
let lapTimer=null;
$('run').onclick=()=>{
 if(running)return;
 running=true;
 $('run').disabled=true;
 try {
  result=simulate(params());
  currentIndex=0;carPosition=0;
  showTab('race');
 } catch(error){
  console.error('Unable to initialize animated lap:',error);
  running=false;$('run').disabled=false;
  $('status').textContent='ANIMATION ERROR — CHECK CONSOLE';
  return;
 }
 const startTime=performance.now();
 let tickCount=0;
 const finish=()=>{
  if(lapTimer!==null){clearInterval(lapTimer);lapTimer=null;}
  running=false;$('run').disabled=false;
  currentIndex=N-1;carPosition=N-1;
  $('status').textContent=`FINISHED ${result.lap.toFixed(2)} s`;
  if(challengeActive)checkChallenge(result);
  drawAll();
 };
 function tick(){
  try{
   const progress=Math.min(1,(performance.now()-startTime)/playbackDurationMs);
   carPosition=progress*(N-1);
   currentIndex=Math.min(N-1,Math.floor(carPosition));
   trackDraw('trackMap',true);
   if(tickCount%3===0){
    $('status').textContent=`ON TRACK ${result.t[currentIndex].toFixed(2)} s / ${result.lap.toFixed(2)} s`;
    updateMetrics();
   }
   if(tickCount%5===0)chart('speedChart',[{values:result.v,color:colors.blue},{values:result.base,color:'#778899',dashed:true}],{maxY:350,cursor:currentIndex});
   tickCount++;
   if(progress>=1)finish();
  }catch(error){
   console.error('Animated lap stopped:',error);
   if(lapTimer!==null){clearInterval(lapTimer);lapTimer=null;}
   running=false;$('run').disabled=false;
   $('status').textContent='ANIMATION ERROR — PRESS RUN TO RETRY';
  }
 }
 lapTimer=setInterval(tick,1000/30);
 tick();
};
function row(R){return [R.strategy,R.lap.toFixed(4),R.totalRec.toFixed(4),R.totalDep.toFixed(4),R.E.at(-1).toFixed(4),R.maxSpeed.toFixed(1)];}
function renderCompare(){const tbody=$('compareRows');tbody.innerHTML=saved.map(R=>'<tr>'+row(R).map(v=>'<td>'+v+'</td>').join('')+'</tr>').join('');renderCompareChart();}
$('save').onclick=()=>{saved.push(result);renderCompare();$('status').textContent='RESULT SAVED';};
$('compareMode').onchange=()=>{saved=[];renderCompare();$('compareInfo').textContent=$('compareMode').value==='Default Settings'?'Baseline: 85% deployment | 100% regeneration | 0.40 MJ reserve':`Your settings: ${$('deploy').value}% deployment | ${$('regen').value}% regeneration | ${(+ $('reserve').value).toFixed(2)} MJ reserve`;};
$('runAll').onclick=()=>{const P=params();if($('compareMode').value==='Default Settings')Object.assign(P,{deploy:.85,regen:1,reserve:.4});saved=strategies.map(strategy=>simulate({...P,strategy}));renderCompare();showTab('compare');$('status').textContent='4 STRATEGIES COMPARED';};$('clearRuns').onclick=()=>{saved=[];renderCompare();};
function renderCompareChart(){const canvas=$('compareChart');if(!canvas||!canvas.getBoundingClientRect().width)return;const {ctx,w,h}=prepare(canvas);if(!saved.length){ctx.fillStyle='#90a7bd';ctx.font='14px Arial';ctx.fillText('Run all strategies or save individual results to compare.',18,35);return;}const left=60,bottom=h-35,top=20,barW=Math.min(100,(w-90)/saved.length*.56),gap=(w-90)/saved.length;const max=Math.max(...saved.map(x=>x.lap))+1;ctx.strokeStyle='#4b5d72';ctx.beginPath();ctx.moveTo(left,top);ctx.lineTo(left,bottom);ctx.lineTo(w-15,bottom);ctx.stroke();saved.forEach((R,i)=>{const x=left+i*gap+gap/2,y=bottom-R.lap/max*(bottom-top);ctx.fillStyle='#3c9ef0';ctx.fillRect(x-barW/2,y,barW,bottom-y);ctx.fillStyle='#fff';ctx.font='bold 12px Arial';ctx.textAlign='center';ctx.fillText(R.lap.toFixed(3)+' s',x,Math.max(14,y-6));ctx.fillStyle='#adc3d8';ctx.font='10px Arial';ctx.fillText(R.strategy,x,bottom+15);});}
const targets={Easy:83,Medium:82,Hard:81.85};$('difficulty').onchange=()=>{$('target').textContent=targets[$('difficulty').value].toFixed(2)+' s';if(challengeActive)$('challengeResults').textContent='Selection changed. Press ACTIVATE CHALLENGE to apply the new target.';};
$('activate').onclick=()=>{challengeActive=true;challengeTarget=targets[$('difficulty').value];$('challengeResults').innerHTML=`ACTIVE: ${$('difficulty').value.toUpperCase()}<br>Target ${challengeTarget.toFixed(2)} s or faster<br>Minimum finishing battery 0.40 MJ<br>Go to LIVE LAP and run the simulation.`;$('status').textContent='CHALLENGE ACTIVE';preview();showTab('race');};
$('disable').onclick=()=>{challengeActive=false;challengeLast=null;$('challengeResults').textContent='Challenge disabled. Vehicle hardware remains fixed.';renderChallengeChart();};
function checkChallenge(R){challengeLast=R;const timePass=R.lap<=challengeTarget,chargePass=R.E.at(-1)>=.4-1e-8,bounds=R.E.every(v=>v>=-1e-8&&v<=4+1e-8);const pass=timePass&&chargePass&&bounds;$('challengeResults').innerHTML=`<b>${pass?'PASS: CHALLENGE COMPLETED!':'TRY AGAIN: CHALLENGE NOT MET'}</b><p>Lap: ${R.lap.toFixed(3)} s / goal ${challengeTarget.toFixed(3)} s — ${timePass?'PASS':'FAIL'}</p><p>Finish battery: ${R.E.at(-1).toFixed(3)} MJ / minimum 0.400 MJ — ${chargePass?'PASS':'FAIL'}</p><p>Battery bounds: ${bounds?'PASS':'FAIL'}</p><p>Recovered: ${R.totalRec.toFixed(3)} MJ | Deployed: ${R.totalDep.toFixed(3)} MJ</p>`;}
function renderChallengeChart(){if(!challengeLast)return;chart('challengeChart',[{values:challengeLast.E,color:colors.green}],{maxY:4.2});}
let studyResults=[];$('studyRun').onclick=()=>{const P={...params(),strategy:'Conservative',deploy:.85,regen:1,reserve:.4,etaD:.9};studyResults=[.5,.7,.9].map(etaR=>simulate({...P,etaR}));$('studyRows').innerHTML=studyResults.map((R,i)=>`<tr><td>${[50,70,90][i]}%</td><td>${R.lap.toFixed(4)}</td><td>${R.totalRec.toFixed(4)}</td><td>${R.totalDep.toFixed(4)}</td><td>${R.E.at(-1).toFixed(4)}</td><td>${(R.totalConversion+R.totalDeployLoss).toFixed(4)}</td></tr>`).join('');$('studyState').textContent='Completed: recovery efficiency only varied';$('status').textContent='RECOVERY EFFICIENCY STUDY COMPLETE';renderStudyChart();};
function renderStudyChart(){if(!studyResults.length)return;const times=studyResults.map(x=>x.lap);chart('studyChart',[{x:[50,70,90],values:times,color:colors.blue,width:3}],{minX:45,maxX:95,minY:Math.min(...times)-.01,maxY:Math.max(...times)+.01,yDigits:3});}
window.addEventListener('resize',()=>requestAnimationFrame(drawAll));requestAnimationFrame(drawAll);
// Expose the deterministic model for automated validation and classroom inspection.
window.MonzaERS={simulate,defaults,base,braking,brakeS,cornerS,s};
