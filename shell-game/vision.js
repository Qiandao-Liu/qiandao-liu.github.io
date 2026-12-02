// Scene coordinates are in pixels. One nominal exchange lasts one second.
const canvas=document.querySelector('canvas'), ctx=canvas.getContext('2d',{willReadFrequently:true});
const slots=[75,180,285], names=['left','middle','right'], fps=30, exchanges=6;
function randomSource(seed){
 return ()=>{seed=(Math.imul(seed,1664525)+1013904223)>>>0;return seed/4294967296};
}
function makeRound(seed){
 const random=randomSource(seed), vip=Math.floor(random()*3), moves=[], order=[0,1,2];
 for(let k=0;k<exchanges;k++){
  const left=Math.floor(random()*2), swap=random()<.5;
  moves.push({order:[...order],left,swap,side:random()<.5?1:-1,duration:.75+.5*random()});
  if(swap)[order[left],order[left+1]]=[order[left+1],order[left]];
 }
 return {vip,moves,answer:order.indexOf(vip),duration:moves.reduce((s,m)=>s+m.duration,0)};
}
function draw(round,time,reveal=false){
 let m=round.moves[0];
 for(const candidate of round.moves){m=candidate;if(time<=m.duration)break;
 if(m!==round.moves.at(-1))time-=m.duration}
 const u=Math.min(1,time/m.duration), theta=Math.PI*(m.swap?u:Math.min(u,1-u));
 const revealed = reveal ? round.vip : null;
 const cups=m.order.map((id,i)=>{
  const sign=i===m.left?1:i===m.left+1?-1:0;
  return {x:slots[i]+sign*52.5*(1-Math.cos(theta)),y:104+sign*22*m.side*Math.sin(theta),id};
 });
 ctx.fillStyle='#205656';ctx.fillRect(0,0,360,160);
 for(const cup of cups.sort((a,b)=>a.y-b.y)){
  const {x,y,id}=cup, lift=id===revealed?32:0;
  if(lift){ctx.fillStyle='#e42e37';ctx.beginPath();ctx.arc(x,y-3,6,0,2*Math.PI);ctx.fill()}
  ctx.fillStyle='#bc823e';ctx.beginPath();ctx.moveTo(x-13,y-31-lift);
  ctx.lineTo(x-19,y-lift);ctx.ellipse(x,y-lift,19,5,0,Math.PI,0,true);
  ctx.lineTo(x+13,y-31-lift);ctx.fill();
  ctx.fillStyle='#f6ca7a';ctx.beginPath();ctx.ellipse(x,y-31-lift,13,4,0,0,2*Math.PI);ctx.fill();
 }
 return ctx.getImageData(0,0,360,160);
}
// Tracker receives only RGBA frames. Identify each identical top by connected pixels.
function caps(image){
 const {width:w,height:h,data}=image, mask=new Uint8Array(w*h);
 for(let i=0;i<mask.length;i++)mask[i]=data[4*i]>232&&data[4*i+1]>183&&data[4*i+2]<154;
 const points=[];
 for(let i=0;i<mask.length;i++)if(mask[i]){
  let stack=[i],sx=0,sy=0,n=0;mask[i]=0;
  while(stack.length){const k=stack.pop();sx+=k%w;sy+=Math.floor(k/w);n++;
   for(const j of [k-1,k+1,k-w,k+w])if(mask[j]){mask[j]=0;stack.push(j)}
  }
  if(n>35)points.push([sx/n,sy/n]);
 }
 return points;
}
const mappings=[[0,1,2],[0,2,1],[1,0,2],[1,2,0],[2,0,1],[2,1,0]];
class VisualPlayer{
 constructor(opening){
  const centers=caps(opening).sort((a,b)=>a[0]-b[0]);
  this.history=[];
  this.target=centers.indexOf(centers.reduce((a,b)=>a[1]<b[1]?a:b));
  this.tracks=centers.map(([x])=>[x,73,0,0]);
 }
 see(image,time){
  const pts=caps(image);this.history.push({time,pts});if(pts.length!==3)return;
  let best=Infinity,match;
  for(const perm of mappings){
   const cost=this.tracks.reduce((s,[x,y,vx,vy],i)=>{
    const [a,b]=pts[perm[i]];return s+(a-x-.65*vx)**2+(b-y-.65*vy)**2},0);
   if(cost<best){best=cost;match=perm}
  }
  this.tracks=this.tracks.map(([x,y],i)=>{
   const [a,b]=pts[match[i]];return [a,b,a-x,b-y]});
 }
 baseline(){const xs=this.tracks.map(t=>t[0]);return [...xs].sort((a,b)=>a-b).indexOf(xs[this.target])}
 guess(){
  if(this.history.length>75)return this.baseline();
  // Fit the public motion family to unordered cap centers. Segment boundaries,
  // cup pair, direction and swap/feint are all latent.
  const samples=this.history, end=samples.at(-1).time, framePeriod=end/Math.max(1,samples.length-1), steps=24;
  let states=[{tick:0,error:0,slot:this.target}];
  for(let turn=0;turn<exchanges;turn++){
   const next=new Map();
   for(const state of states){
    const lo=state.tick/steps;
    for(let length=18;length<=30;length++){
     const tick=state.tick+length,hi=tick/steps;
     if(hi+.75*(exchanges-turn-1)>end+.13 || hi+1.25*(exchanges-turn-1)<end-framePeriod-.13)continue;
     const partial=samples.filter(v=>v.time>lo && v.time<=hi && v.pts.length===3);
     for(const left of [0,1])for(const swap of [false,true])for(const side of [-1,1]){
      let error=state.error;
      for(const sample of partial){
       const u=(sample.time-lo)/(hi-lo), theta=Math.PI*(swap?u:Math.min(u,1-u));
       const dx=52.5*(1-Math.cos(theta)),dy=22*side*Math.sin(theta);
       // Independent nearest center cost for each predicted (identical) cap.
       for(let i=0;i<3;i++){
        const sign=i===left?1:i===left+1?-1:0;
        const x=slots[i]+sign*dx-.5,y=72.5+sign*dy;
        let d=Infinity;
        for(const [a,b] of sample.pts)d=Math.min(d,(a-x)**2+(b-y)**2);
        error+=d;
       }
      }
      const slot=swap && state.slot===left?left+1:swap && state.slot===left+1?left:state.slot;
      const key=tick*3+slot;
      // At the last boundary the observed final timestamp constrains total duration.
      const loss=error+(turn===exchanges-1?1000*Math.max(0,hi-end,end-framePeriod-hi)**2:0);
      if(!next.has(key)||loss<next.get(key).error)next.set(key,{tick,slot,error:loss});
     }
    }
   }
   states=[...next.values()].sort((a,b)=>a.error-b.error).slice(0,24);
  }
  return states.length?states[0].slot:this.baseline();
 }

}
function benchmark(speeds,count,offset=0){
 return speeds.map(speed=>{
  let correct=0, baselineCorrect=0;
  for(let i=0;i<count;i++){
   const seed=Math.imul(i+offset+1,2654435761)>>>0,round=makeRound(seed);
   const player=new VisualPlayer(draw(round,0,true));
   for(let k=0;k<=Math.ceil(round.duration*fps/speed);k++)
    player.see(draw(round,Math.min(round.duration,k*speed/fps)),k*speed/fps);
   baselineCorrect+=player.baseline()===round.answer; correct+=player.guess()===round.answer;
  }
  return {speed,fps,trials:count,correct,baselineCorrect};
 });
}
