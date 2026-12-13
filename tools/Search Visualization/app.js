'use strict';
const $ = id => document.getElementById(id);
const canvas = $('canvas'), ctx = canvas.getContext('2d');
const families = ['start','goal'], axes=['Row','Column','Heading'];
let catalog, rows=[], raster, obstacleRaster, result=null, poses=[], frame=0, timer, picking=null, transform, mapVersion=0, exporting=false;
const palette={start:'#138346',goal:'#d54b45',trail:'#156451',plan:'#6281be',disk:'#56877b',obstacle:'#a94719'};
const searchTimeKey = 'Search + reconstruction (s)';
const metricKeys = ['Replans','Executed moves','Executed cost','Search steps','Planner collision checks',searchTimeKey];
const labels=['Plans','Executed moves','Path cost','Search steps','Collision checks','Search time (ms)'];
const pose = key => axes.map((_,i) => Number($(key+i).value));
const setPose = (key,values) => values.forEach((v,i)=>$(key+i).value=v);
function metricTable(stats={}) {
  $('metrics').replaceChildren(...metricKeys.map((key,i)=>{
    const box=document.createElement('div'), label=document.createElement('small'), value=document.createElement('b');
    label.textContent=labels[i];
    value.textContent=key in stats ? (Number(stats[key])*(key===searchTimeKey?1000:1)).toLocaleString(undefined,{maximumFractionDigits:2}):'—';
    box.append(label,value); return box;
  }));
}
function stop(){clearInterval(timer);timer=null;$('play').textContent='Play';}
function invalidate(){
  stop();result=null;obstacleRaster=null;frame=0;poses=[];$('seek').value=0;$('seek').max=0;
  $('play').disabled=$('seek').disabled=$('export').disabled=true;
  $('status').textContent='Ready';metricTable();draw();
}
async function request(url,options){
  const res=await fetch(url,options), body=await res.json();
  if(!res.ok)throw Error(body.error);return body;
}
for(const key of families){
  const box=document.createElement('div');box.className='pose';
  box.innerHTML='<header>'+key[0].toUpperCase()+key.slice(1)+' pose<button type="button">Pick on map</button></header><div class="coords"></div>';
  box.querySelector('button').onclick=()=>{picking=key;canvas.style.cursor='crosshair';$('status').textContent='Click a free cell for the '+key;};
  axes.forEach((name,i)=>{
    const label=document.createElement('label');label.textContent=name;
    const input=document.createElement('input');input.type='number';input.id=key+i;input.min=0;input.required=true;
    if(i===2)input.max=15;
    input.oninput=invalidate;
    label.append(input);box.lastChild.append(label);
  });
  $('poses').append(box);
}
async function loadMap(){
  const version=++mapVersion, map=$('map').value;
  rows=[];raster=null;invalidate();$('run').disabled=true;
  try{
    const data=await request('/map?'+new URLSearchParams({map}));
    if(version!==mapVersion)return;
    rows=data;const w=rows[0].length,h=rows.length;
    $('mapTitle').textContent=map;$('dims').textContent=w+' × '+h+' cells';
    raster=document.createElement('canvas');raster.width=w;raster.height=h;
    const rctx=raster.getContext('2d'), pixels=rctx.createImageData(w,h);
    const words=new Uint32Array(pixels.data.buffer);
    for(let i=0;i<h;i++)for(let j=0;j<w;j++)words[i*w+j]='.GS'.includes(rows[i][j])?0xfff9fbf8:0xffa4cba3;
    rctx.putImageData(pixels,0,0);
    for(const key of families){$(key+0).max=h-1;$(key+1).max=w-1;}
    const initial=catalog.queries[map]?.[0]?.pose;
    if(initial){
      setPose('start',initial.slice(0,3));
      setPose('goal',initial.slice(3));
    }else{
      const r=rows.findIndex(row=>/[.GS]/.test(row)), c=rows[r].search(/[.GS]/);
      families.forEach(key=>setPose(key,[r,c,0]));
    }
    invalidate();$('run').disabled=false;
  }catch(e){if(version===mapVersion)$('status').textContent=e.message;}
}
function advance(p,id){const [r,c,h]=catalog.primitives[id].end;return [p[0]+r,p[1]+c,h];}
function trajectory(ids,p,color,dash){
  ctx.beginPath();ctx.moveTo(p[1],p[0]);
  for(const id of ids){
    const prim=catalog.primitives[id];
    for(const [x,y] of prim.points)ctx.lineTo(p[1]+x,p[0]+y);
    p=advance(p,id);
  }
  ctx.strokeStyle=color;ctx.lineWidth=(dash?2:3)/transform.scale;
  ctx.setLineDash(dash?[5/transform.scale,3/transform.scale]:[]);ctx.stroke();ctx.setLineDash([]);
}
// Discrete headings in (column, row) order, with rows increasing down the map.
const directions = [[1,0],[2,1],[1,1],[1,2],[0,1],[-1,2],[-1,1],[-2,1],
                    [-1,0],[-2,-1],[-1,-1],[-1,-2],[0,-1],[1,-2],[1,-1],[2,-1]];
function headingArrow([row,column,heading],color,size){
  const direction=directions[heading];
  if(!direction)return;
  const {scale,ox,oy}=transform;
  ctx.save();
  ctx.translate(ox+column*scale,oy+row*scale);
  ctx.rotate(Math.atan2(direction[1],direction[0]));
  ctx.beginPath();
  ctx.moveTo(size,0);
  ctx.lineTo(-size*.55,-size*.55);
  ctx.lineTo(-size*.3,0);
  ctx.lineTo(-size*.55,size*.55);
  ctx.closePath();
  ctx.fillStyle=color;
  ctx.fill();
  ctx.strokeStyle='white';
  ctx.lineWidth=1.3;
  ctx.stroke();
  ctx.restore();
}
function drawTerrain(start,current,radius){
  const mode=$('terrain').value;
  const knownBase=$('scenario').value==='hidden';
  const terrain=knownBase?obstacleRaster:raster;
  $('unknown').hidden=knownBase||mode==='all';
  $('hidden-obstacle-legend').hidden=!obstacleRaster;
  if(knownBase)ctx.drawImage(raster,-.5,-.5);
  if(!terrain)return;
  if(mode==='all'){
    ctx.drawImage(terrain,-.5,-.5);
    return;
  }
  if(!knownBase){
    ctx.fillStyle='#c6cacf';
    ctx.fillRect(-.5,-.5,raster.width,raster.height);
  }
  // Reveal complete cells whose centers fall inside a sensor disk.
  const observed=mode==='observed' && poses.length ? poses.slice(0,frame+1) : [current || start];
  ctx.save();
  ctx.beginPath();
  const r=Math.max(0,Math.min(radius,Math.hypot(raster.width,raster.height)));
  for(const [row,col] of observed){
    const first=Math.max(0,Math.ceil(row-r)), last=Math.min(raster.height-1,Math.floor(row+r));
    for(let y=first;y<=last;y++){
      const dx=Math.sqrt(r*r-(y-row)**2);
      const left=Math.max(0,Math.ceil(col-dx)), right=Math.min(raster.width-1,Math.floor(col+dx));
      if(left<=right)ctx.rect(left-.5,y-.5,right-left+1,1);
    }
  }
  ctx.clip();
  ctx.drawImage(terrain,-.5,-.5);
  ctx.restore();
}
function draw(){
  const W=canvas.width,H=canvas.height;
  ctx.fillStyle='#f7f9f5';ctx.fillRect(0,0,W,H);$('count').textContent=frame+' / '+(result?.moves.length||0);
  if(!raster)return;
  const start=pose('start'),goal=pose('goal'),current=poses[frame]||start;
  const h=rows.length,w=rows[0].length, radius=Number($('radius').value)||0;
  let left=-.5,right=w-.5,top=-.5,bottom=h-.5;
  if($('view').selectedIndex===0){
    const pad=Math.min(Math.max(8,radius+2),Math.max(w,h)/2);
    const bounds=[start,goal,...poses].reduce((b,p)=>[Math.min(b[0],p[1]),Math.max(b[1],p[1]),Math.min(b[2],p[0]),Math.max(b[3],p[0])],[w,0,h,0]);
    left=Math.max(-.5,bounds[0]-pad);right=Math.min(w-.5,bounds[1]+pad);
    top=Math.max(-.5,bounds[2]-pad);bottom=Math.min(h-.5,bounds[3]+pad);
  }
  const scale=Math.min((W-82)/Math.max(1,right-left),(H-58)/Math.max(1,bottom-top));
  const ox=(W-scale*(right-left))/2-left*scale,oy=(H-scale*(bottom-top))/2-top*scale;
  transform={scale,ox,oy};
  ctx.save();ctx.translate(ox,oy);ctx.scale(scale,scale);
  ctx.beginPath();ctx.rect(left,top,right-left,bottom-top);ctx.clip();ctx.imageSmoothingEnabled=false;drawTerrain(start,current,radius);
  const target=60/scale, base=10**Math.floor(Math.log10(target));
  const tick=Math.max(1,([1,2,5,10].find(v=>v*base>=target)||10)*base);
  ctx.beginPath();
  for(let x=Math.ceil(left/tick)*tick;x<=right;x+=tick){ctx.moveTo(x,top);ctx.lineTo(x,bottom);}
  for(let y=Math.ceil(top/tick)*tick;y<=bottom;y+=tick){ctx.moveTo(left,y);ctx.lineTo(right,y);}
  ctx.lineWidth=.7/scale;ctx.strokeStyle='#abb9ac';ctx.stroke();
  ctx.beginPath();ctx.arc(current[1],current[0],Math.max(0,Math.min(radius,2*Math.max(w,h))),0,2*Math.PI);
  ctx.fillStyle='rgba(102,171,139,.13)';ctx.fill();ctx.strokeStyle=palette.disk;ctx.setLineDash([5/scale,4/scale]);ctx.stroke();ctx.setLineDash([]);
  if(result){
    const plan=result.plans.filter(p=>p.move<=frame).at(-1);
    if(plan)trajectory(plan.path.slice(frame-plan.move),current,palette.plan,true);
    trajectory(result.moves.slice(0,frame),start,palette.trail,false);
  }
  ctx.fillStyle='rgba(16,46,37,.22)';ctx.strokeStyle='#102e25';ctx.lineWidth=1/scale;
  ctx.fillRect(current[1]-.5,current[0]-.5,1,1);
  ctx.strokeRect(current[1]-.5,current[0]-.5,1,1);
  ctx.restore();
  headingArrow(start,palette.start,15);
  headingArrow(goal,palette.goal,15);
  if(result)headingArrow(current,'#102e25',10);
  ctx.font='12px Segoe UI, sans-serif';ctx.fillStyle='#536a5e';ctx.textAlign='center';
  for(let x=Math.ceil(left/tick)*tick;x<=right;x+=tick)ctx.fillText(x,ox+x*scale,oy+bottom*scale+16);
  ctx.textAlign='right';for(let y=Math.ceil(top/tick)*tick;y<=bottom;y+=tick)ctx.fillText(y,ox+left*scale-6,oy+y*scale+4);
}
canvas.onclick=e=>{
  if(!picking||!transform||$('settings').disabled)return;
  const rect=canvas.getBoundingClientRect(),{scale,ox,oy}=transform;
  const r=Math.round(((e.clientY-rect.top)*canvas.height/rect.height-oy)/scale);
  const c=Math.round(((e.clientX-rect.left)*canvas.width/rect.width-ox)/scale);
  if(!rows[r]?.[c]||!'.GS'.includes(rows[r][c])){$('status').textContent='Choose a free cell';return;}
  setPose(picking,[r,c,pose(picking)[2]]);picking=null;canvas.style.cursor='';invalidate();
};
function showFrame(n){frame=n;$('seek').value=n;draw();}
function play(){
  stop();if(!result?.moves.length)return;
  if(frame>=result.moves.length)showFrame(0);
  $('play').textContent='Pause';timer=setInterval(()=>{showFrame(frame+1);if(frame>=result.moves.length)stop();},Number($('speed').value));
}
$('run').onclick=async()=>{
  for(const input of $('settings').querySelectorAll('input'))if(!input.reportValidity())return;
  invalidate();picking=null;canvas.style.cursor='';$('settings').disabled=true;$('status').textContent='Searching…';
  try{
    const query=new URLSearchParams({map:$('map').value,start:pose('start').join(' '),goal:pose('goal').join(' '),radius:$('radius').value,variant:$('algo').selectedIndex*2+$('graph').selectedIndex});
    if($('scenario').value==='hidden'){
      query.set('hidden-obstacles',$('obstacle-percent').value);
      query.set('seed',$('obstacle-seed').value);
    }
    result=await request('/run?'+query,{method:'POST'});
    if(result.hiddenObstacles?.length){
      obstacleRaster=document.createElement('canvas');
      obstacleRaster.width=raster.width;obstacleRaster.height=raster.height;
      const obstacles=obstacleRaster.getContext('2d');
      obstacles.fillStyle=palette.obstacle;
      for(const cell of result.hiddenObstacles)obstacles.fillRect(cell%raster.width,Math.floor(cell/raster.width),1,1);
    }
    poses=[pose('start')];for(const id of result.moves)poses.push(advance(poses.at(-1),id));
    $('status').textContent=result.stats.Status.replaceAll('_',' ');metricTable(result.stats);
    $('seek').max=result.moves.length;$('play').disabled=$('seek').disabled=!result.moves.length;
    $('export').disabled=false;draw();play();
  }catch(e){$('status').textContent=e.message;}finally{$('settings').disabled=false;}
};
$('play').onclick=()=>timer?stop():play();$('speed').onchange=()=>{if(timer)play();};
$('seek').oninput=()=>{stop();showFrame(Number($('seek').value));};
$('terrain').onchange=draw;$('view').onchange=draw;$('map').onchange=loadMap;
$('scenario').onchange=()=>{
  const enabled=$('scenario').value==='hidden';
  $('obstacle-settings').hidden=!enabled;
  $('obstacle-percent').disabled=$('obstacle-seed').disabled=!enabled;
  $('terrain').value=enabled?'observed':'all';
  invalidate();
};
for(const id of ['algo','graph','radius','obstacle-percent','obstacle-seed'])$(id).oninput=invalidate;
$('export').onclick=async()=>{
  if(!result||exporting)return;
  stop();exporting=true;const saved=frame, status=$('status').textContent;
  const controls=['settings','terrain','view','seek','play','speed','export'].map($);
  const previous=controls.map(el=>el.disabled);controls.forEach(el=>el.disabled=true);
  try{
    const gif=new GifWriter(600,374), out=document.createElement('canvas');out.width=600;out.height=374;
    const g=out.getContext('2d',{willReadFrequently:true});
    for(let i=0;i<=result.moves.length;i++){
      showFrame(i);g.fillStyle='white';g.fillRect(0,0,600,374);g.drawImage(canvas,0,0,600,340);
      g.fillStyle='#19392f';g.font='14px sans-serif';g.fillText(result.stats.Algorithm+'  ·  '+$('map').value+'  ·  Move '+i+' / '+result.moves.length,14,361);
      gif.frame(g.getImageData(0,0,600,374).data,i===result.moves.length?120:Number($('speed').value)/10);
      $('status').textContent='Exporting frame '+(i+1)+' / '+(result.moves.length+1);await new Promise(r=>setTimeout(r,0));
    }
    const a=document.createElement('a');a.href=URL.createObjectURL(gif.finish());a.download=$('map').value+'-'+result.stats.Algorithm+'.gif';a.click();setTimeout(()=>URL.revokeObjectURL(a.href),60000);
    $('status').textContent=status;
  }catch(e){$('status').textContent=e.message;}finally{controls.forEach((el,i)=>el.disabled=previous[i]);showFrame(saved);exporting=false;}
};
(async()=>{try{catalog=await request('/catalog');for(const m of catalog.maps)$('map').add(new Option(m,m));$('map').value=catalog.maps.includes('Labyrinth')?'Labyrinth':catalog.maps[0];await loadMap();}catch(e){$('status').textContent=e.message;}})();
