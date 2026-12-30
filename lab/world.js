import loadMuJoCo from 'https://cdn.jsdelivr.net/npm/@mujoco/mujoco@4.0.1/mujoco.js';
import {layout, sizes, labels, limits, buildScene, footprints} from './layout.js';
import {createView} from './view.js';
import {objects, contacts, outcome} from './outcome.js';

const el = id=>document.getElementById(id);
const groups = {marker:{marker:['marker'],cup:['cup','pen_red','pen_black']},
  jepa:Object.fromEntries([...'JEPA'].map(k=>[k,[k]])),
  airpods:{bud:['bud'],case:['case','lid']},cube:{cube:['cube','slice']}};
const drive=[0,1,2,3,4,5,6,6,7,8,9,10,11,12,13,13];
const read=[0,1,2,3,4,5,6,8,9,10,11,12,13,14];
const home=[0,.05,.025,-.1,0,0,.0475];
const hint='Drag a loose object to move it. Drag the table to orbit. Scroll to zoom.';

async function engine() {
  const mj=await loadMuJoCo();
  mj.FS.mkdir('/yam'); mj.FS.mkdir('/yam/meshes');
  async function asset(name) {
    const response=await fetch(new URL('scenes/'+name,import.meta.url));
    if(!response.ok)throw Error(name);
    const bytes=new Uint8Array(await response.arrayBuffer());
    mj.FS.writeFile('/yam/'+name,bytes);
    return bytes;
  }
  const xml=new TextDecoder().decode(await asset('yam.xml'));
  await Promise.all([...xml.matchAll(/file="([^"]+\.stl)"/g)].map(match=>asset('meshes/'+match[1]))
    .concat(Object.keys(objects).map(t=>asset(t+'.xml'))));
  return mj;
}

function policy() {
  const worker=new Worker(new URL('controller.js',import.meta.url));
  let pending;
  worker.onmessage=({data})=>data.error?pending.reject(Error(data.error)):pending.resolve(data);
  worker.onerror=e=>pending.reject(Error(e.message));
  const ready = new Promise((resolve,reject)=>{pending={resolve,reject};});
  return ready.then(()=>message=>new Promise((resolve,reject)=>{
    pending={resolve,reject};
    worker.postMessage(message, message.rgba?[message.rgba.buffer]:[]);
  })).catch(e=>{worker.terminate();throw e;});
}

export async function start(){
  const canvas=el('world'), view=createView(canvas);
  const [mj,ask]=await Promise.all([engine(),policy()]);
  let m,d,task,tick,wants,judge,running=false,drag,busy=false,dirty=true,finished=false,owners;
  let next=0, setup=false, locked=false, factors, poses, edited=false;
  const buttons=[...document.querySelectorAll('#bench button')];
  const status=s=>el('phase').textContent=s;
  const tip=s=>el('tip').textContent=s;
  const originals = Object.fromEntries(Object.keys(objects).map(k=>[k,mj.FS.readFile('/yam/'+k+'.xml',{encoding:'utf8'})]));
  function controls(){
    for(const b of buttons)b.disabled=setup;
    for(const b of document.querySelectorAll('#sizes input,#settings input,#default,#shuffle,[data-task]')){
      b.disabled=setup||locked;
    }
    el('run').disabled=setup||finished;
    el('run').textContent=finished?'Done':running?'Pause':locked?'Resume':'Run';
  }
  function run(value){
    running=value;
    if(value)locked=true;
    if(!finished)status(running?'Running':locked?'Paused':'Ready');
    controls();
  }
  function sliders(){
    el('sizes').replaceChildren();
    for(const [name,[lo,hi]] of Object.entries(limits[task])){
      const label=document.createElement('label'), input=document.createElement('input'), amount=document.createElement('output');
      input.type='range';input.min=lo;input.max=hi;input.step=.001;input.value=factors[name];
      input.setAttribute('aria-label',labels[name]);
      input.oninput=()=>{amount.textContent=(100*input.value).toFixed(1)+'%';};
      input.oninput();
      input.onchange=()=>{
        if(locked||setup)return;
        reset(task,false,{...factors,[name]:Number(input.value)});
      };
      label.append(labels[name]+' ',amount,input);
      el('sizes').append(label);
    }
  }
  function sync(){view.sync(d);dirty=true;el('elapsed').textContent=(tick/50).toFixed(1)+' s';}
  function move(key,x,y) {
    for(const k of groups[task][key]){
      if(k==='lid'||k==='slice')continue;
      if(k==='case'){
        const idx=mj.mj_name2id(m,mj.mjtObj.mjOBJ_BODY.value,'case')*3;
        m.body_pos[idx]+=x;m.body_pos[idx+1]+=y;
      }else{
        const id=mj.mj_name2id(m,mj.mjtObj.mjOBJ_JOINT.value,k),i=m.jnt_qposadr[id],v=m.jnt_dofadr[id];
        d.qpos[i]+=x;d.qpos[i+1]+=y;
        d.qvel.fill(0,v,v+6);
      }
    }
  }
  function currentPositions(){
    const out={};
    for(const k of Object.keys(groups[task])){
      const i=m.body(k).id;
      out[k]=[d.xpos[i*3],d.xpos[i*3+1],Math.atan2(d.xmat[i*9+3],d.xmat[i*9])];
    }
    return out;
  }
  function make(name,shape,points) {
    if(points){
      const radii=footprints(name,shape);
      for(const [key,[x,y]] of Object.entries(points)){
        if(Math.abs(x-.5451)+radii[key]>.5035||Math.abs(y+.392)+radii[key]>.6945)return null;
      }
    }
    const xml=buildScene(originals[name],name,shape,points);
    mj.FS.writeFile('/yam/preview.xml',xml);
    const model=mj.MjModel.from_xml_path('/yam/preview.xml');
    const data=new mj.MjData(model);
    const start=drive.map(i=>home[i%7]);
    data.qpos.set(start);data.ctrl.set(start);
    const joint={cube:'turn',airpods:'hinge'}[name];
    const angle=joint?model.jnt_qposadr[model.jnt(joint).id]:null;
    if(name==='airpods')data.qpos[angle]=1.87;
    const ids=new Map();
    for(const [key,items] of Object.entries(groups[name])){
      for(const k of items)ids.set(model.body(k).id,key);
    }
    mj.mj_forward(model,data);
    if(contacts(model,data).some(([a,b,z])=>a&&b&&z<-.0001&&ids.get(a)!==ids.get(b))){
      data.delete();model.delete();return null;
    }
    for(let i=0;i<50;i++)mj.mj_step(model,data);
    return {model,data,ids,angle};
  }
  async function reset(name,shuffle=false,resize=null,defaults=false) {
    if(drag||setup||(locked&&(shuffle||resize||defaults||name!==task)))return;
    setup=true;run(false);
    while(busy)await new Promise(resolve=>setTimeout(resolve,10));
    try{
      const fresh=defaults||name!==task;
      const shape=resize??(fresh?sizes(name):shuffle&&el('random-size').checked?sizes(name,true):factors);
      let points=fresh?null:resize&&edited?currentPositions():poses;
      let prepared;
      for(let i=0;i<(shuffle?20:1);i++){
        if(shuffle)points=layout(name,shape);
        prepared=make(name,shape,points);
        if(prepared)break;
      }
      if(!prepared){
        if(!m)throw Error('Invalid default layout');
        sliders();tip('Not enough clearance. Move objects apart and away from the edges.');return;
      }
      d?.delete();m?.delete();
      m=prepared.model;d=prepared.data;owners=prepared.ids;
      task=name;tick=0;finished=false;locked=false;edited=false;
      factors=shape;poses=points;
      judge=outcome(task,m,prepared.angle,factors);
      view.init(mj,m,d,owners);
      [,wants]=await ask({task});
      sliders();sync();run(false);tip('Set sizes or shuffle the layout, then press Run.');
      for(const b of buttons)if(b.dataset.task)b.setAttribute('aria-pressed',String(b.dataset.task===task));
    }finally{setup=false;controls();}
  }
  async function step() {
    busy=true;
    try{
      const [cmd,request,phase,retries]=await ask({tick,joints:Float64Array.from(read,i=>d.qpos[i]),rgba:wants?view.capture():null});
      if(cmd.length!==14||!cmd.every(Number.isFinite))throw Error('Invalid command');
      d.ctrl.set(drive.map(i=>cmd[i]));
      for(let i=0;i<10;i++)mj.mj_step(m,d);
      tick++;wants=request;
      const pass=judge(d)&&phase==='solved';
      sync();
      if(pass||retries>=3||tick>=(task==='jepa'?5400:2600)){
        finished=true;run(false);
        status(pass?'Completed':'Not completed');
        tip('Reset to try a different layout.');
      }else if(running)status(phase==='solved'?'Checking placement':phase.replaceAll('_',' '));
    }catch(err){
      finished=true;run(false);status('Stopped');tip('Simulation error. Reset to retry.');console.error(err);
    }finally{busy=false;}
  }
  function paint(now){
    if(dirty){view.draw();dirty=false;}
    if(running&&!busy&&!drag&&now>=next&&!document.hidden){
      next=Math.max(next+20,now);step();
    }
    requestAnimationFrame(paint);
  }
  await reset('marker');
  el('run').onclick=()=>{if(!setup&&!finished&&!drag){run(!running);tip(hint+' Reset to edit sizes.');}};
  el('default').onclick=()=>reset(task,false,null,true);
  el('reset').onclick=()=>reset(task);
  el('shuffle').onclick=()=>reset(task,true);
  el('home').onclick=()=>{view.home();dirty=true;};
  for(const b of buttons)if(b.dataset.task)b.onclick=()=>reset(b.dataset.task,false,null,true);
  new ResizeObserver(()=>dirty=true).observe(canvas);

  // A pointer is an external intervention. Freeze integration during the
  // gesture, then continue the existing controller from its next sensor read.
  const table=m=>mj.mj_name2id(m,mj.mjtObj.mjOBJ_GEOM.value,'table');
  function legal(key){
    const id=table(m), x=d.geom_xpos[id*3], y=d.geom_xpos[id*3+1];
    for(const [i,owner] of owners)if(owner===key){
      const a=d.xpos[3*i],b=d.xpos[3*i+1],radius=footprints(task,factors)[key];
      if(Math.abs(x-a)>m.geom_size[id*3]-radius||Math.abs(y-b)>m.geom_size[id*3+1]-radius)return false;
    }
    return !contacts(m,d).some(([i,j,z])=>i&&j&&z<-.0002&&((owners.get(i)===key)!==(owners.get(j)===key)));
  }
  function grabbed(key){
    return contacts(m,d).some(([i,j])=>i&&j&&((owners.get(i)===key&&!owners.has(j))||(owners.get(j)===key&&!owners.has(i))));
  }
  canvas.onpointerdown=e=>{
    if(drag||e.button!==0||el('reset').disabled)return;
    const hit=view.pick(e);
    if(hit&&(finished||grabbed(hit.key))){tip(finished?'Reset before moving objects.':'This object touches the gripper.');return;}
    canvas.setPointerCapture(e.pointerId);
    drag={id:e.pointerId,x:e.clientX,y:e.clientY,hit,dx:0,dy:0};
  };
  canvas.onpointermove=e=>{
    if(!drag||drag.id!==e.pointerId)return;
    if(!drag.hit){
      view.orbit((e.clientX-drag.x)*.008,(e.clientY-drag.y)*.008,1);
      drag.x=e.clientX;drag.y=e.clientY;dirty=true;return;
    }
    if(busy||finished)return;
    const {key,point}=drag.hit,shift=view.offset(e,point);
    if(!shift||grabbed(key))return;
    const old=d.qpos.slice(),vel=d.qvel.slice(),base=m.body_pos.slice();
    move(key,shift.x-drag.dx,shift.y-drag.dy);
    mj.mj_forward(m,d);
    if(legal(key)){
      edited=true;drag.dx=shift.x;drag.dy=shift.y;tip('Release to place the object.');
    }else{
      d.qpos.set(old);d.qvel.set(vel);m.body_pos.set(base);mj.mj_forward(m,d);
      tip('Keep objects on the table and clear of both arms.');
    }
    sync();
  };
  canvas.onlostpointercapture=()=>{drag=null;if(!finished)tip(hint);};
  canvas.onwheel=e=>{e.preventDefault();view.orbit(0,0,Math.exp(Math.sign(e.deltaY)*.09));dirty=true;};
  new IntersectionObserver(([entry])=>{if(!entry.isIntersecting&&running)run(false);}).observe(canvas);
  requestAnimationFrame(paint);
}
