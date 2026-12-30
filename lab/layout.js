// Scene construction only. No layout, scale or random state goes to the policy.
const slots = [...'JEPA'].map((_,i)=>[.349,-.306412793+.165-.11*i]);
const bases = [[0,0],[.002872,-.612826]];
const distance = ([x,y],[a,b])=>Math.hypot(x-a,y-b);
const fraction = .9 * .092928 / .0848;
const cubeMax = Math.min(.986,fraction);
export const limits = {
  jepa: {scale:[.7,1.3],stroke:[.85,1.15]},
  marker: {marker:[.7,1.3],cup:[.7,1.3],diameter:[.9,1.1]},
  airpods: {scale:[.7,1.3],stem:[.9,1.1]},
  cube: {scale:[.7,cubeMax],sticker:[.85,1.05]}
};
export const labels = {scale:'Size',stroke:'Stroke',marker:'Marker',cup:'Cup',diameter:'Thickness',stem:'Stem',sticker:'Stickers'};
export function sizes(task,random=false){
  return Object.fromEntries(Object.entries(limits[task]).map(([k,[a,b]])=>
    [k,random?uniform(a,b):Math.min(1,b)]));
}
function uniform(a,b) {return a+(b-a)*Math.random();}
export function footprints(task,f) {
  switch(task){
    case 'marker':return {marker:.076*f.marker,cup:.052*f.cup};
    case 'cube':return {cube:.06*f.scale};
    case 'airpods':return {bud:.05*f.scale*Math.max(1,f.stem),case:.113*f.scale};
    case 'jepa':return Object.fromEntries([...'JEPA'].map(k=>[k,.064*f.scale]));
  }
}

// Draw XY, yaw and side independently, including cross-arm transfers.
// Reject only geometric conflicts, before any policy call or outcome.
export function layout(task,f) {
  const radii=footprints(task,f), occupied=[], result={};
  for(const [key,r] of Object.entries(radii).sort((a,b)=>b[1]-a[1])){
    for(let i=0;i<1024;i++){
      const p=[uniform(Math.max(.14,.052+r),.495),uniform(-1.07+r,.284-r),uniform(-Math.PI,Math.PI)];
      if(Math.min(...bases.map(b=>distance(b,p)))>.56)continue;
      if(bases.some(([x,y])=>distance([x+.12,y],p)<.088+r))continue;
      if(task==='jepa' && slots.some(s=>distance(s,p)<r+.06))continue;
      if(occupied.some(([other,radius])=>distance(other,p)<r+radius+(task==='jepa' ? .026 : .065)))continue;
      result[key]=p;
      occupied.push([p,r]);
      break;
    }
    if(!result[key])throw Error('No clear placement');
  }
  return result;
}

const read=(el,key)=>el.getAttribute(key).trim().split(/\s+/).map(Number);
function resize(node,key,scale) {
  if(node.hasAttribute(key))node.setAttribute(key,read(node,key).map(x=>x*scale).join(' '));
}

export function buildScene(xml,task,f,poses) {
  if(task==='cube' && f.scale>cubeMax)throw Error('Cube exceeds jaw clearance');
  const doc=new DOMParser().parseFromString(xml,'application/xml');
  const bodies=doc.querySelectorAll('worldbody > body');
  const cup=task==='marker'?read(doc.querySelector('body[name="cup"]'),'pos'):null;
  const support=.7696;
  for(const body of bodies){
    const name=body.getAttribute('name'),pen=name.startsWith('pen_');
    const key=pen?'cup':name;
    const scale=task==='marker'?f[key]:task==='cube'?f.scale/.986:f.scale;
    const [ox,oy,z]=read(body,'pos');
    const [x,y,a]=poses?.[key]??(pen?cup:[ox,oy,0]);
    let h=support+(z-support)*scale;
    if(name==='marker')h=support+(h-support)*f.diameter;
    if(pen){
      const dx=(ox-cup[0])*scale,dy=(oy-cup[1])*scale;
      const theta=poses?a:0,c=Math.cos(theta),s=Math.sin(theta);
      body.setAttribute('pos',[x+c*dx-s*dy,y+s*dx+c*dy,h].join(' '));
      const [w,i,j,k]=read(body,'quat'),u=Math.cos(theta/2),v=Math.sin(theta/2);
      body.setAttribute('quat',[u*w-v*k,u*i-v*j,u*j+v*i,u*k+v*w].join(' '));
    }else{
      body.setAttribute('pos',[x,y,h].join(' '));
      if(poses)body.setAttribute('euler','0 0 '+a);
    }
    for(const node of body.querySelectorAll('geom,body,joint')){
      resize(node,'pos',scale);
      resize(node,'size',scale);
      if(node.tagName!=='geom')continue;
      const size=read(node,'size');
      if(task==='jepa')size[1]*=f.stroke;
      if(name==='marker'){size[1]*=f.diameter;size[2]*=f.diameter;}
      if(task==='cube' && node.getAttribute('mass')==='0'){
        const thin=Math.min(...size);
        size.forEach((x,i)=>{if(x!==thin)size[i]*=f.sticker;});
      }
      if(name==='bud' && node.getAttribute('type')==='cylinder'){
        const pos=read(node,'pos');
        pos[0]+=size[1]*(1-f.stem);
        size[1]*=f.stem;
        node.setAttribute('pos',pos.join(' '));
      }
      node.setAttribute('size',size.join(' '));
    }
  }
  return new XMLSerializer().serializeToString(doc);
}
