// Browser equivalent of the standalone judge. Never imported by controller.js.
export const objects = {
  marker:['marker','cup','pen_red','pen_black'], jepa:[...'JEPA'],
  cube:['cube','slice'], airpods:['bud','case','lid']
};

export function contacts(m,d) {
  const list=d.contact, links=[];
  for(let i=0;i<d.ncon;i++){
    const c=list.get(i);
    links.push([m.geom_bodyid[c.geom1],m.geom_bodyid[c.geom2],c.dist]);
    c.delete();
  }
  list.delete();
  return links;
}

const desk=.7694;
const col=(r,i)=>[r[i],r[i+3],r[i+6]];
const local=(v,r)=>[0,1,2].map(i=>v[0]*r[i]+v[1]*r[i+3]+v[2]*r[i+6]);
const diff=(a,b)=>a.map((x,i)=>x-b[i]);
function placed(task,p,r,a,f) {
  if(task==='jepa') return p.every(([x,y,z],i)=>r[i][8]>.98 && Math.abs(z-desk-.0115*f.scale)<.003 &&
    Math.hypot(x-.349,y+.3064127933784686-.165+.11*i)<.01 && Math.abs(Math.atan2(r[i][0],-r[i][3]))<.12);
  if(task==='cube')return Math.abs(a-Math.PI/2)<.09 && r[0][8]>.98 && Math.abs(p[0][2]-desk-.042*f.scale)<.004;
  if(task==='airpods') {
    const [x,y,z]=local(diff(p[0],p[1]),r[1]);
    return Math.abs(a)<.105 && Math.hypot(x,y+.019*f.scale)<.012*f.scale && z>.025*f.scale && z<.068*f.scale && r[0][6]>.85;
  }
  if(r[1][8]<=.98 || r[0][6]<=.9)return false;
  return [0,2,3].every(i=>{
    const axis=local(col(r[i],i?2:0),r[1]);
    const [x,y,h]=diff(local(diff(p[i],p[1]),r[1]),axis.map(n=>n*(i ? .071*f.cup : .075*f.marker)));
    if(h<=.002*f.cup || h>=.023*f.cup)return false;
    if(!i)return Math.hypot(x,y)<.036*f.cup;
    const t=(.084*f.cup-h)/axis[2];
    return h+.142*f.cup*axis[2]>.084*f.cup && Math.hypot(x,y)<.0356*f.cup && Math.hypot(x+t*axis[0],y+t*axis[1])<.036*f.cup;
  });
}

export function outcome(task,m,angle,f) {
  const ids=objects[task].map(k=>m.body(k).id), moving=angle==null?ids:ids.slice(0,-1);
  const tips=['left','right'].map(side=>['left','right'].map(f=>m.body(side+'_tip_'+f).id));
  const carried=Array(task==='jepa'?4:1).fill(false);
  let operated=angle==null,last,stable=0;
  return d=>{
    const links=contacts(m,d);
    const touch=tips.map(hand=>ids.map(id=>hand.map(t=>links.some(([i,j])=>(i===t&&j===id)||(j===t&&i===id)))));
    const grip=touch.map(hand=>hand.map(pair=>pair.every(Boolean)));
    const p=moving.map(i=>Array.from(d.xpos.subarray(i*3,i*3+3)));
    const r=moving.map(i=>Array.from(d.xmat.subarray(i*9,i*9+9)));
    const a=angle==null?0:d.qpos[angle];
    carried.forEach((_,i)=>{if(grip.some(hand=>hand[i]) && p[i][2]>desk+(task==='cube' ? .042*f.scale+.003 : .045))carried[i]=true;});
    if(task==='cube' && a>.2 && a<1.5 && grip[0].some((v,i)=>v&&grip[1][1-i]))operated=true;
    if(task==='airpods' && a<1.7 && touch.some(hand=>hand[2].some(Boolean)))operated=true;
    const sample=[...p.flat(),...r.flat().map(x=>.04*x),.04*a];
    const still=last && sample.every((x,i)=>Math.abs(x-last[i])<.00035);
    last=sample;
    stable=still && operated && carried.every(Boolean) && !touch.flat(2).some(Boolean)
      && placed(task,p,r,a,f) ? stable+1 : 0;
    return stable>=20;
  };
}
