import * as T from 'https://cdn.jsdelivr.net/npm/three@0.180.0/build/three.module.js';

function geometry(m, i) {
  const [x, y, z] = m.geom_size.subarray(i*3, i*3+3);
  switch (m.geom_type[i]) {
    case 6: return new T.BoxGeometry(2*x, 2*y, 2*z);
    case 5: return new T.CylinderGeometry(x,x,2*y,32).rotateX(Math.PI/2);
    case 4: return new T.SphereGeometry(1,32,20).scale(x,y,z);
    case 7: {
      const k = m.geom_dataid[i], a = m.mesh_vertadr[k]*3, b = m.mesh_faceadr[k]*3;
      const shape = new T.BufferGeometry();
      shape.setAttribute('position', new T.BufferAttribute(m.mesh_vert.slice(a,a+3*m.mesh_vertnum[k]),3));
      shape.setIndex(Array.from(m.mesh_face.subarray(b,b+3*m.mesh_facenum[k])));
      shape.computeVertexNormals();
      return shape;
    }
    default: throw Error('Unsupported shape');
  }
}

function topCamera(mj, m, d) {
  // Use the calibrated off-axis frustum. The display camera is completely separate.
  const scene = new mj.MjvScene(m, 1000), camera = new mj.MjvCamera();
  camera.type = mj.mjtCamera.mjCAMERA_FIXED.value;
  const index = camera.fixedcamid = m.cam('top').id;
  mj.mjv_updateCamera(m, d, camera, scene);
  const pair = scene.camera, lens = pair.get(0);
  const top = new T.PerspectiveCamera();
  const center = lens.frustum_center, width = lens.frustum_width;
  top.projectionMatrix.makePerspective(center-width, center+width, lens.frustum_top, lens.frustum_bottom, lens.frustum_near, lens.frustum_far);
  top.projectionMatrixInverse.copy(top.projectionMatrix).invert();
  top.position.fromArray(d.cam_xpos, 3*index);
  top.quaternion.setFromRotationMatrix(new T.Matrix4().setFromMatrix3(new T.Matrix3().fromArray(d.cam_xmat,9*index).transpose()));
  lens.delete(); pair.delete(); scene.delete(); camera.delete();
  return top;
}

// Linear RGB lighting from the scene's headlight and overhead light. No
// overlays, ID buffers, privileged segmentation or depth enter the controller.
const rgbShader = new T.ShaderMaterial({
  vertexShader: `
    attribute vec3 albedo;
    varying vec3 rgb;
    void main() {
      vec3 p = (modelViewMatrix * vec4(position,1.)).xyz;
      vec3 n = normalize(normalMatrix*normal);
      vec3 light = normalize((viewMatrix * vec4(0.1,-0.7,2.6,1.)).xyz-p);
      vec3 eye = vec3(0.,0.,1.);
      float h = max(0.,dot(n,eye));
      float l = max(0.,dot(n,light));
      float spec = .1*pow(h,25.) + .08*pow(max(0.,dot(n,normalize(light+eye))),25.);
      rgb = clamp(albedo*(.45+.25*h+.43*l) + .5*spec, 0., 1.);
      gl_Position = projectionMatrix * vec4(p,1.);
    }`,
  fragmentShader: 'varying vec3 rgb; void main(){gl_FragColor=vec4(rgb,1.);}'
});

export function createView(canvas) {
  const renderer = new T.WebGLRenderer({canvas,antialias:true});
  renderer.setPixelRatio(Math.min(2,devicePixelRatio));
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = T.PCFShadowMap;
  const scene = new T.Scene(), user = new T.PerspectiveCamera(41,1,.02,10);
  const sensor = new T.WebGLRenderTarget(1280,960,{samples:4});
  const sun = new T.DirectionalLight(0xfff9ef,2.1);
  sun.position.set(-.3,-.85,2.5);
  sun.target.position.set(.29,-.306,.79);
  sun.castShadow=true;
  Object.assign(sun.shadow.camera,{left:-1,right:1,top:1,bottom:-1,near:.1,far:4});
  sun.shadow.camera.updateProjectionMatrix();
  sun.shadow.mapSize.set(1024,1024);
  sun.shadow.normalBias=.0012;
  scene.add(sun,sun.target,new T.HemisphereLight(0xf5f9ff,0xe3e3ed,1.95));
  const group = new T.Group(), matrix = new T.Matrix3(), rotation = new T.Matrix4();
  scene.add(group);
  let camera, yaw, tilt, radius;
  function home() { yaw=0; tilt=1.09; radius=1.37; orbit(0,0,1); }
  function orbit(dx,dy,zoom) {
    yaw+=dx;
    tilt=T.MathUtils.clamp(tilt+dy,.19,1.564);
    radius=T.MathUtils.clamp(radius*zoom,.32,2.8);
    const r=radius*Math.cos(tilt);
    user.position.set(.23-r*Math.cos(yaw),-.3064+r*Math.sin(yaw),.82+radius*Math.sin(tilt));
    user.up.set(0,0,1); user.lookAt(.23,-.3064,.82); user.updateMatrixWorld();
  }
  home();
  function init(mj, m, d, owners) {
    for (const mesh of group.children) { mesh.geometry.dispose(); mesh.material.dispose(); }
    group.clear();
    camera = topCamera(mj,m,d);
    for (let i=0;i<m.ngeom;i++) {
      const rgba = m.geom_rgba.subarray(i*4,i*4+4);
      if (!rgba[3]) continue;
      const geo=geometry(m,i);
      const attr = new T.Float32BufferAttribute(new Float32Array(geo.attributes.position.count*3),3);
      for(let j=0;j<attr.count;j++) attr.setXYZ(j,...rgba);
      geo.setAttribute('albedo',attr);
      const color = new T.Color().setRGB(rgba[0],rgba[1],rgba[2],T.SRGBColorSpace);
      const mesh = new T.Mesh(geo,new T.MeshStandardMaterial({color,roughness:.75}));
      mesh.userData={i,object:owners.get(m.geom_bodyid[i])};
      mesh.castShadow = m.geom_bodyid[i]!==0;
      mesh.receiveShadow = true;
      group.add(mesh);
    }
  }
  function sync(d) {
    for (const mesh of group.children) {
      const i=mesh.userData.i;
      mesh.position.fromArray(d.geom_xpos,i*3);
      mesh.quaternion.setFromRotationMatrix(rotation.setFromMatrix3(matrix.fromArray(d.geom_xmat,i*9).transpose()));
    }
  }
  function draw() {
    const w=canvas.clientWidth,h=canvas.clientHeight;
    if(!w||!h)return;
    if (canvas.width!==Math.floor(w*renderer.getPixelRatio()) || canvas.height!==Math.floor(h*renderer.getPixelRatio())) {
      user.aspect=w/h;
      user.fov=user.aspect<1.2 ? 50 : 41;
      user.updateProjectionMatrix();
      renderer.setSize(w,h,false);
    }
    renderer.setClearColor(0xe6ecf3);
    renderer.render(scene,user);
  }
  function capture() {
    const pixels = new Uint8Array(1280*960*4);
    renderer.setClearColor(0);
    renderer.setRenderTarget(sensor);
    renderer.shadowMap.enabled=false;
    scene.overrideMaterial=rgbShader;
    renderer.render(scene,camera);
    scene.overrideMaterial=null;
    renderer.shadowMap.enabled=true;
    renderer.readRenderTargetPixels(sensor,0,0,1280,960,pixels);
    renderer.setRenderTarget(null);
    return pixels;
  }
  function ray(event) {
    const r=canvas.getBoundingClientRect(),caster=new T.Raycaster();
    caster.setFromCamera({x:2*(event.clientX-r.left)/r.width-1,y:1-2*(event.clientY-r.top)/r.height},user);
    return caster;
  }
  function pick(e) {
    const hit=ray(e).intersectObjects(group.children,false)[0];
    return hit?.object.userData.object ? {key:hit.object.userData.object,point:hit.point} : null;
  }
  function offset(e,point) {
    const p=ray(e).ray.intersectPlane(new T.Plane(new T.Vector3(0,0,1),-point.z),new T.Vector3());
    return p?.sub(point);
  }
  return {init,draw,capture,orbit,sync,home,pick,offset};
}
