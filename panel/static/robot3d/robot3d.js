/* robot3d.js: the Mecanum arm rover as a reusable three.js (r128) scene. Works offline.
 *
 *   const scene = createRobotScene(canvas, { interactive: false, theme: "light" });
 *   scene.render(); scene.resize(); scene.setTheme("dark"); scene.setView("front");
 *   scene.start(); scene.stop(); scene.dispose();
 *
 * Needs, loaded before this file: three.min.js, RoundedBoxGeometry.js, RoomEnvironment.js,
 * and OrbitControls.js (only for interactive: true). All from ../vendor/three-r128/.
 *
 * interactive: false  background use. Renders only when asked (render/resize/setTheme), with no loop,
 *                     no auto-rotate, pixel ratio 1, 1024 shadow map, robot framed in the lower right.
 * pixelRatio          optional override (the still renders use 1.7).
 * interactive: true   orbit controls, view moves (600 ms ease-out, a jump under reduced motion),
 *                     render loop only between start() and stop().
 *
 * The arm is built in one fixed pose. With a measured arm-calibration.json, setArm() turns its
 * joints to the commanded servo angles (design §12); without one it stays in the built pose.
 * The geometry is the user's model (standalone.html), unchanged; only the floor and the lights differ.
 */
(function () {
"use strict";

const VIEWS = { iso: [40, 26, 38], front: [56, 16, 0], side: [0, 16, 56], back: [-56, 18, 0], top: [0.01, 72, 0.01] };
const TARGET = [0, 11, 0];
const BG_DISTANCE = 1.9;    // background camera sits further out than the iso view: the whole robot stays in frame

// Small seeded random, so every copy of the robot gets the same chips on its boards.
function seeded(seed) {
  return function () {
    seed = (seed + 0x6d2b79f5) | 0;
    let t = Math.imul(seed ^ (seed >>> 15), 1 | seed);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

// ---- arm rig (design §12) ----
// The model is built in one fixed pose. rigArm() moves each arm part into a joint group
// (keeping where it is in the world), so the joints can turn:
//   base (turntable, Y) -> shoulder (pivot P0, Z) -> elbow/upper (P1, Z) -> wrist (P2, roll) -> claw fingers
// Angles come from arm-calibration.json (measured from photos of the real arm). Without it,
// the arm stays in the built pose: never a guessed live arm.
function rigArm(root, RIG, claw, P0, P1, P2) {
  root.updateMatrixWorld(true);
  const kids = root.children.slice();
  const range = (a, b) => kids.slice(RIG[a], RIG[b]);
  const joint = (parent, x, y, z) => {
    const g = new THREE.Group();
    g.position.set(x, y, z);
    parent.add(g);
    g.updateMatrixWorld(true);
    return g;
  };
  const base = joint(root, 5.8, 8.95, 0);
  const shoulder = joint(base, P0[0] - 5.8, P0[1] - 8.95, 0);
  const elbow = joint(shoulder, P1[0] - P0[0], P1[1] - P0[1], 0);
  const wrist = joint(elbow, P2[0] - P1[0], P2[1] - P1[1], 0);
  wrist.rotation.z = claw.rotation.z;            // the claw's built tilt; the roll turns about its length
  wrist.updateMatrixWorld(true);
  const put = (g, objs) => objs.forEach((o) => g.attach(o));
  put(base, [...range("base", "base2"), ...range("base2", "shoulder"),
             ...range("pivots", "pivP1"), ...range("pivD0", "pivD1")]);
  put(shoulder, [...range("shoulder", "elbow"), ...range("pivP1", "pivP2"), ...range("pivD1", "end")]);
  put(elbow, [...range("elbow", "pivots"), ...range("pivP2", "pivD0")]);
  wrist.attach(claw);
  const fingers = (RIG.fingers || []).map((fg) => ({ g: fg, built: fg.rotation.y }));
  return { base, shoulder, elbow, wrist, claw, fingers, builtWristZ: wrist.rotation.z };
}

// Servo degrees -> joint rotations, from the measured calibration.
// cal.joints[name] = {axis, deg_at_model_zero, sign, min, max, absolute?}
//   absolute (upper only): the servo sets the forearm's angle to the ground (parallel linkage),
//   so the shoulder's turn is taken back out.
// cal.claw = {closed_deg, open_deg, closed_rad, open_rad}: finger turn at closed and open.
function poseArm(arm, cal, deg) {
  const D = Math.PI / 180;
  const j = (name) => {
    const c = cal.joints[name];
    const v = Math.min(Math.max(deg[name], c.min), c.max);
    return c.sign * (v - c.deg_at_model_zero) * D;
  };
  arm.base.rotation.y = j("base");
  const sh = j("shoulder");
  arm.shoulder.rotation.z = sh;
  arm.elbow.rotation.z = j("upper") - (cal.joints.upper.absolute ? sh : 0);
  arm.claw.rotation.x = j("wrist");
  const c = cal.claw;
  const f = Math.min(Math.max((deg.claw - c.closed_deg) / (c.open_deg - c.closed_deg), 0), 1);
  const open = c.closed_rad + (c.open_rad - c.closed_rad) * f;
  for (const fg of arm.fingers) fg.g.rotation.y = fg.built + Math.sign(fg.built) * open;
}

// Builds the robot into a new group. Returns { root, mat, arm }.
function buildRobot(rand) {
// ---- the user's model (standalone.html), unchanged except rand() for Math.random() ----
// materials
const P=(c,o={})=>new THREE.MeshPhysicalMaterial(Object.assign({color:c,roughness:.5,metalness:0},o));
const mat={
 acrylic:P(0x0b0b0d,{roughness:.12,clearcoat:1,clearcoatRoughness:.05}),
 clear:P(0x7fbfff,{roughness:.06,transparent:true,opacity:.42,clearcoat:1,side:THREE.DoubleSide,depthWrite:false}),
 clearEdge:new THREE.LineBasicMaterial({color:0x4aa3ff,transparent:true,opacity:.85}),
 yellow:P(0xf6c200,{roughness:.32,clearcoat:.6}),motor:P(0xf3d34a,{roughness:.45,transparent:true,opacity:.96}),
 rubber:P(0x141414,{roughness:.85}),plastic:P(0x1b1b1e,{roughness:.55}),
 steel:P(0xc9cdd2,{metalness:1,roughness:.28}),alu:P(0xaab0b8,{metalness:1,roughness:.4}),brass:P(0xc79a3c,{metalness:1,roughness:.3}),gold:P(0xd8b04a,{metalness:1,roughness:.25}),
 pcbG:P(0x1c6a3a,{roughness:.45,clearcoat:.4}),pcbB:P(0x1a4fae,{roughness:.45,clearcoat:.4}),pcbD:P(0x15181d,{roughness:.45,clearcoat:.4}),
 white:P(0xf2f1ec,{roughness:.6}),printW:P(0xeeeeea,{roughness:.75}),printB:P(0x2f62b8,{roughness:.7}),
 tapeG:P(0x46d65c,{roughness:.7}),red:P(0xb5182a,{roughness:.4}),blueServo:P(0x1f49c9,{roughness:.3,transparent:true,opacity:.9}),
 ribbon:P(0xd98a22,{metalness:.4,roughness:.35,side:THREE.DoubleSide}),gray:P(0x4b4d52,{roughness:.45}),
 lens:P(0x050507,{roughness:.02,metalness:.3,clearcoat:1}),pir:P(0xffffff,{roughness:.35,transmission:.4,transparent:true,opacity:.95}),
 tape:P(0x0d0d0f,{roughness:.2,clearcoat:.8}),velcro:P(0xf4f4f0,{roughness:1}),mesh:P(0x2a2a2a,{roughness:.9})
};
const root=new THREE.Group();
function add(geo,m,x=0,y=0,z=0,p=root){const o=new THREE.Mesh(geo,m);o.position.set(x,y,z);o.castShadow=true;o.receiveShadow=true;p.add(o);return o}
const box=(w,h,d,m,x,y,z,p)=>add(new THREE.BoxGeometry(w,h,d),m,x,y,z,p);
const rb=(w,h,d,r,m,x,y,z,p)=>add(new THREE.RoundedBoxGeometry(w,h,d,3,Math.min(r,w/2-.001,h/2-.001,d/2-.001)),m,x,y,z,p);
const cyl=(r1,r2,h,m,x,y,z,p,s=24)=>add(new THREE.CylinderGeometry(r1,r2,h,s),m,x,y,z,p);
function tube(pts,r,m,p=root){const c=new THREE.CatmullRomCurve3(pts.map(a=>new THREE.Vector3(...a)));return add(new THREE.TubeGeometry(c,Math.max(48,pts.length*20),r,8,false),m,0,0,0,p)}
function rrShape(w,d,r){const s=new THREE.Shape(),x=-w/2,y=-d/2;s.moveTo(x+r,y);s.lineTo(x+w-r,y);s.quadraticCurveTo(x+w,y,x+w,y+r);s.lineTo(x+w,y+d-r);s.quadraticCurveTo(x+w,y+d,x+w-r,y+d);s.lineTo(x+r,y+d);s.quadraticCurveTo(x,y+d,x,y+d-r);s.lineTo(x,y+r);s.quadraticCurveTo(x,y,x+r,y);return s}
function hole(s,x,y,r){const h=new THREE.Path();h.absarc(x,y,r,0,Math.PI*2,true);s.holes.push(h)}
// flat plate lying horizontally, centred at (x,y,z)
function plate(w,d,t,m,x,y,z,holes=[],r=.8){
 const s=rrShape(w,d,r);holes.forEach(h=>hole(s,...h));
 const geo=new THREE.ExtrudeGeometry(s,{depth:t,bevelEnabled:true,bevelThickness:.04,bevelSize:.04,bevelSegments:2,curveSegments:10});
 geo.rotateX(-Math.PI/2);geo.center();const o=add(geo,m,x,y,z);
 if(m===mat.clear){const e=new THREE.LineSegments(new THREE.EdgesGeometry(geo,30),mat.clearEdge);e.position.copy(o.position);root.add(e)}
 return o;
}
// pin header: n pins along axis 'z' or 'x'
const dummy=new THREE.Object3D();
function header(n,x,y,z,along='x',p=root,rows=1){
 const L=n*.254;const b=along==='x'?box(L,.25,.254*rows,mat.plastic,x,y,z,p):box(.254*rows,.25,L,mat.plastic,x,y,z,p);
 const im=new THREE.InstancedMesh(new THREE.BoxGeometry(.06,.6,.06),mat.gold,n*rows);let k=0;
 for(let i=0;i<n;i++)for(let j=0;j<rows;j++){const a=-L/2+.127+i*.254,c=(j-(rows-1)/2)*.254;dummy.position.set(along==='x'?x+a:x+c,y+.3,along==='x'?z+c:z+a);dummy.updateMatrix();im.setMatrixAt(k++,dummy.matrix)}
 im.castShadow=true;p.add(im);return b;
}
function chips(board,w,d,y,n,p=root){for(let i=0;i<n;i++)box(.3+rand()*.9,.12,.3+rand()*.7,rand()<.7?mat.plastic:mat.steel,board.position.x+(rand()-.5)*(w-1.2),y,board.position.z+(rand()-.5)*(d-1.2),p)}

// ---------- mecanum wheels ----------
function flowerShape(R0,amp,lobes){const s=new THREE.Shape();const N=lobes*16;for(let i=0;i<=N;i++){const a=i/N*Math.PI*2;const r=R0+amp*Math.pow(Math.max(0,Math.cos(lobes*a)),.6);const px=Math.cos(a)*r,py=Math.sin(a)*r;i?s.lineTo(px,py):s.moveTo(px,py)}hole(s,0,0,1.55);return s}
const flowerGeo=new THREE.ExtrudeGeometry(flowerShape(2.25,.75,9),{depth:.42,bevelEnabled:true,bevelThickness:.1,bevelSize:.1,bevelSegments:3,curveSegments:4});flowerGeo.center();
const rollerGeo=new THREE.LatheGeometry([[0,-1.6],[.38,-1.6],[.5,-1.3],[.6,-.7],[.64,0],[.6,.7],[.5,1.3],[.38,1.6],[0,1.6]].map(a=>new THREE.Vector2(...a)),18);
const wheels=[];
function wheel(x,z,hand){
 const w=new THREE.Group();w.position.set(x,3.3,z);root.add(w);const sp=new THREE.Group();w.add(sp);
 const out=Math.sign(z);
 for(const dz of[-1.05,1.05])add(flowerGeo,mat.yellow,0,0,dz,sp);
 const drum=cyl(1.75,1.75,2.1,mat.yellow,0,0,0,sp,32);drum.rotation.x=Math.PI/2;
 const rim=cyl(1.6,1.6,.5,mat.plastic,0,0,out*1.2,sp,32);rim.rotation.x=Math.PI/2;
 for(let k=0;k<7;k++){const s=box(.18,1.45,.3,mat.acrylic,0,0,out*1.45,sp);s.rotation.z=k*Math.PI*2/7;s.position.x=Math.cos(k*Math.PI*2/7+Math.PI/2)*.72;s.position.y=Math.sin(k*Math.PI*2/7+Math.PI/2)*.72}
 const hubc=cyl(.5,.5,.6,mat.plastic,0,0,out*1.35,sp,20);hubc.rotation.x=Math.PI/2;
 const scr=cyl(.18,.18,.7,mat.steel,0,0,out*1.4,sp,12);scr.rotation.x=Math.PI/2;
 for(let i=0;i<9;i++){const a=new THREE.Group();a.rotation.z=i/9*Math.PI*2+Math.PI/9;sp.add(a);const r=add(rollerGeo,mat.rubber,2.6,0,0,a);r.rotation.x=hand*Math.PI/4}
 wheels.push(sp);
}
[[6.6,7.6,1],[-6.6,7.6,-1],[6.6,-7.6,-1],[-6.6,-7.6,1]].forEach(a=>wheel(...a));

// ---------- TT gear motors + white printed spacer ----------
for(const s of[1,-1]){
 for(const d of[1,-1]){
  const gx=d*3.75;
  rb(3.8,2.2,1.9,.15,mat.motor,gx,3.3,s*5.05);
  box(.4,.5,.3,mat.motor,gx+d*.8,4.55,s*5.05);
  const can=cyl(.98,.98,1.2,mat.steel,d*1.25,3.3,s*5.05,root,24);can.rotation.z=Math.PI/2;
  const cap=cyl(.98,.98,.35,mat.plastic,d*.55,3.3,s*5.05,root,24);cap.rotation.z=Math.PI/2;
  box(1.25,2.3,.15,mat.white,d*1.25,3.3,s*6.05);box(1.25,2.3,.15,mat.white,d*1.25,3.3,s*4.05);
  const ax=cyl(.28,.28,1.4,mat.white,d*6.6,3.3,s*6.4,root,12);ax.rotation.x=Math.PI/2;
  box(2.2,.35,2.2,mat.alu,gx,4.33,s*5.05);
 }
 rb(1.1,1.6,1.7,.2,mat.printW,0,3.3,s*5.05);
 const rod=cyl(.35,.35,1.6,mat.printW,0,3.3,s*5.05,root,16);rod.rotation.z=Math.PI/2;
}

// ---------- chassis plates ----------
const slots=[];for(let i=-3;i<=3;i++)slots.push([i*2.4,-4.2,.25],[i*2.4,4.2,.25]);
// plate from an (x,z) outline with rounded corners, symmetric about z=0
function polyPlate(half,r,t,m,y,holes=[]){
 const pts=half.concat(half.slice().reverse().map(([x,z])=>[x,-z]));
 const s=new THREE.Shape();const n=pts.length;
 for(let k=0;k<n;k++){const [px,pz]=pts[k],[ax,az]=pts[(k-1+n)%n],[bx,bz]=pts[(k+1)%n];
  const la=Math.hypot(ax-px,az-pz),lb=Math.hypot(bx-px,bz-pz),rr=Math.min(r,la/2,lb/2);
  const p1=[px+(ax-px)/la*rr,pz+(az-pz)/la*rr],p2=[px+(bx-px)/lb*rr,pz+(bz-pz)/lb*rr];
  k?s.lineTo(p1[0],-p1[1]):s.moveTo(p1[0],-p1[1]);s.quadraticCurveTo(px,-pz,p2[0],-p2[1])}
 s.closePath();holes.forEach(h=>hole(s,h[0],-h[1],h[2]));
 const geo=new THREE.ExtrudeGeometry(s,{depth:t,bevelEnabled:true,bevelThickness:.04,bevelSize:.04,bevelSegments:2,curveSegments:8});
 geo.rotateX(-Math.PI/2);geo.translate(0,-t/2,0);return add(geo,m,0,y,0);
}
// lower plate: wide body between the wheels, narrow nose carrying the ultrasonic box
polyPlate([[-10.2,5.6],[-3.4,5.6],[-2.9,4.1],[2.9,4.1],[3.4,5.6],[8.2,5.6],[9.4,4],[11.5,4]],.7,.3,mat.acrylic,4.7,slots.filter(h=>Math.abs(h[0])>3.4||Math.abs(h[1])<4));
// upper deck: squared rear, side waist between the wheels, chamfered nose around the arm turntable
polyPlate([[-11.4,6.4],[-4.2,6.4],[-3.4,5.3],[3.4,5.3],[4.2,6.4],[7,6.4],[9.6,4.6],[11.6,4.6]],.9,.3,mat.acrylic,8.15,[[-9,5.4,.25],[-9,-5.4,.25],[2,4.6,.25],[-2,-4.6,.25],[9.8,0,.3],[7,3.5,.25],[7,-3.5,.25]]);
// hex brass standoffs
for(const [x,z] of[[-9.4,5],[-9.4,-5],[-1,3.6],[-1,-3.6],[9.4,3.4],[9.4,-3.4]])cyl(.28,.28,3.15,mat.brass,x,6.42,z,root,6);
// screws on top deck
for(const [x,z] of[[-9.4,5],[-9.4,-5],[-1,3.6],[-1,-3.6],[9.4,3.4],[9.4,-3.4]])cyl(.32,.32,.15,mat.steel,x,8.37,z,root,12);

// front sensor box (centred)
rb(.35,3.3,7.4,.15,mat.acrylic,11.25,6.4,0);
rb(.2,2.3,5.6,.1,mat.pcbD,11.48,6.4,0);
for(const z of[-1.45,1.45]){
 const t=cyl(1,1,1.2,mat.steel,12.05,6.3,z,root,32);t.rotation.z=Math.PI/2;
 const m=cyl(.82,.82,1.22,mat.mesh,12.07,6.3,z,root,32);m.rotation.z=Math.PI/2;
}
box(.1,.25,.8,mat.white,11.6,7.4,0);
box(2.5,3.2,.3,mat.acrylic,10,6.4,-3.8);box(2.5,3.2,.3,mat.acrylic,10,6.4,3.8);
// flexible neon LED strip laid flat in loops on the underside
function neonLoop(cx,len,wid,yy,col,r,closed=true){const pts=[];const N=64;for(let k=0;k<N;k++){const a=k/N*Math.PI*2;const sx=Math.cos(a),sz=Math.sin(a);pts.push(new THREE.Vector3(cx+Math.sign(sx)*Math.pow(Math.abs(sx),.35)*len/2,0,Math.sign(sz)*Math.pow(Math.abs(sz),.35)*wid/2))}
 const c=new THREE.CatmullRomCurve3(pts,closed);const m=add(new THREE.TubeGeometry(c,160,r,10,closed),col,0,yy,0);m.scale.y=.4;m.castShadow=false;return m}
const neonG=P(0x1f9a56,{roughness:.35,clearcoat:.5,emissive:0x0b3d22,emissiveIntensity:.4}),neonW=P(0xf4f4ef,{roughness:.4});
neonLoop(0,17,6.8,4.32,neonG,.42);neonLoop(0,17,6.8,4.18,neonW,.36);
neonLoop(.6,13.5,4.6,4.32,neonG,.4);neonLoop(.6,13.5,4.6,4.18,neonW,.34);
const inner=new THREE.CatmullRomCurve3([[5.5,0,-1.2],[3,0,-1.8],[-1,0,-1.9],[-4,0,-1],[-4.2,0,.6],[-1.5,0,1.4],[2,0,1.6],[4,0,1.2]].map(a=>new THREE.Vector3(...a)));
const im2=add(new THREE.TubeGeometry(inner,90,.38,10,false),neonG,0,4.32,0);im2.scale.y=.4;
// ---------- 8-cell rechargeable pack (bottom) + buck module ----------
for(let r=0;r<2;r++)for(let c=0;c<4;c++){const b=cyl(.72,.72,5,mat.tape,-2.68+c*1.45,5.6+r*1.45,0,root,24);b.rotation.x=Math.PI/2;
 const e=cyl(.5,.5,5.06,mat.steel,-2.68+c*1.45,5.6+r*1.45,0,root,16);e.rotation.x=Math.PI/2}
rb(6.2,3.15,.8,.3,mat.tapeG,-.5,6.33,1.6);
rb(6.2,3.15,.8,.3,mat.tapeG,-.5,6.33,-1.6);
// MOSFET switch signal wires up to the ESP32
[0x2050d0,0x1f9a56].forEach((c,j)=>tube([[-3.6,7.1,5.5+j*.1],[-3.2,7.7,6.7],[-2.5,9.2,6.3],[-1.8,11,3],[-1.4,11.5,1.2+j*.15]],.05,P(c,{roughness:.45})));
const buck=rb(2.2,.2,3.6,.08,mat.pcbB,-3.6,6.4,5.6);buck.rotation.x=-1.1;
const term=rb(.9,.8,1.2,.08,mat.blueServo,-3.6,6.9,5.4);term.rotation.x=-1.1;

// ---------- ESP32 controller stack ----------
for(const x of[-2,3.4])for(const z of[-2.5,2.7])cyl(.2,.2,2.4,mat.brass,x,9.5,z,root,6);
const ctrl=plate(6.8,6,.16,mat.pcbD,.7,9.6,.1,[],.3);
box(1,.35,.8,mat.steel,.2,9.85,-3.1);                       // USB-C (left side)
const bj=cyl(.45,.45,1.4,mat.plastic,2.6,10,-3,root,16);bj.rotation.x=Math.PI/2;
chips(ctrl,6.8,6,9.75,8);
const exp=plate(6.4,5.8,.16,mat.pcbB,.7,11.1,.1,[],.3);
header(16,.7,11.25,-2.2,'x',root,2);header(16,.7,11.25,2.3,'x',root,2);
header(10,-1.6,11.25,.1,'z',root,3);
for(let i=0;i<5;i++)rb(.9,.7,.6,.08,mat.white,-.9+i*1.1,11.55,1.3);
for(let i=0;i<4;i++)box(.3,.35,.25,mat.blueServo,2.6,11.4,-1+i*.5);
box(.6,.35,.6,mat.blueServo,3.2,11.4,1.6);
// white USB cable: ESP32 USB-C -> Pi USB (left side)

tube([[.2,9.85,-3.6],[.1,9.6,-5.3],[-4,9.3,-6.8],[-10,10.4,-6.8],[-12.3,12.4,-5],[-12.4,13.5,-1],[-11.7,13.55,0]],.14,mat.white);rb(.9,.6,1,.12,mat.white,-11.35,13.55,0);

// ---------- rear stack ----------
// 2x18650 battery box (closed lid, cells run across the chassis)
rb(4.6,2,7.8,.3,mat.plastic,-7,9.3,-.4);
box(4.64,.05,7.84,P(0x000000),-7,9.85,-.4);
for(let k=0;k<3;k++)box(.12,.03,1.6,P(0x2a2a2e),-7.9+k*.3,10.31,-3.2);
rb(.8,.45,.25,.08,mat.plastic,-6.2,9.5,-4.35);box(.25,.25,.12,mat.white,-6.2,9.5,-4.5);
rb(.5,.5,.5,.1,mat.plastic,-8.2,9,-4.4);
tube([[-8.2,9,-4.6],[-6,9.1,-5.3],[-1,9.6,-5.3],[2.6,10,-4.7],[2.6,10,-3.9]],.11,mat.plastic);rb(.5,.5,.9,.12,mat.plastic,2.6,10,-4);
// step-down converter with master switch (rear, deck level)
rb(.2,2.6,3.4,.1,mat.pcbD,-11.35,9.85,-1.6);
rb(.6,.9,1.3,.08,mat.plastic,-11.7,10.4,-.6);const lev=cyl(.1,.06,.9,mat.steel,-12.15,10.6,-.6,root,10);lev.rotation.z=1.1;
rb(.5,1,1,.1,mat.gray,-11.65,9.3,-2.4);
// USB-C on its left edge -> Pi 5 USB-C
rb(.32,.34,.8,.1,mat.steel,-11.45,10.6,-3.45);rb(.5,.5,1.1,.15,mat.plastic,-11.45,10.6,-4.3);
tube([[-11.45,10.6,-4.8],[-11.3,10.8,-5.8],[-10.3,11.4,-6.9],[-8.5,12.3,-6.9],[-8.5,13,-4.4],[-8.5,12.95,-3.2]],.13,mat.plastic);
// USB-A out -> white cable -> MOSFET switch -> LED strip underneath
rb(.4,.5,1,.08,mat.steel,-11.55,9.2,-.9);rb(.9,.6,1.1,.15,mat.white,-12.1,9.2,-.9);
tube([[-12.5,9.2,-.9],[-12.9,8,1],[-11.5,6.8,5],[-7,6.5,6.3],[-4.3,6.6,5.9]],.12,mat.white);
tube([[-2.9,6.3,5.9],[-1.5,5.6,6.4],[-1,4.7,5.9],[-1.5,4.3,4.2],[-1.8,4.3,3.4]],.12,mat.white);
// bottom 8-cell pack -> step-down converter (direct, uninterrupted)
[0xc0261f,0x111111].forEach((c,j)=>tube([[-3.45,6.2,-1+j*.3],[-6,6.6,-1.4+j*.2],[-10,7,-1.8],[-12.2,7.6,-1.9+j*.25],[-11.6,8.8,-1.8+j*.25]],.08,P(c,{roughness:.4})));

// metal posts between clear plates
for(const x of[-11,-1.2])for(const z of[-5.7,5.7]){cyl(.22,.22,3.7,mat.alu,x,10.15,z,root,6);cyl(.22,.22,3.9,mat.alu,x,14,z,root,6)}
const notch=[];for(let i=0;i<9;i++){notch.push([-5+i*1.25,-5.8,.28],[-5+i*1.25,5.8,.28])}
plate(11.6,12.6,.3,mat.clear,-6.1,12,0,notch,1.6);
// Raspberry Pi 5
const pi=plate(8.5,5.6,.16,mat.pcbG,-6.4,12.75,0,[],.35);
rb(2.1,1.5,1.4,.08,mat.steel,-10,13.55,-1.7);rb(2.1,1.5,1.3,.08,mat.steel,-10,13.55,0);rb(2.1,1.5,1.3,.08,mat.steel,-10,13.55,1.6);
rb(1.4,.5,1.4,.05,mat.alu,-6,13,-.4);                       // SoC heatsink
for(let i=0;i<5;i++)box(1.4,.5,.08,mat.alu,-6,13.3,-.9+i*.25);
header(20,-6,12.95,2.4,'x',root,2);
rb(1,.4,.7,.1,mat.steel,-8.5,12.98,-2.75);
chips(pi,8.5,5.6,12.88,7);
// AI HAT on top
const hat=plate(6.6,5.6,.16,mat.pcbG,-5.6,14.3,0,[],.35);
box(5.2,1.4,.5,mat.plastic,-5.6,13.6,2.4);
rb(2.4,.4,2.4,.1,mat.plastic,-5,14.6,.6);for(let i=0;i<6;i++)box(2.3,.35,.1,mat.alu,-5,14.95,-.4+i*.4);
chips(hat,6.6,5.6,14.43,5);
plate(11.6,12.6,.3,mat.clear,-6.1,16,0,notch,1.6);
// blue printed side bracket holding a board
rb(1.4,2.8,1,.15,mat.printB,-3.3,13.4,6.4);rb(.9,.5,2.6,.1,mat.printB,-3.3,14.2,7.4);
rb(2.4,.14,3,.06,mat.white,-3.3,14.6,8.1);box(.6,.1,.6,mat.plastic,-3.3,14.7,7.8);rb(.7,.4,.6,.05,mat.white,-3.3,14.8,9.3);

// ---------- top deck: white phone stand holding the webcam, Pi camera, PIR ----------
const standM=P(0xf4f3ef,{roughness:.5,clearcoat:.3});
rb(5.2,.3,4.4,.2,standM,-3.6,16.3,.2);                          // flat base
rb(.7,.7,3.8,.25,standM,-1.4,16.75,.2);                          // front lip
const hinge=cyl(.32,.32,3.8,standM,-3.3,16.65,.2,root,20);hinge.rotation.x=Math.PI/2;
const up=rb(.35,5.6,3.4,.12,standM,-3.6,19.3,.2);up.rotation.z=.12;  // upright plate, leaning back
const kick=rb(.3,3,3,.1,standM,-4.9,17.7,.2);kick.rotation.z=-.55;   // rear kickstand
// webcam's own fold-out clip gripping the top of the stand
const clipM=P(0x18191b,{roughness:.55,envMapIntensity:.3});
rb(1.7,.55,2.4,.2,clipM,-3.95,22.25,.2);
const fl=rb(.25,2.3,2.2,.1,clipM,-3.05,21.05,.2);fl.rotation.z=.12;
const bl=rb(.25,1.9,2.2,.1,clipM,-4.75,21.25,.2);bl.rotation.z=.12;
for(const z of[-.6,1])cyl(.08,.08,.1,mat.plastic,-2.9,20.6,z,root,8).rotation.z=Math.PI/2;
const wc=new THREE.Group();wc.position.set(-3.6,23.9,.2);wc.rotation.z=-.04;root.add(wc);
// Logitech Brio 100 style: rounded graphite body, glossy black face, sliding privacy shutter
// Logitech Brio 100: graphite pill-shaped body with a domed back, flat front,
// dark rounded lens window on one side and a privacy-shutter strap with a round disc on the other
const brioB=P(0x3d3e42,{roughness:.62,envMapIntensity:.3}),brioF=P(0x0a0a0c,{roughness:.12,clearcoat:1,envMapIntensity:.5}),brioS=P(0x2a2b2f,{roughness:.55,envMapIntensity:.3});
function stadium(w,h){const s=new THREE.Shape(),r=h/2,a=w/2-r;s.moveTo(-a,-r);s.lineTo(a,-r);s.absarc(a,0,r,-Math.PI/2,Math.PI/2,false);s.lineTo(-a,r);s.absarc(-a,0,r,Math.PI/2,Math.PI*1.5,false);return s}
const bodyG=new THREE.ExtrudeGeometry(stadium(7.6,2),{depth:.7,bevelEnabled:true,bevelThickness:.75,bevelSize:.55,bevelSegments:8,curveSegments:28});
bodyG.center();bodyG.rotateY(Math.PI/2);const bodyM=add(bodyG,brioB,-.05,0,0,wc);bodyM.scale.set(1,1,1);
// flat front face
const faceG=new THREE.ExtrudeGeometry(stadium(8,2.45),{depth:.05,bevelEnabled:false,curveSegments:28});faceG.center();faceG.rotateY(Math.PI/2);add(faceG,brioB,1.08,0,0,wc);
// dark lens window (viewer-left)
const winG=new THREE.ExtrudeGeometry(rrShape(4.7,2,.95),{depth:.05,bevelEnabled:false,curveSegments:16});winG.center();winG.rotateY(Math.PI/2);add(winG,brioF,1.12,0,1.15,wc);
const lr=cyl(.68,.68,.1,P(0x16171a,{roughness:.3}),1.15,0,2.35,wc,32);lr.rotation.z=Math.PI/2;
const lg=cyl(.5,.5,.14,mat.lens,1.18,0,2.35,wc,32);lg.rotation.z=Math.PI/2;
const le=cyl(.2,.2,.16,P(0x24355e,{roughness:.02,metalness:.5,clearcoat:1}),1.2,0,2.35,wc,24);le.rotation.z=Math.PI/2;
const arc=add(new THREE.TorusGeometry(.92,.05,6,20,1.3),P(0xffffff,{emissive:0xffffff,emissiveIntensity:.5}),1.15,0,2.35,wc);arc.rotation.y=Math.PI/2;arc.rotation.z=Math.PI-.65;
for(let k=0;k<12;k++)cyl(.045,.045,.12,P(0x3a3b40),1.15,-.25+(k%3)*.25,.15+Math.floor(k/3)*.22,wc,6).rotation.z=Math.PI/2;
// privacy shutter strap over the top (viewer-right), ending in a round disc on the front
const strapG=new THREE.TorusGeometry(1.25,.09,8,28,Math.PI);const strap=add(strapG,brioS,0,.25,-2.45,wc);strap.scale.set(.95,1.15,6);
rb(.16,1.3,1.1,.06,brioS,1.14,.55,-2.45,wc);rb(.16,1.3,1.1,.06,brioS,-1.12,.55,-2.45,wc);
const disc=cyl(.92,.92,.14,brioS,1.17,-.1,-2.45,wc,40);disc.rotation.z=Math.PI/2;
const db=cyl(.94,.94,.04,P(0x1f2023,{roughness:.4}),1.11,-.1,-2.45,wc,40);db.rotation.z=Math.PI/2;
// cable exits the back
const cg=cyl(.22,.26,.6,P(0x1d1e21),-1.25,-.2,-1.8,wc,14);cg.rotation.z=Math.PI/2;
tube([[-5.1,23.7,-1.6],[-6.5,24.2,-4],[-10,21,-6.8],[-12.4,16.5,-6.6],[-12.6,13.9,-3],[-11.7,13.55,-1.7],[-11.05,13.55,-1.7]],.15,P(0x1d1e21,{roughness:.5}));
rb(.9,.6,1,.1,P(0x1d1e21),-11.3,13.55,-1.7);
// Pi camera on white printed mount
rb(1,2.4,2.4,.15,mat.printW,-11.2,17.3,-2.5);
rb(.12,2.4,2.4,.08,mat.pcbG,-11.75,18.2,-2.5);
rb(.4,.8,.8,.08,mat.plastic,-11.95,18.4,-2.5);const pl=cyl(.24,.24,.2,mat.lens,-12.2,18.4,-2.5,root,16);pl.rotation.z=Math.PI/2;
for(const [y,z] of[[17.2,-3.5],[17.2,-1.5],[19.2,-3.5],[19.2,-1.5]])cyl(.14,.14,.1,mat.gold,-11.82,y,z,root,10).rotation.z=Math.PI/2;
const rib=new THREE.CatmullRomCurve3([[-11.8,17,-2.5],[-12.1,15.5,-2.5],[-11.9,14.2,-2.5],[-10.4,13.6,-2.5],[-9,13.1,-2.5]].map(a=>new THREE.Vector3(...a)));
const ribGeo=new THREE.ExtrudeGeometry(rrShape(.03,1.5,.01),{steps:60,bevelEnabled:false,extrudePath:rib});add(ribGeo,mat.ribbon);
// PIR sensor on blue printed mount
rb(1.1,2.4,1.5,.2,mat.printB,-10.9,17.3,2.6);
const pirG=new THREE.Group();pirG.position.set(-11.6,18.9,2.6);root.add(pirG);
rb(.14,2.6,2.6,.08,mat.pcbG,0,0,0,pirG);
rb(.3,2.3,2.3,.12,P(0xf7f7f3,{roughness:.4}),-.2,0,0,pirG);
const dome=add(new THREE.SphereGeometry(1.05,12,7,0,Math.PI*2,0,Math.PI/2),P(0xfbfbf8,{roughness:.25,transmission:.35,transparent:true,opacity:.96,flatShading:true}),-.35,0,0,pirG);dome.rotation.z=Math.PI/2;dome.scale.set(.85,1,1);
for(const z of[-.6,.6])cyl(.22,.22,.25,P(0xe9a90c),.18,-.85,z,pirG,12).rotation.z=Math.PI/2;
for(const [y,z] of[[-1.1,-1.1],[-1.1,1.1],[1.1,-1.1],[1.1,1.1]])cyl(.1,.1,.18,mat.steel,-.05,y,z,pirG,8).rotation.z=Math.PI/2;

// IMU cable: short run to the Pi's GPIO header (same side)
[0x161616,0xc2201f,0xf0dc3a,0xffffff].forEach((c,i)=>tube([[-3.3,14.85,9.3],[-3.1+i*.12,15.2,7.2],[-2.6+i*.12,14.95,4.6],[-2.8+i*.12,13.95,2.6]],.07,P(c,{roughness:.45})));
rb(.7,.5,1,.06,mat.plastic,-2.65,13.9,2.4);

// ---------- robotic arm (reaching forward pose) ----------
const AZ=0;
const tt=cyl(3.1,3.1,.4,mat.acrylic,5.8,8.55,AZ,root,48);
const RIG={};const mark=n=>{RIG[n]=root.children.length};mark('base');
cyl(2.4,2.4,.35,mat.acrylic,5.8,8.95,AZ,root,48);
for(let k=0;k<6;k++)cyl(.15,.15,.1,mat.steel,5.8+Math.cos(k)*2.6,8.78,AZ+Math.sin(k)*2.6,root,8);
function linkPlate(a,b,w,z,holesN=3){
 const dx=b[0]-a[0],dy=b[1]-a[1],L=Math.hypot(dx,dy);
 const s=new THREE.Shape();s.moveTo(0,-w/2);s.lineTo(L,-w/2);s.absarc(L,0,w/2,-Math.PI/2,Math.PI/2,false);s.lineTo(0,w/2);s.absarc(0,0,w/2,Math.PI/2,Math.PI*1.5,false);
 for(let i=0;i<holesN;i++)hole(s,L*(i+1)/(holesN+1),0,w*.12);hole(s,0,0,w*.14);hole(s,L,0,w*.14);
 const geo=new THREE.ExtrudeGeometry(s,{depth:.3,bevelEnabled:true,bevelThickness:.03,bevelSize:.03,bevelSegments:1,curveSegments:16});
 const o=add(geo,mat.acrylic,a[0],a[1],z-.15);o.rotation.z=Math.atan2(dy,dx);return o;
}
const servoM=P(0x0d0d0f,{roughness:.3,clearcoat:.8,envMapIntensity:.4});const stickerM=P(0xd8406a,{roughness:.45,envMapIntensity:.4});
// MG90S servo: label faces +-z, horn sits against the arm plate
function servo(x,y,z,rz=0,side=1){const g=new THREE.Group();g.position.set(x,y,z);g.rotation.z=rz;root.add(g);
 rb(2.3,2.8,1.2,.12,servoM,0,0,0,g);for(const zz of[-.615,.615]){box(2,1.9,.03,stickerM,0,-.25,zz,g);box(.3,1.3,.04,mat.plastic,-.5,-.25,zz,g)}
 rb(3.3,.18,1.2,.05,servoM,0,.85,0,g);for(const xx of[-1.4,1.4])cyl(.12,.12,.4,mat.steel,xx,1,0,g,8);
 const hub=cyl(.6,.6,.25,mat.plastic,-.5,0,-side*.72,g,24);hub.rotation.x=Math.PI/2;
 const sc=cyl(.18,.18,.3,mat.steel,-.5,0,-side*.8,g,10);sc.rotation.x=Math.PI/2;
 [0xd2691e,0xc0261f,0x5a3a22].forEach((c,k)=>tube([[1.15,-.9+k*.12,0],[1.6,-1.4+k*.12,0],[1.9,-2.2,0]],.05,P(c),g));return g}
function rung(a,b,t,z1,z2,w=.9){const x=a[0]+(b[0]-a[0])*t,y=a[1]+(b[1]-a[1])*t;const r=box(.32,w,z2-z1,mat.acrylic,x,y,(z1+z2)/2);r.rotation.z=Math.atan2(b[1]-a[1],b[0]-a[0])+Math.PI/2}
// curved "banana" link like the kit's acrylic arm plates; bulge = sideways offset at mid-length
function qpt(a,b,bulge,t){const dx=b[0]-a[0],dy=b[1]-a[1],Ln=Math.hypot(dx,dy),nx=-dy/Ln,ny=dx/Ln;const cx=(a[0]+b[0])/2+nx*bulge*2,cy=(a[1]+b[1])/2+ny*bulge*2;const u=1-t;return[u*u*a[0]+2*u*t*cx+t*t*b[0],u*u*a[1]+2*u*t*cy+t*t*b[1]]}
function curvedLink(a,b,bulge,w,z,hn=2){
 const N=28,C=[];for(let i=0;i<=N;i++)C.push(qpt(a,b,bulge,i/N));
 const nrm=i=>{const p0=C[Math.max(0,i-1)],p1=C[Math.min(N,i+1)];const dx=p1[0]-p0[0],dy=p1[1]-p0[1],l=Math.hypot(dx,dy);return[-dy/l,dx/l]};
 const s=new THREE.Shape();
 C.forEach((p,i)=>{const n=nrm(i);const x=p[0]+n[0]*w/2,y=p[1]+n[1]*w/2;i?s.lineTo(x,y):s.moveTo(x,y)});
 const nb=nrm(N),ab=Math.atan2(nb[1],nb[0]);s.absarc(C[N][0],C[N][1],w/2,ab,ab-Math.PI,true);
 for(let i=N;i>=0;i--){const n=nrm(i);s.lineTo(C[i][0]-n[0]*w/2,C[i][1]-n[1]*w/2)}
 const na=nrm(0),aa=Math.atan2(na[1],na[0]);s.absarc(C[0][0],C[0][1],w/2,aa+Math.PI,aa,true);
 hole(s,a[0],a[1],w*.14);hole(s,b[0],b[1],w*.14);for(let i=1;i<=hn;i++){const q=qpt(a,b,bulge,i/(hn+1));hole(s,q[0],q[1],w*.1)}
 const geo=new THREE.ExtrudeGeometry(s,{depth:.3,bevelEnabled:true,bevelThickness:.03,bevelSize:.03,bevelSegments:1,curveSegments:16});
 return add(geo,mat.acrylic,0,0,z-.15);
}
function rungC(a,b,bulge,t,z1,z2,w=.9){const q=qpt(a,b,bulge,t),q2=qpt(a,b,bulge,t+.01);const r=box(.32,w,z2-z1,mat.acrylic,q[0],q[1],(z1+z2)/2);r.rotation.z=Math.atan2(q2[1]-q[1],q2[0]-q[0])+Math.PI/2}
function pivot(p,z1,z2){const L=z2-z1;const b=cyl(.22,.22,L,mat.steel,p[0],p[1],(z1+z2)/2,root,12);b.rotation.x=Math.PI/2;
 for(const z of[z1,z2]){const n=cyl(.42,.42,.3,mat.steel,p[0],p[1],z,root,6);n.rotation.x=Math.PI/2}}
const P0=[5.8,11.4],P1=[4,20],P2=[10.6,18.2];
// shoulder uprights (two plates with a cross brace)
mark('base2');for(const z of[AZ-1.5,AZ+1.5])linkPlate([5.8,9.1],[5.8,12.5],2,z,1);
rung([5.8,9.1],[5.8,12.5],.25,AZ-1.35,AZ+1.35,1.1);
servo(6.3,11.2,AZ+2.25,0,1);
// upper arm: parallel plates + rungs + rear drive link
mark('shoulder');
for(const z of[AZ-1.15,AZ+1.15])curvedLink(P0,P1,-.35,2.1,z);
for(const t of[.38,.72])rungC(P0,P1,-.35,t,AZ-1,AZ+1);
curvedLink([7.2,10.9],[5.7,18.7],-.2,1.1,AZ-1.75,1);
servo(4.5,19.8,AZ-2.05,.25,-1);
// forearm
mark('elbow');
for(const z of[AZ-.95,AZ+.95])curvedLink(P1,P2,.2,2,z);
rungC(P1,P2,.2,.5,AZ-.8,AZ+.8,.8);
for(const z of[AZ-1.32,AZ+1.32]){const d=cyl(1.15,1.15,.12,mat.acrylic,P1[0],P1[1],z,root,32);d.rotation.x=Math.PI/2}
servo(10.1,18.6,AZ+1.85,-.3,1);
mark('pivots');pivot(P0,AZ-1.8,AZ+1.8);mark('pivP1');pivot(P1,AZ-1.5,AZ+1.5);mark('pivP2');pivot(P2,AZ-1.3,AZ+1.3);mark('pivD0');pivot([7.2,10.9],AZ-2,AZ-1.4);mark('pivD1');pivot([5.7,18.7],AZ-2,AZ-1.4);mark('end');
// claw
const claw=new THREE.Group();claw.position.set(P2[0],P2[1],AZ);claw.rotation.z=-.42;root.add(claw);
rb(3,.3,3.2,.1,mat.acrylic,1.6,.35,0,claw);rb(3,.3,3.2,.1,mat.acrylic,1.6,-.85,0,claw);
const cs=new THREE.Group();cs.position.set(1.5,-.25,1.9);claw.add(cs);
rb(2.3,1.2,1.1,.12,mat.blueServo,0,0,0,cs);for(const zz of[-.57,.57])box(1.4,.9,.03,P(0xd9ad3c,{metalness:.6,roughness:.3}),.1,0,zz,cs);
box(.5,.25,.04,P(0x1a1a1a),.1,0,.58,cs);
for(const z of[-.75,.75]){
 const gr=new THREE.Group();gr.position.set(3,.55,z);claw.add(gr);
 const gb=cyl(.85,.85,.3,mat.acrylic,0,0,0,gr,28);
 for(let t=0;t<12;t++){const a=t/12*Math.PI*2;const tooth=box(.32,.3,.28,mat.acrylic,Math.cos(a)*.95,0,Math.sin(a)*.95,gr);tooth.rotation.y=-a}
 cyl(.25,.25,.4,mat.steel,0,.05,0,gr,12);
 const fg=new THREE.Group();fg.position.set(3,-.25,z);fg.rotation.y=z>0?-.25:.25;claw.add(fg);(RIG.fingers=RIG.fingers||[]).push(fg);
 rb(4.6,.3,.75,.12,mat.acrylic,2.4,0,0,fg);rb(1.4,.32,.7,.12,mat.acrylic,3.9,0,-Math.sign(z)*.4,fg);
 const tip=rb(1.6,.9,.75,.35,mat.tape,5,-.1,-Math.sign(z)*.75,fg);tip.rotation.y=Math.sign(z)*.35;
 for(const xx of[.4,2.6])cyl(.18,.18,.6,mat.steel,xx,0,0,fg,10);
}
rb(1.8,.25,1.6,.06,P(0x55575c),5,-.25,0,claw);rb(1.2,.27,1.4,.04,mat.tape,5.2,-.2,0,claw);

// servo wires from controller to arm
const wc3=[[0xc0392b,0x111111,0xe08a1e],[0x7b4fd6,0xffffff,0xe04646],[0x8a5a2b,0xd23a24,0xf0a21a],[0x888888,0xffffff,0xf07c12]];
wc3.forEach((cs3,i)=>cs3.forEach((c,j)=>tube([[ -.5+i*.6,11.6,1.6+j*.15],[0+i*.8,15.5+i*.4,2.6+j*.2],[4+i*.5,16.5-i,3.4+j*.15],[6+i,13+i*1.6,AZ+2.3]],.075,P(c,{roughness:.45}))));
[0xd33a2c,0x1d2ec4,0x111111].forEach((c,j)=>tube([[2.2,11.5,2.3+j*.12],[2.8,15.5,3.4],[5.5,21.8,2.6],[11,19.5,2+j*.1],[12.6,17.6,2.3]],.07,P(c,{roughness:.45})));
// PIR sensor -> ESP32 (3-wire, routed down the back and under the Pi plate)
[0xd33a2c,0x1d2ec4,0x111111].forEach((c,j)=>tube([[-11.3,17.4,2.9+j*.12],[-12.4,16.4,3.4+j*.12],[-12.5,12.6,4.2+j*.1],[-11,11.3,4.8+j*.1],[-6,11.2,4.8],[-2.2,11.5,1.8],[-1.6,11.5,.5+j*.15]],.06,P(c,{roughness:.45})));

for(const k in mat){const m=mat[k];if('envMapIntensity' in m)m.envMapIntensity=(k==='clear'||k.startsWith('steel')||k==='alu'||k==='brass'||k==='gold')?1:.5}
mat.yellow.color.set(0xf2b300);mat.acrylic.color.set(0x050506);
return { root, mat, arm: rigArm(root, RIG, claw, P0, P1, P2) };
}

function createRobotScene(canvas, opts) {
  opts = opts || {};
  const interactive = Boolean(opts.interactive);
  const reduceMotion = window.matchMedia("(prefers-reduced-motion: reduce)");

  const R = new THREE.WebGLRenderer({ canvas, antialias: true, alpha: true, powerPreference: interactive ? "default" : "low-power" });
  R.setClearColor(0x000000, 0);                      // transparent: the page gradient shows through
  R.setPixelRatio(opts.pixelRatio || (interactive ? Math.min(window.devicePixelRatio || 1, 2) : 1));
  R.shadowMap.enabled = true;
  R.shadowMap.type = THREE.PCFSoftShadowMap;
  R.outputEncoding = THREE.sRGBEncoding;
  R.toneMapping = THREE.ACESFilmicToneMapping;

  const S = new THREE.Scene();
  const pm = new THREE.PMREMGenerator(R);
  const envRT = pm.fromScene(new THREE.RoomEnvironment(), 0.04);
  S.environment = envRT.texture;
  pm.dispose();

  const cam = new THREE.PerspectiveCamera(35, 1, 0.1, 500);

  // lights (the environment map does most of the work)
  S.add(new THREE.HemisphereLight(0xfff6ea, 0x5d5040, 0.25));
  const sun = new THREE.DirectionalLight(0xfff4e6, 1.9);
  sun.position.set(22, 48, 18);
  sun.castShadow = true;
  const shadowSize = interactive ? 2048 : 1024;
  sun.shadow.mapSize.set(shadowSize, shadowSize);
  Object.assign(sun.shadow.camera, { left: -30, right: 30, top: 30, bottom: -30 });
  sun.shadow.bias = -0.0004;
  sun.shadow.radius = 4;
  S.add(sun);
  const rim = new THREE.DirectionalLight(0x22d3ee, 0);   // dark theme only: cyan edge light from behind
  rim.position.set(-34, 24, -28);
  S.add(rim);

  // floor: no tiles and no visible surface, only the soft contact shadow (works on any page colour)
  const floor = new THREE.Mesh(new THREE.PlaneGeometry(120, 120), new THREE.ShadowMaterial({ opacity: 0.22 }));
  floor.rotation.x = -Math.PI / 2;
  floor.receiveShadow = true;
  S.add(floor);

  const { root, arm } = buildRobot(seeded(404));
  S.add(root);

  // camera and (interactive only) controls
  let ctl = null;
  if (interactive) {
    cam.position.set(...VIEWS.iso);
    ctl = new THREE.OrbitControls(cam, canvas);
    ctl.enableDamping = true;
    ctl.target.set(...TARGET);
    ctl.minDistance = 16;
    ctl.maxDistance = 130;
    ctl.maxPolarAngle = Math.PI * 0.495;
    ctl.addEventListener("start", () => { anim = null; dragging = true; wake(); });
    ctl.addEventListener("end", () => { dragging = false; wake(); });
    ctl.update();
  } else {
    const t = new THREE.Vector3(...TARGET);
    cam.position.set(...VIEWS.iso).sub(t).multiplyScalar(BG_DISTANCE).add(t);
    cam.lookAt(t);
  }

  let anim = null;
  let rafId = 0;
  let running = false;
  let dragging = false;
  let settle = 0;            // frames to keep drawing after the orbit stops (damping glide)

  // ---- live arm (design §12): only with a measured calibration ----
  const JOINTS = ["base", "shoulder", "upper", "wrist", "claw"];
  let cal = null;
  let shown = null;          // angles the 3D arm shows now
  let armTween = null;       // {from, to, t0, ms}: the ESP32's own move, 0.5 - 0.5 cos(pi t)

  function setCalibration(c) {
    cal = c || null;
    if (!cal) return;
    if (shown) poseArm(arm, cal, shown);
    render();
  }

  // deg: {base, shoulder, upper, wrist, claw} in servo degrees. ms: the move's duration (0 = snap).
  function setArm(deg, ms) {
    if (!cal || !deg) return false;
    const to = {};
    for (const k of JOINTS) to[k] = Number(deg[k]);
    if (JOINTS.some((k) => !Number.isFinite(to[k]))) return false;
    if (armTween && JOINTS.every((k) => armTween.to[k] === to[k])) return true;   // that move is playing: let it land
    if (shown && JOINTS.every((k) => shown[k] === to[k])) return true;
    if (!shown || !ms || reduceMotion.matches) {
      armTween = null;
      shown = to;
      poseArm(arm, cal, shown);
      render();
      return true;
    }
    armTween = { from: Object.assign({}, shown), to, t0: performance.now(), ms };   // from where it is now
    wake();
    return true;
  }

  function stepArm(now) {
    const t = Math.min(1, (now - armTween.t0) / armTween.ms);
    const e = 0.5 - 0.5 * Math.cos(Math.PI * t);
    const a = {};
    for (const k of JOINTS) a[k] = armTween.from[k] + (armTween.to[k] - armTween.from[k]) * e;
    shown = a;
    poseArm(arm, cal, a);
    if (t >= 1) { shown = armTween.to; armTween = null; }
  }

  function wake() {
    settle = 30;
    if (running && !rafId) rafId = requestAnimationFrame(tick);
  }

  function render() {
    R.render(S, cam);
  }

  function resize() {
    const w = canvas.clientWidth, h = canvas.clientHeight;
    if (!w || !h) return;
    R.setSize(w, h, false);
    cam.aspect = w / h;
    if (interactive) {
      cam.fov = w < 600 ? 50 : 35;
      cam.clearViewOffset();
    } else {
      // Shift the view window so the robot sits in the lower right, out from under the main text.
      cam.fov = w < 900 ? 42 : 32;
      cam.setViewOffset(w, h, -w * 0.22, -h * 0.14, w, h);
    }
    cam.updateProjectionMatrix();
    render();
  }

  function setTheme(theme) {
    const dark = theme === "dark";
    R.toneMappingExposure = dark ? 0.7 : 0.9;
    rim.intensity = dark ? 0.6 : 0;
    floor.material.opacity = dark ? 0.45 : 0.22;
    render();
  }

  // Draws only while something moves: a view change, an orbit (and its glide), or an arm move.
  function tick(now) {
    rafId = 0;
    if (!running) return;
    if (armTween) stepArm(now);
    if (anim) {
      const t = Math.min(1, (now - anim.t0) / 600);
      const e = 1 - Math.pow(1 - t, 3);   // ease-out
      cam.position.lerpVectors(anim.from, anim.to, e);
      ctl.target.lerpVectors(anim.ft, anim.tt, e);
      if (t >= 1) anim = null;
    }
    const moved = ctl ? ctl.update() : false;
    render();
    if (anim || armTween || dragging || moved) settle = 30;
    else settle -= 1;
    if (settle > 0) rafId = requestAnimationFrame(tick);
  }

  function setView(name) {
    if (!ctl || !VIEWS[name]) return;
    const to = new THREE.Vector3(...VIEWS[name]);
    const tt = new THREE.Vector3(...TARGET);
    if (reduceMotion.matches || !running) {
      anim = null;
      cam.position.copy(to);
      ctl.target.copy(tt);
      ctl.update();
      render();
      return;
    }
    anim = { from: cam.position.clone(), to, ft: ctl.target.clone(), tt, t0: performance.now() };
    wake();
  }

  function start() {
    if (running) return;
    running = true;
    if (armTween) armTween.t0 = performance.now() - armTween.ms;   // closed meanwhile: just land
    wake();
  }

  function stop() {
    running = false;
    cancelAnimationFrame(rafId);
    rafId = 0;
    anim = null;
  }

  function dispose() {
    stop();
    if (ctl) ctl.dispose();
    S.traverse((o) => {
      if (o.geometry) o.geometry.dispose();
      if (o.material) (Array.isArray(o.material) ? o.material : [o.material]).forEach((m) => m.dispose());
    });
    envRT.dispose();
    R.dispose();
  }

  setTheme(opts.theme || "light");
  resize();
  return { render, resize, setTheme, setView, start, stop, dispose, setArm, setCalibration,
           armShown: () => shown && Object.assign({}, shown), armMoving: () => Boolean(armTween) };
}

window.createRobotScene = createRobotScene;
})();
