// 3D engine shared by the live screen and the shareable page. Knows nothing about where parts come from.
// CAD axes are millimetres with Z up. The scene is metres with Y up; `root` converts between them.
import * as THREE from 'three';
import {OrbitControls} from 'three/addons/controls/OrbitControls.js';
import {RoomEnvironment} from 'three/addons/environments/RoomEnvironment.js';

export const FINISH = { // colour, metalness, roughness
  steel:[0x9aa3aa,.85,.38], ground:[0xc3c9cd,.95,.22], forged:[0x7d858b,.8,.5], stainless:[0xb4babd,.9,.3],
  nickel:[0xa79c8c,.9,.36], titanium:[0x8f98a6,.9,.34], aluminium:[0xc9ced1,.85,.36], castiron:[0x5f676d,.55,.62],
  copper:[0xb8703f,.95,.32], bronze:[0xa8834a,.9,.38], babbitt:[0xd3d4cf,.8,.42], lamination:[0x6b7379,.7,.55],
  grey:[0xb9bfc0,.1,.55], blue:[0x2f5d7e,.15,.5], green:[0x55705f,.15,.55], white:[0xe4e6e3,.05,.6], yellow:[0xd9a21b,.1,.5],
  red:[0xa8321f,.1,.5], black:[0x2b3034,.2,.6], rubber:[0x24282b,0,.85], glass:[0x9fb6bd,.1,.1], insulation:[0xcfc7b4,0,.9],
  composite:[0x3d4347,.1,.7], ceramic:[0xe7e0cd,0,.6], concrete:[0xa9aaa5,0,.95], filter:[0xe9e4d6,0,.95]
};
const MARK = 0xc8450c;

export function createViewer({mount = document.body, background = 0xe2e6e8, plain = false, still = false, onSelect = () => {}, onUserMove = () => {}} = {}){
  const renderer = new THREE.WebGLRenderer({antialias:true, logarithmicDepthBuffer:true, powerPreference:'high-performance', preserveDrawingBuffer:still});
  renderer.toneMapping = THREE.ACESFilmicToneMapping;
  renderer.toneMappingExposure = 1.05;
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = THREE.PCFSoftShadowMap;
  renderer.shadowMap.autoUpdate = false;
  renderer.localClippingEnabled = true;
  mount.prepend(renderer.domElement);

  const scene = new THREE.Scene();
  scene.background = new THREE.Color(background);
  if (!plain) scene.fog = new THREE.Fog(background, 90, 220);
  scene.environment = new THREE.PMREMGenerator(renderer).fromScene(new RoomEnvironment(), .03).texture;
  scene.environmentIntensity = .75;
  const sun = new THREE.DirectionalLight(0xffffff, 2.1);
  sun.castShadow = true; sun.shadow.mapSize.set(4096, 4096); sun.shadow.bias = -.0004; sun.shadow.normalBias = .02;
  scene.add(sun, sun.target);

  const camera = new THREE.PerspectiveCamera(32, 1, .02, 600);
  camera.position.set(9, 5, 12);
  const controls = new OrbitControls(camera, renderer.domElement);
  controls.enableDamping = !still; controls.dampingFactor = .08; controls.autoRotateSpeed = .7; controls.maxDistance = 160;

  const root = new THREE.Group();
  root.rotation.x = -Math.PI / 2; root.scale.setScalar(.001);
  scene.add(root); root.updateMatrixWorld(true);

  const floor = new THREE.Mesh(new THREE.PlaneGeometry(600, 600), new THREE.ShadowMaterial({opacity:.2}));
  floor.rotation.x = -Math.PI / 2; floor.receiveShadow = true;
  const grid = new THREE.GridHelper(120, 120, 0x9fa9af, 0xc6cdd0);
  grid.material.transparent = true; grid.material.opacity = .55;
  scene.add(floor); if (!plain) scene.add(grid);
  // The floor sits a little under the lowest ground plane of the model: level with a slab or a plate, the two would flicker.
  function setGround(mm = 0){
    const size = bounds.isEmpty() ? 10 : bounds.getSize(new THREE.Vector3()).length(), y = mm / 1000 - size * .0008;
    floor.position.y = grid.position.y = y; grid.scale.setScalar(size > 3 ? 1 : size > .8 ? .1 : .01); wake();   // squares of 1 m, 100 mm or 10 mm
  }

  const plane = new THREE.Plane(new THREE.Vector3(0, 0, -1), 1e6);
  const parts = new Map(), hidden = new Set(), bounds = new THREE.Box3(), perFrame = new Set();
  let focus = null, inset = {left:0, right:0, bottom:0}, tweens = [];
  const state = {explode:0, covers:true, cut:null, running:false, angle:0, spin:{}, rate:1};
  let selected = null, awake = 3, shade = true, fly = null, flashing = false;
  const wake = (frames = 3) => { awake = Math.max(awake, frames); };

  // parts with the same finish share one material; a part gets its own only while it is glowing
  const shared = new Map();
  function common(head){
    const k = FINISH[head.finish] ? head.finish : 'steel';
    if (!shared.has(k)) shared.set(k, material(head));
    return shared.get(k);
  }
  function wear(m, own){ // switch between the shared look and a private one
    if (m.userData.own){ m.material.dispose(); m.userData.own = false; m.material = common(m.userData.head); }
    if (own){ m.material = material(m.userData.head); m.userData.own = true; }
  }
  function material(head){
    const [c, m, r] = FINISH[head.finish] || FINISH.steel;
    const mat = new THREE.MeshStandardMaterial({color:c, metalness:m, roughness:r, side:THREE.DoubleSide, clippingPlanes:[plane], clipShadows:true});
    if (head.finish === 'glass'){ mat.transparent = true; mat.opacity = .35; }
    // Inside faces are drawn flat with drafting hatch, so a cut solid reads as solid. Neighbouring finishes hatch opposite ways.
    const cap = new THREE.Color(c).lerp(new THREE.Color(0xffffff), .35).lerp(new THREE.Color(MARK), .26).convertLinearToSRGB();
    const lean = Object.keys(FINISH).indexOf(head.finish) % 2 ? 1 : -1;
    mat.onBeforeCompile = s => {
      s.uniforms.capColor = {value: cap}; s.uniforms.capLean = {value: lean};
      // cut faces win ties against the outside face of a neighbour they touch, which stops speckles where parts meet
      s.fragmentShader = 'uniform vec3 capColor; uniform float capLean;\n' + s.fragmentShader
        .replace('#include <logdepthbuf_fragment>', '#ifdef USE_LOGDEPTHBUF\n gl_FragDepth = vIsPerspective == 0. ? gl_FragCoord.z : log2(vFragDepth - (gl_FrontFacing ? 0. : .0006)) * logDepthBufFC * .5;\n#endif')
        .replace('#include <dithering_fragment>',
        'if(!gl_FrontFacing){ float k = mod(gl_FragCoord.x + capLean * gl_FragCoord.y, 10.); gl_FragColor = vec4(capColor * (k < 1.6 ? .66 : 1.), 1.); }\n#include <dithering_fragment>');
    };
    mat.customProgramCacheKey = () => 'cap';
    return mat;
  }

  // position: Float32Array xyz, normal: Int8Array with `stride` 3 or 4, index: Uint32Array, instances: Float32Array of column-major 4x4
  function add(id, head, position, normal, stride, index, instances){
    const g = new THREE.BufferGeometry();
    g.setAttribute('position', new THREE.BufferAttribute(position, 3));
    g.setAttribute('normal', new THREE.BufferAttribute(normal, stride, true));
    g.setIndex(new THREE.BufferAttribute(index, 1));
    const mesh = new THREE.InstancedMesh(g, common(head), instances.length / 16);
    mesh.instanceMatrix.array.set(instances);
    mesh.computeBoundingBox(); mesh.computeBoundingSphere();
    mesh.castShadow = mesh.receiveShadow = head.finish !== 'glass';
    mesh.matrixAutoUpdate = false;
    g.computeBoundingSphere();
    mesh.userData = {id, head, born:performance.now(), own:false, on:true, unit:g.boundingSphere.radius / 1000, reach:mesh.boundingSphere.radius / 1000, at:new THREE.Vector3()};
    if (!still) wear(mesh, true);
    remove(id);
    parts.set(id, mesh); root.add(mesh);
    place(mesh); show(mesh); mesh.updateMatrixWorld(true);
    bounds.union(worldBox(mesh)); light(); shade = true; flashing = true; wake();
    return mesh;
  }
  function remove(id){
    const m = parts.get(id); if (!m) return;
    if (selected === m) select(null);
    root.remove(m); m.geometry.dispose(); if (m.userData.own) m.material.dispose(); m.dispose(); parts.delete(id); shade = true; wake();
  }

  const box = new THREE.Box3(), M = new THREE.Matrix4(), R = new THREE.Matrix4();
  const worldBox = m => box.copy(m.boundingBox).applyMatrix4(m.matrixWorld).clone();
  function place(m){
    const h = m.userData.head, e = h.explode || [0,0,0], k = state.explode;
    m.matrix.identity();
    const s = state.running || state.angle ? state.spin[m.userData.id] : null;
    if (s?.only) turnSome(m, s);
    else if (s){ // turn the whole pattern about its own shaft line
      M.makeTranslation(0, s.y, s.z); R.makeRotationX(state.angle * s.ratio);
      m.matrix.multiply(M).multiply(R).multiply(M.makeTranslation(0, -s.y, -s.z));
    }
    m.matrix.premultiply(M.makeTranslation(e[0]*k, e[1]*k, e[2]*k));
    m.matrixWorldNeedsUpdate = true;
    m.userData.at.copy(m.boundingSphere.center).applyMatrix4(m.matrix).applyMatrix4(root.matrixWorld);
  }
  const T0 = new THREE.Matrix4(), T1 = new THREE.Matrix4(), T2 = new THREE.Matrix4();
  function turnSome(m, s){ // some placements of this design sit on a rotor, the rest on a casing
    const u = m.userData; u.rest ||= m.instanceMatrix.array.slice();
    T0.makeTranslation(0, s.y, s.z).multiply(T1.makeRotationX(state.angle * s.ratio)).multiply(T1.makeTranslation(0, -s.y, -s.z));
    for (const i of s.only) if (i < m.count){ T2.fromArray(u.rest, i * 16).premultiply(T0).toArray(m.instanceMatrix.array, i * 16); }
    m.instanceMatrix.needsUpdate = true;
  }
  function show(m){ const h = m.userData.head; m.visible = m.userData.on = !hidden.has(h.sub) && (!focus || focus.has(h.sub)) && (state.covers || !h.cover) && !(state.drop && state.drop.test(h.name)); }
  // skip parts whose single pieces would cover less than about a pixel; bolts reappear as you come closer
  function cull(){
    const f = renderer.domElement.height / (2 * Math.tan(THREE.MathUtils.degToRad(camera.fov / 2))), least = still ? .3 : .75;
    parts.forEach(m => { const u = m.userData; if (u.on) m.visible = u.unit * f > least * Math.max(.02, camera.position.distanceTo(u.at) - u.reach); });
  }
  function light(){
    const c = bounds.getCenter(new THREE.Vector3()), r = Math.max(.05, bounds.getSize(new THREE.Vector3()).length() * .6);
    sun.position.set(c.x + r * .5, c.y + r * 1.2, c.z + r * .8); sun.target.position.copy(c);
    const s = sun.shadow.camera; s.left = s.bottom = -r; s.right = s.top = r; s.near = r * .02; s.far = r * 4; s.updateProjectionMatrix();
  }

  function boxOf(test){
    const b = new THREE.Box3();
    root.updateMatrixWorld(true);
    parts.forEach(m => { if (m.userData.on && test(m.userData)) b.union(worldBox(m)); });
    return b;
  }
  // tightest distance from direction `dir` that keeps every corner of the box in view
  function pose(b, dir, pad){
    const c = b.getCenter(new THREE.Vector3()), cam = camera.clone(), t = Math.tan(THREE.MathUtils.degToRad(camera.fov / 2));
    cam.position.copy(c).add(dir); cam.up.set(0, 1, 0); cam.lookAt(c); cam.updateMatrixWorld(true);
    const inv = cam.matrixWorld.clone().invert(), el = renderer.domElement, W = el.clientWidth || 1, H = el.clientHeight || 1; let need = .03;
    const tv = t * (H - inset.bottom) / H, th = t * camera.aspect * (W - inset.left - inset.right) / W;
    for (let i = 0; i < 8; i++){
      const v = new THREE.Vector3(i & 1 ? b.max.x : b.min.x, i & 2 ? b.max.y : b.min.y, i & 4 ? b.max.z : b.min.z).applyMatrix4(inv);
      need = Math.max(need, Math.abs(v.y) / tv + v.z + 1, Math.abs(v.x) / th + v.z + 1);
    }
    return [c, c.clone().addScaledVector(dir, need * pad)];
  }
  const direction = (az, el) => { const a = THREE.MathUtils.degToRad(az), e = THREE.MathUtils.degToRad(el); return new THREE.Vector3(Math.sin(a)*Math.cos(e), Math.sin(e), Math.cos(a)*Math.cos(e)); };
  function frame(b, {pad = 1.12, az, el, ms = 1300} = {}){
    if (b.isEmpty()) return;
    let dir = az === undefined ? camera.position.clone().sub(controls.target).normalize() : direction(az, el);
    if (az === undefined && dir.y < .1) dir = dir.setY(.25).normalize();
    const [c, p] = pose(b, dir, pad);
    if (!ms){ controls.target.copy(c); camera.position.copy(p); camera.lookAt(c); camera.updateMatrixWorld(true); wake(); return; }
    fly = {t0:performance.now(), ms, p0:camera.position.clone(), q0:controls.target.clone(), p1:p, q1:c}; wake();
  }

  // axis x, y or z; at in CAD millimetres. keep "low" removes everything above the plane.
  function cut(axis, at, keep = 'low'){
    if (!axis){ state.cut = null; plane.set(new THREE.Vector3(0,0,-1), 1e6); }
    else {
      state.cut = {axis, at};
      plane.set({x:new THREE.Vector3(-1,0,0), y:new THREE.Vector3(0,0,1), z:new THREE.Vector3(0,-1,0)}[axis], at / 1000);
      if (keep === 'high') plane.negate();
    }
    shade = true; wake();
  }
  // CAD-axis limits of everything loaded, in mm
  function limits(){ const a = bounds.min, b = bounds.max; return {x:[a.x*1e3, b.x*1e3], y:[-b.z*1e3, -a.z*1e3], z:[a.y*1e3, b.y*1e3]}; }

  function select(m){
    if (selected) wear(selected, false);
    selected = m; if (m){ wear(m, true); m.material.emissive.setHex(MARK).multiplyScalar(.45); }
    onSelect(m?.userData || null); wake();
  }
  const ray = new THREE.Raycaster(); let down = null;
  renderer.domElement.addEventListener('pointerdown', e => { down = [e.clientX, e.clientY]; });
  renderer.domElement.addEventListener('pointerup', e => {
    if (!down || Math.hypot(e.clientX - down[0], e.clientY - down[1]) > 4) return;
    const r = renderer.domElement.getBoundingClientRect();
    ray.setFromCamera(new THREE.Vector2((e.clientX - r.left) / r.width * 2 - 1, 1 - (e.clientY - r.top) / r.height * 2), camera);
    const hit = ray.intersectObjects([...parts.values()].filter(m => m.visible), false).find(h => plane.distanceToPoint(h.point) >= 0);
    select(hit?.object || null);
  });
  controls.addEventListener('start', () => { fly = null; onUserMove(); });
  controls.addEventListener('change', () => wake(2));

  function resize(){
    const w = mount === document.body ? innerWidth : mount.clientWidth, h = mount === document.body ? innerHeight : mount.clientHeight;
    if (!w || !h) return;
    renderer.setPixelRatio(Math.min(devicePixelRatio, 2)); renderer.setSize(w, h);
    camera.aspect = w / h; offset(); wake();
  }
  function offset(){ // slide the picture into the free area beside or above the text
    const el = renderer.domElement, w = el.clientWidth, h = el.clientHeight;
    if (inset.left || inset.right || inset.bottom) camera.setViewOffset(w, h, (inset.right - inset.left) / 2, inset.bottom / 2, w, h); else camera.clearViewOffset();
    camera.updateProjectionMatrix();
  }
  new ResizeObserver(resize).observe(mount === document.body ? document.documentElement : mount); resize();

  const glow = new THREE.Color(MARK), ease = t => 1 - Math.pow(1 - t, 3);
  let last = performance.now();
  function tick(now){
    const dt = Math.min(.05, (now - last) / 1000); last = now;
    if (fly){
      const t = Math.min(1, (now - fly.t0) / fly.ms), k = ease(t);
      camera.position.lerpVectors(fly.p0, fly.p1, k); controls.target.lerpVectors(fly.q0, fly.q1, k); wake();
      if (t >= 1) fly = null;
    }
    if (tweens.length){
      tweens = tweens.filter(w => { const t = Math.min(1, (now - w.t0) / w.ms); w.step(ease(t)); return t < 1; }); wake();
    }
    if (controls.autoRotate) wake();
    controls.update();
    if (state.running){ state.angle += dt * state.rate; parts.forEach(m => state.spin[m.userData.id] && place(m)); wake(); }
    if (flashing && !still){
      flashing = false;
      parts.forEach(m => {
        if (m === selected || !m.userData.own) return;
        const age = now - m.userData.born;
        if (age < 2600){ m.material.emissive.copy(glow).multiplyScalar(.6 * (1 - age / 2600)); flashing = true; }
        else wear(m, false);
      });
      wake();
    }
    if (awake > 0){
      awake--;
      if (shade){ parts.forEach(m => { m.visible = m.userData.on; }); renderer.shadowMap.needsUpdate = true; shade = false; } // shadows keep every part
      else cull();
      renderer.render(scene, camera);
      if (renderer.shadowMap.needsUpdate) renderer.shadowMap.needsUpdate = false;
      perFrame.forEach(f => f());
    }
  }
  renderer.setAnimationLoop(tick);

  // ---- used by the walkthrough
  const calm = matchMedia('(prefers-reduced-motion: reduce)').matches;
  function tween(ms, step){ if (calm || still || !ms){ step(1); wake(); return; } tweens.push({t0:performance.now(), ms, step}); wake(); }
  function explodeTo(k, ms = 1100){ const a = state.explode; if (Math.abs(a - k) < 1e-3) return; tween(ms, t => { state.explode = a + (k - a) * t; parts.forEach(place); root.updateMatrixWorld(true); if (t === 1) shade = true; }); }
  function cutTo(c, ms = 1200){ // the cutting plane sweeps in from outside the model
    if (!c){ if (state.cut) cut(null); return; }
    const [axis, at, keep = 'low'] = c, lim = limits()[axis], from = keep === 'low' ? lim[1] + 50 : lim[0] - 50;
    tween(ms, t => cut(axis, from + (at - from) * t, keep));
  }
  function setFocus(list, drop){ focus = list ? new Set(list) : null; state.drop = drop || null; parts.forEach(show); shade = true; wake(); }
  function setInset(v){ inset = {left:0, right:0, bottom:0, ...v}; offset(); wake(); }
  function find(sub, name){ for (const m of parts.values()) if (m.userData.head.sub === sub && name.test(m.userData.head.name)) return m; return null; }
  const P = new THREE.Vector3();
  function anchor(m, i = 0){ // where one placement of a part is right now, in scene metres
    P.copy(m.geometry.boundingSphere.center); m.getMatrixAt(Math.min(i, m.count - 1), T2);
    return P.applyMatrix4(T2).applyMatrix4(m.matrix).applyMatrix4(root.matrixWorld).clone();
  }
  const boxMm = b => new THREE.Box3(new THREE.Vector3(b[0], b[4], -b[3]).multiplyScalar(.001), new THREE.Vector3(b[1], b[5], -b[2]).multiplyScalar(.001));

  return {
    THREE, scene, camera, controls, renderer, root, tick, parts, bounds, state, hidden, floor, grid,
    add, remove, frame, setGround, boxOf, cut, limits, select, wake, direction, pose, explodeTo, cutTo, setFocus, setInset, find, anchor, boxMm, perFrame, resize,
    get selected(){ return selected; },
    frameAll: o => frame(boxOf(() => true), o),
    frameSub: (s, o) => frame(boxOf(d => d.head.sub === s), o),
    setExplode(k){ state.explode = k; parts.forEach(place); root.updateMatrixWorld(true); shade = true; wake(); },
    setCovers(v){ state.covers = v; parts.forEach(show); shade = true; wake(); },
    setHidden(sub, v){ v ? hidden.add(sub) : hidden.delete(sub); parts.forEach(show); shade = true; wake(); },
    setSpin(map){ state.spin = map; },
    run(v, rate = 1){ state.rate = rate; state.running = v; if (!v && state.angle){ state.angle = 0; parts.forEach(m => state.spin[m.userData.id] && place(m)); } wake(); }
  };
}
