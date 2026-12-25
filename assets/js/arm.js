// The moving line drawing of the arm on the Drive page. It uses the game's own 3D files, so the game then opens faster.
import * as THREE from 'three';

const box = document.querySelector('.arm');
const kin = window.KIN;
const rad = Math.PI / 180;
const still = matchMedia('(prefers-reduced-motion: reduce)').matches;
const vec = a => new THREE.Vector3(...a);

// Slide in meters, five joints in degrees, claw opening in degrees, seconds to get there.
const moves = [
  [0.153, 100, -125, 0, 25, 0, 20, 2.2],
  [0.153, 55, -88, 0, 33, 0, 50, 2.4],
  [0.153, 49, -79, 0, 30, 0, 6, 1.2],
  [0.153, 105, -85, 0, -20, 0, 6, 2.4],
  [0.300, 100, -100, 60, 45, 90, 6, 2.6],
  [0.020, 100, -100, -60, 45, -90, 6, 3.0],
  [0.020, 90, -110, 0, 20, 0, 50, 2.2],
  [0.153, 140, -146, 0, 6, 180, 20, 2.6],
];

async function loadMesh() {
  const reply = await fetch(document.getElementById('armjs').dataset.mesh);
  if (!reply.ok) throw Error('Could not load the arm');
  const raw = new Uint8Array(await reply.arrayBuffer());
  if (raw[0] !== 31 || raw[1] !== 139) return raw.buffer;
  return new Response(new Blob([raw]).stream().pipeThrough(new DecompressionStream('gzip'))).arrayBuffer();
}

const names = ['car', 'sh', 'fork', 'fore', 'wrist', 'claw'];
const fingers = ['base', 'fol', 'pha', 'fin'];
const parts = {};
const arm = new THREE.Group();
for (const name of ['base', ...names, ...fingers.flatMap(f => [f + 'L', f + 'R'])]) {
  parts[name] = new THREE.Group();
  parts[name].matrixAutoUpdate = false;
  arm.add(parts[name]);
}

// Black faces hide the lines behind them.
const face = new THREE.MeshBasicMaterial({ color: 0x000000, polygonOffset: true, polygonOffsetFactor: 1.5, polygonOffsetUnits: 2, side: THREE.DoubleSide });
const ink = new THREE.LineBasicMaterial({ color: 0xffffff });
function build(buffer) {
  for (const m of kin.mesh) {
    if (!parts[m.g]) continue;
    const raw = new Int16Array(buffer.slice(m.at, m.at + m.v * 8));
    const position = new Float32Array(m.v * 3);
    for (let i = 0; i < m.v; i++) for (let k = 0; k < 3; k++) position[i * 3 + k] = raw[i * 4 + k] * kin.scale + m.o[k];
    const shape = new THREE.BufferGeometry();
    shape.setAttribute('position', new THREE.BufferAttribute(position, 3));
    shape.setIndex(new THREE.BufferAttribute(new Uint32Array(buffer.slice(m.at + m.v * 8, m.at + m.v * 8 + m.f * 12)), 1));
    parts[m.g].add(new THREE.Mesh(shape, face), new THREE.LineSegments(new THREE.EdgesGeometry(shape, 38), ink));
  }
}

const about = (p, axis, angle) => new THREE.Matrix4().makeTranslation(p.x, p.y, p.z)
  .multiply(new THREE.Matrix4().makeRotationAxis(axis, angle))
  .multiply(new THREE.Matrix4().makeTranslation(-p.x, -p.y, -p.z));
const pivots = kin.j.map(j => vec(j.p));
const axes = kin.j.map(j => vec(j.a).normalize());
const slide = vec(kin.slide);
const forearmZero = Math.atan2(kin.j[3].a[1], kin.j[3].a[2]);

// The claw is a four-bar linkage that keeps its pads parallel. Points are in millimeters.
function linkage(open) {
  const pad = [-5.25 - 55 * Math.sin(open), 40.54 + 55 * Math.cos(open)];
  const c = [pad[0] - 26.49, pad[1] - 14.08];
  const a = [-24, 11.04];
  const dx = c[0] - a[0], dy = c[1] - a[1], d = Math.hypot(dx, dy);
  const along = (900 + d * d - 3600) / (2 * d), off = Math.sqrt(Math.max(0, 900 - along * along));
  return { pad, a, b: [a[0] + (along * dx - off * dy) / d, a[1] + (along * dy + off * dx) / d], c };
}
const shut = linkage(0);
const angle = (a, b) => Math.atan2(b[1] - a[1], b[0] - a[0]);

function pose(q) {
  let link = new THREE.Matrix4().makeTranslation(slide.x * q[0], slide.y * q[0], slide.z * q[0]);
  parts.car.matrix.copy(link);
  for (let i = 0; i < 5; i++) {
    link = link.clone().multiply(about(pivots[i], axes[i], q[i + 1] * rad + (i === 2 ? forearmZero : 0)));
    parts[names[i + 1]].matrix.copy(link);
  }
  const open = q[6] * rad, now = linkage(open);
  const across = new THREE.Vector3(0, -0.0684, -0.99766), axis = across.clone().cross(new THREE.Vector3(1, 0, 0));
  for (const [side, sign] of [['L', 1], ['R', -1]]) {
    const at = p => new THREE.Vector3((1283.05 + p[1]) / 1000, pivots[4].y, pivots[4].z).addScaledVector(across, sign * p[0] / 1000);
    const move = (from, to, turn) => { const d = at(to).sub(at(from)); return new THREE.Matrix4().makeTranslation(d.x, d.y, d.z).multiply(about(at(from), axis, sign * turn)); };
    const put = (name, m) => parts[name + side].matrix.multiplyMatrices(link, m);
    put('base', move(now.a, now.a, angle(now.a, now.b) - angle(shut.a, shut.b)));
    put('fol', move(shut.b, now.b, angle(now.b, now.c) - angle(shut.b, shut.c)));
    put('pha', move([-5.25, 40.54], [-5.25, 40.54], open));
    put('fin', move(shut.pad, now.pad, 0));
  }
  arm.updateMatrixWorld(true);
}

const total = moves.reduce((sum, m) => sum + m[7], 0);
function at(time) {
  let t = time % total, i = 0;
  while (t >= moves[i][7]) t -= moves[i++][7];
  const from = moves[(i + moves.length - 1) % moves.length], to = moves[i];
  const x = Math.min(1, t / (to[7] - 0.25)), ease = x * x * x * (x * (6 * x - 15) + 10);
  return to.slice(0, 7).map((v, k) => from[k] + (v - from[k]) * ease);
}

async function run() {
  const renderer = new THREE.WebGLRenderer({ antialias: true });
  build(await loadMesh());
  const scene = new THREE.Scene();
  scene.background = new THREE.Color(0x000000);
  scene.add(arm);
  const camera = new THREE.PerspectiveCamera(28, 1, 0.1, 20);
  const center = new THREE.Vector3(0.66, 0.46, 0.17);
  let turn = 0, tilt = 0, time = 2.2, last = 0, inView = true, frame = 0, drag = null;

  function draw() {
    const around = 0.95 + turn + (still ? 0 : 0.22 * Math.sin(time * 0.25)), up = 0.32 + tilt, far = 2.35;
    camera.position.set(center.x + far * Math.cos(up) * Math.cos(around), center.y + far * Math.sin(up), center.z + far * Math.cos(up) * Math.sin(around));
    camera.lookAt(center);
    pose(at(time));
    renderer.render(scene, camera);
  }
  function step(now) {
    time += Math.min(0.05, (now - last) / 1000);
    last = now;
    draw();
    frame = requestAnimationFrame(step);
  }
  function play() {
    cancelAnimationFrame(frame);
    if (inView && !document.hidden && !still) { last = performance.now(); frame = requestAnimationFrame(step); }
  }

  new ResizeObserver(() => {
    renderer.setPixelRatio(Math.min(devicePixelRatio, 1.5));
    renderer.setSize(box.clientWidth, box.clientHeight, false);
    camera.aspect = box.clientWidth / box.clientHeight;
    camera.updateProjectionMatrix();
    draw();
  }).observe(box);
  new IntersectionObserver(([entry]) => { inView = entry.isIntersecting; play(); }).observe(box);
  document.addEventListener('visibilitychange', play);
  box.addEventListener('pointerdown', e => { drag = [e.clientX, e.clientY]; box.setPointerCapture(e.pointerId); });
  box.addEventListener('pointermove', e => {
    if (!drag) return;
    turn += (e.clientX - drag[0]) * 0.008;
    tilt = Math.max(-0.5, Math.min(1, tilt + (e.clientY - drag[1]) * 0.006));
    drag = [e.clientX, e.clientY];
    if (still) draw();
  });
  for (const end of ['pointerup', 'pointercancel']) box.addEventListener(end, () => { drag = null; });

  renderer.domElement.className = 'live';
  box.prepend(renderer.domElement);
  window.armAt = t => { cancelAnimationFrame(frame); time = t; draw(); return renderer.domElement.toDataURL('image/png'); };
}
run().catch(error => console.error(error));   // the picture stays if anything fails
