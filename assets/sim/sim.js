// MMRT arm control demo. Units m, rad, s. Rover frame: +X forward, +Y up, +Z right. World: ground at y = 0, lander at the origin.
import * as THREE from 'three';
const V = (x = 0, y = 0, z = 0) => new THREE.Vector3(x, y, z), M4 = THREE.Matrix4, D2R = Math.PI / 180, clamp = (x, a, b) => Math.min(b, Math.max(a, x)), $ = id => document.getElementById(id);
const K = window.KIN;
const TOUCH = matchMedia('(pointer: coarse)').matches || location.hash == '#touch'; const kt = (keys, touch) => TOUCH ? touch : keys;

// ---------- arm kinematics (axes and zero pose come from the CAD master) ----------
const J3OFF = Math.atan2(K.j[3].a[1], K.j[3].a[2]);               // the CAD was saved with the forearm rolled 4 deg
const slideDir = V(...K.slide), JP = K.j.map(j => V(...j.p)), JA = K.j.map(j => V(...j.a).normalize());
const NAMES = ['Slide', 'J1 shoulder', 'J2 elbow', 'J3 forearm roll', 'J4 wrist bend', 'J5 claw roll'];
const LIM = [[-.037, .343], [-20, 200], [-150, 150], [-270, 270], [-106, 85], [-90, 90]].map((l, i) => i ? l.map(x => x * D2R) : l);
const VMAX = [.06, 30 * D2R, 40 * D2R, 60 * D2R, 60 * D2R, 120 * D2R], AMAX = [.35, 2.2, 2.8, 5, 5, 9], AHAND = [1.4, 3.8, 11.2, 20, 20, 36];   // slide: Pololu 4751 on an 8 mm lead screw. AHAND = by hand; J1 stops at 3.8 rad/s2 so 5 kg stretched out stays under its harmonic's 157 N·m peak
const rotAbout = (p, a, q) => new M4().makeTranslation(p.x, p.y, p.z).multiply(new M4().makeRotationAxis(a, q)).multiply(new M4().makeTranslation(-p.x, -p.y, -p.z));
function fk(q, raw) {
  const S = new M4().makeTranslation(slideDir.x * q[0], slideDir.y * q[0], slideDir.z * q[0]), o = [S]; let T = S;
  for (let i = 0; i < 5; i++) { T = T.clone().multiply(rotAbout(JP[i], JA[i], q[i + 1] + (i == 2 && !raw ? J3OFF : 0))); o.push(T); }
  return o;                                                        // car, sh, fork, fore, wrist, claw
}
const TIPX = 1.3987, PADX = 1.384, CY = K.j[4].p[1], CZ = K.j[4].p[2];
const TOOL0 = new M4().makeBasis(V(1, 0, 0), V(0, .99766, -.0684), V(0, .0684, .99766)).setPosition(PADX, CY, CZ);   // tool x = out of the claw, z = jaw direction
function jac(T, p) {                                               // columns [v, w] for a point p in the rover frame
  const c = [[slideDir, V()]];
  for (let i = 0; i < 5; i++) { const a = JA[i].clone().transformDirection(T[i + 1]), o = JP[i].clone().applyMatrix4(T[i + 1]); c.push([a.clone().cross(p.clone().sub(o)), a]); }
  return c;
}
function solve(A, b) { const n = b.length; for (let i = 0; i < n; i++) { let m = i; for (let r = i + 1; r < n; r++) if (Math.abs(A[r][i]) > Math.abs(A[m][i])) m = r; [A[i], A[m]] = [A[m], A[i]];[b[i], b[m]] = [b[m], b[i]]; for (let r = i + 1; r < n; r++) { const f = A[r][i] / A[i][i]; for (let c = i; c < n; c++) A[r][c] -= f * A[i][c]; b[r] -= f * b[i]; } } for (let i = n - 1; i >= 0; i--) { for (let c = i + 1; c < n; c++) b[i] -= A[i][c] * b[c]; b[i] /= A[i][i]; } return b; }
function dls(rows, e, w, lam) {                                    // rows m x 6, joint weights w
  const m = e.length, A = []; for (let i = 0; i < m; i++) { A.push([]); for (let j = 0; j < m; j++) { let s = i == j ? lam * lam : 0; for (let k = 0; k < 6; k++) s += rows[i][k] * w[k] * rows[j][k]; A[i].push(s); } }
  const y = solve(A, e.slice()), d = []; for (let k = 0; k < 6; k++) { let s = 0; for (let i = 0; i < m; i++) s += rows[i][k] * y[i]; d.push(s * w[k]); } return d;
}

// ---------- scene ----------
const renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: 'high-performance' }); renderer.shadowMap.enabled = true; renderer.shadowMap.type = THREE.PCFShadowMap; renderer.setPixelRatio(Math.min(devicePixelRatio, 1.5)); $('view').appendChild(renderer.domElement); renderer.setScissorTest(true);
const scene = new THREE.Scene(); scene.background = new THREE.Color(0xb9cbd8); scene.add(new THREE.HemisphereLight(0xdfeaf5, 0x9a6a4c, 1.5));
const sun = new THREE.DirectionalLight(0xfff1dd, 2.6); sun.position.set(-4, 6, 3); sun.castShadow = true; sun.shadow.mapSize.set(2048, 2048); Object.assign(sun.shadow.camera, { left: -3.6, right: 3.6, top: 3.6, bottom: -3.6, near: .5, far: 14 }); sun.shadow.bias = -.0006; sun.shadow.normalBias = .004; scene.add(sun, sun.target);
const mat = (c, r = .6, m = 0, o = {}) => new THREE.MeshStandardMaterial({ color: c, roughness: r, metalness: m, flatShading: true, ...o });
const MAT = { alu: mat(0xb9bec6, .45, .35), dark: mat(0x2b2d31, .6), steel: mat(0x83888f, .4, .4), nylon: mat(0xe9e6df, .8), brass: mat(0xc79a3e, .4, .4), tire: mat(0x26272a, .9), shell: mat(0x5a5f66, .6, .2), gold: mat(0xf1b82d, .4), plate: new THREE.MeshBasicMaterial({ color: 0xf1b82d }), red: mat(0xcc2b22, .5), white: mat(0xe8eaec, .7), blue: mat(0x1f4a9c, .5), trim: mat(0x24262b, .55), black: mat(0x111214, .8), key: mat(0x2f3136, .7), wood: mat(0xa98258, .9), green: mat(0x2fa35a, .5), hole: mat(0x050506, 1), purple: mat(0x7a53c9, .6), glass: mat(0xbfe3ea, .2, 0, { transparent: true, opacity: .65 }) };
const ground = new THREE.Mesh(new THREE.PlaneGeometry(60, 60, 60, 60), mat(0xb5734c, 1)); { const p = ground.geometry.attributes.position; for (let i = 0; i < p.count; i++) { const r = Math.hypot(p.getX(i), p.getY(i)); p.setZ(i, r > 15.5 ? (r - 15.5) * .14 * (1 + Math.sin(p.getX(i) * 1.3) * Math.cos(p.getY(i) * 1.7)) : 0); } ground.geometry.computeVertexNormals(); } ground.rotation.x = -Math.PI / 2; ground.receiveShadow = true; scene.add(ground);
const grid = new THREE.GridHelper(12, 24, 0x8d5436, 0x9d6040); grid.position.y = .002; scene.add(grid);

// ---------- rocks: half-buried ellipsoids. Small ones are for the wheels to climb, boulders are domes that can be climbed, or can beach or roll the rover ----------
const ROCKS = [], EDGE = 14; { let sd = 11; const rnd = () => (sd = (sd * 16807) % 2147483647) / 2147483647, clear = (x, z, m) => Math.hypot(x, z) > 2.5 + m && !(x > -4.25 && x < -1.6 && z > -.45 - m && z < 2 + m) && Math.hypot(x, z) < 5.3;
  const put = (x, z, a, b, hh, solid) => ROCKS.push({ x, z, a, b, h: hh, c: Math.cos(rnd() * 3.14), solid });
  for (const [x, z, a, b, hh] of [[-3.75, -1.0, .15, .12, .07], [-3.05, -1.12, .13, .17, .09], [-2.75, -1.95, .2, .14, .1], [-3.5, -1.75, .12, .1, .05], [-3.15, -2.5, .22, .17, .115], [-2.2, -2.35, .13, .12, .075], [-1.75, -2.95, .18, .15, .1], [-3.9, -2.25, .14, .18, .085]]) put(x, z, a, b, hh);
  for (const [x, z, a, hh] of [[-4.55, -1.45, .34, .36], [-2.9, 3.6, .42, .45], [1.4, -3.7, .5, .55], [3.6, 1.6, .38, .4], [-.7, 4.3, .3, .3]]) put(x, z, a, a * (.8 + .3 * rnd()), hh, true);
  for (let k = 0, i = 0; k < 24 && i < 900; i++) { const q = rnd() * 6.283, d = 2.6 + 2.5 * rnd(), x = d * Math.cos(q), z = d * Math.sin(q), a = .07 + .13 * rnd(); if (!clear(x, z, a) || ROCKS.some(o => Math.hypot(o.x - x, o.z - z) < o.a + a + .18)) continue; put(x, z, a, a * (.7 + .5 * rnd()), a * (.35 + .3 * rnd())); k++; }
  { const o = ROCKS.find(o => o.x == 1.4 && o.solid); Object.assign(o, { x: 2.2, z: -3.5, a: 1.25, b: 1.15, h: 1.15 }); for (let i = ROCKS.length; i--;) { const k = ROCKS[i]; if (k != o && Math.hypot(k.x - o.x, k.z - o.z) < 1.3) ROCKS.splice(i, 1); } }
  for (let k = 0; k < 34; k++) { const q = rnd() * 6.283, d = 6.4 + 8 * Math.sqrt(rnd()) * .98, a = .08 + .16 * rnd(); put(d * Math.cos(q), d * Math.sin(q), a, a * (.7 + .5 * rnd()), a * (.35 + .3 * rnd())); }   // open ground past the grid
  for (const o of ROCKS) o.e = o.solid ? 1 : .5;                   // profile: height = h (1 - r^2)^e
  const rm = [0xa5643f, 0x8f5535, 0xb07350].map(c => mat(c, 1)); for (const o of ROCKS) { o.s = Math.sqrt(1 - o.c * o.c); o.m = Math.max(o.a, o.b); const g = new THREE.IcosahedronGeometry(1, o.a > 1 ? 4 : o.solid ? 2 : 1), p = g.attributes.position, seen = {}; for (let i = 0; i < p.count; i++) { const k = [p.getX(i), p.getY(i), p.getZ(i)].map(v => v.toFixed(3)).join(), f = seen[k] ??= 1 + (rnd() - .5) * .13; const w = o.a > 1 ? 1 + (f - 1) * .35 : f, py = p.getY(i); p.setXYZ(i, p.getX(i) * o.a * w, (o.solid && py > 0 ? py * py : py) * o.h * w, p.getZ(i) * o.b * w); } g.computeVertexNormals(); const n = new THREE.Mesh(g, rm[Math.floor(rnd() * 3)]); n.position.set(o.x, 0, o.z); n.rotation.y = -Math.atan2(o.s, o.c); n.castShadow = n.receiveShadow = true; scene.add(n); } }
let WORLD = null;                                                  // Oliver mode's map while it is on, see oliver.js
const terr = (x, z) => { if (WORLD) return WORLD.h(x, z); let y = 0; for (const o of ROCKS) { const dx = x - o.x, dz = z - o.z; if (Math.abs(dx) > o.m || Math.abs(dz) > o.m) continue; const u = (dx * o.c + dz * o.s) / o.a, v = (-dx * o.s + dz * o.c) / o.b, q = 1 - u * u - v * v; if (q > 0) y = Math.max(y, o.h * (o.e == 1 ? q : Math.sqrt(q))); } return y; };
const LEGD = [150, 270, 30].map(a => [Math.cos(a * D2R), Math.sin(a * D2R)]);
const legY = (x, z) => { if (WORLD) return -99; let y = 0; for (const [c, s] of LEGD) { const r = x * c + z * s, w = (z * c - x * s) / .16; if (r > .4 && r < .885 && w * w < 1) y = Math.max(y, Math.min(.32, (.885 - r) * 2.16) * (1 - w * w)); } return y; };   // the wheels see each blue leg as a ridge
function ride(x, z, fx, fz) {                                      // height of a wheel centre that rests on the ground at x, z, rolling along (fx, fz)
  if (WORLD) return WORLD.ride(x, z, fx, fz); const R = K.wheelR; let y = R; for (const o of ROCKS) { if (Math.hypot(x - o.x, z - o.z) > o.m + R + .05) continue;
    for (const w of [-.045, 0, .045]) { const px = x - fz * w - o.x, pz = z + fx * w - o.z, u0 = (px * o.c + pz * o.s) / o.a, v0 = (-px * o.s + pz * o.c) / o.b, du = (fx * o.c + fz * o.s) / o.a, dv = (-fx * o.s + fz * o.c) / o.b, A = du * du + dv * dv, B = u0 * du + v0 * dv, C = u0 * u0 + v0 * v0 - 1, D = B * B - A * C; if (D <= 0) continue;
      let lo = Math.max(-R, (-B - Math.sqrt(D)) / A), hi = Math.min(R, (-B + Math.sqrt(D)) / A); if (lo >= hi) continue; const f = s => o.h * Math.max(0, -(A * s * s + 2 * B * s + C)) ** o.e + Math.sqrt(Math.max(0, R * R - s * s)); for (let i = 0; i < 26; i++) { const a = lo + (hi - lo) * .382, b = hi - (hi - lo) * .382; if (f(a) < f(b)) lo = a; else hi = b; } y = Math.max(y, f((lo + hi) / 2)); } }
  for (const [c, q] of LEGD) { const r0 = x * c + z * q, w0 = z * c - x * q; if (r0 < .25 || r0 > .885 + R || Math.abs(w0) > .21 + R) continue; const u = fx * c + fz * q, v = fz * c - fx * q;   // same ridge as legY, in the leg's own directions
    for (const w of [-.045, 0, .045]) { const r1 = r0 - v * w, w1 = w0 + u * w, f = s => { const r = r1 + u * s, k = (w1 + v * s) / .16; return (r > .4 && r < .885 && k * k < 1 ? Math.min(.32, (.885 - r) * 2.16) * (1 - k * k) : 0) + Math.sqrt(Math.max(0, R * R - s * s)); }; const g = t => f(R * Math.sin(t)), H = 1.5707 / 7, v7 = []; for (let i = -7; i <= 7; i++) v7.push(g(i * H));   // every local high spot counts, or the wheel would jump at first touch
      for (let i = 0; i < 15; i++) { if (v7[i] < (v7[i - 1] ?? -1) || v7[i] < (v7[i + 1] ?? -1) || v7[i] < y - .05) continue; let lo = Math.max(-1.5707, (i - 8) * H), hi = Math.min(1.5707, (i - 6) * H); for (let n = 0; n < 16; n++) { const p = lo + (hi - lo) * .382, q = hi - (hi - lo) * .382; if (g(p) < g(q)) lo = p; else hi = q; } y = Math.max(y, g((lo + hi) / 2)); } } }
  return y;
}

const rover = new THREE.Group(); scene.add(rover); const G = {};
for (const n of ['rover', 'base', 'car', 'sh', 'fork', 'fore', 'wrist', 'claw', 'baseL', 'baseR', 'folL', 'folR', 'phaL', 'phaR', 'finL', 'finR', 'rkL', 'rkR', 'bgL', 'bgR', 'dif', 'rodL', 'rodR', ...K.wheels.map((_, i) => 'wh' + i)]) { G[n] = new THREE.Group(); G[n].matrixAutoUpdate = false; rover.add(G[n]); }
{ let b; if (window.BIN) { b = new Uint8Array(window.BIN); window.BIN = null; } else { const s = atob(window.BLOB); b = new Uint8Array(s.length); for (let i = 0; i < s.length; i++) b[i] = s.charCodeAt(i); window.BLOB = null; }
  for (const m of K.mesh) { const g = new THREE.BufferGeometry(), raw = new Int16Array(b.buffer.slice(m.at, m.at + m.v * 8)), pos = new Float32Array(m.v * 3); for (let i = 0; i < m.v; i++) for (let k = 0; k < 3; k++) pos[i * 3 + k] = raw[i * 4 + k] * K.scale + m.o[k];
    g.setAttribute('position', new THREE.BufferAttribute(pos, 3)); g.setIndex(new THREE.BufferAttribute(new Uint32Array(b.buffer.slice(m.at + m.v * 8, m.at + m.v * 8 + m.f * 12)), 1)); const o = new THREE.Mesh(g, MAT[m.c]); o.castShadow = o.receiveShadow = true; G[m.g].add(o); } }
const mesh = (geo, m, par, p = [0, 0, 0], r = [0, 0, 0]) => { const o = new THREE.Mesh(geo, m); o.position.set(...p); o.rotation.set(...r); o.castShadow = o.receiveShadow = true; par.add(o); return o; };
const COL = [];                                                    // box colliders: { node, c, h, mover }
const col = (node, c, h, mover) => { const k = { node, c: V(...c), h: V(...h), mover, on: true }; COL.push(k); return k; };
const box = (par, m, size, p, mover) => { const o = mesh(new THREE.BoxGeometry(...size), m, par, p); if (mover !== null) col(o, [0, 0, 0], size.map(x => x / 2), mover); return o; };
const cyl = (par, m, r, l, p, axis = 'y') => mesh(new THREE.CylinderGeometry(r, r, l, 24), m, par, p, axis == 'x' ? [0, 0, Math.PI / 2] : axis == 'z' ? [Math.PI / 2, 0, 0] : [0, 0, 0]);
const label = (par, txt, w, h, p, fg = '#222', bg = null, px = 256) => { const c = document.createElement('canvas'); c.width = px; c.height = Math.round(px * h / w); const x = c.getContext('2d'); if (bg) { x.fillStyle = bg; x.fillRect(0, 0, c.width, c.height); } x.fillStyle = fg; x.textAlign = 'center'; x.textBaseline = 'middle'; let f = c.height * .72; x.font = `bold ${f}px Arial`; const tw = x.measureText(txt).width; if (tw > c.width * .94) x.font = `bold ${f * c.width * .94 / tw}px Arial`; x.fillText(txt, c.width / 2, c.height / 2); const t = new THREE.CanvasTexture(c); t.anisotropy = 4; const o = new THREE.Mesh(new THREE.PlaneGeometry(w, h), new THREE.MeshBasicMaterial({ map: t, transparent: true })); o.position.set(...p); par.add(o); return o; };

const turnArrow = (par, x, y, z, rad, a0, a1) => {                   // a curved arrow on the panel, from angle a0 to a1 (degrees, counterclockwise if a1 > a0), showing which way a handle turns
  const cw = a1 < a0; if (cw) { a0 = 180 - a0; a1 = 180 - a1; }
  const n = 256, c = document.createElement('canvas'), g = c.getContext('2d'), R = n * .36, h = n * .115, a = a0 * D2R, b = a1 * D2R; c.width = c.height = n; g.translate(n / 2, n / 2); if (cw) g.scale(-1, 1); g.strokeStyle = g.fillStyle = '#0b0c0e'; g.lineWidth = n * .06; g.beginPath(); g.arc(0, 0, R, -a, -b + .28, true); g.stroke();
  g.rotate(-b + .28); g.beginPath(); g.moveTo(R - h, 0); g.lineTo(R + h, 0); g.lineTo(R * Math.cos(.42), -R * Math.sin(.42) - h * .35); g.fill(); const t = new THREE.CanvasTexture(c); t.anisotropy = 4; const w = rad / .36, o = new THREE.Mesh(new THREE.PlaneGeometry(w, w), new THREE.MeshBasicMaterial({ map: t, transparent: true, polygonOffset: true, polygonOffsetFactor: -2 })); o.position.set(x, y, z); par.add(o); return o; };

// ---------- things that move on one axis (door, latch, drawer, valve, switches, button, knob) ----------
class Axis {                                                       // node moves in its parent about/along `dir` through `piv`
  constructor(node, kind, dir, piv, min, max, o = {}) { Object.assign(this, { node, kind, dir: V(...dir), piv: V(...piv), min, max, x: 0, spring: null }, o); this.apply(); }
  apply() { const n = this.node; if (this.kind == 'slide') n.position.copy(this.piv).addScaledVector(this.dir, this.x); else { n.position.copy(this.piv); n.quaternion.setFromAxisAngle(this.dir, this.x); } n.updateMatrixWorld(true); }
  wdir() { return this.dir.clone().transformDirection(this.node.parent.matrixWorld); }
  wpiv() { return this.piv.clone().applyMatrix4(this.node.parent.matrixWorld); }
  set(x) { const y = clamp(x, this.min, this.max); const moved = y - this.x; this.x = y; this.apply(); return moved; }
  push(p, n, pen) {                                                // a sphere at p overlaps by pen, n points out of the box: try to move out of its way
    if (this.locked && this.locked()) return false; let g;
    if (this.kind == 'slide') { g = -n.dot(this.wdir()); if (g < .35) { if (-g < .35) return false; } const dx = g * pen; const m = this.set(this.x + dx); this.touched = 3; return Math.abs(m) > Math.abs(dx) * .5; }
    const t = this.wdir().cross(p.clone().sub(this.wpiv())), L = t.length(); if (L < .012) return false; g = -n.dot(t) / L; if (Math.abs(g) < .3) return false; const dx = g * pen / L, m = this.set(this.x + dx); this.touched = 3; return Math.abs(m) > Math.abs(dx) * .5;
  }
}
const AXES = [], reg = a => (AXES.push(a), a);

// ---------- lander (proportions scaled off 2018 CAD shots and 2026 event footage) ----------
const APO = .433, W = .5, Y0 = .30, Y1 = 1.22, lander = new THREE.Group(); scene.add(lander);
const faces = [180, 120, 240, 60, 0, 300].map(a => { const g = new THREE.Group(), n = V(Math.cos(a * D2R), 0, Math.sin(a * D2R)); g.matrixAutoUpdate = false; g.matrix.makeBasis(V(0, 1, 0).cross(n), V(0, 1, 0), n).setPosition(n.clone().multiplyScalar(APO)); g.matrixWorldNeedsUpdate = true; lander.add(g); return g; });
const [FB, FA, FC] = faces;
const wall = (f, x0, x1, y0, y1) => box(f, MAT.white, [x1 - x0, y1 - y0, .02], [(x0 + x1) / 2, (y0 + y1) / 2, -.01]);
const wallHole = (f, hx0, hx1, hy0, hy1) => { wall(f, -.25, hx0, Y0, Y1); wall(f, hx1, .25, Y0, Y1); wall(f, hx0, hx1, Y0, hy0); wall(f, hx0, hx1, hy1, Y1); };
for (const f of faces.slice(2)) wall(f, -.25, .25, Y0, Y1);
for (const f of faces) for (const s of [-1, 1]) box(f, MAT.trim, [.03, Y1 - Y0, .012], [s * .236, (Y0 + Y1) / 2, .004], null);
{ const g = new THREE.CylinderGeometry(.12, .5, .36, 6, 1); const o = mesh(g, MAT.white, lander, [0, Y1 + .18, 0]); o.rotation.y = Math.PI / 6 * 0; mesh(new THREE.CylinderGeometry(.46, .46, .02, 6), MAT.black, lander, [0, Y0 + .012, 0]); cyl(lander, MAT.black, .16, .08, [0, Y0 - .04, 0]); }
const LEGS = [150, 270, 30].map(a => { const d = V(Math.cos(a * D2R), 0, Math.sin(a * D2R)), A = d.clone().multiplyScalar(.49).setY(.8), B = d.clone().multiplyScalar(.86).setY(0), L = A.distanceTo(B), o = box(lander, MAT.trim, [.09, L, .03], [0, 0, 0]); o.position.copy(A).add(B).multiplyScalar(.5); const y = A.clone().sub(B).normalize(), z = d.clone().cross(V(0, 1, 0)).normalize(), x = y.clone().cross(z); o.quaternion.setFromRotationMatrix(new M4().makeBasis(x, y, z)); const ft = cyl(lander, MAT.trim, .07, .015, [B.x, .008, B.z]); return [d.clone().multiplyScalar(.5), d.clone().multiplyScalar(.93)]; });

// team colors: a quiet tiger stripe skirt around the roof with a thin gold edge, dark trim
{ const at = y => .12 + (.5 - .12) * (1 - y / .36) + .003, ring = (y0, y1, m) => { const o = new THREE.Mesh(new THREE.CylinderGeometry(at(y1), at(y0), y1 - y0, 6, 1, true), m); o.position.y = Y1 + (y0 + y1) / 2; o.castShadow = false; o.receiveShadow = true; lander.add(o); };
  if (window.STRIPES) { const t = new THREE.TextureLoader().load(window.STRIPES); t.colorSpace = THREE.SRGBColorSpace; t.wrapS = THREE.RepeatWrapping; t.repeat.x = 6; t.anisotropy = 8; ring(.004, .078, new THREE.MeshStandardMaterial({ map: t, roughness: .55, flatShading: true })); } ring(.078, .083, mat(0xa8873a, .6)); }

// controls face: door, keyboard, screen, switches, button, knob
const DX = .205, DY0 = .417, DY1 = .81; wallHole(FB, -DX, DX, DY0, DY1); box(FB, MAT.black, [.41, .393, .01], [0, (DY0 + DY1) / 2, -.105]);
for (const [x, y, w, h] of [[-DX, .6135, .008, .393], [DX, .6135, .008, .393], [0, DY0, .41, .008], [0, DY1, .41, .008]]) box(FB, MAT.black, [w, h, .09], [x, y, -.06]);
const doorN = new THREE.Group(); FB.add(doorN); const door = reg(new Axis(doorN, 'hinge', [0, -1, 0], [-DX, .6135, .004], 0, 165 * D2R, { name: 'door' }));
box(doorN, MAT.white, [.41, .393, .008], [.205, 0, .004], door); label(doorN, 'ACCESS', .13, .035, [.12, .12, .0095]);
const latchN = new THREE.Group(); doorN.add(latchN); const latch = reg(new Axis(latchN, 'hinge', [0, 0, 1], [.36, 0, .012], 0, 90 * D2R, { name: 'latch' })); turnArrow(doorN, .36, 0, .0096, .046, 18, 92);
cyl(latchN, MAT.steel, .012, .03, [0, 0, .012], 'z'); box(latchN, MAT.red, [.09, .016, .014], [.035, 0, .034], latch);
door.locked = () => latch.x < 75 * D2R && door.x < .02;
const KBY = .536, KBZ = -.062, P = .01905, keys = []; box(FB, MAT.black, [.354, .135, .02], [0, KBY, KBZ - .013]);
const keyAt = (ch, col0, row, w = 1) => { const x = -.174 + (col0 + w / 2) * P, y = KBY + .0286 - row * P, o = box(FB, MAT.key, [w * P - .0045, .0145, .008], [x, y, KBZ + .001], null); if (/^[A-Z0-9]$/.test(ch)) label(FB, ch, .009, .009, [x, y, KBZ + .0053], '#f3f3f3', null, 32); keys.push({ ch, x, y, w: w * P, o, down: false }); };
'1234567890'.split('').forEach((c, i) => keyAt(c, 1 + i, 0)); keyAt('`', 0, 0); keyAt('-', 11, 0); keyAt('=', 12, 0); keyAt('BKSP', 13, 0, 2); keyAt('TAB', 0, 1, 1.5); 'QWERTYUIOP[]'.split('').forEach((c, i) => keyAt(c, 1.5 + i, 1)); keyAt('\\', 13.5, 1, 1.5); keyAt('CAPS', 0, 2, 1.75); "ASDFGHJKL;'".split('').forEach((c, i) => keyAt(c, 1.75 + i, 2)); keyAt('ENTER', 12.75, 2, 2.25); keyAt('SHIFT', 0, 3, 2.25); 'ZXCVBNM,./'.split('').forEach((c, i) => keyAt(c, 2.25 + i, 3)); keyAt('SHIFT', 12.25, 3, 2.75); keyAt('CTRL', 0, 4, 1.25); keyAt('ALT', 2.5, 4, 1.25); keyAt(' ', 3.75, 4, 6.25); keyAt('ALT', 10, 4, 1.25); keyAt('CTRL', 13.75, 4, 1.25);
for (let i = 0; i < 13; i++) keyAt('F', i ? 1 + i + Math.floor((i - 1) / 4) * .5 : 0, -1.4); for (let r = -1.4, k = 0; k < 4; k++) for (let c = 0; c < 3; c++) if (k < 3) keyAt('NAV', 15.25 + c, k ? k - 1 : r); for (let c = 0; c < 3; c++) keyAt('ARR', 15.25 + c, 4); keyAt('ARR', 16.25, 3);
const scr = document.createElement('canvas'); scr.width = 400; scr.height = 300; const scrT = new THREE.CanvasTexture(scr); box(FB, MAT.black, [.1, .08, .012], [0, .715, -.095]); { const o = new THREE.Mesh(new THREE.PlaneGeometry(.088, .066), new THREE.MeshBasicMaterial({ map: scrT })); o.position.set(0, .715, -.0885); FB.add(o); }
const marker = (f, s, id, p) => { const c = document.createElement('canvas'); c.width = c.height = 48; const x = c.getContext('2d'); x.fillStyle = '#fff'; x.fillRect(0, 0, 48, 48); x.fillStyle = '#000'; x.fillRect(6, 6, 36, 36); x.fillStyle = '#fff'; for (let i = 0; i < 16; i++) if ((id * 40503 >> i) & 1) x.fillRect(12 + i % 4 * 6, 12 + (i >> 2) * 6, 6, 6); const t = new THREE.CanvasTexture(c); t.magFilter = THREE.NearestFilter; const o = new THREE.Mesh(new THREE.PlaneGeometry(s, s), new THREE.MeshBasicMaterial({ map: t })); o.position.set(...p); f.add(o); };
[[-.187, .615], [.187, .615], [-.187, .455], [.187, .455]].forEach(([x, y], i) => marker(FB, .02, i + 3, [x, y, -.099]));
const SW = [-.18, -.13, -.08, .0, .05, .1].map((x, i) => { cyl(FB, [MAT.red, MAT.gold, MAT.green][i % 3], .012, .012, [x, 1.04, .006], 'z'); box(FB, MAT.black, [.03, .055, .006], [x, .945, .003], null); const n = new THREE.Group(); FB.add(n); const a = reg(new Axis(n, 'hinge', [1, 0, 0], [x, .945, .008], -28 * D2R, 28 * D2R, { name: 'switch', x: 28 * D2R, on: false, toggle: true })); box(n, MAT.red, [.017, .013, .036], [0, 0, .02], a); const lamp = cyl(FB, mat(0x333333), .006, .01, [x, 1.0, .005], 'z'); a.lamp = lamp; a.apply(); return a; });
label(FB, 'ENGINE STATUS', .1, .014, [-.13, 1.07, .0012]); label(FB, 'RETURN CAPSULE', .1, .014, [.05, 1.07, .0012]);
const btnN = new THREE.Group(); FB.add(btnN); box(FB, MAT.gold, [.05, .06, .004], [.17, .945, .002], null); const button = reg(new Axis(btnN, 'slide', [0, 0, -1], [.17, .95, .012], 0, .008, { name: 'button', spring: 0 })); { const o = cyl(btnN, MAT.red, .015, .02, [0, 0, 0], 'z'); col(o, [0, 0, 0], [.014, .01, .014], button); } label(FB, 'INITIATE LAUNCH', .048, .012, [.17, .922, .0045]);
const knobN = new THREE.Group(); FB.add(knobN); const knob = reg(new Axis(knobN, 'hinge', [0, 0, -1], [.1, .862, .0], 0, 270 * D2R, { name: 'knob' })); cyl(knobN, MAT.black, .019, .03, [0, 0, .017], 'z'); box(knobN, MAT.white, [.003, .017, .002], [0, .009, .033], null); turnArrow(FB, .1, .862, .0014, .038, 42, -85); label(FB, 'MODE', .04, .012, [.1, .895, .0012]); label(FB, 'THE MARS SOCIETY', .2, .03, [0, .345, .0012]);

// drawer face
const RY0 = .436, RY1 = .69; wallHole(FA, -.2, .2, RY0, RY1); const drawN = new THREE.Group(); FA.add(drawN); const drawer = reg(new Axis(drawN, 'slide', [0, 0, 1], [0, 0, .002], 0, .34, { name: 'drawer' }));
box(drawN, MAT.white, [.396, .135, .012], [0, RY0 + .069, .006], drawer); box(drawN, MAT.alu, [.38, .01, .34], [0, .445, -.17], drawer); for (const s of [-1, 1]) box(drawN, MAT.alu, [.01, .09, .34], [s * .186, .49, -.17], drawer);
const CW = .20, CD = .12, CH = .12, HB = .075, SLZ = -.15, CL = .008;   // cache size, handle height, slot centre depth, slot clearance per side
for (const s of [-1, 1]) { box(drawN, MAT.green, [.012, .07, CD + .03], [s * (CW / 2 + CL + .006), .485, SLZ], drawer); box(drawN, MAT.green, [CW + 2 * CL, .07, .012], [0, .485, SLZ + s * (CD / 2 + CL + .006)], drawer); }
const DHZ = .055, DHY = RY0 + .07; cyl(drawN, MAT.red, .009, .11, [0, DHY, DHZ]); for (const s of [-1, 1]) cyl(drawN, MAT.red, .007, DHZ - .01, [0, DHY + s * .05, .01 + (DHZ - .01) / 2], 'z'); label(FA, 'ROVER CHALLENGE', .3, .045, [0, .95, .0012]); label(FA, 'SERIES', .15, .045, [0, .895, .0012]); label(FA, 'SAMPLE DRAWER', .2, .025, [0, .72, .0012]);

// service face: valve, key locks, hose port
const valveN = new THREE.Group(); FC.add(valveN); cyl(FC, MAT.steel, .02, .2, [-.13, .97, .035], 'y'); cyl(FC, MAT.steel, .013, .03, [-.13, .97, .06], 'z'); const valve = reg(new Axis(valveN, 'hinge', [0, 0, 1], [-.13, .97, .08], 0, 90 * D2R, { name: 'valve' })); box(valveN, MAT.red, [.14, .02, .012], [.055, 0, 0], valve); label(FC, 'FUEL VALVE', .14, .02, [-.13, 1.1, .0012]); turnArrow(FC, -.13, .97, .0014, .088, 12, 74);
const LOCKS = [[-.02, .82], [.13, .82]]; LOCKS.forEach(([x, y], i) => { cyl(FC, MAT.steel, .016, .012, [x, y, .006], 'z'); cyl(FC, MAT.hole, .0055, .0126, [x, y, .006], 'z'); label(FC, i ? 'ARM' : 'SAFE', .05, .015, [x, y + .045, .0012]); for (const s of [-1, 1]) marker(FC, .01, 11 + i * 2 + s, [x + s * .024, y - .02, .0014]); });
turnArrow(FC, LOCKS[1][0], LOCKS[1][1], .0014, .027, 155, 25);
const PORT = [.05, .60]; cyl(FC, MAT.steel, .024, .05, [PORT[0], PORT[1], .025], 'z'); cyl(FC, MAT.hole, .017, .0505, [PORT[0], PORT[1], .0252], 'z'); label(FC, 'FUEL IN', .1, .02, [PORT[0], PORT[1] + .055, .0012]);
faces.forEach(f => f.updateMatrixWorld(true));

// stands
const stand = (x, z, w, d, h, ry = 0) => { const g = new THREE.Group(); g.position.set(x, 0, z); g.rotation.y = ry; scene.add(g); box(g, MAT.wood, [w, .03, d], [0, h - .015, 0]); for (const a of [-1, 1]) for (const b of [-1, 1]) box(g, MAT.wood, [.03, h - .03, .03], [a * (w / 2 - .03), (h - .03) / 2, b * (d / 2 - .03)], null); col(g, [0, h / 2, 0], [w / 2 - .01, h / 2, d / 2 - .01]); g.updateMatrixWorld(true); return g; };
const ST1 = stand(-2.7, 2.2, .34, .62, .32), cn = V(Math.cos(240 * D2R), 0, Math.sin(240 * D2R)), cr = V(0, 1, 0).cross(cn), hs = cn.clone().multiplyScalar(APO + 1.15).addScaledVector(cr, -1), ST2 = stand(hs.x, hs.z, .22, .22, .42, Math.atan2(-cn.z, cn.x) + Math.PI);
const TANK = V(hs.x + .75, 0, hs.z - .6); { const t = cyl(scene, MAT.dark, .2, .55, [hs.x + .75, .275, hs.z - .6]); label(scene, 'FUEL', .2, .07, [hs.x + .75, .35, hs.z - .395]); }

// ---------- loose objects ----------
const SOCK = V(.075, .035, .035), CATCH = .022;                    // tube socket in the cache: where the tube's middle ends up, and how far off centre it still finds its way in
const OBJ = {}; const obj = (name, o) => { const g = new THREE.Group(); scene.add(g); g.matrixAutoUpdate = false; OBJ[name] = Object.assign({ name, node: g, vy: 0, held: false, seat: null, pts: [] }, o); return g; };
{ const g = obj('cache', { mass: 5, half: V(CW / 2, CH / 2, CD / 2), low: -CH / 2, title: 'Cache box' }); mesh(new THREE.BoxGeometry(CW, CH, CD), MAT.red, g); label(g, 'URC', .1, .05, [0, 0, CD / 2 + .001], '#fff'); label(g, 'URC', .1, .05, [0, 0, -CD / 2 - .001], '#fff').rotation.y = Math.PI; const y = CH / 2 + HB; cyl(g, MAT.black, .0125, .12, [0, y, 0], 'x'); for (const s of [-1, 1]) cyl(g, MAT.black, .008, HB, [s * .055, CH / 2 + HB / 2, 0]); cyl(g, MAT.hole, .015, .003, [.075, CH / 2 + .0005, .035]); cyl(g, MAT.steel, CATCH, .002, [SOCK.x, CH / 2 + .0002, SOCK.z]); OBJ.cache.seg = [V(-.045, y, 0), V(.045, y, 0)]; OBJ.cache.w = .025; for (const a of [-1, 1]) for (const c of [-1, 1]) { OBJ.cache.pts.push(V(a * (CW / 2 - .002), -CH / 2 + .003, c * (CD / 2 - .002))); } }
{ const g = obj('tube', { mass: .03, low: -.06, title: 'Sample tube' }); cyl(g, MAT.glass, .009, .12, [0, 0, 0]); cyl(g, MAT.brass, .0085, .05, [0, -.03, 0]); cyl(g, MAT.blue, .011, .02, [0, .06, 0]); OBJ.tube.seg = [V(0, -.01, 0), V(0, .055, 0)]; OBJ.tube.w = .019; }
{ const g = obj('hose', { mass: .6, low: -.03, title: 'Hose fitting' }); cyl(g, MAT.alu, .029, .06, [0, 0, .015], 'z'); cyl(g, MAT.hole, .0245, .061, [0, 0, .0156], 'z'); cyl(g, MAT.black, .024, .07, [0, 0, -.045], 'z'); OBJ.hose.seg = [V(0, 0, -.078), V(0, 0, 0)]; OBJ.hose.w = .05; OBJ.hose.skew = .8; cyl(g, MAT.black, .019, .05, [0, -.03, -.03]); }
{ const g = obj('key', { mass: .02, low: -.012, title: 'Key' }); cyl(g, MAT.brass, .005, .026, [0, 0, .013], 'z'); mesh(new THREE.BoxGeometry(.011, .032, .036), MAT.gold, g, [0, 0, -.018]); marker(g, .01, 21, [0, 0, -.0362]); g.children[2].rotation.y = Math.PI; OBJ.key.seg = [V(0, 0, -.03), V(0, 0, -.012)]; OBJ.key.w = .011; OBJ.key.flat = true; }
const RACK = V(0, .32, -.22).add(ST1.position); { const g = new THREE.Group(); g.position.set(0, .32, -.22); ST1.add(g); box(g, MAT.black, [.05, .055, .05], [0, .0275, 0], null); }
const hoseLine = new THREE.Mesh(new THREE.BufferGeometry(), MAT.black); hoseLine.castShadow = true; scene.add(hoseLine);

// grabbable features. seg in node coordinates, w = width the jaws close to
const GRAB = [
  ...Object.values(OBJ).map(o => ({ free: o, node: o.node, get seg() { return o.seg; }, w: o.w, flat: o.flat, skew: o.skew, title: o.title })),
  { axis: () => latch.x > 80 * D2R ? door : latch, node: latchN, seg: [V(.03, 0, .034), V(.075, 0, .034)], w: .016, title: 'Door latch' },
  { axis: () => drawer, node: drawN, seg: [V(0, DHY - .04, DHZ), V(0, DHY + .04, DHZ)], w: .018, title: 'Drawer handle' },
  { axis: () => valve, node: valveN, seg: [V(.06, 0, 0), V(.115, 0, 0)], w: .02, title: 'Valve handle' },
  { axis: () => knob, twist: true, node: knobN, seg: [V(0, 0, .022), V(0, 0, .026)], w: .038, title: 'Knob' }];

// ---------- state ----------
const S = { q: null, v: [0, 0, 0, 0, 0, 0], open: 60 * D2R, tgt: null, hold: null, pose: { x: -3.3, z: .25, yaw: 0 }, drv: [0, 0], contact: 0, contactT: 0, held: null, typed: '', auto: null, t: 0, running: false, penal: 0, drops: 0, slow: false, latency: 0, aim: 1.5, speed: 1, done: {}, goal: null, sing: 0, kbTouch: 0, spin: K.wheels.map((_, i) => i * .7) };
const LAUNCH = ['MIZZOU', 'ROVER', 'TIGER', 'MARS', 'UTAH', 'LANDER', 'ORBIT', 'DUST'];
const POSES = { rest: [.153, 184, -148, 90, -70, 0], ready: [.153, 100, -125, 0, 25, 0], ground: [.153, -4, -78, 0, 22, 0] };
const toQ = p => p.map((x, i) => i ? x * D2R : x);
let T, TW, toolR, padW, tipW;                                       // link transforms (rover frame), tool matrix
function fkAll() { T = fk(S.q); toolR = T[5].clone().multiply(TOOL0); }
// Rocker-bogie: each rocker carries a rear wheel and a bogie with the middle and front wheels. The differential bar makes the two rockers turn
// equal and opposite about the body. Six unknowns (body height, pitch, roll, rocker split, two bogie angles) for six wheels on the ground.
const WH = K.wheels.map(c => ({ c: V(...c), R: c[2] > 0, bog: c[0] > -.3 })), SUS = { stop: [0, 0], up: [], u: [-K.ground, 0, 0, 0, 0, 0], y: K.wheels.map(() => 0) }, ZA = V(0, 0, 1);
// Hard stops of the bogie on its rocker, degrees from level: `up` = front wheel up, `down` = front wheel down. The CAD parts first touch at 138 up
// (front wheel motor against the rocker arm) and 182 down (same motor from the other side); build/fold.py measures it. The rest swings past in its own plane.
const BOGIE = { up: 135, down: 180 };
const linkM = u => { const rk = s => new M4().makeRotationZ(s * u[3]), bg = (m, a) => m.clone().multiply(rotAbout(V(K.bogie[0], K.bogie[1], 0), ZA, a)), l = rk(-1), q = rk(1); return { rkL: l, rkR: q, bgL: bg(l, u[4]), bgR: bg(q, u[5]) }; };
const bodyQ = u => new THREE.Quaternion().setFromEuler(new THREE.Euler(u[2], S.pose.yaw, u[1], 'YZX'));
function wheelAt(u) { const L = linkM(u), q = bodyQ(u); return WH.map(w => w.c.clone().applyMatrix4(L[(w.bog ? 'bg' : 'rk') + (w.R ? 'R' : 'L')]).applyQuaternion(q).add(V(S.pose.x, u[0], S.pose.z))); }
// stop[k] (left, right): 0 = the bogie swings freely, 1 / -1 = it rests on its up / down stop. On a stop the rocker and bogie act as one rigid link, so
// three wheels can't all follow the ground: on the up stop the middle wheel lifts off, on the down stop the front one does.
const LIFT = [[4, 5], [0, 1]];                                     // [middle, front] wheel of the left and right side, as numbered in WH
function settleOn(u0, stop, res) {                                 // Newton on the wheels that touch, with the free angles only
  const free = [0, 1, 2, 3], off = []; let u = u0.slice(); stop.forEach((s, k) => { if (!s) free.push(4 + k); else { u[4 + k] = (s > 0 ? BOGIE.up : -BOGIE.down) * D2R; off.push(LIFT[k][s > 0 ? 0 : 1]); } });
  const on = [0, 1, 2, 3, 4, 5].filter(i => !off.includes(i)), big = e => Math.max(...on.map(i => Math.abs(e[i]))); let e = res(u);
  let e4 = [9, 9, 9, 9]; for (let it = 0; it < (WORLD ? 24 : 12) && big(e) > (WORLD ? 1e-4 : 2e-6); it++) { if (WORLD) { if (big(e) > .8 * e4[0]) break; e4 = [...e4.slice(1), big(e)]; } const J = free.map(k => { const v = u.slice(); v[k] += 1e-5; return res(v).map((x, i) => (x - e[i]) / 1e-5); }), A = on.map(i => J.map(c => c[i])), d = solve(A, on.map(i => -e[i])), m = Math.min(1, .25 / Math.max(...d.map(Math.abs), 1e-9)); { const go = f => { const v = u.slice(); free.forEach((k, n) => { v[k] += d[n] * f; }); return [v, res(v)]; }; let b = go(m);
      if (WORLD) for (let f = m / 2, n = 0; n < 5 && big(b[1]) > big(e) * .9; n++, f /= 2) { const t = go(f); if (big(t[1]) < big(b[1])) b = t; }   // sharp edges: shorter steps until it gets better
      [u, e] = b; } }
  if (!u.every(Number.isFinite) || !u.slice(1, 4).every(x => Math.abs(x) < (WORLD ? 1.25 : .9)) || big(e) >= (WORLD ? .008 : .004) || off.some(i => e[i] < -.001)) return null;   // a lifted wheel may hang above the ground, not in it
  return { u, err: big(e), off, over: [0, 1].map(k => stop[k] ? 0 : u[4 + k] > BOGIE.up * D2R ? 1 : u[4 + k] < -BOGIE.down * D2R ? -1 : 0) };
}
const flat = () => [(WORLD ? WORLD.h(S.pose.x, S.pose.z) : 0) - K.ground, 0, 0, 0, 0, 0];
function suspend() {
  const fx = Math.cos(S.pose.yaw), fz = -Math.sin(S.pose.yaw), res = u => wheelAt(u).map(p => p.y - ride(p.x, p.z, fx, fz)); let r = null, stop = [0, 0];
  for (const u0 of [SUS.u, flat()]) {
    const todo = [[0, 0]], seen = {}; if (SUS.stop.some(Boolean)) todo.push(SUS.stop);   // free swing first, then with one or both bogies resting on a stop
    for (let n = 0; n < todo.length && !r; n++) { stop = todo[n]; if (seen[stop]) continue; seen[stop] = 1; r = settleOn(u0, stop, res); const o = r ? r.over : [0, 0], t = stop.map((s, k) => s || o[k]);
      if (r && !o.some(Boolean)) break; r = null; for (const v of [t, [t[0], 0], [0, t[1]]]) if (v.some(Boolean)) todo.push(v); }
    if (r) break; }
  SUS.bad = !r; if (r) { SUS.u = r.u; SUS.err = r.err; SUS.stop = stop; SUS.up = r.off; } SUS.y = wheelAt(SUS.u).map(p => p.y);
}
// ---------- tipping: the rover rolls over once its weight is outside its wheels ----------
const BELLY = []; for (const x of [-.45, -.3, -.16, 0, .12]) for (const z of [-.3, -.15, 0, .15, .3]) BELLY.push(V(x, -.127, z));
const bellyPen = () => { let m = 0; for (const b of BELLY) { const p = b.clone().applyMatrix4(rover.matrixWorld); m = Math.max(m, Math.max(terr(p.x, p.z), legY(p.x, p.z)) - p.y); } return m; };
const MASS = K.rover.m + K.links.reduce((a, l) => a + l.m, 0), com = () => { const c = V(...K.rover.c).multiplyScalar(K.rover.m); K.links.forEach((l, i) => { const p = V(...l.c); if (i) p.applyMatrix4(T[i - 1]); c.addScaledVector(p, l.m); }); return c.divideScalar(MASS); };   // rover frame
const rough = () => Math.max(...SUS.y) > K.wheelR + .1;
const EDG = { out: V(), h: 0, m: 0 }; function margin() {                                                // how far the weight is inside the outline of the wheels, m
  const c = com().applyMatrix4(rover.matrixWorld), P = wheelAt(SUS.u).filter((_, i) => !SUS.up.includes(i)), n = P.length; let m = 9;   // a lifted wheel holds nothing up
  for (let i = 0; i < n; i++) for (let j = 0; j < n; j++) { if (i == j) continue; const ex = P[j].x - P[i].x, ez = P[j].z - P[i].z, L = Math.hypot(ex, ez), d = q => (ex * (q.z - P[i].z) - ez * (q.x - P[i].x)) / L; if (P.every((q, k) => k == i || k == j || d(q) > -1e-6)) { const v = d(c); if (v < m) { m = v; EDG.out.set(ez / L, 0, -ex / L); EDG.h = c.y - (P[i].y + P[j].y) / 2 + K.wheelR; EDG.m = v; } } } return m;
}
let B = null; const INERT = V(6, 9, 8);
function tip() {
  letGo(); if (S.auto) stopAuto(); S.goto = null; S.flip = 1; const c = com(), L = linkM(SUS.u), pts = [], add = (p, r) => pts.push([p.sub(c), r]);
  for (const w of WH) { const m = L[(w.bog ? 'bg' : 'rk') + (w.R ? 'R' : 'L')]; for (let k = 0; k < 12; k++) for (const z of [-.05, .05]) add(w.c.clone().add(V(K.wheelR * Math.cos(k * Math.PI / 6), K.wheelR * Math.sin(k * Math.PI / 6), z)).applyMatrix4(m), 0); }
  for (const x of [-.451, .125]) for (const y of [-.127, .163]) for (const z of [-.306, .312]) add(V(x, y, z), 0); for (const s of SPOTS) if (s && !s.claw) add(s.p.clone(), .03); for (const [i, p, r] of SPH) add(p.clone().applyMatrix4(T[i]), r);
  const f = V(Math.cos(S.pose.yaw), 0, -Math.sin(S.pose.yaw)).multiplyScalar(S.drv[0] * (S.climb || 1)); B = { c, pts, p: c.clone().applyMatrix4(rover.matrixWorld), q: rover.quaternion.clone(), v: f, w: V(), t: 0, still: 0 }; { const { out, h, m } = EDG, a = Math.max(0, m), dh = Math.hypot(h, a) - h, w = 1.3 * Math.sqrt(2 * 9.81 * dh * MASS / (MASS * (h * h + a * a) + 7)) + .05; B.w = V(0, 1, 0).cross(out).multiplyScalar(w); B.v = B.w.clone().cross(V(0, h, 0).addScaledVector(out, -a)); }   // the bounce that carries it over
  S.drv = [0, 0]; say('Tipping over', 1);
}
function tumble(dt) {                                              // one rigid body with springy, rubbing contact points against the ground, the rocks and the lander
  const h = dt / 8, b = B; for (let n = 0; n < 8; n++) { const F = V(0, -9.81 * MASS, 0), M = V();
    const touch = (r, nn, d) => { const vel = b.w.clone().cross(r).add(b.v), vn = vel.dot(nn), fn = Math.max(0, 4e4 * Math.min(d, .05) - 700 * vn), t = vel.addScaledVector(nn, -vn), L = t.length(), f = nn.clone().multiplyScalar(fn); if (L > 1e-6) f.addScaledVector(t, -Math.min(.75 * fn, 500 * L) / L); F.add(f); M.add(r.clone().cross(f)); };
    for (const [l, rad] of b.pts) { const r = l.clone().applyQuaternion(b.q), x = r.x + b.p.x, y = r.y + b.p.y, z = r.z + b.p.z, g = terr(x, z); if (g + rad > y) { const nn = g > 0 || WORLD ? V((terr(x - .01, z) - terr(x + .01, z)) / .02, 1, (terr(x, z - .01) - terr(x, z + .01)) / .02).normalize() : V(0, 1, 0); touch(r, nn, (g + rad - y) * nn.y); }
      const R = Math.hypot(x, z); if (R < APO + rad && y < 1.4) touch(r, V(x / R, 0, z / R), APO + rad - R); }
    b.v.addScaledVector(F, h / MASS); const qi = b.q.clone().invert(); M.applyQuaternion(qi); M.set(M.x / INERT.x, M.y / INERT.y, M.z / INERT.z).applyQuaternion(b.q); b.w.addScaledVector(M, h).multiplyScalar(1 - .5 * h); b.p.addScaledVector(b.v, h); const a = b.w.length(); if (a > 1e-9) b.q.premultiply(new THREE.Quaternion().setFromAxisAngle(b.w.clone().divideScalar(a), a * h)).normalize(); }
  rover.quaternion.copy(b.q); rover.position.copy(b.p).sub(b.c.clone().applyQuaternion(b.q)); rover.updateMatrixWorld(true); const e = new THREE.Euler().setFromQuaternion(b.q, 'YZX'); S.pose = { x: rover.position.x, z: rover.position.z, yaw: e.y }; S.att = [e.z, e.x];
  b.t += dt; b.still = b.v.length() < .06 && b.w.length() < .12 ? b.still + dt : 0; if (b.still < .5 && b.t < 8) return; const up = V(0, 1, 0).applyQuaternion(b.q).y; if (up > .6) { const o = SUS.u; SUS.u = [rover.position.y, e.z, e.x, o[3], o[4], o[5]]; syncRover(); if (!SUS.bad && bellyPen() < .03) { S.flip = 0; S.belly = bellyPen(); S.tipOk = true; anchor(); say('Back on its wheels. Lucky'); return; } }
  S.flip = 2; $('flip').style.display = '';
}
function upright() {                                               // a teammate walks out and puts it back on its wheels near where it fell
  if (S.flip != 2) return; const p = S.pose, q = S.q.slice(); SUS.u = flat(); let ok = false; if (WORLD) WORLD.lq = WORLD.fall = null; for (let d = 0; d < 4 && !ok; d += .15) for (let a = 0; a < 16 && !ok; a++) { S.pose = { x: p.x + d * Math.cos(a * .3927), z: p.z + d * Math.sin(a * .3927), yaw: p.yaw }; if (blocked(2)) continue; if (WORLD) SUS.u = flat(); syncRover(); fkAll(); ok = !SUS.bad && (WORLD ? margin() > .3 && bellyPen() < .005 : !rough()) && resolve() < .005; if (!ok) S.q = q.slice(); } S.edge = 0;
  if (!ok) { S.pose = WORLD ? { ...WORLD.start } : { x: -3.3, z: .25, yaw: 0 }; SUS.u = flat(); S.q = toQ(POSES.rest); syncRover(); fkAll(); } S.v = [0, 0, 0, 0, 0, 0]; S.drv = [0, 0]; S.flip = S.belly = S.contactT = 0; S.climb = 1; S.t += 30; anchor(); $('flip').style.display = 'none'; WORLD ? say('Back on its wheels') : say('Back on its wheels: 30 s penalty', 1);
}
function syncRover() { suspend(); seatRover(); }
function seatRover() { rover.position.set(S.pose.x, SUS.u[0], S.pose.z); rover.quaternion.copy(bodyQ(SUS.u)); rover.updateMatrixWorld(true); }
const phiMax = 60 * D2R, gap = phi => 2 * .055 * Math.sin(phi);     // clear opening between the pads
function linkage(phi) {                                            // left side of the claw, (u, y) in mm relative to the CAD: pads stay parallel
  const Dp = [-5.25 - 55 * Math.sin(phi), 40.54 + 55 * Math.cos(phi)], C = [Dp[0] - 26.49, Dp[1] - 14.08], A = [-24, 11.04], dx = C[0] - A[0], dy = C[1] - A[1], d = Math.hypot(dx, dy), a = (900 + d * d - 60 * 60) / (2 * d), h = Math.sqrt(Math.max(0, 900 - a * a)), B = [A[0] + (a * dx - h * dy) / d, A[1] + (a * dy + h * dx) / d];
  return { Dp, C, A, B };
}
const L0 = linkage(0), ang = (a, b) => Math.atan2(b[1] - a[1], b[0] - a[0]);
function placeArm() {
  G.base.matrix.identity(); ['car', 'sh', 'fork', 'fore', 'wrist', 'claw'].forEach((n, i) => { G[n].matrix.copy(T[i]); G[n].matrixWorldNeedsUpdate = true; });
  const L = linkM(SUS.u), sg = (n, m) => { G[n].matrix.copy(m); G[n].matrixWorldNeedsUpdate = true; }; for (const n in L) sg(n, L[n]); const pull = .148 * SUS.u[3];
  sg('dif', rotAbout(V(-.189, 0, 0), V(0, 1, 0), pull / .28)); sg('rodR', new M4().makeTranslation(pull, 0, 0)); sg('rodL', new M4().makeTranslation(-pull, 0, 0));
  WH.forEach((w, i) => sg('wh' + i, L[(w.bog ? 'bg' : 'rk') + (w.R ? 'R' : 'L')].clone().multiply(rotAbout(w.c, ZA, S.spin[i]))));
  const l = linkage(S.open), d = V(0, -.0684, -.99766), ax = d.clone().cross(V(1, 0, 0)), pt = (p, s) => V(K.j[4].p[0] * 0 + (2300 + p[1] - 1016.95) / 1000, CY, CZ).addScaledVector(d, s * p[0] / 1000);
  for (const [sd, s] of [['L', 1], ['R', -1]]) {
    const R = (p0, a) => rotAbout(pt(p0, s), ax, s * a), mv = (p0, p1, a) => { const x = pt(p1, s).sub(pt(p0, s)); return new M4().makeTranslation(x.x, x.y, x.z).multiply(R(p0, a)); };
    const set = (n, m) => { G[n + sd].matrix.multiplyMatrices(T[5], m); G[n + sd].matrixWorldNeedsUpdate = true; };
    set('base', R(l.A, ang(l.A, l.B) - ang(L0.A, L0.B))); set('fol', mv(L0.B, l.B, ang(l.B, l.C) - ang(L0.B, L0.C))); set('pha', R([-5.25, 40.54], S.open)); set('fin', mv(L0.Dp, l.Dp, 0));
  }
}

// ---------- contact ----------
const SPH = [];                                                    // [link index, point at the zero pose, radius, kind]
const X = (i, x, y, z, r, k = '') => SPH.push([i, V(x, y, z), r, k]);
X(5, 1.315, CY, CZ, .034); X(5, 1.27, CY, CZ, .034); X(5, 1.20, CY, CZ, .036); X(4, 1.14, .33, .165, .055); X(4, 1.20, .335, .165, .05); for (const x of [.8, .9, 1.0, 1.09]) X(3, x, CY, CZ - .01, .046); X(2, .70, .30, .165, .06); X(1, .691, .30, .27, .062); X(1, .691, .30, .13, .05); X(1, .58, .30, .165, .07); X(1, .45, .30, .165, .08);
const ROVBOX = [col(rover, [-.163, .018, .003], [.288, .145, .309]), col(rover, [.5, -.28, .48], [.24, .15, .06]), col(rover, [.5, -.28, -.48], [.24, .15, .06]), col(rover, [-.1, -.28, .46], [.29, .15, .07]), col(rover, [-.1, -.28, -.46], [.29, .15, .07])]; ROVBOX.forEach(b => b.self = true);
function spheres() {
  const o = [], y = V(1, 0, 0), W0 = rover.matrixWorld;
  const g = gap(S.open) / 2, back = .055 * (1 - Math.cos(S.open));
  for (const s of [-1, 1]) for (const [dx, r] of [[0, .0068], [-.022, .0068], [-.05, .008]]) for (const f of dx ? [0] : [-.0035, .0035]) o.push([5, V(TIPX - .0068 - back + dx, 0, 0).add(V(0, CY, CZ)).add(V(0, .0684, .99766).multiplyScalar(s * (g * (dx < -.04 ? .6 : 1) + .0052))).add(V(0, .99766, -.0684).multiplyScalar(f)), r, 'tip']);
  for (const p of SPH) o.push(p);
  const h = S.held && S.held.free; if (h && !h.in) { const inv = T[5].clone().invert().multiply(W0.clone().invert()); for (const p of h.pts) o.push([5, p.clone().applyMatrix4(h.node.matrixWorld).applyMatrix4(inv), .003, 'load']);
    if (h.name == 'tube') TUBEPTS.forEach((p, i) => o.push([5, p.clone().applyMatrix4(h.node.matrixWorld).applyMatrix4(inv), TUBER, i ? 'tube' : 'tubeEnd'])); }
  return o;
}
const _i = new M4(), _p = V(), _c = V();
const TUBER = .009, TUBEPTS = [-.051, -.02, .01].map(y => V(0, y, 0));   // the carried sample tube as spheres, the bottom one first
function tubeHit(p, r, end) {                                      // carried tube against the cache box. Its bottom end may go down the socket, and then stays in it
  const b = OBJ.cache, l = p.clone().applyMatrix4(_i.copy(b.node.matrixWorld).invert()), dx = l.x - SOCK.x, dz = l.z - SOCK.z, d = Math.hypot(dx, dz), deep = CH / 2 + r - l.y;
  if (Math.abs(l.x) < CW / 2 && Math.abs(l.z) < CD / 2 && l.y > -CH / 2 && deep > 0) { const under = SOCK.y - .06 + r - l.y; if (end && d < .03 && under > 0) return [V(0, 1, 0).transformDirection(b.node.matrixWorld), under]; if (d < .008 || !end && d < .03) return null; if (deep > .012 && d < .03) return [V(-dx / d, 0, -dz / d).transformDirection(b.node.matrixWorld), d - .008]; if (d < CATCH) return [V(-dx / d * .85, .53, -dz / d * .85).transformDirection(b.node.matrixWorld), Math.min(deep, d - .008)]; }   // the ring leads it in
  return hit({ node: b.node, c: V(), h: b.half }, p, r);
}
function hit(c, p, r) {                                            // sphere against a box: [normal out of the box, overlap]
  _i.copy(c.node.matrixWorld).invert(); _p.copy(p).applyMatrix4(_i).sub(c.c); const h = c.h; if (Math.abs(_p.x) > h.x + r || Math.abs(_p.y) > h.y + r || Math.abs(_p.z) > h.z + r) return null;
  _c.set(clamp(_p.x, -h.x, h.x), clamp(_p.y, -h.y, h.y), clamp(_p.z, -h.z, h.z)); const d = _p.clone().sub(_c), L = d.length(); let n, pen;
  if (L > 1e-7) { if (L >= r) return null; n = d.divideScalar(L); pen = r - L; } else { const a = [h.x - Math.abs(_p.x), h.y - Math.abs(_p.y), h.z - Math.abs(_p.z)], k = a.indexOf(Math.min(...a)); n = V(); n.setComponent(k, Math.sign(_p.getComponent(k)) || 1); pen = r + a[k]; }
  return [n.transformDirection(c.node.matrixWorld), pen];
}
function swing(c, p, r) {                                          // the unlatched door gives way to whatever touches it, from either side
  const l = p.clone().applyMatrix4(_i.copy(doorN.matrixWorld).invert()), z = l.z - (c.mover == latch ? .034 : .004), d = -(Math.sign(z) || 1) * clamp((r + (c.mover == latch ? .007 : .004) - Math.abs(z) + 1e-4) / Math.max(.06, l.x), 0, .12), m = door.set(door.x + d); door.hit = 1; return Math.abs(m) >= Math.abs(d) * .5;
}
function resolve() {                                               // push the arm out of whatever it overlaps; returns what is left
  let left = 0, sp = spheres(), W0 = rover.matrixWorld, Wi = W0.clone().invert(); const heldAx = S.held ? S.held.ax : S.lock && S.closing && S.lock.g.axis && S.lock.g.axis();
  const near = COL.filter(c => c.on), grip = S.lock && S.closing && !S.moving && !S.held;   // closing on a locked object: a fingertip brushing its neighbour must not stop the grip
  for (let it = 0; it < 6; it++) {
    let best = null; left = 0;
    for (const [i, p0, r, kind] of sp) { const p = p0.clone().applyMatrix4(T[i]).applyMatrix4(W0);
      if (kind == 'tube' || kind == 'tubeEnd') { const h = tubeHit(p, r, kind == 'tubeEnd'); if (h && h[1] > Math.max(left, 2e-5)) { left = h[1]; best = [p, h[0], h[1], i, kind]; } continue; }
      const gy = terr(p.x, p.z); if (p.y - gy < r) { const pen = r - p.y + gy; if (pen > left) { left = pen; best = [p, V(0, 1, 0), pen, i, kind]; } }
      for (const c of near) { if (c.self && (i < 2 || kind == 'load') || grip && kind == 'tip') continue; if (heldAx && c.mover && (c.mover == heldAx || c.mover == door || c.mover == latch)) continue; const h = hit(c, p, r); if (!h || h[1] < 2e-5) continue; if (kind == 'load' && h[1] > .05) continue;
        if ((c.mover == door || c.mover == latch) && !door.locked()) { if (swing(c, p, r)) continue; } else if (c.mover && c.mover.push(p, h[0], h[1])) { S.contactT = .1; continue; } if (h[1] > left) { left = h[1]; best = [p, h[0], h[1], i, kind, c]; } } }
    if (!best) return 0;
    const pr = best[0].clone().applyMatrix4(Wi), n = best[1].clone().transformDirection(Wi), J = jac(T, pr), d = Math.min(best[2], .02); let dq;
    if (best[3] == 5) { const w = .3; dq = dls([0, 1, 2, 3, 4, 5].map(r => J.map(c => r < 3 ? c[0].getComponent(r) : c[1].getComponent(r - 3) * w)), [n.x * d, n.y * d, n.z * d, 0, 0, 0], [1, 1, 1, 1, 1, 1], .008); }   // claw: straight back out, so it doesn't creep sideways
    if (!dq || it > 3) dq = dls([J.map((c, k) => k <= best[3] ? c[0].dot(n) : 0)], [d], [1, 1, 1, .6, 1, .6], .01);
    for (let k = 0; k < 6; k++) S.q[k] = clamp(S.q[k] + dq[k], ...LIM[k]); fkAll(); S.contact = Math.max(S.contact, best[2]); S.contactT = .15;
  }
  return left;
}

// ---------- gripping ----------
const segNear = (a, b, p) => { const d = b.clone().sub(a), t = clamp(p.clone().sub(a).dot(d) / Math.max(d.lengthSq(), 1e-9), 0, 1); return a.clone().addScaledVector(d, t); };
function candidate() {
  const Tw = rover.matrixWorld.clone().multiply(toolR), inv = Tw.clone().invert(), pad = V().setFromMatrixPosition(Tw).addScaledVector(V(1, 0, 0).transformDirection(Tw), -.055 * (1 - Math.cos(S.open))); let best = null;
  for (const g of GRAB) { const m = g.node.matrixWorld, a = g.seg[0].clone().applyMatrix4(m), b = g.seg[1].clone().applyMatrix4(m), c = segNear(a, b, pad), l = c.clone().applyMatrix4(inv); l.x += .055 * (1 - Math.cos(S.open)); const dir = b.clone().sub(a).normalize().transformDirection(inv);
    if (g.free && g.free.seat && g.free.seat.lockIn) continue; const e = g.free ? .009 : 0; if (Math.abs(dir.z) > (g.skew || .55) && !g.twist) continue; if (l.x < -.035 - e || l.x > .012 + e || Math.abs(l.y) > .012 + e || Math.abs(l.z) > gap(S.open) / 2 + .004) continue; if (gap(S.open) < g.w - .002) continue;
    if (g.flat && Math.abs(V(1, 0, 0).transformDirection(m).transformDirection(inv).z) < .8) continue;
    const d = l.length(); if (!best || d < best.d) best = { g, d, c }; }
  return best;
}
function grab(c) {
  const g = c.g, ax = g.axis && g.axis(), Tw = rover.matrixWorld.clone().multiply(toolR); S.held = { g, free: g.free, ax, twist: g.twist, w: g.w };
  if (g.free) { const o = g.free; o.held = true; o.vy = 0; const l = c.c.clone().applyMatrix4(Tw.clone().invert()), sh = V(0, 0, 1).transformDirection(Tw).multiplyScalar(-l.z);   // the jaws centre it
    if (!o.in) o.node.matrixWorld.premultiply(new M4().makeTranslation(sh.x, sh.y, sh.z)); S.held.rel = Tw.clone().invert().multiply(o.node.matrixWorld); if (o.seat) { if (!o.in) o.seat = null; } }
  else { S.held.local = c.c.clone().applyMatrix4(g.node.matrixWorld.clone().invert()); S.held.x0 = ax.x; S.held.up = V(0, 1, 0).transformDirection(Tw); S.held.off = V().setFromMatrixPosition(Tw).sub(c.c).applyMatrix4(new M4().extractRotation(Tw).invert()); }
  say('Holding: ' + (ax == door ? 'door' : g.title));
}
// Green dot = it will grip. Closing locks onto the object; the lock lasts until the claw opens or is moved off it.
// The pads swing forward and the gap shrinks as the claw closes, so with hands off the arm backs up and centres itself on the object.
function keepLock(cl, op) {
  if (op || S.held || S.auto || S.goto) return S.lock = null; if (!S.lock) { if (!cl || !S.cand) return; S.lock = { g: S.cand.g, x0: null }; }
  const k = S.lock, Tw = rover.matrixWorld.clone().multiply(toolR), back = .055 * (1 - Math.cos(S.open)), pad = V(-back, 0, 0).applyMatrix4(Tw), m = k.g.node.matrixWorld, c = segNear(k.g.seg[0].clone().applyMatrix4(m), k.g.seg[1].clone().applyMatrix4(m), pad), l = c.clone().applyMatrix4(Tw.invert()); l.x += back;
  if (l.x < -.075 || l.x > .03 || Math.abs(l.y) > .03 || Math.abs(l.z) > gap(S.open) / 2 + .02 || k.g.free && k.g.free.seat && k.g.free.seat.lockIn) return S.lock = null;
  k.c = c; k.d = l.length(); if (!cl) return; if (S.moving) { k.x0 = null; return; } k.x0 ??= l.x;
  const ez = Math.sign(l.z) * Math.max(0, Math.abs(l.z) - Math.max(0, gap(S.open) - k.g.w) / 2), ex = Math.min(0, l.x - k.x0); if (!ez && !ex) return;
  const d = V().setFromMatrixPosition(S.tgt).sub(V().setFromMatrixPosition(toolR)), R = new M4().extractRotation(toolR), t = d.applyMatrix4(R.clone().invert()); if (ez) t.z = ez; if (ex) t.x = ex; S.tgt.setPosition(t.applyMatrix4(R).add(V().setFromMatrixPosition(toolR)));
}
function letGo(why) {
  const h = S.held; if (!h) return; S.held = null; if (h.free) { const o = h.free; o.held = false; if (!o.in) settle(o); } if (why) say(why, 1);
}
function tubeHome(h, o) {                                          // a carried tube clicks home once its end is in the socket. One picked up out of the socket has to clear the lid first
  const l = V(0, -.06, 0).applyMatrix4(o.node.matrixWorld).applyMatrix4(_i.copy(OBJ.cache.node.matrixWorld).invert()), deep = CH / 2 - l.y, d = Math.hypot(l.x - SOCK.x, l.z - SOCK.z);
  if (deep <= 0) h.over = true; else if (deep < CH && d < .03 && (h.over ? deep > .015 && d < .015 : d > .012) && intoSocket(o)) { S.held = null; o.held = false; say(h.over ? 'Sample tube clicked in. Open the claw' : 'Lift the tube straight out'); }
}
const pull = [];                                                   // constraint corrections for the arm this step
function followHeld(dt) {
  const h = S.held; if (!h) return; const Tw = rover.matrixWorld.clone().multiply(toolR), pad = V().setFromMatrixPosition(Tw);
  if (h.free) { const o = h.free; if (o.in) return slotted(o, Tw); o.node.matrixWorld.multiplyMatrices(Tw, h.rel); o.node.matrix.copy(o.node.matrixWorld); if (o.name == 'key' || o.name == 'hose') tryEnter(o); if (o.name == 'tube') tubeHome(h, o); return; }
  const a = h.ax, want = pad.clone().sub(h.off.clone().applyMatrix4(new M4().extractRotation(Tw))), cur = h.local.clone().applyMatrix4(h.g.node.matrixWorld);
  if (h.twist) { const d = a.wdir(), up = V(0, 1, 0).transformDirection(Tw), pj = v => v.clone().addScaledVector(d, -v.dot(d)).normalize(), u0 = pj(h.up), u1 = pj(up); a.set(a.x + Math.atan2(u0.clone().cross(u1).dot(d), u0.dot(u1))); h.up = up; }
  else if (!(a.locked && a.locked())) { if (a.kind == 'slide') a.set(a.x + want.clone().sub(cur).dot(a.wdir())); else { const d = a.wdir(), p = a.wpiv(), pj = v => { const r = v.clone().sub(p); return r.addScaledVector(d, -r.dot(d)); }, r0 = pj(cur), r1 = pj(want); a.set(a.x + Math.atan2(r0.clone().cross(r1).dot(d), r0.dot(r1))); } }
  const now = h.local.clone().applyMatrix4(h.g.node.matrixWorld), e = now.sub(want), L = e.length(); if (L > .05) return letGo('Slipped off the ' + (a == door ? 'door' : h.g.title.toLowerCase())); if (L > .0005) { pull.push(e); if (L > .004) { S.contactT = .1; S.contact = Math.max(S.contact, L); } }
}
// key and hose slide along an axis once they start to enter
const HOLES = { key: LOCKS.map(([x, y], i) => ({ f: FC, p: V(x, y, .012), id: i, depth: .024, lat: .011, tilt: 30, roll: true })), hose: [{ f: FC, p: V(...PORT, .05), id: 0, depth: .035, lat: .03, tilt: 35 }] };
const holeM = h => h.f.matrixWorld.clone().multiply(new M4().makeRotationY(Math.PI)).premultiply(new M4()).setPosition(h.p.clone().applyMatrix4(h.f.matrixWorld));   // z into the lander
function tryEnter(o) {
  if (o.cool > 0) return; const nose = o.name == 'key' ? .026 : .045;
  for (const h of HOLES[o.name]) { const H = holeM(h), rel = H.clone().invert().multiply(o.node.matrixWorld), tip = V(0, 0, nose).applyMatrix4(rel), z = V(0, 0, 1).transformDirection(rel), y = V(0, 1, 0).transformDirection(rel); if (tip.z < -.003 || tip.z > .02) { o.hint = tip.z < 0 && tip.z > -.06 ? Math.hypot(tip.x, tip.y) : null; continue; }
    if (Math.hypot(tip.x, tip.y) < h.lat && z.z > Math.cos(h.tilt * D2R) && (!h.roll || Math.abs(Math.atan2(-y.x, y.y)) < .6)) { o.in = h; o.d = Math.max(0, tip.z); o.tw = 0; o.up = null; if (o.name == 'hose') { poseIn(o); S.held.rel = rover.matrixWorld.clone().multiply(toolR).invert().multiply(o.node.matrixWorld); } say(o.title + ' started: push in'); return; }
    if (o.name == 'key' && Math.hypot(tip.x, tip.y) < h.lat && tip.z > .002) say(z.z > Math.cos(h.tilt * D2R) ? 'Roll the key upright to fit the lock' : 'Point the key straighter at the lock', 1);
    // blunt hit on the face or port rim
    if (Math.hypot(tip.x, tip.y) < .035) { pull.push(V(0, 0, 1).transformDirection(H).multiplyScalar(-Math.max(0, tip.z))); S.contactT = .1; } }
}
function squareUp(o, Tw, H) {                                      // a key in a lock turns in the jaws until it points straight in, so a tilted claw can still push and turn it. Its roll stays with the claw
  const A = H.clone().invert().multiply(Tw), rel = A.clone().multiply(S.held.rel), z = V(0, 0, 1).transformDirection(rel), t = z.angleTo(V(0, 0, 1)), p = V().setFromMatrixPosition(A), T = v => new M4().makeTranslation(v.x, v.y, v.z);
  if (t > 1e-4) rel.premultiply(T(p.clone().negate())).premultiply(new M4().makeRotationAxis(z.cross(V(0, 0, 1)).normalize(), Math.min(t, .03))).premultiply(T(p));
  if (o.in.id == 1 && o.d > o.in.depth / 2 && o.d < o.in.depth && Math.abs(o.tw) < .12) rel.premultiply(T(V(0, 0, .0003)));   // past halfway into the ARM lock it slides home
  S.held.rel = A.invert().multiply(rel);
}
function slotted(o, Tw) {
  if (o.name == 'key') squareUp(o, Tw, holeM(o.in));
  const h = o.in, H = holeM(h), nose = o.name == 'key' ? .026 : .045, wantM = Tw.clone().multiply(S.held.rel), rel = H.clone().invert().multiply(wantM), tip = V(0, 0, nose).applyMatrix4(rel);
  const turned = Math.abs(o.tw) > (h.id == 1 ? .12 : .35), y = V(0, 1, 0).transformDirection(rel); if (o.name == 'key') { const a = Math.atan2(-y.x, y.y); if (o.d > h.depth - .003) o.tw += clamp(clamp(a < -2.5 ? Math.PI : a, 0, Math.PI / 2) - o.tw, -.06, .06); }
  if (o.name == 'hose' && o.d > h.depth / 2) { o.d = Math.min(h.depth, o.d + .0006); poseIn(o); S.held.rel = Tw.clone().invert().multiply(o.node.matrixWorld); }   // quick-connect: past halfway it clicks home
  else if (!turned) o.d = clamp(tip.z, -.004, h.depth); if (o.d <= -.0035) { o.in = null; o.cool = .3; o.seat = null; say(o.title + ' is out'); return; }
  poseIn(o); const err = V(0, 0, nose).applyMatrix4(o.node.matrixWorld).sub(V(0, 0, nose).applyMatrix4(wantM)); if (err.length() > .04) { S.held = null; o.held = false; say('Lost grip on the ' + o.title.toLowerCase(), 1); return; } if (err.length() > .0005) { pull.push(err); if (err.length() > .003) S.contactT = .1; }
  if (o.name == 'hose' && o.d >= h.depth - .001) { o.seat = { lockIn: true }; S.done.hose || say('Hose connected'); S.done.hose = 1; } if (o.name == 'key' && h.id == 1 && o.tw > 50 * D2R) { S.done.key || say('Second lock turned'); S.done.key = 1; }
}
function poseIn(o) { const nose = o.name == 'key' ? .026 : .045; o.node.matrixWorld.copy(holeM(o.in)).multiply(new M4().makeRotationZ(o.tw || 0)).multiply(new M4().makeTranslation(0, 0, o.d - nose)); o.node.matrix.copy(o.node.matrixWorld); }
function rigid(par, local) { return par.matrixWorld.clone().multiply(local); }
const halfOf = o => o.half || (o.name == 'tube' ? V(.01, .06, .01) : o.name == 'hose' ? V(.029, .03, .06) : V(.006, .012, .03));
// The cache in or on its slot. x, z, yaw = how far off it sits; k = how much of that is left; it stays propped on the slot walls until it fits.
const SLOT = V(0, .45 + CH / 2, SLZ), WALLH = .07, TILT = .12;
function lodge(o) {                                                // false if it is too far off to find its way in
  const r = new M4().copy(drawN.matrixWorld).invert().multiply(o.node.matrixWorld), p = V().setFromMatrixPosition(r).sub(SLOT), u = V(0, 1, 0).transformDirection(r), x = V(1, 0, 0).transformDirection(r), flip = x.x < 0, w = flip ? -1 : 1, yaw = Math.atan2(-x.z * w, x.x * w);
  if (Math.abs(p.x) > .045 || Math.abs(p.z) > .045 || u.y < .75 || Math.abs(yaw) > .56) return false;
  o.seat = { par: drawN, at: SLOT, y: Math.max(0, p.y), flip, x: p.x, z: p.z, yaw, k: 1, a: Math.atan2(u.z, u.y), b: Math.atan2(-u.x, u.y), dx: drawer.x, way: 0, free: Math.abs(p.x) < CL + .006 && Math.abs(p.z) < CL + .006 && Math.abs(yaw) < .28 }; return true;
}
function wiggle(s, dt) {                                           // moving the drawer, or shoving it while it is jammed, works the cache into line
  const go = Math.abs(drawer.x - s.dx) + (drawer.shove || 0), w = Math.abs(s.yaw), ex = Math.abs(s.x) + .06 * w, ez = Math.abs(s.z) + .1 * w, e = Math.max(ex, ez); s.dx = drawer.x; s.way += go;
  if (!s.free) { s.k = Math.max(0, s.k - go * .6 / e); if (e * s.k <= CL) s.free = true; } else s.k = Math.max(0, s.k - 5 * dt);
  const prop = v => !s.free && Math.abs(v) * s.k > CL ? Math.sign(v) * TILT : 0, j = s.free ? 0 : .022 * Math.sin(s.way * 260), a = -prop(s.z), b = prop(s.x), to = s.free ? 0 : WALLH - (a ? .068 * TILT : 0) - (b ? .108 * TILT : 0), ease = (v, t, r) => v + clamp(t - v, -r * dt, r * dt);
  s.a = ease(s.a, a, 2.5); s.b = ease(s.b, b + j, 2.5); s.y = ease(s.y, to, .5);
}
const seatM = s => { const m = new M4().makeRotationY((s.flip ? Math.PI : 0) + (s.yaw || 0) * (s.k || 0)); if (s.k !== undefined) m.premultiply(new M4().makeRotationZ(s.b)).premultiply(new M4().makeRotationX(s.a)); return m.setPosition(s.at.x + (s.x || 0) * (s.k || 0), s.at.y + s.y, s.at.z + (s.z || 0) * (s.k || 0)); };
// The drawer stops when something riding in it would hit the lander around the opening.
const EDGES = o => { const h = halfOf(o), P = []; for (const a of [-1, 1]) for (const b of [-1, 1]) for (const c of [-1, 1]) P.push(V(a * h.x, b * h.y, c * h.z)); if (o.name == 'cache') { const y = CH / 2 + HB; for (const a of [-.06, .06]) P.push(V(a, y + .0125, 0), V(a, y, .0125), V(a, y, -.0125)); } return P; };
drawer.set = function (x) {
  this.shove = 0; if (x < this.x) { let lim = this.min, who; for (const o of Object.values(OBJ)) { const s = o.seat; const lid = o.lid && OBJ.cache.seat && OBJ.cache.seat.par == drawN; if (o.held || !(o.ride || lid || s && s.par == drawN && s.y > .02)) continue; const m = o.ride || (lid ? new M4().copy(drawN.matrixWorld).invert().multiply(o.node.matrixWorld) : seatM(s)); o.edges ??= EDGES(o); for (const e of o.edges) { const p = e.clone().applyMatrix4(m); if ((p.y > RY1 - .002 || Math.abs(p.x) > .199) && -p.z > lim) { lim = -p.z; who = o; } } }
    if (lim > x && who) { lim = Math.min(lim, this.x); this.shove = Math.min(lim - x, .0004); S.contactT = .1; const loose = who.ride || who.lid; if (loose && !this.jam) say(who.title + ' is jammed. Pull the drawer out and reseat it', 1); if (loose) this.jam = 60; x = Math.max(x, lim); } }
  return Axis.prototype.set.call(this, x);
};
function intoSocket(o) {                                            // let go anywhere over the socket's ring, up to about 30 deg off upright: it slides in and straightens up
  const r = new M4().copy(OBJ.cache.node.matrixWorld).invert().multiply(o.node.matrixWorld), p = V().setFromMatrixPosition(r).sub(SOCK), u = V(0, 1, 0).transformDirection(r), foot = V(0, -.06, 0).applyMatrix4(r).sub(SOCK);
  if (Math.min(Math.hypot(p.x, p.z), Math.hypot(foot.x, foot.z)) > CATCH || p.y < -.02 || p.y > .19 || u.y < .86) return false;
  o.seat = { par: OBJ.cache.node, at: SOCK, y: Math.max(0, p.y), x: p.x, z: p.z, k: 1, guide: true, a0: Math.atan2(u.z, u.y), b0: Math.asin(clamp(-u.x, -1, 1)), a: 0, b: 0 }; o.vy = 0; return true;
}
function guide(s, dt) {                                            // centre and straighten above the lid first, then drop in
  s.k = Math.max(0, s.k - dt / .2); s.a = s.a0 * s.k; s.b = s.b0 * s.k; const lim = s.k > .25 ? Math.min(s.y, .088) : 0; s.y = Math.max(lim, s.y - .5 * dt);
}
// Loose things and the cache box: they land on its lid and travel with it, or get moved out sideways. Returns the lid height under o, or null.
function onLid(o, p, hh, ext, dt) {
  const n = OBJ.cache.node, M = n.matrixWorld, e = o.node.matrixWorld.elements; if (M.elements[5] < .9) return null; const l = p.clone().applyMatrix4(_i.copy(M).invert()), r = Math.min(hh.x, hh.z), y = V(l.x, CH / 2, l.z).applyMatrix4(M).y, bot = p.y - ext;
  if (Math.abs(l.x) > CW / 2 + r || Math.abs(l.z) > CD / 2 + r || bot > y + .2 || p.y + ext < y - CH) return null; const shift = v => { v.transformDirection(M).multiplyScalar(.5 * dt); e[12] += v.x; e[14] += v.z; };
  if (Math.abs(l.x) < CW / 2 && Math.abs(l.z) < CD / 2 && p.y > y) { if (bot < y + HB + .0125 && Math.abs(l.x) < .0675 + r && Math.abs(l.z) < .0125 + r) shift(V(0, 0, l.z < 0 ? -1 : 1)); return y; }   // off the handle
  if (bot < y - .001) { const gx = CW / 2 - Math.abs(l.x), gz = CD / 2 - Math.abs(l.z); shift(gx < gz ? V(l.x < 0 ? -1 : 1, 0, 0) : V(0, 0, l.z < 0 ? -1 : 1)); }
  return null;
}
function settle(o) {                                               // after letting go: into a socket, or fall
  const tryS = (name, par, at, lat, deep) => { const r = new M4().copy(par.matrixWorld).invert().multiply(o.node.matrixWorld), p = V().setFromMatrixPosition(r).sub(at), up = V(0, 1, 0).transformDirection(r), x = V(1, 0, 0).transformDirection(r); if (Math.abs(p.x) < lat && Math.abs(p.z) < lat && p.y > -.02 && p.y < deep && up.y > .97 && (name != 'cache' || Math.abs(x.x) > .96)) { const f = name == 'cache' && x.x < 0; if (name == 'cache') lodge(o); else o.seat = { par, at, y: Math.max(0, p.y), flip: f }; return true; } return false; };
  if (o.name == 'cache' && tryS('cache', drawN, V(0, .45 + CH / 2, SLZ), CL + .006, .11)) return; if (o.name == 'tube') { if (intoSocket(o)) return; if (tryS('tube', scene, V(RACK.x, RACK.y + .062, RACK.z), .01, .1)) return; }
  o.seat = null; o.vy = 0; S.fell = o;
}
const TOPS = () => COL.filter(c => !c.self && !(c.mover && c.mover != drawer));
function drop(o, dt) {
  if (o.held || o.in) { o.ride = o.lid = null; if (o.in && !o.held) poseIn(o); return; }
  if (o.ride) { o.node.matrixWorld.multiplyMatrices(drawN.matrixWorld, o.ride); o.node.matrix.copy(o.node.matrixWorld); return; }   // lying in the drawer: goes where it goes
  if (o.lid) { if (OBJ.cache.node.matrixWorld.elements[5] > .85) { o.node.matrixWorld.multiplyMatrices(OBJ.cache.node.matrixWorld, o.lid); o.node.matrix.copy(o.node.matrixWorld); return; } o.lid = null; }   // standing on the cache box: goes where it goes
  if (o.seat) { const s = o.seat; if (s.k === undefined) s.y = Math.max(0, s.y - .5 * dt); else if (s.guide) guide(s, dt); else wiggle(s, dt); if (s.par != scene || s.y > 0 || !s.init) { s.init = 1; const m = rigid(s.par, seatM(s)); o.node.matrixWorld.copy(m); o.node.matrix.copy(m); } return; }
  const p = V().setFromMatrixPosition(o.node.matrixWorld), e = o.node.matrixWorld.elements, hh = halfOf(o), ext = Math.abs(e[1]) * hh.x + Math.abs(e[5]) * hh.y + Math.abs(e[9]) * hh.z; let top = terr(p.x, p.z), on = null;
  const D = p.clone().applyMatrix4(_i.copy(drawN.matrixWorld).invert()), foot = []; if (o.name == 'cache' && Math.abs(D.x) < .191 && D.z > -.34 && D.z < .012) for (let i = -8; i <= 8; i++) for (let j = -5; j <= 5; j++) foot.push(V(i / 8 * hh.x, 0, j / 5 * hh.z).applyMatrix4(o.node.matrixWorld));   // over the drawer its whole footprint counts, so it can't sink through the slot walls
  for (const c of TOPS()) { const l = p.clone().applyMatrix4(_i.copy(c.node.matrixWorld).invert()).sub(c.c), y = c.c.clone().applyMatrix4(c.node.matrixWorld).y + c.h.y; const mine = c.mover == drawer, over = mine && foot.length ? foot.some(f => { const q = f.clone().applyMatrix4(_i).sub(c.c); return Math.abs(q.x) < c.h.x && Math.abs(q.z) < c.h.z; }) : Math.abs(l.x) < c.h.x && Math.abs(l.z) < c.h.z; if (over && y < p.y - ext + (mine && foot.length ? .09 : .02) && y > top) { top = y; on = mine; } }
  const ly = o.name == 'cache' ? null : onLid(o, p, hh, ext, dt), lid = ly !== null && ly > top; if (lid) { top = ly; on = null; }
  const bot = p.y - ext; if (bot > top + .0005) { o.vy += 9.81 * dt; const dy = Math.min(o.vy * dt, bot - top); e[13] -= dy; if (bot - dy <= top + .0006) { if (o.vy > .8) say(o.title + (top < .2 ? ' fell on the ground' : ' dropped'), 1); o.vy = 0; } } else { o.vy = 0; if (lid) { if (o.name == 'tube' && intoSocket(o)) return; if (bot < top - .0005) e[13] += Math.min(top - bot, .4 * dt); else o.lid = new M4().copy(OBJ.cache.node.matrixWorld).invert().multiply(o.node.matrixWorld); } else if (on) { if (o.name == 'cache' && lodge(o)) return; if (bot < top - .0005) e[13] += Math.min(top - bot, .4 * dt); else o.ride = new M4().copy(drawN.matrixWorld).invert().multiply(o.node.matrixWorld); } } o.node.matrix.copy(o.node.matrixWorld);
}

// ---------- keyboard on the lander ----------
function keyboard() {
  const inv = FB.matrixWorld.clone().invert(), m = rover.matrixWorld.clone().multiply(T[5]), g = gap(S.open), back = .055 * (1 - Math.cos(S.open)), feet = g < .012 ? [0] : [-1, 1]; let any = false; const jaw = V(0, .0684, .99766).transformDirection(m).transformDirection(inv), th = V(0, .99766, -.0684).transformDirection(m).transformDirection(inv), pr = new Set();
  for (const s of feet) { const c = V(TIPX - back, CY, CZ).add(V(0, .0684, .99766).multiplyScalar(s * (g / 2 + .005))).applyMatrix4(m).applyMatrix4(inv); if (c.z > KBZ + .003 + Math.min(.0055, Math.abs(jaw.z) * .0075 + Math.abs(th.z) * .0065) || c.z < KBZ - .03 || Math.abs(c.x) > .19 || Math.abs(c.y - KBY) > .08) continue; any = true;
    const hw = s ? .003 : .0075 + g / 2, ht = .0065, ex = Math.abs(jaw.x) * hw + Math.abs(th.x) * ht, ey = Math.abs(jaw.y) * hw + Math.abs(th.y) * ht; for (const k of keys) if (Math.abs(k.x - c.x) < k.w / 2 - .003 + ex && Math.abs(k.y - c.y) < .0065 + ey) pr.add(k); }
  for (const k of keys) { const d = pr.has(k); if (d && !k.down) { if (k.ch == 'BKSP') S.typed = S.typed.slice(0, -1); else if (k.ch.length == 1 && /[A-Z0-9 ;',./[\]\\\-=`]/.test(k.ch) && k.ch != 'F' || k.ch == 'F' && k.y < KBY + .04) S.typed = (S.typed + k.ch).slice(-14); drawScreen(); } if (d != k.down) { k.down = d; k.o.position.z = KBZ + (d ? -.002 : .001); } }
  if (any && !S.auto && !S.kbTouch) { S.penal++; say('Manual contact with the keyboard is penalized (URC Q&A)', 1); } S.kbTouch = any;
  if (S.auto && S.typed == S.goal) S.done.type = 1;
}
function drawScreen() { const x = scr.getContext('2d'); x.fillStyle = '#d9dad4'; x.fillRect(0, 0, 400, 300); x.fillStyle = '#1b1b1b'; x.font = '26px monospace'; x.fillText('LAUNCH KEY:', 24, 60); x.font = 'bold 52px monospace'; x.fillText(S.typed || '_', 24, 150, 352); x.font = '22px monospace'; x.fillText('goal ' + S.goal, 24, 260); scrT.needsUpdate = true; }

// ---------- autonomous typing ----------
// T first plans: can the arm reach every key of the word from here without its links touching anything? If not it says what to do. If so the arm
// swings to a good shape in front of the keyboard and types from there. A watchdog ends it if it ever stops getting closer (build/autotype.py).
function autoType() {
  if (S.auto) return stopAuto('Autonomous typing stopped'); if (door.x < 80 * D2R) return say('Open the panel door first', 1); if (S.held) return say('Let go of what you are holding first', 1); S.typed = ''; drawScreen(); S.goto = null; const r = () => (Math.random() * 2 - 1), n = Math.hypot(r(), r()) || 1;
  const a = Math.random() * 6.283, off = [Math.cos(a) * S.aim / 1000, Math.sin(a) * S.aim / 1000], w = []; let pt = (x, y, z) => V(x + off[0], y + off[1], z); w.push([pt(0, .60, .12), .2]); w.push([pt(0, KBY, -.02), .12]);
  for (const ch of S.goal) { const k = keys.find(k => k.ch == ch && (ch != 'F' || k.y < KBY + .04)); w.push([pt(k.x, k.y, KBZ + .022), .14], [pt(k.x, k.y, KBZ - .001), .07], [pt(k.x, k.y, KBZ + .022), .14]); } w.push([pt(0, KBY, -.02), .12], [pt(0, .60, .14), .2]);
  S.auto = { w, i: 0, t: 0, path: null, tries: 0, idle: 0, best: 9 }; anchor(); hud(); say('AUTONOMOUS: hands off. Aim error this run ' + S.aim.toFixed(1) + ' mm');
}
function stopAuto(m) { S.auto = null; S.goto = null; anchor(); if (m) say(m, 1); }
const keyPose = (p, dx = 0, [turn, tilt] = [0, 0], dz = 0) => { const inv = rover.matrixWorld.clone().invert(), R = new M4().makeBasis(V(0, 0, -1), V(0, 1, 0), V(1, 0, 0)).premultiply(new M4().extractRotation(FB.matrixWorld)).premultiply(new M4().extractRotation(inv)).premultiply(new M4().makeRotationY(turn)).multiply(new M4().makeRotationZ(tilt)), g = p.clone().applyMatrix4(FB.matrixWorld).applyMatrix4(inv).addScaledVector(V(1, 0, 0).transformDirection(R), -(TIPX - PADX)); g.x += dx; g.z += dz; return R.setPosition(g); };   // claw pose in the rover frame that puts the tip on a point of the panel; dx, dz = as if the rover stood that much further back or left, turn, tilt = come in at an angle
function solveArm(G, q0) {                                         // joint angles that put the claw at G, starting from q0, or null
  const q = q0.slice(), g = V().setFromMatrixPosition(G), qg = new THREE.Quaternion().setFromRotationMatrix(G); for (let it = 0; it < 45; it++) { const F = fk(q), M = F[5].clone().multiply(TOOL0), p = V().setFromMatrixPosition(M), e = g.clone().sub(p), d = qg.clone().multiply(new THREE.Quaternion().setFromRotationMatrix(M).invert()), k = d.w < 0 ? -.6 : .6, E = [e.x, e.y, e.z, d.x * k, d.y * k, d.z * k]; if (Math.hypot(...E) < 4e-4) return q;
    const J = jac(F, p), rows = [0, 1, 2, 3, 4, 5].map(r => J.map(c => r < 3 ? c[0].getComponent(r) : c[1].getComponent(r - 3) * .3)), dq = dls(rows, E, [1, 1, 1, 1, 1, 1], .015), m = Math.max(1, ...dq.map((x, i) => Math.abs(x) / (i ? .35 : .12))); for (let i = 0; i < 6; i++) q[i] = clamp(q[i] + dq[i] / m, ...LIM[i]); } return null;
}
function clearAt(q) {                                              // true if no part of the arm touches the lander, a table or the rover in this shape (pushing the door further open is fine, swinging it shut is not)
  const T0 = T, W0 = rover.matrixWorld; T = fk(q); const sp = spheres(); let ok = true; for (const [i, p0, r, kind] of sp) { const tip = kind == 'tip', p = p0.clone().applyMatrix4(T[i]).applyMatrix4(W0); if (!tip && terr(p.x, p.z) > p.y - r + .001) { ok = false; break; } for (const c of COL) { const dr = c.mover == door || c.mover == latch; if (!c.on || c.self && i < 2 || tip && !dr || dr && p.clone().applyMatrix4(_i.copy(doorN.matrixWorld).invert()).z < 0) continue; const h = hit(c, p, r + (dr ? .01 : 0)); if (h && h[1] > .001) { ok = false; break; } } if (!ok) break; } T = T0; return ok;
}
const WAYS = []; for (const a of [0, 15, 30, 45]) for (const b of [0, 15, 30]) for (const s of a ? [1, -1] : [1]) for (const t of b ? [1, -1] : [1]) WAYS.push([s * a * D2R, t * b * D2R]); WAYS.sort((a, b) => Math.hypot(...a) - Math.hypot(...b));
const SEEDS = [[.153, 100, -125, 0, 25, 0], [.05, 80, -100, 0, 25, 0], [.3, 120, -110, 0, -20, 0], [.153, 60, -90, 0, 40, 0], [.153, 70, -100, 45, 40, -45], [.153, 70, -100, -45, 40, 45]].map(toQ);
function planKeys(dx, dz = 0, probe = false) {                     // { q: arm shape at the first waypoint, turn: [sideways, up or down] the claw leans } from which the whole word can be typed, or null. The squarest way in that works wins
  const seen = new Set(), P = S.auto.w.map(a => a[0]).filter(p => { const k = p.toArray().map(x => x.toFixed(4)).join(); return !seen.has(k) && seen.add(k); }), D = D2R; if (!probe) P.splice(1, 0, ...[.25, .5, .75].map(f => P[0].clone().lerp(P[1], f))); let spare = null; const good = [];
  for (const turn of probe ? WAYS.filter(w => !w[0] || !w[1]).slice(0, 7) : WAYS) { const pts = P.map(p => keyPose(p, dx, turn, dz)); for (const s of probe ? SEEDS.slice(0, 2) : [S.q, ...good.slice(-2), ...SEEDS]) {
    let q = solveArm(pts[0], s); if (!q || !probe && !clearAt(q)) continue; const first = { q, turn }; let slack = 9; for (const G of pts) { const n = solveArm(G, q); if (!n || Math.max(...n.map((x, i) => i ? Math.abs(x - q[i]) : 0)) > 1.4 || !probe && !clearAt(n)) { slack = 0; break; } q = n; q.forEach((x, i) => { if (i) slack = Math.min(slack, x - LIM[i][0], LIM[i][1] - x); }); slack = Math.min(slack, Math.abs(q[4]), Math.abs(q[2]) - 14 * D); }   // an almost straight elbow can't hold a line
    if (slack > 6 * D) return first; if (slack > 1 * D) spare ||= first; good.push(first.q); } } return spare || (probe ? null : planEach());
}
function planEach() {                                              // the same with its own lean for every key, for a rover parked well off to one side
  const w = S.auto.w.map(a => a[0]), end = performance.now() + 400, groups = [[0], [1]]; for (let i = 2; i < w.length - 2; i += 3) groups.push([i, i + 1, i + 2]); groups.push([w.length - 2], [w.length - 1]); const far = (a, b) => Math.hypot(a[0] - b[0], a[1] - b[1]);
  for (const t0 of WAYS) for (const s of [S.q, SEEDS[0], SEEDS[4], SEEDS[5]]) { if (performance.now() > end) return null; const q0 = solveArm(keyPose(w[0], 0, t0), s); if (!q0 || !clearAt(q0) || ![.25, .5, .75].every(f => { const m = solveArm(keyPose(w[0].clone().lerp(w[1], f), 0, t0), q0); return m && clearAt(m); })) continue; let q = q0, turn = t0; const turns = [];
    if (groups.every(g => { for (const t of WAYS.slice().sort((a, b) => far(a, turn) - far(b, turn))) { let n = q; if (g.every(i => { const m = solveArm(keyPose(w[i], 0, t), n); if (!m || Math.max(...m.map((x, k) => k ? Math.abs(x - n[k]) : 0)) > 1.4 || Math.abs(m[2]) < 15 * D2R || Math.abs(m[4]) < 1 * D2R || !clearAt(m) || t != turn && i == g[0] && ![.25, .5, .75].every(f => clearAt(m.map((x, k) => n[k] + (x - n[k]) * f)))) return false; n = m; return true; })) { q = n; turn = t; g.forEach(i => { turns[i] = t; }); return true; } } return false; })) return { q: q0, turn: t0, turns }; } return null;
}
function keyHelp() {                                               // the nearest spot it could type from, in words
  const k0 = keyPose(V(0, KBY, KBZ)).elements, t = Math.atan2(k0[2], k0[0]); if (Math.abs(t) > 25 * D2R) return `Can't reach the keyboard. Turn the rover ${t < 0 ? 'left' : 'right'} to face it`;
  const k = keyPose(V(0, KBY, KBZ), 0, [t, 0]).elements, z = LIM[0].map(s => fk(toQ([s, 100, -125, 0, 25, 0]))[5].clone().multiply(TOOL0).elements[14]).sort((a, b) => a - b), full = clamp(k[14], z[0] + .125, z[1] - .125) - k[14], cm = v => `${Math.max(5, Math.ceil(Math.abs(v) * 20) * 5)} cm`;
  const tries = []; for (const x of [0, -.1, -.2, -.3, -.45, -.6, -.8, -1.1, .1, .2, .35]) for (const f of Math.abs(full) > .004 ? [0, .2, .4, .7, 1] : [0]) tries.push([x, f * full]); tries.sort((a, b) => Math.hypot(...a) - Math.hypot(...b));
  const at = tries.find(a => planKeys(a[0], a[1], true)); if (!at) return 'Can\'t reach the keyboard. Drive up to it and face it'; const [dx, dz] = at, go = dx < 0 ? `${cm(dx)} closer` : dx > 0 ? `${cm(dx)} further back` : '', side = Math.abs(dz) > .004 ? `${cm(dz)} further ${dz > 0 ? 'left' : 'right'}` : '';
  return go || side ? `Can't reach the keyboard. Get about ${[go, side].filter(Boolean).join(' and ')}` : 'Can\'t reach the keyboard: something is in the way. Move the rover a little';
}
function pathTo(q1) {                                              // shapes to swing through: straight there, or back off and unfold first
  const ways = [[q1]], G = toolR.clone(), b = V().setFromMatrixPosition(G).add(V(-.22, .05, 0)), back = solveArm(G.setPosition(b), S.q), ready = toQ(POSES.ready); if (back) ways.push([back, q1]); ways.push([ready, q1]); if (back) ways.push([back, ready, q1]); { const w = S.auto.w[0][0].clone(); w.z += .16; const out = solveArm(keyPose(w, 0, S.auto.turn), q1); if (out) { ways.push([out, q1], [ready, out, q1]); if (back) ways.push([back, ready, out, q1]); } }
  return ways.find(w => { let a = S.q; return w.every((b, n) => { for (let i = n ? 1 : 3; i <= 10; i++) if (!clearAt(a.map((x, k) => x + (b[k] - x) * i / 10))) return false; a = b; return true; }); }) || ways[back ? 3 : 1] || ways[0];
}
function autoStep(dt) {
  const A = S.auto; S.closeCmd = 1; if (S.goto) return; const lost = m => { if (A.tries++ < 1) { A.path = null; A.i = A.t = A.idle = 0; A.best = 9; S.typed = ''; drawScreen(); } else stopAuto(m); };
  if (!A.path) { if (Math.abs(S.drv[0]) + Math.abs(S.drv[1]) > .002) return; const q = planKeys(0); if (!q) return stopAuto(keyHelp());
    A.turn = q.turn; A.turns = q.turns; A.path = pathTo(q.q); }
  if (A.path.length) { S.goto = A.path.shift(); return; } if (S.open > .02) { S.tgt = toolR.clone(); if ((A.idle += dt) > 4) stopAuto('The claw can\'t close. Move it clear and try again'); return; } if (A.i >= A.w.length) { const ok = S.typed == S.goal; stopAuto(); return say(ok ? 'Launch key typed: ' + S.typed : 'Typed "' + S.typed + '", wanted "' + S.goal + '". Try again (no penalty)', !ok); }
  const R = keyPose(A.w[A.i][0], 0, A.turns ? A.turns[A.i] : A.turn), goal = V().setFromMatrixPosition(R); R.setPosition(0, 0, 0);
  const p = V().setFromMatrixPosition(S.tgt), d = goal.clone().sub(p), L = d.length(), st = A.w[A.i][1] * dt * clamp((Math.abs(S.q[2]) / D2R - 12) / 36, .2, 1); p.addScaledVector(d, Math.min(1, st / Math.max(L, 1e-9))); const q = new THREE.Quaternion().setFromRotationMatrix(S.tgt), q1 = new THREE.Quaternion().setFromRotationMatrix(R), an = q.angleTo(q1); q.rotateTowards(q1, .8 * dt).normalize(); S.tgt.makeRotationFromQuaternion(q).setPosition(p);
  const e = V().setFromMatrixPosition(toolR).distanceTo(goal), far = e + .2 * new THREE.Quaternion().setFromRotationMatrix(toolR).angleTo(q1); if (far < A.best - .0004) { A.best = far; A.idle = 0; } else A.idle += dt;
  if (L < .0005 && an < .01) { A.t += dt; if ((e < .0012 || A.i > 1 && A.i % 3 == 0 && A.i < A.w.length - 2 && keys.some(k => k.down)) && A.t > .04 || A.t > 1.5 && A.i % 3 == 0 && A.i > 1 && e < .008) { A.i++; A.t = A.idle = 0; A.best = 9; return; } }
  if (A.idle > 2) lost('Something is in the way of the keyboard (' + (e * 1000).toFixed(0) + ' mm short). Move the rover a little and try again');
}

// ---------- input ----------
// Keyboard -> action. Actions keep their old code names because the touch buttons, step() and the test scripts use them.
// Layout from build/keystudy.py: left hand drives or lifts, right hand moves the claw, and no finger has two jobs at once.
const BIND = { KeyW: 'ArrowUp', KeyS: 'ArrowDown', KeyA: 'ArrowLeft', KeyD: 'ArrowRight', ArrowUp: 'ArrowUp', ArrowDown: 'ArrowDown', ArrowLeft: 'ArrowLeft', ArrowRight: 'ArrowRight', KeyI: 'KeyW', KeyK: 'KeyS', KeyJ: 'KeyA', KeyL: 'KeyD', KeyR: 'KeyR', KeyF: 'KeyF', KeyQ: 'KeyQ', KeyE: 'KeyE',
  KeyU: 'Space', KeyO: 'KeyX', KeyN: 'KeyJ', KeyM: 'KeyL', KeyP: 'KeyI', Semicolon: 'KeyK', Space: 'ShiftLeft', KeyH: 'KeyV', KeyB: 'KeyB', KeyT: 'KeyT', Backspace: 'Backspace', Escape: 'KeyH', Enter: 'KeyU' };
const down = new Set(), queue = []; let cmd = new Set();
const anchor = () => { S.tgt = toolR.clone(); };
function press(c) {
  if (c == 'KeyU') upright(); if (S.flip && !/^(KeyC|KeyH|Backspace)$/.test(c)) return;
  if (c == 'KeyC') { CAM.main = S.hard ? CAM.main % 6 + 1 : (CAM.main + 1) % 7; hud(); } if (c == 'KeyT' && !WORLD) autoType(); if (c == 'KeyH') { $('help').classList.toggle('off'); buttons(); } if (c == 'Backspace') reset();
  if (c == 'KeyV') goTo('ready'); if (c == 'KeyB') goTo('ground');
}
function goTo(n) { S.unf = 1; if (S.auto) stopAuto(); S.goto = toQ(POSES[n]); say(n == 'ground' ? 'Reaching down to the ground' : 'Moving to the ready pose'); }
addEventListener('keydown', e => { if (e.target.id == 'name' || $('fin').open || e.ctrlKey || e.metaKey || e.altKey) return; const c = BIND[e.code]; if (!c) return; e.preventDefault(); if (e.repeat) return; if (e.code == 'Escape' || e.code == 'Enter' && !S.flip) { if (e.code == 'Enter') $('help').classList.add('off'); else press(c); start(); return; } start(); $('help').classList.add('off'); queue.push([performance.now(), 1, c]); });
addEventListener('keyup', e => { if (BIND[e.code]) queue.push([performance.now(), 0, BIND[e.code]]); }); addEventListener('blur', () => { for (const c of cmd) queue.push([performance.now(), 0, c]); });
const start = () => { S.running = true; if (latest) { latest = null; showSaved(); drawBoard(); } };
const ax = (a, b) => (cmd.has(a) ? 1 : 0) - (cmd.has(b) ? 1 : 0);

// ---------- step ----------
function step(dt) {
  if (S.running) { if (S.unf || WORLD) S.t += dt; S.camT[CAM.main] += dt; } S.slow = cmd.has('ShiftLeft') || cmd.has('ShiftRight'); const k = (S.slow ? .2 : 1) * S.speed; S.contactT -= dt; if (S.contactT <= 0) S.contact = 0; pull.length = 0;
  if (S.flip) { if (S.flip == 1) tumble(dt); fkAll(); S.tgt = toolR.clone(); S.cand = S.lock = null; for (const n of ['cache', 'tube', 'hose', 'key']) drop(OBJ[n], dt); if (WORLD) { WORLD.toys.step(dt); WORLD.last = null; } return; }
  const FWD = ax('KeyW', 'KeyS'), LEFT = ax('KeyA', 'KeyD'), UP = ax('KeyR', 'KeyF'), ROLL = ax('KeyE', 'KeyQ'), PIT = ax('KeyI', 'KeyK'), YAW = ax('KeyJ', 'KeyL'), any = FWD || LEFT || UP || ROLL || PIT || YAW;
  if (any && S.auto) stopAuto('Autonomous typing stopped by the operator'); if (any) S.goto = null;
  // drive
  if (S.push > 0) S.push -= dt; const parked = !(S.unf || WORLD || window.SIM.hold); if (parked && !S.flip && (ax('ArrowUp', 'ArrowDown') || ax('ArrowLeft', 'ArrowRight'))) say(kt('Unfold the arm first: press H', 'Unfold the arm first: tap Pose'), 1);   // the wheels wait for the clock (test scripts set SIM.hold and drive freely)
  const dv = S.auto || parked ? 0 : ax('ArrowUp', 'ArrowDown') * (WORLD ? 1.44 : S.push > 0 ? .5 : .72) * k, dw = S.auto || parked ? 0 : ax('ArrowLeft', 'ArrowRight') * (WORLD ? 1.3 : .84) * k; S.drv[0] += WORLD ? WORLD.pull(dv, dt) : clamp(dv - S.drv[0], -1.8 * dt, 1.8 * dt); S.drv[1] += clamp(dw - S.drv[1], -3 * dt, 3 * dt);
  if (S.jamT > 0) { S.jamT -= dt; if (dv * S.jamD[0] < 0 || dw * S.jamD[1] < 0) S.jamT = 0; else S.drv = [0, 0]; }   // it just failed to move this way: wait a moment before trying again, each try is slow
  if (WORLD && WORLD.fall) WORLD.falling(dt); else if (Math.abs(S.drv[0]) > 1e-4 || Math.abs(S.drv[1]) > 1e-4) { const o = { ...S.pose }, u0 = SUS.u.slice(), q0 = S.q.slice(), y0 = SUS.y.slice(), sl = S.climb || 1; let f = 1; const go = () => { const yaw = o.yaw + S.drv[1] * dt * sl * f; S.pose = { yaw, x: o.x + Math.cos(yaw) * S.drv[0] * dt * sl * f, z: o.z - Math.sin(yaw) * S.drv[0] * dt * sl * f }; }, back = () => { S.pose = { ...o }; S.drv = [0, 0]; }; go(); if (blocked(0, 1) || !pushStands(o)) { back(); S.contactT = .2; if (S.edge) { S.edge = 0; say('Edge of the map', 1); } } syncRover();
    for (let n = 0; ; n++) { const up = Math.max(...SUS.y.map((y, i) => Math.abs(y - y0[i]))), N = WORLD ? 5 : 8, lim = (WORLD ? Math.min(1.8, .12 + 1.1 * Math.abs(S.drv[0]) + .5 * Math.abs(S.drv[1])) : .9) * dt; if (!SUS.bad && up <= lim) break; if (n == N && !SUS.bad && up < (WORLD ? .08 : .02)) break;   // a wheel slips off an edge
      if (n == N && WORLD && WORLD.lip(o, u0, y0)) break;
      if (n == N) { if (WORLD) { S.jamT = .2; S.jamD = [...S.drv]; } back(); SUS.u = u0; syncRover(); say('Too steep for the suspension. Try another angle', 1); break; } f *= SUS.bad ? (WORLD ? .22 : .4) : Math.max(.1, .85 * lim / up); SUS.u = u0; go(); syncRover(); }   // wheels climb and drop at a limited speed
    { const b = bellyPen(); if (b > .008 && b > (S.belly || 0) + 1e-6) { back(); SUS.u = u0; syncRover(); S.contactT = .2; say('Beached. Back off and go around', 1); } else S.belly = b; }
    if (S.pose.x != o.x || S.pose.yaw != o.yaw || S.pose.z != o.z) if (resolve() > .012) { back(); S.q = q0; SUS.u = u0; syncRover(); fkAll(); }
    let st = 0; WH.forEach((w, i) => { const d = (S.drv[0] + S.drv[1] * w.c.z) * dt * sl * f, dy = SUS.y[i] - y0[i]; if (Math.abs(d) > 1e-6) { S.spin[i] -= Math.sign(d) * Math.min(Math.hypot(d, dy), 4 * Math.abs(d)) / K.wheelR; st = Math.max(st, WORLD ? dy / Math.abs(d) : Math.abs(dy / d)); } }); S.climb = sl + (1 / (1 + 1.3 * Math.min(st, 4)) - sl) * Math.min(1, dt * 14); }
  if (WORLD) { if (WORLD.topple(dt)) { tip(); return; } } else if (rough()) { const m = margin(); if (m > .02) S.tipOk = false; if (m < .15 * Math.min(1, Math.abs(S.drv[0]) / .6) && !S.tipOk) { tip(); return; } }
  // desired joint speeds
  let want = [0, 0, 0, 0, 0, 0]; if (S.auto) autoStep(dt);
  const q5 = S.q[5], dr = clamp(ROLL * 40 * D2R * k * dt, LIM[5][0] - q5, LIM[5][1] - q5); S.rollEnd = ROLL && Math.abs(dr) < 1e-6; if (dr) { S.q[5] += dr; fkAll(); }   // roll turns the claw joint alone and stops at its limit
  if (S.goto) { let far = 0; const e = S.goto.map((g, i) => g - S.q[i]), tmax = Math.max(...e.map((x, i) => Math.abs(x) / VMAX[i])); e.forEach((x, i) => { want[i] = tmax > .25 ? x / tmax : x * 4; far = Math.max(far, Math.abs(x) / VMAX[i]); }); if (far < .01) { S.goto = null; anchor(); if (!S.auto) say('In position'); } S.tgt = toolR.clone(); }
  else {
    if (any) { const vl = .16 * k, vr = 40 * D2R * k, R = new M4().extractRotation(S.tgt), t = V(FWD, UP, -LEFT).multiplyScalar(vl * dt), w = V(0, YAW, PIT).multiplyScalar(vr * dt); w.x = dr; const p = V().setFromMatrixPosition(S.tgt).add(t); const a = w.length(); if (a) { const u = w.clone().divideScalar(a), L = V().addScaledVector(V(1, 0, 0).applyMatrix4(R), w.x / a).addScaledVector(V(0, 1, 0), w.y / a).addScaledVector(sideAxis(R), w.z / a).normalize(); R.premultiply(new M4().makeRotationAxis(L, a)); } S.tgt.copy(R).setPosition(p); }
    // the target can't run away from the claw
    const p = V().setFromMatrixPosition(toolR), t = V().setFromMatrixPosition(S.tgt), e = t.clone().sub(p); if (e.length() > .014) { e.setLength(.014); t.copy(p).add(e); } const q0 = new THREE.Quaternion().setFromRotationMatrix(toolR), q1 = new THREE.Quaternion().setFromRotationMatrix(S.tgt).normalize(); q0.normalize(); const an = q0.angleTo(q1); S.sing = an; if (an > 12 * D2R) { const q = q0.clone().rotateTowards(q1, 12 * D2R); q1.copy(q); } S.tgt.makeRotationFromQuaternion(q1.normalize()).setPosition(t);   // normalize, or rounding builds up over minutes
    const dq = q1.clone().multiply(q0.invert()); if (dq.w < 0) dq.set(-dq.x, -dq.y, -dq.z, -dq.w); const s = Math.hypot(dq.x, dq.y, dq.z), rv = V(dq.x, dq.y, dq.z).multiplyScalar(s > 1e-9 ? 2 * Math.atan2(s, dq.w) / s : 2), J = jac(T, p), rw = .3, rows = [0, 1, 2, 3, 4, 5].map(r => J.map(c => r < 3 ? c[0].getComponent(r) : c[1].getComponent(r - 3) * rw)), E = [e.x, e.y, e.z, rv.x * rw, rv.y * rw, rv.z * rw];
    const wj = [1, 1, 1, 1, 1, 1].map((w, i) => 1); let d = dls(rows, E, wj, .012); for (let r = 0; r < 2; r++) { const bad = d.map((x, i) => (S.q[i] <= LIM[i][0] + 1e-4 && x < 0) || (S.q[i] >= LIM[i][1] - 1e-4 && x > 0)); if (!bad.some(Boolean)) break; bad.forEach((b, i) => { if (b) wj[i] = 1e-9; }); d = dls(rows, E, wj, .012); }
    want = d.map(x => x * 14); const m = Math.max(1, ...want.map((x, i) => Math.abs(x) / VMAX[i])); want = want.map(x => x / m);
  }
  const q0 = S.q.slice(); for (let i = 0; i < 6; i++) { const a = (S.goto ? AMAX : AHAND)[i] * dt; S.v[i] += clamp(want[i] - S.v[i], -a, a); S.q[i] = clamp(S.q[i] + S.v[i] * dt, ...LIM[i]); if (S.q[i] == LIM[i][0] || S.q[i] == LIM[i][1]) S.v[i] = 0; } fkAll();
  followHeld(dt); for (const e of pull) { const pr = V().setFromMatrixPosition(toolR), Wi = rover.matrixWorld.clone().invert(), l = e.clone().transformDirection(Wi).multiplyScalar(e.length() * .5), J = jac(T, pr), dq = dls([0, 1, 2].map(r => J.map(c => c[0].getComponent(r))), [l.x, l.y, l.z], [1, 1, 1, .5, 1, .3], .03); for (let i = 0; i < 6; i++) S.q[i] = clamp(S.q[i] + dq[i], ...LIM[i]); } if (pull.length) { fkAll(); }
  if (resolve() > .02) { S.q = q0; if (dr) { S.q[5] = q5; fkAll(); anchor(); } S.v = [0, 0, 0, 0, 0, 0]; fkAll(); S.stuck = 1; } else S.stuck = 0; if (S.goto && S.contactT > .05) { S.goStuck = (S.goStuck || 0) + dt; if (S.goStuck > 1.2) { S.goto = null; S.goStuck = 0; anchor(); if (!S.auto) say('Something is in the way of that pose', 1); } } else S.goStuck = 0;
  if (S.held && S.held.free && !S.held.free.in) { const o = S.held.free; o.node.matrixWorld.multiplyMatrices(rover.matrixWorld.clone().multiply(toolR), S.held.rel); o.node.matrix.copy(o.node.matrixWorld); }
  // claw
  const cl = cmd.has('Space') || S.closeCmd, op = cmd.has('KeyX'); S.closeCmd = 0; const gv = .75 * (S.slow ? .4 : 1) * dt; S.closing = cl; S.moving = any || Math.abs(S.drv[0]) + Math.abs(S.drv[1]) > .01; S.cand = S.held || S.lock || S.auto ? null : candidate(); const had = S.lock; keepLock(cl, op); if (had) S.cand = S.held ? null : S.lock || candidate();
  if (op) { if (S.held) letGo(); S.open = Math.min(phiMax, S.open + gv); } else if (cl && !S.held) { const c = S.auto ? null : S.cand; S.open = Math.max(0, S.open - gv); if (c && gap(S.open) <= c.g.w) { S.open = Math.asin(c.g.w / .11); grab(c); } }
  // springs, switches, objects
  if (drawer.jam > 0) drawer.jam--; for (const a of AXES) { if (a.touched > 0) a.touched--; if (a.toggle && !a.touched) { const g = a.x < 0; if (g != a.on) { a.on = g; a.lamp.material = g ? MAT.green : MAT.dark; } const t = a.on ? a.min : a.max; if (a.x != t) a.set(a.x + clamp(t - a.x, -6 * dt, 6 * dt)); } if (a.spring != null && !a.touched && a.x > a.spring) a.set(Math.max(a.spring, a.x - .05 * dt)); }
  if (button.x > .006 && !button.was) { button.was = true; S.done.button || say('Launch button pressed'); S.done.button = 1; } if (button.x < .002) button.was = false;
  if (!door.locked() && door.x < 9 * D2R && !door.popped && !(S.held && S.held.ax == latch)) { door.set(door.x + .5 * dt); if (door.x >= 9 * D2R) { door.popped = true; door.min = 9 * D2R; } }
  { const held = S.held && S.held.ax == door; if (door.hit || held) door.v += (clamp((door.x - door.px) / dt, -1.6, 1.6) - door.v) * .25; else if (Math.abs(door.v) > .01 && door.popped) { door.set(door.x + door.v * dt); door.v = door.x <= door.min || door.x >= door.max ? -.2 * door.v : door.v * Math.exp(-1.8 * dt); } else door.v = 0; door.hit = 0; door.px = door.x; }   // it coasts after a shove
  if (S.held && S.held.ax == latch && latch.x > 85 * D2R) { S.held = null; say('Latch open. Hook the door edge, or grab the latch again and pull'); S.cool = 1; }
  for (const n of ['cache', 'tube', 'hose', 'key']) { const o = OBJ[n]; if (o.cool > 0) o.cool -= dt; drop(o, dt); } if (WORLD) { WORLD.toys.step(dt); WORLD.last = { ...S.pose }; } keyboard();
  // tasks
  const D = S.done; if (door.x > 80 * D2R) D.door = 1; if (valve.x > 82 * D2R) D.valve = 1; if (SW.every(a => a.on)) D.sw = 1; if (knob.x > 85 * D2R) D.knob = 1; if (OBJ.tube.seat && OBJ.tube.seat.par == OBJ.cache.node && OBJ.tube.seat.y < .01) D.tube = 1; if (OBJ.cache.seat && OBJ.cache.seat.par == drawN && OBJ.cache.seat.y < .002 && drawer.x < .006) D.cache = 1;
}
const sideAxis = R => { const f = V(1, 0, 0).applyMatrix4(R), s = f.clone().cross(V(0, 1, 0)); return s.length() > .25 ? s.normalize() : V(0, 0, 1).applyMatrix4(R); };
const outline = o => { const c = Math.cos(o.yaw), s = Math.sin(o.yaw), w = (x, z) => [o.x + c * x + s * z, o.z - s * x + c * z], pts = []; for (let i = 0; i <= 8; i++) { const z = -.53 + i * .1325; pts.push(w(.13, z * .6), w(-.7, z)); } for (const sd of [-1, 1]) for (const x of [.74, .66, .55, .44, .3, .1, -.1, -.4, -.7]) for (const z of [.43, .53]) pts.push(w(x, sd * z)); return pts; };
const onStand = (g, x, z, m = 0) => { const l = V(x, 0, z).applyMatrix4(_i.copy(g.matrixWorld).invert()); return Math.abs(l.x) < g.hx + m && Math.abs(l.z) < g.hz + m; }, inLander = (x, z, m) => faces.every((_, i) => x * Math.cos(i * 60 * D2R) + z * Math.sin(i * 60 * D2R) < APO + m);
for (const [g, hx, hz] of [[ST1, .17, .31], [ST2, .11, .11]]) Object.assign(g, { hx, hz, home: g.position.clone() });
function pushStands(o) {                                           // the rover shoves a table along with whatever stands on it; false if the table has nowhere to go
  const P = outline(S.pose), P0 = outline(o); for (const g of [ST1, ST2]) { if (Math.hypot(S.pose.x - g.position.x, S.pose.z - g.position.z) > 1.4) continue; const at0 = g.position.clone();
    for (let n = 0; n < 8; n++) { let d = null, L = 0; P.forEach(([x, z], i) => { if (!onStand(g, x, z)) return; const dx = x - P0[i][0], dz = z - P0[i][1], l = Math.hypot(dx, dz); if (l > L) { L = l; d = [dx, dz]; } }); if (!d) break; if (n == 7) { g.position.copy(at0); g.updateMatrixWorld(true); return false; } g.position.x += d[0] * 1.05; g.position.z += d[1] * 1.05; g.updateMatrixWorld(true); }
    let dx = g.position.x - at0.x, dz = g.position.z - at0.z; if (!dx && !dz) continue;
    const jam = () => { if (LEGS.some(([a, b]) => [0, .25, .5, .75, 1].some(f => onStand(g, a.x + (b.x - a.x) * f, a.z + (b.z - a.z) * f, .04))) || onStand(g, TANK.x, TANK.z, .2)) return true;
      for (const u of [-1, -.5, 0, .5, 1]) for (const v of [-1, -.5, 0, .5, 1]) { const q = V(u * g.hx, 0, v * g.hz).applyMatrix4(g.matrixWorld), r = g == ST1 ? ST2 : ST1; if (inLander(q.x, q.z, .02) || onStand(r, q.x, q.z, .01) || Math.hypot(q.x, q.z) > EDGE || ROCKS.some(k => k.solid && Math.hypot(q.x - k.x, q.z - k.z) < k.m)) return true; } return false; };
    let bad = jam(); if (bad) { const l = Math.hypot(dx, dz), a0 = Math.atan2(dz, dx); for (const t of [25, -25, 50, -50, 75, -75, 95, -95]) { for (let n = 1; n < 40 && bad; n++) { const c = Math.cos(a0 + t * D2R) * l * n * .5, s = Math.sin(a0 + t * D2R) * l * n * .5; g.position.set(at0.x + c, at0.y, at0.z + s); g.updateMatrixWorld(true); if (jam()) break; if (!P.some(([x, z]) => onStand(g, x, z))) { bad = false; dx = c; dz = s; } } if (!bad) break; } }   // up against something: it slides off to one side
    if (bad) { g.position.copy(at0); g.updateMatrixWorld(true); say('The table is wedged. Back off and go around', 1); return false; } S.push = .15;
    for (const k of Object.values(OBJ)) { const e = k.node.matrixWorld.elements; if (k.held || k.in || e[13] < .3 || k.seat && k.seat.par != scene) continue; const l = V(e[12], 0, e[14]).sub(at0).applyAxisAngle(V(0, 1, 0), -g.rotation.y); if (Math.abs(l.x) > g.hx + .02 || Math.abs(l.z) > g.hz + .02) continue; e[12] += dx; e[14] += dz; k.node.matrix.copy(k.node.matrixWorld); if (k.seat) { k.seat.at.x += dx; k.seat.at.z += dz; } }
    if (g == ST1) { RACK.x += dx; RACK.z += dz; } } return true;
}
function blocked(avoid, driving) {                                // driving: tables get pushed and the low part of the lander legs is a ramp.                                         // avoid: treat boulders as walls (1: route planning, also stays near the lander)
  if (WORLD) return WORLD.stop(S.pose); const pts = outline(S.pose);
  for (const [x, z] of pts) { if (Math.hypot(x, z) > (avoid == 1 ? 5.7 : EDGE + .6)) { S.edge = 1; return true; } if (avoid && ROCKS.some(o => o.solid && Math.hypot(x - o.x, z - o.z) < o.m + .02)) return true; if ([180, 120, 240, 60, 0, 300].every(a => x * Math.cos(a * D2R) + z * Math.sin(a * D2R) < APO + .01)) return true; for (const [a, b] of LEGS) if (segNear(a, driving ? a.clone().multiplyScalar(1.1) : b, V(x, 0, z)).distanceTo(V(x, 0, z)) < .06) return true; if (!driving && (onStand(ST1, x, z) || onStand(ST2, x, z))) return true; } return false;
}
function loads() {                                                 // static torque about J1 and J2 from the CAD masses plus what the claw holds
  const m = K.links.slice(2).map((l, i) => [l.m, V(...l.c).applyMatrix4(T[i + 1])]); if (S.held && S.held.free) m.push([S.held.free.mass, V().setFromMatrixPosition(toolR)]);
  const dn = V(0, -9.81, 0).applyQuaternion(rover.quaternion.clone().invert()), f = (i, l) => { const p = JP[i].clone().applyMatrix4(T[i + 1]), a = JA[i].clone().transformDirection(T[i + 1]); return Math.abs(l.reduce((s, [k, c]) => s + c.clone().sub(p).cross(dn.clone().multiplyScalar(k)).dot(a), 0)); }; return [f(0, m), f(1, m.slice(1))];
}

// ---------- cameras ----------
// Where the cameras sit comes from the placement study (study/Overnight report): two on opposite corners of the claw, one low at the front, one under the belly looking back,
// and a pan-tilt on each front deck corner that follows the claw. Positions and aims in the frame of the claw (zero pose) or the rover, lens = half the picture's width in degrees, 0 = plain 60
const CAM = { main: 0, names: ['Orbit view', 'Left claw camera', 'Right claw camera', 'Front camera', 'Left deck camera', 'Right deck camera', 'Belly camera'], short: ['Orbit', 'Claw L', 'Claw R', 'Front', 'Deck L', 'Deck R', 'Belly'], th: 2.35, ph: 1.1, r: 2.6, c: V(-1, .5, 0) }; const cams = [0, 0, 0, 0, 0, 0, 0].map(() => new THREE.PerspectiveCamera(48, 1, .015, 60));
const SPOTS = [null, { claw: 1, p: V(1.289, .346, .0907), d: V(.8775, -.2468, .4113), lens: 75 }, { claw: 1, p: V(1.289, .256, .2407), d: V(.8775, .2468, -.4113), lens: 75 }, { p: V(.14, -.2038, .03), d: V(.9788, .2031, -.0277), lens: 75 }, { p: V(.13, .2162, -.4), lens: 0 }, { p: V(.13, .2162, .4), lens: 0 }, { p: V(.15, -.1738, -.1), d: V(-.9754, -.2205, 0), lens: 80 }];
{ const turn = (g, d) => g.quaternion.setFromRotationMatrix(((x, z) => new M4().makeBasis(x, z.clone().cross(x), z))(d.clone().normalize(), d.clone().cross(V(0, 1, 0)).normalize()));   // x = out of the lens, y = up
  const house = (par, p, d, k) => { const g = new THREE.Group(); g.position.copy(p); turn(g, d); g.scale.setScalar(k); par.add(g); for (const [c, z, x] of [[MAT.dark, [.04, .034, .05], -.032], [MAT.gold, [.004, .036, .052], -.03]]) mesh(new THREE.BoxGeometry(...z), c, g, [x, 0, 0]); cyl(g, MAT.black, .011, .012, [-.009, 0, 0], 'x'); return g; };
  const bar = (par, a, b, w = .012) => { const o = mesh(new THREE.BoxGeometry(a.distanceTo(b), .005, w), MAT.alu, par, a.clone().lerp(b, .5).toArray()); o.quaternion.setFromUnitVectors(V(1, 0, 0), b.clone().sub(a).normalize()); };
  for (const s of SPOTS.slice(1)) { s.g = house(s.claw ? G.claw : G.rover, s.p, s.d || V(1, 0, 0), s.claw ? .6 : .8); s.turn = d => turn(s.g, d); const at = (x, y, z) => s.p.clone().add(V(x, y, z)), n = Math.sign(s.p.z - (s.claw ? CZ : 0));
    if (s.claw) { const b = s.p.clone().addScaledVector(s.d, -.03); bar(G.claw, b, V(b.x - .05, CY + (s.p.y - CY) * .3, CZ + (s.p.z - CZ) * .3)); }
    else if (s.d) { const b = s.p.clone().addScaledVector(s.d.clone().normalize(), -.026); bar(G.rover, b, V(b.x - Math.sign(s.d.x) * .01, -.125, b.z), .02); }
    else { cyl(G.rover, MAT.dark, .017, .034, at(-.034, -.031, 0).toArray()); bar(G.rover, at(-.036, -.048, n * .02), at(-.036, -.048, -n * .13), .036); } } }
function aim() {
  const W0 = rover.matrixWorld, tip = V().setFromMatrixPosition(toolR).applyMatrix4(W0), tc = tip.clone().lerp(V(.2, .1, 0).applyMatrix4(W0), .35); CAM.c.lerp(tc, CAM.snap ? 1 : .12); CAM.snap = 0; const c = cams[0]; c.position.set(CAM.c.x + CAM.r * Math.sin(CAM.ph) * Math.cos(CAM.th), CAM.c.y + CAM.r * Math.cos(CAM.ph), CAM.c.z + CAM.r * Math.sin(CAM.ph) * Math.sin(CAM.th)); c.position.y = Math.max(WORLD ? WORLD.h(c.position.x, c.position.z) + .2 : .06, c.position.y); c.lookAt(CAM.c);
  // the pan-tilts look ahead while the arm is folded over the deck and follow the claw once it reaches out
  const Cw = W0.clone().multiply(T[5]), out = toolR.elements, far = clamp((out[12] - .3) / .2, 0, 1), eye = V(2.2, -.1, 0).lerp(V(out[12] + .05 * out[0], out[13] + .05 * out[1], out[14] + .05 * out[2]), far * far * (3 - 2 * far));
  SPOTS.forEach((s, i) => { if (!s) return; const M = s.claw ? Cw : W0, d = s.d || eye.clone().sub(s.p), c = cams[i]; if (!s.d) s.turn(d); c.position.copy(s.p).applyMatrix4(M); c.up.set(0, 1, 0).transformDirection(M); c.lookAt(d.clone().add(s.p).applyMatrix4(M)); });
  sun.target.position.copy(tip); sun.position.copy(tip).add(WORLD ? V(-9, 10, 5) : V(-3, 6, 2.2));
}
const el = renderer.domElement; let drag = null; el.addEventListener('pointerdown', e => { drag = [e.clientX, e.clientY]; el.setPointerCapture(e.pointerId); }); el.addEventListener('pointermove', e => { if (!drag) return; CAM.th += (e.clientX - drag[0]) * .006; CAM.ph = clamp(CAM.ph - (e.clientY - drag[1]) * .006, .15, 1.62); drag = [e.clientX, e.clientY]; }); el.addEventListener('pointerup', () => drag = null); el.addEventListener('wheel', e => { CAM.r = clamp(CAM.r * Math.exp(e.deltaY * .001), .4, WORLD ? 16 : 8); e.preventDefault(); }, { passive: false });
const mark = new THREE.AxesHelper(.06); mark.material.depthTest = false; mark.renderOrder = 9; mark.matrixAutoUpdate = false; rover.add(mark); const hint = new THREE.Mesh(new THREE.SphereGeometry(.009, 16, 12), new THREE.MeshBasicMaterial({ color: 0x35e07a, depthTest: false, transparent: true, opacity: .85 })); hint.renderOrder = 9; scene.add(hint);
let hoseKey = '';
function drawHose() { const m = OBJ.hose.node.matrixWorld, a = V(0, -.055, -.03).applyMatrix4(m), k = a.toArray().map(x => x.toFixed(3)).join(); if (k == hoseKey) return; hoseKey = k; const b = V(hs.x + .75, .5, hs.z - .4), c = new THREE.CatmullRomCurve3([a, a.clone().add(V(0, -.09, 0)).setY(Math.max(.03, a.y - .12)), a.clone().lerp(b, .5).setY(.03), b.clone().add(V(-.1, -.2, .12)), b.clone().add(V(0, 0, .18)), b]); hoseLine.geometry.dispose(); hoseLine.geometry = new THREE.TubeGeometry(c, 30, .018, 8); }
// the small pictures are drawn to textures, two per frame, so seven views stay cheap
// The wide cameras are fisheyes: rendered flat and very wide, then bent so the angle from the centre grows evenly. f = half angles across and up (0 = plain), e = the flat picture's
// half size, m = rim of the lens. A second, narrower flat picture (i, half size j) keeps the middle of the big view sharp
const LENSU = () => ({ t: { value: null }, i: { value: null }, f: { value: new THREE.Vector2() }, e: { value: new THREE.Vector2() }, j: { value: new THREE.Vector2() }, m: { value: 0 } }), FISH = `uniform sampler2D t, i; uniform vec2 f, e, j; uniform float m; varying vec2 u;
vec3 lens(vec2 u){ if (f.x == 0.) return texture2D(t, u).rgb; vec2 p = (u * 2. - 1.) * f; float l = max(length(p), 1e-5); vec2 q = p / l * tan(min(l, m)); vec3 c = texture2D(t, q / e * .5 + .5).rgb; if (j.x > 0. && l < .82) c = mix(texture2D(i, q / j * .5 + .5).rgb, c, smoothstep(.72, .82, l)); return c * smoothstep(m, m - .03, l); }\n`;
const flat2 = (c, f, m) => { const r = Math.min(m, f.length()), e = f.clone().multiplyScalar(Math.tan(r) / r); c.clearViewOffset(); c.fov = 2 * Math.atan(e.y) / D2R; c.aspect = e.x / e.y; c.updateProjectionMatrix(); return e; };
function optics(n, a, rim = 83 * D2R) {                                            // sets camera n up for a picture a times as wide as high
  const c = cams[n], h = n && SPOTS[n].lens * D2R; c.L = null; if (h) { const f = new THREE.Vector2(Math.min(1, a), Math.min(1, 1 / a)).multiplyScalar(h); c.L = { f, m: rim, e: flat2(c, f, rim) }; } else { c.clearViewOffset(); c.fov = n ? 2 * Math.atan(Math.tan(30 * D2R) / Math.max(1, a)) / D2R : 48; c.aspect = a; c.updateProjectionMatrix(); } return c; }
const newRT = () => new THREE.WebGLRenderTarget(4, 4, { samples: 4, type: THREE.HalfFloatType }), RTB = newRT(), RTI = newRT();
const RT = [0, 1, 2, 3, 4, 5].map(newRT), blitC = new THREE.OrthographicCamera(-1, 1, 1, -1, 0, 1), blitM = new THREE.ShaderMaterial({ uniforms: LENSU(), depthTest: false, depthWrite: false, vertexShader: 'varying vec2 u; void main(){ u = uv; gl_Position = vec4(position.xy, 0., 1.); }', fragmentShader: FISH + 'void main(){ gl_FragColor = vec4(lens(u), 1.);\n#include <colorspace_fragment>\n}' }), blitS = new THREE.Scene(); { const q = new THREE.Mesh(new THREE.PlaneGeometry(2, 2), blitM); q.frustumCulled = false; blitS.add(q); }
// hard mode: small pictures, blur, colour fringing, static and the odd torn line, refreshed 13 times a second
const RTM = new THREE.WebGLRenderTarget(4, 4, { type: THREE.HalfFloatType }); let lastPic = 0;
const fuzzM = new THREE.ShaderMaterial({ uniforms: { ...LENSU(), n: { value: new THREE.Vector2() }, k: { value: 0 } }, depthTest: false, depthWrite: false, vertexShader: blitM.vertexShader, fragmentShader: FISH + `uniform vec2 n; uniform float k;
float h(vec2 p){ p = fract(p * vec2(.1031, .1130) + k); p += dot(p, p.yx + 33.33); return fract((p.x + p.y) * p.x * 7.13); }
vec3 s(vec2 p){ vec2 d = .8 / n; return vec3(lens(p + vec2(1.5 / n.x, 0.)).r, lens(p).g, lens(p - vec2(1.5 / n.x, 0.)).b) * .4 + .15 * (lens(p + d) + lens(p - d) + lens(p + vec2(d.x, -d.y)) + lens(p + vec2(-d.x, d.y))); }
void main(){ vec2 c = floor(u * n), p = u; float b = h(vec2(floor(u.y * 34.), 3.)); if (b > .975) p.x += (h(vec2(floor(u.y * 34.), 9.)) - .5) * .05;
gl_FragColor = vec4(s(p), 1.);\n#include <colorspace_fragment>\n gl_FragColor.rgb += (vec3(h(c), h(c + 71.), h(c + 137.)) - .5) * .17; gl_FragColor.rgb *= .95 + .05 * cos(c.y * 3.14159); }` }), blitQ = blitS.children[0];
function show(rt, x, y, w, h, H, L, inner) { const m = S.hard ? fuzzM : blitM, v = m.uniforms; blitQ.material = m; v.t.value = rt.texture; if (L) { v.f.value.copy(L.f); v.e.value.copy(L.e); v.m.value = L.m; } else v.f.value.set(0, 0); if (inner) { v.i.value = RTI.texture; v.j.value.copy(inner); } else v.j.value.set(0, 0); if (S.hard) { v.n.value.set(rt.width, rt.height).divideScalar(L ? WIDE : 1); v.k.value = Math.floor(performance.now() / 50) * .377 % 1; } renderer.setViewport(x, H - y - h, w, h); renderer.setScissor(x, H - y - h, w, h); renderer.render(blitS, blitC); }
const WIDE = 3;   // a wide picture is drawn this much finer, because the bending stretches its middle
function setHard(on) { S.hard = on; CAM.main = on ? 5 : 0; const e = $('lat'); e.value = on ? 500 : 0; e.disabled = on; e.oninput(); $('tag').style.display = on ? '' : 'none'; queue.length = 0; cmd.clear(); fr = 0; reset(); }
function buttons() { $('go').textContent = S.t > 0 || sent.start ? 'Continue' : 'Start'; $('hard').textContent = S.t > 0 || sent.start ? (S.hard ? 'Restart in normal mode' : 'Restart in hard mode') : 'Hard mode'; }
const pips = [0, 1, 2, 3, 4, 5].map(n => { const e = $('pip' + n); e.classList.toggle("s", n > 1); e.onclick = () => { CAM.main = e.cam; hud(); }; return e; }); let fr = 0;
let pics = true;
// the claw pair is what you line up with, so those two are big and the other four share the space of one: deck left and right above front and belly
const block = (x, y, pw, ph, g, col) => pips.map((_, n) => { if (n < 2) return [x + n * (pw + g), y, pw, ph]; const k = [2, 0, 1, 3][n - 2]; if (col) { const w = (2 * pw - 2 * g) / 4, h = w * .7; return [x + k * (w + g), y + ph + g, w, h]; } const w = (pw - g) / 2, h = (ph - g) / 2; return [x + 2 * (pw + g) + k % 2 * (w + g), y + (k >> 1) * (h + g), w, h]; });
function touchLayout() {                                           // one thin row along the top: beside the logo if there is room, or else under it
  const W = innerWidth, H = innerHeight, g = 5, l = $('home').offsetLeft + $('home').offsetWidth + 10, r = $('tbar').offsetLeft - 10, beside = r - l >= 300, x0 = beside ? l : 12, room = beside ? r - l : W - 24, pw = Math.floor(Math.min(Math.min(W, H) >= 700 ? 190 : 116, (room - 2 * g) / 3)), ph = Math.round(pw * .7), y0 = beside ? 10 : 58;
  CAM.lift = W < H ? (196 - (pics ? y0 + ph : 50)) / 2 : 0;   // centre the view between the pictures and the pads
  return block(x0 + (room - 3 * pw - 2 * g) / 2, y0, pw, ph, g);
}
function layout() {                                                // a row between the two bottom panels, or a stack above the controls on narrow windows
  if (TOUCH) return place(touchLayout());
  const W = innerWidth, H = innerHeight, lw = $('bot').offsetWidth, rw = $('ctl').offsetWidth, ch = $('ctl').offsetHeight, room = W - 48 - lw - rw, g = 8; if (room >= 620) { const pw = Math.floor(Math.min(360, H * .37, (room - 2 * g) / 3)), ph = Math.round(pw * .7); CAM.lift = ph * .5; return place(block(24 + lw + (room - 3 * pw - 2 * g) / 2, H - ph - 12, pw, ph, g)); }
  const y0 = 22 + $('home').offsetHeight, ph = Math.max(60, Math.min(130, (H - ch - 32 - y0) / 1.5)), pw = Math.round(ph / .7); CAM.lift = 0; return place(block(W - 12 - 2 * pw - g, y0, pw, ph, g, 1));   // below the team logo
}
function place(R) {
  return pips.map((e, n) => { const r = R[n].map(Math.round), k = `left:${r[0]}px;top:${r[1]}px;width:${r[2]}px;height:${r[3]}px` + (pics ? '' : ';display:none'); if (e.k != k) { e.k = k; e.style.cssText = k; } return r; });
}
const TURNS = [[0, 1], [2, 3], [0, 1], [4, 5]], SLOWT = [0, 1, 2, 0, 1, 3, 0, 1, 4, 0, 1, 5];   // which pictures are redrawn on which frame: the claw pair twice as often
function draw(rt, c, w, h) { rt.setSize(Math.round(w), Math.round(h)); renderer.setRenderTarget(rt); renderer.render(scene, c); renderer.setRenderTarget(null); }
// the green dot in every view: life size in the orbit view, a few pixels wide on a camera picture w x h whatever its distance
const dot = (c, w, h, orbit) => { hint.visible = !!S.cand; if (!S.cand) return; const r = c.L ? c.L.f.x * 2 / w : 2 * Math.tan(c.fov * D2R / 2) / h; hint.scale.setScalar(orbit ? 1 : hint.position.distanceTo(c.position) * r * clamp(w * .016, 4, 9) / .009); };
function render() {
  placeArm(); aim(); drawHose(); mark.matrix.copy(S.tgt); mark.matrixWorldNeedsUpdate = true; if (S.cand) hint.position.copy(S.cand.c); const W = innerWidth, H = innerHeight, P = layout(), list = [1, 2, 3, 4, 5, 6].map(i => i == CAM.main && !S.hard ? 0 : i), pr = renderer.getPixelRatio(), now = performance.now(), fresh = !S.hard || fr < 3 || now - lastPic > 75; if (fresh) lastPic = now;
  renderer.shadowMap.autoUpdate = true; const c = optics(CAM.main, W / H, 86 * D2R); if (!c.L) c.setViewOffset(W, H, 0, CAM.lift, W, H); mark.visible = CAM.main == 0; dot(c, W, H, !CAM.main); renderer.setViewport(0, 0, W, H); renderer.setScissor(0, 0, W, H);
  if (S.hard) { if (fresh) { const m = .42 * (c.L ? WIDE : 1); draw(RTM, c, W * m, H * m); mainL = c.L; } show(RTM, 0, 0, W, H, H, mainL); }
  else if (c.L) { const m = Math.min(FINE[0] * pr, 3000 / Math.max(W, H)), L = c.L; draw(RTB, c, W * m, H * m); renderer.shadowMap.autoUpdate = false; const q = L.f.clone().clampScalar(0, .84).multiplyScalar(Math.tan(.84) / .84), k = Math.min(FINE[1] * pr, 2400 / Math.max(W, H)); c.fov = 2 * Math.atan(q.y) / D2R; c.aspect = q.x / q.y; c.updateProjectionMatrix(); draw(RTI, c, W * k * q.x / L.f.x, H * k * q.y / L.f.y); show(RTB, 0, 0, W, H, H, L, q); }
  else renderer.render(scene, c); renderer.shadowMap.autoUpdate = false; mark.visible = hint.visible = false;
  if (fresh && pics) for (const n of fr < 3 ? [0, 1, 2, 3, 4, 5] : S.hard ? (fr % 2 ? [0, 2, 4] : [1, 3, 5]) : level || c.L ? [SLOWT[fr % 12]] : TURNS[fr % 4]) { const [, , w, h] = P[n], k = optics(list[n], w / h), m = (S.hard ? .62 : pr) * (k.L ? WIDE : 1); dot(k, w, h, !list[n]); draw(RT[n], k, w * m, h * m); RT[n].L = k.L; } hint.visible = false; if (fresh) fr++;
  if (pics) P.forEach(([x, y, w, h], n) => { show(RT[n], x, y, w, h, H, RT[n].L); const e = pips[n]; e.classList.toggle('sel', !!S.hard && list[n] == CAM.main); if (e.cam != list[n]) { e.cam = list[n]; e.firstChild.textContent = (TOUCH || n > 1 && innerWidth < 1500 ? CAM.short : CAM.names)[list[n]]; } });
}
let mainL = null; const FINE = [.85, .95];   // how finely the two halves of a big wide picture are drawn: rim, middle
const resize = () => { renderer.setSize(innerWidth, innerHeight); }; addEventListener('resize', resize);

// ---------- HUD ----------
const TASKS = [['tube', 'Put the sample tube in the cache'], ['cache', 'Cache in the drawer, drawer shut'], ['door', 'Undo the latch, open the panel'], ['type', kt('Autonomous typing (T)', 'Autonomous typing')], ['sw', 'Flip all six switches'], ['button', 'Press the launch button'], ['knob', 'Turn the knob'], ['valve', 'Quarter-turn the valve'], ['key', 'Move the key to the ARM lock, turn it'], ['hose', 'Connect the fuel hose']];
// ---------- leaderboard and anonymous usage counts (counts are off unless the page sets window.GAME_DATA)
const URLD = window.GAME_DATA || '', visit = Math.random().toString(36).slice(2, 10) + Date.now().toString(36); let sent = {}, runNo = 0, board = (window.BOARD || [{ name: 'Claude (par)', time: '7:23' }]).map(o => ({ name: String(o.name), mode: o.mode || 'Normal', time: String(o.time).split(':').reduce((s, x) => s * 60 + +x, 0) }));
const mmss = t => `${Math.floor(t / 60)}:${String(Math.floor(t % 60)).padStart(2, '0')}`, mine = () => { try { return JSON.parse(localStorage.getItem('mmrt-times') || '[]'); } catch { return []; } };
const report = o => JSON.stringify({ id: visit + '-' + runNo, mode: S.hard ? 'Hard' : 'Normal', touch: TOUCH, done: Object.keys(S.done), t: Math.round(S.t), cams: S.camT.map(Math.round), ...o });
function track(o) { if (!URLD || window.SIM.hold) return; try { navigator.sendBeacon(URLD, new Blob([report(o)], { type: 'text/plain' })); } catch { } }
// Names keep symbols and emoji. Only invisible characters and tall stacks of accents go; the board shows names as plain text, so nothing in them can run.
const cleanName = t => [...t.normalize('NFC').replace(/[^\P{C}\u200d]|[\u2028\u2029]/gu, '').replace(/(\p{M}{2})\p{M}+/gu, '$1').replace(/\s+/g, ' ').trim()].slice(0, 16).join('').trim();
const plain = t => t.replace(/[^\w .'-]/g, '').trim(), same = (m, o) => Math.abs(m.time - o.time) < .06 && plain(m.name) == plain(o.name);   // the sheet used to drop symbols from names
// ---------- how the rover is driven (USAGE_DATA.md, build/usage.py): the motion of every joint, the body and the suspension four times a second while anything moves, plus raw
// presses. Motion comes first on purpose: it means the same whatever the controls look like, and nothing here names a task or an object. Sent once a minute
const LET = { ArrowUp: 'W', ArrowDown: 'S', ArrowLeft: 'A', ArrowRight: 'D', KeyW: 'I', KeyS: 'K', KeyA: 'J', KeyD: 'L', KeyR: 'R', KeyF: 'F', KeyQ: 'Q', KeyE: 'E', Space: 'U', KeyX: 'O', KeyJ: 'N', KeyL: 'M', KeyI: 'P', KeyK: ';', ShiftLeft: '_', ShiftRight: '_', KeyV: 'H', KeyB: 'B', KeyT: 'T', KeyC: 'C', KeyH: '?', KeyU: '^', Backspace: '<' };
const USE = { on: URLD && !navigator.globalPrivacyControl && navigator.doNotTrack != '1', b: [], n: 0, at: 0, t: 0, s: 0, was: null, fl: '', id: '' };
function use(k, v) { if (!USE.on || !S.running || USE.n > 240) return; const t = performance.now(); if (!USE.b.length) { USE.id = visit + '-' + (WORLD ? 'oliver' : sent.start ? runNo : runNo + 1); USE.at = USE.t = t; USE.was = null; USE.fl = ''; USE.b.push(`0#3,rover-keys-1,${S.hard ? 'Hard' : 'Normal'},${TOUCH ? 'touch' : 'keys'},${S.latency},${S.speed},${WORLD ? 'open' : 'lander'}`); for (const c of cmd) USE.b.push('0+' + (LET[c] || c)); } const d = Math.round((t - USE.t) / 10); USE.b.push(d + k + v); USE.t += d * 10; }
function useTick(t) { if (!USE.on || !S.running) return; if (t - USE.s > 245) { USE.s = t; const d = x => Math.round(x / D2R * 10), e = rover.matrixWorld.elements, L = loads(), mm = x => Math.round(x * 1000), u = SUS.u;
    const w = [mm(S.pose.x), mm(S.pose.z), d(S.pose.yaw), d(Math.asin(clamp(e[1], -1, 1))), d(Math.asin(clamp(e[9], -1, 1))), mm(S.q[0]), ...S.q.slice(1).map(d), d(S.open), Math.round(L[0] * 10), Math.round(L[1] * 10), d(u[3]), d(u[4]), d(u[5]), Math.round((S.held && S.held.free ? S.held.free.mass : 0) * 100)];
    const f = `${S.contact ? 'c' : ''}${S.auto ? 'a' : ''}${S.goto ? 'g' : ''}${S.flip ? 'f' : ''}${S.slow ? 's' : ''}${CAM.main}`; if (!USE.b.length || f != USE.fl) { use('%', f); USE.fl = f; }   // a new part starts with the flags and then a full sample
    if (!USE.was) { use('=', w.join()); USE.was = w; } else if (w.some((x, i) => x != USE.was[i])) { use('~', w.map((x, i) => x - USE.was[i] || '').join().replace(/,+$/, '')); USE.was = w; } }
  if (USE.b.length && t - USE.at > 60000) useSend(); }
async function useSend(now) { if (!USE.b.length) return; const d = USE.b.join('\n'), o = { ev: 'log', id: USE.id, n: USE.n++, z: '' }; USE.b = [];   // now: the page is closing, no time to squeeze it
  try { let out = d; if (!now && window.CompressionStream) { const u = new Uint8Array(await new Response(new Blob([d]).stream().pipeThrough(new CompressionStream('gzip'))).arrayBuffer()); let x = ''; for (const c of u) x += String.fromCharCode(c); out = btoa(x); o.z = 'gz'; } navigator.sendBeacon(URLD, new Blob([JSON.stringify({ ...o, d: out })], { type: 'text/plain' })); } catch { } }
addEventListener('visibilitychange', () => { if (document.hidden) useSend(true); });
let latest = null;                                                 // the run just saved, shown on the start screen
const ordinal = n => n + (n % 100 > 10 && n % 100 < 14 ? 'th' : ['th', 'st', 'nd', 'rd'][n % 10] || 'th');
function ranked() { const M = mine(); if (latest && !M.some(m => m.name == latest.name && m.time == latest.time)) M.push(latest); return [...board.filter(o => !M.some(m => same(m, o))), ...M.map(o => ({ ...o, me: 1, now: latest && o.name == latest.name && o.time == latest.time }))].sort((a, b) => a.time - b.time); }
function drawBoard() {
  const L = ranked(), k = L.findIndex(o => o.now), row = o => { const r = document.createElement('tr'); r.className = o.now ? 'me now' : o.me ? 'me' : ''; for (const t of [L.indexOf(o) + 1, o.name + (o.me && !o.now ? ' (this browser)' : ''), o.mode, mmss(o.time)]) { const d = document.createElement('td'); d.textContent = t; r.append(d); } return r; };
  $('board').replaceChildren(...L.slice(0, 10).map(row), ...(k > 9 ? [row(L[k])] : []));
}
function showSaved(state) {                                        // the start screen's banner about the run just saved
  const e = $('saved'), place = ranked().findIndex(o => o.now) + 1; e.style.display = latest ? '' : 'none'; if (!latest) return; e.className = state; $('savedt').textContent = `${ordinal(place)} place: ${latest.name}, ${mmss(latest.time)}`;
  $('saveds').textContent = { sending: 'Sending it to the leaderboard…', on: 'You\'re on the leaderboard.', sent: 'Sent to the leaderboard. Everyone else will see it soon.', local: 'Saved in this browser. Email us your time to get on the public board.', bad: 'It\'s saved in this browser, but it didn\'t reach the public leaderboard.' }[state]; $('again').style.display = state == 'bad' ? '' : 'none';
}
const getBoard = () => fetch(URLD).then(r => r.json()).then(L => { board = [...board.filter(o => !o.web), ...L.filter(o => o.time > 0 && o.name).map(o => ({ ...o, name: String(o.name), web: 1 }))]; drawBoard(); });
async function submitRun(o, body) {                                // send the time, then look for it on the public board
  const now = st => { if (latest == o) showSaved(st); }, there = () => getBoard().then(() => board.some(b => b.web && same(o, b))).catch(() => false); now('sending'); let ok = false;
  try { ok = (await fetch(URLD, { method: 'POST', body, keepalive: true })).ok; } catch { }
  now(await there() ? 'on' : ok ? 'sent' : 'bad'); $('again').onclick = () => submitRun(o, body);
}
let finAt = 0; const naming = () => S.fin && !S.eased && !S.saved;   // a finished run waits for its name: no Escape, no click outside, no game keys, a warning before the page closes
$('fin').addEventListener('cancel', e => { if (naming()) e.preventDefault(); }); $('fin').addEventListener('close', () => { if (naming()) $('fin').showModal(); });
addEventListener('keydown', e => { if ($('fin').open && (e.key == 'Escape' && naming() || performance.now() - finAt < 900 || e.repeat && e.key.length == 1)) { e.preventDefault(); e.stopImmediatePropagation(); } }, true);   // keys still held from driving don't end up in the name
addEventListener('beforeunload', e => { if ($('fin').open && naming()) e.preventDefault(); });
function progress(n) { if (!S.running) return; if (!sent.start) { sent.start = 1; sent.n = 0; runNo++; track({ ev: 'start' }); } if (n > sent.n) { sent.n = n; track({ ev: 'task' }); }
  if (n == TASKS.length && !S.fin) { S.fin = S.t; say(`All ten done in ${mmss(S.fin)}`); msgT = 20; track({ ev: 'finish', time: S.fin }); if (window.SIM.hold) return; $('fint').textContent = `All ten done in ${mmss(S.fin)}`; const place = [...board, ...mine()].filter(o => o.time <= S.fin).length + 1, claude = board.find(o => /^Claude/.test(o.name)); $('finr').textContent = S.eased ? '' : `That's ${place}${place % 10 == 1 && place % 100 != 11 ? 'st' : place % 10 == 2 && place % 100 != 12 ? 'nd' : place % 10 == 3 && place % 100 != 13 ? 'rd' : 'th'} on the leaderboard.${claude && S.fin < claude.time ? ' You beat Claude!' : ''}`; $('set').classList.remove('open'); $('finn').textContent = S.eased ? 'Times count at 100% arm speed or slower and 1.5 mm aim error or more, so this one stays off the board.' : URLD ? 'Add your name to the leaderboard.' : 'Add your name to save it in this browser, then email us to get on the public board.'; $('finf').style.display = S.eased ? 'none' : ''; $('finx').style.display = S.eased ? '' : 'none'; queue.length = 0; cmd.clear(); finAt = performance.now(); $('fin').showModal(); } }
addEventListener('pagehide', () => { useSend(true); if (sent.start) track({ ev: 'leave' }); });
let msgT = 0; const say = (m, bad) => { const e = $('msg'); e.textContent = m; e.className = bad ? 'bad' : ''; msgT = 3.5; };
const KEYS = [['W A S D', 'drive the rover'], ['I K', 'claw forward / back'], ['J L', 'claw left / right'], ['R F', 'claw up / down'], ['Q E', 'roll claw'], ['N M', 'turn left / right'], ['P ;', 'tilt up / down']];
$('tasks').innerHTML = TASKS.map(([k, t]) => `<li id="t_${k}">${t}</li>`).join(''); $('joints').innerHTML = NAMES.map((n, i) => `<div class="j"><span>${n}</span><i><b id="jb${i}"></b></i><em id="jv${i}"></em></div>`).join('');
let wrist = false, slowOn = false; const PADT = { KeyW: 'Fwd', KeyS: 'Back', KeyA: 'Left', KeyD: 'Right', KeyR: 'Up', KeyF: 'Down', KeyI: 'Tilt up', KeyK: 'Tilt down', KeyJ: 'Turn left', KeyL: 'Turn right' };
function padText() { $('wr').classList.toggle('on', wrist); $('wr').setAttribute('aria-pressed', wrist); for (const b of document.querySelectorAll('#padr [data-k]')) { const t = PADT[wrist && b.dataset.w || b.dataset.k]; if (t) b.textContent = t; } }
function touchTick(n) {
  $('tclk').textContent = $('clock').textContent + (WORLD ? '  Sandbox' : `  ${n}/${TASKS.length}`); $('tclk').classList.toggle('hard', !!S.hard); if (!queue.length) slowOn = cmd.has('ShiftLeft'); $('slow').classList.toggle('on', slowOn);
  const near = V().setFromMatrixPosition(toolR).applyMatrix4(rover.matrixWorld).distanceTo(V(0, KBY, KBZ).applyMatrix4(FB.matrixWorld)) < .65; $('tauto').classList.toggle('show', near && !S.auto && !S.held && !S.done.type && door.x >= 80 * D2R);
}
function hud() { if (TOUCH) padText(); $('keys').innerHTML = KEYS.map(([k, t]) => `<div>${k.split(' ').map(x => `<kbd>${x}</kbd>`).join('')}<span>${t}</span></div>`).join(''); $('cam').textContent = CAM.names[CAM.main]; }
$('cambtn').onclick = e => { press('KeyC'); e.target.blur(); }; $('finf').onsubmit = e => { e.preventDefault(); if (S.saved) return; const name = cleanName($('name').value); if (!/[\p{L}\p{N}\p{P}\p{S}]/u.test(name)) { $('finn').textContent = 'Type a name first.'; $('name').value = ''; $('name').focus(); return; } S.saved = 1; $('name').blur(); const o = { name, time: Math.round(S.fin * 10) / 10, mode: S.hard ? 'Hard' : 'Normal' }; try { localStorage.setItem('mmrt-times', JSON.stringify([...mine(), o])); } catch { } const body = report({ ev: 'time', name, time: o.time }); latest = o; reset(); S.running = false; $('fin').close(); $('help').classList.remove('off'); buttons(); drawBoard(); showSaved(URLD ? 'sending' : 'local'); $('help').firstElementChild.scrollTop = 0; $('help').scrollTop = 0; if (URLD) submitRun(o, body); else { const a = $('mail'); a.style.display = ''; a.href = 'mailto:rover@missouri.edu?subject=' + encodeURIComponent('Rover game time: ' + mmss(o.time)) + '&body=' + encodeURIComponent(`Name for the board: ${name}\nTime: ${mmss(o.time)} (${o.mode})\nPlease attach a screenshot of the finished checklist.`); } }; $('flipb').onclick = upright; if (!TOUCH) $('first').tabIndex = -1; else $('first').onclick = e => { e.currentTarget.blur(); start(); press('KeyV'); }; $('finx').onclick = () => $('fin').close();
drawBoard(); if (URLD) { $('count2').style.display = ''; getBoard().catch(() => { }); }
$('hard').onclick = () => { setHard(!S.hard); $('help').classList.add('off'); start(); $('hard').blur(); }; $('go').onclick = () => { $('help').classList.add('off'); start(); $('go').blur(); };
for (const [id, f, u] of [['lat', 'latency', ' ms'], ['spd', 'speed', '%'], ['err', 'aim', ' mm']]) { const e = $(id), g = () => { S[f] = +e.value / (id == 'spd' ? 100 : 1); $(id + 'v').textContent = e.value + u; }; e.oninput = g; e.onchange = () => e.blur(); g(); }
function hudTick() {
  if (S.speed > 1 || S.aim < 1.5) S.eased = 1; const left = Math.max(0, 1800 - (S.fin || S.t)), mm = Math.floor(left / 60), ss = Math.floor(left % 60); $('clock').textContent = `${mm}:${String(ss).padStart(2, '0')}`; let n = 0; for (const [k] of TASKS) { $('t_' + k).classList.toggle('ok', !!S.done[k]); n += S.done[k] ? 1 : 0; } $('count').textContent = `${n} of ${TASKS.length}`; if (WORLD) $('clock').textContent = `${Math.abs(S.flip ? 0 : S.drv[0] * (S.climb || 1)).toFixed(2)} m/s`; else progress(n); if (TOUCH) touchTick(n);
  S.q.forEach((q, i) => { const [a, b] = LIM[i], g = (q - a) / (b - a), f = i ? g : 1 - g; $('jb' + i).style.left = (f * 100).toFixed(1) + '%'; $('jb' + i).className = f < .02 || f > .98 ? 'lim' : ''; $('jv' + i).textContent = i ? Math.round(q / D2R) + '°' : Math.round((q - a) * 1000) + ' mm'; });
  const L = loads(); [[67, 157], [67, 157]].forEach(([r, p], i) => { const e = $('l' + i); e.style.width = clamp(L[i] / p * 100, 0, 100) + '%'; e.className = L[i] > r ? 'bad' : L[i] > .8 * r ? 'warn' : ''; $('lv' + i).textContent = Math.round(L[i]) + ' N·m'; });
  { const [p, o] = (S.flip && S.att || SUS.u.slice(1)).map(x => x / D2R); $('tilt').textContent = `${Math.abs(p).toFixed(0)}° ${p > .5 ? 'nose up' : p < -.5 ? 'nose down' : 'pitch'}, ${Math.abs(o).toFixed(0)}° ${o > .5 ? 'right' : o < -.5 ? 'left' : 'roll'}`; } const st = $('state'), wristFlat = Math.abs(S.q[4]) < 8 * D2R && S.sing > 6 * D2R; let s = '', c = ''; if (S.auto) { s = 'AUTONOMOUS, hands off'; c = 'auto'; } else if (S.contactT > 0) { s = 'Contact'; c = 'bad'; } else if (wristFlat) { s = 'Wrist is straight: it can\'t turn sideways. ' + kt('Tilt it with P or ;', 'Tap Wrist and tilt it'); c = 'warn'; } else if (S.rollEnd) { s = 'Claw roll stops at 90°'; c = 'warn'; } else if (S.held) { s = 'Holding ' + S.held.g.title.toLowerCase(); c = 'ok'; } else if (S.cand) { s = 'Lined up on ' + S.cand.g.title.toLowerCase() + kt(': hold U', ': hold Close'); c = 'ok'; } st.textContent = s; st.className = c;
  if (Math.abs(S.q[1] - POSES.rest[1] * D2R) > .06) S.unf = 1; $('first').style.display = S.running && !WORLD && !S.unf && !S.flip && $('help').classList.contains('off') ? '' : 'none';
  $('grip').textContent = `Claw ${Math.round(gap(S.open) * 1000)} mm`; $('pen').textContent = S.penal ? `Keyboard touches: ${S.penal}` : ''; $('goal').textContent = S.goal; if (msgT > 0) { msgT -= .1; if (msgT <= 0) $('msg').textContent = ''; }
}

// ---------- sound ----------
// Recordings listed in window.SNDS (sounds/sounds.json), loaded after the page. Until they are ready, or if they fail, the same sounds are made in code. It only watches the game state once a frame, so it can't change how the game plays.
const SND = (() => {
  const AC = window.AudioContext || window.webkitAudioContext, o = { n: {}, ctx: null, out: null, force: {} }, bank = {}, smp = {}; let noise, arm, claw, wheels, dirt, was = null, lastHit = 0, lastDot = 0;
  const now = () => o.ctx.currentTime;
  const voice = (src, type, f) => { const c = o.ctx, g = c.createGain(), l = c.createBiquadFilter(); g.gain.value = 0; l.type = type; l.frequency.value = f; for (const s of src) { s.connect(l); s.start(); } l.connect(g).connect(o.out); return { g: g.gain, l: l.frequency, src, v: 0 }; };
  const osc = (type, f, d = 0) => { const s = o.ctx.createOscillator(); s.type = type; s.frequency.value = f; s.detune.value = d; return s; }, hiss = () => { const s = o.ctx.createBufferSource(); s.buffer = noise; s.loop = true; return s; };
  const LIST = window.SNDS || {}, got = {}, fetchAll = () => { for (const k in LIST) got[k] = Promise.all(LIST[k].files.map(f => fetch(f).then(r => { if (!r.ok) throw Error(f); return r.arrayBuffer(); }))).catch(() => null); };
  if (document.readyState == 'complete') fetchAll(); else addEventListener('load', fetchAll);
  const load = async () => { for (const k in LIST) { const a = await got[k]; if (!a) continue; try { const bufs = await Promise.all(a.map(b => o.ctx.decodeAudioData(b))); if (!bank[k]) o.use(k, { bufs, gain: LIST[k].gain, vary: LIST[k].vary, loop: LIST[k].loop }); } catch { } } o.ready = Object.keys(bank).length; };
  function make() {
    const c = o.ctx = new AC(); try { if (navigator.audioSession) navigator.audioSession.type = 'ambient'; } catch { }   // on iPhones: don't stop the player's music
    o.out = c.createGain(); o.out.gain.value = .7; o.end = c.createDynamicsCompressor(); o.end.attack.value = .001; o.end.ratio.value = 20; o.out.connect(o.end).connect(c.destination);
    noise = c.createBuffer(1, c.sampleRate * 2, c.sampleRate); const d = noise.getChannelData(0); for (let i = 0; i < d.length; i++) d[i] = Math.random() * 2 - 1;
    arm = voice([osc('sawtooth', 90), osc('triangle', 180, 9)], 'lowpass', 1000); claw = voice([osc('square', 260)], 'lowpass', 900); wheels = voice([osc('sawtooth', 45), osc('sawtooth', 45, 14)], 'lowpass', 450); dirt = voice([hiss()], 'lowpass', 420); load();
  }
  const set = (v, g, f) => { const t = now(); if (Math.abs(g - v.v) > .001 || !g && v.v) { v.v = g; v.g.setTargetAtTime(g, t, .04); } if (g && f) for (const s of v.src) s.frequency.setTargetAtTime(f * (s.type == 'triangle' ? 2 : 1), t, .05); };
  let dest = null;                                                 // where one-shot sounds made in code go; the slide stops put a left/right panner here
  const env = (node, g, len, at) => { const e = o.ctx.createGain(); e.gain.setValueAtTime(g, at); e.gain.exponentialRampToValueAtTime(.0005, at + len); node.connect(e).connect(dest || o.out); node.start(at); node.stop(at + len); };
  const tone = (f, len, g, at = 0, to = f, type = 'sine') => { const s = osc(type, f), t = now() + at; s.frequency.setValueAtTime(f, t); s.frequency.exponentialRampToValueAtTime(to, t + len); env(s, g, len, t); };
  const puff = (f, len, g, at = 0) => { const s = hiss(), l = o.ctx.createBiquadFilter(), e = o.ctx.createGain(), t = now() + at; l.type = 'bandpass'; l.frequency.value = f; e.gain.setValueAtTime(g, t); e.gain.exponentialRampToValueAtTime(.0005, t + len); s.connect(l).connect(e).connect(dest || o.out); s.start(t, Math.random()); s.stop(t + len); };
  const clunk = (k, side) => {                                     // the slide's carriage meets its end stop: a knock and a short ring, from that side, the left one lower
    const c = o.ctx, v = .45 + .55 * k, f = side < 0 ? .8 : 1.12; if (c.createStereoPanner) { dest = c.createStereoPanner(); dest.pan.value = .7 * side; dest.connect(o.out); }
    try { tone(170 * f, .13, .6 * v, 0, 70 * f); puff(1500 * f, .035, .6 * v); tone(610 * f, .16, .1 * v, .004, 590 * f, 'triangle'); } finally { dest = null; } };
  const FX = {
    dot: () => tone(880, .07, .05), grip: () => { puff(1800, .05, .35); tone(190, .09, .3, .01, 120); }, drop: () => puff(1300, .05, .22), key: () => puff(2600, .025, .3), click: () => { puff(3000, .03, .4); tone(420, .03, .12); },
    hit: () => { tone(150, .12, .3, 0, 60); puff(700, .06, .3); }, thud: k => { tone(110, .2, .55 * k, 0, 42); puff(400, .12, .5 * k); }, crash: () => { for (const [t, k] of [[0, 1], [.22, .7], [.5, .5]]) { tone(90, .3, .6 * k, t, 35); puff(900, .2, .5 * k, t); } },
    stopL: k => clunk(k, -1), stopR: k => clunk(k, 1),
    task: () => { tone(659, .16, .16, 0, 659, 'triangle'); tone(988, .32, .16, .11, 988, 'triangle'); }, win: () => [523, 659, 784, 1047, 1319].forEach((f, i) => tone(f, i == 4 ? .9 : .22, .17, .35 + i * .13, f, 'triangle')),
  };
  // recorded sounds: bank[slot] = { bufs, gain, loop: [start, end] }. Empty bufs = silent. A slot without an entry uses the sound made in code.
  o.use = (slot, b) => { if (b) bank[slot] = b; else delete bank[slot]; if (smp[slot]) { smp[slot].g.setTargetAtTime(0, now(), .02); smp[slot].s.stop(now() + .15); delete smp[slot]; } };
  const loop = (slot, on, rate, tau = .05) => { const b = bank[slot]; if (!b || !b.bufs.length) return; let v = smp[slot]; if (!v) { if (!on) return; const s = o.ctx.createBufferSource(), g = o.ctx.createGain(); s.buffer = b.bufs[0]; s.loop = true; if (b.loop) [s.loopStart, s.loopEnd] = b.loop; g.gain.value = 0; s.connect(g).connect(o.out); s.start(0, s.loopStart); v = smp[slot] = { s, g: g.gain, v: 0 }; }
    const g = on * b.gain; if (Math.abs(g - v.v) > .001 || !g && v.v) { v.v = g; v.g.setTargetAtTime(g, now(), tau); } if (on) v.s.playbackRate.setTargetAtTime(rate, now(), .06); };
  const shot = (b, k) => { if (!b.bufs.length) return; let i = Math.floor(Math.random() * b.bufs.length); if (i == b.last) i = (i + 1) % b.bufs.length; b.last = i; const s = o.ctx.createBufferSource(), g = o.ctx.createGain(); s.buffer = b.bufs[i]; if (b.vary) s.playbackRate.value = 1 + (Math.random() - .5) * b.vary; g.gain.value = b.gain * (.35 + .65 * k); s.connect(g).connect(o.out); s.start(); };
  const play = o.play = (n, k = 1) => { o.n[n] = (o.n[n] || 0) + 1; if (bank[n]) shot(bank[n], k); else FX[n](k); };
  o.wake = () => { if (!AC || document.hidden) return; try { if (!o.ctx) make(); if (o.ctx.state != 'running') o.ctx.resume().catch(() => { }); } catch { } };   // browsers only allow sound after a click, tap or key
  for (const e of ['pointerdown', 'pointerup', 'click', 'keydown']) addEventListener(e, o.wake, true);
  document.addEventListener('visibilitychange', () => { if (!o.ctx) return; if (document.hidden) o.ctx.suspend().catch(() => { }); else o.wake(); });
  o.tick = dt => {
    if (!o.ctx || o.ctx.state != 'running') { was = null; return; }
    const s = { t: S.t, q: S.q.slice(), open: S.open, held: S.held, hit: S.contactT > 0, dot: S.cand && S.cand.g, flip: S.flip, n: Object.keys(S.done).length, keys: keys.reduce((n, k) => n + k.down, 0), sw: SW.map(a => a.on).join() + button.was, vy: Object.values(OBJ).map(b => b.held ? 0 : b.vy), a: 0, c: 0 }, w = was; was = s; if (!w || s.t < w.t || dt <= 0) return;   // first frame or a restart: nothing to compare with
    const ease = (a, b) => a + (Math.min(1, b) - a) * Math.min(1, dt / .07), T = o.ctx.currentTime;
    { const q = s.q[0], [lo, hi] = LIM[0], v = (q - w.q[0]) / dt, e = q <= lo + 1e-4 ? -1 : q >= hi - 1e-4 ? 1 : 0; s.sv = v; s.stop = e || (w.stop < 0 && q < lo + .004 || w.stop > 0 && q > hi - .004 ? w.stop : 0);   // counts again once it has moved 4 mm off the stop
      if (e && e != w.stop && w.stop !== undefined) { const k = Math.max(Math.abs(v), Math.abs(w.sv || 0)) / VMAX[0]; if (k > .05) play(e * slideDir.z > 0 ? 'stopR' : 'stopL', Math.min(1, k)); } } s.a = ease(w.a, Math.max(...s.q.map((q, i) => Math.abs(q - w.q[i]) / dt / VMAX[i]))); s.c = ease(w.c, Math.abs(s.open - w.open) / dt / .75);
    const F = o.force, a = F.arm || (s.a > .02 && !S.flip ? s.a : 0), c = F.claw || (s.c > .05 ? s.c : 0), d = F.wheels || (S.flip ? 0 : Math.min(1, Math.hypot(S.drv[0], S.drv[1] * .5) / .72)), dr = d > .02 ? d : 0;
    set(arm, bank.arm ? 0 : a && .035 + .07 * a, 75 + 150 * a); set(claw, bank.claw ? 0 : c && .02 + .025 * c, 190 + 110 * c); set(wheels, bank.wheels ? 0 : dr && .05 + .13 * dr, 55 + 60 * dr); set(dirt, bank.wheels ? 0 : dr * .16);
    loop('arm', a && .4 + .6 * a, .8 + .4 * a); loop('claw', c && .5 + .5 * c, .85 + .3 * c); loop('wheels', dr && .35 + .65 * dr, .75 + .35 * dr, .09); loop('wind', F.wind || (S.running ? 1 : 0), 1, .7);
    if (s.held && !w.held) play('grip'); else if (!s.held && w.held) play('drop'); if (s.dot && s.dot != w.dot && !s.held && !w.held && !S.auto && T - lastDot > .5) { lastDot = T; play('dot'); }
    if (s.hit && !w.hit && !S.auto && T - lastHit > .4) { lastHit = T; play('hit'); } if (s.keys > w.keys) play('key'); if (s.sw != w.sw) play('click'); if (s.flip == 1 && !w.flip) play('crash');
    s.vy.forEach((v, i) => { if (!v && w.vy[i] > .5 && !Object.values(OBJ)[i].held) play('thud', Math.min(1, w.vy[i] / 2.5) * (Object.values(OBJ)[i].mass > 1 ? 1 : .45)); });
    if (s.n > w.n) { play('task'); if (s.n == TASKS.length) play('win'); }
  };
  return o;
})();

// ---------- Sandbox mode (Oliver mode in the code): a 56 x 56 m desert sandbox, far from the lander, for trying out the driving ----------
// WORLD.h = ground height, WORLD.ride = wheel centre height, WORLD.pull = drive with limited grip. Local map: x east, z south, middle at (OX, 0).
function makeOliver() {
  const OX = 300, H = 28, N = 468, D = 2 * H / N, W = N + 1, R = K.wheelR, LX = -9, LY = 10, LZ = 5, cars = [], obs = [], posts = [], grp = new THREE.Group(); grp.position.x = OX; scene.add(grp);
  let sd = 77; const rnd = () => (sd = (sd * 16807) % 2147483647) / 2147483647, P = new Uint8Array(512); for (let i = 0; i < 256; i++) P[i] = i; for (let i = 255; i > 0; i--) { const j = Math.floor(rnd() * (i + 1)), t = P[i]; P[i] = P[j]; P[j] = t; } P.copyWithin(256, 0, 256);
  const GX = [1, .707, 0, -.707, -1, -.707, 0, .707], GZ = [0, .707, 1, .707, 0, -.707, -1, -.707], sst = (a, b, x) => { const t = clamp((x - a) / (b - a), 0, 1); return t * t * (3 - 2 * t); }, mix = (a, b, t) => a + (b - a) * t;
  const n = (x, z) => { const X = Math.floor(x), Z = Math.floor(z), u = x - X, v = z - Z, a = u * u * u * (u * (u * 6 - 15) + 10), b = v * v * v * (v * (v * 6 - 15) + 10), g = (i, j) => { const q = P[P[X + i & 255] + (Z + j & 255)] & 7; return GX[q] * (u - i) + GZ[q] * (v - j); }; return 1.5 * mix(mix(g(0, 0), g(1, 0), a), mix(g(0, 1), g(1, 1), a), b); };
  // the dirt track, a closed loop
  const TR = new THREE.CatmullRomCurve3([[0, 0], [8, 3], [17, 3], [21, -3], [14, -5], [5, -4], [0, -9], [1, -17], [-5, -21], [-7, -12], [-9, -4], [-6, .6]].map(([x, z]) => V(x, 0, z)), true).getSpacedPoints(130);
  const track = (x, z) => { let b = 1e9, at = 0; for (let i = 0; i < 130; i++) { const p = TR[i], q = TR[i + 1], ex = q.x - p.x, ez = q.z - p.z, t = clamp(((x - p.x) * ex + (z - p.z) * ez) / (ex * ex + ez * ez), 0, 1), dx = x - p.x - t * ex, dz = z - p.z - t * ez, d = dx * dx + dz * dz; if (d < b) { b = d; at = i + t; } } return [Math.sqrt(b), at]; };
  // the dry wash
  const washZ = x => 11 + 3.2 * Math.sin(x * .21) + 1.3 * Math.sin(x * .47 + 1), washD = (x, z) => (z - washZ(x)) / Math.hypot(1, .672 * Math.cos(x * .21) + .611 * Math.cos(x * .47 + 1));
  const step1 = (t, k) => { const i = Math.floor(t / k), f = t / k - i; return k * (i + .3 * f + .7 * sst(.7, .98, f)); };   // rock layers: gentle tread, steep riser
  const SURF = new Float32Array(W * W), DUNE = new Float32Array(W * W), TRK = new Float32Array(W * W);
  function shape(x, z, k) {
    const wx = x + 2.4 * n(x * .08, z * .08 + 9), wz = z + 2.4 * n(x * .08 + 40, z * .08), big = 1.1 * n(wx * .05, wz * .05) + .45 * n(wx * .12 + 7, wz * .12), fine = .13 * n(wx * .33, wz * .33) + .045 * n(x * .85, z * .85) + .014 * n(x * 2.3, z * 2.3);
    let y = big + fine, rock = 0; const [td, ta] = track(x, z), tw = 1 - sst(.75, 1.7, td);
    // rounded clay hills with rills, west
    { const m = sst(11, 5, Math.hypot((x + 20) * .95, (z - 1) * .8)); if (m > 0) { const q = 1 - Math.abs(n(wx * .17 + 3, wz * .17)), r = Math.abs(n(wx * .6, wz * .6)); y += m * (1.9 * q * q - .22 * (1 - r) * (1 - r)); rock = Math.max(rock, .35 * m); } }
    // stepped butte, north-west, with one smooth way up on its south-east side
    { const ax = x + 17, az = z + 15.5, d = Math.hypot(ax, az), th = Math.atan2(az, ax), r = d + 1.1 * n(Math.cos(th) * 1.6 + 5, Math.sin(th) * 1.6) + .25 * n(x * .9, z * .9), e = 3.5 * (1 - sst(1.5, 9, r)); if (e > 0) { const way = sst(.62, .3, Math.abs(th - .7)); y = mix(y, .2 + .3 * big, sst(0, .8, e)) + mix(step1(e, .58), 3.5 * clamp((9.4 - r) / 8, 0, 1), way); rock = Math.max(rock, sst(.05, .5, e) * (1 - .6 * way)); } }
    // the ledge: knee-high at its west end, taller than the rover in the east. The top slopes back down to the north
    { const s = -9.3 + .9 * Math.sin(x * .35) + .35 * n(x * .8, 2) + .1 * n(x * 2.6, 5) - z, hc = x < 2.5 ? 0 : (.3 + Math.max(0, x - 5) * .075) * sst(2.5, 5, x), fw = .16 + .2 * hc; if (hc > 0 && s > -2) { y = mix(y, .25 * big, sst(2, 0, Math.abs(s)) * .8); y += hc * sst(0, fw, s) * (1 - sst(3, 13, s)); rock = Math.max(rock, sst(-.1, .1, s) * sst(1.6, .5, s) * sst(0, .4, hc)); } }
    // dunes, south of the wash: long windward side, steep lee side
    const wd = washD(x, z), dm = sst(2.8, 6, wd); if (dm > 0) { const p = (x * .93 + z * .36 + 2.2 * n(x * .07, z * .07 + 20)) / 7.5, f = p - Math.floor(p), a = 1.2 * (.55 + .6 * sst(-.5, .5, n(x * .09 + 60, z * .09))), q = f < .74 ? sst(-.12, .74, f) * (1 - .0) : 1 - sst(.74, 1.0, f) * (1 - sst(-.12, .74, 0)); y = mix(y, .35 * big + a * q + .009 * Math.sin((x * .9 + z * .4 + .5 * n(x * .8, z * .8)) * 26), dm); rock *= 1 - dm; } DUNE[k] = dm;
    // carve the wash: gentle crossing near x = 5 and here and there, cut banks elsewhere
    { const ease = Math.max(Math.exp(-(((x - 5) / 2) ** 2)), sst(-.1, .45, n(x * .16 + (wd > 0 ? 30 : 0), 11))), w = 1.9 + .4 * n(x * .25, 50), t = mix(.4, 2.6, ease), s = 1 - sst(w, w + t, Math.abs(wd)); if (s > 0) { y = mix(y, -1.05 + .2 * n(x * .12, 3) + .05 * n(x * .7, z * .7) + .07 * Math.abs(wd) / w, s); rock = Math.max(rock * (1 - s), .6 * s * (1 - s) * 4 * (1 - ease)); } }
    // the track: graded, two ruts, a washboard stretch
    if (tw > 0 && Math.abs(wd) > 2.4) { y = mix(y, y - fine * .85, tw) - .028 * (Math.exp(-(((td - .48) / .13) ** 2))) + (ta > 12 && ta < 34 ? .013 * Math.sin(ta * 9) * sst(1.1, .7, td) : 0); rock *= 1 - .7 * tw; } TRK[k] = tw;
    // canyon wall all round
    { const r = Math.sqrt(Math.sqrt(x ** 4 + z ** 4)) + .9 * n(x * .14, z * .14 + 80) + .3 * n(x * .5, z * .5 + 80), e = 6.5 * sst(23.4, 28.2, r); if (e > 0) { y += step1(e, .95); rock = Math.max(rock, sst(.1, .8, e)); } }
    SURF[k] = rock; return y;
  }
  const G = new Float32Array(W * W), at = (i, j) => G[j * W + i]; for (let j = 0, k = 0; j < W; j++) for (let i = 0; i < W; i++, k++) G[k] = shape(i * D - H, j * D - H, k);
  const base = (x, z) => { const X = (x + H) / D, Z = (z + H) / D; if (!(X >= 0 && Z >= 0 && X < N && Z < N)) return 0; const i = X | 0, j = Z | 0, u = X - i, v = Z - j, k = j * W + i, b = G[k + 1], c = G[k + W]; return u + v < 1 ? G[k] + u * (b - G[k]) + v * (c - G[k]) : G[k + W + 1] + (1 - u) * (c - G[k + W + 1]) + (1 - v) * (b - G[k + W + 1]); };
  // ---- old cars: one table of heights is both the shape you see and the shape the wheels feel
  const VS = [-.93, -.9, -.84, -.66, -.3, 0, .3, .66, .84, .9, .93], SEDAN = [[-2.2, 0, 0], [-2.15, .84, .84], [-1.35, .97, .97], [-1.25, .98, .98], [-.7, 1.38, .97], [-.2, 1.42, .96], [.25, 1.41, .95], [.95, .97, .95], [1.05, .95, .93], [2, .8, .8], [2.15, .7, .7], [2.2, 0, 0]], TRUCK = [[-3.4, 0, 0], [-2, .72, 1.1], [-1.2, .75, 1.12], [.3, .75, 1.12], [.36, 1.52, 1.1], [1.1, 1.55, 1.08], [1.65, 1.03, 1.03], [2.5, .92, .92], [2.6, .8, .8], [2.66, 0, 0]];
  function car(kind, x, z, yaw, col, { sink = .25, tu = 0, tv = 0, sq = 1, dent = 0, drift = 0, level = 1 } = {}) {
    const T = kind == 'truck' ? TRUCK : SEDAN, c = Math.cos(yaw), s = -Math.sin(yaw), L0 = T[0][0], L1 = T[T.length - 1][0], g0 = base(x, z), y0 = g0 - sink;   // (c, s) = the way it faces
    const F = T.map(([u, a, b], i) => VS.map((v, j) => { const e = Math.abs(v), end = i == 0 || i == T.length - 1; let h = end || e > .92 ? 0 : e > .7 ? (e > .86 ? b - .05 : b) : a; if (kind == 'truck' && i == 1 && e > .7) h = e > .86 ? b - .05 : b; h *= sq; if (h) h += dent * n(u * 2.1 + x, v * 2.3 + z); return h ? h + u * tu + v * tv : 0; }));
    const inn = (u, v) => { let i = 0, j = 0; while (i < T.length - 2 && T[i + 1][0] < u) i++; while (j < VS.length - 2 && VS[j + 1] < v) j++; const p = (u - T[i][0]) / (T[i + 1][0] - T[i][0]), q = (v - VS[j]) / (VS[j + 1] - VS[j]); return mix(mix(F[i][j], F[i + 1][j], p), mix(F[i][j + 1], F[i + 1][j + 1], p), q); }, U0 = T[1][0], U1 = T[T.length - 2][0];
    const ramp = kind == 'truck', hf = (u, v) => { const cu = clamp(u, ramp ? L0 : U0, U1), cv = clamp(v, -.9, .9), o = Math.hypot(u - cu, v - cv); return o > .3 ? -9 : y0 + inn(cu, cv) - 4 * o; };   // the wheels feel the sides as steep, not upright, or they could not climb them
    for (let j = 0, k = 0; j < W; j++) for (let i = 0; i < W; i++, k++) { const dx = i * D - H - x, dz = j * D - H - z, u = dx * c + dz * s, v = -dx * s + dz * c; if (Math.abs(u) > 7 || Math.abs(v) > 4) continue;
      const o = Math.hypot(Math.max(0, L0 - u, u - L1), Math.max(0, Math.abs(v) - .93)); if (level) G[k] = mix(G[k], g0, 1 - sst(.3, 2.4, o)); if (o < .8) TRK[k] = Math.max(TRK[k], .4 * (1 - o / .8));
      for (const [e, hh] of [[u - L1, F[F.length - 2][5]], [L0 - u, F[1][5]]]) if (drift && e > -.12) { const y = y0 + hh - .02 - .36 * Math.max(0, e); G[k] = Math.max(G[k], mix(G[k], y, sst(1.7, .85, Math.abs(v)))); if (y > G[k] - .02) SURF[k] = 0; } }
    // mesh
    const pos = [], cl = [], C = new THREE.Color(col), RU = new THREE.Color(0x7b4527), GL = new THREE.Color(0x1c2226), BD = new THREE.Color(0x4a4540);
    for (let i = 0; i < T.length - 1; i++) for (let j = 0; j < VS.length - 1; j++) { const cab = kind == 'truck' ? i > 3 && i < 6 : i > 2 && i < 7, side = Math.abs(VS[j] + VS[j + 1]) / 2, slope = Math.abs(T[i + 1][1] - T[i][1]) > .3 && i > 0 && i < T.length - 2, bed = kind == 'truck' && i < 3, sub = Math.ceil((T[i + 1][0] - T[i][0]) / .09), sv = Math.ceil((VS[j + 1] - VS[j]) / .09);
      const glass = cab && (slope && side < .66 || side > .66 && side < .84 && !(kind == 'truck' ? i == 5 : i == 4 && T[i][0] < -.3)), at = (p, q) => { const u = mix(T[i][0], T[i + 1][0], p), v = mix(VS[j], VS[j + 1], q), y = mix(mix(F[i][j], F[i + 1][j], p), mix(F[i][j + 1], F[i + 1][j + 1], p), q), ru = n(u * 1.6 + x * 3, v * 1.5 + z) + .7 * n(u * 4.5, v * 4.5 + z) + .4 * n(u * 11, v * 11), low = sst(.5, .1, y * 1 / Math.max(.3, sq)) * .5, C1 = glass ? GL.clone().lerp(BD, .25 + .5 * ru) : (bed && side < .66 ? BD : C).clone().lerp(RU, clamp(sst(.25, .8, ru) * .9 + low, 0, .95)).multiplyScalar(1 + .12 * n(u * 14, v * 14)); return [[u, y0 + y, v], C1]; };
      const T3 = (a, b, d) => { for (const [p, q] of [a, b, d]) { pos.push(...p); cl.push(q.r, q.g, q.b); } }; for (let m = 0; m < sub; m++) for (let l = 0; l < sv; l++) { const A = at(m / sub, l / sv), B = at((m + 1) / sub, l / sv), E = at((m + 1) / sub, (l + 1) / sv), Q = at(m / sub, (l + 1) / sv); T3(A, Q, B); T3(B, Q, E); } }
    const g = new THREE.BufferGeometry(); g.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3)); g.setAttribute('color', new THREE.Float32BufferAttribute(cl, 3)); g.computeVertexNormals(); const M = new THREE.Mesh(g, new THREE.MeshStandardMaterial({ vertexColors: true, roughness: .75, metalness: .1, flatShading: true, side: THREE.DoubleSide })); M.receiveShadow = true; const node = new THREE.Group(); node.add(M); node.position.set(x, 0, z); node.rotation.y = yaw; grp.add(node);
    const deco = (geo, m, p, r) => { const o = mesh(geo, m, node, p, r); o.castShadow = false; return o; }, hub = kind == 'truck' ? [-1.2, 1.75] : [-1.35, 1.42]; for (const u of hub) for (const v of [-1, 1]) { deco(new THREE.CylinderGeometry(.33, .33, .19, 18), MAT.tire, [u, y0 + .31 + u * tu, v * .86], [Math.PI / 2, 0, 0]); deco(new THREE.CylinderGeometry(.18, .18, .2, 12), MAT.steel, [u, y0 + .31 + u * tu, v * .86], [Math.PI / 2, 0, 0]); }
    for (const v of [-.62, .62]) deco(new THREE.CylinderGeometry(.09, .09, .05, 14), MAT.white, [L1 + .005, y0 + .56 * sq + L1 * tu, v], [0, 0, Math.PI / 2]); deco(new THREE.BoxGeometry(.08, .1, 1.8), MAT.steel, [L1 + .03, y0 + .36 * sq + L1 * tu, 0]); if (kind != 'truck') deco(new THREE.BoxGeometry(.08, .1, 1.8), MAT.steel, [L0 - .03, y0 + .38 * sq + L0 * tu, 0]);
    const o = { x, z, m: 3.7, car: 1, mu: .75, f: (px, pz) => { const dx = px - x, dz = pz - z; return hf(dx * c + dz * s, -dx * s + dz * c); } }; obs.push(o); cars.push({ kind, x: OX + x, z, yaw, y0 });
  }
  car('sedan', 1.2, 6, .15, 0x5e9b95, { drift: 1, sink: .32, tv: .02 });
  car('sedan', -6, washZ(-6), Math.PI / 2, 0xc7a04c, { drift: 1, sink: .06, level: 0 });
  car('truck', 11.2, 7.2, -Math.PI / 2 + .1, 0xa9493a, { sink: .14 });
  car('sedan', 14.8, -1.1, 2.5, 0xcdc6b4, { sink: .2, sq: .6, dent: .09, tu: .02 });
  // flat places for the toys (toys.js); nothing else grows or lies there
  const PADS = [[5.6, -.95, 1.1, 1.1], [-5.4, -6.1, 2.6, .9], [11.6, 11.3, 3.6, 1.3], [-2.6, -8.75, .7, .6]], onPad = (x, z, m) => PADS.some(([a, b, c, d]) => Math.abs(x - a) < c + m && Math.abs(z - b) < d + m);
  for (const [a, b, c, d] of PADS) { let y = 0, k = 0; for (let u = -1; u <= 1; u += .25) for (let v = -1; v <= 1; v += .5) { y += base(a + u * c, b + v * d); k++; } y /= k; for (let j = 0, i, q = 0; j < W; j++) for (i = 0; i < W; i++, q++) { const o = Math.hypot(Math.max(0, Math.abs(i * D - H - a) - c), Math.max(0, Math.abs(j * D - H - b) - d)); if (o < 1.3) G[q] = mix(y, G[q], sst(0, 1.3, o)); } }
  // ---- rocks, tyres, drums
  const freeOf = (x, z, m) => cars.every(c => Math.hypot(c.x - OX - x, c.z - z) > m + 2.9) && Math.hypot(x, z) > 2 + m && !onPad(x, z, m), rm = [0xa5643f, 0x8f5535, 0xb98560].map(c => mat(c, 1));
  function rock(x, z, a, b, h) {
    const t = rnd() * 3.14, c = Math.cos(t), s = Math.sin(t), m = Math.max(a, b), y0 = Math.min(base(x, z), base(x + a * .6, z), base(x - a * .6, z), base(x, z + a * .6), base(x, z - a * .6)) - .18 * h, e = a > .45 ? .75 : .5; obs.push({ x, z, m, mu: .9, f: (px, pz) => { const dx = px - x, dz = pz - z, u = (dx * c + dz * s) / a, v = (-dx * s + dz * c) / b, q = 1 - u * u - v * v; return q > 0 ? y0 + h * q ** e : -9; } });
    const g = new THREE.IcosahedronGeometry(1, a > .45 ? 3 : 2), p = g.attributes.position, seen = {}; for (let i = 0; i < p.count; i++) { const X = p.getX(i), Y = p.getY(i), Z = p.getZ(i), f = seen[[X, Y, Z].map(v => v.toFixed(3))] ??= 1 + (rnd() - .5) * .08; p.setXYZ(i, X * a * f, (Y > 0 ? Math.max(0, 1 - X * X - Z * Z) ** e : Y * .5) * h * f, Z * b * f); } g.computeVertexNormals(); const M = mesh(g, rm[Math.floor(rnd() * 3)], grp, [x, y0, z], [0, -t, 0]); M.matrixAutoUpdate = false; M.updateMatrix();
  }
  const spot = (x, z, m) => freeOf(x, z, m) && track(x, z)[0] > m + .9 && Math.hypot(x, z) < 26;
  for (let i = 0, k = 0; k < 30 && i < 400; i++) { const x = 5 + 17 * rnd(), z = -8.6 + .9 * Math.sin(x * .35) + 2.6 * rnd() ** 1.5, a = .07 + .33 * rnd() ** 2; if (!spot(x, z, a)) continue; rock(x, z, a, a * (.7 + .4 * rnd()), a * (.45 + .3 * rnd())); k++; }   // fallen from the ledge
  for (let i = 0, k = 0; k < 42 && i < 600; i++) { const q = rnd() * 6.283, d = 3.4 * Math.sqrt(rnd()), x = -13.5 + 1.2 * d * Math.cos(q), z = -5.2 + d * Math.sin(q), a = .09 + .38 * rnd() ** 2.2; if (!spot(x, z, a)) continue; rock(x, z, a, a * (.7 + .5 * rnd()), a * (.4 + .3 * rnd())); k++; }   // rock garden
  for (let i = 0, k = 0; k < 46 && i < 700; i++) { const x = 48 * (rnd() - .5), z = 48 * (rnd() - .5), a = .06 + .3 * rnd() ** 3; if (!spot(x, z, a) || washD(x, z) > 3) continue; rock(x, z, a, a * (.7 + .5 * rnd()), a * (.4 + .3 * rnd())); k++; }
  for (const [x, z] of [[7.9, 5.6], [8.8, 6.1], [8.5, 5.1], [-3.6, 2.6], [12.9, 1.0], [-11, 2.2]]) { const y = base(x, z), h = .13; obs.push({ x, z, m: .33, mu: .8, f: (px, pz) => { const r = Math.hypot(px - x, pz - z); return r < .33 ? y + Math.min(h, (.33 - r) * 2.2) * (1 - .25 * sst(.2, .1, r)) : -9; } }); const t = mesh(new THREE.TorusGeometry(.235, .095, 10, 26), MAT.tire, grp, [x, y + .035, z], [Math.PI / 2, 0, 0]); t.castShadow = false; }
  for (const [x, z, a] of [[8.4, 8.2, .5], [13.6, 5.6, 1.9], [4.1, -6.6, .1]]) { const y = base(x, z) - .1, c = Math.cos(a), s = Math.sin(a); obs.push({ x, z, m: .55, mu: .6, f: (px, pz) => { const u = (px - x) * c + (pz - z) * s, v = -(px - x) * s + (pz - z) * c; return Math.abs(u) < .44 && Math.abs(v) < .29 ? y + Math.min(Math.sqrt(.0841 - v * v), (.47 - Math.abs(u)) * 5) : -9; } }); const o = mesh(new THREE.CylinderGeometry(.29, .29, .88, 20), a == .5 ? MAT.blue : mat(0x8a4b2c, .9), grp, [x, y, z], [0, 0, 0]); o.quaternion.setFromUnitVectors(V(0, 1, 0), V(c, 0, s)); }
  const B1 = new Map(); for (const o of obs) for (let i = Math.floor(o.x - o.m); i <= o.x + o.m; i++) for (let j = Math.floor(o.z - o.m); j <= o.z + o.m; j++) { const k = i * 1000 + j; B1.has(k) ? B1.get(k).push(o) : B1.set(k, [o]); }
  const local = (x, z) => { let y = base(x, z); const L = B1.get(Math.floor(x) * 1000 + Math.floor(z)); if (L) for (const o of L) y = Math.max(y, o.f(x, z)); return y; };
  // ---- ground you can see: the same grid, coloured by height, slope and what it is, with the long shadows baked in
  { const C = c => new THREE.Color(c), sand = C(0xcf9560), pale = C(0xdcb184), dune = C(0xe0a766), trk = C(0xc6966c), band = [0xa4502f, 0xc98a5c, 0x8d4630, 0xd9b48c, 0xb0603c, 0x9a5a52].map(C), F = new Float32Array(W * W), col = new Float32Array(W * W * 3), nor = new Float32Array(W * W * 3), q = C(0), t2 = C(0), L = Math.hypot(LX, LY, LZ);
    F.set(G); for (const c of cars) { const x0 = c.x - OX; for (let j = Math.max(0, Math.floor((c.z - 3.6 + H) / D)); j < W && j * D - H < c.z + 3.6; j++) for (let i = Math.max(0, Math.floor((x0 - 3.6 + H) / D)); i < W && i * D - H < x0 + 3.6; i++) F[j * W + i] = Math.max(F[j * W + i], ...obs.filter(o => o.car && o.x == x0).map(o => o.f(i * D - H, j * D - H))); }
    for (let j = 0, k = 0; j < W; j++) for (let i = 0; i < W; i++, k++) { const x = i * D - H, z = j * D - H, y = G[k], l = G[k - (i > 0)], r = G[k + (i < N)], u = G[k - (j > 0 ? W : 0)], d = G[k + (j < N ? W : 0)], sx = (l - r) / (2 * D), sz = (u - d) / (2 * D), m = Math.hypot(sx, 1, sz), up = 1 / m; nor[3 * k] = sx * up; nor[3 * k + 1] = up; nor[3 * k + 2] = sz * up;
      const rk = clamp(SURF[k] * sst(.99, .8, up) * 1.3 + SURF[k] * .35, 0, 1), hb = (y + .12 * n(x * .3, z * .3) + 20) / .34, bi = Math.floor(hb), bf = sst(.75, 1, hb - bi); q.copy(sand).lerp(pale, sst(-.3, .5, n(x * .13, z * .13 + 33))).lerp(dune, DUNE[k]).lerp(pale, sst(-.6, -.95, y) * .8).lerp(trk, TRK[k] * .75); t2.copy(band[bi * 7 % 6]).lerp(band[(bi + 1) * 7 % 6], bf); q.lerp(t2, rk);
      let sh = 1; for (let t = .16; t < 11; t *= 1.17) { const X = i + LX / L * t / D, Z = j + LZ / L * t / D; if (X < 0 || Z < 0 || X >= N || Z >= N) break; const f = F[(Z + .5 | 0) * W + (X + .5 | 0)], g = (y + .03 + LY / L * t - f) / t; if (g < .06) { sh = Math.min(sh, sst(-.03, .06, g)); if (!sh) break; } }
      const cv = clamp((l + r + u + d - 4 * y) * 2.2, -.12, .3), a = (1 - cv) * (.95 + .08 * n(x * 2.7, z * 2.7)) * mix(.47, 1, sh); col[3 * k] = q.r * a * mix(.93, 1, sh); col[3 * k + 1] = q.g * a; col[3 * k + 2] = q.b * a * mix(1.12, 1, sh); }
    const cv = document.createElement('canvas'); cv.width = cv.height = 256; const c2 = cv.getContext('2d'), im = c2.createImageData(256, 256); for (let i = 0; i < 65536; i++) { const v = 226 + 29 * rnd() - (rnd() < .035 ? 60 * rnd() : 0); im.data.set([v, v, v, 255], 4 * i); } c2.putImageData(im, 0, 0); const tx = new THREE.CanvasTexture(cv); tx.wrapS = tx.wrapT = THREE.RepeatWrapping; tx.anisotropy = 4; tx.colorSpace = THREE.SRGBColorSpace; const m = new THREE.MeshStandardMaterial({ vertexColors: true, roughness: 1, map: tx }), S0 = 52;
    for (let b = 0; b < N; b += S0) for (let a = 0; a < N; a += S0) { const w = S0 + 1, p = new Float32Array(w * w * 3), c = new Float32Array(w * w * 3), no = new Float32Array(w * w * 3), uv = new Float32Array(w * w * 2), ix = []; for (let j = 0, k = 0; j < w; j++) for (let i = 0; i < w; i++, k++) { const s = (b + j) * W + a + i; p.set([(a + i) * D - H, G[s], (b + j) * D - H], 3 * k); for (let t = 0; t < 3; t++) { c[3 * k + t] = col[3 * s + t]; no[3 * k + t] = nor[3 * s + t]; } uv.set([(a + i) * D / 1.3, (b + j) * D / 1.3], 2 * k); if (i < S0 && j < S0) ix.push(k, k + w, k + 1, k + 1, k + w, k + w + 1); }
      const g = new THREE.BufferGeometry(); g.setAttribute('position', new THREE.BufferAttribute(p, 3)); g.setAttribute('normal', new THREE.BufferAttribute(no, 3)); g.setAttribute('color', new THREE.BufferAttribute(c, 3)); g.setAttribute('uv', new THREE.BufferAttribute(uv, 2)); g.setIndex(ix); const o = new THREE.Mesh(g, m); o.receiveShadow = true; grp.add(o); }
    // beyond the wall: a plain, mesas on the horizon, sky
    { const g = new THREE.RingGeometry(27.6, 95, 72, 10), p = g.attributes.position; for (let i = 0; i < p.count; i++) { let x = p.getX(i), z = p.getY(i); const r = Math.hypot(x, z), a = Math.sqrt(Math.sqrt(x ** 4 + z ** 4)) / r; if (r < 60) { const k = mix(1 / a, 1, sst(27, 60, r)); x *= k; z *= k; } p.setXYZ(i, x, 5.6 + 1.2 * n(x * .06, z * .06) * sst(28, 40, r), z); } g.computeVertexNormals(); const o = new THREE.Mesh(g, new THREE.MeshStandardMaterial({ color: 0xc98f60, roughness: 1, side: THREE.DoubleSide })); grp.add(o); }
    { const pos = [], c = [], hz = C(0xd8b392), cA = C(0xb07a5c), M = 260, top = i => { const t = i / M * 6.283, v = n(Math.cos(t) * 3.1 + 9, Math.sin(t) * 3.1), w = n(Math.cos(t) * 9, Math.sin(t) * 9 + 4); return 7 + 9 * sst(.05, .16, v) + 5 * sst(.3, .38, v) + 1.2 * w; }; for (let i = 0; i < M; i++) { const a = i / M * 6.283, b = (i + 1) / M * 6.283, A = [88 * Math.cos(a), 88 * Math.sin(a)], B = [88 * Math.cos(b), 88 * Math.sin(b)], ta = top(i), tb = top((i + 1) % M); for (const [p, y, k] of [[A, 2, 0], [A, ta, 1], [B, 2, 0], [B, 2, 0], [A, ta, 1], [B, tb, 1]]) { pos.push(p[0], y, p[1]); q.copy(hz).lerp(cA, .55 * k); c.push(q.r, q.g, q.b); } } const g = new THREE.BufferGeometry(); g.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3)); g.setAttribute('color', new THREE.Float32BufferAttribute(c, 3)); grp.add(new THREE.Mesh(g, new THREE.MeshBasicMaterial({ vertexColors: true, fog: false, side: THREE.DoubleSide }))); }
    { const g = new THREE.SphereGeometry(120, 32, 20), p = g.attributes.position, c = [], lo = C(0xf0d6b4), mi = C(0xa9cbe0), hi = C(0x4f8dc4); for (let i = 0; i < p.count; i++) { const e = p.getY(i) / 120; q.copy(lo).lerp(mi, sst(.02, .28, e)).lerp(hi, sst(.22, .9, e)); c.push(q.r, q.g, q.b); } g.setAttribute('color', new THREE.Float32BufferAttribute(c, 3)); const o = new THREE.Mesh(g, new THREE.MeshBasicMaterial({ vertexColors: true, fog: false, side: THREE.BackSide, depthWrite: false })); o.renderOrder = -5; grp.add(o); } }
  // ---- plants and a sign. Bushes give way, cactus and posts do not
  { const put = (geo, m, list) => { const I = new THREE.InstancedMesh(geo, m, list.length), M = new M4(), c = new THREE.Color(); list.forEach(([x, y, z, s, t], i) => { M.makeRotationY(t).scale(V(s, s * (.75 + .4 * rnd()), s)).setPosition(x, y, z); I.setMatrixAt(i, M); I.setColorAt(i, c.setScalar(.8 + .4 * rnd())); }); I.castShadow = I.receiveShadow = true; grp.add(I); }, blob = (cnt, f) => { const pos = []; for (let i = 0; i < cnt; i++) f(pos); const g = new THREE.BufferGeometry(); g.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3)); g.computeVertexNormals(); return g; };
    const leaf = r => p => { const a = rnd() * 6.283, e = rnd() * 1.4 + .1, d = r * (.7 + .3 * rnd()), x = Math.cos(a) * Math.cos(e) * d, y = Math.sin(e) * d, z = Math.sin(a) * Math.cos(e) * d, w = .05 + .05 * rnd(), b = rnd() * 3; p.push(x * .15, 0, z * .15, x + w * Math.cos(b), y, z + w * Math.sin(b), x - w * Math.cos(b), y + .03, z - w * Math.sin(b)); };
    const list = (cnt, lo, hi) => { const L = []; for (let i = 0; L.length < cnt && i < 4000; i++) { const x = 50 * (rnd() - .5), z = 50 * (rnd() - .5), k = Math.round((z + H) / D) * W + Math.round((x + H) / D); if (SURF[k] > .3 || DUNE[k] > .5 || TRK[k] > .1 || Math.abs(washD(x, z)) < 2 && rnd() > .15 || n(x * .22, z * .22) < -.05 || !freeOf(x, z, .2) || Math.hypot(x, z) > 25) continue; L.push([x, base(x, z) - .01, z, lo + (hi - lo) * rnd(), rnd() * 6]); } return L; };
    const pl = c => new THREE.MeshStandardMaterial({ color: c, roughness: 1, side: THREE.DoubleSide, flatShading: true }); put(blob(90, leaf(1)), pl(0x8c9470), list(120, .14, .34)); put(blob(34, p => { const a = rnd() * 6.283, r = .35 * rnd(), x = Math.cos(a) * r, z = Math.sin(a) * r, h = .6 + .5 * rnd(), l = 1.6; p.push(x - .03, 0, z, x + .03, 0, z, x * l, h, z * l); }), pl(0xd2b46a), list(170, .12, .3));
    const cm = mat(0x5f7d4c, .95), cap = (g, r, l, p) => mesh(new THREE.CapsuleGeometry(r, l, 5, 9), cm, g, p); for (const [x, z, s] of [[-3.4, -4.4, 1], [9.5, -2.2, .8], [18.8, 6.2, 1.1], [-13.2, 6, .9], [5.4, -13.5, .7], [-3.6, -16.6, 1.1], [22, -8, .8]]) { const g = new THREE.Group(), h = 1.9 * s; cap(g, .13 * s, h, [0, h / 2, 0]); for (const [d, a, l] of [[1, .95, .6], [-1, 1.25, .45]]) { const e = mesh(new THREE.CapsuleGeometry(.075 * s, .2 * s, 4, 8), cm, g, [d * .2 * s, a * s, 0], [0, 0, Math.PI / 2]); e.castShadow = true; cap(g, .08 * s, l * s, [d * .35 * s, (a + l / 2 + .03) * s, 0]); } g.position.set(x, base(x, z) - .1, z); g.rotation.y = rnd() * 3; grp.add(g); posts.push([x, z, .15 * s]); }
    const g = new THREE.Group(), x = 2.7, z = -1.5; cyl(g, MAT.wood, .035, 1.1, [0, .5, 0]); mesh(new THREE.BoxGeometry(.02, .3, .72), MAT.wood, g, [-.032, .95, 0]); const l = label(g, 'OLIVER, POP. 1', .66, .2, [-.045, .95, 0], '#f4ead6', null, 512); if (l && l.rotation) l.rotation.y = -Math.PI / 2; g.position.set(x, base(x, z), z); g.rotation.y = -.35; grp.add(g); posts.push([x, z, .05]); }
  const toys = makeToys(OX, local, posts);
  // a wheel can roll up a bonnet or a sand ramp, but the side of a car is a wall
  const wall = (p, y) => { const c = Math.cos(p.yaw), s = Math.sin(p.yaw), o = S.pose; let m = 0; S.pose = p; const P = wheelAt(SUS.u); S.pose = o; P.forEach((q, i) => { const x = q.x - OX, L = obs.filter(a => a.car && Math.hypot(a.x - x, a.z - q.z) < 3); if (!L.length) return; for (const [u, v] of [[.32, 0], [-.32, 0], [.3, .15], [.3, -.15], [-.3, .15], [-.3, -.15], [0, .25], [0, -.25]]) for (const a of L) m = Math.max(m, a.f(x + u * c + v * s, q.z - u * s + v * c) - (y[i] - R) - .4); }); return m; };
  // ---- what the driving code asks for
  const SN = [], CS = []; for (let k = -6; k <= 6; k++) { SN.push(R * Math.sin(k * Math.PI / 12)); CS.push(R * Math.cos(k * Math.PI / 12)); } let hitS = 0;
  const w = { x: OX, half: H, start: { x: OX, z: 0, yaw: -.3 }, cars, posts, track: TR, fall: null, slip: 0, washZ, om: V(), lq: null, acc: 0, dv: 0, h: (x, z) => local(x - OX, z),
    ride(x, z, fx, fz) { x -= OX; let y = -99; const near = []; for (let i = Math.floor(x - R - .05); i <= x + R + .05; i++) for (let j = Math.floor(z - R - .05); j <= z + R + .05; j++) { const L = B1.get(i * 1000 + j); if (L) for (const o of L) if (!near.includes(o)) near.push(o); } for (const o of [0, -.045, .045]) { const px = x - fz * o, pz = z + fx * o; for (let k = 0; k < 13; k++) { const X = px + fx * SN[k], Z = pz + fz * SN[k]; let e = base(X, Z); for (const o of near) { const v = o.f(X, Z); if (v > e) e = v; } e += CS[k]; if (e > y) { y = e; hitS = SN[k] / R; } } } return y; },
    mu(x, z) { x -= OX; const k = clamp(Math.round((z + H) / D), 0, N) * W + clamp(Math.round((x + H) / D), 0, N), b = G[k], L = B1.get(Math.floor(x) * 1000 + Math.floor(z)); let m = mix(.7 + .3 * SURF[k], .6, DUNE[k]); if (L) for (const o of L) if (o.f(x, z) > base(x, z)) m = o.mu; return m; },
    pull(want, dt) {                                               // speed change this step: the motors push, gravity pulls, the wheels only grip so much
      const fx = Math.cos(S.pose.yaw), fz = -Math.sin(S.pose.yaw); let s = 0, c = 0, k = 0; wheelAt(SUS.u).forEach((p, i) => { if (SUS.up.includes(i)) return; w.ride(p.x, p.z, fx, fz); const q = Math.sqrt(1 - hitS * hitS); const g = q + .05; s += hitS * g; c += q * g * w.mu(p.x + hitS * R * fx, p.z + hitS * R * fz); k += g; }); s /= k; c /= k;   // a wheel against a steep face carries less of the weight
      const v = S.drv[0], b = Math.abs(v) > .7 && v * want <= v * v ? 1.8 : 3, a0 = clamp((want - v) / dt, -b, b), a = clamp(a0, (-c - s) * 9.81, (c - s) * 9.81), v1 = clamp(v + a * dt, -2.6, 2.6); w.slip = Math.abs(a - a0) > .5 ? w.slip + dt : 0; if (w.slip > .25 && w.slip - dt <= .25) say(Math.abs(want) > .05 && want * v1 <= want * want * .5 ? 'Wheels are slipping' : 'Sliding', 1); w.acc += ((v1 - v) / dt - w.acc) * Math.min(1, dt * 20); return v1 - v; },
    topple(dt) {                                                   // true when the weight, its swing and hard braking carry it over the wheels
      const q = rover.quaternion; if (w.lq && dt) { const d = q.clone().multiply(w.lq.invert()), s = (d.w < 0 ? -2 : 2) / dt; w.om.lerp(V(d.x * s, d.y * s, d.z * s).clampLength(0, 1.5), Math.min(1, dt * 16)); } w.lq = q.clone();
      const m0 = margin(); if (m0 > .02) S.tipOk = false; if (S.tipOk) return false; const { out, h } = EDG, fx = Math.cos(S.pose.yaw), fz = -Math.sin(S.pose.yaw), m = m0 - h * Math.max(0, -w.acc * (fx * out.x + fz * out.z)) / 9.81, om = Math.max(0, w.om.dot(V(0, 1, 0).cross(out))); w.m = m; return m <= 0 || .5 * (h * h + m * m + 7 / MASS) * om * om / 9.81 > Math.hypot(h, m) - h; },
    lip(o, u0, y0) {                                               // a wheel hangs on an edge with nothing under it: find where it lands a little further on
      const k = Math.sign(S.drv[0]) || 0, p = { ...S.pose }; for (const d of k ? [.004, .01, .02, .03] : []) { S.pose = { yaw: o.yaw, x: o.x + k * d * Math.cos(o.yaw), z: o.z - k * d * Math.sin(o.yaw) }; SUS.u = u0.slice(); suspend(); if (SUS.bad) continue; const dy = SUS.y.map((y, i) => y - y0[i]); if (Math.max(...dy) > .06 || Math.min(...dy) < -.4) continue;
        w.fall = { a: { ...o }, b: { ...S.pose }, u0: u0.slice(), u1: SUS.u.slice(), t: 0, T: Math.max(.06, Math.sqrt(2 * Math.max(...dy.map(Math.abs)) / 9.81)) }; S.pose = { ...o }; SUS.u = u0.slice(); SUS.y = y0.slice(); seatRover(); return true; } S.pose = p; return false; },
    falling(dt) { const f = w.fall, s = Math.min(1, (f.t += dt) / f.T) ** 2; S.pose = { yaw: f.a.yaw, x: mix(f.a.x, f.b.x, s), z: mix(f.a.z, f.b.z, s) }; SUS.u = f.u0.map((a, i) => mix(a, f.u1[i], s)); SUS.y = wheelAt(SUS.u).map(p => p.y); SUS.up = []; seatRover(); if (s == 1) { w.fall = null; S.belly = bellyPen(); if (f.T > .1) SND.play && w.thud(f.T); } },
    thud: k => { if (SND.ctx && SND.ctx.state == 'running') SND.play('thud', Math.min(.6, k * 2.5)); },
    stop(p) { const l = w.last; if (l && (p.x != l.x || p.z != l.z || p.yaw != l.yaw)) { if (toys.stop(p, l)) { say('Wedged. Back off', 1); return true; } const m = wall(p, SUS.y); if (m > 0 && m > wall(l, SUS.y) + 1e-5) { say('Too high to climb', 1); return true; } } if (Math.sqrt(Math.sqrt((p.x - OX) ** 4 + p.z ** 4)) > 26.3) { S.edge = 1; return true; } const c = Math.cos(p.yaw), s = Math.sin(p.yaw); return posts.some(([x, z, r]) => { const dx = x + OX - p.x, dz = z - p.z, u = c * dx - s * dz, v = s * dx + c * dz; return u > -.7 - r && u < .74 + r && Math.abs(v) < .53 + r; }); },
    show(on) { grp.visible = on; toys.show(on); }, toys, last: null, wall };
  toys.settle(); return w;
}
// ---------- things to push, carry, knock over and crush in Oliver mode ----------
// A small rigid-body solver of its own: boxes, cylinders and balls against the ground, each other, the rover's wheels and body, and the arm.
// The rover shoves them and never rides on them, so nothing here can bend its suspension. A crate that is wedged gets crushed, anything else wedged stops the rover.
function makeToys(OX, local, posts) {
  const grp = new THREE.Group(); scene.add(grp); const B = [], PL = [], Q = THREE.Quaternion, g9 = 9.81, HIT = { t: 0 }, w = { bodies: B, planks: PL, jam: [], broken: 0 };
  const cv = document.createElement('canvas'); cv.width = cv.height = 128; { const x = cv.getContext('2d'); for (let i = 0; i < 5; i++) { x.fillStyle = ['#b98a52', '#a97a45', '#c2945c', '#ae814b', '#b78950'][i]; x.fillRect(0, i * 26, 128, 25); x.fillStyle = 'rgba(70,40,15,.22)'; for (let k = 0; k < 6; k++) x.fillRect((k * 53 + i * 31) % 128, i * 26 + 3 + k * 3.4, 34, 1); x.fillStyle = '#5b3c1d'; x.fillRect(0, i * 26 + 24.5, 128, 1.8); } x.strokeStyle = '#8a6032'; x.lineWidth = 17; x.strokeRect(8, 8, 112, 112); x.beginPath(); x.moveTo(14, 114); x.lineTo(114, 14); x.lineWidth = 14; x.stroke(); x.strokeStyle = 'rgba(60,35,12,.5)'; x.lineWidth = 1.5; x.strokeRect(16.5, 16.5, 95, 95); x.fillStyle = '#3d2a16'; for (const a of [8, 120]) for (const b of [8, 120]) x.fillRect(a - 2, b - 2, 4, 4); }
  const tex = new THREE.CanvasTexture(cv); tex.colorSpace = THREE.SRGBColorSpace; tex.anisotropy = 4; const WOOD = new THREE.MeshStandardMaterial({ map: tex, roughness: .9 }), RED = mat(0xc23b2b, .5), WHT = mat(0xf2efe8, .45), ORG = mat(0xef6a1f, .7), BLU = mat(0x2f6fb3, .5), DRY = new THREE.MeshStandardMaterial({ color: 0xa9824c, roughness: 1, side: THREE.DoubleSide });
  const ring = (r, y, k, rad = 0) => Array.from({ length: k }, (_, i) => [V(r * Math.cos(i * 6.2832 / k), y, r * Math.sin(i * 6.2832 / k)), rad]);
  function add(kind, x, z, o) {
    const node = new THREE.Group(); node.matrixAutoUpdate = false; grp.add(node); const b = { kind, node, p: V(), q: new Q(), v: V(), w: V(), still: 0, ghost: 0, sleep: false, held: false, mu: .6, e: 0, yaw: 0, y: 0, x, z, title: 'Crate', ...o };
    if (b.h) { const h = b.h; b.b = h.length(); b.pc = []; for (const i of [-1, 1]) for (const j of [-1, 1]) for (const k of [-1, 1]) b.pc.push([V(i * h.x, j * h.y, k * h.z), 0]); b.I = b.m * (h.x * h.x + h.y * h.y + h.z * h.z) * 2 / 9; b.low = h.y; } else if (b.H) { b.b = Math.hypot(b.r, b.H); b.I = b.m * (b.r * b.r / 3 + b.H * b.H * 2 / 9); b.low = b.H; } else { b.b = b.r; b.pc = [[V(), b.r]]; b.I = .4 * b.m * b.r * b.r; b.low = b.r; }
    b.pts = (b.pc || []).map(c => c[0]); return b;
  }
  const crate = (x, z, s, y = 0, yaw = 0) => { const b = add('crate', x, z, { h: V(s, s, s), m: 220 * s * s * s * 4, y, yaw }); mesh(new THREE.BoxGeometry(2 * s, 2 * s, 2 * s), WOOD, b.node); if (s < .16) { cyl(b.node, MAT.dark, .0125, .13, [0, s + .045, 0], 'x'); for (const k of [-1, 1]) cyl(b.node, MAT.dark, .008, .045, [k * .06, s + .022, 0]); b.seg = [V(-.04, s + .045, 0), V(.04, s + .045, 0)]; GRAB.push({ free: b, node: b.node, seg: b.seg, w: .025, title: 'Crate' }); }
    b.col = { node: b.node, c: V(), h: b.h, on: true, mover: { push: (p, n) => !b.sleepHard && Math.abs(n.y) < .7 } }; COL.push(b.col); B.push(b); return b; };
  // ---- where everything starts, map coordinates
  const S1 = .19, S2 = .135; for (let r = 0; r < 3; r++) for (let i = 0; i < 3 - r; i++) crate(5.6, -.95 + (i - (2 - r) / 2) * (2 * S1 + .02), S1, r * 2 * S1, 0);
  for (const [x, z, a] of [[2.2, -.55, .4], [3.1, .1, 1.1], [2.9, -.6, .1], [7.3, -.4, .7], [-3.2, -.9, .3], [13.2, 12.6, .5]]) crate(x, z, S2, 0, a); for (const [x, z, a] of [[7.0, -1.2, .5], [-2.2, .9, .9], [-10.6, -8.2, .3]]) crate(x, z, S1, 0, a);
  const cone = (x, z) => { const b = add('cone', x, z, { r: .1, H: .23, m: 1.2, mu: .7 }); b.pc = [...ring(.17, -.23, 8), ...ring(.03, .23, 4)]; mesh(new THREE.CylinderGeometry(.025, .12, .44, 18), ORG, b.node, [0, .01, 0]); mesh(new THREE.CylinderGeometry(.062, .086, .1, 18), WHT, b.node, [0, .03, 0]); mesh(new THREE.BoxGeometry(.31, .03, .31), ORG, b.node, [0, -.215, 0]); B.push(b); };
  for (let i = 0; i < 6; i++) cone(9.6 + i * 1.35, 3.02 + (i % 2 ? .28 : -.28));
  const drum = (x, z, m, y = 0) => { const b = add('drum', x, z, { r: .22, H: .31, m: 14, mu: .55, y }); b.pc = [...ring(.22, -.31, 16), ...ring(.22, .31, 16)]; cyl(b.node, m, .215, .62, [0, 0, 0]); for (const y of [-.3, -.1, .1, .3]) cyl(b.node, m, .222, .018, [0, y, 0]); B.push(b); }; drum(-2.9, -8.6, BLU); drum(-2.35, -8.6, RED); drum(-2.62, -9.05, BLU); drum(17.3, -1.6, RED);
  // bowling: ten pins in a triangle and a ball in front of them
  const PIN = [-6.6, -6.1], PA = 0; { const g = new THREE.LatheGeometry([[0, -.24], [.052, -.24], [.06, -.2], [.085, -.09], [.075, .02], [.036, .12], [.034, .15], [.05, .19], [.042, .23], [0, .24]].map(a => new THREE.Vector2(...a)), 16), s = new THREE.CylinderGeometry(.043, .05, .03, 16); for (let r = 0; r < 4; r++) for (let i = 0; i <= r; i++) { const b = add('pin', PIN[0] - r * .25, PIN[1] + (i - r / 2) * .29, { r: .06, H: .24, m: 1, mu: .5, e: .1 }); b.pc = [...ring(.052, -.24, 8), ...ring(.07, -.09, 8, .015), ...ring(.03, .2, 6, .02)]; mesh(g, WHT, b.node); mesh(s, RED, b.node, [0, .1, 0]); B.push(b); } }
  const ball = (kind, x, z, r, m, e, o = {}) => { const b = add(kind, x, z, { r, m, e, mu: .7, ...o }); B.push(b); return b; };
  { const b = ball('bowl', PIN[0] + 3.4, PIN[1], .26, 30, .05); mesh(new THREE.SphereGeometry(.26, 28, 20), mat(0x2b2f6b, .25), b.node); for (const [x, z] of [[-.03, 0], [.03, 0], [0, .05]]) cyl(b.node, MAT.black, .013, .01, [x, .256, z]); }
  // a football pitch of sorts in the wash
  const GOAL = { x: 14.6, z: 10.9, w: 1.5, h: 1.25 }, soc = ball('soccer', 8.6, 12.0, .3, 1.6, .45); { const c = document.createElement('canvas'); c.width = 256; c.height = 128; const x = c.getContext('2d'); x.fillStyle = '#f4f2ec'; x.fillRect(0, 0, 256, 128); x.fillStyle = '#1f2126'; for (let j = 0; j < 4; j++) for (let i = 0; i < 6; i++) { x.beginPath(); for (let k = 0; k < 5; k++) x.lineTo(21 + i * 43 + (j % 2) * 21 + 9 * Math.cos(k * 1.2566) / Math.max(.35, Math.sin((j + .5) * .785)), 16 + j * 32 + 9 * Math.sin(k * 1.2566)); x.fill(); } const t = new THREE.CanvasTexture(c); t.colorSpace = THREE.SRGBColorSpace; mesh(new THREE.SphereGeometry(.3, 28, 20), new THREE.MeshStandardMaterial({ map: t, roughness: .6 }), soc.node); }
  { const y = Math.min(local(GOAL.x, GOAL.z - GOAL.w), local(GOAL.x, GOAL.z + GOAL.w)); GOAL.y = y; for (const s of [-1, 1]) { cyl(grp, WHT, .045, GOAL.h + .3, [OX + GOAL.x, y + GOAL.h / 2 - .15, GOAL.z + s * GOAL.w]); posts.push([GOAL.x, GOAL.z + s * GOAL.w, .045]); } cyl(grp, WHT, .045, 2 * GOAL.w + .09, [OX + GOAL.x, y + GOAL.h, GOAL.z], 'z'); const P = []; for (let i = 0; i <= 12; i++) { const z = GOAL.z - GOAL.w + i * GOAL.w / 6; P.push(GOAL.x, y + GOAL.h, z, GOAL.x + .9, y, z); } for (let j = 0; j <= 6; j++) P.push(GOAL.x + j * .15, y + GOAL.h * (1 - j / 6), GOAL.z - GOAL.w, GOAL.x + j * .15, y + GOAL.h * (1 - j / 6), GOAL.z + GOAL.w); const g = new THREE.BufferGeometry(); g.setAttribute('position', new THREE.Float32BufferAttribute(P.map((v, i) => i % 3 ? v : v + OX), 3)); grp.add(new THREE.LineSegments(g, new THREE.LineBasicMaterial({ color: 0xffffff, transparent: true, opacity: .55 }))); }
  // tumbleweeds: the wind keeps them going
  { const P = []; let s = 5; const r = () => (s = s * 16807 % 2147483647) / 2147483647; for (let i = 0; i < 70; i++) { let a = r() * 6.28, u = 2 * r() - 1, R = .2 + .06 * r(); for (let k = 0, o; k < 5; k++) { const c = Math.sqrt(1 - u * u), p = [R * c * Math.cos(a), R * u, R * c * Math.sin(a)]; if (o) P.push(...o, ...p, p[0] * .97, p[1] * .97 + .008, p[2] * .97); o = p; a += .5; u = clamp(u + (r() - .5) * .7, -1, 1); } } const g = new THREE.BufferGeometry(); g.setAttribute('position', new THREE.Float32BufferAttribute(P, 3)); g.computeVertexNormals(); for (const [x, z] of [[-8, -8], [-1, 3.2], [3, -11.5]]) { const b = ball('weed', x, z, .24, .5, .35, { mu: .5, slow: 0, ph: x }); mesh(g, DRY, b.node); } }
  // splinters: only the ground stops them
  for (let i = 0; i < 40; i++) { const b = add('plank', 0, 0, { h: V(.17, .009, .045), m: .4 }); mesh(new THREE.BoxGeometry(.34, .018, .09), WOOD, b.node); b.node.visible = false; b.off = true; PL.push(b); }

  // ---- solver
  const M4a = new M4(), t1 = V(), t2 = V(), t3 = V(), qi = new Q(), pos = b => { b.node.matrix.compose(t1.set(b.p.x + OX, b.p.y, b.p.z), b.q, t2.set(1, 1, 1)); b.node.matrixWorld.copy(b.node.matrix); };
  const sdf = (b, P) => {                                          // distance from P to the surface of b and the way out, map frame
    const l = P.clone().sub(b.p); if (!b.h && !b.H) { const L = l.length() || 1e-6; return [L - b.r, l.divideScalar(L)]; } l.applyQuaternion(qi.copy(b.q).invert()); let d, n;
    if (b.h) { const h = b.h, x = Math.abs(l.x) - h.x, y = Math.abs(l.y) - h.y, z = Math.abs(l.z) - h.z; if (x <= 0 && y <= 0 && z <= 0) { d = Math.max(x, y, z); n = d == y ? V(0, Math.sign(l.y), 0) : d == x ? V(Math.sign(l.x), 0, 0) : V(0, 0, Math.sign(l.z)); } else { n = V(Math.max(x, 0) * Math.sign(l.x), Math.max(y, 0) * Math.sign(l.y), Math.max(z, 0) * Math.sign(l.z)); d = n.length(); n.divideScalar(d); } }
    else { const R = Math.hypot(l.x, l.z) || 1e-6, x = R - b.r, y = Math.abs(l.y) - b.H; if (x <= 0 && y <= 0) { d = Math.max(x, y); n = d == y ? V(0, Math.sign(l.y), 0) : V(l.x / R, 0, l.z / R); } else { const a = Math.max(x, 0), c = Math.max(y, 0); d = Math.hypot(a, c); n = V(a * l.x / R, c * Math.sign(l.y), a * l.z / R).divideScalar(d); } } return [d, n.applyQuaternion(b.q)]; };
  const C = [], wake = b => { if (!b.sleep) return; b.sleep = false; b.still = 0; for (const o of B) if (o.sleep && !o.off && o.p.distanceTo(b.p) < o.b + b.b + .03) wake(o); };
  const con = (a, b, P, n, d, vk, rov) => { if (d < -.004) return; const ra = P.clone().sub(a.p), c = { a, b, n, d, vk, rov, ra, ia: a.held ? 0 : 1 / a.m, ja: a.held ? 0 : 1 / a.I, N: 0, T: V(), mu: b ? Math.sqrt(a.mu * b.mu) : a.mu }; let k = c.ia + c.ja * t1.crossVectors(ra, n).lengthSq(), kt = c.ia + c.ja * ra.lengthSq(); if (b) { c.rb = P.clone().sub(b.p); c.ib = b.held ? 0 : 1 / b.m; c.jb = b.held ? 0 : 1 / b.I; k += c.ib + c.jb * t1.crossVectors(c.rb, n).lengthSq(); kt += c.ib + c.jb * c.rb.lengthSq(); } if (!k) return; c.k = 1 / k; c.kt = 1 / kt; const vn = rel(c).dot(n), e = b ? Math.max(a.e, b.e) : a.e; c.bias = d > .002 ? Math.min(rov ? 1.6 : 1, (d - .002) * 18) : d < 0 ? d * 120 : 0; if (vn < -.35) c.bias = Math.max(c.bias, -e * vn); C.push(c); };
  const rel = c => { const v = t3.crossVectors(c.a.w, c.ra).add(c.a.v).clone(); if (c.b) v.sub(t3.crossVectors(c.b.w, c.rb)).sub(c.b.v); else if (c.vk) v.sub(c.vk); return v; };
  const kick = (c, j) => { if (c.ia) { c.a.v.addScaledVector(j, c.ia); c.a.w.addScaledVector(t3.crossVectors(c.ra, j), c.ja); } if (c.b && c.ib) { c.b.v.addScaledVector(j, -c.ib); c.b.w.addScaledVector(t3.crossVectors(c.rb, j), -c.jb); } };
  const ground = (b, h = local) => { for (const [l, rad] of b.pc) { const P = l.clone().applyQuaternion(b.q).add(b.p), g = h(P.x, P.z); if (P.y - rad > g + .004) continue; const n = V((h(P.x - .012, P.z) - h(P.x + .012, P.z)) / .024, 1, (h(P.x, P.z - .012) - h(P.x, P.z + .012)) / .024).normalize(); con(b, null, P.addScaledVector(n, -rad), n, Math.min(.12, (g + rad - (P.y + rad * n.y)) * n.y)); } };
  const AX = [V(1, 0, 0), V(0, 1, 0), V(0, 0, 1)], boxes = (a, b) => {   // two crates: one shared direction, the one they overlap least in, for all their corners
    const D = a.p.clone().sub(b.p), A = AX.map(v => v.clone().applyQuaternion(a.q)), Z = AX.map(v => v.clone().applyQuaternion(b.q)), ext = (E, h, n) => Math.abs(E[0].dot(n)) * h.x + Math.abs(E[1].dot(n)) * h.y + Math.abs(E[2].dot(n)) * h.z; let best = -1e9, n; for (const v of [...A, ...Z]) { const k = D.dot(v), e = Math.abs(k) - ext(A, a.h, v) - ext(Z, b.h, v); if (e > .004) return; if (e > best + 1e-4) { best = e; n = v.clone().multiplyScalar(k < 0 ? -1 : 1); } }
    const one = (p, q, E, H, m) => { const top = ext(E, q.h, m); for (const [l] of p.pc) { const P = l.clone().applyQuaternion(p.q).add(p.p), o = P.clone().sub(q.p), d = top - o.dot(m); if (d > -.004 && d < .12 && Math.abs(o.dot(E[0])) < q.h.x + .006 && Math.abs(o.dot(E[1])) < q.h.y + .006 && Math.abs(o.dot(E[2])) < q.h.z + .006) con(p, q, P, m.clone(), d); } }; const c0 = C.length; one(a, b, Z, 0, n); one(b, a, A, 0, n.clone().negate());
    if (C.length == c0 && best < -.002) con(a, b, a.p.clone().add(b.p).multiplyScalar(.5), n, -best); };   // edge across edge
  let R0 = null; const roverBalls = () => {                         // the rover as spheres: wheels, body, arm
    const W0 = rover.matrixWorld, L = linkM(SUS.u), o = []; WH.forEach(k => { for (const s of [-.03, .03]) o.push([k.c.clone().add(V(0, 0, s)).applyMatrix4(L[(k.bog ? 'bg' : 'rk') + (k.R ? 'R' : 'L')]).applyMatrix4(W0), K.wheelR]); }); for (const x of [-.31, -.16, 0]) for (const z of [-.17, 0, .17]) o.push([V(x, .018, z).applyMatrix4(W0), .145]); for (const [i, p, r, kind] of spheres()) if (kind != 'load') o.push([p.clone().applyMatrix4(T[i]).applyMatrix4(W0), r, 1]); for (const s of o) s[0].x -= OX; return o; };
  const thud = (n, k) => { if (SND.ctx && SND.ctx.state == 'running' && HIT.t <= 0) { HIT.t = .12; SND.play(n, k); } };
  function smash(b) { b.off = true; b.col.on = false; b.node.visible = false; w.broken++; for (const o of B) if (o.sleep && o.p.distanceTo(b.p) < o.b + b.b + .05) wake(o); if (S.lock && S.lock.g.free == b) S.lock = null; HIT.t = 0; thud('crash', .35);
    for (let i = 0; i < 7; i++) { const k = PL[w.pi = ((w.pi || 0) + 1) % PL.length], a = i * .9; k.off = false; k.sleep = false; k.still = 0; k.node.visible = true; k.p.copy(b.p).add(V(.8 * b.h.x * Math.cos(a), b.h.y * (i / 3.5 - .8), .8 * b.h.x * Math.sin(a))); k.p.y = Math.max(k.p.y, local(k.p.x, k.p.z) + .05); k.q.setFromEuler(new THREE.Euler(a, a * 2.3, i)); k.v.set(1.1 * Math.cos(a), 1.2 + .2 * (i % 3), 1.1 * Math.sin(a)); k.w.set(4 * Math.sin(i * 2), 3 * Math.cos(i), 4 * Math.cos(i * 3)); } }
  function step(dt) {
    HIT.t -= dt; w.t = (w.t || 0) + dt; C.length = 0; w.jam.length = 0; const rx = S.pose.x - OX, rz = S.pose.z, near = B.filter(b => !b.off && Math.hypot(b.p.x - rx, b.p.z - rz) < 1.9 + b.b); let balls = null;
    for (const b of B) { if (b.off) continue; if (b.held) { const p0 = b.p.clone(), q0 = b.q.clone(); b.node.matrixWorld.decompose(b.p, b.q, t2); b.p.x -= OX; b.v.copy(b.p).sub(p0).divideScalar(dt).clampLength(0, 2); b.w.set(0, 0, 0); b.sleep = false; b.still = 0; b.col.on = false; continue; } if (b.col && !b.col.on) { b.col.on = true; b.w.set(0, 0, 0); } if (b.sleep) continue; b.v.y -= g9 * dt;
      if (b.kind == 'weed') { const g = 1.5 * (.55 + .45 * Math.sin(w.t * .35 + b.ph)), k = 1.2 * dt; b.v.x += (g - b.v.x) * k; b.v.z += (.35 * g * Math.sin(w.t * .11 + b.ph) - b.v.z) * k; b.slow = Math.hypot(b.v.x, b.v.z) < .12 ? b.slow + dt : 0; if (b.slow > 3) { b.slow = 0; b.v.add(t1.set(.9, 1.9, Math.sin(w.t * 7))); } if (Math.max(Math.abs(b.p.x), Math.abs(b.p.z)) > 22.5) home(b); } }
    if (near.length) { balls = roverBalls(); if (R0 && R0.length != balls.length) R0 = null; for (const b of near) { if (b.held || (b.ghost -= dt) > 0) continue; let deep = 0; const J = []; balls.forEach(([p, r, arm], i) => { if (p.distanceTo(b.p) > r + b.b + .01) return; const [d, n] = sdf(b, p); if (d - r > .003) return; if (b.sleep) wake(b); const vk = R0 ? p.clone().sub(R0[i][0]).divideScalar(dt) : V(); if (vk.length() > 6) vk.set(0, 0, 0); const P = b.r && !b.H ? b.p.clone() : p.clone().addScaledVector(n, -d); n.negate(); if ((n.y > .85 || n.y < -.25) && !arm) { const k = Math.hypot(b.p.x - rx, b.p.z - rz) || 1; n.set((b.p.x - rx) / k, 0, (b.p.z - rz) / k).normalize(); P.y = b.p.y; }
          const vn = rel({ a: b, ra: P.clone().sub(b.p), vk }).dot(n); if (vn < -.3) thud(b.kind == 'crate' || b.kind == 'pin' ? 'drop' : 'hit', Math.min(.5, -vn * .3)); con(b, null, P, n, r - d, vk, 1); if (r - d > (arm ? .05 : .02)) { deep = 1; J.push([p.clone(), n.clone(), b]); } }); b.deep = deep ? (b.deep || 0) + 1 : 0; if (b.deep > 14) { if (b.kind == 'crate') smash(b); else if (b.kind == 'drum' || b.r > .15 && b.kind != 'weed') w.jam.push(...J); else b.ghost = .6; b.deep = b.kind == 'drum' || b.r > .15 ? 14 : 0; } } }
    R0 = balls; 
    for (let i = 0; i < B.length; i++) { const a = B[i]; if (a.off) continue; for (let j = i + 1; j < B.length; j++) { const b = B[j]; if (b.off || a.sleep && b.sleep || a.p.distanceTo(b.p) > a.b + b.b + .01 || a.kind == 'weed' || b.kind == 'weed') continue; const n0 = C.length; if (a.h && b.h) boxes(a, b); else for (const [l, rad] of a.pc) { const P = l.clone().applyQuaternion(a.q).add(a.p), [d, n] = sdf(b, P); if (d < rad + .004) con(a, b, P.addScaledVector(n, -rad), n, rad - d); } if (!(a.h && b.h) && (a.pc.length > 1 || b.pc.length > 1)) for (const [l, rad] of b.pc) { const P = l.clone().applyQuaternion(b.q).add(b.p), [d, n] = sdf(a, P); if (d < rad + .004) con(b, a, P.addScaledVector(n, -rad), n, rad - d); }
        if (C.length > n0) { const f = a.sleep ? b : a, s = a.sleep ? a : b; if (s.sleep && (f.held || f.v.length() > .06 || f.w.length() > .3)) wake(s); } } }
    for (const b of [...B, ...PL]) { if (b.off || b.sleep || b.held) continue; if (b.kind == 'plank') b.v.y -= g9 * dt; ground(b); for (const [x, z, r] of posts) { if (Math.abs(x - b.p.x) > b.b + r || Math.abs(z - b.p.z) > b.b + r || b.kind == 'plank' || b.p.y > local(x, z) + 1.6) continue; const p = V(x, b.p.y, z), [d, n] = sdf(b, p); if (d < r) { n.y = 0; if (n.lengthSq() > .01) con(b, null, p.clone().addScaledVector(n.normalize(), -d), n.clone().negate(), r - d); } } const R = Math.max(Math.abs(b.p.x), Math.abs(b.p.z)); if (R > 25.4) { const n = V(Math.abs(b.p.x) == R ? -Math.sign(b.p.x) : 0, 0, Math.abs(b.p.z) == R ? -Math.sign(b.p.z) : 0); con(b, null, b.p.clone(), n, .02); } }
    for (const c of C) for (const b of [c.a, c.b]) if (b && b.sleep) { c.dead = 1; }   // a sleeping body holds still like the ground
    for (const c of C) if (c.dead) { if (c.a.sleep) c.ia = c.ja = 0; if (c.b && c.b.sleep) c.ib = c.jb = 0; const k = c.ia + c.ja * t1.crossVectors(c.ra, c.n).lengthSq() + (c.b ? c.ib + c.jb * t1.crossVectors(c.rb, c.n).lengthSq() : 0), kt = c.ia + c.ja * c.ra.lengthSq() + (c.b ? c.ib + c.jb * c.rb.lengthSq() : 0); c.k = k ? 1 / k : 0; c.kt = kt ? 1 / kt : 0; }
    for (let it = 0; it < 14; it++) for (const c of C) { if (!c.k) continue; const v = rel(c), vn = v.dot(c.n), N = Math.max(0, c.N + (c.bias - vn) * c.k), dN = N - c.N; c.N = N; const j = c.n.clone().multiplyScalar(dN), t = v.addScaledVector(c.n, -vn), T0 = c.T.clone(); c.T.addScaledVector(t, -c.kt * .8).clampLength(0, c.mu * N); kick(c, j.add(c.T).sub(T0)); }
    for (const c of C) c.a.on = c.b ? c.a.on : 1;
    for (const b of [...B, ...PL]) { if (b.off || b.sleep || b.held) continue; if (b.v.length() > 9) b.v.setLength(9); if (b.w.length() > 30) b.w.setLength(30); b.p.addScaledVector(b.v, dt); const a = b.w.length(); if (a > 1e-7) b.q.premultiply(qi.setFromAxisAngle(t1.copy(b.w).divideScalar(a), a * dt)).normalize(); const roll = !b.h && b.on && b.kind != 'weed'; b.w.multiplyScalar(1 - (roll ? .35 : .4) * dt); if (roll) { b.v.x *= 1 - .15 * dt; b.v.z *= 1 - .15 * dt; } b.on = 0;
      { const g = local(b.p.x, b.p.z); if (!(b.p.y > g - .15)) { b.p.y = g + b.low; b.v.set(0, 0, 0); b.w.set(0, 0, 0); if (!Number.isFinite(b.p.x + b.p.y + b.p.z + b.q.x)) { b.q.identity(); home(b); } } }
      b.still = b.kind != 'weed' && b.v.length() < .05 && b.w.length() < .25 ? b.still + dt : 0; if (b.still > .45) { b.sleep = true; b.v.set(0, 0, 0); b.w.set(0, 0, 0); } pos(b); }
    game(dt);
  }
  const home = b => { b.v.set(0, 0, 0); b.w.set(0, 0, 0); if (b.kind != 'weed' && b.hp) { b.p.copy(b.hp); b.q.copy(b.hq); b.sleep = true; } else { b.p.set(b.x, local(b.x, b.z) + b.low + b.y + .004, b.z); b.q.setFromAxisAngle(V(0, 1, 0), b.yaw); b.sleep = false; } b.off = b.held = false; b.still = b.ghost = 0; b.deep = 0; b.node.visible = true; if (b.col) b.col.on = true; pos(b); };
  const pins = B.filter(b => b.kind == 'pin'), bowl = B.find(b => b.kind == 'bowl'), G = { pin: 0, down: 0, said: 0, goal: 0 };
  function game(dt) {                                              // count the pins, set them up again, call the goals
    const n = pins.filter(b => t1.set(0, 1, 0).applyQuaternion(b.q).y < .7 || b.hp && b.p.distanceTo(b.hp) > .6).length; if (n != G.down) { G.down = n; G.pin = 0; } if (n) { G.pin += dt; if (G.pin > 1.4 && G.said != n) { G.said = n; say(n == 10 ? 'Strike' : n + ' pin' + (n > 1 ? 's' : '')); } if (G.pin > 6 && Math.hypot(S.pose.x - OX - PIN[0], S.pose.z - PIN[1]) > 3) { for (const b of pins) home(b); if (Math.hypot(S.pose.x - OX - bowl.x, S.pose.z - bowl.z) > 1.4) home(bowl); G.said = G.down = 0; } } else G.said = 0;
    if (G.goal > 0) { if ((G.goal -= dt) <= 0) { if (Math.hypot(S.pose.x - OX - soc.x, S.pose.z - soc.z) > 1.4) home(soc); else G.goal = 1; } } else if (G.sx < GOAL.x && soc.p.x >= GOAL.x && Math.abs(soc.p.z - GOAL.z) < GOAL.w && soc.p.y < GOAL.y + GOAL.h) { G.goal = 4; w.goals = (w.goals || 0) + 1; say(w.goals > 1 ? 'Goal! ' + w.goals : 'Goal!'); } G.sx = soc.p.x; }
  w.step = step; w.show = on => { grp.visible = on; for (const b of B) if (b.col) b.col.on = on && !b.off; };
  w.reset = () => { for (const b of B) home(b); for (const b of PL) { b.off = true; b.node.visible = false; } R0 = null; w.goals = 0; w.broken = 0; Object.assign(G, { pin: 0, down: 0, said: 0, goal: 0, sx: soc.p.x }); };
  w.stop = (p, l) => l && w.jam.some(([c, n]) => { const X = c.x + OX - l.x, Z = c.z - l.z, a = p.yaw - l.yaw, dx = p.x - l.x + X * (Math.cos(a) - 1) + Z * Math.sin(a), dz = p.z - l.z - X * Math.sin(a) + Z * (Math.cos(a) - 1); return dx * n.x + dz * n.z > 1e-6; });
  // let everything settle once with the rover far away, and remember where it came to rest
  w.settle = () => { const p = S.pose, sy = say; S.pose = { x: -999, z: 0, yaw: 0 }; for (const b of B) home(b); for (let i = 0; i < 260 && B.some(b => !b.sleep && b.kind != 'weed'); i++) step(1 / 120); for (const b of B) { b.hp = b.p.clone(); b.hq = b.q.clone(); } S.pose = p; };
  return w;
}


let OLI = null; function setOliver(on) {
  WORLD = on ? OLI ||= makeOliver() : null; if (OLI) OLI.show(on); document.body.classList.toggle('oli', on); for (const c of cams) c.far = on ? 260 : 60; scene.fog = on ? new THREE.Fog(0xe2c3a0, 25, 170) : null;
  const s = on ? 7.5 : 3.6, k = sun.shadow.camera; Object.assign(k, { left: -s, right: s, top: s, bottom: -s, far: on ? 32 : 14 }); k.updateProjectionMatrix(); sun.shadow.normalBias = on ? .012 : .004; CAM.r = on ? 4.2 : TOUCH ? 3.6 : 2.6; CAM.th = on ? 2.75 : 2.35; CAM.ph = on ? 1.2 : 1.1;
  queue.length = 0; cmd.clear(); fr = 0; reset(); CAM.c.set(S.pose.x, SUS.u[0], S.pose.z); for (const e of [$('oli'), $('oli2')]) e.textContent = on ? 'Back to the lander' : 'Sandbox mode'; $('flipb').textContent = on ? 'Set it upright' : 'Set it upright (+30 s)';
}

// ---------- run ----------
function reset() {
  useSend(); USE.n = 0; if (sent.start) track({ ev: 'leave' }); sent = {}; S.camT = [0, 0, 0, 0, 0, 0, 0]; $('flip').style.display = 'none'; if ($('fin').open) { S.fin = 0; $('fin').close(); } S.flip = S.belly = S.unf = 0; S.tipOk = false; rover.quaternion.identity();
  SUS.u = [-K.ground, 0, 0, 0, 0, 0]; S.climb = CAM.snap = 1; S.jamT = 0; Object.assign(S, { q: toQ(POSES.rest), v: [0, 0, 0, 0, 0, 0], open: 20 * D2R, held: null, lock: null, pose: WORLD ? { ...WORLD.start } : { x: -3.3, z: .25, yaw: 0 }, drv: [0, 0], typed: '', auto: null, goto: null, t: 0, fin: 0, eased: 0, saved: 0, penal: 0, done: {}, kbTouch: 0, goal: LAUNCH[Math.floor(Math.random() * LAUNCH.length)] });
  for (const g of [ST1, ST2]) { g.position.copy(g.home); g.updateMatrixWorld(true); } RACK.set(ST1.position.x, RACK.y, ST1.position.z - .22); door.min = door.v = door.px = 0;
  for (const a of AXES) { a.x = a.toggle ? a.max : 0; if (a.toggle) { a.on = false; a.lamp.material = MAT.dark; } a.popped = a.was = false; a.touched = 0; a.apply(); } const at = (n, m) => { const o = OBJ[n]; Object.assign(o, { held: false, in: null, seat: null, ride: null, lid: null, vy: 0, cool: 0, tw: 0, d: 0, up: null }); o.node.matrixWorld.copy(m); o.node.matrix.copy(m); };
  at('cache', new M4().makeRotationY(-Math.PI / 2).setPosition(ST1.position.x - .02, .32 + CH / 2, ST1.position.z + .1)); at('tube', new M4().setPosition(RACK.x, RACK.y + .062, RACK.z)); OBJ.tube.seat = { par: scene, at: V(RACK.x, RACK.y + .062, RACK.z), y: 0 }; at('hose', holeM(HOLES.hose[0]).setPosition(hs.x, .42 + .03, hs.z)); at('key', new M4()); OBJ.key.in = HOLES.key[0]; OBJ.key.d = HOLES.key[0].depth; poseIn(OBJ.key);
  if (WORLD) { SUS.u = flat(); WORLD.lq = null; WORLD.om.set(0, 0, 0); WORLD.acc = WORLD.slip = 0; WORLD.fall = WORLD.last = null; WORLD.toys.reset(); } SUS.stop = [0, 0]; SUS.up = []; syncRover(); fkAll(); anchor(); drawScreen(); hud(); say(WORLD ? kt('Sandbox mode: WASD drives, Esc shows the controls', 'Sandbox mode: use the arrows to drive') : kt('H unfolds the arm, then WASD drives', 'Unfold the arm, then drive'));
}
let last = 0, acc = 0, hudT = 0, slow = 0, level = 0;
const lighter = ms => { slow = ms > 30 ? slow + 1 : Math.max(0, slow - 2); if (slow > 45 && level < 2) { level++; slow = -60; renderer.setPixelRatio([1, .7][level - 1]); } };   // drop resolution on slow computers
if (TOUCH) {
  CAM.r = 3.6; $('s_sl').append($('sl')); $('s_tasks').append($('tasks'), $('gk'));
  const hold = (b, dn, up) => { const off = () => { if (b.on) { b.on = 0; up(); } }; b.addEventListener('pointerdown', e => { e.preventDefault(); b.setPointerCapture(e.pointerId); if (b.on) return; b.on = 1; start(); dn(); }); for (const n of ['pointerup', 'pointercancel', 'lostpointercapture']) b.addEventListener(n, off); b.addEventListener('contextmenu', e => e.preventDefault()); };
  for (const b of document.querySelectorAll('#touch [data-k]')) { let k; hold(b, () => { k = wrist && b.dataset.w || b.dataset.k; b.classList.add('on'); queue.push([performance.now(), 1, k]); }, () => { b.classList.remove('on'); queue.push([performance.now(), 0, k]); }); }
  hold($('wr'), () => { wrist = !wrist; padText(); }, () => { }); hold($('slow'), () => { slowOn = !slowOn; $('slow').classList.toggle('on', slowOn); queue.push([performance.now(), +slowOn, 'ShiftLeft']); }, () => { });
  const sheet = on => $('set').classList.toggle('open', on); $('setb').onclick = () => sheet(true); $('setx').onclick = () => sheet(false); $('set').onclick = e => { if (e.target == $('set')) sheet(false); }; $('seth').onclick = () => { sheet(false); $('help').classList.remove('off'); buttons(); };
  for (const b of document.querySelectorAll('[data-p]')) b.onclick = () => { sheet(false); start(); press(b.dataset.p); }; $('tauto').onclick = () => press('KeyT'); $('picb').onclick = () => { pics = !pics; $('picb').textContent = pics ? 'Hide camera pictures' : 'Show camera pictures'; };
}
function frame(t) { if (window.SIM.hold) { last = t; return requestAnimationFrame(frame); } const dt = Math.min(.05, (t - last) / 1000); if (t - last < 400) lighter(t - last); last = t; tick(dt, t); render(); requestAnimationFrame(frame); }
function tick(dt, t) { while (queue.length && t - queue[0][0] >= S.latency) { const [, d, c] = queue.shift(); if (d) { use('+', LET[c] || c); cmd.add(c); press(c); } else { if (cmd.has(c)) use('-', LET[c] || c); cmd.delete(c); } } acc += dt; while (acc >= 1 / 120) { step(1 / 120); acc -= 1 / 120; } SND.tick(dt); useTick(t); hudT += dt; if (hudT > .1) { hudT = 0; hudTick(); } }
for (const id of ['oli', 'oli2', 'oli3']) { const e = $(id); e.disabled = false; e.onclick = () => { setOliver(!WORLD); $('set').classList.remove('open'); $('help').classList.add('off'); start(); e.blur(); }; }
reset(); resize(); $('hard').disabled = false; requestAnimationFrame(frame);
Object.assign(window, { SIM: { ST1, ST2, TANK, S, cmd, step, fk, K, V, OBJ, AXES, door, latch, drawer, valve, knob, button, SW, keys, CAM, FINE, cams, SPOTS, rover, faces, press, reset, fkAll, syncRover, resolve, candidate, blocked: () => blocked(1), drivable: () => !blocked(0, 1), tip, tumble, upright, margin, bellyPen, com, loads, toQ, LIM, gap, D2R, THREE, J3OFF, POSES, holeM, HOLES, hold: false, get tool() { return toolR; }, hudTick, autoType, scene, render, SUS, BOGIE, ROCKS, terr, ride, suspend, wheelAt, linkM, G, cams, plan: { solveArm, clearAt, keyPose, planKeys, spheres, hit, COL }, snd: SND, oliver: setOliver, get world() { return WORLD; } } });
