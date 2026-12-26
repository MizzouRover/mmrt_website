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
const VMAX = [.072, 30 * D2R, 40 * D2R, 60 * D2R, 60 * D2R, 120 * D2R], AMAX = [.35, 2.2, 2.8, 5, 5, 9];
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
const MAT = { alu: mat(0xb9bec6, .45, .35), dark: mat(0x2b2d31, .6), steel: mat(0x83888f, .4, .4), nylon: mat(0xe9e6df, .8), brass: mat(0xc79a3e, .4, .4), tire: mat(0x26272a, .9), shell: mat(0x5a5f66, .6, .2), gold: mat(0xf1b82d, .4), plate: new THREE.MeshBasicMaterial({ color: 0xf1b82d }), red: mat(0xcc2b22, .5), white: mat(0xe8eaec, .7), blue: mat(0x1f4a9c, .5), black: mat(0x111214, .8), key: mat(0x2f3136, .7), wood: mat(0xa98258, .9), green: mat(0x2fa35a, .5), hole: mat(0x050506, 1), purple: mat(0x7a53c9, .6), glass: mat(0xbfe3ea, .2, 0, { transparent: true, opacity: .65 }) };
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
const terr = (x, z) => { let y = 0; for (const o of ROCKS) { const dx = x - o.x, dz = z - o.z; if (Math.abs(dx) > o.m || Math.abs(dz) > o.m) continue; const u = (dx * o.c + dz * o.s) / o.a, v = (-dx * o.s + dz * o.c) / o.b, q = 1 - u * u - v * v; if (q > 0) y = Math.max(y, o.h * (o.e == 1 ? q : Math.sqrt(q))); } return y; };
const LEGD = [150, 270, 30].map(a => [Math.cos(a * D2R), Math.sin(a * D2R)]);
const legY = (x, z) => { let y = 0; for (const [c, s] of LEGD) { const r = x * c + z * s, w = (z * c - x * s) / .16; if (r > .4 && r < .885 && w * w < 1) y = Math.max(y, Math.min(.32, (.885 - r) * 2.16) * (1 - w * w)); } return y; };   // the wheels see each blue leg as a ridge
function ride(x, z, fx, fz) {                                      // height of a wheel centre that rests on the ground at x, z, rolling along (fx, fz)
  const R = K.wheelR; let y = R; for (const o of ROCKS) { if (Math.hypot(x - o.x, z - o.z) > o.m + R + .05) continue;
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
for (const f of faces) for (const s of [-1, 1]) box(f, MAT.blue, [.03, Y1 - Y0, .012], [s * .236, (Y0 + Y1) / 2, .004], null);
{ const g = new THREE.CylinderGeometry(.12, .5, .36, 6, 1); const o = mesh(g, MAT.white, lander, [0, Y1 + .18, 0]); o.rotation.y = Math.PI / 6 * 0; mesh(new THREE.CylinderGeometry(.46, .46, .02, 6), MAT.black, lander, [0, Y0 + .012, 0]); cyl(lander, MAT.black, .16, .08, [0, Y0 - .04, 0]); }
const LEGS = [150, 270, 30].map(a => { const d = V(Math.cos(a * D2R), 0, Math.sin(a * D2R)), A = d.clone().multiplyScalar(.49).setY(.8), B = d.clone().multiplyScalar(.86).setY(0), L = A.distanceTo(B), o = box(lander, MAT.blue, [.09, L, .03], [0, 0, 0]); o.position.copy(A).add(B).multiplyScalar(.5); const y = A.clone().sub(B).normalize(), z = d.clone().cross(V(0, 1, 0)).normalize(), x = y.clone().cross(z); o.quaternion.setFromRotationMatrix(new M4().makeBasis(x, y, z)); const ft = cyl(lander, MAT.blue, .07, .015, [B.x, .008, B.z]); return [d.clone().multiplyScalar(.5), d.clone().multiplyScalar(.93)]; });

// controls face: door, keyboard, screen, switches, button, knob
const DX = .205, DY0 = .417, DY1 = .81; wallHole(FB, -DX, DX, DY0, DY1); box(FB, MAT.black, [.41, .393, .01], [0, (DY0 + DY1) / 2, -.105]);
for (const [x, y, w, h] of [[-DX, .6135, .008, .393], [DX, .6135, .008, .393], [0, DY0, .41, .008], [0, DY1, .41, .008]]) box(FB, MAT.black, [w, h, .09], [x, y, -.06]);
const doorN = new THREE.Group(); FB.add(doorN); const door = reg(new Axis(doorN, 'hinge', [0, -1, 0], [-DX, .6135, .004], 0, 165 * D2R, { name: 'door' }));
box(doorN, MAT.white, [.41, .393, .008], [.205, 0, .004], door); label(doorN, 'ACCESS', .13, .035, [.12, .12, .0095]);
const latchN = new THREE.Group(); doorN.add(latchN); const latch = reg(new Axis(latchN, 'hinge', [0, 0, 1], [.36, 0, .012], 0, 90 * D2R, { name: 'latch' }));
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
const knobN = new THREE.Group(); FB.add(knobN); const knob = reg(new Axis(knobN, 'hinge', [0, 0, -1], [.1, .862, .0], 0, 270 * D2R, { name: 'knob' })); cyl(knobN, MAT.black, .019, .03, [0, 0, .017], 'z'); box(knobN, MAT.white, [.003, .017, .002], [0, .009, .033], null); label(FB, 'MODE', .04, .012, [.1, .895, .0012]); label(FB, 'THE MARS SOCIETY', .2, .03, [0, .345, .0012]);

// drawer face
const RY0 = .436, RY1 = .69; wallHole(FA, -.2, .2, RY0, RY1); const drawN = new THREE.Group(); FA.add(drawN); const drawer = reg(new Axis(drawN, 'slide', [0, 0, 1], [0, 0, .002], 0, .34, { name: 'drawer' }));
box(drawN, MAT.white, [.396, .135, .012], [0, RY0 + .069, .006], drawer); box(drawN, MAT.alu, [.38, .01, .34], [0, .445, -.17], drawer); for (const s of [-1, 1]) box(drawN, MAT.alu, [.01, .09, .34], [s * .186, .49, -.17], drawer);
const CW = .20, CD = .12, CH = .12, HB = .075, SLZ = -.15, CL = .008;   // cache size, handle height, slot centre depth, slot clearance per side
for (const s of [-1, 1]) { box(drawN, MAT.green, [.012, .07, CD + .03], [s * (CW / 2 + CL + .006), .485, SLZ], drawer); box(drawN, MAT.green, [CW + 2 * CL, .07, .012], [0, .485, SLZ + s * (CD / 2 + CL + .006)], drawer); }
const DHZ = .055, DHY = RY0 + .07; cyl(drawN, MAT.red, .009, .11, [0, DHY, DHZ]); for (const s of [-1, 1]) cyl(drawN, MAT.red, .007, DHZ - .01, [0, DHY + s * .05, .01 + (DHZ - .01) / 2], 'z'); label(FA, 'ROVER CHALLENGE', .3, .045, [0, .95, .0012]); label(FA, 'SERIES', .15, .045, [0, .895, .0012]); label(FA, 'SAMPLE DRAWER', .2, .025, [0, .72, .0012]);

// service face: valve, key locks, hose port
const valveN = new THREE.Group(); FC.add(valveN); cyl(FC, MAT.steel, .02, .2, [-.13, .97, .035], 'y'); cyl(FC, MAT.steel, .013, .03, [-.13, .97, .06], 'z'); const valve = reg(new Axis(valveN, 'hinge', [0, 0, 1], [-.13, .97, .08], 0, 90 * D2R, { name: 'valve' })); box(valveN, MAT.red, [.14, .02, .012], [.055, 0, 0], valve); label(FC, 'FUEL VALVE', .14, .02, [-.13, 1.1, .0012]);
const LOCKS = [[-.02, .82], [.13, .82]]; LOCKS.forEach(([x, y], i) => { cyl(FC, MAT.steel, .016, .012, [x, y, .006], 'z'); cyl(FC, MAT.hole, .0055, .0126, [x, y, .006], 'z'); label(FC, i ? 'ARM' : 'SAFE', .05, .015, [x, y + .045, .0012]); for (const s of [-1, 1]) marker(FC, .01, 11 + i * 2 + s, [x + s * .024, y - .02, .0014]); });
const PORT = [.05, .60]; cyl(FC, MAT.steel, .024, .05, [PORT[0], PORT[1], .025], 'z'); cyl(FC, MAT.hole, .017, .0505, [PORT[0], PORT[1], .0252], 'z'); label(FC, 'FUEL IN', .1, .02, [PORT[0], PORT[1] + .055, .0012]);
faces.forEach(f => f.updateMatrixWorld(true));

// stands
const stand = (x, z, w, d, h, ry = 0) => { const g = new THREE.Group(); g.position.set(x, 0, z); g.rotation.y = ry; scene.add(g); box(g, MAT.wood, [w, .03, d], [0, h - .015, 0]); for (const a of [-1, 1]) for (const b of [-1, 1]) box(g, MAT.wood, [.03, h - .03, .03], [a * (w / 2 - .03), (h - .03) / 2, b * (d / 2 - .03)], null); col(g, [0, h / 2, 0], [w / 2 - .01, h / 2, d / 2 - .01]); g.updateMatrixWorld(true); return g; };
const ST1 = stand(-2.7, 2.2, .34, .62, .32), cn = V(Math.cos(240 * D2R), 0, Math.sin(240 * D2R)), cr = V(0, 1, 0).cross(cn), hs = cn.clone().multiplyScalar(APO + 1.15).addScaledVector(cr, -1), ST2 = stand(hs.x, hs.z, .22, .22, .42, Math.atan2(-cn.z, cn.x) + Math.PI);
const TANK = V(hs.x + .75, 0, hs.z - .6); { const t = cyl(scene, MAT.dark, .2, .55, [hs.x + .75, .275, hs.z - .6]); label(scene, 'FUEL', .2, .07, [hs.x + .75, .35, hs.z - .395]); }

// ---------- loose objects ----------
const OBJ = {}; const obj = (name, o) => { const g = new THREE.Group(); scene.add(g); g.matrixAutoUpdate = false; OBJ[name] = Object.assign({ name, node: g, vy: 0, held: false, seat: null, pts: [] }, o); return g; };
{ const g = obj('cache', { mass: 5, half: V(CW / 2, CH / 2, CD / 2), low: -CH / 2, title: 'Cache box' }); mesh(new THREE.BoxGeometry(CW, CH, CD), MAT.red, g); label(g, 'URC', .1, .05, [0, 0, CD / 2 + .001], '#fff'); label(g, 'URC', .1, .05, [0, 0, -CD / 2 - .001], '#fff').rotation.y = Math.PI; const y = CH / 2 + HB; cyl(g, MAT.black, .0125, .12, [0, y, 0], 'x'); for (const s of [-1, 1]) cyl(g, MAT.black, .008, HB, [s * .055, CH / 2 + HB / 2, 0]); cyl(g, MAT.hole, .015, .003, [.075, CH / 2 + .0005, .035]); cyl(g, MAT.steel, .017, .002, [.075, CH / 2 + .0002, .035]); OBJ.cache.seg = [V(-.045, y, 0), V(.045, y, 0)]; OBJ.cache.w = .025; for (const a of [-1, 1]) for (const c of [-1, 1]) { OBJ.cache.pts.push(V(a * (CW / 2 - .002), -CH / 2 + .003, c * (CD / 2 - .002))); } }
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
const WH = K.wheels.map(c => ({ c: V(...c), R: c[2] > 0, bog: c[0] > -.3 })), SUS = { u: [-K.ground, 0, 0, 0, 0, 0], y: K.wheels.map(() => 0) }, ZA = V(0, 0, 1);
const linkM = u => { const rk = s => new M4().makeRotationZ(s * u[3]), bg = (m, a) => m.clone().multiply(rotAbout(V(K.bogie[0], K.bogie[1], 0), ZA, a)), l = rk(-1), q = rk(1); return { rkL: l, rkR: q, bgL: bg(l, u[4]), bgR: bg(q, u[5]) }; };
const bodyQ = u => new THREE.Quaternion().setFromEuler(new THREE.Euler(u[2], S.pose.yaw, u[1], 'YZX'));
function wheelAt(u) { const L = linkM(u), q = bodyQ(u); return WH.map(w => w.c.clone().applyMatrix4(L[(w.bog ? 'bg' : 'rk') + (w.R ? 'R' : 'L')]).applyQuaternion(q).add(V(S.pose.x, u[0], S.pose.z))); }
function suspend() {
  const fx = Math.cos(S.pose.yaw), fz = -Math.sin(S.pose.yaw), res = u => wheelAt(u).map(p => p.y - ride(p.x, p.z, fx, fz)), big = e => Math.max(...e.map(Math.abs)); let ok = false;
  for (const u0 of [SUS.u, [-K.ground, 0, 0, 0, 0, 0]]) { let u = u0.slice(), e = res(u);
    for (let it = 0; it < 12 && big(e) > 2e-6; it++) { const J = u.map((_, k) => { const v = u.slice(); v[k] += 1e-5; return res(v).map((x, i) => (x - e[i]) / 1e-5); }), A = e.map((_, i) => J.map(c => c[i])), d = solve(A, e.map(x => -x)), m = Math.min(1, .25 / Math.max(...d.map(Math.abs), 1e-9)); u = u.map((x, k) => x + d[k] * m); e = res(u); }
    if (u.every(Number.isFinite) && u.slice(1).every(x => Math.abs(x) < .9) && big(e) < .004) { SUS.u = u; SUS.err = big(e); ok = true; break; } }
  SUS.bad = !ok; SUS.y = wheelAt(SUS.u).map(p => p.y);
}
// ---------- tipping: the rover rolls over once its weight is outside its wheels ----------
const BELLY = []; for (const x of [-.45, -.3, -.16, 0, .12]) for (const z of [-.3, -.15, 0, .15, .3]) BELLY.push(V(x, -.127, z));
const bellyPen = () => { let m = 0; for (const b of BELLY) { const p = b.clone().applyMatrix4(rover.matrixWorld); m = Math.max(m, Math.max(terr(p.x, p.z), legY(p.x, p.z)) - p.y); } return m; };
const MASS = K.rover.m + K.links.reduce((a, l) => a + l.m, 0), com = () => { const c = V(...K.rover.c).multiplyScalar(K.rover.m); K.links.forEach((l, i) => { const p = V(...l.c); if (i) p.applyMatrix4(T[i - 1]); c.addScaledVector(p, l.m); }); return c.divideScalar(MASS); };   // rover frame
const rough = () => Math.max(...SUS.y) > K.wheelR + .1;
const EDG = { out: V(), h: 0, m: 0 }; function margin() {                                                // how far the weight is inside the outline of the wheels, m
  const c = com().applyMatrix4(rover.matrixWorld), P = wheelAt(SUS.u); let m = 9;
  for (let i = 0; i < 6; i++) for (let j = 0; j < 6; j++) { if (i == j) continue; const ex = P[j].x - P[i].x, ez = P[j].z - P[i].z, L = Math.hypot(ex, ez), d = q => (ex * (q.z - P[i].z) - ez * (q.x - P[i].x)) / L; if (P.every((q, k) => k == i || k == j || d(q) > -1e-6)) { const v = d(c); if (v < m) { m = v; EDG.out.set(ez / L, 0, -ex / L); EDG.h = c.y - (P[i].y + P[j].y) / 2 + K.wheelR; EDG.m = v; } } } return m;
}
let B = null; const INERT = V(6, 9, 8);
function tip() {
  letGo(); if (S.auto) stopAuto(); S.goto = null; S.flip = 1; const c = com(), L = linkM(SUS.u), pts = [], add = (p, r) => pts.push([p.sub(c), r]);
  for (const w of WH) { const m = L[(w.bog ? 'bg' : 'rk') + (w.R ? 'R' : 'L')]; for (let k = 0; k < 12; k++) for (const z of [-.05, .05]) add(w.c.clone().add(V(K.wheelR * Math.cos(k * Math.PI / 6), K.wheelR * Math.sin(k * Math.PI / 6), z)).applyMatrix4(m), 0); }
  for (const x of [-.451, .125]) for (const y of [-.127, .163]) for (const z of [-.306, .312]) add(V(x, y, z), 0); add(MAST.clone(), .03); for (const [i, p, r] of SPH) add(p.clone().applyMatrix4(T[i]), r);
  const f = V(Math.cos(S.pose.yaw), 0, -Math.sin(S.pose.yaw)).multiplyScalar(S.drv[0] * (S.climb || 1)); B = { c, pts, p: c.clone().applyMatrix4(rover.matrixWorld), q: rover.quaternion.clone(), v: f, w: V(), t: 0, still: 0 }; { const { out, h, m } = EDG, a = Math.max(0, m), dh = Math.hypot(h, a) - h, w = 1.3 * Math.sqrt(2 * 9.81 * dh * MASS / (MASS * (h * h + a * a) + 7)) + .05; B.w = V(0, 1, 0).cross(out).multiplyScalar(w); B.v = B.w.clone().cross(V(0, h, 0).addScaledVector(out, -a)); }   // the bounce that carries it over
  S.drv = [0, 0]; say('Tipping over', 1);
}
function tumble(dt) {                                              // one rigid body with springy, rubbing contact points against the ground, the rocks and the lander
  const h = dt / 8, b = B; for (let n = 0; n < 8; n++) { const F = V(0, -9.81 * MASS, 0), M = V();
    const touch = (r, nn, d) => { const vel = b.w.clone().cross(r).add(b.v), vn = vel.dot(nn), fn = Math.max(0, 4e4 * Math.min(d, .05) - 700 * vn), t = vel.addScaledVector(nn, -vn), L = t.length(), f = nn.clone().multiplyScalar(fn); if (L > 1e-6) f.addScaledVector(t, -Math.min(.75 * fn, 500 * L) / L); F.add(f); M.add(r.clone().cross(f)); };
    for (const [l, rad] of b.pts) { const r = l.clone().applyQuaternion(b.q), x = r.x + b.p.x, y = r.y + b.p.y, z = r.z + b.p.z, g = terr(x, z); if (g + rad > y) { const nn = g > 0 ? V((terr(x - .01, z) - terr(x + .01, z)) / .02, 1, (terr(x, z - .01) - terr(x, z + .01)) / .02).normalize() : V(0, 1, 0); touch(r, nn, (g + rad - y) * nn.y); }
      const R = Math.hypot(x, z); if (R < APO + rad && y < 1.4) touch(r, V(x / R, 0, z / R), APO + rad - R); }
    b.v.addScaledVector(F, h / MASS); const qi = b.q.clone().invert(); M.applyQuaternion(qi); M.set(M.x / INERT.x, M.y / INERT.y, M.z / INERT.z).applyQuaternion(b.q); b.w.addScaledVector(M, h).multiplyScalar(1 - .5 * h); b.p.addScaledVector(b.v, h); const a = b.w.length(); if (a > 1e-9) b.q.premultiply(new THREE.Quaternion().setFromAxisAngle(b.w.clone().divideScalar(a), a * h)).normalize(); }
  rover.quaternion.copy(b.q); rover.position.copy(b.p).sub(b.c.clone().applyQuaternion(b.q)); rover.updateMatrixWorld(true); const e = new THREE.Euler().setFromQuaternion(b.q, 'YZX'); S.pose = { x: rover.position.x, z: rover.position.z, yaw: e.y }; S.att = [e.z, e.x];
  b.t += dt; b.still = b.v.length() < .06 && b.w.length() < .12 ? b.still + dt : 0; if (b.still < .5 && b.t < 8) return; const up = V(0, 1, 0).applyQuaternion(b.q).y; if (up > .6) { const o = SUS.u; SUS.u = [rover.position.y, e.z, e.x, o[3], o[4], o[5]]; syncRover(); if (!SUS.bad && bellyPen() < .03) { S.flip = 0; S.belly = bellyPen(); S.tipOk = true; anchor(); say('Back on its wheels. Lucky'); return; } }
  S.flip = 2; $('flip').style.display = '';
}
function upright() {                                               // a teammate walks out and puts it back on its wheels near where it fell
  if (S.flip != 2) return; const p = S.pose, q = S.q.slice(); SUS.u = [-K.ground, 0, 0, 0, 0, 0]; let ok = false; for (let d = 0; d < 4 && !ok; d += .15) for (let a = 0; a < 16 && !ok; a++) { S.pose = { x: p.x + d * Math.cos(a * .3927), z: p.z + d * Math.sin(a * .3927), yaw: p.yaw }; if (blocked(2)) continue; syncRover(); fkAll(); ok = !SUS.bad && !rough() && resolve() < .005; if (!ok) S.q = q.slice(); } S.edge = 0;
  if (!ok) { S.pose = { x: -3.3, z: .25, yaw: 0 }; S.q = toQ(POSES.rest); syncRover(); fkAll(); } S.v = [0, 0, 0, 0, 0, 0]; S.drv = [0, 0]; S.flip = S.belly = S.contactT = 0; S.climb = 1; S.t += 30; anchor(); $('flip').style.display = 'none'; say('Back on its wheels: 30 s penalty', 1);
}
function syncRover() { suspend(); rover.position.set(S.pose.x, SUS.u[0], S.pose.z); rover.quaternion.copy(bodyQ(SUS.u)); rover.updateMatrixWorld(true); }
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
  const h = S.held && S.held.free; if (h && !h.in) { const inv = T[5].clone().invert().multiply(W0.clone().invert()); for (const p of h.pts) o.push([5, p.clone().applyMatrix4(h.node.matrixWorld).applyMatrix4(inv), .003, 'load']); }
  return o;
}
const _i = new M4(), _p = V(), _c = V();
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
const pull = [];                                                   // constraint corrections for the arm this step
function followHeld(dt) {
  const h = S.held; if (!h) return; const Tw = rover.matrixWorld.clone().multiply(toolR), pad = V().setFromMatrixPosition(Tw);
  if (h.free) { const o = h.free; if (o.in) return slotted(o, Tw); o.node.matrixWorld.multiplyMatrices(Tw, h.rel); o.node.matrix.copy(o.node.matrixWorld); if (o.name == 'key' || o.name == 'hose') tryEnter(o); return; }
  const a = h.ax, want = pad.clone().sub(h.off.clone().applyMatrix4(new M4().extractRotation(Tw))), cur = h.local.clone().applyMatrix4(h.g.node.matrixWorld);
  if (h.twist) { const d = a.wdir(), up = V(0, 1, 0).transformDirection(Tw), pj = v => v.clone().addScaledVector(d, -v.dot(d)).normalize(), u0 = pj(h.up), u1 = pj(up); a.set(a.x + Math.atan2(u0.clone().cross(u1).dot(d), u0.dot(u1))); h.up = up; }
  else if (!(a.locked && a.locked())) { if (a.kind == 'slide') a.set(a.x + want.clone().sub(cur).dot(a.wdir())); else { const d = a.wdir(), p = a.wpiv(), pj = v => { const r = v.clone().sub(p); return r.addScaledVector(d, -r.dot(d)); }, r0 = pj(cur), r1 = pj(want); a.set(a.x + Math.atan2(r0.clone().cross(r1).dot(d), r0.dot(r1))); } }
  const now = h.local.clone().applyMatrix4(h.g.node.matrixWorld), e = now.sub(want), L = e.length(); if (L > .05) return letGo('Slipped off the ' + (a == door ? 'door' : h.g.title.toLowerCase())); if (L > .0005) { pull.push(e); if (L > .004) { S.contactT = .1; S.contact = Math.max(S.contact, L); } }
}
// key and hose slide along an axis once they start to enter
const HOLES = { key: LOCKS.map(([x, y], i) => ({ f: FC, p: V(x, y, .012), id: i, depth: .024, lat: .004, tilt: 9, roll: true })), hose: [{ f: FC, p: V(...PORT, .05), id: 0, depth: .035, lat: .03, tilt: 35 }] };
const holeM = h => h.f.matrixWorld.clone().multiply(new M4().makeRotationY(Math.PI)).premultiply(new M4()).setPosition(h.p.clone().applyMatrix4(h.f.matrixWorld));   // z into the lander
function tryEnter(o) {
  if (o.cool > 0) return; const nose = o.name == 'key' ? .026 : .045;
  for (const h of HOLES[o.name]) { const H = holeM(h), rel = H.clone().invert().multiply(o.node.matrixWorld), tip = V(0, 0, nose).applyMatrix4(rel), z = V(0, 0, 1).transformDirection(rel), y = V(0, 1, 0).transformDirection(rel); if (tip.z < -.003 || tip.z > .02) { o.hint = tip.z < 0 && tip.z > -.06 ? Math.hypot(tip.x, tip.y) : null; continue; }
    if (Math.hypot(tip.x, tip.y) < h.lat && z.z > Math.cos(h.tilt * D2R) && (!h.roll || Math.abs(y.x) < .26)) { o.in = h; o.d = Math.max(0, tip.z); o.tw = 0; o.up = null; if (o.name == 'hose') { poseIn(o); S.held.rel = rover.matrixWorld.clone().multiply(toolR).invert().multiply(o.node.matrixWorld); } say(o.title + ' started: push in'); return; }
    // blunt hit on the face or port rim
    if (Math.hypot(tip.x, tip.y) < .035) { pull.push(V(0, 0, 1).transformDirection(H).multiplyScalar(-Math.max(0, tip.z))); S.contactT = .1; } }
}
function slotted(o, Tw) {
  const h = o.in, H = holeM(h), nose = o.name == 'key' ? .026 : .045, wantM = Tw.clone().multiply(S.held.rel), rel = H.clone().invert().multiply(wantM), tip = V(0, 0, nose).applyMatrix4(rel);
  const turned = Math.abs(o.tw) > .12, y = V(0, 1, 0).transformDirection(rel); if (o.name == 'key') { const a = Math.atan2(-y.x, y.y); if (o.up !== null && o.d > h.depth - .003) o.tw = clamp(o.tw + Math.atan2(Math.sin(a - o.up), Math.cos(a - o.up)), 0, Math.PI / 2); o.up = a; }
  if (o.name == 'hose' && o.d > h.depth / 2) { o.d = Math.min(h.depth, o.d + .0006); poseIn(o); S.held.rel = Tw.clone().invert().multiply(o.node.matrixWorld); }   // quick-connect: past halfway it clicks home
  else if (!turned) o.d = clamp(tip.z, -.004, h.depth); if (o.d <= -.0035) { o.in = null; o.cool = .3; o.seat = null; say(o.title + ' is out'); return; }
  poseIn(o); const err = V(0, 0, nose).applyMatrix4(o.node.matrixWorld).sub(V(0, 0, nose).applyMatrix4(wantM)); if (err.length() > .04) { S.held = null; o.held = false; say('Lost grip on the ' + o.title.toLowerCase(), 1); return; } if (err.length() > .0005) { pull.push(err); if (err.length() > .003) S.contactT = .1; }
  if (o.name == 'hose' && o.d >= h.depth - .001) { o.seat = { lockIn: true }; S.done.hose || say('Hose connected'); S.done.hose = 1; } if (o.name == 'key' && h.id == 1 && o.tw > 80 * D2R) { S.done.key || say('Second lock turned'); S.done.key = 1; }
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
  this.shove = 0; if (x < this.x) { let lim = this.min, who; for (const o of Object.values(OBJ)) { const s = o.seat; if (o.held || !(o.ride || s && s.par == drawN && s.y > .02)) continue; const m = o.ride || seatM(s); o.edges ??= EDGES(o); for (const e of o.edges) { const p = e.clone().applyMatrix4(m); if ((p.y > RY1 - .002 || Math.abs(p.x) > .199) && -p.z > lim) { lim = -p.z; who = o; } } }
    if (lim > x && who) { lim = Math.min(lim, this.x); this.shove = Math.min(lim - x, .0004); S.contactT = .1; if (who.ride && !this.jam) say(who.title + ' is jammed. Pull the drawer out and reseat it', 1); if (who.ride) this.jam = 60; x = Math.max(x, lim); } }
  return Axis.prototype.set.call(this, x);
};
function settle(o) {                                               // after letting go: into a socket, or fall
  const tryS = (name, par, at, lat, deep) => { const r = new M4().copy(par.matrixWorld).invert().multiply(o.node.matrixWorld), p = V().setFromMatrixPosition(r).sub(at), up = V(0, 1, 0).transformDirection(r), x = V(1, 0, 0).transformDirection(r); if (Math.abs(p.x) < lat && Math.abs(p.z) < lat && p.y > -.02 && p.y < deep && up.y > .97 && (name != 'cache' || Math.abs(x.x) > .96)) { const f = name == 'cache' && x.x < 0; if (name == 'cache') lodge(o); else o.seat = { par, at, y: Math.max(0, p.y), flip: f }; return true; } return false; };
  if (o.name == 'cache' && tryS('cache', drawN, V(0, .45 + CH / 2, SLZ), CL + .006, .11)) return; if (o.name == 'tube') { if (tryS('tube', OBJ.cache.node, V(.075, .035, .035), .0075, .14)) return; if (tryS('tube', scene, V(RACK.x, RACK.y + .062, RACK.z), .01, .1)) return; }
  o.seat = null; o.vy = 0; S.fell = o;
}
const TOPS = () => COL.filter(c => !c.self && !(c.mover && c.mover != drawer));
function drop(o, dt) {
  if (o.held || o.in) { o.ride = null; if (o.in && !o.held) poseIn(o); return; }
  if (o.ride) { o.node.matrixWorld.multiplyMatrices(drawN.matrixWorld, o.ride); o.node.matrix.copy(o.node.matrixWorld); return; }   // lying in the drawer: goes where it goes
  if (o.seat) { const s = o.seat; if (s.k === undefined) s.y = Math.max(0, s.y - .5 * dt); else wiggle(s, dt); if (s.par != scene || s.y > 0 || !s.init) { s.init = 1; const m = rigid(s.par, seatM(s)); o.node.matrixWorld.copy(m); o.node.matrix.copy(m); } return; }
  const p = V().setFromMatrixPosition(o.node.matrixWorld), e = o.node.matrixWorld.elements, hh = halfOf(o), ext = Math.abs(e[1]) * hh.x + Math.abs(e[5]) * hh.y + Math.abs(e[9]) * hh.z; let top = terr(p.x, p.z), on = null;
  const D = p.clone().applyMatrix4(_i.copy(drawN.matrixWorld).invert()), foot = []; if (o.name == 'cache' && Math.abs(D.x) < .191 && D.z > -.34 && D.z < .012) for (let i = -8; i <= 8; i++) for (let j = -5; j <= 5; j++) foot.push(V(i / 8 * hh.x, 0, j / 5 * hh.z).applyMatrix4(o.node.matrixWorld));   // over the drawer its whole footprint counts, so it can't sink through the slot walls
  for (const c of TOPS()) { const l = p.clone().applyMatrix4(_i.copy(c.node.matrixWorld).invert()).sub(c.c), y = c.c.clone().applyMatrix4(c.node.matrixWorld).y + c.h.y; const mine = c.mover == drawer, over = mine && foot.length ? foot.some(f => { const q = f.clone().applyMatrix4(_i).sub(c.c); return Math.abs(q.x) < c.h.x && Math.abs(q.z) < c.h.z; }) : Math.abs(l.x) < c.h.x && Math.abs(l.z) < c.h.z; if (over && y < p.y - ext + (mine && foot.length ? .09 : .02) && y > top) { top = y; on = mine; } }
  const bot = p.y - ext; if (bot > top + .0005) { o.vy += 9.81 * dt; const dy = Math.min(o.vy * dt, bot - top); e[13] -= dy; if (bot - dy <= top + .0006) { if (o.vy > .8) say(o.title + (top < .2 ? ' fell on the ground' : ' dropped'), 1); o.vy = 0; } } else { o.vy = 0; if (on) { if (o.name == 'cache' && lodge(o)) return; if (bot < top - .0005) e[13] += Math.min(top - bot, .4 * dt); else o.ride = new M4().copy(drawN.matrixWorld).invert().multiply(o.node.matrixWorld); } } o.node.matrix.copy(o.node.matrixWorld);
}

// ---------- keyboard on the lander ----------
function keyboard() {
  const inv = FB.matrixWorld.clone().invert(), m = rover.matrixWorld.clone().multiply(T[5]), g = gap(S.open), back = .055 * (1 - Math.cos(S.open)), feet = g < .012 ? [0] : [-1, 1]; let any = false; const jaw = V(0, .0684, .99766).transformDirection(m).transformDirection(inv), th = V(0, .99766, -.0684).transformDirection(m).transformDirection(inv), pr = new Set();
  for (const s of feet) { const c = V(TIPX - back, CY, CZ).add(V(0, .0684, .99766).multiplyScalar(s * (g / 2 + .005))).applyMatrix4(m).applyMatrix4(inv); if (c.z > KBZ + .003 || c.z < KBZ - .03 || Math.abs(c.x) > .19 || Math.abs(c.y - KBY) > .08) continue; any = true;
    const hw = s ? .003 : .0075 + g / 2, ht = .0065, ex = Math.abs(jaw.x) * hw + Math.abs(th.x) * ht, ey = Math.abs(jaw.y) * hw + Math.abs(th.y) * ht; for (const k of keys) if (Math.abs(k.x - c.x) < k.w / 2 - .003 + ex && Math.abs(k.y - c.y) < .0065 + ey) pr.add(k); }
  for (const k of keys) { const d = pr.has(k); if (d && !k.down) { if (k.ch == 'BKSP') S.typed = S.typed.slice(0, -1); else if (k.ch.length == 1 && /[A-Z0-9 ;',./[\]\\\-=`]/.test(k.ch) && k.ch != 'F' || k.ch == 'F' && k.y < KBY + .04) S.typed = (S.typed + k.ch).slice(-14); drawScreen(); } if (d != k.down) { k.down = d; k.o.position.z = KBZ + (d ? -.002 : .001); } }
  if (any && !S.auto && !S.kbTouch) { S.penal++; say('Manual contact with the keyboard is penalized (URC Q&A)', 1); } S.kbTouch = any;
  if (S.auto && S.typed == S.goal) S.done.type = 1;
}
function drawScreen() { const x = scr.getContext('2d'); x.fillStyle = '#d9dad4'; x.fillRect(0, 0, 400, 300); x.fillStyle = '#1b1b1b'; x.font = '26px monospace'; x.fillText('LAUNCH KEY:', 24, 60); x.font = 'bold 52px monospace'; x.fillText(S.typed || '_', 24, 150, 352); x.font = '22px monospace'; x.fillText('goal ' + S.goal, 24, 260); scrT.needsUpdate = true; }

// ---------- autonomous typing ----------
function autoType() {
  if (S.auto) return stopAuto('Autonomous typing stopped'); if (door.x < 80 * D2R) return say('Open the panel door first', 1); if (S.held) return say('Let go of what you are holding first', 1); S.typed = ''; drawScreen(); const r = () => (Math.random() * 2 - 1), n = Math.hypot(r(), r()) || 1;
  const a = Math.random() * 6.283, off = [Math.cos(a) * S.aim / 1000, Math.sin(a) * S.aim / 1000], w = []; let pt = (x, y, z) => V(x + off[0], y + off[1], z); w.push([pt(0, .60, .12), .2]); w.push([pt(0, KBY, -.02), .12]);
  for (const ch of S.goal) { const k = keys.find(k => k.ch == ch && (ch != 'F' || k.y < KBY + .04)); w.push([pt(k.x, k.y, KBZ + .022), .14], [pt(k.x, k.y, KBZ - .001), .07], [pt(k.x, k.y, KBZ + .022), .14]); } w.push([pt(0, KBY, -.02), .12], [pt(0, .60, .14), .2]);
  S.auto = { w, i: 0, t: 0, stuck: 0 }; anchor(); hud(); say('AUTONOMOUS: hands off. Aim error this run ' + S.aim.toFixed(1) + ' mm');
}
function stopAuto(m) { S.auto = null; anchor(); if (m) say(m, 1); }
function autoStep(dt) {
  const A = S.auto; S.closeCmd = 1; if (S.open > .02) { S.tgt = toolR.clone(); return; } if (A.i >= A.w.length) { const ok = S.typed == S.goal; stopAuto(); return say(ok ? 'Launch key typed: ' + S.typed : 'Typed "' + S.typed + '", wanted "' + S.goal + '". Try again (no penalty)', !ok); }
  const inv = rover.matrixWorld.clone().invert(), R = new M4().makeBasis(V(0, 0, -1), V(0, 1, 0), V(1, 0, 0)).premultiply(new M4().extractRotation(FB.matrixWorld)).premultiply(new M4().extractRotation(inv)), goal = A.w[A.i][0].clone().applyMatrix4(FB.matrixWorld).applyMatrix4(inv).addScaledVector(V(1, 0, 0).transformDirection(R), -(TIPX - PADX));
  const p = V().setFromMatrixPosition(S.tgt), d = goal.clone().sub(p), L = d.length(), st = A.w[A.i][1] * dt; p.addScaledVector(d, Math.min(1, st / Math.max(L, 1e-9))); const q = new THREE.Quaternion().setFromRotationMatrix(S.tgt), q1 = new THREE.Quaternion().setFromRotationMatrix(R), an = q.angleTo(q1); q.rotateTowards(q1, .8 * dt).normalize(); S.tgt.makeRotationFromQuaternion(q).setPosition(p);
  const e = V().setFromMatrixPosition(toolR).distanceTo(goal); if (L < .0005 && an < .01) { A.t += dt; if (e < .0012 && A.t > .04) { A.i++; A.t = 0; } else if (A.t > 1.5) { if (A.i % 3 == 0 && A.i > 1 && e < .008) { A.i++; A.t = 0; } else stopAuto('Can\'t reach the keyboard from here (' + (e * 1000).toFixed(0) + ' mm short). Move or square up the rover'); } }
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
  if (c == 'KeyC') { CAM.main = S.hard ? CAM.main % 4 + 1 : (CAM.main + 1) % 5; hud(); } if (c == 'KeyT') autoType(); if (c == 'KeyH') { $('help').classList.toggle('off'); buttons(); } if (c == 'Backspace') reset();
  if (c == 'KeyV') goTo('ready'); if (c == 'KeyB') goTo('ground');
}
function goTo(n) { S.unf = 1; if (S.auto) stopAuto(); S.goto = toQ(POSES[n]); say(n == 'ground' ? 'Reaching down to the ground' : 'Moving to the ready pose'); }
addEventListener('keydown', e => { if (e.target.id == 'name' || e.ctrlKey || e.metaKey || e.altKey) return; const c = BIND[e.code]; if (!c) return; e.preventDefault(); if (e.repeat) return; if (e.code == 'Escape' || e.code == 'Enter' && !S.flip) { if (e.code == 'Enter') $('help').classList.add('off'); else press(c); start(); return; } start(); $('help').classList.add('off'); queue.push([performance.now(), 1, c]); });
addEventListener('keyup', e => { if (BIND[e.code]) queue.push([performance.now(), 0, BIND[e.code]]); }); addEventListener('blur', () => { for (const c of cmd) queue.push([performance.now(), 0, c]); });
const start = () => { S.running = true; };
const ax = (a, b) => (cmd.has(a) ? 1 : 0) - (cmd.has(b) ? 1 : 0);

// ---------- step ----------
function step(dt) {
  if (S.running) { S.t += dt; S.camT[CAM.main] += dt; } S.slow = cmd.has('ShiftLeft') || cmd.has('ShiftRight'); const k = (S.slow ? .2 : 1) * S.speed; S.contactT -= dt; if (S.contactT <= 0) S.contact = 0; pull.length = 0;
  if (S.flip) { if (S.flip == 1) tumble(dt); fkAll(); S.tgt = toolR.clone(); S.cand = S.lock = null; for (const n of ['cache', 'tube', 'hose', 'key']) drop(OBJ[n], dt); return; }
  const FWD = ax('KeyW', 'KeyS'), LEFT = ax('KeyA', 'KeyD'), UP = ax('KeyR', 'KeyF'), ROLL = ax('KeyE', 'KeyQ'), PIT = ax('KeyI', 'KeyK'), YAW = ax('KeyJ', 'KeyL'), any = FWD || LEFT || UP || ROLL || PIT || YAW;
  if (any && S.auto) stopAuto('Autonomous typing stopped by the operator'); if (any) S.goto = null;
  // drive
  if (S.push > 0) S.push -= dt; const dv = S.auto ? 0 : ax('ArrowUp', 'ArrowDown') * (S.push > 0 ? .5 : .72) * k, dw = S.auto ? 0 : ax('ArrowLeft', 'ArrowRight') * .84 * k; S.drv[0] += clamp(dv - S.drv[0], -1.8 * dt, 1.8 * dt); S.drv[1] += clamp(dw - S.drv[1], -3 * dt, 3 * dt);
  if (Math.abs(S.drv[0]) > 1e-4 || Math.abs(S.drv[1]) > 1e-4) { const o = { ...S.pose }, u0 = SUS.u.slice(), q0 = S.q.slice(), y0 = SUS.y.slice(), sl = S.climb || 1; let f = 1; const go = () => { const yaw = o.yaw + S.drv[1] * dt * sl * f; S.pose = { yaw, x: o.x + Math.cos(yaw) * S.drv[0] * dt * sl * f, z: o.z - Math.sin(yaw) * S.drv[0] * dt * sl * f }; }, back = () => { S.pose = { ...o }; S.drv = [0, 0]; }; go(); if (blocked(0, 1) || !pushStands(o)) { back(); S.contactT = .2; if (S.edge) { S.edge = 0; say('Edge of the map', 1); } } syncRover();
    for (let n = 0; ; n++) { const up = Math.max(...SUS.y.map((y, i) => Math.abs(y - y0[i]))), lim = .9 * dt; if (!SUS.bad && up <= lim) break; if (n == 8) { back(); SUS.u = u0; syncRover(); say('Too steep for the suspension. Try another angle', 1); break; } f *= SUS.bad ? .4 : Math.max(.1, .85 * lim / up); SUS.u = u0; go(); syncRover(); }   // wheels climb and drop at a limited speed
    { const b = bellyPen(); if (b > .008 && b > (S.belly || 0) + 1e-6) { back(); SUS.u = u0; syncRover(); S.contactT = .2; say('Beached. Back off and go around', 1); } else S.belly = b; }
    if (S.pose.x != o.x || S.pose.yaw != o.yaw || S.pose.z != o.z) if (resolve() > .012) { back(); S.q = q0; SUS.u = u0; syncRover(); fkAll(); }
    let st = 0; WH.forEach((w, i) => { const d = (S.drv[0] + S.drv[1] * w.c.z) * dt * sl * f, dy = SUS.y[i] - y0[i]; if (Math.abs(d) > 1e-6) { S.spin[i] -= Math.sign(d) * Math.min(Math.hypot(d, dy), 4 * Math.abs(d)) / K.wheelR; st = Math.max(st, Math.abs(dy / d)); } }); S.climb = sl + (1 / (1 + 1.3 * Math.min(st, 4)) - sl) * Math.min(1, dt * 14); }
  if (rough()) { const m = margin(); if (m > .02) S.tipOk = false; if (m < .15 * Math.min(1, Math.abs(S.drv[0]) / .6) && !S.tipOk) { tip(); return; } }
  // desired joint speeds
  let want = [0, 0, 0, 0, 0, 0]; if (S.auto) autoStep(dt);
  const q5 = S.q[5], dr = clamp(ROLL * 40 * D2R * k * dt, LIM[5][0] - q5, LIM[5][1] - q5); S.rollEnd = ROLL && Math.abs(dr) < 1e-6; if (dr) { S.q[5] += dr; fkAll(); }   // roll turns the claw joint alone and stops at its limit
  if (S.goto) { let far = 0; const e = S.goto.map((g, i) => g - S.q[i]), tmax = Math.max(...e.map((x, i) => Math.abs(x) / VMAX[i])); e.forEach((x, i) => { want[i] = tmax > .25 ? x / tmax : x * 4; far = Math.max(far, Math.abs(x) / VMAX[i]); }); if (far < .01) { S.goto = null; anchor(); say('In position'); } S.tgt = toolR.clone(); }
  else {
    if (any) { const vl = .16 * k, vr = 40 * D2R * k, R = new M4().extractRotation(S.tgt), t = V(FWD, UP, -LEFT).multiplyScalar(vl * dt), w = V(0, YAW, PIT).multiplyScalar(vr * dt); w.x = dr; const p = V().setFromMatrixPosition(S.tgt).add(t); const a = w.length(); if (a) { const u = w.clone().divideScalar(a), L = V().addScaledVector(V(1, 0, 0).applyMatrix4(R), w.x / a).addScaledVector(V(0, 1, 0), w.y / a).addScaledVector(sideAxis(R), w.z / a).normalize(); R.premultiply(new M4().makeRotationAxis(L, a)); } S.tgt.copy(R).setPosition(p); }
    // the target can't run away from the claw
    const p = V().setFromMatrixPosition(toolR), t = V().setFromMatrixPosition(S.tgt), e = t.clone().sub(p); if (e.length() > .014) { e.setLength(.014); t.copy(p).add(e); } const q0 = new THREE.Quaternion().setFromRotationMatrix(toolR), q1 = new THREE.Quaternion().setFromRotationMatrix(S.tgt).normalize(); q0.normalize(); const an = q0.angleTo(q1); S.sing = an; if (an > 12 * D2R) { const q = q0.clone().rotateTowards(q1, 12 * D2R); q1.copy(q); } S.tgt.makeRotationFromQuaternion(q1.normalize()).setPosition(t);   // normalize, or rounding builds up over minutes
    const dq = q1.clone().multiply(q0.invert()); if (dq.w < 0) dq.set(-dq.x, -dq.y, -dq.z, -dq.w); const s = Math.hypot(dq.x, dq.y, dq.z), rv = V(dq.x, dq.y, dq.z).multiplyScalar(s > 1e-9 ? 2 * Math.atan2(s, dq.w) / s : 2), J = jac(T, p), rw = .3, rows = [0, 1, 2, 3, 4, 5].map(r => J.map(c => r < 3 ? c[0].getComponent(r) : c[1].getComponent(r - 3) * rw)), E = [e.x, e.y, e.z, rv.x * rw, rv.y * rw, rv.z * rw];
    const wj = [1, 1, 1, 1, 1, 1].map((w, i) => 1); let d = dls(rows, E, wj, .012); for (let r = 0; r < 2; r++) { const bad = d.map((x, i) => (S.q[i] <= LIM[i][0] + 1e-4 && x < 0) || (S.q[i] >= LIM[i][1] - 1e-4 && x > 0)); if (!bad.some(Boolean)) break; bad.forEach((b, i) => { if (b) wj[i] = 1e-9; }); d = dls(rows, E, wj, .012); }
    want = d.map(x => x * 14); const m = Math.max(1, ...want.map((x, i) => Math.abs(x) / VMAX[i])); want = want.map(x => x / m);
  }
  const q0 = S.q.slice(); for (let i = 0; i < 6; i++) { const a = (S.goto ? 1 : 4) * AMAX[i] * dt; S.v[i] += clamp(want[i] - S.v[i], -a, a); S.q[i] = clamp(S.q[i] + S.v[i] * dt, ...LIM[i]); if (S.q[i] == LIM[i][0] || S.q[i] == LIM[i][1]) S.v[i] = 0; } fkAll();
  followHeld(dt); for (const e of pull) { const pr = V().setFromMatrixPosition(toolR), Wi = rover.matrixWorld.clone().invert(), l = e.clone().transformDirection(Wi).multiplyScalar(e.length() * .5), J = jac(T, pr), dq = dls([0, 1, 2].map(r => J.map(c => c[0].getComponent(r))), [l.x, l.y, l.z], [1, 1, 1, .5, 1, .3], .03); for (let i = 0; i < 6; i++) S.q[i] = clamp(S.q[i] + dq[i], ...LIM[i]); } if (pull.length) { fkAll(); }
  if (resolve() > .02) { S.q = q0; if (dr) { S.q[5] = q5; fkAll(); anchor(); } S.v = [0, 0, 0, 0, 0, 0]; fkAll(); S.stuck = 1; } else S.stuck = 0; if (S.goto && S.contactT > .05) { S.goStuck = (S.goStuck || 0) + dt; if (S.goStuck > 1.2) { S.goto = null; S.goStuck = 0; anchor(); say('Something is in the way of that pose', 1); } } else S.goStuck = 0;
  if (S.held && S.held.free && !S.held.free.in) { const o = S.held.free; o.node.matrixWorld.multiplyMatrices(rover.matrixWorld.clone().multiply(toolR), S.held.rel); o.node.matrix.copy(o.node.matrixWorld); }
  // claw
  const cl = cmd.has('Space') || S.closeCmd, op = cmd.has('KeyX'); S.closeCmd = 0; const gv = .75 * (S.slow ? .4 : 1) * dt; S.closing = cl; S.moving = any || Math.abs(S.drv[0]) + Math.abs(S.drv[1]) > .01; S.cand = S.held || S.lock ? null : candidate(); const had = S.lock; keepLock(cl, op); if (had) S.cand = S.held ? null : S.lock || candidate();
  if (op) { if (S.held) letGo(); S.open = Math.min(phiMax, S.open + gv); } else if (cl && !S.held) { const c = S.cand; S.open = Math.max(0, S.open - gv); if (c && gap(S.open) <= c.g.w) { S.open = Math.asin(c.g.w / .11); grab(c); } }
  // springs, switches, objects
  if (drawer.jam > 0) drawer.jam--; for (const a of AXES) { if (a.touched > 0) a.touched--; if (a.toggle && !a.touched) { const g = a.x < 0; if (g != a.on) { a.on = g; a.lamp.material = g ? MAT.green : MAT.dark; } const t = a.on ? a.min : a.max; if (a.x != t) a.set(a.x + clamp(t - a.x, -6 * dt, 6 * dt)); } if (a.spring != null && !a.touched && a.x > a.spring) a.set(Math.max(a.spring, a.x - .05 * dt)); }
  if (button.x > .006 && !button.was) { button.was = true; S.done.button || say('Launch button pressed'); S.done.button = 1; } if (button.x < .002) button.was = false;
  if (!door.locked() && door.x < 9 * D2R && !door.popped && !(S.held && S.held.ax == latch)) { door.set(door.x + .5 * dt); if (door.x >= 9 * D2R) { door.popped = true; door.min = 9 * D2R; } }
  { const held = S.held && S.held.ax == door; if (door.hit || held) door.v += (clamp((door.x - door.px) / dt, -1.6, 1.6) - door.v) * .25; else if (Math.abs(door.v) > .01 && door.popped) { door.set(door.x + door.v * dt); door.v = door.x <= door.min || door.x >= door.max ? -.2 * door.v : door.v * Math.exp(-1.8 * dt); } else door.v = 0; door.hit = 0; door.px = door.x; }   // it coasts after a shove
  if (S.held && S.held.ax == latch && latch.x > 85 * D2R) { S.held = null; say('Latch open. Hook the door edge, or grab the latch again and pull'); S.cool = 1; }
  for (const n of ['cache', 'tube', 'hose', 'key']) { const o = OBJ[n]; if (o.cool > 0) o.cool -= dt; drop(o, dt); } keyboard();
  // tasks
  const D = S.done; if (door.x > 80 * D2R) D.door = 1; if (valve.x > 82 * D2R) D.valve = 1; if (SW.every(a => a.on)) D.sw = 1; if (knob.x > 85 * D2R) D.knob = 1; if (OBJ.tube.seat && OBJ.tube.seat.par == OBJ.cache.node) D.tube = 1; if (OBJ.cache.seat && OBJ.cache.seat.par == drawN && OBJ.cache.seat.y < .002 && drawer.x < .006) D.cache = 1;
}
const sideAxis = R => { const f = V(1, 0, 0).applyMatrix4(R), s = f.clone().cross(V(0, 1, 0)); return s.length() > .25 ? s.normalize() : V(0, 0, 1).applyMatrix4(R); };
const outline = o => { const c = Math.cos(o.yaw), s = Math.sin(o.yaw), w = (x, z) => [o.x + c * x + s * z, o.z - s * x + c * z], pts = []; for (let i = 0; i <= 8; i++) { const z = -.53 + i * .1325; pts.push(w(.13, z * .6), w(-.7, z)); } for (const sd of [-1, 1]) for (const x of [.74, .66, .55, .44, .3, .1, -.1, -.4, -.7]) for (const z of [.43, .53]) pts.push(w(x, sd * z)); return pts; };
const onStand = (g, x, z, m = 0) => { const l = V(x, 0, z).applyMatrix4(_i.copy(g.matrixWorld).invert()); return Math.abs(l.x) < g.hx + m && Math.abs(l.z) < g.hz + m; }, inLander = (x, z, m) => faces.every((_, i) => x * Math.cos(i * 60 * D2R) + z * Math.sin(i * 60 * D2R) < APO + m);
for (const [g, hx, hz] of [[ST1, .17, .31], [ST2, .11, .11]]) Object.assign(g, { hx, hz, home: g.position.clone() });
function pushStands(o) {                                           // the rover shoves a table along with whatever stands on it; false if the table has nowhere to go
  const P = outline(S.pose), P0 = outline(o); for (const g of [ST1, ST2]) { if (Math.hypot(S.pose.x - g.position.x, S.pose.z - g.position.z) > 1.4) continue; const at0 = g.position.clone();
    for (let n = 0; n < 8; n++) { let d = null, L = 0; P.forEach(([x, z], i) => { if (!onStand(g, x, z)) return; const dx = x - P0[i][0], dz = z - P0[i][1], l = Math.hypot(dx, dz); if (l > L) { L = l; d = [dx, dz]; } }); if (!d) break; if (n == 7) { g.position.copy(at0); g.updateMatrixWorld(true); return false; } g.position.x += d[0] * 1.05; g.position.z += d[1] * 1.05; g.updateMatrixWorld(true); }
    const dx = g.position.x - at0.x, dz = g.position.z - at0.z; if (!dx && !dz) continue; let bad = LEGS.some(([a, b]) => [0, .25, .5, .75, 1].some(f => onStand(g, a.x + (b.x - a.x) * f, a.z + (b.z - a.z) * f, .04))) || onStand(g, TANK.x, TANK.z, .2);
    for (const u of [-1, -.5, 0, .5, 1]) for (const v of [-1, -.5, 0, .5, 1]) { const q = V(u * g.hx, 0, v * g.hz).applyMatrix4(g.matrixWorld), r = g == ST1 ? ST2 : ST1; if (inLander(q.x, q.z, .02) || onStand(r, q.x, q.z, .01) || Math.hypot(q.x, q.z) > EDGE || ROCKS.some(k => k.solid && Math.hypot(q.x - k.x, q.z - k.z) < k.m)) bad = true; }
    if (bad) { g.position.copy(at0); g.updateMatrixWorld(true); return false; } S.push = .15;
    for (const k of Object.values(OBJ)) { const e = k.node.matrixWorld.elements; if (k.held || k.in || e[13] < .3 || k.seat && k.seat.par != scene) continue; const l = V(e[12], 0, e[14]).sub(at0).applyAxisAngle(V(0, 1, 0), -g.rotation.y); if (Math.abs(l.x) > g.hx + .02 || Math.abs(l.z) > g.hz + .02) continue; e[12] += dx; e[14] += dz; k.node.matrix.copy(k.node.matrixWorld); if (k.seat) { k.seat.at.x += dx; k.seat.at.z += dz; } }
    if (g == ST1) { RACK.x += dx; RACK.z += dz; } } return true;
}
function blocked(avoid, driving) {                                // driving: tables get pushed and the low part of the lander legs is a ramp.                                         // avoid: treat boulders as walls (1: route planning, also stays near the lander)
  const pts = outline(S.pose);
  for (const [x, z] of pts) { if (Math.hypot(x, z) > (avoid == 1 ? 5.7 : EDGE + .6)) { S.edge = 1; return true; } if (avoid && ROCKS.some(o => o.solid && Math.hypot(x - o.x, z - o.z) < o.m + .02)) return true; if ([180, 120, 240, 60, 0, 300].every(a => x * Math.cos(a * D2R) + z * Math.sin(a * D2R) < APO + .01)) return true; for (const [a, b] of LEGS) if (segNear(a, driving ? a.clone().multiplyScalar(1.1) : b, V(x, 0, z)).distanceTo(V(x, 0, z)) < .06) return true; if (!driving && (onStand(ST1, x, z) || onStand(ST2, x, z))) return true; } return false;
}
function loads() {                                                 // static torque about J1 and J2 from the CAD masses plus what the claw holds
  const m = K.links.slice(2).map((l, i) => [l.m, V(...l.c).applyMatrix4(T[i + 1])]); if (S.held && S.held.free) m.push([S.held.free.mass, V().setFromMatrixPosition(toolR)]);
  const dn = V(0, -9.81, 0).applyQuaternion(rover.quaternion.clone().invert()), f = (i, l) => { const p = JP[i].clone().applyMatrix4(T[i + 1]), a = JA[i].clone().transformDirection(T[i + 1]); return Math.abs(l.reduce((s, [k, c]) => s + c.clone().sub(p).cross(dn.clone().multiplyScalar(k)).dot(a), 0)); }; return [f(0, m), f(1, m.slice(1))];
}

// ---------- cameras ----------
const CAM = { main: 0, names: ['Orbit view', 'Mast camera', 'Claw camera', 'Arm camera', 'Low chassis camera'], th: 2.35, ph: 1.1, r: 2.6, c: V(-1, .5, 0) }; const cams = [48, 60, 78, 60, 92].map(f => new THREE.PerspectiveCamera(f, 1, .015, 60));
const MASTAT = V(1.15, .2, .05), MAST = V(-.40, .86, .235), CLAWC = V(-.165, .095, 0), ARMC = V(.80, .47, CZ), LOWC = V(.20, -.10, 0);   // rover frame, claw frame, forearm-fork frame, rover frame
{ const house = (par, p, d, m) => { const g = new THREE.Group(); g.position.copy(p); g.quaternion.setFromUnitVectors(V(1, 0, 0), d.clone().normalize()); par.add(g); for (const [c, z, x] of [[MAT.dark, [.04, .034, .05], -.032], [MAT.gold, [.004, .036, .052], -.03]]) mesh(new THREE.BoxGeometry(...z), c, g, [x, 0, 0]); cyl(g, MAT.black, .011, .012, [-.009, 0, 0], 'x'); return g; };
  cyl(G.rover, MAT.alu, .011, .69, [MAST.x - .03, .16 + .335, MAST.z]); house(G.rover, MAST, MASTAT.clone().sub(MAST));   // fixed, aimed at the work area
  house(G.rover, LOWC, V(1, -.18, 0)); mesh(new THREE.BoxGeometry(.05, .008, .03), MAT.alu, G.rover, [LOWC.x - .06, LOWC.y - .018, 0]);
  const cg = new THREE.Group(); cg.applyMatrix4(TOOL0); G.claw.add(cg); house(cg, CLAWC, V(.185, -.099, 0)); mesh(new THREE.BoxGeometry(.012, .06, .016), MAT.alu, cg, [CLAWC.x - .035, CLAWC.y - .045, 0]); house(G.fork, ARMC, V(.56, -.17, 0)); mesh(new THREE.BoxGeometry(.012, .12, .016), MAT.alu, G.fork, [ARMC.x - .035, ARMC.y - .07, CZ]); }
function aim() {
  const W0 = rover.matrixWorld, tip = V().setFromMatrixPosition(toolR).applyMatrix4(W0), tc = tip.clone().lerp(V(.2, .1, 0).applyMatrix4(W0), .35); CAM.c.lerp(tc, .12); const c = cams[0]; c.position.set(CAM.c.x + CAM.r * Math.sin(CAM.ph) * Math.cos(CAM.th), Math.max(.06, CAM.c.y + CAM.r * Math.cos(CAM.ph)), CAM.c.z + CAM.r * Math.sin(CAM.ph) * Math.sin(CAM.th)); c.lookAt(CAM.c);
  const Tw = W0.clone().multiply(toolR), Fw = W0.clone().multiply(T[2]), look = (c, p, t, up) => { c.position.copy(p); c.up.copy(up); c.lookAt(t); }, ry = V(0, 1, 0).transformDirection(W0);
  look(cams[2], CLAWC.clone().applyMatrix4(Tw), V(.02, -.004, 0).applyMatrix4(Tw), V(0, 1, 0).transformDirection(Tw)); look(cams[3], ARMC.clone().applyMatrix4(Fw), V(1.36, .30, CZ).applyMatrix4(Fw), V(0, 1, 0).transformDirection(Fw)); look(cams[4], LOWC.clone().applyMatrix4(W0), LOWC.clone().add(V(1, -.18, 0)).applyMatrix4(W0), ry);
  look(cams[1], MAST.clone().applyMatrix4(W0), MASTAT.clone().applyMatrix4(W0), ry); sun.target.position.copy(tip); sun.position.copy(tip).add(V(-3, 6, 2.2));
}
const el = renderer.domElement; let drag = null; el.addEventListener('pointerdown', e => { drag = [e.clientX, e.clientY]; el.setPointerCapture(e.pointerId); }); el.addEventListener('pointermove', e => { if (!drag) return; CAM.th += (e.clientX - drag[0]) * .006; CAM.ph = clamp(CAM.ph - (e.clientY - drag[1]) * .006, .15, 1.62); drag = [e.clientX, e.clientY]; }); el.addEventListener('pointerup', () => drag = null); el.addEventListener('wheel', e => { CAM.r = clamp(CAM.r * Math.exp(e.deltaY * .001), .4, 8); e.preventDefault(); }, { passive: false });
const mark = new THREE.AxesHelper(.06); mark.material.depthTest = false; mark.renderOrder = 9; mark.matrixAutoUpdate = false; rover.add(mark); const hint = new THREE.Mesh(new THREE.SphereGeometry(.009, 16, 12), new THREE.MeshBasicMaterial({ color: 0x35e07a, depthTest: false, transparent: true, opacity: .85 })); hint.renderOrder = 9; scene.add(hint);
let hoseKey = '';
function drawHose() { const m = OBJ.hose.node.matrixWorld, a = V(0, -.055, -.03).applyMatrix4(m), k = a.toArray().map(x => x.toFixed(3)).join(); if (k == hoseKey) return; hoseKey = k; const b = V(hs.x + .75, .5, hs.z - .4), c = new THREE.CatmullRomCurve3([a, a.clone().add(V(0, -.09, 0)).setY(Math.max(.03, a.y - .12)), a.clone().lerp(b, .5).setY(.03), b.clone().add(V(-.1, -.2, .12)), b.clone().add(V(0, 0, .18)), b]); hoseLine.geometry.dispose(); hoseLine.geometry = new THREE.TubeGeometry(c, 30, .018, 8); }
// the four small pictures are drawn to textures, two per frame, so five views stay cheap
// The mast camera is a fisheye: rendered flat and very wide, then bent so the angle from the centre grows evenly. a = picture width / height, 0 = off
const FEYE = 75 * D2R, FISH = `uniform float a; vec2 fish(vec2 u){ if (a == 0.) return u; vec2 p = (u * 2. - 1.) * vec2(a, 1.), h = vec2(a, 1.) / length(vec2(a, 1.)) * ${Math.tan(FEYE).toFixed(5)}; float l = max(length(p), 1e-5); return p / l * tan(l / length(vec2(a, 1.)) * ${FEYE.toFixed(5)}) / h * .5 + .5; }\n`;
const fishFov = (c, a) => { c.fov = 2 * Math.atan(Math.tan(FEYE) / Math.hypot(a, 1)) / D2R; }, RTB = new THREE.WebGLRenderTarget(4, 4, { samples: 4, type: THREE.HalfFloatType });
const RT = [0, 1, 2, 3].map(() => new THREE.WebGLRenderTarget(4, 4, { samples: 4, type: THREE.HalfFloatType })), blitC = new THREE.OrthographicCamera(-1, 1, 1, -1, 0, 1), blitM = new THREE.ShaderMaterial({ uniforms: { t: { value: null }, a: { value: 0 } }, depthTest: false, depthWrite: false, vertexShader: 'varying vec2 u; void main(){ u = uv; gl_Position = vec4(position.xy, 0., 1.); }', fragmentShader: FISH + 'uniform sampler2D t; varying vec2 u; void main(){ gl_FragColor = vec4(texture2D(t, fish(u)).rgb, 1.);\n#include <colorspace_fragment>\n}' }), blitS = new THREE.Scene(); { const q = new THREE.Mesh(new THREE.PlaneGeometry(2, 2), blitM); q.frustumCulled = false; blitS.add(q); }
// hard mode: small pictures, blur, colour fringing, static and the odd torn line, refreshed 13 times a second
const RTM = new THREE.WebGLRenderTarget(4, 4, { type: THREE.HalfFloatType }); let lastPic = 0;
const fuzzM = new THREE.ShaderMaterial({ uniforms: { t: { value: null }, a: { value: 0 }, n: { value: new THREE.Vector2() }, k: { value: 0 } }, depthTest: false, depthWrite: false, vertexShader: blitM.vertexShader, fragmentShader: FISH + `uniform sampler2D t; uniform vec2 n; uniform float k; varying vec2 u;
float h(vec2 p){ p = fract(p * vec2(.1031, .1130) + k); p += dot(p, p.yx + 33.33); return fract((p.x + p.y) * p.x * 7.13); }
vec3 s(vec2 q){ vec2 p = fish(q), d = .8 / n; return vec3(texture2D(t, p + vec2(1.5 / n.x, 0.)).r, texture2D(t, p).g, texture2D(t, p - vec2(1.5 / n.x, 0.)).b) * .4 + .15 * (texture2D(t, p + d).rgb + texture2D(t, p - d).rgb + texture2D(t, p + vec2(d.x, -d.y)).rgb + texture2D(t, p + vec2(-d.x, d.y)).rgb); }
void main(){ vec2 c = floor(u * n), p = u; float b = h(vec2(floor(u.y * 34.), 3.)); if (b > .975) p.x += (h(vec2(floor(u.y * 34.), 9.)) - .5) * .05;
gl_FragColor = vec4(s(p), 1.);\n#include <colorspace_fragment>\n gl_FragColor.rgb += (vec3(h(c), h(c + 71.), h(c + 137.)) - .5) * .17; gl_FragColor.rgb *= .95 + .05 * cos(c.y * 3.14159); }` }), blitQ = blitS.children[0];
function show(rt, x, y, w, h, H, fish) { const m = S.hard ? fuzzM : blitM; blitQ.material = m; m.uniforms.t.value = rt.texture; m.uniforms.a.value = fish ? w / h : 0; if (S.hard) { m.uniforms.n.value.set(rt.width, rt.height); m.uniforms.k.value = Math.floor(performance.now() / 50) * .377 % 1; } renderer.setViewport(x, H - y - h, w, h); renderer.setScissor(x, H - y - h, w, h); renderer.render(blitS, blitC); }
function setHard(on) { S.hard = on; CAM.main = on ? 1 : 0; const e = $('lat'); e.value = on ? 500 : 0; e.disabled = on; e.oninput(); $('tag').style.display = on ? '' : 'none'; queue.length = 0; cmd.clear(); fr = 0; reset(); }
function buttons() { $('go').textContent = S.t > 0 ? 'Continue' : 'Start'; $('hard').textContent = S.t > 0 ? (S.hard ? 'Restart in normal mode' : 'Restart in hard mode') : 'Hard mode'; $('addn').style.display = S.fin && !S.eased && !S.saved ? '' : 'none'; }
const pips = [0, 1, 2, 3].map(n => { const e = $('pip' + n); e.onclick = () => { CAM.main = e.cam; hud(); }; return e; }); let fr = 0;
let pics = true;
function touchLayout() {                                           // one thin row along the top: beside the logo if there is room, or else under it
  const W = innerWidth, H = innerHeight, g = 6, l = $('home').offsetLeft + $('home').offsetWidth + 10, r = $('tbar').offsetLeft - 10, beside = r - l >= 300, x0 = beside ? l : 12, room = beside ? r - l : W - 24, pw = Math.floor(Math.min(Math.min(W, H) >= 700 ? 150 : 92, (room - 3 * g) / 4)), ph = Math.round(pw * .7), y0 = beside ? 10 : 58;
  CAM.lift = W < H ? (196 - (pics ? y0 + ph : 50)) / 2 : 0;   // centre the view between the pictures and the pads
  return [pw, ph, n => [x0 + (room - 4 * pw - 3 * g) / 2 + n * (pw + g), y0]];
}
function layout() {                                                // a row between the two bottom panels, or 2 x 2 above the controls on narrow windows
  if (TOUCH) return place(touchLayout());
  const W = innerWidth, H = innerHeight, lw = $('bot').offsetWidth, rw = $('ctl').offsetWidth, ch = $('ctl').offsetHeight, room = W - 48 - lw - rw, g = 8; let pw, ph, at; if (room >= 620) { pw = Math.floor(Math.min(330, (room - 3 * g) / 4)); ph = Math.round(pw * .7); const x0 = 24 + lw + (room - 4 * pw - 3 * g) / 2; at = n => [x0 + n * (pw + g), H - ph - 12]; CAM.lift = ph * .5; }
  else { const y0 = 22 + $('home').offsetHeight; ph = Math.max(60, Math.min(110, (H - ch - 32 - y0) / 2)); pw = Math.round(ph / .7);   // below the team logo
    at = n => [W - 12 - (2 - n % 2) * pw - (1 - n % 2) * g, y0 + (n >> 1) * (ph + g)]; CAM.lift = 0; }
  return place([pw, ph, at]);
}
function place([pw, ph, at]) {
  return pips.map((e, n) => { const [x, y] = at(n).map(Math.round), k = `left:${x}px;top:${y}px;width:${pw}px;height:${ph}px` + (pics ? '' : ';display:none'); if (e.k != k) { e.k = k; e.style.cssText = k; } return [x, y, pw, ph]; });
}
function render() {
  placeArm(); aim(); drawHose(); mark.matrix.copy(S.tgt); mark.matrixWorldNeedsUpdate = true; if (S.cand) hint.position.copy(S.cand.c); const W = innerWidth, H = innerHeight, P = layout(), list = [1, 2, 3, 4].map(i => i == CAM.main && !S.hard ? 0 : i), pr = renderer.getPixelRatio(), now = performance.now(), fresh = !S.hard || fr < 3 || now - lastPic > 75; if (fresh) lastPic = now;
  renderer.shadowMap.autoUpdate = true; const c = cams[CAM.main]; c.aspect = W / H; if (CAM.main == 1) { fishFov(c, W / H); c.clearViewOffset(); c.updateProjectionMatrix(); } else c.setViewOffset(W, H, 0, CAM.lift, W, H); mark.visible = CAM.main == 0; hint.visible = CAM.main == 0 && !!S.cand; renderer.setViewport(0, 0, W, H); renderer.setScissor(0, 0, W, H); if (S.hard) { if (fresh) { RTM.setSize(Math.round(H * .42 * W / H), Math.round(H * .42)); renderer.setRenderTarget(RTM); renderer.render(scene, c); renderer.setRenderTarget(null); } show(RTM, 0, 0, W, H, H, CAM.main == 1); } else if (CAM.main == 1) { const m = Math.min(1.7 * pr, 3400 / Math.max(W, H)); RTB.setSize(Math.round(W * m), Math.round(H * m)); renderer.setRenderTarget(RTB); renderer.render(scene, c); renderer.setRenderTarget(null); show(RTB, 0, 0, W, H, H, 1); } else renderer.render(scene, c); renderer.shadowMap.autoUpdate = false; mark.visible = hint.visible = false;
  if (fresh && pics) for (const n of fr < 3 ? [0, 1, 2, 3] : level ? [fr % 4] : fr % 2 ? [0, 1] : [2, 3]) { const [, , w, h] = P[n], k = cams[list[n]]; { const m = (S.hard ? .62 : pr) * (list[n] == 1 ? 2 : 1); if (list[n] == 1) fishFov(k, w / h); RT[n].setSize(Math.round(w * m), Math.round(h * m)); } k.aspect = w / h; k.clearViewOffset(); k.updateProjectionMatrix(); renderer.setRenderTarget(RT[n]); renderer.render(scene, k); } renderer.setRenderTarget(null); if (fresh) fr++;
  if (pics) P.forEach(([x, y, w, h], n) => { show(RT[n], x, y, w, h, H, list[n] == 1); const e = pips[n]; e.classList.toggle('sel', !!S.hard && list[n] == CAM.main); if (e.cam != list[n]) { e.cam = list[n]; e.firstChild.textContent = TOUCH ? ['Orbit', 'Mast', 'Claw', 'Arm', 'Low'][list[n]] : CAM.names[list[n]]; } });
}
const resize = () => { renderer.setSize(innerWidth, innerHeight); }; addEventListener('resize', resize);

// ---------- HUD ----------
const TASKS = [['tube', 'Put the sample tube in the cache'], ['cache', 'Cache in the drawer, drawer shut'], ['door', 'Undo the latch, open the panel'], ['type', kt('Autonomous typing (T)', 'Autonomous typing')], ['sw', 'Flip all six switches'], ['button', 'Press the launch button'], ['knob', 'Turn the knob'], ['valve', 'Quarter-turn the valve'], ['key', 'Move the key to the ARM lock, turn it'], ['hose', 'Connect the fuel hose']];
// ---------- leaderboard and anonymous usage counts (counts are off unless the page sets window.GAME_DATA)
const URLD = window.GAME_DATA || '', visit = Math.random().toString(36).slice(2, 10) + Date.now().toString(36); let sent = {}, runNo = 0, board = (window.BOARD || [{ name: 'Claude (par)', time: '7:23' }]).map(o => ({ name: String(o.name), mode: o.mode || 'Normal', time: String(o.time).split(':').reduce((s, x) => s * 60 + +x, 0) }));
const mmss = t => `${Math.floor(t / 60)}:${String(Math.floor(t % 60)).padStart(2, '0')}`, mine = () => { try { return JSON.parse(localStorage.getItem('mmrt-times') || '[]'); } catch { return []; } };
function track(o) { if (!URLD || window.SIM.hold) return; try { navigator.sendBeacon(URLD, new Blob([JSON.stringify({ id: visit + '-' + runNo, mode: S.hard ? 'Hard' : 'Normal', touch: TOUCH, done: Object.keys(S.done), t: Math.round(S.t), cams: S.camT.map(Math.round), ...o })], { type: 'text/plain' })); } catch { } }
function drawBoard() { const L = [...board, ...mine().map(o => ({ ...o, me: 1 }))].sort((a, b) => a.time - b.time), row = o => { const r = document.createElement('tr'); if (o.me) r.className = 'me'; for (const t of [L.indexOf(o) + 1, o.name + (o.me ? ' (this browser)' : ''), o.mode, mmss(o.time)]) { const d = document.createElement('td'); d.textContent = t; r.append(d); } return r; }; $('board').replaceChildren(...L.slice(0, 10).map(row)); }
function progress(n) { if (!S.running) return; if (!sent.start) { sent.start = 1; sent.n = 0; runNo++; track({ ev: 'start' }); } if (n > sent.n) { sent.n = n; track({ ev: 'task' }); }
  if (n == TASKS.length && !S.fin) { S.fin = S.t; say(`All ten done in ${mmss(S.fin)}`); msgT = 20; track({ ev: 'finish', time: S.fin }); if (window.SIM.hold) return; $('fint').textContent = `All ten done in ${mmss(S.fin)}`; const place = [...board, ...mine()].filter(o => o.time <= S.fin).length + 1, claude = board.find(o => /^Claude/.test(o.name)); $('finr').textContent = S.eased ? '' : `That's ${place}${place % 10 == 1 && place % 100 != 11 ? 'st' : place % 10 == 2 && place % 100 != 12 ? 'nd' : place % 10 == 3 && place % 100 != 13 ? 'rd' : 'th'} on the leaderboard.${claude && S.fin < claude.time ? ' You beat Claude!' : ''}`; $('set').classList.remove('open'); $('finn').textContent = S.eased ? 'Times count at 100% arm speed or slower and 1.5 mm aim error or more, so this one stays off the board.' : URLD ? 'Add your name. It shows up for everyone once the team approves it.' : 'Add your name to save it in this browser, then email us to get on the public board.'; $('finf').style.display = S.eased ? 'none' : ''; $('fin').style.display = ''; } }
addEventListener('pagehide', () => { if (sent.start) track({ ev: 'leave' }); });
let msgT = 0; const say = (m, bad) => { const e = $('msg'); e.textContent = m; e.className = bad ? 'bad' : ''; msgT = 3.5; };
const KEYS = [['W A S D', 'drive the rover'], ['I K', 'claw forward / back'], ['J L', 'claw left / right'], ['R F', 'claw up / down'], ['Q E', 'roll claw'], ['N M', 'turn left / right'], ['P ;', 'tilt up / down']];
$('tasks').innerHTML = TASKS.map(([k, t]) => `<li id="t_${k}">${t}</li>`).join(''); $('joints').innerHTML = NAMES.map((n, i) => `<div class="j"><span>${n}</span><i><b id="jb${i}"></b></i><em id="jv${i}"></em></div>`).join('');
let wrist = false, slowOn = false; const PADT = { KeyW: 'Fwd', KeyS: 'Back', KeyA: 'Left', KeyD: 'Right', KeyR: 'Up', KeyF: 'Down', KeyI: 'Tilt up', KeyK: 'Tilt down', KeyJ: 'Turn left', KeyL: 'Turn right' };
function padText() { $('wr').classList.toggle('on', wrist); $('wr').setAttribute('aria-pressed', wrist); for (const b of document.querySelectorAll('#padr [data-k]')) { const t = PADT[wrist && b.dataset.w || b.dataset.k]; if (t) b.textContent = t; } }
function touchTick(n) {
  $('tclk').textContent = `${$('clock').textContent}  ${n}/${TASKS.length}`; $('tclk').classList.toggle('hard', !!S.hard); if (!queue.length) slowOn = cmd.has('ShiftLeft'); $('slow').classList.toggle('on', slowOn);
  const near = V().setFromMatrixPosition(toolR).applyMatrix4(rover.matrixWorld).distanceTo(V(0, KBY, KBZ).applyMatrix4(FB.matrixWorld)) < .65; $('tauto').classList.toggle('show', near && !S.auto && !S.held && !S.done.type && door.x >= 80 * D2R);
}
function hud() { if (TOUCH) padText(); $('keys').innerHTML = KEYS.map(([k, t]) => `<div>${k.split(' ').map(x => `<kbd>${x}</kbd>`).join('')}<span>${t}</span></div>`).join(''); $('cam').textContent = CAM.names[CAM.main]; }
$('cambtn').onclick = e => { press('KeyC'); e.target.blur(); }; $('finf').onsubmit = e => { e.preventDefault(); const name = $('name').value.replace(/[^\w .'-]/g, '').trim().slice(0, 16); if (!name || S.saved) return; S.saved = 1; $('name').blur(); const o = { name, time: Math.round(S.fin * 10) / 10, mode: S.hard ? 'Hard' : 'Normal' }; try { localStorage.setItem('mmrt-times', JSON.stringify([...mine(), o])); } catch { } track({ ev: 'time', name, time: o.time }); drawBoard(); $('fin').style.display = 'none'; $('help').classList.remove('off'); buttons(); const row = document.querySelector('#board .me'); if (row) row.scrollIntoView({ block: 'center' }); if (!URLD) { const a = $('mail'); a.style.display = ''; a.href = 'mailto:rover@missouri.edu?subject=' + encodeURIComponent('Rover game time: ' + mmss(o.time)) + '&body=' + encodeURIComponent(`Name for the board: ${name}\nTime: ${mmss(o.time)} (${o.mode})\nPlease attach a screenshot of the finished checklist.`); } }; $('addn').onclick = () => { $('help').classList.add('off'); $('fin').style.display = ''; $('name').focus(); }; $('flipb').onclick = upright; if (!TOUCH) $('first').tabIndex = -1; else $('first').onclick = e => { e.currentTarget.blur(); start(); press('KeyV'); }; $('finx').onclick = () => { $('fin').style.display = 'none'; };
drawBoard(); if (URLD) { $('count2').style.display = ''; fetch(URLD).then(r => r.json()).then(L => { board = [...board, ...L.filter(o => o.time > 0 && o.name)]; drawBoard(); }).catch(() => { }); }
$('hard').onclick = () => { setHard(!S.hard); $('help').classList.add('off'); start(); $('hard').blur(); }; $('go').onclick = () => { $('help').classList.add('off'); start(); $('go').blur(); };
for (const [id, f, u] of [['lat', 'latency', ' ms'], ['spd', 'speed', '%'], ['err', 'aim', ' mm']]) { const e = $(id), g = () => { S[f] = +e.value / (id == 'spd' ? 100 : 1); $(id + 'v').textContent = e.value + u; }; e.oninput = g; e.onchange = () => e.blur(); g(); }
function hudTick() {
  if (S.speed > 1 || S.aim < 1.5) S.eased = 1; const left = Math.max(0, 1800 - (S.fin || S.t)), mm = Math.floor(left / 60), ss = Math.floor(left % 60); $('clock').textContent = `${mm}:${String(ss).padStart(2, '0')}`; let n = 0; for (const [k] of TASKS) { $('t_' + k).classList.toggle('ok', !!S.done[k]); n += S.done[k] ? 1 : 0; } $('count').textContent = `${n} of ${TASKS.length}`; progress(n); if (TOUCH) touchTick(n);
  S.q.forEach((q, i) => { const [a, b] = LIM[i], g = (q - a) / (b - a), f = i ? g : 1 - g; $('jb' + i).style.left = (f * 100).toFixed(1) + '%'; $('jb' + i).className = f < .02 || f > .98 ? 'lim' : ''; $('jv' + i).textContent = i ? Math.round(q / D2R) + '°' : Math.round((q - a) * 1000) + ' mm'; });
  const L = loads(); [[67, 157], [67, 157]].forEach(([r, p], i) => { const e = $('l' + i); e.style.width = clamp(L[i] / p * 100, 0, 100) + '%'; e.className = L[i] > r ? 'bad' : L[i] > .8 * r ? 'warn' : ''; $('lv' + i).textContent = Math.round(L[i]) + ' N·m'; });
  { const [p, o] = (S.flip && S.att || SUS.u.slice(1)).map(x => x / D2R); $('tilt').textContent = `${Math.abs(p).toFixed(0)}° ${p > .5 ? 'nose up' : p < -.5 ? 'nose down' : 'pitch'}, ${Math.abs(o).toFixed(0)}° ${o > .5 ? 'right' : o < -.5 ? 'left' : 'roll'}`; } const st = $('state'), wristFlat = Math.abs(S.q[4]) < 8 * D2R && S.sing > 6 * D2R; let s = '', c = ''; if (S.auto) { s = 'AUTONOMOUS, hands off'; c = 'auto'; } else if (S.contactT > 0) { s = 'Contact'; c = 'bad'; } else if (wristFlat) { s = 'Wrist is straight: it can\'t turn sideways. ' + kt('Tilt it with P or ;', 'Tap Wrist and tilt it'); c = 'warn'; } else if (S.rollEnd) { s = 'Claw roll stops at 90°'; c = 'warn'; } else if (S.held) { s = 'Holding ' + S.held.g.title.toLowerCase(); c = 'ok'; } else if (S.cand) { s = 'Lined up on ' + S.cand.g.title.toLowerCase() + kt(': hold U', ': hold Close'); c = 'ok'; } st.textContent = s; st.className = c;
  if (Math.abs(S.q[1] - POSES.rest[1] * D2R) > .06) S.unf = 1; $('first').style.display = S.running && !S.unf && !S.flip && S.t < 40 && $('help').classList.contains('off') ? '' : 'none';
  $('grip').textContent = `Claw ${Math.round(gap(S.open) * 1000)} mm`; $('pen').textContent = S.penal ? `Keyboard touches: ${S.penal}` : ''; $('goal').textContent = S.goal; if (msgT > 0) { msgT -= .1; if (msgT <= 0) $('msg').textContent = ''; }
}

// ---------- run ----------
function reset() {
  if (sent.start) track({ ev: 'leave' }); sent = {}; S.camT = [0, 0, 0, 0, 0]; $('fin').style.display = $('flip').style.display = 'none'; S.flip = S.belly = S.unf = 0; S.tipOk = false; rover.quaternion.identity();
  SUS.u = [-K.ground, 0, 0, 0, 0, 0]; S.climb = 1; Object.assign(S, { q: toQ(POSES.rest), v: [0, 0, 0, 0, 0, 0], open: 20 * D2R, held: null, lock: null, pose: { x: -3.3, z: .25, yaw: 0 }, drv: [0, 0], typed: '', auto: null, goto: null, t: 0, fin: 0, eased: 0, saved: 0, penal: 0, done: {}, kbTouch: 0, goal: LAUNCH[Math.floor(Math.random() * LAUNCH.length)] });
  for (const g of [ST1, ST2]) { g.position.copy(g.home); g.updateMatrixWorld(true); } RACK.set(ST1.position.x, RACK.y, ST1.position.z - .22); door.min = door.v = door.px = 0;
  for (const a of AXES) { a.x = a.toggle ? a.max : 0; if (a.toggle) { a.on = false; a.lamp.material = MAT.dark; } a.popped = a.was = false; a.touched = 0; a.apply(); } const at = (n, m) => { const o = OBJ[n]; Object.assign(o, { held: false, in: null, seat: null, ride: null, vy: 0, cool: 0, tw: 0, d: 0, up: null }); o.node.matrixWorld.copy(m); o.node.matrix.copy(m); };
  at('cache', new M4().makeRotationY(-Math.PI / 2).setPosition(ST1.position.x - .02, .32 + CH / 2, ST1.position.z + .1)); at('tube', new M4().setPosition(RACK.x, RACK.y + .062, RACK.z)); OBJ.tube.seat = { par: scene, at: V(RACK.x, RACK.y + .062, RACK.z), y: 0 }; at('hose', holeM(HOLES.hose[0]).setPosition(hs.x, .42 + .03, hs.z)); at('key', new M4()); OBJ.key.in = HOLES.key[0]; OBJ.key.d = HOLES.key[0].depth; poseIn(OBJ.key);
  syncRover(); fkAll(); anchor(); drawScreen(); hud(); say(TOUCH ? 'Use the arrows to drive' : 'WASD drives. Esc shows the controls');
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
function tick(dt, t) { while (queue.length && t - queue[0][0] >= S.latency) { const [, d, c] = queue.shift(); if (d) { cmd.add(c); press(c); } else cmd.delete(c); } acc += dt; while (acc >= 1 / 120) { step(1 / 120); acc -= 1 / 120; } hudT += dt; if (hudT > .1) { hudT = 0; hudTick(); } }
reset(); resize(); $('hard').disabled = false; requestAnimationFrame(frame);
Object.assign(window, { SIM: { ST1, ST2, TANK, S, cmd, step, fk, K, V, OBJ, AXES, door, latch, drawer, valve, knob, button, SW, keys, CAM, rover, faces, press, reset, fkAll, syncRover, resolve, candidate, blocked: () => blocked(1), tip, tumble, upright, margin, bellyPen, com, loads, toQ, LIM, gap, D2R, THREE, J3OFF, POSES, holeM, HOLES, hold: false, get tool() { return toolR; }, hudTick, autoType, scene, render, SUS, ROCKS, terr, ride, suspend, wheelAt, linkM, G, cams } });
